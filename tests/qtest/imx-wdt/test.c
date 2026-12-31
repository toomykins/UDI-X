/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_imx2_wdt against the watchdogs of the i.MX25, i.MX31, i.MX6, i.MX6UL and
 * i.MX7. The model counts in virtual time, so the test sees when they expire.
 * It reads their registers past the driver. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <udi.h>
#define UDI_X_WDT_VERSION 0x091
#include <udi_x_wdt.h>
#include "qtest.h"
#include "mk_wdt.h"

#define CTRL	0x00
#define CAUSE	0x04
#define MISC	0x08
#define MIN_MS	1000u
#define MAX_MS	128000u

/* Bits of CTRL */
#define NO_PIN	0x20u
#define NO_RESET 0x10u
#define PIN	0x08u		/* an expiry pulls the pin */
#define ENABLE	0x04u
#define SLEEP	0x01u		/* no counting in low-power mode */
#define STOPPED	(NO_PIN | NO_RESET)
#define COUNT(ms) (((ms) / 500 - 1) << 8)

/* ---- boards -------------------------------------------------------------- */

#define WDT(n, compatible_, base_) { .name = n, .compatible = { compatible_, "fsl,imx21-wdt" }, \
	.regs = { { .base = (base_), .size = 0x4000, .widths = 2 } } }

static const struct qt_device mx25 = WDT("wdog", "fsl,imx25-wdt", 0x53fdc000);
static const struct qt_device mx31 = WDT("wdog", "fsl,imx31-wdt", 0x53fdc000);
static const struct qt_device mx6[] = {
	WDT("wdog1", "fsl,imx6q-wdt", 0x020bc000), WDT("wdog2", "fsl,imx6q-wdt", 0x020c0000),
};
static const struct qt_device mx6ul[] = {
	WDT("wdog1", "fsl,imx6ul-wdt", 0x020bc000), WDT("wdog2", "fsl,imx6ul-wdt", 0x020c0000),
	WDT("wdog3", "fsl,imx6ul-wdt", 0x021e4000),
};
static const struct qt_device mx7[] = {
	WDT("wdog1", "fsl,imx7d-wdt", 0x30280000), WDT("wdog2", "fsl,imx7d-wdt", 0x30290000),
	WDT("wdog3", "fsl,imx7d-wdt", 0x302a0000), WDT("wdog4", "fsl,imx7d-wdt", 0x302b0000),
};

#define BOARD(id, machine_, ...) static const struct qt_board id = { \
	.name = machine_, .qemu = "arm", .machine = machine_, __VA_ARGS__ }

/* ---- helpers --------------------------------------------------------------- */

static uint64_t base(unsigned unit) { return qt_case->devices[unit]->regs[0].base; }
static uint32_t reg(unsigned unit, unsigned offset)
{
	return (uint32_t)qt_read(base(unit) + offset, 2, QT_LITTLE);
}
static void set_reg(unsigned unit, unsigned offset, uint32_t value)
{
	qt_write(base(unit) + offset, 2, QT_LITTLE, value);
}

static struct mk_wdt_result ask(unsigned unit, unsigned op, unsigned ms)
{
	struct mk_wdt_result r;

	mk_wdt((int)unit, op, ms, &r);
	return r;
}

/* OK, and counting or not, with this timeout. */
static bool answered(const struct mk_wdt_result *r, unsigned running, unsigned ms)
{
	return r->status == UDI_OK && r->flags == running && r->timeout_ms == ms;
}

/* Let QEMU report an expiry and not reset. */
static void no_reset(void)
{
	qt_qmp("{\"execute\": \"set-action\", \"arguments\": {\"watchdog\": \"none\"}}");
}

static bool expired(void) { return qt_qmp_event("WATCHDOG") != NULL; }

/* The next expiry comes so long after the given time, not before. */
static void expires(uint64_t since, unsigned ms, const char *what)
{
	/* The clock moves in steps that start small and grow. */
	unsigned step = ms * 1000ull < qt_case->max_step_us ? ms * 1000 : qt_case->max_step_us;
	bool fired = QT_WAIT(expired(), ms + ms / 2 + 1000);
	uint64_t us = (qt_now() - since) / 1000, want = (uint64_t)ms * 1000;

	qt_check(fired && us >= want && us <= want + step + 300, "%s: %s after %llu us", what,
		 fired ? "it expires" : "no expiry", (unsigned long long)us);
	qt_run(1000000);	/* QEMU keeps an event back that comes less than a second after the last */
}

static bool bound(unsigned units)
{
	return qt_check(qt_bound("udi_imx2_wdt") == units && mk_wdt_units() == (int)units,
			"%u watchdogs and their clients are bound", units);
}

/* Only a reset stops these watchdogs. */
static void restart(unsigned units)
{
	qt_unbind("udi_imx2_wdt");
	qt_qmp("{\"execute\": \"system_reset\"}");
	if (!QT_WAIT(qt_qmp_event("RESET"), 100))
		qt_fatal("the machine is not reset");
	qt_rescan();
	bound(units);
}

/* ---- every chip --------------------------------------------------------------- */

static void check_info(unsigned unit)
{
	struct mk_wdt_info i;

	qt_check(mk_wdt_info((int)unit, &i) && i.min_ms == MIN_MS && i.max_ms == MAX_MS && i.step_ms == 500 &&
		 i.max_req == 8 && !i.flags && !i.timeout_ms && i.boot_status == UDI_X_WDT_BOOT_UNKNOWN &&
		 i.caps == (UDI_X_WDT_CAP_RESET_NOW | UDI_X_WDT_CAP_SET_TIMEOUT),
		 "unit %u is stopped, %u to %u ms, and has no STOP", unit, i.min_ms, i.max_ms);
	qt_check(reg(unit, CTRL) == STOPPED && !reg(unit, MISC),
		 "bind turns the power-down counter off and does not touch the control register");
}

static void refusals(unsigned unit)
{
	qt_check(ask(unit, UDI_X_WDT_SET_TIMEOUT, 0).status == UDI_STAT_NOT_UNDERSTOOD &&
		 ask(unit, UDI_X_WDT_SET_TIMEOUT, MAX_MS + 1).status == UDI_STAT_NOT_UNDERSTOOD &&
		 ask(unit, UDI_X_WDT_START, ~0u).status == UDI_STAT_NOT_UNDERSTOOD &&
		 ask(unit, UDI_X_WDT_STOP, 0).status == UDI_STAT_NOT_SUPPORTED &&
		 ask(unit, UDI_X_WDT_RESET_NOW + 1, 1).status == UDI_STAT_NOT_SUPPORTED &&
		 reg(unit, CTRL) == STOPPED,
		 "zero, too long timeouts, STOP and an unknown operation are refused");
}

/* Each timer on its own, as the event does not say which one expired. */
static void counts(unsigned units, unsigned unit)
{
	struct mk_wdt_result r;
	unsigned i, good = 0, others = 0, ms = 2000 + 500 * unit;
	uint64_t start;

	r = ask(unit, UDI_X_WDT_SET_TIMEOUT, ms - 1);
	qt_check(answered(&r, 0, ms) && reg(unit, CTRL) == STOPPED,
		 "SET_TIMEOUT %u ms is rounded up and waits for START", ms - 1);
	r = ask(unit, UDI_X_WDT_PING, 0);
	qt_run(3000000);
	qt_check(answered(&r, 0, ms) && !expired(), "a ping does not start it");

	r = ask(unit, UDI_X_WDT_START, 0);
	start = qt_now();
	for (i = 0; i < units; i++)
		others += i > unit && reg(i, CTRL) == STOPPED;
	qt_check(answered(&r, 1, ms) && reg(unit, CTRL) == (COUNT(ms) | STOPPED | ENABLE) && others == units - 1 - unit,
		 "START unit %u, %u ms: control 0x%x, those after it are stopped", unit, r.timeout_ms, reg(unit, CTRL));
	for (i = 0; i < 4; i++) {
		qt_run(1500000);
		start = qt_now();
		if (qt_fault("no-ping"))
			continue;
		/* START of a running watchdog is a ping, too. */
		r = ask(unit, i & 1 ? UDI_X_WDT_START : UDI_X_WDT_PING, i & 2 ? 0 : ms);
		good += answered(&r, 1, ms);
	}
	qt_check(good == 4 && !expired(), "pinged every 1.5 s, a watchdog of %u ms does not expire", ms);
	r = ask(unit, UDI_X_WDT_GET_STATUS, 0);
	qt_check(answered(&r, 1, ms), "GET_STATUS, which is no ping");
	expires(start, ms, "after the last ping");
	qt_check(reg(unit, CAUSE) == 2, "the chip names the timeout as the cause");
}

static void suspends(void)
{
	struct mk_wdt_result r;
	uint64_t start;

	start = qt_now();
	ask(0, UDI_X_WDT_START, 3000);
	qt_check(mk_wdt_power(0, 0) == UDI_STAT_NOT_SUPPORTED, "SUSPEND is refused while it counts");
	r = ask(0, UDI_X_WDT_GET_STATUS, 0);
	qt_check(answered(&r, 1, 3000), "and requests are still answered");
	qt_unbind("udi_imx2_wdt");
	expires(start, 3000, "left running at unbind");
}

/* Suspended, the driver holds as many requests as it promised. */
static void unbinds(void)
{
	struct mk_wdt_result r;
	unsigned i, sent = 0, busy = 0, terminated = 0;

	ask(0, UDI_X_WDT_SET_TIMEOUT, 7000);
	qt_check(mk_wdt_power(0, 0) == UDI_OK, "a stopped watchdog can be suspended");
	mk_wdt_start(0, 1, UDI_X_WDT_GET_STATUS, 0);
	qt_run(1000);
	set_reg(0, MISC, 1);		/* the chip has lost its state */
	i = mk_wdt_done(0, 1, &r);
	qt_check(!i && mk_wdt_power(0, 1) == UDI_OK && QT_WAIT(mk_wdt_done(0, 1, &r), 100) && answered(&r, 0, 7000) &&
		 !reg(0, MISC), "RESUME turns the power-down counter off again and answers a request that waited");

	mk_wdt_power(0, 0);
	for (i = 0; i < MK_WDT_SLOTS; i++)
		sent += !mk_wdt_start(0, (int)i, UDI_X_WDT_START, 1000);
	while (qt_poll())
		;
	for (i = 0; i < MK_WDT_SLOTS; i++)
		busy += mk_wdt_done(0, (int)i, &r) && r.status == UDI_STAT_BUSY;
	qt_unbind("udi_imx2_wdt");
	for (i = 0; i < MK_WDT_SLOTS; i++)
		terminated += mk_wdt_done(0, (int)i, &r) && r.status == UDI_STAT_TERMINATED;
	qt_check(sent == MK_WDT_SLOTS && busy == MK_WDT_SLOTS - 8 && terminated == 8 && !(reg(0, CTRL) & ENABLE),
		 "unbind while suspended: %u requests are terminated, %u were too many", terminated, busy);
}

static void run(unsigned units)
{
	unsigned unit;

	if (!bound(units))
		return;
	no_reset();
	for (unit = 0; unit < units; unit++)
		check_info(unit);
	refusals(0);
	for (unit = 0; unit < units; unit++)
		counts(units, unit);
	restart(units);
	suspends();
	qt_rescan();
	restart(units);
	unbinds();
}
static void run1(void) { run(1); }
static void run2(void) { run(2); }
static void run3(void) { run(3); }
static void run4(void) { run(4); }

/* ---- timeouts -------------------------------------------------------------- */

static void run_timeouts(void)
{
	static const struct { unsigned ask, get; } ms[] = {
		{ 1, 1000 }, { 1000, 1000 }, { 1001, 1500 }, { 59999, 60000 }, { 127501, 128000 }, { 0, 128000 },
	};
	struct mk_wdt_result r;
	uint64_t start;
	unsigned i;

	if (!bound(1))
		return;
	no_reset();
	for (i = 0; i < sizeof ms / sizeof ms[0]; i++) {
		if (i)
			restart(1);
		start = qt_now();
		r = ask(0, UDI_X_WDT_START, ms[i].ask + (qt_fault("other-timeout") ? 500 : 0));
		qt_check(answered(&r, 1, ms[i].get) && reg(0, CTRL) == (COUNT(ms[i].get) | STOPPED | ENABLE),
			 "START %u ms: %u ms, control 0x%x", ms[i].ask, r.timeout_ms, reg(0, CTRL));
		expires(start, ms[i].get, "it");
	}
}

/* ---- a watchdog that the firmware has started ----------------------------------- */

#define FIRMWARE	(COUNT(5000) | STOPPED | ENABLE | SLEEP)

static void firmware(void)
{
	if (!qt_fault("stopped"))
		set_reg(0, CTRL, FIRMWARE);
}
BOARD(sabrelite_firmware, "sabrelite", .setup = firmware);

static void run_firmware(void)
{
	static const struct { unsigned cause, status; } causes[] = {
		{ 0x10, UDI_X_WDT_BOOT_POWER_ON }, { 0x01, UDI_X_WDT_BOOT_OTHER }, { 0x12, UDI_X_WDT_BOOT_WATCHDOG },
	};
	struct mk_wdt_result r;
	struct mk_wdt_info info;
	uint64_t start;
	unsigned i;

	if (!bound(1))
		return;
	no_reset();
	qt_check(mk_wdt_info(0, &info) && info.flags == UDI_X_WDT_F_RUNNING && info.timeout_ms == 5000 &&
		 reg(0, CTRL) == FIRMWARE, "bind leaves a running watchdog alone, with its %u ms", info.timeout_ms);
	qt_run(4000000);
	start = qt_now();
	r = ask(0, UDI_X_WDT_START, 0);
	qt_check(answered(&r, 1, 5000) && reg(0, CTRL) == FIRMWARE, "START keeps its timeout");
	expires(start, 5000, "then");

	/* QEMU did not reset, so the cause is there to read. */
	qt_unbind("udi_imx2_wdt");
	qt_rescan();
	qt_check(mk_wdt_info(0, &info) && info.boot_status == UDI_X_WDT_BOOT_WATCHDOG &&
		 (info.caps & UDI_X_WDT_CAP_BOOT_STATUS), "the driver names the watchdog as the cause of the reset");
	for (i = 0; i < 3; i++) {
		qt_unbind("udi_imx2_wdt");
		qt_inject("wdog1", 0, CAUSE, causes[i].cause, 1);
		qt_rescan();
		r = ask(0, UDI_X_WDT_GET_STATUS, 0);
		qt_check(mk_wdt_info(0, &info) && info.boot_status == causes[i].status &&
			 r.boot_status == causes[i].status && (info.caps & UDI_X_WDT_CAP_BOOT_STATUS),
			 "reset cause 0x%x is reported as %u", causes[i].cause, info.boot_status);
	}
}

/* ---- what the driver writes ---------------------------------------------------------- */

/*
 * QEMU gets two things wrong. It clears the enable bit if the control register
 * is written while the timer runs, so there a timeout cannot be changed any
 * more. And a software reset works only together with the pin or a count of 0.
 * What a chip would see is therefore checked in the trace of the model.
 */
static unsigned traced;		/* bytes of the log that were read */

static const char *writes(void)
{
	static char text[512];
	static char log[65536];
	unsigned address, value, n = 0;
	const char *at;
	FILE *f;
	size_t size;

	text[0] = 0;
	qt_qemu_finish();
	f = fopen(qt_path("guest-errors.log"), "r");
	if (!f || fseek(f, traced, SEEK_SET))
		qt_fatal("no trace");
	size = fread(log, 1, sizeof log - 1, f);
	fclose(f);
	log[size] = 0;
	traced += (unsigned)size;
	for (at = log; (at = strstr(at, "imx2_wdt_write")); at++)
		if (sscanf(at, "imx2_wdt_write [0x%x] <- 0x%x", &address, &value) == 2 && n < sizeof text - 16)
			n += (unsigned)snprintf(text + n, sizeof text - n, "%s%x:%x", n ? " " : "", address, value);
	return text;
}

static void wrote(const char *want, const char *what)
{
	const char *got = writes();

	qt_check(!strcmp(got, want), "%s: %s", what, got);
}

/* This board resets through the pin. Then the driver has to as well. */
static void pin(void)
{
	set_reg(1, CTRL, qt_fault("no-pin") ? STOPPED : STOPPED | PIN);
}
BOARD(sabrelite_pin, "sabrelite", .setup = pin);

static void run_writes(void)
{
	struct mk_wdt_result r;

	if (!bound(2))
		return;
	no_reset();
	writes();
	ask(0, UDI_X_WDT_START, 10000);
	wrote("0:1334 2:5555 2:aaaa", "START writes the timeout and the enable bit at once");
	ask(0, UDI_X_WDT_PING, 0);
	wrote("2:5555 2:aaaa", "a ping");
	r = ask(0, UDI_X_WDT_SET_TIMEOUT, 20000);
	wrote("0:2734 2:5555 2:aaaa", "SET_TIMEOUT while it counts");
	qt_check(r.status == UDI_STAT_HW_PROBLEM && !r.flags && !(reg(0, CTRL) & ENABLE),
		 "the driver sees that this has stopped QEMU's timer");
	restart(2);
	writes();

	r = ask(0, UDI_X_WDT_RESET_NOW, 0);
	/* A chip has reset by now. As QEMU goes on and drops the enable bit, the
	 * driver tries the pin as well, and then promises nothing. */
	wrote("0:24 0:24 0:24 2:5555 2:aaaa 0:4 0:4 0:4 2:5555 2:aaaa", "RESET_NOW asks for a software reset");
	qt_check(r.status == UDI_STAT_HW_PROBLEM && !r.flags && expired() && reg(0, CAUSE) == 1,
		 "and gets it, but the timer is not armed");
}

static void run_pin(void)
{
	struct mk_wdt_result r;

	if (!bound(2))
		return;
	no_reset();
	writes();
	r = ask(1, UDI_X_WDT_RESET_NOW, 0);
	wrote("0:1c 0:1c 0:1c 2:5555 2:aaaa", "RESET_NOW pulls the pin that the firmware chose");
	qt_check(answered(&r, 1, 500) && expired(), "and is heard, with the timer set to half a second");
}

/* ---- a real reset -------------------------------------------------------------------- */

static void run_reset(void)
{
	struct mk_wdt_info i;
	uint64_t start;

	if (!bound(2))
		return;
	qt_qmp("{\"execute\": \"set-action\", \"arguments\": {\"watchdog\": \"%s\"}}", qt_fault("no-reset") ? "none" : "reset");
	start = qt_now();
	ask(1, UDI_X_WDT_START, 1000);
	qt_unbind("udi_imx2_wdt");
	expires(start, 1000, "the client leaves, and the watchdog");
	qt_check(QT_WAIT(qt_qmp_event("RESET"), 100) && reg(1, CTRL) == STOPPED && reg(1, MISC) == 1,
		 "the machine is reset: control 0x%x", reg(1, CTRL));
	qt_rescan();
	qt_check(qt_bound("udi_imx2_wdt") == 2 && mk_wdt_info(1, &i) && !i.flags, "the driver binds again to stopped watchdogs");
	/* Also while the timer runs. */
	ask(0, UDI_X_WDT_START, 100000);
	ask(0, UDI_X_WDT_RESET_NOW, 0);
	qt_check(QT_WAIT(qt_qmp_event("RESET"), 100) && reg(0, CTRL) == STOPPED, "RESET_NOW resets the machine");
}

/* ---- hardware that fails ------------------------------------------------------------------ */

static void inject(unsigned offset, uint32_t value, unsigned reads)
{
	if (!qt_fault("healthy"))
		qt_inject("wdog1", 0, offset, value, reads);
}

static void run_broken(void)
{
	struct mk_wdt_result r;

	if (!bound(1))
		return;
	no_reset();
	inject(CTRL, STOPPED, 1);
	r = ask(0, UDI_X_WDT_START, 60000);
	qt_check(r.status == UDI_STAT_HW_PROBLEM && !r.flags, "START: the enable bit does not take");
	restart(1);
	inject(CTRL, COUNT(1000) | STOPPED | ENABLE, 1);
	r = ask(0, UDI_X_WDT_START, 60000);
	qt_check(r.status == UDI_STAT_HW_PROBLEM && r.flags == 1 && r.timeout_ms == 1000, "START: the timeout does not take");
	inject(CTRL, COUNT(60000) | STOPPED | ENABLE, 2);
	r = ask(0, UDI_X_WDT_RESET_NOW, 0);
	qt_check(r.status == UDI_STAT_HW_PROBLEM && r.flags == 1 && r.timeout_ms == 60000 && !qt_injections_left(),
		 "RESET_NOW: the old timeout stays, also at the second try");
	qt_unbind("udi_imx2_wdt");
	inject(CTRL, 0xffff, 1);
	qt_rescan();
	qt_check(!qt_bound("udi_imx2_wdt") && !mk_wdt_units(), "nothing answers: there is no watchdog");
	qt_rescan();
	bound(1);
}

BOARD(imx25_pdk, "imx25-pdk");
BOARD(kzm, "kzm");
BOARD(sabrelite, "sabrelite");
BOARD(mcimx6ul_evk, "mcimx6ul-evk");
BOARD(mcimx7d_sabre, "mcimx7d-sabre");

#define TRACE .args = QT_LIST("-trace", "imx2_wdt_write"), .guest_errors = "the log has the trace that the test reads"

#define STEP	5000

const struct qt_case qt_cases[] = {
	{ .name = "imx25", .max_step_us = STEP, .board = &imx25_pdk, .devices = QT_DEVICES(&mx25), .run = run1 },
	{ .name = "imx31", .max_step_us = STEP, .board = &kzm, .devices = QT_DEVICES(&mx31), .run = run1 },
	{ .name = "imx6", .max_step_us = STEP, .board = &sabrelite, .devices = QT_DEVICES(&mx6[0], &mx6[1]), .run = run2 },
	{ .name = "imx6ul", .max_step_us = STEP, .board = &mcimx6ul_evk, .devices = QT_DEVICES(&mx6ul[0], &mx6ul[1], &mx6ul[2]), .run = run3 },
	{ .name = "imx7", .max_step_us = STEP, .board = &mcimx7d_sabre, .devices = QT_DEVICES(&mx7[0], &mx7[1], &mx7[2], &mx7[3]), .run = run4 },
	{ .name = "timeouts", .max_step_us = 50000, .board = &sabrelite, .devices = QT_DEVICES(&mx6[0]), .run = run_timeouts },
	{ .name = "firmware", .max_step_us = STEP, .board = &sabrelite_firmware, .devices = QT_DEVICES(&mx6[0]), .run = run_firmware },
	{ .name = "writes", .max_step_us = STEP, .board = &sabrelite, .devices = QT_DEVICES(&mx6[0], &mx6[1]), .run = run_writes, TRACE },
	{ .name = "pin", .max_step_us = STEP, .board = &sabrelite_pin, .devices = QT_DEVICES(&mx6[0], &mx6[1]), .run = run_pin, TRACE },
	{ .name = "reset", .max_step_us = STEP, .board = &sabrelite, .devices = QT_DEVICES(&mx6[0], &mx6[1]), .run = run_reset },
	{ .name = "broken", .max_step_us = STEP, .board = &sabrelite, .devices = QT_DEVICES(&mx6[0]), .run = run_broken },
	{0}
};
