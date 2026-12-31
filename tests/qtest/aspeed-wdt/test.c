/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_aspeed_wdt against the watchdogs of the AST2400, AST2500, AST2600 and
 * AST1030. The models count in virtual time, so the test sees when they
 * expire. It reads their registers past the driver. */
#include <udi.h>
#define UDI_X_WDT_VERSION 0x091
#include <udi_x_wdt.h>
#include "qtest.h"
#include "mk_wdt.h"

#define RELOAD	0x04
#define CTRL	0x0c
#define MAX_MS	4294967u

/* Bits of CTRL */
#define ENABLE	0x01u
#define RESET	0x02u
#define EXT	0x08u
#define MHZ	0x10u
#define CHIP	0x20u		/* reset mode "full chip", 0 is "SoC" */
#define SECOND	0x80u

/* ---- boards -------------------------------------------------------------- */

#define WDT(n, compatible_, base_, size_) { .name = n, .compatible = { compatible_ }, \
	.regs = { { .base = (base_), .size = (size_), .widths = 4 } } }

/* The device tree has 0x1c bytes, so the driver must do with those. */
static const struct qt_device g4[] = {
	WDT("wdt1", "aspeed,ast2400-wdt", 0x1e785000, 0x1c),
	WDT("wdt2", "aspeed,ast2400-wdt", 0x1e785020, 0x1c),
};
static const struct qt_device g5[] = {
	WDT("wdt1", "aspeed,ast2500-wdt", 0x1e785000, 0x20),
	WDT("wdt2", "aspeed,ast2500-wdt", 0x1e785020, 0x20),
	WDT("wdt3", "aspeed,ast2500-wdt", 0x1e785040, 0x20),
};
static const struct qt_device g6[] = {
	WDT("wdt1", "aspeed,ast2600-wdt", 0x1e785000, 0x40),
	WDT("wdt2", "aspeed,ast2600-wdt", 0x1e785040, 0x40),
	WDT("wdt3", "aspeed,ast2600-wdt", 0x1e785080, 0x40),
	WDT("wdt4", "aspeed,ast2600-wdt", 0x1e7850c0, 0x40),
};
/* There is no device tree binding for this one. Its timers are the AST2600's. */
static const struct qt_device g10[] = {
	WDT("wdt1", "aspeed,ast2600-wdt", 0x7e785000, 0x80),
	WDT("wdt2", "aspeed,ast2600-wdt", 0x7e785080, 0x80),
	WDT("wdt3", "aspeed,ast2600-wdt", 0x7e785100, 0x80),
	WDT("wdt4", "aspeed,ast2600-wdt", 0x7e785180, 0x80),
};

#define BOARD(id, machine_, ...) static const struct qt_board id = { \
	.name = machine_, .qemu = "arm", .machine = machine_, __VA_ARGS__ }
BOARD(palmetto, "palmetto-bmc");
BOARD(ast2500_evb, "ast2500-evb");
BOARD(ast2600_evb, "ast2600-evb");
BOARD(ast1030_evb, "ast1030-evb");

/* ---- helpers --------------------------------------------------------------- */

static uint64_t base(unsigned unit) { return qt_case->devices[unit]->regs[0].base; }
static uint32_t reg(unsigned unit, unsigned offset)
{
	return (uint32_t)qt_read(base(unit) + offset, 4, QT_LITTLE);
}
static void set_reg(unsigned unit, unsigned offset, uint32_t value)
{
	qt_write(base(unit) + offset, 4, QT_LITTLE, value);
}

static bool ast2400(void) { return qt_case->devices[0] == &g4[0]; }
/* An AST2500's clock bit is always set. The later chips do not have it. */
static uint32_t clock_bit(void) { return qt_case->board == &ast2500_evb || ast2400() ? MHZ : 0; }

static struct mk_wdt_result ask(unsigned unit, unsigned op, unsigned ms)
{
	struct mk_wdt_result r;

	mk_wdt((int)unit, op, ms, &r);
	return r;
}

/* OK, and counting or not, with this timeout. */
static bool answered(const struct mk_wdt_result *r, unsigned running, unsigned ms)
{
	return r->status == UDI_OK && r->flags == running && r->timeout_ms == ms &&
		r->boot_status == UDI_X_WDT_BOOT_UNKNOWN;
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
	return qt_check(qt_bound("udi_aspeed_wdt") == units && mk_wdt_units() == (int)units,
			"%u watchdogs and their clients are bound", units);
}

/* ---- every chip --------------------------------------------------------------- */

static void check_info(unsigned unit)
{
	struct mk_wdt_info i;

	qt_check(mk_wdt_info((int)unit, &i) && i.min_ms == 1 && i.max_ms == MAX_MS && i.step_ms == 1 &&
		 i.max_req == 8 && !i.flags && i.boot_status == UDI_X_WDT_BOOT_UNKNOWN &&
		 i.caps == (UDI_X_WDT_CAP_STOP | UDI_X_WDT_CAP_RESET_NOW | UDI_X_WDT_CAP_SET_TIMEOUT) &&
		 /* An AST2400 starts with its bus clock, whose rate the driver does not know. */
		 i.timeout_ms == (ast2400() ? 0 : reg(unit, RELOAD) / 1000),
		 "unit %u is stopped, %u to %u ms, %u ms set", unit, i.min_ms, i.max_ms, i.timeout_ms);
}

/* Requests to a timer that nobody has set up since the reset. */
static void first(unsigned unit)
{
	struct mk_wdt_result r;

	if (ast2400()) {
		r = ask(unit, UDI_X_WDT_START, 0);
		qt_check(answered(&r, 1, MAX_MS) && reg(unit, RELOAD) == MAX_MS * 1000,
			 "START without a timeout, when none is known, takes the longest");
		ask(unit, UDI_X_WDT_STOP, 0);
		set_reg(unit, CTRL, 0);		/* the bus clock again */
		r = ask(unit, UDI_X_WDT_GET_STATUS, 0);
		qt_check(answered(&r, 0, 0), "with the bus clock the timeout is not known");
	}
	r = ask(unit, UDI_X_WDT_SET_TIMEOUT, 4321);
	qt_run(5000000);
	qt_check(answered(&r, 0, 4321) && reg(unit, RELOAD) == 4321000 && reg(unit, CTRL) == clock_bit() && !expired(),
		 "SET_TIMEOUT before START selects the clock and starts nothing: control 0x%x", reg(unit, CTRL));
}

/* Each timer on its own, as the event does not say which one expired. */
static void timeouts(unsigned units)
{
	static const unsigned ms[] = { 1, 250, 1234, 2750 };
	struct mk_wdt_result r;
	uint64_t start;
	unsigned unit, other, others;

	for (unit = 0; unit < units; unit++) {
		start = qt_now();
		r = ask(unit, UDI_X_WDT_START, ms[unit]);
		for (other = others = 0; other < units; other++)
			others += other != unit && !(reg(other, CTRL) & ENABLE);
		qt_check(answered(&r, 1, ms[unit]) && reg(unit, RELOAD) == ms[unit] * 1000 &&
			 reg(unit, CTRL) == (CHIP | clock_bit() | RESET | ENABLE) && others == units - 1,
			 "START unit %u, %u ms: control 0x%x, reload %u, the others are stopped", unit, ms[unit],
			 reg(unit, CTRL), reg(unit, RELOAD));
		if (qt_fault("bus-clock"))
			set_reg(unit, CTRL, reg(unit, CTRL) & ~MHZ), set_reg(unit, 8, 0x4755);
		expires(start, ms[unit], "a timeout");
		r = ask(unit, UDI_X_WDT_STOP, 0);
		qt_check(answered(&r, 0, ms[unit]) && reg(unit, CTRL) == (CHIP | clock_bit() | RESET),
			 "STOP unit %u", unit);
	}
}

static void refusals(unsigned unit)
{
	uint32_t ctrl = reg(unit, CTRL), reload = reg(unit, RELOAD);

	qt_check(ask(unit, UDI_X_WDT_SET_TIMEOUT, 0).status == UDI_STAT_NOT_UNDERSTOOD &&
		 ask(unit, UDI_X_WDT_SET_TIMEOUT, MAX_MS + 1).status == UDI_STAT_NOT_UNDERSTOOD &&
		 ask(unit, UDI_X_WDT_START, MAX_MS + 1).status == UDI_STAT_NOT_UNDERSTOOD &&
		 ask(unit, UDI_X_WDT_START, ~0u).status == UDI_STAT_NOT_UNDERSTOOD &&
		 ask(unit, UDI_X_WDT_RESET_NOW + 1, 1).status == UDI_STAT_NOT_SUPPORTED &&
		 reg(unit, CTRL) == ctrl && reg(unit, RELOAD) == reload,
		 "zero, too long timeouts and an unknown operation are refused");
}

static void pings(unsigned unit)
{
	struct mk_wdt_result r = ask(unit, UDI_X_WDT_START, 2000);
	uint64_t start = qt_now();
	unsigned i, good = answered(&r, 1, 2000);

	for (i = 0; i < 4; i++) {
		qt_run(1500000);
		start = qt_now();
		if (qt_fault("no-ping"))
			continue;
		r = ask(unit, UDI_X_WDT_PING, 0);
		good += answered(&r, 1, 2000);
	}
	qt_check(good == 5 && !expired(), "pinged every 1.5 s, a watchdog of 2 s does not expire");
	expires(start, 2000, "after the last ping");
}

static void changes(unsigned unit)
{
	struct mk_wdt_result r;
	uint64_t start;

	ask(unit, UDI_X_WDT_START, 5000);
	qt_run(1000000);
	start = qt_now();
	r = ask(unit, UDI_X_WDT_SET_TIMEOUT, 700);
	qt_check(answered(&r, 1, 700), "SET_TIMEOUT while it counts");
	expires(start, 700, "the new timeout");

	ask(unit, UDI_X_WDT_START, 1000);
	qt_run(900000);
	r = ask(unit, UDI_X_WDT_STOP, 0);
	qt_run(3000000);
	qt_check(answered(&r, 0, 1000) && !expired(), "STOP: it does not expire");
	r = ask(unit, UDI_X_WDT_PING, 0);
	qt_run(3000000);
	qt_check(answered(&r, 0, 1000) && !expired(), "a ping does not start it");

	r = ask(unit, UDI_X_WDT_SET_TIMEOUT, 333);
	qt_check(answered(&r, 0, 333) && reg(unit, RELOAD) == 333000, "SET_TIMEOUT while it is stopped");
	start = qt_now();
	r = ask(unit, UDI_X_WDT_START, 0);
	qt_check(answered(&r, 1, 333), "START with the timeout in effect");
	expires(start, 333, "it");
	r = ask(unit, UDI_X_WDT_GET_STATUS, 0);
	qt_check(answered(&r, 1, 333), "GET_STATUS");

	ask(unit, UDI_X_WDT_STOP, 0);
	set_reg(unit, CTRL, reg(unit, CTRL) | SECOND);
	ask(unit, UDI_X_WDT_GET_STATUS, 0);
	start = qt_now();
	r = ask(unit, UDI_X_WDT_RESET_NOW, 0);
	qt_check(answered(&r, 1, 1) && !(reg(unit, CTRL) & SECOND), "RESET_NOW, not into the second flash");
	expires(start, 1, "RESET_NOW");
	ask(unit, UDI_X_WDT_STOP, 0);
}

static void suspends(unsigned unit)
{
	struct mk_wdt_result r;
	uint64_t start;
	bool early;

	ask(unit, UDI_X_WDT_START, 1500);
	qt_run(1000000);
	qt_check(mk_wdt_power((int)unit, 0) == UDI_OK && !(reg(unit, CTRL) & ENABLE), "SUSPEND stops it");
	mk_wdt_start((int)unit, 1, UDI_X_WDT_GET_STATUS, 0);
	qt_run(4000000);
	early = mk_wdt_done((int)unit, 1, &r);
	qt_check(!expired() && !early, "it does not expire, and a request waits");
	/* The chip may lose its registers. */
	set_reg(unit, CTRL, 0);
	set_reg(unit, RELOAD, 0x1234);
	start = qt_now();
	qt_check(mk_wdt_power((int)unit, 1) == UDI_OK && reg(unit, RELOAD) == 1500000 &&
		 QT_WAIT(mk_wdt_done((int)unit, 1, &r), 100) && answered(&r, 1, 1500),
		 "RESUME starts it again and answers");
	expires(start, 1500, "after RESUME");
	ask(unit, UDI_X_WDT_STOP, 0);
	qt_check(mk_wdt_power((int)unit, 0) == UDI_OK && mk_wdt_power((int)unit, 1) == UDI_OK &&
		 !(reg(unit, CTRL) & ENABLE), "a stopped one is not started by RESUME");
}

/* Suspended, the driver holds as many requests as it promised. */
static void unbinds(unsigned units)
{
	struct mk_wdt_result r;
	unsigned i, sent = 0, busy = 0, terminated = 0;
	uint64_t start;

	mk_wdt_power(0, 0);
	for (i = 0; i < MK_WDT_SLOTS; i++)
		sent += !mk_wdt_start(0, (int)i, UDI_X_WDT_START, 100);
	while (qt_poll())
		;
	for (i = 0; i < MK_WDT_SLOTS; i++)
		busy += mk_wdt_done(0, (int)i, &r) && r.status == UDI_STAT_BUSY;
	mk_wdt_keep((int)units - 1, 1);
	start = qt_now();
	ask(units - 1, UDI_X_WDT_START, 3000);
	qt_unbind("udi_aspeed_wdt");
	for (i = 0; i < MK_WDT_SLOTS; i++)
		terminated += mk_wdt_done(0, (int)i, &r) && r.status == UDI_STAT_TERMINATED;
	qt_check(sent == MK_WDT_SLOTS && busy == MK_WDT_SLOTS - 8 && terminated == 8 && !(reg(0, CTRL) & ENABLE),
		 "unbind while suspended: %u requests are terminated, %u were too many", terminated, busy);
	expires(start, 3000, "left running at unbind");
}

static void run(unsigned units)
{
	unsigned unit;

	if (!bound(units))
		return;
	no_reset();
	for (unit = 0; unit < units; unit++)
		check_info(unit);
	first(0);
	timeouts(units);
	refusals(0);
	pings(0);
	changes(units - 1);
	suspends(1);
	unbinds(units);
}
static void run2(void) { run(2); }
static void run3(void) { run(3); }
static void run4(void) { run(4); }

/* ---- the longest timeout ----------------------------------------------------- */

static void run_long(void)
{
	struct mk_wdt_result r;
	uint64_t start;

	if (!bound(1))
		return;
	no_reset();
	start = qt_now();
	r = ask(0, UDI_X_WDT_START, MAX_MS);
	qt_check(answered(&r, 1, MAX_MS) && reg(0, RELOAD) == 4294967000u, "START, %u ms", MAX_MS);
	if (qt_fault("short"))
		set_reg(0, RELOAD, 294967000), set_reg(0, 8, 0x4755);
	expires(start, MAX_MS, "the longest timeout");
}

/* ---- a watchdog that the firmware has started ----------------------------------- */

#define FIRMWARE	(ENABLE | RESET | EXT | SECOND)		/* counts QEMU's bus clock, 24 MHz */

static void firmware(void)
{
	set_reg(0, RELOAD, 24000000 * 3);
	set_reg(0, CTRL, qt_fault("stopped") ? 0 : FIRMWARE);
	/* This one resets nothing: the driver's START must change that. */
	set_reg(1, RELOAD, 5000000);
	set_reg(1, CTRL, ENABLE | MHZ);
}

static void run_firmware(void)
{
	struct mk_wdt_result r;
	struct mk_wdt_info i;
	uint64_t start;

	if (!bound(2))
		return;
	no_reset();
	qt_check(mk_wdt_info(0, &i) && i.flags == UDI_X_WDT_F_RUNNING && i.timeout_ms == 0 && reg(0, CTRL) == FIRMWARE &&
		 reg(0, RELOAD) == 72000000, "bind leaves a running watchdog alone, its timeout is not known");
	qt_check(mk_wdt_info(1, &i) && i.flags == UDI_X_WDT_F_RUNNING && i.timeout_ms == 5000 &&
		 reg(1, CTRL) == (ENABLE | MHZ), "nor does it touch one with the 1 MHz clock, of %u ms", i.timeout_ms);
	r = ask(1, UDI_X_WDT_STOP, 0);
	qt_check(answered(&r, 0, 5000), "which can be stopped");
	r = ask(1, UDI_X_WDT_START, 0);
	qt_check(answered(&r, 1, 5000) && reg(1, CTRL) == (CHIP | MHZ | RESET | ENABLE), "and started, to reset the chip");
	ask(1, UDI_X_WDT_STOP, 0);

	qt_run(2000000);
	start = qt_now();
	r = ask(0, UDI_X_WDT_PING, 0);
	qt_check(answered(&r, 1, 0), "it can be pinged");
	expires(start, 3000, "after the ping");
	mk_wdt_power(0, 0);
	qt_run(5000000);
	start = qt_now();
	mk_wdt_power(0, 1);
	qt_check(!expired() && reg(0, CTRL) == FIRMWARE, "RESUME restores the firmware's clock");
	expires(start, 3000, "after RESUME");

	start = qt_now();
	r = ask(0, UDI_X_WDT_SET_TIMEOUT, 800);
	qt_check(answered(&r, 1, 800) && reg(0, CTRL) == (FIRMWARE | MHZ),
		 "SET_TIMEOUT changes the clock and keeps the reset mode, pin and flash");
	expires(start, 800, "the driver's timeout");
}

/* ---- a real reset -------------------------------------------------------------------- */

static void run_reset(void)
{
	struct mk_wdt_info i;
	uint64_t start;

	if (!bound(3))
		return;
	qt_qmp("{\"execute\": \"set-action\", \"arguments\": {\"watchdog\": \"%s\"}}", qt_fault("no-reset") ? "none" : "reset");
	mk_wdt_keep(1, 1);
	start = qt_now();
	ask(1, UDI_X_WDT_START, 400);
	qt_unbind("udi_aspeed_wdt");
	qt_check(reg(1, CTRL) & ENABLE, "the client leaves without STOP");
	expires(start, 400, "the watchdog");
	qt_check(QT_WAIT(qt_qmp_event("RESET"), 100) && reg(1, CTRL) == MHZ && reg(1, RELOAD) == 0x014fb180,
		 "the machine is reset: control 0x%x, reload 0x%x", reg(1, CTRL), reg(1, RELOAD));
	qt_rescan();
	qt_check(qt_bound("udi_aspeed_wdt") == 3 && mk_wdt_info(1, &i) && !i.flags, "the driver binds again to stopped watchdogs");
}

/* ---- hardware that fails ------------------------------------------------------------------ */

static void inject(unsigned offset, uint32_t value)
{
	if (!qt_fault("healthy"))
		qt_inject("wdt1", 0, offset, value, 1);
}

static void run_broken(void)
{
	struct mk_wdt_result r;

	if (!bound(1))
		return;
	no_reset();
	inject(CTRL, 0);
	r = ask(0, UDI_X_WDT_START, 60000);
	qt_check(r.status == UDI_STAT_HW_PROBLEM && !r.flags, "START: the enable bit does not take");
	inject(RELOAD, 1234);
	r = ask(0, UDI_X_WDT_START, 60000);
	qt_check(r.status == UDI_STAT_HW_PROBLEM && r.flags == 1 && r.timeout_ms == 1, "START: the timeout does not take");
	inject(CTRL, CHIP | RESET | ENABLE);
	r = ask(0, UDI_X_WDT_STOP, 0);
	qt_check(r.status == UDI_STAT_HW_PROBLEM && r.flags == 1, "STOP: it still counts");
	r = ask(0, UDI_X_WDT_STOP, 0);
	qt_check(answered(&r, 0, 60000), "STOP again works");
	inject(RELOAD, 1234);
	r = ask(0, UDI_X_WDT_SET_TIMEOUT, 100);
	qt_check(r.status == UDI_STAT_HW_PROBLEM, "SET_TIMEOUT: the timeout does not take");

	ask(0, UDI_X_WDT_START, 1000);
	inject(CTRL, CHIP | RESET | ENABLE);
	qt_check(mk_wdt_power(0, 0) == UDI_STAT_HW_PROBLEM, "SUSPEND fails if it still counts");
	r = ask(0, UDI_X_WDT_STOP, 0);
	qt_check(answered(&r, 0, 1000), "and requests are answered");

	/* With the memory controller held in reset, the model's watchdog
	 * switches itself off instead of resetting. */
	ask(0, UDI_X_WDT_START, 100);
	qt_write(0x1e6e2000, 4, QT_LITTLE, 0x1688a8a8);		/* unlock */
	qt_write(0x1e6e2040, 4, QT_LITTLE, 1);
	qt_run(200000);
	r = ask(0, UDI_X_WDT_PING, 0);
	qt_check(!expired() && answered(&r, 0, 100), "the driver sees that it has gone off");

	qt_unbind("udi_aspeed_wdt");
	inject(CTRL, 0xffffffff);
	qt_rescan();
	qt_check(!qt_bound("udi_aspeed_wdt") && !mk_wdt_units(), "nothing answers: there is no watchdog");
	qt_rescan();
	bound(1);
}

#define STEP	5000

const struct qt_case qt_cases[] = {
	{ .name = "ast2400", .max_step_us = STEP, .board = &palmetto, .devices = QT_DEVICES(&g4[0], &g4[1]), .run = run2 },
	{ .name = "ast2500", .max_step_us = STEP, .board = &ast2500_evb, .devices = QT_DEVICES(&g5[0], &g5[1], &g5[2]), .run = run3 },
	{ .name = "ast2600", .max_step_us = STEP, .board = &ast2600_evb, .devices = QT_DEVICES(&g6[0], &g6[1], &g6[2], &g6[3]), .run = run4 },
	{ .name = "ast1030", .max_step_us = STEP, .board = &ast1030_evb, .devices = QT_DEVICES(&g10[0], &g10[1], &g10[2], &g10[3]), .run = run4 },
	{ .name = "long", .max_step_us = 1000000, .board = &ast2600_evb, .devices = QT_DEVICES(&g6[0]), .run = run_long },
	{ .name = "firmware", .max_step_us = STEP, .board = &(const struct qt_board){ .name = "palmetto-bmc", .qemu = "arm",
	  .machine = "palmetto-bmc", .setup = firmware }, .devices = QT_DEVICES(&g4[0], &g4[1]), .run = run_firmware },
	{ .name = "reset", .max_step_us = STEP, .board = &ast2500_evb, .devices = QT_DEVICES(&g5[0], &g5[1], &g5[2]), .run = run_reset,
	  .guest_errors = "the model of the AST2500's timers complains about its own reset" },
	{ .name = "broken", .max_step_us = STEP, .board = &ast2600_evb, .devices = QT_DEVICES(&g6[0]), .run = run_broken },
	{0}
};
