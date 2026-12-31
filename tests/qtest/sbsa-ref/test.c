/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_sbsa_gwdt against the Generic Watchdog of QEMU's sbsa-ref machine. The
 * model counts in virtual time, so the test sees when it expires. It reads the
 * registers and the interrupt line past the driver. */
#include <udi.h>
#define UDI_X_WDT_VERSION 0x091
#include <udi_x_wdt.h>
#include <stdio.h>
#include <string.h>
#include "qtest.h"
#include "mk_wdt.h"

#define REFRESH	0x50010000u
#define CONTROL	0x50011000u
#define WCS	0x00
#define WOR	0x08
#define WORU	0x0c
#define IIDR	0xfcc

/* Bits of WCS */
#define EN	1u
#define WS0	2u
#define WS1	4u

#define HZ	62500000u	/* of the machine's system counter */
#define ALL_CAPS (UDI_X_WDT_CAP_STOP | UDI_X_WDT_CAP_RESET_NOW | UDI_X_WDT_CAP_SET_TIMEOUT)

/* ---- the board ------------------------------------------------------------- */

/* The order of the device tree binding, not that of the addresses. */
#define FRAMES	.regs = { { .base = CONTROL, .size = 0x1000, .widths = 4 }, { .base = REFRESH, .size = 0x1000, .widths = 4 } }
#define GWDT(hz) { .name = "watchdog", .compatible = { "arm,sbsa-gwdt" }, FRAMES, .irqs = { QT_LINE(16) }, \
	.attrs = { QT_U32("plat_clock_frequency", (hz)) } }

static const struct qt_device gwdt = GWDT(HZ);
/* The model counts at 62.5 MHz all the same, so everything takes 16 times as long. */
static const struct qt_device gwdt_ghz = GWDT(1000000000u);
static const struct qt_device no_clock = { .name = "no-clock", .compatible = { "arm,sbsa-gwdt" }, FRAMES };
static const struct qt_device slow_clock = { .name = "slow-clock", .compatible = { "arm,sbsa-gwdt" }, FRAMES,
	.attrs = { QT_U32("plat_clock_frequency", 1999) } };
static const struct qt_device fast_clock = { .name = "fast-clock", .compatible = { "arm,sbsa-gwdt" }, FRAMES,
	.attrs = { QT_U32("plat_clock_frequency", 0x80000000u) } };
static const struct qt_device no_refresh = { .name = "no-refresh", .compatible = { "arm,sbsa-gwdt" },
	.regs = { { .base = CONTROL, .size = 0x1000, .widths = 4 } }, .attrs = { QT_U32("plat_clock_frequency", HZ) } };

/* The slowest rate, one that divides nothing evenly, and the fastest. */
static const struct qt_device gwdt_slowest = { .name = "slowest", .compatible = { "arm,sbsa-gwdt" }, FRAMES,
	.attrs = { QT_U32("plat_clock_frequency", 2000) } };
static const struct qt_device gwdt_odd = { .name = "odd", .compatible = { "arm,sbsa-gwdt" }, FRAMES,
	.attrs = { QT_U32("plat_clock_frequency", 24000001) } };
static const struct qt_device gwdt_fastest = { .name = "fastest", .compatible = { "arm,sbsa-gwdt" }, FRAMES,
	.attrs = { QT_U32("plat_clock_frequency", 0x7fffffff) } };

#define BOARD(id, ...) static const struct qt_board id = { .name = "sbsa-ref", .qemu = "aarch64", \
	.machine = "sbsa-ref", .intercept = { .path = "/machine/unattached/device[4]" }, __VA_ARGS__ }
/* Only the enable bit has a defined state after a power-on. */
static void leftover(void) { qt_write(CONTROL + WOR, 4, QT_LITTLE, 1); }
BOARD(sbsa_ref, .setup = NULL);
BOARD(sbsa_ref_leftover, .setup = leftover);

/* ---- helpers --------------------------------------------------------------- */

static uint32_t reg(unsigned offset) { return (uint32_t)qt_read(CONTROL + offset, 4, QT_LITTLE); }
static void set_reg(unsigned offset, uint32_t value) { qt_write(CONTROL + offset, 4, QT_LITTLE, value); }
static uint64_t offset(void) { return (uint64_t)reg(WORU) << 32 | reg(WOR); }
static bool ws0(void) { return qt_line_level(16); }

/* What a chip needs for a timeout: half of it, in ticks, rounded up. */
static uint64_t ticks(unsigned ms, unsigned hz) { return ((uint64_t)ms * hz + 1999) / 2000; }

static struct mk_wdt_result ask(unsigned op, unsigned ms)
{
	struct mk_wdt_result r;

	mk_wdt(0, op, ms, &r);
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

static bool in_time(uint64_t since, uint64_t want_us, bool fired, const char *what)
{
	/* The clock moves in steps that start small and grow. */
	uint64_t step = want_us < qt_case->max_step_us ? want_us : qt_case->max_step_us;
	uint64_t us = (qt_now() - since) / 1000;

	return qt_check(fired && us >= want_us && us <= want_us + step + 300, "%s after %llu us of %llu",
			fired ? what : "NOTHING", (unsigned long long)us, (unsigned long long)want_us);
}

/* Both signals come in time, not before it. */
static void expires(uint64_t since, uint64_t us, const char *what)
{
	bool fired;

	qt_log("%s", what);
	fired = QT_WAIT(ws0(), us / 1000 + 1000);
	in_time(since, us / 2, fired && !(reg(WCS) & WS1), "the warning");
	fired = QT_WAIT(expired(), us / 1000 + 1000);
	in_time(since, us, fired, "the expiry");
	qt_run(1000000);	/* QEMU keeps an event back that comes less than a second after the last */
}

static bool bound(void)
{
	return qt_check(qt_bound("udi_sbsa_gwdt") == 1 && mk_wdt_units() == 1, "the watchdog and its client are bound");
}

/* ---- everything a client asks --------------------------------------------------- */

static void timeouts(void)
{
	static const unsigned ms[] = { 1, 3, 250, 1234, 10000 };
	struct mk_wdt_result r;
	uint64_t start;
	unsigned i;

	for (i = 0; i < sizeof ms / sizeof ms[0]; i++) {
		start = qt_now();
		r = ask(UDI_X_WDT_START, ms[i]);
		qt_check(answered(&r, 1, ms[i]) && offset() == ticks(ms[i], HZ) && reg(WCS) == EN,
			 "START, %u ms: offset %llu", ms[i], (unsigned long long)offset());
		expires(start, ms[i] * 1000ull, "a timeout");
		r = ask(UDI_X_WDT_GET_STATUS, 0);
		qt_check(answered(&r, 0, ms[i]) && reg(WCS) == (EN | WS0 | WS1), "GET_STATUS: it does not count any more");
		r = ask(UDI_X_WDT_STOP, 0);
		qt_check(answered(&r, 0, ms[i]) && !reg(WCS) && !ws0(), "STOP");
	}
}

static void refusals(void)
{
	uint64_t was = offset();

	qt_check(ask(UDI_X_WDT_SET_TIMEOUT, 0).status == UDI_STAT_NOT_UNDERSTOOD &&
		 ask(UDI_X_WDT_RESET_NOW + 1, 1).status == UDI_STAT_NOT_SUPPORTED && !reg(WCS) && offset() == was,
		 "a timeout of zero and an unknown operation are refused");
}

static void pings(void)
{
	struct mk_wdt_result r = ask(UDI_X_WDT_START, 2000);
	uint64_t start = qt_now();
	unsigned i, good = answered(&r, 1, 2000), warned = 0;

	/* 1.5 s is after the warning, 0.5 s is before it. */
	for (i = 0; i < 6; i++) {
		qt_run(i & 1 ? 500000 : 1500000);
		warned += (reg(WCS) & (WS0 | WS1)) == WS0;
		start = qt_now();
		if (qt_fault("no-ping"))
			continue;
		r = ask(UDI_X_WDT_PING, 0);
		good += answered(&r, 1, 2000) && reg(WCS) == EN;
	}
	qt_check(good == 7 && warned == 3 && !expired(), "pinged before and after the warning, a watchdog of 2 s does not expire");
	/* This model's refresh register leaves the interrupt line up. A chip takes it down. */
	in_time(start, 2000000, QT_WAIT(expired(), 4000), "without pings it expires");
	qt_run(1000000);
	start = qt_now();
	r = ask(UDI_X_WDT_PING, 0);
	qt_check(answered(&r, 1, 2000), "a ping that comes too late starts it again");
	in_time(start, 2000000, QT_WAIT(expired(), 4000), "then it expires");
	qt_run(1000000);
}

static void changes(void)
{
	struct mk_wdt_result r;
	uint64_t start;

	ask(UDI_X_WDT_START, 5000);
	qt_run(1000000);
	start = qt_now();
	r = ask(UDI_X_WDT_SET_TIMEOUT, 700);
	qt_check(answered(&r, 1, 700), "SET_TIMEOUT while it counts");
	expires(start, 700000, "the new timeout");

	ask(UDI_X_WDT_START, 1000);
	qt_run(900000);
	r = ask(UDI_X_WDT_STOP, 0);
	qt_run(3000000);
	qt_check(answered(&r, 0, 1000) && !expired() && !ws0(), "STOP: it does not expire");
	r = ask(UDI_X_WDT_PING, 0);
	qt_run(3000000);
	qt_check(answered(&r, 0, 1000) && !expired(), "a ping does not start it");

	r = ask(UDI_X_WDT_SET_TIMEOUT, 333);
	qt_run(3000000);
	qt_check(answered(&r, 0, 333) && offset() == ticks(333, HZ) && !expired(), "SET_TIMEOUT while it is stopped");
	start = qt_now();
	r = ask(UDI_X_WDT_START, 0);
	qt_check(answered(&r, 1, 333), "START with the timeout in effect");
	expires(start, 333000, "the timeout that was set");
	ask(UDI_X_WDT_START, 444);
	r = ask(UDI_X_WDT_GET_STATUS, 0);
	qt_check(answered(&r, 1, 444), "GET_STATUS while it counts");

	start = qt_now();
	r = ask(UDI_X_WDT_RESET_NOW, 0);
	qt_check(answered(&r, 1, 1), "RESET_NOW");
	expires(start, 1000, "RESET_NOW");
	ask(UDI_X_WDT_STOP, 0);
}

static void suspends(void)
{
	struct mk_wdt_result r;
	uint64_t start;
	bool early;

	ask(UDI_X_WDT_START, 1500);
	qt_run(1000000);
	qt_check(mk_wdt_power(0, 0) == UDI_OK && !reg(WCS), "SUSPEND stops it");
	mk_wdt_start(0, 1, UDI_X_WDT_GET_STATUS, 0);
	qt_run(4000000);
	early = mk_wdt_done(0, 1, &r);
	qt_check(!expired() && !early, "it does not expire, and a request waits");
	/* The chip may lose its registers. */
	set_reg(WOR, 0x1234);
	set_reg(WORU, 0x56);
	start = qt_now();
	qt_check(mk_wdt_power(0, 1) == UDI_OK && offset() == ticks(1500, HZ) &&
		 QT_WAIT(mk_wdt_done(0, 1, &r), 100) && answered(&r, 1, 1500), "RESUME starts it again and answers");
	expires(start, 1500000, "after RESUME");
	ask(UDI_X_WDT_STOP, 0);
	qt_check(mk_wdt_power(0, 0) == UDI_OK && mk_wdt_power(0, 1) == UDI_OK && !reg(WCS),
		 "a stopped one is not started by RESUME");
}

/* Suspended, the driver holds as many requests as it promised. */
static void unbinds(void)
{
	struct mk_wdt_result r;
	unsigned i, sent = 0, busy = 0, terminated = 0;

	ask(UDI_X_WDT_START, 3000);
	mk_wdt_keep(0, 1);
	mk_wdt_power(0, 0);
	for (i = 0; i < MK_WDT_SLOTS; i++)
		sent += !mk_wdt_start(0, (int)i, UDI_X_WDT_START, 100);
	while (qt_poll())
		;
	for (i = 0; i < MK_WDT_SLOTS; i++)
		busy += mk_wdt_done(0, (int)i, &r) && r.status == UDI_STAT_BUSY;
	qt_unbind("udi_sbsa_gwdt");
	for (i = 0; i < MK_WDT_SLOTS; i++)
		terminated += mk_wdt_done(0, (int)i, &r) && r.status == UDI_STAT_TERMINATED;
	qt_run(4000000);
	qt_check(sent == MK_WDT_SLOTS && busy == MK_WDT_SLOTS - 8 && terminated == 8 && !reg(WCS) && !expired(),
		 "unbind while suspended: %u requests are terminated, %u were too many", terminated, busy);
}

static void run_requests(void)
{
	struct mk_wdt_info i;
	struct mk_wdt_result r;

	if (!bound())
		return;
	no_reset();
	qt_check(mk_wdt_info(0, &i) && i.min_ms == 1 && i.max_ms == ~0u && i.step_ms == 1 && i.max_req == 8 &&
		 !i.flags && i.boot_status == UDI_X_WDT_BOOT_UNKNOWN && i.caps == ALL_CAPS && i.timeout_ms == 0,
		 "it is stopped, %u to %u ms, none set", i.min_ms, i.max_ms);
	qt_check(offset() == 1, "the offset register holds one tick from before");
	r = ask(UDI_X_WDT_PING, 0);
	qt_check(answered(&r, 0, 0), "which is no timeout");
	qt_check(mk_wdt_power(0, 0) == UDI_OK && mk_wdt_power(0, 1) == UDI_OK, "SUSPEND and RESUME");
	r = ask(UDI_X_WDT_STOP, 0);
	qt_check(answered(&r, 0, 0), "nor after them");
	r = ask(UDI_X_WDT_START, 0);
	qt_check(answered(&r, 1, 60000), "START without a timeout, when none is set, takes a minute");
	ask(UDI_X_WDT_STOP, 0);
	timeouts();
	refusals();
	pings();
	changes();
	suspends();
	unbinds();
	qt_check(!qt_interrupts(NULL), "the driver took no interrupt");
}

/* ---- the longest timeout ----------------------------------------------------- */

static void run_long(void)
{
	struct mk_wdt_result r;
	uint64_t start;

	if (!bound())
		return;
	no_reset();
	start = qt_now();
	r = ask(UDI_X_WDT_START, ~0u);
	qt_check(answered(&r, 1, ~0u) && offset() == ticks(~0u, HZ), "START, %u ms: offset 0x%llx", ~0u,
		 (unsigned long long)offset());
	if (qt_fault("short"))
		set_reg(WORU, 0);
	expires(start, 4294967295000ull, "the longest timeout, 49.7 days");
}

/* ---- other chips: a faster counter, and an offset of 32 bits --------------------- */

static void run_revision0(void)
{
	struct mk_wdt_info i;
	struct mk_wdt_result r;
	uint64_t start;

	if (!bound())
		return;
	no_reset();
	qt_check(mk_wdt_info(0, &i) && i.max_ms == 562949953u, "revision 1 at 1 GHz: up to %u ms", i.max_ms);
	r = ask(UDI_X_WDT_START, i.max_ms);
	qt_check(answered(&r, 1, i.max_ms) && offset() == ticks(i.max_ms, 1000000000), "which it takes: offset 0x%llx",
		 (unsigned long long)offset());
	qt_check(ask(UDI_X_WDT_START, i.max_ms + 1).status == UDI_STAT_NOT_UNDERSTOOD &&
		 ask(UDI_X_WDT_SET_TIMEOUT, ~0u).status == UDI_STAT_NOT_UNDERSTOOD && offset() == ticks(i.max_ms, 1000000000),
		 "but not more");
	start = qt_now();
	r = ask(UDI_X_WDT_START, 999);
	qt_check(answered(&r, 1, 999) && offset() == 499500000, "999 ms are 499500000 ticks twice");
	expires(start, 999000 * 16, "at a sixteenth of the rate");
	qt_unbind("udi_sbsa_gwdt");

	/* The register of the upper half is reserved in revision 0. */
	set_reg(WCS, 0);
	set_reg(WOR, 0);
	set_reg(WORU, 0x1234);
	if (!qt_fault("revision-1"))
		qt_inject("watchdog", 0, IIDR, 0x43b, 1);
	qt_rescan();
	if (!bound())
		return;
	qt_check(mk_wdt_info(0, &i) && i.max_ms == 8589 && i.timeout_ms == 0, "revision 0 at 1 GHz: up to %u ms", i.max_ms);
	r = ask(UDI_X_WDT_START, 0);
	qt_check(answered(&r, 1, 8589) && reg(WOR) == 4294500000u && reg(WORU) == 0x1234,
		 "START without a timeout takes the longest, and leaves the reserved register alone");
	r = ask(UDI_X_WDT_STOP, 0);
	qt_check(answered(&r, 0, 8589), "STOP");
	r = ask(UDI_X_WDT_SET_TIMEOUT, 100);
	qt_check(answered(&r, 0, 100) && reg(WORU) == 0x1234, "SET_TIMEOUT");
	set_reg(WORU, 0);
	start = qt_now();
	r = ask(UDI_X_WDT_START, 0);
	qt_check(answered(&r, 1, 100), "START");
	expires(start, 100000 * 16, "revision 0");
	qt_check(ask(UDI_X_WDT_START, 8590).status == UDI_STAT_NOT_UNDERSTOOD, "8590 ms are too long");
}

/* ---- the rates of other system counters --------------------------------------------- */

/* The offset is the smallest one that is not too short, and gives the timeout again. */
static void rate(unsigned hz)
{
	static const unsigned some[] = { 1, 2, 3, 7, 999, 1001, 65537, 12345679 };
	uint64_t most = (((uint64_t)1 << 48) - 1) * 2000 / hz;
	struct mk_wdt_info i;
	struct mk_wdt_result r;
	unsigned n, ms, good = 0;

	if (most > ~0u)
		most = ~0u;
	if (!qt_check(mk_wdt_units() == 1 && mk_wdt_info(0, &i) && i.max_ms == most, "at %u Hz: up to %llu ms", hz,
		      (unsigned long long)most))
		return;
	for (n = 0; n <= sizeof some / sizeof some[0]; n++) {
		ms = n < sizeof some / sizeof some[0] ? some[n] : i.max_ms;
		r = ask(UDI_X_WDT_SET_TIMEOUT, ms);
		if (qt_fault("one-tick"))
			set_reg(WOR, reg(WOR) - 1);
		if (answered(&r, 0, ms) && offset() == ticks(ms, hz))
			good++;
		else
			qt_log("%u ms: status %u, %u ms, offset %llu of %llu", ms, r.status, r.timeout_ms,
			       (unsigned long long)offset(), (unsigned long long)ticks(ms, hz));
	}
	qt_check(good == n, "%u of %u offsets are exact", good, n);
}

static void run_slowest(void) { rate(2000); }
static void run_odd(void) { rate(24000001); }
static void run_fastest(void) { rate(0x7fffffff); }

/* ---- the order of the writes ---------------------------------------------------- */

static const char *writes(void)
{
	static char text[512], log[65536];
	static long seen;		/* bytes of the log that were read */
	unsigned address, value, n = 0;
	const char *at;
	size_t size;
	FILE *f;

	text[0] = 0;
	qt_qemu_finish();
	f = fopen(qt_path("guest-errors.log"), "r");
	if (!f || fseek(f, seen, SEEK_SET))
		qt_fatal("no trace");
	size = fread(log, 1, sizeof log - 1, f);
	fclose(f);
	log[size] = 0;
	seen += (long)size;
	for (at = log; (at = strstr(at, "memory_region_ops_write")); at++)
		if (sscanf(at, "memory_region_ops_write cpu %*d mr %*s addr 0x%x value 0x%x", &address, &value) == 2 &&
		    address >= REFRESH && address < CONTROL + 0x1000 && n < sizeof text - 16)
			n += (unsigned)snprintf(text + n, sizeof text - n, "%s%s%x:%x", n ? " " : "",
						address < CONTROL ? "refresh+" : "", address & 0xfff, value);
	return text;
}

static void wrote(const char *want, const char *what)
{
	const char *got = writes();

	qt_check(!strcmp(got, want), "%s: %s", what, got);
}

/* Each write starts a count. The first one of 137439 ms has the lower half
 * 0x5ae, 23 us, so the upper half must not be 0 when that is written. */
static void run_writes(void)
{
	if (!bound())
		return;
	wrote("", "bind writes nothing");
	ask(UDI_X_WDT_START, 100);
	wrote("c:ffff 8:2faf08 c:0 0:1", "START");
	if (qt_fault("extra-write"))
		set_reg(WOR, 0x2faf08);
	ask(UDI_X_WDT_SET_TIMEOUT, 137439);
	wrote("c:ffff 8:5ae c:1 0:1", "SET_TIMEOUT while it counts");
	ask(UDI_X_WDT_PING, 0);
	wrote("refresh+0:0", "PING");
	ask(UDI_X_WDT_GET_STATUS, 0);
	wrote("", "GET_STATUS");
	ask(UDI_X_WDT_STOP, 0);
	wrote("0:0", "STOP");
	ask(UDI_X_WDT_SET_TIMEOUT, 100);
	wrote("0:0 8:2faf08 c:0", "SET_TIMEOUT while it is stopped");
}

/* ---- a watchdog that is in use, or has expired, at bind ------------------------------ */

static void firmware(void)
{
	set_reg(WOR, 3 * HZ / 2);
	set_reg(WCS, qt_fault("stopped") ? 0 : EN);
}
BOARD(sbsa_ref_firmware, .setup = firmware);

static void run_firmware(void)
{
	struct mk_wdt_info i;
	struct mk_wdt_result r;
	uint64_t start;

	if (!bound())
		return;
	no_reset();
	qt_check(mk_wdt_info(0, &i) && i.flags == UDI_X_WDT_F_RUNNING && i.timeout_ms == 3000 && reg(WCS) == EN,
		 "bind leaves a running watchdog of %u ms alone", i.timeout_ms);
	qt_run(2000000);
	start = qt_now();
	r = ask(UDI_X_WDT_PING, 0);
	qt_check(answered(&r, 1, 3000), "it can be pinged");
	in_time(start, 3000000, QT_WAIT(expired(), 5000), "then it expires");

	/* A chip's watchdog keeps its state through the reset that it causes, and
	 * the model does so without a reset. So the next bind finds what a driver
	 * finds after the reset. */
	mk_wdt_keep(0, 1);
	qt_unbind("udi_sbsa_gwdt");
	qt_check(reg(WCS) == (EN | WS0 | WS1), "the client leaves without STOP");
	qt_rescan();
	if (!bound())
		return;
	qt_check(mk_wdt_info(0, &i) && !i.flags && i.boot_status == UDI_X_WDT_BOOT_WATCHDOG &&
		 i.caps == (ALL_CAPS | UDI_X_WDT_CAP_BOOT_STATUS) && i.timeout_ms == 3000, "the watchdog has reset the system");
	r = ask(UDI_X_WDT_SET_TIMEOUT, 500);
	qt_run(2000000);
	qt_check(r.status == UDI_OK && !r.flags && r.boot_status == UDI_X_WDT_BOOT_WATCHDOG && !expired() && !reg(WCS),
		 "SET_TIMEOUT does not start it");
	start = qt_now();
	r = ask(UDI_X_WDT_START, 0);
	qt_check(r.status == UDI_OK && r.flags == 1 && r.timeout_ms == 500, "START does");
	expires(start, 500000, "after START");

	/* An offset of less than a millisecond is not one of 0. */
	set_reg(WOR, 1);
	r = ask(UDI_X_WDT_STOP, 0);
	qt_check(r.timeout_ms == 1, "one tick counts as 1 ms");
}

/* ---- a real reset -------------------------------------------------------------------- */

static void run_reset(void)
{
	struct mk_wdt_info i;
	uint64_t start;

	if (!bound())
		return;
	qt_qmp("{\"execute\": \"set-action\", \"arguments\": {\"watchdog\": \"%s\"}}", qt_fault("no-reset") ? "none" : "reset");
	mk_wdt_keep(0, 1);
	start = qt_now();
	ask(UDI_X_WDT_START, 400);
	qt_unbind("udi_sbsa_gwdt");
	qt_check(reg(WCS) == EN, "the client leaves without STOP");
	in_time(start, 400000, QT_WAIT(expired(), 1000), "the watchdog expires");
	qt_check(QT_WAIT(qt_qmp_event("RESET"), 100) && !reg(WCS) && !offset(), "the machine is reset");
	qt_rescan();
	qt_check(bound() && mk_wdt_info(0, &i) && !i.flags && !i.timeout_ms, "the driver binds again to a stopped watchdog");
}

/* ---- hardware that fails ------------------------------------------------------------------ */

static void inject(unsigned at, uint32_t value)
{
	if (!qt_fault("healthy"))
		qt_inject("watchdog", 0, at, value, 1);
}

static void run_broken(void)
{
	struct mk_wdt_result r;

	if (!bound())
		return;
	no_reset();
	inject(WCS, 0);
	r = ask(UDI_X_WDT_START, 60000);
	qt_check(r.status == UDI_STAT_HW_PROBLEM && !r.flags, "START: the enable bit does not take");
	inject(WOR, 31250);
	r = ask(UDI_X_WDT_START, 60000);
	qt_check(r.status == UDI_STAT_HW_PROBLEM && r.flags == 1 && r.timeout_ms == 1, "START: the lower half does not take");
	inject(WORU, 1);
	r = ask(UDI_X_WDT_RESET_NOW, 0);
	qt_check(r.status == UDI_STAT_HW_PROBLEM && r.timeout_ms > 100000, "RESET_NOW: the upper half does not take");
	ask(UDI_X_WDT_START, 60000);
	inject(WCS, EN);
	r = ask(UDI_X_WDT_STOP, 0);
	qt_check(r.status == UDI_STAT_HW_PROBLEM && r.flags == 1, "STOP: it still counts");
	r = ask(UDI_X_WDT_STOP, 0);
	qt_check(answered(&r, 0, 60000), "STOP again works");
	inject(WOR, 1234);
	r = ask(UDI_X_WDT_SET_TIMEOUT, 100);
	qt_check(r.status == UDI_STAT_HW_PROBLEM, "SET_TIMEOUT: the offset does not take");

	ask(UDI_X_WDT_START, 1000);
	inject(WCS, EN);
	qt_check(mk_wdt_power(0, 0) == UDI_STAT_HW_PROBLEM, "SUSPEND fails if it still counts");
	r = ask(UDI_X_WDT_STOP, 0);
	qt_check(answered(&r, 0, 1000), "and requests are answered");
	/* Something else, such as the firmware, turns it off. */
	ask(UDI_X_WDT_START, 1000);
	set_reg(WCS, 0);
	r = ask(UDI_X_WDT_PING, 0);
	qt_check(answered(&r, 0, 1000), "a ping tells that it was turned off");
	/* What reads as ones is no state. */
	ask(UDI_X_WDT_START, 1000);
	inject(WCS, 0xffffffff);
	r = ask(UDI_X_WDT_PING, 0);
	qt_check(r.status == UDI_STAT_HW_PROBLEM && r.flags == 1 && r.timeout_ms == 1000, "PING: nothing answers");
	r = ask(UDI_X_WDT_GET_STATUS, 0);
	qt_check(answered(&r, 1, 1000), "then it answers again");

	qt_unbind("udi_sbsa_gwdt");
	inject(IIDR, 0xffffffff);
	qt_rescan();
	qt_check(!qt_bound("udi_sbsa_gwdt") && !mk_wdt_units(), "nothing answers: there is no watchdog");
	inject(WCS, 0xffffffff);
	qt_rescan();
	qt_check(!qt_bound("udi_sbsa_gwdt") && !mk_wdt_units(), "nor if it stops to answer during the bind");
	qt_rescan();
	bound();
}

static void run_lacking(void)
{
	/* The complete one shows that the driver looked at them. */
	qt_check(qt_bound("udi_sbsa_gwdt") == 1 && mk_wdt_units() == 1,
		 "of five, only the one with a possible rate and a refresh frame binds");
	qt_check(!reg(WCS) && !offset(), "and nothing was written");
}

#define STEP	5000

const struct qt_case qt_cases[] = {
	{ .name = "requests", .max_step_us = STEP, .board = &sbsa_ref_leftover, .devices = QT_DEVICES(&gwdt), .run = run_requests },
	{ .name = "long", .max_step_us = 1000000000, .board = &sbsa_ref, .devices = QT_DEVICES(&gwdt), .run = run_long },
	{ .name = "revision0", .max_step_us = STEP, .board = &sbsa_ref, .devices = QT_DEVICES(&gwdt_ghz), .run = run_revision0 },
	{ .name = "slowest", .max_step_us = STEP, .board = &sbsa_ref, .devices = QT_DEVICES(&gwdt_slowest), .run = run_slowest },
	{ .name = "odd", .max_step_us = STEP, .board = &sbsa_ref, .devices = QT_DEVICES(&gwdt_odd), .run = run_odd },
	{ .name = "fastest", .max_step_us = STEP, .board = &sbsa_ref, .devices = QT_DEVICES(&gwdt_fastest), .run = run_fastest },
	{ .name = "writes", .max_step_us = STEP, .board = &sbsa_ref, .devices = QT_DEVICES(&gwdt), .run = run_writes,
	  .args = QT_LIST("-trace", "memory_region_ops_write"), .guest_errors = "the log has the trace that the test reads" },
	{ .name = "firmware", .max_step_us = STEP, .board = &sbsa_ref_firmware, .devices = QT_DEVICES(&gwdt), .run = run_firmware },
	{ .name = "reset", .max_step_us = STEP, .board = &sbsa_ref, .devices = QT_DEVICES(&gwdt), .run = run_reset },
	{ .name = "broken", .max_step_us = STEP, .board = &sbsa_ref, .devices = QT_DEVICES(&gwdt), .run = run_broken },
	{ .name = "lacking", .max_step_us = STEP, .board = &sbsa_ref, .devices = QT_DEVICES(&no_clock, &slow_clock, &fast_clock, &no_refresh, &gwdt),
	  .run = run_lacking },
	{0}
};
