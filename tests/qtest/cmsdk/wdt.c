/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_cmsdk_wdt on Arm's watchdog and on that of the Stellaris chips, which
 * cannot be stopped. The models count in virtual time, and QMP tells when they
 * expire. */
#include <string.h>
#include <udi.h>
#define UDI_X_WDT_VERSION 0x091
#include <udi_x_wdt.h>
#include "cmsdk.h"
#include "mk_wdt.h"

#define LOAD	0x000
#define VALUE	0x004
#define CONTROL	0x008
#define INTCLR	0x00c
#define RIS	0x010
#define LOCK	0xc00
#define UNLOCK	0x1acce551u
#define BOTH	3u		/* INTEN and RESEN */

#define WATCHDOG(id, compatible_, base_, hz)						\
	const struct qt_device id = { .name = "watchdog", .compatible = { compatible_ },	\
		.regs = { { .base = (base_), .size = 0x1000, .widths = 4 } },		\
		.attrs = { QT_U32("plat_clock_frequency", hz) } }
WATCHDOG(an385_watchdog, "arm,cmsdk-watchdog", AN385_WATCHDOG, AN385_SYSCLK);
WATCHDOG(an505_watchdog, "arm,cmsdk-watchdog", AN505_WATCHDOG, AN505_SYSCLK);
WATCHDOG(lm3s_watchdog, "ti,stellaris-wdt", LM3S_WATCHDOG, LM3S_SYSCLK);
struct qt_device fickle_watchdog = {
	.name = "watchdog", .compatible = { "arm,cmsdk-watchdog" },
	.regs = { { .base = AN385_WATCHDOG, .size = 0x1000, .widths = 4 } },
	.attrs = { QT_U32("plat_clock_frequency", AN385_SYSCLK) },
};

static uint32_t hz(void) { return DEVICE->attrs[0].value; }
static bool sticky(void) { return ON("lm3s6965evb"); }
/* Twice as many clocks make this time, rounded up. */
static uint32_t load(unsigned ms) { return (uint32_t)(((uint64_t)ms * hz() + 1999) / 2000); }
/* The longest time. The driver rounds down. */
static unsigned longest(void) { return (unsigned)(0xffffffffull * 2000 / hz()); }

static void poke_unlocked(unsigned offset, uint32_t value)
{
	POKE(LOCK, UNLOCK);
	POKE(offset, value);
	POKE(LOCK, 0);
}

static struct mk_wdt_result ask(unsigned op, unsigned ms)
{
	struct mk_wdt_result r;

	if (mk_wdt(0, op, ms, &r) >= MK_WDT_TIMEOUT)
		qt_fatal("request %u is not completed", op);
	return r;
}

static bool running(const struct mk_wdt_result *r) { return r->flags & UDI_X_WDT_F_RUNNING; }

static bool answered(const struct mk_wdt_result *r, bool on, unsigned ms)
{
	return r->status == UDI_OK && running(r) == on && r->timeout_ms == ms;
}

/* The client leaves the watchdog as it is when it goes, or else it would
 * send a STOP first. */
static bool bound(struct mk_wdt_info *i)
{
	mk_wdt_keep(0, 1);
	return qt_bound("cmsdk_wdt") == 1 && mk_wdt_units() == 1 && mk_wdt_info(0, i);
}

static void on_expiry(const char *action)
{
	qt_qmp("{\"execute\": \"set-action\", \"arguments\": {\"watchdog\": \"%s\"}}", action);
}

/* The next expiry comes so long after the given time, and with half of it the
 * interrupt, which nobody takes. */
static void expires(uint64_t since, unsigned ms, const char *what)
{
	uint64_t half = since + ms * 500000ull, us, step = qt_case->max_step_us;
	bool early, late, fired;

	if (qt_now() + 1000000 < half)
		qt_run((half - qt_now()) / 1000 - 500);
	early = REG(RIS);
	qt_run(1000);
	late = REG(RIS);
	fired = QT_WAIT(qt_qmp_event("WATCHDOG"), ms + 1000);
	us = (qt_now() - since) / 1000;
	qt_check(!early && late && fired && us >= ms * 1000ull && us <= ms * 1000ull + step + 300,
		 "%s: %s after %llu us, with an interrupt half way", what, fired ? "it expires" : "no expiry", (unsigned long long)us);
}

/*
 * QEMU 8.2.2 has a mistake: the counter also runs while INTEN is 0. After two runs
 * of a stopped watchdog, a START expires at once.
 * So the test resets the machine before it starts a watchdog that was off for
 * that long. The same goes for one that has expired.
 */
static void restart(void)
{
	struct mk_wdt_info i;

	qt_unbind("cmsdk_wdt");
	qt_run(1100000);	/* QEMU holds back events within a second of the last */
	while (qt_qmp_event("WATCHDOG"))
		;
	qt_qmp("{\"execute\": \"system_reset\"}");
	if (!QT_WAIT(qt_qmp_event("RESET"), 100))
		qt_fatal("the machine is not reset");
	if (qt_case->board->setup)
		qt_case->board->setup();
	qt_rescan();
	if (!bound(&i) || (i.flags & UDI_X_WDT_F_RUNNING))
		qt_fatal("the driver does not bind to the stopped watchdog");
}

void wdt_run(void)
{
	static const unsigned times[] = { 10, 11, 333, 1000, 30001 };
	unsigned caps = UDI_X_WDT_CAP_TIME_LEFT | UDI_X_WDT_CAP_RESET_NOW | UDI_X_WDT_CAP_SET_TIMEOUT |
			(sticky() ? 0 : UDI_X_WDT_CAP_STOP);
	struct mk_wdt_info info;
	struct mk_wdt_result r;
	uint64_t start;
	unsigned i, good = 0;

	if (!qt_check(bound(&info), "the driver and its client are bound"))
		return;
	on_expiry("none");
	qt_check(info.min_ms == 10 && info.max_ms == longest() && info.step_ms == 1 && info.max_req == 8 && info.caps == caps &&
		 !(info.flags & UDI_X_WDT_F_RUNNING) && info.boot_status == UDI_X_WDT_BOOT_UNKNOWN && !REG(CONTROL),
		 "stopped, %u to %u ms, %s STOP", info.min_ms, info.max_ms, sticky() ? "without" : "with");
	r = ask(UDI_X_WDT_GET_STATUS, 0);
	qt_check(answered(&r, false, 0), "no time is known");

	qt_check(ask(UDI_X_WDT_SET_TIMEOUT, 0).status == UDI_STAT_NOT_UNDERSTOOD &&
		 ask(UDI_X_WDT_SET_TIMEOUT, longest() + 1).status == UDI_STAT_NOT_UNDERSTOOD &&
		 ask(UDI_X_WDT_START, ~0u).status == UDI_STAT_NOT_UNDERSTOOD &&
		 ask(UDI_X_WDT_RESET_NOW + 1, 1).status == UDI_STAT_NOT_SUPPORTED && !REG(CONTROL) && REG(LOAD) == 0xffffffff,
		 "impossible requests are refused and change nothing");
	r = ask(UDI_X_WDT_SET_TIMEOUT, 2000);
	qt_check(answered(&r, false, 2000) && REG(LOAD) == load(2000) && !REG(CONTROL) && REG(LOCK) == 1,
		 "a time does not start it, and it is locked");
	ask(UDI_X_WDT_PING, 0);
	qt_run(3000000);
	qt_check(!REG(CONTROL) && !qt_qmp_event("WATCHDOG"), "nor does a ping");
	restart();
	ask(UDI_X_WDT_SET_TIMEOUT, 2000);

	r = ask(UDI_X_WDT_START, 0);
	start = qt_now();
	qt_check(answered(&r, true, 2000) && REG(CONTROL) == BOTH && REG(LOAD) == load(2000) && REG(LOCK) == 1,
		 "START with that time");
	for (i = 0; i < 6; i++) {
		qt_run(1500000);	/* in the second half */
		if (i == 0) {
			unsigned left = 2000 - (unsigned)((qt_now() - start) / 1000000);

			r = ask(UDI_X_WDT_GET_STATUS, 0);
			qt_check((r.flags & UDI_X_WDT_F_TIME_LEFT) && r.left_ms <= left && r.left_ms + 2 >= left, "%u ms are left",
				 r.left_ms);
		}
		if (qt_fault("no-ping"))
			continue;
		r = ask(i & 1 ? UDI_X_WDT_START : UDI_X_WDT_PING, i & 2 ? 2000 : 0);
		start = qt_now();
		good += answered(&r, true, 2000) && !REG(RIS);
	}
	qt_check(good == 6 && !qt_qmp_event("WATCHDOG"), "with a ping every 1.5 s it does not expire");
	qt_run(400000);
	r = ask(UDI_X_WDT_GET_STATUS, 0);
	qt_check(answered(&r, true, 2000) && r.left_ms >= 1596 && r.left_ms <= 1600, "in the first half %u ms are left", r.left_ms);
	expires(start, 2000, "after the last ping");

	for (i = 0; i < sizeof times / sizeof *times; i++) {
		restart();
		r = ask(UDI_X_WDT_START, qt_fault("other-timeout") ? times[i] + times[i] / 10 + 1 : times[i]);
		start = qt_now();
		qt_check(answered(&r, true, times[i]) && REG(LOAD) == load(times[i]), "%u ms: load %u", times[i], REG(LOAD));
		if (times[i] == 1000) {
			qt_run(700000);
			r = ask(UDI_X_WDT_SET_TIMEOUT, 4000);
			start = qt_now();
			qt_check(answered(&r, true, 4000) && !REG(RIS), "in its second half it gets 4 s");
			expires(start, 4000, "then");
		} else
			expires(start, times[i], "it");
	}
	restart();
	r = ask(UDI_X_WDT_START, longest());
	qt_check(answered(&r, true, longest()) && REG(CONTROL) == BOTH, "START with the longest time");

	r = ask(UDI_X_WDT_STOP, 0);
	if (sticky()) {
		qt_check(r.status == UDI_STAT_NOT_SUPPORTED && running(&r) && REG(CONTROL) == BOTH, "STOP is refused");
		qt_check(mk_wdt_power(0, 0) == UDI_STAT_NOT_SUPPORTED, "so is SUSPEND while it runs");
		r = ask(UDI_X_WDT_GET_STATUS, 0);
		qt_check(answered(&r, true, longest()), "and requests are still answered");
		poke_unlocked(CONTROL, 0);
		qt_check(REG(CONTROL) == BOTH, "the hardware would not do it either");
	} else {
		qt_check(answered(&r, false, longest()) && !REG(CONTROL), "STOP");
		ask(UDI_X_WDT_START, 1000);
		ask(UDI_X_WDT_STOP, 0);
		qt_run(5000000);
		qt_check(!qt_qmp_event("WATCHDOG"), "it does not expire");
		restart();
		ask(UDI_X_WDT_START, 3000);
		qt_run(2000000);
		qt_check(mk_wdt_power(0, 0) == UDI_OK && !REG(CONTROL), "SUSPEND stops it");
		qt_run(1000000);
		POKE(LOCK, UNLOCK);
		POKE(LOAD, 77);		/* the chip has lost its state */
		qt_check(!qt_qmp_event("WATCHDOG") && mk_wdt_power(0, 1) == UDI_OK && REG(CONTROL) == BOTH &&
			 REG(LOAD) == load(3000) && REG(LOCK) == 1, "RESUME starts it again");
	}

	/* By the rules of udi_x_wdt it goes on without a client. The next driver
	 * finds it running. */
	restart();
	ask(UDI_X_WDT_START, 3000);
	qt_unbind("cmsdk_wdt");
	qt_rescan();
	i = bound(&info);
	r = ask(UDI_X_WDT_GET_STATUS, 0);
	qt_check(i && (info.flags & UDI_X_WDT_F_RUNNING) && info.timeout_ms == 3000 && answered(&r, true, 3000),
		 "after a new bind it still runs");
	ask(UDI_X_WDT_PING, 0);
	start = qt_now();
	qt_unbind("cmsdk_wdt");
	expires(start, 3000, "without its driver");
}

/* Twice: by a START that nobody follows up, and at once. */
void wdt_reset(void)
{
	struct mk_wdt_info info;
	uint64_t start, us;
	unsigned i, ms;

	if (!bound(&info))
		qt_fatal("no watchdog");
	on_expiry(qt_fault("no-reset") ? "none" : "reset");
	for (i = 0; i < 2; i++) {
		ms = i ? 10 : 1500;
		ask(UDI_X_WDT_START, 1500);
		start = qt_now();
		if (i)
			ask(UDI_X_WDT_RESET_NOW, 0);
		bool reset = QT_WAIT(qt_qmp_event("RESET"), 3000);

		us = (qt_now() - start) / 1000;
		qt_check(reset && us >= ms * 1000 && us <= ms * 1000 + qt_case->max_step_us + 300 && !REG(CONTROL),
			 "%s: the machine is reset after %llu us", i ? "RESET_NOW" : "START", (unsigned long long)us);
		while (qt_qmp_event("WATCHDOG"))
			;
		if (qt_case->board->setup)
			qt_case->board->setup();
		qt_rescan();
		qt_check(bound(&info) && !(info.flags & UDI_X_WDT_F_RUNNING), "the driver binds again to a stopped watchdog");
	}
}

static bool refused(void)
{
	qt_rescan();
	QT_WAIT(false, 10);
	return !qt_bound("cmsdk_wdt") && !mk_wdt_units();
}

/* Suspended, the driver holds as many requests as it promised. */
static void waiting(void)
{
	struct mk_wdt_result r;
	unsigned i, sent = 0, busy = 0, terminated = 0;

	mk_wdt_power(0, 0);
	mk_wdt_start(0, 1, UDI_X_WDT_SET_TIMEOUT, 7000);
	qt_run(1000);
	i = mk_wdt_done(0, 1, &r);
	qt_check(!i && mk_wdt_power(0, 1) == UDI_OK && QT_WAIT(mk_wdt_done(0, 1, &r), 100) && r.status == UDI_OK &&
		 r.timeout_ms == 7000, "a request waits for RESUME");
	mk_wdt_power(0, 0);
	for (i = 0; i < MK_WDT_SLOTS; i++)
		sent += !mk_wdt_start(0, (int)i, UDI_X_WDT_START, 1000);
	while (qt_poll())
		;
	for (i = 0; i < MK_WDT_SLOTS; i++)
		busy += mk_wdt_done(0, (int)i, &r) && r.status == UDI_STAT_BUSY;
	qt_unbind("cmsdk_wdt");
	for (i = 0; i < MK_WDT_SLOTS; i++)
		terminated += mk_wdt_done(0, (int)i, &r) && r.status == UDI_STAT_TERMINATED;
	qt_check(sent == MK_WDT_SLOTS && busy == MK_WDT_SLOTS - 8 && terminated == 8 && !REG(CONTROL),
		 "unbind while suspended: %u requests are terminated, %u were too many", terminated, busy);
}

/* What the firmware may have left */
static void found(uint32_t control, uint32_t value, bool on)
{
	struct mk_wdt_info info;

	qt_unbind("cmsdk_wdt");
	poke_unlocked(CONTROL, 0);
	poke_unlocked(LOAD, value);
	poke_unlocked(CONTROL, control);
	qt_rescan();
	qt_check(bound(&info) && !!(info.flags & UDI_X_WDT_F_RUNNING) == on && REG(CONTROL) == control && REG(LOAD) == value &&
		 info.timeout_ms == (on ? (unsigned)((uint64_t)value * 2000 / hz()) : 0),
		 "found with control %u: %s, %u ms, and left alone", control, on ? "it runs" : "not a running watchdog", info.timeout_ms);
}

void wdt_errors(void)
{
	static const uint16_t id[] = { 0xfe0, 0xfe4, 0xfe8, 0xff0, 0xff4, 0xff8, 0xffc };
	struct mk_wdt_info info;
	struct mk_wdt_result r;
	unsigned i, n = 0;

	if (!qt_check(bound(&info), "the driver and its client are bound"))
		return;
	on_expiry("none");
	r = ask(UDI_X_WDT_START, 0);
	qt_check(answered(&r, true, 60000), "START without a time takes a minute");
	qt_inject("watchdog", 0, LOAD, 7, 1);
	qt_check(ask(UDI_X_WDT_SET_TIMEOUT, 5000).status == UDI_STAT_HW_PROBLEM, "a time that does not stay is noticed");
	qt_inject("watchdog", 0, CONTROL, 0, 1);
	qt_check(ask(UDI_X_WDT_START, 5000).status == UDI_STAT_HW_PROBLEM, "so is a watchdog that does not start");
	qt_inject("watchdog", 0, CONTROL, 0xffffffff, 1);
	qt_check(ask(UDI_X_WDT_GET_STATUS, 0).status == UDI_STAT_HW_PROBLEM && !qt_injections_left(), "or that is gone");
	r = ask(UDI_X_WDT_STOP, 0);
	qt_check(answered(&r, false, 5000), "and then it works again");
	waiting();

	qt_rescan();
	found(BOTH, load(20000), true);
	found(1, 123456, false);	/* a plain timer */
	r = ask(UDI_X_WDT_PING, 0);
	qt_check(answered(&r, false, 0) && REG(CONTROL) == 1, "a ping to that is harmless");
	r = ask(UDI_X_WDT_START, 1000);
	qt_check(answered(&r, true, 1000) && REG(CONTROL) == BOTH, "START makes it a watchdog");
	found(0, 5, false);
	qt_unbind("cmsdk_wdt");

	poke_unlocked(LOAD, 4242);
	for (i = 0; i < sizeof id / sizeof *id; i++) {
		qt_inject("watchdog", 0, id[i], REG(id[i]) ^ 1, 1);
		n += refused() && !qt_injections_left() && REG(LOAD) == 4242;
	}
	qt_inject("watchdog", 0, CONTROL, 0xffffffff, 1);
	n += refused() && !qt_injections_left();
	qt_check(n == 8, "wrong IDs and an absent device are refused");
	fickle_watchdog.attrs[0].value = 1999;
	n = refused();
	fickle_watchdog.attrs[0].value = 1000000001;
	n += refused();
	fickle_watchdog.attrs[0].value = AN385_SYSCLK;
	fickle_watchdog.regs[0].size = 0xc00;
	n += refused();
	fickle_watchdog.regs[0].size = 0x1000;
	fickle_watchdog.compatible[0] = "arm,sp805";
	n += refused();
	fickle_watchdog.compatible[0] = "arm,cmsdk-watchdog";
	qt_rescan();
	qt_check(n == 4 && bound(&info), "so are impossible clocks, too few registers and another device");
	qt_inject("watchdog", 0, 0xfe8, 0x2b, 1);
	qt_rescan();
	qt_check(bound(&info) && !qt_injections_left(), "another revision is not");
}

/* This one runs as a plain timer: it cannot become a watchdog before a reset. */
void wdt_locked_timer(void)
{
	qt_unbind("cmsdk_wdt");
	poke_unlocked(LOAD, 1000000);
	poke_unlocked(CONTROL, 1);
	qt_check(refused() && REG(CONTROL) == 1, "a Stellaris watchdog in use as a timer is refused");
}
