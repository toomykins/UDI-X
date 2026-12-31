/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_sunxi_timer against QEMU's allwinner-A10-timer on cubieboard, orangepi-pc
 * and bpim2u, and udi_sunxi_sysreg against allwinner-sid, -h3-sysctrl, -cpucfg
 * and -sramc-sun8i-r40. Times are compared with QEMU's virtual clock, and all
 * settings with the registers.
 */
#include <stdio.h>
#include <string.h>
#include <udi.h>
#include "../common/timer/timer_gio.h"
#include "../udi_sunxi_sysreg/sunxi_sysreg_gio.h"
#include "boards/bpim2u.h"
#include "boards/cubieboard.h"
#include "boards/orangepi-pc.h"
#include "osdep/host.h"
#include "mk_gio.h"

#define US	1000ull			/* ns */
#define MS	1000000ull
#define SECOND	1000000000ull
#define LONGEST	22906492240000ull	/* 0xffffffff ticks of 128 clocks */

static uint32_t reg(unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[0]->regs[0].base + offset, 4, QT_LITTLE);
}

static void set_reg(unsigned offset, uint32_t value)
{
	qt_write(qt_case->devices[0]->regs[0].base + offset, 4, QT_LITTLE, value);
}

static unsigned request(unsigned op, uint32_t lo, uint32_t hi, void *data, unsigned size)
{
	return mk_gio(0, op, (uint64_t)hi << 32 | lo, data, size, 1000);
}

static bool bound(const char *driver, const char *when)
{
	return qt_check(qt_bound(driver) == 1 && mk_gio_units() == 1, "driver and client are bound %s", when);
}

/* Writes as QEMU traces them, "model offset value", since the last call. */
static unsigned traced(const char *model, uint32_t *offsets, uint32_t *values, unsigned max)
{
	static unsigned before;
	FILE *log = fopen(qt_path("guest-errors.log"), "r");
	unsigned long long offset, value;
	unsigned n = 0;
	char line[300], *at;

	qt_qemu_finish();
	while (log && fgets(line, sizeof line, log)) {
		if (!strstr(line, model) || !(at = strstr(line, " offset 0x")) ||
		    sscanf(at, " offset 0x%llx data 0x%llx", &offset, &value) != 2)
			continue;
		if (n >= before && n - before < max) {
			offsets[n - before] = (uint32_t)offset;
			values[n - before] = (uint32_t)value;
		}
		n++;
	}
	if (log)
		fclose(log);
	n -= before;
	before += n;
	return n;
}

/* ---- timers: devices ---------------------------------------------------------- */

#define EN	0x00
#define STA	0x04
#define CTRL(n)	(0x10 + 0x10 * (n))
#define INTV(n)	(0x14 + 0x10 * (n))
#define CUR(n)	(0x18 + 0x10 * (n))

static const struct qt_device a10_timer = {
	.name = "timer", .compatible = { "allwinner,sun4i-a10-timer" },
	.regs = { { .base = 0x01c20c00, .size = 0x90, .widths = 4 } },
	.irqs = { QT_LINE(22), QT_LINE(23), QT_LINE(24), QT_LINE(25), QT_LINE(67), QT_LINE(68) },
};
static const struct qt_device h3_timer = {
	.name = "timer", .compatible = { "allwinner,sun8i-a23-timer" },
	.regs = { { .base = H3_TIMER, .size = 0xa0, .widths = 4 } }, .irqs = { QT_LINE(18), QT_LINE(19) },
};

/* The timers of the manual that the driver offers. */
static const unsigned manual[] = { 0, 1, 2, 4, 5 };
static bool h3(void) { return qt_case->board == &orangepi_pc; }
static unsigned timers(void) { return h3() ? 2 : 5; }
/* QEMU connects only two interrupts of the R40's. */
static unsigned wired(void) { return qt_case->board == &cubieboard ? 5 : 2; }

/* ---- timers: requests ------------------------------------------------------------ */

struct state { uint32_t mode, expired; uint64_t elapsed, period; };

static uint32_t get32(const uint8_t *b)
{
	return b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;
}

static void put32(uint8_t *b, uint32_t v)
{
	unsigned i;

	for (i = 0; i < 4; i++)
		b[i] = (uint8_t)(v >> 8 * i);
}

static uint64_t get_time(const uint8_t *b) { return get32(b) * SECOND + get32(b + 4); }

static unsigned start(unsigned t, unsigned mode, uint64_t ns)
{
	uint8_t b[TIMER_GIO_START_SIZE];
	unsigned status;

	put32(b, (uint32_t)(ns / SECOND));
	put32(b + 4, (uint32_t)(ns % SECOND));
	status = request(TIMER_GIO_OP_START, t, mode, b, sizeof b);
	if (qt_fault("other-interval") && t < timers())
		set_reg(INTV(manual[t]), reg(INTV(manual[t])) / 2);
	return status;
}

static unsigned stop(unsigned t) { return request(TIMER_GIO_OP_STOP, t, 0, NULL, 0); }

static struct state look(unsigned t)
{
	uint8_t b[TIMER_GIO_READ_SIZE];
	unsigned status = request(TIMER_GIO_OP_READ, t, 0, b, sizeof b);

	if (status != UDI_OK)
		qt_fatal("READ of timer %u: status %u", t, status);
	return (struct state){ get32(b), get32(b + 4), get_time(b + 8), get_time(b + 16) };
}

static unsigned events(void) { return mk_gio_events(0, NULL); }

static unsigned last_event(void)
{
	unsigned code = 99;

	mk_gio_events(0, &code);
	return code;
}

/* All timers are off, and so are their interrupts. */
static bool all_off(void)
{
	unsigned i, on = 0;

	for (i = 0; i < timers(); i++)
		on |= reg(CTRL(manual[i])) & 1;
	return !on && !(reg(EN) & 0x3f) && !(reg(STA) & 0x3f);
}

/* ---- timers: one period ------------------------------------------------------------- */

/* What the hardware should do: the smallest prescaler with which the nearest
 * number of ticks fits, and how long that takes. */
static uint32_t ticks_for(uint64_t ns, unsigned *prescale, uint64_t *takes)
{
	uint64_t clocks = (uint64_t)((__extension__ (unsigned __int128)ns * 24 + 500) / 1000), n;
	unsigned p;

	for (p = 0; (n = (clocks + (1u << p) / 2) >> p) > 0xffffffff; p++)
		;
	*prescale = p;
	*takes = (uint64_t)((__extension__ (unsigned __int128)n << p) * 1000 / 24);
	return (uint32_t)n;
}

static uint64_t apart(uint64_t a, uint64_t b) { return a > b ? a - b : b - a; }

/* A timer that runs once: silent until just before the end, one event at the
 * end, silent after it. */
static bool once(unsigned t, uint64_t ns)
{
	unsigned n = manual[t], before = events(), prescale;
	uint64_t takes, from, tick;
	uint32_t ticks = ticks_for(ns, &prescale, &takes);
	uint32_t want = 0x87 | prescale << 4;
	struct state s;
	bool ok;

	tick = (1000u << prescale) / 24 + 1;
	ok = start(t, TIMER_GIO_ONCE, ns) == UDI_OK && reg(INTV(n)) == ticks && reg(CTRL(n)) == want;
	from = qt_now();
	s = look(t);
	ok = ok && s.mode == TIMER_GIO_ONCE && !s.expired && s.elapsed < US + tick && apart(s.period, takes) <= 1;
	if (!ok)
		qt_log("timer %u, %llu ns: %u ticks of %u, control %02x of %02x, mode %u, period %llu", t,
		       (unsigned long long)ns, reg(INTV(n)), ticks, reg(CTRL(n)), want, s.mode, (unsigned long long)s.period);
	qt_run((takes - 3 * US) / US);
	s = look(t);
	if (events() != before || s.mode != TIMER_GIO_ONCE || s.expired ||
	    apart(s.elapsed, qt_now() - from) > 100 + 2 * tick || !(s.elapsed < s.period)) {
		qt_log("timer %u: early, or elapsed %llu of %llu", t, (unsigned long long)s.elapsed,
		       (unsigned long long)(qt_now() - from));
		ok = false;
	}
	qt_run(5);
	s = look(t);
	if (events() != before + 1 || last_event() != t || s.mode != TIMER_GIO_STOPPED || s.expired != 1 || s.elapsed) {
		qt_log("timer %u: %u events, the last from %u, mode %u, %u times", t, events() - before, last_event(), s.mode,
		       s.expired);
		ok = false;
	}
	qt_run(2 * takes / US);
	return ok && events() == before + 1 && look(t).expired == 1 && !(reg(CTRL(n)) & 1);
}

static bool repeats(unsigned t, uint64_t ns, unsigned times)
{
	unsigned n = manual[t], before = events(), prescale, i, bad = 0;
	uint64_t takes, from, sum, last = 0, now;
	uint32_t ticks = ticks_for(ns, &prescale, &takes);
	struct state s;
	bool ok;

	ok = start(t, TIMER_GIO_REPEAT, ns) == UDI_OK && reg(INTV(n)) == ticks && reg(CTRL(n)) == (7 | prescale << 4);
	from = qt_now();
	/* Times that no period is a multiple of. */
	for (i = 0; qt_now() - from < takes * times + takes / 2; i++) {
		s = look(t);
		now = qt_now() - from;
		sum = s.expired * s.period + s.elapsed;
		bad += sum < last || apart(sum, now) > 2 * US || s.mode != TIMER_GIO_REPEAT;
		last = sum;
		qt_run(takes / US / 7 + 3);
	}
	i = (unsigned)((qt_now() - from) / takes);
	s = look(t);
	if (!ok || bad || events() - before != i || s.expired != i || last_event() != t) {
		qt_log("timer %u: %u events, %u counted, %u periods, %u wrong times", t, events() - before, s.expired, i, bad);
		ok = false;
	}
	ok &= stop(t) == UDI_OK && look(t).mode == TIMER_GIO_STOPPED && !(reg(CTRL(n)) & 1);
	before = events();
	qt_run(3 * takes / US);
	return ok && events() == before;
}

/* Periods of 1 ms in which interrupts arrive and the driver's region does not
 * run. */
static void outrun(unsigned periods)
{
	while (periods--) {
		qt_clock_step(MS + 10 * US);
		qt_run_isrs();
	}
}

/* ---- timers: cases -------------------------------------------------------------------- */

static void every_timer(void)
{
	static const uint64_t period[] = { 10 * US, 12345678, 41666, 50 * MS + 21 };
	uint8_t b[TIMER_GIO_LIMITS_SIZE];
	unsigned t, i, n, code, before[5], rates[5];
	unsigned long interrupts;
	struct state s;

	if (!bound("sxitimer", "at first"))
		return;
	qt_check(mk_gio_size(0) == timers(), "there are %lu timers", mk_gio_size(0));
	qt_check(request(TIMER_GIO_OP_LIMITS, 0, 0, b, sizeof b) == UDI_OK && get_time(b) == 10 * US &&
		 get_time(b + 8) == LONGEST, "periods can be 10 us to %u s", get32(b + 8));

	interrupts = qt_interrupts(NULL);
	for (t = 0; t < wired(); t++) {
		for (i = n = 0; i < 4; i++)
			n += once(t, period[i]);
		qt_check(n == 4, "timer %u runs once for %u of 4 periods", t, n);
		qt_check(repeats(t, MS, 10) && repeats(t, 333333, 10), "timer %u repeats, and stops", t);
	}
	interrupts = qt_interrupts(NULL) - interrupts;
	qt_check(interrupts == events(), "%lu interrupts for as many events", interrupts);

	/* All at once, at different rates. */
	for (t = 0; t < wired(); t++)
		start(t, TIMER_GIO_REPEAT, (t + 2) * MS);
	qt_run(60500);
	for (t = n = 0; t < wired(); t++) {
		rates[t] = look(t).expired;
		n += rates[t] == 60 / (t + 2);
	}
	qt_check(n == wired(), "%u timers run at the same time: %u and %u expiries", n, rates[0], rates[1]);
	/* A new start of one does not disturb another. */
	n = start(0, TIMER_GIO_ONCE, 5 * MS) == UDI_OK && look(0).expired == 0 && look(1).expired == rates[1];
	qt_run(6000);
	qt_check(n && look(0).expired == 1 && look(1).expired > rates[1], "one starts anew, another goes on");

	/* Interrupts that come late. */
	for (t = 0; t < wired(); t++)
		stop(t);
	start(1, TIMER_GIO_REPEAT, MS);
	code = events();
	qt_hold_interrupts(true);
	qt_run(500);
	s = look(1);
	n = !s.expired;
	qt_run(1000);
	s = look(1);
	n += s.expired == 1 && apart(s.elapsed, 500 * US) < 20 * US && events() == code;
	qt_hold_interrupts(false);
	qt_run(20);
	s = look(1);
	n += s.expired == 1 && events() == code + 1;
	qt_check(n == 3, "READ counts an expiry before its interrupt arrives, and once");
	start(0, TIMER_GIO_ONCE, MS);
	qt_hold_interrupts(true);
	qt_run(1500);
	n = look(0).mode == TIMER_GIO_STOPPED && look(0).expired == 1;
	/* The expiry is not an expiry of the next run. */
	n += start(0, TIMER_GIO_ONCE, 5 * MS) == UDI_OK;
	stop(1);
	code = events();
	qt_hold_interrupts(false);
	qt_run(1000);
	n += events() == code && look(0).expired == 0 && look(0).mode == TIMER_GIO_ONCE;
	qt_check(n == 3, "a start forgets the expiry of the run before");

	/* Interrupts that follow each other while the region does not run. The
	 * driver has room for one. The next waits in the hardware, and the one
	 * after that is missed. It must go on in any case. */
	start(1, TIMER_GIO_REPEAT, MS);
	stop(0);
	code = events();
	interrupts = qt_interrupts(NULL);
	outrun(3);
	n = qt_interrupts(NULL) - interrupts == 2 && !(reg(EN) & 2) && reg(STA) & 2;
	qt_run(100);
	s = look(1);
	n += s.expired == 2 && events() == code + 2;
	qt_run(10 * MS / US);
	s = look(1);
	n += s.expired == 12 && events() == code + 12;
	qt_check(n == 3, "interrupts outrun the region, and the timer goes on: %u expiries, %u events", s.expired,
		 events() - code);

	/* What is running stops with the client. */
	for (t = 0; t < timers(); t++) {
		start(t, TIMER_GIO_REPEAT, MS);
		before[t] = reg(CTRL(manual[t])) & 1;
	}
	for (t = n = 0; t < timers(); t++)
		n += before[t];
	outrun(3);		/* the bridge arms what it held back while they unbind */
	qt_unbind("sxitimer");
	qt_check(n == timers() && all_off(), "unbinding stops all %u timers", n);
	qt_run(3000);
	qt_check(all_off(), "and they stay off");

	/* Firmware left some running. The watchdog's bit in the A10's register
	 * is not the driver's. */
	set_reg(EN, h3() ? 0x103 : 0x10b);
	set_reg(INTV(1), 24000);
	set_reg(CTRL(1), 7);
	qt_rescan();
	if (bound("sxitimer", "again")) {
		qt_run(3000);
		qt_check(!events() && look(1).mode == TIMER_GIO_STOPPED && !(reg(CTRL(1)) & 1), "a timer of the firmware is stopped");
		qt_check((reg(EN) & 0x3f) == (h3() ? 3 : 0x37) && reg(EN) & 0x100, "timer 3 stays out, other interrupts are kept");
		qt_check(once(0, 100 * US), "they work again");
	}
	qt_unbind("sxitimer");
	qt_check(all_off() && reg(EN) == 0x100, "unbinding leaves them as well");
}

/* Long periods, for which the prescaler is needed, with steps of a minute. */
static void long_periods(void)
{
	static const uint64_t period[] = {
		178 * SECOND, 180 * SECOND, 357 * SECOND + 913941286, 1000 * SECOND + 7, 2000 * SECOND, 3000 * SECOND,
		10000 * SECOND, LONGEST,
	};
	unsigned i, n = 0, prescale, used = 0;
	uint64_t takes;

	if (!bound("sxitimer", "at first"))
		return;
	for (i = 0; i < 8; i++) {
		n += once(i % 2, period[i]);
		ticks_for(period[i], &prescale, &takes);
		used |= 1u << prescale;
	}
	qt_check(n == 8, "%u of 8 periods up to 6 hours are right", n);
	qt_check(used == 0xff, "they need all prescalers (%02x)", used);
	qt_check(start(0, TIMER_GIO_ONCE, LONGEST + 6000) == UDI_STAT_NOT_UNDERSTOOD, "a longer one is refused");
}

static unsigned others;

/* Timer 2 of the A10 shares its line with the watchdog and the clock. */
static bool shared_line(void)
{
	if (others) {
		others--;
		return true;
	}
	return reg(EN) & reg(STA) & 4;
}
static const struct qt_device a10_shared = {
	.name = "timer", .compatible = { "allwinner,sun4i-a10-timer" },
	.regs = { { .base = 0x01c20c00, .size = 0x90, .widths = 4 } },
	.irqs = { QT_LINE(22), QT_LINE(23), QT_ASSERTED(shared_line), QT_LINE(25), QT_LINE(67), QT_LINE(68) },
};

static void refusals(void)
{
	static const unsigned op[] = { TIMER_GIO_OP_LIMITS, TIMER_GIO_OP_START, TIMER_GIO_OP_STOP, TIMER_GIO_OP_READ };
	static const unsigned size[] = { TIMER_GIO_LIMITS_SIZE, TIMER_GIO_START_SIZE, 0, TIMER_GIO_READ_SIZE };
	uint8_t b[32] = { 1 };
	unsigned i, k, n = 0, want = 0;
	uint32_t ctrl, intv, timer3;

	if (!bound("sxitimer", "at first"))
		return;
	timer3 = reg(CTRL(3));
	start(0, TIMER_GIO_REPEAT, 10 * MS);
	ctrl = reg(CTRL(0));
	intv = reg(INTV(0));
	for (i = 0; i < 4; i++) {
		unsigned mode = op[i] == TIMER_GIO_OP_START;

		n += request(op[i], 5, mode, b, size[i]) == UDI_STAT_NOT_UNDERSTOOD;
		n += request(op[i], 0x80000000, mode, b, size[i]) == UDI_STAT_NOT_UNDERSTOOD;
		n += request(op[i], ~0u, mode, b, size[i]) == UDI_STAT_NOT_UNDERSTOOD;
		n += request(op[i], 0, 3, b, size[i]) == UDI_STAT_NOT_UNDERSTOOD;
		want += 4;
		for (k = 0; k <= 32; k++)
			if (k != size[i]) {
				n += request(op[i], 0, mode, b, k) == UDI_STAT_NOT_UNDERSTOOD;
				want++;
			}
	}
	qt_check(n == want, "%u of %u wrong timers, modes and sizes are refused", n, want);
	put32(b, 0);
	put32(b + 4, 1000000000);
	n = request(TIMER_GIO_OP_START, 0, TIMER_GIO_ONCE, b, 8) == UDI_STAT_NOT_UNDERSTOOD;
	put32(b, ~0u);
	put32(b + 4, 999999999);
	n += request(TIMER_GIO_OP_START, 0, TIMER_GIO_ONCE, b, 8) == UDI_STAT_NOT_UNDERSTOOD;
	n += start(0, TIMER_GIO_ONCE, 0) == UDI_STAT_NOT_UNDERSTOOD;
	n += start(0, TIMER_GIO_REPEAT, 9900) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(UDI_GIO_OP_READ, 0, 0, b, 4) == UDI_STAT_NOT_SUPPORTED;
	n += request(UDI_GIO_OP_CUSTOM + 9, 0, 0, NULL, 0) == UDI_STAT_NOT_SUPPORTED;
	qt_check(n == 6, "so are impossible periods and other operations");
	qt_check(reg(CTRL(0)) == ctrl && reg(INTV(0)) == intv && reg(CTRL(3)) == timer3, "none of them changes a timer");
	stop(0);

	/* The other devices on the line, and registers that read as ones. */
	qt_unclaimed();
	n = events();
	others = 5;
	qt_run(100);
	qt_check(!others && qt_unclaimed() == 5 && events() == n, "5 interrupts of another device are refused");
	qt_inject("timer", 0, STA, 0xffffffff, 1);
	others = 1;
	qt_run(100);
	qt_check(!qt_injections_left() && qt_unclaimed() == 1 && events() == n, "so is one if nothing answers");
	qt_check(once(2, MS), "timer 2 works on that line");

	/* The device is gone for a while. */
	start(1, TIMER_GIO_REPEAT, 10 * MS);
	qt_inject("timer", 0, CTRL(1), 0xffffffff, 3);
	n = request(TIMER_GIO_OP_READ, 1, 0, b, 24) == UDI_STAT_HW_PROBLEM;
	n += start(1, TIMER_GIO_REPEAT, MS) == UDI_STAT_HW_PROBLEM;
	n += stop(1) == UDI_STAT_HW_PROBLEM;
	qt_check(n == 3 && !qt_injections_left(), "requests fail when nothing answers");
	qt_check(once(1, MS), "and work again");
}

/* Unbind when the main loop has run this often since the requests were made. */
static void inflight(void)
{
	static uint8_t b[MK_GIO_SLOTS][TIMER_GIO_READ_SIZE];
	unsigned round, passes, i, n, served, ended, status;

	for (round = 0; round < 4; round++) {
		if (round)
			qt_rescan();
		if (!bound("sxitimer", round ? "again" : "at first"))
			return;
		start(0, TIMER_GIO_REPEAT, 10 * US);
		for (i = n = 0; i < MK_GIO_SLOTS; i++) {
			put32(b[i], 0);
			put32(b[i] + 4, 20000);
			n += i % 2 ? !mk_gio_start(0, (int)i, TIMER_GIO_OP_READ, i / 2 % 2, b[i], TIMER_GIO_READ_SIZE) :
				!mk_gio_start(0, (int)i, TIMER_GIO_OP_START, (uint64_t)TIMER_GIO_REPEAT << 32 | i / 2 % 2, b[i], 8);
		}
		for (passes = round; passes; passes--)
			qt_poll();
		qt_unbind_start("sxitimer");
		if (!qt_check(n == MK_GIO_SLOTS && QT_WAIT(qt_unbound(), 100), "unbound with %u requests", n))
			return;
		for (i = served = ended = 0; i < MK_GIO_SLOTS; i++) {
			status = ~0u;
			mk_gio_done(0, (int)i, &status, NULL);
			served += status == UDI_OK;
			ended += status == UDI_STAT_TERMINATED;
		}
		qt_check(served + ended == MK_GIO_SLOTS && all_off(), "%u were served, %u ended, all timers are off", served, ended);
		qt_check(round || ended == MK_GIO_SLOTS, "the unbind overtakes them at first");
	}
}

/* Descriptions that do not fit, each once with a good one after it. */
static struct qt_device odd = {
	.name = "timer", .compatible = { "allwinner,sun4i-a10-timer" },
	.regs = { { .base = 0x01c20c00, .size = 0x90, .widths = 4 } },
	.irqs = { QT_LINE(22), QT_LINE(23), QT_LINE(24), QT_LINE(25), QT_LINE(67), QT_LINE(68) },
};

static bool refused(const char *driver)
{
	qt_rescan();
	QT_WAIT(false, 10);
	return !qt_bound(driver) && !mk_gio_units();
}

static void odd_timers(void)
{
	if (!bound("sxitimer", "at first"))
		return;
	odd.regs[0].size = 0x68;
	qt_check(refused("sxitimer"), "not bound: too few registers");
	odd.regs[0].size = 0x6c;
	odd.irqs[5].kind = QT_IRQ_NONE;
	qt_check(refused("sxitimer"), "not bound: five interrupts");
	odd.irqs[5].kind = QT_IRQ_LINE;
	odd.compatible[0] = "allwinner,sun5i-a13-hstimer";
	qt_check(refused("sxitimer"), "not bound: another timer");
	odd.compatible[0] = "allwinner,sun4i-a10-timer";
	qt_inject("timer", 0, CTRL(0), 0xffffffff, 1);
	qt_check(refused("sxitimer") && !qt_injections_left(), "not bound: nothing on the bus");
	qt_rescan();
	if (bound("sxitimer", "to a good one"))
		qt_check(once(4, 100 * US), "it works");
}

/* ---- fuses ------------------------------------------------------------------------------- */

#define H3_SID	0x01c14000
static const struct qt_device h3_sid = {
	.name = "sid", .compatible = { "allwinner,sun8i-h3-sid" },
	.regs = { { .base = H3_SID, .size = 0x400, .widths = 4 } },
};
#define CHIP_ID	"02c00081-1a2b-3c4d-5e6f-708192a3b4c5"
/* The chip ID, as words from the lowest fuse, and each word little-endian. */
static uint8_t fuse[16] = { 0x81, 0, 0xc0, 2, 0x4d, 0x3c, 0x2b, 0x1a, 0x81, 0x70, 0x6f, 0x5e, 0xc5, 0xb4, 0xa3, 0x92 };

static unsigned read_fuses(unsigned at, void *b, unsigned size) { return request(UDI_GIO_OP_READ, at, 0, b, size); }

static void fuses(void)
{
	uint8_t b[300];
	unsigned at, size, n = 0, want = 0;
	uint64_t from;

	if (!bound("sxisysreg", "at first"))
		return;
	if (qt_fault("other-fuse"))
		fuse[9] ^= 0x10;
	qt_check(mk_gio_size(0) == 256, "there are %lu bytes", mk_gio_size(0));
	for (at = 0; at < 16; at++)
		for (size = 1; at + size <= 16; size++, want++) {
			memset(b, 0xaa, sizeof b);
			n += read_fuses(at, b, size) == UDI_OK && !memcmp(b, fuse + at, size) && b[size] == 0xaa;
		}
	qt_check(n == want, "%u of %u parts of the chip ID are right", n, want);
	qt_check(reg(0x40) == 0, "the control register is left at 0");
	/* The model has no more, and repeats the last word. */
	qt_check(read_fuses(0, b, 256) == UDI_OK && !memcmp(b, fuse, 16) && !memcmp(b + 252, fuse + 12, 4), "all are read at once");

	n = read_fuses(0, b, 257) == UDI_STAT_NOT_UNDERSTOOD;
	n += read_fuses(256, b, 1) == UDI_STAT_NOT_UNDERSTOOD;
	n += read_fuses(255, b, 2) == UDI_STAT_NOT_UNDERSTOOD;
	n += read_fuses(~0u, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
	n += read_fuses(0, NULL, 0) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(UDI_GIO_OP_READ, 0, 1, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(UDI_GIO_OP_WRITE, 0, 0, b, 4) == UDI_STAT_NOT_SUPPORTED;
	n += request(SYSREG_GIO_OP_UPDATE, 0, 0, b, 8) == UDI_STAT_NOT_SUPPORTED;
	qt_check(n == 8, "what is not there is refused, and so are writes");

	/* A slow answer, and none. */
	qt_inject("sid", 0, 0x40, 2, 50);
	from = qt_now();
	n = read_fuses(4, b, 8) == UDI_OK && !memcmp(b, fuse + 4, 8) && !qt_injections_left();
	qt_check(n && qt_now() - from > 2 * MS && qt_now() - from < 6 * MS, "the driver waits %u us for a slow answer",
		 (unsigned)((qt_now() - from) / US));
	qt_inject("sid", 0, 0x40, 2, ~0u);
	from = qt_now();
	n = read_fuses(0, b, 16) == UDI_STAT_HW_PROBLEM;
	qt_check(n && qt_now() - from > 250 * MS && qt_now() - from < 550 * MS, "it gives up after %u ms",
		 (unsigned)((qt_now() - from) / MS));

	/* Unbind while it waits, with more behind. */
	for (at = n = 0; at < 9; at++)
		n += !mk_gio_start(0, (int)at, UDI_GIO_OP_READ, at, b + at, 1);
	qt_run(5000);
	from = qt_now();
	qt_unbind_start("sxisysreg");
	qt_check(n == 9 && QT_WAIT(qt_unbound(), 100) && qt_now() - from < 10 * MS, "unbound while it waits, after %u us",
		 (unsigned)((qt_now() - from) / US));
	for (at = n = 0; at < 9; at++) {
		size = 0;
		n += mk_gio_done(0, (int)at, &size, NULL) && size == UDI_STAT_TERMINATED;
	}
	qt_check(n == 9, "%u requests are terminated", n);
	qt_inject("sid", 0, 0x40, 0, 0);
	qt_rescan();
	if (bound("sxisysreg", "again"))
		qt_check(read_fuses(0, b, 16) == UDI_OK && !memcmp(b, fuse, 16), "the chip ID is right");

	qt_inject("sid", 0, 0x40, 0xffffffff, 1);
	qt_check(refused("sxisysreg"), "not bound: nothing on the bus");
}

/* ---- system control and CPU configuration ------------------------------------------------- */

static const struct qt_device h3_control = {
	.name = "syscon", .compatible = { "allwinner,sun8i-h3-system-control" },
	.regs = { { .base = 0x01c00000, .size = 0x1000, .widths = 4 } },
};
/* The device tree's node ends at 0x30. This one has all of the model. */
static const struct qt_device r40_control = {
	.name = "syscon", .compatible = { "allwinner,sun8i-r40-system-control", "allwinner,sun4i-a10-system-control" },
	.regs = { { .base = 0x01c00000, .size = 0x400, .widths = 4 } },
};
static const struct qt_device r40_control_dt = {
	.name = "syscon", .compatible = { "allwinner,sun8i-r40-system-control", "allwinner,sun4i-a10-system-control" },
	.regs = { { .base = 0x01c00000, .size = 0x30, .widths = 4 } },
};
/* Linux has no name for this block of the H3. */
static const struct qt_device h3_cpucfg = {
	.name = "cpucfg", .compatible = { "allwinner,sun8i-h3-cpucfg" },
	.regs = { { .base = 0x01f01c00, .size = 0x400, .widths = 4 } },
};

static unsigned update(uint32_t offset, uint32_t mask, uint32_t value)
{
	uint8_t b[8];

	put32(b, mask);
	put32(b + 4, value);
	return request(SYSREG_GIO_OP_UPDATE, offset, 0, b, 8);
}

/* A register through the driver, or 0xdeadbeef if it refuses. */
static uint32_t word(uint32_t offset)
{
	uint8_t b[4];
	unsigned status = request(UDI_GIO_OP_READ, offset, 0, b, 4);

	return status == UDI_OK ? get32(b) : 0xdeadbeef;
}

/* Random changes of a register, compared with the test's own record. */
static void changes(uint32_t offset, uint32_t reset, uint32_t bits)
{
	uint32_t random[200][2], now = reset;
	unsigned i, n = 0, bad = 0;

	qt_check(word(offset) == reset && reg(offset) == reset, "register %02x is 0x%x after reset", offset, reg(offset));
	qt_pattern(random, sizeof random, offset + 1);
	for (i = 0; i < 200; i++) {
		uint32_t mask = random[i][0], value = random[i][1];

		if (i < 32)
			mask = 1u << i;
		if (i < 32 ? !(mask & bits) : i % 4 == 0 && mask & ~bits) {
			bad += update(offset, mask, value) == UDI_STAT_NOT_UNDERSTOOD && reg(offset) == now;
			n++;
			continue;
		}
		if (!(mask &= bits))
			mask = bits;
		now = (now & ~mask) | (value & mask);
		if (qt_fault("other-writer") && i == 150)
			set_reg(offset, reg(offset) ^ (bits & ~mask));
		bad += update(offset, mask, value) == UDI_OK && reg(offset) == now && word(offset) == now;
		n++;
	}
	qt_check(bad == n && n == 200, "%u of %u changes do what they should", bad, n);
	qt_check(update(offset, 0, ~0u) == UDI_STAT_NOT_UNDERSTOOD, "one of no bits is refused");
	/* Reserved bits that are set stay so. */
	set_reg(offset, ~0u);
	qt_check(update(offset, bits, 0) == UDI_OK && reg(offset) == ~bits && ~bits, "the bits %08x of others are kept", ~bits);
	set_reg(offset, now);
}

/* Only the listed registers can be reached. */
static void only(const uint32_t *offsets, unsigned count, uint32_t limit)
{
	uint8_t b[8] = { 0 };
	uint32_t at;
	unsigned i, n = 0, want = 0, can = 0;

	for (at = 0; at < limit; at++) {
		for (i = 0; i < count && offsets[i] != at; i++)
			;
		if (i < count) {
			can++;
			continue;
		}
		want++;
		n += request(UDI_GIO_OP_READ, at, 0, b, 4) == UDI_STAT_NOT_UNDERSTOOD &&
			update(at, 1, 1) == UDI_STAT_NOT_UNDERSTOOD;
	}
	qt_check(n == want && can == count, "%u of %u other addresses are refused", n, want);
	for (i = n = 0; i <= 8; i++) {
		n += i != 4 && request(UDI_GIO_OP_READ, offsets[0], 0, b, i) == UDI_STAT_NOT_UNDERSTOOD;
		n += i != 8 && request(SYSREG_GIO_OP_UPDATE, offsets[0], 0, b, i) == UDI_STAT_NOT_UNDERSTOOD;
	}
	n += request(UDI_GIO_OP_READ, offsets[0], 1, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(UDI_GIO_OP_WRITE, offsets[0], 0, b, 4) == UDI_STAT_NOT_SUPPORTED;
	n += request(SYSREG_GIO_OP_UPDATE + 1, offsets[0], 0, b, 8) == UDI_STAT_NOT_SUPPORTED;
	qt_check(n == 19, "so are wrong sizes and other operations");
}

static void h3_syscon(void)
{
	static const uint32_t has[] = { 0x24, 0x30 };
	unsigned i, n = 0;

	if (!bound("sxisysreg", "at first"))
		return;
	changes(0x30, 0x58000, 0xffffbfff);
	/* The model's version is 0. A chip's is not. */
	qt_inject("syscon", 0, 0x24, 0x00000101, 1);
	qt_check(word(0x24) == 0x101 && !qt_injections_left() && word(0x24) == 0, "the version is read");
	qt_check(update(0x24, 1, 1) == UDI_STAT_NOT_UNDERSTOOD, "and cannot be changed");
	/* The model keeps what is written to the addresses up to this one. */
	for (i = 0; i <= 0x30; i += 4)
		set_reg(i, i * 0x10001 + 7);
	only(has, 2, 0x1100);
	for (i = 0; i <= 0x30; i += 4)
		n += i == 0x24 || reg(i) == i * 0x10001 + 7;
	qt_check(n == 13, "nothing else has changed");
	qt_unbind("sxisysreg");
	qt_check(reg(0x30) == 0x30 * 0x10001 + 7, "unbinding changes nothing");
	qt_inject("syscon", 0, 0x24, 0xffffffff, 1);
	qt_check(refused("sxisysreg"), "not bound: nothing on the bus");
}

static void r40_syscon(void)
{
	static const uint32_t has[] = { 0x04, 0x00, 0x24, 0xbc };
	bool all = qt_case->devices[0]->regs[0].size > 0xbc;

	if (!bound("sxisysreg", "at first"))
		return;
	changes(0x04, 0x1300, 0x80001331);
	qt_check(reg(0x24) == 0 && word(0x24) == 0x17018000 && reg(0x24) == 0, "the version is 0x1701, and locked again");
	set_reg(0x24, 0x8000);
	qt_check(word(0x24) == 0x17018000 && reg(0x24) == 0x17018000, "if it was not locked it stays so");
	set_reg(0xbc, 0x4a001000);
	qt_check(word(0xbc) == (all ? 0x4a001000 : 0xdeadbeef), "the entry of the other CPUs %s", all ? "is read" : "is out of reach");
	qt_check(update(0xbc, 1, 1) == UDI_STAT_NOT_UNDERSTOOD && update(0x24, 0x8000, 0) == UDI_STAT_NOT_UNDERSTOOD &&
		 reg(0xbc) == 0x4a001000, "neither can be changed");
	/* The model does not have register 0, so it is only shown to be listed. */
	qt_check(update(0x00, 0x80000000, 0) == UDI_STAT_NOT_UNDERSTOOD, "register 00 has no bit 31");
	only(has, all ? 4 : 3, all ? 0x500 : 0xbc);
	qt_unbind("sxisysreg");
	qt_check(reg(0xbc) == 0x4a001000, "unbinding changes nothing");
}

/* Lines of the log that are not the trace's: complaints about the driver. */
static unsigned other_lines(const char *model)
{
	FILE *log = fopen(qt_path("guest-errors.log"), "r");
	char line[300];
	unsigned n = 0;

	qt_qemu_finish();
	while (log && fgets(line, sizeof line, log))
		if (!strstr(line, model)) {
			qt_log("%s", line);
			n++;
		}
	if (log)
		fclose(log);
	return n;
}

static void cpus(void)
{
	static const struct { uint32_t offset, value; } reset[] = {
		{ 0x000, 1 }, { 0x040, 3 }, { 0x044, 0 }, { 0x048, 1 }, { 0x080, 3 }, { 0x084, 0 }, { 0x088, 1 },
		{ 0x0c0, 3 }, { 0x0c4, 0 }, { 0x0c8, 1 }, { 0x100, 3 }, { 0x104, 0 }, { 0x108, 1 }, { 0x140, 1 },
		{ 0x144, 0x10f }, { 0x184, 0x20 }, { 0x1a0, 0 }, { 0x1a4, 0 },
	};
	uint32_t has[18], offsets[8], values[8];
	unsigned i, n = 0, writes;

	if (!bound("sxisysreg", "at first"))
		return;
	for (i = 0; i < 18; i++) {
		has[i] = reset[i].offset;
		n += word(has[i]) == reset[i].value && reg(has[i]) == reset[i].value;
	}
	qt_check(n == 18, "%u of 18 registers are as after a reset", n);
	set_reg(0x184, 0x15f);
	set_reg(0x1a0, 0xaa161234);
	set_reg(0x1a4, qt_fault("other-writer") ? 0x40008001 : 0x40008000);
	qt_check(word(0x184) == 0x15f && word(0x1a0) == 0xaa161234 && word(0x1a4) == 0x40008000, "changes are seen");
	qt_check(traced("allwinner_cpucfg_write", offsets, values, 8) == 3 && offsets[2] == 0x1a4 && values[0] == 0x15f,
		 "QEMU has traced the writes of the test");
	for (i = n = 0; i < 18; i++)
		n += update(has[i], 1, 1) == UDI_STAT_NOT_UNDERSTOOD && update(has[i], ~0u, ~0u) == UDI_STAT_NOT_UNDERSTOOD;
	qt_check(n == 18, "none can be changed");
	only(has, 18, 0x500);
	qt_unbind("sxisysreg");
	qt_rescan();
	bound("sxisysreg", "again");
	writes = traced("allwinner_cpucfg_write", offsets, values, 8);
	qt_check(writes == 0, "the driver has written %u registers, so no CPU was reset or started", writes);
	qt_check(!other_lines("allwinner_cpucfg_write"), "the model has reported no guest error");
}

const struct qt_case qt_cases[] = {
	{ .name = "h3-timers", .board = &orangepi_pc, .devices = QT_DEVICES(&h3_timer), .run = every_timer },
	{ .name = "a10-timers", .board = &cubieboard, .devices = QT_DEVICES(&a10_timer), .run = every_timer },
	{ .name = "r40-timers", .board = &bpim2u, .devices = QT_DEVICES(&a10_timer), .run = every_timer },
	{ .name = "long", .board = &orangepi_pc, .devices = QT_DEVICES(&h3_timer), .run = long_periods,
	  .max_step_us = 60000000 },
	{ .name = "refusals", .board = &cubieboard, .devices = QT_DEVICES(&a10_shared), .run = refusals },
	{ .name = "inflight", .board = &cubieboard, .devices = QT_DEVICES(&a10_timer), .run = inflight },
	{ .name = "odd-timers", .board = &cubieboard, .devices = QT_DEVICES(&odd), .run = odd_timers },
	{ .name = "fuses", .board = &orangepi_pc, .devices = QT_DEVICES(&h3_sid), .run = fuses,
	  .args = QT_LIST("-global", "allwinner-sid.identifier=" CHIP_ID) },
	{ .name = "h3-control", .board = &orangepi_pc, .devices = QT_DEVICES(&h3_control), .run = h3_syscon },
	{ .name = "r40-control", .board = &bpim2u, .devices = QT_DEVICES(&r40_control), .run = r40_syscon },
	{ .name = "r40-control-dt", .board = &bpim2u, .devices = QT_DEVICES(&r40_control_dt), .run = r40_syscon },
	{ .name = "cpus", .board = &orangepi_pc, .devices = QT_DEVICES(&h3_cpucfg), .run = cpus,
	  .args = QT_LIST("-trace", "allwinner_cpucfg_write"), .guest_errors = "the log holds the trace of register writes" },
	{0}
};
