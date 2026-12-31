/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_cadence_ttc on the timers of xilinx-zynq-a9 and xlnx-zcu102. Times are
 * compared with QEMU's virtual clock, and settings with the registers.
 *
 * The model stops QEMU for good if a timer expires at a time that is not a whole
 * nanosecond, while the virtual clock stands still as it does here: it sets its
 * alarm for "now" again and again. With accesses at whole microseconds, which is
 * all that this host does, that cannot happen to a period of m microseconds if
 * 133 * m clocks are a whole number of ticks. All periods here that expire are of
 * this kind. Past 131 ms the model needs accesses at whole milliseconds, too, so
 * the long periods are multiples of the steps in which the test lets time pass.
 */
#include <string.h>
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include "boards/xilinx-zynq-a9.h"
#include "osdep/host.h"
#include "mk_gio.h"
#include "../../../drivers/common/timer/timer_gio.h"

/* of the first timer. The next is 4 further. */
#define CLOCK		0x00
#define CONTROL		0x0c
#define VALUE		0x18
#define INTERVAL	0x24
#define ISR		0x54
#define IER		0x60

#define HZ	133000000	/* QEMU's, on every board */
#define US	1000ull		/* ns */
#define MS	1000000ull
#define SECOND	1000000000ull
#define LONGEST	(65535ull << 16)	/* clocks */

struct state {
	uint32_t mode, count;
	uint64_t elapsed, period;
};

static uint32_t reg(int unit, unsigned timer, unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[unit]->regs[0].base + offset + 4 * timer, 4, QT_LITTLE);
}

static void poke(int unit, unsigned timer, unsigned offset, uint32_t value)
{
	qt_write(qt_case->devices[unit]->regs[0].base + offset + 4 * timer, 4, QT_LITTLE, value);
}

static bool off(int unit, unsigned timer) { return reg(unit, timer, CONTROL) == 0x21; }

static unsigned request(int unit, unsigned op, uint32_t timer, uint32_t high, void *buf, unsigned long len)
{
	return mk_gio(unit, op, (unsigned long)high << 32 | timer, buf, len, 1000);
}

static unsigned start(int unit, unsigned timer, unsigned mode, uint64_t ns)
{
	uint32_t time[2] = { (uint32_t)(ns / SECOND), (uint32_t)(ns % SECOND) };

	return request(unit, TIMER_GIO_OP_START, timer, mode, time, sizeof time);
}

static unsigned stop(int unit, unsigned timer) { return request(unit, TIMER_GIO_OP_STOP, timer, 0, NULL, 0); }

static struct state look(int unit, unsigned timer)
{
	uint32_t w[6];

	if (request(unit, TIMER_GIO_OP_READ, timer, 0, w, sizeof w) != UDI_OK)
		qt_fatal("READ failed");
	return (struct state){ w[0], w[1], w[2] * SECOND + w[3], w[4] * SECOND + w[5] };
}

static unsigned events(int unit) { return mk_gio_events(unit, NULL); }
static uint64_t distance(uint64_t a, uint64_t b) { return a > b ? a - b : b - a; }

/* ---- settings ------------------------------------------------------------------ */

/* The smallest prescaler with which the period fits, and the nearest number of
 * ticks. */
static bool set_for(int unit, unsigned timer, uint64_t ns, long double *tick)
{
	long double clocks = (long double)ns * HZ / 1e9L;
	unsigned pre = 0, ticks;

	clocks = (long double)(uint64_t)(clocks + 0.5L);
	while ((unsigned)(clocks / (1u << pre) + 0.5L) > 65535)
		pre++;
	ticks = (unsigned)(clocks / (1u << pre) + 0.5L);
	*tick = (1u << pre) * 1e9L / HZ;
	return reg(unit, timer, CLOCK) == (pre ? (pre - 1) << 1 | 1 : 0) && reg(unit, timer, INTERVAL) == ticks - 1 &&
	       reg(unit, timer, CONTROL) == 0x22;
}

/* Periods of all kinds: only the registers and what READ says of them */
static void settings(int unit, unsigned timer)
{
	static const uint64_t some[] = { 10 * US, 12345, 99999, 492736, 492742, 985474, 7654321, 100 * MS + 1, 333333333,
					 SECOND, 1234567890, 5 * SECOND, 16 * SECOND + 142857142, 32292494000 };
	unsigned i, right = 0, n = sizeof some / sizeof *some;
	uint32_t w[4];
	uint64_t least, most;
	long double tick;

	for (i = 0; i < n; i++) {
		bool ok = start(unit, timer, TIMER_GIO_REPEAT, some[i]) == UDI_OK && set_for(unit, timer, some[i], &tick);
		struct state s = look(unit, timer);

		if (ok && s.mode == TIMER_GIO_REPEAT && distance(s.period, some[i]) <= tick / 2 + 5)
			right++;
		else
			qt_log("%llu ns: %x %x, %llu", (unsigned long long)some[i], reg(unit, timer, CLOCK),
			       reg(unit, timer, INTERVAL), (unsigned long long)s.period);
	}
	qt_check(right == n, "%u of %u periods have the best prescaler and interval", right, n);
	qt_check(request(unit, TIMER_GIO_OP_LIMITS, timer, 0, w, sizeof w) == UDI_OK, "LIMITS");
	least = w[0] * SECOND + w[1];
	most = w[2] * SECOND + w[3];
	qt_check(least == 10 * US && distance(most, (uint64_t)(LONGEST * 1e9L / HZ)) < 2, "periods from %llu ns to %llu ns",
		 (unsigned long long)least, (unsigned long long)most);
	qt_check(start(unit, timer, TIMER_GIO_ONCE, most) == UDI_OK && start(unit, timer, TIMER_GIO_ONCE, most + 20) ==
		 UDI_STAT_NOT_UNDERSTOOD && start(unit, timer, TIMER_GIO_ONCE, least) == UDI_OK &&
		 start(unit, timer, TIMER_GIO_ONCE, least - 20) == UDI_STAT_NOT_UNDERSTOOD, "and no others");
	qt_run(1000);
	qt_check(look(unit, timer).count == 1 && off(unit, timer), "the shortest one expires");
}

/* ---- time ------------------------------------------------------------------------ */

struct period { uint64_t ns; unsigned count; };
static const struct period short_ones[] = { { 100 * US, 50 }, { MS, 50 }, { 3 * MS, 20 }, { 16 * MS, 5 }, {0} };
static const struct period long_ones[] = { { 256 * MS, 5 }, { 4096 * MS, 2 }, { 16384 * MS, 1 }, {0} };

static void periods(int unit, unsigned timer, const struct period *p)
{
	uint64_t step = qt_case->max_step_us * US;

	for (; p->ns; p++) {
		unsigned before = events(unit), n;
		unsigned long interrupts = qt_interrupts(qt_case->devices[unit]->name);
		uint64_t began, took;
		struct state s;
		long double tick;
		bool set;

		if (start(unit, timer, TIMER_GIO_REPEAT, p->ns) != UDI_OK)
			qt_fatal("START failed");
		began = qt_now();
		set = set_for(unit, timer, p->ns, &tick);
		if (qt_fault("other-period"))		/* a whole number of us again */
			start(unit, timer, TIMER_GIO_REPEAT, p->ns * 2);
		s = look(unit, timer);
		while ((n = events(unit) - before) < p->count && qt_now() - began < p->ns * p->count + 500 * MS)
			qt_run(step / US);
		if (n < p->count) {
			qt_check(false, "only %u expiries of %u", n, p->count);
			break;
		}
		took = qt_now() - began;
		interrupts = qt_interrupts(qt_case->devices[unit]->name) - interrupts;
		qt_check(set && s.mode == TIMER_GIO_REPEAT && !s.count && s.period == p->ns && n == p->count && interrupts == n &&
			 took >= p->ns * n && took <= p->ns * n + step,
			 "timer %u, %llu ns: %u expiries with %lu interrupts took %llu ns", timer, (unsigned long long)p->ns, n,
			 interrupts, (unsigned long long)took);
	}
	stop(unit, timer);
}

/* Time as a client would tell it: it never goes back and keeps up. */
static void clocks(int unit, unsigned timer)
{
	const char *name = qt_case->devices[unit]->name;
	uint64_t began, told = 0, before, worst = 0, distant;
	unsigned i, back = 0;
	struct state s;

	start(unit, timer, TIMER_GIO_REPEAT, MS);
	began = qt_now();
	for (i = 0; i < 1000; i++) {
		before = told;
		s = look(unit, timer);
		told = s.count * s.period + s.elapsed;
		back += told < before || s.elapsed >= s.period;
		distant = distance(told, qt_now() - began);
		worst = distant > worst ? distant : worst;
		qt_run(37 + i % 50);
	}
	qt_check(!back && s.count > 50, "the time never went back in %u periods", s.count);
	qt_check(worst <= 31, "and was at most %llu ns off", (unsigned long long)worst);	/* a tick */
	qt_inject(name, 0, VALUE + 4 * timer, 33250, 1);
	s = look(unit, timer);
	qt_check(!qt_injections_left() && !s.elapsed, "a counter beyond its end is not a time");

	/* Reading the flag clears it. So a READ that sees an expiry before its
	 * interrupt is delivered has to do the interrupt's work. */
	QT_WAIT(look(unit, timer).elapsed < 100 * US, 10);
	i = look(unit, timer).count;
	qt_hold_interrupts(true);
	back = events(unit);
	qt_run(2500);
	s = look(unit, timer);
	qt_check(s.count == i + 1 && events(unit) == back + 1 && s.elapsed < MS, "READ counts an expiry whose interrupt is held up, and tells the client");
	qt_hold_interrupts(false);
	qt_run(100);
	s = look(unit, timer);
	qt_check(s.count == i + 1 && events(unit) == back + 1, "and nobody counts it twice");
	/* As if it came while the driver reads: the counter is at its end, then the
	 * flag is set. The time belongs to the new period. */
	qt_inject(name, 0, VALUE + 4 * timer, 33249, 1);
	qt_inject_also(name, 0, ISR + 4 * timer, 1, 1);
	s = look(unit, timer);
	qt_check(!qt_injections_left() && s.count == i + 2 && s.elapsed < 900 * US, "one during READ gives %llu ns of the next period",
		 (unsigned long long)s.elapsed);
	stop(unit, timer);
}

static void once(int unit, unsigned timer)
{
	unsigned before = events(unit);
	uint64_t began = qt_now(), took;
	struct state s;

	qt_check(start(unit, timer, TIMER_GIO_ONCE, 4 * MS) == UDI_OK && look(unit, timer).mode == TIMER_GIO_ONCE, "once");
	qt_check(QT_WAIT(events(unit) != before, 100), "it expires");
	took = qt_now() - began;
	qt_check(took >= 4 * MS && took <= 4 * MS + qt_case->max_step_us * US && off(unit, timer), "after %llu ns, and is off",
		 (unsigned long long)took);
	if (qt_fault("restarted")) {
		poke(unit, timer, IER, 0);	/* else its interrupt would stop it */
		poke(unit, timer, CONTROL, 0x22);
	}
	qt_run(50000);
	s = look(unit, timer);
	qt_check(events(unit) == before + 1 && s.mode == TIMER_GIO_STOPPED && s.count == 1 && !s.elapsed && off(unit, timer) &&
		 s.period == 4 * MS, "for good");

	before = events(unit);
	qt_hold_interrupts(true);
	start(unit, timer, TIMER_GIO_ONCE, MS);
	qt_run(1500);
	s = look(unit, timer);
	qt_check(s.mode == TIMER_GIO_STOPPED && s.count == 1 && events(unit) == before + 1 && off(unit, timer),
		 "READ sees the end before the interrupt, and stops the timer");
	start(unit, timer, TIMER_GIO_ONCE, MS);
	qt_run(1500);
	qt_check(start(unit, timer, TIMER_GIO_ONCE, 20 * MS) == UDI_OK, "START before the interrupt");
	qt_hold_interrupts(false);
	qt_run(10000);
	s = look(unit, timer);
	qt_check(events(unit) == before + 1 && s.mode == TIMER_GIO_ONCE && !s.count, "the old expiry is not counted");
	stop(unit, timer);
	qt_check(off(unit, timer) && look(unit, timer).mode == TIMER_GIO_STOPPED, "STOP");
}

static void stops(int unit, unsigned timer)
{
	unsigned before;
	uint64_t began;
	struct state s;

	start(unit, timer, TIMER_GIO_REPEAT, 16 * MS);
	qt_run(5000);
	s = look(unit, timer);
	qt_check(distance(s.elapsed, 5 * MS) < 482, "on the way: %llu ns", (unsigned long long)s.elapsed);
	before = events(unit);
	start(unit, timer, TIMER_GIO_REPEAT, 16 * MS);
	began = qt_now();
	QT_WAIT(events(unit) != before, 40);
	qt_check(qt_now() - began >= 16 * MS && qt_now() - began <= 16 * MS + qt_case->max_step_us * US, "START begins from zero");
	qt_check(stop(unit, timer) == UDI_OK && off(unit, timer), "STOP");
	before = events(unit);
	qt_run(40000);
	s = look(unit, timer);
	qt_check(events(unit) == before && s.mode == TIMER_GIO_STOPPED && s.count == 1, "it has stopped");
}

static void refusals(int unit)
{
	static const struct { uint32_t op, timer, high, s, ns, len; unsigned status; } bad[] = {
		{ TIMER_GIO_OP_START, 2, 0, 1, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 2, 3, 1, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 3, 1, 1, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 2, 1, 1, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 2, 1, 1, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 2, 1, 0, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 2, 1, 0, 1000000000, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 2, 1, 32, 999999999, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 2, 1, 0xffffffff, 0xffffffff, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 2, 1, 0xffffffff, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_STOP, 3, 0, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_STOP, 0x40000000, 0, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_READ, 2, 0, 0, 0, 20, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_READ, 2, 1, 0, 0, 24, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_LIMITS, 2, 0, 0, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 2, 0, 0, 0, 8, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_CUSTOM + 9, 2, 0, 0, 0, 0, UDI_STAT_NOT_SUPPORTED },
	};
	unsigned i, refused = 0;
	struct state s;

	start(unit, 2, TIMER_GIO_REPEAT, 128 * MS);
	for (i = 0; i < sizeof bad / sizeof *bad; i++) {
		uint32_t w[6] = { bad[i].s, bad[i].ns };

		refused += request(unit, bad[i].op, bad[i].timer, bad[i].high, w, bad[i].len) == bad[i].status;
	}
	s = look(unit, 2);
	qt_check(refused == i && s.mode == TIMER_GIO_REPEAT && s.period == 128 * MS,
		 "%u of %u bad requests are refused and change nothing", refused, i);
	stop(unit, 2);
}

/* ---- several at once -------------------------------------------------------------- */

static void together(int units)
{
	static const uint64_t period[3] = { 2 * MS, 3 * MS, 16 * MS };
	uint32_t count[8][3];
	unsigned right = 0, all[8], t;
	int u;

	for (u = 0; u < units; u++) {
		all[u] = events(u);
		for (t = 0; t < 3; t++)
			start(u, t, TIMER_GIO_REPEAT, period[(t + (unsigned)u) % 3]);
	}
	qt_run(97000);
	for (u = 0; u < units; u++)
		for (t = 0; t < 3; t++) {
			count[u][t] = look(u, t).count;
			right += count[u][t] == 97 * MS / period[(t + (unsigned)u) % 3];
			all[u] += count[u][t];
			stop(u, t);
		}
	for (u = 0; u < units; u++)
		right += all[u] == events(u);
	qt_check(right == 4u * (unsigned)units, "%d timers together, each with its interrupt: %u, %u and %u expiries",
		 3 * units, count[0][0], count[0][1], count[0][2]);
}

/* Periods of 1 ms in which interrupts arrive and the driver's region does not
 * run. */
static void outrun(unsigned periods)
{
	while (periods--) {
		qt_clock_step(MS);
		qt_run_isrs();
	}
}

static void overrun(void)
{
	static uint32_t w[8][6];
	unsigned status, before = events(0), i, n = 0;
	unsigned long interrupts;
	struct state s;

	start(0, 0, TIMER_GIO_REPEAT, 10 * US);
	qt_run(5000);
	for (i = 0; i < 8; i++)
		mk_gio_start(0, (int)i, TIMER_GIO_OP_READ, 0, w[i], 24);
	qt_run(5000);
	for (i = 0; i < 8; i++)
		n += mk_gio_done(0, (int)i, &status, NULL) && status == UDI_OK;
	stop(0, 0);
	qt_check(n == 8 && events(0) - before == 1000, "the shortest period: %u events in 10 ms", events(0) - before);

	/* The second interrupt finds no control block to spare. The driver leaves its
	 * flag for later, where the third expiry adds nothing: one is missed. */
	before = events(0);
	interrupts = qt_interrupts(NULL);
	start(0, 0, TIMER_GIO_REPEAT, MS);
	outrun(3);
	n = qt_interrupts(NULL) - interrupts == 2 && !(reg(0, 0, IER) & 1);
	qt_run(100);
	s = look(0, 0);
	n += s.count == 2 && events(0) == before + 2 && reg(0, 0, IER) & 1;
	i = events(0);
	qt_run(10000);
	s = look(0, 0);
	n += s.count == 12 && events(0) == i + 10;
	qt_check(n == 3, "interrupts outrun the region, and the timer goes on: %u expiries, %u events", s.count, events(0) - before);

	/* A timer that runs once stops without the region. */
	before = events(0);
	start(0, 1, TIMER_GIO_ONCE, MS);
	start(0, 0, TIMER_GIO_ONCE, 2 * MS);
	outrun(2);
	n = off(0, 0) && off(0, 1);
	outrun(3);
	qt_run(3000);
	n += look(0, 0).count == 1 && look(0, 1).count == 1 && events(0) == before + 2;
	qt_check(n == 2, "two that run once are off before the region runs, and expired once");
}

static void unbind(int units)
{
	static uint32_t time[2] = { 0, 1000000 }, w[8][6];
	unsigned status, ok = 0, terminated = 0, quiet = 0, t;
	int i, u;

	for (u = 0; u < units; u++)
		for (t = 0; t < 3; t++)
			start(u, t, TIMER_GIO_REPEAT, MS);
	qt_run(5000);
	for (i = 0; i < 8; i++)
		mk_gio_start(0, i, i & 1 ? TIMER_GIO_OP_START : TIMER_GIO_OP_READ,
			     (unsigned long)(i % 3) | (i & 1 ? (unsigned long)TIMER_GIO_REPEAT << 32 : 0), i & 1 ? time : w[i],
			     i & 1 ? 8 : 24);
	qt_unbind("cdnsttc");
	for (i = 0; i < 8; i++)
		if (mk_gio_done(0, i, &status, NULL)) {
			ok += status == UDI_OK;
			terminated += status == UDI_STAT_TERMINATED;
		}
	qt_check(ok + terminated == 8, "unbinding answered 8 requests, %u of them as terminated", terminated);
	for (u = 0; u < units; u++)
		for (t = 0; t < 3; t++)
			quiet += off(u, t) && !reg(u, t, IER);
	qt_check(quiet == 3 * (unsigned)units, "%u timers are off, with their interrupts", quiet);
}

/* ---- cases -------------------------------------------------------------------------- */

static bool bound(int units)
{
	return qt_check(qt_bound("cdnsttc") == (unsigned)units && mk_gio_units() == units && mk_gio_size(0) == 3,
			"the driver and its client are bound to %d devices with 3 timers", units);
}

static void all(int units)
{
	int unit;
	unsigned t;

	if (!bound(units))
		return;
	for (unit = 0; unit < units; unit++)
		for (t = 0; t < 3; t++) {
			if (units > 2 && (unsigned)unit % 3 != t)
				continue;		/* the four TTCs are alike */
			qt_log("%s, timer %u", qt_case->devices[unit]->name, t);
			settings(unit, t);
			periods(unit, t, short_ones);
			clocks(unit, t);
			once(unit, t);
			stops(unit, t);
		}
	refusals(0);
	together(units);
	overrun();
	unbind(units);
}

static void zynq(void) { all(2); }
static void zynqmp(void) { all(4); }

static void slow(void)
{
	if (bound(2)) {
		periods(0, 0, long_ones);
		periods(1, 2, long_ones);
	}
}

/* ---- a device that goes, and wrong ones ------------------------------------------------ */

#define TTC(id, address, first, ...) {						\
	.name = id, .compatible = { "cdns,ttc" },				\
	.regs = { { .base = address, .size = 0x1000, .widths = 4 } },		\
	.irqs = { QT_LINE(first), QT_LINE(first + 1), QT_LINE(first + 2) },	\
	.attrs = { __VA_ARGS__ } }
#define RATE(hz)	QT_U32("plat_clock_frequency", hz)

static struct qt_device fickle = TTC("ttc0", ZYNQ_TTC0, 10, RATE(HZ));

static bool absent(void)
{
	qt_rescan();
	QT_WAIT(false, 10);
	return !qt_bound("cdnsttc") && !mk_gio_units();
}

static void gone(void)
{
	struct qt_irq irq = fickle.irqs[2];
	uint32_t w[6];

	if (!bound(1))
		return;
	qt_check(start(0, 1, TIMER_GIO_REPEAT, 64 * MS) == UDI_OK, "it runs");
	qt_inject(fickle.name, 0, CONTROL + 4, 0xffffffff, 3);
	qt_check(request(0, TIMER_GIO_OP_READ, 1, 0, w, 24) == UDI_STAT_HW_PROBLEM &&
		 start(0, 1, TIMER_GIO_ONCE, MS) == UDI_STAT_HW_PROBLEM && stop(0, 1) == UDI_STAT_HW_PROBLEM &&
		 !qt_injections_left(), "requests fail when nothing answers");
	qt_check(start(0, 1, TIMER_GIO_ONCE, MS) == UDI_OK && QT_WAIT(events(0) == 1, 10), "and work again");
	qt_inject(fickle.name, 0, CONTROL, 0xffffffff, ~0u);
	qt_check(absent(), "not bound: nothing on the bus");
	qt_inject(fickle.name, 0, INTERVAL + 8, 0, ~0u);
	qt_check(absent(), "not bound: the third timer keeps no interval");
	qt_inject(fickle.name, 0, INTERVAL, 0, 0);
	fickle.attrs[0].value = 999999;
	qt_check(absent(), "not bound: a clock below 1 MHz");
	fickle.attrs[0].value = 1000000001;
	qt_check(absent(), "not bound: one above 1 GHz");
	fickle.attrs[0].name = "clock";
	qt_check(absent(), "not bound: no clock");
	fickle.attrs[0] = (struct qt_attr)RATE(HZ);
	fickle.regs[0].size = 0x68;
	qt_check(absent(), "not bound: too few registers");
	fickle.regs[0].size = 0x1000;
	fickle.irqs[2] = (struct qt_irq){0};
	qt_check(absent(), "not bound: two interrupts");
	fickle.irqs[2] = irq;
	qt_rescan();
	qt_check(QT_WAIT(mk_gio_units() == 1, 10) && start(0, 2, TIMER_GIO_ONCE, MS) == UDI_OK && QT_WAIT(events(0) == 1, 10),
		 "it binds again and works");
}

/* Another device pulls the same line, which must not disturb the timer. */
static bool foreign;
static bool shared_line(void) { return foreign || qt_line_level(10); }
static const struct qt_device sharing = {
	.name = "ttc0", .compatible = { "cdns,ttc" }, .regs = { { .base = ZYNQ_TTC0, .size = 0x1000, .widths = 4 } },
	.irqs = { QT_ASSERTED(shared_line), QT_LINE(11), QT_LINE(12) }, .attrs = { RATE(HZ) },
};

static void other(void)
{
	unsigned before;

	if (!bound(1))
		return;
	start(0, 0, TIMER_GIO_REPEAT, 16 * MS);
	qt_run(5000);
	before = events(0);
	foreign = true;
	qt_poll();
	qt_check(qt_unclaimed() && events(0) == before, "an interrupt of another device is not claimed");
	foreign = false;
	qt_check(QT_WAIT(events(0) == before + 1, 12) && look(0, 0).count == 1, "the timer's own one still comes");
}

/* ---- boards --------------------------------------------------------------------------- */

static const struct qt_board zcu102 = {
	.name = "xlnx-zcu102", .qemu = "aarch64", .machine = "xlnx-zcu102", .args = QT_LIST("-audio", "none"),
	.intercept = { .path = "/machine/soc/gic" },
};
static const struct qt_device zynq_ttc[] = { TTC("ttc0", ZYNQ_TTC0, 10, RATE(HZ)), TTC("ttc1", ZYNQ_TTC1, 37, RATE(HZ)) };
static const struct qt_device zynqmp_ttc[] = {
	TTC("ttc0", 0xff110000, 36, RATE(HZ)), TTC("ttc1", 0xff120000, 39, RATE(HZ)),
	TTC("ttc2", 0xff130000, 42, RATE(HZ)), TTC("ttc3", 0xff140000, 45, RATE(HZ)),
};
#define ZYNQ_TTCS	.devices = QT_DEVICES(&zynq_ttc[0], &zynq_ttc[1])

const struct qt_case qt_cases[] = {
	{ .name = "zynq", .board = &xilinx_zynq_a9, ZYNQ_TTCS, .run = zynq, .max_step_us = 50 },
	{ .name = "zynq-aarch64", .board = &xilinx_zynq_a9_a64, ZYNQ_TTCS, .run = zynq, .max_step_us = 50 },
	{ .name = "zcu102", .board = &zcu102, .run = zynqmp, .max_step_us = 50,
	  .devices = QT_DEVICES(&zynqmp_ttc[0], &zynqmp_ttc[1], &zynqmp_ttc[2], &zynqmp_ttc[3]) },
	{ .name = "zynq-long", .board = &xilinx_zynq_a9, ZYNQ_TTCS, .run = slow, .max_step_us = 64000 },
	{ .name = "gone", .board = &xilinx_zynq_a9, .devices = QT_DEVICES(&fickle), .run = gone },
	{ .name = "shared", .board = &xilinx_zynq_a9, .devices = QT_DEVICES(&sharing), .run = other },
	{0}
};
