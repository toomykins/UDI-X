/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_sh_tmu on both timer units of the SH7751R. Times are compared with QEMU's
 * virtual clock, and settings with the registers. */
#include <stdio.h>
#include <string.h>
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include "boards/r2d.h"
#include "mk_gio.h"
#include "../../../drivers/common/timer/timer_gio.h"

#define TSTR	0x04
#define TCOR	0x00		/* of a timer */
#define TCNT	0x04
#define TCR	0x08
#define UNF	0x100
#define UNIE	0x20

#define MS	1000000ull	/* ns */
#define SECOND	1000000000ull

struct state {
	uint32_t mode, count;
	uint64_t elapsed, period;
};

static int unit;		/* the client under test */

static enum qt_order order(void)
{
	return qt_case->board == &r2d_eb ? QT_BIG : QT_LITTLE;
}

static uint64_t address(int device, int timer, unsigned offset)
{
	return qt_case->devices[device]->regs[0].base + 8 + 12 * (unsigned)timer + offset;
}

/* None of these reads changes anything. */
static uint32_t reg(int timer, unsigned offset)
{
	return (uint32_t)qt_read(address(unit, timer, offset), offset == TCR ? 2 : 4, order());
}

static unsigned running(int device)
{
	return (unsigned)qt_read(qt_case->devices[device]->regs[0].base + TSTR, 1, order());
}

static bool counting(int timer)
{
	return running(unit) >> timer & 1;
}

static void inject(int timer, unsigned offset, uint32_t value, unsigned count)
{
	qt_inject(qt_case->devices[unit]->name, 0, 8 + 12 * (unsigned)timer + offset, value, count);
}

static unsigned request(unsigned op, uint32_t timer, uint32_t high, void *buf, unsigned long len)
{
	return mk_gio(unit, op, (unsigned long)high << 32 | timer, buf, len, 1000);
}

static unsigned start(int timer, unsigned mode, uint64_t ns)
{
	uint32_t time[2] = { (uint32_t)(ns / SECOND), (uint32_t)(ns % SECOND) };

	return request(TIMER_GIO_OP_START, (uint32_t)timer, mode, time, sizeof time);
}

static unsigned stop(int timer)
{
	return request(TIMER_GIO_OP_STOP, (uint32_t)timer, 0, NULL, 0);
}

static struct state state_of(const uint32_t w[6])
{
	return (struct state){ w[0], w[1], w[2] * SECOND + w[3], w[4] * SECOND + w[5] };
}

static struct state look(int timer)
{
	uint32_t w[6];

	if (request(TIMER_GIO_OP_READ, (uint32_t)timer, 0, w, sizeof w) != UDI_OK)
		qt_fatal("READ failed");
	return state_of(w);
}

static unsigned events(void)
{
	return mk_gio_events(unit, NULL);
}

static uint64_t distance(uint64_t a, uint64_t b)
{
	return a > b ? a - b : b - a;
}

/* What the registers have to be for a period: the smallest prescaler with which
 * it fits in 32 bits, and the nearest number of ticks. */
static bool set_for(int timer, double seconds, double *tick)
{
	double clocks = seconds * SH4_PCLK, by = 4;
	unsigned pre = 0;

	for (; clocks / by >= 4294967296.5; by *= 4)
		pre++;
	*tick = by / SH4_PCLK * 1e9;
	return (reg(timer, TCR) & ~UNF) == (UNIE | pre) &&
		reg(timer, TCOR) == (uint32_t)((uint64_t)(clocks / by + 0.5) - 1);
}

/* 2^32 ticks of 1024 clocks: 20 hours. */
static void limits(int timer)
{
	uint32_t w[4];
	uint64_t least, most;
	double tick;

	qt_check(request(TIMER_GIO_OP_LIMITS, (uint32_t)timer, 0, w, sizeof w) == UDI_OK, "LIMITS");
	least = w[0] * SECOND + w[1];
	most = w[2] * SECOND + w[3];
	qt_check(least == 10000 && distance(most, 73300775185066ull) < 2, "periods from %llu ns to %llu ns",
		 (unsigned long long)least, (unsigned long long)most);
	qt_check(start(timer, TIMER_GIO_ONCE, most) == UDI_OK && set_for(timer, (double)most / 1e9, &tick) &&
		 reg(timer, TCOR) == 0xffffffff && look(timer).period == most &&
		 start(timer, TIMER_GIO_ONCE, most + 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 start(timer, TIMER_GIO_ONCE, least) == UDI_OK &&
		 start(timer, TIMER_GIO_ONCE, least - 100) == UDI_STAT_NOT_UNDERSTOOD, "and no others");
	qt_run(1000);
	stop(timer);
}

/* Each prescaler, at both ends of its range. */
static void prescalers(int timer)
{
	static const uint64_t ends[] = {
		286331153000, 286331154000, 1145324612000, 1145324613000, 4581298449000, 4581298450000,
		18325193796000, 18325193797000, 36000 * SECOND
	};
	unsigned i, right = 0;
	double tick;

	for (i = 0; i < sizeof ends / sizeof *ends; i++)
		right += start(timer, TIMER_GIO_REPEAT, ends[i]) == UDI_OK &&
			set_for(timer, (double)ends[i] / 1e9, &tick) &&
			(double)distance(look(timer).period, ends[i]) <= tick / 2 + 1;
	qt_check(right == i, "%u of %u long periods have the right prescaler and count", right, i);
	stop(timer);
}

/* Average over some expiries. The host sees each up to a step late. */
struct period { uint64_t ns; unsigned count; };
static const struct period short_ones[] = { { 100000, 50 }, { MS, 50 }, { 7 * MS + 654321, 5 }, {0} };
static const struct period long_ones[] = { { 200 * MS, 5 }, { 4 * SECOND, 2 }, {0} };

static void periods(int timer, const struct period *table)
{
	uint64_t step = qt_case->max_step_us * 1000ull;
	unsigned i, code = ~0u;

	for (i = 0; table[i].ns; i++) {
		uint64_t ns = table[i].ns, began, took;
		unsigned count = table[i].count, before = events();
		struct state s;
		double tick;
		bool set;

		if (start(timer, TIMER_GIO_REPEAT, qt_fault("other-period") ? ns * 11 / 10 : ns) != UDI_OK)
			qt_fatal("START failed");
		began = qt_now();
		set = set_for(timer, (double)ns / 1e9, &tick);
		s = look(timer);
		qt_check(set && s.mode == TIMER_GIO_REPEAT && !s.count && (double)distance(s.period, ns) <= tick / 2 + 1,
			 "%llu ns: TCR 0x%x, TCOR %u, really %llu ns", (unsigned long long)ns, reg(timer, TCR),
			 reg(timer, TCOR), (unsigned long long)s.period);
		if (!QT_WAIT(events() - before >= count, ns * count / MS + 500))
			qt_fatal("only %u expiries of %u", events() - before, count);
		took = qt_now() - began;
		mk_gio_events(unit, &code);
		/* The model's period is one tick shorter than the real one. */
		qt_check(events() - before == count && code == (unsigned)timer && (double)took + count * tick * 2 >= (double)(ns * count) &&
			 (double)took <= (double)(ns * count) + count * tick + (double)step + 10000, "%u of them took %llu ns", count,
			 (unsigned long long)took);
	}
	stop(timer);
}

/* Time as a client would tell it: it never goes back and keeps up. */
static void clocks(int timer)
{
	struct state s;
	uint64_t began, told = 0, before, worst = 0, off;
	unsigned i, back = 0;

	start(timer, TIMER_GIO_REPEAT, MS);
	began = qt_now();
	for (i = 0; i < 1000; i++) {
		before = told;
		s = look(timer);
		told = s.count * s.period + s.elapsed;
		back += told < before || s.elapsed >= s.period;
		off = distance(told, qt_now() - began);
		worst = off > worst ? off : worst;
		qt_run(37 + i % 50);
	}
	inject(timer, TCNT, 0xffffffff, 1);
	s = look(timer);
	qt_check(!qt_injections_left() && !s.elapsed, "a counter beyond its end is not a time");
	qt_check(!back && s.count > 50, "the time never went back in %u periods", s.count);
	qt_check(worst < 110000, "and was at most %llu ns off", (unsigned long long)worst);

	/* Held up, two expiries become one. READ still sees the last one. */
	QT_WAIT(look(timer).elapsed < 100000, 10);
	i = look(timer).count;
	qt_hold_interrupts(true);
	back = events();
	qt_run(2500);
	s = look(timer);
	qt_check(s.count == i + 1 && events() == back, "an expiry counts before its interrupt");
	/* As if it came while the driver reads: the counter is at its end, then
	 * the flag is set. The time belongs to the new period. */
	inject(timer, TCNT, 0, 1);
	s = look(timer);
	qt_check(!qt_injections_left() && s.count == i + 1 && s.elapsed < 1200000,
		 "one during READ gives %llu ns of the next period", (unsigned long long)s.elapsed);
	qt_hold_interrupts(false);
	qt_run(200);
	s = look(timer);
	qt_check(s.count == i + 1 && events() == back + 1, "and not twice");
	stop(timer);
}

static void once(int timer)
{
	unsigned before = events();
	uint64_t began = qt_now(), took;
	struct state s;

	qt_check(start(timer, TIMER_GIO_ONCE, 5 * MS) == UDI_OK && look(timer).mode == TIMER_GIO_ONCE, "once");
	qt_check(QT_WAIT(events() != before, 100), "it expires");
	took = qt_now() - began;
	qt_check(took >= 5 * MS - 1000 && took < 5 * MS + 110000, "after %llu ns", (unsigned long long)took);
	if (qt_fault("restarted"))
		qt_write(qt_case->devices[unit]->regs[0].base + TSTR, 1, order(), 1u << timer);
	qt_run(50000);
	s = look(timer);
	qt_check(events() == before + 1 && s.mode == TIMER_GIO_STOPPED && s.count == 1 && !s.elapsed &&
		 !counting(timer), "and has stopped");

	/* The interrupt is held up. */
	before = events();
	qt_hold_interrupts(true);
	start(timer, TIMER_GIO_ONCE, MS);
	qt_run(1500);
	s = look(timer);
	qt_check(s.mode == TIMER_GIO_STOPPED && s.count == 1 && events() == before, "READ sees the end first");
	/* It then belongs to a run that is over. */
	qt_check(start(timer, TIMER_GIO_ONCE, 20 * MS) == UDI_OK, "START before the interrupt");
	qt_hold_interrupts(false);
	qt_run(10000);
	s = look(timer);
	qt_check(events() == before && s.mode == TIMER_GIO_ONCE && !s.count, "the old expiry is not counted");
	qt_run(15000);
	qt_check(events() == before + 1 && look(timer).count == 1, "the new one is");
}

static void stops(int timer)
{
	unsigned before = events();
	uint64_t began;
	struct state s;

	start(timer, TIMER_GIO_REPEAT, 10 * MS);
	qt_run(5000);
	s = look(timer);
	qt_check(distance(s.elapsed, 5 * MS) < 120000, "half way: %llu ns", (unsigned long long)s.elapsed);
	start(timer, TIMER_GIO_REPEAT, 10 * MS);
	began = qt_now();
	QT_WAIT(events() != before, 20);
	qt_check(distance(qt_now() - began, 10 * MS) < 120000, "START begins from zero");
	qt_check(stop(timer) == UDI_OK && !counting(timer), "STOP");
	before = events();
	qt_run(30000);
	s = look(timer);
	qt_check(events() == before && s.mode == TIMER_GIO_STOPPED && s.count == 1, "it has stopped");
}

/* Another device on the same line. */
static bool spurious;
static void foreign(void)
{
	unsigned long interrupts = qt_interrupts(NULL);

	start(0, TIMER_GIO_REPEAT, 100 * MS);
	spurious = true;
	qt_run(200);
	spurious = false;
	qt_check(qt_unclaimed() > 0 && qt_interrupts(NULL) == interrupts && !look(0).count,
		 "an interrupt of another device is not claimed");
	stop(0);
}

static void refusals(void)
{
	uint32_t n = (uint32_t)mk_gio_size(unit);
	const struct { uint32_t op, timer, high, s, ns, len; unsigned status; } bad[] = {
		{ TIMER_GIO_OP_START, 0, 0, 1, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 3, 1, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, n, 1, 1, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0xffffffff, 1, 1, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 1, 1, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 1, 1, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 1, 0, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 1, 0, 1000000000, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 1, 0xffffffff, 0xffffffff, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 1, 0xffffffff, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_STOP, n, 0, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_READ, n, 0, 0, 0, 24, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_READ, 0, 0, 0, 0, 20, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_READ, 0, 1, 0, 0, 24, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_LIMITS, 0, 0, 0, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0, 0, 0, 0, 8, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_CUSTOM + 9, 0, 0, 0, 0, 0, UDI_STAT_NOT_SUPPORTED },
	};
	unsigned i, refused = 0;
	struct state s;

	start(0, TIMER_GIO_REPEAT, 100 * MS);
	for (i = 0; i < sizeof bad / sizeof *bad; i++) {
		uint32_t w[6] = { bad[i].s, bad[i].ns };

		refused += request(bad[i].op, bad[i].timer, bad[i].high, w, bad[i].len) == bad[i].status;
	}
	s = look(0);
	qt_check(refused == i && s.mode == TIMER_GIO_REPEAT && distance(s.period, 100 * MS) < 100 && running(unit) == 1,
		 "%u of %u bad requests are refused and change nothing", refused, i);
	stop(0);
}

static bool bound(void)
{
	return qt_check(qt_bound("shtmu") == 2 && mk_gio_units() == 2 && mk_gio_size(0) == 3 && mk_gio_size(1) == 2,
			"both units and their clients are bound, with 3 and 2 timers");
}

/* All timers of both units at different periods. None disturbs another. */
static void together(void)
{
	static const unsigned ms[2][3] = { { 3, 5, 7 }, { 11, 13, 0 } };
	unsigned i, k, right = 0, total[2];

	for (k = 0; k < 2; k++) {
		unit = (int)k;
		total[k] = events();
		for (i = 0; i < 3 - k; i++)
			start((int)i, TIMER_GIO_REPEAT, ms[k][i] * MS);
	}
	qt_run(202000);
	for (k = 0; k < 2; k++) {
		unit = (int)k;
		total[k] = events() - total[k];
		for (i = 0; i < 3 - k; i++)
			right += look((int)i).count == 202 / ms[k][i];
	}
	qt_check(right == 5, "together: %u of 5 timers expired as often as they should", right);
	/* Two that expire while the client has the event become one. */
	qt_check(total[0] == 67 + 40 + 28 && total[1] == 18 + 15, "with %u and %u events", total[0], total[1]);
	unit = 0;
	stop(1);
	right = look(0).count;
	qt_run(30000);
	qt_check(running(0) == 5 && look(0).count == right + 10, "one stops, the others go on");
}

/* A queue of requests on timers that run. */
static void unbind(void)
{
	static uint32_t time[2] = { 0, 1000000 }, w[6][6];
	unsigned status, ok = 0, terminated = 0;
	int i;

	qt_check(running(0) == 5 && running(1) == 3, "timers of both units run");
	for (i = 0; i < 6; i++)
		mk_gio_start(0, i, i & 1 ? TIMER_GIO_OP_START : TIMER_GIO_OP_READ,
			     i & 1 ? (unsigned long)TIMER_GIO_REPEAT << 32 | (unsigned)i / 2 : 0, i & 1 ? time : w[i],
			     i & 1 ? 8 : 24);
	qt_unbind("shtmu");
	for (i = 0; i < 6; i++)
		if (mk_gio_done(0, i, &status, NULL)) {
			ok += status == UDI_OK;
			terminated += status == UDI_STAT_TERMINATED;
		}
	qt_check(ok + terminated == 6, "unbinding answered 6 requests, %u of them as terminated", terminated);
	for (ok = 0, unit = 0; unit < 2; unit++)
		for (i = 0; i < 3 - unit; i++)
			ok += !(reg(i, TCR) & (UNF | UNIE));
	qt_check(!running(0) && !running(1) && ok == 5, "all timers are off, without an interrupt");
}

static void all(void)
{
	int timer;

	if (!bound())
		return;
	for (unit = 0; unit < 2; unit++) {
		for (timer = 0; timer < 3 - unit; timer++) {
			qt_log("%s, timer %d", qt_case->devices[unit]->name, timer);
			limits(timer);
			prescalers(timer);
			periods(timer, short_ones);
			once(timer);
			/* The rest is the same code for every timer. */
			if (timer == unit) {
				clocks(timer);
				stops(timer);
			}
		}
		refusals();
	}
	unit = 0;
	foreign();
	together();
	unbind();
}

/* With a coarse clock, so that the seconds pass quickly. */
static void slow(void)
{
	if (!bound())
		return;
	periods(2, long_ones);
	unit = 1;
	periods(0, long_ones);
}

/* The interrupts that QEMU's interrupt controller gets, by its trace. The host
 * cannot see the lines, only the timers' own flags. */
static unsigned traced(unsigned vector)
{
	FILE *log = fopen(qt_path("guest-errors.log"), "r");
	unsigned n = 0, v;
	char line[300], *at;

	qt_qemu_finish();
	while (log && fgets(line, sizeof line, log))
		if (strstr(line, "sh_intc_sources") && (at = strstr(line, "source 0x")) &&
		    strstr(line, " asserted") && sscanf(at, "source %x", &v) == 1 && v == vector)
			n++;
	if (log)
		fclose(log);
	return n;
}

static void lines(void)
{
	static const unsigned vector[] = { 0x400, 0x420, 0x440, 0xb00, 0xb80 };
	unsigned i, k, before[5], right = 0;

	if (!bound())
		return;
	for (i = 0; i < 5; i++) {
		unit = i / 3;
		for (k = 0; k < 5; k++)
			before[k] = traced(vector[k]);
		k = events();
		start((int)(i % 3), TIMER_GIO_ONCE, MS);
		if (!QT_WAIT(events() != k, 10))
			qt_fatal("no event");
		for (k = 0; k < 5; k++)
			right += traced(vector[k]) - before[k] == (k == i);
	}
	qt_check(right == 25, "each timer raised its own interrupt at the controller and no other");
}

/* ---- a device that goes, and wrong ones -------------------------------------------- */

/* A timer's line is the flag and its enable. */
static bool asserted(uint32_t base, int timer)
{
	return (qt_read(base + 8 + 12 * (unsigned)timer + TCR, 2, order()) & (UNF | UNIE)) == (UNF | UNIE);
}
static bool tuni0(void) { return spurious || asserted(SH4_TMU0, 0); }
static bool tuni1(void) { return asserted(SH4_TMU0, 1); }
static bool tuni2(void) { return asserted(SH4_TMU0, 2); }
static bool tuni3(void) { return asserted(SH4_TMU3, 0); }
static bool tuni4(void) { return asserted(SH4_TMU3, 1); }
/* Input capture, which the model does not have. */
static bool ticpi2(void) { return false; }

#define TMU0(...) {									\
	.name = "tmu0", .compatible = { "renesas,tmu" },				\
	.regs = { { .base = SH4_TMU0, .size = 0x30, .widths = 7 } },			\
	.irqs = { QT_ASSERTED(tuni0), QT_ASSERTED(tuni1), QT_ASSERTED(tuni2), QT_ASSERTED(ticpi2) },	\
	.attrs = { SH4_CLOCK, __VA_ARGS__ },						\
}
#define TMU3(...) {									\
	.name = "tmu3", .compatible = { "renesas,tmu" },				\
	.regs = { { .base = SH4_TMU3, .size = 0x20, .widths = 7 } },			\
	.irqs = { QT_ASSERTED(tuni3), QT_ASSERTED(tuni4) },				\
	.attrs = { SH4_CLOCK, __VA_ARGS__ },						\
}
static const struct qt_device tmu[] = { TMU0({0}), TMU3({0}) };
static const struct qt_device tmu_eb[] = { TMU0(SH4_BIG), TMU3(SH4_BIG) };
static struct qt_device fickle = TMU3({0});

static bool absent(void)
{
	qt_rescan();
	QT_WAIT(false, 10);
	return !qt_bound("shtmu") && !mk_gio_units();
}

static void gone(void)
{
	struct qt_irq irqs[2] = { fickle.irqs[0], fickle.irqs[1] };
	uint32_t w[6];

	if (!qt_check(mk_gio_units() == 1 && mk_gio_size(0) == 2, "bound"))
		return;
	qt_check(start(1, TIMER_GIO_REPEAT, 100 * MS) == UDI_OK, "it runs");
	inject(1, TCR, 0xffff, 3);
	qt_check(request(TIMER_GIO_OP_READ, 1, 0, w, 24) == UDI_STAT_HW_PROBLEM &&
		 start(1, TIMER_GIO_ONCE, MS) == UDI_STAT_HW_PROBLEM && stop(1) == UDI_STAT_HW_PROBLEM &&
		 !qt_injections_left(), "requests fail when nothing answers");
	/* START stops the timer in one access and lets it go in another. */
	inject(1, TCR, 0, 1);
	qt_inject_also(qt_case->devices[unit]->name, 0, 8 + 12 + TCR, 0xffff, 1);
	qt_check(start(1, TIMER_GIO_ONCE, MS) == UDI_STAT_HW_PROBLEM && !qt_injections_left() && !counting(1) &&
		 look(1).mode == TIMER_GIO_STOPPED, "a START that fails half way leaves the timer off");
	qt_check(start(1, TIMER_GIO_ONCE, MS) == UDI_OK && QT_WAIT(events() == 1, 10), "and work again");
	inject(0, TCR, 0xffff, ~0u);
	qt_check(absent(), "not bound: nothing on the bus");
	inject(1, TCOR, 0, ~0u);
	qt_check(absent(), "not bound: the second timer has no TCOR");
	inject(1, TCOR, 0, 0);
	fickle.attrs[1] = (struct qt_attr)SH4_BIG;
	qt_check(absent(), "not bound: the other byte order");
	fickle.attrs[1] = (struct qt_attr){0};
	fickle.attrs[0].value = 999999;
	qt_check(absent(), "not bound: a clock below 1 MHz");
	fickle.attrs[0].name = "clock";
	qt_check(absent(), "not bound: no clock");
	fickle.attrs[0] = (struct qt_attr)SH4_CLOCK;
	fickle.regs[0].size = 0x1c;
	qt_check(absent(), "not bound: too few registers for two timers");
	fickle.regs[0].size = 0x20;
	fickle.irqs[0] = fickle.irqs[1] = (struct qt_irq){0};
	qt_check(absent(), "not bound: no interrupt");
	fickle.irqs[0] = irqs[0];
	fickle.irqs[1] = irqs[1];
	fickle.compatible[0] = "renesas,cmt";
	qt_check(absent(), "not bound: another timer");
	fickle.compatible[0] = "renesas,tmu";
	qt_rescan();
	qt_check(QT_WAIT(mk_gio_units() == 1, 10) && start(1, TIMER_GIO_ONCE, MS) == UDI_OK &&
		 QT_WAIT(events() == 1, 10), "it binds again and works");
}

#define BOTH(D)	QT_DEVICES(&(D)[0], &(D)[1])

const struct qt_case qt_cases[] = {
	{ .name = "r2d", .board = &r2d, .devices = BOTH(tmu), .run = all, .max_step_us = 100 },
	{ .name = "r2d-eb", .board = &r2d_eb, .devices = BOTH(tmu_eb), .run = all, .max_step_us = 100 },
	{ .name = "long", .board = &r2d, .devices = BOTH(tmu), .run = slow, .max_step_us = 10000 },
	{ .name = "lines", .board = &r2d, .devices = BOTH(tmu), .run = lines, .max_step_us = 50,
	  .args = QT_LIST("-trace", "sh_intc_sources"), .guest_errors = "the log holds the trace of interrupts" },
	{ .name = "gone", .board = &r2d, .devices = QT_DEVICES(&fickle), .run = gone },
	{0}
};
