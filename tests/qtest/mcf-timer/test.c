/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_mcf_timer on both PITs of the MCF5208 and both timers of the MCF5206.
 * Times are compared with QEMU's virtual clock, and settings with the
 * registers. */
#include <string.h>
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include "boards/coldfire.h"
#include "mk_gio.h"
#include "../../../drivers/common/timer/timer_gio.h"

#define PCSR	0x00		/* PIT */
#define PMR	0x02
#define PCNTR	0x04
#define TMR	0x00		/* MCF5206 */
#define TRR	0x04
#define TCN	0x0c
#define TER	0x11

#define MS	1000000ull	/* ns */
#define SECOND	1000000000ull

struct state {
	uint32_t mode, count;
	uint64_t elapsed, period;
};

static bool pit(void)
{
	return qt_case->board == &mcf5208evb;
}

static unsigned clock_hz(void)
{
	return pit() ? MCF5208_CLOCK : MCF5206_CLOCK;
}

static unsigned reg(int unit, unsigned offset)
{
	return (unsigned)qt_read(qt_case->devices[unit]->regs[0].base + offset, offset == TER ? 1 : 2, QT_BIG);
}

static bool counting(int unit)
{
	return reg(unit, 0) & 1;	/* the same bit in PCSR and TMR */
}

static unsigned request(int unit, unsigned op, uint32_t timer, uint32_t high, void *buf, unsigned long len)
{
	return mk_gio(unit, op, (unsigned long)high << 32 | timer, buf, len, 1000);
}

static unsigned start(int unit, unsigned mode, uint64_t ns)
{
	uint32_t time[2] = { (uint32_t)(ns / SECOND), (uint32_t)(ns % SECOND) };

	return request(unit, TIMER_GIO_OP_START, 0, mode, time, sizeof time);
}

static unsigned stop(int unit)
{
	return request(unit, TIMER_GIO_OP_STOP, 0, 0, NULL, 0);
}

static struct state state_of(const uint32_t w[6])
{
	return (struct state){ w[0], w[1], w[2] * SECOND + w[3], w[4] * SECOND + w[5] };
}

static struct state look(int unit)
{
	uint32_t w[6];

	if (request(unit, TIMER_GIO_OP_READ, 0, 0, w, sizeof w) != UDI_OK)
		qt_fatal("READ failed");
	return state_of(w);
}

static unsigned events(int unit)
{
	return mk_gio_events(unit, NULL);
}

static uint64_t distance(uint64_t a, uint64_t b)
{
	return a > b ? a - b : b - a;
}

/* What the registers have to be for a period: the smallest prescaler with which
 * it fits in 16 bits, and the nearest number of ticks. */
static bool set_for(int unit, double seconds, double *tick)
{
	double clocks = seconds * clock_hz(), by = 1;
	unsigned pre = 0, control, ticks;

	if (pit()) {
		while (clocks / by >= 65536.5)
			by = 1u << ++pre;
		control = pre << 8 | 0x1b;
	} else {
		double unit_clocks = clocks > 65536.0 * 256 ? 16 : 1;

		for (pre = 1; clocks / unit_clocks / pre >= 65536.5; )
			pre++;
		by = unit_clocks * pre;
		control = (pre - 1) << 8 | (unit_clocks > 1 ? 0x1d : 0x1b);
	}
	ticks = (unsigned)(clocks / by + 0.5);
	*tick = by / clock_hz() * 1e9;
	/* the PIT's flag may be set */
	return (reg(unit, 0) & ~(pit() ? 4u : 0)) == control && reg(unit, pit() ? PMR : TRR) == ticks - 1;
}

static void limits(int unit)
{
	uint32_t w[4];
	uint64_t least, most, ideal = pit() ? 65536ull * 32768 : 65536ull * 4096;

	qt_check(mk_gio_size(unit) == 1 && request(unit, TIMER_GIO_OP_LIMITS, 0, 0, w, sizeof w) == UDI_OK,
		 "unit %d: one timer, LIMITS", unit);
	least = w[0] * SECOND + w[1];
	most = w[2] * SECOND + w[3];
	qt_check(least >= 10000 && least < 10020 && distance(most, (uint64_t)((double)ideal / clock_hz() * 1e9)) < 2,
		 "periods from %llu ns to %llu ns", (unsigned long long)least, (unsigned long long)most);
	qt_check(start(unit, TIMER_GIO_ONCE, most) == UDI_OK && start(unit, TIMER_GIO_ONCE, most + 100) ==
		 UDI_STAT_NOT_UNDERSTOOD && start(unit, TIMER_GIO_ONCE, least) == UDI_OK &&
		 start(unit, TIMER_GIO_ONCE, least - 100) == UDI_STAT_NOT_UNDERSTOOD, "and no others");
	qt_run(1000);
	stop(unit);
}

/* Average over some expiries. The host sees each up to a step late. */
struct period { uint64_t ns; unsigned count; };
static const struct period short_ones[] = { { 100000, 50 }, { MS, 50 }, { 7 * MS + 654321, 5 }, {0} };
static const struct period long_ones[] = { { 200 * MS, 5 }, { 4 * SECOND, 2 }, { 25 * SECOND, 1 }, {0} };

static void periods(int unit, const struct period *table)
{
	uint64_t step = qt_case->max_step_us * 1000ull;
	unsigned i;

	for (i = 0; table[i].ns && (pit() || table[i].ns < 5 * SECOND); i++) {
		uint64_t ns = table[i].ns, began, took;
		unsigned count = table[i].count, before = events(unit);
		struct state s;
		double tick;
		bool set;

		if (start(unit, TIMER_GIO_REPEAT, qt_fault("other-period") ? ns * 11 / 10 : ns) != UDI_OK)
			qt_fatal("START failed");
		began = qt_now();
		set = set_for(unit, (double)ns / 1e9, &tick);
		s = look(unit);
		qt_check(set && s.mode == TIMER_GIO_REPEAT && !s.count && distance(s.period, ns) <= tick / 2 + 1,
			 "%llu ns: registers 0x%04x 0x%04x, really %llu ns", (unsigned long long)ns, reg(unit, 0),
			 reg(unit, pit() ? PMR : TRR), (unsigned long long)s.period);
		if (!QT_WAIT(events(unit) - before >= count, ns * count / MS + 500))
			qt_fatal("only %u expiries of %u", events(unit) - before, count);
		took = qt_now() - began;
		/* The model's period is one tick shorter than the real one. */
		qt_check(events(unit) - before == count && took + count * (tick * 2) >= ns * count &&
			 took <= ns * count + count * tick + step + 10000, "%u of them took %llu ns", count,
			 (unsigned long long)took);
	}
	stop(unit);
}

/* Time as a client would tell it: it never goes back and keeps up. */
static void clocks(int unit)
{
	struct state s;
	uint64_t began, told = 0, before, worst = 0, off;
	unsigned i, back = 0;

	start(unit, TIMER_GIO_REPEAT, MS);
	began = qt_now();
	for (i = 0; i < 1000; i++) {
		before = told;
		s = look(unit);
		told = s.count * s.period + s.elapsed;
		back += told < before || s.elapsed >= s.period;
		off = distance(told, qt_now() - began);
		worst = off > worst ? off : worst;
		qt_run(37 + i % 50);
	}
	qt_inject(qt_case->devices[unit]->name, 0, pit() ? PCNTR : TCN, 0xffff, 1);
	s = look(unit);
	qt_check(!qt_injections_left() && !s.elapsed, "a counter beyond its end is not a time");
	qt_check(!back && s.count > 50, "the time never went back in %u periods", s.count);
	qt_check(worst < 60000, "and was at most %llu ns off", (unsigned long long)worst);

	/* Held up, two expiries become one. READ still sees the last one. */
	QT_WAIT(look(unit).elapsed < 100000, 10);
	i = look(unit).count;
	qt_hold_interrupts(true);
	back = events(unit);
	qt_run(2500);
	s = look(unit);
	qt_check(s.count == i + 1 && events(unit) == back, "an expiry counts before its interrupt");
	/* As if it came while the driver reads: the counter is at its end, then
	 * the flag is set. The time belongs to the new period. */
	qt_inject(qt_case->devices[unit]->name, 0, pit() ? PCNTR : TCN, pit() ? 0 : reg(unit, TRR), 1);
	s = look(unit);
	qt_check(!qt_injections_left() && s.count == i + 1 && s.elapsed < 700000,
		 "one during READ gives %llu ns of the next period", (unsigned long long)s.elapsed);
	qt_hold_interrupts(false);
	qt_run(200);
	s = look(unit);
	qt_check(s.count == i + 1 && events(unit) == back + 1, "and not twice");
	stop(unit);
}

static void once(int unit)
{
	unsigned before = events(unit);
	uint64_t began = qt_now(), took;
	struct state s;

	qt_check(start(unit, TIMER_GIO_ONCE, 5 * MS) == UDI_OK && look(unit).mode == TIMER_GIO_ONCE, "once");
	qt_check(QT_WAIT(events(unit) != before, 100), "it expires");
	took = qt_now() - began;
	qt_check(took >= 5 * MS - 1000 && took < 5 * MS + 60000, "after %llu ns", (unsigned long long)took);
	if (qt_fault("restarted"))
		qt_write(qt_case->devices[unit]->regs[0].base + PCSR, 2, QT_BIG, 0x1b);
	qt_run(50000);
	s = look(unit);
	qt_check(events(unit) == before + 1 && s.mode == TIMER_GIO_STOPPED && s.count == 1 && !s.elapsed &&
		 !counting(unit), "and has stopped");

	/* The interrupt is held up. */
	before = events(unit);
	qt_hold_interrupts(true);
	start(unit, TIMER_GIO_ONCE, MS);
	qt_run(1500);
	s = look(unit);
	qt_check(s.mode == TIMER_GIO_STOPPED && s.count == 1 && events(unit) == before, "READ sees the end first");
	/* It then belongs to a run that is over. */
	qt_check(start(unit, TIMER_GIO_ONCE, 20 * MS) == UDI_OK, "START before the interrupt");
	qt_hold_interrupts(false);
	qt_run(10000);
	s = look(unit);
	qt_check(events(unit) == before && s.mode == TIMER_GIO_ONCE && !s.count, "the old expiry is not counted");
	qt_run(15000);
	qt_check(events(unit) == before + 1 && look(unit).count == 1, "the new one is");
}

static void stops(int unit)
{
	unsigned before = events(unit);
	uint64_t began;
	struct state s;

	start(unit, TIMER_GIO_REPEAT, 10 * MS);
	qt_run(5000);
	s = look(unit);
	qt_check(distance(s.elapsed, 5 * MS) < 70000, "half way: %llu ns", (unsigned long long)s.elapsed);
	start(unit, TIMER_GIO_REPEAT, 10 * MS);
	began = qt_now();
	QT_WAIT(events(unit) != before, 20);
	qt_check(distance(qt_now() - began, 10 * MS) < 70000, "START begins from zero");
	qt_check(stop(unit) == UDI_OK && !counting(unit), "STOP");
	before = events(unit);
	qt_run(30000);
	s = look(unit);
	qt_check(events(unit) == before && s.mode == TIMER_GIO_STOPPED && s.count == 1, "it has stopped");
}

static void refusals(int unit)
{
	static const struct { uint32_t op, timer, high, s, ns, len; unsigned status; } bad[] = {
		{ TIMER_GIO_OP_START, 0, 0, 1, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 3, 1, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 1, 1, 1, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 1, 1, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 1, 1, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 1, 0, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 1, 0, 1000000000, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 1, 0xffffffff, 0xffffffff, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 1, 0xffffffff, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_STOP, 1, 0, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_READ, 0, 0, 0, 0, 20, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_READ, 0, 1, 0, 0, 24, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_LIMITS, 0, 0, 0, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0, 0, 0, 0, 8, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_CUSTOM + 9, 0, 0, 0, 0, 0, UDI_STAT_NOT_SUPPORTED },
	};
	unsigned i, refused = 0;
	struct state s;

	start(unit, TIMER_GIO_REPEAT, 100 * MS);
	for (i = 0; i < sizeof bad / sizeof *bad; i++) {
		uint32_t w[6] = { bad[i].s, bad[i].ns };

		refused += request(unit, bad[i].op, bad[i].timer, bad[i].high, w, bad[i].len) == bad[i].status;
	}
	s = look(unit);
	qt_check(refused == i && s.mode == TIMER_GIO_REPEAT && distance(s.period, 100 * MS) < 2000,
		 "%u of %u bad requests are refused and change nothing", refused, i);
	stop(unit);
}

static bool bound(void)
{
	return qt_check(qt_bound("mcftimer") == 2 && mk_gio_units() == 2, "the driver and its client are bound twice");
}

/* A queue of requests on a timer that runs. */
static void unbind(void)
{
	static uint32_t time[2] = { 0, 1000000 }, w[6][6];
	unsigned status, ok = 0, terminated = 0, before = events(0);
	int i;

	start(0, TIMER_GIO_REPEAT, MS);
	start(1, TIMER_GIO_REPEAT, MS);
	qt_run(5000);
	qt_check(events(0) > before && counting(0) && counting(1), "both timers run");
	for (i = 0; i < 6; i++)
		mk_gio_start(0, i, i & 1 ? TIMER_GIO_OP_START : TIMER_GIO_OP_READ,
			     i & 1 ? (unsigned long)TIMER_GIO_REPEAT << 32 : 0, i & 1 ? time : w[i], i & 1 ? 8 : 24);
	qt_unbind("mcftimer");
	for (i = 0; i < 6; i++)
		if (mk_gio_done(0, i, &status, NULL)) {
			ok += status == UDI_OK;
			terminated += status == UDI_STAT_TERMINATED;
		}
	qt_check(ok + terminated == 6, "unbinding answered 6 requests, %u of them as terminated", terminated);
	qt_check(!counting(0) && !counting(1) && (pit() ? !(qt_read(0xfc048004, 4, QT_BIG) & 0x30) :
		 !MCF5206_PENDING(9) && !MCF5206_PENDING(10)), "both timers are off, and no interrupt is pending");
}

static void both(void)
{
	unsigned first, second;
	int unit;

	if (!bound())
		return;
	for (unit = 0; unit < 2; unit++) {
		qt_log("%s", qt_case->devices[unit]->name);
		limits(unit);
		periods(unit, short_ones);
		clocks(unit);
		once(unit);
		stops(unit);
		refusals(unit);
	}
	first = events(0);
	second = events(1);
	start(0, TIMER_GIO_REPEAT, 3 * MS);
	start(1, TIMER_GIO_REPEAT, 5 * MS);
	qt_run(151000);
	qt_check(events(0) - first == 50 && events(1) - second == 30, "together: %u and %u expiries",
		 events(0) - first, events(1) - second);
	unbind();
}

/* With a coarse clock, so that the seconds pass quickly. */
static void slow(void)
{
	if (!bound())
		return;
	periods(0, long_ones);
	periods(1, long_ones);
}

/* ---- a device that goes, and wrong ones -------------------------------------------- */

static struct qt_device fickle_pit = MCF5208_PIT("pit0", 0xfc080000, 4);
static bool timer1_asserted(void) { return MCF5206_PENDING(9); }
static bool timer2_asserted(void) { return MCF5206_PENDING(10); }
static struct qt_device fickle_timer = MCF5206_TIMER("timer1", 0x10000100, timer1_asserted);

static bool absent(void)
{
	qt_rescan();
	QT_WAIT(false, 10);
	return !qt_bound("mcftimer") && !mk_gio_units();
}

static void gone(void)
{
	struct qt_device *d = pit() ? &fickle_pit : &fickle_timer;
	unsigned status = pit() ? PCSR : TER, modulus = pit() ? PMR : TRR;
	struct qt_irq irq = d->irqs[0];
	uint32_t w[6];

	if (!qt_check(mk_gio_units() == 1, "bound"))
		return;
	qt_check(start(0, TIMER_GIO_REPEAT, 100 * MS) == UDI_OK, "it runs");
	qt_inject(d->name, 0, status, 0xffff, 3);
	qt_check(request(0, TIMER_GIO_OP_READ, 0, 0, w, 24) == UDI_STAT_HW_PROBLEM &&
		 start(0, TIMER_GIO_ONCE, MS) == UDI_STAT_HW_PROBLEM && stop(0) == UDI_STAT_HW_PROBLEM &&
		 !qt_injections_left(), "requests fail when nothing answers");
	qt_check(start(0, TIMER_GIO_ONCE, MS) == UDI_OK && !QT_WAIT(events(0), 0) && QT_WAIT(events(0) == 1, 10),
		 "and work again");
	qt_inject(d->name, 0, status, 0xffff, ~0u);
	qt_check(absent(), "not bound: nothing on the bus");
	qt_inject(d->name, 0, status, 0, 0);
	qt_inject(d->name, 0, modulus, 0, ~0u);
	qt_check(absent(), "not bound: no modulus register");
	qt_inject(d->name, 0, modulus, 0, 0);
	d->attrs[0].value = 999999;
	qt_check(absent(), "not bound: a clock below 1 MHz");
	d->attrs[0].name = "clock";
	qt_check(absent(), "not bound: no clock");
	d->attrs[0].name = "plat_clock_frequency";
	d->attrs[0].value = clock_hz();
	d->regs[0].size = 4;
	qt_check(absent(), "not bound: too few registers");
	d->regs[0].size = 0x20;
	d->irqs[0] = (struct qt_irq){0};
	qt_check(absent(), "not bound: no interrupt");
	d->irqs[0] = irq;
	d->compatible[0] = "fsl,vf610-pit";
	qt_check(absent(), "not bound: another timer");
	d->compatible[0] = pit() ? "fsl,mcf5208-pit" : "fsl,mcf5206-timer";
	qt_rescan();
	qt_check(QT_WAIT(mk_gio_units() == 1, 10) && start(0, TIMER_GIO_ONCE, MS) == UDI_OK &&
		 QT_WAIT(events(0) == 1, 10), "it binds again and works");
}

static const struct qt_device pits[] = {
	MCF5208_PIT("pit0", 0xfc080000, 4),
	MCF5208_PIT("pit1", 0xfc084000, 5),
};
static const struct qt_device timers[] = {
	MCF5206_TIMER("timer1", 0x10000100, timer1_asserted),
	MCF5206_TIMER("timer2", 0x10000120, timer2_asserted),
};

const struct qt_case qt_cases[] = {
	{ .name = "mcf5208", .board = &mcf5208evb, .devices = QT_DEVICES(&pits[0], &pits[1]), .run = both,
	  .max_step_us = 50 },
	{ .name = "an5206", .board = &an5206, .devices = QT_DEVICES(&timers[0], &timers[1]), .run = both,
	  .max_step_us = 50 },
	{ .name = "mcf5208-long", .board = &mcf5208evb, .devices = QT_DEVICES(&pits[0], &pits[1]), .run = slow,
	  .max_step_us = 10000 },
	{ .name = "an5206-long", .board = &an5206, .devices = QT_DEVICES(&timers[0], &timers[1]), .run = slow,
	  .max_step_us = 10000 },
	{ .name = "mcf5208-gone", .board = &mcf5208evb, .devices = QT_DEVICES(&fickle_pit), .run = gone },
	{ .name = "an5206-gone", .board = &an5206, .devices = QT_DEVICES(&fickle_timer), .run = gone },
	{0}
};
