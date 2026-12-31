/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_integrator_timer on the three timers of the Integrator/CP. Times are
 * compared with QEMU's virtual clock, and settings with the registers.
 */
#include <string.h>
#include <udi.h>
#include "boards/integratorcp.h"
#include "mk_gio.h"
#include "../common/timer/timer_gio.h"

#define LOAD	0x00
#define VALUE	0x04
#define CTRL	0x08
#define RIS	0x10
#define MIS	0x14

#define TIMERS	3
#define MS	1000000ull	/* ns */
#define SECOND	1000000000ull

static const struct qt_device timer0 = INTEGRATOR_CP_TIMER(0, 40000000), timer1 = INTEGRATOR_CP_TIMER(1, 1000000),
	timer2 = INTEGRATOR_CP_TIMER(2, 1000000);
static const uint32_t clock_hz[TIMERS] = { 40000000, 1000000, 1000000 };

struct state {
	uint32_t mode, count;
	uint64_t elapsed, period;
};

static uint32_t reg(int unit, unsigned offset)
{
	return (uint32_t)qt_read(INTEGRATOR_TIMER((unsigned)unit) + offset, 4, QT_LITTLE);
}

static bool counting(int unit) { return reg(unit, CTRL) & 0x80; }
static unsigned events(int unit) { return mk_gio_events(unit, NULL); }
static uint64_t distance(uint64_t a, uint64_t b) { return a > b ? a - b : b - a; }
static uint64_t tick(int unit) { return SECOND / clock_hz[unit]; }

static unsigned request(int unit, unsigned op, uint32_t timer, uint32_t high, void *buf, unsigned long len)
{
	return mk_gio(unit, op, (unsigned long)high << 32 | timer, buf, len, 1000);
}

static unsigned start(int unit, unsigned mode, uint64_t ns)
{
	uint32_t time[2] = { (uint32_t)(ns / SECOND), (uint32_t)(ns % SECOND) };

	return request(unit, TIMER_GIO_OP_START, 0, mode, time, sizeof time);
}

static unsigned stop(int unit) { return request(unit, TIMER_GIO_OP_STOP, 0, 0, NULL, 0); }

static struct state look(int unit)
{
	uint32_t w[6];

	if (request(unit, TIMER_GIO_OP_READ, 0, 0, w, sizeof w) != UDI_OK)
		qt_fatal("READ failed");
	return (struct state){ w[0], w[1], w[2] * SECOND + w[3], w[4] * SECOND + w[5] };
}

/* ---- checks ------------------------------------------------------------------ */

static void limits(int unit)
{
	uint32_t w[4];
	uint64_t least, most, ideal = (uint64_t)((double)0xffffffffu / clock_hz[unit] * 1e9);

	qt_check(mk_gio_size(unit) == 1 && request(unit, TIMER_GIO_OP_LIMITS, 0, 0, w, sizeof w) == UDI_OK,
		 "one timer, LIMITS");
	least = w[0] * SECOND + w[1];
	most = w[2] * SECOND + w[3];
	qt_check(least == 10000 && distance(most, ideal) <= 2, "periods from %llu ns to %llu ns",
		 (unsigned long long)least, (unsigned long long)most);
	qt_check(start(unit, TIMER_GIO_ONCE, most) == UDI_OK && reg(unit, LOAD) == 0xffffffff &&
		 start(unit, TIMER_GIO_ONCE, most + tick(unit)) == UDI_STAT_NOT_UNDERSTOOD &&
		 start(unit, TIMER_GIO_ONCE, least) == UDI_OK && reg(unit, LOAD) == clock_hz[unit] / 100000 &&
		 start(unit, TIMER_GIO_ONCE, least - tick(unit)) == UDI_STAT_NOT_UNDERSTOOD, "and no others");
	qt_run(1000);
	stop(unit);
}

/* Several expiries together. The host sees each up to a step late. */
struct period { uint64_t ns; unsigned count; };
static const struct period short_ones[] = { { 100000, 50 }, { MS, 50 }, { 7 * MS + 654321, 5 }, { 333333, 9 }, {0} };
static const struct period long_ones[] = { { 200 * MS, 5 }, { 4 * SECOND, 2 }, { 100 * SECOND, 1 }, {0} };

static void periods(int unit, const struct period *table)
{
	uint64_t step = (qt_case->max_step_us ? qt_case->max_step_us : 1000) * 1000ull;

	for (; table->ns; table++) {
		uint64_t ns = table->ns, began, took, real;
		uint32_t ticks = (uint32_t)((double)ns * clock_hz[unit] / 1e9 + 0.5);
		unsigned before = events(unit);
		struct state s;

		if (start(unit, TIMER_GIO_REPEAT, qt_fault("other-period") ? ns * 11 / 10 : ns) != UDI_OK)
			qt_fatal("START failed");
		began = qt_now();
		s = look(unit);
		real = (uint64_t)ticks * tick(unit);
		qt_check(reg(unit, LOAD) == ticks && reg(unit, CTRL) == 0xe2 && s.mode == TIMER_GIO_REPEAT &&
			 !s.count && s.period == real, "%llu ns: load %u, control 0x%02x, really %llu ns",
			 (unsigned long long)ns, reg(unit, LOAD), reg(unit, CTRL), (unsigned long long)s.period);
		if (!QT_WAIT(events(unit) - before >= table->count, ns * table->count / MS + 500))
			qt_fatal("only %u expiries of %u", events(unit) - before, table->count);
		took = qt_now() - began;
		qt_check(events(unit) - before == table->count && took + 1000 >= real * table->count &&
			 took <= real * table->count + step + 10000, "%u of them took %llu ns", table->count,
			 (unsigned long long)took);
	}
	stop(unit);
}

/* Time as a client would tell it: it never goes back and keeps up. */
static void clocks(int unit)
{
	struct state s = {0};
	uint64_t began, told = 0, before, worst = 0, off;
	unsigned i, back = 0;

	start(unit, TIMER_GIO_REPEAT, MS);
	began = qt_now();
	for (i = 0; i < 1000; i++) {
		before = told;
		s = look(unit);
		told = s.count * s.period + s.elapsed;
		back += told < before || s.elapsed > s.period;
		off = distance(told, qt_now() - began);
		worst = off > worst ? off : worst;
		qt_run(37 + i % 50);
	}
	qt_check(!back && s.count > 50 && worst <= 5000, "in %u periods the time never went back and was at most %llu ns off",
		 s.count, (unsigned long long)worst);

	/* Held up, two expiries become one. READ still sees the last one. */
	QT_WAIT(look(unit).elapsed < 100000, 10);
	i = look(unit).count;
	qt_hold_interrupts(true);
	back = events(unit);
	qt_run(2500);
	s = look(unit);
	qt_check(s.count == i + 1 && events(unit) == back, "an expiry counts before its interrupt");
	/* As if it came while the driver reads. */
	qt_inject(qt_case->devices[unit]->name, 0, VALUE, 0, 1);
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

	qt_check(start(unit, TIMER_GIO_ONCE, 5 * MS) == UDI_OK && look(unit).mode == TIMER_GIO_ONCE &&
		 reg(unit, CTRL) == 0xe3, "once");
	qt_check(QT_WAIT(events(unit) != before, 100), "it expires");
	took = qt_now() - began;
	qt_check(took + 1000 >= 5 * MS && took < 5 * MS + 110000, "after %llu ns", (unsigned long long)took);
	if (qt_fault("restarted"))
		qt_write(INTEGRATOR_TIMER((unsigned)unit) + CTRL, 4, QT_LITTLE, 0xe2);
	qt_run(50000);
	s = look(unit);
	qt_check(events(unit) == before + 1 && s.mode == TIMER_GIO_STOPPED && s.count == 1 && !s.elapsed &&
		 !reg(unit, VALUE) && !reg(unit, RIS), "and has stopped");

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
	qt_check(distance(s.elapsed, 5 * MS) <= 2000, "half way: %llu ns", (unsigned long long)s.elapsed);
	start(unit, TIMER_GIO_REPEAT, 10 * MS);
	began = qt_now();
	QT_WAIT(events(unit) != before, 20);
	qt_check(distance(qt_now() - began, 10 * MS) < 110000, "START begins from zero");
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
	qt_check(refused == i && s.mode == TIMER_GIO_REPEAT && s.period == 100 * MS,
		 "%u of %u bad requests are refused and change nothing", refused, i);
	stop(unit);
}

/* A register that answers with ones, as where nothing is, fails a request. */
static void vanished(void)
{
	uint32_t w[6];

	start(1, TIMER_GIO_REPEAT, 10 * MS);
	qt_inject("timer1", 0, CTRL, 0xffffffff, 3);
	qt_check(request(1, TIMER_GIO_OP_READ, 0, 0, w, 24) == UDI_STAT_HW_PROBLEM &&
		 start(1, TIMER_GIO_ONCE, MS) == UDI_STAT_HW_PROBLEM && stop(1) == UDI_STAT_HW_PROBLEM &&
		 !qt_injections_left(), "requests fail when nothing answers");
	qt_check(start(1, TIMER_GIO_ONCE, MS) == UDI_OK && QT_WAIT(look(1).count == 1, 10), "and work again");

	/* An interrupt of somebody else on the line */
	qt_inject("timer1", 0, MIS, 0, 1);
	start(1, TIMER_GIO_ONCE, MS);
	qt_run(3000);
	qt_check(!qt_injections_left() && qt_unclaimed() == 1 && look(1).count == 1, "a foreign interrupt is not claimed");
}

static bool bound(void)
{
	return qt_check(qt_bound("integrator_timer") == TIMERS && mk_gio_units() == TIMERS,
			"the driver and its client are bound three times");
}

/* A queue of requests on a timer that runs, with its interrupt pending. */
static void unbind(void)
{
	static uint32_t time[2] = { 0, 1000000 }, w[MK_GIO_SLOTS][6];
	unsigned status, ok = 0, busy = 0, terminated = 0;
	int i;

	for (i = 0; i < TIMERS; i++)
		start(i, TIMER_GIO_REPEAT, MS);
	qt_run(5000);
	qt_check(counting(0) && counting(1) && counting(2), "all timers run");
	qt_hold_interrupts(true);
	qt_run(2000);
	for (i = 0; i < MK_GIO_SLOTS; i++)
		mk_gio_start(0, i, i & 1 ? TIMER_GIO_OP_START : TIMER_GIO_OP_READ,
			     i & 1 ? (unsigned long)TIMER_GIO_REPEAT << 32 : 0, i & 1 ? time : w[i], i & 1 ? 8 : 24);
	qt_hold_interrupts(false);
	qt_unbind("integrator_timer");
	for (i = 0; i < MK_GIO_SLOTS; i++)
		if (mk_gio_done(0, i, &status, NULL)) {
			ok += status == UDI_OK;
			busy += status == UDI_STAT_BUSY;
			terminated += status == UDI_STAT_TERMINATED;
		}
	qt_check(ok + busy + terminated == MK_GIO_SLOTS, "unbinding answered 12 requests: %u done, %u terminated, %u busy",
		 ok, terminated, busy);
	qt_check(!counting(0) && !counting(1) && !counting(2) && !(qt_read(0x14000004, 4, QT_LITTLE) & 0xe0),
		 "the timers are off, and no interrupt is pending");
	qt_rescan();
	qt_check(bound() && start(2, TIMER_GIO_ONCE, MS) == UDI_OK && QT_WAIT(events(2) == 1, 10), "bound again, it works");
}

static void timers(void)
{
	unsigned before[TIMERS];
	int unit;

	if (!bound())
		return;
	for (unit = 0; unit < TIMERS; unit++) {
		qt_log("%s", qt_case->devices[unit]->name);
		limits(unit);
		periods(unit, short_ones);
		clocks(unit);
		once(unit);
		stops(unit);
		refusals(unit);
	}
	for (unit = 0; unit < TIMERS; unit++)
		before[unit] = events(unit);
	start(0, TIMER_GIO_REPEAT, 3 * MS);
	start(1, TIMER_GIO_REPEAT, 5 * MS);
	start(2, TIMER_GIO_REPEAT, 10 * MS);
	qt_run(151000);
	qt_check(events(0) - before[0] == 50 && events(1) - before[1] == 30 && events(2) - before[2] == 15,
		 "together: %u, %u and %u expiries", events(0) - before[0], events(1) - before[1], events(2) - before[2]);
	vanished();
	unbind();
}

/* With a coarse clock, so that the seconds pass quickly. */
static void slow(void)
{
	if (bound()) {
		periods(0, long_ones);
		periods(2, long_ones);
	}
}

/* ---- descriptions and hardware that the driver must refuse ---------------------- */

static struct qt_device odd = INTEGRATOR_CP_TIMER(1, 1000000);

static bool refused(void)
{
	bool ok;

	qt_rescan();
	qt_run(10000);
	ok = qt_bound("integrator_timer") == 0 && mk_gio_units() == 0;
	odd = timer1;
	return ok;
}

static void probe(void)
{
	qt_check(qt_bound("integrator_timer") == 1, "a good timer is bound");
	odd.irqs[0].kind = QT_IRQ_NONE;
	qt_check(refused(), "no interrupt");
	odd.regs[0].size = 0x10;
	qt_check(refused(), "too few registers");
	odd.attrs[0].value = 0;
	qt_check(refused(), "no clock");
	odd.attrs[0].value = 2000000000;
	qt_check(refused(), "a clock that is too fast");
	qt_inject("timer1", 0, CTRL, 0xffffffff, 1);
	qt_check(refused() && !qt_injections_left(), "nothing at this address");
	qt_inject("timer1", 0, LOAD, 0, 1);
	qt_check(refused() && !qt_injections_left(), "a load register that keeps nothing");
	qt_rescan();
	qt_check(qt_bound("integrator_timer") == 1 && start(0, TIMER_GIO_ONCE, MS) == UDI_OK &&
		 QT_WAIT(events(0) == 1, 10), "the good one again");
}

const struct qt_case qt_cases[] = {
	{ .name = "timers", .board = &integratorcp, .devices = QT_DEVICES(&timer0, &timer1, &timer2), .run = timers,
	  .max_step_us = 100 },
	{ .name = "slow", .board = &integratorcp, .devices = QT_DEVICES(&timer0, &timer1, &timer2), .run = slow,
	  .max_step_us = 20000 },
	{ .name = "probe", .board = &integratorcp, .devices = QT_DEVICES(&odd), .run = probe },
	{0}
};
