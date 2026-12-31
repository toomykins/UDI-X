/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Checks for a driver with the operations of drivers/common/timer/timer_gio.h,
 * with "client gio timer" above it. A test describes its hardware in timer_hw
 * and calls them. Times are compared with QEMU's virtual clock and settings
 * with the registers.
 *
 * Faults: other-period starts the timer with another period than the check
 * expects, and restarted starts it again behind the driver's back.
 */
#ifndef QT_CHECK_TIMER_H
#define QT_CHECK_TIMER_H
#include <string.h>
#include "qtest.h"
#include "mk_gio.h"
#include "../../../drivers/common/timer/timer_gio.h"

#define MS	1000000ull	/* ns */
#define SECOND	1000000000ull

struct timer_hw {
	const char *driver;		/* its shortname */
	unsigned timers;		/* of a unit */
	uint32_t hz;			/* before the prescaler */
	unsigned divisors[12];		/* the prescaler's, rising, up to 0, or */
	unsigned any_divisor;		/* all up to this one */
	unsigned short_by;		/* a period of a repeating timer has so many
					 * ticks less in QEMU than in the manual */
	unsigned stride;		/* from one timer's registers to the next */
	unsigned status, load, count;	/* registers: flags, the period, the counter */
	/* Whether the timer runs with these settings, and in START's mode, or is
	 * off if ticks is 0. base is the address of its registers. */
	bool (*is_set)(uint64_t base, unsigned mode, uint32_t ticks, unsigned divisor);
	/* What the counter holds so many ticks after the start, REPEAT. */
	uint32_t (*counter)(uint32_t ticks, uint32_t after);
	void (*restart)(uint64_t base);
	bool exact;			/* QEMU does not cut the divided clock to whole Hz */
	unsigned grid;			/* ns. The model gets periods of a multiple
					 * of this, if not 0 */
};
/* The test sets it at the start of a case. */
static const struct timer_hw *timer_hw;

struct timer_state {
	uint32_t mode, count;
	uint64_t elapsed, period;
};

/* ---- requests ------------------------------------------------------------- */

static inline uint64_t timer_base(int unit, unsigned timer)
{
	return qt_case->devices[unit]->regs[0].base + timer * timer_hw->stride;
}

static inline unsigned timer_request(int unit, unsigned op, uint32_t timer, uint32_t high, void *buf, unsigned long len)
{
	return mk_gio(unit, op, (unsigned long)high << 32 | timer, buf, len, 1000);
}

static inline unsigned timer_start(int unit, unsigned timer, unsigned mode, uint64_t ns)
{
	uint32_t time[2] = { (uint32_t)(ns / SECOND), (uint32_t)(ns % SECOND) };

	return timer_request(unit, TIMER_GIO_OP_START, timer, mode, time, sizeof time);
}

static inline unsigned timer_stop(int unit, unsigned timer)
{
	return timer_request(unit, TIMER_GIO_OP_STOP, timer, 0, NULL, 0);
}

static inline struct timer_state timer_look(int unit, unsigned timer)
{
	uint32_t w[6];

	if (timer_request(unit, TIMER_GIO_OP_READ, timer, 0, w, sizeof w) != UDI_OK)
		qt_fatal("READ failed");
	return (struct timer_state){ w[0], w[1], w[2] * SECOND + w[3], w[4] * SECOND + w[5] };
}

static inline unsigned timer_events(int unit)
{
	return mk_gio_events(unit, NULL);
}

static inline uint64_t timer_distance(uint64_t a, uint64_t b)
{
	return a > b ? a - b : b - a;
}

static inline bool timer_off(int unit, unsigned timer)
{
	return (*timer_hw->is_set)(timer_base(unit, timer), 0, 0, 0);
}

static inline bool timer_bound(int units)
{
	return qt_check(qt_bound(timer_hw->driver) == (unsigned)units && mk_gio_units() == units,
			"the driver and its client are bound to %d devices", units);
}

/* ---- what the settings should be -------------------------------------------- */

struct timer_setting {
	uint32_t ticks;
	unsigned divisor;
	long double tick;		/* ns, by the manual */
	long double model_tick;		/* QEMU cuts the counter's rate to whole Hz */
};

/* The nearest number of clocks, the smallest divisor with which it fits in 32
 * bits, and the nearest number of ticks. */
static inline struct timer_setting timer_setting(uint64_t ns)
{
	const struct timer_hw *hw = timer_hw;
	long double clocks = (long double)(uint64_t)((long double)ns * hw->hz / 1e9L + 0.5L);
	struct timer_setting s = { .divisor = hw->divisors[0] };
	unsigned i = 0;

	if (hw->any_divisor)
		while (clocks / ++s.divisor > 4294967295.0L)
			;
	else
		while (clocks / s.divisor > 4294967295.0L && hw->divisors[i + 1])
			s.divisor = hw->divisors[++i];
	s.ticks = (uint32_t)(clocks / s.divisor + 0.5L);
	s.tick = s.divisor * 1e9L / hw->hz;
	s.model_tick = hw->exact ? s.tick : 1e9L / (hw->hz / s.divisor);
	return s;
}

static inline uint64_t timer_on_grid(uint64_t ns)
{
	return timer_hw->grid ? ns - ns % timer_hw->grid : ns;
}

/* ---- checks --------------------------------------------------------------------- */

static inline unsigned timer_longest_divisor(void)
{
	unsigned i = 0;

	if (timer_hw->any_divisor)
		return timer_hw->any_divisor;
	while (timer_hw->divisors[i + 1])
		i++;
	return timer_hw->divisors[i];
}

static inline uint64_t timer_longest(void)
{
	return (uint64_t)(4294967295.0L * timer_longest_divisor() / timer_hw->hz * 1e9L);
}

static inline void timer_limits(int unit, unsigned timer)
{
	uint32_t w[4];
	uint64_t least, most;

	qt_check(mk_gio_size(unit) == timer_hw->timers &&
		 timer_request(unit, TIMER_GIO_OP_LIMITS, timer, 0, w, sizeof w) == UDI_OK, "unit %d timer %u: LIMITS",
		 unit, timer);
	least = w[0] * SECOND + w[1];
	most = w[2] * SECOND + w[3];
	qt_check(least >= 10000 && least < 10000 + SECOND / timer_hw->hz + 1 && timer_distance(most, timer_longest()) < 2,
		 "periods from %llu ns to %llu ns", (unsigned long long)least, (unsigned long long)most);
	/* Two clocks more or less */
	qt_check(timer_start(unit, timer, TIMER_GIO_ONCE, most) == UDI_OK &&
		 timer_start(unit, timer, TIMER_GIO_ONCE, most + 2 * SECOND / timer_hw->hz) == UDI_STAT_NOT_UNDERSTOOD &&
		 timer_start(unit, timer, TIMER_GIO_ONCE, least) == UDI_OK &&
		 timer_start(unit, timer, TIMER_GIO_ONCE, least - 2 * SECOND / timer_hw->hz) == UDI_STAT_NOT_UNDERSTOOD,
		 "and no others");
	qt_run(1000);
	qt_check(timer_look(unit, timer).count == 1, "the shortest one expires");
	timer_stop(unit, timer);
}

/* Several expiries of one period. The host sees each up to a step late. */
struct timer_period { uint64_t ns; unsigned count; };

static inline void timer_periods(int unit, unsigned timer, const struct timer_period *p)
{
	uint64_t step = (qt_case->max_step_us ? qt_case->max_step_us : 1000) * 1000ull;

	for (; p->ns; p++) {
		uint64_t ns = timer_on_grid(p->ns);
		struct timer_setting want = timer_setting(ns);
		unsigned before = timer_events(unit), n;
		uint64_t due = (uint64_t)((want.ticks - (long double)timer_hw->short_by) * want.model_tick * p->count);
		uint64_t slack = (uint64_t)(2 * want.model_tick) + 2000, began, took;
		struct timer_state s;
		bool set;

		if (timer_start(unit, timer, TIMER_GIO_REPEAT, timer_on_grid(qt_fault("other-period") ? ns * 11 / 10 : ns)) != UDI_OK)
			qt_fatal("START failed");
		began = qt_now();
		set = (*timer_hw->is_set)(timer_base(unit, timer), TIMER_GIO_REPEAT, want.ticks, want.divisor);
		s = timer_look(unit, timer);
		qt_check(set && s.mode == TIMER_GIO_REPEAT && !s.count &&
			 timer_distance(s.period, ns) <= want.tick / 2 + 5e8L / timer_hw->hz + 1, "%llu ns: %u ticks of %u clocks, really %llu ns",
			 (unsigned long long)ns, want.ticks, want.divisor, (unsigned long long)s.period);
		if (!QT_WAIT((n = timer_events(unit) - before) >= p->count, (due + 2 * step) / MS + 500)) {
			qt_check(false, "only %u expiries of %u", n, p->count);
			break;
		}
		took = qt_now() - began;
		qt_check(n == p->count && took + slack >= due && took <= due + step + slack,
			 "%u of them took %llu ns, %llu expected", n, (unsigned long long)took, (unsigned long long)due);
	}
	timer_stop(unit, timer);
}

/* Once, with the last moment before the expiry and the first one after it. */
static inline void timer_exactly(int unit, unsigned timer, uint64_t wanted)
{
	uint64_t ns = timer_on_grid(wanted);
	struct timer_setting want = timer_setting(ns);
	uint64_t due = (uint64_t)(want.ticks * want.model_tick), slack = (uint64_t)(2 * want.model_tick) + 10000 + due / 1000000000;
	unsigned before = timer_events(unit);
	struct timer_state s;
	bool set, early;

	if (timer_start(unit, timer, TIMER_GIO_ONCE, timer_on_grid(qt_fault("other-period") ? ns * 9 / 10 : ns)) != UDI_OK)
		qt_fatal("START failed");
	set = (*timer_hw->is_set)(timer_base(unit, timer), TIMER_GIO_ONCE, want.ticks, want.divisor);
	qt_run((due - slack) / 1000);
	s = timer_look(unit, timer);
	early = timer_events(unit) != before || s.mode != TIMER_GIO_ONCE || s.count;
	qt_run(2 * slack / 1000 + 1);
	qt_check(set && !early && timer_events(unit) == before + 1 && timer_look(unit, timer).mode == TIMER_GIO_STOPPED &&
		 timer_off(unit, timer), "%llu ns, once: %u ticks of %u clocks, over within %llu ns of its time",
		 (unsigned long long)ns, want.ticks, want.divisor, (unsigned long long)slack);
	qt_check(timer_distance(s.elapsed, ns) <= 2 * slack + ns / 10000, "just before it READ says %llu ns",
		 (unsigned long long)s.elapsed);
}

/* Time as a client would tell it: it never goes back and keeps up. */
static inline void timer_clock(int unit, unsigned timer)
{
	const char *name = qt_case->devices[unit]->name;
	unsigned at = timer * timer_hw->stride + timer_hw->count, i, back = 0;
	struct timer_setting set = timer_setting(MS);
	uint64_t began, told = 0, before, worst = 0, off;
	struct timer_state s;

	timer_start(unit, timer, TIMER_GIO_REPEAT, MS);
	began = qt_now();
	for (i = 0; i < 1000; i++) {
		before = told;
		s = timer_look(unit, timer);
		told = s.count * s.period + s.elapsed;
		back += told < before || s.elapsed >= s.period;
		off = timer_distance(told, qt_now() - began);
		worst = off > worst ? off : worst;
		qt_run(37 + i % 50);
	}
	qt_check(!back && s.count > 50, "the time never went back in %u periods", s.count);
	qt_check(worst < 60000 + 60 * timer_hw->short_by * set.tick, "and was at most %llu ns off", (unsigned long long)worst);

	/* The value with which the flag comes is still there right after an
	 * expiry, and later in the period it is the end. One that cannot be is
	 * not believed. */
	i = timer_events(unit);
	QT_WAIT(timer_events(unit) != i, 10);
	qt_inject(name, 0, at, (*timer_hw->counter)(set.ticks, set.ticks), 1);
	s = timer_look(unit, timer);
	qt_check(!qt_injections_left() && !s.elapsed, "after an expiry the last value of the counter is time 0");
	qt_run(100);
	timer_look(unit, timer);
	qt_inject(name, 0, at, (*timer_hw->counter)(set.ticks, set.ticks), 1);
	s = timer_look(unit, timer);
	qt_check(!qt_injections_left() && timer_distance(s.elapsed, s.period) <= set.tick + 1 && s.elapsed < s.period,
		 "later it is the end of the period, %llu ns", (unsigned long long)s.elapsed);
	qt_inject(name, 0, at, 0xfffffff0, 1);
	s = timer_look(unit, timer);
	qt_check(!qt_injections_left() && s.elapsed < s.period, "an impossible one is not beyond the period");

	/* Held up, two expiries become one. READ still sees the last one. */
	QT_WAIT(timer_look(unit, timer).elapsed < 100000, 10);
	i = timer_look(unit, timer).count;
	qt_hold_interrupts(true);
	back = timer_events(unit);
	qt_run(2500);
	s = timer_look(unit, timer);
	qt_check(s.count == i + 1 && timer_events(unit) == back, "an expiry counts before its interrupt");
	/* As if it came while the driver reads: the counter is near its end, then
	 * the flag is set. The time belongs to the new period. */
	qt_inject(name, 0, at, (*timer_hw->counter)(set.ticks, set.ticks - 2), 1);
	s = timer_look(unit, timer);
	qt_check(!qt_injections_left() && s.count == i + 1 && s.elapsed < 700000,
		 "one during READ gives %llu ns of the next period", (unsigned long long)s.elapsed);
	qt_hold_interrupts(false);
	qt_run(200);
	s = timer_look(unit, timer);
	qt_check(s.count == i + 1 && timer_events(unit) == back + 1, "and not twice");
	timer_stop(unit, timer);
}

static inline void timer_once(int unit, unsigned timer)
{
	unsigned before = timer_events(unit), code = ~0u;
	uint64_t began = qt_now(), took;
	struct timer_state s;

	qt_check(timer_start(unit, timer, TIMER_GIO_ONCE, 5 * MS) == UDI_OK && timer_look(unit, timer).mode == TIMER_GIO_ONCE,
		 "once");
	qt_check(QT_WAIT(timer_events(unit) != before, 100), "it expires");
	took = qt_now() - began;
	mk_gio_events(unit, &code);
	qt_check(took >= 5 * MS - 2000 && took < 5 * MS + 60000 && code == timer, "after %llu ns, with event %u",
		 (unsigned long long)took, code);
	if (qt_fault("restarted"))
		(*timer_hw->restart)(timer_base(unit, timer));
	qt_run(50000);
	s = timer_look(unit, timer);
	qt_check(timer_events(unit) == before + 1 && s.mode == TIMER_GIO_STOPPED && s.count == 1 && !s.elapsed &&
		 timer_off(unit, timer), "and has stopped");

	/* The interrupt is held up. */
	before = timer_events(unit);
	qt_hold_interrupts(true);
	timer_start(unit, timer, TIMER_GIO_ONCE, MS);
	qt_run(1500);
	s = timer_look(unit, timer);
	qt_check(s.mode == TIMER_GIO_STOPPED && s.count == 1 && timer_events(unit) == before, "READ sees the end first");
	/* It then belongs to a run that is over. */
	qt_check(timer_start(unit, timer, TIMER_GIO_ONCE, 20 * MS) == UDI_OK, "START before the interrupt");
	qt_hold_interrupts(false);
	qt_run(10000);
	s = timer_look(unit, timer);
	qt_check(timer_events(unit) == before && s.mode == TIMER_GIO_ONCE && !s.count, "the old expiry is not counted");
	qt_run(15000);
	qt_check(timer_events(unit) == before + 1 && timer_look(unit, timer).count == 1, "the new one is");
}

static inline void timer_stops(int unit, unsigned timer)
{
	unsigned before = timer_events(unit);
	uint64_t began;
	struct timer_state s;

	timer_start(unit, timer, TIMER_GIO_REPEAT, 10 * MS);
	qt_run(5000);
	s = timer_look(unit, timer);
	qt_check(timer_distance(s.elapsed, 5 * MS) < 10000, "half way: %llu ns", (unsigned long long)s.elapsed);
	timer_start(unit, timer, TIMER_GIO_REPEAT, 10 * MS);
	began = qt_now();
	QT_WAIT(timer_events(unit) != before, 20);
	qt_check(timer_distance(qt_now() - began, 10 * MS) < 70000, "START begins from zero");
	qt_check(timer_stop(unit, timer) == UDI_OK && timer_off(unit, timer), "STOP");
	before = timer_events(unit);
	qt_run(30000);
	s = timer_look(unit, timer);
	qt_check(timer_events(unit) == before && s.mode == TIMER_GIO_STOPPED && s.count == 1, "it has stopped");
}

static inline void timer_refusals(int unit)
{
	uint32_t none = timer_hw->timers;
	const struct { uint32_t op, timer, high, s, ns, len; unsigned status; } bad[] = {
		{ TIMER_GIO_OP_START, 0, 0, 1, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 3, 1, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, none, 1, 1, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0xffffffff, 1, 1, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 1, 1, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 1, 1, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 1, 0, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 1, 0, 1000000000, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 1, 0xffffffff, 0xffffffff, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 1, 0xffffffff, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_STOP, none, 0, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_STOP, 0, 0, 0, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_READ, none, 0, 0, 0, 24, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_READ, 0, 0, 0, 0, 20, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_READ, 0, 1, 0, 0, 24, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_LIMITS, 0, 0, 0, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0, 0, 0, 0, 8, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_CUSTOM + 9, 0, 0, 0, 0, 0, UDI_STAT_NOT_SUPPORTED },
	};
	unsigned i, refused = 0;
	struct timer_state s;

	timer_start(unit, 0, TIMER_GIO_REPEAT, 100 * MS);
	for (i = 0; i < sizeof bad / sizeof *bad; i++) {
		uint32_t w[6] = { bad[i].s, bad[i].ns };

		refused += timer_request(unit, bad[i].op, bad[i].timer, bad[i].high, w, bad[i].len) == bad[i].status;
	}
	s = timer_look(unit, 0);
	qt_check(refused == i && s.mode == TIMER_GIO_REPEAT && timer_distance(s.period, 100 * MS) < 2000,
		 "%u of %u bad requests are refused and change nothing", refused, i);
	timer_stop(unit, 0);
}

/* Two timers at the same time, each with its own period. */
static inline void timer_together(int unit1, unsigned timer1, int unit2, unsigned timer2)
{
	unsigned first, second;

	timer_start(unit1, timer1, TIMER_GIO_REPEAT, 3 * MS);
	timer_start(unit2, timer2, TIMER_GIO_REPEAT, 5 * MS);
	qt_run(151000);
	first = timer_look(unit1, timer1).count;
	second = timer_look(unit2, timer2).count;
	qt_check(first == 50 && second == 30, "together: %u and %u expiries", first, second);
	timer_stop(unit1, timer1);
	qt_run(10000);
	first = timer_look(unit1, timer1).count;
	second = timer_look(unit2, timer2).count;
	qt_check(first == 50 && second == 32, "one stops, the other goes on: %u and %u", first, second);
	timer_stop(unit2, timer2);
}

/* Unbind with a queue of requests on running timers. */
static inline void timer_unbind(int units)
{
	static uint32_t time[2] = { 0, 1000000 }, w[6][6];
	unsigned status, ok = 0, terminated = 0, before = timer_events(0), running = 0, off = 0, t;
	int i;

	for (i = 0; i < units; i++)
		for (t = 0; t < timer_hw->timers; t++)
			running += timer_start(i, t, TIMER_GIO_REPEAT, MS) == UDI_OK && !timer_off(i, t);
	qt_run(5000);
	qt_check(timer_events(0) > before && running == units * timer_hw->timers, "%u timers run", running);
	for (i = 0; i < 6; i++)
		mk_gio_start(0, i, i & 1 ? TIMER_GIO_OP_START : TIMER_GIO_OP_READ,
			     i & 1 ? (unsigned long)TIMER_GIO_REPEAT << 32 : 0, i & 1 ? time : w[i], i & 1 ? 8 : 24);
	qt_unbind(timer_hw->driver);
	for (i = 0; i < 6; i++)
		if (mk_gio_done(0, i, &status, NULL)) {
			ok += status == UDI_OK;
			terminated += status == UDI_STAT_TERMINATED;
		}
	qt_check(ok + terminated == 6 && terminated, "unbinding answered 6 requests, %u of them as terminated", terminated);
	for (i = 0; i < units; i++)
		for (t = 0; t < timer_hw->timers; t++)
			off += timer_off(i, t) && !(qt_read(timer_base(i, t) + timer_hw->status, 4, QT_LITTLE) & 1);
	qt_check(off == running, "%u are off, and no interrupt is pending", off);
}

/* Everything on all timers of so many units. max_step_us has to be 50. */
static inline void timer_all(int units)
{
	static const struct timer_period table[] = { { 100000, 50 }, { MS, 50 }, { 7 * MS + 654321, 5 }, {0} };
	unsigned t;
	int i;

	if (!timer_bound(units))
		return;
	for (i = 0; i < units; i++)
		for (t = 0; t < timer_hw->timers; t++) {
			timer_limits(i, t);
			timer_periods(i, t, table);
			timer_exactly(i, t, 3 * MS + 141592);
			timer_clock(i, t);
			timer_once(i, t);
			timer_stops(i, t);
		}
	timer_refusals(0);
	timer_unbind(units);
}

/* With a coarse clock, so that days pass quickly: periods on both sides of
 * each prescaler's limit, and the longest. */
static inline void timer_long(int unit, unsigned timer)
{
	const long double full = 4294967295.0L / timer_hw->hz * 1e9L;	/* undivided */
	const struct timer_period table[] = {
		{ (uint64_t)(full * 0.9L), 2 }, { (uint64_t)(full * 1.1L), 2 }, {0}
	};

	timer_periods(unit, timer, table);
	timer_exactly(unit, timer, (uint64_t)(full * 0.99L));
	timer_exactly(unit, timer, (uint64_t)(full * 1.01L));
	timer_exactly(unit, timer, timer_longest() / 3);
	timer_exactly(unit, timer, timer_longest());
}

/* ---- a device that goes, and wrong ones ----------------------------------------- */

static inline bool timer_absent(void)
{
	qt_rescan();
	QT_WAIT(false, 10);
	return !qt_bound(timer_hw->driver) && !mk_gio_units();
}

/* The only device of the case, whose description this changes. Its first
 * attribute is the clock. other is a device that the driver does not match. */
static inline void timer_gone(struct qt_device *d, const char *other)
{
	const char *compatible = d->compatible[0];
	struct qt_irq irq = d->irqs[0];
	uint32_t w[6], size = d->regs[0].size, hz = d->attrs[0].value;

	if (!timer_bound(1))
		return;
	qt_check(timer_start(0, 0, TIMER_GIO_REPEAT, 100 * MS) == UDI_OK, "it runs");
	qt_inject(d->name, 0, timer_hw->status, 0xffffffff, 3);
	qt_check(timer_request(0, TIMER_GIO_OP_READ, 0, 0, w, 24) == UDI_STAT_HW_PROBLEM &&
		 timer_start(0, 0, TIMER_GIO_ONCE, MS) == UDI_STAT_HW_PROBLEM && timer_stop(0, 0) == UDI_STAT_HW_PROBLEM &&
		 !qt_injections_left(), "requests fail when nothing answers");
	/* START stops the timer first and then starts it. */
	timer_start(0, 0, TIMER_GIO_REPEAT, 100 * MS);
	qt_inject(d->name, 0, timer_hw->status, 0xffffffff, 1);
	qt_inject_skip(1);
	qt_check(timer_start(0, 0, TIMER_GIO_ONCE, MS) == UDI_STAT_HW_PROBLEM && !qt_injections_left() && timer_off(0, 0) &&
		 timer_look(0, 0).mode == TIMER_GIO_STOPPED && !timer_look(0, 0).period, "one that fails half way leaves it off");
	qt_check(timer_start(0, 0, TIMER_GIO_ONCE, MS) == UDI_OK && !timer_events(0) && QT_WAIT(timer_events(0) == 1, 10),
		 "and work again");
	qt_inject(d->name, 0, timer_hw->status, 0xffffffff, ~0u);
	qt_check(timer_absent(), "not bound: nothing on the bus");
	qt_inject(d->name, 0, timer_hw->status, 0, 0);
	qt_inject(d->name, 0, timer_hw->load, 0, ~0u);
	qt_check(timer_absent(), "not bound: a register does not keep its value");
	qt_inject(d->name, 0, timer_hw->load, 0, 0);
	qt_inject(d->name, 0, timer_hw->count, 0x1234, ~0u);
	qt_check(timer_absent(), "not bound: the counter stands still");
	qt_inject(d->name, 0, timer_hw->count, 0, 0);
	d->attrs[0].value = 999999;
	qt_check(timer_absent(), "not bound: a clock below 1 MHz");
	d->attrs[0].value = 1000000001;
	qt_check(timer_absent(), "not bound: a clock above 1 GHz");
	d->attrs[0].value = hz;
	d->regs[0].size = timer_hw->count ? timer_hw->count : 4;
	qt_check(timer_absent(), "not bound: too few registers");
	d->regs[0].size = size;
	d->irqs[0] = (struct qt_irq){0};
	qt_check(timer_absent(), "not bound: no interrupt");
	d->irqs[0] = irq;
	d->compatible[0] = other;
	qt_check(timer_absent(), "not bound: %s", other);
	d->compatible[0] = compatible;
	qt_rescan();
	qt_check(QT_WAIT(mk_gio_units() == 1, 10) && timer_start(0, 0, TIMER_GIO_ONCE, MS) == UDI_OK &&
		 QT_WAIT(timer_events(0) == 1, 10), "it binds again and works");
}

/* ---- a line shared with another device ---------------------------------------------- */

static unsigned timer_foreign;	/* times that the other device interrupts */

/* For QT_ASSERTED. ours: what the timer does with the line. */
static inline bool timer_or_foreign(bool ours)
{
	if (timer_foreign) {
		timer_foreign--;
		return true;
	}
	return ours;
}

static inline void timer_shared(void)
{
	unsigned refused, before;

	if (!timer_bound(1))
		return;
	timer_start(0, 0, TIMER_GIO_REPEAT, 10 * MS);
	timer_foreign = 5;
	qt_run(1000);
	refused = (unsigned)qt_unclaimed();
	qt_check(!timer_foreign && refused == 5 && !timer_events(0), "%u interrupts of another device are refused", refused);
	before = timer_events(0);
	qt_run(50500);
	qt_check(timer_events(0) - before == 5 && !qt_unclaimed(), "and %u of the timer are taken", timer_events(0) - before);
	timer_unbind(1);
}

#endif
