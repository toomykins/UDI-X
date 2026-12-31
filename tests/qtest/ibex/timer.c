/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_opentitan_timer. The test reads the counter and the compare register
 * itself. The counter is the virtual time in ticks. */
#include <udi.h>
#include "ibex.h"
#include "../common/timer/timer_gio.h"
#include "mk_gio.h"

#define CTRL		0x004
#define CFG		0x100
#define COUNT		0x104
#define COUNT_HI	0x108
#define COMPARE		0x10c
#define COMPARE_HI	0x110
#define ENABLE		0x114
#define STATE		0x118
#define ONES		0xffffffffu

#define TIMER_AT(name_, size_, clock, ...) { .name = name_, .compatible = { "lowrisc,rv-timer" }, \
	.regs = { { .base = OPENTITAN_TIMER, .size = size_, .widths = 4 } }, .irqs = { __VA_ARGS__ }, \
	.attrs = { QT_U32("plat_clock_frequency", clock) } }
/* 24 MHz as in the hardware, which the prescaler makes 1 MHz */
const struct qt_device
timer_fast = TIMER_AT("timer", 0x400, 24000000, QT_LINE(0)),
timer_short = TIMER_AT("short", 0x11c, 10000, QT_LINE(0)),
timer_deaf = TIMER_AT("deaf", 0x400, 10000, { 0 }),
timer_slow = TIMER_AT("slow", 0x400, 9999, QT_LINE(0));

static unsigned tick;			/* us */

struct state {
	uint32_t mode, expired, since, period;		/* times in ticks */
};

static uint32_t word(const uint8_t *b, unsigned i)
{
	b += 4 * i;
	return b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;
}

static void set_word(uint8_t *b, unsigned i, uint32_t v)
{
	unsigned n;

	for (n = 0; n < 4; n++)
		b[4 * i + n] = (uint8_t)(v >> 8 * n);
}

static uint32_t ticks(const uint8_t *b, unsigned i)
{
	return word(b, i) * (1000000 / tick) + word(b, i + 1) / 1000 / tick;
}

static uint64_t counter(void)
{
	return (uint64_t)REG(COUNT_HI) << 32 | REG(COUNT);
}

static uint64_t compare(void)
{
	return (uint64_t)REG(COMPARE_HI) << 32 | REG(COMPARE);
}

static unsigned start(unsigned mode, uint32_t s, uint32_t ns)
{
	uint8_t b[TIMER_GIO_START_SIZE];

	set_word(b, 0, s);
	set_word(b, 1, ns);
	return mk_gio(0, TIMER_GIO_OP_START, (unsigned long)mode << 32, b, sizeof b, 100);
}

static unsigned start_ticks(unsigned mode, uint32_t period)
{
	uint64_t us = (uint64_t)period * tick;

	return start(mode, (uint32_t)(us / 1000000), (uint32_t)(us % 1000000) * 1000);
}

static unsigned stop(void)
{
	return mk_gio(0, TIMER_GIO_OP_STOP, 0, NULL, 0, 100);
}

static struct state look(void)
{
	uint8_t b[TIMER_GIO_READ_SIZE] = { 0 };
	struct state s = { 99, 0, 0, 0 };

	if (mk_gio(0, TIMER_GIO_OP_READ, 0, b, sizeof b, 100) == UDI_OK)
		s = (struct state){ word(b, 0), word(b, 1), ticks(b, 2), ticks(b, 4) };
	return s;
}

static bool is(struct state s, uint32_t mode, uint32_t expired, uint32_t since, uint32_t period)
{
	if (s.mode == mode && s.expired == expired && s.since == since && s.period == period)
		return true;
	qt_log("mode %u, %u expired, %u ticks of %u", s.mode, s.expired, s.since, s.period);
	return false;
}

/* Let the counter arrive at a value. */
static void until(uint64_t value)
{
	while (counter() < value)
		qt_run((value - counter()) * tick);
}

static bool quiet(void)
{
	return !REG(ENABLE) && REG(COMPARE_HI) == ONES && !qt_line_level(0);
}

static void ready(unsigned tick_)
{
	tick = tick_;
	if (qt_bound("opentitan_timer") != 1 || mk_gio_units() != 1)
		qt_fatal("the driver or its client is not bound");
	qt_check(mk_gio_size(0) == 1, "the driver and a client are bound, one timer");
}

void timer_run(void)
{
	uint8_t b[16] = { 0 };
	unsigned events, code = 9, st;
	unsigned long before;
	uint64_t from, now, off = qt_fault("short-period") ? 1 : 0;
	bool fast = DEVICE == &timer_fast;

	ready(fast ? 1 : 100);
	qt_check(REG(CTRL) == 1 && REG(CFG) == (fast ? 0x10017u : 0x10000u) && counter() == qt_now() / 1000 / tick,
		 "the counter runs with prescaler %u, a tick is %u us", (REG(CFG) & 0xfff) + 1, tick);
	st = mk_gio(0, TIMER_GIO_OP_LIMITS, 0, b, 16, 100);
	qt_check(st == UDI_OK && ticks(b, 0) == (fast ? 10 : 1) && ticks(b, 2) == 0x7fffffff, "periods from %u ns to %u s", word(b, 1),
		 word(b, 2));
	qt_run(100);
	qt_check(!qt_interrupts(NULL) && quiet() && is(look(), TIMER_GIO_STOPPED, 0, 0, 0), "the timer is stopped");

	events = mk_gio_events(0, NULL);
	from = counter();
	st = start_ticks(TIMER_GIO_ONCE, 1000);
	qt_check(st == UDI_OK && compare() == from + 1000 - off && REG(ENABLE) == 1, "once: the compare register is 1000 ticks ahead");
	until(from + 400);
	qt_check(is(look(), TIMER_GIO_ONCE, 0, (uint32_t)(counter() - from), 1000), "it runs and tells the time");
	until(from + 999);
	qt_check(counter() == from + 999 && mk_gio_events(0, NULL) == events && look().mode == TIMER_GIO_ONCE, "nothing after 999 ticks");
	qt_run(tick);
	qt_check(QT_WAIT(mk_gio_events(0, &code) == events + 1, 1) && code == 0 && counter() - from <= 1001, "an event after 1000 ticks");
	qt_check(is(look(), TIMER_GIO_STOPPED, 1, 0, 1000) && quiet() && qt_interrupts(NULL) == 1,
		 "it has expired once and stopped, and the interrupt is gone");

	events = mk_gio_events(0, NULL);
	from = counter();
	start_ticks(TIMER_GIO_REPEAT, 700);
	until(from + 50000);
	now = counter() - from;
	qt_check(is(look(), TIMER_GIO_REPEAT, (uint32_t)now / 700, (uint32_t)now % 700, 700), "every 700 ticks: %u times in %u",
		 (unsigned)now / 700, (unsigned)now);
	qt_check(compare() == from + (now / 700 + 1) * 700, "and it is set for the next one, without drift");
	before = qt_interrupts(NULL) - 1;
	events = mk_gio_events(0, NULL) - events;
	qt_check(before == 71 && events == 71, "%lu interrupts and %u events", before, events);

	st = stop();
	before = qt_interrupts(NULL);
	qt_run(10000 * tick);
	qt_check(st == UDI_OK && quiet() && is(look(), TIMER_GIO_STOPPED, 71, 0, 700) && qt_interrupts(NULL) == before, "it stops");
	from = counter();
	start_ticks(TIMER_GIO_REPEAT, 5000);
	start_ticks(TIMER_GIO_ONCE, 300);
	until(from + 2000);
	qt_check(is(look(), TIMER_GIO_STOPPED, 1, 0, 300) && qt_interrupts(NULL) == before + 1, "a new start replaces the old one");
	qt_check(start(TIMER_GIO_ONCE, 0, 12 * tick * 1000 + tick * 500 - 1) == UDI_OK && look().period == 12 &&
		 start(TIMER_GIO_ONCE, 0, 12 * tick * 1000 + tick * 500) == UDI_OK && look().period == 13 && stop() == UDI_OK,
		 "periods are rounded to the tick");

	/* The interrupt is held up. */
	from = counter();
	start_ticks(TIMER_GIO_REPEAT, 500);
	qt_hold_interrupts(true);
	events = mk_gio_events(0, NULL);
	until(from + 5200);
	qt_check(mk_gio_events(0, NULL) == events, "no interrupt, no event");
	qt_hold_interrupts(false);
	qt_run(1);
	qt_check(QT_WAIT(mk_gio_events(0, NULL) == events + 1, 1) && look().expired == 10 && compare() == from + 5500,
		 "10 periods later the count is right, and the next one is ahead");
	qt_unbind("opentitan_timer");
	before = qt_interrupts(NULL);
	qt_run(2000 * tick);
	qt_check(quiet() && qt_interrupts(NULL) == before && REG(CTRL) == 0 && REG(CFG) == 0x10000,
		 "after unbind it is stopped, and the counter as the driver found it");
}

void timer_errors(void)
{
	uint8_t b[24] = { 0 };
	unsigned st, i, good, events;
	uint64_t from;

	ready(1);
	qt_check(start(0, 1, 0) == UDI_STAT_NOT_UNDERSTOOD && start(3, 1, 0) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, TIMER_GIO_OP_STOP, 1, NULL, 0, 100) == UDI_STAT_NOT_UNDERSTOOD, "no such timer or mode");
	qt_check(start(TIMER_GIO_ONCE, 0, 9499) == UDI_STAT_NOT_UNDERSTOOD && start(TIMER_GIO_ONCE, 0, 0) == UDI_STAT_NOT_UNDERSTOOD &&
		 start(TIMER_GIO_ONCE, 0, 1000000000) == UDI_STAT_NOT_UNDERSTOOD &&
		 start(TIMER_GIO_ONCE, 2147, 483648000) == UDI_STAT_NOT_UNDERSTOOD &&
		 start(TIMER_GIO_ONCE, 2148, 0) == UDI_STAT_NOT_UNDERSTOOD && start(TIMER_GIO_ONCE, ONES, 0) == UDI_STAT_NOT_UNDERSTOOD &&
		 start(TIMER_GIO_ONCE, 2147, 483647000) == UDI_OK && stop() == UDI_OK, "no such period, up to the longest");
	qt_check(mk_gio(0, TIMER_GIO_OP_READ, 0, b, 23, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, TIMER_GIO_OP_READ, 1ul << 32, b, 24, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, TIMER_GIO_OP_START, 1ul << 32, b, 4, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, TIMER_GIO_OP_LIMITS, 0, b, 8, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, TIMER_GIO_OP_STOP, 0, b, 4, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, UDI_GIO_OP_READ, 0, b, 4, 100) == UDI_STAT_NOT_SUPPORTED, "no such size or operation");
	qt_run(100);
	qt_check(!qt_interrupts(NULL) && quiet(), "none of that started anything");

	/* The high half changes between the reads: the counter is at 7:00000010,
	 * and a period of 0xfffffff0 / 2 ends in the same half, one from
	 * 7:fffffff0 in the next. */
	qt_inject("timer", 0, COUNT_HI, 6, 1);
	qt_inject_also("timer", 0, COUNT_HI, 7, 1);
	qt_inject_also("timer", 0, COUNT, 0xfffffff0, 1);
	qt_inject_also("timer", 0, COUNT, 0x10, 1);
	st = start_ticks(TIMER_GIO_ONCE, 50);
	qt_check(st == UDI_OK && !qt_injections_left() && QT_WAIT(compare() == 0x700000042, 1), "a carry between the reads");
	stop();
	qt_inject("timer", 0, COUNT_HI, 7, 2);
	qt_inject_also("timer", 0, COUNT, 0xfffffff0, 1);
	st = start_ticks(TIMER_GIO_ONCE, 50);
	qt_check(st == UDI_OK && !qt_injections_left() && QT_WAIT(compare() == 0x800000022, 1), "and one in the sum");
	stop();

	/* An interrupt that comes before its time, as one that was already under
	 * way when the timer started. */
	from = counter();
	start_ticks(TIMER_GIO_ONCE, 500);
	qt_run(100);
	events = mk_gio_events(0, NULL);
	i = (unsigned)qt_interrupts(NULL);
	POKE(COMPARE_HI, 0);
	POKE(COMPARE, (uint32_t)counter());
	qt_run(50);
	qt_check(qt_interrupts(NULL) == i + 1 && mk_gio_events(0, NULL) == events && compare() == from + 500 && REG(ENABLE) == 1 &&
		 look().mode == TIMER_GIO_ONCE, "an early interrupt is no expiry, and the timer goes on");
	until(from + 501);
	qt_check(QT_WAIT(mk_gio_events(0, NULL) == events + 1, 1) && look().expired == 1, "to its end");

	start_ticks(TIMER_GIO_ONCE, 50);
	qt_unclaimed();
	qt_inject("timer", 0, STATE, 0, 1);
	qt_run(200);
	qt_check(!qt_injections_left() && qt_unclaimed() == 1 && look().expired == 1, "a clear status bit is not claimed");
	start_ticks(TIMER_GIO_ONCE, 50);
	qt_inject("timer", 0, STATE, ONES, 1);
	qt_inject_also("timer", 0, ENABLE, ONES, 1);
	qt_run(200);
	qt_check(!qt_injections_left() && qt_unclaimed() == 1 && look().expired == 1, "nor are registers that are gone");

	qt_inject("timer", 0, CTRL, ONES, 3);
	qt_check(start_ticks(TIMER_GIO_ONCE, 50) == UDI_STAT_HW_PROBLEM && stop() == UDI_STAT_HW_PROBLEM && look().mode == 99 &&
		 !qt_injections_left(), "requests fail while the registers are gone");
	qt_check(is(look(), TIMER_GIO_STOPPED, 0, 0, 0), "the timer did not start");

	/* Unbind while the timer runs and requests wait. */
	start_ticks(TIMER_GIO_REPEAT, 100);
	qt_hold_interrupts(true);
	qt_run(120);
	for (i = 0; i < 6; i++)
		mk_gio_start(0, (int)i, TIMER_GIO_OP_READ, 0, b, 24);
	qt_unbind_start("opentitan_timer");
	qt_hold_interrupts(false);
	qt_check(QT_WAIT(qt_unbound(), 100), "unbind with an interrupt and requests outstanding");
	for (i = 0, good = 0; i < 6; i++)
		good += mk_gio_done(0, (int)i, &st, NULL) && (st == UDI_OK || st == UDI_STAT_TERMINATED);
	events = (unsigned)qt_interrupts(NULL);
	qt_run(1000);
	qt_check(good == 6 && quiet() && qt_interrupts(NULL) == events, "%u of 6 have ended and the timer is stopped", good);

	/* Somebody has left it running, with an interrupt that is due. */
	POKE(CFG, 0x20005);
	POKE(CTRL, 1);
	POKE(ENABLE, 1);
	POKE(COMPARE, 1);
	POKE(COMPARE_HI, 0);
	qt_rescan();
	ready(1);
	qt_run(1000);
	qt_check(quiet() && qt_interrupts(NULL) == events, "a timer that runs at bind is stopped");
	start_ticks(TIMER_GIO_REPEAT, 100);
	qt_run(1050);
	qt_check(look().expired == 10, "bound again, it works");
	qt_unbind("opentitan_timer");
	qt_check(REG(CTRL) == 1 && REG(CFG) == 0x20005, "unbind leaves the counter as it was found");

	/* The layout of newer hardware, whose interrupt enable is at 0x100. It may
	 * be in use, so nothing may change. */
	POKE(COMPARE, 0x1234);
	POKE(ENABLE, 1);
	for (i = 0, good = 0; i < 2; i++) {
		qt_inject("timer", 0, CFG, i, 1);
		qt_rescan();
		good += !qt_bound("opentitan_timer") && !qt_injections_left() && REG(CTRL) == 1 && REG(CFG) == 0x20005 &&
			REG(COMPARE) == 0x1234 && REG(ENABLE) == 1;
	}
	qt_check(good == 2, "a timer with other registers: not bound, and not touched");

	qt_inject("timer", 0, CTRL, ONES, 1);
	qt_rescan();
	qt_check(!qt_bound("opentitan_timer") && !qt_injections_left(), "no registers: not bound");
	qt_inject("timer", 0, COUNT, 5, 2);
	qt_rescan();
	qt_check(!qt_bound("opentitan_timer") && !qt_injections_left(), "a counter that stands still: not bound");
	qt_inject("timer", 0, COMPARE, 0, 1);
	qt_rescan();
	qt_check(!qt_bound("opentitan_timer") && !qt_injections_left(), "a compare register that forgets: not bound");
}

/* Long times: the low half of the counter overflows after 119 hours. */
void timer_wrap(void)
{
	uint64_t from;

	ready(100);
	from = counter();
	qt_check(start(TIMER_GIO_REPEAT, 100000, 0) == UDI_OK, "100000 s");
	qt_run(429000000000);
	qt_check(look().expired == 4 && !REG(COUNT_HI) && compare() == from + 5000000000 && REG(COMPARE_HI) == 1, "after 429000 s");
	qt_run(1000000000);
	qt_check(is(look(), TIMER_GIO_REPEAT, 4, (uint32_t)(counter() - from - 4000000000), 1000000000) && REG(COUNT_HI) == 1,
		 "the high half counts, and the time is right");
	qt_run(600000000000);
	qt_check(is(look(), TIMER_GIO_REPEAT, 10, (uint32_t)(counter() - from - 10000000000), 1000000000), "after 1030000 s");
	qt_check(qt_interrupts(NULL) == 10, "%lu interrupts", qt_interrupts(NULL));
}

void timer_choice(void)
{
	ready(100);
	start_ticks(TIMER_GIO_ONCE, 5);
	qt_run(1000);
	qt_check(look().expired == 1 && qt_interrupts("timer") == 1, "of four descriptions the right one works");
}
