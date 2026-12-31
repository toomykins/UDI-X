/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_bcm2835_systimer. The test reads the counter and the compare registers
 * itself. The counter is the virtual time in microseconds. */
#include "soc.h"
#include "../common/timer/timer_gio.h"
#include "../udi_bcm2835_systimer/systimer_gio.h"
#include "mk_gio.h"

#define CS	0x00
#define CLO	0x04
#define CHI	0x08
#define COMPARE(timer)	(0x10 + 8 * (timer))	/* registers 1 and 3 */
#define BIT(timer)	(2u << 2 * (timer))
#define FIRMWARE0	0x0c
#define FIRMWARE2	0x14

#define LINES	QT_LINE(0), QT_LINE(1), QT_LINE(2), QT_LINE(3)
#define SYSTIMER_AT(name_, base_, size_, clock, ...) { .name = name_, .compatible = { "brcm,bcm2835-system-timer" }, \
	.regs = { { .base = (base_) + SYSTIMER, .size = size_, .widths = 4 } }, .irqs = { __VA_ARGS__ }, \
	.attrs = { QT_U32("plat_clock_frequency", clock) } }
const struct qt_device
systimer_old = SYSTIMER_AT("timer", OLD, 0x1000, 1000000, LINES),
systimer_new = SYSTIMER_AT("timer", NEW, 0x1000, 1000000, LINES),
systimer_short = SYSTIMER_AT("short", NEW, 0x18, 1000000, LINES),
systimer_deaf = SYSTIMER_AT("deaf", NEW, 0x1000, 1000000, QT_LINE(0), QT_LINE(1), QT_LINE(2)),
systimer_fast = SYSTIMER_AT("fast", NEW, 0x1000, 2000000, LINES);

struct state {
	uint32_t mode, expired, since, period;		/* times in us */
};

static uint32_t us(const uint8_t *b, unsigned i)
{
	return word(b, i) * 1000000 + word(b, i + 1) / 1000;
}

static unsigned start(unsigned timer, unsigned mode, uint32_t s, uint32_t ns)
{
	uint8_t b[TIMER_GIO_START_SIZE];

	set_word(b, 0, s);
	set_word(b, 1, ns);
	return mk_gio(0, TIMER_GIO_OP_START, timer | (unsigned long)mode << 32, b, sizeof b, 100);
}

static unsigned start_us(unsigned timer, unsigned mode, uint32_t period)
{
	return start(timer, mode, period / 1000000, period % 1000000 * 1000);
}

static unsigned stop(unsigned timer)
{
	return mk_gio(0, TIMER_GIO_OP_STOP, timer, NULL, 0, 100);
}

static struct state look(unsigned timer)
{
	uint8_t b[TIMER_GIO_READ_SIZE] = { 0 };
	struct state s = { 99, 0, 0, 0 };

	if (mk_gio(0, TIMER_GIO_OP_READ, timer, b, sizeof b, 100) == UDI_OK)
		s = (struct state){ word(b, 0), word(b, 1), us(b, 2), us(b, 4) };
	return s;
}

static bool is(struct state s, uint32_t mode, uint32_t expired, uint32_t since, uint32_t period)
{
	if (s.mode == mode && s.expired == expired && s.since == since && s.period == period)
		return true;
	qt_log("mode %u, %u expired, %u us of %u", s.mode, s.expired, s.since, s.period);
	return false;
}

static void ready(void)
{
	if (qt_bound("bcm2835_systimer") != 1 || mk_gio_units() != 1)
		qt_fatal("the driver or its client is not bound");
	qt_check(mk_gio_size(0) == 2, "the driver and a client are bound, 2 timers");
}

/* The compare register is just behind the counter: a turn is left. */
static bool stopped(unsigned timer)
{
	return REG(CLO) - REG(COMPARE(timer)) < 0x7fffffff && !(REG(CS) & BIT(timer));
}

void systimer_run(void)
{
	static const unsigned period[2] = { 700, 1100 };
	uint8_t b[16] = { 0 };
	unsigned t, events, code, st;
	unsigned long before;
	uint32_t from[2], now, off = qt_fault("short-period") ? 1 : 0;

	ready();
	st = mk_gio(0, TIMER_GIO_OP_LIMITS, 1, b, 16, 100);
	qt_check(st == UDI_OK && us(b, 0) == 10 && us(b, 2) == 0x7fffffff, "periods from %u us to %u s", us(b, 0), word(b, 2));
	st = mk_gio(0, SYSTIMER_GIO_OP_COUNTER, 0, b, 8, 100);
	qt_check(st == UDI_OK && word(b, 0) == REG(CLO) && word(b, 1) == REG(CHI) && word(b, 0) == qt_now() / 1000,
		 "the counter is at %u, the virtual time", word(b, 0));
	qt_run(100);
	qt_check(!qt_interrupts(NULL) && stopped(0) && stopped(1) && is(look(0), TIMER_GIO_STOPPED, 0, 0, 0) &&
		 is(look(1), TIMER_GIO_STOPPED, 0, 0, 0), "both timers are stopped");

	/* The firmware's compare registers and status bits */
	now = REG(CLO);
	POKE(FIRMWARE0, now + 50);
	POKE(FIRMWARE2, now + 60);

	for (t = 0; t < 2; t++) {
		events = mk_gio_events(0, NULL);
		from[t] = REG(CLO);
		st = start_us(t, TIMER_GIO_ONCE, 1000);
		qt_check(st == UDI_OK && REG(COMPARE(t)) == from[t] + 1000 - off, "timer %u: the compare register is 1000 us ahead", t);
		qt_run(400);
		qt_check(is(look(t), TIMER_GIO_ONCE, 0, REG(CLO) - from[t], 1000), "it runs and tells the time");
		qt_run(from[t] + 999 - REG(CLO));
		qt_check(mk_gio_events(0, NULL) == events && look(t).mode == TIMER_GIO_ONCE, "nothing after 999 us");
		qt_run(1);
		qt_check(QT_WAIT(mk_gio_events(0, &code) == events + 1, 1) && code == t && REG(CLO) - from[t] <= 1100,
			 "an event of timer %u after 1000 us", t);
		qt_check(is(look(t), TIMER_GIO_STOPPED, 1, 0, 1000) && !(REG(CS) & BIT(t)) && !qt_line_level(2 * t + 1),
			 "it has expired once and stopped, and the interrupt is gone");
	}
	qt_check(qt_interrupts(NULL) == 2, "%lu interrupts so far", qt_interrupts(NULL));
	qt_check((REG(CS) & 5) == 5 && REG(FIRMWARE0) == now + 50 && REG(FIRMWARE2) == now + 60,
		 "the firmware's compare registers and status bits are as they were");

	/* Both at the same time, with periods that are not multiples of the test's
	 * steps. */
	before = qt_interrupts(NULL);
	events = mk_gio_events(0, NULL);
	for (t = 0; t < 2; t++) {
		from[t] = REG(CLO);
		start_us(t, TIMER_GIO_REPEAT, period[t]);
	}
	qt_run(50000);
	for (t = 0; t < 2; t++) {
		now = REG(CLO) - from[t];
		qt_check(is(look(t), TIMER_GIO_REPEAT, now / period[t], now % period[t], period[t]),
			 "timer %u expired %u times in %u us", t, now / period[t], now);
		qt_check((REG(COMPARE(t)) - from[t]) % period[t] == 0 && REG(COMPARE(t)) - from[t] == (now / period[t] + 1) * period[t],
			 "and is set for the next one, without drift");
	}
	before = qt_interrupts(NULL) - before;
	events = mk_gio_events(0, NULL) - events;
	qt_check(before == 50000 / 700 + 50000 / 1100 && events == before, "%lu interrupts and %u events", before, events);

	/* One stops, one goes on. */
	st = stop(0);
	now = look(0).expired;
	before = qt_interrupts(NULL);
	qt_run(11000);
	qt_check(st == UDI_OK && stopped(0) && is(look(0), TIMER_GIO_STOPPED, now, 0, period[0]) &&
		 qt_interrupts(NULL) == before + 10, "timer 0 stops, timer 1 goes on");
	/* A new start replaces the old one. */
	from[1] = REG(CLO);
	start_us(1, TIMER_GIO_ONCE, 300);
	qt_run(2000);
	qt_check(is(look(1), TIMER_GIO_STOPPED, 1, 0, 300) && REG(COMPARE(1)) == from[1] + 300, "a new start replaces the old one");
	qt_check(start(0, TIMER_GIO_ONCE, 0, 12499) == UDI_OK && look(0).period == 12 && start(0, TIMER_GIO_ONCE, 0, 12500) == UDI_OK &&
		 look(0).period == 13, "periods are rounded to the microsecond");

	/* The interrupt is held up. */
	start_us(0, TIMER_GIO_REPEAT, 500);
	from[0] = REG(CLO);
	qt_hold_interrupts(true);
	events = mk_gio_events(0, NULL);
	qt_run(5200);
	qt_check(mk_gio_events(0, NULL) == events, "no interrupt, no event");
	qt_hold_interrupts(false);
	qt_run(100);
	qt_check(mk_gio_events(0, NULL) == events + 1 && look(0).expired == 10 &&
		 REG(COMPARE(0)) - from[0] == 5500, "10 periods later the count is right, and the next one is ahead");
	qt_unbind("bcm2835_systimer");
	before = qt_interrupts(NULL);
	qt_run(2000);
	qt_check(stopped(0) && stopped(1) && qt_interrupts(NULL) == before && (REG(CS) & 5) == 5, "after unbind both are stopped");
}

void systimer_errors(void)
{
	uint8_t b[24] = { 0 };
	unsigned st, i, good, events;
	uint32_t from;

	ready();
	qt_check(start(2, TIMER_GIO_ONCE, 1, 0) == UDI_STAT_NOT_UNDERSTOOD && start(0, 0, 1, 0) == UDI_STAT_NOT_UNDERSTOOD &&
		 start(0, 3, 1, 0) == UDI_STAT_NOT_UNDERSTOOD && stop(2) == UDI_STAT_NOT_UNDERSTOOD, "no such timer or mode");
	qt_check(start(0, TIMER_GIO_ONCE, 0, 9499) == UDI_STAT_NOT_UNDERSTOOD && start(0, TIMER_GIO_ONCE, 0, 0) == UDI_STAT_NOT_UNDERSTOOD &&
		 start(0, TIMER_GIO_ONCE, 0, 1000000000) == UDI_STAT_NOT_UNDERSTOOD &&
		 start(0, TIMER_GIO_ONCE, 2147, 483648000) == UDI_STAT_NOT_UNDERSTOOD &&
		 start(0, TIMER_GIO_ONCE, 2148, 0) == UDI_STAT_NOT_UNDERSTOOD && start(0, TIMER_GIO_ONCE, ONES, 0) == UDI_STAT_NOT_UNDERSTOOD &&
		 start(0, TIMER_GIO_ONCE, 2147, 483647000) == UDI_OK && stop(0) == UDI_OK, "no such period, up to the longest");
	qt_check(mk_gio(0, TIMER_GIO_OP_READ, 0, b, 23, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, TIMER_GIO_OP_READ, 1ul << 32, b, 24, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, TIMER_GIO_OP_START, 1ul << 32, b, 4, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, TIMER_GIO_OP_LIMITS, 0, b, 8, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, TIMER_GIO_OP_STOP, 0, b, 4, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, SYSTIMER_GIO_OP_COUNTER, 1, b, 8, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, UDI_GIO_OP_READ, 0, b, 4, 100) == UDI_STAT_NOT_SUPPORTED, "no such size or operation");
	qt_run(100);
	qt_check(!qt_interrupts(NULL) && stopped(0) && stopped(1), "none of that started anything");

	/* The high half changes between the reads. */
	qt_inject("timer", 0, CHI, 6, 1);
	qt_inject_also("timer", 0, CHI, 7, 1);
	qt_inject_also("timer", 0, CLO, 0xfffffff0, 1);
	qt_inject_also("timer", 0, CLO, 0x10, 1);
	st = mk_gio(0, SYSTIMER_GIO_OP_COUNTER, 0, b, 8, 100);
	qt_check(st == UDI_OK && word(b, 0) == 0x10 && word(b, 1) == 7 && !qt_injections_left(), "a carry between the reads: %x %08x",
		 word(b, 1), word(b, 0));

	/* A start that is held up for longer than the period: the first read of
	 * the counter is that long ago. */
	from = REG(CLO);
	qt_inject("timer", 0, CLO, from - 60, 1);
	events = mk_gio_events(0, NULL);
	st = start_us(0, TIMER_GIO_ONCE, 50);
	qt_check(st == UDI_OK && !qt_injections_left() && mk_gio_events(0, NULL) == events + 1 &&
		 is(look(0), TIMER_GIO_STOPPED, 1, 0, 50), "a start that was too slow has expired at once");
	from = REG(CLO);
	qt_inject("timer", 0, CLO, from - 120, 1);
	st = start_us(1, TIMER_GIO_REPEAT, 50);
	qt_check(st == UDI_OK && !qt_injections_left() && REG(COMPARE(1)) == from + 30 && is(look(1), TIMER_GIO_REPEAT, 2, 20, 50),
		 "a repeating one goes on with its third period");
	/* The driver looks after the interrupt, and then twice more: each time
	 * it has set the compare register, 110 us after the start. */
	from = REG(CLO);
	start_us(1, TIMER_GIO_REPEAT, 50);
	qt_inject("timer", 0, CLO, from + 110, 2);
	qt_inject_skip(1);
	qt_run(60);
	qt_check(!qt_injections_left() && REG(COMPARE(1)) == from + 200, "one that is late again gets more time: %u us after the start",
		 REG(COMPARE(1)) - from);
	qt_run(from + 5020 - REG(CLO));
	qt_check(is(look(1), TIMER_GIO_REPEAT, 100, REG(CLO) - from - 5000, 50), "and still counts right");
	stop(1);

	/* Shared lines */
	start_us(0, TIMER_GIO_ONCE, 50);
	qt_inject("timer", 0, CS, 8, 1);
	qt_run(200);
	qt_check(!qt_injections_left() && qt_unclaimed() == 1 && look(0).expired == 1, "the status bit of another timer is not claimed");
	start_us(0, TIMER_GIO_ONCE, 50);
	qt_inject("timer", 0, CS, ONES, 1);
	qt_run(200);
	qt_check(!qt_injections_left() && qt_unclaimed() == 1 && look(0).expired == 1, "nor are registers that are gone");

	/* Bits 4 to 31 mean nothing. */
	qt_inject("timer", 0, CS, 0xabcdef0 | BIT(0), 2);
	st = start_us(0, TIMER_GIO_ONCE, 50);
	qt_run(200);
	qt_check(st == UDI_OK && !qt_injections_left() && !qt_unclaimed() && look(0).expired == 1, "undefined status bits change nothing");

	qt_inject("timer", 0, CS, ONES, 4);
	qt_check(start_us(0, TIMER_GIO_ONCE, 50) == UDI_STAT_HW_PROBLEM && stop(0) == UDI_STAT_HW_PROBLEM && look(0).mode == 99 &&
		 mk_gio(0, SYSTIMER_GIO_OP_COUNTER, 0, b, 8, 100) == UDI_STAT_HW_PROBLEM && !qt_injections_left(),
		 "requests fail while the registers are gone");
	qt_check(is(look(0), TIMER_GIO_STOPPED, 0, 0, 0), "the timer did not start");

	/* Unbind while a timer runs and requests wait. */
	start_us(0, TIMER_GIO_REPEAT, 100);
	start_us(1, TIMER_GIO_ONCE, 300);
	qt_hold_interrupts(true);
	qt_run(120);
	for (i = 0; i < 6; i++)
		mk_gio_start(0, (int)i, TIMER_GIO_OP_READ, 0, b, 24);
	qt_unbind_start("bcm2835_systimer");
	qt_hold_interrupts(false);
	qt_check(QT_WAIT(qt_unbound(), 100), "unbind with an interrupt and requests outstanding");
	for (i = 0, good = 0; i < 6; i++)
		good += mk_gio_done(0, (int)i, &st, NULL) && (st == UDI_OK || st == UDI_STAT_TERMINATED);
	events = (unsigned)qt_interrupts(NULL);
	qt_run(1000);
	qt_check(good == 6 && stopped(0) && stopped(1) && qt_interrupts(NULL) == events, "%u of 6 have ended and both timers are stopped", good);

	/* Somebody has left a timer running. */
	POKE(COMPARE(1), REG(CLO) + 500);
	qt_rescan();
	ready();
	qt_run(1000);
	qt_check(stopped(1) && qt_interrupts(NULL) == events, "a timer that runs at bind is stopped");
	start_us(1, TIMER_GIO_REPEAT, 100);
	qt_run(1050);
	qt_check(look(1).expired == 10, "bound again, it works");

	qt_unbind("bcm2835_systimer");
	qt_inject("timer", 0, CS, ONES, 1);
	qt_rescan();
	qt_check(!qt_bound("bcm2835_systimer") && !qt_injections_left(), "no registers: not bound");
	qt_inject("timer", 0, CLO, 5, 2);
	qt_rescan();
	qt_check(!qt_bound("bcm2835_systimer") && !qt_injections_left(), "a counter that stands still: not bound");
}

/* Long times: the low half of the counter overflows after 4295 s. */
void systimer_wrap(void)
{
	uint8_t b[8];
	uint32_t from;
	unsigned st;

	ready();
	from = REG(CLO);
	qt_check(start(0, TIMER_GIO_REPEAT, 1000, 0) == UDI_OK && start(1, TIMER_GIO_ONCE, 2147, 0) == UDI_OK, "1000 s, and 2147 s once");
	qt_run(2146000000);
	qt_check(look(0).expired == 2 && look(1).mode == TIMER_GIO_ONCE, "after 2146 s");
	qt_run(2000000);
	qt_check(look(1).mode == TIMER_GIO_STOPPED && look(1).expired == 1, "after 2148 s");
	start(1, TIMER_GIO_ONCE, 2147, 0);
	qt_run(2147500000);
	st = mk_gio(0, SYSTIMER_GIO_OP_COUNTER, 0, b, 8, 100);
	qt_check(st == UDI_OK && word(b, 1) == 1 && REG(CHI) == 1 && word(b, 0) == REG(CLO), "the high half counts: %x %08x", word(b, 1), word(b, 0));
	qt_check(look(1).expired == 1 && look(1).mode == TIMER_GIO_STOPPED, "one that began before the overflow has expired after it");
	qt_check(is(look(0), TIMER_GIO_REPEAT, 4, REG(CLO) - from - 4000000000u, 1000000000), "the repeating one goes on");
	/* A stopped compare register matches again after a turn. */
	qt_run(4300000000);
	qt_check(is(look(1), TIMER_GIO_STOPPED, 1, 0, 2147000000) && look(0).expired == 8, "a turn later a stopped timer is still stopped");
}

void systimer_choice(void)
{
	qt_check(qt_bound("bcm2835_systimer") == 1 && mk_gio_units() == 1, "too few registers or interrupts, and another clock, are refused");
	start_us(1, TIMER_GIO_ONCE, 100);
	qt_run(1200);
	qt_check(look(1).expired == 1 && qt_interrupts("timer") == 1, "the right one works");
}
