/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_stellaris_gptm on the timers of both Stellaris boards. The checks are in
 * checks/timer.h. QEMU has the timers but not the register with the counter's
 * value. In most cases the test puts it in, from what the driver writes and the
 * virtual clock. The case "model" is without.
 */
#include <string.h>
#include <udi.h>
#include "boards/stellaris.h"
#include "checks/timer.h"

#define CFG	0x00
#define TAMR	0x04
#define CTL	0x0c
#define IMR	0x18
#define RIS	0x1c
#define TAILR	0x28
#define TAR	0x48

static uint32_t reg(uint64_t address) { return (uint32_t)qt_read(address, 4, QT_LITTLE); }

static bool is_set(uint64_t base, unsigned mode, uint32_t ticks, unsigned divisor)
{
	(void)divisor;
	if (!ticks)
		return !(reg(base + CTL) & 1);
	return reg(base + CFG) == 0 && reg(base + TAMR) == (mode == TIMER_GIO_ONCE ? 1 : 2) && reg(base + CTL) == 1 &&
	       reg(base + IMR) == 1 && reg(base + TAILR) == ticks - 1;
}

static uint32_t counter(uint32_t ticks, uint32_t after) { return after == ticks ? 0 : ticks - 1 - after; }
static void restart(uint64_t base)
{
	qt_write(base + TAMR, 4, QT_LITTLE, 2);
	qt_write(base + CTL, 4, QT_LITTLE, 1);
}

/* QEMU's period is as long as the load, one tick less than the data sheet says. */
#define HW(rate) { .driver = "stellaris_gptm", .timers = 1, .hz = rate, .divisors = { 1 }, .short_by = 1, .stride = 0x1000, \
	.status = RIS, .load = TAILR, .count = TAR, .is_set = is_set, .counter = counter, .restart = restart }
static const struct timer_hw fast = HW(50000000), slow = HW(12500000);

/* ---- the counter that the model lacks ------------------------------------------- */

static struct { uint32_t load, control; uint64_t began; } wheel[4];

static void counts(unsigned n, uint32_t offset, uint8_t *bytes, bool write)
{
	uint32_t value;

	memcpy(&value, bytes, 4);
	if (write && offset == TAILR)
		wheel[n].load = value;
	if (write && offset == CTL) {
		if (value & ~wheel[n].control & 1)
			wheel[n].began = qt_now();
		wheel[n].control = value;
	}
	if (write || offset != TAR)
		return;
	value = wheel[n].load;
	if (value && (reg(LM3S_TIMER(n) + CTL) & 1))
		value -= (uint32_t)((qt_now() - wheel[n].began) / (1000000000 / timer_hw->hz) % value);
	memcpy(bytes, &value, 4);
}
#define COUNTER(n) static void counter##n(uint32_t offset, uint8_t *bytes, unsigned width, bool write) \
	{ (void)width; counts(n, offset, bytes, write); }
COUNTER(0)
COUNTER(1)
COUNTER(2)
COUNTER(3)

/* ---- boards --------------------------------------------------------------------- */

#define TIMER(n, irq, rate, hook) { \
	.name = "timer" #n, .compatible = { "ti,lm3s-timer" }, \
	.regs = { { .base = LM3S_TIMER(n), .size = 0x1000, .widths = 4, .extra = hook } }, .irqs = { irq }, \
	.attrs = { QT_U32("plat_clock_frequency", rate) } }
static const struct qt_device timers[] = {
	TIMER(0, QT_LINE(19), 50000000, counter0), TIMER(1, QT_LINE(21), 50000000, counter1),
	TIMER(2, QT_LINE(23), 50000000, counter2), TIMER(3, QT_LINE(35), 50000000, counter3),
}, slow_timers[] = {
	TIMER(0, QT_LINE(19), 12500000, counter0), TIMER(1, QT_LINE(21), 12500000, counter1),
	TIMER(2, QT_LINE(23), 12500000, counter2),
}, bare = TIMER(1, QT_LINE(21), 50000000, NULL);

/* 200 MHz from the PLL, divided by 4. A driver of ours is not involved here. */
static void clock_50mhz(void)
{
	qt_write(LM3S_SYSCTL + 0x60, 4, QT_LITTLE, 0x01c002c0);
	lm3s6965evb_pins();
}
static const struct qt_board board = {
	.name = "lm3s6965evb", .qemu = "arm", .machine = "lm3s6965evb",
	.intercept = { .path = "/machine/unattached/device[1]" }, .setup = clock_50mhz,
};

/* ---- cases ---------------------------------------------------------------------- */

static void run_lm3s6965(void)
{
	timer_all(4);
	qt_rescan();
	if (timer_bound(4))
		timer_together(0, 0, 3, 0);
}

static void run_lm3s811(void)
{
	timer_all(3);
}

/* As QEMU has it: everything works, and the time in READ is 0. */
static void run_model(void)
{
	static const struct timer_period table[] = { { 100000, 50 }, { MS, 50 }, { 7 * MS + 654321, 5 }, {0} };
	struct timer_state s;
	unsigned before;

	if (!timer_bound(1))
		return;
	timer_limits(0, 0);
	timer_periods(0, 0, table);
	before = timer_events(0);
	timer_start(0, 0, TIMER_GIO_REPEAT, 2 * MS);
	qt_run(11000);
	s = timer_look(0, 0);
	qt_check(s.count == 5 && timer_events(0) == before + 5 && s.period == 2 * MS && !s.elapsed,
		 "%u periods are counted, and the time in them is 0", s.count);
	timer_once(0, 0);
	timer_refusals(0);
	timer_unbind(1);
}

static void run_long(void)
{
	static const struct timer_period table[] = { { 77 * SECOND, 2 }, {0} };

	if (!timer_bound(1))
		return;
	timer_periods(0, 0, table);
	timer_exactly(0, 0, 80 * SECOND);
	timer_exactly(0, 0, timer_longest());
}

static struct qt_device fickle = TIMER(0, QT_LINE(19), 50000000, counter0);
static void run_gone(void)
{
	timer_gone(&fickle, "ti,tm4c-timer");
	qt_inject("timer0", 0, CFG, 0xffffffff, 1);
	qt_check(timer_absent() && !qt_injections_left(), "not bound: bits that must be 0");
}

static bool ours(void) { return timer_or_foreign(qt_line_level(19)); }
static const struct qt_device shared_timer = TIMER(0, QT_ASSERTED(ours), 50000000, counter0);

static void prepare(void) { timer_hw = &fast; }
static void prepare_slow(void) { timer_hw = &slow; }

const struct qt_case qt_cases[] = {
	{ .name = "lm3s6965", .board = &board, .devices = QT_DEVICES(&timers[0], &timers[1], &timers[2], &timers[3]),
	  .prepare = prepare, .run = run_lm3s6965, .max_step_us = 50 },
	{ .name = "lm3s811", .board = &lm3s811evb, .devices = QT_DEVICES(&slow_timers[0], &slow_timers[1], &slow_timers[2]),
	  .prepare = prepare_slow, .run = run_lm3s811, .max_step_us = 50 },
	{ .name = "model", .board = &board, .devices = QT_DEVICES(&bare), .prepare = prepare, .run = run_model,
	  .max_step_us = 50 },
	{ .name = "long", .board = &board, .devices = QT_DEVICES(&timers[0]), .prepare = prepare, .run = run_long,
	  .max_step_us = 1000000 },
	{ .name = "shared", .board = &board, .devices = QT_DEVICES(&shared_timer), .prepare = prepare, .run = timer_shared,
	  .max_step_us = 50 },
	{ .name = "gone", .board = &board, .devices = QT_DEVICES(&fickle), .prepare = prepare, .run = run_gone },
	{0}
};
