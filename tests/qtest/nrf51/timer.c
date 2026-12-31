/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_nrf51_timer. The checks are in checks/timer.h. */
#include <udi.h>
#include "nrf51.h"
#include "checks/timer.h"

#define START		0x000
#define CAPTURE2	0x048
#define COMPARE0	0x140
#define SHORTS		0x200
#define INTENSET	0x304
#define MODE		0x504
#define BITMODE		0x508
#define PRESCALER	0x510
#define CC0		0x540
#define CC1		0x544
#define CC2		0x548
#define CLOCK		16000000

static uint32_t reg(uint64_t address) { return (uint32_t)qt_read(address, 4, QT_LITTLE); }

static uint32_t capture(uint64_t base)
{
	qt_write(base + CAPTURE2, 4, QT_LITTLE, 1);
	return reg(base + CC2);
}

/* No register tells whether the timer runs. Its counter does, within one tick
 * of the slowest setting. */
static bool is_set(uint64_t base, unsigned mode, uint32_t ticks, unsigned divisor)
{
	uint32_t before;

	if (!ticks) {
		before = capture(base);
		qt_run(40);
		return capture(base) == before && !reg(base + INTENSET);
	}
	return reg(base + INTENSET) == 0x10000 && reg(base + SHORTS) == (mode == TIMER_GIO_ONCE ? 0x100 : 1) &&
	       !reg(base + MODE) && reg(base + BITMODE) == 3 && 1u << reg(base + PRESCALER) == divisor &&
	       reg(base + CC0) == ticks;
}
static uint32_t counter(uint32_t ticks, uint32_t after) { (void)ticks; return after; }
/* After a single expiry the shortcut to STOP is still set, and with it a start
 * ends by itself. */
static void restart(uint64_t base)
{
	qt_write(base + SHORTS, 4, QT_LITTLE, 0);
	qt_write(base + START, 4, QT_LITTLE, 1);
}

static const struct timer_hw hw = {
	.driver = "nrf51timer", .timers = 1, .hz = CLOCK, .divisors = { 1, 2, 4, 8, 16, 32, 64, 128, 256, 512 },
	.status = COMPARE0, .load = CC0, .count = CC1, .is_set = is_set, .counter = counter, .restart = restart,
};

void timer_run(void)
{
	timer_hw = &hw;
	timer_all(3);
}

void timer_days(void)
{
	timer_hw = &hw;
	if (timer_bound(1))
		timer_long(0, 0);
}

void timer_pair(void)
{
	timer_hw = &hw;
	if (timer_bound(2))
		timer_together(0, 0, 1, 0);
}

struct qt_device timer_fickle = NRF51_TIMER("timer", NRF51_TIMER0);

void timer_choice(void)
{
	timer_hw = &hw;
	timer_gone(&timer_fickle, "nordic,nrf-rtc");
	timer_fickle.attrs[0].value = 32000000;
	qt_check(timer_absent(), "not bound: a clock that the chip does not have");
	timer_fickle.attrs[0].value = CLOCK;
	/* TIMER1 and TIMER2 of the real chip. The second value is what they
	 * hold after 67200 ticks. */
	qt_inject("timer", 0, CC1, 5, 1);
	qt_inject_also("timer", 0, CC1, 67200 - 65536, 1);
	qt_check(timer_absent() && !qt_injections_left(), "not bound: a counter of 16 bits");
	timer_fickle.attrs[0].name = "clock";
	qt_rescan();
	qt_check(QT_WAIT(mk_gio_units() == 1, 10), "bound: the clock need not be told");
}

static bool line(void) { return timer_or_foreign(qt_line_level(8)); }
const struct qt_device timer_on_shared_line = {
	.name = "timer", .compatible = { "nordic,nrf-timer" }, .regs = NRF51_REGS(NRF51_TIMER0),
	.irqs = { QT_ASSERTED(line) },
};

void timer_line(void)
{
	timer_hw = &hw;
	timer_shared();
}
