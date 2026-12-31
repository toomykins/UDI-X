/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_cmsdk_timer and udi_sse_timer. The checks are in checks/timer.h. */
#include <udi.h>
#include "cmsdk.h"
#include "checks/timer.h"

static uint32_t reg(uint64_t address) { return (uint32_t)qt_read(address, 4, QT_LITTLE); }
static uint32_t down(uint32_t ticks, uint32_t after) { return ticks - after; }

/* ---- APB timer --------------------------------------------------------------- */

#define T_CTRL	0x00
#define T_VALUE	0x04
#define T_RELOAD	0x08
#define T_INTSTATUS	0x0c

/* It has no mode for a single run. The reload value is one less than the period. */
static bool single_set(uint64_t base, unsigned mode, uint32_t ticks, unsigned divisor)
{
	(void)mode;
	return ticks ? reg(base + T_CTRL) == 9 && reg(base + T_RELOAD) == ticks - 1 && divisor == 1 : !reg(base + T_CTRL);
}
static void single_restart(uint64_t base) { qt_write(base + T_CTRL, 4, QT_LITTLE, 9); }

#define SINGLE(rate) { .driver = "cmsdk_timer", .timers = 1, .hz = rate, .divisors = { 1 }, \
	.status = T_INTSTATUS, .load = T_RELOAD, .count = T_VALUE, .is_set = single_set, .counter = down, \
	.restart = single_restart }

/* ---- APB dual timer ------------------------------------------------------------ */

#define D_LOAD	0x00
#define D_VALUE	0x04
#define D_CONTROL	0x08
#define D_RIS	0x10

static bool dual_set(uint64_t base, unsigned mode, uint32_t ticks, unsigned divisor)
{
	uint32_t control = reg(base + D_CONTROL), prescale = divisor == 256 ? 8 : divisor == 16 ? 4 : 0;

	if (!ticks)
		return !(control & 0xa0);
	return control == (0xe2 | prescale | (mode == TIMER_GIO_ONCE)) && reg(base + D_LOAD) == ticks - 1;
}
static void dual_restart(uint64_t base) { qt_write(base + D_CONTROL, 4, QT_LITTLE, 0xe2); }

#define DUAL(rate) { .driver = "cmsdk_timer", .timers = 2, .hz = rate, .divisors = { 1, 16, 256 }, .stride = 0x20, \
	.status = D_RIS, .load = D_LOAD, .count = D_VALUE, .is_set = dual_set, .counter = down, .restart = dual_restart, .exact = true }

/* ---- SSE system timer ----------------------------------------------------------- */

#define S_COUNT	0x00
#define S_CTL	0x2c
#define S_NEXT	0x40
#define S_RELOAD	0x48
#define S_AUTO	0x4c

static uint64_t sse_base;	/* the timer that a check has looked at last */

static bool sse_set(uint64_t base, unsigned mode, uint32_t ticks, unsigned divisor)
{
	(void)mode;
	sse_base = base;
	return ticks ? (reg(base + S_CTL) & 3) == 1 && (reg(base + S_AUTO) & 1) && reg(base + S_RELOAD) == ticks &&
			       divisor == 1 : !reg(base + S_CTL) && !reg(base + S_AUTO);
}
/* The system counter so many ticks after the start of the present period */
static uint32_t sse_counter(uint32_t ticks, uint32_t after)
{
	return reg(sse_base + S_NEXT) - ticks + after;
}
static void sse_restart(uint64_t base)
{
	qt_write(base + S_AUTO, 4, QT_LITTLE, 1);
	qt_write(base + S_CTL, 4, QT_LITTLE, 1);
}

/* A tick is 31.25 ns. The model sets its alarm for a whole ns, rounded down. There it
 * finds that the count is not reached yet, and tries again. In a qtest the clock
 * stands still meanwhile, so that never ends. Only 4 ticks are whole ns. */
#define SSE_GRID	125

/* ---- cases ------------------------------------------------------------------------ */

static const struct timer_hw an385_single = SINGLE(AN385_SYSCLK), an385_dual = DUAL(AN385_SYSCLK),
	an505_single = SINGLE(AN505_SYSCLK), an505_dual = DUAL(AN505_SYSCLK),
	sse = { .driver = "sse_timer", .timers = 1, .hz = AN547_SYSCLK, .divisors = { 1 }, .status = S_CTL,
		.load = S_RELOAD, .count = S_COUNT, .is_set = sse_set, .counter = sse_counter, .restart = sse_restart,
		.grid = SSE_GRID };

#define TIMER(name_, compatible_, base_, irq_, hz) {					\
	.name = name_, .compatible = { compatible_ },					\
	.regs = { { .base = (base_), .size = 0x1000, .widths = 4 } }, .irqs = { irq_ },	\
	.attrs = { QT_U32("plat_clock_frequency", hz) } }
const struct qt_device an385_timer0 = TIMER("timer0", "arm,mps2-timer", AN385_TIMER0, QT_LINE(8), AN385_SYSCLK);
const struct qt_device an385_timer1 = TIMER("timer1", "arm,cmsdk-timer", AN385_TIMER1, QT_LINE(9), AN385_SYSCLK);
const struct qt_device an385_dualtimer = TIMER("dual", "arm,cmsdk-dtimer", AN385_DUALTIMER, QT_LINE(10), AN385_SYSCLK);
const struct qt_device an505_timer0 = TIMER("timer0", "arm,cmsdk-timer", AN505_TIMER0, QT_LINE(3), AN505_SYSCLK);
const struct qt_device an505_dualtimer = TIMER("dual", "arm,cmsdk-dtimer", AN505_DUALTIMER, QT_LINE(5), AN505_SYSCLK);
const struct qt_device an547_timer0 = TIMER("timer0", "arm,sse-timer", AN547_TIMER0, QT_LINE(3), AN547_SYSCLK);
const struct qt_device an547_timer2 = TIMER("timer2", "arm,sse-timer", AN547_TIMER2, QT_LINE(5), AN547_SYSCLK);

static bool line8(void) { return timer_or_foreign(qt_line_level(8)); }
static bool line10(void) { return timer_or_foreign(qt_line_level(10)); }
static bool line3(void) { return timer_or_foreign(qt_line_level(3)); }
const struct qt_device shared_timer = TIMER("timer0", "arm,cmsdk-timer", AN385_TIMER0, QT_ASSERTED(line8), AN385_SYSCLK);
const struct qt_device shared_dualtimer = TIMER("dual", "arm,cmsdk-dtimer", AN385_DUALTIMER, QT_ASSERTED(line10), AN385_SYSCLK);
const struct qt_device shared_ssetimer = TIMER("timer0", "arm,sse-timer", AN547_TIMER0, QT_ASSERTED(line3), AN547_SYSCLK);

/* Without a prescaler the longest period is 2^32 - 1 ticks. */
static void longest(int unit)
{
	timer_exactly(unit, 0, timer_longest() / 3);
	timer_exactly(unit, 0, timer_longest());
}

static void choose(void)
{
	bool dual = !strcmp(DEVICE->compatible[0], "arm,cmsdk-dtimer"), an505 = ON("mps2-an505");

	timer_hw = !strcmp(DEVICE->compatible[0], "arm,sse-timer") ? &sse :
		   an505 ? (dual ? &an505_dual : &an505_single) : dual ? &an385_dual : &an385_single;
}

/* Both counters of a dual timer expire at the same time, so one interrupt is
 * for two. */
static void at_once(void)
{
	unsigned long before;
	unsigned events;

	qt_hold_interrupts(true);
	timer_start(0, 0, TIMER_GIO_ONCE, MS);
	timer_start(0, 1, TIMER_GIO_ONCE, MS);
	qt_run(2000);
	before = qt_interrupts("dual");
	events = timer_events(0);
	qt_hold_interrupts(false);
	qt_run(1000);
	qt_check(qt_interrupts("dual") == before + 1 && timer_events(0) == events + 2 &&
		 timer_look(0, 0).count == 1 && timer_look(0, 1).count == 1, "one interrupt for both timers is two events");
}

/* An expiry comes between the driver's reads: what it has read first belongs to
 * the period before. */
static void sse_race(void)
{
	uint32_t next;
	struct timer_state s;

	timer_start(0, 0, TIMER_GIO_REPEAT, MS);
	qt_run(300);
	next = reg(timer_base(0, 0) + S_NEXT);
	qt_inject("timer0", 0, S_NEXT, next - AN547_SYSCLK / 1000, 1);
	qt_inject_also("timer0", 0, S_COUNT, next - AN547_SYSCLK / 1000 - 1, 1);
	s = timer_look(0, 0);
	qt_check(!qt_injections_left() && !s.count && s.elapsed >= 300000 && s.elapsed < 400000,
		 "READ while the period changes: %llu ns", (unsigned long long)s.elapsed);
	timer_stop(0, 0);
}

void timer_run(void)
{
	int units = qt_case->devices[1] ? 2 : 1;

	choose();
	if (qt_bound(timer_hw->driver) == (unsigned)units && (units == 2 || timer_hw->timers == 2)) {
		timer_together(0, 0, units - 1, timer_hw->timers - 1);
		if (timer_hw->timers == 2)
			at_once();
		if (timer_hw == &sse)
			sse_race();
	}
	timer_all(units);
}

void timer_run_long(void)
{
	choose();
	if (!timer_bound(1))
		return;
	if (timer_hw->timers == 2) {
		timer_long(0, 0);
		timer_long(0, 1);
	} else {
		longest(0);
	}
}

void timer_run_shared(void) { choose(); timer_shared(); }

/* The device goes, and there are wrong ones. The description is changed. */
struct qt_device fickle_timer = TIMER("fickle", "arm,cmsdk-timer", AN385_TIMER0, QT_LINE(8), AN385_SYSCLK);
struct qt_device fickle_dualtimer = TIMER("fickle", "arm,cmsdk-dtimer", AN385_DUALTIMER, QT_LINE(10), AN385_SYSCLK);
struct qt_device fickle_ssetimer = TIMER("fickle", "arm,sse-timer", AN547_TIMER0, QT_LINE(3), AN547_SYSCLK);

void timer_run_gone(void)
{
	struct qt_device *d = ON("mps2-an385") ? DEVICE == &fickle_timer ? &fickle_timer : &fickle_dualtimer :
			      &fickle_ssetimer;
	static const uint16_t id[] = { 0xfe0, 0xfe4, 0xfe8, 0xff0, 0xff4, 0xff8, 0xffc };
	uint64_t base = d->regs[0].base;
	unsigned i, refused = 0;

	choose();
	timer_gone(d, "arm,sp804");
	qt_unbind(timer_hw->driver);
	for (i = 0; i < sizeof id / sizeof *id; i++) {
		(*timer_hw->restart)(base);
		qt_inject("fickle", 0, id[i], reg(base + id[i]) ^ 1, 1);
		refused += timer_absent() && !qt_injections_left() && !timer_off(0, 0);
	}
	qt_check(refused == i, "%u of %u wrong IDs are refused and the device is left alone", refused, i);
	qt_inject("fickle", 0, 0xfe8, reg(base + 0xfe8) ^ 0x30, 1);
	qt_rescan();
	qt_check(timer_bound(1) && !qt_injections_left() && timer_off(0, 0), "another revision is not");
}
