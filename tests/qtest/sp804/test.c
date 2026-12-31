/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_sp804 on the timers of versatilepb, vexpress-a9 and highbank. The checks
 * are in checks/timer.h. */
#include <udi.h>
#include "checks/timer.h"

#define LOAD	0x00
#define VALUE	0x04
#define CONTROL	0x08
#define RIS	0x10

static uint32_t reg(uint64_t address) { return (uint32_t)qt_read(address, 4, QT_LITTLE); }

static bool is_set(uint64_t base, unsigned mode, uint32_t ticks, unsigned divisor)
{
	uint32_t control = reg(base + CONTROL), prescale = divisor == 256 ? 8 : divisor == 16 ? 4 : 0;

	if (!ticks)
		return !(control & 0xa0);
	return control == (prescale | (mode == TIMER_GIO_ONCE ? 0xa3 : 0xe2)) && reg(base + LOAD) == ticks;
}

static uint32_t counter(uint32_t ticks, uint32_t after) { return ticks - after; }
static void restart(uint64_t base) { qt_write(base + CONTROL, 4, QT_LITTLE, 0xe2); }

#define HW(rate) { .driver = "sp804", .timers = 2, .hz = rate, .divisors = { 1, 16, 256 }, .stride = 0x20, \
	.status = RIS, .load = LOAD, .count = VALUE, .is_set = is_set, .counter = counter, .restart = restart }
static const struct timer_hw one_mhz = HW(1000000), calxeda = HW(150000000);

/* ---- boards -------------------------------------------------------------------- */

static const struct qt_board versatilepb = {
	.name = "versatilepb", .qemu = "arm", .machine = "versatilepb", .args = QT_LIST("-audio", "none"),
	.intercept = { .path = "/machine/unattached/device[2]" },	/* PL190 */
};
static const struct qt_board vexpress_a9 = {
	.name = "vexpress-a9", .qemu = "arm", .machine = "vexpress-a9", .args = QT_LIST("-audio", "none"),
	.intercept = { .path = "/machine/unattached/device[1]" },	/* A9MPCore, whose inputs are the SPIs */
};
static const struct qt_board highbank = {
	.name = "highbank", .qemu = "arm", .machine = "highbank",
	.intercept = { .path = "/machine/unattached/device[2]" },	/* the same */
};

#define SP804(id, address, irq, rate) {						\
	.name = id, .compatible = { "arm,sp804", "arm,primecell" },		\
	.regs = { { .base = address, .size = 0x1000, .widths = 4 } }, .irqs = { irq }, \
	.attrs = { QT_U32("plat_clock_frequency", rate) } }
static const struct qt_device versatile[] = {
	SP804("timer01", 0x101e2000, QT_LINE(4), 1000000), SP804("timer23", 0x101e3000, QT_LINE(5), 1000000),
};
static const struct qt_device vexpress[] = {
	SP804("timer01", 0x10011000, QT_LINE(2), 1000000), SP804("timer23", 0x10012000, QT_LINE(3), 1000000),
	SP804("tile", 0x100e4000, QT_LINE(48), 1000000),
};
static const struct qt_device calxeda_timer = SP804("timer", 0xfff34000, QT_LINE(18), 150000000);

static bool ours(void) { return timer_or_foreign(qt_line_level(4)); }
static const struct qt_device shared_timer = SP804("timer01", 0x101e2000, QT_ASSERTED(ours), 1000000);

/* ---- cases ----------------------------------------------------------------------- */

/* Both timers expire at the same time, so one interrupt is for two. */
static void at_once(void)
{
	unsigned long before;
	unsigned events;

	qt_hold_interrupts(true);
	timer_start(0, 0, TIMER_GIO_ONCE, MS);
	timer_start(0, 1, TIMER_GIO_ONCE, MS);
	qt_run(2000);
	before = qt_interrupts("timer01");
	events = timer_events(0);
	qt_hold_interrupts(false);
	qt_run(1000);
	qt_check(qt_interrupts("timer01") == before + 1 && timer_events(0) == events + 2 &&
		 timer_look(0, 0).count == 1 && timer_look(0, 1).count == 1, "one interrupt for both timers is two events");
}

static void run_versatile(void)
{
	timer_hw = &one_mhz;
	if (qt_bound("sp804") == 2) {
		timer_together(0, 0, 0, 1);
		timer_together(0, 1, 1, 0);
		at_once();
	}
	timer_all(2);
}

static void run_vexpress(void) { timer_hw = &one_mhz; timer_all(3); }
static void run_highbank(void) { timer_hw = &calxeda; timer_all(1); }
static void run_shared(void) { timer_hw = &one_mhz; timer_shared(); }

static void run_long(void)
{
	timer_hw = qt_case->board == &highbank ? &calxeda : &one_mhz;
	if (timer_bound(1)) {
		timer_long(0, 0);
		timer_long(0, 1);
	}
}

static struct qt_device fickle = SP804("fickle", 0x101e2000, QT_LINE(4), 1000000);
static void run_gone(void)
{
	static const struct { unsigned offset, value; } id[] = {
		{ 0xfe0, 0x05 }, { 0xfe4, 0x10 }, { 0xfe8, 0x15 }, { 0xff0, 0 }, { 0xff4, 0 }, { 0xff8, 0 }, { 0xffc, 0 },
	};
	unsigned i, refused = 0;

	timer_hw = &one_mhz;
	timer_gone(&fickle, "hisilicon,sp804");
	qt_unbind("sp804");
	for (i = 0; i < sizeof id / sizeof *id; i++) {
		qt_write(0x101e2000 + CONTROL, 4, QT_LITTLE, 0x82);
		qt_inject("fickle", 0, id[i].offset, id[i].value, 1);
		refused += timer_absent() && !qt_injections_left() && reg(0x101e2000 + CONTROL) == 0x82;
	}
	qt_check(refused == i, "%u of %u wrong IDs are refused and the device is left alone", refused, i);
	qt_inject("fickle", 0, 0xfe8, 0x24, 1);
	qt_rescan();
	qt_check(timer_bound(1) && !qt_injections_left() && timer_off(0, 0), "another revision is not");
}

const struct qt_case qt_cases[] = {
	{ .name = "versatilepb", .board = &versatilepb, .devices = QT_DEVICES(&versatile[0], &versatile[1]),
	  .run = run_versatile, .max_step_us = 50 },
	{ .name = "vexpress-a9", .board = &vexpress_a9, .devices = QT_DEVICES(&vexpress[0], &vexpress[1], &vexpress[2]),
	  .run = run_vexpress, .max_step_us = 50 },
	{ .name = "highbank", .board = &highbank, .devices = QT_DEVICES(&calxeda_timer), .run = run_highbank,
	  .max_step_us = 50 },
	{ .name = "versatilepb-long", .board = &versatilepb, .devices = QT_DEVICES(&versatile[0]), .run = run_long,
	  .max_step_us = 100000000 },
	{ .name = "highbank-long", .board = &highbank, .devices = QT_DEVICES(&calxeda_timer), .run = run_long,
	  .max_step_us = 10000000 },
	{ .name = "shared", .board = &versatilepb, .devices = QT_DEVICES(&shared_timer), .run = run_shared,
	  .max_step_us = 50 },
	{ .name = "gone", .board = &versatilepb, .devices = QT_DEVICES(&fickle), .run = run_gone },
	{0}
};
