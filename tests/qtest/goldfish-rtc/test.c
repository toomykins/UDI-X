/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_goldfish_rtc on two big-endian boards. On m68k virt the device is
 * big-endian as well, on or1k virt it is little-endian. */
#include "checks/clock.h"

#define TIME_LOW	0x00
#define TIME_HIGH	0x04
#define ALARM_LOW	0x08
#define ALARM_HIGH	0x0c
#define IRQ_ENABLED	0x10
#define ALARM_STATUS	0x18

static const struct qt_board m68k_virt, or1k_virt;
static uint64_t base(void) { return qt_case->devices[0]->regs[0].base; }
static enum qt_order order(void) { return qt_case->board == &m68k_virt ? QT_BIG : QT_LITTLE; }
static uint64_t reg(unsigned offset) { return qt_read(base() + offset, 4, order()); }
static uint64_t pair(unsigned offset)
{
	uint64_t low = reg(offset);		/* first: it latches the other */

	return reg(offset + 4) << 32 | low;
}

static uint64_t now(void) { return pair(TIME_LOW); }
static uint64_t alarm_at(void) { return pair(ALARM_LOW); }
static bool enabled(void) { return reg(IRQ_ENABLED) != 0; }
static void disturb(void)
{
	qt_write(base() + ALARM_HIGH, 4, order(), 0);
	qt_write(base() + ALARM_LOW, 4, order(), 0);
}
static const struct clock_regs clock_regs = {
	.driver = "udi_goldfish_rtc", .step = 1000000, .now = now, .alarm = alarm_at, .enabled = enabled,
	.disturb = disturb,
};

static void clock(void)
{
	struct mk_rtc_time t = CLOCK_BASE_TIME;
	struct mk_rtc_result r;
	uint64_t ns;

	clock_times(&(struct mk_rtc_time){ 2262, 4, 11, 23, 47, 16, 5 }, 9223372036);

	clock_ask(MK_RTC_SET, &t);
	qt_run(1234567);
	ns = now();
	r = clock_ask(MK_RTC_GET, NULL);
	qt_check(r.ok && r.time.sec == t.sec + 1 && r.msec >= 234 && r.msec <= 236 && r.msec == ns / 1000000 % 1000,
		 "the clock has milliseconds (%u)", r.msec);

	/* Past the largest signed number, as if the device were broken. */
	qt_inject("rtc", 0, TIME_HIGH, 0x80000000, 1);
	r = clock_ask(MK_RTC_GET, NULL);
	qt_check(r.ok && r.invalid && r.time.year == 2262, "a negative time is not valid");
}

/* One of the upper half is 4.3 s. */
static void old_time(void) { qt_inject("rtc", 0, TIME_HIGH, (uint32_t)(now() >> 32) - 2, 1); }

static void alarms(void)
{
	struct mk_rtc_time target;

	clock_race(old_time);
	/* Another device on the line: here the alarm has not been reached. */
	clock_arm(5, &target);
	qt_inject("rtc", 0, ALARM_STATUS, 1, 1);
	clock_ring(&target, 5, clock_events());
	qt_check(qt_unclaimed() == 1, "an interrupt without a cause here is refused");
	clock_alarms();
}

static void odd(void)
{
	uint32_t high = (uint32_t)reg(TIME_HIGH);

	/* Every register that the driver looks at reads as 0. */
	qt_write(base() + TIME_HIGH, 4, order(), 0);
	qt_inject("rtc", 0, ALARM_HIGH, 0, 2);
	qt_rescan();
	qt_check(!qt_injections_left() && qt_bound("udi_goldfish_rtc") == 0, "no driver binds if nothing answers");

	qt_write(base() + TIME_HIGH, 4, order(), high);
	/* The first version of the device has no alarm registers. */
	qt_inject("rtc", 0, ALARM_HIGH, 0, 2);
	qt_rescan();
	qt_check(!qt_injections_left(), "a clock without alarm");
	clock_without_alarm();
}

static void no_alarm(void) { clock_without_alarm(); }

static const struct qt_device m68k_rtc = {
	.name = "rtc", .compatible = { "google,goldfish-rtc" },
	.regs = { { .base = 0xff006000, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(0) },
	.attrs = { QT_BOOL("plat_big_endian", 1) },
};
static const struct qt_device m68k_no_irq = {
	.name = "rtc", .compatible = { "google,goldfish-rtc" },
	.regs = { { .base = 0xff006000, .size = 0x1000, .widths = 4 } },
	.attrs = { QT_BOOL("plat_big_endian", 1) },
};
static const struct qt_device or1k_rtc = {
	.name = "rtc", .compatible = { "google,goldfish-rtc" },
	.regs = { { .base = 0x96005000, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(0) },
};

static const struct qt_board m68k_virt = {
	.name = "m68k-virt", .qemu = "m68k", .machine = "virt",
	.intercept = { .path = "/machine/unattached/device[8]", .output = "sysbus-irq" },
};
static const struct qt_board or1k_virt = {
	.name = "or1k-virt", .qemu = "or1k", .machine = "virt",
	.intercept = { .path = "/machine/unattached/device[3]", .output = "sysbus-irq" },
};

#define CASE(case_name, on, device, function) { \
	.name = case_name, .board = &on, .devices = QT_DEVICES(&device), .run = function, \
	.args = QT_LIST("-rtc", CLOCK_BASE) }
const struct qt_case qt_cases[] = {
	CASE("m68k-clock", m68k_virt, m68k_rtc, clock),
	CASE("m68k-alarms", m68k_virt, m68k_rtc, alarms),
	CASE("or1k-clock", or1k_virt, or1k_rtc, clock),
	CASE("or1k-alarms", or1k_virt, or1k_rtc, alarms),
	CASE("odd", m68k_virt, m68k_rtc, odd),
	CASE("no-alarm", m68k_virt, m68k_no_irq, no_alarm),
	{0}
};
