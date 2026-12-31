/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_pl031 on three Arm boards that have no UDI guest kernel. */
#include "checks/clock.h"

/* Registers, from the PL031 manual (Arm DDI 0224C). */
#define DR		0x000
#define MR		0x004
#define CR		0x00c
#define IMSC		0x010
#define MIS		0x018
#define PERIPHID2	0xfe8

static uint64_t base(void) { return qt_case->devices[0]->regs[0].base; }
static uint32_t reg(unsigned offset) { return (uint32_t)qt_read(base() + offset, 4, QT_LITTLE); }

static uint64_t now(void) { return reg(DR) * SECOND; }
static uint64_t alarm_at(void) { return reg(MR) * SECOND; }
static bool enabled(void) { return reg(IMSC) != 0; }
static void disturb(void) { qt_write(base() + MR, 4, QT_LITTLE, reg(DR)); }
static const struct clock_regs clock_regs = {
	.driver = "udi_pl031", .step = SECOND, .now = now, .alarm = alarm_at, .enabled = enabled, .disturb = disturb,
};

static void clock(void)
{
	clock_times(&(struct mk_rtc_time){ 2106, 2, 7, 6, 28, 15, 0 }, 0xffffffff);
}

static void old_time(void) { qt_inject("rtc", 0, DR, reg(DR) - 10, 1); }

static void alarms(void)
{
	struct mk_rtc_time target;

	clock_race(old_time);
	/* Another device on the line: the interrupt is not this one's at first. */
	clock_arm(5, &target);
	qt_inject("rtc", 0, MIS, 0, 1);
	clock_ring(&target, 5, clock_events());
	qt_check(qt_unclaimed() == 1, "an interrupt without a cause here is refused");
	clock_alarms();
}

static void odd(void)
{
	struct mk_rtc_time t = CLOCK_BASE_TIME;
	struct mk_rtc_result r;

	/* The designer is not Arm. ST's clocks differ from Arm's. */
	qt_inject("rtc", 0, PERIPHID2, 0x08, 1);
	qt_rescan();
	qt_check(!qt_injections_left() && qt_bound("udi_pl031") == 0, "a clock by another designer is refused");

	/* The clock was never started. */
	qt_inject("rtc", 0, CR, 0, 1);
	qt_rescan();
	r = clock_ask(MK_RTC_GET, NULL);
	qt_check(!qt_injections_left() && r.ok && r.invalid, "the time of a clock that stood still is not valid");
	qt_check(clock_ask(MK_RTC_SET, &t).ok && clock_reads(&t), "until it is set");
}

static void no_alarm(void) { clock_without_alarm(); }

static void small(void) { qt_check(qt_bound("udi_pl031") == 0, "a device without ID registers is refused"); }

#define RTC(tag, address) \
static const struct qt_device tag##_rtc = { \
	.name = "rtc", .compatible = { "arm,pl031", "arm,primecell" }, \
	.regs = { { .base = address, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(0) } }
RTC(versatile, 0x101e8000);
RTC(vexpress, 0x10017000);
RTC(integrator, 0x15000000);
static const struct qt_device no_irq_rtc = {
	.name = "rtc", .compatible = { "arm,pl031", "arm,primecell" },
	.regs = { { .base = 0x101e8000, .size = 0x1000, .widths = 4 } },
};
static const struct qt_device small_rtc = {
	.name = "rtc", .compatible = { "arm,pl031", "arm,primecell" },
	.regs = { { .base = 0x101e8000, .size = 0x200, .widths = 4 } }, .irqs = { QT_LINE(0) },
};

/* The boards want a sound backend. The clock's number is that of info qom-tree. */
#define BOARD(tag, qemu_name, number) \
static const struct qt_board tag = { \
	.name = qemu_name, .qemu = "arm", .machine = qemu_name, .args = QT_LIST("-audio", "none"), \
	.intercept = { .path = "/machine/unattached/device[" number "]", .output = "sysbus-irq" } }
BOARD(versatile, "versatilepb", "22");
BOARD(vexpress, "vexpress-a9", "19");
BOARD(integrator, "integratorcp", "5");

#define CASE(case_name, on, device, function) { \
	.name = case_name, .board = &on, .devices = QT_DEVICES(&device), .run = function, \
	.args = QT_LIST("-rtc", CLOCK_BASE) }
const struct qt_case qt_cases[] = {
	CASE("versatile-clock", versatile, versatile_rtc, clock),
	CASE("versatile-alarms", versatile, versatile_rtc, alarms),
	CASE("vexpress-clock", vexpress, vexpress_rtc, clock),
	CASE("vexpress-alarms", vexpress, vexpress_rtc, alarms),
	CASE("integrator-clock", integrator, integrator_rtc, clock),
	CASE("integrator-alarms", integrator, integrator_rtc, alarms),
	CASE("odd", versatile, versatile_rtc, odd),
	CASE("no-alarm", versatile, no_irq_rtc, no_alarm),
	CASE("small", versatile, small_rtc, small),
	{0}
};
