/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_zynqmp_rtc against QEMU's xlnx-zynmp.rtc on xlnx-zcu102 and
 * xlnx-versal-virt. The model counts, and takes neither a new time nor
 * compares the alarm. The test plays the controller there: comparator() is the
 * alarm's interrupt, and the reads of registers that the chip would have
 * changed are injected.
 */
#include <stdio.h>
#include <string.h>
#include <udi.h>
#include "qtest.h"
#include "mk_rtc.h"

#define SET_TIME_WRITE	0x00
#define SET_TIME_READ	0x04
#define CALIB_WRITE	0x08
#define CALIB_READ	0x0c
#define CURRENT_TIME	0x10
#define ALARM		0x18
#define INT_STATUS	0x20
#define INT_MASK	0x24
#define INT_EN		0x28
#define INT_DIS		0x2c
#define CONTROL		0x40
#define ALARMED		2

static uint32_t reg(unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[0]->regs[0].base + offset, 4, QT_LITTLE);
}

static void set_reg(unsigned offset, uint32_t value)
{
	qt_write(qt_case->devices[0]->regs[0].base + offset, 4, QT_LITTLE, value);
}

static void inject(unsigned offset, uint32_t value, unsigned count) { qt_inject("rtc", 0, offset, value, count); }

/* The interrupt of the alarm: the status is latched when the time is that of
 * ALARM, and stays until the driver has had the interrupt, which clears it. */
static bool latched;
static unsigned long had;
static unsigned others;			/* interrupts of another device on the line */

static bool comparator(void)
{
	if (others) {
		others--;
		return true;
	}
	if (qt_interrupts("rtc") != had) {
		had = qt_interrupts("rtc");
		latched = false;
	}
	if (reg(CURRENT_TIME) == reg(ALARM))
		latched = true;
	if (!latched || (reg(INT_MASK) & ALARMED))
		return false;
	qt_inject_also("rtc", 0, INT_STATUS, ALARMED, 1);
	return true;
}

/* ---- requests ------------------------------------------------------------- */

/* -rtc base= of most cases, and its count of seconds */
#define BASE		"2026-07-04T17:06:05"
#define BASE_TIME	{ 2026, 7, 4, 17, 6, 5, 6 }
#define BASE_SECS	1783184765u

static struct mk_rtc_result ask(enum mk_rtc_op op, const struct mk_rtc_time *t)
{
	struct mk_rtc_result r = { 0 };

	if (mk_rtc_start(op, t) || !QT_WAIT(mk_rtc_done(&r), 1000))
		qt_fatal("request %d is not completed", op);
	return r;
}

static bool same(const struct mk_rtc_time *a, const struct mk_rtc_time *b)
{
	return a->year == b->year && a->month == b->month && a->day == b->day && a->hour == b->hour &&
	       a->min == b->min && a->sec == b->sec;
}

static bool reads(const struct mk_rtc_time *t)
{
	struct mk_rtc_result r = ask(MK_RTC_GET, NULL);

	qt_log("%u-%02u-%02u %02u:%02u:%02u, day %u of the week%s", r.time.year, r.time.month, r.time.day,
	       r.time.hour, r.time.min, r.time.sec, r.time.wday, r.invalid ? ", invalid" : "");
	return r.ok && !r.invalid && same(&r.time, t) && r.time.wday == t->wday;
}

static unsigned events(void)
{
	struct mk_rtc_result last;

	return mk_rtc_events(&last);
}

static bool ready(void)
{
	return qt_check(qt_bound("udi_zynqmp_rtc") == 1 && mk_rtc_ready(), "the driver and its client are bound");
}

/* ---- the time ------------------------------------------------------------------ */

static void clock(void)
{
	struct mk_rtc_time start = BASE_TIME;

	if (!ready())
		return;
	if (qt_fault("other-day"))
		start.day++;
	qt_check(reads(&start), "the time is the one QEMU started with");
	qt_run(3000000);
	start.sec += 3;
	qt_check(reads(&start) && reg(CURRENT_TIME) == BASE_SECS + 3, "3 s later it is 3 s more");
	qt_check(reg(CONTROL) == 0x81000000 && reg(CALIB_WRITE) == 0x7fff && reg(INT_MASK) == 3,
		 "the battery is in use, a clock without calibration has one, and the interrupts are off");
}

/* The last second of a February, and of the counter. */
static void leap(void)
{
	if (!ready())
		return;
	qt_check(reads(&(struct mk_rtc_time){ 2028, 2, 29, 23, 59, 59, 2 }), "a leap day");
	qt_run(1000000);
	qt_check(reads(&(struct mk_rtc_time){ 2028, 3, 1, 0, 0, 0, 3 }), "ends");
}

static void last(void)
{
	if (!ready())
		return;
	qt_check(reads(&(struct mk_rtc_time){ 2106, 2, 7, 6, 28, 14, 0 }), "the second but one");
	qt_run(1000000);
	qt_check(reads(&(struct mk_rtc_time){ 2106, 2, 7, 6, 28, 15, 0 }) && reg(CURRENT_TIME) == ~0u, "and the last");
}

/* Counts of seconds computed with Python's calendar module. */
static const struct { struct mk_rtc_time t; uint32_t secs; } times[] = {
	{ { 1970, 1, 1, 0, 0, 0, 4 }, 0 }, { { 1999, 12, 31, 23, 59, 59, 5 }, 946684799 },
	{ { 2000, 2, 29, 12, 34, 56, 2 }, 951827696 }, { { 2028, 2, 29, 0, 0, 0, 2 }, 1835395200 },
	{ { 2100, 3, 1, 0, 0, 0, 1 }, 4107542400 }, { { 2106, 2, 7, 6, 28, 15, 0 }, 0xffffffff },
};

static void set(void)
{
	struct mk_rtc_time base = BASE_TIME, t = times[3].t;
	unsigned i, n;

	if (!ready())
		return;
	qt_check(ask(MK_RTC_SET, &t).status == UDI_STAT_HW_PROBLEM && reads(&base),
		 "the model does not take a new time, and the driver says so");

	/* A clock that takes it. */
	for (i = n = 0; i < sizeof times / sizeof *times; i++) {
		uint32_t next = times[i].secs + 1;

		inject(SET_TIME_READ, next, 1);
		n += ask(MK_RTC_SET, &times[i].t).ok && !qt_injections_left() && reg(SET_TIME_WRITE) == next;
		inject(SET_TIME_READ, qt_fault("other-time") ? next + 60 : next, 2);
		n += reads(&times[i].t) && reads(&times[i].t) && !qt_injections_left();
		/* The second ends. */
		inject(INT_STATUS, 1, 1);
		n += reads(&base) && !qt_injections_left() && reads(&base);
	}
	qt_check(n == 3 * i, "%u times are set for the next second, and read back before and after it: %u of %u right",
		 i, n, 3 * i);

	n = reg(SET_TIME_WRITE);
	t = times[i - 1].t;
	t.min++;
	qt_check(ask(MK_RTC_SET, &t).status == UDI_STAT_INVALID_STATE &&
		 ask(MK_RTC_SET_ALARM, &t).status == UDI_STAT_INVALID_STATE, "what does not fit into the counter is refused");
	t = (struct mk_rtc_time){ 2027, 2, 29, 0, 0, 0, 0 };
	qt_check(ask(MK_RTC_SET, &t).status == UDI_STAT_INVALID_STATE && reg(SET_TIME_WRITE) == n,
		 "so is a day that does not exist, and nothing is written");
}

/* ---- the alarm --------------------------------------------------------------------- */

static void arm(const struct mk_rtc_time *t, uint32_t secs)
{
	struct mk_rtc_result r;

	qt_check(ask(MK_RTC_SET_ALARM, t).ok && reg(ALARM) == secs && reg(INT_MASK) == 1,
		 "an alarm is in the registers");
	r = ask(MK_RTC_GET_ALARM, NULL);
	qt_check(r.ok && r.armed && same(&r.time, t), "and reported as armed");
}

static void alarms(void)
{
	struct mk_rtc_time t = BASE_TIME;
	struct mk_rtc_result r;
	unsigned long irqs = qt_interrupts(NULL);
	unsigned n = events();
	uint32_t now;

	if (!ready())
		return;
	t.sec += 5;
	arm(&t, BASE_SECS + 5);
	qt_run(3000000);
	qt_check(events() == n && qt_interrupts(NULL) == irqs, "it does not come early");
	QT_WAIT(events() != n, 5000);
	qt_check(mk_rtc_events(&r) == n + 1 && r.ok && !r.invalid && same(&r.time, &t) &&
		 reg(CURRENT_TIME) == BASE_SECS + 5, "it comes in its second");
	qt_check(qt_interrupts(NULL) == irqs + 1 && !ask(MK_RTC_GET_ALARM, NULL).armed && reg(INT_MASK) == 3,
		 "with one interrupt, and is over");
	qt_run(3000000);
	qt_check(events() == n + 1, "it does not come again");
	qt_check(ask(MK_RTC_SET_ALARM, &t).status == UDI_STAT_INVALID_STATE, "an alarm in the past is refused");

	/* An interrupt without the alarm's time: 17:06:25 has not come. */
	t.sec = 25;
	arm(&t, BASE_SECS + 20);
	n = events();
	irqs = qt_interrupts(NULL);
	latched = true;
	qt_run(10000);
	qt_check(qt_interrupts(NULL) == irqs + 1 && events() == n && reg(INT_MASK) == 1 && reg(ALARM) == BASE_SECS + 20,
		 "an early interrupt is no alarm, and it is armed again");

	/* The clock is set past it. */
	inject(SET_TIME_READ, BASE_SECS + 61, 2);
	t.min++;
	t.sec = 5;
	qt_check(ask(MK_RTC_SET, &t).ok, "the clock is set to a time after the alarm");
	qt_run(10000);
	qt_check(mk_rtc_events(&r) == n + 1 && r.ok && same(&r.time, &t) && reg(INT_MASK) == 3 && !qt_injections_left(),
		 "which comes at once, with the new time");
	inject(INT_STATUS, 1, 1);
	ask(MK_RTC_GET, NULL);

	/* Its second ends while it is being armed. */
	now = reg(CURRENT_TIME);
	t = (struct mk_rtc_time)BASE_TIME;
	t.sec = 5 + (now - BASE_SECS) - 2;
	n = events();
	inject(CURRENT_TIME, now - 10, 1);
	qt_check(ask(MK_RTC_SET_ALARM, &t).ok && !qt_injections_left(), "an alarm is accepted just before its time");
	qt_run(10000);
	qt_check(events() == n + 1 && reg(INT_MASK) == 3, "it has passed when it is armed, and comes at once");

	/* Taken back, and left behind. */
	t.sec += 7;
	arm(&t, now + 5);
	n = events();
	qt_check(ask(MK_RTC_ALARM_OFF, NULL).ok && reg(INT_MASK) == 3, "an alarm is taken back");
	qt_run(7000000);
	qt_check(events() == n, "it does not come");
	t.sec += 10;
	arm(&t, now + 15);
	irqs = qt_interrupts(NULL);
	qt_unbind("udi_zynqmp_rtc");
	qt_run(10000000);
	qt_check(reg(INT_MASK) == 3 && qt_interrupts(NULL) == irqs, "unbinding disarms one");
}

/* Another device interrupts. */
static void shared(void)
{
	struct mk_rtc_time t = BASE_TIME;
	unsigned n;

	if (!ready())
		return;
	qt_unclaimed();
	n = events();
	inject(INT_STATUS, 3, 1);
	others = 1;
	qt_run(20);
	qt_check(!others && !qt_injections_left() && qt_unclaimed() == 1, "a status whose interrupt is off is not claimed");
	t.sec += 30;
	arm(&t, BASE_SECS + 30);
	inject(INT_STATUS, 1, 1);
	others = 1;
	qt_run(20);
	qt_check(!others && !qt_injections_left() && qt_unclaimed() == 1 && reg(INT_MASK) == 1,
		 "nor is the end of a second, and the alarm stays armed");
	qt_check(events() == n, "there is no event");
}

/* ---- writes, as QEMU traces them ------------------------------------------------ */

struct write { unsigned offset; uint32_t value; };

/* The register writes since the last call are these. */
static bool wrote(const struct write *want, unsigned n)
{
	static unsigned before;
	uint64_t base = qt_case->devices[0]->regs[0].base;
	unsigned long long address, value;
	unsigned seen = 0, right = 0;
	char text[300], *at;
	FILE *log;

	qt_qemu_finish();
	log = fopen(qt_path("guest-errors.log"), "r");
	while (log && fgets(text, sizeof text, log)) {
		if (!strstr(text, "memory_region_ops_write") || !(at = strstr(text, " addr 0x")) ||
		    sscanf(at, " addr 0x%llx value 0x%llx", &address, &value) != 2 ||
		    address < base || address >= base + 0x44 || seen++ < before)
			continue;
		right += seen - before <= n && want[seen - before - 1].offset == address - base &&
			want[seen - before - 1].value == value;
		qt_log("write %02llx = %08llx", address - base, value);
	}
	if (log)
		fclose(log);
	seen -= before;
	before += seen;
	return seen == n && right == n;
}
#define WRITES(...) wrote((const struct write[]){ __VA_ARGS__ }, \
			  sizeof((const struct write[]){ __VA_ARGS__ }) / sizeof(struct write))

/* The model does not care for the order, but the clock does: a status that is
 * cleared too early or not at all is that of an old second or alarm. */
static void registers(void)
{
	struct mk_rtc_time t = BASE_TIME;
	unsigned n = events();

	if (!ready())
		return;
	qt_check(WRITES({ CONTROL, 0x81000000 }, { CALIB_WRITE, 0x7fff }, { INT_DIS, 3 }, { INT_STATUS, ALARMED }),
		 "binding prepares the clock and turns the interrupts off");
	inject(SET_TIME_READ, BASE_SECS + 1, 1);
	qt_check(ask(MK_RTC_SET, &t).ok && (qt_fault("other-order") ?
		 WRITES({ INT_STATUS, 1 }, { SET_TIME_WRITE, BASE_SECS + 1 }) :
		 WRITES({ SET_TIME_WRITE, BASE_SECS + 1 }, { INT_STATUS, 1 })),
		 "the status of the seconds is cleared after a new time is written");
	inject(INT_STATUS, 1, 1);
	ask(MK_RTC_GET, NULL);
	qt_check(wrote(NULL, 0) && !qt_injections_left(), "reading the time writes nothing");
	t.sec += 2;
	qt_check(ask(MK_RTC_SET_ALARM, &t).ok &&
		 WRITES({ INT_DIS, ALARMED }, { ALARM, BASE_SECS + 2 }, { INT_STATUS, ALARMED }, { INT_EN, ALARMED }),
		 "the status of an earlier alarm is cleared before the interrupt is on");
	qt_check(QT_WAIT(events() != n, 3000) &&
		 WRITES({ INT_DIS, ALARMED }, { INT_STATUS, ALARMED }, { INT_DIS, 3 }, { INT_STATUS, ALARMED }),
		 "the interrupt handler turns the interrupt off and clears it, and then the alarm is over");
	qt_unbind("udi_zynqmp_rtc");
	qt_check(WRITES({ INT_DIS, 3 }, { INT_STATUS, ALARMED }), "unbinding only turns the interrupts off");
}

/* ---- odd devices ----------------------------------------------------------------------- */

static void odd(void)
{
	struct mk_rtc_time t = BASE_TIME;
	struct mk_rtc_result r;

	qt_unbind("udi_zynqmp_rtc");
	set_reg(CONTROL, 0x01000000);
	set_reg(CALIB_WRITE, 0);
	inject(CONTROL, ~0u, 1);
	qt_rescan();
	qt_check(!qt_injections_left() && qt_bound("udi_zynqmp_rtc") == 0 && reg(CONTROL) == 0x01000000 &&
		 reg(CALIB_WRITE) == 0,
		 "a device that reads as all ones is refused and not written to");

	/* The oscillator was off. The second read is that of the battery's bit. */
	inject(CONTROL, 0, 2);
	qt_inject_also("rtc", 0, CALIB_READ, 0x8001, 1);
	qt_rescan();
	r = ask(MK_RTC_GET, NULL);
	qt_check(!qt_injections_left() && r.ok && r.invalid, "the time of a clock that stood still is not valid");
	qt_check(reg(CONTROL) == 0x81000000 && reg(CALIB_WRITE) == 0, "it runs now, and its calibration stays");
	qt_check(!ask(MK_RTC_SET, &t).ok && ask(MK_RTC_GET, NULL).invalid, "a time that it does not take changes nothing");
	inject(SET_TIME_READ, BASE_SECS + 1, 2);
	qt_check(ask(MK_RTC_SET, &t).ok && reads(&t), "once it is set the time is valid");
}

static void no_alarm(void)
{
	struct mk_rtc_time t = BASE_TIME, later = BASE_TIME;

	later.min++;
	if (!ready())
		return;
	qt_check(reads(&t), "the clock works");
	qt_check(ask(MK_RTC_SET_ALARM, &later).status == UDI_STAT_NOT_SUPPORTED &&
		 ask(MK_RTC_GET_ALARM, NULL).status == UDI_STAT_NOT_SUPPORTED &&
		 ask(MK_RTC_ALARM_OFF, NULL).status == UDI_STAT_NOT_SUPPORTED && reg(INT_MASK) == 3, "alarms are refused");
}

static void small(void) { qt_check(qt_bound("udi_zynqmp_rtc") == 0, "a device with too few registers is refused"); }

/* ---- boards ------------------------------------------------------------------------------ */

static const struct qt_board zcu102 = {
	.name = "xlnx-zcu102", .qemu = "aarch64", .machine = "xlnx-zcu102", .args = QT_LIST("-audio", "none"),
};
static const struct qt_board versal = {
	.name = "xlnx-versal-virt", .qemu = "aarch64", .machine = "xlnx-versal-virt",
};
/* The seconds' interrupt, which the driver leaves alone, is not described. */
static const struct qt_device zcu102_rtc = {
	.name = "rtc", .compatible = { "xlnx,zynqmp-rtc" },
	.regs = { { .base = 0xffa60000, .size = 0x100, .widths = 4 } }, .irqs = { QT_ASSERTED(comparator) },
};
static const struct qt_device versal_rtc = {
	.name = "rtc", .compatible = { "xlnx,zynqmp-rtc" },
	.regs = { { .base = 0xf12a0000, .size = 0x10000, .widths = 4 } }, .irqs = { QT_ASSERTED(comparator) },
};
static const struct qt_device no_irq_rtc = {
	.name = "rtc", .compatible = { "xlnx,zynqmp-rtc" }, .regs = { { .base = 0xffa60000, .size = 0x100, .widths = 4 } },
};
static const struct qt_device small_rtc = {
	.name = "rtc", .compatible = { "xlnx,zynqmp-rtc" }, .regs = { { .base = 0xffa60000, .size = 0x40, .widths = 4 } },
	.irqs = { QT_ASSERTED(comparator) },
};

#define CASE(name_, board_, device_, run_, from) \
	{ .name = name_, .board = &board_, .devices = QT_DEVICES(&device_), .run = run_, \
	  .args = QT_LIST("-rtc", "base=" from ",clock=vm") }
const struct qt_case qt_cases[] = {
	CASE("clock", zcu102, zcu102_rtc, clock, BASE),
	CASE("versal-clock", versal, versal_rtc, clock, BASE),
	CASE("leap-day", zcu102, zcu102_rtc, leap, "2028-02-29T23:59:59"),
	CASE("last-second", versal, versal_rtc, last, "2106-02-07T06:28:14"),
	CASE("set", zcu102, zcu102_rtc, set, BASE),
	CASE("versal-set", versal, versal_rtc, set, BASE),
	CASE("alarms", zcu102, zcu102_rtc, alarms, BASE),
	CASE("versal-alarms", versal, versal_rtc, alarms, BASE),
	CASE("shared", zcu102, zcu102_rtc, shared, BASE),
	CASE("odd", zcu102, zcu102_rtc, odd, BASE),
	{ .name = "registers", .board = &zcu102, .devices = QT_DEVICES(&zcu102_rtc), .run = registers,
	  .args = QT_LIST("-rtc", "base=" BASE ",clock=vm", "-trace", "memory_region_ops_write"),
	  .guest_errors = "the log holds the trace of register writes" },
	CASE("no-alarm", zcu102, no_irq_rtc, no_alarm, BASE),
	CASE("small", zcu102, small_rtc, small, BASE),
	{0}
};
