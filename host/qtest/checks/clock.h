/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Checks for a clock that counts from 1970 and has an alarm. The test defines
 * how to reach its registers in clock_regs before it includes the calls. */
#ifndef QT_CLOCK_H
#define QT_CLOCK_H
#include <string.h>
#include <udi.h>
#include "qtest.h"
#include "mk_rtc.h"

#define SECOND	1000000000ULL

struct clock_regs {
	const char *driver;
	uint64_t step;				/* of the clock, in ns */
	uint64_t (*now)(void);			/* the time in ns */
	uint64_t (*alarm)(void);		/* the alarm in ns */
	bool (*enabled)(void);			/* its interrupt */
	void (*disturb)(void);			/* make the device interrupt now */
};
static const struct clock_regs clock_regs;

/* -rtc base= of each case, and its count */
#define CLOCK_BASE	"base=2026-07-04T17:06:05,clock=vm"
#define CLOCK_BASE_TIME	{ 2026, 7, 4, 17, 6, 5, 6 }
#define CLOCK_BASE_SECS	1783184765ULL

static struct mk_rtc_result clock_ask(enum mk_rtc_op op, const struct mk_rtc_time *t)
{
	struct mk_rtc_result r = { 0 };

	if (mk_rtc_start(op, t) || !QT_WAIT(mk_rtc_done(&r), 1000))
		qt_fatal("request %d is not completed", op);
	return r;
}

static bool clock_same(const struct mk_rtc_time *a, const struct mk_rtc_time *b)
{
	return a->year == b->year && a->month == b->month && a->day == b->day && a->hour == b->hour &&
	       a->min == b->min && a->sec == b->sec;
}

static bool clock_reads(const struct mk_rtc_time *t)
{
	struct mk_rtc_result r = clock_ask(MK_RTC_GET, NULL);

	qt_log("%u-%02u-%02u %02u:%02u:%02u.%03u, day %u of the week", r.time.year, r.time.month,
	       r.time.day, r.time.hour, r.time.min, r.time.sec, r.msec, r.time.wday);
	return r.ok && !r.invalid && clock_same(&r.time, t) && r.time.wday == t->wday;
}

static unsigned clock_events(void)
{
	struct mk_rtc_result last;

	return mk_rtc_events(&last);
}

/* Times and their counts of seconds, computed with Python's calendar module. */
static void clock_times(const struct mk_rtc_time *last, uint64_t last_secs)
{
	const struct { struct mk_rtc_time t; uint64_t secs; } set[] = {
		{ { 1970, 1, 1, 0, 0, 0, 4 }, 0 }, { { 1999, 12, 31, 23, 59, 59, 5 }, 946684799 },
		{ { 2000, 2, 29, 12, 34, 56, 2 }, 951827696 }, { { 2028, 2, 29, 0, 0, 0, 2 }, 1835395200 },
		{ { 2100, 3, 1, 0, 0, 0, 1 }, 4107542400 }, { *last, last_secs },
	};
	struct mk_rtc_time beyond = *last, start = CLOCK_BASE_TIME;
	unsigned i;

	if (qt_fault("other-day"))
		start.day++;
	qt_check(qt_bound(clock_regs.driver) == 1 && mk_rtc_ready(), "the driver and its client are bound");
	qt_check(clock_reads(&start), "the time is the one QEMU started with");
	for (i = 0; i < sizeof set / sizeof *set; i++) {
		struct mk_rtc_result r = clock_ask(MK_RTC_SET, &set[i].t);

		qt_check(r.ok && clock_regs.now() / SECOND == set[i].secs, "the year %u is written as %llu s",
			 set[i].t.year, (unsigned long long)set[i].secs);
		qt_check(clock_reads(&set[i].t), "and read back");
	}
	beyond.sec++;
	qt_check(clock_ask(MK_RTC_SET, &beyond).status == UDI_STAT_INVALID_STATE &&
		 clock_ask(MK_RTC_SET_ALARM, &beyond).status == UDI_STAT_INVALID_STATE,
		 "a second more is refused");
}

/* Arm for so many seconds after the full second of the base time. */
static void clock_arm(unsigned secs, struct mk_rtc_time *target)
{
	struct mk_rtc_time t = CLOCK_BASE_TIME;
	struct mk_rtc_result r;

	clock_ask(MK_RTC_SET, &t);
	t.sec += secs;
	*target = t;
	r = clock_ask(MK_RTC_SET_ALARM, &t);
	qt_check(r.ok && clock_regs.enabled() && clock_regs.alarm() == (CLOCK_BASE_SECS + secs) * SECOND,
		 "an alarm %u s ahead is in the registers", secs);
	r = clock_ask(MK_RTC_GET_ALARM, NULL);
	qt_check(r.ok && r.armed && clock_same(&r.time, &t), "and reported as armed");
}

/* The alarm after so many events comes in secs seconds. With 0 it may have come. */
static void clock_ring(const struct mk_rtc_time *target, unsigned secs, unsigned before)
{
	struct mk_rtc_result last, r;
	uint64_t start = qt_now(), took;

	QT_WAIT(clock_events() != before, secs * 1000 + 2000);
	took = qt_now() - start;
	qt_check(mk_rtc_events(&last) == before + 1 && last.ok && !last.invalid && clock_same(&last.time, target),
		 "the alarm comes with the time that was asked for");
	/* A clock of seconds can be anywhere in its second when it is set. */
	qt_check(took <= secs * SECOND + 2000000 && took + clock_regs.step + 2000000 >= secs * SECOND,
		 "after %llu us", (unsigned long long)took / 1000);
	r = clock_ask(MK_RTC_GET_ALARM, NULL);
	qt_check(r.ok && !r.armed && !clock_regs.enabled(), "it is over");
}

static void clock_alarms(void)
{
	struct mk_rtc_time target, later;
	unsigned long irqs = qt_interrupts(NULL);
	unsigned events = clock_events();

	clock_arm(5, &target);
	clock_ring(&target, 5, events);
	qt_check(qt_interrupts(NULL) == irqs + 1, "one interrupt");

	clock_arm(40, &target);
	events = clock_events();
	irqs = qt_interrupts(NULL);
	clock_regs.disturb();
	qt_run(10000);
	qt_check(qt_interrupts(NULL) == irqs + 1 && clock_events() == events && clock_regs.enabled() &&
		 clock_regs.alarm() == (CLOCK_BASE_SECS + 40) * SECOND,
		 "an early interrupt is no alarm, and it is armed again");
	later = target;
	later.sec -= 3;
	clock_ask(MK_RTC_SET, &later);
	clock_ring(&target, 3, events);

	clock_arm(40, &target);
	later.sec = target.sec + 7;
	events = clock_events();
	clock_ask(MK_RTC_SET, &later);
	clock_ring(&later, 0, events);

	clock_arm(5, &target);
	qt_check(clock_ask(MK_RTC_ALARM_OFF, NULL).ok && !clock_regs.enabled(), "an alarm is taken back");
	events = clock_events();
	qt_run(7000000);
	qt_check(clock_events() == events, "it does not come");

	clock_arm(5, &target);
	irqs = qt_interrupts(NULL);
	qt_unbind(clock_regs.driver);
	qt_check(!clock_regs.enabled(), "unbinding disarms the alarm");
	qt_run(7000000);
	qt_check(qt_interrupts(NULL) == irqs, "it does not interrupt");
}

/* The time passes the alarm's while it is being armed: old_time makes the next
 * read 8 to 10 seconds late. */
static void clock_race(void (*old_time)(void))
{
	struct mk_rtc_time t = CLOCK_BASE_TIME;
	struct mk_rtc_result last, r;
	unsigned events = clock_events();

	clock_ask(MK_RTC_SET, &t);
	old_time();
	t.sec -= 5;
	r = clock_ask(MK_RTC_SET_ALARM, &t);
	qt_check(r.ok && r.events == events && !qt_injections_left(),
		 "an alarm is accepted just before its time, and before it is reported");
	qt_run(10000);
	qt_check(mk_rtc_events(&last) == events + 1 && !clock_regs.enabled(),
		 "it has passed when the device is armed, and comes at once");
}

/* A device whose description or model lacks the alarm. */
static void clock_without_alarm(void)
{
	struct mk_rtc_time t = CLOCK_BASE_TIME, later = CLOCK_BASE_TIME;

	later.min++;
	qt_check(qt_bound(clock_regs.driver) == 1 && mk_rtc_ready(), "the driver binds");
	qt_check(clock_ask(MK_RTC_SET, &t).ok && clock_reads(&t), "the clock works");
	qt_check(clock_ask(MK_RTC_SET_ALARM, &later).status == UDI_STAT_NOT_SUPPORTED &&
		 clock_ask(MK_RTC_GET_ALARM, NULL).status == UDI_STAT_NOT_SUPPORTED &&
		 clock_ask(MK_RTC_ALARM_OFF, NULL).status == UDI_STAT_NOT_SUPPORTED && !clock_regs.enabled(),
		 "alarms are refused");
}
#endif
