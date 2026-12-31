/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

#define UDI_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "clock_test.h"

#define TIMEOUT	10000UL
#define LATE	60	/* seconds that a busy host may cost */

/* run.sh starts the clock with this. */
static const struct mk_rtc_time base = { 2026, 7, 4, 17, 6, 5, 6 };

static const struct clock_test *clk;
static struct mk_rtc_result reply;
static unsigned events;			/* seen and expected so far */

static int answered(void) { return mk_rtc_done(&reply); }

/* The status of one request. The result is in reply. */
static unsigned
request(enum mk_rtc_op op, const struct mk_rtc_time *t)
{
	if (mk_rtc_start(op, t) != 0 || !mk_wait(answered, TIMEOUT))
		return ~0U;
	return reply.status;
}

static int
same(const struct mk_rtc_time *a, const struct mk_rtc_time *b)
{
	return a->year == b->year && a->month == b->month && a->day == b->day &&
	       a->hour == b->hour && a->min == b->min && a->sec == b->sec;
}

/* The machine's own counter, in ms. It is what -rtc clock=vm follows, and
 * unlike mk_ticks it loses nothing when the host stalls the guest. */
static mk_u64
counter(void)
{
	mk_u64 v;
#ifdef __aarch64__
	mk_u64 hz;

	__asm__ volatile("isb; mrs %0, cntvct_el0" : "=r" (v));
	__asm__ volatile("mrs %0, cntfrq_el0" : "=r" (hz));
	return v / (hz / 1000);
#else
	__asm__ volatile("rdtime %0" : "=r" (v));
	return v / 10000;		/* timebase-frequency 10 MHz */
#endif
}

static int
tell(const char *fmt, ...)
{
	char line[160];
	va_list ap;

	va_start(ap, fmt);
	mk_vsnprintf(line, sizeof line, fmt, ap);
	va_end(ap);
	return mk_host(line, 0, 0);
}

/* Read the clock between two looks at the registers. The host converts these to a
 * date, reads the registers itself and compares both with the driver's. */
static int
compare(const char *what, const struct mk_rtc_time *near)
{
	mk_u64 lo, hi;
	const struct mk_rtc_time *t = &reply.time;

	lo = clk->now();
	if (request(MK_RTC_GET, 0) != UDI_OK || reply.invalid)
		return mk_fail("%s: read status %x%s", what, reply.status,
			       reply.invalid ? ", not valid" : "");
	hi = clk->now();
	mk_printf("%s: the clock reads %u-%u-%u %u:%u:%u.%u\n", what, t->year, t->month, t->day,
		  t->hour, t->min, t->sec, reply.msec);
	return tell("time %u %u %u %u %u %u %u from %lu to %lu near %u %u %u %u %u %u",
		    t->year, t->month, t->day, t->hour, t->min, t->sec, t->wday, lo, hi,
		    near->year, near->month, near->day, near->hour, near->min, near->sec);
}

/* ---- the checks, in order -------------------------------------------------- */

static int
start(void)
{
	return compare("start", &base) &&
	       mk_pass("the clock has the time that QEMU was started with");
}

static int
rate(void)
{
	mk_u64 before[2], after[2];
	unsigned long ms[2], passed;
	int i;

	for (i = 0; i < 2; i++) {
		before[i] = counter();
		if (request(MK_RTC_GET, 0) != UDI_OK)
			return mk_fail("rate: status %x", reply.status);
		after[i] = counter();
		ms[i] = (reply.time.hour * 60UL + reply.time.min) * 60000 +
			reply.time.sec * 1000UL + reply.msec;
		if (i == 0)
			mk_udi_run(3000);
	}
	passed = ms[1] - ms[0];
	if (passed + clk->step_ms < before[1] - after[0] ||
	    passed > after[1] - before[0] + clk->step_ms)
		return mk_fail("rate: %lu ms by the clock, %lu to %lu by the counter", passed,
			       before[1] - after[0], after[1] - before[0]);
	return mk_pass("%lu ms by the clock are %lu to %lu by the counter", passed,
		       before[1] - after[0], after[1] - before[0]);
}

static int
set(void)
{
	static const struct mk_rtc_time t[] = {
		{ 1970, 1, 1, 0, 0, 0, 4 }, { 2000, 2, 29, 12, 34, 56, 2 },
		{ 2038, 1, 19, 3, 14, 7, 2 }, { 2100, 2, 28, 1, 2, 3, 0 },
		{ 2106, 2, 6, 23, 0, 0, 6 }
	};
	unsigned i;

	for (i = 0; i < sizeof t / sizeof t[0]; i++) {
		if (request(MK_RTC_SET, &t[i]) != UDI_OK)
			return mk_fail("set %u: status %x", t[i].year, reply.status);
		if (!compare("set", &t[i]))
			return 0;
	}
	return mk_pass("%u times from 1970 to 2106 set", i);
}

/* Set the clock two seconds before midnight and watch it pass. */
static int
midnight(void)
{
	static const struct { struct mk_rtc_time from, to; } night[] = {
		{ { 2028, 2, 28, 23, 59, 58, 1 }, { 2028, 2, 29, 0, 0, 0, 2 } },
		{ { 2027, 2, 28, 23, 59, 58, 0 }, { 2027, 3, 1, 0, 0, 0, 1 } },
		{ { 2099, 12, 31, 23, 59, 58, 4 }, { 2100, 1, 1, 0, 0, 0, 5 } }
	};
	unsigned i;
	mk_u64 end;

	for (i = 0; i < 3; i++) {
		if (request(MK_RTC_SET, &night[i].from) != UDI_OK)
			return mk_fail("midnight: status %x", reply.status);
		end = mk_ticks + TIMEOUT;
		do {
			mk_udi_run(20);
			if (request(MK_RTC_GET, 0) != UDI_OK || mk_ticks > end)
				return mk_fail("midnight: status %x", reply.status);
		} while (reply.time.day == night[i].from.day);
		if (reply.time.year != night[i].to.year || reply.time.month != night[i].to.month ||
		    reply.time.day != night[i].to.day || reply.time.hour != 0 ||
		    reply.time.min != 0 || reply.time.wday != night[i].to.wday)
			return mk_fail("midnight: %u-%u-%u %u:%u after %u-%u-%u", reply.time.year,
				       reply.time.month, reply.time.day, reply.time.hour,
				       reply.time.min, night[i].from.year, night[i].from.month,
				       night[i].from.day);
	}
	return mk_pass("the date changes at midnight, also around 29 February");
}

static int
refusals(void)
{
	const struct mk_rtc_time good = { 2030, 6, 15, 12, 0, 0, 6 };
	const struct mk_rtc_time bad[] = {
		{ 2027, 2, 29, 0, 0, 0, 0 }, { 2100, 2, 29, 0, 0, 0, 0 },
		{ 2027, 4, 31, 0, 0, 0, 0 }, { 2027, 13, 1, 0, 0, 0, 0 },
		{ 2027, 0, 1, 0, 0, 0, 0 }, { 2027, 1, 0, 0, 0, 0, 0 },
		{ 2027, 1, 1, 24, 0, 0, 0 }, { 2027, 1, 1, 0, 60, 0, 0 },
		{ 2027, 1, 1, 0, 0, 60, 0 }, { 1969, 12, 31, 23, 59, 59, 0 },
		*clk->last
	};
	unsigned i, st;

	if (request(MK_RTC_SET, &good) != UDI_OK)
		return mk_fail("refusals: status %x", reply.status);
	for (i = 0; i < 2 * sizeof bad / sizeof bad[0]; i++) {
		st = request(i & 1 ? MK_RTC_SET_ALARM : MK_RTC_SET, &bad[i / 2]);
		if (st != UDI_STAT_INVALID_STATE)
			return mk_fail("refusal %u: status %x", i, st);
	}
	/* An alarm must be ahead. */
	st = request(MK_RTC_SET_ALARM, &good);
	if (st != UDI_STAT_INVALID_STATE)
		return mk_fail("alarm in the past: status %x", st);
	if (request(MK_RTC_GET_ALARM, 0) != UDI_OK || reply.armed || clk->enabled())
		return mk_fail("refusals: an alarm is armed");
	return compare("refusals", &good) &&
	       mk_pass("%u impossible times and an alarm in the past refused", i / 2);
}

static int
rang(void)
{
	struct mk_rtc_result last;

	return mk_rtc_events(&last) != events;
}

/* The driver takes 8 requests. While it is suspended with one waiting, send 9
 * more. Two must come back as too many. */
static int
crowd(void)
{
	struct mk_rtc_burst b;

	if (mk_rtc_burst_start(9) != 0)
		return mk_fail("burst: not sent");
	mk_udi_run(100);
	mk_rtc_burst_result(&b);
	if (b.sent != 9 || b.busy != 2 || b.ok || b.terminated || b.other)
		return mk_fail("burst: %u sent, %u ok, %u busy, %u terminated, %u other", b.sent,
			       b.ok, b.busy, b.terminated, b.other);
	return 1;
}

/* Set the clock to from, and the alarm to some seconds later. */
static int
arm(const struct mk_rtc_time *from, const struct mk_rtc_time *target, unsigned secs)
{
	mk_u64 at;

	if (request(MK_RTC_SET, from) != UDI_OK)
		return mk_fail("alarm: set status %x", reply.status);
	at = clk->now() + secs;
	if (request(MK_RTC_SET_ALARM, target) != UDI_OK)
		return mk_fail("alarm: status %x", reply.status);
	if (request(MK_RTC_GET_ALARM, 0) != UDI_OK || !reply.armed || !same(&reply.time, target))
		return mk_fail("alarm: not armed");
	if (!clk->enabled() || clk->alarm() + 1 < at || clk->alarm() > at)
		return mk_fail("alarm: %lu in the registers, not %lu", clk->alarm(), at);
	return 1;
}

/* One event, at or shortly after the target, with so many interrupts. */
static int
ring(const struct mk_rtc_time *target, mk_u64 irqs)
{
	struct mk_rtc_result last;
	mk_u64 at = clk->alarm();

	if (!mk_wait(rang, TIMEOUT))
		return mk_fail("alarm: it does not come");
	if (mk_rtc_events(&last) != ++events || !last.ok || last.invalid)
		return mk_fail("alarm: event %u, ok %d", mk_rtc_events(&last), last.ok);
	if (clk->now() < at || last.time.year != target->year || last.time.month != target->month ||
	    last.time.day != target->day || last.time.hour != target->hour ||
	    last.time.min * 60 + last.time.sec < target->min * 60 + target->sec ||
	    last.time.min * 60 + last.time.sec > target->min * 60 + target->sec + LATE)
		return mk_fail("alarm: at %u-%u-%u %u:%u:%u", last.time.year, last.time.month,
			       last.time.day, last.time.hour, last.time.min, last.time.sec);
	mk_udi_run(1200);
	if (rang() || mk_irq_count(clk->line) != irqs)
		return mk_fail("alarm: %u events, %lu interrupts, not %lu", mk_rtc_events(&last),
			       mk_irq_count(clk->line), irqs);
	if (request(MK_RTC_GET_ALARM, 0) != UDI_OK || reply.armed || clk->enabled())
		return mk_fail("alarm: still armed");
	return 1;
}

static const struct mk_rtc_time eve = { 2027, 12, 31, 23, 59, 58, 5 };
static const struct mk_rtc_time new_year = { 2028, 1, 1, 0, 0, 1, 6 };

static int
alarm(void)
{
	mk_u64 irqs = mk_irq_count(clk->line);

	if (irqs != 0)
		return mk_fail("alarm: %lu interrupts before the first", irqs);
	if (!arm(&eve, &new_year, 3))
		return 0;
	if (mk_variant()[0])
		clk->mask();
	return ring(&new_year, irqs + 1) && arm(&eve, &new_year, 3) &&
	       ring(&new_year, irqs + 2) &&
	       mk_pass("an alarm comes once, on time and with one interrupt. So does the next");
}

static int
alarm_off(void)
{
	mk_u64 irqs = mk_irq_count(clk->line);

	if (!arm(&eve, &new_year, 3))
		return 0;
	if (request(MK_RTC_ALARM_OFF, 0) != UDI_OK || clk->enabled())
		return mk_fail("alarm off: status %x", reply.status);
	mk_udi_run(4000);
	if (rang() || mk_irq_count(clk->line) != irqs || clk->now() < clk->alarm())
		return mk_fail("alarm off: it came");
	return mk_pass("an alarm that is taken back does not come");
}

/* The clock is set while an alarm is armed. */
static int
alarm_moves(void)
{
	static const struct mk_rtc_time early = { 2027, 12, 31, 20, 0, 0, 5 };
	static const struct mk_rtc_time later = { 2028, 1, 1, 0, 0, 30, 6 };
	mk_u64 irqs = mk_irq_count(clk->line);

	if (!arm(&early, &new_year, 4 * 3600 + 1))
		return 0;
	if (request(MK_RTC_SET, &eve) != UDI_OK || !clk->enabled())
		return mk_fail("alarm ahead: status %x", reply.status);
	if (!ring(&new_year, irqs + 1) ||
	    !mk_pass("setting the clock brings the alarm nearer"))
		return 0;
	if (!arm(&early, &new_year, 4 * 3600 + 1))
		return 0;
	if (request(MK_RTC_SET, &later) != UDI_OK)
		return mk_fail("alarm behind: status %x", reply.status);
	/* The model of the PL031 does not interrupt for it, the Goldfish's does. The
	 * driver has already turned the interrupt off. */
	return ring(&new_year, irqs + 1) &&
	       mk_pass("an alarm that the clock is set past comes at once");
}

static int
suspend(void)
{
	mk_u64 irqs = mk_irq_count(clk->line);
	struct mk_rtc_burst b;
	unsigned st;

	if (!arm(&eve, &new_year, 3))
		return 0;
	if ((st = clock_power(clk->driver, 0)) != UDI_OK)
		return mk_fail("suspend: status %x", st);
	if (mk_rtc_start(MK_RTC_GET, 0) != 0)
		return mk_fail("suspend: no request");
	if (!crowd())
		return 0;
	mk_udi_run(4000);
	if (answered() || rang())
		return mk_fail("suspend: the driver works on");
	if (mk_irq_count(clk->line) != irqs + 1)
		return mk_fail("suspend: %lu interrupts, not %lu", mk_irq_count(clk->line), irqs + 1);
	if ((st = clock_power(clk->driver, 1)) != UDI_OK)
		return mk_fail("resume: status %x", st);
	if (!mk_wait(answered, TIMEOUT) || reply.status != UDI_OK)
		return mk_fail("resume: the request is not answered");
	mk_udi_run(100);
	mk_rtc_burst_result(&b);
	if (b.ok != 7 || b.busy != 2)
		return mk_fail("resume: %u of 7 more requests are answered", b.ok);
	return ring(&new_year, irqs + 1) &&
	       mk_pass("eight requests and the alarm wait for the end of a suspend");
}

/* The alarm is armed, and a request waits because the driver is suspended. */
static int
unbind(void)
{
	mk_u64 irqs = mk_irq_count(clk->line);
	struct mk_rtc_burst b;

	if (!arm(&eve, &new_year, 3))
		return 0;
	if (clock_power(clk->driver, 0) != UDI_OK || mk_rtc_start(MK_RTC_GET, 0) != 0)
		return mk_fail("unbind: no request");
	if (!crowd())
		return 0;
	if (answered())
		return mk_fail("unbind: the request does not wait");
	if (!mk_unbind(clk->driver, TIMEOUT) || mk_bound(clk->driver) || mk_bound("rtcmap"))
		return mk_fail("unbind: not finished");
	if (!answered() || reply.status != UDI_STAT_TERMINATED)
		return mk_fail("unbind: request status %x", reply.status);
	mk_rtc_burst_result(&b);
	if (b.terminated != 7 || b.busy != 2)
		return mk_fail("unbind: %u of 7 more requests are terminated", b.terminated);
	if (clk->enabled())
		return mk_fail("unbind: the interrupt is on");
	mk_udi_run(4000);
	if (rang() || mk_irq_count(clk->line) != irqs || clk->now() < clk->alarm())
		return mk_fail("unbind: the alarm came");
	return mk_pass("unbind ends eight requests that wait and the armed alarm");
}

void
clock_test(const struct clock_test *test)
{
	int ok;

	clk = test;
	mk_udi_report();
	if (mk_bound(clk->driver) != 1 || !mk_rtc_ready()) {
		mk_fail("%s or its client is not bound", clk->driver);
		return;
	}
	if (mk_variant()[0])
		ok = alarm();
	else
		ok = start() && rate() && set() && midnight() && refusals() && alarm() &&
		     alarm_off() && alarm_moves() && suspend() && unbind();
	(void)ok;
	mk_host("end", 0, 0);
}
