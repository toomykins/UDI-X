/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_ls7a_rtc on QEMU's loongarch64 virt board. The model's interrupt line is
 * unusable (see model_line), so the test asserts it from the registers. */
#include <time.h>
#include <udi.h>
#include "qtest.h"
#include "mk_rtc.h"

/* Registers, from the LS7A1000 manual, chapter 13. */
#define TOYWRITE0	0x24
#define TOYWRITE1	0x28
#define TOYREAD0	0x2c
#define TOYREAD1	0x30
#define TOYMATCH0	0x34
#define RTCCTRL		0x40
#define RUNS		0x0900

#define BASE		0x100d0100
#define DRIVER		"udi_ls7a_rtc"
#define SECOND		1000000000ull

/* -rtc base= of each case */
#define CLOCK_BASE	"base=2026-07-04T17:06:05,clock=vm"
#define CLOCK_BASE_TIME	{ 2026, 7, 4, 17, 6, 5, 6 }

static uint32_t reg(unsigned offset) { return (uint32_t)qt_read(BASE + offset, 4, QT_LITTLE); }
static void set_reg(unsigned offset, uint32_t v) { qt_write(BASE + offset, 4, QT_LITTLE, v); }

static uint64_t count(const struct mk_rtc_time *t)
{
	struct tm tm = {
		.tm_year = (int)t->year - 1900, .tm_mon = (int)t->month - 1, .tm_mday = (int)t->day,
		.tm_hour = (int)t->hour, .tm_min = (int)t->min, .tm_sec = (int)t->sec
	};

	return (uint64_t)timegm(&tm);
}

static struct mk_rtc_time date(uint64_t secs)
{
	time_t t = (time_t)secs;
	struct tm tm;

	gmtime_r(&t, &tm);
	return (struct mk_rtc_time){ (unsigned)tm.tm_year + 1900, (unsigned)tm.tm_mon + 1, (unsigned)tm.tm_mday,
				     (unsigned)tm.tm_hour, (unsigned)tm.tm_min, (unsigned)tm.tm_sec,
				     (unsigned)tm.tm_wday };
}

/* What TOYREAD0 and TOYWRITE0 hold for a time. */
static uint32_t packed(uint64_t secs)
{
	struct mk_rtc_time t = date(secs);

	return t.month << 26 | t.day << 21 | t.hour << 16 | t.min << 10 | t.sec << 4;
}

static uint64_t now(void)
{
	uint32_t v = reg(TOYREAD0);

	return count(&(struct mk_rtc_time){ 1900 + reg(TOYREAD1), v >> 26, v >> 21 & 31, v >> 16 & 31, v >> 10 & 63,
					    v >> 4 & 63, 0 });
}

/* The match has six bits of the year. It is this year or the next such one. */
static uint64_t alarm_at(void)
{
	uint32_t v = reg(TOYMATCH0);
	unsigned this = reg(TOYREAD1), year = this + (((v >> 26) - this) & 63);

	return count(&(struct mk_rtc_time){ 1900 + year, v >> 22 & 15, v >> 17 & 31, v >> 12 & 31, v >> 6 & 63,
					    v & 63, 0 });
}

static bool enabled(void) { return reg(TOYMATCH0) != 0; }
static bool others;				/* another device on the line, once */
static bool asserted(void)
{
	if (others) {
		others = false;
		return true;
	}
	return enabled() && now() >= alarm_at();
}

/*
 * When a time is set, the model takes the difference to the host's clock, even
 * with -rtc clock=vm. So its clock is then wrong by the virtual time that has
 * passed, less the real time. The test records what the driver writes, which has
 * to be exact, and allows for this much real time in what it reads.
 */
#define REAL_TIME	120

static uint32_t wrote[2];			/* TOYWRITE0 and 1 */
static void record(uint32_t offset, uint8_t *b, unsigned width, bool write)
{
	if (write && width == 4 && (offset == TOYWRITE0 || offset == TOYWRITE1))
		wrote[offset == TOYWRITE1] = (uint32_t)b[3] << 24 | (uint32_t)b[2] << 16 | (uint32_t)b[1] << 8 | b[0];
}

static bool near(uint64_t secs, uint64_t want)
{
	int64_t off = (int64_t)(secs - want), passed = (int64_t)(qt_now() / SECOND);

	return off >= passed - REAL_TIME && off <= passed + 1;
}

/* Put the clock exactly there, behind the driver. */
static void put(uint64_t secs)
{
	uint64_t to = secs;
	unsigned i;

	for (i = 0; now() != secs; i++) {
		if (i == 20)
			qt_fatal("the clock cannot be set");
		set_reg(TOYWRITE0, 0x19e00000);		/* 15 June */
		set_reg(TOYWRITE1, date(to).year - 1900);
		set_reg(TOYWRITE0, packed(to));
		to += secs - now();
	}
}

static bool same(const struct mk_rtc_time *a, const struct mk_rtc_time *b)
{
	return count(a) == count(b);
}

static struct mk_rtc_result ask(enum mk_rtc_op op, const struct mk_rtc_time *t)
{
	struct mk_rtc_result r = { 0 };

	if (mk_rtc_start(op, t) || !QT_WAIT(mk_rtc_done(&r), 1000))
		qt_fatal("request %d is not completed", op);
	return r;
}

/* The driver gives this very time, and the right day of the week. */
static bool reads(const struct mk_rtc_time *t)
{
	struct mk_rtc_result r = ask(MK_RTC_GET, NULL);

	qt_log("%u-%02u-%02u %02u:%02u:%02u, day %u of the week", r.time.year, r.time.month, r.time.day,
	       r.time.hour, r.time.min, r.time.sec, r.time.wday);
	return r.ok && !r.invalid && same(&r.time, t) && r.time.wday == date(count(t)).wday;
}

/* A time is set exactly, and read back. */
static bool sets(const struct mk_rtc_time *t)
{
	struct mk_rtc_result set = ask(MK_RTC_SET, t), r = ask(MK_RTC_GET, NULL);

	qt_log("%u-%02u-%02u: wrote 0x%08x and %u, reads %+lld s", t->year, t->month, t->day, wrote[0], wrote[1],
	       (long long)(count(&r.time) - count(t)));
	return set.ok && wrote[0] == packed(count(t)) && wrote[1] == t->year - 1900 && r.ok && !r.invalid &&
	       near(count(&r.time), count(t)) && count(&r.time) == now();
}

static void times(void)
{
	static const struct mk_rtc_time good[] = {
		{ 1970, 1, 2, 0, 0, 0, 0 }, { 1999, 12, 31, 12, 59, 59, 0 }, { 2000, 2, 29, 12, 34, 56, 0 },
		/* The model corrects a day that the old year or month does not have. */
		{ 2027, 1, 31, 1, 2, 3, 0 }, { 2028, 2, 29, 12, 0, 0, 0 }, { 2099, 12, 31, 12, 0, 0, 0 },
	};
	struct mk_rtc_time start = CLOCK_BASE_TIME, end = { 2099, 12, 31, 23, 59, 59, 0 };
	unsigned i;

	if (qt_fault("other-day"))
		start.day++;
	qt_check(qt_bound(DRIVER) == 1 && mk_rtc_ready(), "the driver and its client are bound");
	qt_check(reads(&start), "the time is the one QEMU started with");
	for (i = 0; i < sizeof good / sizeof *good; i++)
		qt_check(sets(&good[i]), "the year %u is set and read", good[i].year);
	/* It may be over when it is read. */
	qt_check(ask(MK_RTC_SET, &end).ok && wrote[0] == packed(count(&end)) && wrote[1] == 199,
		 "the last second of 2099 is set");
	end = date(count(&end) + 1);
	qt_check(ask(MK_RTC_SET, &end).status == UDI_STAT_INVALID_STATE &&
		 ask(MK_RTC_SET_ALARM, &end).status == UDI_STAT_INVALID_STATE, "the next one is refused");

	put(count(&good[4]));
	/* Between the reads of the two registers a year ends. */
	qt_inject("rtc", 0, TOYREAD1, 127, 1);
	qt_inject_also("rtc", 0, TOYREAD0, 12u << 26 | 31 << 21 | 23 << 16 | 59 << 10 | 59 << 4, 1);
	qt_check(reads(&good[4]) && !qt_injections_left(), "a year that changes while it is read");
}

static bool invalid(unsigned offset, uint32_t value)
{
	struct mk_rtc_result r;

	qt_inject("rtc", 0, offset, value, 9);
	r = ask(MK_RTC_GET, NULL);
	qt_inject("rtc", 0, offset, 0, 0);
	return r.ok && r.invalid;
}

static void broken(void)
{
	qt_check(invalid(TOYREAD0, 0) && invalid(TOYREAD0, 13u << 26 | 1 << 21) &&
		 invalid(TOYREAD0, 2u << 26 | 30 << 21) && invalid(TOYREAD0, 1u << 26 | 1 << 21 | 24 << 16) &&
		 invalid(TOYREAD0, 1u << 26 | 1 << 21 | 60 << 10) && invalid(TOYREAD0, 1u << 26 | 1 << 21 | 60 << 4),
		 "months 0 and 13, 30 February, hour 24, minute 60 and second 60 are not valid");
	qt_check(invalid(TOYREAD1, 0) && invalid(TOYREAD1, 200) && invalid(TOYREAD1, 0x10000 + 126),
		 "nor are years outside 1970 to 2099");
	qt_check(reads(&(struct mk_rtc_time)CLOCK_BASE_TIME), "the clock itself is right");
	/* The write status bits that never go off delay a request only. */
	qt_inject("rtc", 0, RTCCTRL, RUNS | 3, ~0u);
	qt_check(sets(&(struct mk_rtc_time){ 2030, 5, 6, 7, 8, 9, 1 }), "a write that never seems to end");
	qt_inject("rtc", 0, RTCCTRL, 0, 0);
}

static unsigned events(void)
{
	struct mk_rtc_result last;

	return mk_rtc_events(&last);
}

/* Arm for so many seconds after the full second. */
static uint64_t arm(unsigned secs)
{
	uint64_t at = now() + secs;
	struct mk_rtc_time t = date(at);
	struct mk_rtc_result r = ask(MK_RTC_SET_ALARM, &t);

	qt_check(r.ok && enabled() && alarm_at() == at, "an alarm %u s ahead is in the register", secs);
	r = ask(MK_RTC_GET_ALARM, NULL);
	qt_check(r.ok && r.armed && same(&r.time, &t), "and reported as armed");
	return at;
}

/* The alarm comes now in secs seconds, or up to one less. */
static void ring(uint64_t at, unsigned secs, unsigned before)
{
	struct mk_rtc_result last, r;
	uint64_t start = qt_now(), took;

	QT_WAIT(events() != before, secs * 1000 + 2000);
	took = qt_now() - start;
	qt_check(mk_rtc_events(&last) == before + 1 && last.ok && !last.invalid && count(&last.time) == at,
		 "the alarm comes at its time");
	qt_check(took <= secs * SECOND + 2000000 && took + SECOND + 2000000 >= secs * SECOND, "after %llu us",
		 (unsigned long long)took / 1000);
	r = ask(MK_RTC_GET_ALARM, NULL);
	qt_check(r.ok && !r.armed && !enabled(), "it is over");
}

int qt_run_isrs(void);
static void alarms(void)
{
	unsigned long irqs = qt_interrupts(NULL);
	unsigned before = events();
	struct mk_rtc_result last, r;
	struct mk_rtc_time t;
	uint64_t at;

	at = arm(5);
	ring(at, 5, before);
	qt_check(qt_interrupts(NULL) == irqs + 1, "one interrupt");

	/* The interrupt handler alone, before the driver runs. */
	before = events();
	arm(2);
	qt_hold_interrupts(true);
	qt_run(3000000);
	qt_check(asserted() && events() == before, "an alarm waits for its interrupt");
	qt_hold_interrupts(false);
	qt_check(qt_run_isrs() && !enabled(), "the interrupt handler clears the match register");
	qt_run(10000);
	qt_check(events() == before + 1, "the alarm comes");

	/* The time passes the alarm's while it is being armed. */
	before = events();
	t = date(now() - 5);
	qt_inject("rtc", 0, TOYREAD0, packed(now() - 10), 1);
	r = ask(MK_RTC_SET_ALARM, &t);
	qt_check(r.ok && r.events == before && !qt_injections_left(),
		 "an alarm is accepted just before its time, and before it is reported");
	qt_run(10000);
	qt_check(events() == before + 1 && !enabled(), "it has passed when the device is armed, and comes at once");
	qt_check(ask(MK_RTC_SET_ALARM, &t).status == UDI_STAT_INVALID_STATE && !enabled(),
		 "an alarm in the past is refused");

	/* Another device on the line: here the alarm's time has not come. */
	at = arm(5);
	qt_inject("rtc", 0, TOYREAD0, packed(at - 1), 1);
	ring(at, 5, before + 1);
	qt_check(qt_unclaimed() == 1, "an interrupt without a cause here is refused");

	/* The device's alarm comes now, although the driver asked for a later one. */
	at = arm(40);
	before = events();
	irqs = qt_interrupts(NULL);
	set_reg(TOYMATCH0, (reg(TOYREAD1) & 63) << 26 | reg(TOYREAD0) >> 4);
	qt_run(10000);
	qt_check(qt_interrupts(NULL) == irqs + 1 && events() == before && enabled() && alarm_at() == at,
		 "an early interrupt is no alarm, and it is armed again");

	/* The clock is set: first to a time long before the alarm's. */
	t = date(at - 3600);
	qt_check(ask(MK_RTC_SET, &t).ok && enabled() && alarm_at() == at && events() == before,
		 "an alarm stays when the clock is set");
	put(at - 3);
	ring(at, 3, before);
	at = arm(40);
	t = date(at + 3600);
	qt_check(ask(MK_RTC_SET, &t).ok, "the clock is set past the alarm");
	qt_run(10000);
	qt_check(mk_rtc_events(&last) == before + 2 && near(count(&last.time), at + 3600) && !enabled(),
		 "it comes at once");

	arm(5);
	qt_check(ask(MK_RTC_ALARM_OFF, NULL).ok && !enabled(), "an alarm is taken back");
	before = events();
	qt_run(7000000);
	qt_check(events() == before, "it does not come");

	arm(5);
	irqs = qt_interrupts(NULL);
	qt_unbind(DRIVER);
	qt_check(!enabled(), "unbinding disarms the alarm");
	qt_run(7000000);
	qt_check(qt_interrupts(NULL) == irqs, "it does not interrupt");
}

static void across(unsigned year, uint32_t match)
{
	uint64_t at = count(&(struct mk_rtc_time){ year, 1, 1, 0, 0, 1, 0 });
	unsigned before = events();

	put(at - 3);
	qt_check(arm(3) == at && reg(TOYMATCH0) == match, "in %u the match register is 0x%08x", year, reg(TOYMATCH0));
	ring(at, 3, before);
}

static void far(void)
{
	const uint64_t most = 31 * 365 * 86400ull;
	struct mk_rtc_time t;

	across(2027, 0xfc420001);
	across(2028, 0x00420001);		/* the six bits of the year begin again */
	put(count(&(struct mk_rtc_time)CLOCK_BASE_TIME));
	t = date(now() + most + 1);
	qt_check(ask(MK_RTC_SET_ALARM, &t).status == UDI_STAT_INVALID_STATE && !enabled(),
		 "more than 31 years of 365 days is refused");
	t = date(now() + most);
	qt_check(ask(MK_RTC_SET_ALARM, &t).ok && alarm_at() == count(&t), "so many are not");
	others = true;
	qt_run(10000);
	qt_check(!others && qt_unclaimed() == 1 && alarm_at() == count(&t),
		 "with such an alarm another device's interrupt is refused");
}

static void suspend(void)
{
	uint64_t at = arm(5);
	unsigned before = events();

	qt_power_start(DRIVER, false);
	qt_check(QT_WAIT(qt_powered(), 1000) && enabled(), "an alarm stays armed while the driver is suspended");
	set_reg(TOYMATCH0, 0);
	qt_power_start(DRIVER, true);
	qt_check(QT_WAIT(qt_powered(), 1000) && QT_WAIT(enabled(), 1000), "one that was lost is armed again");
	ring(at, 5, before);
}

static void odd(void)
{
	struct mk_rtc_time t = CLOCK_BASE_TIME;
	struct mk_rtc_result r;

	qt_inject("rtc", 0, RTCCTRL, 0xffffffff, ~0u);
	qt_rescan();
	qt_check(qt_bound(DRIVER) == 0, "no driver binds if nothing answers");
	qt_inject("rtc", 0, RTCCTRL, 0, ~0u);
	qt_rescan();
	qt_check(qt_bound(DRIVER) == 0, "nor if the clock does not start");
	qt_inject("rtc", 0, RTCCTRL, 0, 0);

	/* The state after a reset. */
	set_reg(RTCCTRL, 0x2000);
	qt_check(!reg(TOYREAD0), "the clock stands still");
	qt_rescan();
	r = ask(MK_RTC_GET, NULL);
	qt_check(reg(RTCCTRL) == (0x2000 | RUNS) && r.ok && r.invalid, "it is started, and its time is not valid");
	qt_check(sets(&t), "until it is set");
}

static void no_alarm(void)
{
	struct mk_rtc_time t = CLOCK_BASE_TIME, later = CLOCK_BASE_TIME;

	later.min++;
	qt_check(qt_bound(DRIVER) == 1 && mk_rtc_ready() && reads(&t), "the driver binds and the clock works");
	qt_check(ask(MK_RTC_SET_ALARM, &later).status == UDI_STAT_NOT_SUPPORTED &&
		 ask(MK_RTC_GET_ALARM, NULL).status == UDI_STAT_NOT_SUPPORTED &&
		 ask(MK_RTC_ALARM_OFF, NULL).status == UDI_STAT_NOT_SUPPORTED && !enabled(), "alarms are refused");
}

static void small(void) { qt_check(qt_bound(DRIVER) == 0, "a device with too few registers is refused"); }

/* Why the other cases do not use the model's own interrupt: it comes when the
 * clock is started, whatever the match registers say, and never goes away.
 * If this fails, QEMU has changed: use QT_LINE(0) in clock_device. */
static void model_line(void)
{
	const uint32_t next_year = 0xfc420000;

	qt_check(!qt_line_level(0), "the line is low after a reset");
	set_reg(RTCCTRL, RUNS);
	qt_run(2000);
	qt_check(qt_line_level(0), "it rises when the clock is started, without an alarm");
	set_reg(TOYMATCH0, 0);
	qt_run(2000);
	set_reg(TOYMATCH0, next_year);
	qt_run(2000);
	set_reg(RTCCTRL, 0);
	qt_run(2000);
	qt_check(qt_line_level(0), "no register lowers it");
}

#define RTC(bytes, ...) { \
	.name = "rtc", .compatible = { "loongson,ls7a-rtc" }, \
	.regs = { { .base = BASE, .size = (bytes), .widths = 4, .extra = record } }, __VA_ARGS__ }
static const struct qt_device clock_device = RTC(0x100, .irqs = { QT_ASSERTED(asserted) });
static const struct qt_device no_irq = RTC(0x100);
static const struct qt_device small_device = RTC(0x40, .irqs = { QT_ASSERTED(asserted) });

/* Firmware has started the clock. */
static void start(void) { set_reg(RTCCTRL, RUNS); }

#define VIRT \
	.name = "loongarch64-virt", .qemu = "loongarch64", .machine = "virt", \
	.intercept = { .path = "/machine/unattached/device[8]", .output = "sysbus-irq" }
static const struct qt_board virt = { VIRT, .setup = start };
static const struct qt_board virt_reset = { VIRT };

#define CASE(case_name, on, device, function) { \
	.name = case_name, .board = &on, .devices = QT_DEVICES(device), .run = function, \
	.args = QT_LIST("-rtc", CLOCK_BASE) }
const struct qt_case qt_cases[] = {
	CASE("clock", virt, &clock_device, times),
	CASE("broken", virt, &clock_device, broken),
	CASE("alarms", virt, &clock_device, alarms),
	CASE("far", virt, &clock_device, far),
	CASE("suspend", virt, &clock_device, suspend),
	CASE("odd", virt, &clock_device, odd),
	CASE("no-alarm", virt, &no_irq, no_alarm),
	CASE("small", virt, &small_device, small),
	CASE("model-line", virt_reset, NULL, model_line),
	{0}
};
