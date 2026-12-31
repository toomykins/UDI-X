/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_sunxi_rtc against the H3's clock on orangepi-pc and the A10's on
 * cubieboard. The model loads the time given to -rtc when it is reset. It does
 * not count from there. */
#include <udi.h>
#include "boards/cubieboard.h"
#include "boards/orangepi-pc.h"
#include "mk_rtc.h"

/* The A10's has other addresses, and counts the years from 2010, not 1970. */
static bool a10(void) { return qt_case->board == &cubieboard; }
static uint32_t ymd_offset(void) { return a10() ? 4 : 0x10; }
static uint32_t years(unsigned since_1970) { return (since_1970 - (a10() ? 40 : 0)) << 16; }
#define YMD	((a10() ? A10_RTC : H3_RTC) + ymd_offset())
#define HMS	(YMD + 4)

static struct mk_rtc_result request(enum mk_rtc_op op, const struct mk_rtc_time *t)
{
	struct mk_rtc_result r = { 0 };

	if (mk_rtc_start(op, t) || !QT_WAIT(mk_rtc_done(&r), 1000))
		qt_fatal("request %d is not completed", op);
	return r;
}

static bool reads(struct mk_rtc_time t)
{
	struct mk_rtc_result r = request(MK_RTC_GET, NULL);

	qt_log("%u-%02u-%02u %02u:%02u:%02u, day %u of the week", r.time.year, r.time.month, r.time.day, r.time.hour,
	       r.time.min, r.time.sec, r.time.wday);
	return r.ok && !r.invalid && r.time.year == t.year && r.time.month == t.month && r.time.day == t.day &&
	       r.time.hour == t.hour && r.time.min == t.min && r.time.sec == t.sec && r.time.wday == t.wday;
}

static void clock(void)
{
	/* In the registers: day 4:0, month 11:8, years 21:16, leap year 22.
	 * Second 5:0, minute 13:8, hour 20:16, weekday from Monday 31:29. */
	static const struct { struct mk_rtc_time t; unsigned year; uint32_t ymd, hms; } set[] = {
		{ { 2027, 1, 1, 0, 0, 0, 5 }, 57, 0x00000101, 0x80000000 },
		{ { 2028, 2, 29, 12, 34, 56, 2 }, 58, 0x0040021d, 0x200c2238 },
		{ { 2033, 12, 31, 23, 59, 59, 6 }, 63, 0x00000c1f, 0xa0173b3b },
		{ { 2073, 12, 31, 23, 59, 59, 0 }, 103, 0x00000c1f, 0xc0173b3b },	/* A10 only */
	};
	struct mk_rtc_time bad[] = {
		{ 2027, 2, 29, 0, 0, 0, 1 }, { 2027, 13, 1, 0, 0, 0, 1 }, { 2027, 1, 1, 24, 0, 0, 5 },
		{ a10() ? 2010 : 1970, 1, 1, 0, 0, 0, 5 }, { a10() ? 2074 : 2034, 1, 1, 0, 0, 0, 0 },
	};
	struct mk_rtc_time start = { 2026, 7, qt_fault("other-day") ? 5 : 4, 17, 6, 5, 6 };
	struct mk_rtc_result r;
	unsigned i, refused = 0;
	uint32_t ymd = 0;

	qt_check(qt_bound("sxirtc") == 1 && mk_rtc_ready(), "the driver and its client are bound");
	qt_check(reads(start), "the time is the one QEMU started with");
	for (i = 0; i < 3u + a10(); i++) {
		r = request(MK_RTC_SET, &set[i].t);
		ymd = set[i].ymd | years(set[i].year);
		qt_check(r.ok && qt_read(YMD, 4, QT_LITTLE) == ymd && qt_read(HMS, 4, QT_LITTLE) == set[i].hms,
			 "the year %u is written as 0x%08x 0x%08x", set[i].t.year,
			 (unsigned)qt_read(YMD, 4, QT_LITTLE), (unsigned)qt_read(HMS, 4, QT_LITTLE));
		qt_check(reads(set[i].t), "and read back");
	}
	for (i = 0; i < sizeof bad / sizeof *bad; i++)
		refused += !request(MK_RTC_SET, &bad[i]).ok;
	qt_check(refused == i && qt_read(YMD, 4, QT_LITTLE) == ymd, "%u impossible times are refused", refused);
	qt_check(!request(MK_RTC_SET_ALARM, &set[0].t).ok, "so is an alarm");

	/* The year field 0 is what a clock without battery shows. */
	qt_write(YMD, 4, QT_LITTLE, 0x101);
	r = request(MK_RTC_GET, NULL);
	qt_check(r.ok && r.invalid, "a clock that was never set is marked invalid");

	/* The register changes between the two reads, as at midnight. */
	qt_write(YMD, 4, QT_LITTLE, set[0].ymd | years(set[0].year));
	qt_write(HMS, 4, QT_LITTLE, set[0].hms);
	qt_inject("rtc", 0, ymd_offset(), 0x0c1f | years(56), 1);
	qt_check(reads(set[0].t) && !qt_injections_left(), "a read across midnight is repeated");
}

/* The clock does not finish a write. */
static void busy(void)
{
	const struct mk_rtc_time t = { 2027, 1, 1, 0, 0, 0, 5 };
	struct mk_rtc_result r;
	uint64_t start = qt_now();

	qt_inject("rtc", 0, 0, 0x100, ~0u);
	r = request(MK_RTC_SET, &t);
	qt_check(!r.ok && r.status == UDI_STAT_HW_PROBLEM, "a clock that stays busy is an error");
	qt_check(qt_now() - start > 40000000 && qt_now() - start < 100000000, "reported after 50 ms");

	qt_check(!mk_rtc_start(MK_RTC_SET, &t), "another request");
	qt_run(10000);
	qt_check(!mk_rtc_done(&r), "it is outstanding");
	qt_unbind("sxirtc");
	qt_check(mk_rtc_done(&r) && !r.ok, "unbinding ends it (status %u)", r.status);
}

#define CASE(case_name, on, device, function) { \
	.name = case_name, .board = &on, .devices = QT_DEVICES(&device), .run = function, \
	.args = QT_LIST("-rtc", "base=2026-07-04T17:06:05,clock=vm") }
const struct qt_case qt_cases[] = {
	CASE("clock", orangepi_pc, h3_rtc, clock),
	CASE("busy", orangepi_pc, h3_rtc, busy),
	CASE("a10-clock", cubieboard, a10_rtc, clock),
	CASE("a10-busy", cubieboard, a10_rtc, busy),
	{0}
};
