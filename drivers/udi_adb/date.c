/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* drivers/udi_adb/date.c -- seconds since 1904, as a date and back. */
#include "adb.h"

#define DAY		86400UL

/* From 1904 to 2039 every fourth year is a leap year, also 2000. */
static unsigned
days_in(unsigned year, unsigned month)
{
	static const udi_ubit8_t days[12] =
		{ 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };

	return days[month - 1] + (month == 2 && year % 4 == 0);
}

void
adb_date_of(udi_ubit32_t seconds, udi_x_rtc_time_t *t)
{
	udi_ubit32_t days = seconds / DAY, rest = seconds % DAY;
	unsigned year, month = 1;

	t->wday = (udi_ubit8_t)((days + 5) % 7);	/* it was a Friday */
	/* four years at a time, then the years in them */
	year = (unsigned)(1904 + days / 1461 * 4);
	days %= 1461;
	if (days >= 366) {
		year += (unsigned)(1 + (days - 366) / 365);
		days = (days - 366) % 365;
	}
	while (days >= days_in(year, month))
		days -= days_in(year, month++);
	t->year = (udi_ubit16_t)year;
	t->month = (udi_ubit8_t)month;
	t->day = (udi_ubit8_t)(days + 1);
	t->hour = (udi_ubit8_t)(rest / 3600);
	t->min = (udi_ubit8_t)(rest / 60 % 60);
	t->sec = (udi_ubit8_t)(rest % 60);
	t->msec = 0;
}

udi_boolean_t
adb_seconds_of(const udi_x_rtc_time_t *t, udi_ubit32_t *seconds)
{
	udi_ubit32_t days;
	unsigned y = t->year - 1904U, month;

	if (t->year < ADB_MIN_YEAR || t->year > ADB_MAX_YEAR || t->month < 1 ||
	    t->month > 12 || t->day < 1 ||
	    t->day > days_in(t->year, t->month) || t->hour > 23 ||
	    t->min > 59 || t->sec > 59 ||
	    (t->wday > 6 && t->wday != UDI_X_RTC_ANY))
		return FALSE;
	days = y * 365UL + (y + 3) / 4 + t->day - 1;
	for (month = 1; month < t->month; month++)
		days += days_in(t->year, month);
	*seconds = days * DAY + t->hour * 3600UL + t->min * 60UL + t->sec;
	return TRUE;
}
