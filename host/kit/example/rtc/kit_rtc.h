/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What the example adapter adds to udikit.h: the date and time of the PC's clock. */
#ifndef KIT_RTC_H
#define KIT_RTC_H

struct kit_rtc_time {
	unsigned year, month, day;		/* 2026, 1 to 12, 1 to 31 */
	unsigned hour, minute, second;
};
/* Waits for the driver. 0, or KIT_NONE without a clock, or KIT_FAILED if the clock has lost
 * its time or gave an error. */
int kit_rtc_read(struct kit_rtc_time *time);

#endif
