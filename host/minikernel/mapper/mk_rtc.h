/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef MK_RTC_H
#define MK_RTC_H

/* Test client for one real-time clock. One request at a time. */
struct mk_rtc_time {
	unsigned year, month, day, hour, min, sec;
	unsigned wday;		/* 0 = Sunday; ignored in a request */
};

enum mk_rtc_op { MK_RTC_GET, MK_RTC_SET, MK_RTC_GET_ALARM, MK_RTC_SET_ALARM, MK_RTC_ALARM_OFF };

struct mk_rtc_result {
	int ok;			/* completed with UDI_OK */
	unsigned status;	/* the UDI status */
	int invalid;		/* the provider does not trust the time */
	int armed;		/* MK_RTC_GET_ALARM */
	struct mk_rtc_time time;
	unsigned msec;		/* 0 for a clock of whole seconds */
	unsigned events;	/* that had come before the answer */
};

/* 1 once a client is bound to the driver and no request is outstanding. */
int mk_rtc_ready(void);

/* t is the time to set, NULL for the GET requests. 0 if queued, else -1. */
int mk_rtc_start(enum mk_rtc_op op, const struct mk_rtc_time *t);

/* 1 and the result once the request has completed, else 0. */
int mk_rtc_done(struct mk_rtc_result *result);

/* GET requests that are sent at once, beside the one of mk_rtc_start. */
struct mk_rtc_burst {
	unsigned sent;
	unsigned ok, busy, terminated, other;	/* answers so far, by status */
};
#define MK_RTC_BURST_MAX 32
/* 0 if queued, -1 if no client is bound or the last burst is not over. */
int mk_rtc_burst_start(unsigned count);
void mk_rtc_burst_result(struct mk_rtc_burst *result);

/* The number of events so far. *last is the latest one: ok if it is an alarm. */
unsigned mk_rtc_events(struct mk_rtc_result *last);

#endif
