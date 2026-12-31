/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The guest's half of a test for a clock on the platform bus that counts from
 * 1970 and has an alarm. clock.py is the other half. */
#ifndef CLOCK_TEST_H
#define CLOCK_TEST_H
#include "mk_rtc.h"

struct clock_test {
	const char *driver;
	int	line;
	unsigned step_ms;		/* between two values of the clock */
	const struct mk_rtc_time *last;	/* the first time it cannot hold */
	/* The device's registers, behind the driver's back. */
	mk_u64	(*now)(void);		/* seconds */
	mk_u64	(*alarm)(void);		/* the same */
	int	(*enabled)(void);	/* the alarm's interrupt */
	void	(*mask)(void);		/* a fault: disable it */
};

/* Eleven checks. In the variant "deaf" only the alarm, which must fail. */
void	clock_test(const struct clock_test *test);

/* Suspend the first instance of a driver, or resume it. The UDI status. */
unsigned clock_power(const char *driver, int resume);

#endif
