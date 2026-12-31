/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The Arm physical counter, which Microkit's kernels let every PD read. */
#include "pd.h"

unsigned long
pd_counter(void)
{
	unsigned long v;

	/* Without the barrier the CPU may read it early. */
	__asm__ __volatile__("isb; mrs %0, cntpct_el0" : "=r"(v) :: "memory");
	return v;
}

unsigned long
pd_counter_hz(void)
{
	unsigned long v;

	__asm__("mrs %0, cntfrq_el0" : "=r"(v));
	return v;
}

unsigned long
pd_ms(void)
{
	unsigned long now = pd_counter(), hz = pd_counter_hz();

	/* now * 1000 would be too large after 213 days with a counter of 1 GHz. */
	return now / hz * 1000 + now % hz * 1000 / hz;
}
