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
	return pd_counter() * 1000 / pd_counter_hz();
}
