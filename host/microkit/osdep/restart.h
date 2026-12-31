/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * What a PD that can be restarted (restart.c) and its supervisor (../supervisor.c)
 * must agree on.
 */
#ifndef RESTART_H
#define RESTART_H

/* The PD calls its supervisor before it changes anything in its memory. The number
 * of the call is the label of Microkit's message. */
enum restart_call {
	RESTART_SAVE,		/* the index of the first word, then the words */
	RESTART_SAVED		/* the address to start at after a fault, and where the PD
				 * sees the region with the saved words */
};
#define RESTART_WORDS	100U	/* in one call. A message of seL4 has 120 */

/* ---- for the test ---- */

/* The page in which the supervisor orders the next stop. The PD can only read it. */
struct restart_life {
	unsigned int left;		/* stops to come */
	unsigned int place, count;	/* stop when we pass this place for the count-th
					 * time, 0: never */
};

/* The stop is a write to this address plus 8 for each place. No PD has memory there:
 * it is above every program and below every region. */
#define RESTART_BAD	0x0bad0000UL

#endif
