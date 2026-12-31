/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What fault.c does to the driver's trans lists. */
#ifndef FAULT_H
#define FAULT_H

enum {
	FAULT_NONE,
	FAULT_PIO,		/* the list is not run and reports a failure */
	/* These three change what the mailbox lists find. */
	FAULT_WAIT,		/* the device keeps the doorbell */
	FAULT_REFUSED,		/* the doorbell was set before */
	FAULT_RETURN,		/* return code `value' */
	FAULT_LENGTH,		/* an answer of `value' bytes */
	/* These change what the other lists read. */
	FAULT_ONES,		/* all ones everywhere, also for the poll */
	FAULT_BITS		/* one word from the decoders: AND mask, OR value */
};

struct fault {
	int	kind;
	unsigned nth;		/* the first that is hit, from 1 */
	unsigned times;		/* and how many */
	unsigned value, mask;
	unsigned ms;		/* every list takes so long. Independent of kind */
	unsigned hits, lists;	/* counted here. The poll's lists do not count */
	unsigned char payload[80];	/* of the last command, before it was sent */
};
extern struct fault fault;

#endif
