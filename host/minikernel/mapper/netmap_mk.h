/*
 * host/minikernel/mapper/netmap_mk.h -- per-instance OS data for the
 * minikernel's network mapper.  Included before mapper/common/net/netmap.h.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef NETMAP_MK_H
#define NETMAP_MK_H

typedef struct netmap_osdep {
	int		slot;			/* index in mk_nics[] */
	unsigned long	tx_frames, rx_frames, rx_pending;
} netmap_osdep_t;
#define	NETMAP_OSDEP_SIZE	sizeof (netmap_osdep_t)

/* Retry deferred work after 10 ms, not netmap.c's 5 s. */
#define	NSR_DEFER_SECS	0
#define	NSR_DEFER_NSECS	10000000

#endif
