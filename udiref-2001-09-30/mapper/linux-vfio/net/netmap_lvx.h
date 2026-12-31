/*
 * mapper/linux-vfio/net/netmap_lvx.h -- per-instance OS data of the
 * linux-vfio network mapper.  Included before mapper/common/net/netmap.h,
 * which sizes rdata->osdep[] from NETMAP_OSDEP_SIZE.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHORS ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED.  IN NO EVENT SHALL THE AUTHORS BE LIABLE FOR ANY DIRECT,
 * INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
 * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
 * IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */
#ifndef NETMAP_LVX_H
#define NETMAP_LVX_H

typedef struct netmap_osdep {
	udi_ubit32_t tx_queued;		/* frames handed to the Tx region  */
	udi_ubit32_t tx_busy;		/* lvx_nic_tx refusals              */
	udi_ubit32_t rx_delivered;	/* frames copied out by lvx_nic_rx  */
	udi_ubit32_t rx_errors;		/* Rx CBs with rx_status != OK      */
	udi_ubit32_t rx_truncated;	/* frames longer than the caller's  */
	udi_ubit32_t rx_pending;	/* Rx CBs waiting on rxcbq          */
} netmap_osdep_t;

#define NETMAP_OSDEP_SIZE	sizeof (netmap_osdep_t)

/* Retry deferred NSR operations after 10 ms, not netmap.c's 5 s. */
#ifndef NSR_DEFER_SECS
#define NSR_DEFER_SECS	0
#endif
#ifndef NSR_DEFER_NSECS
#define NSR_DEFER_NSECS	10000000
#endif

#endif /* NETMAP_LVX_H */
