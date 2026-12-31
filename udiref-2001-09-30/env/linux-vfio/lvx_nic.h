/*
 * env/linux-vfio/lvx_nic.h -- the frame interface of the linux-vfio NIC
 * mapper (mapper/linux-vfio/net), used by the process glue: the TAP
 * bridge (lvx_tap.c) and the tests.  All calls are non-blocking and are
 * made from the main loop with no region active.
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
#ifndef LVX_NIC_H
#define LVX_NIC_H

/* Return codes: < 0 means the NIC is not usable yet. */
#define LVX_NIC_NOTREADY	(-2)	/* not bound / not enabled          */
#define LVX_NIC_BUSY		(-1)	/* tx: no free Tx CB (or no memory) */
#define LVX_NIC_BADLEN		(-3)	/* tx: 0 or over the driver's max   */

int lvx_nic_link(void);				/* 1 up, 0 down     */
int lvx_nic_mac(unsigned char *out6);		/* 0 ok             */
int lvx_nic_tx(const unsigned char *frame, unsigned long len);
long lvx_nic_rx(unsigned char *buf, unsigned long max);	/* bytes, 0 none */
unsigned long lvx_nic_rx_pending(void);
/* tx_queued, tx_busy, rx_delivered, rx_errors, rx_truncated */
void lvx_nic_stats(unsigned long st[5]);

#endif /* LVX_NIC_H */
