/*
 * host/minikernel/mapper/mk_nic.h -- the minikernel's NIC API, served by
 * netmap_mk.c (a client of every udi_nic driver; one instance per NIC).
 * Non-blocking; call from the main loop with no region active.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef MK_NIC_H
#define MK_NIC_H

int	mk_nic_count(void);			/* NICs bound so far */
const char *mk_nic_driver(int nic);		/* driver below it */
int	mk_nic_link(int nic);			/* 1 up, 0 down, <0 not ready */
int	mk_nic_mac(int nic, unsigned char *mac6);	/* 0 or <0 */
int	mk_nic_tx(int nic, const void *frame, unsigned int len);	/* 0 queued, -1 busy, <0 */
int	mk_nic_rx(int nic, void *buf, unsigned int max);	/* bytes, 0 none, <0 */
void	mk_nic_stats(int nic, unsigned long *tx, unsigned long *rx);

#endif
