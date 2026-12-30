/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What nicctl.c adds to mk_nic.h: the udi_nic operations that the shared
 * client never sends. Each waits for the driver's answer. */
#ifndef NICCTL_H
#define NICCTL_H

#define NICCTL_TIMEOUT	0xFFFFFFFFU	/* no answer, or no such NIC */

typedef struct {
	unsigned active, link, full_duplex, mbps;
	unsigned tx_packets, rx_packets, tx_errors, rx_errors, tx_discards,
		 rx_discards;
} nicctl_info_t;

/* A udi_nd_ctrl_req. data goes out and, if the driver changed the buffer,
 * comes back: len bytes. Returns the UDI status. */
unsigned nicctl(int nic, unsigned command, unsigned indicator, void *data, unsigned len);
int	nicctl_info(int nic, nicctl_info_t *info);	/* 0: no answer */
int	nicctl_enable(int nic, int on);			/* 0: refused or no answer */

#endif
