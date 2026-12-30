/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Control requests to a NIC, next to mapper/mk_nic.h. See rtlnet.c. */
#ifndef RTLNET_H
#define RTLNET_H

struct net_info {
	unsigned long tx, rx, tx_errors, rx_errors, tx_discards, rx_discards, rx_overruns;
	unsigned mbps;
	int active, link, full;
};

/* These return the UDI status, or -1 after five seconds without an answer. */
/* command: UDI_NIC_... in udi_nic.h. The driver's answer comes back in data. */
int	net_ctrl(int nic, int command, void *data, unsigned len);
int	net_info(int nic, struct net_info *info);
int	net_enable(int nic, int on);

/* All instances leave their devices. */
void	net_unload(const char *driver);
/* The first status of a bind that was not UDI_OK; the driver is then unloaded
 * again. */
int	net_load(const char *driver);

#endif
