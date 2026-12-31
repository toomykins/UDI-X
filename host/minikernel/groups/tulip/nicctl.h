/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Control requests to a NIC, next to mapper/mk_nic.h. See nicctl.c. */
#ifndef NICCTL_H
#define NICCTL_H

struct net_info {
	unsigned long tx, rx, tx_errors, rx_errors, tx_discards, rx_discards, rx_overruns;
	unsigned mbps;
	int active, link, full;
};

/* These return the UDI status, or -1 after five seconds without an answer. */
/* command: UDI_NIC_... in udi_nic.h. data (or 0) goes to the driver. An address
 * that it returns comes back there. For lists of groups, indicator is the
 * number of changed addresses, which stand before the complete new list. */
int	net_ctrl(int nic, int command, void *data, unsigned len, unsigned indicator);
int	net_info(int nic, struct net_info *info);
int	net_enable(int nic, int on);

/* All instances leave their devices. */
void	net_unload(const char *driver);
/* The first status of a bind that was not UDI_OK; the driver is then unloaded
 * again. */
int	net_load(const char *driver);

#endif
