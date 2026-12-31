/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What this group's NIC mapper offers besides mk_nic.h. The calls run UDI and
 * wait. They return a UDI status, or -1 if there was no answer. */
#ifndef NETCTL_H
#define NETCTL_H

typedef struct {
	unsigned active, link, mbps;
	unsigned tx_packets, rx_packets, tx_errors, rx_errors;
	unsigned tx_discards, rx_overrun;
} netinfo_t;

/* A udi_nic control request. What the driver returns replaces data. */
int	netctl(int nic, unsigned command, unsigned indicator, void *data,
	       unsigned len);
int	netctl_info(int nic, netinfo_t *info, int reset);
int	netctl_enable(int nic, int on);

/* Load one of the image's drivers, which binds it, or unload it. */
int	netctl_load(const char *driver);
void	netctl_unload(const char *driver);

#endif
