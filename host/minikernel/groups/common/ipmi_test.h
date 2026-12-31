/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The checks that the groups with a KCS and a BT interface have in common.
 * Behind one is QEMU's simulated BMC, behind the other ipmi_bmc.py. */
#ifndef IPMI_TEST_H
#define IPMI_TEST_H

#include "mk.h"

struct ipmi_test {
	const mk_pci_dev_t *dev[2];	/* KCS and BT, in the order in which they
					 * are bound. dev[1] can be 0 */
	int	sim;			/* which one has the simulator */
	int	polled;			/* neither has an interrupt */
	/* Stop the interrupts of an interface on their way, or let them pass. */
	void	(*block)(const mk_pci_dev_t *dev, int stop);
	/* 0, or make all registers read as ones, or let them be seen again. */
	void	(*hide)(const mk_pci_dev_t *dev, int gone);
	int	no_bmc;			/* BT has none, so it is not bound */
};

/* With two interfaces 17 passes, one more with hide, or 9 if polled, and
 * ipmi_bmc.py is told at the end. With no_bmc one pass. */
void	ipmi_test(const struct ipmi_test *t);

/* The driver must have refused all devices, and does so nine times more
 * without a leak. One pass. */
void	ipmi_absent_test(const char *driver);

/* The checks for one BMC behind udi_ssif, udi_i2cbus and udi_i801: 8 passes with
 * the simulator, or 5 with ipmi_bmc.py. */
void	ipmi_ssif_test(int outside);

#endif
