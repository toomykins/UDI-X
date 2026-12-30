/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * A Sun Ultra 5 (sun4u, big-endian) with the PCI host bridge of its
 * UltraSPARC IIi, "sabre". Only two bridges sit on the root bus. Add devices
 * with bus=pciB, where slots 0 to 3 are free. The IOMMU is off after reset,
 * so bus addresses are RAM addresses.
 */
#ifndef QT_SUN4U_H
#define QT_SUN4U_H
#include "qtest.h"

static const struct qt_pci_host sun4u_pci = {
	.name = "sabre", .read = qt_linear_read, .write = qt_linear_write, .config = 0x1fe01000000,
	.mem = { .cpu = 0x1ff20000000, .bus = 0x20000000, .size = 0x40000000 },
	.io = { .cpu = 0x1fe02001000, .bus = 0x1000, .size = 0xf000 },
};

static const struct qt_board sun4u = {
	.name = "sun4u", .qemu = "sparc64", .machine = "sun4u", .ram_size = 64 << 20, .private_ram = true,
	.pci = &sun4u_pci,
};
#endif
