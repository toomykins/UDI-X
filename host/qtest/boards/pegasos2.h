/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * A Pegasos II (big-endian PowerPC): the second PCI bus of its Marvell
 * MV64361, with the VIA VT8231 south bridge in slot 12. QEMU sets up the
 * bridges at reset if it runs its own small firmware (vof.bin), also for
 * qtest. That chooses ISA interrupt 9 for the functions of the south bridge,
 * which is input 1 of the second interrupt controller.
 */
#ifndef QT_PEGASOS2_H
#define QT_PEGASOS2_H
#include "qtest.h"

static int pegasos2_line(unsigned slot, unsigned pin) { return slot == 12 && pin >= 3 ? 1 : -1; }

static const struct qt_pci_host pegasos2_pci = {
	.name = "MV64361", .read = qt_pair_read, .write = qt_pair_write, .config = 0xf1000c78, .data = 0xf1000c7c,
	.mem = { .cpu = 0x80000000, .bus = 0x80000000, .size = 0x40000000 },
	.io = { .cpu = 0xfe001000, .bus = 0x1000, .size = 0xf000 }, .line = pegasos2_line,
};

static const struct qt_board pegasos2 = {
	.name = "pegasos2", .qemu = "ppc", .machine = "pegasos2", .ram_size = 64 << 20, .pci = &pegasos2_pci,
	.intercept = { .path = "/machine/unattached/device[6]" },
};
#endif
