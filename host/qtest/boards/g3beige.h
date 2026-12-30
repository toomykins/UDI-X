/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* A Power Macintosh G3 (32-bit PowerPC, big-endian) with the PCI host bridge
 * "grackle", a Motorola MPC106. */
#ifndef QT_G3BEIGE_H
#define QT_G3BEIGE_H
#include "qtest.h"

static const struct qt_pci_host g3beige_pci = {
	.name = "grackle", .read = qt_pair_read, .write = qt_pair_write, .config = 0xfec00000, .data = 0xfee00000,
	.mem = { .cpu = 0x90000000, .bus = 0x90000000, .size = 0x40000000 },
	.io = { .cpu = 0xfe001000, .bus = 0x1000, .size = 0xf000 },
};

static const struct qt_board g3beige = {
	.name = "g3beige", .qemu = "ppc", .machine = "g3beige", .ram_size = 64 << 20, .pci = &g3beige_pci,
	.args = QT_LIST("-audiodev", "none,id=silent"),
};
#endif
