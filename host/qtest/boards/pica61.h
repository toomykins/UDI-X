/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Acer PICA-61, a MIPS "Jazz" workstation, as big-endian and as little-endian
 * machine. Addresses are those of QEMU's hw/mips/jazz.c. */
#ifndef QT_PICA61_H
#define QT_PICA61_H
#include "qtest.h"

#define PICA61_VGA_PORTS	0x60000000	/* port N is at + N */
#define PICA61_VGA_WINDOW	0x400a0000	/* a PC's 0xa0000 */
#define PICA61_VGA_MEMORY	0xe0000000	/* all of it, 8 MiB */

static const struct qt_device pica61_vga = {
	.name = "vga", .compatible = { "vga-mmio" },
	.regs = { { .base = PICA61_VGA_PORTS, .size = 0x100000, .widths = 1 },
		  { .base = PICA61_VGA_WINDOW, .size = 0x20000, .widths = 1 | 4 } },
};

static const struct qt_board pica61 = {
	.name = "pica61", .qemu = "mips64", .machine = "pica61",
};
static const struct qt_board pica61el = {
	.name = "pica61", .qemu = "mips64el", .machine = "pica61",
};
#endif
