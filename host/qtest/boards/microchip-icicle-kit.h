/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Microchip's PolarFire SoC Icicle Kit. Addresses and interrupts are those of
 * the SoC's memory map and of the board's device tree. */
#ifndef QT_MICROCHIP_ICICLE_KIT_H
#define QT_MICROCHIP_ICICLE_KIT_H
#include "qtest.h"

#define MPFS_PDMA	0x03000000	/* interrupts 5 to 12: done and error of 4 channels */
#define MPFS_L2LIM	0x08000000	/* the second-level cache as memory */

/* The size is the smallest that QEMU accepts. The low 1 GiB is here. */
static const struct qt_board microchip_icicle_kit = {
	.name = "microchip-icicle-kit", .qemu = "riscv64", .machine = "microchip-icicle-kit",
	.ram_base = 0x80000000, .ram_size = 1537ull << 20,
	/* The PLIC. Its input N is interrupt N. */
	.intercept = { .path = "/machine/unattached/device[8]" },
};
#endif
