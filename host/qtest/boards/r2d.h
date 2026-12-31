/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * SH-4 boards: Renesas R2D-PLUS (SH7751R) with either byte order, and SHIX
 * (SH7750R). Addresses are those of QEMU's hw/sh4/sh7750.c and r2d.c. The clock
 * is what QEMU's timers count. Its serial ports have none.
 */
#ifndef QT_R2D_H
#define QT_R2D_H
#include "qtest.h"

#define SH4_PCLK	60000000

#define SH4_SCIF	0xffe80000u
#define SH4_TMU0	0xffd80000u	/* three channels */
#define SH4_TMU3	0xfe100000u	/* two */
#define R2D_FPGA	0x04000000u

/* No case needs DMA, so the RAM is not shared. */
static const struct qt_board r2d = {
	.name = "r2d", .qemu = "sh4", .machine = "r2d",
};
static const struct qt_board r2d_eb = {
	.name = "r2d-eb", .qemu = "sh4eb", .machine = "r2d",
};
/* The board has a NAND flash with an image of that name, which prepare writes. */
static const struct qt_board shix = {
	.name = "shix", .qemu = "sh4", .machine = "shix", .args = QT_LIST("-L", "{dir}"),
};
static inline void shix_flash(void)
{
	static const uint8_t empty[4096];

	qt_save("shix_linux_nand.bin", empty, sizeof empty);
}

/* The CPU's own devices have the CPU's byte order. */
#define SH4_BIG		QT_BOOL("plat_big_endian", 1)
#define SH4_CLOCK	QT_U32("plat_clock_frequency", SH4_PCLK)

/* Its outputs are named eri, rxi, txi, tei and bri, with one line each. */
#define SH4_SCIF_PATH	"/machine/unattached/device[2]"
#endif
