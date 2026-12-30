/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Banana Pi M2 Ultra (Allwinner R40), with the addresses and interrupts of the
 * R40 user manual. */
#ifndef QT_BPIM2U_H
#define QT_BPIM2U_H
#include "qtest.h"

#define R40_MMC(n)	(0x01c0f000 + (n) * 0x1000)	/* SPI 32 to 35 */
#define R40_CCU		0x01c20000
#define R40_GMAC	0x01c50000	/* SPI 85 */

/* The controllers of the card slots, which fall back to the A64's name. */
#define R40_MMC_DEVICE(n) { \
	.name = "mmc" #n, .compatible = { "allwinner,sun8i-r40-mmc", "allwinner,sun50i-a64-mmc" }, \
	.regs = { { .base = R40_MMC(n), .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(32 + n) }, \
	.attrs = { QT_U32("plat_clock_frequency", 50000000) }, \
}
static const struct qt_device r40_mmc0 = R40_MMC_DEVICE(0);
static const struct qt_device r40_mmc1 = R40_MMC_DEVICE(1);
static const struct qt_device r40_mmc3 = R40_MMC_DEVICE(3);

static const struct qt_device r40_gmac = {
	.name = "emac", .compatible = { "allwinner,sun8i-r40-gmac" },
	.regs = { { .base = R40_GMAC, .size = 0x10000 } }, .irqs = { QT_LINE(85) },
	.attrs = { QT_U32("plat_clock_frequency", 300000000) },
};

static const struct qt_device r40_ccu = {
	.name = "ccu", .compatible = { "allwinner,sun8i-r40-ccu" },
	.regs = { { .base = R40_CCU, .size = 0x400, .widths = 4 } },
	.attrs = { QT_U32("plat_clock_frequency", 24000000) },
};

static const struct qt_board bpim2u = {
	.name = "bpim2u", .qemu = "arm", .machine = "bpim2u",
	.ram_base = 0x40000000, .ram_size = 1024 << 20,
	/* The GIC. Its input N is shared interrupt (SPI) N. */
	.intercept = { .path = "/machine/soc/gic" },
};
#endif
