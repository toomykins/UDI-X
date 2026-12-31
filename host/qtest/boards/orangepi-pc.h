/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Orange Pi PC (Allwinner H3), with the addresses and interrupts of the H3
 * datasheet. */
#ifndef QT_ORANGEPI_PC_H
#define QT_ORANGEPI_PC_H
#include "qtest.h"

#define H3_MMC0		0x01c0f000	/* SPI 60 */
#define H3_CCU		0x01c20000
#define H3_TIMER	0x01c20c00	/* the watchdog is at 0xa0 in it, SPI 25 */
#define H3_EMAC		0x01c30000	/* SPI 82 */
#define H3_RTC		0x01f00000

static const struct qt_device h3_rtc = {
	.name = "rtc", .compatible = { "allwinner,sun8i-h3-rtc" },
	.regs = { { .base = H3_RTC, .size = 0x400, .widths = 4 } },
};

static const struct qt_device h3_wdt = {
	.name = "watchdog", .compatible = { "allwinner,sun6i-a31-wdt" },
	.regs = { { .base = H3_TIMER + 0xa0, .size = 0x20, .widths = 4 } }, .irqs = { QT_LINE(25) },
};

/* The A20 name is the generation that the H3's device tree falls back to. */
static const struct qt_device h3_mmc0 = {
	.name = "mmc0", .compatible = { "allwinner,sun8i-h3-mmc", "allwinner,sun7i-a20-mmc" },
	.regs = { { .base = H3_MMC0, .size = 0x1000 } }, .irqs = { QT_LINE(60) },
	.attrs = { QT_U32("plat_clock_frequency", 50000000) },
};

static const struct qt_device h3_emac = {
	.name = "emac", .compatible = { "allwinner,sun8i-h3-emac" },
	.regs = { { .base = H3_EMAC, .size = 0x10000 } }, .irqs = { QT_LINE(82) },
	.attrs = { QT_U32("plat_clock_frequency", 300000000) },
};

static const struct qt_device h3_ccu = {
	.name = "ccu", .compatible = { "allwinner,sun8i-h3-ccu" },
	.regs = { { .base = H3_CCU, .size = 0x400, .widths = 4 } },
	.attrs = { QT_U32("plat_clock_frequency", 24000000) },
};

static const struct qt_board orangepi_pc = {
	.name = "orangepi-pc", .qemu = "arm", .machine = "orangepi-pc",
	.ram_base = 0x40000000, .ram_size = 1024 << 20,
	/* The GIC. Its input N is shared interrupt (SPI) N. */
	.intercept = { .path = "/machine/soc/gic" },
};
#endif
