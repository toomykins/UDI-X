/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Cubieboard (Allwinner A10), with the addresses and interrupts of the A10
 * user manual. */
#ifndef QT_CUBIEBOARD_H
#define QT_CUBIEBOARD_H
#include "qtest.h"

#define A10_MMC0	0x01c0f000	/* interrupt 32 */
#define A10_CCM		0x01c20000
#define A10_WDT		0x01c20c90	/* interrupt 24, shared with the RTC */
#define A10_RTC		0x01c20d00

static const struct qt_device a10_rtc = {
	.name = "rtc", .compatible = { "allwinner,sun4i-a10-rtc" },
	.regs = { { .base = A10_RTC, .size = 0x20, .widths = 4 } }, .irqs = { QT_LINE(24) },
};

static const struct qt_device a10_wdt = {
	.name = "watchdog", .compatible = { "allwinner,sun4i-a10-wdt" },
	.regs = { { .base = A10_WDT, .size = 0x10, .widths = 4 } }, .irqs = { QT_LINE(24) },
};

static const struct qt_device a10_mmc0 = {
	.name = "mmc0", .compatible = { "allwinner,sun4i-a10-mmc" },
	.regs = { { .base = A10_MMC0, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(32) },
	.attrs = { QT_U32("plat_clock_frequency", 50000000) },
};

static const struct qt_device a10_ccm = {
	.name = "ccu", .compatible = { "allwinner,sun4i-a10-ccu" },
	.regs = { { .base = A10_CCM, .size = 0x400, .widths = 4 } },
	.attrs = { QT_U32("plat_clock_frequency", 24000000) },
};

static const struct qt_board cubieboard = {
	.name = "cubieboard", .qemu = "arm", .machine = "cubieboard",
	.ram_base = 0x40000000, .ram_size = 1024 << 20,
	/* The A10's own interrupt controller, with one input per interrupt. QEMU
	 * gives its inputs to the SoC. */
	.intercept = { .path = "/machine/soc" },
};
#endif
