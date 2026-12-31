/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Raspberry Pi 2 (BCM2836). The peripherals are those of the BCM2835 at
 * 0x3f000000, and raspi0.h says how to intercept their interrupts.
 */
#ifndef QT_RASPI2B_H
#define QT_RASPI2B_H
#include "qtest.h"

#define RASPI2B_GPIO	0x3f200000
#define RASPI2B_MBOX	0x3f00b880
#define RASPI2B_AUX	0x3f215000
#define RASPI2B_VC	0x3c000000	/* VideoCore's RAM, below the peripherals */

static const struct qt_device raspi2b_gpio = {
	.name = "gpio", .compatible = { "brcm,bcm2835-gpio" },
	.regs = { { .base = RASPI2B_GPIO, .size = 0xb4, .widths = 4 } },
};
static const struct qt_device raspi2b_mbox = {
	.name = "mbox", .compatible = { "brcm,bcm2835-mbox" },
	.regs = { { .base = RASPI2B_MBOX, .size = 0x40, .widths = 4 }, { .base = RASPI2B_VC, .size = 48 << 20 } },
	.irqs = { QT_LINE(0) },
};
static const struct qt_device raspi2b_uart1 = {
	.name = "uart1", .compatible = { "brcm,bcm2835-aux-uart" },
	.regs = { { .base = RASPI2B_AUX + 0x40, .size = 0x40, .widths = 4 },
		  { .base = RASPI2B_AUX, .size = 8, .widths = 4 } },
	.irqs = { QT_LINE(0) }, .attrs = { QT_U32("plat_clock_frequency", 250000000) },
};

static const struct qt_board raspi2b = {
	.name = "raspi2b", .qemu = "arm", .machine = "raspi2b",
	.ram_base = 0, .ram_size = 1024 << 20, .dma_offset = 0xc0000000,
};
#endif
