/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Raspberry Pi Zero (BCM2835). Addresses are those of the "BCM2835 ARM
 * Peripherals" manual with the peripherals at 0x20000000. The interrupt
 * controller has only named inputs, which qtest does not intercept. So a case
 * intercepts its device: path /machine/soc/peripherals/NAME, output
 * "sysbus-irq", line 0. DMA addresses are bus addresses: RAM uncached at
 * 0xc0000000.
 */
#ifndef QT_RASPI0_H
#define QT_RASPI0_H
#include "qtest.h"

#define RASPI0_PM	0x20100000
#define RASPI0_RNG	0x20104000
#define RASPI0_UART0	0x20201000

static const struct qt_device raspi0_pm = {
	.name = "watchdog", .compatible = { "brcm,bcm2835-pm", "brcm,bcm2835-pm-wdt" },
	.regs = { { .base = RASPI0_PM, .size = 0x114, .widths = 4 } },
};
static const struct qt_device raspi0_rng = {
	.name = "rng", .compatible = { "brcm,bcm2835-rng" },
	.regs = { { .base = RASPI0_RNG, .size = 0x10, .widths = 4 } },
};
static const struct qt_device raspi0_uart0 = {
	.name = "uart0", .compatible = { "arm,pl011", "arm,primecell" },
	.regs = { { .base = RASPI0_UART0, .size = 0x200 } }, .irqs = { QT_LINE(0) },
	.attrs = { QT_U32("plat_clock_frequency", 48000000) },
};

static const struct qt_board raspi0 = {
	.name = "raspi0", .qemu = "arm", .machine = "raspi0",
	.ram_base = 0, .ram_size = 512 << 20, .dma_offset = 0xc0000000,
};
#endif
