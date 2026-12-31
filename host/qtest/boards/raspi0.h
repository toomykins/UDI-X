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
#define RASPI0_GPIO	0x20200000
#define RASPI0_UART0	0x20201000
#define RASPI0_MBOX	0x2000b880
#define RASPI0_AUX	0x20215000
#define RASPI0_VC	0x1c000000	/* the 64 MiB of RAM that VideoCore keeps */

static const struct qt_device raspi0_pm = {
	.name = "watchdog", .compatible = { "brcm,bcm2835-pm", "brcm,bcm2835-pm-wdt" },
	.regs = { { .base = RASPI0_PM, .size = 0x114, .widths = 4 } },
};
static const struct qt_device raspi0_rng = {
	.name = "rng", .compatible = { "brcm,bcm2835-rng" },
	.regs = { { .base = RASPI0_RNG, .size = 0x10, .widths = 4 } },
};
static const struct qt_device raspi0_gpio = {
	.name = "gpio", .compatible = { "brcm,bcm2835-gpio" },
	.regs = { { .base = RASPI0_GPIO, .size = 0xb4, .widths = 4 } },
};
static const struct qt_device raspi0_uart0 = {
	.name = "uart0", .compatible = { "arm,pl011", "arm,primecell" },
	.regs = { { .base = RASPI0_UART0, .size = 0x200 } }, .irqs = { QT_LINE(0) },
	.attrs = { QT_U32("plat_clock_frequency", 48000000) },
};
/* Register set 1 is the memory in which the firmware puts the framebuffer. */
static const struct qt_device raspi0_mbox = {
	.name = "mbox", .compatible = { "brcm,bcm2835-mbox" },
	.regs = { { .base = RASPI0_MBOX, .size = 0x40, .widths = 4 }, { .base = RASPI0_VC, .size = 64 << 20 } },
	.irqs = { QT_LINE(0) },
};
/* Register set 1 holds the interrupt status and enable bits of the whole
 * auxiliary block. The clock is VideoCore's core clock. */
static const struct qt_device raspi0_uart1 = {
	.name = "uart1", .compatible = { "brcm,bcm2835-aux-uart" },
	.regs = { { .base = RASPI0_AUX + 0x40, .size = 0x40, .widths = 4 },
		  { .base = RASPI0_AUX, .size = 8, .widths = 4 } },
	.irqs = { QT_LINE(0) }, .attrs = { QT_U32("plat_clock_frequency", 250000000) },
};

static const struct qt_board raspi0 = {
	.name = "raspi0", .qemu = "arm", .machine = "raspi0",
	.ram_base = 0, .ram_size = 512 << 20, .dma_offset = 0xc0000000,
};
#endif
