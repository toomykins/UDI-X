/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The part of lowRISC's OpenTitan that QEMU has, with the addresses and
 * interrupts of its version, which is an early one. */
#ifndef QT_OPENTITAN_H
#define QT_OPENTITAN_H
#include "qtest.h"

#define OPENTITAN_UART		0x40000000	/* interrupts 1 to 8 */
#define OPENTITAN_TIMER		0x40100000
#define OPENTITAN_SPI0		0x40300000	/* interrupts 131 and 132 */
#define OPENTITAN_SPI1		0x40310000	/* 133 and 134 */

#define OPENTITAN_UART_CLOCK	24000000	/* the peripheral clock */
#define OPENTITAN_SPI0_CLOCK	96000000
#define OPENTITAN_SPI1_CLOCK	48000000

/* The interrupts of the UART are tx_watermark, rx_watermark, tx_empty and
 * rx_overflow. The model has no more. */
static const struct qt_device opentitan_uart = {
	.name = "uart", .compatible = { "lowrisc,opentitan-uart" },
	.regs = { { .base = OPENTITAN_UART, .size = 0x400, .widths = 4 } },
	.irqs = { QT_LINE(1), QT_LINE(2), QT_LINE(3), QT_LINE(4) },
	.attrs = { QT_U32("plat_clock_frequency", OPENTITAN_UART_CLOCK) },
};

/* The interrupts of an SPI host are error and spi_event. */
#define OPENTITAN_SPI_DEVICE(n, irq) { \
	.name = "spi" #n, .compatible = { "lowrisc,opentitan-spi" }, \
	.regs = { { .base = OPENTITAN_SPI##n, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(irq), QT_LINE(irq + 1) }, \
	.attrs = { QT_U32("plat_clock_frequency", OPENTITAN_SPI##n##_CLOCK) }, \
}
static const struct qt_device opentitan_spi0 = OPENTITAN_SPI_DEVICE(0, 131);
static const struct qt_device opentitan_spi1 = OPENTITAN_SPI_DEVICE(1, 133);

/* The model counts at a rate of its own, 10 kHz unless a -global says otherwise,
 * whatever the prescaler is. This description is for the default. The interrupt
 * goes to the PLIC and to the CPU, so a case looks at the timer's own line. */
static const struct qt_device opentitan_timer = {
	.name = "timer", .compatible = { "lowrisc,rv-timer" }, .regs = { { .base = OPENTITAN_TIMER, .size = 0x400, .widths = 4 } },
	.irqs = { QT_LINE(0) }, .attrs = { QT_U32("plat_clock_frequency", 10000) },
};

/* Its 128 KiB of RAM are too small for the host's DMA memory. No device does DMA. */
static const struct qt_board opentitan = {
	.name = "opentitan", .qemu = "riscv32", .machine = "opentitan", .intercept = { .path = "/machine/soc/plic" },
};
#endif
