/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* SiFive's HiFive1 (FE310), with the addresses and interrupts of the FE310-G000
 * manual. */
#ifndef QT_SIFIVE_E_H
#define QT_SIFIVE_E_H
#include "qtest.h"

#define FE310_AON	0x10000000	/* interrupt 1: the watchdog */
#define FE310_PRCI	0x10008000
#define FE310_GPIO	0x10012000	/* interrupts 8 to 39 */
#define FE310_UART0	0x10013000	/* interrupt 3 */
#define FE310_UART1	0x10023000	/* interrupt 4 */

/* tlclk after a reset, from the ring oscillator, is about this. */
#define FE310_TLCLK	16000000

#define FE310_UART_DEVICE(n, irq) { \
	.name = "uart" #n, .compatible = { "sifive,fe310-g000-uart", "sifive,uart0" }, \
	.regs = { { .base = FE310_UART##n, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(irq) }, \
	.attrs = { QT_U32("plat_clock_frequency", FE310_TLCLK) }, \
}
static const struct qt_device fe310_uart0 = FE310_UART_DEVICE(0, 3);
static const struct qt_device fe310_uart1 = FE310_UART_DEVICE(1, 4);

/* The name differs from the FU540's, whose pins are fewer and have no second
 * function. */
static const struct qt_device fe310_gpio = {
	.name = "gpio-e", .compatible = { "sifive,fe310-g000-gpio", "sifive,gpio0" },
	.regs = { { .base = FE310_GPIO, .size = 0x1000, .widths = 4 } }, .attrs = { QT_U32("plat_ngpios", 32) },
};

/* The watchdog counts at 32768 Hz. */
static const struct qt_device fe310_aon = {
	.name = "aon", .compatible = { "sifive,aon0" },
	.regs = { { .base = FE310_AON, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(1) },
};

/* The crystal, and the ring oscillator's rate by the manual */
static const struct qt_device fe310_prci = {
	.name = "prci", .compatible = { "sifive,fe310-g000-prci" }, .regs = { { .base = FE310_PRCI, .size = 0x1000, .widths = 4 } },
	.attrs = { QT_U32("plat_clock_frequency", 16000000), QT_U32("prci_hfrosc_hz", 72000000) },
};

/* Its 16 KiB of RAM are too small for the host's DMA memory. No device does DMA. */
static const struct qt_board sifive_e = {
	.name = "sifive_e", .qemu = "riscv64", .machine = "sifive_e",
	.intercept = { .path = "/machine/unattached/device[0]" },
};
#endif
