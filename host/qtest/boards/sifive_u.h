/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* SiFive's HiFive Unleashed (FU540-C000), with the addresses and interrupts of
 * the FU540-C000 manual and of the board's device tree. */
#ifndef QT_SIFIVE_U_H
#define QT_SIFIVE_U_H
#include "qtest.h"

#define FU540_PDMA	0x03000000	/* interrupts 23 to 30: done and error of 4 channels */
#define FU540_L2LIM	0x08000000	/* the second-level cache as memory */
#define FU540_PRCI	0x10000000
#define FU540_UART0	0x10010000	/* interrupt 4 */
#define FU540_UART1	0x10011000	/* interrupt 5 */
#define FU540_PWM0	0x10020000	/* interrupts 42 to 45 */
#define FU540_PWM1	0x10021000	/* interrupts 46 to 49 */
#define FU540_QSPI0	0x10040000	/* interrupt 51 */
#define FU540_QSPI2	0x10050000	/* interrupt 6 */
#define FU540_GPIO	0x10060000	/* interrupts 7 to 22 */
#define FU540_OTP	0x10070000

/* What QEMU says of its clocks: the crystal, and a tlclk of 500 MHz. */
#define FU540_HFCLK	33333333
#define FU540_TLCLK	500000000

#define FU540_UART_DEVICE(n, irq) { \
	.name = "uart" #n, .compatible = { "sifive,fu540-c000-uart", "sifive,uart0" }, \
	.regs = { { .base = FU540_UART##n, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(irq) }, \
	.attrs = { QT_U32("plat_clock_frequency", FU540_TLCLK) }, \
}
static const struct qt_device fu540_uart0 = FU540_UART_DEVICE(0, 4);
static const struct qt_device fu540_uart1 = FU540_UART_DEVICE(1, 5);

static const struct qt_device fu540_gpio = {
	.name = "gpio", .compatible = { "sifive,fu540-c000-gpio", "sifive,gpio0" },
	.regs = { { .base = FU540_GPIO, .size = 0x1000, .widths = 4 } },
};

#define FU540_SPI_DEVICE(n, irq, device, hz) { \
	.name = "spi", .compatible = { "sifive,fu540-c000-spi", "sifive,spi0" }, \
	.regs = { { .base = FU540_QSPI##n, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(irq) }, \
	.attrs = { QT_U32("plat_clock_frequency", FU540_TLCLK), QT_STRING("spi_cs0_compatible", device), \
		   QT_U32("spi_cs0_max_hz", hz) }, \
}
static const struct qt_device fu540_qspi0 = FU540_SPI_DEVICE(0, 51, "jedec,spi-nor", 50000000);
static const struct qt_device fu540_qspi2 = FU540_SPI_DEVICE(2, 6, "mmc-spi-slot", 20000000);

#define FU540_PWM_DEVICE(n, irq) { \
	.name = "pwm" #n, .compatible = { "sifive,fu540-c000-pwm", "sifive,pwm0" }, \
	.regs = { { .base = FU540_PWM##n, .size = 0x1000, .widths = 4 } }, \
	.irqs = { QT_LINE(irq), QT_LINE(irq + 1), QT_LINE(irq + 2), QT_LINE(irq + 3) }, \
	.attrs = { QT_U32("plat_clock_frequency", FU540_TLCLK) }, \
}
static const struct qt_device fu540_pwm0 = FU540_PWM_DEVICE(0, 42);
static const struct qt_device fu540_pwm1 = FU540_PWM_DEVICE(1, 46);

static const struct qt_device fu540_prci = {
	.name = "prci", .compatible = { "sifive,fu540-c000-prci" }, .regs = { { .base = FU540_PRCI, .size = 0x1000, .widths = 4 } },
	.attrs = { QT_U32("plat_clock_frequency", FU540_HFCLK) },
};

static const struct qt_device fu540_otp = {
	.name = "otp", .compatible = { "sifive,fu540-c000-otp" }, .regs = { { .base = FU540_OTP, .size = 0x1000, .widths = 4 } },
};

static const struct qt_board sifive_u = {
	.name = "sifive_u", .qemu = "riscv64", .machine = "sifive_u",
	.ram_base = 0x80000000, .ram_size = 128 << 20,
	/* The PLIC. Its input N is interrupt N. */
	.intercept = { .path = "/machine/unattached/device[0]" },
};
#endif
