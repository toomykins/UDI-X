/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * BBC micro:bit (nRF51822). Addresses are those of the nRF51 Series Reference
 * Manual 3.0 and of QEMU's hw/arm/nrf51_soc.c, and an interrupt's number follows
 * from its device's address. The names are those of Zephyr's nrf51822.dtsi. The
 * pins are the board's. Line N of the intercepted device is position N of the
 * vector table: the container around the NVIC, as in stm32.h.
 *
 * The two-wire interface has interrupt 3 on the chip. The board's model of it,
 * microbit.i2c, connects none, and the driver needs none.
 */
#ifndef QT_MICROBIT_H
#define QT_MICROBIT_H
#include "qtest.h"

#define NRF51_FLASH	0x00000000u
#define NRF51_FICR	0x10000000u
#define NRF51_UICR	0x10001000u
#define NRF51_UART	0x40002000u
#define NRF51_TWI	0x40003000u
#define NRF51_TIMER0	0x40008000u
#define NRF51_TIMER1	0x40009000u
#define NRF51_TIMER2	0x4000a000u
#define NRF51_RNG	0x4000d000u
#define NRF51_NVMC	0x4001e000u
#define NRF51_GPIO	0x50000000u

/* .regs with one register set, and .irqs */
#define NRF51_REGS(address)	{ { .base = (address), .size = 0x1000, .widths = 4 } }
#define NRF51_IRQ(address)	{ QT_LINE((address) >> 12 & 0x1f) }

static const struct qt_device microbit_uart = {
	.name = "uart", .compatible = { "nordic,nrf-uart" },
	.regs = NRF51_REGS(NRF51_UART), .irqs = NRF51_IRQ(NRF51_UART),
	.attrs = { QT_U32("nrf51_pin_txd", 24), QT_U32("nrf51_pin_rxd", 25) },
};
static const struct qt_device microbit_gpio = {
	.name = "gpio", .compatible = { "nordic,nrf-gpio" }, .regs = NRF51_REGS(NRF51_GPIO),
	.attrs = { QT_U32("plat_ngpios", 32) },
};
#define NRF51_TIMER(id, address) {						\
	.name = id, .compatible = { "nordic,nrf-timer" },			\
	.regs = NRF51_REGS(address), .irqs = NRF51_IRQ(address),		\
	.attrs = { QT_U32("plat_clock_frequency", 16000000) } }
static const struct qt_device microbit_timer[] = {
	NRF51_TIMER("timer0", NRF51_TIMER0), NRF51_TIMER("timer1", NRF51_TIMER1), NRF51_TIMER("timer2", NRF51_TIMER2),
};
static const struct qt_device microbit_rng = {
	.name = "rng", .compatible = { "nordic,nrf-rng" }, .regs = NRF51_REGS(NRF51_RNG), .irqs = NRF51_IRQ(NRF51_RNG),
};
static const struct qt_device microbit_twi = {
	.name = "i2c", .compatible = { "nordic,nrf-twi" }, .regs = NRF51_REGS(NRF51_TWI),
	.attrs = { QT_U32("plat_clock_frequency", 100000), QT_U32("nrf51_pin_scl", 0), QT_U32("nrf51_pin_sda", 30) },
};
/* The controller, the factory's and the user's information registers, and the
 * code flash itself */
static const struct qt_device microbit_flash = {
	.name = "flash", .compatible = { "nordic,nrf51-flash-controller" },
	.regs = {
		{ .base = NRF51_NVMC, .size = 0x1000, .widths = 4 }, { .base = NRF51_FICR, .size = 0x100, .widths = 4 },
		{ .base = NRF51_UICR, .size = 0x100, .widths = 4 }, { .base = NRF51_FLASH, .size = 0x40000, .widths = 4 },
	},
};

static const struct qt_board microbit = {
	.name = "microbit", .qemu = "arm", .machine = "microbit", .intercept = { .path = "/machine/nrf51/armv6m" },
};
#endif
