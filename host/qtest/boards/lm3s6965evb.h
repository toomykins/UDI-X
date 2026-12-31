/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Stellaris LM3S6965 evaluation board (Cortex-M3), with the addresses and
 * interrupts of the LM3S6965 datasheet and the wiring of its board manual. */
#ifndef QT_LM3S6965EVB_H
#define QT_LM3S6965EVB_H
#include "qtest.h"

#define LM3S_SYSCLK	12500000u	/* after a reset in QEMU. The chip starts with about 12 MHz */
#define LM3S_WATCHDOG	0x40000000	/* 18 */
#define LM3S_GPIO_A	0x40004000
#define LM3S_GPIO_C	0x40006000
#define LM3S_GPIO_D	0x40007000
#define LM3S_SSI0	0x40008000	/* interrupt 7 */

/* Of a GPIO port. Data register accesses reach the pins that address bits 9:2
 * name, so each pin has a register of its own. */
#define LM3S_GPIO_PIN(n)	(4u << (n))
#define LM3S_GPIO_DIR		0x400
#define LM3S_GPIO_AFSEL		0x420
#define LM3S_GPIO_DEN		0x51c

/* A pin becomes a digital output with this level. */
static inline void lm3s_gpio_output(uint32_t port, unsigned pin, bool level)
{
	uint32_t bit = 1u << pin;

	qt_write(port + LM3S_GPIO_AFSEL, 4, QT_LITTLE, qt_read(port + LM3S_GPIO_AFSEL, 4, QT_LITTLE) & ~bit);
	qt_write(port + LM3S_GPIO_DIR, 4, QT_LITTLE, qt_read(port + LM3S_GPIO_DIR, 4, QT_LITTLE) | bit);
	qt_write(port + LM3S_GPIO_DEN, 4, QT_LITTLE, qt_read(port + LM3S_GPIO_DEN, 4, QT_LITTLE) | bit);
	qt_write(port + LM3S_GPIO_PIN(pin), 4, QT_LITTLE, level ? bit : 0);
}

/* What firmware does before a driver uses the SPI devices on SSI0: the selects
 * of the SD card (D0) and the display (A3) are outputs, idle, and the display
 * takes commands (C7). A3 can also be the port's own frame output. */
static inline void lm3s6965evb_pins(void)
{
	lm3s_gpio_output(LM3S_GPIO_D, 0, 1);
	lm3s_gpio_output(LM3S_GPIO_A, 3, 1);
	lm3s_gpio_output(LM3S_GPIO_C, 7, 0);
}

static const struct qt_board lm3s6965evb = {
	.name = "lm3s6965evb", .qemu = "arm", .machine = "lm3s6965evb",
	/* The core with its NVIC. Its input N is interrupt N. */
	.intercept = { .path = "/machine/unattached/device[1]" },
	.setup = lm3s6965evb_pins,
};
#endif
