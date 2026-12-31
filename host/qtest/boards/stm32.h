/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Boards with an STM32: Netduino Plus 2 (STM32F405), Netduino 2 (STM32F205) and
 * STM32VLDISCOVERY (STM32F100). Addresses and interrupts are those of QEMU's
 * hw/arm/stm32f*_soc.c, and for the F405 also of the reference manual RM0090. The
 * clocks are plausible ones for the bus of the device, which QEMU ignores and the
 * driver only computes with. Line N of the intercepted device is
 * position N of the vector table. It is the container that QEMU puts around the
 * NVIC: the NVIC has handed its inputs to that, and qtest finds none on itself.
 */
#ifndef QT_STM32_H
#define QT_STM32_H
#include "qtest.h"

#define STM32_USART(NAME, BASE, IRQ, CLOCK) {				\
	.name = (NAME), .compatible = { "st,stm32-uart" },		\
	.regs = { { .base = (BASE), .size = 0x400, .widths = 4 } },	\
	.irqs = { QT_LINE(IRQ) },					\
	.attrs = { QT_U32("plat_clock_frequency", (CLOCK)) },		\
}

/* USART1 to 3, UART4 and 5, USART6, UART7 of QEMU's STM32F405. The real one
 * ends with USART6. */
static const struct qt_device stm32f405_usart[] = {
	STM32_USART("usart1", 0x40011000, 37, 84000000),
	STM32_USART("usart2", 0x40004400, 38, 42000000),
	STM32_USART("usart3", 0x40004800, 39, 42000000),
	STM32_USART("uart4", 0x40004c00, 52, 42000000),
	STM32_USART("uart5", 0x40005000, 53, 42000000),
	STM32_USART("usart6", 0x40011400, 71, 84000000),
	STM32_USART("uart7", 0x40007800, 82, 42000000),
};
static const struct qt_device stm32f205_usart[] = {
	STM32_USART("usart1", 0x40011000, 37, 60000000),
	STM32_USART("usart2", 0x40004400, 38, 30000000),
	STM32_USART("usart3", 0x40004800, 39, 30000000),
	STM32_USART("uart4", 0x40004c00, 52, 30000000),
	STM32_USART("uart5", 0x40005000, 53, 30000000),
	STM32_USART("usart6", 0x40011400, 71, 60000000),
};
static const struct qt_device stm32f100_usart[] = {
	STM32_USART("usart1", 0x40013800, 37, 24000000),
	STM32_USART("usart2", 0x40004400, 38, 24000000),
	STM32_USART("usart3", 0x40004800, 39, 24000000),
};

static const struct qt_board netduinoplus2 = {
	.name = "netduinoplus2", .qemu = "arm", .machine = "netduinoplus2",
	.intercept = { .path = "/machine/unattached/device[0]/armv7m" },
};
static const struct qt_board netduino2 = {
	.name = "netduino2", .qemu = "arm", .machine = "netduino2",
	.intercept = { .path = "/machine/unattached/device[0]/armv7m" },
};
static const struct qt_board stm32vldiscovery = {
	.name = "stm32vldiscovery", .qemu = "arm", .machine = "stm32vldiscovery",
	.intercept = { .path = "/machine/unattached/device[0]/armv7m" },
};
#endif
