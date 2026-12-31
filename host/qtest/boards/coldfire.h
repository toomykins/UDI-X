/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Boards with a ColdFire processor: MCF5208EVB and AN5206. Addresses and
 * interrupts are those of QEMU's hw/m68k/mcf5208.c, mcf5206.c and an5206.c. The
 * clocks are what QEMU's timers count (166666666 Hz divided by two, and 66 MHz).
 * Its UARTs have none.
 */
#ifndef QT_COLDFIRE_H
#define QT_COLDFIRE_H
#include "qtest.h"

#define MCF5208_CLOCK	83333333
#define MCF5206_CLOCK	66000000

static const struct qt_board mcf5208evb = {
	.name = "mcf5208evb", .qemu = "m68k", .machine = "mcf5208evb",
};
static const struct qt_board an5206 = {
	.name = "an5206", .qemu = "m68k", .machine = "an5206",
};

/* Intercept the UART's own output: path is /machine/unattached/device[N]. */
#define MCF_UART(NAME, BASE, CLOCK) {					\
	.name = (NAME), .compatible = { "fsl,mcf-uart" },		\
	.regs = { { .base = (BASE), .size = 0x40, .widths = 1 } },	\
	.irqs = { QT_LINE(0) },						\
	.attrs = { QT_U32("plat_clock_frequency", (CLOCK)) },		\
}
static const struct qt_device mcf5208_uart[] = {
	MCF_UART("uart0", 0xfc060000, MCF5208_CLOCK),
	MCF_UART("uart1", 0xfc064000, MCF5208_CLOCK),
	MCF_UART("uart2", 0xfc068000, MCF5208_CLOCK),
};
static const struct qt_device mcf5206_uart[] = {
	MCF_UART("uart1", 0x10000140, MCF5206_CLOCK),
	MCF_UART("uart2", 0x10000180, MCF5206_CLOCK),
};

/* The timers are not qdev devices, so there is no output to intercept. The host
 * polls the pending bits of the interrupt controller. */
#define MCF5208_PIT(NAME, BASE, BIT) {					\
	.name = (NAME), .compatible = { "fsl,mcf5208-pit" },		\
	.regs = { { .base = (BASE), .size = 0x4000, .widths = 2 } },	\
	.irqs = { { .kind = QT_IRQ_REGISTER, .reg = 0xfc048004,		\
		    .mask = 1u << (BIT), .order = QT_BIG } },		\
	.attrs = { QT_U32("plat_clock_frequency", MCF5208_CLOCK) },	\
}
/* The 5206's pending register has 16 bits, and QEMU takes no wider access. */
#define MCF5206_TIMER(NAME, BASE, ASSERTED) {				\
	.name = (NAME), .compatible = { "fsl,mcf5206-timer" },		\
	.regs = { { .base = (BASE), .size = 0x20, .widths = 3 } },	\
	.irqs = { QT_ASSERTED(ASSERTED) },				\
	.attrs = { QT_U32("plat_clock_frequency", MCF5206_CLOCK) },	\
}
#define MCF5206_PENDING(BIT)	(qt_read(0x1000003a, 2, QT_BIG) >> (BIT) & 1)

#define MCF5208_SDRAMC(NAME) {						\
	.name = (NAME), .compatible = { "fsl,mcf5208-sdramc" },		\
	.regs = { { .base = 0xfc0a8000, .size = 0x4000, .widths = 4 } }, \
}
#endif
