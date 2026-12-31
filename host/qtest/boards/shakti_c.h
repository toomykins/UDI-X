/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The SHAKTI C class SoC of IIT Madras. QEMU's model of the UART has no
 * interrupt, and no device does DMA. */
#ifndef QT_SHAKTI_C_H
#define QT_SHAKTI_C_H
#include "qtest.h"

#define SHAKTI_UART		0x11300
#define SHAKTI_CLOCK		50000000

static const struct qt_device shakti_uart = {
	.name = "uart", .compatible = { "shakti,uart0" },
	.regs = { { .base = SHAKTI_UART, .size = 0x100, .widths = 1 | 2 | 4 } },
	.attrs = { QT_U32("plat_clock_frequency", SHAKTI_CLOCK) },
};

static const struct qt_board shakti_c = { .name = "shakti_c", .qemu = "riscv64", .machine = "shakti_c" };
#endif
