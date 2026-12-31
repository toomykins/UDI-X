/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Arm Integrator/CP. The addresses, inputs and names are those of the device
 * tree. Two interrupt controllers can be intercepted, one in each run: the
 * primary one, and the secondary one, whose output is input 26 of the primary.
 */
#ifndef QT_BOARD_INTEGRATORCP_H
#define QT_BOARD_INTEGRATORCP_H
#include "qtest.h"

#define INTEGRATOR_CORE		0x10000000u
#define INTEGRATOR_TIMER(n)	(0x13000000u + (n) * 0x100u)
#define INTEGRATOR_DEBUG	0x1a000000u
#define INTEGRATOR_CONTROL	0xcb000000u

#define INTEGRATOR_PIC	{ .path = "/machine/unattached/device[2]" }
#define INTEGRATOR_SIC	{ .path = "/machine/unattached/device[3]" }

static const struct qt_board integratorcp = {
	.name = "integratorcp", .qemu = "arm", .machine = "integratorcp", .args = QT_LIST("-audio", "none"),
	.intercept = INTEGRATOR_PIC,
};

/* The clocks are those of QEMU's model. The device tree has 25 MHz for the
 * first timer. */
#define INTEGRATOR_CP_TIMER(n, hz) { \
	.name = "timer" #n, .compatible = { "arm,integrator-cp-timer" }, \
	.regs = { { .base = INTEGRATOR_TIMER(n), .size = 0x100, .widths = 4 } }, .irqs = { QT_LINE(5 + (n)) }, \
	.attrs = { QT_U32("plat_clock_frequency", hz) }, \
}

#endif
