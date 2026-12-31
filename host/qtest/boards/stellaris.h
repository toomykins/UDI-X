/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Both Stellaris boards of QEMU and what their microcontrollers have in common.
 * The addresses and interrupts are those of the LM3S6965 data sheet, and the
 * LM3S811 has the same where it has the part.
 */
#ifndef QT_STELLARIS_H
#define QT_STELLARIS_H
#include "boards/lm3s6965evb.h"

#define LM3S_GPIO_E	0x40024000	/* interrupt 4 */
#define LM3S_GPIO_F	0x40025000	/* interrupt 30 */
#define LM3S_I2C0	0x40020000	/* interrupt 8 */
#define LM3S_TIMER(n)	(0x40030000 + 0x1000 * (n))	/* interrupts 19, 21, 23, 35 */
#define LM3S_ADC	0x40038000	/* interrupts 14 to 17 */
#define LM3S_SYSCTL	0x400fe000	/* interrupt 28 */

static const struct qt_board __attribute__((unused)) lm3s811evb = {
	.name = "lm3s811evb", .qemu = "arm", .machine = "lm3s811evb",
	.intercept = { .path = "/machine/unattached/device[1]" },
};
#endif
