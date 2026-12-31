/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The PL181 of two Arm boards, for tests/qtest/pl181 and pl181-slot. */
#ifndef PL181_BOARDS_H
#define PL181_BOARDS_H
#include "qtest.h"

/* Registers, from the PL180 manual (ARM DDI 0172). */
#define POWER	0x00
#define CLOCK	0x04
#define STATUS	0x34
#define MASK0	0x3c
#define MASK1	0x40
#define ID0	0xfe0

/* Versatile/PB: two controllers, MCLK 24 MHz. Their interrupts are inputs 22
 * and 1, 23 and 2 of the secondary controller. The driver uses the first. */
#define PL181(n, id, address, line, second) { \
	.name = (n), .compatible = { (id), "arm,primecell" }, \
	.regs = { { .base = (address), .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(line), QT_LINE(second) }, \
	.attrs = { QT_U32("plat_clock_frequency", 24000000) } }
static const struct qt_device mmc0 = PL181("mmc0", "arm,pl180", 0x10005000, 22, 1);
static const struct qt_device mmc1 = PL181("mmc1", "arm,pl181", 0x1000b000, 23, 2);
static const struct qt_board versatilepb = {
	.name = "versatilepb", .qemu = "arm", .machine = "versatilepb", .args = QT_LIST("-audio", "none"),
	.intercept = { .path = "/machine/unattached/device[3]" },
};

/* Versatile Express with a Cortex-A9: shared interrupts 9 and 10 of the GIC. */
static const struct qt_device v2m_mmc = PL181("mmc0", "arm,pl180", 0x10005000, 9, 10);
static const struct qt_board vexpress_a9 = {
	.name = "vexpress-a9", .qemu = "arm", .machine = "vexpress-a9", .args = QT_LIST("-audio", "none"),
	.intercept = { .path = "/machine/unattached/device[1]/gic" },
};

static uint32_t reg(unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[0]->regs[0].base + offset, 4, QT_LITTLE);
}
#endif
