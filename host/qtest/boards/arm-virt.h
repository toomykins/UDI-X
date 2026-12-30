/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's generic Arm machine, with the memory map and interrupt numbers of
 * the device tree it generates (-machine virt,dumpdtb=FILE). */
#ifndef QT_ARM_VIRT_H
#define QT_ARM_VIRT_H
#include "qtest.h"

#define ARM_VIRT_UART		0x09000000	/* arm,pl011, SPI 1 */
#define ARM_VIRT_UART_CLOCK	24000000

static const struct qt_device arm_virt_uart = {
	.name = "uart", .compatible = { "arm,pl011", "arm,primecell" },
	.regs = { { .base = ARM_VIRT_UART, .size = 0x1000 } }, .irqs = { QT_LINE(1) },
	.attrs = { QT_U32("plat_clock_frequency", ARM_VIRT_UART_CLOCK) },
};

/* highmem=off keeps ECAM and the PCI window below 4 GiB. INTx uses SPI 3-6. */
static inline int arm_virt_pci_line(unsigned slot, unsigned pin)
{
	return 3 + (int)((slot + pin - 1) % 4);
}

static const struct qt_pci_host arm_virt_pci = {
	.name = "ECAM", .read = qt_ecam_read, .write = qt_ecam_write, .config = 0x3f000000,
	.mem = { .cpu = 0x10000000, .bus = 0x10000000, .size = 0x2eff0000 },
	.io = { .cpu = 0x3eff1000, .bus = 0x1000, .size = 0xf000 },
	.line = arm_virt_pci_line,
};

static const struct qt_board arm_virt = {
	.name = "arm-virt", .qemu = "arm", .machine = "virt,highmem=off,gic-version=2",
	.args = QT_LIST("-cpu", "cortex-a15"),
	.ram_base = 0x40000000, .ram_size = 64 << 20,
	/* The GIC. Its input N is shared interrupt (SPI) N. */
	.intercept = { .path = "/machine/unattached/device[1]" },
	.pci = &arm_virt_pci,
};
#endif
