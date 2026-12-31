/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * An AmigaOne (big-endian PowerPC) with its Articia S host bridge and the VIA
 * VT82C686B south bridge in slot 7. The functions of the south bridge take
 * their interrupt from the Interrupt Line register, not from a pin. Firmware
 * would choose one: here it is ISA interrupt 10 for the two USB controllers
 * and the sound, which is input 2 of the second interrupt controller.
 */
#ifndef QT_AMIGAONE_H
#define QT_AMIGAONE_H
#include "qtest.h"

static void amigaone_setup(void)
{
	qt_pci_write(7 << 3 | 2, 0x3c, 1, 10);
	qt_pci_write(7 << 3 | 3, 0x3c, 1, 10);
	qt_pci_write(7 << 3 | 5, 0x3c, 1, 10);
}
static int amigaone_line(unsigned slot, unsigned pin) { return slot == 7 && pin >= 3 ? 2 : -1; }

/* For a test that needs the machine a little different. */
#define AMIGAONE_PCI(irq_line) { \
	.name = "Articia S", .read = qt_pair_read, .write = qt_pair_write, .config = 0xfec00cf8, .data = 0xfee00cfc, \
	.mem = { .cpu = 0x80000000, .bus = 0x80000000, .size = 0x40000000 }, \
	.io = { .cpu = 0xfe001000, .bus = 0x1000, .size = 0xf000 }, .line = irq_line }
#define AMIGAONE(host_bridge) { \
	.name = "amigaone", .qemu = "ppc", .machine = "amigaone", .ram_size = 64 << 20, .pci = &host_bridge, \
	.setup = amigaone_setup, .intercept = { .path = "/machine/unattached/device[7]" } }

static const struct qt_pci_host amigaone_pci = AMIGAONE_PCI(amigaone_line);
static const struct qt_board amigaone = AMIGAONE(amigaone_pci);
#endif
