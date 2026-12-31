/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * A Fuloong 2E (little-endian MIPS, Loongson 2E) with the Bonito host bridge
 * and the VIA VT82C686B south bridge in slot 5. As on the AmigaOne, firmware
 * would write the Interrupt Line registers of the south bridge's functions:
 * here it is ISA interrupt 10, input 2 of the second interrupt controller.
 */
#ifndef QT_FULOONG2E_H
#define QT_FULOONG2E_H
#include "qtest.h"

/* Configuration space is a window of 64 KiB, and the upper half of the address
 * is in PCIMAP_CFG. Each slot is one address bit, from bit 11 on. The model
 * stops QEMU if none is set. */
static uint64_t bonito_config(const struct qt_pci_host *h, unsigned bdf, unsigned off)
{
	uint32_t address = 1u << (11 + (bdf >> 3 & 31)) | (bdf & 7) << 8 | off;

	qt_write(0x1fe00118, 4, QT_LITTLE, address >> 16);
	return h->config + (address & 0xffff);
}

static uint32_t bonito_read(const struct qt_pci_host *h, unsigned bdf, unsigned off, unsigned width)
{
	if (bdf >> 3 > 20)
		return 0xffffffff >> (32 - 8 * width);
	return (uint32_t)qt_read(bonito_config(h, bdf, off), width, QT_LITTLE);
}

static void bonito_write(const struct qt_pci_host *h, unsigned bdf, unsigned off, unsigned width, uint32_t v)
{
	if (bdf >> 3 <= 20)
		qt_write(bonito_config(h, bdf, off), width, QT_LITTLE, v);
}

static void fuloong2e_setup(void)
{
	qt_pci_write(5 << 3 | 2, 0x3c, 1, 10);
	qt_pci_write(5 << 3 | 3, 0x3c, 1, 10);
	qt_pci_write(5 << 3 | 5, 0x3c, 1, 10);
}
static int fuloong2e_line(unsigned slot, unsigned pin) { return slot == 5 && pin >= 3 ? 2 : -1; }

static const struct qt_pci_host fuloong2e_pci = {
	.name = "Bonito", .read = bonito_read, .write = bonito_write, .config = 0x1fe80000,
	.mem = { .cpu = 0x20000000, .bus = 0x20000000, .size = 0x40000000 },
	.io = { .cpu = 0x1fd01000, .bus = 0x1000, .size = 0xf000 }, .line = fuloong2e_line,
};

static const struct qt_board fuloong2e = {
	.name = "fuloong2e", .qemu = "mips64el", .machine = "fuloong2e", .ram_size = 256 << 20, .pci = &fuloong2e_pci,
	.setup = fuloong2e_setup, .intercept = { .path = "/machine/unattached/device[12]" },
};
#endif
