/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* A PC (i440FX) without its firmware. It is here to test the host with x86
 * ports: PC devices have better tests in the minikernel. */
#ifndef QT_PC_H
#define QT_PC_H
#include "qtest.h"

static const struct qt_pci_host pc_pci = {
	.name = "PC configuration ports", .read = qt_port_pair_read, .write = qt_port_pair_write, .config = 0xcf8,
	.data = 0xcfc, .mem = { .cpu = 0xe0000000, .bus = 0xe0000000, .size = 0x10000000 },
	.io = { .cpu = 0xc000, .bus = 0xc000, .size = 0x4000 }, .io_ports = true,
};

static const struct qt_board pc = {
	.name = "pc", .qemu = "x86_64", .machine = "pc", .ram_size = 64 << 20, .pci = &pc_pci,
};
#endif
