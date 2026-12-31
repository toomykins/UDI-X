/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The boards with a Cadence GEM. Addresses and interrupts are those of the
 * SoCs' manuals and device trees. */
#include "qtest.h"

/* reg is what follows "ethernet@" in the device tree. The clock is that of the
 * register interface as the boards set it. */
#define GEM(label, node, line, hz, ...) {						\
	.name = (label), .compatible = { __VA_ARGS__ },					\
	.regs = { { .base = (node), .size = 0x1000, .widths = 4 } },			\
	.irqs = { QT_LINE(line) }, .attrs = { QT_U32("plat_clock_frequency", (hz)) } }

static const struct qt_device
	zynq_gem0 = GEM("gem0", 0xe000b000, 22, 111111115, "xlnx,zynq-gem", "cdns,gem"),
	zynq_gem1 = GEM("gem1", 0xe000c000, 45, 111111115, "cdns,zynq-gem", "cdns,gem"),
	zynqmp_gem0 = GEM("gem0", 0xff0b0000, 57, 125000000, "xlnx,zynqmp-gem", "cdns,gem"),
	zynqmp_gem1 = GEM("gem1", 0xff0c0000, 59, 125000000, "xlnx,zynqmp-gem", "cdns,gem"),
	zynqmp_gem2 = GEM("gem2", 0xff0d0000, 61, 125000000, "xlnx,zynqmp-gem", "cdns,gem"),
	zynqmp_gem3 = GEM("gem3", 0xff0e0000, 63, 125000000, "xlnx,zynqmp-gem", "cdns,gem"),
	/* QEMU's own device tree calls them cdns,zynqmp-gem. */
	versal_gem0 = GEM("gem0", 0xff0c0000, 56, 125000000, "xlnx,versal-gem", "cdns,gem"),
	versal_gem1 = GEM("gem1", 0xff0d0000, 58, 125000000, "cdns,zynqmp-gem", "cdns,gem"),
	fu540_gem = GEM("gem", 0x10090000, 53, 125125000, "sifive,fu540-c000-gem"),
	mpfs_gem0 = GEM("gem0", 0x20110000, 64, 150000000, "microchip,mpfs-macb", "cdns,macb"),
	mpfs_gem1 = GEM("gem1", 0x20112000, 70, 150000000, "microchip,mpfs-macb", "cdns,macb");

static const struct qt_board zynq = {
	.name = "xilinx-zynq-a9", .qemu = "arm", .machine = "xilinx-zynq-a9",
	.ram_base = 0, .ram_size = 128 << 20,
	.intercept = { .path = "/machine/unattached/device[3]/gic" },
};

/* The 64-bit QEMU has the same board. */
static const struct qt_board zynq_a64 = {
	.name = "xilinx-zynq-a9", .qemu = "aarch64", .machine = "xilinx-zynq-a9",
	.ram_base = 0, .ram_size = 128 << 20,
	.intercept = { .path = "/machine/unattached/device[3]/gic" },
};

static const struct qt_board zcu102 = {
	.name = "xlnx-zcu102", .qemu = "aarch64", .machine = "xlnx-zcu102",
	.args = QT_LIST("-audio", "none"),
	.ram_base = 0, .ram_size = 128 << 20,
	.intercept = { .path = "/machine/soc/gic" },
};

static const struct qt_board versal = {
	.name = "xlnx-versal-virt", .qemu = "aarch64", .machine = "xlnx-versal-virt",
	.ram_base = 0, .ram_size = 128 << 20,
	.intercept = { .path = "/machine/xlnx-versal/apu-gic" },
};

static const struct qt_board sifive_u = {
	.name = "sifive_u", .qemu = "riscv64", .machine = "sifive_u",
	.ram_base = 0x80000000, .ram_size = 128 << 20,
	.intercept = { .path = "/machine/unattached/device[0]" },	/* the PLIC */
};

static const struct qt_board sifive_u32 = {
	.name = "sifive_u", .qemu = "riscv32", .machine = "sifive_u",
	.ram_base = 0x80000000, .ram_size = 128 << 20,
	.intercept = { .path = "/machine/unattached/device[0]" },
};

/* It does not start with less memory. */
static const struct qt_board icicle = {
	.name = "microchip-icicle-kit", .qemu = "riscv64", .machine = "microchip-icicle-kit",
	.ram_base = 0x80000000, .ram_size = 1537u << 20,
	.intercept = { .path = "/machine/unattached/device[8]" },	/* the PLIC */
};
