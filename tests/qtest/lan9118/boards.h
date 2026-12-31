/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The boards with a LAN9118. Addresses and interrupts are those of the boards'
 * manuals and device trees. No driver needs DMA, so no RAM is shared. */
#include "qtest.h"

/* The interrupt output of all but the smdkc210 goes straight to an input that
 * is active high, which the device trees say with smsc,irq-active-high. */
#define LAN9118(base_, line, bus, ...) {						\
	.name = "ethernet", .compatible = { __VA_ARGS__ },				\
	.regs = { { .base = (base_), .size = 0x10000, .widths = (bus) } },		\
	.irqs = { QT_LINE(line) }, .attrs = { QT_U32("plat_reg_io_width", (bus)),	\
		QT_BOOL("lan9118_irq_active_high", true), QT_BOOL("lan9118_irq_push_pull", true) } }

static const struct qt_device
	vexpress_a9_eth = LAN9118(0x4e000000, 15, 4, "smsc,lan9118", "smsc,lan9115"),
	vexpress_a15_eth = LAN9118(0x1a000000, 15, 4, "smsc,lan9118", "smsc,lan9115"),
	realview_eth = LAN9118(0x4e000000, 28, 4, "smsc,lan9118", "smsc,lan9115"),
	kzm_eth = LAN9118(0xb6000000, 52, 4, "smsc,lan9118", "smsc,lan9115"),
	mps2_eth = LAN9118(0x40200000, 13, 4, "smsc,lan9220", "smsc,lan9115"),
	an500_eth = LAN9118(0xa0000000, 13, 4, "smsc,lan9220", "smsc,lan9115"),
	an511_eth = LAN9118(0x40200000, 47, 4, "smsc,lan9220", "smsc,lan9115");

/* Behind a 16-bit bus. The interrupt is input 1 of the combiner's group 37
 * and active low, so the chip keeps its defaults, as does the driver without
 * attributes. */
static const struct qt_device smdkc210_eth = {
	.name = "ethernet", .compatible = { "smsc,lan9215", "smsc,lan9115" },
	.regs = { { .base = 0x05000000, .size = 0x10000, .widths = 2 } },
	.irqs = { QT_LINE(37 * 8 + 1) },
};
/* The same with 32-bit accesses, which such a bus would split. */
static const struct qt_device smdkc210_eth32 = {
	.name = "ethernet", .compatible = { "smsc,lan9215", "smsc,lan9115" },
	.regs = { { .base = 0x05000000, .size = 0x10000, .widths = 4 } },
	.irqs = { QT_LINE(37 * 8 + 1) }, .attrs = { QT_U32("plat_reg_io_width", 4) },
};

#define BOARD(var, machine_, path_)							\
	static const struct qt_board var = {						\
		.name = (machine_), .qemu = "arm", .machine = (machine_),		\
		.args = QT_LIST("-audio", "none"), .intercept = { .path = (path_) } }

BOARD(vexpress_a9, "vexpress-a9", "/machine/unattached/device[1]/gic");
BOARD(vexpress_a15, "vexpress-a15", "/machine/unattached/device[1]/gic");
BOARD(realview_pb_a8, "realview-pb-a8", "/machine/unattached/device[2]/gic");
BOARD(realview_pbx_a9, "realview-pbx-a9", "/machine/unattached/device[2]/gic");
BOARD(kzm, "kzm", "/machine/soc/avic");
BOARD(smdkc210, "smdkc210", "/machine/soc/int-combiner");
BOARD(mps2_an385, "mps2-an385", "/machine/armv7m");
BOARD(mps2_an386, "mps2-an386", "/machine/armv7m");
BOARD(mps2_an500, "mps2-an500", "/machine/armv7m");
BOARD(mps2_an511, "mps2-an511", "/machine/armv7m");
