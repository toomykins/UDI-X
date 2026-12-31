/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Boards with a Nuvoton NPCM7xx BMC. Addresses and interrupts are those of the
 * chips' device trees, and what QEMU's "info mtree" shows. The NPCM730 of the
 * GSJ has the devices below in the same places as the NPCM750. */
#ifndef QT_NPCM7XX_H
#define QT_NPCM7XX_H
#include "qtest.h"

#define NPCM_EMC1	0xf0825000	/* SPI 16 transmit, 15 receive */
#define NPCM_EMC2	0xf0826000	/* SPI 115 transmit, 114 receive */

/* QEMU has no PHY behind the EMCs. */
static const struct qt_device npcm_emc1 = {
	.name = "emc1", .compatible = { "nuvoton,npcm750-emc" },
	.regs = { { .base = NPCM_EMC1, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(16), QT_LINE(15) },
	.attrs = { QT_U32("emc_fixed_link_mbps", 100) },
};
static const struct qt_device npcm_emc2 = {
	.name = "emc2", .compatible = { "nuvoton,npcm750-emc" },
	.regs = { { .base = NPCM_EMC2, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(115), QT_LINE(114) },
	.attrs = { QT_U32("emc_fixed_link_mbps", 100) },
};

static const struct qt_board npcm750_evb = {
	.name = "npcm750-evb", .qemu = "arm", .machine = "npcm750-evb",
	.ram_base = 0, .ram_size = 512 << 20, .intercept = { .path = "/machine/soc/a9mpcore/gic" },
};
static const struct qt_board quanta_gsj = {
	.name = "quanta-gsj", .qemu = "arm", .machine = "quanta-gsj",
	.ram_base = 0, .ram_size = 512 << 20, .intercept = { .path = "/machine/soc/a9mpcore/gic" },
};
#endif
