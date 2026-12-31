/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The boards of QEMU 8.2.2 with an NCR 53C9x, and what their firmware or
 * kernel does before a SCSI driver starts: a page table for the DMA engine.
 * Bus addresses differ from RAM addresses everywhere, so that a driver that
 * mixes them up fails.
 */
#ifndef ESP_BOARDS_H
#define ESP_BOARDS_H
#include "qtest.h"

#define TABLE		0x00100000		/* the page table in RAM */
#define ARENA		0x01000000		/* DMA memory: 16 MiB */
#define PAGES		4096u

/* ---- Sun sun4m ----------------------------------------------------------- */

/* The IOMMU maps the last 16 MiB of the 32-bit bus. */
#define SUN_BUS		0xff000000u

static inline void sun_setup(uint64_t iommu)
{
	uint8_t *table = qt_ram(TABLE, PAGES * 4);
	unsigned i;

	for (i = 0; i < PAGES; i++) {
		uint32_t pte = (ARENA + i * 4096) >> 4 | 4 | 2;	/* writable, valid */

		table[i * 4] = (uint8_t)(pte >> 24);
		table[i * 4 + 1] = (uint8_t)(pte >> 16);
		table[i * 4 + 2] = (uint8_t)(pte >> 8);
		table[i * 4 + 3] = (uint8_t)pte;
	}
	qt_write(iommu + 4, 4, QT_BIG, TABLE >> 4);
	qt_write(iommu, 4, QT_BIG, 1);			/* on, 16 MiB */
	qt_write(iommu + 0x14, 4, QT_BIG, 0);		/* flush the TLB */
}
static inline void sun_setup_low(void) { sun_setup(0x10000000); }
static inline void sun_setup_high(void) { sun_setup(0xfe0000000); }

#define SUN_ESP(var, chip, engine)						\
	static const struct qt_device var = {					\
		.name = "esp", .compatible = { "SUNW,esp" },			\
		.regs = { { .base = (chip), .size = 0x40, .widths = 1 },	\
			  { .base = (engine), .size = 0x10, .widths = 4 } },	\
		.irqs = { QT_LINE(0) },						\
	}
SUN_ESP(sun_low_esp, 0x78800000, 0x78400000);		/* SS-5, LX */
SUN_ESP(ss20_esp, 0xef0800000, 0xef0400000);
SUN_ESP(ss600_esp, 0xef0080000, 0xef0081000);

/* The interrupt is that of the DMA engine, which can hold the chip's back. */
#define SUN_BOARD(var, machine_, setup_, n)					\
	static const struct qt_board var = {					\
		.name = machine_, .qemu = "sparc", .machine = machine_,		\
		.ram_size = 128 << 20, .dma_base = ARENA, .dma_size = PAGES * 4096, \
		.dma_offset = (int64_t)SUN_BUS - ARENA, .setup = setup_,		\
		.intercept = { "/machine/unattached/device[" #n "]/espdma", "sysbus-irq" }, \
	}
SUN_BOARD(ss5, "SS-5", sun_setup_low, 9);
SUN_BOARD(ss20, "SS-20", sun_setup_high, 6);
SUN_BOARD(lx, "LX", sun_setup_low, 8);
SUN_BOARD(ss600mp, "SS-600MP", sun_setup_high, 5);

/* ---- MIPS Jazz ------------------------------------------------------------- */

#define R4030		0x80000000
#define JAZZ_BUS	0x00200000

static inline void jazz_setup(void)
{
	unsigned first = JAZZ_BUS / 4096, i;
	uint32_t *table = qt_ram(TABLE, (first + PAGES) * 8);

	/* little-endian: frame, owner */
	for (i = 0; i < PAGES; i++)
		table[(first + i) * 2] = ARENA + i * 4096;
	qt_write(R4030 + 0x18, 4, QT_LITTLE, TABLE);
	qt_write(R4030 + 0x20, 4, QT_LITTLE, (first + PAGES) * 8);
	qt_write(R4030 + 0x28, 4, QT_LITTLE, 0);	/* forget the old one */
}

static const struct qt_device jazz_esp = {
	.name = "esp", .compatible = { "jazz_esp" },
	.regs = { { .base = 0x80002000, .size = 0x1000, .widths = 1 },
		  { .base = R4030 + 0x100, .size = 0x20, .widths = 4 } },	/* channel 0 */
	.irqs = { QT_LINE(5) },
};

/* The interrupts are the inputs of the R4030. */
#define JAZZ_BOARD(var, machine_)						\
	static const struct qt_board var = {					\
		.name = machine_, .qemu = "mips64el", .machine = machine_,	\
		.ram_size = 128 << 20, .dma_base = ARENA, .dma_size = PAGES * 4096, \
		.dma_offset = (int64_t)JAZZ_BUS - ARENA, .setup = jazz_setup,	\
		.intercept = { .path = "/machine/unattached/device[1]" },	\
	}
JAZZ_BOARD(magnum, "magnum");
JAZZ_BOARD(pica61, "pica61");

/* ---- Macintosh Quadra 800 ----------------------------------------------------- */

/* No DMA. The data port takes 16 bits at a time, or 8 for a last byte. */
static const struct qt_device mac_esp = {
	.name = "esp", .compatible = { "mac_esp" },
	.regs = { { .base = 0x50010000, .size = 0x104, .widths = 1 | 2 } }, .irqs = { QT_LINE(0) },
};

static const struct qt_board q800 = {
	.name = "q800", .qemu = "m68k", .machine = "q800,audiodev=none",
	.args = QT_LIST("-audiodev", "none,id=none"),
	.intercept = { "/machine/esp", "sysbus-irq" },
};
#endif
