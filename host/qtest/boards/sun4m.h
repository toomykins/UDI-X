/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * SPARCstation 5 and 20 (sun4m, big-endian). DMA from the SBus goes through the
 * IOMMU, which QEMU never lets an address pass. The setup below does what the
 * boot PROM and a kernel would: it maps the 64 MiB from 0xfc000000 of the bus,
 * with the DMA memory of the board at its dma_offset and nothing else.
 *
 * An interrupt is an input of the interrupt controller: 16 the LANCE, 18 the
 * ESP and 30 the IOMMU's errors.
 */
#ifndef QT_SUN4M_H
#define QT_SUN4M_H
#include <string.h>
#include "qtest.h"

#define SUN4M_DVMA	0xfc000000u
#define SUN4M_IOPT	(8 << 20)	/* the page table in RAM: 64 KiB */
#define SUN4M_BUS(ram, bus)	((int64_t)(bus) - (int64_t)(ram))	/* for .dma_offset */

#define SS5_IOMMU	0x10000000u
#define SS5_NVRAM	0x71200000u
#define SS5_LEDMA	0x78400010u
#define SS5_LE		0x78c00000u
#define SS20_IOMMU	0xfe0000000u
#define SS20_NVRAM	0xff1200000u
#define SS20_LEDMA	0xef0400010u
#define SS20_LE		0xef0c00000u

static inline void sun4m_iommu(uint64_t iommu)
{
	const struct qt_board *b = qt_case->board;
	uint64_t from = b->dma_size ? b->dma_base : b->ram_base + (16 << 20);
	uint64_t size = b->dma_size ? b->dma_size : 16 << 20, page;

	memset(qt_ram(SUN4M_IOPT, 64 << 10), 0, 64 << 10);
	for (page = from; page < from + size; page += 4096) {
		uint32_t bus = (uint32_t)(page + (uint64_t)b->dma_offset);

		if (bus < SUN4M_DVMA)
			qt_fatal("bus address 0x%x is outside the IOMMU's range", bus);
		/* page frame, writable, valid */
		qt_write(SUN4M_IOPT + (bus - SUN4M_DVMA) / 4096 * 4, 4, QT_BIG, page >> 12 << 8 | 6);
	}
	qt_write(iommu + 0x4, 4, QT_BIG, SUN4M_IOPT >> 4);
	qt_write(iommu + 0x0, 4, QT_BIG, 2 << 2 | 1);	/* 64 MiB, on */
	qt_write(iommu + 0x14, 4, QT_BIG, 0);		/* flush the TLB */
}

static inline void ss5_setup(void) { sun4m_iommu(SS5_IOMMU); }
static inline void ss20_setup(void) { sun4m_iommu(SS20_IOMMU); }

/* Two windows, so that no driver gets by with a constant. */
static const struct qt_board ss5 = {
	.name = "SS-5", .qemu = "sparc", .machine = "SS-5", .ram_size = 64 << 20,
	.dma_offset = SUN4M_BUS(16 << 20, 0xff000000), .setup = ss5_setup,
	.intercept = { .path = "/machine/unattached/device[4]" },
};
static const struct qt_board ss20 = {
	.name = "SS-20", .qemu = "sparc", .machine = "SS-20", .ram_size = 64 << 20,
	.dma_offset = SUN4M_BUS(16 << 20, 0xfd000000), .setup = ss20_setup,
	.intercept = { .path = "/machine/unattached/device[3]" },
};
#endif
