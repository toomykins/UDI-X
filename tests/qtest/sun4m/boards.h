/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The sun4m machines of QEMU 8.2.2 and their system devices. Two address maps: one of
 * the machines with a microSPARC, and one of those with modules for the CPUs.
 *
 * Unlike in host/qtest/boards/sun4m.h, no DMA is translated until the driver under test
 * says how. The setup leaves values of a boot PROM in the IOMMU, for the driver to put
 * back.
 */
#ifndef SUN4M_BOARDS_H
#define SUN4M_BOARDS_H
#include "qtest.h"


struct chips {
	uint64_t iommu, esp, espdma, counter, system_counter, aux1, aux2, control, config, leds;
	uint8_t iommu_chip;		/* as QEMU's model says */
	uint8_t cpus;
};

#define SMALL_CHIPS(chip) {							\
	.iommu = 0x10000000, .esp = 0x78800000, .espdma = 0x78400000,		\
	.counter = 0x71d00000, .system_counter = 0x71d10000,			\
	.aux1 = 0x71900000, .aux2 = 0x71910000, .control = 0x71f00000,		\
	.config = 0x71800000, .iommu_chip = (chip), .cpus = 1 }
#define LARGE_CHIPS(chip, esp_, espdma_) {					\
	.iommu = 0xfe0000000, .esp = (esp_), .espdma = (espdma_),		\
	.counter = 0xff1300000, .system_counter = 0xff1310000,			\
	.aux1 = 0xff1800000, .aux2 = 0xff1a01000, .control = 0xff1f00000,	\
	.leds = 0xff1600000, .iommu_chip = (chip), .cpus = 4 }

static const struct chips ss5_chips = SMALL_CHIPS(0x05);	/* and SS-4 and so on */
static const struct chips lx_chips = SMALL_CHIPS(0x04);
static const struct chips ss10_chips = LARGE_CHIPS(0x03, 0xef0800000, 0xef0400000);
static const struct chips ss20_chips = LARGE_CHIPS(0x13, 0xef0800000, 0xef0400000);
static const struct chips ss600mp_chips = LARGE_CHIPS(0x01, 0xef0080000, 0xef0081000);

/* ---- devices ------------------------------------------------------------------- */

#define REG(at, bytes, width)	{ .base = (at), .size = (bytes), .widths = (width) }

/* Interrupts are inputs of the interrupt controller. The model of the IOMMU and the power
 * failure have the same one. */
#define IOMMU(at) {								\
	.name = "iommu", .compatible = { "sun4m-iommu" },			\
	.regs = { REG(at, 0x4000, 4) }, .irqs = { QT_LINE(30) } }
#define POWER(aux2, ...) {							\
	.name = "power", .compatible = { "sun4m-power" },			\
	.regs = { REG(aux2, 1, 1), __VA_ARGS__ }, .irqs = { QT_LINE(30) } }

static const struct qt_device small_iommu = IOMMU(0x10000000);
static const struct qt_device large_iommu = IOMMU(0xfe0000000);
static const struct qt_device small_power = POWER(0x71910000, REG(0x71f00000, 4, 4), REG(0x71800000, 1, 1));
static const struct qt_device large_power = POWER(0xff1a01000, REG(0xff1f00000, 4, 4));

/* One counter for each CPU, then the system's */
static const struct qt_device small_counter = {
	.name = "counter", .compatible = { "sun4m-counter" },
	.regs = { REG(0x71d00000, 0x10, 4), REG(0x71d10000, 0x14, 4) }, .irqs = { QT_LINE(32), QT_LINE(19) },
};
static const struct qt_device large_counter = {
	.name = "counter", .compatible = { "sun4m-counter" },
	.regs = { REG(0xff1300000, 0x10, 4), REG(0xff1301000, 0x10, 4), REG(0xff1302000, 0x10, 4),
		  REG(0xff1303000, 0x10, 4), REG(0xff1310000, 0x14, 4) },
	.irqs = { QT_LINE(32), QT_LINE(33), QT_LINE(34), QT_LINE(35), QT_LINE(19) },
};
static const struct qt_device small_auxio = {
	.name = "auxio", .compatible = { "sun4m-auxio" }, .regs = { REG(0x71900000, 1, 1) },
};
static const struct qt_device large_auxio = {
	.name = "auxio", .compatible = { "sun4m-auxio" }, .regs = { REG(0xff1800000, 1, 1) },
};
/* Only this one really has the 16 LEDs. */
static const struct qt_device ss600mp_auxio = {
	.name = "auxio", .compatible = { "sun4m-auxio" }, .regs = { REG(0xff1800000, 1, 1), REG(0xff1600000, 2, 2) },
};
static const struct qt_device ss5_apc = {
	.name = "apc", .compatible = { "sun4m-apc" }, .regs = { REG(0x6a000000, 1, 1) },
};
static const struct qt_device voyager_apc = {
	.name = "apc", .compatible = { "sun4m-apc" }, .regs = { REG(0x71300000, 1, 1) },
};
#define SMALL_DEVICES	QT_DEVICES(&small_iommu, &small_counter, &small_power, &small_auxio)
#define LARGE_DEVICES	QT_DEVICES(&large_iommu, &large_counter, &large_power, &large_auxio)

/* ---- machines ------------------------------------------------------------------- */

#define PROM_TABLE	0x00700000	/* its table, and its window of 16 MiB */
#define PROM_BASE	(PROM_TABLE >> 4)
#define PROM_CONTROL	1

static inline void prom(uint64_t iommu)
{
	qt_write(iommu + 4, 4, QT_BIG, PROM_BASE);
	qt_write(iommu, 4, QT_BIG, PROM_CONTROL);
}
static inline void small_prom(void) { prom(0x10000000); }
static inline void large_prom(void) { prom(0xfe0000000); }

#define SUN(var, machine_, setup_, controller, ...)				\
	static const struct qt_board var = {					\
		.name = machine_, .qemu = "sparc", .machine = machine_,		\
		.args = QT_LIST(__VA_ARGS__), .ram_size = 64 << 20, .setup = setup_, \
		.intercept = { .path = "/machine/unattached/device[" #controller "]" }, \
	}
SUN(ss5_bare, "SS-5", small_prom, 4, "-smp", "1");
SUN(ss4_bare, "SS-4", small_prom, 4, "-smp", "1");
SUN(lx_bare, "LX", small_prom, 4, "-smp", "1");
SUN(classic_bare, "SPARCClassic", small_prom, 4, "-smp", "1");
SUN(sparcbook_bare, "SPARCbook", small_prom, 4, "-smp", "1");
SUN(voyager_bare, "Voyager", small_prom, 4, "-smp", "1");
SUN(ss10_bare, "SS-10", large_prom, 6, "-smp", "4");
SUN(ss20_bare, "SS-20", large_prom, 6, "-smp", "4");
SUN(ss600mp_bare, "SS-600MP", large_prom, 6, "-smp", "4");

#endif
