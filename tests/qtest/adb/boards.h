/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The boards and devices of the tests adb and adb-many. A test need not use all. */
#ifndef ADB_BOARDS_H
#define ADB_BOARDS_H

/* The mac-io chip is a PCI device. The firmware would give it its address. */
#define MACIO	0x88000000u	/* in the window of all three host bridges */
static void uninorth_setup(void)
{
	/* UniNorth selects device 12 by bit 12, and the lower three bits of the
	 * offset by the address of the data. */
	qt_write(0xf2800000, 4, QT_LITTLE, 1 << 12 | 0x10);
	qt_write(0xf2c00000, 4, QT_LITTLE, MACIO);
	qt_write(0xf2800000, 4, QT_LITTLE, 1 << 12);
	qt_write(0xf2c00004, 2, QT_LITTLE, 2);
}
static void grackle_setup(void)
{
	qt_write(0xfec00000, 4, QT_LITTLE, 0x80008010);
	qt_write(0xfee00000, 4, QT_LITTLE, MACIO);
	qt_write(0xfec00000, 4, QT_LITTLE, 0x80008004);
	qt_write(0xfee00000, 2, QT_LITTLE, 2);
}
static void u3_setup(void)
{
	qt_write(0xf0800000, 4, QT_LITTLE, 1 << 12 | 0x10);
	qt_write(0xf0c00000, 4, QT_LITTLE, MACIO);
	qt_write(0xf0800000, 4, QT_LITTLE, 1 << 12);
	qt_write(0xf0c00004, 2, QT_LITTLE, 2);
}
#define SILENT	.args = QT_LIST("-audiodev", "none,id=silent", "-action", "shutdown=pause")
#define MAC(n, cpu, type, start, pic) static const struct qt_board __attribute__((unused)) n = {	\
	.name = #n, .qemu = (cpu), .machine = (type), SILENT, .setup = (start), .intercept = { .path = (pic) } }
MAC(g3beige, "ppc", "g3beige", grackle_setup, "/machine/unattached/device[3]/pic");
MAC(mac99_cuda, "ppc", "mac99,via=cuda", uninorth_setup, "/machine/unattached/device[8]/pic");
MAC(mac99_pmu, "ppc", "mac99,via=pmu", uninorth_setup, "/machine/unattached/device[8]/pic");
MAC(mac99_pmu_adb, "ppc", "mac99,via=pmu-adb", uninorth_setup, "/machine/unattached/device[8]/pic");
MAC(mac99_u3, "ppc64", "mac99,via=pmu-adb", u3_setup, "/machine/unattached/device[4]/pic");
static const struct qt_board q800 = {
	.name = "q800", .qemu = "m68k", .machine = "q800,audiodev=silent", SILENT, .intercept = { .path = "/machine/glue" },
};

#define VIA(address)	.regs = { { .base = (address), .size = 0x2000, .widths = 1 } }
static const struct qt_device __attribute__((unused)) cuda_old = {
	.name = "via-cuda", .compatible = { "via-cuda" }, VIA(MACIO + 0x16000), .irqs = { QT_LINE(0x12) },
}, cuda_new = {
	.name = "via-cuda", .compatible = { "via-cuda" }, VIA(MACIO + 0x16000), .irqs = { QT_LINE(0x19) },
}, pmu = {
	/* The second one is extint-gpio1. */
	.name = "via-pmu", .compatible = { "via-pmu" }, VIA(MACIO + 0x16000), .irqs = { QT_LINE(0x19), QT_EDGE(0x2f) },
}, via1 = {
	.name = "via1", .compatible = { "apple,quadra800-via1" }, VIA(0x50000000), .irqs = { QT_LINE(0) },
}, via2 = {
	.name = "via2", .compatible = { "apple,quadra800-via2" }, VIA(0x50002000), .irqs = { QT_LINE(1) },
/* and what the driver has to refuse: nothing is at 0x89000000 and
 * 0x60000000 */
}, cuda_absent = {
	.name = "via-cuda", .compatible = { "via-cuda" }, VIA(0x89000000), .irqs = { QT_LINE(0x12) },
}, pmu_absent = {
	.name = "via-pmu", .compatible = { "via-pmu" }, VIA(0x89000000), .irqs = { QT_LINE(0x19), QT_EDGE(0x2f) },
}, via1_absent = {
	.name = "via1", .compatible = { "apple,quadra800-via1" }, VIA(0x60000000), .irqs = { QT_LINE(0) },
}, cuda_small = {
	.name = "via-cuda", .compatible = { "via-cuda" },
	.regs = { { .base = MACIO + 0x16000, .size = 0x1000, .widths = 1 } }, .irqs = { QT_LINE(0x12) },
}, pmu_one_line = {
	.name = "via-pmu", .compatible = { "via-pmu" }, VIA(MACIO + 0x16000), .irqs = { QT_LINE(0x19) },
};

#endif
