/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_uhci on the two UHCI functions of the VT82C686B south bridge. QEMU has
 * this device on boards without a UDI guest kernel only. Here it is the
 * AmigaOne, a big-endian PowerPC machine. Each function has a USB disk.
 */
#include <string.h>
#include <udi.h>
#define UDI_X_BLK_VERSION 0x091
#include <udi_x_blk.h>
#include "qtest.h"
#include "mk_block.h"

#define BLOCK	512u
#define COUNT	1024u
#define SLOT	(7u << 3)		/* function 2 and 3 are the UHCIs */

static uint8_t image[2][COUNT * BLOCK], got[COUNT * BLOCK + 16];

/* The bridge takes the interrupt of these functions from their Interrupt Line
 * register, not from their pin. Firmware would choose one: ISA interrupt 10,
 * input 2 of the second interrupt controller. */
static void setup(void)
{
	qt_pci_write(SLOT | 2, 0x3c, 1, 10);
	qt_pci_write(SLOT | 3, 0x3c, 1, 10);
}
static int line(unsigned slot, unsigned pin) { return slot == 7 && pin == 4 ? 2 : -1; }

static const struct qt_pci_host articia = {
	.name = "Articia S", .read = qt_pair_read, .write = qt_pair_write, .config = 0xfec00cf8, .data = 0xfee00cfc,
	.mem = { .cpu = 0x80000000, .bus = 0x80000000, .size = 0x40000000 },
	.io = { .cpu = 0xfe001000, .bus = 0x1000, .size = 0xf000 }, .line = line,
};
static const struct qt_board amigaone = {
	.name = "amigaone", .qemu = "ppc", .machine = "amigaone", .ram_size = 64 << 20, .pci = &articia,
	.setup = setup, .intercept = { .path = "/machine/unattached/device[7]" }, .args = QT_LIST("-audio", "none"),
};

static void prepare(void)
{
	qt_pattern(image[0], sizeof image[0], 1);
	qt_pattern(image[1], sizeof image[1], 2);
	qt_save("disk0.img", image[0], sizeof image[0]);
	if (qt_fault("changed-disk"))
		image[1][777 * BLOCK + 300] ^= 0x10;
	qt_save("disk1.img", image[1], sizeof image[1]);
	if (qt_fault("changed-disk"))
		image[1][777 * BLOCK + 300] ^= 0x10;
}

static bool same(unsigned unit, unsigned lba, unsigned count, const uint8_t *data)
{
	int n;

	memset(got, 0xee, sizeof got);
	n = mk_block_read(unit, lba, count, got);
	return n == (int)count && !memcmp(got, data + lba * BLOCK, count * BLOCK) && got[count * BLOCK] == 0xee;
}

static bool writes(unsigned unit, unsigned lba, unsigned count, const uint8_t *data)
{
	memcpy(got, data, count * BLOCK);
	return mk_ramdisk_op(unit, UDI_X_BLK_OP_WRITE, lba, count, got) == (int)count;
}

/* A register of the function with disk 1, past the driver */
static unsigned usbcmd(void)
{
	return qt_read(articia.io.cpu - articia.io.bus + (qt_pci_read(SLOT | 3, 0x20, 4) & ~3u), 2, QT_LITTLE);
}

/* The bind of one controller fails. The driver has to let go of what it got as
 * far as allocating, with the controller stopped, and the other one works. */
static void refused(const char *what)
{
	struct mk_block_info info;
	unsigned unit = mk_block_count();	/* of the disk that comes back */

	qt_rescan();
	qt_check(qt_bound("udi_uhci") == 1 && !(usbcmd() & 1), "%s is refused and stopped", what);
	qt_check(QT_WAIT(!mk_block_info(unit, &info), 10000) && same(unit, 400, 128, image[0]), "the other one works");
	qt_unbind("udi_uhci");
}

static void unplug(void) { qt_qmp("{\"execute\":\"device_del\",\"arguments\":{\"id\":\"disk1\"}}"); }

static void usb(void)
{
	static const char *const name[2] = { "00:07.2", "00:07.3" };
	static uint8_t text[9 * BLOCK], file[COUNT * BLOCK];
	struct mk_block_info info[2];
	unsigned long before;
	unsigned unit, disk, lba, unit_of[2] = { 2, 2 };
	int n;

	if (!qt_check(qt_bound("udi_uhci") == 2 &&
		      QT_WAIT(mk_block_count() == 2 && !mk_block_info(0, info) && !mk_block_info(1, info + 1), 10000),
		      "2 controllers, 2 disks"))
		return;
	for (unit = 0; unit < 2; unit++) {
		qt_check(info[unit].blocks_lo == COUNT && info[unit].block_size == BLOCK, "unit %u: %u blocks", unit,
			 info[unit].blocks_lo);
		/* The order of the units depends on which bus was faster. */
		disk = same(unit, 0, 1, image[0]) ? 0 : 1;
		unit_of[disk] = unit;
		before = qt_interrupts(name[disk]);
		for (lba = 0; lba < COUNT && same(unit, lba, 128, image[disk]); lba += 128)
			;
		qt_check(lba == COUNT, "unit %u is disk %u, all %u blocks are right up to %u", unit, disk, COUNT, lba);
		qt_check(qt_interrupts(name[disk]) > before, "%s interrupted %lu times", name[disk],
			 qt_interrupts(name[disk]) - before);
	}
	if (!qt_check(unit_of[0] + unit_of[1] == 1, "each disk is there once"))
		return;

	/* As built here, udi_umass does not write. The minikernel group does. */
	qt_pattern(text, sizeof text, 3);
	qt_check(!writes(unit_of[0], 500, 9, text), "udi_umass refuses a write");

	/* 64 KiB take about 60 ms at 12 Mbit/s. */
	qt_after(10000, unplug);
	n = mk_block_read(unit_of[1], 0, 128, got);
	qt_check(n < 0, "a read from a disk that is unplugged meanwhile fails (%d)", n);
	qt_check(QT_WAIT(qt_bound("umass") == 1, 5000), "its driver is unbound");
	qt_check(same(unit_of[0], 400, 128, image[0]), "the other disk still works");
	qt_unbind("udi_uhci");

	/* its reset does not end: 200 looks a round, one round a ms */
	qt_inject("00:07.3", 4, 0, 2, 11 * 200);
	refused("a controller that does not reset");
	qt_check(!qt_injections_left(), "after %u looks", 11 * 200);
	/* USBSTS says halted, but the controller runs */
	qt_inject("00:07.3", 4, 2, 0x20, 1);
	refused("a controller that does not start");
	qt_check(!qt_injections_left(), "after one look");

	qt_qemu_finish();
	for (disk = 0; disk < 2; disk++) {
		qt_load(disk ? "disk1.img" : "disk0.img", 0, file, sizeof file);
		qt_check(!memcmp(file, image[disk], sizeof file), "the image of disk %u is unchanged", disk);
	}
}

const struct qt_case qt_cases[] = {
	{ .name = "amigaone", .board = &amigaone, .prepare = prepare, .run = usb,
	  .args = QT_LIST("-drive", "if=none,id=d0,format=raw,file={dir}/disk0.img",
			  "-drive", "if=none,id=d1,format=raw,file={dir}/disk1.img",
			  "-device", "usb-storage,bus=usb-bus.0,drive=d0", "-device", "usb-storage,bus=usb-bus.1,drive=d1,id=disk1") },
	{0}
};
