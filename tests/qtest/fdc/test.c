/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_fdc without DMA, on the floppy controllers of a SPARCstation 5
 * ("sun-fdtwo", one drive) and a MIPS Magnum ("sysbus-fdc", two drives). Every
 * byte goes through the FIFO, so the test reads parts of the disks only.
 */
#include <string.h>
#include <udi.h>
#define UDI_X_BLK_VERSION 0x091
#include <udi_x_blk.h>
#include "qtest.h"
#include "mk_block.h"
#include "fdc_reg.h"

#define BLOCK	512u
#define HD	2880u			/* blocks of a 1.44 MB disk */
#define DD	1440u			/* and of a 720 KB disk */

static bool swapped;
static uint8_t disk0[HD * BLOCK], disk1[DD * BLOCK], got[128 * BLOCK + 16];

/* Both boards have RAM at 0, which the driver does not need. */
static const struct qt_device sun_fdc = {
	.name = "fdc", .compatible = { "SUNW,fdtwo" },
	.regs = { { .base = 0x71400000, .size = 8, .widths = 1 } }, .irqs = { QT_LINE(0) },
};
static const struct qt_board ss5 = {
	.name = "SS-5", .qemu = "sparc", .machine = "SS-5",
	.intercept = { .path = "/machine/unattached/device[17]", .output = "sysbus-irq" },
};
static const struct qt_device jazz_fdc = {
	.name = "fdc", .compatible = { "intel,82077aa" },
	.regs = { { .base = 0x80003000, .size = 8, .widths = 1 } }, .irqs = { QT_LINE(0) },
};
static const struct qt_board magnum = {
	.name = "magnum", .qemu = "mips64el", .machine = "magnum",
	.intercept = { .path = "/machine/unattached/device[11]", .output = "sysbus-irq" },
};

static void prepare(void)
{
	qt_pattern(disk0, sizeof disk0, 1);
	qt_pattern(disk1, sizeof disk1, 2);
	if (qt_fault("changed-disk"))
		disk0[20 * BLOCK + 7] ^= 0x10;
	qt_save("a.img", disk0, sizeof disk0);
	if (qt_fault("changed-disk"))
		disk0[20 * BLOCK + 7] ^= 0x10;
	qt_save("b.img", disk1, sizeof disk1);
}

static bool reads(unsigned unit, unsigned lba, unsigned count, const uint8_t *disk)
{
	memset(got, 0xee, sizeof got);
	return mk_block_read(unit, lba, count, got) == (int)count &&
	       !memcmp(got, disk + lba * BLOCK, count * BLOCK) && got[count * BLOCK] == 0xee;
}

static bool bound(unsigned units)
{
	struct mk_block_info info;

	if (!qt_check(qt_bound("udi_fdc") == 1 &&
		      QT_WAIT(mk_block_count() == units && !mk_block_info(units - 1, &info), 5000),
		      "the controller and %u drives are bound", units))
		return false;
	mk_block_info(0, &info);
	return qt_check(info.blocks_lo == HD && info.block_size == BLOCK &&
			!(info.flags & UDI_X_BLK_F_READ_ONLY), "drive 0 has %u blocks",
			info.blocks_lo);
}

/* Across a track, a cylinder, and at both ends. */
static void read_parts(void)
{
	static const struct { unsigned lba, count; } part[] = {
		{ 0, 1 }, { 1, 40 }, { 1433, 9 }, { 2844, 36 },
	};
	unsigned long interrupts = qt_interrupts("fdc");
	unsigned i;

	for (i = 0; i < sizeof part / sizeof *part; i++)
		qt_check(reads(0, part[i].lba, part[i].count, disk0), "read %u blocks at %u",
			 part[i].count, part[i].lba);
	/* at most four sectors each */
	qt_check(qt_interrupts("fdc") - interrupts >= 86 / 4, "with interrupts");
	qt_check(mk_block_read(0, HD - 1, 2, got) == -3 && mk_block_read(0, HD, 1, got) == -3,
		 "reading past the end is refused");
}

static void write_part(void)
{
	static uint8_t data[7 * BLOCK], image[HD * BLOCK];

	qt_pattern(data, sizeof data, 3);
	memcpy(got, data, sizeof data);
	qt_check(mk_ramdisk_op(0, UDI_X_BLK_OP_WRITE, 33, 7, got) == 7, "write 7 blocks at 33");
	memcpy(disk0 + 33 * BLOCK, data, sizeof data);
	qt_check(reads(0, 30, 12, disk0), "read them back with their neighbours");
	qt_check(mk_ramdisk_op(0, UDI_X_BLK_OP_FLUSH, 0, 0, NULL) == 0, "flush");
	qt_qemu_finish();
	qt_load("a.img", 0, image, sizeof image);
	if (qt_fault("changed-write"))
		image[35 * BLOCK] ^= 1;
	qt_check(!memcmp(image, disk0, sizeof image), "the image has them and nothing else changed");
}

/* The controller looks dead for one command, then for good. */
static void errors(void)
{
	int n;

	qt_inject("fdc", 0, FD_MSR, 0, 1000);
	qt_check(reads(0, 100, 4, disk0) && !qt_injections_left(),
		 "a read works when the controller comes back");
	qt_inject("fdc", 0, FD_MSR, 0, ~0u);
	n = mk_block_read(0, 100, 4, got);
	qt_check(n < 0, "a dead controller is reported (%d)", n);
	qt_inject("fdc", 0, FD_MSR, 0, 0);
	(void)qt_unclaimed();		/* the driver could not see whose they were */
	qt_check(reads(0, 100, 4, disk0), "the next read works");
}

/* While the driver waits for a seek, the controller claims for a while that it
 * has data. Nobody asked for any. The read before has filled the buffer for
 * the FIFO, so bytes that are taken now land behind it. */
static void noise(void)
{
	qt_inject("fdc", 0, FD_MSR, 0xf0, 5000);
	qt_hold_interrupts(false);
}

static void unwanted_data(void)
{
	qt_check(reads(0, 100, 4, disk0), "read 4 blocks at 100");
	qt_hold_interrupts(true);
	qt_after(200000, noise);
	qt_check(reads(0, 300, 1, disk0) && !qt_injections_left(),
		 "data that nobody asked for is thrown away");
	(void)qt_unclaimed();
}

static void unbind_now(void)
{
	qt_unbind_start("udi_fdc");
}

static void unbind_during_read(uint64_t base, unsigned after)
{
	int n;

	qt_after(after, unbind_now);
	n = mk_block_read(0, 400, 128, got);
	qt_check(n < 0, "unbinding ends a read that is under way (%d)", n);
	qt_check(QT_WAIT(qt_unbound(), 10000) && !qt_bound("udi_fdc"), "the controller is unbound");
	qt_check(!(qt_read(base + FD_DOR, 1, QT_LITTLE) & 0xf4), "it is in reset with the motors off");
}

static void sun(void)
{
	if (!bound(1))
		return;
	read_parts();
	write_part();
	errors();
	unwanted_data();
	/* It waits for an interrupt that does not come. */
	qt_hold_interrupts(true);
	unbind_during_read(sun_fdc.regs[0].base, 100000);
	qt_hold_interrupts(false);
}

static void insert(const char *image)
{
	qt_qmp("{\"execute\":\"blockdev-change-medium\",\"arguments\":{\"device\":\"floppy1\","
	       "\"filename\":\"%s\",\"format\":\"raw\",\"read-only-mode\":\"read-only\"}}",
	       qt_path(image));
}

static void insert_again(void)
{
	insert("c2.img");
	swapped = true;
}

/* Another disk of the same format in the middle of a request. The signal that
 * tells of it goes away with the next step of the head. */
static void change_during_read(void)
{
	struct mk_block_info before, after;
	int n;

	qt_save("c2.img", disk0, sizeof disk0);
	mk_block_info(1, &before);
	qt_check(reads(1, 0, 1, disk0), "the motor is on");
	qt_after(20000, insert_again);
	n = mk_block_read(1, 0, 128, got);
	qt_check(swapped && n == -4, "a disk changed during a read ends it (%d)", n);
	qt_check(QT_WAIT(!mk_block_info(1, &after) && after.media_gen != before.media_gen, 5000) &&
		 reads(1, 0, 1, disk0), "the next read works");
}

static void jazz(void)
{
	struct mk_block_info info, after;

	if (!bound(2))
		return;
	mk_block_info(1, &info);
	qt_check(info.blocks_lo == DD && (info.flags & UDI_X_BLK_F_READ_ONLY),
		 "drive 1 has %u blocks and is write-protected", info.blocks_lo);
	read_parts();
	qt_check(reads(1, 0, 20, disk1) && reads(1, DD - 18, 18, disk1), "drive 1 has its own disk");
	memcpy(got, disk1, BLOCK);
	qt_check(mk_ramdisk_op(1, UDI_X_BLK_OP_WRITE, 0, 1, got) < 0, "it cannot be written");
	write_part();
	qt_check(reads(1, 700, 4, disk1), "nor did drive 0's data get there");

	/* The other disk in the second drive. The first read finds out. */
	qt_save("c.img", disk0, sizeof disk0);
	insert("c.img");
	qt_check(mk_block_read(1, 0, 1, got) == -4, "a changed disk is reported");
	qt_check(QT_WAIT(!mk_block_info(1, &after) && after.media_gen != info.media_gen, 5000) &&
		 after.blocks_lo == HD, "the new one has %u blocks", after.blocks_lo);
	qt_check(reads(1, 2000, 40, disk0), "and is read");
	change_during_read();
	/* The motor of drive 0 takes half a second first. */
	unbind_during_read(jazz_fdc.regs[0].base, 540000);
}

const struct qt_case qt_cases[] = {
	{ .name = "sun", .board = &ss5, .devices = QT_DEVICES(&sun_fdc), .run = sun, .prepare = prepare,
	  .args = QT_LIST("-drive", "if=floppy,index=0,format=raw,file={dir}/a.img") },
	{ .name = "jazz", .board = &magnum, .devices = QT_DEVICES(&jazz_fdc), .run = jazz,
	  .prepare = prepare,
	  .args = QT_LIST("-drive", "if=floppy,index=0,format=raw,file={dir}/a.img",
			  "-drive", "if=floppy,index=1,format=raw,file={dir}/b.img,readonly=on") },
	{0}
};
