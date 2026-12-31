/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_cfiflash against QEMU's cfi.pflash01 (Intel commands) and cfi.pflash02
 * (AMD commands) in the ways the boards wire them. The test keeps a copy of
 * what the flash shall contain and compares it with the image file.
 */
#include <stdlib.h>
#include <string.h>
#include <udi.h>
#define UDI_X_BLK_VERSION 0x091
#include <udi_x_blk.h>
#include "qtest.h"
#include "mk_block.h"

#define KIB		1024u
#define MIB		(1024u * KIB)
#define BLOCK		512u
#define MAX_BYTES	(64 * MIB)
#define DATA		3	/* erase blocks with data at the start */

struct chip {
	const char *name;	/* of the case */
	const char *device;
	uint32_t bytes, sector;	/* sector: the largest */
	unsigned width;		/* of the bus */
	unsigned units;		/* banks, all alike */
	bool amd;
};
static const struct chip chips[] = {
	{ "versatilepb", "flash", 64 * MIB, 256 * KIB, 4, 1, false },
	{ "vexpress", "flash", 64 * MIB, 256 * KIB, 4, 2, false },
	{ "ml605", "flash", 32 * MIB, 64 * KIB, 2, 1, false },
	{ "malta", "flash", 4 * MIB, 64 * KIB, 4, 1, false },
	{ "sam460ex", "flash", 1 * MIB, 64 * KIB, 1, 1, false },
	{ "pc", "flash", 1 * MIB, 4 * KIB, 1, 1, false },
	{ "zynq", "flash", 64 * MIB, 128 * KIB, 1, 1, true },
	{ "r2d", "flash", 16 * MIB, 64 * KIB, 2, 1, true },
	{ "musicpal", "flash", 8 * MIB, 64 * KIB, 2, 1, true },
	{ "musicpal-boot", "flash", 8 * MIB, 64 * KIB, 2, 1, true },
	{ "canon", "flash", 4 * MIB, 64 * KIB, 4, 1, true },
	{ "intel-errors", "flash", 32 * MIB, 64 * KIB, 2, 1, false },
	{ "amd-errors", "flash", 16 * MIB, 64 * KIB, 2, 1, true },
	{ "absent", "flash", 64 * MIB, 256 * KIB, 4, 1, false },
	{ "intel-ro", "flash", 64 * MIB, 256 * KIB, 4, 1, false },
	{ "amd-ro", "flash", 16 * MIB, 64 * KIB, 2, 1, true },
	{0}
};

static uint8_t want[2][MAX_BYTES], file[MAX_BYTES], data[MIB], got[MIB + 16];
static unsigned first_unit;		/* a new bind gets new numbers */

static const struct chip *chip(void)
{
	const struct chip *c;

	for (c = chips; c->name; c++)
		if (!strcmp(c->name, qt_case->name))
			return c;
	qt_fatal("no chip for %s", qt_case->name);
}

static const char *image(unsigned bank) { return bank ? "flash1.img" : "flash0.img"; }

/* Erase blocks with data at both ends and nothing between: each word written
 * costs time here. */
static void fill(uint8_t *to, unsigned blocks, uint32_t seed)
{
	const uint32_t s = chip()->sector, part = s < 8 * KIB ? s : 4 * KIB;
	unsigned i;

	memset(to, 0xff, blocks * s);
	for (i = 0; i < blocks; i++, to += s) {
		qt_pattern(to, part, seed + i);
		qt_pattern(to + s - 2 * KIB, 2 * KIB, seed + i + 100);
	}
}

/* Data at the start and in the last erase block, the rest erased. */
static void prepare(void)
{
	const struct chip *c = chip();
	unsigned bank;

	for (bank = 0; bank < c->units; bank++) {
		uint8_t *w = want[bank];

		memset(w, 0xff, c->bytes);
		fill(w, DATA, 1000 + 10 * bank);
		fill(w + c->bytes - c->sector, 1, 1005 + 10 * bank);
		if (qt_fault("changed-image"))
			w[5 * BLOCK + 7] ^= 0x10;
		qt_save(image(bank), w, c->bytes);
		if (qt_fault("changed-image"))
			w[5 * BLOCK + 7] ^= 0x10;
	}
}

static bool reads(unsigned bank, uint32_t at, uint32_t size)
{
	int n;

	memset(got, 0xee, size + 1);
	n = mk_block_read(first_unit + bank, at / BLOCK, size / BLOCK, got);
	return n == (int)(size / BLOCK) && !memcmp(got, want[bank] + at, size) && got[size] == 0xee;
}

static int op(unsigned bank, unsigned what, uint32_t at, uint32_t size)
{
	return mk_ramdisk_op(first_unit + bank, what, at / BLOCK, size / BLOCK,
			     what == UDI_X_BLK_OP_WRITE ? data : NULL);
}

/* Write a pattern, here and in the copy. */
static bool writes(unsigned bank, uint32_t at, uint32_t size, uint32_t seed)
{
	qt_pattern(data, size, seed);
	memcpy(want[bank] + at, data, size);
	return op(bank, UDI_X_BLK_OP_WRITE, at, size) == (int)(size / BLOCK);
}

/* canon-a1100 takes no image: QEMU's monitor saves the memory instead. */
static void load(unsigned bank, uint32_t size)
{
	qt_qemu_finish();
	if (!strcmp(chip()->name, "canon"))
		qt_qmp("{\"execute\":\"pmemsave\",\"arguments\":{\"val\":%u,\"size\":%u,\"filename\":\"%s\"}}",
		       0xf8000000u, size, qt_path(image(bank)));
	qt_load(image(bank), 0, file, size);
}

static bool image_ok(unsigned bank)
{
	const struct chip *c = chip();
	uint32_t i;

	load(bank, c->bytes);
	if (qt_fault("changed-write"))
		file[c->sector + 9 * BLOCK + 100] ^= 1;
	for (i = 0; i < c->bytes; i++)
		if (file[i] != want[bank][i]) {
			qt_log("bank %u, byte 0x%x: %02x instead of %02x\n", bank, i, file[i], want[bank][i]);
			return false;
		}
	return true;
}

static bool bound(void)
{
	const struct chip *c = chip();
	struct mk_block_info info;
	unsigned i;

	if (!qt_check(qt_bound("cfiflash") == 1 &&
		      QT_WAIT(mk_block_count() == first_unit + c->units, 5000), "%u bank(s) are bound", c->units))
		return false;
	for (i = 0; i < c->units; i++)
		if (!qt_check(!mk_block_info(first_unit + i, &info) && info.blocks_lo == c->bytes / BLOCK &&
			      !info.blocks_hi && info.block_size == BLOCK &&
			      !(info.flags & (UDI_X_BLK_F_READ_ONLY | UDI_X_BLK_F_FLUSH)),
			      "bank %u has %u blocks of %u bytes", i, info.blocks_lo, info.block_size))
			return false;
	return true;
}

static bool discard(unsigned bank, uint32_t at, uint32_t size, uint32_t erased_at, uint32_t erased)
{
	memset(want[bank] + erased_at, 0xff, erased);
	return op(bank, UDI_X_BLK_OP_DISCARD, at, size) == (int)(size / BLOCK);
}

static void contents(unsigned bank)
{
	const struct chip *c = chip();
	const uint32_t s = c->sector;

	qt_check(reads(bank, 0, 16 * BLOCK) && reads(bank, s - 3 * BLOCK, 7 * BLOCK) &&
		 reads(bank, c->bytes - BLOCK, BLOCK) && reads(bank, 5 * s, 2 * BLOCK), "read data");
	qt_check(mk_block_read(first_unit + bank, c->bytes / BLOCK - 1, 2, got) == -3 &&
		 mk_block_read(first_unit + bank, c->bytes / BLOCK, 1, got) == -3 &&
		 op(bank, UDI_X_BLK_OP_WRITE, c->bytes, BLOCK) == -3, "nothing past the end");
	qt_check(writes(bank, 5 * s + 7 * BLOCK, 3 * BLOCK, 11), "write to erased flash");
	qt_check(writes(bank, s + 9 * BLOCK, 5 * BLOCK, 12), "write over data");
	if (bank != 0) {		/* the same chips again */
		qt_check(image_ok(bank), "the whole image is as expected");
		return;
	}
	if (s >= 8 * KIB && s / c->width <= 64 * KIB)
		qt_check(writes(bank, 2 * s - 2 * BLOCK, 3 * BLOCK, 13), "write across two erase blocks");
	memset(want[bank] + 4 * BLOCK, 0, 3 * BLOCK);
	qt_check(op(bank, UDI_X_BLK_OP_WRITE_ZEROES, 4 * BLOCK, 3 * BLOCK) == 3, "write zeroes");
	qt_check(writes(bank, c->bytes - BLOCK, BLOCK, 14), "write the last block");
	qt_check(discard(bank, 2 * s - BLOCK, s + 2 * BLOCK, 2 * s, s), "discard one erase block of three");
	qt_check(op(bank, UDI_X_BLK_OP_FLUSH, 0, 0) == 0, "flush");
	qt_check(image_ok(bank), "the whole image is as expected");
	qt_check(reads(bank, s + 4 * BLOCK, 32 * BLOCK > s ? s : 32 * BLOCK) && reads(bank, 5 * s, 16 * BLOCK),
		 "read it back");
}

/* Bind again, with a value in the CFI table changed. */
static void bind_with(unsigned entry, uint32_t value)
{
	const struct chip *c = chip();

	first_unit = mk_block_count();
	if (qt_bound("cfiflash"))
		qt_unbind("cfiflash");
	qt_inject(c->device, 0, entry * c->width, value, 1);
	qt_rescan();
	QT_WAIT(mk_block_count() != first_unit, 2000);
	qt_check(!qt_injections_left(), "entry 0x%x of the table was read", entry);
}

static void unbind_now(void) { qt_unbind_start("cfiflash"); }

/* A few erase blocks are written while the driver goes. Each must be entirely
 * old or new. */
static void unbind_busy(void)
{
	const struct chip *c = chip();
	const uint32_t s = c->sector;
	unsigned i, fresh = 0;
	int n;

	if (c->amd) {
		qt_after(100, unbind_now);
		fill(data, DATA, 2000);
		n = op(0, UDI_X_BLK_OP_WRITE, 0, DATA * s);
	} else {
		/* This model erases in no time. The first read at the second
		 * block looks for data and the second for the status, which
		 * says once that it is busy. */
		qt_check(writes(0, 2 * s, BLOCK, 20), "data to discard");
		memset(data, 0xff, DATA * s);
		qt_after(100, unbind_now);
		qt_inject(c->device, 0, s, 0, 2);
		n = op(0, UDI_X_BLK_OP_DISCARD, 0, DATA * s);
	}
	qt_check(n < 0, "unbinding ends a request that is under way (%d)", n);
	qt_check(QT_WAIT(qt_unbound(), 10000) && !qt_bound("cfiflash"), "the driver is unbound");
	load(0, DATA * s);
	for (i = 0; i < DATA; i++) {
		if (!memcmp(file + i * s, data + i * s, s))
			fresh++;
		else if (!qt_check(!memcmp(file + i * s, want[0] + i * s, s), "erase block %u is whole", i))
			return;
	}
	qt_check(fresh > 0 && fresh < DATA, "%u of %u erase blocks are new", fresh, DATA);
}

static void flash(void)
{
	const struct chip *c = chip();
	unsigned i;

	if (!bound())
		return;
	for (i = 0; i < c->units; i++)
		contents(i);
	if (c->units == 2)
		qt_check(image_ok(0), "the first bank did not change");
	unbind_busy();
}

/* What an Intel chip may answer and the model never does. */
static void errors(void)
{
	const struct chip *c = chip();
	const uint32_t s = c->sector, at = 6 * s + 8 * BLOCK;
	uint64_t start;

	if (!bound())
		return;
	/* The word at `at' is read twice as data, then until the write buffer is
	 * free, until the chip is ready, and for the status. Only then comes the
	 * comparison with the flash, which would succeed. The new data begins
	 * with 0, which can be programmed over anything. */
	memset(data, 0, sizeof data);
	qt_inject(c->device, 0, at, 0x90, 5);
	qt_check(op(0, UDI_X_BLK_OP_WRITE, at, BLOCK) < 0 && !qt_injections_left(), "a program error is reported");
	qt_inject(c->device, 0, at + BLOCK, 0x82, 5);
	qt_check(op(0, UDI_X_BLK_OP_WRITE, at + BLOCK, BLOCK) < 0 && !qt_injections_left(),
		 "a locked block is reported");
	memset(want[0] + at, 0, 2 * BLOCK);	/* the model did as told */
	qt_check(reads(0, at, 3 * BLOCK), "the flash is readable again");

	/* data, until ready, status */
	qt_inject(c->device, 0, s, 0xa0, 3);
	qt_check(op(0, UDI_X_BLK_OP_DISCARD, s, s) < 0, "an erase error is reported");
	memset(want[0] + s, 0xff, s);
	qt_check(writes(0, s, 9 * BLOCK, 30), "and the block can be written");

	start = qt_now();
	qt_inject(c->device, 0, s, 0, 4);
	qt_check(discard(0, s, s, s, s) && !qt_injections_left() && qt_now() - start > 10000000,
		 "wait for an erase that takes its time (%u ms)", (unsigned)((qt_now() - start) / 1000000));
	qt_check(writes(0, s, BLOCK, 31), "write to that block");
	/* The table allows 16 s. The client waits for 10 s. */
	qt_inject(c->device, 0, s, 0, ~0u);
	qt_check(op(0, UDI_X_BLK_OP_DISCARD, s, s) < 0, "an erase that never ends is no success");
	qt_run(7000000);
	qt_check(op(0, UDI_X_BLK_OP_FLUSH, 0, 0) == 0, "the driver has given up");
	/* Such a chip shows its status wherever it is read. */
	qt_check(mk_block_read(first_unit, 0, 1, got) < 0 && op(0, UDI_X_BLK_OP_WRITE, 0, BLOCK) < 0,
		 "chips that are still busy are not used");
	qt_inject(c->device, 0, s, 0, 0);
	memset(want[0] + s, 0xff, s);
	qt_check(reads(0, 0, 16 * BLOCK), "they are once they are ready");
	qt_check(writes(0, s, BLOCK, 32), "the flash works again");
	qt_check(image_ok(0), "and the image is as expected");

	/* Without a write buffer it goes word by word. */
	bind_with(0x2a, 0);
	if (!bound())
		return;
	contents(0);
	/* Twice as data, then 52 times busy: more than the driver looks at a
	 * stretch, twice. */
	start = qt_now();
	memset(data, 0, BLOCK);
	memset(want[0] + at + 4 * BLOCK, 0, BLOCK);
	qt_inject(c->device, 0, at + 4 * BLOCK, 0x10, 54);
	qt_check(op(0, UDI_X_BLK_OP_WRITE, at + 4 * BLOCK, BLOCK) == 1 && !qt_injections_left() &&
		 qt_now() - start > 1000000 && image_ok(0), "wait for a word that takes its time (%u us)",
		 (unsigned)((qt_now() - start) / 1000));
	bind_with(0x2c, 9);
	qt_check(!qt_bound("cfiflash") && mk_block_count() == first_unit, "nine kinds of erase blocks are refused");
	bind_with(0x13, 7);
	qt_check(!qt_bound("cfiflash") && mk_block_count() == first_unit, "an unknown command set is refused");
	bind_with(0x27, 24);
	qt_check(qt_bound("cfiflash") == 1, "a wrong size is ignored if the erase blocks fill the window");
	qt_unbind("cfiflash");
}

/* An AMD chip that gives up: DQ5 is set while DQ6 still toggles. */
static void amd_errors(void)
{
	const struct chip *c = chip();
	const uint32_t s = c->sector;

	if (!bound())
		return;
	/* Once as data and once as status, then the second read of the first
	 * look and both of the second. The driver must not look once more. */
	qt_inject(c->device, 0, s, 0x00, 2);
	qt_inject_also(c->device, 0, s, 0x60, 1);
	qt_inject_also(c->device, 0, s, 0x20, 1);
	qt_inject_also(c->device, 0, s, 0x60, 2);
	qt_check(op(0, UDI_X_BLK_OP_DISCARD, s, s) < 0 && qt_injections_left() == 1, "an erase error is reported");
	qt_inject(c->device, 0, s, 0, 0);
	qt_run(2000);			/* the model erases all the same */
	memset(want[0] + s, 0xff, s);
	qt_check(reads(0, s - 4 * BLOCK, 16 * BLOCK), "the flash is readable again");

	qt_check(writes(0, s, 3 * BLOCK, 50), "and writable");
	qt_check(image_ok(0), "the image is as expected");
	qt_unbind("cfiflash");
}

/* The image is read-only. Neither model says so before a write. */
static void read_only(void)
{
	const struct chip *c = chip();
	const uint32_t s = c->sector;

	if (!bound())
		return;
	qt_pattern(data, BLOCK, 40);
	qt_check(op(0, UDI_X_BLK_OP_WRITE, 5 * s, BLOCK) < 0, "a write to erased flash fails");
	qt_check(op(0, UDI_X_BLK_OP_WRITE, s, BLOCK) < 0, "a write over data fails");
	qt_check(op(0, UDI_X_BLK_OP_DISCARD, 0, s) < 0, "a discard fails");
	qt_check(op(0, UDI_X_BLK_OP_DISCARD, 6 * s, s) == (int)(s / BLOCK), "a discard of erased flash has nothing to do");
	qt_check(reads(0, 0, 16 * BLOCK) && reads(0, s, 16 * BLOCK) && reads(0, 5 * s, BLOCK), "all data is still there");
	qt_check(image_ok(0), "and in the image");
	qt_unbind("cfiflash");
}

/* The first register set of the node has nothing behind it. */
static void absent(void)
{
	if (bound())
		qt_check(reads(0, 0, 64 * BLOCK), "the second register set has the flash");
	qt_unbind("cfiflash");
}

/* ---- boards --------------------------------------------------------------- */

#define FLASH(id, ...) static const struct qt_device id = { \
	.name = "flash", .compatible = { "cfi-flash" }, .regs = { __VA_ARGS__ } }
#define BOARD(id, arch, type, ...) static const struct qt_board id = { \
	.name = type, .qemu = arch, .machine = type, .args = QT_LIST(__VA_ARGS__) }

FLASH(versatile_flash, { .base = 0x34000000, .size = 64 * MIB });
BOARD(versatilepb, "arm", "versatilepb", "-audio", "none");
FLASH(vexpress_flash, { .base = 0x40000000, .size = 64 * MIB }, { .base = 0x44000000, .size = 64 * MIB });
BOARD(vexpress, "arm", "vexpress-a9", "-audio", "none");
FLASH(ml605_flash, { .base = 0x86000000, .size = 32 * MIB });
BOARD(ml605, "microblazeel", "petalogix-ml605", "-net", "none");
FLASH(malta_flash, { .base = 0x1e000000, .size = 4 * MIB });
BOARD(malta, "mips", "malta", "-net", "none");
FLASH(sam460ex_flash, { .base = 0x4fff00000, .size = 1 * MIB });
BOARD(sam460ex, "ppc", "sam460ex", "-net", "none");
FLASH(pc_flash, { .base = 0xfff00000, .size = 1 * MIB });
BOARD(pc, "x86_64", "pc", "-net", "none");
FLASH(zynq_flash, { .base = 0xe2000000, .size = 64 * MIB });
BOARD(zynq, "arm", "xilinx-zynq-a9", "-net", "none");
FLASH(r2d_flash, { .base = 0, .size = 16 * MIB });
BOARD(r2d, "sh4", "r2d", "-net", "none", "-audio", "none");
/* Nothing is at the first address. */
FLASH(half_flash, { .base = 0x38000000, .size = 64 * MIB }, { .base = 0x34000000, .size = 64 * MIB });
/* The 8 MiB appear four times in 32 MiB. */
FLASH(musicpal_flash, { .base = 0xfe000000, .size = 32 * MIB });
BOARD(musicpal, "arm", "musicpal", "-net", "none", "-audio", "none");
FLASH(canon_flash, { .base = 0xf8000000, .size = 128 * MIB });
BOARD(canon, "arm", "canon-a1100", "-net", "none");

#define DRIVE(n) "-drive", "if=pflash,unit=" #n ",format=raw,file={dir}/flash" #n ".img"
#define REGION(n, blocks, size) "-global", "cfi.pflash02.num-blocks" #n "=" #blocks, \
	"-global", "cfi.pflash02.sector-length" #n "=" #size
#define CASE(case_name, on, device, ...) { \
	.name = case_name, .board = &on, .devices = QT_DEVICES(&device), .run = flash, \
	.prepare = prepare, .args = QT_LIST(__VA_ARGS__) }

const struct qt_case qt_cases[] = {
	CASE("versatilepb", versatilepb, versatile_flash, DRIVE(0)),
	CASE("vexpress", vexpress, vexpress_flash, DRIVE(0), DRIVE(1)),
	CASE("ml605", ml605, ml605_flash, DRIVE(0)),
	CASE("malta", malta, malta_flash, DRIVE(0)),
	CASE("sam460ex", sam460ex, sam460ex_flash, DRIVE(0)),
	CASE("pc", pc, pc_flash, DRIVE(0)),
	CASE("zynq", zynq, zynq_flash, DRIVE(0)),
	CASE("r2d", r2d, r2d_flash, DRIVE(0)),
	CASE("musicpal", musicpal, musicpal_flash, DRIVE(0)),
	/* The same with small erase blocks first, as in many real chips. */
	CASE("musicpal-boot", musicpal, musicpal_flash, DRIVE(0),
	     REGION(0, 1, 0x4000), REGION(1, 2, 0x2000), REGION(2, 1, 0x8000), REGION(3, 127, 0x10000)),
	CASE("canon", canon, canon_flash, "-device", "loader,file={dir}/flash0.img,addr=0xf8000000,force-raw=on"),
	{ .name = "intel-errors", .board = &ml605, .devices = QT_DEVICES(&ml605_flash), .run = errors,
	  .prepare = prepare, .args = QT_LIST(DRIVE(0)), .max_step_us = 20000 },
	{ .name = "amd-errors", .board = &r2d, .devices = QT_DEVICES(&r2d_flash), .run = amd_errors,
	  .prepare = prepare, .args = QT_LIST(DRIVE(0)) },
	{ .name = "intel-ro", .board = &versatilepb, .devices = QT_DEVICES(&versatile_flash), .run = read_only,
	  .prepare = prepare, .args = QT_LIST(DRIVE(0) ",readonly=on") },
	{ .name = "amd-ro", .board = &r2d, .devices = QT_DEVICES(&r2d_flash), .run = read_only,
	  .prepare = prepare, .args = QT_LIST(DRIVE(0) ",readonly=on") },
	{ .name = "absent", .board = &versatilepb, .devices = QT_DEVICES(&half_flash), .run = absent,
	  .prepare = prepare, .args = QT_LIST(DRIVE(0)),
	  .guest_errors = "the driver looks for flash at an address that nothing answers" },
	{0}
};
