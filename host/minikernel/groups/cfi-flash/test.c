/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The two banks of CFI flash of the RV64 and AArch64 virt boards. run.sh
 * makes the image of the second and compares it at the end. */
#include "group.h"
#include "mk_udi.h"
#include "mk_block.h"
#define UDI_X_BLK_VERSION 0x091
#include <udi.h>
#include <udi_x_blk.h>

#define MS	10000UL
#define SECTOR	262144U			/* erase block */
#define PER	(SECTOR / 512)		/* blocks in it */
#define MOST	2048U			/* blocks in one request */

static mk_u8 buf[MOST * 512];
static mk_u32 blocks;			/* in a bank */

/* For blkmap_mk.c, see build.sh. */
int cfi_may_write(void);
int
cfi_may_write(void)
{
	return 1;
}

static int
holds(mk_u32 seed, mk_u32 from, mk_u32 at, mk_u32 len)
{
	mk_u32 i;

	for (i = 0; i < len; i++)
		if (buf[at + i] != mk_pattern(seed, from + i))
			return 0;
	return 1;
}

static int
all(mk_u8 value, mk_u32 at, mk_u32 len)
{
	mk_u32 i;

	for (i = 0; i < len; i++)
		if (buf[at + i] != value)
			return 0;
	return 1;
}

static int
read(mk_u32 unit, mk_u32 lba, mk_u32 count)
{
	memset(buf, 0x55, sizeof buf);
	return mk_block_read(unit, lba, count, buf) == (int)count;
}

static int
write(mk_u32 unit, mk_u32 lba, mk_u32 count, mk_u32 seed)
{
	mk_u32 i;

	for (i = 0; i < count * 512; i++)
		buf[i] = mk_pattern(seed, i);
	return mk_ramdisk_op(unit, UDI_X_BLK_OP_WRITE, lba, count, buf) == (int)count;
}

static int
ready(void)
{
	return mk_block_count() == 2;
}

static int
bound(void)
{
	struct mk_block_info info[2];
	int i;

	if (!mk_wait(ready, MS))
		return mk_fail("cfi-flash: %u banks", mk_block_count());
	for (i = 0; i < 2; i++)
		if (mk_block_info((mk_u32)i, &info[i]) != 0 || info[i].block_size != 512 ||
		    info[i].blocks_hi != 0 || info[i].max_transfer != MOST)
			return mk_fail("cfi-flash: bank %d is not described", i);
	blocks = info[0].blocks_lo;
	if (info[1].blocks_lo != blocks)
		return mk_fail("cfi-flash: banks of %u and %u blocks", blocks, info[1].blocks_lo);
	return mk_pass("cfi-flash: 2 banks of %u blocks", blocks);
}

static int
reads(void)
{
	if (!read(1, 0, 2 * PER) || !holds(1, 0, 0, SECTOR) || !holds(2, 0, SECTOR, SECTOR) ||
	    !read(1, 2 * PER - 1, 3) || !holds(2, SECTOR - 512, 0, 512) || !all(0xFF, 512, 1024) ||
	    !read(1, 3 * PER + 5, 1) || !holds(3, 5 * 512, 0, 512) ||
	    !read(1, blocks - 8, 8) || !holds(4, 0, 0, 4096))
		return mk_fail("cfi-flash: read");
	if (mk_block_read(1, blocks - 1, 2, buf) != -3 || mk_block_read(1, blocks, 1, buf) != -3 ||
	    mk_ramdisk_op(1, UDI_X_BLK_OP_WRITE, blocks, 1, buf) != -3)
		return mk_fail("cfi-flash: a request past the end is not refused");
	return mk_pass("cfi-flash: read %u blocks of the image, none past the end", 2 * PER + 12);
}

static int
writes(void)
{
	int ok;

	ok = write(1, 2 * PER + 16, 64, 10) &&		/* erased: in place */
	     write(1, PER - 64, 128, 11) &&		/* over data, in two blocks */
	     mk_ramdisk_op(1, UDI_X_BLK_OP_WRITE_ZEROES, PER + 200, 32, 0) == 32 &&
	     /* one whole block, and one sector on each side that must stay */
	     mk_ramdisk_op(1, UDI_X_BLK_OP_DISCARD, 3 * PER - 1, PER + 2, 0) == PER + 2 &&
	     write(1, 5 * PER + 100, 600, 12) &&
	     write(1, blocks - 1, 1, 13) &&
	     mk_ramdisk_op(1, UDI_X_BLK_OP_FLUSH, 0, 0, 0) == 0;
	if (!ok)
		return mk_fail("cfi-flash: write, clear or discard");
	mk_pass("cfi-flash: wrote, cleared and discarded");
	if (!read(1, PER - 64, 128) || !holds(11, 0, 0, 65536) ||
	    !read(1, PER + 199, 34) || !holds(2, 199 * 512, 0, 512) || !all(0, 512, 32 * 512) ||
	    !holds(2, 232 * 512, 33 * 512, 512) ||
	    !read(1, 3 * PER - 1, PER + 1) || !all(0xFF, 0, SECTOR + 512) ||
	    !read(1, 5 * PER + 100, 600) || !holds(12, 0, 0, 307200))
		return mk_fail("cfi-flash: other data is read back");
	return mk_pass("cfi-flash: read it back");
}

static int
refused(void)
{
	if (write(1, 2 * PER, 1, 10) || write(1, 0, 1, 10) ||
	    mk_ramdisk_op(1, UDI_X_BLK_OP_DISCARD, 0, PER, 0) >= 0)
		return mk_fail("cfi-flash: read-only flash claims to be written");
	if (!read(1, 0, PER) || !holds(1, 0, 0, SECTOR) || !read(1, 2 * PER, 1) || !all(0xFF, 0, 512))
		return mk_fail("cfi-flash: read-only flash has changed");
	return mk_pass("cfi-flash: writes to read-only flash fail and change nothing");
}

/* This bank is all zeroes at first. */
static int
first_bank(void)
{
	char request[80];

	if (!write(0, 3 * PER + 9, 700, 20))
		return mk_fail("cfi-flash: write to the first bank");
	udi_snprintf(request, sizeof request, "bank 0 has pattern 20 at %u, %u bytes",
		    (3 * PER + 9) * 512, 700 * 512);
	return mk_host(request, 0, 0) &&
	       mk_pass("cfi-flash: the host sees the data in the first bank");
}

static int
unbind(void)
{
	const mk_plat_dev_t *d = mk_plat_by_compatible("cfi-flash", 0);
	const volatile mk_u8 *p;
	mk_u32 i;

	if (!mk_unbind("cfiflash", MS) || mk_bound("cfiflash") || mk_bound("blkmap"))
		return mk_fail("cfi-flash: unbind");
	/* The flash must be readable as memory, for firmware too. */
	p = mk_mmio_map(d->reg[1].base, d->reg[1].size);
	for (i = 0; p != 0 && i < 4096; i++)
		if (p[i] != mk_pattern(1, i))
			return mk_fail("cfi-flash: not in array mode after unbind");
	return mk_pass("cfi-flash: unbound, and the flash is in array mode");
}

static void
test(void)
{
	mk_udi_report();
	if (!bound() || !reads())
		return;
	if (mk_variant()[0] != 0 ? !refused() : !writes())
		return;
	if (first_bank())
		unbind();
}

MK_GROUP = { .name = "cfi-flash", .test = test, .skip = "blkpart",
	     .compatible = "cfi-flash" };
