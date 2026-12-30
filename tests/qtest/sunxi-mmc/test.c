/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_sunxi_mmc and udi_sdmmc against the H3's SD controller on orangepi-pc,
 * with a card of each addressing mode. All data moves by the controller's own
 * DMA. The test compares it with the image file.
 */
#include <string.h>
#include <udi.h>
#define UDI_X_BLK_VERSION 0x091
#include <udi_x_blk.h>
#include "boards/orangepi-pc.h"
#include "mk_block.h"

#define BLOCK	512u
#define COUNT	1024u			/* blocks with data at each end of the card */
#define RINT	0x38			/* raw interrupt status */
#define CRC	0x80			/* a data CRC error in it */

static uint8_t want[COUNT * BLOCK], got[COUNT * BLOCK + 16];
static unsigned blocks;

static void prepare(unsigned size_mb)
{
	uint8_t end[COUNT * BLOCK];

	blocks = size_mb * 2048;
	qt_pattern(want, sizeof want, 1);
	if (qt_fault("changed-card"))
		want[5 * BLOCK + 7] ^= 0x10;
	qt_save_sparse("card.img", want, sizeof want, (uint64_t)blocks * BLOCK);
	if (qt_fault("changed-card"))
		want[5 * BLOCK + 7] ^= 0x10;
	qt_pattern(end, sizeof end, 2);
	qt_patch("card.img", (uint64_t)(blocks - COUNT) * BLOCK, end, sizeof end);
}
static void prepare_sdsc(void) { prepare(64); }
static void prepare_sdhc(void) { prepare(4096); }

static bool reads(unsigned lba, unsigned count, const uint8_t *data)
{
	int n;

	memset(got, 0xee, sizeof got);
	n = mk_block_read(0, lba, count, got);
	return n == (int)count && !memcmp(got, data, count * BLOCK) && got[count * BLOCK] == 0xee;
}

static bool writes(unsigned lba, unsigned count, const uint8_t *data)
{
	memcpy(got, data, count * BLOCK);
	return mk_ramdisk_op(0, UDI_X_BLK_OP_WRITE, lba, count, got) == (int)count;
}

static void unbind_now(void)
{
	qt_unbind_start("sunximmc");
}

static void card(void)
{
	static const unsigned counts[] = { 1, 2, 7, 8, 9, 127, 128 };
	struct mk_block_info info;
	unsigned long interrupts;
	unsigned i, lba = 0;
	uint64_t start;
	int n;

	if (!qt_check(qt_bound("sunximmc") == 1 && qt_bound("sdmmc") == 1 &&
		      QT_WAIT(mk_block_count() == 1 && !mk_block_info(0, &info), 5000),
		      "controller, card and client are bound"))
		return;
	qt_check(info.blocks_lo == blocks && !info.blocks_hi && info.block_size == BLOCK, "%u blocks of %u bytes",
		 info.blocks_lo, info.block_size);

	for (i = 0; i < sizeof counts / sizeof *counts; i++) {
		qt_check(reads(lba, counts[i], want + lba * BLOCK), "read %u blocks at %u", counts[i], lba);
		lba += counts[i];
	}
	/* The model is done before the driver looks for the first time. Hide that
	 * once, so that the driver has to wait. It also polls every 10 ms. */
	interrupts = qt_interrupts("mmc0");
	start = qt_now();
	qt_inject("mmc0", 0, RINT, 0, 1);
	qt_check(reads(0, 8, want) && !qt_injections_left() && qt_interrupts("mmc0") > interrupts &&
		 qt_now() - start < 1000000, "an interrupt ends the wait for a read");
	qt_pattern(want, sizeof want, 2);
	qt_check(reads(blocks - 1, 1, want + (COUNT - 1) * BLOCK), "read the last block");
	qt_check(mk_block_read(0, blocks - 1, 2, got) == -3 && mk_block_read(0, blocks, 1, got) == -3,
		 "reading past the end is refused");

	qt_pattern(want, sizeof want, 3);
	for (i = lba = 0; i < sizeof counts / sizeof *counts; i++) {
		qt_check(writes(4096 + lba, counts[i], want + lba * BLOCK), "write %u blocks", counts[i]);
		lba += counts[i];
	}
	qt_check(mk_ramdisk_op(0, UDI_X_BLK_OP_FLUSH, 0, 0, NULL) == 0, "flush");
	qt_qemu_finish();
	qt_load("card.img", 4096 * BLOCK, got, lba * BLOCK);
	if (qt_fault("changed-write"))
		got[1000] ^= 1;
	qt_check(!memcmp(got, want, lba * BLOCK), "the image file has them");
	qt_load("card.img", 4095 * BLOCK, got, BLOCK);
	for (i = 0; i < BLOCK && !got[i]; i++)
		;
	qt_check(i == BLOCK, "the block before is untouched");
	qt_check(reads(4096 + 3, 61, want + 3 * BLOCK), "read them back");

	/* One CRC error is repaired by a repeat, or else reported. */
	qt_inject("mmc0", 0, RINT, CRC, 1);
	n = mk_block_read(0, 4096, 8, got);
	qt_check(!qt_injections_left() && (n < 0 || (n == 8 && !memcmp(got, want, 8 * BLOCK))),
		 "a CRC error gives no wrong data (%d)", n);
	qt_check(reads(4096, 8, want), "the next read works");
	qt_inject("mmc0", 0, RINT, CRC, ~0u);
	n = mk_block_read(0, 4096, 8, got);
	qt_check(n < 0, "repeated CRC errors are reported (%d)", n);
	qt_inject("mmc0", 0, RINT, 0, 0);
	qt_check(reads(4096, 8, want), "the next read works");

	/* This read is never seen to complete before the driver goes. */
	qt_inject("mmc0", 0, RINT, 0, ~0u);
	qt_hold_interrupts(true);
	qt_after(1000, unbind_now);
	n = mk_block_read(0, 0, 128, got);
	qt_check(n < 0, "unbinding ends a read that is under way (%d)", n);
	qt_check(QT_WAIT(qt_unbound(), 10000) && !qt_bound("sunximmc") && !qt_bound("sdmmc"),
		 "controller and card are unbound");
	qt_hold_interrupts(false);
	qt_run(10000);
}

#define CASE(kind) { .name = #kind, .board = &orangepi_pc, .devices = QT_DEVICES(&h3_mmc0), .run = card, \
		     .prepare = prepare_##kind, .args = QT_LIST("-drive", "if=sd,format=raw,file={dir}/card.img") }
const struct qt_case qt_cases[] = { CASE(sdsc), CASE(sdhc), {0} };
