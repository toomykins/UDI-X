/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_sunxi_mmc and udi_sdmmc against the SD controllers of the H3
 * (orangepi-pc), the A10 (cubieboard) and the R40 (bpim2u), with a card of
 * each addressing mode. All data moves by the controller's own DMA. The test
 * compares it with the image file.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <udi.h>
#define UDI_X_BLK_VERSION 0x091
#include <udi_x_blk.h>
#include "boards/bpim2u.h"
#include "boards/cubieboard.h"
#include "boards/orangepi-pc.h"
#include "mk_block.h"

#define BLOCK	512u
#define COUNT	1024u			/* blocks with data at each end of the card */
#define RINT	0x38			/* raw interrupt status */
#define CRC	0x80			/* a data CRC error in it */
#define CLKCR	0x04			/* card clock */
#define CMD	0x18
#define NTSR	0x5c			/* bit 31: the A64's sample timing */
#define SAMP_DL	0x144			/* bit 7: the delay is the one given */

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

/* The R40 has the controller of the A64, with a sample timing of its own. The
 * mask in bit 31 of CLKCR may stay only for the time of a clock change. */
static void check_timing(uint32_t base)
{
	qt_check(qt_read(base + NTSR, 4, QT_LITTLE) >> 31 && qt_read(base + SAMP_DL, 4, QT_LITTLE) == 0x80 &&
		 qt_read(base + CLKCR, 4, QT_LITTLE) >> 16 == 1,
		 "the new timing mode is set and the card clock runs");
}

/* QEMU's trace has every register write. In each update of the card clock
 * DATA0 has to be masked, and in every other command it must not be. */
static void check_mask(uint32_t base)
{
	const uint32_t start = 1u << 31, update = 1u << 21, mask = 1u << 31;
	unsigned updates = 0, commands = 0, wrong = 0, others = 0;
	uint32_t clock = 0;
	char line[256];
	FILE *f;

	qt_qemu_finish();
	f = fopen(qt_path("guest-errors.log"), "r");
	if (!f)
		qt_fatal("QEMU's log cannot be read");
	while (fgets(line, sizeof line, f)) {
		const char *addr = strstr(line, " addr 0x"), *value = strstr(line, " value 0x");
		uint32_t a, v;

		if (strncmp(line, "memory_region_ops_write ", 24) || !addr || !value) {
			others++;
			qt_log("QEMU: %s", line);
			continue;
		}
		a = (uint32_t)strtoul(addr + 6, NULL, 16);
		v = (uint32_t)strtoul(value + 7, NULL, 16);
		if (a == base + CLKCR)
			clock = v;
		if (a != base + CMD || !(v & start))
			continue;
		updates += !!(v & update);
		commands += !(v & update);
		wrong += !(v & update) != !(clock & mask);
	}
	fclose(f);
	qt_check(updates > 2 && commands > 20 && !wrong,
		 "DATA0 is masked in %u clock updates and in none of %u commands", updates, commands);
	qt_check(!others, "no complaint of the model");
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
	if (qt_case->board == &bpim2u)
		check_timing(R40_MMC(0));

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
	if (qt_case->board == &bpim2u)
		check_mask(R40_MMC(0));
}

/* Two controllers of the R40 at once. The sizes tell the cards apart. */
static void prepare_slots(void)
{
	qt_pattern(want, 128 * BLOCK, 4);
	qt_save_sparse("slot1.img", want, 128 * BLOCK, 64 << 20);
	qt_pattern(want, 128 * BLOCK, 5);
	qt_save_sparse("slot3.img", want, 128 * BLOCK, 128 << 20);
}

static void slots(void)
{
	static const struct { const char *device, *image; unsigned mb; } slot[2] = {
		{ "mmc1", "slot1.img", 64 }, { "mmc3", "slot3.img", 128 },
	};
	struct mk_block_info info;
	unsigned long interrupts;
	unsigned i, unit;
	uint64_t start;

	if (!qt_check(qt_bound("sunximmc") == 2 && QT_WAIT(mk_block_count() == 2, 5000), "two controllers are bound"))
		return;
	for (i = 0; i < 2; i++) {
		for (unit = 0; unit < 2; unit++)
			if (!mk_block_info(unit, &info) && info.blocks_lo == slot[i ^ qt_fault("wrong-slot")].mb * 2048)
				break;
		if (!qt_check(unit < 2, "a card of %u MiB", slot[i].mb))
			return;
		qt_pattern(want, 128 * BLOCK, 4 + i);
		memset(got, 0, sizeof got);
		interrupts = qt_interrupts(slot[i].device);
		start = qt_now();
		qt_inject(slot[i].device, 0, RINT, 0, 1);	/* see card() */
		qt_check(mk_block_read(unit, 0, 128, got) == 128 && !memcmp(got, want, 128 * BLOCK),
			 "%s reads its own card", slot[i].device);
		qt_check(!qt_injections_left() && qt_interrupts(slot[i].device) > interrupts &&
			 qt_now() - start < 1000000, "an interrupt ended the wait");
		check_timing(R40_MMC(i ? 3 : 1));
		qt_pattern(want, 128 * BLOCK, 6 + i);
		memcpy(got, want, 128 * BLOCK);
		qt_check(mk_ramdisk_op(unit, UDI_X_BLK_OP_WRITE, 1000, 128, got) == 128 &&
			 mk_ramdisk_op(unit, UDI_X_BLK_OP_FLUSH, 0, 0, NULL) == 0, "and is written");
	}
	qt_unbind("sunximmc");
	qt_qemu_finish();
	for (i = 0; i < 2; i++) {
		qt_pattern(want, 128 * BLOCK, 6 + i);
		qt_load(slot[i].image, 1000 * BLOCK, got, 128 * BLOCK);
		qt_check(!memcmp(got, want, 128 * BLOCK), "%s has what was written", slot[i].image);
	}
}

#define CASE(case_name, on, device, kind) { \
	.name = case_name, .board = &on, .devices = QT_DEVICES(&device), .run = card, .prepare = prepare_##kind, \
	.args = QT_LIST("-drive", "if=sd,format=raw,file={dir}/card.img") }
const struct qt_case qt_cases[] = {
	CASE("sdsc", orangepi_pc, h3_mmc0, sdsc),
	CASE("sdhc", orangepi_pc, h3_mmc0, sdhc),
	CASE("a10", cubieboard, a10_mmc0, sdsc),
	/* Writes appear in the log for guest errors. check_mask() looks for real ones. */
	{ .name = "r40", .board = &bpim2u, .devices = QT_DEVICES(&r40_mmc0), .run = card, .prepare = prepare_sdhc,
	  .args = QT_LIST("-drive", "if=sd,format=raw,file={dir}/card.img", "-trace", "memory_region_ops_write"),
	  .guest_errors = "they are the trace of writes" },
	{ .name = "r40-slots", .board = &bpim2u, .devices = QT_DEVICES(&r40_mmc1, &r40_mmc3), .run = slots,
	  .prepare = prepare_slots, .args = QT_LIST("-drive", "if=sd,index=1,format=raw,file={dir}/slot1.img",
						    "-drive", "if=sd,index=3,format=raw,file={dir}/slot3.img") },
	{0}
};
