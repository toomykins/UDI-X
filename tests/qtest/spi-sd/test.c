/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_spisd between udi_sdmmc and the driver of an SPI controller, with the SD
 * card that QEMU puts on the SPI bus of a board. The test compares what goes
 * through all three with the image file.
 */
#include <string.h>
#include <udi.h>
#define UDI_X_BLK_VERSION 0x091
#include <udi_x_blk.h>
#include "boards.h"
#include "mk_block.h"

#define BLOCK	512u
#define COUNT	512u			/* blocks with data at each end of a card */
#define RANGE	(-3)			/* mk_block_read: beyond the end */

/* ---- cards ------------------------------------------------------------------- */

static uint8_t want[COUNT * BLOCK], got[COUNT * BLOCK + 16];

static void make_card(const char *name, unsigned size_mb, uint32_t seed)
{
	static uint8_t data[COUNT * BLOCK];

	qt_pattern(data, sizeof data, seed);
	if (qt_fault("changed-card"))
		data[5 * BLOCK + 7] ^= 0x10;
	qt_save_sparse(name, data, sizeof data, (uint64_t)size_mb << 20);
	qt_pattern(data, sizeof data, seed + 1);
	qt_patch(name, ((uint64_t)size_mb << 20) - sizeof data, data, sizeof data);
}
static void prepare_sdsc(void) { make_card("card.img", 64, 1); }
static void prepare_2g(void) { make_card("card.img", 2048, 1); }
static void prepare_sdhc(void) { make_card("card.img", 4096, 1); }
static void prepare_other(void) { make_card("card.img", 64, 1); make_card("other.img", 4096, 21); }

static unsigned card_blocks(unsigned unit)
{
	struct mk_block_info info;

	return !mk_block_info(unit, &info) && !info.blocks_hi && info.block_size == BLOCK ? info.blocks_lo : 0;
}

/* The client numbers units in bind order and does not use a number again. */
static bool ready(unsigned units)
{
	return qt_check(qt_bound("spisd") == 1 && qt_bound("sdmmc") == 1 &&
			QT_WAIT(mk_block_count() == units && card_blocks(units - 1), 5000),
			"slot, card driver and client are bound");
}

static bool reads(unsigned unit, unsigned lba, unsigned count, const uint8_t *data)
{
	int n;

	memset(got, 0xee, sizeof got);
	n = mk_block_read(unit, lba, count, got);
	return n == (int)count && !memcmp(got, data, count * BLOCK) && got[count * BLOCK] == 0xee;
}

static bool writes(unsigned lba, unsigned count, const uint8_t *data)
{
	memcpy(got, data, count * BLOCK);
	return mk_ramdisk_op(0, UDI_X_BLK_OP_WRITE, lba, count, got) == (int)count;
}

/* The image file holds these blocks, after what QEMU still had to write. */
static bool on_card(unsigned lba, unsigned count, const uint8_t *data)
{
	qt_qemu_finish();
	qt_load("card.img", (uint64_t)lba * BLOCK, got, count * BLOCK);
	return !memcmp(got, data, count * BLOCK);
}

/* ---- checks ------------------------------------------------------------------ */

static const unsigned counts[] = { 1, 2, 3, 4, 5, 7, 8, 9, 31, 63, 64 };
#define N_COUNTS (sizeof counts / sizeof *counts)

/* False without interrupts: at the pace of timers the rest takes too long. */
static bool data(unsigned blocks)
{
	static uint8_t zeroes[BLOCK], ones[24 * BLOCK];
	unsigned long interrupts = qt_interrupts(NULL);
	unsigned i, lba = 0;
	uint64_t start = qt_now();
	struct mk_block_info info;
	int n;

	qt_check(card_blocks(0) == blocks && !mk_block_info(0, &info) && info.max_transfer == 64,
		 "%u blocks, up to %u at once", card_blocks(0), info.max_transfer);
	qt_pattern(want, sizeof want, 1);
	for (i = 0; i < N_COUNTS; i++) {
		qt_check(reads(0, lba, counts[i], want + lba * BLOCK), "read %u blocks at %u", counts[i], lba);
		lba += counts[i];
	}
	/* Neither driver may depend on its timer. */
	interrupts = qt_interrupts(NULL) - interrupts;
	if (!qt_check(interrupts >= lba * BLOCK / 8 && qt_now() - start < 50000000, "%lu interrupts, in %u us",
		      interrupts, (unsigned)((qt_now() - start) / 1000)))
		return false;
	qt_pattern(want, sizeof want, 2);
	qt_check(reads(0, blocks - 64, 64, want + (COUNT - 64) * BLOCK), "read the last 64 blocks");
	qt_check(mk_block_read(0, blocks - 1, 2, got) == RANGE && mk_block_read(0, blocks, 1, got) == RANGE,
		 "reading past the end is refused");

	qt_pattern(want, sizeof want, 3);
	for (i = lba = 0; i < N_COUNTS; i++) {
		qt_check(writes(4096 + lba, counts[i], want + lba * BLOCK), "write %u blocks", counts[i]);
		lba += counts[i];
	}
	qt_check(mk_ramdisk_op(0, UDI_X_BLK_OP_FLUSH, 0, 0, NULL) == 0, "flush");
	if (qt_fault("changed-write"))
		want[1000] ^= 1;
	qt_check(on_card(4096, lba, want), "the image file has all %u blocks", lba);
	if (qt_fault("changed-write"))
		want[1000] ^= 1;
	qt_check(on_card(4095, 1, zeroes) && on_card(4096 + lba, 1, zeroes), "the blocks around them are untouched");
	qt_check(reads(0, 4096 + 3, 61, want + 3 * BLOCK), "read some of them back");

	/* QEMU's card fills what is erased with ones. */
	memset(ones, 0xff, sizeof ones);
	n = mk_ramdisk_op(0, UDI_X_BLK_OP_DISCARD, 4096 + 10, 24, NULL);
	qt_check(n == 24 && on_card(4096 + 10, 24, ones) && on_card(4096, 10, want) &&
		 on_card(4096 + 34, 30, want + 34 * BLOCK), "24 blocks are erased and no others (%d)", n);
	qt_check(writes(blocks - 64, 64, want) && on_card(blocks - 64, 64, want), "write the last 64 blocks");
	return true;
}

/* What a read or write of one block looks like in bytes: a command with a gap
 * before it, its response after another byte, and for a write 3 bytes, the
 * block and its CRC before the answer. */
#define TO_R1		8
#define AFTER_R1	9		/* the rest of that transfer */
#define TO_ANSWER	(AFTER_R1 + 2 + BLOCK + 2)

static void start_again(void) { qt_inject("ssi0", 0, SR, 0, 0); }

/* Errors that the card driver's repeats repair, or do not. */
static void errors(void)
{
	static const struct { uint8_t r1; const char *what; } answers[] = {
		{ 0x08, "a command with a wrong CRC" }, { 0x04, "an illegal command" }, { 0xff, "no response" },
		{ 0x40, "a parameter error" },
	};
	unsigned i;

	qt_pattern(want, sizeof want, 1);
	for (i = 0; i < sizeof answers / sizeof *answers; i++) {
		CARD_SAYS(0xff, TO_R1);
		THEN_SAYS(answers[i].r1, answers[i].r1 == 0xff ? AFTER_R1 + 1 : 1);
		qt_check(reads(0, 9 + i, 1, want + (9 + i) * BLOCK) && !qt_injections_left(), "a read survives %s",
			 answers[i].what);
	}
	CARD_SAYS(0xff, TO_R1);
	THEN_SAYS(0x00, 1);
	THEN_SAYS(0xff, 1);
	THEN_SAYS(0x04, 1);
	qt_check(reads(0, 40, 1, want + 40 * BLOCK) && !qt_injections_left(), "and an error token instead of data");
	CARD_SAYS(0xff, TO_R1);
	THEN_SAYS(0x00, 1);
	THEN_SAYS(0xfe, 2);
	qt_check(reads(0, 41, 1, want + 41 * BLOCK) && !qt_injections_left(), "and data with a wrong CRC");

	qt_pattern(want, sizeof want, 4);
	for (i = 0; i < 2; i++) {
		CARD_SAYS(0xff, TO_R1);
		THEN_SAYS(0x00, 1);
		THEN_SAYS(0xff, TO_ANSWER);
		THEN_SAYS(i ? 0xed : 0xeb, 1);
		qt_check(writes(8192 + i, 1, want + i * BLOCK) && !qt_injections_left() &&
			 on_card(8192 + i, 1, want + i * BLOCK), "a write survives a block refused with %s",
			 i ? "a write error" : "a CRC error");
	}
	/* The controller stops. Its driver gives up after some ms. */
	qt_inject("ssi0", 0, SR, 0x03, ~0u);
	qt_after(8000, start_again);
	qt_check(reads(0, 8192, 1, want), "a read survives a controller that stops for a while");
	qt_check(writes(8200, 64, want) && reads(0, 8200, 64, want) && on_card(8200, 64, want),
		 "the card works as before");
}

static const char *controller(void) { return qt_case->board == &sifive_u ? "sfspi" : "pl022"; }
static void unbind_now(void) { qt_unbind_start(controller()); }

/* The card driver lets its command finish before it goes. */
static void unbind_busy(void)
{
	int n;

	qt_pattern(want, sizeof want, 1);
	qt_after(0, unbind_now);
	memset(got, 0xee, sizeof got);
	n = mk_block_read(0, 0, 64, got);
	qt_check(n < 0 || (n == 64 && !memcmp(got, want, 64 * BLOCK)), "a read ends while its driver unbinds (%d)", n);
	qt_check(QT_WAIT(qt_unbound(), 1000) && !qt_bound("spisd") && !qt_bound("sdmmc") && !qt_bound(controller()),
		 "controller, slot and card are unbound");
	qt_check(!selected(), "the card is not selected");
}

/* ---- cases ------------------------------------------------------------------- */

static void run_sdsc(void)
{
	if (!ready(1) || !data(64 * 2048))
		return;
	unbind_busy();
	qt_rescan();
	if (!ready(2))
		return;
	qt_pattern(want, sizeof want, 3);
	qt_check(reads(1, 64 * 2048 - 64, 64, want), "bound again, it reads what was written before");
}
static void run_errors(void) { if (ready(1)) errors(); }

/* Capacities that a card describes in other ways, and an older card. */
static void run_2g(void) { if (ready(1)) data(2048u * 2048); }
static void run_v1(void) { if (ready(1)) data(64 * 2048); }
static void run_sdhc(void)
{
	if (!ready(1) || !data(4096u * 2048))
		return;
	unbind_busy();
}

static void run_empty(void)
{
	struct mk_block_info info;

	qt_check(qt_bound("spisd") == 1 && qt_bound("sdmmc") == 1 && mk_block_count() == 1,
		 "the drivers are bound without a card");
	qt_run(2000000);
	qt_check(mk_block_info(0, &info) < 0 && mk_block_read(0, 0, 1, got) < 0, "there is no medium to read");
	qt_check(!selected(), "nobody is selected");
}

static void run_changed(void)
{
	uint64_t start;
	int n;

	if (!ready(1))
		return;
	qt_pattern(want, sizeof want, 1);
	qt_check(reads(0, 0, 8, want), "the card reads");
	qt_qmp("{\"execute\": \"eject\", \"arguments\": {\"device\": \"sd0\", \"force\": true}}");
	start = qt_now();
	n = mk_block_read(0, 0, 8, got);
	qt_check(n < 0 && qt_now() - start < 1000000000, "without the card a read fails (%d, %u ms)", n,
		 (unsigned)((qt_now() - start) / 1000000));
	memset(got, 0, BLOCK);
	n = mk_ramdisk_op(0, UDI_X_BLK_OP_WRITE, 0, 1, got);
	qt_check(n < 0, "and a write (%d)", n);

	qt_qmp("{\"execute\": \"blockdev-change-medium\", \"arguments\": {\"device\": \"sd0\", \"format\": \"raw\", "
	       "\"filename\": \"%s\"}}", qt_path("other.img"));
	n = mk_block_read(0, 0, 8, got);
	qt_check(n < 0, "the first read from another card fails (%d)", n);
	qt_check(QT_WAIT(card_blocks(0) == 4096u * 2048, 5000), "but it is noticed: %u blocks", card_blocks(0));
	qt_pattern(want, sizeof want, 21);
	qt_check(reads(0, 100, 64, want + 100 * BLOCK), "and reads");
}

#define CARD	"-drive", "if=sd,index=0,id=sd0,format=raw,file={dir}/card.img"
#define CASE(name_, board_, device, kind, ...) { .name = name_, .board = &board_, .devices = QT_DEVICES(&device), \
	.run = run_##kind, .prepare = prepare_##kind, .args = QT_LIST(CARD, ##__VA_ARGS__) }
const struct qt_case qt_cases[] = {
	CASE("lm3s-sdsc", lm3s6965evb, lm3s_card, sdsc),
	CASE("sifive-sdsc", sifive_u, fu540_qspi2, sdsc),
	CASE("sifive-sdhc", sifive_u, fu540_qspi2, sdhc),
	CASE("lm3s-2g", lm3s6965evb, lm3s_card, 2g),
	CASE("lm3s-sdhc", lm3s6965evb, lm3s_card, sdhc),
	{ .name = "lm3s-v1", .board = &lm3s6965evb, .devices = QT_DEVICES(&lm3s_card), .run = run_v1,
	  .prepare = prepare_sdsc, .args = QT_LIST(CARD, "-global", "sd-card.spec_version=1"),
	  .guest_errors = "only CMD8 tells an old card from a new one" },
	{ .name = "lm3s-errors", .board = &lm3s6965evb, .devices = QT_DEVICES(&lm3s_card), .run = run_errors,
	  .prepare = prepare_sdsc, .args = QT_LIST(CARD),
	  .guest_errors = "CMD12 ends what the test spoilt, which QEMU's card has mostly done already" },
	{ .name = "lm3s-empty", .board = &lm3s6965evb, .devices = QT_DEVICES(&lm3s_card), .run = run_empty },
	{ .name = "sifive-empty", .board = &sifive_u, .devices = QT_DEVICES(&fu540_qspi2), .run = run_empty },
	{ .name = "lm3s-changed", .board = &lm3s6965evb, .devices = QT_DEVICES(&lm3s_card), .run = run_changed,
	  .prepare = prepare_other, .args = QT_LIST(CARD),
	  .guest_errors = "the drivers cannot know that the card is another one" },
	{0}
};
