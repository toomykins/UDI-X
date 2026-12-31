/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_pl181 and udi_sdmmc against the PL181 of two Arm boards. All data goes
 * through the FIFO. The test compares it with the image files.
 */
#include <string.h>
#include <udi.h>
#define UDI_X_BLK_VERSION 0x091
#include <udi_x_blk.h>
#include "boards.h"
#include "mk_block.h"

#define BLOCK	512u
#define COUNT	1024u			/* blocks with data at each end of a card */
#define IO	(-5)			/* mk_block_read: an error, */
#define RANGE	(-3)			/* beyond the end */

/* STATUS. Injected errors come with "response received", as the driver looks
 * for that first. */
#define RESPONSE	0x40u
#define DATA_CRC	0x02u
#define DATA_TIMEOUT	0x08u
#define UNDERRUN	0x10u
#define OVERRUN		0x20u

/* Without its interrupt. */
static const struct qt_device mmc0_polled = {
	.name = "mmc0", .compatible = { "arm,pl180", "arm,primecell" },
	.regs = { { .base = 0x10005000, .size = 0x1000, .widths = 4 } },
	.attrs = { QT_U32("plat_clock_frequency", 24000000) },
};

/* ---- cards ------------------------------------------------------------------- */

static uint8_t want[COUNT * BLOCK], got[COUNT * BLOCK + 16];

static void make_card(const char *name, unsigned size_mb, uint32_t seed)
{
	uint8_t data[COUNT * BLOCK];

	qt_pattern(data, sizeof data, seed);
	if (qt_fault("changed-card"))
		data[5 * BLOCK + 7] ^= 0x10;
	qt_save_sparse(name, data, sizeof data, (uint64_t)size_mb << 20);
	qt_pattern(data, sizeof data, seed + 1);
	qt_patch(name, ((uint64_t)size_mb << 20) - sizeof data, data, sizeof data);
}
static void prepare_sdsc(void) { make_card("card.img", 64, 1); }
static void prepare_sdhc(void) { make_card("card.img", 4096, 1); }
static void prepare_two(void) { make_card("card.img", 64, 1); make_card("card1.img", 4096, 11); }

static unsigned card_blocks(unsigned unit)
{
	struct mk_block_info info;

	return !mk_block_info(unit, &info) && !info.blocks_hi && info.block_size == BLOCK ? info.blocks_lo : 0;
}

/* The client numbers units in bind order and does not use a number again. */
static bool ready(unsigned controllers, unsigned units)
{
	return qt_check(qt_bound("pl181") == controllers && qt_bound("sdmmc") == controllers &&
			QT_WAIT(mk_block_count() == units && card_blocks(units - 1), 5000),
			"%u controller(s), with card driver and client, are bound", controllers);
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

static void data(unsigned blocks)
{
	unsigned long interrupts = qt_interrupts("mmc0");
	unsigned i, lba = 0;
	uint64_t start = qt_now();
	struct mk_block_info info;

	qt_check(card_blocks(0) == blocks && !mk_block_info(0, &info) && info.max_transfer == 64,
		 "%u blocks, up to %u at once", card_blocks(0), info.max_transfer);
	qt_pattern(want, sizeof want, 1);
	for (i = 0; i < N_COUNTS; i++) {
		qt_check(reads(0, lba, counts[i], want + lba * BLOCK), "read %u blocks at %u", counts[i], lba);
		lba += counts[i];
	}
	/* The driver also looks every 10 ms. It must not depend on that. */
	interrupts = qt_interrupts("mmc0") - interrupts;
	qt_check(interrupts >= N_COUNTS && qt_now() - start < 5000000, "%lu interrupts, in %u us", interrupts,
		 (unsigned)((qt_now() - start) / 1000));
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
	memset(want + COUNT * BLOCK - BLOCK, 0, BLOCK);
	qt_check(on_card(4095, 1, want + COUNT * BLOCK - BLOCK) &&
		 on_card(4096 + lba, 1, want + COUNT * BLOCK - BLOCK), "the blocks around them are untouched");
	qt_check(reads(0, 4096 + 3, 61, want + 3 * BLOCK), "read some of them back");
}

/* The next command that moves data meets an error. Its interrupt handler and
 * then the region each read STATUS once. A write looks again before the first
 * word. Whatever follows sees the real status. */
#define FAIL_READ	2
#define FAIL_WRITE	3

static uint32_t error_bits;

/* Hit the repeats of the card driver as well. It asks for the card's state
 * before each, which takes two reads of STATUS. */
static void again(void)
{
	qt_inject("mmc0", 0, STATUS, RESPONSE | error_bits, 2 + FAIL_READ);
	qt_after(1000, again);
}

static void errors(void)
{
	static const struct { uint32_t bit; const char *name; } kinds[] = {
		{ DATA_CRC, "a CRC error" }, { DATA_TIMEOUT, "a timeout" }, { OVERRUN, "an overrun" },
	};
	unsigned i, clock = reg(CLOCK) & 0xff;

	qt_pattern(want, sizeof want, 3);
	for (i = 0; i < sizeof kinds / sizeof *kinds; i++) {
		qt_inject("mmc0", 0, STATUS, RESPONSE | kinds[i].bit, FAIL_READ);
		qt_check(reads(0, 4096, 64, want) && !qt_injections_left(), "a read of 64 blocks survives %s",
			 kinds[i].name);
		qt_inject("mmc0", 0, STATUS, RESPONSE | kinds[i].bit, FAIL_READ);
		qt_check(reads(0, 4096 + 9, 1, want + 9 * BLOCK) && !qt_injections_left(), "so does one of 1 block");
	}
	/* The card clock is MCLK / (2 * (divider + 1)). QEMU keeps the divider. */
	qt_check(clock == 0 && (reg(CLOCK) & 0xff) == 3, "two overruns took the clock divider from %u to %u", clock,
		 reg(CLOCK) & 0xff);

	qt_pattern(want, sizeof want, 4);
	qt_inject("mmc0", 0, STATUS, RESPONSE | UNDERRUN, FAIL_WRITE);
	qt_check(writes(8192, 64, want) && !qt_injections_left() && on_card(8192, 64, want),
		 "a write of 64 blocks survives an underrun");
	qt_inject("mmc0", 0, STATUS, RESPONSE | DATA_CRC, FAIL_WRITE);
	qt_check(writes(8300, 1, want + BLOCK) && !qt_injections_left() && on_card(8300, 1, want + BLOCK),
		 "a write of 1 block survives a CRC error");
}

static void lasting_error(unsigned unit)
{
	int n;

	error_bits = DATA_CRC;
	qt_inject("mmc0", 0, STATUS, RESPONSE | error_bits, FAIL_READ);
	qt_after(500, again);
	n = mk_block_read(unit, 8192, 8, got);
	qt_check(n == IO, "an error that stays is reported (%d)", n);
}

/* From here on the data arrives. Interrupts are still kept back. */
static void unbind_now(void)
{
	qt_inject("mmc0", 0, STATUS, 0, 0);
	qt_unbind_start("pl181");
}

/* The card driver lets its command finish before it goes. pl181-slot has a
 * client that does not. */
static void unbind_busy(void)
{
	int n;

	qt_pattern(want, sizeof want, 1);
	qt_inject("mmc0", 0, STATUS, RESPONSE, ~0u);
	qt_hold_interrupts(true);
	qt_after(15000, unbind_now);
	memset(got, 0xee, sizeof got);
	n = mk_block_read(0, 0, 64, got);
	qt_check(n < 0 || (n == 64 && !memcmp(got, want, 64 * BLOCK)), "a read ends while its driver unbinds (%d)", n);
	qt_check(QT_WAIT(qt_unbound(), 1000) && !qt_bound("pl181") && !qt_bound("sdmmc"),
		 "controller and card are unbound");
	qt_hold_interrupts(false);
	qt_check(!reg(POWER) && !reg(CLOCK) && !reg(MASK0) && !reg(MASK1), "the slot is off, its interrupts masked");
	qt_run(20000);
}

/* ---- cases ------------------------------------------------------------------- */

static void run_sdsc(void)
{
	if (!ready(1, 1))
		return;
	data(64 * 2048);
	errors();
	unbind_busy();
	qt_rescan();
	if (!ready(1, 2))
		return;
	qt_pattern(want, sizeof want, 4);
	qt_check(reads(1, 8192, 64, want), "bound again, it reads what was written before");
	lasting_error(1);
}

static void run_sdhc(void)
{
	if (!ready(1, 1))
		return;
	data(4096u * 2048);
	unbind_busy();
}

/* Both controllers, of which only the second is used at first. */
static void run_two(void)
{
	unsigned long first;

	if (!ready(2, 2))
		return;
	qt_check(card_blocks(0) == 64 * 2048 && card_blocks(1) == 4096u * 2048, "each has its own card");
	first = qt_interrupts("mmc0");
	qt_pattern(want, sizeof want, 11);
	qt_check(reads(1, 100, 64, want + 100 * BLOCK) && qt_interrupts("mmc0") == first && qt_interrupts("mmc1"),
		 "the second reads its card and does not disturb the first");
	qt_pattern(want, sizeof want, 1);
	qt_check(reads(0, 100, 64, want + 100 * BLOCK), "the first reads its card");
}

static void run_polled(void)
{
	if (!ready(1, 1))
		return;
	qt_pattern(want, sizeof want, 1);
	qt_check(reads(0, 0, 64, want) && reads(0, 64, 1, want + 64 * BLOCK), "it reads by polling");
	qt_pattern(want, sizeof want, 3);
	qt_check(writes(4096, 64, want) && on_card(4096, 64, want), "it writes by polling");
	qt_check(!qt_interrupts(NULL), "there was no interrupt");
}

/* An empty slot, a card that is pulled out, and a device that is another. */
static void run_empty(void)
{
	struct mk_block_info info;

	qt_check(qt_bound("pl181") == 1 && qt_bound("sdmmc") == 1 && mk_block_count() == 1,
		 "the drivers are bound without a card");
	qt_run(2000000);
	qt_check(mk_block_info(0, &info) < 0 && mk_block_read(0, 0, 1, got) < 0, "there is no medium to read");

	qt_inject("mmc0", 0, ID0, 0x80, 1);
	qt_rescan();
	qt_check(!qt_injections_left() && qt_bound("pl181") == 1, "a PL180 is accepted");
	qt_inject("mmc0", 0, ID0, 0x90, 1);
	qt_rescan();
	qt_check(!qt_injections_left() && !qt_bound("pl181") && !qt_bound("sdmmc"), "another PrimeCell is refused");
}

static void run_removed(void)
{
	uint64_t start;
	int n;

	if (!ready(1, 1))
		return;
	qt_pattern(want, sizeof want, 1);
	qt_check(reads(0, 0, 8, want), "the card reads");
	qt_qmp("{\"execute\": \"eject\", \"arguments\": {\"device\": \"sd0\", \"force\": true}}");
	start = qt_now();
	n = mk_block_read(0, 0, 8, got);
	qt_check(n < 0 && qt_now() - start < 1000000000, "without the card a read fails (%d, %u ms)", n,
		 (unsigned)((qt_now() - start) / 1000000));
	n = mk_ramdisk_op(0, UDI_X_BLK_OP_WRITE, 0, 1, got);
	qt_check(n < 0, "and a write (%d)", n);
}

#define CARD(unit, file) "-drive", "if=sd,index=" unit ",id=sd" unit ",format=raw,file={dir}/" file
const struct qt_case qt_cases[] = {
	{ .name = "sdsc", .board = &versatilepb, .devices = QT_DEVICES(&mmc0), .run = run_sdsc,
	  .prepare = prepare_sdsc, .args = QT_LIST(CARD("0", "card.img")) },
	{ .name = "sdhc", .board = &versatilepb, .devices = QT_DEVICES(&mmc0), .run = run_sdhc,
	  .prepare = prepare_sdhc, .args = QT_LIST(CARD("0", "card.img")) },
	{ .name = "two", .board = &versatilepb, .devices = QT_DEVICES(&mmc0, &mmc1), .run = run_two,
	  .prepare = prepare_two, .args = QT_LIST(CARD("0", "card.img"), CARD("1", "card1.img")) },
	{ .name = "polled", .board = &versatilepb, .devices = QT_DEVICES(&mmc0_polled), .run = run_polled,
	  .prepare = prepare_sdsc, .args = QT_LIST(CARD("0", "card.img")) },
	{ .name = "empty", .board = &versatilepb, .devices = QT_DEVICES(&mmc0), .run = run_empty },
	{ .name = "removed", .board = &versatilepb, .devices = QT_DEVICES(&mmc0), .run = run_removed,
	  .prepare = prepare_sdsc, .args = QT_LIST(CARD("0", "card.img")) },
	{ .name = "vexpress", .board = &vexpress_a9, .devices = QT_DEVICES(&v2m_mmc), .run = run_sdhc,
	  .prepare = prepare_sdhc, .args = QT_LIST(CARD("0", "card.img")) },
	{0}
};
