/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_pl181 alone. The test is the driver of the card: it sends each command
 * itself and sees each answer, which udi_sdmmc hides from a block client.
 */
#include <string.h>
#include <udi.h>
#define UDI_X_MMC_VERSION 0x091
#include <udi_x_mmc.h>
#include "../pl181/boards.h"
#include "qt_mmc.h"

#define BLOCK	512u
#define MAX	64u			/* blocks of one command */

#define NONE	UDI_X_MMC_RSP_NONE
#define R1	UDI_X_MMC_RSP_R1
#define R1B	UDI_X_MMC_RSP_R1B
#define R2	UDI_X_MMC_RSP_R2
#define R3	UDI_X_MMC_RSP_R3
#define R6	UDI_X_MMC_RSP_R6
#define R7	UDI_X_MMC_RSP_R7
#define READ	UDI_X_MMC_DATA_READ
#define WRITE	UDI_X_MMC_DATA_WRITE
#define STOP	UDI_X_MMC_DATA_F_STOP

/* STATUS bits */
#define CMD_CRC		0x01u
#define RESPONSE	0x40u
#define DATA_TIMEOUT	0x08u
#define START_BIT	0x200u

static uint8_t want[MAX * BLOCK + 8], got[MAX * BLOCK];

/* ---- requests ---------------------------------------------------------------- */

/* A command without data, or one that moves blocks. Its answer is in last. */
static struct qt_mmc_command last;
static unsigned command(unsigned opcode, unsigned type, uint32_t arg)
{
	last = (struct qt_mmc_command){ .opcode = opcode, .resp_type = type, .arg = arg };
	return qt_mmc_run(&last);
}

static unsigned transfer(unsigned opcode, uint32_t arg, unsigned data, unsigned blksz, unsigned blocks)
{
	memset(got, 0xee, sizeof got);
	last = (struct qt_mmc_command){ .opcode = opcode, .resp_type = R1, .arg = arg, .data = data, .blksz = blksz,
					.blocks = blocks, .data_flags = blocks > 1 ? STOP : 0,
					.buf = data == READ ? got : want, .size = blksz * blocks };
	return qt_mmc_run(&last);
}

static uint32_t clock(uint32_t hz)
{
	uint32_t set;

	return qt_mmc_bus(UDI_X_MMC_POWER_ON, 20, 1, hz, &set) == UDI_OK ? set : 0;
}

/* ---- the card ---------------------------------------------------------------- */

static unsigned rca;

/* Identify and select it, as the SD specification says. */
static bool select_card(void)
{
	unsigned i;

	if (clock(400000) != 400000 || command(0, NONE, 0) || command(8, R7, 0x1aa) || last.resp[0] != 0x1aa)
		return false;
	for (i = 0; i < 100; i++) {
		if (command(55, R1, 0) || command(41, R3, 0x40300000))
			return false;
		if (last.resp[0] >> 31)
			break;
		qt_run(10000);
	}
	if (command(2, R2, 0))
		return false;
	/* what QEMU calls its cards: maker 0xaa, "XY", "QEMU!", 0.1, serial number 0xdeadbeef */
	qt_check(last.resp[0] == 0xaa585951 && last.resp[1] == 0x454d5521 && last.resp[2] == 0x01deadbe &&
		 last.resp[3] >> 24 == 0xef && !(last.resp[3] & 0xff), "the CID is %08x %08x %08x %08x", last.resp[0],
		 last.resp[1], last.resp[2], last.resp[3]);
	if (command(3, R6, 0))
		return false;
	rca = last.resp[0] >> 16 << 16;
	return !command(9, R2, rca) && !command(7, R1B, rca) && clock(12000000) == 12000000;
}

static unsigned card_state(void)
{
	return command(13, R1, rca) ? ~0u : last.resp[0] >> 9 & 15;
}
#define TRAN	4

static void prepare(void)
{
	qt_pattern(want, MAX * BLOCK, 1);
	if (qt_fault("changed-card"))
		want[700] ^= 2;
	qt_save_sparse("card.img", want, MAX * BLOCK, 64 << 20);
}

/* ---- checks ------------------------------------------------------------------ */

static void bus_settings(void)
{
	static const struct { unsigned power, vdd, width; uint32_t clock; const char *what; } bad[] = {
		{ 1, 20, 4, 400000, "4 data lines" }, { 1, 20, 8, 400000, "8" }, { 1, 7, 1, 400000, "a low supply" },
		{ 1, 32, 1, 400000, "supply 32" }, { 2, 20, 1, 400000, "power state 2" }, { 1, 20, 1, 46874, "46874 Hz" },
	};
	/* MCLK is 24 MHz, and the clock MCLK / (2 * (divider + 1)) */
	static const struct { uint32_t hz, set; unsigned divider; } rates[] = {
		{ 46875, 46875, 255 }, { 400000, 400000, 29 }, { 5000000, 4000000, 2 }, { 11999999, 6000000, 1 },
		{ 12000000, 12000000, 0 }, { 25000000, 12000000, 0 },
	};
	const struct qt_mmc_info *info = qt_mmc_info();
	uint64_t start;
	uint32_t set;
	unsigned i, status;

	qt_check(!info->caps && info->ocr_avail == 0x300000 && info->f_min == 46875 && info->f_max == 12000000 &&
		 info->max_blocks == MAX && info->max_blk_len == BLOCK && info->max_req == 4 && info->slot_gen == 1 &&
		 info->state == UDI_X_MMC_ST_PRESENT, "%u to %u Hz, %u blocks, %u requests, no extras", info->f_min,
		 info->f_max, info->max_blocks, info->max_req);
	qt_check(command(0, NONE, 0) == UDI_STAT_INVALID_STATE, "no command without power");
	for (i = 0; i < sizeof bad / sizeof *bad; i++) {
		status = qt_mmc_bus(bad[i].power, bad[i].vdd, bad[i].width, bad[i].clock, &set);
		qt_check(status == UDI_STAT_NOT_SUPPORTED && !set && !reg(POWER) && !reg(CLOCK), "%s is refused",
			 bad[i].what);
	}
	start = qt_now();
	for (i = 0; i < sizeof rates / sizeof *rates; i++) {
		status = qt_mmc_bus(1, 21, 1, rates[i].hz, &set);
		qt_check(status == UDI_OK && set == rates[i].set && reg(POWER) == 3 &&
			 (reg(CLOCK) & 0xff) == rates[i].divider, "%u Hz wanted, %u set", rates[i].hz, set);
		if (!i)
			qt_check(qt_now() - start >= 12000000, "the supply and the card had %u us",
				 (unsigned)((qt_now() - start) / 1000));
	}
	qt_check(qt_mmc_bus(1, 21, 1, 0, &set) == UDI_OK && !set && command(0, NONE, 0) == UDI_STAT_INVALID_STATE,
		 "no command without a clock");
	qt_check(qt_mmc_bus(0, 0, 0, 0, &set) == UDI_OK && !set && !reg(POWER), "power off");
}

static void refusals(void)
{
	static const struct {
		unsigned opcode, type, data, blksz, blocks, flags, slot_gen, size, status;
		const char *what;
	} bad[] = {
		{ 64, R1, READ, BLOCK, 1, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD,
		  "opcode 64" },
		{ 17, R1, 3, BLOCK, 1, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD,
		  "data direction 3" },
		{ 17, UDI_X_MMC_RSP_R5, READ, BLOCK, 1, 0, 0, 0, UDI_STAT_NOT_SUPPORTED,
		  "an SDIO response" },
		{ 17, R1, READ, 0, 1, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD,
		  "blocks of 0 bytes" },
		{ 17, R1, READ, 1024, 1, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD,
		  "blocks of 1024 bytes" },
		{ 17, R1, READ, 24, 1, 0, 0, 0, UDI_STAT_NOT_SUPPORTED,
		  "blocks of 24 bytes" },
		{ 17, R1, READ, BLOCK, 0, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD,
		  "no blocks" },
		{ 17, R1, READ, BLOCK, MAX + 1, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD,
		  "65 blocks" },
		{ 17, NONE, READ, BLOCK, 1, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD,
		  "data without a response" },
		{ 17, R1, READ, BLOCK, 1, UDI_X_MMC_DATA_F_SET_COUNT, 0, 0, UDI_STAT_NOT_SUPPORTED,
		  "CMD23" },
		{ 17, R1, WRITE, BLOCK, 1, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD,
		  "a write without data" },
		{ 17, R1, WRITE, BLOCK, 1, 0, 0, 516, UDI_STAT_NOT_UNDERSTOOD,
		  "a write with 4 bytes too many" },
		{ 17, R1, READ, BLOCK, 1, 0, 2, 0, UDI_X_MMC_STAT_CARD_CHANGED,
		  "another card" },
	};
	unsigned i, before = reg(0x0c);

	for (i = 0; i < sizeof bad / sizeof *bad; i++) {
		struct qt_mmc_command c = {
			.opcode = bad[i].opcode, .resp_type = bad[i].type, .data = bad[i].data, .blksz = bad[i].blksz,
			.blocks = bad[i].blocks, .data_flags = bad[i].flags, .slot_gen = bad[i].slot_gen,
			.buf = bad[i].size ? want : NULL, .size = bad[i].size,
		};

		qt_check(qt_mmc_run(&c) == bad[i].status && !c.blocks_done, "%s: 0x%x", bad[i].what, c.status);
	}
	qt_check(reg(0x0c) == before && card_state() == TRAN, "none of them reached the card");
}

/* QEMU has all data ready at once. So hide it: the interrupt handler and the
 * region see the response, and then 64 looks at the FIFO find nothing. The
 * driver has to go on by interrupt, without its 10 ms tick. */
static bool late(unsigned opcode, uint32_t arg, unsigned data, unsigned blksz)
{
	uint64_t start = qt_now();
	unsigned long interrupts = qt_interrupts(NULL);

	qt_inject("mmc0", 0, STATUS, RESPONSE, 2 + 64);
	return !transfer(opcode, arg, data, blksz, 1) && !qt_injections_left() &&
		qt_interrupts(NULL) - interrupts == 2 && qt_now() - start < 5000000;
}

static void data(void)
{
	static const unsigned sizes[] = { 1, 2, 4, 8, 16, 32, 64, 128, 256, 512 };
	unsigned long interrupts;
	unsigned i, k;
	uint8_t scr[8];

	qt_check(!command(55, R1, rca) && !transfer(51, 0, READ, 8, 1) && last.got == 8, "the SCR has 8 bytes");
	memcpy(scr, got, 8);
	qt_check(!(scr[0] >> 4) && (scr[1] & 5) == 5, "and the byte order of the SD specification");
	for (i = 0; i < sizeof sizes / sizeof *sizes; i++) {
		bool good = !command(16, R1, sizes[i]);

		for (k = 0; k < 5; k++)
			good = good && !transfer(17, 3 * BLOCK + k * sizes[i], READ, sizes[i], 1) &&
				last.got == sizes[i] && last.blocks_done == 1 &&
				!memcmp(got, want + 3 * BLOCK + k * sizes[i], sizes[i]);
		qt_check(good, "blocks of %u bytes", sizes[i]);
	}
	interrupts = qt_interrupts(NULL);
	qt_check(!transfer(18, 0, READ, BLOCK, MAX) && last.blocks_done == MAX && last.got == MAX * BLOCK &&
		 !memcmp(got, want, MAX * BLOCK), "64 blocks");
	qt_check((last.stop_resp >> 9 & 15) == 5 && card_state() == TRAN, "CMD12 found the card sending and stopped it");
	qt_check(qt_interrupts(NULL) - interrupts >= 3, "%lu interrupts", qt_interrupts(NULL) - interrupts);
	qt_check(late(17, 0, READ, BLOCK) && !memcmp(got, want, BLOCK), "data that comes late");
	qt_check(!command(16, R1, 8) && late(17, 0, READ, 8) && !memcmp(got, want, 8), "less than half a FIFO, late");
	qt_check(!command(16, R1, BLOCK) && late(24, 2 << 20, WRITE, BLOCK), "a FIFO that takes data late");
	qt_qemu_finish();
	qt_load("card.img", 2 << 20, got, BLOCK);
	qt_check(!memcmp(got, want, BLOCK) && card_state() == TRAN, "the image file has that block");
	qt_pattern(want, sizeof want, 7);
	qt_check(!transfer(25, 1 << 20, WRITE, BLOCK, MAX) && last.blocks_done == MAX, "64 blocks written");
	qt_check((last.stop_resp >> 9 & 15) == 6 && card_state() == TRAN, "CMD12 found the card receiving");
	qt_qemu_finish();
	qt_load("card.img", 1 << 20, got, MAX * BLOCK);
	qt_check(!memcmp(got, want, MAX * BLOCK), "the image file has them");
	qt_pattern(want, sizeof want, 1);
}

static void errors(void)
{
	uint64_t start;
	unsigned status;

	qt_check(command(0, R1, 0) == UDI_X_MMC_STAT_CMD_TIMEOUT, "a response that does not come");
	if (!qt_check(select_card() && !command(16, R1, BLOCK), "the card starts again"))
		return;
	qt_inject("mmc0", 0, STATUS, CMD_CRC, 2);
	qt_check(command(13, R1, rca) == UDI_X_MMC_STAT_CMD_CRC && !qt_injections_left(), "a response with a wrong CRC");
	qt_inject("mmc0", 0, STATUS, RESPONSE | START_BIT, 2);
	qt_check(transfer(18, 0, READ, BLOCK, MAX) == UDI_X_MMC_STAT_DATA_ERROR && !last.blocks_done && !last.got &&
		 last.stop_resp && card_state() == TRAN, "a start bit error, after which the card is stopped");
	qt_inject("mmc0", 0, STATUS, RESPONSE | DATA_TIMEOUT, 2);
	qt_check(transfer(17, 0, READ, BLOCK, 1) == UDI_X_MMC_STAT_DATA_TIMEOUT && card_state() == TRAN,
		 "a data timeout");
	qt_check(!transfer(17, BLOCK, READ, BLOCK, 1) && !memcmp(got, want + BLOCK, BLOCK),
		 "the next read has none of the old data");

	/* CMD17 brings one block of two. QEMU's controller has no timer for it. */
	last = (struct qt_mmc_command){ .opcode = 17, .resp_type = R1, .data = READ, .blksz = BLOCK, .blocks = 2,
					.timeout_ms = 50, .buf = got, .size = 2 * BLOCK };
	start = qt_now();
	status = qt_mmc_run(&last);
	qt_check(status == UDI_X_MMC_STAT_DATA_TIMEOUT && qt_now() - start >= 50000000 && qt_now() - start < 110000000,
		 "data that stops ends in a timeout after %u ms", (unsigned)((qt_now() - start) / 1000000));
	qt_check(!transfer(18, 0, READ, BLOCK, 2) && !memcmp(got, want, 2 * BLOCK), "the next read works");

	qt_inject("mmc0", 0, STATUS, 0, ~0u);
	qt_hold_interrupts(true);
	start = qt_now();
	status = command(13, R1, rca);
	qt_check(status == UDI_STAT_HW_PROBLEM && qt_now() - start < 150000000,
		 "a controller that says nothing is given up after %u ms", (unsigned)((qt_now() - start) / 1000000));
	qt_inject("mmc0", 0, STATUS, 0, 0);
	qt_hold_interrupts(false);
	qt_check(card_state() == TRAN, "it works again");
}

#define MANY	6u
static struct qt_mmc_command many[MANY];

static void send_many(void)
{
	unsigned i;

	for (i = 0; i < MANY; i++) {
		many[i] = (struct qt_mmc_command){ .opcode = 18, .resp_type = R1, .arg = i * BLOCK, .data = READ,
						   .data_flags = STOP, .blksz = BLOCK, .blocks = 2,
						   .buf = got + 2 * i * BLOCK, .size = 2 * BLOCK };
		qt_mmc_start(&many[i]);
	}
}

static unsigned answered(unsigned status)
{
	unsigned i, n = 0;

	for (i = 0; i < MANY; i++)
		n += many[i].done && many[i].status == status;
	return n;
}

static void queue(void)
{
	unsigned i, good = 0;

	send_many();
	qt_check(QT_WAIT(answered(UDI_OK) + answered(UDI_STAT_BUSY) == MANY, 1000) &&
		 answered(UDI_STAT_BUSY) == MANY - 4, "4 commands may wait, %u more are refused",
		 answered(UDI_STAT_BUSY));
	for (i = 0; i < MANY; i++)
		good += many[i].status == UDI_OK && !memcmp(many[i].buf, want + i * BLOCK, 2 * BLOCK);
	qt_check(good == 4, "%u got their own data", good);
}

/* The first command has its response and no data yet, three wait behind it. */
static void unbind(void)
{
	uint64_t start;

	qt_inject("mmc0", 0, STATUS, RESPONSE, ~0u);
	qt_hold_interrupts(true);
	send_many();
	qt_run(15000);
	qt_check(!answered(UDI_OK) && answered(UDI_STAT_BUSY) == 2, "four reads are under way");
	qt_inject("mmc0", 0, STATUS, 0, 0);
	qt_hold_interrupts(false);
	start = qt_now();
	qt_unbind("pl181");
	qt_check(answered(UDI_STAT_TERMINATED) == 4 && qt_now() - start < 50000000, "unbinding returned %u of them",
		 answered(UDI_STAT_TERMINATED));
	qt_check(!reg(POWER) && !reg(CLOCK) && !reg(MASK0) && !reg(MASK1), "the slot is off, its interrupts masked");
	qt_rescan();
	qt_check(qt_mmc_info() && select_card() && !command(16, R1, BLOCK) && !transfer(18, 0, READ, BLOCK, MAX) &&
		 !memcmp(got, want, MAX * BLOCK), "bound again, it reads the card");
}

static void run(void)
{
	if (!qt_check(qt_bound("pl181") == 1 && qt_mmc_info(), "the driver and its client are bound"))
		return;
	qt_pattern(want, sizeof want, 1);
	bus_settings();
	if (!qt_check(select_card(), "the card is selected"))
		return;
	data();
	refusals();
	errors();
	queue();
	unbind();
}

const struct qt_case qt_cases[] = {
	{ .name = "slot", .board = &versatilepb, .devices = QT_DEVICES(&mmc0), .run = run, .prepare = prepare,
	  .args = QT_LIST("-drive", "if=sd,format=raw,file={dir}/card.img") },
	{0}
};
