/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_spisd and the driver of an SPI controller, without udi_sdmmc. The test is
 * the driver of the card. It sends the commands of the native bus and sees what
 * udi_spisd makes of the answers of a card in SPI mode.
 */
#include <string.h>
#include <udi.h>
#define UDI_X_MMC_VERSION 0x091
#include <udi_x_mmc.h>
#include "../spi-sd/boards.h"
#include "qt_mmc.h"

#define BLOCK	512u
#define MAX	64u			/* blocks of one command */
#define SIZE_MB	64u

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

#define TIMEOUT	UDI_X_MMC_STAT_CMD_TIMEOUT
#define TRAN	4

static uint8_t want[MAX * BLOCK], got[MAX * BLOCK];

/* ---- requests ---------------------------------------------------------------- */

static struct qt_mmc_command last;	/* with its answer */
static unsigned command(unsigned opcode, unsigned type, uint32_t arg)
{
	last = (struct qt_mmc_command){ .opcode = opcode, .resp_type = type, .arg = arg };
	return qt_mmc_run(&last);
}

static unsigned transfer(unsigned opcode, uint32_t arg, unsigned data, unsigned blksz, unsigned blocks)
{
	memset(got, 0xee, sizeof got);
	last = (struct qt_mmc_command){ .opcode = opcode, .resp_type = R1, .arg = arg, .data = data, .blksz = blksz,
					.blocks = blocks, .data_flags = opcode == 18 || opcode == 25 ? STOP : 0,
					.timeout_ms = 50, .buf = data == READ ? got : want, .size = blksz * blocks };
	return qt_mmc_run(&last);
}

static uint32_t clock(uint32_t hz)
{
	uint32_t set;

	return qt_mmc_bus(UDI_X_MMC_POWER_ON, 20, 1, hz, &set) == UDI_OK ? set : 0;
}

/* Bits of a CID or CSD as the specifications count them */
static unsigned bits(const uint32_t *r, unsigned high, unsigned low)
{
	unsigned i, v = 0;

	for (i = high + 1; i-- > low;)
		v = v << 1 | (r[3 - i / 32] >> i % 32 & 1);
	return v;
}

/* ---- the card ---------------------------------------------------------------- */

static uint32_t rca;

static bool operating(void)
{
	unsigned i;

	for (i = 0; i < 100; i++) {
		if (command(55, R1, 0) || !(last.resp[0] >> 5 & 1) || command(41, R3, 0x40300000))
			return false;
		if (last.resp[0] >> 31)
			return true;
		qt_run(10000);
	}
	return false;
}

/* Identify and select it, as on the native bus. */
static bool select_card(void)
{
	if (clock(400000) != 400000 || command(0, NONE, 0) || command(8, R7, 0x1aa) || last.resp[0] != 0x1aa ||
	    !operating() || command(2, R2, 0) || command(3, R6, 0))
		return false;
	rca = last.resp[0] >> 16 << 16;
	return rca && !command(7, R1B, rca) && clock(10 * MHZ) == 10 * MHZ;
}

static unsigned card_state(void)
{
	return command(13, R1, rca) ? ~0u : last.resp[0] >> 9 & 15;
}

static void prepare(void)
{
	qt_pattern(want, sizeof want, 1);
	if (qt_fault("changed-card"))
		want[700] ^= 2;
	qt_save_sparse("card.img", want, sizeof want, (uint64_t)SIZE_MB << 20);
}

static bool on_card(uint32_t offset, unsigned size)
{
	qt_qemu_finish();
	qt_load("card.img", offset, got, size);
	return !memcmp(got, want, size);
}

/* ---- checks ------------------------------------------------------------------ */

static void bus_settings(void)
{
	static const struct { unsigned power, vdd, width; uint32_t clock; const char *what; } bad[] = {
		{ 1, 20, 4, 400000, "4 data lines" }, { 1, 20, 8, 400000, "8" }, { 1, 7, 1, 400000, "a low supply" },
		{ 1, 32, 1, 400000, "supply 32" }, { 2, 20, 1, 400000, "power state 2" }, { 1, 20, 1, 10, "10 Hz" },
	};
	const struct qt_mmc_info *info = qt_mmc_info();
	/* the lowest rates: 50 MHz / 254 / 256, and 500 MHz / 8192 */
	bool sifive = qt_case->board == &sifive_u;
	uint32_t set, low = sifive ? 61036 : 769, high = sifive ? 20 * MHZ : 12500000;
	unsigned i, status;

	qt_check(info->caps == UDI_X_MMC_CAP_BUSY_DETECT && info->ocr_avail == 0x300000 && info->max_blocks == MAX &&
		 info->max_blk_len == BLOCK && info->max_req == 4 && info->slot_gen == 1 &&
		 info->state == UDI_X_MMC_ST_PRESENT, "%u blocks, %u requests, one data line", info->max_blocks,
		 info->max_req);
	qt_check(info->f_max == high && info->f_min >= low - 1 && info->f_min <= low, "%u to %u Hz", info->f_min,
		 info->f_max);
	qt_check(command(0, NONE, 0) == UDI_STAT_INVALID_STATE, "no command without power");
	for (i = 0; i < sizeof bad / sizeof *bad; i++) {
		status = qt_mmc_bus(bad[i].power, bad[i].vdd, bad[i].width, bad[i].clock, &set);
		qt_check(status == UDI_STAT_NOT_SUPPORTED && !set, "%s is refused", bad[i].what);
	}
	qt_check(qt_mmc_bus(1, 20, 1, 0, &set) == UDI_OK && !set && command(0, NONE, 0) == UDI_STAT_INVALID_STATE,
		 "no command without a clock");
	if (!sifive)
		CARD_SAYS(0xff, 1000);
	qt_check(clock(400000) == 400000 && !selected(), "400 kHz");
	if (!sifive) {
		qt_check(1000 - qt_injections_left() >= 10, "with %u clocks for the card to start",
			 8 * (1000 - qt_injections_left()));
		qt_inject("ssi0", 0, DR, 0, 0);
	}
	qt_check(clock(50 * MHZ) == high && qt_mmc_bus(0, 0, 0, 0, &set) == UDI_OK && !set,
		 "the highest rate, and off");
}

/* ---- what the driver sends -------------------------------------------------- */

/* QEMU's card ignores the CRCs of the host. A real one does not, so look at the
 * bytes that the driver writes to the controller, as such a card would. */
static uint8_t sent[4096];
static void record(void)
{
	bool sifive = qt_case->board == &sifive_u;

	qt_record(sifive ? "spi" : "ssi0", 0, sifive ? SIFIVE_TXDATA : DR, sent, sizeof sent);
}

static unsigned crc7(const uint8_t *p, unsigned n)
{
	unsigned crc = 0, i;

	for (i = 0; i < 8 * n; i++)
		crc = (crc << 1 & 0x7f) ^ ((crc >> 6 ^ p[i / 8] >> (7 - i % 8)) & 1 ? 0x09 : 0);
	return crc << 1 | 1;
}

static unsigned crc16(const uint8_t *p, unsigned n)
{
	unsigned crc = 0, i;

	for (i = 0; i < 8 * n; i++)
		crc = (crc << 1 & 0xffff) ^ ((crc >> 15 ^ p[i / 8] >> (7 - i % 8)) & 1 ? 0x1021 : 0);
	return crc;
}

static unsigned skip_ones(unsigned at, unsigned n)
{
	while (at < n && sent[at] == 0xff)
		at++;
	return at;
}

/* The next command must be this one. Returns where it ends, or 0. */
static unsigned sent_command(unsigned at, unsigned n, unsigned opcode, uint32_t arg)
{
	const uint8_t *p = sent + skip_ones(at, n);

	if (p + 6 > sent + n || p[0] != (0x40 | opcode) || p[5] != crc7(p, 5) ||
	    ((uint32_t)p[1] << 24 | p[2] << 16 | p[3] << 8 | p[4]) != arg)
		return 0;
	return (unsigned)(p + 6 - sent);
}

static unsigned sent_block(unsigned at, unsigned n, unsigned token, const uint8_t *data)
{
	const uint8_t *p = sent + skip_ones(at, n);

	if (p + 1 + BLOCK + 2 > sent + n || *p++ != token || memcmp(p, data, BLOCK) ||
	    (unsigned)(p[BLOCK] << 8 | p[BLOCK + 1]) != crc16(p, BLOCK))
		return 0;
	return (unsigned)(p + BLOCK + 2 - sent);
}

static void checksums(void)
{
	static const uint8_t digits[] = "123456789", cmd0[5] = { 0x40 }, cmd8[5] = { 0x48, 0, 0, 1, 0xaa };
	unsigned n, at, next;
	bool good;

	/* the values in the specification, and the usual one for the CRC of data */
	qt_check(crc7(cmd0, 5) == 0x95 && crc7(cmd8, 5) == 0x87 && crc16(digits, 9) == 0x31c3,
		 "the test's own checksums are right");

	record();
	good = !command(0, NONE, 0) && !command(8, R7, 0x1aa) && operating();
	n = (unsigned)qt_recorded();
	/* QEMU's card, which was in use, only says that it is idle the second time. */
	at = sent_command(0, n, 0, 0);
	next = at ? sent_command(at, n, 0, 0) : 0;
	at = at ? sent_command(next ? next : at, n, 8, 0x1aa) : 0;
	for (next = at; next && (next = sent_command(next, n, 55, 0)) != 0;)
		at = next = sent_command(next, n, 41, 0x40000000);
	at = at ? sent_command(at, n, 59, 1) : 0;
	at = at ? sent_command(at, n, 58, 0) : 0;
	qt_check(good && n <= sizeof sent && at && skip_ones(at, n) == n,
		 "the commands that start it have the right CRCs, and CMD59 has the card check them");

	good = !command(2, R2, 0) && !command(3, R6, 0);
	rca = last.resp[0] >> 16 << 16;
	good = good && !command(7, R1B, rca) && !command(16, R1, BLOCK);
	qt_pattern(want, sizeof want, 8);
	record();
	good = good && !transfer(25, 7 << 20, WRITE, BLOCK, 3);
	n = (unsigned)qt_recorded();
	at = sent_command(0, n, 25, 7 << 20);
	at = at ? sent_block(at, n, 0xfc, want) : 0;
	at = at ? sent_block(at, n, 0xfc, want + BLOCK) : 0;
	at = at ? sent_block(at, n, 0xfc, want + 2 * BLOCK) : 0;
	at = skip_ones(at, n);
	qt_check(good && n <= sizeof sent && at < n && sent[at] == 0xfd && skip_ones(at + 1, n) == n,
		 "three blocks with theirs, and a token to end them");
	record();
	good = !transfer(24, 7 << 20, WRITE, BLOCK, 1);
	n = (unsigned)qt_recorded();
	at = sent_command(0, n, 24, 7 << 20);
	at = at ? sent_block(at, n, 0xfe, want) : 0;
	qt_check(good && at && skip_ones(at, n) == n, "one block, without");
	record();
	good = !transfer(18, 0, READ, BLOCK, 2);
	n = (unsigned)qt_recorded();
	at = sent_command(0, n, 18, 0);
	at = at ? sent_command(at, n, 12, 0) : 0;
	qt_check(good && at && skip_ones(at, n) == n, "and a read that CMD12 ends");
	qt_pattern(want, sizeof want, 1);
}

/* The commands of the native bus, and what they return in SPI mode */
static void identify(void)
{
	uint32_t size;

	qt_check(clock(400000) == 400000 && !command(0, NONE, 0), "CMD0");
	qt_check(command(3, R6, 0) == TIMEOUT && command(7, R1B, 0) == TIMEOUT, "an idle card cannot be selected");
	qt_check(!command(8, R7, 0x1aa) && last.resp[0] == 0x1aa, "CMD8 echoes its argument");
	qt_check(operating() && last.resp[0] >> 31 && (last.resp[0] & 0x300000) == 0x300000 &&
		 !(last.resp[0] >> 30 & 1), "ACMD41 returns the OCR, %08x", last.resp[0]);
	/* what QEMU calls its cards: maker 0xaa, "XY", "QEMU!", 0.1, serial number 0xdeadbeef */
	qt_check(!command(2, R2, 0) && last.resp[0] == 0xaa585951 && last.resp[1] == 0x454d5521 &&
		 last.resp[2] == 0x01deadbe && last.resp[3] >> 24 == 0xef && !(last.resp[3] & 0xff) && !last.blocks_done,
		 "the CID is %08x %08x %08x %08x", last.resp[0], last.resp[1], last.resp[2], last.resp[3]);
	qt_check(!command(3, R6, 0) && last.resp[0] >> 16, "CMD3 gives it an address");
	rca = last.resp[0] >> 16 << 16;
	qt_check(!command(9, R2, rca) && !bits(last.resp, 127, 126), "the CSD has version 1");
	size = (bits(last.resp, 73, 62) + 1) << (bits(last.resp, 49, 47) + 2) << bits(last.resp, 83, 80);
	qt_check(size == SIZE_MB << 20, "and says %u bytes", size);
	qt_check(!command(10, R2, rca) && last.resp[0] == 0xaa585951, "CMD10 returns the CID too");
	qt_check(card_state() == 3 && command(7, R1B, rca + 0x10000) == TIMEOUT && card_state() == 3 &&
		 !command(7, R1B, rca) && card_state() == TRAN, "CMD7 selects the card by its address alone");
	qt_check(clock(10 * MHZ) == 10 * MHZ, "10 MHz");
}

static void data(void)
{
	static const unsigned sizes[] = { 1, 2, 3, 4, 8, 16, 24, 64, 256, 512 };
	unsigned long interrupts;
	unsigned i, k;

	qt_check(!command(55, R1, rca) && !transfer(51, 0, READ, 8, 1) && last.got == 8 && !(got[0] >> 4) &&
		 (got[1] & 5) == 5, "the SCR");
	qt_check(!command(55, R1, rca) && !transfer(13, 0, READ, 64, 1) && last.got == 64 && !(got[0] >> 6),
		 "the SD status has 64 bytes and says one data line");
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
	interrupts = qt_interrupts(NULL) - interrupts;
	qt_check(interrupts >= MAX * BLOCK / 16 && last.stop_resp && card_state() == TRAN && !selected(),
		 "with %lu interrupts, and the card is let go", interrupts);
	qt_check(!transfer(18, BLOCK, READ, BLOCK, 1) && last.blocks_done == 1 && !memcmp(got, want + BLOCK, BLOCK),
		 "CMD18 for one block");
	qt_pattern(want, sizeof want, 7);
	qt_check(!transfer(24, 2 << 20, WRITE, BLOCK, 1) && last.blocks_done == 1 && on_card(2 << 20, BLOCK),
		 "one block written");
	qt_check(!transfer(25, 1 << 20, WRITE, BLOCK, MAX) && last.blocks_done == MAX &&
		 on_card(1 << 20, sizeof want) && card_state() == TRAN && !selected(), "64 blocks written");
	qt_check(!transfer(25, 3 << 20, WRITE, BLOCK, 1) && last.blocks_done == 1 && on_card(3 << 20, BLOCK),
		 "CMD25 for one block");
	qt_pattern(want, sizeof want, 1);
}

static void refusals(void)
{
	static const struct {
		unsigned opcode, type, data, blksz, blocks, flags, slot_gen, size, status;
		const char *what;
	} bad[] = {
		{ 64, R1, READ, BLOCK, 1, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD, "opcode 64" },
		{ 17, R1, 3, BLOCK, 1, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD, "data direction 3" },
		{ 17, R1, READ, 0, 1, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD, "blocks of 0 bytes" },
		{ 17, R1, READ, 1024, 1, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD, "blocks of 1024 bytes" },
		{ 17, R1, READ, BLOCK, 0, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD, "no blocks" },
		{ 18, R1, READ, BLOCK, MAX + 1, STOP, 0, 0, UDI_STAT_NOT_UNDERSTOOD, "65 blocks" },
		{ 17, NONE, READ, BLOCK, 1, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD, "data without a response" },
		{ 24, R1, WRITE, BLOCK, 1, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD, "a write without data" },
		{ 24, R1, WRITE, BLOCK, 1, 0, 0, 516, UDI_STAT_NOT_UNDERSTOOD, "a write with 4 bytes too many" },
		{ 17, R1, READ, BLOCK, 1, 0, 2, 0, UDI_X_MMC_STAT_CARD_CHANGED, "another card" },
		{ 17, UDI_X_MMC_RSP_R5, READ, BLOCK, 1, 0, 0, 0, UDI_STAT_NOT_SUPPORTED, "an SDIO response" },
		{ 18, R1, READ, BLOCK, 2, UDI_X_MMC_DATA_F_SET_COUNT, 0, 0, UDI_STAT_NOT_SUPPORTED, "CMD23" },
		{ 18, R1, READ, BLOCK, 2, 0, 0, 0, UDI_STAT_NOT_SUPPORTED, "CMD18 without an end" },
		{ 17, R1, READ, BLOCK, 2, 0, 0, 0, UDI_STAT_NOT_SUPPORTED, "two blocks of CMD17" },
		{ 17, R1, READ, BLOCK, 1, STOP, 0, 0, UDI_STAT_NOT_SUPPORTED, "CMD17 with CMD12" },
		{ 58, R3, 0, 0, 0, 0, 0, 0, UDI_STAT_NOT_SUPPORTED, "CMD58, which is not native" },
		{ 59, R1, 0, 0, 0, 0, 0, 0, UDI_STAT_NOT_SUPPORTED, "CMD59" },
		{ 13, NONE, 0, 0, 0, 0, 0, 0, UDI_STAT_NOT_SUPPORTED, "a status without a response" },
	};
	unsigned long before = qt_interrupts(NULL);
	unsigned i;

	for (i = 0; i < sizeof bad / sizeof *bad; i++) {
		struct qt_mmc_command c = {
			.opcode = bad[i].opcode, .resp_type = bad[i].type, .data = bad[i].data, .blksz = bad[i].blksz,
			.blocks = bad[i].blocks, .data_flags = bad[i].flags, .slot_gen = bad[i].slot_gen,
			.buf = bad[i].size ? want : NULL, .size = bad[i].size,
		};

		qt_check(qt_mmc_run(&c) == bad[i].status && !c.blocks_done, "%s: 0x%x", bad[i].what, c.status);
	}
	qt_check(qt_interrupts(NULL) == before && card_state() == TRAN, "none of them reached the card");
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

static void run(void)
{
	if (!qt_check(qt_bound("spisd") == 1 && qt_mmc_info(), "the driver and its client are bound"))
		return;
	qt_pattern(want, sizeof want, 1);
	bus_settings();
	identify();
	data();
	refusals();
	queue();
	checksums();
	qt_unbind("mmcmap");
	qt_check(qt_bound("spisd") == 1 && !selected(), "the client alone is unbound");
}

/* ---- errors ------------------------------------------------------------------- */

/* The bytes of a command, as in tests/qtest/spi-sd: its response comes after 8
 * bytes, the token of a read soon after. The answer to a block follows 2 bytes,
 * the block and its CRC. */
#define TO_R1		8
#define TO_ANSWER	(9 + 2 + BLOCK + 2)
/* What the driver sends in one go: a command, and a block with its frame. The
 * answer is at that place in the second. */
#define COMMAND		17
#define FRAMED		(BLOCK + 12)
#define ANSWER		(BLOCK + 4)

static bool recovers(void)
{
	return !qt_injections_left() && !selected() && card_state() == TRAN && !transfer(17, BLOCK, READ, BLOCK, 1) &&
		!memcmp(got, want + BLOCK, BLOCK) && !transfer(18, 0, READ, BLOCK, 3) && !memcmp(got, want, 3 * BLOCK);
}

static unsigned took_ms;
static unsigned timed(unsigned opcode, uint32_t arg, unsigned data, unsigned blocks)
{
	uint64_t start = qt_now();
	unsigned status = transfer(opcode, arg, data, BLOCK, blocks);

	took_ms = (unsigned)((qt_now() - start) / 1000000);
	qt_inject("ssi0", 0, DR, 0, 0);
	return status;
}

static void run_errors(void)
{
	static const struct { unsigned r1, status; const char *what; } answers[] = {
		{ 0x08, UDI_X_MMC_STAT_CMD_CRC, "a command with a wrong CRC" }, { 0x04, TIMEOUT, "an illegal command" },
		{ 0x20, UDI_X_MMC_STAT_DATA_ERROR, "an address error" },
		{ 0x40, UDI_X_MMC_STAT_DATA_ERROR, "a wrong address" },
	};
	unsigned i, status;

	if (!qt_check(qt_mmc_info() && select_card() && !command(16, R1, BLOCK), "the card is selected"))
		return;
	qt_pattern(want, sizeof want, 1);
	for (i = 0; i < sizeof answers / sizeof *answers; i++) {
		CARD_SAYS(0xff, TO_R1);
		THEN_SAYS(answers[i].r1, 1);
		status = transfer(17, 0, READ, BLOCK, 1);
		qt_check(status == answers[i].status && !last.blocks_done && recovers(), "%s: 0x%x", answers[i].what,
			 status);
	}
	CARD_SAYS(0xff, 17);
	qt_check(command(13, R1, rca) == TIMEOUT && recovers(), "no response");
	CARD_SAYS(0xff, TO_R1);
	THEN_SAYS(0x00, 1);
	THEN_SAYS(0x08, 1);
	qt_check(!command(13, R1, rca) && last.resp[0] & 1u << 20 && recovers(), "an error in the second status byte");

	CARD_SAYS(0xff, TO_R1);
	THEN_SAYS(0x00, 1);
	THEN_SAYS(0x04, 1);
	qt_check(transfer(17, 0, READ, BLOCK, 1) == UDI_X_MMC_STAT_DATA_ERROR && recovers(),
		 "an error token in place of data");
	CARD_SAYS(0xff, TO_R1);
	THEN_SAYS(0x00, 1);
	THEN_SAYS(0xfe, 1);
	THEN_SAYS(0x55, 1);
	qt_check(transfer(17, 0, READ, BLOCK, 1) == UDI_X_MMC_STAT_DATA_CRC && !last.blocks_done && recovers(),
		 "data with a wrong CRC");
	CARD_SAYS(0xff, TO_R1);
	THEN_SAYS(0x00, 1);
	THEN_SAYS(0xff, ~0u);
	status = timed(17, 0, READ, 1);
	qt_check(status == UDI_X_MMC_STAT_DATA_TIMEOUT && took_ms >= 50 && took_ms < 120 && recovers(),
		 "data that does not come: 0x%x after %u ms", status, took_ms);

	/* The card takes all these blocks, whatever it seems to say. */
	qt_pattern(want, sizeof want, 9);
	for (i = 0; i < 2; i++) {
		CARD_SAYS(0xff, TO_R1);
		THEN_SAYS(0x00, 1);
		THEN_SAYS(0xff, TO_ANSWER);
		THEN_SAYS(i ? 0xed : 0xeb, 1);
		status = transfer(24, 4 << 20, WRITE, BLOCK, 1);
		qt_check(status == (i ? UDI_X_MMC_STAT_DATA_ERROR : UDI_X_MMC_STAT_DATA_CRC) && !last.blocks_done,
			 "a block refused with %s: 0x%x", i ? "a write error" : "a CRC error", status);
	}
	CARD_SAYS(0xff, TO_R1 + 1 + TO_ANSWER);
	status = transfer(24, 4 << 20, WRITE, BLOCK, 1);
	qt_check(status != UDI_OK && !last.blocks_done, "a card that says nothing to a write: 0x%x", status);
	qt_check(card_state() == TRAN, "the card is ready again");
	CARD_SAYS(0xeb, 1);
	qt_inject_skip(COMMAND + FRAMED + ANSWER);
	status = transfer(25, 4 << 20, WRITE, BLOCK, 3);
	qt_check(status == UDI_X_MMC_STAT_DATA_CRC && last.blocks_done == 1 && last.stop_resp && !qt_injections_left(),
		 "the second of three blocks refused: 0x%x, %u done", status, last.blocks_done);

	/* It has the block and is busy for a while, or for too long. */
	CARD_SAYS(0xff, TO_R1);
	THEN_SAYS(0x00, 1);
	THEN_SAYS(0xff, TO_ANSWER);
	THEN_SAYS(0x05, 1);
	qt_check(!transfer(24, 5 << 20, WRITE, BLOCK, 1) && last.blocks_done == 1, "an accepted block");
	CARD_SAYS(0x00, 300);
	qt_inject_skip(COMMAND + ANSWER + 1);
	{
		uint64_t start = qt_now();

		status = transfer(24, 5 << 20, WRITE, BLOCK, 1);
		took_ms = (unsigned)((qt_now() - start) / 1000000);
	}
	qt_check(!status && last.blocks_done == 1 && !qt_injections_left() && took_ms >= 1,
		 "a card that is busy for a while is waited for, %u ms", took_ms);
	CARD_SAYS(0x00, ~0u);
	qt_inject_skip(COMMAND + ANSWER + 1);
	status = timed(24, 5 << 20, WRITE, 1);
	qt_check(status == UDI_X_MMC_STAT_DATA_TIMEOUT && took_ms >= 50 && took_ms < 150,
		 "one that stays busy is given up: 0x%x after %u ms", status, took_ms);
	qt_pattern(want, sizeof want, 1);
	qt_check(recovers(), "the card works again");
	qt_pattern(want, sizeof want, 10);
	qt_check(!transfer(25, 6 << 20, WRITE, BLOCK, 8) && on_card(6 << 20, 8 * BLOCK), "and writes");

	/* The slot gets the state of an idle card at once. */
	qt_check(!command(0, NONE, 0) && command(7, R1B, rca) == TIMEOUT, "CMD0 ends the card's selection");
}

/* A card of the MMC kind starts with CMD1. QEMU's knows it as well. */
static void run_cmd1(void)
{
	unsigned i;

	qt_check(clock(400000) == 400000 && !command(0, NONE, 0), "CMD0");
	for (i = 0; i < 100 && !command(1, R3, 0x40300000) && !(last.resp[0] >> 31); i++)
		qt_run(10000);
	qt_check(last.status == UDI_OK && last.resp[0] >> 31, "CMD1 returns the OCR %08x", last.resp[0]);
	rca = 1 << 16;
	qt_check(!command(2, R2, 0) && !command(3, R1, rca) && !command(7, R1B, rca) && card_state() == TRAN,
		 "CMD3 takes the address that it is given");
	qt_pattern(want, sizeof want, 1);
	qt_check(!command(16, R1, BLOCK) && !transfer(18, 0, READ, BLOCK, 8) && !memcmp(got, want, 8 * BLOCK),
		 "it reads");
}

/* The first command waits for data, three wait behind it. */
static void run_unbind(void)
{
	uint64_t start;

	if (!qt_check(qt_mmc_info() && select_card() && !command(16, R1, BLOCK), "the card is selected"))
		return;
	CARD_SAYS(0xff, TO_R1);
	THEN_SAYS(0x00, 1);
	THEN_SAYS(0xff, ~0u);
	send_many();
	qt_run(20000);
	qt_check(!answered(UDI_OK) && answered(UDI_STAT_BUSY) == 2 && selected(), "four reads are under way");
	start = qt_now();
	qt_unbind("pl022");
	qt_check(answered(UDI_STAT_TERMINATED) == 4 && qt_now() - start < 50000000, "unbinding returned %u of them",
		 answered(UDI_STAT_TERMINATED));
	qt_inject("ssi0", 0, DR, 0, 0);
	qt_check(!selected(), "the card is let go");
	qt_rescan();
	qt_pattern(want, sizeof want, 1);
	/* The driver stopped the card within a block, whose start the test hid. QEMU
	 * does not reset its CRC then, so the next block has a wrong one. */
	qt_check(qt_mmc_info() && !select_card() && last.opcode == 2 && last.status == UDI_X_MMC_STAT_DATA_CRC,
		 "bound again, it notices QEMU's wrong CRC");
	qt_check(select_card() && !command(16, R1, BLOCK) && !transfer(18, 0, READ, BLOCK, MAX) &&
		 !memcmp(got, want, sizeof want), "it reads the card");
}

/* Someone else used the card and left it in the middle of a long read. */
#define CR0	0x00
#define CR1	0x04
#define CPSR	0x10
static void ssi(unsigned reg, unsigned value) { qt_write(LM3S_SSI0 + reg, 4, QT_LITTLE, value); }
static void run_left(void)
{
	static const uint8_t read_all[] = { 0xff, 0x40 | 18, 0, 0, 0, 0, 0xe1 };
	unsigned i, k, token = 0;

	if (!qt_check(qt_mmc_info() && select_card() && !command(16, R1, BLOCK), "the card is selected"))
		return;
	qt_unbind("pl022");
	ssi(CR1, 0);
	ssi(CR0, 7);
	ssi(CPSR, 2);
	ssi(CR1, 2);
	qt_write(LM3S_GPIO_D + LM3S_GPIO_PIN(0), 4, QT_LITTLE, 0);
	for (i = 0; i < 100; i++) {
		ssi(DR, i < sizeof read_all ? read_all[i] : 0xff);
		k = (unsigned)qt_read(LM3S_SSI0 + DR, 4, QT_LITTLE) & 0xff;
		token |= i >= sizeof read_all && k == 0xfe;
	}
	qt_write(LM3S_GPIO_D + LM3S_GPIO_PIN(0), 4, QT_LITTLE, 1);
	qt_check(token, "the card sends data to someone else");
	qt_rescan();
	qt_check(clock(400000) == 400000 && !command(0, NONE, 0), "CMD0 gets through to it");
	qt_pattern(want, sizeof want, 1);
	i = select_card();	/* for QEMU's wrong CRC, as above */
	qt_check((i || select_card()) && !command(16, R1, BLOCK) && !transfer(18, 0, READ, BLOCK, MAX) &&
		 !memcmp(got, want, sizeof want), "and the driver reads");
}

/* ---- controllers that do not do ---------------------------------------------------- */

/* The lowest rate is 3.4 GHz / 8192, above the 400 kHz of identification. */
static const struct qt_device fast_clock = {
	.name = "spi", .compatible = { "sifive,fu540-c000-spi", "sifive,spi0" },
	.regs = { { .base = FU540_QSPI2, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(6) },
	.attrs = { QT_U32("plat_clock_frequency", 3400u * MHZ), QT_STRING("spi_cs0_compatible", "mmc-spi-slot"),
		   QT_U32("spi_cs0_max_hz", 20 * MHZ) },
};
static const struct qt_device slow_card = SSI0(QT_U32("plat_clock_frequency", 50 * MHZ),
					       QT_U32("spi_cs0_max_hz", 300000));

static void run_fast(void)
{
	qt_check(!qt_bound("spisd") && !qt_mmc_info(), "a controller that is never slow enough is refused");
	qt_check(qt_bound("sfspi") == 1, "and stays bound itself");
}
static void run_slow(void)
{
	const struct qt_mmc_info *info = qt_mmc_info();

	qt_check(info && info->f_max == 300000 && clock(400000) == 300000 && !command(0, NONE, 0) &&
		 !command(8, R7, 0x1aa), "a slot for up to 300 kHz");
}

#define CARD	QT_LIST("-drive", "if=sd,format=raw,file={dir}/card.img")
#define CASE(name_, board_, device, run_, ...) { .name = name_, .board = &board_, .devices = QT_DEVICES(&device), \
	.run = run_, .prepare = prepare, .args = CARD, ##__VA_ARGS__ }
#define SPOILT	.guest_errors = "CMD12 ends what the test spoilt, which QEMU's card has mostly done already"
const struct qt_case qt_cases[] = {
	CASE("lm3s", lm3s6965evb, lm3s_card, run),
	CASE("sifive", sifive_u, fu540_qspi2, run),
	CASE("errors", lm3s6965evb, lm3s_card, run_errors, SPOILT),
	CASE("cmd1", lm3s6965evb, lm3s_card, run_cmd1),
	CASE("unbind", lm3s6965evb, lm3s_card, run_unbind, SPOILT),
	CASE("left", lm3s6965evb, lm3s_card, run_left, SPOILT),
	CASE("fast-clock", sifive_u, fast_clock, run_fast),
	CASE("slow-card", lm3s6965evb, slow_card, run_slow),
	{0}
};
