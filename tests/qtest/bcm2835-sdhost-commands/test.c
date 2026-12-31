/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_bcm2835_sdhost alone, with the test as the card driver. This reaches what
 * udi_sdmmc does not do: counted transfers, blocks of other sizes, requests to refuse,
 * a full queue, the exact answer to each error, and an unbind with commands under way.
 */
#include <string.h>
#include <udi.h>
#define UDI_X_MMC_VERSION 0x091
#include <udi_x_mmc.h>
#include "boards/raspi-sdhost.h"
#include "qt_mmc.h"

#define BLOCK	512u
#define COUNT	256u
#define NONE	UDI_X_MMC_DATA_NONE
#define READ	UDI_X_MMC_DATA_READ
#define WRITE	UDI_X_MMC_DATA_WRITE
#define TRAN	4u			/* card state "transfer" */
#define STATE(status)	((status) >> 9 & 15)

static uint8_t want[COUNT * BLOCK], got[COUNT * BLOCK];
static uint32_t rca;

static void prepare(void)
{
	qt_pattern(want, sizeof want, 1);
	if (qt_fault("changed-card"))
		want[300] ^= 1;
	qt_save_sparse("card.img", want, sizeof want, 64 << 20);
	if (qt_fault("changed-card"))
		want[300] ^= 1;
}

static struct qt_mmc_command c;		/* the last one */

static unsigned command(unsigned opcode, uint32_t arg, unsigned resp_type)
{
	c = (struct qt_mmc_command){ .opcode = opcode, .arg = arg, .resp_type = resp_type };
	return qt_mmc_run(&c);
}

static unsigned data(unsigned opcode, uint32_t arg, unsigned direction, void *buf, unsigned blocks, unsigned blksz,
		     unsigned flags)
{
	c = (struct qt_mmc_command){ .opcode = opcode, .arg = arg, .resp_type = UDI_X_MMC_RSP_R1, .data = direction,
				     .data_flags = flags, .buf = buf, .size = blocks * blksz,
				     .blksz = blksz, .blocks = blocks };
	return qt_mmc_run(&c);
}

static unsigned card_state(void)
{
	return command(13, rca, UDI_X_MMC_RSP_R1) == UDI_OK ? STATE(c.resp[0]) : 99;
}

/* From power on to the transfer state. */
static void card_up(void)
{
	unsigned long before;
	uint32_t hz = 0;
	uint64_t start;
	unsigned i, us;

	qt_check(qt_mmc_bus(UDI_X_MMC_POWER_ON, 20, 1, 400000, &hz) == UDI_OK && hz == 400000, "power on, %u Hz", hz);
	qt_check(command(0, 0, UDI_X_MMC_RSP_NONE) == UDI_OK, "CMD0 without a response");
	qt_check(command(8, 0x1aa, UDI_X_MMC_RSP_R7) == UDI_OK && c.resp[0] == 0x1aa, "CMD8 echoes 0x%x", c.resp[0]);
	for (i = 0; i < 20; i++) {
		if (command(55, 0, UDI_X_MMC_RSP_R1) != UDI_OK || command(41, 0x40300000, UDI_X_MMC_RSP_R3) != UDI_OK)
			break;
		if (c.resp[0] >> 31)
			break;
		qt_run(10000);
	}
	qt_check(c.status == UDI_OK && c.resp[0] >> 31, "the card is ready: OCR 0x%08x", c.resp[0]);
	/* The model's identity: maker 0xaa, "XY", "QEMU!", revision 0.1, serial
	 * number 0xdeadbeef. The last byte, the CRC, must be 0. */
	qt_check(command(2, 0, UDI_X_MMC_RSP_R2) == UDI_OK && c.resp[0] == 0xaa585951 && c.resp[1] == 0x454d5521 &&
		 c.resp[2] == 0x01deadbe && c.resp[3] >> 24 == 0xef && !(c.resp[3] & 0xff),
		 "CMD2 returns the 128 bits in order: %08x %08x %08x %08x", c.resp[0], c.resp[1], c.resp[2], c.resp[3]);
	qt_check(command(3, 0, UDI_X_MMC_RSP_R6) == UDI_OK && c.resp[0] >> 16, "CMD3 gives an address");
	rca = c.resp[0] & 0xffff0000;
	/* Without the interrupt the driver would look after a millisecond. */
	before = qt_interrupts("sdhost");
	start = qt_now();
	qt_check(command(7, rca, UDI_X_MMC_RSP_R1B) == UDI_OK, "CMD7 selects the card");
	us = (unsigned)((qt_now() - start) / 1000);
	if (qt_case->devices[0]->irqs[0].kind != QT_IRQ_NONE)
		qt_check(qt_interrupts("sdhost") == before + 1 && us < 1000, "the end of busy interrupts (%u us)", us);
	qt_check(qt_mmc_bus(UDI_X_MMC_POWER_ON, 20, 4, 25000000, &hz) == UDI_OK && hz == 25000000, "%u Hz", hz);
	qt_check(card_state() == TRAN, "the card is in the transfer state");
}

static bool bound(void)
{
	const struct qt_mmc_info *info = qt_mmc_info();

	return qt_check(qt_bound("bcmsdhost") == 1 && info != NULL, "the slot is bound") &&
	       qt_check(info->max_blocks == 128 && info->max_blk_len == BLOCK && info->max_req == 4 &&
			info->f_min == 122011 && info->f_max == 50000000 && info->ocr_avail == 0x300000 &&
			!(info->caps & UDI_X_MMC_CAP_SET_COUNT) &&
			!(info->state & UDI_X_MMC_ST_POWERED),
			"limits: %u x %u bytes, %u to %u Hz", info->max_blocks, info->max_blk_len, info->f_min,
			info->f_max);
}

static void commands(void)
{
	static const unsigned sizes[] = { 4, 64, 508 };
	unsigned i;

	if (!bound())
		return;
	card_up();

	qt_check(data(17, 0, READ, got, 1, BLOCK, 0) == UDI_OK && c.got == BLOCK && c.blocks_done == 1 &&
		 !memcmp(got, want, BLOCK), "CMD17 reads a block");
	/* CMD12 answers with the state in which it found the card: sending data. */
	qt_check(data(18, 0, READ, got, 128, BLOCK, UDI_X_MMC_DATA_F_STOP) == UDI_OK && c.blocks_done == 128 &&
		 !memcmp(got, want, 128 * BLOCK) && STATE(c.stop_resp) == 5 && card_state() == TRAN,
		 "CMD18 with CMD12 reads 128");
	/* The driver does not send CMD23 itself. As a command of its own it works. */
	qt_check(command(23, 20, UDI_X_MMC_RSP_R1) == UDI_OK &&
		 data(18, 7 * BLOCK, READ, got, 20, BLOCK, 0) == UDI_OK && !c.stop_resp &&
		 !memcmp(got, want + 7 * BLOCK, 20 * BLOCK) && card_state() == TRAN,
		 "CMD23 and CMD18 read 20, and the card ends by itself");
	/* Smaller blocks: the image from the same address, one after the other. */
	for (i = 0; i < sizeof sizes / sizeof *sizes; i++) {
		qt_check(command(16, sizes[i], UDI_X_MMC_RSP_R1) == UDI_OK &&
			 data(17, 1024, READ, got, 1, sizes[i], 0) == UDI_OK && c.got == sizes[i] &&
			 !memcmp(got, want + 1024, sizes[i]), "a block of %u bytes", sizes[i]);
	}
	qt_check(command(16, BLOCK, UDI_X_MMC_RSP_R1) == UDI_OK, "512 bytes again");
	qt_check(command(55, rca, UDI_X_MMC_RSP_R1) == UDI_OK && data(13, 0, READ, got, 1, 64, 0) == UDI_OK &&
		 c.got == 64, "the 64 bytes of the card's status");

	qt_pattern(want, sizeof want, 2);
	qt_check(data(24, 1 << 20, WRITE, want, 1, BLOCK, 0) == UDI_OK && c.blocks_done == 1, "CMD24 writes a block");
	qt_check(command(23, 50, UDI_X_MMC_RSP_R1) == UDI_OK &&
		 data(25, (1 << 20) + BLOCK, WRITE, want + BLOCK, 50, BLOCK, 0) == UDI_OK && !c.stop_resp && card_state() == TRAN, "CMD23 and CMD25 write 50");
	qt_check(data(25, (1 << 20) + 51 * BLOCK, WRITE, want + 51 * BLOCK, 128, BLOCK, UDI_X_MMC_DATA_F_STOP) ==
		 UDI_OK && STATE(c.stop_resp) == 6 && card_state() == TRAN, "CMD25 with CMD12 writes 128");
	qt_qemu_finish();
	qt_load("card.img", 1 << 20, got, 180 * BLOCK);
	if (qt_fault("changed-write"))
		got[20 * BLOCK] ^= 0x80;
	memset(want + 179 * BLOCK, 0, BLOCK);
	qt_check(!memcmp(got, want, 180 * BLOCK), "the image file has the 179 blocks and nothing after them");
	only_hcfg_reads();
}

static void refused(const char *what, struct qt_mmc_command command, unsigned status)
{
	unsigned before = reg(SDH_CMD), result;

	c = command;
	c.arg = 0x200;
	c.buf = got;
	result = qt_mmc_run(&c);
	qt_check(result == status && !c.blocks_done && !c.resp[0] && !c.got && reg(SDH_CMD) == before,
		 "%s is refused (0x%x), and nothing is sent", what, result);
}

static void refusals(void)
{
	static struct qt_mmc_command many[6];
	uint32_t hz;
	unsigned i, done;

#define R1 .resp_type = UDI_X_MMC_RSP_R1
	if (!bound())
		return;
	refused("a command without power", (struct qt_mmc_command){ .opcode = 0 }, UDI_STAT_INVALID_STATE);
	card_up();
	refused("opcode 64", (struct qt_mmc_command){ .opcode = 64, R1 }, UDI_STAT_NOT_UNDERSTOOD);
	refused("an unknown direction", (struct qt_mmc_command){ .opcode = 17, R1, .data = 3, .blksz = 512, .blocks = 1 },
		UDI_STAT_NOT_UNDERSTOOD);
	refused("an SDIO response", (struct qt_mmc_command){ .opcode = 52, .resp_type = UDI_X_MMC_RSP_R5 },
		UDI_STAT_NOT_SUPPORTED);
	refused("data without a response", (struct qt_mmc_command){ .opcode = 17, .data = READ, .blksz = 512, .blocks = 1 },
		UDI_STAT_NOT_UNDERSTOOD);
	refused("no block", (struct qt_mmc_command){ .opcode = 17, R1, .data = READ, .blksz = 512 },
		UDI_STAT_NOT_UNDERSTOOD);
	refused("an empty block", (struct qt_mmc_command){ .opcode = 17, R1, .data = READ, .blocks = 1 },
		UDI_STAT_NOT_UNDERSTOOD);
	refused("129 blocks", (struct qt_mmc_command){ .opcode = 18, R1, .data = READ, .blksz = 512, .blocks = 129 },
		UDI_STAT_NOT_UNDERSTOOD);
	refused("a block of 516 bytes", (struct qt_mmc_command){ .opcode = 17, R1, .data = READ, .blksz = 516, .blocks = 1 },
		UDI_STAT_NOT_UNDERSTOOD);
	refused("a block of 6 bytes", (struct qt_mmc_command){ .opcode = 17, R1, .data = READ, .blksz = 6, .blocks = 1 },
		UDI_STAT_NOT_SUPPORTED);
	refused("a transfer to be counted with CMD23", (struct qt_mmc_command){ .opcode = 18, R1, .data = READ,
		.data_flags = UDI_X_MMC_DATA_F_SET_COUNT, .sbc_arg = 2, .blksz = 512, .blocks = 2 },
		UDI_STAT_NOT_SUPPORTED);
	refused("a write with too little data", (struct qt_mmc_command){ .opcode = 24, R1, .data = WRITE, .blksz = 512,
		.blocks = 1, .size = 508 }, UDI_STAT_NOT_UNDERSTOOD);
	refused("a command for another card", (struct qt_mmc_command){ .opcode = 13, R1, .slot_gen = 77 },
		UDI_X_MMC_STAT_CARD_CHANGED);

	qt_check(qt_mmc_bus(UDI_X_MMC_POWER_ON, 20, 8, 400000, &hz) == UDI_STAT_NOT_SUPPORTED && hz == 25000000 &&
		 qt_mmc_bus(UDI_X_MMC_POWER_ON, 7, 4, 400000, &hz) == UDI_STAT_NOT_SUPPORTED &&
		 qt_mmc_bus(UDI_X_MMC_POWER_ON, 20, 4, 122010, &hz) == UDI_STAT_NOT_SUPPORTED && hz == 25000000,
		 "8 lines, 1.8 V and a too slow clock are refused");
	/* 250 MHz / 14 is the fastest that is not above 18 MHz. */
	qt_check(qt_mmc_bus(UDI_X_MMC_POWER_ON, 20, 4, 18000000, &hz) == UDI_OK && hz == 250000000 / 14,
		 "18 MHz becomes %u Hz", hz);
	qt_check(qt_mmc_bus(UDI_X_MMC_POWER_ON, 20, 4, 200000000, &hz) == UDI_OK && hz == 50000000,
		 "200 MHz becomes %u Hz", hz);

	/* The card knows no CMD5, and answers nothing. */
	qt_check(command(5, 0, UDI_X_MMC_RSP_R3) == UDI_X_MMC_STAT_CMD_TIMEOUT && card_state() == TRAN,
		 "an unknown command times out, the next one works");

	/* Six at once: four are accepted, and answered in order. */
	for (i = 0; i < 6; i++) {
		many[i] = (struct qt_mmc_command){ .opcode = 17, .resp_type = UDI_X_MMC_RSP_R1, .data = READ,
						   .arg = i * BLOCK, .blksz = BLOCK, .blocks = 1,
						   .buf = got + i * BLOCK, .size = BLOCK };
		qt_mmc_start(&many[i]);
	}
	qt_check(QT_WAIT(many[0].done && many[1].done && many[2].done && many[3].done && many[4].done && many[5].done,
			 1000), "six commands are answered");
	for (i = done = 0; i < 6; i++)
		done += i < 4 ? many[i].status == UDI_OK && !memcmp(got + i * BLOCK, want + i * BLOCK, BLOCK) :
				many[i].status == UDI_STAT_BUSY;
	qt_check(done == 6, "four read their blocks, two are told BUSY");
}

/* The model ignores what it is told about the clock, the timeout, the bus width and
 * the state machine. Its trace shows that it was told. */
static long trace_end;

/* The values written to a register since the last call of trace_skip(). */
static unsigned written(uint32_t offset, uint32_t *values, unsigned max)
{
	FILE *f = fopen(qt_path("guest-errors.log"), "r");
	unsigned long long o, v;
	char line[256], *event;
	unsigned n = 0;

	qt_qemu_finish();
	if (!f)
		qt_fatal("no trace");
	fseek(f, trace_end, SEEK_SET);
	while (fgets(line, sizeof line, f)) {
		event = strstr(line, "bcm2835_sdhost_write ");
		if (event && sscanf(event, "bcm2835_sdhost_write offset 0x%llx data 0x%llx", &o, &v) == 2 &&
		    o == offset && n < max)
			values[n++] = (uint32_t)v;
	}
	fclose(f);
	return n;
}

static void trace_skip(void)
{
	FILE *f = fopen(qt_path("guest-errors.log"), "r");

	if (!f)
		qt_fatal("no trace");
	fseek(f, 0, SEEK_END);
	trace_end = ftell(f);
	fclose(f);
}

static bool wrote(uint32_t offset, uint32_t value)
{
	uint32_t v[64];
	unsigned i, n = written(offset, v, 64);

	for (i = 0; i < n; i++)
		if (v[i] == value)
			return true;
	return false;
}

static void registers(void)
{
	const uint32_t narrow = SDH_HCFG_WIDE_INT | SDH_HCFG_SLOW, wide = narrow | SDH_HCFG_WIDE_EXT;
	const uint32_t thresholds = 4 << SDH_EDM_RD_THR_SHIFT | 4 << SDH_EDM_WR_THR_SHIFT;
	uint32_t v[64];
	uint64_t start;
	unsigned n, us, first = qt_fault("other-clock") ? 624 : 623;

	if (!bound())
		return;
	qt_check((reg(SDH_EDM) & 0x7fe00) == thresholds, "the FIFO thresholds are 4 words (0x%x)", reg(SDH_EDM));
	trace_skip();
	card_up();
	n = written(SDH_CDIV, v, 64);
	qt_check(n == 2 && v[0] == first && v[1] == 8, "%u dividers: %u, then %u", n, v[0], v[1]);
	qt_check(wrote(SDH_HCFG, narrow | SDH_HCFG_BUSY_EN) && !wrote(SDH_HCFG, narrow | SDH_HCFG_DATA_EN),
		 "CMD7 enables the busy interrupt on a narrow bus");

	trace_skip();
	c = (struct qt_mmc_command){ .opcode = 17, .resp_type = UDI_X_MMC_RSP_R1, .data = READ, .buf = got,
				     .size = BLOCK, .blksz = BLOCK, .blocks = 1, .timeout_ms = 200 };
	/* What real hardware returns when the FIFO interrupts. */
	qt_inject("sdhost", 0, SDH_HCFG, wide | SDH_HCFG_DATA_EN, 1);
	qt_check(qt_mmc_run(&c) == UDI_OK && !qt_injections_left() && !memcmp(got, want, BLOCK), "read a block");
	n = written(SDH_HCFG, v, 64);
	qt_check(n >= 2 && v[0] == (wide | SDH_HCFG_DATA_EN) && v[1] == wide,
		 "the data interrupt is enabled for 4 lines (0x%x), and its handler disables it (0x%x)", v[0], v[1]);
	qt_check(written(SDH_TOUT, v, 64) == 1 && v[0] >= 5000000 && v[0] < 5100000, "200 ms are %u card clocks", v[0]);

	/* The end of a write of several blocks: the machine waits for another one. */
	trace_skip();
	qt_inject("sdhost", 0, SDH_EDM, thresholds | SDH_FSM_WRITESTART1, ~0u);
	qt_check(data(25, 1 << 20, WRITE, want, 2, BLOCK, UDI_X_MMC_DATA_F_STOP) == UDI_OK && c.blocks_done == 2,
		 "a write that ends in WRITESTART1");
	qt_inject("sdhost", 0, SDH_EDM, 0, 0);
	qt_check(wrote(SDH_EDM, thresholds | SDH_FSM_WRITESTART1 | SDH_EDM_FORCE_DATA), "is led out of it");

	/* The end of a slow write: 1 look before, 8 in the FIFO loop, and more after it. */
	trace_skip();
	qt_inject("sdhost", 0, SDH_EDM, thresholds | 0x7, 14);
	start = qt_now();
	qt_check(data(24, 1 << 20, WRITE, want, 1, BLOCK, 0) == UDI_OK && !qt_injections_left(), "a write that takes longer");
	us = (unsigned)((qt_now() - start) / 1000);
	qt_check(us >= 1000 && us < 10000 && wrote(SDH_HCFG, wide | SDH_HCFG_BLOCK_EN),
		 "is waited for (%u us), with the block interrupt", us);
	qt_qemu_finish();
	qt_load("card.img", 1 << 20, got, 2 * BLOCK);
	qt_check(!memcmp(got, want, 2 * BLOCK), "the image file has both");

	/* First the slot turns the card off, for its client, and then the controller does. */
	trace_skip();
	qt_unbind("bcmsdhost");
	n = written(SDH_VDD, v, 64);
	qt_check(n == 2 && !v[0] && !v[1], "the unbinds of the slot and of the controller both turn the card off (%u)", n);
}

/* A read whose data never comes, three commands behind it, and the driver goes. */
static void unbind(void)
{
	static struct qt_mmc_command many[4];
	uint64_t start;
	unsigned i, us, ended = 0;

	if (!bound())
		return;
	card_up();
	qt_inject("sdhost", 0, SDH_EDM, 0x2, ~0u);	/* reading, FIFO empty */
	for (i = 0; i < 4; i++) {
		many[i] = (struct qt_mmc_command){ .opcode = 18, .resp_type = UDI_X_MMC_RSP_R1, .data = READ,
						   .data_flags = UDI_X_MMC_DATA_F_STOP, .blksz = BLOCK, .blocks = 8,
						   .buf = got, .size = 8 * BLOCK };
		qt_mmc_start(&many[i]);
	}
	qt_run(20000);
	qt_check((reg(SDH_CMD) & 0x3f) == 18 && !many[0].done, "the first is under way");
	start = qt_now();
	qt_unbind_start("bcmsdhost");
	qt_check(QT_WAIT(qt_unbound(), 5000), "the driver is unbound");
	us = (unsigned)((qt_now() - start) / 1000);
	for (i = 0; i < 4; i++)
		ended += many[i].done && many[i].status == UDI_STAT_TERMINATED && !many[i].got && !many[i].blocks_done;
	qt_check(ended == 4 && us < 200000, "%u of 4 commands end as terminated, after %u ms, not the timeout's 1000",
		 ended, us / 1000);
	qt_check(!(reg(SDH_VDD) & SDH_VDD_ON), "the slot is off");
	qt_inject("sdhost", 0, SDH_EDM, 0, 0);

	qt_rescan();
	if (!bound())
		return;
	card_up();
	qt_check(data(17, 0, READ, got, 1, BLOCK, 0) == UDI_OK && !memcmp(got, want, BLOCK), "bound again, a read works");
	only_hcfg_reads();
}

/* One error in the status register, and what the client is told about it. The driver
 * reads the register once for a command, and twice, first in the interrupt handler,
 * for a read. The interrupt bits let the handler clear the line. */
static void one_error(uint32_t bits, unsigned times)
{
	if (times == 2)
		bits |= SDH_HSTS_BUSY | SDH_HSTS_BLOCK | SDH_HSTS_SDIO | SDH_HSTS_DATA;
	qt_inject("sdhost", 0, SDH_HSTS, bits, times);
}

static void errors(void)
{
	static const struct { const char *name; uint32_t bit; unsigned status; } all[] = {
		{ "CRC7", SDH_HSTS_CRC7, UDI_X_MMC_STAT_CMD_CRC },
		{ "a command timeout", SDH_HSTS_CMD_TOUT, UDI_X_MMC_STAT_CMD_TIMEOUT },
		{ "CRC16", SDH_HSTS_CRC16, UDI_X_MMC_STAT_DATA_CRC },
		{ "a data timeout", SDH_HSTS_DATA_TOUT, UDI_X_MMC_STAT_DATA_TIMEOUT },
		{ "a FIFO error", SDH_HSTS_FIFO, UDI_X_MMC_STAT_DATA_ERROR },
	};
	uint8_t end[2 * BLOCK];
	unsigned i, status;

	if (!bound())
		return;
	card_up();
	for (i = 0; i < 2; i++) {
		one_error(all[i].bit, 1);
		status = command(13, rca, UDI_X_MMC_RSP_R1);
		qt_check(status == all[i].status && !qt_injections_left(), "%s of a command: 0x%x", all[i].name, status);
	}
	/* R3 has ones where the others have a CRC. The card refuses ACMD41 by now, so a
	 * command that it answers stands in. */
	one_error(SDH_HSTS_CRC7, 1);
	qt_check(command(13, rca, UDI_X_MMC_RSP_R3) == UDI_OK && !qt_injections_left() && STATE(c.resp[0]) == TRAN,
		 "CRC7 is no error of R3");

	/* The card is left sending or receiving. CMD12 must take it out of that, at once. */
	for (i = 2; i < sizeof all / sizeof *all; i++) {
		memset(got, 0xee, sizeof got);
		one_error(all[i].bit, 2);
		status = data(18, 0, READ, got, 8, BLOCK, UDI_X_MMC_DATA_F_STOP);
		qt_check(status == all[i].status && !qt_injections_left() && !c.got && !c.blocks_done && got[0] == 0xee,
			 "%s of a read: 0x%x, no data", all[i].name, status);
		qt_check(STATE(c.stop_resp) == 5 && card_state() == TRAN, "CMD12 ended the read");
		one_error(all[i].bit, 1);
		status = data(25, 1 << 20, WRITE, want, 8, BLOCK, UDI_X_MMC_DATA_F_STOP);
		qt_check(status == all[i].status && !qt_injections_left() && !c.blocks_done, "%s of a write: 0x%x",
			 all[i].name, status);
		qt_check(STATE(c.stop_resp) == 6 && card_state() == TRAN, "CMD12 ended the write");
	}

	/* Words that somebody left in the FIFO are not the card's. */
	for (i = 0; i < 3; i++)
		qt_write(peripherals() + SDHOST_OFFSET + SDH_DATA, 4, QT_LITTLE, 0xdeadbeef);
	qt_check((reg(SDH_EDM) >> SDH_EDM_COUNT_SHIFT & SDH_EDM_COUNT_MASK) == 3, "3 words are in the FIFO");
	qt_check(data(17, 0, READ, got, 1, BLOCK, 0) == UDI_OK && !memcmp(got, want, BLOCK), "a read is not shifted by them");
	for (i = 0; i < 3; i++)
		qt_write(peripherals() + SDHOST_OFFSET + SDH_DATA, 4, QT_LITTLE, 0xdeadbeef);
	qt_check(data(24, (1 << 20) + BLOCK, WRITE, want + BLOCK, 1, BLOCK, 0) == UDI_OK, "nor is a write");
	qt_qemu_finish();
	qt_load("card.img", (1 << 20) + BLOCK, end, sizeof end);
	memset(got, 0, BLOCK);
	qt_check(!memcmp(end, want + BLOCK, BLOCK) && !memcmp(end + BLOCK, got, BLOCK), "the image file has it");
	only_hcfg_reads();
}

/* An erase whose end of busy never shows, while another status bit is stuck. Without
 * an interrupt line, or the handler would rightly be called for ever. */
static void stuck(void)
{
	uint64_t start;
	unsigned ms;

	if (!bound())
		return;
	card_up();
	c = (struct qt_mmc_command){ .opcode = 38, .resp_type = UDI_X_MMC_RSP_R1B, .timeout_ms = 50 };
	qt_inject("sdhost", 0, SDH_HSTS, SDH_HSTS_BLOCK, ~0u);
	start = qt_now();
	qt_check(qt_mmc_run(&c) == UDI_X_MMC_STAT_DATA_TIMEOUT, "a card that stays busy times out");
	ms = (unsigned)((qt_now() - start) / 1000000);
	qt_check(ms >= 50 && ms < 250, "after %u ms", ms);
	qt_inject("sdhost", 0, SDH_HSTS, 0, 0);
	qt_check(data(17, 0, READ, got, 1, BLOCK, 0) == UDI_OK && !memcmp(got, want, BLOCK), "a read works after it");
}

static const struct qt_device sdhost_polled = { SDHOST(BCM2836_PERIPHERALS), SDHOST_CLOCK(250000000) };

#define CASE(function, device, ...) \
	{ .name = #function, .board = &raspi2b, .devices = QT_DEVICES(&(device)), .prepare = prepare, \
	  .run = function, .guest_errors = HCFG_READS, .args = QT_LIST("-drive", "if=sd,format=raw,file={dir}/card.img", \
	  "-global", "sd-card.spec_version=3", ##__VA_ARGS__) }
const struct qt_case qt_cases[] = {
	CASE(commands, bcm2836_sdhost), CASE(refusals, bcm2836_sdhost), CASE(unbind, bcm2836_sdhost),
	CASE(errors, bcm2836_sdhost), CASE(registers, bcm2836_sdhost, "-trace", "bcm2835_sdhost_write"), CASE(stuck, sdhost_polled), {0}
};
