/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_sifive_otp on sifive_u. The memory is an image, except for the two words
 * with the board's serial number. */
#include <string.h>
#include <udi.h>
#include "sifive.h"
#include "mk_gio.h"

#define PA	0x00
#define PAIO	0x04
#define PCE	0x0c
#define PDIN	0x14
#define PDOUT	0x18
#define PDSTB	0x1c
#define PPROG	0x20
#define PTRIM	0x34
#define PWE	0x38
#define BYTES	16384u
#define SERIAL	0xfcu		/* and the complement in the next word */

static uint8_t image[BYTES], got[BYTES + 4];

static unsigned read_otp(uint32_t offset, unsigned size)
{
	memset(got, 0xa5, sizeof got);
	return mk_gio(0, UDI_GIO_OP_READ, offset, got, size, 1000);
}

static uint32_t word(const uint8_t *b)
{
	return (uint32_t)b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;
}

/* Program a bit from outside the driver. */
static void burn(unsigned at, unsigned bit)
{
	POKE(PA, at);
	POKE(PAIO, bit);
	POKE(PDIN, 0);
	POKE(PWE, 1);
	POKE(PWE, 0);
	POKE(PA, 0);
}

void otp_prepare(void)
{
	qt_pattern(image, BYTES, 0x07b);
	qt_save("otp.img", image, BYTES);
}

void otp_run(void)
{
	static const struct { uint32_t offset; unsigned size; } parts[] = {
		{ 0, 4 }, { 4, 4 }, { 124, 8 }, { 8, 124 }, { 400, 128 }, { 1024, 132 }, { 12, 4092 }, { BYTES - 4, 4 },
	};
	uint8_t number[8];
	uint64_t start;
	unsigned i, good = 0;

	if (!qt_check(qt_bound("sfotp") == 1 && mk_gio_size(0) == BYTES, "the driver is bound, with 16 KiB"))
		return;
	for (i = 0; i < 4; i++) {
		number[i] = (uint8_t)(OTP_SERIAL >> 8 * i);
		number[4 + i] = (uint8_t)~number[i];
	}
	memcpy(image + SERIAL * 4, number, 8);
	if (qt_fault("changed-fuse"))
		burn(0x801, 7);
	start = qt_now();
	qt_check(read_otp(0, BYTES) == UDI_OK && !memcmp(got, image, BYTES) && word(got + BYTES) == 0xa5a5a5a5,
		 "the whole memory is right");
	qt_check(qt_now() - start >= 4096 * 50000ull, "each word has its 50 us: %u ms", (unsigned)((qt_now() - start) / 1000000));
	for (i = 0; i < sizeof parts / sizeof *parts; i++)
		good += read_otp(parts[i].offset, parts[i].size) == UDI_OK &&
			!memcmp(got, image + parts[i].offset, parts[i].size) && word(got + parts[i].size) == 0xa5a5a5a5;
	qt_check(good == i, "%u of %u parts are right", good, i);
	qt_check(read_otp(SERIAL * 4, 8) == UDI_OK && word(got) == OTP_SERIAL && word(got + 4) == (uint32_t)~OTP_SERIAL,
		 "serial number %x", word(got));
	qt_check(!REG(PCE) && !REG(PDSTB) && !REG(PTRIM) && !REG(PPROG) && !REG(PWE), "the memory is off afterwards");
}

/* Without an image the memory is blank. */
void otp_blank(void)
{
	unsigned i, blank = 0;

	qt_check(read_otp(0, BYTES) == UDI_OK, "the memory is read");
	for (i = 0; i < BYTES / 4; i++)
		blank += word(got + 4 * i) == 0xffffffff;
	qt_check(blank == 4094 && word(got + SERIAL * 4) == 1 && word(got + SERIAL * 4 + 4) == ~1u,
		 "%u words are blank, and the serial number is 1", blank);
	burn(0x900, 0);
	burn(0x900, 31);
	burn(4095, 16);
	qt_check(read_otp(0x900 * 4, 4) == UDI_OK && word(got) == 0x7ffffffe, "two bits are programmed");
	qt_check(read_otp(4095 * 4, 4) == UDI_OK && word(got) == 0xfffeffff, "and one in the last word");
}

void otp_errors(void)
{
	static const struct { unsigned op; uint64_t offset; unsigned size, status; } bad[] = {
		{ UDI_GIO_OP_READ, 0, 0, UDI_STAT_NOT_UNDERSTOOD }, { UDI_GIO_OP_READ, 2, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0, 6, UDI_STAT_NOT_UNDERSTOOD }, { UDI_GIO_OP_READ, BYTES, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 4, BYTES, UDI_STAT_NOT_UNDERSTOOD }, { UDI_GIO_OP_READ, 0, BYTES + 4, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0xfffffffc, 8, UDI_STAT_NOT_UNDERSTOOD }, { UDI_GIO_OP_READ, 1ull << 32, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, 2048, 4, UDI_STAT_NOT_SUPPORTED }, { UDI_GIO_OP_CUSTOM, 0, 0, UDI_STAT_NOT_SUPPORTED },
	};
	static const unsigned regs[] = { PA, PCE, PDSTB, PTRIM };
	static uint8_t late[2][BYTES];
	unsigned i, good = 0, status[2] = { 99, 99 };

	for (i = 0; i < sizeof bad / sizeof *bad; i++) {
		unsigned st = mk_gio(0, bad[i].op, bad[i].offset, got, bad[i].size, 100);

		if (st == bad[i].status)
			good++;
		else
			qt_check(false, "impossible request %u: status %u", i, st);
	}
	qt_check(good == i, "%u of %u impossible requests are refused, writing among them", good, i);
	for (i = good = 0; i < 4; i++) {
		qt_inject(DEVICE->name, 0, regs[i], 0xffffffff, 1);
		good += read_otp(0, 256) == UDI_STAT_HW_PROBLEM && !qt_injections_left() && read_otp(0, 4) == UDI_OK;
	}
	qt_check(good == 4, "%u of 4 registers that do not work are noticed, and it goes on after that", good);

	/* The unbind overtakes two reads, or comes right behind them. */
	for (i = 0; i < 2; i++) {
		if (i)
			qt_rescan();
		qt_check(!mk_gio_start(0, 1, UDI_GIO_OP_READ, 0, late[0], BYTES) &&
			 !mk_gio_start(0, 2, UDI_GIO_OP_READ, 0, late[1], BYTES), "two reads start");
		if (i)
			qt_poll();
		qt_unbind("sfotp");
		qt_check(mk_gio_done(0, 1, &status[0], NULL) && mk_gio_done(0, 2, &status[1], NULL) &&
			 status[0] == (i ? UDI_OK : UDI_STAT_TERMINATED) && status[1] == status[0],
			 "the driver goes and has answered both: %u", status[0]);
	}
	qt_check(!REG(PCE) && !REG(PDSTB), "and the memory is off");

	POKE(PPROG, 1);
	qt_rescan();
	qt_check(!qt_bound("sfotp") && REG(PPROG) == 1, "a memory that somebody programs is left alone");
	POKE(PPROG, 0);
	qt_inject(DEVICE->name, 0, PWE, 0xffffffff, 1);
	qt_rescan();
	qt_check(!qt_bound("sfotp") && !qt_injections_left(), "registers that read as ones are refused");
	qt_rescan();
	qt_check(qt_bound("sfotp") == 1 && read_otp(0, 4) == UDI_OK, "without these it works");
}

const struct qt_device otp_cut = {
	.name = "cut", .compatible = { "sifive,fu540-c000-otp" }, .regs = { { .base = FU540_OTP, .size = 0x38, .widths = 4 } },
};

void otp_choice(void)
{
	qt_check(!qt_bound("sfotp"), "a device with too few registers is refused");
}
