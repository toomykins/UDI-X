/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_zynq_qspi with every SPI and flash controller that QEMU has in a
 * Zynq-7000, ZynqMP and Versal, and the flash chips that the boards have on
 * them. The test is the client of each chip select and speaks the chips'
 * protocol. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include "qtest.h"
#include "../common/spi/spi_command_gio.h"
#include "mk_gio.h"

static void look(void);
#define SETUP	look
#include "boards.h"

#define HOLD	SPI_GIO_HOLD
#define KIB	1024u

/* ---- the chips and controllers ------------------------------------------------- */

/* The images hold a pattern at the start, on both sides of 16 MiB and at the
 * end. The rest is erased. */
#define PART	(192 * KIB)
struct chip {
	const char *model;
	uint32_t size, sector;
	uint8_t id[3], erase;
};
static const struct chip n25q128 = { "n25q128", 16 * MIB, 64 * KIB, { 0x20, 0xba, 0x18 }, 0xd8 };
static const struct chip sst25 = { "sst25wf080", 1 * MIB, 4 * KIB, { 0xbf, 0x25, 0x05 }, 0x20 };
static const struct chip n25q512 = { "n25q512a11", 64 * MIB, 4 * KIB, { 0x20, 0xbb, 0x20 }, 0x21 };
static const struct chip mt35 = { "mt35xu01g", 128 * MIB, 4 * KIB, { 0x2c, 0x5b, 0x1b }, 0x21 };

enum kind { SPI, QSPI, GQSPI, OSPI };
struct controller {
	enum kind kind;
	const struct chip *chip;
	int chips;			/* on the first chip selects */
	uint32_t flags, slowest, fastest;
};

#define MODES	(HOLD | SPI_GIO_CPHA | SPI_GIO_CPOL)
static const struct controller
	c_spi7000 = { SPI, &n25q128, 4, MODES | SPI_GIO_NO_CS, 651041, 41666666 },
	c_qspi7000 = { QSPI, &n25q128, 1, MODES | SPI_GIO_NO_CS | SPI_LIM_F_FLASH, 781250, 40 * MHZ },
	c_qspi7000_dt = { QSPI, &n25q128, 1, MODES | SPI_GIO_NO_CS, 781250, 40 * MHZ },
	c_spi_mp = { SPI, &sst25, 1, MODES | SPI_GIO_NO_CS, 781250, 50 * MHZ },
	c_gqspi = { GQSPI, &n25q512, 4, MODES | SPI_LIM_F_HALF | SPI_LIM_F_FLASH, 488281, 40 * MHZ },
	c_ospi = { OSPI, &mt35, 4, MODES | SPI_LIM_F_HALF | SPI_LIM_F_FLASH | SPI_LIM_F_COMMAND, 6250000, 25 * MHZ };

static const struct controller *ctl(void)
{
	const struct qt_device *d = qt_case->devices[0];

	return d == &spi7000_0 || d == &spi7000_1 ? &c_spi7000 : d == &qspi7000 ? &c_qspi7000 :
	       d == &qspi7000_dt ? &c_qspi7000_dt :
	       d == &spi_mp_0 || d == &spi_mp_1 ? &c_spi_mp : d == &gqspi ? &c_gqspi : &c_ospi;
}

static int children(void)
{
	return (int)qt_case->devices[0]->attrs[1].value;
}

static uint32_t reg(unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[0]->regs[0].base + offset, 4, QT_LITTLE);
}

static void set_reg(unsigned offset, uint32_t value)
{
	qt_write(qt_case->devices[0]->regs[0].base + offset, 4, QT_LITTLE, value);
}

/* The registers that the driver has to leave as it found them, and those that
 * have to say that nothing is going on. */
static const uint16_t kept[4][12] = {
	{ 0 }, { 0xa0 }, { 0x144 }, { 0x00, 0x04, 0x08, 0x0c, 0x10, 0x14, 0x1c, 0x20, 0x24, 0x64, 0x74, 0x80 },
};
static const uint8_t n_kept[4] = { 0, 1, 1, 12 };
static uint32_t found[12], found_cr;

static void look(void)
{
	unsigned i, k = ctl()->kind;

	for (i = 0; i < n_kept[k]; i++)
		found[i] = reg(kept[k][i]);
	found_cr = reg(0);
}

static bool restored(void)
{
	unsigned i, k = ctl()->kind;

	for (i = 0; i < n_kept[k]; i++)
		if (reg(kept[k][i]) != found[i]) {
			qt_log("register %x is %x, was %x", kept[k][i], reg(kept[k][i]), found[i]);
			return false;
		}
	switch (ctl()->kind) {
	case SPI:
	case QSPI:	/* nobody selected, off, no interrupt enabled */
		return reg(0) == (found_cr | 0x3c00) && !reg(0x14) && !reg(0x10);
	case GQSPI:
		return !reg(0x114) && (reg(0x110) & 0xfbe) == 0xfbe && (reg(0x820) & 0xfe) == 0xfe;
	default:
		return !reg(0x44) && !reg(0x40) && !(reg(0x60) & 4) && !(reg(0x70) & 4) && (reg(0x1820) & 0xfe) == 0xfe;
	}
}

/* The chip selects in the control register of the two older controllers. */
static bool selected(int cs)
{
	return (reg(0) >> 10 & 15) == (cs < 0 ? 15u : 15u ^ 1u << cs);
}

/* ---- images ------------------------------------------------------------------------ */

static uint32_t part_at(unsigned i)
{
	uint32_t size = ctl()->chip->size;

	return i == 0 ? 0 : i == 1 ? size - PART : size > 16 * MIB ? 16 * MIB - PART / 2 : size;
}

/* What the chip at a chip select contains. */
static uint8_t *contents(int cs)
{
	uint32_t size = ctl()->chip->size;
	uint8_t *image = malloc(size);
	unsigned i;

	if (!image)
		qt_fatal("out of memory");
	memset(image, 0xff, size);
	for (i = 0; i < 3; i++)
		if (part_at(i) != size)
			qt_pattern(image + part_at(i), PART, 16u * (unsigned)cs + i + 1);
	return image;
}

static const char *image_name(int cs)
{
	static const char *const names[] = { "cs0.img", "cs1.img", "cs2.img", "cs3.img" };

	return names[cs];
}

static void images(void)
{
	int cs;

	for (cs = 0; cs < ctl()->chips; cs++) {
		uint8_t *image = contents(cs);

		if (qt_fault("changed-flash"))
			image[ctl()->chip->size - 5001] ^= 0x10;
		qt_save(image_name(cs), image, ctl()->chip->size);
		free(image);
	}
}

/* ---- the client ----------------------------------------------------------------------- */

static unsigned long settings(uint32_t lo, uint32_t hi)
{
	return (unsigned long)hi << 32 | lo;
}

static unsigned send(int cs, uint32_t lo, const void *data, size_t size)
{
	return mk_gio(cs, SPI_GIO_OP_SEND, settings(lo, 25 * MHZ), (void *)(uintptr_t)data, size, 5000);
}

static unsigned receive(int cs, uint32_t lo, void *data, size_t size)
{
	return mk_gio(cs, SPI_GIO_OP_RECEIVE, settings(lo, 25 * MHZ), data, size, 5000);
}

static unsigned xfer(int cs, uint32_t lo, void *data, size_t size)
{
	return mk_gio(cs, SPI_GIO_OP_XFER, settings(lo, 25 * MHZ), data, size, 5000);
}

#define READ3	SPI_FLASH_READ(0x03, 0, 0)
#define FAST3	SPI_FLASH_READ(0x0b, 1, 0)
#define READ4	(SPI_FLASH_READ(0x13, 0, 0) | SPI_FLASH_ADDR4)
#define FAST4	(SPI_FLASH_READ(0x0c, 1, 0) | SPI_FLASH_ADDR4)
static unsigned flash(int cs, uint32_t how, uint32_t at, void *data, size_t size)
{
	return mk_gio(cs, SPI_GIO_OP_READ_FLASH, settings(at, how), data, size, 5000);
}

/* A command and its answer, as each controller can do it. */
static unsigned command(int cs, const uint8_t *out, size_t n_out, uint8_t *in, size_t n_in)
{
	static uint8_t both[65536];
	unsigned st;

	if (ctl()->flags & SPI_LIM_F_HALF) {
		st = send(cs, n_in ? HOLD : 0, out, n_out);
		return st == UDI_OK && n_in ? receive(cs, 0, in, n_in) : st;
	}
	memcpy(both, out, n_out);
	memset(both + n_out, 0, n_in);
	st = xfer(cs, 0, both, n_out + n_in);
	memcpy(in, both + n_out, n_in);
	return st;
}

static uint32_t limit(int cs, unsigned which)
{
	uint8_t b[SPI_LIMITS_SIZE];

	if (mk_gio(cs, SPI_GIO_OP_LIMITS, 0, b, sizeof b, 1000) != UDI_OK)
		qt_fatal("no limits");
	return b[which] | b[which + 1] << 8 | b[which + 2] << 16 | (uint32_t)b[which + 3] << 24;
}

static void ready(void)
{
	if (qt_bound("zynqspi") != 1 || mk_gio_units() != children())
		qt_fatal("the driver or a client is not bound");
	qt_check(true, "the driver and %d client%s are bound", children(), children() > 1 ? "s" : "");
}

static bool id_right(int cs)
{
	uint8_t c = 0x9f, id[3] = { 1, 2, 3 };

	return command(cs, &c, 1, id, 3) == UDI_OK && !memcmp(id, ctl()->chip->id, 3);
}

static uint8_t flash_status(int cs)
{
	uint8_t c = 0x05, b;

	if (command(cs, &c, 1, &b, 1) != UDI_OK)
		qt_fatal("no status from the chip");
	return b;
}

/* Send a command that changes the chip, and wait for its end. */
static bool change(int cs, const uint8_t *data, size_t size)
{
	static const uint8_t enable = 0x06;
	uint8_t none;
	int i;

	if (command(cs, &enable, 1, &none, 0) != UDI_OK || !(flash_status(cs) & 2) ||
	    command(cs, data, size, &none, 0) != UDI_OK)
		return false;
	for (i = 0; i < 100; i++)
		if (!(flash_status(cs) & 1))
			return true;
	return false;
}

/* ---- every controller ------------------------------------------------------------------- */

static void limits_right(int cs)
{
	qt_check(limit(cs, SPI_LIM_FLAGS) == ctl()->flags && limit(cs, SPI_LIM_LENGTH) == 65536 &&
		 mk_gio_size(cs) == 65536 && limit(cs, SPI_LIM_MIN_HZ) == ctl()->slowest &&
		 limit(cs, SPI_LIM_MAX_HZ) == ctl()->fastest && limit(cs, SPI_LIM_WORDS) == 0x80 &&
		 limit(cs, SPI_LIM_CS) == (uint32_t)cs, "chip select %d: the limits are right", cs);
}

/* A read command as bytes. */
static bool plain_read(int cs, const uint8_t *want, uint32_t at, uint32_t size)
{
	static uint8_t got[65536];
	uint8_t c[5], n = 0;

	c[n++] = ctl()->chip->size > 16 * MIB ? 0x13 : 0x03;
	if (ctl()->chip->size > 16 * MIB)
		c[n++] = at >> 24;
	c[n++] = at >> 16;
	c[n++] = at >> 8;
	c[n++] = at;
	memset(got, 0x5a, sizeof got);
	return command(cs, c, n, got, size) == UDI_OK && !memcmp(got, want + at, size);
}

static void plain_reads(int cs, const uint8_t *want)
{
	/* around the sizes of the FIFOs, and of what the OSPI controller can */
	static const uint32_t sizes[] = { 1, 2, 3, 4, 5, 7, 8, 9, 16, 17, 64, 123, 124, 125, 247, 248, 249, 255, 256,
					  /* not with that one */ 257, 503, 505, 4099, 20001 };
	uint32_t n = ctl()->kind == OSPI ? 19 : sizeof sizes / sizeof *sizes, i, good = 0;

	for (i = 0; i < n; i++)
		good += plain_read(cs, want, ctl()->chip->size - 60000 + 1001 * i, sizes[i]);
	qt_check(good == n, "chip select %d: %u of %u read commands of 1 to %u bytes", cs, good, n, sizes[n - 1]);
}

static void flash_reads(int cs, const uint8_t *want)
{
	/* around the sizes of a trans list and a DMA transfer */
	static const uint32_t sizes[] = { 0, 1, 2, 3, 4, 5, 253, 255, 256, 257, 1021, 4096, 16383, 16384, 16385, 65536 };
	static uint8_t got[65536];
	unsigned i, k, n = 0, good = 0, wrong = 0;

	for (k = 0; k < 3; k++) {
		uint32_t part = part_at(k);

		if (part == ctl()->chip->size)
			continue;
		for (i = 0; i < sizeof sizes / sizeof *sizes; i++, n++) {
			/* the last one ends with the part */
			uint32_t at = i == 15 ? part + PART - sizes[i] : part + PART / 2 - 1000 + 7 * i, how;

			if (at + sizes[i] <= 16 * MIB)
				how = i % 2 ? FAST3 : READ3;
			else
				how = i % 2 ? FAST4 : READ4;
			memset(got, 0x5a, sizeof got);
			if (flash(cs, how, at, got, sizes[i]) == UDI_OK && !memcmp(got, want + at, sizes[i]))
				good++;
			else if (!wrong++)
				qt_log("first wrong: %u bytes at %x", sizes[i], at);
		}
	}
	qt_check(n >= 32 && good == n, "chip select %d: %u of %u flash reads of 0 to 65536 bytes", cs, good, n);
}

/* Program n bytes at an address, and expect them there. */
static bool program(int cs, uint8_t *want, uint32_t at, uint32_t n)
{
	uint8_t b[5 + 256], k = 0;

	b[k++] = ctl()->chip->size > 16 * MIB ? 0x12 : 0x02;
	if (ctl()->chip->size > 16 * MIB)
		b[k++] = at >> 24;
	b[k++] = at >> 16;
	b[k++] = at >> 8;
	b[k++] = at;
	qt_pattern(b + k, n, at + (unsigned)cs);
	memcpy(want + at, b + k, n);
	if (qt_fault("changed-program"))
		b[k + n / 2] ^= 1;
	return change(cs, b, k + n);
}

static void writes(int cs, uint8_t *want)
{
	const struct chip *c = ctl()->chip;
	uint32_t at = c->size - 2 * c->sector, i;
	uint8_t b[5], n = 0, *image;
	bool ok;

	b[n++] = c->erase;
	if (c->size > 16 * MIB)
		b[n++] = at >> 24;
	b[n++] = at >> 16;
	b[n++] = at >> 8;
	b[n++] = at;
	ok = change(cs, b, n);
	memset(want + at, 0xff, c->sector);
	qt_check(ok, "chip select %d: a sector erased", cs);
	/* a page, the end of one, the middle, and a few bytes */
	ok = program(cs, want, at + 768, 256) && program(cs, want, at + 1024 + 156, 100) &&
	     program(cs, want, at + 1280 + 17, 64) && program(cs, want, at + 1536 + 3, 8) &&
	     program(cs, want, at + 1536 + 100, 1);
	qt_check(ok, "five programs of 1 to 256 bytes");
	ok = plain_read(cs, want, at + 768, 256);
	for (i = 0; i < 4; i++)
		ok = ok && plain_read(cs, want, at + 1024 + 256 * i, 256);
	qt_check(ok, "they read back");
	qt_qemu_finish();
	image = malloc(c->size);
	if (!image)
		qt_fatal("out of memory");
	qt_load(image_name(cs), 0, image, c->size);
	for (i = 0; i < c->size && image[i] == want[i]; i++)
		;
	qt_check(i == c->size, "the image has them, and nothing else changed");
	free(image);
}

static void every(void)
{
	int cs;

	ready();
	for (cs = 0; cs < children(); cs++) {
		uint8_t *want = contents(cs);

		limits_right(cs);
		qt_check(id_right(cs), "chip select %d: the JEDEC ID is that of the %s", cs, ctl()->chip->model);
		if (ctl()->kind <= QSPI)
			qt_check(selected(-1), "and it is idle again");
		plain_reads(cs, want);
		if (ctl()->flags & SPI_LIM_F_FLASH)
			flash_reads(cs, want);
		if (ctl()->kind != OSPI && cs == 0)
			qt_check(plain_read(cs, want, 3, 65531), "65536 bytes in one request");
		writes(cs, want);
		free(want);
	}
	qt_check(qt_interrupts(NULL) >= 40u * (unsigned)children(), "%lu interrupts", qt_interrupts(NULL));
	qt_unbind("zynqspi");
	qt_check(restored(), "after unbind the registers are as they were, and the controller is off");
	if (ctl()->kind == OSPI)
		only_says(SAYS_DMA, NULL, NULL);
}

/* ---- details ------------------------------------------------------------------------------ */

/* The settings in the registers, worked out by hand. */
static void clocks(void)
{
	static const struct { uint32_t lo, hz, value; } set[4][9] = {
		{	/* 200 MHz / 4 to 256; manual chip select 0, master */
			{ 0, 0, 0x7809 }, { 0, 50 * MHZ, 0x7809 }, { 1, 50 * MHZ - 1, 0x7815 }, { 2, 25 * MHZ, 0x7813 },
			{ 3, 1562500, 0x7837 }, { 0, 1562499, 0x7839 }, { 0, 781250, 0x7839 }, { 0, 781249, 0 }, { 0, 1, 0 },
		}, {	/* 200 MHz / 2 to 256, at most 40, so 25; also IO mode, hold pin, words */
			{ 0, 0, 0x800878d1 }, { 0, 50 * MHZ, 0x800878d1 }, { 1, 25 * MHZ, 0x800878d5 }, { 2, 25 * MHZ, 0x800878d3 },
			{ 3, 1562500, 0x800878f7 }, { 0, 1562499, 0x800878f9 }, { 0, 781250, 0x800878f9 }, { 0, 781249, 0 },
			{ 0, 1, 0 },
		}, {	/* 125 MHz / 2 to 256, at most 40; manual start, WP and HOLD high */
			{ 0, 0, 0x20080008 }, { 0, 31250000, 0x20080008 }, { 1, 31249999, 0x20080014 }, { 2, 10 * MHZ, 0x2008001a },
			{ 3, 976562, 0x20080036 }, { 0, 976561, 0x20080038 }, { 0, 488281, 0x20080038 }, { 0, 488280, 0 },
			{ 0, 1, 0 },
		}, {	/* 200 MHz / 4 to 32, at most 25; chip select 0, on */
			{ 0, 0, 0x80183801 }, { 0, 25 * MHZ, 0x80183801 }, { 1, 25 * MHZ - 1, 0x80203805 },
			{ 2, 20 * MHZ, 0x80203803 }, { 3, 10 * MHZ, 0x80483807 }, { 0, 6250000, 0x80783801 },
			{ 0, 6249999, 0 }, { 0, 1, 0 }, { 0, 7 * MHZ, 0x80703801 },
		}
	};
	enum kind kind = ctl()->kind;
	uint32_t at = kind == GQSPI ? 0x100 : 0;
	uint8_t c = 0x9f;
	unsigned i, st;

	ready();
	for (i = 0; i < 9; i++) {
		uint32_t lo = set[kind][i].lo, hz = set[kind][i].hz, want = set[kind][i].value, value = 0;

		if (kind <= QSPI)
			st = mk_gio(0, SPI_GIO_OP_XFER, settings(lo | HOLD, hz), NULL, 0, 1000);
		else	/* these keep the last command's */
			st = mk_gio(0, SPI_GIO_OP_SEND, settings(lo, hz), &c, 1, 1000);
		if (st == UDI_OK)
			value = reg(at) & (kind == GQSPI ? ~0x10000000u : ~0u);
		qt_check(value == want && st == (want ? UDI_OK : UDI_STAT_NOT_UNDERSTOOD),
			 "mode %u, %u Hz: configuration register %x", lo, hz, value);
		if (st == UDI_OK && kind <= QSPI &&
		    (mk_gio(0, SPI_GIO_OP_XFER, settings(lo, hz), NULL, 0, 1000) != UDI_OK || !selected(-1)))
			qt_check(false, "and the chip select becomes idle");
	}
}

struct refusal { unsigned op; uint32_t lo, hi; size_t size; unsigned status; const char *what; };
static uint8_t junk[65537];

static void refuse(const struct refusal *r, unsigned n)
{
	while (n--) {
		unsigned st = mk_gio(0, r->op, settings(r->lo, r->hi), junk, r->size, 1000);

		qt_check(st == r->status, "%s: status %u", r->what, st);
		r++;
	}
}
#define REFUSE(list)	refuse(list, sizeof (list) / sizeof *(list))

static void refused(void)
{
	static const struct refusal all[] = {
		{ SPI_GIO_OP_XFER, SPI_GIO_LOOP, MHZ * 10, 0, UDI_STAT_NOT_SUPPORTED, "loopback" },
		{ SPI_GIO_OP_XFER, SPI_GIO_WORD(16), MHZ * 10, 0, UDI_STAT_NOT_SUPPORTED, "words of 16 bits" },
		{ SPI_GIO_OP_XFER, SPI_GIO_WORD(33), MHZ * 10, 0, UDI_STAT_NOT_UNDERSTOOD, "words of 33 bits" },
		{ SPI_GIO_OP_XFER, 0x80, MHZ * 10, 0, UDI_STAT_NOT_UNDERSTOOD, "an unknown flag" },
		{ SPI_GIO_OP_XFER, HOLD | SPI_GIO_NO_CS, MHZ * 10, 0, UDI_STAT_NOT_UNDERSTOOD, "a hold of nothing" },
		{ SPI_GIO_OP_XFER, 0, 400000, 0, UDI_STAT_NOT_UNDERSTOOD, "a clock below the slowest" },
		{ SPI_GIO_OP_XFER, 0, MHZ * 10, 65537, UDI_STAT_NOT_UNDERSTOOD, "too many bytes" },
		{ UDI_GIO_OP_READ, 0, 0, 1, UDI_STAT_NOT_SUPPORTED, "another operation" },
		{ SPI_GIO_OP_LIMITS, 0, 0, SPI_LIMITS_SIZE - 1, UDI_STAT_NOT_UNDERSTOOD, "a short buffer for the limits" },
	}, both_only[] = {
		{ SPI_GIO_OP_SEND, 0, MHZ * 10, 1, UDI_STAT_NOT_SUPPORTED, "one direction" },
		{ SPI_GIO_OP_RECEIVE, 0, MHZ * 10, 1, UDI_STAT_NOT_SUPPORTED, "the other" },
	}, no_flash[] = {
		{ SPI_GIO_OP_READ_FLASH, 0, READ3, 1, UDI_STAT_NOT_SUPPORTED, "a flash read" },
	}, with_flash[] = {
		{ SPI_GIO_OP_READ_FLASH, 0, 0, 1, UDI_STAT_NOT_UNDERSTOOD, "a flash read without a command" },
		{ SPI_GIO_OP_READ_FLASH, 0, READ3, 65537, UDI_STAT_NOT_UNDERSTOOD, "one of too many bytes" },
		{ SPI_GIO_OP_READ_FLASH, 0xffffff, READ3, 2, UDI_STAT_NOT_UNDERSTOOD, "one across 16 MiB" },
		{ SPI_GIO_OP_READ_FLASH, 0x1000000, READ3, 1, UDI_STAT_NOT_UNDERSTOOD, "one above" },
		{ SPI_GIO_OP_READ_FLASH, 0xffffffff, READ4, 2, UDI_STAT_NOT_UNDERSTOOD, "one across 4 GiB" },
		{ SPI_GIO_OP_READ_FLASH, 0, SPI_FLASH_READ(3, 0, 400), 1, UDI_STAT_NOT_UNDERSTOOD, "one at 400 kHz" },
	}, window[] = {
		{ SPI_GIO_OP_READ_FLASH, 0, READ4, 1, UDI_STAT_NOT_SUPPORTED, "one with 4 address bytes" },
		{ SPI_GIO_OP_READ_FLASH, 0, SPI_FLASH_READ(0x6b, 1, 0), 1, UDI_STAT_NOT_SUPPORTED, "one of another command" },
		{ SPI_GIO_OP_READ_FLASH, 0, SPI_FLASH_READ(0x0b, 0, 0), 1, UDI_STAT_NOT_SUPPORTED, "one without its dummy byte" },
	}, half[] = {
		{ SPI_GIO_OP_XFER, 0, MHZ * 10, 1, UDI_STAT_NOT_SUPPORTED, "both directions at once" },
		{ SPI_GIO_OP_SEND, SPI_GIO_NO_CS, MHZ * 10, 1, UDI_STAT_NOT_SUPPORTED, "clocks for nobody" },
	}, whole[] = {
		{ SPI_GIO_OP_RECEIVE, 0, MHZ * 10, 1, UDI_STAT_NOT_SUPPORTED, "an answer without a command" },
		{ SPI_GIO_OP_SEND, HOLD, MHZ * 10, 262, UDI_STAT_NOT_SUPPORTED, "a command of 262 bytes" },
		{ SPI_GIO_OP_READ_FLASH, 0, SPI_FLASH_READ(0x0b, 4, 0), 1, UDI_STAT_NOT_SUPPORTED, "a read with 4 dummy bytes" },
	};
	uint8_t c = 0x9f, id[4], before = 0;
	unsigned st, status;

	ready();
	memset(junk, 0, sizeof junk);
	REFUSE(all);
	if (ctl()->flags & SPI_LIM_F_FLASH)
		REFUSE(with_flash);
	else
		REFUSE(no_flash);
	if (ctl()->kind == SPI)
		REFUSE(both_only);
	if (ctl() == &c_qspi7000)
		REFUSE(window);
	if (ctl()->flags & SPI_LIM_F_HALF)
		REFUSE(half);
	if (ctl()->kind == OSPI)
		REFUSE(whole);
	qt_check(!qt_interrupts(NULL), "no interrupts");

	/* A hold: these settings only, no window, and the others wait. */
	id[0] = c;
	st = ctl()->flags & SPI_LIM_F_HALF ? send(0, HOLD, &c, 1) : xfer(0, HOLD, id, 1);
	qt_check(st == UDI_OK && (ctl()->kind > QSPI || selected(0)), "chip select 0 is held");
	qt_check(mk_gio(0, SPI_GIO_OP_XFER, settings(HOLD, 20 * MHZ), NULL, 0, 1000) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, SPI_GIO_OP_XFER, settings(HOLD | SPI_GIO_CPHA, 25 * MHZ), NULL, 0, 1000) == UDI_STAT_NOT_UNDERSTOOD,
		 "it does not take another clock or mode");
	if (ctl()->flags & SPI_LIM_F_FLASH)
		qt_check(flash(0, READ3, 0, id, 1) == UDI_STAT_NOT_UNDERSTOOD, "nor a flash read");
	if (ctl()->kind == OSPI) {
		qt_check(receive(0, HOLD, id, 1) == UDI_STAT_NOT_SUPPORTED, "an answer cannot hold");
		qt_check(receive(0, 0, junk, 257) == UDI_STAT_NOT_SUPPORTED, "or be longer than 256 bytes");
		qt_check(send(0, HOLD, junk, 261) == UDI_STAT_NOT_SUPPORTED, "nor a command longer than 261");
	}
	if (children() > 1) {
		st = ctl()->flags & SPI_LIM_F_HALF ? SPI_GIO_OP_SEND : SPI_GIO_OP_XFER;
		before = 0x05;
		qt_check(!mk_gio_start(1, 1, st, settings(0, 25 * MHZ), &before, 1), "a request for another chip");
		qt_run(5000);
		qt_check(!mk_gio_done(1, 1, &status, NULL), "waits");
	}
	qt_check(limit(0, SPI_LIM_CS) == 0, "the limits do not disturb the hold");
	st = ctl()->flags & SPI_LIM_F_HALF ? receive(0, 0, id, 3) : xfer(0, 0, id, 3);
	qt_check(st == UDI_OK && !memcmp(id, ctl()->chip->id, 3), "the held chip answers");
	if (children() > 1)
		qt_check(QT_WAIT(mk_gio_done(1, 1, &status, NULL), 100) && status == UDI_OK, "and the other one afterwards");

	if (ctl()->kind <= QSPI) {
		id[0] = 0x9f;
		qt_check(xfer(0, SPI_GIO_NO_CS, id, 4) == UDI_OK && memcmp(id + 1, ctl()->chip->id, 3) && selected(-1),
			 "clocks for nobody are heard by nobody");
	}
	if (ctl()->kind == QSPI) {
		c = 0x9f;
		qt_check(send(0, HOLD, &c, 1) == UDI_OK && receive(0, 0, id, 3) == UDI_OK &&
			 !memcmp(id, ctl()->chip->id, 3), "it takes SEND and RECEIVE too");
	}
}

/* A page program that the OSPI controller cannot make. */
static void commands(void)
{
	uint8_t b[261], *want = contents(1);
	uint32_t at = 4096;
	unsigned st;

	ready();
	b[0] = 0x21;
	b[1] = b[2] = 0;
	b[3] = at >> 8;
	b[4] = 0;
	qt_check(change(1, b, 5), "a sector erased");
	memset(want + at, 0xff, 4096);
	b[0] = 0x12;
	b[4] = 1;
	st = send(1, 0, b, 261);
	qt_check(st == UDI_STAT_NOT_SUPPORTED, "256 bytes from the second byte of a page on: status %u", st);
	/* The same command in pieces, and with 3 address bytes. */
	b[0] = 0x06;
	qt_check(send(1, 0, b, 1) == UDI_OK, "write enable");
	b[0] = 0x12;
	b[4] = 0;
	qt_pattern(b + 5, 256, 77);
	memcpy(want + at, b + 5, 256);
	qt_check(send(1, HOLD, b, 3) == UDI_OK && send(1, HOLD, b + 3, 100) == UDI_OK && send(1, 0, b + 103, 158) == UDI_OK,
		 "a page in three pieces");
	qt_check(plain_read(1, want, at, 256), "reads back");
	at += 512;
	b[0] = 0x02;
	b[1] = 0;
	b[2] = at >> 8;
	b[3] = 0;
	qt_pattern(b + 4, 256, 78);
	memcpy(want + at, b + 4, 256);
	qt_check(change(1, b, 260) && plain_read(1, want, at, 256), "so does one with 3 address bytes");
	/* A hold that ends without data, and one that ends with nothing. */
	b[0] = 0x04;
	qt_check(send(1, HOLD, b, 1) == UDI_OK && send(1, 0, NULL, 0) == UDI_OK && !(flash_status(1) & 2),
		 "an empty request sends what was collected");
	qt_check(send(1, 0, NULL, 0) == UDI_OK && receive(1, 0, NULL, 0) == UDI_OK, "empty requests do nothing");
	qt_check(plain_read(1, want, at, 4), "and the chip still answers");
	free(want);
}

/* Lengths that are not whole words */
static void odd(void)
{
	uint8_t *want = contents(1), erase[5] = { 0x21, 0, 0, 0x10, 0 };

	ready();
	memset(want + 4096, 0xff, 4096);
	qt_check(change(1, erase, 5) && program(1, want, 4096, 255) && program(1, want, 4096 + 256 + 13, 17) &&
		 program(1, want, 4096 + 512 + 1, 14) && program(1, want, 4096 + 768, 254) &&
		 plain_read(1, want, 4096, 256) && plain_read(1, want, 4096 + 256, 256) &&
		 plain_read(1, want, 4096 + 512, 256) && plain_read(1, want, 4096 + 768, 256),
		 "programs of 255, 17, 14 and 254 bytes read back");
	free(want);
	only_says(SAYS_WORDS, NULL, NULL);
}

static uint32_t took(uint64_t since)
{
	return (uint32_t)((qt_now() - since) / 1000);
}

/* A register whose value ends a transfer or a command. */
static unsigned end_register(void)
{
	return ctl()->kind <= QSPI ? 0x04 : ctl()->kind == GQSPI ? 0x104 : 0x90;
}

/* One request under a hold, which does not read the status register before its
 * end. For the OSPI controller it is a command. */
static unsigned held_request(void)
{
	uint8_t b[4] = { 0x05, 0, 0, 0 };

	return ctl()->flags & SPI_LIM_F_HALF ? send(0, 0, b, 1) : xfer(0, HOLD, b, 4);
}

static void hold(void)
{
	uint8_t b = 0x05;

	/* the last one's, if it is still there */
	if (!(ctl()->flags & SPI_LIM_F_HALF))
		xfer(0, 0, NULL, 0);
	if (!(ctl()->flags & SPI_LIM_F_HALF) && xfer(0, HOLD, &b, 1) != UDI_OK)
		qt_check(false, "a hold");
}

/* Registers read as if the controller were busy, stuck or gone. */
static void errors(void)
{
	const char *dev = qt_case->devices[0]->name;
	uint32_t end = end_register(), busy = ctl()->kind == OSPI ? 2 : 0, isr = ctl()->kind == OSPI ? 0x40 : end;
	uint8_t *want = contents(0), b[4];
	unsigned long before;
	uint64_t start;
	unsigned st;

	ready();
	qt_unclaimed();
	start = qt_now();
	qt_check(plain_read(0, want, 5, 200) && took(start) < 500, "200 bytes, %u us", took(start));

	/* The interrupt line is shared: nothing pending, or all ones. */
	hold();
	before = qt_interrupts(dev);
	qt_inject(dev, 0, isr, 0, 1);
	qt_check(held_request() == UDI_OK && qt_unclaimed() == 1 && !qt_injections_left(),
		 "an interrupt of another device is not claimed");
	hold();
	qt_inject(dev, 0, isr, 0xffffffff, 1);
	if (ctl()->kind == GQSPI)
		qt_inject_also(dev, 0, 0x110, 0xffffffff, 1);
	qt_check(held_request() == UDI_OK && qt_unclaimed() == 1 && !qt_injections_left(),
		 "nor is one when the registers read as ones");

	/* Without interrupts the timer looks. */
	hold();
	held_request();
	if (!(ctl()->flags & SPI_LIM_F_HALF))
		qt_check(xfer(0, 0, NULL, 0) == UDI_OK, "the hold ends");
	qt_hold_interrupts(true);
	before = qt_interrupts(dev);
	start = qt_now();
	qt_check(id_right(0) && qt_interrupts(dev) == before && took(start) < 10000,
		 "a lost interrupt costs time only, %u us", took(start));
	hold();
	qt_inject(dev, 0, end, busy, 2);
	start = qt_now();
	qt_check(held_request() == UDI_OK && !qt_injections_left() && took(start) < 10000, "so does a slow controller, %u us",
		 took(start));
	hold();
	qt_inject(dev, 0, end, 0xffffffff, 1);
	st = held_request();
	qt_check(st == UDI_STAT_NOT_RESPONDING, "a controller that is gone: status %u", st);
	if (ctl()->kind <= QSPI)
		qt_check(selected(-1), "and the hold is over");
	hold();
	qt_inject(dev, 0, end, busy, 1000);
	start = qt_now();
	st = held_request();
	qt_check(st == UDI_STAT_TIMEOUT && took(start) < 50000, "one that hangs: status %u after %u us", st, took(start));
	qt_inject(dev, 0, end, 0, 0);
	if (ctl()->kind <= QSPI) {
		hold();
		qt_inject(dev, 0, end, 0x11, 1);
		st = held_request();
		qt_check(st == UDI_STAT_HW_PROBLEM, "lost data: status %u", st);
	}
	if (ctl()->kind == GQSPI) {
		qt_inject(dev, 0, 0x814, 4, 1);
		st = flash(0, FAST3, 0, b, 4);
		qt_check(st == UDI_STAT_HW_PROBLEM && !qt_injections_left(), "a DMA error: status %u", st);
		qt_inject(dev, 0, 0x814, 0, 1000);
		st = flash(0, FAST3, 0, b, 4);
		qt_check(st == UDI_STAT_TIMEOUT, "DMA that does not end: status %u", st);
		qt_inject(dev, 0, 0x814, 0, 0);
	}
	if (ctl()->kind == OSPI) {
		static uint8_t got[3000];
		uint8_t page[21] = { 0x06, 0, 0, 0, 0 };

		/* DMA always fails here, see README.md. */
		qt_check(flash(0, FAST3, 501, got, 3000) == UDI_OK && !memcmp(got, want + 501, 3000),
			 "without DMA the processor reads");
		qt_inject(dev, 0, 0x2c, 0, 3);
		start = qt_now();
		qt_check(flash(0, FAST3, 501, got, 3000) == UDI_OK && !memcmp(got, want + 501, 3000) && took(start) < 10000 &&
			 !qt_injections_left(), "it waits for slow data, %u us", took(start));
		/* The timer finds the end of a command, and its interrupt comes
		 * afterwards. The next wait is for something else. */
		st = id_right(0);
		qt_hold_interrupts(false);
		before = qt_interrupts(dev);
		qt_run(100);
		qt_check(st && qt_interrupts(dev) == before + 1, "a late interrupt");
		qt_hold_interrupts(true);
		memset(got, 0x5a, sizeof got);
		qt_inject(dev, 0, 0x2c, 0, 2);
		qt_check(flash(0, FAST3, 501, got, 3000) == UDI_OK && !memcmp(got, want + 501, 3000) &&
			 !qt_injections_left(), "does not confuse the flash read after it");
		qt_inject(dev, 0, 0x2c, 0, 1000);
		st = flash(0, FAST3, 0, b, 4);
		qt_check(st == UDI_STAT_TIMEOUT, "data that never comes: status %u", st);
		qt_inject(dev, 0, 0x2c, 0xffffffff, 1);
		st = flash(0, FAST3, 0, b, 4);
		qt_check(st == UDI_STAT_NOT_RESPONDING, "a controller that is gone: status %u", st);
		send(0, 0, page, 1);
		page[0] = 0x12;
		qt_inject(dev, 0, 0x70, 0, 1000);
		st = send(0, 0, page, sizeof page);
		qt_check(st == UDI_STAT_TIMEOUT, "a write that does not end: status %u", st);
		qt_inject(dev, 0, 0x70, 0, 0);
		qt_inject(dev, 0, 0x8c, 2, 1000);
		page[0] = 0x9f;
		st = send(0, HOLD, page, 1) == UDI_OK ? receive(0, 0, page, 20) : 0;
		qt_check(st == UDI_STAT_HW_PROBLEM, "memory that is not read: status %u", st);
		qt_inject(dev, 0, 0x8c, 0, 0);
	}
	qt_hold_interrupts(false);
	before = qt_interrupts(dev);
	qt_check(id_right(0) && plain_read(0, want, 77, 250) && qt_interrupts(dev) > before, "and it works again");
	if (ctl()->flags & SPI_LIM_F_FLASH)
		qt_check(flash(0, FAST3, 78, b, 4) == UDI_OK && !memcmp(b, want + 78, 4), "with flash reads");
	free(want);
	if (ctl()->kind == OSPI)
		only_says(SAYS_DMA, NULL, NULL);
}

/* Boards described wrongly, and what firmware may leave. */
static void probe(void)
{
	static const struct { unsigned attr; bool absent; uint32_t value; const char *what; } wrong[] = {
		{ 0, true, 0, "a controller without a clock" }, { 0, false, 999999, "a clock below 1 MHz" },
		{ 1, false, 0, "no chip select" }, { 1, false, 5, "a fifth chip select" },
	};
	struct qt_device *d = (struct qt_device *)(uintptr_t)qt_case->devices[0];
	struct qt_range window = d->regs[1];
	struct qt_irq irq = d->irqs[0];
	unsigned i, id = ctl()->kind == GQSPI ? 0x1fc : 0xfc;

	ready();
	qt_unbind("zynqspi");
	qt_check(restored(), "the registers are as they were");
	for (i = 0; i < sizeof wrong / sizeof *wrong; i++) {
		struct qt_attr *attr = &d->attrs[wrong[i].attr], saved = *attr;

		if (wrong[i].absent)
			attr->name = "something_else";
		attr->value = wrong[i].value;
		qt_rescan();
		qt_check(!qt_bound("zynqspi") && !mk_gio_units(), "%s is refused", wrong[i].what);
		*attr = saved;
	}
	if (ctl()->kind == OSPI) {
		memset(&d->regs[1], 0, sizeof window);
		qt_rescan();
		qt_check(!qt_bound("zynqspi"), "a controller without its window is refused");
		d->regs[1] = window;
	}
	qt_inject(d->name, 0, id, 0xffffffff, 1);
	qt_rescan();
	qt_check(!qt_bound("zynqspi") && !qt_injections_left(), "so is a controller that is not there");
	if (ctl()->kind != OSPI) {
		qt_inject(d->name, 0, id, 0x01020304, 1);
		qt_rescan();
		qt_check(!qt_bound("zynqspi") && !qt_injections_left(), "and another one");
	}
	memset(&d->irqs[0], 0, sizeof irq);
	qt_rescan();
	qt_check(!qt_bound("zynqspi"), "one without an interrupt is refused");
	d->irqs[0] = irq;
	qt_check(restored(), "and all of them are left as they were");

	/* A boot loader stopped in the middle of something. */
	switch (ctl()->kind) {
	case SPI:
	case QSPI:
		set_reg(0x00, ctl()->kind == SPI ? 0x7809 : 0x800878c9);
		set_reg(0x14, 1);
		set_reg(0x08, 0x7f);
		for (i = 0; i < 9; i++)
			set_reg(0x1c, 0x9f);
		if (ctl()->kind == QSPI)
			set_reg(0xa0, 0x80000003);
		break;
	case GQSPI:
		set_reg(0x144, 1);
		set_reg(0x114, 1);
		set_reg(0x100, 0);
		set_reg(0x108, 0xfbe);
		set_reg(0x140, 0x5512);		/* a byte for chip select 0 */
		set_reg(0x818, 0xfe);
		break;
	default:
		set_reg(0x44, 0x7fff);
		set_reg(0x00, 0x80783881);
		set_reg(0x90, 0x05800001);
		break;
	}
	look();
	qt_rescan();
	ready();
	qt_check(id_right(0) && id_right(0), "what firmware left does no harm");
	qt_unbind("zynqspi");
}

/* The operation that takes long, one that every controller has. */
static unsigned long_request(int cs, int slot, uint8_t *data, unsigned size)
{
	memset(data, 0, size);
	if (ctl()->flags & SPI_LIM_F_FLASH)
		return (unsigned)mk_gio_start(cs, slot, SPI_GIO_OP_READ_FLASH, settings(0, FAST3), data, size);
	return (unsigned)mk_gio_start(cs, slot, SPI_GIO_OP_XFER, settings(0, 25 * MHZ), data, size);
}

static void unbind(void)
{
	static uint8_t data[2][12][4096];
	unsigned status, n, i, busy = 0, terminated = 0, lost = 0, ok = 0, tries = 12;
	uint8_t b = 0x9f;
	int cs, last = children() - 1;

	ready();
	/* Chip select 0 has the bus, and there are more requests than fit. */
	b = 0x9f;
	status = ctl()->flags & SPI_LIM_F_HALF ? send(0, HOLD, &b, 1) : xfer(0, HOLD, &b, 1);
	qt_check(status == UDI_OK && (ctl()->kind > QSPI || selected(0)), "chip select 0 is held");
	if (last > 0) {
		for (n = 0; n < 12; n++)
			for (cs = 1; cs < 3; cs++)
				long_request(cs, (int)n, data[cs - 1][n], 4096);
		qt_run(1000);
		for (n = 0; n < 12; n++)
			for (cs = 1; cs < 3; cs++)
				if (mk_gio_done(cs, (int)n, &status, NULL))
					busy += status == UDI_STAT_BUSY;
		qt_check(busy == 8, "%u requests are too many", busy);
	}
	qt_unbind("zynqspi");
	for (n = 0; n < 12 && last > 0; n++)
		for (cs = 1; cs < 3; cs++)
			if (mk_gio_done(cs, (int)n, &status, NULL)) {
				terminated += status == UDI_STAT_TERMINATED;
				ok += status == UDI_OK;
			}
	if (last > 0)
		qt_check(terminated + ok == 16 && terminated >= 14, "unbind ends the other %u, %u were done", terminated, ok);
	qt_check(restored(), "nobody is selected and the controller is off");

	/* Waiting for an interrupt */
	qt_rescan();
	ready();
	qt_hold_interrupts(true);
	long_request(0, 0, data[0][0], 4096);
	if (ctl()->kind != QSPI) {
		qt_run(300);
		qt_check(!mk_gio_done(0, 0, &status, NULL), "a transfer is under way");
	}
	qt_unbind("zynqspi");
	qt_check(mk_gio_done(0, 0, &status, NULL) && (status == UDI_STAT_TERMINATED || ctl()->kind == QSPI) && restored(),
		 "unbind stops it: status %u", status);
	if (ctl()->kind == GQSPI || ctl()->kind == OSPI) {
		uint32_t dma = ctl()->kind == GQSPI ? 0x814 : 0x1814;

		/* A DMA engine keeps its address if it is not left to finish. */
		qt_rescan();
		ready();
		long_request(0, 0, data[0][0], 4096);
		qt_run(300);
		n = mk_gio_done(0, 0, &status, NULL);
		qt_inject(ctl()->kind == GQSPI ? "gqspi" : "ospi", 0, dma, 0, 3);
		if (ctl()->kind == OSPI)
			qt_inject_also("ospi", 0, 0x1014, 0, 3);
		qt_unbind("zynqspi");
		qt_check(!n && mk_gio_done(0, 0, &status, NULL) && status == UDI_STAT_TERMINATED && !qt_injections_left() &&
			 restored(), "unbind waits for the DMA engine, %u looks left", qt_injections_left());
		qt_inject(ctl()->kind == GQSPI ? "gqspi" : "ospi", 0, dma, 0, 0);
	}
	qt_hold_interrupts(false);

	/* At many moments */
	for (i = 0, terminated = ok = 0; i < tries; i++) {
		qt_rescan();
		if (mk_gio_units() != children())
			qt_fatal("not bound again");
		for (n = 0; n < 3; n++)
			long_request(last, (int)n, data[0][n], 4096);
		for (n = 0; n < i; n++)
			qt_poll();
		qt_unbind("zynqspi");
		for (n = 0; n < 3; n++)
			if (!mk_gio_done(last, (int)n, &status, NULL))
				lost++;
			else if (status == UDI_STAT_TERMINATED)
				terminated++;
			else if (status == UDI_OK)
				ok++;
		if (!restored())
			break;
	}
	qt_check(i == tries && !lost && terminated + ok == 3 * tries && terminated > 0,
		 "%u more cut short, %u complete, %u lost", terminated, ok, lost);
	qt_rescan();
	ready();
	qt_check(id_right(0) && id_right(last), "bound again it works");
	if (ctl()->kind == OSPI)
		only_says(SAYS_DMA, NULL, NULL);
}

/* On silicon, the DMA engine and the processor do not see the window at the
 * same time. In QEMU 8.2 the DMA engine never does, and the processor only
 * while it should not. So the data cannot arrive here. The multiplexer has to
 * be right, and the failures orderly. */
static void mux(void)
{
	uint8_t *want = contents(0), got[100], page[5 + 16] = { 0x12, 0, 0, 0, 0 };
	uint64_t at = 0xf1060504;
	unsigned st;

	ready();
	qt_unbind("zynqspi");
	qt_write(at, 4, QT_LITTLE, 3);
	qt_rescan();
	ready();
	qt_check(id_right(0) && plain_read(0, want, 1003, 100) && qt_read(at, 4, QT_LITTLE) == 3,
		 "commands leave the multiplexer alone");
	qt_hold_interrupts(true);
	mk_gio_start(0, 0, SPI_GIO_OP_READ_FLASH, settings(1003, FAST4), got, 100);
	qt_run(100);
	qt_check(!mk_gio_done(0, 0, &st, NULL) && qt_read(at, 4, QT_LITTLE) == 1,
		 "a flash read gives the window to the DMA engine");
	qt_hold_interrupts(false);
	qt_check(QT_WAIT(mk_gio_done(0, 0, &st, NULL), 1000) && st == UDI_STAT_HW_PROBLEM && qt_read(at, 4, QT_LITTLE) == 3,
		 "and then to the processor, which finds that it does not work: status %u", st);
	qt_write(at, 4, QT_LITTLE, 1);
	st = send(0, 0, page, sizeof page);
	qt_check(st == UDI_STAT_TIMEOUT && qt_read(at, 4, QT_LITTLE) == 3, "a write gives it to the processor: status %u", st);
	qt_check(id_right(0) && plain_read(0, want, 1003, 100), "afterwards commands work");
	qt_unbind("zynqspi");
	qt_check(qt_read(at, 4, QT_LITTLE) == 3, "unbind restores the multiplexer");
	free(want);
	only_says(SAYS_DMA, SAYS_READ, SAYS_WRITE);
}

/* The DMA engine cannot deliver in QEMU 8.2, so the test does it: it takes the
 * addresses and sizes from the registers, writes the data to memory and lets
 * the registers say that all is done. This is the driver's half of the way. */
static void dma(void)
{
	static uint8_t got[2 * 16384 + 1000];
	const char *dev = qt_case->devices[0]->name;
	uint8_t *want = contents(0);
	uint32_t at = 20003, from = at & ~3u, end = at + sizeof got, size;
	unsigned st, i;

	ready();
	memset(got, 0x5a, sizeof got);
	qt_hold_interrupts(true);
	mk_gio_start(0, 0, SPI_GIO_OP_READ_FLASH, settings(at, FAST4), got, sizeof got);
	for (i = 0; i < 3; i++) {
		uint32_t memory;

		if (!QT_WAIT(reg(0x68) == from, 100))
			qt_fatal("part %u does not begin at %x but at %x", i, from, reg(0x68));
		size = reg(0x6c);
		/* The first time, QEMU's engines run and count, although what
		 * they move is not the data. It gives the source an address
		 * of its own then. */
		memory = reg(0x1800) - (size - reg(0x1804));
		qt_check((reg(0) & 0x8001) == 0x8001 && reg(0x04) == (0x0c | 8u << 24) && (reg(0x14) & 15) == 3 &&
			 reg(0x1000) == (i ? 0xc0000000 : size) && reg(0x1c) == 0xc0000000 && !reg(0x1828) && !reg(0x1028) &&
			 !reg(0x64), "part %u: DMA from the window, fast read with 4 address bytes", i);
		qt_check(size && !(size % 4) && size <= 16384 + 8 && from + size <= end + 3 && !(memory % 4),
			 "%u bytes from %x to %x", size, from, memory);
		memcpy(qt_ram(memory, size), want + from, size);
		qt_inject(dev, 0, 0x60, 0x20, 1);
		qt_inject_also(dev, 0, 0x1814, 2, 1);
		qt_inject_also(dev, 0, 0x1014, 0, 1);
		if (!QT_WAIT(!qt_injections_left(), 100))
			qt_fatal("nobody looks at the DMA engine");
		from = (at + 16384 * (i + 1)) & ~3u;
	}
	qt_check(QT_WAIT(mk_gio_done(0, 0, &st, NULL), 100) && st == UDI_OK && !memcmp(got, want + at, sizeof got),
		 "what is in memory reaches the client, %u bytes", (unsigned)sizeof got);
	qt_check(!reg(0x64), "the processor did not read");
	free(want);
	qt_hold_interrupts(false);
	/* its own engine never ends the second part */
	only_says(SAYS_DMA, SAYS_RUNNING, NULL);
}

/* ---- cases --------------------------------------------------------------------------------- */

#define CASE(title, b, device, function, ...) { .name = title, .board = &b, .devices = QT_DEVICES(&device), \
	.prepare = images, .run = function, .args = QT_LIST(__VA_ARGS__) }
#define OSPI_CASE(title, device, function, why) { .name = title, .board = &versal, .devices = QT_DEVICES(&device), \
	.prepare = images, .run = function, .args = QT_LIST(ON_OSPI), .guest_errors = why }
#define BLOCKED	"QEMU 8.2 does not let the DMA engine read the window"

const struct qt_case qt_cases[] = {
	CASE("zynq-spi0", zynq, spi7000_0, every, ON_SPI0),
	CASE("zynq-spi1", zynq_a64, spi7000_1, every, ON_SPI1),
	CASE("zynq-qspi", zynq, qspi7000, every, ON_QSPI),
	CASE("zynq-qspi-a64", zynq_a64, qspi7000, every, ON_QSPI),
	CASE("zynq-qspi-dt", zynq, qspi7000_dt, every, ON_QSPI),
	CASE("zcu102-spi0", zcu102, spi_mp_0, every, MTD(0, 0)),
	CASE("zcu102-spi1", zcu102, spi_mp_1, every, MTD(1, 0)),
	CASE("zcu102-gqspi", zcu102, gqspi, every, ON_GQSPI),
	OSPI_CASE("versal-ospi", ospi, every, BLOCKED),
	CASE("versal-ospi-commands", versal, ospi, commands, ON_OSPI),
	OSPI_CASE("versal-ospi-odd", ospi, odd, "it wants whole words, but Linux writes other lengths to the hardware too"),
	OSPI_CASE("versal-ospi-mux", ospi_mux, mux, BLOCKED ", nor a processor that has the window"),
	OSPI_CASE("versal-ospi-dma", ospi, dma, BLOCKED),
	CASE("spi-clocks", zcu102, spi_mp_0, clocks, MTD(0, 0)),
	CASE("qspi-clocks", zynq, qspi7000, clocks, ON_QSPI),
	CASE("gqspi-clocks", zcu102, gqspi, clocks, ON_GQSPI),
	CASE("ospi-clocks", versal, ospi, clocks, ON_OSPI),
	CASE("spi-refused", zynq, spi7000_0, refused, ON_SPI0),
	CASE("qspi-refused", zynq, qspi7000, refused, ON_QSPI),
	CASE("qspi-dt-refused", zynq, qspi7000_dt, refused, ON_QSPI),
	CASE("gqspi-refused", zcu102, gqspi, refused, ON_GQSPI),
	CASE("ospi-refused", versal, ospi, refused, ON_OSPI),
	CASE("spi-errors", zynq, spi7000_0, errors, ON_SPI0),
	CASE("qspi-errors", zynq, qspi7000, errors, ON_QSPI),
	CASE("gqspi-errors", zcu102, gqspi, errors, ON_GQSPI),
	OSPI_CASE("ospi-errors", ospi, errors, BLOCKED),
	CASE("spi-probe", zynq, spi7000_0, probe, ON_SPI0),
	CASE("qspi-probe", zynq, qspi7000, probe, ON_QSPI),
	CASE("gqspi-probe", zcu102, gqspi, probe, ON_GQSPI),
	CASE("ospi-probe", versal, ospi, probe, ON_OSPI),
	CASE("spi-unbind", zynq, spi7000_0, unbind, ON_SPI0),
	CASE("qspi-unbind", zynq, qspi7000, unbind, ON_QSPI),
	CASE("gqspi-unbind", zcu102, gqspi, unbind, ON_GQSPI),
	OSPI_CASE("ospi-unbind", ospi, unbind, BLOCKED),
	{0}
};
