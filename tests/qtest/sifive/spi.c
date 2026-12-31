/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_sifive_spi on sifive_u: a flash chip behind QSPI0 and an SD card behind
 * QSPI2. The test is the client and speaks their protocols. */
#include <string.h>
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include "sifive.h"
#include "../common/spi/spi_gio.h"
#include "mk_gio.h"

/* Registers, from the FU540-C000 manual. */
#define SCKDIV	0x00
#define SCKMODE	0x04
#define CSDEF	0x14
#define CSMODE	0x18
#define FMT	0x40
#define RXDATA	0x4c
#define IE	0x70
#define IP	0x74

#define HOLD	SPI_GIO_HOLD
#define MHZ	1000000u

/* The cases with these see the controller's own lines: 0 is the interrupt and
 * 1 the chip select, low when active. */
#define LINES	{ QT_LINE(0) }
#define QSPI(base_, irqs_, ...) { \
	.name = "spi", .compatible = { "sifive,fu540-c000-spi", "sifive,spi0" }, \
	.regs = { { .base = base_, .size = 0x1000, .widths = 4 } }, .irqs = irqs_, .attrs = { __VA_ARGS__ }, \
}
#define CLOCK	QT_U32("plat_clock_frequency", FU540_TLCLK)
const struct qt_device spi_flash = QSPI(FU540_QSPI0, LINES, CLOCK, QT_STRING("spi_cs0_compatible", "jedec,spi-nor"),
					QT_U32("spi_cs0_max_hz", 50 * MHZ));

static unsigned long settings(uint32_t lo, uint32_t hz)
{
	return (unsigned long)hz << 32 | lo;
}

static unsigned xfer(uint32_t lo, uint32_t hz, void *data, size_t size)
{
	return mk_gio(0, SPI_GIO_OP_XFER, settings(lo, hz), data, size, 5000);
}

static bool selected(void)
{
	return REG(CSMODE) == 2;
}

static uint32_t limit(unsigned which)
{
	uint8_t b[SPI_LIMITS_SIZE];

	if (mk_gio(0, SPI_GIO_OP_LIMITS, 0, b, sizeof b, 1000) != UDI_OK)
		qt_fatal("no limits");
	return b[which] | b[which + 1] << 8 | b[which + 2] << 16 | (uint32_t)b[which + 3] << 24;
}

static void ready(void)
{
	if (qt_bound("sfspi") != 1 || mk_gio_units() != 1)
		qt_fatal("the driver or its client is not bound");
	qt_check(true, "the driver and its client are bound");
}

/* ---- the SD card --------------------------------------------------------- */

#define CARD_SIZE	(8u << 20)
#define CARD_SEED	0x5d

void spi_card_image(void)
{
	static uint8_t image[64 << 10];

	qt_pattern(image, sizeof image, CARD_SEED);
	qt_save_sparse("card.img", image, sizeof image, CARD_SIZE);
}

static unsigned crc7(const uint8_t *p, size_t n)
{
	unsigned crc = 0, i;

	while (n--)
		for (crc ^= *p++, i = 0; i < 8; i++)
			crc = crc & 0x80 ? (crc << 1) ^ (0x09 << 1) : crc << 1;
	return (crc & 0xff) | 1;
}

static unsigned crc16(const uint8_t *p, size_t n)
{
	unsigned crc = 0, i;

	while (n--)
		for (crc ^= (unsigned)*p++ << 8, i = 0; i < 8; i++)
			crc = crc & 0x8000 ? (crc << 1 ^ 0x1021) & 0xffff : crc << 1;
	return crc;
}

static uint32_t sd_hz;

static uint8_t sd_byte(uint32_t lo)
{
	uint8_t b = 0xff;

	if (xfer(lo, sd_hz, &b, 1) != UDI_OK)
		qt_fatal("a byte from the card failed");
	return b;
}

/* Poll until the card says something else than ff, or not. */
static uint8_t sd_wait(void)
{
	uint8_t b = 0xff;
	int i;

	for (i = 0; i < 100 && b == 0xff; i++)
		b = sd_byte(HOLD);
	return b;
}

/* Send a command and return the first byte of the answer. The card stays selected. */
static uint8_t sd_command(unsigned index, uint32_t argument)
{
	uint8_t c[6] = { 0x40 | index, argument >> 24, argument >> 16, argument >> 8, argument };

	c[5] = crc7(c, 5);
	if (xfer(HOLD, sd_hz, c, 6) != UDI_OK)
		qt_fatal("a command to the card failed");
	return sd_wait();
}

static void sd_end(void)
{
	sd_byte(0);
}

static void sd_start(void)
{
	uint8_t b[10];
	uint8_t r[4], first;
	int i;

	sd_hz = 400000;
	memset(b, 0xff, sizeof b);
	qt_check(xfer(SPI_GIO_NO_CS, sd_hz, b, sizeof b) == UDI_OK && !selected(), "80 clocks for nobody");
	first = sd_command(0, 0);
	qt_check(first == 1 && selected(), "CMD0: the card is idle (%02x) and stays selected", first);
	sd_end();
	qt_check(!selected(), "the end of the hold deselects it");
	first = sd_command(8, 0x1aa);
	memset(r, 0xff, sizeof r);
	qt_check(xfer(HOLD, sd_hz, r, 4) == UDI_OK && first == 1 && r[2] == 1 && r[3] == 0xaa,
		 "CMD8: %02x, voltage %02x, echo %02x", first, r[2], r[3]);
	sd_end();
	for (i = 0, first = 1; i < 100 && first; i++) {
		sd_command(55, 0);
		sd_end();
		first = sd_command(41, 0x40000000);
		sd_end();
	}
	qt_check(first == 0, "ACMD41: the card is ready");
	sd_hz = 0;				/* the fastest: spi_cs0_max_hz */
}

static bool sd_read(uint32_t block, uint8_t *data)
{
	uint8_t b[514], first, token;

	first = sd_command(17, block * 512);
	token = sd_wait();
	memset(b, 0xff, sizeof b);
	if (first || token != 0xfe || xfer(HOLD, sd_hz, b, sizeof b) != UDI_OK)
		return false;
	sd_end();
	memcpy(data, b, 512);
	return crc16(b, 512) == (unsigned)(b[512] << 8 | b[513]);
}

static bool sd_write(uint32_t block, const uint8_t *data)
{
	uint8_t b[1 + 512 + 2], first, answer;
	unsigned crc = crc16(data, 512);
	int i;

	first = sd_command(24, block * 512);
	sd_byte(HOLD);
	b[0] = 0xfe;
	memcpy(b + 1, data, 512);
	b[513] = crc >> 8;
	b[514] = crc;
	if (first || xfer(HOLD, sd_hz, b, sizeof b) != UDI_OK)
		return false;
	answer = sd_wait();
	for (i = 0; i < 100 && sd_byte(HOLD) != 0xff; i++)
		;
	sd_end();
	return (answer & 0x1f) == 5;
}

void spi_card(void)
{
	static const uint32_t blocks[] = { 0, 1, 2, 63, 127, 8 };
	static uint8_t want[CARD_SIZE], image[CARD_SIZE];
	uint8_t got[512], changed[512];
	unsigned i, good = 0;

	ready();
	qt_check(limit(SPI_LIM_MAX_HZ) == 20 * MHZ && limit(SPI_LIM_MIN_HZ) == 61036 && limit(SPI_LIM_CS) == 0 &&
		 limit(SPI_LIM_LENGTH) == mk_gio_size(0) && limit(SPI_LIM_FLAGS) == 0x33 &&
		 limit(SPI_LIM_WORDS) == 0x800080ff, "the limits are right");
	sd_start();
	qt_check(REG(SCKDIV) == 624, "400 kHz: divisor %u", REG(SCKDIV));

	qt_pattern(want, 64 << 10, CARD_SEED);
	if (qt_fault("changed-card"))
		want[63 * 512 + 17] ^= 0x10;
	for (i = 0; i < sizeof blocks / sizeof *blocks; i++)
		good += sd_read(blocks[i], got) && !memcmp(got, want + blocks[i] * 512, 512);
	qt_check(good == i, "%u of %u blocks are what the image has, with their checksum", good, i);
	qt_check(REG(SCKDIV) == 12, "19.2 MHz: divisor %u", REG(SCKDIV));

	qt_pattern(changed, 512, 99);
	qt_check(sd_write(5, changed) && sd_read(5, got) && !memcmp(got, changed, 512), "a block is written and read back");
	qt_qemu_finish();
	memcpy(want + 5 * 512, changed, 512);
	qt_load("card.img", 0, image, sizeof image);
	qt_check(!memcmp(image, want, sizeof want), "the image has it, and nothing else changed");
	qt_check(qt_interrupts(NULL) > 7 * 512 / 8, "%lu interrupts", qt_interrupts(NULL));
	sd_command(0, 0);
	qt_unbind("sfspi");
	qt_check(!selected() && !REG(IE), "unbind lets go of the card");
}

/* ---- the flash chip ------------------------------------------------------------ */

/* The board has an ISSI IS25WP256 of 32 MiB. */
#define FLASH_SIZE	(32u << 20)
#define FILLED		(128u << 10)
#define FLASH_SEED	0xf1
static uint8_t want[FLASH_SIZE], image[FLASH_SIZE], buffer[65536];

void spi_flash_image(void)
{
	qt_pattern(image, FILLED, FLASH_SEED);
	qt_save_sparse("flash.img", image, FILLED, FLASH_SIZE);
}

static unsigned flash(void *data, size_t size)
{
	return xfer(0, 0, data, size);
}

/* A command with an address, and size bytes after them in buffer + 4. */
static unsigned flash_at(uint8_t command, uint32_t at, size_t size)
{
	buffer[0] = command;
	buffer[1] = at >> 16;
	buffer[2] = at >> 8;
	buffer[3] = at;
	return flash(buffer, 4 + size);
}

static bool flash_done(void)
{
	uint8_t status[2];
	unsigned i;

	for (i = 0, status[1] = 1; i < 100 && (status[1] & 1); i++) {
		status[0] = 5;
		if (flash(status, 2) != UDI_OK)
			return false;
	}
	return !(status[1] & 1);
}

static bool write_enable(void)
{
	uint8_t enable = 6;

	return flash(&enable, 1) == UDI_OK;
}

void spi_flash_chip(void)
{
	static const size_t sizes[] = { 1, 2, 3, 4, 5, 8, 9, 255, 507, 508, 509, 4096, 20001 };
	uint8_t id[4] = { 0x9f }, six[64];
	unsigned i, good = 0, same = 0;
	uint8_t status[2] = { 5 };

	ready();
	memset(image, 0, sizeof image);
	qt_load("flash.img", 0, want, sizeof want);
	qt_check(flash(id, 4) == UDI_OK && id[1] == 0x9d && id[2] == 0x70 && id[3] == 0x19,
		 "JEDEC ID %02x %02x %02x of an IS25WP256", id[1], id[2], id[3]);
	qt_check(REG(SCKDIV) == 4 && REG(FMT) == 0x80000, "50 MHz: divisor %u", REG(SCKDIV));

	if (qt_fault("changed-flash"))
		want[0x1234 + 7 + 200] ^= 1;
	for (i = 0; i < sizeof sizes / sizeof *sizes; i++) {
		uint32_t at = 0x1234 + 7 * (i / 5);

		memset(buffer, 0, sizeof buffer);
		good += flash_at(0x03, at, sizes[i]) == UDI_OK && !memcmp(buffer + 4, want + at, sizes[i]);
	}
	qt_check(good == i, "%u of %u reads of 1 to 20001 bytes are what the image has", good, i);

	/* A command and its answer in two transfers of other word sizes. */
	memcpy(buffer, "\x03\0\x20\0", 4);
	qt_check(xfer(HOLD | SPI_GIO_WORD(32), 0, buffer, 4) == UDI_OK && selected() &&
		 xfer(SPI_GIO_WORD(32), 0, buffer, 512) == UDI_OK && !selected() && !memcmp(buffer, want + 0x2000, 512),
		 "words of 32 bits");
	memcpy(buffer, "\x03\0\x20\0", 4);
	qt_check(xfer(SPI_GIO_WORD(16), 0, buffer, 514) == UDI_OK && !memcmp(buffer + 4, want + 0x2000, 510),
		 "words of 16 bits");
	/* The fast read with a long address, 0c, in words of 6 bits: the chip
	 * model takes the eight that the register has. */
	memset(six, 0, sizeof six);
	six[0] = 0xc3;				/* the 2 upper bits do not count */
	six[3] = 0x10 >> 2;
	i = xfer(SPI_GIO_WORD(6), 0, six, sizeof six);
	for (good = 6; good < sizeof six; good++)
		same += six[good] == want[0x1000 + good - 6] >> 2;
	qt_check(i == UDI_OK && same == sizeof six - 6 && REG(FMT) == 0x60000, "words of 6 bits: %u are right", same);

	qt_check(write_enable() && flash_at(0xd8, 0x10000, 0) == UDI_OK && flash_done(), "a sector is erased");
	memset(want + 0x10000, 0xff, 0x10000);
	qt_pattern(buffer + 4, 256, 3);
	memcpy(want + 0x18100, buffer + 4, 256);
	qt_check(write_enable() && flash_at(0x02, 0x18100, 256) == UDI_OK && flash_done(), "and a page programmed");
	/* Without the end of the select each time the chip would ignore this. */
	qt_check(write_enable() && flash(status, 2) == UDI_OK && (status[1] & 2), "write enable shows in its status");
	qt_qemu_finish();
	qt_load("flash.img", 0, image, sizeof image);
	qt_check(!memcmp(image, want, sizeof want), "the image has both, and nothing else changed");
	qt_check(qt_interrupts("spi") > 3000, "%lu interrupts", qt_interrupts("spi"));
}

/* ---- the controller alone ------------------------------------------------------- */

/* On the wire. */
static bool active(void)
{
	return !qt_line_level(1);
}

void spi_refused(void)
{
	/* 500 MHz / (2 * (div + 1)), and the chip's 50 MHz */
	static const struct { uint32_t lo, hz; unsigned div, fmt; } set[] = {
		{ 0, 0xffffffff, 4, 0x80000 }, { SPI_GIO_CPHA, 50 * MHZ, 4, 0x80000 },
		{ SPI_GIO_CPOL, 49999999, 5, 0x80000 }, { SPI_GIO_CPHA | SPI_GIO_CPOL, MHZ, 249, 0x80000 },
		{ SPI_GIO_WORD(1), 61036, 4095, 0x10000 }, { SPI_GIO_WORD(7), 100000, 2499, 0x70000 },
	};
	static const struct { uint32_t lo, hz; size_t size; unsigned status; const char *what; } bad[] = {
		{ 0x80, MHZ, 1, UDI_STAT_NOT_UNDERSTOOD, "an unknown flag" },
		{ 0, 61035, 1, UDI_STAT_NOT_UNDERSTOOD, "a clock below the slowest" },
		{ HOLD | SPI_GIO_NO_CS, MHZ, 1, UDI_STAT_NOT_UNDERSTOOD, "a hold of nothing" },
		{ SPI_GIO_LOOP, MHZ, 1, UDI_STAT_NOT_SUPPORTED, "the loop, which the controller lacks" },
		{ SPI_GIO_WORD(33), MHZ, 4, UDI_STAT_NOT_UNDERSTOOD, "words of 33 bits" },
		{ SPI_GIO_WORD(9), MHZ, 4, UDI_STAT_NOT_SUPPORTED, "words of 9 bits" },
		{ SPI_GIO_WORD(32), MHZ, 6, UDI_STAT_NOT_UNDERSTOOD, "one and a half words" },
		{ 0, MHZ, 65536, UDI_STAT_NOT_UNDERSTOOD, "too many bytes" },
	};
	uint8_t b[4] = { 0 };
	unsigned i, st;
	unsigned long before;

	ready();
	for (i = 0; i < sizeof set / sizeof *set; i++) {
		st = xfer(set[i].lo, set[i].hz, b, 1);
		qt_check(st == UDI_OK && REG(SCKDIV) == set[i].div && REG(FMT) == set[i].fmt && REG(SCKMODE) == (set[i].lo & 3) &&
			 !active(), "mode %u at %u Hz: divisor %u, format %05x", set[i].lo & 3, set[i].hz, REG(SCKDIV), REG(FMT));
	}
	before = qt_interrupts(NULL);
	for (i = 0; i < sizeof bad / sizeof *bad; i++) {
		st = xfer(bad[i].lo, bad[i].hz, buffer, bad[i].size);
		qt_check(st == bad[i].status, "%s: status %u", bad[i].what, st);
	}
	qt_check(mk_gio(0, UDI_GIO_OP_READ, 0, b, 1, 1000) == UDI_STAT_NOT_SUPPORTED &&
		 mk_gio(0, SPI_GIO_OP_LIMITS, 0, buffer, SPI_LIMITS_SIZE - 1, 1000) == UDI_STAT_NOT_UNDERSTOOD,
		 "another operation and a short buffer");
	qt_check(qt_interrupts(NULL) == before && !active(), "nothing reached the bus");

	qt_check(xfer(HOLD, MHZ, NULL, 0) == UDI_OK && active(), "an empty transfer selects the chip");
	qt_check(xfer(HOLD, 2 * MHZ, b, 1) == UDI_STAT_NOT_UNDERSTOOD &&
		 xfer(HOLD | SPI_GIO_CPHA, MHZ, b, 1) == UDI_STAT_NOT_UNDERSTOOD && active(),
		 "no other clock or mode while it is held");
	qt_check(xfer(0, MHZ, NULL, 0) == UDI_OK && !active(), "another empty one deselects it");
}

static bool chip_answers(void)
{
	uint8_t id[4] = { 0x9f };

	return flash(id, 4) == UDI_OK && id[1] == 0x9d && id[2] == 0x70 && id[3] == 0x19 && !active();
}

/* Registers read as if the controller were stuck, busy, or gone. */
void spi_errors(void)
{
	uint64_t start;
	unsigned st, i;

	ready();
	qt_check(chip_answers(), "the chip answers");
	qt_check(xfer(HOLD, 0, buffer, 1) == UDI_OK && active(), "the chip is held");
	start = qt_now();
	qt_inject("spi", 0, RXDATA, 0x80000000, ~0u);		/* nothing arrives */
	st = xfer(HOLD, 0, buffer, 600);
	start = (qt_now() - start) / 1000;
	qt_check(st == UDI_STAT_TIMEOUT && !active() && !REG(IE), "nothing arrives: status %u, the chip is let go", st);
	qt_check(start > 3000 && start < 20000, "after %u us", (unsigned)start);
	qt_inject("spi", 0, RXDATA, 0, 0);
	qt_check(chip_answers(), "the next transfer works");
	qt_inject("spi", 0, IP, 0, 1000);			/* never empty */
	qt_check(xfer(0, 0, buffer, 1) == UDI_STAT_HW_PROBLEM && !active(), "a busy controller is not started");
	qt_inject("spi", 0, IP, 0xffffffff, ~0u);
	qt_check(xfer(0, 0, buffer, 1) == UDI_STAT_NOT_RESPONDING, "one that is gone is noticed");
	qt_inject("spi", 0, IP, 0, 0);
	qt_check(chip_answers(), "and works when it is back");

	/* Another device on the line, or no controller at all. The interrupt
	 * stays asserted and comes again. */
	qt_unclaimed();
	qt_inject("spi", 0, IE, 0, 1);
	qt_check(chip_answers() && qt_unclaimed() == 1, "an interrupt of another device is not claimed");
	qt_hold_interrupts(true);
	buffer[0] = 0x9f;
	mk_gio_start(0, 0, SPI_GIO_OP_XFER, settings(0, 0), buffer, 64);
	for (i = 0; i < 200; i++)
		qt_poll();
	qt_inject("spi", 0, IP, 0xffffffff, 1);
	qt_hold_interrupts(false);
	qt_check(QT_WAIT(mk_gio_done(0, 0, &st, NULL), 100) && st == UDI_OK && qt_unclaimed() == 1 && !qt_injections_left(),
		 "nor is one when the registers read as ones");

	/* The firmware left frames in the receive FIFO. */
	POKE(0x48, 0x55);
	POKE(0x48, 0x55);
	qt_check((REG(IP) & 2) && chip_answers(), "frames of somebody else are thrown away");
	/* A transfer without a single interrupt gets there by the timer. */
	qt_hold_interrupts(true);
	flash_at(0x03, 0x2000, 60);
	qt_load("flash.img", 0x2000, image, 60);
	qt_check(!memcmp(buffer + 4, image, 60), "without interrupts the timer finishes a transfer");
	qt_hold_interrupts(false);
}

/* No SiFive controller, and boards described wrongly. */
struct qt_device spi_probed = QSPI(FU540_QSPI0, LINES, CLOCK, QT_U32("spi_num_cs", 1));

void spi_probe(void)
{
	static const struct { unsigned attr; bool absent; uint32_t value; const char *what; } wrong[] = {
		{ 0, true, 0, "one without a clock" }, { 0, false, 999999, "a clock below 1 MHz" },
		{ 1, false, 0, "no chip select" }, { 1, false, 9, "9 chip selects" },
		{ 1, false, 2, "a second chip select, which it has not" },
	};
	unsigned i;

	ready();
	qt_check(limit(SPI_LIM_MAX_HZ) == FU540_TLCLK / 2 && xfer(0, 0, NULL, 0) == UDI_STAT_NOT_UNDERSTOOD,
		 "a device without a limit");
	qt_unbind("sfspi");
	POKE(SCKDIV, 77);
	POKE(SCKMODE, 3);
	POKE(FMT, 0x80008);
	qt_inject("spi", 0, IP, 0xffffffff, 1);
	qt_rescan();
	qt_check(!qt_bound("sfspi") && !qt_injections_left(), "registers that read as ones are refused");
	qt_inject("spi", 0, CSDEF, 0, 1);
	qt_rescan();
	qt_check(!qt_bound("sfspi") && !qt_injections_left(), "so is a controller without chip selects");
	for (i = 0; i < sizeof wrong / sizeof *wrong; i++) {
		struct qt_attr *attr = &spi_probed.attrs[wrong[i].attr], saved = *attr;

		if (wrong[i].absent)
			attr->name = "something_else";
		attr->value = wrong[i].value;
		qt_rescan();
		qt_check(!qt_bound("sfspi") && !mk_gio_units(), "%s: refused", wrong[i].what);
		*attr = saved;
	}
	{
		struct qt_irq saved = spi_probed.irqs[0];
		uint32_t size = spi_probed.regs[0].size;

		memset(&spi_probed.irqs[0], 0, sizeof saved);
		qt_rescan();
		qt_check(!qt_bound("sfspi") && !mk_gio_units(), "no interrupt: refused");
		spi_probed.irqs[0] = saved;
		spi_probed.regs[0].size = 0x70;
		qt_rescan();
		qt_check(!qt_bound("sfspi") && !mk_gio_units(), "too few registers: refused");
		spi_probed.regs[0].size = size;
	}
	qt_check(REG(SCKDIV) == 77 && REG(SCKMODE) == 3 && REG(FMT) == 0x80008, "none of them was changed");
	qt_rescan();
	ready();
	buffer[0] = 0x9f;
	qt_check(xfer(0, 25 * MHZ, buffer, 2) == UDI_OK && buffer[1] == 0x9d && REG(FMT) == 0x80000, "the right one works");
	qt_unbind("sfspi");
	qt_check(REG(SCKDIV) == 77 && REG(SCKMODE) == 3 && REG(FMT) == 0x80008,
		 "after unbind the settings of the firmware are back");
}

void spi_unbind(void)
{
	static uint8_t data[MK_GIO_SLOTS][4096];
	unsigned status, n, terminated = 0, busy = 0, ok = 0, i;
	unsigned long before, taken[12];

	ready();
	qt_check(xfer(HOLD, MHZ, NULL, 0) == UDI_OK && active(), "the chip is held");
	qt_inject("spi", 0, RXDATA, 0x80000000, ~0u);
	for (n = 0; n < MK_GIO_SLOTS; n++)
		mk_gio_start(0, (int)n, SPI_GIO_OP_XFER, settings(HOLD, MHZ), data[n], 4096);
	qt_run(1500);
	for (n = 0; n < MK_GIO_SLOTS; n++)
		if (mk_gio_done(0, (int)n, &status, NULL))
			busy += status == UDI_STAT_BUSY;
	qt_check(busy == MK_GIO_SLOTS - 9 && active(), "%u requests are too many", busy);
	qt_unbind("sfspi");
	for (n = 0; n < MK_GIO_SLOTS; n++)
		if (mk_gio_done(0, (int)n, &status, NULL)) {
			terminated += status == UDI_STAT_TERMINATED;
			ok += status == UDI_OK;
		}
	qt_check(terminated == 9 && !ok, "unbind ends the other %u", terminated);
	qt_check(!active() && !REG(IE), "nobody is selected");
	qt_inject("spi", 0, RXDATA, 0, 0);

	/* In the middle of a transfer of the greatest length, at many different
	 * moments: the number of interrupts taken tells them apart. */
	for (i = 0, terminated = ok = 0; i < 12; i++) {
		qt_rescan();
		if (mk_gio_units() != 1 || !chip_answers())
			break;
		before = qt_interrupts("spi");
		mk_gio_start(0, 0, SPI_GIO_OP_XFER, settings(HOLD, MHZ), buffer, 65535);
		for (n = 0; n < 40 * i; n++)
			qt_poll();
		taken[i] = qt_interrupts("spi") - before;
		if (i && taken[i] <= taken[i - 1])
			break;
		qt_unbind("sfspi");
		if (mk_gio_done(0, 0, &status, NULL)) {
			terminated += status == UDI_STAT_TERMINATED;
			ok += status == UDI_OK;
		}
		if (active())
			break;
	}
	qt_check(i == 12 && terminated == 12 && !ok, "%u more cut short, %u complete", terminated, ok);
	qt_check(i == 12 && taken[0] == 0 && taken[11] > 300, "after 0 to %lu interrupts", taken[i < 12 ? i : 11]);
}
