/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_pl022 with the three SPI devices that QEMU can put behind a PL022: an
 * SD card and a display on lm3s6965evb, and a flash chip on highbank. The
 * test is the client of every chip select and speaks their protocols. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include "boards/lm3s6965evb.h"
#include "../common/spi/spi_gio.h"
#include "mk_gio.h"

/* Registers, from the PL022 manual (ARM DDI 0194H). */
#define CR0	0x00
#define CR1	0x04
#define SR	0x0c
#define CPSR	0x10
#define IMSC	0x14
#define RIS	0x18
#define MIS	0x1c
#define PERIPHID2 0xfe8

#define HIGHBANK_SPI	0xfff39000

#define SD	0		/* chip selects of lm3s6965evb */
#define OLED	1
#define FLASH	0		/* of highbank */
#define HOLD	SPI_GIO_HOLD
#define LOOP	SPI_GIO_LOOP
#define MHZ	1000000u
#define STUCK	UDI_STAT_TIMEOUT

/* The evaluation board's processor clock is 50 MHz. The card's select is pin
 * D0. The display's is A3, which is FSS or an ordinary output: as an output it
 * leaves the display alone while the card is in use. */
static struct qt_device lm3s_ssi0 = {
	.name = "ssi0", .compatible = { "arm,pl022", "arm,primecell" },
	.regs = {
		{ .base = LM3S_SSI0, .size = 0x1000 },
		{ .base = LM3S_GPIO_D + LM3S_GPIO_PIN(0), .size = 4, .widths = 4 },
		{ .base = LM3S_GPIO_A + LM3S_GPIO_PIN(3), .size = 4, .widths = 4 },
	},
	.irqs = { QT_LINE(7) },
	.attrs = {
		QT_U32("plat_clock_frequency", 50 * MHZ), QT_U32("spi_num_cs", 2),
		QT_STRING("spi_cs0_compatible", "mmc-spi-slot"), QT_U32("spi_cs0_max_hz", 12 * MHZ + MHZ / 2),
		QT_U32("spi_cs0_on", 0), QT_U32("spi_cs0_off", 1),
		QT_STRING("spi_cs1_compatible", "solomon,ssd0323"),
		QT_U32("spi_cs1_on", 0), QT_U32("spi_cs1_off", 8),
	},
};

/* The same port with FSS as its only chip select. */
static const struct qt_device highbank_spi = {
	.name = "spi", .compatible = { "arm,pl022", "arm,primecell" },
	.regs = { { .base = HIGHBANK_SPI, .size = 0x1000 } }, .irqs = { QT_LINE(23) },
	.attrs = { QT_U32("plat_clock_frequency", 150 * MHZ), QT_STRING("spi_cs0_compatible", "jedec,spi-nor") },
};

static const struct qt_board highbank = {
	.name = "highbank", .qemu = "arm", .machine = "highbank",
	/* The GIC. Its input N is shared interrupt (SPI) N. */
	.intercept = { .path = "/machine/unattached/device[2]/gic" },
};

static uint32_t reg(unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[0]->regs[0].base + offset, 4, QT_LITTLE);
}

static bool selected(void)
{
	return !qt_read(LM3S_GPIO_D + LM3S_GPIO_PIN(0), 4, QT_LITTLE);
}

static unsigned long settings(uint32_t lo, uint32_t hz)
{
	return (unsigned long)hz << 32 | lo;
}

static unsigned xfer(int cs, uint32_t lo, uint32_t hz, void *data, size_t size)
{
	return mk_gio(cs, SPI_GIO_OP_XFER, settings(lo, hz), data, size, 5000);
}

static uint32_t limit(int cs, unsigned which)
{
	uint8_t b[SPI_LIMITS_SIZE];

	if (mk_gio(cs, SPI_GIO_OP_LIMITS, 0, b, sizeof b, 1000) != UDI_OK)
		qt_fatal("no limits");
	return b[which] | b[which + 1] << 8 | b[which + 2] << 16 | (uint32_t)b[which + 3] << 24;
}

static void ready(int children)
{
	if (qt_bound("pl022") != 1 || mk_gio_units() != children)
		qt_fatal("the driver or a client is not bound");
	qt_check(true, "the driver and %d client%s are bound", children, children > 1 ? "s" : "");
}

/* ---- the SD card --------------------------------------------------------- */

#define CARD_SIZE	(8u << 20)
#define CARD_SEED	0x5d

static void card_image(void)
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

	if (xfer(SD, lo, sd_hz, &b, 1) != UDI_OK)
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
	if (xfer(SD, HOLD, sd_hz, c, 6) != UDI_OK)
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
	qt_check(xfer(SD, SPI_GIO_NO_CS, sd_hz, b, sizeof b) == UDI_OK && !selected(), "80 clocks for nobody");
	first = sd_command(0, 0);
	qt_check(first == 1 && selected(), "CMD0: the card is idle (%02x) and stays selected", first);
	sd_end();
	qt_check(!selected(), "the end of the hold deselects it");
	first = sd_command(8, 0x1aa);
	memset(r, 0xff, sizeof r);
	qt_check(xfer(SD, HOLD, sd_hz, r, 4) == UDI_OK && first == 1 && r[2] == 1 && r[3] == 0xaa,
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
	if (first || token != 0xfe || xfer(SD, HOLD, sd_hz, b, sizeof b) != UDI_OK)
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
	if (first || xfer(SD, HOLD, sd_hz, b, sizeof b) != UDI_OK)
		return false;
	answer = sd_wait();
	for (i = 0; i < 100 && sd_byte(HOLD) != 0xff; i++)
		;
	sd_end();
	return (answer & 0x1f) == 5;
}

static void sdcard(void)
{
	static const uint32_t blocks[] = { 0, 1, 2, 63, 127, 8 };
	static uint8_t want[CARD_SIZE], image[CARD_SIZE];
	uint8_t got[512], changed[512];
	unsigned i, good = 0;

	if (qt_fault("loose-select"))
		qt_write(LM3S_GPIO_D + LM3S_GPIO_DIR, 4, QT_LITTLE, 0);
	ready(2);
	qt_check(limit(SD, SPI_LIM_CS) == 0 && limit(OLED, SPI_LIM_CS) == 1, "each knows its chip select");
	qt_check(limit(SD, SPI_LIM_MAX_HZ) == 12500000 && limit(OLED, SPI_LIM_MAX_HZ) == 25000000 &&
		 limit(SD, SPI_LIM_MIN_HZ) == 769 && limit(SD, SPI_LIM_LENGTH) == mk_gio_size(SD) &&
		 limit(SD, SPI_LIM_FLAGS) == 0x73 && limit(SD, SPI_LIM_WORDS) == 0xfff8, "the limits are right");
	sd_start();

	qt_pattern(want, 64 << 10, CARD_SEED);
	if (qt_fault("changed-card"))
		want[63 * 512 + 17] ^= 0x10;
	for (i = 0; i < sizeof blocks / sizeof *blocks; i++)
		good += sd_read(blocks[i], got) && !memcmp(got, want + blocks[i] * 512, 512);
	qt_check(good == i, "%u of %u blocks are what the image has, with their checksum", good, i);

	qt_pattern(changed, 512, 99);
	qt_check(sd_write(5, changed) && sd_read(5, got) && !memcmp(got, changed, 512), "a block is written and read back");
	qt_qemu_finish();
	memcpy(want + 5 * 512, changed, 512);
	if (qt_fault("changed-card"))
		want[63 * 512 + 17] ^= 0x10;
	qt_load("card.img", 0, image, sizeof image);
	qt_check(!memcmp(image, want, sizeof want), "the image has it, and nothing else changed");
	qt_check(qt_interrupts(NULL) > 6 * 512 / 8, "%lu interrupts", qt_interrupts(NULL));

	/* Two clients: what the display is sent must not reach the card. */
	sd_command(0, 0);
	{
		unsigned status;
		uint8_t nop = 0xe3;

		qt_check(!mk_gio_start(OLED, 0, SPI_GIO_OP_XFER, settings(0, MHZ), &nop, 1), "a request for the display");
		qt_run(5000);
		qt_check(!mk_gio_done(OLED, 0, &status, NULL) && selected(), "waits while the card holds the bus");
		sd_end();
		qt_check(QT_WAIT(mk_gio_done(OLED, 0, &status, NULL), 100) && status == UDI_OK && !selected(),
			 "and runs afterwards");
	}
	qt_unbind("pl022");
	qt_check(!selected() && !reg(CR1) && !reg(IMSC), "after unbind the card is idle and the port off");
}

/* ---- the display ------------------------------------------------------------ */

#define WIDTH	128
#define HEIGHT	64

/* The model draws each of the 128x64 pixels, two to a byte, as 4x4 of 16 greys. */
static void oled(void)
{
	static const uint8_t window[] = { 0x15, 0, 63, 0x75, 0, 63, 0xa0, 0, 0xaf };
	static uint8_t sent[WIDTH / 2 * HEIGHT], buffer[sizeof sent], ppm[3 * 16 * WIDTH * HEIGHT + 15];
	uint8_t command[sizeof window];
	unsigned x, y, wrong = 0;

	ready(2);
	memcpy(command, window, sizeof window);
	qt_check(xfer(OLED, 0, 10 * MHZ, command, sizeof command) == UDI_OK, "commands for the display");
	qt_write(LM3S_GPIO_C + LM3S_GPIO_PIN(7), 4, QT_LITTLE, 0x80);
	qt_pattern(sent, sizeof sent, 7);
	memcpy(buffer, sent, sizeof sent);
	qt_check(xfer(OLED, 0, 10 * MHZ, buffer, sizeof buffer) == UDI_OK, "%zu bytes of picture", sizeof sent);
	qt_qmp("{\"execute\":\"screendump\",\"arguments\":{\"filename\":\"%s\"}}", qt_path("oled.ppm"));
	qt_load("oled.ppm", 0, ppm, sizeof ppm);
	if (qt_fault("changed-pixel"))
		sent[1000] ^= 0x01;
	for (y = 0; y < 4 * HEIGHT; y++)
		for (x = 0; x < 4 * WIDTH; x++) {
			unsigned byte = sent[y / 4 * (WIDTH / 2) + x / 8];
			unsigned grey = (x / 4 % 2 ? byte & 15 : byte >> 4) * 17;
			const uint8_t *p = ppm + 15 + 3 * (y * 4 * WIDTH + x);

			wrong += p[0] != grey || p[1] != grey || p[2] != grey;
		}
	qt_check(!memcmp(ppm, "P6\n512 256\n255\n", 15) && !wrong, "the screen shows it, %u wrong pixels", wrong);
}

/* ---- the flash chip ------------------------------------------------------------ */

#define FLASH_SIZE	(1u << 20)
#define FLASH_SEED	0xf1

static void flash_image(void)
{
	static uint8_t image[FLASH_SIZE];

	qt_pattern(image, sizeof image, FLASH_SEED);
	memset(image + 0x8000, 0xff, 0x1000);
	qt_save("flash.img", image, sizeof image);
}

/* The model of the PL022 has no FSS output. The test moves the chip's select
 * line instead, once for each transfer. Hardware does so in mode 3. */
static unsigned flash(void *data, size_t size)
{
	unsigned status;

	qt_set_line("/machine/peripheral/flash", "ssi-gpio-cs", 0, 0);
	status = xfer(FLASH, SPI_GIO_CPHA | SPI_GIO_CPOL, 25 * MHZ, data, size);
	qt_set_line("/machine/peripheral/flash", "ssi-gpio-cs", 0, 1);
	return status;
}

static void flash_chip(void)
{
	static uint8_t want[FLASH_SIZE], image[FLASH_SIZE], buffer[65535];
	static const size_t sizes[] = { 1, 3, 4, 5, 255, 1020, 1021, 4096, 65531 };
	uint8_t id[4] = { 0x9f }, enable = 6, status[2];
	unsigned i, good = 0;

	ready(1);
	qt_check(limit(FLASH, SPI_LIM_FLAGS) == (SPI_LIM_F_GAPS | 0x43), "no hold on FSS");
	qt_check(xfer(FLASH, HOLD, MHZ, id, 1) == UDI_STAT_NOT_SUPPORTED &&
		 xfer(FLASH, SPI_GIO_NO_CS, MHZ, id, 1) == UDI_STAT_NOT_SUPPORTED, "it is refused");
	qt_set_line("/machine/peripheral/flash", "ssi-gpio-cs", 0, 1);
	qt_check(flash(id, 4) == UDI_OK && id[1] == 0xef && id[2] == 0x40 && id[3] == 0x14,
		 "JEDEC ID %02x %02x %02x of a W25Q80BL", id[1], id[2], id[3]);

	flash_image();
	qt_load("flash.img", 0, want, sizeof want);
	if (qt_fault("changed-flash"))
		want[0x1234 + 7 + 1019] ^= 1;
	for (i = 0; i < sizeof sizes / sizeof *sizes; i++) {
		uint32_t at = 0x1234 + 7 * (i / 5);

		memset(buffer, 0, sizeof buffer);
		buffer[0] = 0x03;
		buffer[1] = at >> 16;
		buffer[2] = at >> 8;
		buffer[3] = at;
		good += flash(buffer, 4 + sizes[i]) == UDI_OK && !memcmp(buffer + 4, want + at, sizes[i]);
	}
	qt_check(good == i, "%u of %u reads of 1 to 65531 bytes are what the image has", good, i);

	buffer[0] = 0x02;				/* page program */
	buffer[1] = 0;
	buffer[2] = 0x81;
	buffer[3] = 0;
	qt_pattern(buffer + 4, 256, 3);
	memcpy(want + 0x8100, buffer + 4, 256);
	flash(&enable, 1);
	flash(buffer, 260);
	for (i = 0, status[1] = 1; i < 100 && (status[1] & 1); i++) {
		status[0] = 5;
		status[1] = 0;
		flash(status, 2);
	}
	qt_qemu_finish();
	qt_load("flash.img", 0, image, sizeof image);
	if (qt_fault("changed-flash"))
		want[0x1234 + 7 + 1019] ^= 1;
	qt_check(!memcmp(image, want, sizeof want), "a page is programmed and nothing else changed");
	qt_check(qt_interrupts("spi") > 9000, "%lu interrupts", qt_interrupts("spi"));
}

/* ---- the controller alone ------------------------------------------------------- */

static void loop(void)
{
	/* 50 MHz / (CPSDVSR * (1 + SCR)), mode, word: CR0 and CPSR by hand */
	static const struct { uint32_t lo, hz; unsigned cr0, cpsr; } set[] = {
		{ 0, 25 * MHZ, 0x0007, 2 },			/* 25 MHz */
		{ SPI_GIO_CPHA, 0xffffffff, 0x0087, 2 },	/* 25 MHz */
		{ SPI_GIO_CPOL, 24999999, 0x0147, 2 },		/* 12.5 MHz */
		{ SPI_GIO_CPHA | SPI_GIO_CPOL, 400000, 0x3ec7, 2 },	/* 396825 Hz */
		{ SPI_GIO_WORD(16), MHZ, 0x180f, 2 },		/* 1 MHz */
		{ SPI_GIO_WORD(4), 5 * MHZ, 0x0403, 2 },	/* 5 MHz */
		{ SPI_GIO_WORD(12), 769, 0xff0b, 254 },		/* 768.9 Hz: the slowest */
	};
	static const size_t sizes[] = { 1, 2, 3, 4, 7, 8, 9, 64, 1023, 1024, 1025, 4096 };
	static uint8_t sent[4096], got[4096];
	unsigned long interrupts;
	uint64_t start;
	unsigned i, good = 0;

	ready(2);
	for (i = 0; i < sizeof set / sizeof *set; i++) {
		unsigned bits = SPI_GIO_WORD_OF(set[i].lo) ? SPI_GIO_WORD_OF(set[i].lo) : 8, j, st;
		bool same = true;

		qt_pattern(sent, 40, i);
		memcpy(got, sent, 40);
		st = xfer(OLED, LOOP | set[i].lo, set[i].hz, got, 40);
		for (j = 0; j < 40; j++) {
			unsigned mask = bits <= 8 ? (1u << bits) - 1 : j % 2 ? 0xff : (1u << (bits - 8)) - 1;

			same = same && got[j] == (sent[j] & mask);
		}
		qt_check(st == UDI_OK && same && reg(CR0) == set[i].cr0 && reg(CPSR) == set[i].cpsr && reg(CR1) == 3,
			 "%u bits at %u Hz: CR0 %04x, CPSR %u", bits, set[i].hz, reg(CR0), reg(CPSR));
	}

	interrupts = qt_interrupts("ssi0");
	start = qt_now();
	for (i = 0; i < sizeof sizes / sizeof *sizes; i++) {
		qt_pattern(sent, sizes[i], 50 + i);
		memcpy(got, sent, sizes[i]);
		good += xfer(OLED, LOOP, 25 * MHZ, got, sizes[i]) == UDI_OK && !memcmp(got, sent, sizes[i]);
	}
	start = (qt_now() - start) / 1000;
	interrupts = qt_interrupts("ssi0") - interrupts;
	qt_check(good == i, "%u of %u lengths up to 4096 come back", good, i);
	/* A FIFO is 8 words. Without interrupts each takes a millisecond. */
	qt_check(interrupts >= 900 && start < 5000, "%lu interrupts, %u us", interrupts, (unsigned)start);
	qt_check(!selected(), "nobody was selected");
}

static void refused(void)
{
	static const struct { uint32_t lo, hz; size_t size; unsigned status; const char *what; } bad[] = {
		{ 0x80, MHZ, 1, UDI_STAT_NOT_UNDERSTOOD, "an unknown flag" },
		{ 0, 768, 1, UDI_STAT_NOT_UNDERSTOOD, "a clock below the slowest" },
		{ 0, 0, 1, UDI_STAT_NOT_UNDERSTOOD, "no clock for a device without a limit" },
		{ HOLD | SPI_GIO_NO_CS, MHZ, 1, UDI_STAT_NOT_UNDERSTOOD, "a hold of nothing" },
		{ HOLD | LOOP, MHZ, 1, UDI_STAT_NOT_UNDERSTOOD, "a hold of the loop" },
		{ SPI_GIO_WORD(33), MHZ, 4, UDI_STAT_NOT_UNDERSTOOD, "words of 33 bits" },
		{ SPI_GIO_WORD(17), MHZ, 4, UDI_STAT_NOT_SUPPORTED, "words of 17 bits" },
		{ SPI_GIO_WORD(3), MHZ, 4, UDI_STAT_NOT_SUPPORTED, "words of 3 bits" },
		{ SPI_GIO_WORD(9), MHZ, 3, UDI_STAT_NOT_UNDERSTOOD, "one and a half words" },
		{ 0, MHZ, 65536, UDI_STAT_NOT_UNDERSTOOD, "too many bytes" },
	};
	static uint8_t b[65536];
	unsigned i, st;

	ready(2);
	for (i = 0; i < sizeof bad / sizeof *bad; i++) {
		st = xfer(OLED, bad[i].lo, bad[i].hz, b, bad[i].size);
		qt_check(st == bad[i].status, "%s: status %u", bad[i].what, st);
	}
	qt_check(mk_gio(SD, UDI_GIO_OP_READ, 0, b, 1, 1000) == UDI_STAT_NOT_SUPPORTED &&
		 mk_gio(SD, SPI_GIO_OP_LIMITS, 0, b, SPI_LIMITS_SIZE - 1, 1000) == UDI_STAT_NOT_UNDERSTOOD,
		 "another operation and a short buffer");
	qt_check(!qt_interrupts(NULL) && !selected(), "nothing reached the bus");

	qt_check(xfer(SD, HOLD, MHZ, NULL, 0) == UDI_OK && selected(), "an empty transfer selects the card");
	qt_check(xfer(SD, HOLD, 2 * MHZ, b, 1) == UDI_STAT_NOT_UNDERSTOOD &&
		 xfer(SD, HOLD | SPI_GIO_CPHA, MHZ, b, 1) == UDI_STAT_NOT_UNDERSTOOD && selected(),
		 "no other clock or mode while it is held");
	qt_check(xfer(SD, 0, MHZ, NULL, 0) == UDI_OK && !selected(), "another empty one deselects it");
}

/* Registers read as if the port were stuck, busy, or gone. */
static void errors(void)
{
	uint8_t b[600], block[512], got[512];
	uint64_t start;
	unsigned st;

	ready(2);
	sd_start();
	memset(b, 0xff, sizeof b);
	qt_check(xfer(SD, HOLD, 0, b, 1) == UDI_OK && selected(), "the card is held");
	start = qt_now();
	qt_inject("ssi0", 0, SR, 0x03, ~0u);			/* nothing arrives */
	st = xfer(SD, HOLD, 0, b, sizeof b);
	start = (qt_now() - start) / 1000;
	qt_check(st == STUCK && !selected() && !reg(IMSC), "nothing arrives: status %u, the card is let go", st);
	qt_check(start > 3000 && start < 20000, "after %u us", (unsigned)start);
	qt_check(reg(SR) & 4, "words of it are left in the FIFO");
	qt_inject("ssi0", 0, SR, 0x13, 1000);			/* still busy */
	qt_check(xfer(SD, 0, 0, b, 1) == UDI_STAT_HW_PROBLEM && !selected(), "a busy port is not started");
	qt_inject("ssi0", 0, RIS, 0xffffffff, ~0u);
	qt_check(xfer(SD, 0, 0, b, 1) == UDI_STAT_NOT_RESPONDING, "a port that is gone is noticed");
	qt_inject("ssi0", 0, RIS, 0x09, ~0u);
	qt_check(xfer(SD, 0, 0, b, 1) == UDI_STAT_HW_PROBLEM, "so is a receive overrun");
	qt_inject("ssi0", 0, MIS, 0x05, 1);
	qt_check(xfer(OLED, LOOP, MHZ, b, sizeof b) == UDI_STAT_HW_PROBLEM && !qt_injections_left(),
		 "and one that the interrupt reports");
	/* Another device on the line, or no port at all. The interrupt stays
	 * asserted and comes again. */
	qt_unclaimed();
	qt_inject("ssi0", 0, MIS, 0, 1);
	st = xfer(OLED, LOOP, MHZ, b, sizeof b);
	qt_check(st == UDI_OK && qt_unclaimed() == 1, "an interrupt of another device is not claimed");
	qt_inject("ssi0", 0, MIS, 0xffffffff, 1);
	st = xfer(OLED, LOOP, MHZ, b, sizeof b);
	qt_check(st == UDI_OK && qt_unclaimed() == 1, "nor is one when the registers read as ones");
	/* The manual calls bits 15:5 of SR unpredictable. */
	qt_inject("ssi0", 0, SR, 0xffe7, ~0u);
	qt_pattern(block, 512, 1);
	qt_check(sd_write(9, block) && sd_read(9, got) && !memcmp(got, block, 512),
		 "the card works again, whatever the unused bits of SR are");
}

/* Another maker's port, and boards described wrongly. */
static void probe(void)
{
	static const struct { unsigned attr; bool absent; uint32_t value; const char *what; } wrong[] = {
		{ 0, true, 0, "a port without a clock" }, { 0, false, 999999, "a clock below 1 MHz" },
		{ 1, false, 0, "no chip select" }, { 1, false, 6, "6 chip selects" },
		{ 1, false, 3, "a chip select without a register" },
		{ 5, true, 0, "one that can be turned on and not off" },
	};
	unsigned i;

	ready(2);
	xfer(OLED, LOOP, 769, NULL, 0);
	qt_unbind("pl022");
	qt_inject("ssi0", 0, PERIPHID2, 0x08, 1);		/* ST's version */
	qt_rescan();
	qt_check(!qt_bound("pl022") && !qt_injections_left() && !mk_gio_units(), "another maker's port is refused");
	qt_check(reg(CPSR) == 254 && !reg(CR1), "and not touched");
	for (i = 0; i < sizeof wrong / sizeof *wrong; i++) {
		struct qt_attr *attr = &lm3s_ssi0.attrs[wrong[i].attr], saved = *attr;

		if (wrong[i].absent)
			attr->name = "something_else";
		attr->value = wrong[i].value;
		qt_rescan();
		qt_check(!qt_bound("pl022") && !mk_gio_units(), "%s is refused", wrong[i].what);
		*attr = saved;
	}
	{
		struct qt_irq saved = lm3s_ssi0.irqs[0];

		memset(&lm3s_ssi0.irqs[0], 0, sizeof saved);
		qt_rescan();
		qt_check(!qt_bound("pl022") && !mk_gio_units(), "a port without an interrupt is refused");
		lm3s_ssi0.irqs[0] = saved;
	}
	qt_rescan();
	ready(2);
}

static void unbind(void)
{
	static uint8_t data[2][12][4096];
	unsigned status, n, terminated = 0, busy = 0, ok = 0, i;
	unsigned long before, taken[12];
	uint8_t loop[64], want[64];
	int cs;

	ready(2);
	/* The card has the bus, and the port stops. */
	qt_check(xfer(SD, HOLD, MHZ, NULL, 0) == UDI_OK && selected(), "the card is held");
	qt_inject("ssi0", 0, SR, 0x03, ~0u);
	for (n = 0; n < 12; n++)
		for (cs = 0; cs < 2; cs++)
			mk_gio_start(cs, (int)n, SPI_GIO_OP_XFER, settings(cs ? 0 : HOLD, MHZ), data[cs][n], 4096);
	qt_run(1500);
	for (n = 0; n < 12; n++)
		for (cs = 0; cs < 2; cs++)
			if (mk_gio_done(cs, (int)n, &status, NULL))
				busy += status == UDI_STAT_BUSY;
	qt_check(busy == 12 - 9 + 12 - 8 && selected(), "%u requests are too many", busy);
	qt_unbind("pl022");
	for (n = 0; n < 12; n++)
		for (cs = 0; cs < 2; cs++)
			if (mk_gio_done(cs, (int)n, &status, NULL)) {
				terminated += status == UDI_STAT_TERMINATED;
				ok += status == UDI_OK;
			}
	qt_check(terminated == 17 && !ok, "unbind ends the other %u", terminated);
	qt_check(!selected() && !reg(IMSC) && !reg(CR1), "nobody is selected and the port is off");

	/* Blind to what had arrived, the driver began the display's transfer on
	 * top of the card's. The port is off, so the words cannot leave. */
	qt_inject("ssi0", 0, SR, 0x03, 0);
	qt_check((reg(SR) & 0x15) == 0x14, "both FIFOs still hold words: SR %02x", reg(SR));
	qt_rescan();
	qt_pattern(want, sizeof want, 4);
	memcpy(loop, want, sizeof loop);
	status = xfer(OLED, LOOP, MHZ, loop, sizeof loop);
	qt_check(status == UDI_OK && !memcmp(loop, want, sizeof want), "bound again, the driver gets rid of them");
	qt_unbind("pl022");

	/* In the middle of a transfer that works, at many different moments:
	 * the number of interrupts taken tells them apart. */
	for (i = 0, terminated = ok = 0; i < 12; i++) {
		qt_rescan();
		if (mk_gio_units() != 2)
			qt_fatal("not bound again");
		before = qt_interrupts("ssi0");
		mk_gio_start(SD, 0, SPI_GIO_OP_XFER, settings(HOLD, MHZ), data[0][0], 4096);
		for (n = 0; n < 40 * i; n++)
			qt_poll();
		taken[i] = qt_interrupts("ssi0") - before;
		if (i && taken[i] <= taken[i - 1])
			break;
		qt_unbind("pl022");
		if (mk_gio_done(SD, 0, &status, NULL)) {
			terminated += status == UDI_STAT_TERMINATED;
			ok += status == UDI_OK;
		}
		if (selected())
			break;
	}
	qt_check(i == 12 && terminated == 12 && !ok, "%u more cut short, %u complete", terminated, ok);
	qt_check(i == 12 && taken[0] == 0 && taken[11] > 300, "after 0 to %lu interrupts", taken[i < 12 ? i : 11]);
}

#define LM3S(function) { .name = #function, .board = &lm3s6965evb, .devices = QT_DEVICES(&lm3s_ssi0), \
	.prepare = card_image, .run = function, .args = QT_LIST("-drive", "if=sd,format=raw,file={dir}/card.img") }

const struct qt_case qt_cases[] = {
	LM3S(sdcard), LM3S(oled), LM3S(loop), LM3S(refused), LM3S(errors), LM3S(probe), LM3S(unbind),
	{ .name = "flash", .board = &highbank, .devices = QT_DEVICES(&highbank_spi), .prepare = flash_image,
	  .run = flash_chip, .args = QT_LIST("-drive", "if=none,id=image,format=raw,file={dir}/flash.img",
					     "-device", "w25q80bl,id=flash,drive=image") },
	{0}
};
