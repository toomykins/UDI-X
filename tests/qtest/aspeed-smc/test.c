/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_aspeed_smc with each of the 11 controllers that QEMU has in an AST2400,
 * AST2500, AST2600 and AST1030, and flash chips on its chip selects. The test
 * is the client of every chip select and speaks the chips' protocol. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include "qtest.h"
#include "../common/spi/spi_flash_gio.h"
#include "mk_gio.h"

#define CONF	0x00
#define ADDR4	0x04
#define INTR	0x08
#define CTRL0	0x10
#define SEG0	0x30
#define DMA_CTRL 0x80
#define DMA_FLASH 0x84
#define DMA_RAM	0x88

#define HOLD	SPI_GIO_HOLD
#define MHZ	1000000u
#define MIB	(1u << 20)
#define KIB	1024u

/* ---- the chips -------------------------------------------------------------- */

/* Their images hold a pattern at the start, on both sides of 16 MiB and of
 * 32 MiB, and at the end. The rest is erased. */
#define PART	(192 * KIB)
struct chip {
	const char *model;
	uint32_t size;
	uint8_t id[3];
};
static const struct chip small = { "w25q80bl", 1 * MIB, { 0xef, 0x40, 0x14 } };
static const struct chip medium = { "w25q256", 32 * MIB, { 0xef, 0x40, 0x19 } };
static const struct chip micron = { "n25q256a", 32 * MIB, { 0x20, 0xba, 0x19 } };
static const struct chip large = { "mx66u51235f", 64 * MIB, { 0xc2, 0x25, 0x3a } };
static const struct chip huge = { "mx66l1g45g", 128 * MIB, { 0xc2, 0x20, 0x1b } };

/* ---- the controllers --------------------------------------------------------- */

struct controller {
	const char *name;		/* of the case */
	const struct chip *chips[4];	/* by chip select */
	uint32_t window[4];		/* what they get, in MiB */
	uint32_t base;			/* of the first */
	uint32_t slowest;
	bool dma, small;
};

#define NOR(n)	QT_STRING("spi_cs" #n "_compatible", "jedec,spi-nor")
#define FAST(n)	QT_U32("spi_cs" #n "_max_hz", 50 * MHZ)
#define NODE(id, kind, at, len, win, winlen, hz, n, ...) \
	static struct qt_device id = { \
		.name = #id, .compatible = { "aspeed," kind }, \
		.regs = { { .base = (at), .size = (len), .widths = 4 }, { .base = (win), .size = (winlen) } }, \
		.attrs = { QT_U32("plat_clock_frequency", (hz)), QT_U32("spi_num_cs", n), \
			   NOR(0), FAST(0), NOR(1), FAST(1), NOR(2), FAST(2), NOR(3), FAST(3) }, __VA_ARGS__ \
	}

/* As in Linux's device trees, and for the AST1030 as in ASPEED's for Zephyr. That
 * one has interrupts for the SPI controllers too, but QEMU connects only the FMC's. */
NODE(fmc2400, "ast2400-fmc", 0x1e620000, 0x94, 0x20000000, 256 * MIB, 192 * MHZ, 4, .irqs = { QT_LINE(19) });
NODE(spi2400, "ast2400-spi", 0x1e630000, 0x18, 0x30000000, 256 * MIB, 192 * MHZ, 1);
NODE(fmc2500, "ast2500-fmc", 0x1e620000, 0xc4, 0x20000000, 256 * MIB, 192 * MHZ, 3, .irqs = { QT_LINE(19) });
NODE(spi2500, "ast2500-spi", 0x1e630000, 0xc4, 0x30000000, 128 * MIB, 192 * MHZ, 2);
NODE(sp22500, "ast2500-spi", 0x1e631000, 0xc4, 0x38000000, 128 * MIB, 192 * MHZ, 2);
NODE(fmc2600, "ast2600-fmc", 0x1e620000, 0xc4, 0x20000000, 256 * MIB, 200 * MHZ, 3, .irqs = { QT_LINE(39) });
NODE(spi2600, "ast2600-spi", 0x1e630000, 0xc4, 0x30000000, 256 * MIB, 200 * MHZ, 2);
NODE(sp22600, "ast2600-spi", 0x1e631000, 0xc4, 0x50000000, 256 * MIB, 200 * MHZ, 3);
NODE(fmc1030, "ast1030-fmc", 0x7e620000, 0xc4, 0x80000000, 256 * MIB, 200 * MHZ, 2, .irqs = { QT_LINE(39) });
NODE(spi1030, "ast1030-spi", 0x7e630000, 0xc4, 0x90000000, 256 * MIB, 200 * MHZ, 2);
NODE(sp21030, "ast1030-spi", 0x7e640000, 0xc4, 0xb0000000, 256 * MIB, 200 * MHZ, 2);

#define S2400	(12 * MHZ)
#define S2500	(3 * MHZ)
#define S2600	833333
static const struct controller controllers[] = {
	{ "ast2400-fmc", { &medium, &small, NULL, &micron }, { 64, 32, 32, 32 }, 0x20000000, S2400, true, false },
	{ "ast2400-spi1", { &huge }, { 64 }, 0x30000000, S2400, false, true },
	{ "ast2500-fmc", { &large, &medium, &small }, { 128, 32, 32 }, 0x20000000, S2500, true, false },
	{ "ast2500-spi1", { &large, &medium }, { 32, 96 }, 0x30000000, S2500, false, false },
	{ "ast2500-spi2", { &medium, &small }, { 32, 96 }, 0x38000000, S2500, false, false },
	{ "ast2600-fmc", { &medium, &large, &small }, { 64, 64, 64 }, 0x20000000, S2600, true, false },
	{ "ast2600-spi1", { &large, &medium }, { 128, 128 }, 0x30000000, S2600, true, false },
	{ "ast2600-spi2", { &small, &large, &micron }, { 64, 64, 64 }, 0x50000000, S2600, true, false },
	{ "ast1030-fmc", { &medium, &medium }, { 128, 128 }, 0x80000000, S2600, true, false },
	{ "ast1030-spi1", { &large, &large }, { 128, 128 }, 0x90000000, S2600, true, false },
	{ "ast1030-spi2", { &large, &large }, { 128, 128 }, 0xb0000000, S2600, true, false },
};

/* A case's controller is the one whose name it starts with, or the AST2600's FMC. */
static const struct controller *ctl(void)
{
	size_t i;

	for (i = 0; i < sizeof controllers / sizeof *controllers; i++)
		if (!strncmp(qt_case->name, controllers[i].name, strlen(controllers[i].name)))
			return &controllers[i];
	return &controllers[5];
}

static int children(void)
{
	return (int)qt_case->devices[0]->attrs[1].value;
}

static uint32_t reg(unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[0]->regs[0].base + offset, 4, QT_LITTLE);
}

static uint32_t ctrl(int cs)
{
	return reg((ctl()->small ? 0x04 : CTRL0) + 4 * (unsigned)cs);
}

/* What the firmware leaves, to compare with what the driver leaves. */
static uint32_t found[16];
static unsigned snapshot(uint32_t *to)
{
	unsigned n = 0, i, cs = (unsigned)children();

	to[n++] = reg(CONF);
	for (i = 0; i < cs; i++)
		to[n++] = ctrl((int)i);
	if (ctl()->small)
		return n;
	to[n++] = reg(ADDR4);
	to[n++] = reg(INTR);
	for (i = 0; i < cs; i++)
		to[n++] = reg(SEG0 + 4 * i);
	return n;
}

static void look(void)
{
	snapshot(found);
}

#define VIC	{ .path = "/machine/soc/vic" }
#define GIC	{ .path = "/machine/soc/a7mpcore/gic" }
static const struct qt_board
	palmetto = { .name = "palmetto-bmc", .qemu = "arm", .machine = "palmetto-bmc", .setup = look,
		     .ram_base = 0x40000000, .ram_size = 256 * MIB, .intercept = VIC },
	evb2500 = { .name = "ast2500-evb", .qemu = "arm", .machine = "ast2500-evb", .setup = look,
		    .ram_base = 0x80000000, .ram_size = 512 * MIB, .intercept = VIC },
	evb2600 = { .name = "ast2600-evb", .qemu = "arm", .machine = "ast2600-evb", .setup = look,
		    .ram_base = 0x80000000, .ram_size = 1024 * MIB, .intercept = GIC };
/* This board has chips of these models on all chip selects. Its DMA engine
 * reaches a quarter of the static RAM twice in QEMU 8.2 and another not. */
#define EVB1030(dma)	{ .name = "ast1030-evb", .qemu = "arm", .setup = look, \
	.machine = "ast1030-evb,fmc-model=w25q256,spi-model=mx66u51235f", \
	.ram_base = 0, .ram_size = 768 * KIB, .private_ram = true, .ram_region = "/machine/soc/aspeed.sram.0[0]", \
	.dma_base = (dma), .dma_size = 256 * KIB, .intercept = { .path = "/machine/soc/armv7m" } }
static const struct qt_board evb1030 = EVB1030(512 * KIB), evb1030_unreachable = EVB1030(256 * KIB);

/* ---- images ------------------------------------------------------------------------ */

static uint32_t part_at(const struct chip *c, unsigned i)
{
	const uint32_t at[] = { 0, 16 * MIB - PART / 2, 32 * MIB - PART / 2, c->size - PART };

	return i < 4 && at[i] + PART <= c->size && (i == 3 || at[i] + PART <= c->size - PART) ? at[i] : c->size;
}

/* What the chip at a chip select contains. */
static uint8_t *contents(int cs)
{
	const struct chip *c = ctl()->chips[cs];
	uint8_t *image = malloc(c->size);
	unsigned i;

	if (!image)
		qt_fatal("out of memory");
	memset(image, 0xff, c->size);
	for (i = 0; i < 4; i++)
		if (part_at(c, i) != c->size)
			qt_pattern(image + part_at(c, i), PART, 16u * (unsigned)cs + i + 1);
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

	for (cs = 0; cs < 4; cs++)
		if (ctl()->chips[cs]) {
			uint8_t *image = contents(cs);

			if (qt_fault("changed-flash"))
				image[part_at(ctl()->chips[cs], 3) + PART - 5001] ^= 0x10;
			qt_save(image_name(cs), image, ctl()->chips[cs]->size);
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

#define READ3	SPI_FLASH_READ(0x03, 0, 0)
#define FAST3	SPI_FLASH_READ(0x0b, 1, 0)
#define READ4	(SPI_FLASH_READ(0x13, 0, 0) | SPI_FLASH_ADDR4)
#define FAST4	(SPI_FLASH_READ(0x0c, 1, 0) | SPI_FLASH_ADDR4)
static unsigned flash(int cs, uint32_t how, uint32_t at, void *data, size_t size)
{
	return mk_gio(cs, SPI_GIO_OP_READ_FLASH, settings(at, how), data, size, 5000);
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
	if (qt_bound("aspeedsmc") != 1 || mk_gio_units() != children())
		qt_fatal("the driver or a client is not bound");
	qt_check(true, "the driver and %d client%s are bound", children(), children() > 1 ? "s" : "");
}

static bool id_right(int cs)
{
	uint8_t command = 0x9f, id[3] = { 1, 2, 3 };

	return send(cs, HOLD, &command, 1) == UDI_OK && (ctrl(cs) & 7) == 3 &&
	       receive(cs, 0, id, 3) == UDI_OK && (ctrl(cs) & 3) != 3 && !memcmp(id, ctl()->chips[cs]->id, 3);
}

static uint8_t flash_status(int cs)
{
	uint8_t b = 0x05;

	if (send(cs, HOLD, &b, 1) != UDI_OK || receive(cs, 0, &b, 1) != UDI_OK)
		qt_fatal("no status from the chip");
	return b;
}

/* Send a command that changes the chip, and wait for its end. */
static bool change(int cs, const uint8_t *data, size_t size)
{
	uint8_t enable = 0x06;
	int i;

	if (send(cs, 0, &enable, 1) != UDI_OK || !(flash_status(cs) & 2) || send(cs, 0, data, size) != UDI_OK)
		return false;
	for (i = 0; i < 100; i++)
		if (!(flash_status(cs) & 1))
			return true;
	return false;
}

/* The end of the last DMA transfer is still in the engine's register. */
static bool by_dma(uint32_t end)
{
	return ((reg(DMA_FLASH) ^ end) & 0x0ffffffc) == 0;
}

/* ---- every controller ------------------------------------------------------------------- */

static void limits_right(int cs)
{
	uint32_t clock = qt_case->devices[0]->attrs[0].value;

	qt_check(limit(cs, SPI_LIM_FLAGS) == (HOLD | SPI_LIM_F_HALF | SPI_LIM_F_FLASH) &&
		 limit(cs, SPI_LIM_LENGTH) == 65536 && mk_gio_size(cs) == 65536 &&
		 limit(cs, SPI_LIM_MIN_HZ) == ctl()->slowest && limit(cs, SPI_LIM_MAX_HZ) == clock / 6 &&
		 limit(cs, SPI_LIM_WORDS) == 0x80 && limit(cs, SPI_LIM_CS) == (uint32_t)cs,
		 "chip select %d: the limits are right", cs);
}

static uint32_t window_at(int cs)
{
	uint32_t at = ctl()->base;

	while (cs-- > 0)
		at += ctl()->window[cs] * MIB;
	return at;
}

static void reads(int cs, const uint8_t *want)
{
	/* around the sizes of a trans list and a DMA transfer */
	static const uint32_t sizes[] = { 0, 1, 2, 3, 4, 5, 253, 255, 256, 257, 1021, 4096, 16383, 16384, 16385, 65536 };
	static uint8_t got[65536];
	const struct chip *c = ctl()->chips[cs];
	unsigned i, k, n = 0, good = 0, wrong = 0;

	for (k = 0; k < 4; k++) {
		uint32_t part = part_at(c, k);

		if (part == c->size)
			continue;
		for (i = 0; i < sizeof sizes / sizeof *sizes; i++, n++) {
			/* the last one ends with the chip */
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
	qt_check(n >= 32 && good == n, "chip select %d: %u of %u reads of 0 to 65536 bytes are what the image has",
		 cs, good, n);
	if (ctl()->dma)
		qt_check(flash(cs, FAST3, 4001, got, 5000) == UDI_OK && !memcmp(got, want + 4001, 5000) &&
			 by_dma(window_at(cs) + 9004), "the DMA engine works");
}

static void writes(int cs, uint8_t *want)
{
	const struct chip *c = ctl()->chips[cs];
	/* the last pages, and with 3 address bytes the second sector */
	uint32_t at = c->size > 16 * MIB ? c->size - 4096 : 4096, i, n = 0;
	uint8_t b[1 + 4 + 256], *image, back[256];
	bool ok, four = c->size > 16 * MIB;

	b[n++] = four ? 0x21 : 0x20;			/* erase 4 KiB */
	if (four)
		b[n++] = at >> 24;
	b[n++] = at >> 16;
	b[n++] = at >> 8;
	b[n++] = at;
	ok = change(cs, b, n);
	memset(want + at, 0xff, 4096);
	b[0] = four ? 0x12 : 0x02;			/* program a page */
	b[n - 2] |= 3;
	at += 768;
	qt_pattern(b + n, 256, 200 + (unsigned)cs);
	memcpy(want + at, b + n, 256);
	if (qt_fault("changed-program"))
		b[n + 100] ^= 1;
	ok = ok && change(cs, b, n + 256);
	qt_check(ok, "chip select %d: 4 KiB erased and 256 bytes programmed", cs);
	qt_check(flash(cs, four ? FAST4 : FAST3, at, back, 256) == UDI_OK && !memcmp(back, want + at, 256),
		 "they read back");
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

/* An ordinary read command with SEND and RECEIVE. */
static void user_read(int cs, const uint8_t *want)
{
	static const uint32_t sizes[] = { 1, 7, 255, 256, 257, 3001 };
	uint8_t command[4] = { 0x03, 0, 0x40, 0x11 }, got[3001];
	unsigned i, good = 0;

	for (i = 0; i < 6; i++)
		good += send(cs, HOLD, command, 4) == UDI_OK && receive(cs, 0, got, sizes[i]) == UDI_OK &&
			!memcmp(got, want + 0x4011, sizes[i]);
	qt_check(good == 6, "chip select %d: %u of 6 commands by SEND and RECEIVE", cs, good);
}

static void every(void)
{
	uint32_t now[16];
	uint8_t zero[3] = { 1, 2, 3 }, command = 0x9f;
	unsigned n;
	uint32_t conf = 0;
	int cs;

	ready();
	/* Writes allowed, and on the FMC of the older chips SPI flash. The models
	 * ignore the latter, so look at the register. */
	for (cs = 0; cs < children(); cs++)
		conf |= ctl()->small ? 1 : 1u << (16 + cs) |
			(ctl()->dma && ctl()->slowest != S2600 ? 2u << 2 * cs : 0);
	qt_check((reg(CONF) & (conf | (conf & 0x2aa) >> 1)) == conf, "the configuration is %x", reg(CONF));
	for (cs = 0; cs < children(); cs++) {
		uint8_t *want;

		limits_right(cs);
		if (!ctl()->chips[cs]) {
			qt_check(send(cs, HOLD, &command, 1) == UDI_OK && receive(cs, 0, zero, 3) == UDI_OK &&
				 !zero[0] && !zero[1] && !zero[2], "chip select %d: nobody there", cs);
			continue;
		}
		qt_check(id_right(cs), "chip select %d: the JEDEC ID is that of the %s", cs, ctl()->chips[cs]->model);
		want = contents(cs);
		user_read(cs, want);
		reads(cs, want);
		writes(cs, want);
		free(want);
	}
	for (cs = 0; cs < children() && !ctl()->small; cs++) {
		uint32_t value = reg(SEG0 + 4 * (unsigned)cs), at = window_at(cs), size = ctl()->window[cs] * MIB;

		if (children() && (ctl()->slowest == S2600 ? (value & 0x0ff00000) + MIB != ((at + size - 1) & 0x0ff00000) + MIB ||
				   (value << 16 & 0x0ff00000) != (at & 0x0ff00000) :
				   value != ((at >> 23) << 16 | ((at + size) >> 23) << 24)))
			break;
	}
	qt_check(ctl()->small || cs == children(), "every chip select has the window that it should");
	if (qt_case->devices[0]->irqs[0].kind != QT_IRQ_NONE)
		qt_check(qt_interrupts(NULL) >= 20, "%lu interrupts", qt_interrupts(NULL));
	qt_unbind("aspeedsmc");
	n = snapshot(now);
	qt_check(!memcmp(now, found, n * 4), "after unbind the registers are as they were");
	qt_check(!ctl()->dma || !(reg(DMA_CTRL) & 1), "and the DMA engine is off");
}

/* ---- details ------------------------------------------------------------------------------ */

/* The clock's bits in the control register, worked out by hand. */
static void clocks(void)
{
	static const struct { uint32_t hz, value; } set[3][8] = {
		{	/* 192 MHz / 1 to 16 */
			{ 0, 0x503 }, { 0xffffffff, 0x503 }, { 32 * MHZ, 0x503 }, { 32 * MHZ - 1, 0xc03 },
			{ 20 * MHZ, 0x303 }, { 12 * MHZ, 0x003 }, { 12 * MHZ - 1, 0 }, { 1, 0 },
		}, {	/* and / 4 */
			{ 0, 0x503 }, { 32 * MHZ - 1, 0xc03 }, { 12 * MHZ, 0x003 }, { 12 * MHZ - 1, 0x2d03 },
			{ 9600000, 0x2d03 }, { 3 * MHZ, 0x2003 }, { 3 * MHZ - 1, 0 }, { 1, 0 },
		}, {	/* 200 MHz / 1 to 240 */
			{ 0, 0x503 }, { 33333333, 0x503 }, { 12500000, 0x003 }, { 12499999, 0x01000f03 },
			{ 1 * MHZ, 0x0c000403 }, { 833333, 0x0e000003 }, { 833332, 0 }, { 1, 0 },
		}
	};
	unsigned kind = ctl()->slowest == S2400 ? 0 : ctl()->slowest == S2500 ? 1 : 2, i, st;

	ready();
	for (i = 0; i < 8; i++) {
		uint32_t hz = set[kind][i].hz, value;

		st = mk_gio(0, SPI_GIO_OP_XFER, settings(HOLD, hz), NULL, 0, 1000);
		value = st == UDI_OK ? ctrl(0) : 0;
		qt_check(value == set[kind][i].value && st == (value ? UDI_OK : UDI_STAT_NOT_UNDERSTOOD),
			 "%u Hz: control register %x", hz, value);
		if (st == UDI_OK && (mk_gio(0, SPI_GIO_OP_XFER, settings(0, hz), NULL, 0, 1000) != UDI_OK ||
				     (ctrl(0) & 3) == 3))
			qt_check(false, "and the chip select becomes idle");
	}
}

static void refused(void)
{
	static const struct { unsigned op; uint32_t lo, hi; size_t size; unsigned status; const char *what; } bad[] = {
		{ SPI_GIO_OP_XFER, 0, MHZ, 1, UDI_STAT_NOT_SUPPORTED, "both directions at once" },
		{ SPI_GIO_OP_SEND, SPI_GIO_CPHA, MHZ, 1, UDI_STAT_NOT_SUPPORTED, "mode 1" },
		{ SPI_GIO_OP_SEND, SPI_GIO_CPHA | SPI_GIO_CPOL, MHZ, 1, UDI_STAT_NOT_SUPPORTED, "mode 3" },
		{ SPI_GIO_OP_SEND, SPI_GIO_LOOP, MHZ, 1, UDI_STAT_NOT_SUPPORTED, "loopback" },
		{ SPI_GIO_OP_SEND, SPI_GIO_NO_CS, MHZ, 1, UDI_STAT_NOT_SUPPORTED, "clocks for nobody" },
		{ SPI_GIO_OP_RECEIVE, SPI_GIO_WORD(16), MHZ, 2, UDI_STAT_NOT_SUPPORTED, "words of 16 bits" },
		{ SPI_GIO_OP_RECEIVE, SPI_GIO_WORD(33), MHZ, 2, UDI_STAT_NOT_UNDERSTOOD, "words of 33 bits" },
		{ SPI_GIO_OP_SEND, 0x80, MHZ, 1, UDI_STAT_NOT_UNDERSTOOD, "an unknown flag" },
		{ SPI_GIO_OP_SEND, HOLD | SPI_GIO_NO_CS, MHZ, 1, UDI_STAT_NOT_UNDERSTOOD, "a hold of nothing" },
		{ SPI_GIO_OP_SEND, 0, 800000, 1, UDI_STAT_NOT_UNDERSTOOD, "a clock below the slowest" },
		{ SPI_GIO_OP_RECEIVE, 0, MHZ, 65537, UDI_STAT_NOT_UNDERSTOOD, "too many bytes" },
		{ SPI_GIO_OP_READ_FLASH, 0, 0, 1, UDI_STAT_NOT_UNDERSTOOD, "a flash read without a command" },
		{ SPI_GIO_OP_READ_FLASH, 0, READ3, 65537, UDI_STAT_NOT_UNDERSTOOD, "one of too many bytes" },
		{ SPI_GIO_OP_READ_FLASH, 0xffffff, READ3, 2, UDI_STAT_NOT_UNDERSTOOD, "one across 16 MiB" },
		{ SPI_GIO_OP_READ_FLASH, 0x1000000, READ3, 1, UDI_STAT_NOT_UNDERSTOOD, "one above" },
		{ SPI_GIO_OP_READ_FLASH, 0xffffffff, READ4, 2, UDI_STAT_NOT_UNDERSTOOD, "one across 4 GiB" },
		{ SPI_GIO_OP_READ_FLASH, 0, SPI_FLASH_READ(3, 0, 800), 1, UDI_STAT_NOT_UNDERSTOOD, "one at 800 kHz" },
		{ UDI_GIO_OP_READ, 0, 0, 1, UDI_STAT_NOT_SUPPORTED, "another operation" },
		{ SPI_GIO_OP_LIMITS, 0, 0, SPI_LIMITS_SIZE - 1, UDI_STAT_NOT_UNDERSTOOD, "a short buffer for the limits" },
	};
	static uint8_t b[65537];
	uint8_t command = 0x9f, id[3], before = 0;
	unsigned i, st, status;

	ready();
	for (i = 0; i < sizeof bad / sizeof *bad; i++) {
		st = mk_gio(1, bad[i].op, settings(bad[i].lo, bad[i].hi), b, bad[i].size, 1000);
		qt_check(st == bad[i].status && (ctrl(1) & 3) != 3, "%s: status %u", bad[i].what, st);
	}
	qt_check(!qt_interrupts(NULL), "no interrupts");

	/* A hold: these settings only, no window, and the others wait. */
	qt_check(send(0, HOLD, &command, 1) == UDI_OK, "chip select 0 is held");
	qt_check(mk_gio(0, SPI_GIO_OP_RECEIVE, settings(HOLD, 20 * MHZ), b, 1, 1000) == UDI_STAT_NOT_UNDERSTOOD &&
		 flash(0, READ3, 0, b, 1) == UDI_STAT_NOT_UNDERSTOOD && (ctrl(0) & 7) == 3,
		 "it does not take another clock or a flash read");
	qt_check(!mk_gio_start(1, 1, SPI_GIO_OP_READ_FLASH, settings(0, READ3), &before, 1), "a request for the other chip");
	qt_run(5000);
	qt_check(!mk_gio_done(1, 1, &status, NULL), "waits");
	qt_check(receive(0, 0, id, 3) == UDI_OK && !memcmp(id, ctl()->chips[0]->id, 3), "the held chip answers");
	qt_check(QT_WAIT(mk_gio_done(1, 1, &status, NULL), 100) && status == UDI_OK, "and the other one afterwards");
}

/* A read that must need DMA. */
static bool block(const uint8_t *want, uint32_t at)
{
	static uint8_t got[20000];

	memset(got, 0, sizeof got);
	return flash(0, FAST3, at, got, sizeof got) == UDI_OK && !memcmp(got, want + at, sizeof got);
}

static uint32_t took(uint64_t since)
{
	return (uint32_t)((qt_now() - since) / 1000);
}

/* Registers read as if the controller were busy, stuck or gone. */
static void errors(void)
{
	const char *dev = qt_case->devices[0]->name;
	uint8_t *want = contents(0), command = 0x9f, id[3];
	unsigned long before;
	uint64_t start;
	uint32_t ram;
	unsigned st;

	ready();
	start = qt_now();
	qt_check(block(want, 3) && qt_interrupts(dev) == 2 && by_dma(ctl()->base + 20004) && took(start) < 100,
		 "20000 bytes with two interrupts, %u us", took(start));

	qt_inject(dev, 0, CTRL0, 0xffffffff, 1);
	qt_check(send(0, HOLD, &command, 1) == UDI_STAT_NOT_RESPONDING, "a controller that is gone is noticed");
	qt_inject(dev, 0, CTRL0, 0, 1);
	qt_check(flash(0, FAST3, 0, id, 1) == UDI_STAT_HW_PROBLEM, "so is one that ignores its settings");
	qt_check(!qt_injections_left() && id_right(0), "and it works again");

	/* Somebody else has the engine. */
	qt_unclaimed();
	before = qt_interrupts(dev);
	qt_inject(dev, 0, DMA_CTRL, 0x80000000, 1000);
	start = qt_now();
	qt_check(block(want, 40000) && qt_interrupts(dev) == before && took(start) > 1000 && took(start) < 5000,
		 "without the engine, the processor reads after %u us", took(start));
	qt_inject(dev, 0, DMA_CTRL, 0, 0);
	qt_check(block(want, 41001) && qt_interrupts(dev) == before + 2, "the next read has it again");
	qt_inject(dev, 0, DMA_CTRL, 0x80000000, 3);
	qt_check(block(want, 42002) && qt_interrupts(dev) == before + 4 && !qt_injections_left(),
		 "it waits for the engine for a while");

	/* The interrupt line is shared: status bits absent or all ones. */
	before = qt_interrupts(dev);
	qt_inject(dev, 0, INTR, 0, 1);
	qt_check(block(want, 43003) && qt_unclaimed() == 1, "an interrupt of another device is not claimed");
	qt_inject(dev, 0, INTR, 0xffffffff, 1);
	qt_check(block(want, 43003) && qt_unclaimed() == 1, "nor is one when the registers read as ones");

	/* An interrupt while the engine still runs. */
	qt_inject(dev, 0, INTR, 0x808, 1);
	qt_check(block(want, 44004), "an interrupt too much does no harm");

	/* No interrupts: the timer finds the end. */
	qt_hold_interrupts(true);
	before = qt_interrupts(dev);
	start = qt_now();
	qt_check(block(want, 50000) && qt_interrupts(dev) == before && took(start) > 2000 && took(start) < 30000 &&
		 by_dma(ctl()->base + 70000), "a lost interrupt costs time only, %u us", took(start));

	/* And no end of the transfer either. */
	qt_inject(dev, 0, INTR, 0, 1000);
	start = qt_now();
	qt_check(block(want, 60001) && took(start) < 60000, "without an end the processor reads, after %u us", took(start));
	qt_inject(dev, 0, INTR, 0, 0);
	start = qt_now();
	qt_check(block(want, 61000) && took(start) < 100, "and does so from then on, %u us", took(start));
	qt_hold_interrupts(false);

	qt_unbind("aspeedsmc");
	qt_rescan();
	ready();
	before = qt_interrupts(dev);
	qt_check(block(want, 1000) && qt_interrupts(dev) == before + 2, "bound again it uses DMA again");
	st = flash(0, FAST3, 0, id, 3);
	qt_check(st == UDI_OK && !memcmp(id, want, 3), "and three bytes are right");

	/* The engine's address register may leave out the bit that all of the
	 * RAM has, but no other. The second transfer was of 3619 bytes. */
	qt_check(block(want, 3), "for the address of the DMA memory");
	ram = (reg(DMA_RAM) - 3620) | 0x80000000;
	before = qt_interrupts(dev);
	qt_inject(dev, 0, DMA_RAM, ram, 1);
	qt_check(block(want, 5) && qt_interrupts(dev) == before + 2 && !qt_injections_left(),
		 "the engine may keep the whole address %x", ram);
	before = qt_interrupts(dev);
	qt_inject(dev, 0, DMA_RAM, ram ^ 0x20000000, 1);
	qt_check(block(want, 7) && qt_interrupts(dev) == before && !qt_injections_left(),
		 "it is not used if it loses bit 29");
	free(want);
}

/* Boards described wrongly, and what firmware may leave. */
static void probe(void)
{
	static const struct { unsigned attr; bool absent; uint32_t value; const char *what; } wrong[] = {
		{ 0, true, 0, "a controller without a clock" }, { 0, false, 999999, "a clock below 1 MHz" },
		{ 1, false, 0, "no chip select" }, { 1, false, 4, "a fourth chip select" },
	};
	struct qt_device *d = &fmc2600;
	struct qt_range window = d->regs[1];
	struct qt_irq irq = d->irqs[0];
	uint32_t base = (uint32_t)d->regs[0].base, now[16];
	uint8_t *want = contents(0);
	unsigned i, n;

	ready();
	qt_unbind("aspeedsmc");
	for (i = 0; i < sizeof wrong / sizeof *wrong; i++) {
		struct qt_attr *attr = &d->attrs[wrong[i].attr], saved = *attr;

		if (wrong[i].absent)
			attr->name = "something_else";
		attr->value = wrong[i].value;
		qt_rescan();
		qt_check(!qt_bound("aspeedsmc") && !mk_gio_units(), "%s is refused", wrong[i].what);
		*attr = saved;
	}
	memset(&d->regs[1], 0, sizeof window);
	qt_rescan();
	qt_check(!qt_bound("aspeedsmc"), "a controller without windows is refused");
	d->regs[1] = window;
	d->regs[1].size = 128 * MIB;
	qt_rescan();
	qt_check(!qt_bound("aspeedsmc"), "too little space for the windows is refused");
	d->regs[1] = window;
	qt_inject(d->name, 0, CONF, 0xffffffff, 1);
	qt_rescan();
	qt_check(!qt_bound("aspeedsmc") && !qt_injections_left(), "so is a controller that is not there");
	n = snapshot(now);
	qt_check(!memcmp(now, found, n * 4), "none of them was touched");
	qt_inject(d->name, 0, SEG0 + 8, 0, 2);
	qt_rescan();
	qt_check(!qt_bound("aspeedsmc") && !qt_injections_left(), "so is one that does not move its windows");
	snapshot(now);
	qt_check(!memcmp(now, found, n * 4), "and its registers are restored");

	/* A boot loader opened the windows and stopped in user mode, with the
	 * second chip selected and a DMA interrupt enabled and pending. */
	qt_write(base + SEG0 + 4, 4, QT_LITTLE, 0);
	qt_write(base + SEG0, 4, QT_LITTLE, 0x03f00000);
	qt_write(base + SEG0 + 4, 4, QT_LITTLE, 0x0bf00800);
	qt_write(base + SEG0 + 8, 4, QT_LITTLE, 0x07f00400);
	qt_write(base + CTRL0 + 4, 4, QT_LITTLE, 0x603);
	qt_write(base + INTR, 4, QT_LITTLE, 0x808);
	qt_rescan();
	ready();
	qt_check(reg(SEG0) == 0x03f00000 && reg(SEG0 + 4) == 0x0bf00800 && reg(SEG0 + 8) == 0x07f00400,
		 "windows that are open stay where they are");
	qt_check((ctrl(1) & 3) != 3, "nobody stays selected");
	qt_check(id_right(0) && id_right(1) && id_right(2) && block(want, 5) && by_dma(ctl()->base + 20008),
		 "and everybody is found there");
	qt_unbind("aspeedsmc");
	qt_check(reg(SEG0 + 4) == 0x0bf00800 && !(reg(INTR) & 0x808), "also after unbind");

	/* No interrupt in the description. */
	memset(&d->irqs[0], 0, sizeof irq);
	qt_rescan();
	ready();
	i = (unsigned)qt_interrupts(NULL);
	qt_check(block(want, 9) && by_dma(ctl()->base + 20012) && qt_interrupts(NULL) == i, "DMA works without the interrupt");
	d->irqs[0] = irq;
	qt_unbind("aspeedsmc");
	free(want);
}

static void unbind(void)
{
	static uint8_t data[2][12][65536];
	unsigned status, n, i, busy = 0, terminated = 0, ok = 0, lost = 0;
	unsigned long before, taken = 0;
	uint8_t command = 0x9f, *want = contents(0);
	int cs;

	ready();
	/* Chip select 0 has the bus, and both have more requests than fit. */
	qt_check(send(0, HOLD, &command, 1) == UDI_OK && (ctrl(0) & 7) == 3, "chip select 0 is held");
	for (n = 0; n < 12; n++)
		for (cs = 1; cs < 3; cs++)
			mk_gio_start(cs, (int)n, SPI_GIO_OP_READ_FLASH, settings(0, FAST3), data[cs - 1][n], 65536);
	qt_run(1000);
	for (n = 0; n < 12; n++)
		for (cs = 1; cs < 3; cs++)
			if (mk_gio_done(cs, (int)n, &status, NULL))
				busy += status == UDI_STAT_BUSY;
	qt_check(busy == 8, "%u requests are too many", busy);
	qt_unbind("aspeedsmc");
	for (n = 0; n < 12; n++)
		for (cs = 1; cs < 3; cs++)
			if (mk_gio_done(cs, (int)n, &status, NULL)) {
				terminated += status == UDI_STAT_TERMINATED;
				ok += status == UDI_OK;
			}
	qt_check(terminated + ok == 16 && terminated >= 14, "unbind ends the other %u, %u were done", terminated, ok);
	qt_check((ctrl(0) & 3) != 3 && !(reg(INTR) & 8) && !(reg(DMA_CTRL) & 1), "nobody is selected and the engine is off");

	/* While the engine works, or so the driver thinks. */
	qt_rescan();
	ready();
	qt_hold_interrupts(true);
	before = qt_interrupts(NULL);
	mk_gio_start(0, 0, SPI_GIO_OP_READ_FLASH, settings(0, FAST3), data[0][0], 65536);
	qt_run(500);
	qt_check(!mk_gio_done(0, 0, &status, NULL) && (reg(DMA_CTRL) & 1), "a DMA transfer is under way");
	qt_unbind("aspeedsmc");
	qt_check(mk_gio_done(0, 0, &status, NULL) && status == UDI_STAT_TERMINATED && !(reg(DMA_CTRL) & 1) &&
		 qt_interrupts(NULL) == before, "unbind stops it");
	qt_hold_interrupts(false);

	/* At many moments. One pass of the main loop ends with an interrupt, that
	 * is after 16 KiB by DMA. SEND and RECEIVE need none, and nothing can come
	 * between their steps here: unbind finds them in the queue, not halfway. */
	for (i = 0, terminated = ok = 0; i < 36; i++) {
		static const unsigned ops[] = { SPI_GIO_OP_READ_FLASH, SPI_GIO_OP_RECEIVE, SPI_GIO_OP_SEND };
		unsigned op = ops[i % 3], k, requests = 1 + i / 3 % 4;

		qt_rescan();
		if (mk_gio_units() != 3)
			qt_fatal("not bound again");
		before = qt_interrupts(NULL);
		memset(data[0], 0, sizeof data[0]);	/* no command */
		for (k = 0; k < requests; k++)
			mk_gio_start(0, (int)k, op, op == SPI_GIO_OP_READ_FLASH ? settings(0, FAST3) : settings(HOLD, MHZ),
				     data[0][k], 65536 - 100 * i);
		for (n = 0; op == SPI_GIO_OP_READ_FLASH && n < i / 3; n++)
			qt_poll();
		taken += qt_interrupts(NULL) - before;
		qt_unbind("aspeedsmc");
		for (k = 0; k < requests; k++)
			if (!mk_gio_done(0, (int)k, &status, NULL))
				lost++;
			else if (status == UDI_STAT_TERMINATED)
				terminated++;
			else if (status == UDI_OK && (op != SPI_GIO_OP_READ_FLASH || !memcmp(data[0][k], want, 65536 - 100 * i)))
				ok++;
		if ((ctrl(0) & 3) == 3 || (reg(DMA_CTRL) & 1))
			break;
	}
	qt_check(i == 36 && !lost && terminated + ok == 90 && terminated >= 60, "%u more cut short, %u complete, %u lost",
		 terminated, ok, lost);
	qt_check(taken > 5, "with %lu interrupts in between", taken);
	qt_rescan();
	ready();
	qt_check(id_right(0) && block(want, 77), "bound again it works");
	free(want);
}

/* DMA memory that the engine cannot reach: writing there would hit others. */
static void unreachable(void)
{
	uint8_t *want = contents(0);

	ready();
	qt_check(block(want, 11) && block(want, 12345), "reads are right");
	qt_check(!qt_interrupts(NULL) && !by_dma(ctl()->base + 20012), "without DMA");
	free(want);
}

/* ---- cases --------------------------------------------------------------------------------- */

#define DRIVE(n)	"-drive", "if=none,id=d" #n ",format=raw,file={dir}/cs" #n ".img"
#define CHIP(n, model, bus)	DRIVE(n), "-device", model ",bus=ssi." bus ",cs=" #n ",drive=d" #n
#define MTD(unit, n)	"-drive", "if=mtd,index=" #unit ",format=raw,file={dir}/cs" #n ".img"
#define SMALL	"w25q80bl"
#define MEDIUM	"w25q256"
#define MICRON	"n25q256a"
#define LARGE	"mx66u51235f"
#define HUGE	"mx66l1g45g"
#define CASE(title, b, device, function, ...) { .name = title, .board = &b, .devices = QT_DEVICES(&device), \
	.prepare = images, .run = function, .args = QT_LIST(__VA_ARGS__) }
#define ON2600	CHIP(0, MEDIUM, "0"), CHIP(1, LARGE, "0"), CHIP(2, SMALL, "0")

const struct qt_case qt_cases[] = {
	CASE("ast2400-fmc", palmetto, fmc2400, every, CHIP(0, MEDIUM, "0"), CHIP(1, SMALL, "0"), CHIP(3, MICRON, "0")),
	CASE("ast2400-spi1", palmetto, spi2400, every, CHIP(0, HUGE, "1")),
	CASE("ast2500-fmc", evb2500, fmc2500, every, CHIP(0, LARGE, "0"), CHIP(1, MEDIUM, "0"), CHIP(2, SMALL, "0")),
	CASE("ast2500-spi1", evb2500, spi2500, every, CHIP(0, LARGE, "1"), CHIP(1, MEDIUM, "1")),
	CASE("ast2500-spi2", evb2500, sp22500, every, CHIP(0, MEDIUM, "2"), CHIP(1, SMALL, "2")),
	CASE("ast2600-fmc", evb2600, fmc2600, every, ON2600),
	CASE("ast2600-spi1", evb2600, spi2600, every, CHIP(0, LARGE, "1"), CHIP(1, MEDIUM, "1")),
	CASE("ast2600-spi2", evb2600, sp22600, every, CHIP(0, SMALL, "2"), CHIP(1, LARGE, "2"), CHIP(2, MICRON, "2")),
	CASE("ast1030-fmc", evb1030, fmc1030, every, MTD(0, 0), MTD(1, 1)),
	CASE("ast1030-spi1", evb1030, spi1030, every, MTD(2, 0), MTD(3, 1)),
	CASE("ast1030-spi2", evb1030, sp21030, every, MTD(4, 0), MTD(5, 1)),
	CASE("ast2400-fmc-clocks", palmetto, fmc2400, clocks, CHIP(0, MEDIUM, "0")),
	CASE("ast2500-fmc-clocks", evb2500, fmc2500, clocks, CHIP(0, LARGE, "0")),
	CASE("ast2600-fmc-clocks", evb2600, fmc2600, clocks, CHIP(0, MEDIUM, "0")),
	CASE("ast1030-fmc-unreachable", evb1030_unreachable, fmc1030, unreachable, MTD(0, 0), MTD(1, 1)),
	CASE("refused", evb2600, fmc2600, refused, ON2600),
	CASE("errors", evb2600, fmc2600, errors, ON2600),
	CASE("probe", evb2600, fmc2600, probe, ON2600),
	CASE("unbind", evb2600, fmc2600, unbind, ON2600),
	{0}
};
