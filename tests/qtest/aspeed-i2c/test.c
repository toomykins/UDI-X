/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_aspeed_i2c against the I2C controllers of four ASPEED boards, on the
 * AST2600 and the AST1030 with the old and the new registers. The far ends are
 * an EEPROM whose content is a file, a temperature sensor that is set through
 * QEMU's monitor, an I/O expander that refuses bytes, and the slaves that the
 * boards have.
 */
#include <stdio.h>
#include <string.h>
#include <udi.h>
#include "../common/i2c/i2c_gio.h"
#include "qtest.h"
#include "mk_gio.h"

/* ---- the boards ------------------------------------------------------------- */

#define G4_I2C	0x1e78a000u		/* AST2400, 2500 and 2600 */
#define M4_I2C	0x7e7b0000u		/* AST1030 */
/* Buses count from 0. The first two chips have a gap after bus 6. */
#define G4_BUS(n) (G4_I2C + 0x40 * ((n) + ((n) < 7 ? 1 : 5)))
#define G6_BUS(i2c, n) ((i2c) + 0x80 * ((n) + 1))

#define G4(what, n, compat, irq, ...) { \
	.name = (what), .compatible = { compat }, \
	.regs = { { .base = G4_BUS(n), .size = 0x40, .widths = 4 } }, .irqs = { irq }, \
	.attrs = { __VA_ARGS__ }, \
}
/* The registers of the bus, its buffer, and the global registers. */
#define G6(what, i2c, n, clock, ...) { \
	.name = (what), .compatible = { __VA_ARGS__ }, \
	.regs = { { .base = G6_BUS(i2c, n), .size = 0x80, .widths = 4 }, \
		  { .base = (i2c) + 0xc00 + 0x20 * (n), .size = 0x20, .widths = 4 }, \
		  { .base = (i2c), .size = 0x14, .widths = 4 } }, \
	.irqs = { QT_LINE(110 + (n)) }, \
	.attrs = { QT_U32("plat_clock_frequency", clock) }, \
}
#define AST2400	"aspeed,ast2400-i2c-bus"
#define AST2500	"aspeed,ast2500-i2c-bus"
#define AST2600	"aspeed,ast2600-i2c-bus"
/* All buses of the two older chips share an interrupt. The controller's status
 * register tells them apart, as device trees describe it. */
#define PENDING(n) QT_PENDING(G4_I2C, 1u << (n))
#define VIC	QT_LINE(12)
#define NONE	{0}

static const struct qt_device
	/* Clocks: unknown, the bus speed of a device tree, and the APB clock. */
	a2400_0 = G4("bus0", 0, AST2400, PENDING(0), NONE),
	a2400_2 = G4("bus2", 2, AST2400, PENDING(2), QT_U32("plat_clock_frequency", 400000)),
	a2400_7 = G4("bus7", 7, AST2400, PENDING(7), QT_U32("plat_clock_frequency", 12000000)),
	a2400_13 = G4("bus13", 13, AST2400, PENDING(13), QT_U32("plat_clock_frequency", 48000000)),
	a2500_3 = G4("bus3", 3, AST2500, PENDING(3), NONE),
	a2500_7 = G4("bus7", 7, AST2500, PENDING(7), QT_U32("plat_clock_frequency", 400000)),
	a2500_6 = G4("bus6", 6, AST2500, PENDING(6), QT_U32("plat_clock_frequency", 10000)),
	a2500_13 = G4("bus13", 13, AST2500, PENDING(13), QT_U32("plat_clock_frequency", 24750000)),
	line_0 = G4("bus0", 0, AST2500, VIC, NONE), line_3 = G4("bus3", 3, AST2500, VIC, NONE),
	line_7 = G4("bus7", 7, AST2500, VIC, NONE), line_13 = G4("bus13", 13, AST2500, VIC, NONE),
	/* The third base clock of the new mode is divided by 32, 31 and 30, and
	 * the second one by 25 for the bus of 400 kHz. */
	a2600_0 = G6("bus0", G4_I2C, 0, 104000000, AST2600), a2600_7 = G6("bus7", G4_I2C, 7, 102000000, AST2600),
	a2600_8 = G6("bus8", G4_I2C, 8, 400000, AST2600), a2600_15 = G6("bus15", G4_I2C, 15, 100000000, AST2600),
	/* Its registers are those of the AST2600. */
	a1030_0 = G6("bus0", M4_I2C, 0, 104000000, "aspeed,ast1030-i2c-bus", AST2600),
	a1030_1 = G6("bus1", M4_I2C, 1, 400000, "aspeed,ast1030-i2c-bus", AST2600),
	a1030_7 = G6("bus7", M4_I2C, 7, 102000000, "aspeed,ast1030-i2c-bus", AST2600),
	a1030_13 = G6("bus13", M4_I2C, 13, 100000000, "aspeed,ast1030-i2c-bus", AST2600),
	/* As in Linux's device tree: nothing but the bus. */
	bare_14 = { .name = "bus14", .compatible = { AST2600 },
		    .regs = { { .base = G6_BUS(G4_I2C, 14), .size = 0x80, .widths = 4 } },
		    .irqs = { QT_LINE(124) } };

/* What U-Boot does on an AST2600 to switch to the new registers and clocks. The
 * base clocks are then 20, 10, 2.985 and 1 MHz if the APB clock is 100 MHz. */
#define NEW_MODE 0x16
#define DIVIDERS 0xc6411208u
static void new_mode(uint64_t i2c)
{
	if (qt_fault("old-mode"))
		return;
	qt_write(i2c + 0x0c, 4, QT_LITTLE, NEW_MODE);
	qt_write(i2c + 0x10, 4, QT_LITTLE, DIVIDERS);
}
static void new_2600(void) { new_mode(G4_I2C); }
static void new_1030(void) { new_mode(M4_I2C); }

static const struct qt_board
	palmetto = { .name = "palmetto-bmc", .qemu = "arm", .machine = "palmetto-bmc" },
	evb2500 = { .name = "ast2500-evb", .qemu = "arm", .machine = "ast2500-evb" },
	vic2500 = { .name = "ast2500-evb", .qemu = "arm", .machine = "ast2500-evb",
		    .intercept = { .path = "/machine/soc/vic" } },
	evb2600 = { .name = "ast2600-evb", .qemu = "arm", .machine = "ast2600-evb",
		    .intercept = { .path = "/machine/soc/a7mpcore/gic" } },
	evb2600_new = { .name = "ast2600-evb", .qemu = "arm", .machine = "ast2600-evb",
			.intercept = { .path = "/machine/soc/a7mpcore/gic" }, .setup = new_2600 },
	evb1030 = { .name = "ast1030-evb", .qemu = "arm", .machine = "ast1030-evb",
		    .intercept = { .path = "/machine/soc/armv7m" } },
	evb1030_new = { .name = "ast1030-evb", .qemu = "arm", .machine = "ast1030-evb",
			.intercept = { .path = "/machine/soc/armv7m" }, .setup = new_1030 };

/* The slaves of the test are on the last bus: */
#define ROM	0x50
#define ROM_SIZE 4096u
#define SENSOR	0x48
#define EXPANDER 0x20
#define NOTHING	0x7e		/* nobody has this address */
#define MAX	1024u		/* the longest transfer */

struct chip {
	const char *rom_bus;
	uint64_t base;		/* of that bus */
	bool packets;		/* the new registers */
	unsigned stat;		/* the interrupt status register */
	struct { const char *name; uint64_t base; unsigned hz, apb; uint8_t slaves[3]; } bus[4];
};
static const struct chip
	c2400 = { "bus13", G4_BUS(13), false, 0x10, {
		{ "bus0", G4_BUS(0), 100000, 50000000, { 0x50, 0x68 } },
		{ "bus2", G4_BUS(2), 400000, 50000000, { 0x4c } },
		{ "bus7", G4_BUS(7), 100000, 12000000, { 0 } },
		{ "bus13", G4_BUS(13), 100000, 48000000, { ROM, SENSOR, EXPANDER } } } },
	c2500 = { "bus13", G4_BUS(13), false, 0x10, {
		{ "bus3", G4_BUS(3), 100000, 50000000, { 0x50 } },
		{ "bus7", G4_BUS(7), 400000, 50000000, { 0x4d } },
		{ "bus6", G4_BUS(6), 10000, 50000000, { 0 } },
		{ "bus13", G4_BUS(13), 100000, 24750000, { ROM, SENSOR, EXPANDER } } } },
#define C2600 { \
		{ "bus0", G6_BUS(G4_I2C, 0), 100000, 104000000, { 0 } }, \
		{ "bus7", G6_BUS(G4_I2C, 7), 100000, 102000000, { 0x50 } }, \
		{ "bus8", G6_BUS(G4_I2C, 8), 400000, 100000000, { 0x4d } }, \
		{ "bus15", G6_BUS(G4_I2C, 15), 100000, 100000000, { ROM, SENSOR, EXPANDER } } }
#define C1030 { \
		{ "bus0", G6_BUS(M4_I2C, 0), 100000, 104000000, { 0x50 } }, \
		{ "bus1", G6_BUS(M4_I2C, 1), 400000, 100000000, { 0x4d } }, \
		{ "bus7", G6_BUS(M4_I2C, 7), 100000, 102000000, { 0 } }, \
		{ "bus13", G6_BUS(M4_I2C, 13), 100000, 100000000, { ROM, SENSOR, EXPANDER } } }
	c2600 = { "bus15", G6_BUS(G4_I2C, 15), false, 0x10, C2600 },
	c2600_new = { "bus15", G6_BUS(G4_I2C, 15), true, 0x14, C2600 },
	c1030 = { "bus13", G6_BUS(M4_I2C, 13), false, 0x10, C1030 },
	c1030_new = { "bus13", G6_BUS(M4_I2C, 13), true, 0x14, C1030 };

/* ---- transfers ---------------------------------------------------------------- */

struct xfer {
	unsigned status;
	unsigned long size;	/* of the buffer that came back */
	uint8_t data[MAX + 8];
};

static void start(int unit, int slot, unsigned long lo, unsigned out, struct xfer *x, unsigned size)
{
	if (mk_gio_start(unit, slot, I2C_GIO_OP_XFER, (unsigned long)out << 32 | lo, x->data, size))
		qt_fatal("unit %d takes no request", unit);
}

static void finish(int unit, int slot, struct xfer *x)
{
	if (!QT_WAIT(mk_gio_done(unit, slot, &x->status, &x->size), 2000))
		qt_fatal("a transfer is not completed");
}

/* Write and then read. The bytes read are in the result behind those written. */
static struct xfer *transfer(int unit, unsigned long lo, const void *out, unsigned n_out, unsigned n_in)
{
	static struct xfer x;

	memset(&x, 0xee, sizeof x);
	if (n_out)
		memcpy(x.data, out, n_out);
	start(unit, 0, lo, n_out, &x, n_out + n_in);
	finish(unit, 0, &x);
	return &x;
}

static unsigned quick(int unit, unsigned address) { return transfer(unit, address, NULL, 0, 0)->status; }

/* The client numbers the buses as they were bound. Find one by its interrupts. */
static int unit_of(const char *device)
{
	unsigned long before;
	int unit;

	for (unit = 0; unit < mk_gio_units(); unit++) {
		before = qt_interrupts(device);
		quick(unit, NOTHING);
		if (qt_interrupts(device) != before)
			return unit;
	}
	qt_check(false, "a unit for %s", device);
	qt_fatal("no transfer raises an interrupt of %s", device);
}

/* ---- the EEPROM ------------------------------------------------------------------ */

static uint8_t rom[ROM_SIZE];

static void prepare_rom(void)
{
	static const struct { unsigned at, count; } blocks[] = { { 0x100, 1 }, { 0x200, 32 }, { 0x300, 31 }, { 0x400, 0 },
								 { 0x500, 33 }, { 0x600, 255 } };
	unsigned i;

	qt_pattern(rom, sizeof rom, 11);
	for (i = 0; i < 6; i++)
		rom[blocks[i].at] = (uint8_t)blocks[i].count;
	rom[0x7ff] ^= qt_fault("changed-image");
	rom[0x100] += qt_fault("other-count");
	qt_save("rom.img", rom, sizeof rom);
	rom[0x7ff] ^= qt_fault("changed-image");
	rom[0x100] -= qt_fault("other-count");
}

static bool rom_reads(int unit, unsigned at, unsigned size)
{
	const uint8_t pointer[2] = { (uint8_t)(at >> 8), (uint8_t)at };
	const struct xfer *x = transfer(unit, ROM, pointer, 2, size);

	return x->status == UDI_OK && x->size == 2 + size && !memcmp(x->data, pointer, 2) &&
	       !memcmp(x->data + 2, rom + at, size) && x->data[2 + size] == 0xee;
}

static bool rom_writes(int unit, unsigned at, unsigned size, unsigned seed)
{
	uint8_t data[MAX];
	struct xfer *x;

	data[0] = (uint8_t)(at >> 8);
	data[1] = (uint8_t)at;
	qt_pattern(data + 2, size, seed);
	memcpy(rom + at, data + 2, size);
	if (qt_fault("changed-write"))
		data[2 + size / 2] ^= 0x20;
	x = transfer(unit, ROM, data, 2 + size, 0);
	return x->status == UDI_OK && x->size == 2 + size;
}

/* The model writes to the file at a STOP, not before. */
static bool image_matches(void)
{
	uint8_t image[ROM_SIZE];

	qt_qemu_finish();
	qt_load("rom.img", 0, image, sizeof image);
	return !memcmp(image, rom, sizeof image);
}

/* A read whose length the slave gives. */
static struct xfer *block_read(int unit, unsigned at)
{
	const uint8_t pointer[2] = { (uint8_t)(at >> 8), (uint8_t)at };

	return transfer(unit, ROM | I2C_GIO_COUNTED, pointer, 2, 1 + I2C_GIO_BLOCK_MAX);
}

static void eeprom(const struct chip *c, int unit)
{
	/* 30 + 2 and 62 + 2 fill the buffer of the new mode, once and twice. */
	static const unsigned sizes[] = { 1, 2, 3, 30, 31, 32, 33, 62, 64, 65, 256, MAX - 2 };
	enum { SIZES = sizeof sizes / sizeof *sizes };
	const uint8_t pointer[2] = { 0 };
	uint8_t data[40];
	unsigned i, at, ok, n, want;
	unsigned long before;
	struct xfer *x;

	qt_check(mk_gio_size(unit) == MAX, "transfers of up to %lu bytes", mk_gio_size(unit));
	for (i = 0; i < SIZES; i++)
		qt_check(rom_reads(unit, 0x7f0 - i, sizes[i]), "read %u bytes at 0x%x", sizes[i], 0x7f0 - i);
	for (at = ok = 0; at < ROM_SIZE; at += 512)
		ok += rom_reads(unit, at, 512);
	qt_check(ok == ROM_SIZE / 512, "the whole EEPROM is as in the file");
	/* The pointer is now back at 0. */
	x = transfer(unit, ROM, NULL, 0, MAX);
	qt_check(x->status == UDI_OK && x->size == MAX && !memcmp(x->data, rom, MAX), "%u bytes without a write before", MAX);

	before = qt_interrupts(c->rom_bus);
	transfer(unit, ROM, pointer, 2, 100);
	n = (unsigned)(qt_interrupts(c->rom_bus) - before);
	/* Address, 2 bytes, address, 100 bytes, STOP. Or packets with 2, and 32,
	 * 32, 32 and 4 bytes. */
	want = c->packets ? 5 : 105;
	qt_check(n == want, "one interrupt for each command: %u", n);

	for (i = 0, at = 0x801; i < SIZES; at += sizes[i++])
		qt_check(rom_writes(unit, at, sizes[i], 20 + i) && image_matches(), "write %u bytes at 0x%x, and nothing else",
			 sizes[i], at);
	qt_check(rom_reads(unit, 0x800, 1000), "read them back");
	/* A write of more than a packet, a repeated START, and a read that goes
	 * on where the write has ended. */
	memset(data, 0xa5, sizeof data);
	data[0] = 0x0e;
	data[1] = 0;
	memcpy(rom + 0xe00, data + 2, 38);
	x = transfer(unit, ROM, data, 40, 40);
	qt_check(x->status == UDI_OK && x->size == 80 && !memcmp(x->data, data, 40) && !memcmp(x->data + 40, rom + 0xe26, 40) &&
		 image_matches(), "write 38 bytes and read the next 40 in one transfer");

	for (at = 0x100; at <= 0x300; at += 0x100) {
		n = rom[at];
		x = block_read(unit, at);
		qt_check(x->status == UDI_OK && x->size == 3 + n && !memcmp(x->data + 2, rom + at, 1 + n),
			 "a block of %u bytes, counted by the slave", n);
	}
	for (; at <= 0x600; at += 0x100) {
		x = block_read(unit, at);
		qt_check(x->status == UDI_STAT_DATA_ERROR, "a count of %u is an error", rom[at]);
		qt_check(rom_reads(unit, at, 4), "the bus works after it");
	}
}

/* ---- the four buses ----------------------------------------------------------------- */

/* The speed that a timing register gives: SCL is high and low for so many
 * periods of a base clock. */
static unsigned scl(const struct chip *c, unsigned timing, unsigned apb)
{
	static const unsigned divisor[4] = { 0x08 + 2, 0x12 + 2, 0x41 + 2, 0xc6 + 2 };
	unsigned periods = (timing >> 16 & 15) + 1 + (timing >> 12 & 15) + 1, k = timing & 15;
	uint64_t clock = apb;

	if (!c->packets)
		clock >>= k;
	else if (k)
		clock = k <= 4 ? clock * 2 / divisor[k - 1] : (clock * 2 / divisor[3]) >> (k - 4);
	return (unsigned)(clock / periods);
}

static void four_buses(const struct chip *c)
{
	static struct xfer x[4];
	unsigned i, k, address, timing, hz, wrong;
	int unit[4];

	for (i = 0; i < 4; i++) {
		unit[i] = unit_of(c->bus[i].name);
		timing = (unsigned)qt_read(c->bus[i].base + 4, 4, QT_LITTLE);
		hz = scl(c, timing, c->bus[i].apb);
		qt_check(hz <= c->bus[i].hz && hz >= c->bus[i].hz / 100 * 88 && (timing >> 12 & 15) + 1 >= (timing >> 16 & 15),
			 "%s: timing %06x is %u Hz, at most %u", c->bus[i].name, timing, hz, c->bus[i].hz);
		if (c->packets)
			qt_check((timing >> 20) + 1 == (timing >> 16 & 15), "and SCL is high for one period less at least");
		/* Three bits for each on an AST2400. */
		if (c == &c2400)
			qt_check(!(timing & 0x88000), "and possible on this chip");
		/* Below 8 and above 0x77 are reserved addresses. 0 calls everybody. */
		for (address = 8, wrong = 0; address < 0x78; address++) {
			for (k = 0; k < 3 && c->bus[i].slaves[k] != address; k++)
				;
			wrong += quick(unit[i], address) != (k < 3 ? UDI_OK : UDI_STAT_NOT_RESPONDING);
		}
		qt_check(!wrong, "%s: its slaves answer a Quick Command and nobody else", c->bus[i].name);
	}
	x[0] = *transfer(unit[3], NOTHING, "abc", 3, 0);
	x[1] = *transfer(unit[3], NOTHING, NULL, 0, 50);
	x[2] = *transfer(unit[3], NOTHING, "a", 1, 5);
	qt_check(x[0].status == UDI_STAT_NOT_RESPONDING && x[1].status == UDI_STAT_NOT_RESPONDING &&
		 x[2].status == UDI_STAT_NOT_RESPONDING, "nor does anybody to longer transfers");

	/* One request on each bus at the same time. Only one has the EEPROM. */
	for (i = 0; i < 4; i++) {
		memcpy(x[i].data, "\x07", 2);
		start(unit[i], 0, i == 3 ? ROM : NOTHING, 2, &x[i], 2 + 200);
	}
	for (i = wrong = 0; i < 4; i++) {
		finish(unit[i], 0, &x[i]);
		wrong += i == 3 ? x[i].status != UDI_OK || memcmp(x[i].data + 2, rom + 0x700, 200) :
				  x[i].status != UDI_STAT_NOT_RESPONDING;
	}
	qt_check(!wrong, "four buses at once do not disturb each other");
}

static void sensor(int unit)
{
	static const struct { int milli; uint8_t bytes[2]; } set[] = {
		{ 25500, { 0x19, 0x80 } }, { -10000, { 0xf6, 0x00 } }, { 99938, { 0x63, 0xf0 } },
	};
	const struct xfer *x;
	unsigned i;

	/* The highest resolution: bits 6:5 of the configuration. */
	x = transfer(unit, SENSOR, "\x01\x60", 2, 0);
	qt_check(x->status == UDI_OK, "configure the sensor");
	for (i = 0; i < 3; i++) {
		qt_qmp("{\"execute\": \"qom-set\", \"arguments\": {\"path\": \"/machine/peripheral/sensor\", "
		       "\"property\": \"temperature\", \"value\": %d}}", set[i].milli + (qt_fault("changed-heat") ? 1000 : 0));
		x = transfer(unit, SENSOR, "\0", 1, 2);
		qt_check(x->status == UDI_OK && !memcmp(x->data + 1, set[i].bytes, 2), "%d mC reads as %02x %02x", set[i].milli,
			 x->data[1], x->data[2]);
	}
}

static void requests(const struct chip *c, int unit)
{
	static struct xfer x[MK_GIO_SLOTS];
	uint8_t junk[40];
	unsigned i, n[3] = { 0 };

	/* The expander takes a value for its polarity register, but not for one
	 * that it does not have. */
	x[0] = *transfer(unit, EXPANDER, "\x02\xa5", 2, 0);
	x[1] = *transfer(unit, EXPANDER, "\x02", 1, 1);
	qt_check(x[0].status == UDI_OK && x[1].status == UDI_OK && x[1].data[1] == 0xa5, "the expander keeps a byte");
	x[0] = *transfer(unit, EXPANDER, "\x55\x01\x02", 3, 0);
	qt_check(x[0].status == UDI_STAT_NOT_RESPONDING, "it refuses a byte (status %u)", x[0].status);
	qt_check(rom_reads(unit, 0, 64), "the bus works after it");
	memset(junk, 0x55, sizeof junk);
	x[0] = *transfer(unit, EXPANDER, junk, sizeof junk, 0);
	qt_check(x[0].status == UDI_STAT_NOT_RESPONDING, "also when more were to come (status %u)", x[0].status);
	qt_check(quick(unit, NOTHING) == UDI_STAT_NOT_RESPONDING && rom_reads(unit, 0, 64), "the bus works after it");

	/* One runs and eight wait. Three are too many. */
	for (i = 0; i < MK_GIO_SLOTS; i++) {
		memcpy(x[i].data, (uint8_t[]){ (uint8_t)(i >> 4), (uint8_t)(i << 4) }, 2);
		start(unit, (int)i, ROM, 2, &x[i], 2 + 16);
	}
	for (i = 0; i < MK_GIO_SLOTS; i++) {
		finish(unit, (int)i, &x[i]);
		n[0] += x[i].status == UDI_OK && !memcmp(x[i].data + 2, rom + 16 * i, 16);
		n[1] += x[i].status == UDI_STAT_BUSY;
	}
	qt_check(n[0] + n[1] == MK_GIO_SLOTS && n[0] >= 1 + I2C_GIO_QUEUE, "of %d requests %u are served and %u refused",
		 MK_GIO_SLOTS, n[0], n[1]);

	n[0] = (unsigned)qt_interrupts(c->rom_bus);
	qt_check(transfer(unit, 0x80 | ROM, "a", 1, 0)->status == UDI_STAT_NOT_UNDERSTOOD &&
		 transfer(unit, 0x20000 | ROM, "a", 1, 0)->status == UDI_STAT_NOT_UNDERSTOOD, "a wrong address is refused");
	start(unit, 0, ROM, 5, &x[0], 4);
	finish(unit, 0, &x[0]);
	qt_check(x[0].status == UDI_STAT_NOT_UNDERSTOOD &&
		 transfer(unit, ROM, NULL, 0, MAX + 1)->status == UDI_STAT_NOT_UNDERSTOOD &&
		 transfer(unit, ROM | I2C_GIO_COUNTED, "a", 1, 32)->status == UDI_STAT_NOT_UNDERSTOOD,
		 "so are three wrong sizes");
	qt_check(mk_gio(unit, UDI_GIO_OP_READ, ROM, x[0].data, 4, 1000) == UDI_STAT_NOT_SUPPORTED, "and another operation");
	qt_check(qt_interrupts(c->rom_bus) == n[0], "without anything on the bus");
}

/* The slaves that the boards have. */
static void on_board(const struct chip *c)
{
	const struct xfer *x;

	if (c == &c2400) {
		/* A clock with the time of -rtc, in BCD, and a TMP423 with 31,
		 * 28, 20 and 110 degrees. The model rounds down, so they read
		 * as 1/16 less. */
		x = transfer(unit_of("bus0"), 0x68, "\0", 1, 7);
		qt_check(x->status == UDI_OK && x->data[1] < 0x60 && !memcmp(x->data + 2, "\x07\x16\x06\x04\x07\x25", 6),
			 "the clock says 20%02x-%02x-%02x %02x:%02x:%02x", x->data[7], x->data[6], x->data[5], x->data[3],
			 x->data[2], x->data[1]);
		x = transfer(unit_of("bus2"), 0x4c, "\0", 1, 2);
		qt_check(x->status == UDI_OK && x->data[1] == 0x1e && x->data[2] == 0xf0, "a TMP423 says %02x.%02x",
			 x->data[1], x->data[2]);
		x = transfer(unit_of("bus2"), 0x4c, "\x03", 1, 2);
		qt_check(x->status == UDI_OK && x->data[1] == 0x6d && x->data[2] == 0xf0, "and %02x.%02x", x->data[1],
			 x->data[2]);
		x = transfer(unit_of("bus2"), 0x4c, "\xff", 1, 1);
		qt_check(x->status == UDI_OK && x->data[1] == 0x23, "its model is 0x%02x", x->data[1]);
	} else {
		/* A TMP105. Its lower limit is 75 and its upper 80 degrees. */
		int unit = unit_of(c->bus[1].slaves[0] == 0x4d ? c->bus[1].name : c->bus[2].name);

		x = transfer(unit, 0x4d, "\x02", 1, 2);
		qt_check(x->status == UDI_OK && x->data[1] == 75 && x->data[2] == 0, "a TMP105 with a limit of %u", x->data[1]);
		x = transfer(unit, 0x4d, "\x03", 1, 2);
		qt_check(x->status == UDI_OK && x->data[1] == 80 && x->data[2] == 0, "and one of %u", x->data[1]);
	}
}

static void all(const struct chip *c)
{
	uint64_t global = c->bus[0].base & ~0xfffull;
	int unit;

	qt_check(qt_bound("aspeed_i2c") == 4 && mk_gio_units() == 4, "%u buses and their clients are bound",
		 qt_bound("aspeed_i2c"));
	qt_check(!(qt_read(global + 0x0c, 4, QT_LITTLE) & 4) == !c->packets, "the controller has its %s registers",
		 c->packets ? "new" : "old");
	unit = unit_of(c->rom_bus);
	eeprom(c, unit);
	four_buses(c);
	sensor(unit);
	requests(c, unit);
	on_board(c);
	qt_check(image_matches(), "the EEPROM is unchanged since the last write");
	qt_check(!(qt_read(global, 4, QT_LITTLE) & 0xffff) && qt_read(c->base + c->stat, 4, QT_LITTLE) == 0,
		 "nothing is pending");
}

static void ast2400(void) { all(&c2400); }
static void ast2500(void) { all(&c2500); }
static void ast2600(void) { all(&c2600); }
static void ast2600_new(void) { all(&c2600_new); }
static void ast1030(void) { all(&c1030); }
static void ast1030_new(void) { all(&c1030_new); }

/* One interrupt for all buses, through the interrupt controller. */
static void shared(void)
{
	static const char *const names[] = { "bus0", "bus3", "bus7", "bus13" };
	unsigned long before;
	unsigned i, k, wrong = 0;
	int unit;

	for (i = 0; i < 4; i++) {
		unit = unit_of(names[i]);
		/* The address and the STOP, on this bus only. */
		for (k = 0; k < 4; k++) {
			before = qt_interrupts(names[k]);
			quick(unit, NOTHING);
			wrong += qt_interrupts(names[k]) - before != (k == i ? 2 : 0);
		}
	}
	qt_check(!wrong, "each bus claims its own interrupts");
	unit = unit_of("bus13");
	qt_check(rom_reads(unit, 0, 1000) && rom_writes(unit, 0x900, 300, 3) && image_matches(), "read and write");
	qt_check(!qt_unclaimed(), "no interrupt was left to nobody");
}

/* ---- errors, injected or caused by the test -------------------------------------- */

struct bad { unsigned stat, status; const char *what; };

static void inject_errors(const struct chip *c, int unit)
{
	static const struct bad old[] = {
		{ 0x08, UDI_STAT_ABORTED, "a lost arbitration" }, { 0x20, UDI_STAT_HW_PROBLEM, "an abnormal START or STOP" },
		{ 0x40, UDI_STAT_TIMEOUT, "SCL held low" }, { 0x4000, UDI_STAT_TIMEOUT, "SDA held low" },
		{ 0x04, UDI_STAT_HW_PROBLEM, "a status out of turn" }, {0},
	}, new[] = {
		{ 0x30008, UDI_STAT_ABORTED, "a lost arbitration" }, { 0x30020, UDI_STAT_HW_PROBLEM, "an abnormal START or STOP" },
		{ 0x30040, UDI_STAT_TIMEOUT, "SCL held low" }, { 0x34000, UDI_STAT_TIMEOUT, "SDA held low" },
		{ 0x70000, UDI_STAT_TIMEOUT, "a packet timeout" }, { 0x30001, UDI_STAT_HW_PROBLEM, "a failed packet" },
		{ 0x10004, UDI_STAT_HW_PROBLEM, "a status out of turn" },
		{ 0x30002, UDI_STAT_NOT_RESPONDING, "a refused byte without a STOP" }, {0},
	};
	const struct bad *b;
	unsigned status, i;

	for (b = c->packets ? new : old, i = 0; b->what; b++, i++) {
		qt_inject(c->rom_bus, 0, c->stat, b->stat, 1);
		status = transfer(unit, ROM, "\0", 2, 40)->status;
		qt_check(status == b->status && !qt_injections_left(), "%s gives status %u", b->what, status);
		/* If the bus were not free, the EEPROM would answer to any address. */
		qt_check(quick(unit, NOTHING) == UDI_STAT_NOT_RESPONDING && rom_reads(unit, 0x20 * i, 300),
			 "the bus is free and the next transfer good");
	}
	if (!c->packets)
		return;
	for (i = 0; i < 2; i++) {
		/* The controller says that it has received 3 bytes, or 63. */
		qt_inject(c->rom_bus, 0, 0x0c, i ? 0x3f000000 : 0x03000000, 1);
		status = transfer(unit, ROM, "\0", 2, 40)->status;
		qt_check(status == UDI_STAT_HW_PROBLEM && !qt_injections_left(), "a wrong number of bytes gives status %u",
			 status);
		qt_check(quick(unit, NOTHING) == UDI_STAT_NOT_RESPONDING && rom_reads(unit, 0x40 * i, 300),
			 "the bus is free and the next transfer good");
	}
}

static void errors(const struct chip *c)
{
	static struct xfer x[3];
	unsigned timing = (unsigned)qt_read(c->base + 4, 4, QT_LITTLE), i, status;
	int unit = unit_of(c->rom_bus);
	uint64_t since;

	inject_errors(c, unit);

	/* As when a slave holds the clock. */
	qt_hold_interrupts(true);
	since = qt_now();
	status = transfer(unit, ROM, "\0", 2, 40)->status;
	since = (qt_now() - since) / 1000000;
	qt_check(status == UDI_STAT_TIMEOUT && since >= 50 && since <= 110, "a transfer without progress ends after %u ms",
		 (unsigned)since);
	qt_hold_interrupts(false);
	qt_run(5000);
	qt_check(quick(unit, NOTHING) == UDI_STAT_NOT_RESPONDING && rom_reads(unit, 0x123, 300) &&
		 qt_read(c->base + 4, 4, QT_LITTLE) == timing, "the bus is free and the next transfer good");

	/* The interrupts stop in the middle of a transfer. */
	memcpy(x[0].data, "\0", 2);
	qt_hold_interrupts(true);
	start(unit, 0, ROM, 2, &x[0], 2 + 500);
	qt_run(1000);
	qt_hold_interrupts(false);
	qt_poll();
	qt_hold_interrupts(true);
	finish(unit, 0, &x[0]);
	qt_check(x[0].status == UDI_STAT_TIMEOUT, "one that stops after a step gives status %u", x[0].status);
	qt_hold_interrupts(false);
	qt_check(quick(unit, NOTHING) == UDI_STAT_NOT_RESPONDING && rom_reads(unit, 0x222, 300) && image_matches(),
		 "the bus is free and the next transfer good");

	/* Unbind with one on the bus and two in the queue. */
	qt_hold_interrupts(true);
	for (i = 0; i < 3; i++) {
		memcpy(x[i].data, "\0", 2);
		start(unit, (int)i, ROM, 2, &x[i], 2 + 16);
	}
	qt_run(1000);
	qt_check(!mk_gio_done(unit, 0, &status, NULL), "requests are outstanding");
	qt_unbind_start("aspeed_i2c");
	qt_run(5000);
	for (i = 0; i < 3; i++)
		qt_check(mk_gio_done(unit, (int)i, &x[i].status, NULL) && x[i].status == UDI_STAT_TERMINATED,
			 "unbinding returns request %u", i);
	qt_check(!qt_unbound(), "the driver still waits for the bus");
	qt_check(QT_WAIT(qt_unbound(), 200), "but not for ever");
	qt_hold_interrupts(false);
	qt_check(!(qt_read(c->base, 4, QT_LITTLE) & 1) && qt_read(c->base + c->stat, 4, QT_LITTLE) == 0 &&
		 qt_read(c->base + c->stat - 4, 4, QT_LITTLE) == 0, "the bus is switched off, with its interrupts");

	/* In reset: registers do not keep what is written. The driver reads the
	 * timing to change it and to check it. */
	qt_inject(c->rom_bus, 0, 4, 0, 2);
	qt_rescan();
	qt_check(!qt_injections_left() && mk_gio_units() == 0, "a controller in reset is refused");
	qt_rescan();
	qt_check(qt_bound("aspeed_i2c") == 1 && mk_gio_units() == 1 && rom_reads(0, 0, 300) && image_matches(),
		 "bound again, it works");

	/* Firmware, or a driver that crashed, was in the middle of a read. */
	qt_unbind("aspeed_i2c");
	qt_write(c->base, 4, QT_LITTLE, 1);
	if (c->packets)
		qt_write(c->base + 0x18, 4, QT_LITTLE, 0x10000 | ROM << 24 | 0x01);
	else {
		qt_write(c->base + 0x20, 4, QT_LITTLE, ROM << 1);
		qt_write(c->base + 0x14, 4, QT_LITTLE, 0x03);
	}
	qt_check(qt_read(c->base + (c->packets ? 0x08 : 0x14), 4, QT_LITTLE) >> 22 & 1, "left in the middle of a transfer");
	qt_rescan();
	qt_check(mk_gio_units() == 1 && quick(0, NOTHING) == UDI_STAT_NOT_RESPONDING && rom_reads(0, 0, 300),
		 "the driver ends it first");
	qt_unbind("aspeed_i2c");
}

static void errors_2500(void) { errors(&c2500); }
static void errors_2600(void) { errors(&c2600_new); }

/* ---- the commands ------------------------------------------------------------- */

/*
 * The model's slaves do not care whether the last byte of a read is
 * acknowledged. A real one would then drive SDA for another byte, and the STOP
 * would fail. So compare the commands that arrive, which QEMU traces.
 */
#define MOST 12
struct sequence { const char *what; const char *out; unsigned n_out, n_in; unsigned cmd[MOST]; };

static unsigned traced(unsigned skip, unsigned *cmd)
{
	FILE *f = fopen(qt_path("guest-errors.log"), "r");
	char line[256], *at;
	unsigned n = 0, value;

	if (!f)
		qt_fatal("there is no trace");
	while (fgets(line, sizeof line, f))
		if (strstr(line, "aspeed_i2c_bus_cmd") && (at = strstr(line, "cmd=")) && sscanf(at + 4, "%x", &value) == 1) {
			if (n >= skip && n - skip < MOST)
				cmd[n - skip] = value;
			n++;
		}
	fclose(f);
	return n - skip;
}

static void commands(const struct chip *c)
{
	/* START 1, a byte out 2, a byte in 8, the last one 0x10, STOP 0x20. */
	static const struct sequence old[] = {
		{ "Quick Command", "", 0, 0, { 0x03, 0x20 } },
		{ "write 3", "\x0c\x00\x55", 3, 0, { 0x03, 2, 2, 2, 0x20 } },
		{ "read 1", "", 0, 1, { 0x03, 0x18, 0x20 } },
		{ "write 2, read 3", "\x01\x00", 2, 3, { 0x03, 2, 2, 0x03, 8, 8, 0x18, 0x20 } },
		{ "a counted 1", "\x01\x00", 2, 1 + I2C_GIO_BLOCK_MAX, { 0x03, 2, 2, 0x03, 8, 0x18, 0x20 } },
		{ "a counted 0", "\x04\x00", 2, 1 + I2C_GIO_BLOCK_MAX, { 0x03, 2, 2, 0x03, 8, 0x18, 0x20 } }, {0},
	}, new[] = {		/* and packet 0x10000, buffer 0x40 or 0x80, address */
		{ "Quick Command", "", 0, 0, { 0x50010021 } },
		{ "write 3", "\x0c\x00\x55", 3, 0, { 0x50010063 } },
		{ "read 1", "", 0, 1, { 0x500100b9 } },
		{ "write 2, read 33", "\x01\x00", 2, 33, { 0x50010043, 0x50010089, 0x500100b8 } },
		{ "a counted 1", "\x01\x00", 2, 1 + I2C_GIO_BLOCK_MAX, { 0x50010043, 0x50010089, 0x500100b8 } },
		{ "a counted 0", "\x04\x00", 2, 1 + I2C_GIO_BLOCK_MAX, { 0x50010043, 0x50010089, 0x500100b8 } }, {0},
	};
	const struct sequence *s;
	unsigned before, n, i, wrong, want;
	int unit = unit_of(c->rom_bus);

	for (s = c->packets ? new : old; s->what; s++) {
		unsigned cmd[MOST] = { 0 };
		bool counted = !strncmp(s->what, "a counted", 9);

		qt_qemu_finish();
		before = traced(0, cmd);
		transfer(unit, ROM | (counted ? I2C_GIO_COUNTED : 0), s->out, s->n_out, s->n_in);
		qt_qemu_finish();
		memset(cmd, 0, sizeof cmd);
		n = traced(before, cmd);
		for (i = want = wrong = 0; i < MOST; i++) {
			want += s->cmd[i] != 0;
			/* The old register has state in its upper half. */
			wrong += (c->packets ? cmd[i] : cmd[i] & 0xffff) != s->cmd[i];
		}
		qt_check(n == want && !wrong, "%s: %u commands, as expected", s->what, n);
		for (i = 0; wrong && i < n && i < MOST; i++)
			qt_log("command %u is 0x%x", i, cmd[i]);
	}
}

static void commands_old(void)
{
	unsigned timing = (unsigned)qt_read(c2500.base + 4, 4, QT_LITTLE);

	commands(&c2500);
	/* The times around START and STOP are the firmware's. */
	qt_unbind("aspeed_i2c");
	qt_write(c2500.base + 4, 4, QT_LITTLE, 0x05a11002);
	qt_rescan();
	qt_check(qt_read(c2500.base + 4, 4, QT_LITTLE) == (0x05a00000 | (timing & 0xfffff)),
		 "the driver sets the speed and keeps the other times");
}
static void commands_new(void) { commands(&c2600_new); }

/* ---- which registers ------------------------------------------------------------------- */

static void modes(void)
{
	/* Only the first one's description lets it use the new registers. */
	qt_check(qt_bound("aspeed_i2c") == 1 && mk_gio_units() == 1 && qt_read(c2600_new.base, 4, QT_LITTLE) == 0x20001,
		 "of two buses with new registers the one with a full description is bound");
	qt_check(rom_reads(0, 0, 300), "it works");
	qt_unbind("aspeed_i2c");

	qt_write(G4_I2C + 0x0c, 4, QT_LITTLE, 0x04);
	qt_rescan();
	qt_check(mk_gio_units() == 0, "none is bound with new registers and old clocks");
	qt_write(G4_I2C + 0x0c, 4, QT_LITTLE, 0x02);
	qt_rescan();
	qt_check(mk_gio_units() == 1 && quick(0, ROM) == UDI_STAT_NOT_RESPONDING,
		 "nor with old registers and new clocks, if the driver can see them");
	qt_unbind("aspeed_i2c");

	qt_write(G4_I2C + 0x0c, 4, QT_LITTLE, 0);
	qt_rescan();
	qt_check(qt_bound("aspeed_i2c") == 2 && mk_gio_units() == 2, "both are bound with old registers");
	qt_check(rom_reads(unit_of("bus15"), 0, 300) && quick(unit_of("bus14"), ROM) == UDI_STAT_NOT_RESPONDING, "and work");
	qt_unbind("aspeed_i2c");
	qt_check(qt_read(G4_I2C + 0x0c, 4, QT_LITTLE) == 0, "the mode is as it was");
}

#define SLAVES(bus) "-drive", "if=none,id=rom,format=raw,file={dir}/rom.img", \
	"-device", "at24c-eeprom,bus=aspeed.i2c.bus." bus ",address=0x50,rom-size=4096,drive=rom", \
	"-device", "tmp105,bus=aspeed.i2c.bus." bus ",address=0x48,id=sensor", \
	"-device", "max7310,bus=aspeed.i2c.bus." bus ",address=0x20"
#define TRACE "-trace", "aspeed_i2c_bus_cmd"
const struct qt_case qt_cases[] = {
	{ .name = "ast2400", .board = &palmetto, .devices = QT_DEVICES(&a2400_0, &a2400_2, &a2400_7, &a2400_13),
	  .prepare = prepare_rom, .run = ast2400,
	  .args = QT_LIST(SLAVES("13"), "-rtc", "base=2025-07-04T16:07:00,clock=vm") },
	{ .name = "ast2500", .board = &evb2500, .devices = QT_DEVICES(&a2500_3, &a2500_7, &a2500_6, &a2500_13),
	  .prepare = prepare_rom, .run = ast2500, .args = QT_LIST(SLAVES("13")) },
	{ .name = "ast2600", .board = &evb2600, .devices = QT_DEVICES(&a2600_0, &a2600_7, &a2600_8, &a2600_15),
	  .prepare = prepare_rom, .run = ast2600, .args = QT_LIST(SLAVES("15")) },
	{ .name = "ast2600-new", .board = &evb2600_new, .devices = QT_DEVICES(&a2600_0, &a2600_7, &a2600_8, &a2600_15),
	  .prepare = prepare_rom, .run = ast2600_new, .args = QT_LIST(SLAVES("15")) },
	{ .name = "ast1030", .board = &evb1030, .devices = QT_DEVICES(&a1030_0, &a1030_1, &a1030_7, &a1030_13),
	  .prepare = prepare_rom, .run = ast1030, .args = QT_LIST(SLAVES("13")) },
	{ .name = "ast1030-new", .board = &evb1030_new, .devices = QT_DEVICES(&a1030_0, &a1030_1, &a1030_7, &a1030_13),
	  .prepare = prepare_rom, .run = ast1030_new, .args = QT_LIST(SLAVES("13")) },
	{ .name = "shared-line", .board = &vic2500, .devices = QT_DEVICES(&line_0, &line_3, &line_7, &line_13),
	  .prepare = prepare_rom, .run = shared, .args = QT_LIST(SLAVES("13")) },
	{ .name = "errors-old", .board = &evb2500, .devices = QT_DEVICES(&a2500_13), .prepare = prepare_rom,
	  .run = errors_2500, .args = QT_LIST(SLAVES("13")) },
	{ .name = "errors-new", .board = &evb2600_new, .devices = QT_DEVICES(&a2600_15), .prepare = prepare_rom,
	  .run = errors_2600, .args = QT_LIST(SLAVES("15")) },
	{ .name = "commands-old", .board = &evb2500, .devices = QT_DEVICES(&a2500_13), .prepare = prepare_rom,
	  .run = commands_old, .args = QT_LIST(SLAVES("13"), TRACE), .guest_errors = "the trace of commands" },
	{ .name = "commands-new", .board = &evb2600_new, .devices = QT_DEVICES(&a2600_15), .prepare = prepare_rom,
	  .run = commands_new, .args = QT_LIST(SLAVES("15"), TRACE), .guest_errors = "the trace of commands" },
	{ .name = "modes", .board = &evb2600_new, .devices = QT_DEVICES(&a2600_15, &bare_14), .prepare = prepare_rom,
	  .run = modes, .args = QT_LIST(SLAVES("15")) },
	{0}
};
