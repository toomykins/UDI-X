/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_mv64xxx_i2c against the I2C controllers of three Allwinner boards. The
 * far ends are an EEPROM whose content is a file, a temperature sensor that
 * is set through QEMU's monitor, an I/O expander that refuses bytes, and the
 * power management chips that the boards have. Those keep their registers to
 * themselves, so the test reaches them with a small I2C master of its own.
 */
#include <stdio.h>
#include <string.h>
#include <udi.h>
#include "../common/i2c/i2c_gio.h"
#include "boards/orangepi-pc.h"
#include "mk_gio.h"

#define TWI(n, addr, spi, compat, ...) { \
	.name = (n), .compatible = { compat }, \
	.regs = { { .base = (addr), .size = 0x400, .widths = 4 } }, .irqs = { QT_LINE(spi) }, \
	.attrs = { __VA_ARGS__ }, \
}
#define A31	"allwinner,sun6i-a31-i2c"
#define A10	"allwinner,sun4i-a10-i2c"
#define TWI0	0x01c2ac00
#define R_TWI	0x01f02400
#define DATA	0x08
#define CNTR	0x0c
#define STAT	0x10
#define CCR	0x14

/* Four ways to describe the clock. The second is the bus speed that a device
 * tree gives as the node's clock-frequency. */
static const struct qt_device
	h3_twi0 = TWI("twi0", TWI0, 6, A31, QT_U32("plat_clock_frequency", 24000000)),
	h3_twi1 = TWI("twi1", 0x01c2b000, 7, A31, QT_U32("plat_clock_frequency", 400000)),
	h3_twi2 = TWI("twi2", 0x01c2b400, 8, A31, QT_U32("plat_clock_frequency", 50000000)),
	h3_r_twi = TWI("r_twi", R_TWI, 44, A31, {0}),
	/* As on the A20, with the A10's name in the second place. */
	a10_twi0 = { .name = "twi0", .compatible = { "allwinner,sun7i-a20-i2c", A10 },
		     .regs = { { .base = TWI0, .size = 0x400, .widths = 4 } }, .irqs = { QT_LINE(7) },
		     .attrs = { QT_U32("plat_clock_frequency", 24000000) } },
	r40_twi0 = TWI("twi0", TWI0, 7, A31, QT_U32("plat_clock_frequency", 24000000));

static const struct qt_board a10_board = {
	.name = "cubieboard", .qemu = "arm", .machine = "cubieboard",
	.ram_base = 0x40000000, .ram_size = 1024 << 20,
	/* The SoC passes these on to its interrupt controller. */
	.intercept = { .path = "/machine/soc" },
};
static const struct qt_board r40_board = {
	.name = "bpim2u", .qemu = "arm", .machine = "bpim2u",
	.ram_base = 0x40000000, .ram_size = 1024 << 20,
	.intercept = { .path = "/machine/soc/gic" },
};

#define MAX	1024u		/* the longest transfer */
#define NOTHING	0x7e		/* nobody has this address */

/* ---- transfers through the driver ---------------------------------------- */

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
	qt_check(false, "a bus of %s", device);
	qt_fatal("no transfer raises an interrupt of %s", device);
}

/* ---- transfers past the driver, while it is idle --------------------------- */

struct chip {
	const struct qt_device *device;
	const char *name;
	uint64_t base;
	unsigned flag;		/* clears INT_FLAG */
};
static const struct chip h3 = { &h3_r_twi, "r_twi", R_TWI, 8 }, a10 = { &a10_twi0, "twi0", TWI0, 0 },
	r40 = { &r40_twi0, "twi0", TWI0, 8 };

static void phase(const struct chip *c, unsigned bits, unsigned status)
{
	unsigned s;

	qt_write(c->base + CNTR, 4, QT_LITTLE, 0x40 | bits | c->flag);
	s = (unsigned)qt_read(c->base + STAT, 4, QT_LITTLE);
	if (s != status)
		qt_fatal("the test's own transfer: status %02x instead of %02x", s, status);
}

/* Registers of a chip with 8-bit register numbers. */
static void poke(const struct chip *c, unsigned address, unsigned reg, unsigned value)
{
	phase(c, 0x20, 0x08);
	qt_write(c->base + DATA, 4, QT_LITTLE, address << 1);
	phase(c, 0, 0x18);
	qt_write(c->base + DATA, 4, QT_LITTLE, reg);
	phase(c, 0, 0x28);
	qt_write(c->base + DATA, 4, QT_LITTLE, value);
	phase(c, 0, 0x28);
	phase(c, 0x10, 0xf8);
}

static unsigned peek(const struct chip *c, unsigned address, unsigned reg)
{
	unsigned value;

	phase(c, 0x20, 0x08);
	qt_write(c->base + DATA, 4, QT_LITTLE, address << 1);
	phase(c, 0, 0x18);
	qt_write(c->base + DATA, 4, QT_LITTLE, reg);
	phase(c, 0, 0x28);
	phase(c, 0x20, 0x10);
	qt_write(c->base + DATA, 4, QT_LITTLE, address << 1 | 1);
	phase(c, 0, 0x40);
	phase(c, 0, 0x58);
	value = (unsigned)qt_read(c->base + DATA, 4, QT_LITTLE);
	phase(c, 0x10, 0xf8);
	return value;
}

/* ---- an EEPROM ------------------------------------------------------------- */

#define ROM	0x50
#define ROM_SIZE 4096u
#define SENSOR	0x48
#define EXPANDER 0x20

static uint8_t rom[ROM_SIZE];

static void prepare_rom(void)
{
	static const struct { unsigned at, count; } blocks[] = { { 0x100, 1 }, { 0x200, 32 }, { 0x300, 0 }, { 0x400, 33 },
								 { 0x500, 255 } };
	unsigned i;

	qt_pattern(rom, sizeof rom, 7);
	for (i = 0; i < 5; i++)
		rom[blocks[i].at] = (uint8_t)blocks[i].count;
	rom[0x7ff] ^= qt_fault("changed-image");
	qt_save("rom.img", rom, sizeof rom);
	rom[0x7ff] ^= qt_fault("changed-image");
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

static void eeprom(const struct chip *c)
{
	static const unsigned sizes[] = { 1, 2, 3, 17, 256, MAX - 2 };
	unsigned i, at, ok, n;
	unsigned long before;
	struct xfer *x;
	int unit;

	qt_check(qt_bound("mv64xxx_i2c") == (c == &h3 ? 4 : 1) && mk_gio_units() == (int)qt_bound("mv64xxx_i2c"),
		 "%u controllers and their clients are bound", qt_bound("mv64xxx_i2c"));
	unit = unit_of(c->name);
	qt_check(mk_gio_size(unit) == MAX, "transfers of up to %lu bytes", mk_gio_size(unit));

	for (i = 0; i < 6; i++)
		qt_check(rom_reads(unit, 0x7f0 - i, sizes[i]), "read %u bytes at 0x%x", sizes[i], 0x7f0 - i);
	for (at = ok = 0; at < ROM_SIZE; at += 512)
		ok += rom_reads(unit, at, 512);
	qt_check(ok == ROM_SIZE / 512, "the whole EEPROM is as in the file");
	/* The pointer is now back at 0. */
	x = transfer(unit, ROM, NULL, 0, MAX);
	qt_check(x->status == UDI_OK && x->size == MAX && !memcmp(x->data, rom, MAX), "%u bytes without a write before", MAX);

	before = qt_interrupts(c->name);
	rom_reads(unit, 0, 100);
	/* START, address, 2 bytes, START, address, 100 bytes */
	qt_check(qt_interrupts(c->name) - before == 106, "one interrupt for each step on the bus: %lu",
		 qt_interrupts(c->name) - before);

	for (i = 0, at = 0x801; i < 6; at += sizes[i++])
		qt_check(rom_writes(unit, at, sizes[i], 20 + i) && image_matches(), "write %u bytes at 0x%x, and nothing else",
			 sizes[i], at);
	qt_check(rom_reads(unit, 0x800, 1000), "read them back");

	for (at = 0x100; at <= 0x200; at += 0x100) {
		n = rom[at];
		x = block_read(unit, at);
		qt_check(x->status == UDI_OK && x->size == 3 + n && !memcmp(x->data + 2, rom + at, 1 + n),
			 "a block of %u bytes, counted by the slave", n);
	}
	for (; at <= 0x500; at += 0x100) {
		x = block_read(unit, at);
		qt_check(x->status == UDI_STAT_DATA_ERROR, "a count of %u is an error", rom[at]);
		qt_check(rom_reads(unit, at, 4), "the bus works after it");
	}
	qt_check(qt_read(c->base + CNTR, 4, QT_LITTLE) == 0x40 && qt_read(c->base + STAT, 4, QT_LITTLE) == 0xf8,
		 "the controller is idle");
}

static void eeprom_a10(void) { eeprom(&a10); }
static void eeprom_r40(void) { eeprom(&r40); }

/* ---- the four buses of the H3 ------------------------------------------------ */

static void h3_buses(int unit)
{
	static const struct { const char *name; uint64_t base; unsigned ccr; } buses[] = {
		{ "twi0", TWI0, 0x59 },			/* 24 MHz / (2 * 12 * 10) */
		{ "twi1", 0x01c2b000, 0x28 },		/* 24 MHz / (6 * 10), 400 kHz */
		{ "twi2", 0x01c2b400, 0x62 },		/* 50 MHz / (4 * 13 * 10), 96 kHz */
		{ "r_twi", R_TWI, 0x59 },
	};
	static struct xfer x[4];
	unsigned i, address, found = 0, others = 0;
	int k;

	for (i = 0; i < 4; i++)
		qt_check(qt_read(buses[i].base + CCR, 4, QT_LITTLE) == buses[i].ccr, "%s: clock divider 0x%02x", buses[i].name,
			 (unsigned)qt_read(buses[i].base + CCR, 4, QT_LITTLE));

	/* Below 8 and above 0x77 are reserved addresses. 0 calls everybody. */
	for (address = 8; address < 0x78; address++)
		if (quick(unit, address) == UDI_OK)
			found++, others += address != ROM && address != SENSOR && address != EXPANDER;
	qt_check(found == 3 && !others, "only the three slaves answer to a Quick Command");
	x[0] = *transfer(unit, NOTHING, "abc", 3, 0);
	x[1] = *transfer(unit, NOTHING, NULL, 0, 5);
	x[2] = *transfer(unit, NOTHING, "a", 1, 5);
	qt_check(x[0].status == UDI_STAT_NOT_RESPONDING && x[1].status == UDI_STAT_NOT_RESPONDING &&
		 x[2].status == UDI_STAT_NOT_RESPONDING, "nor does anybody else to longer transfers");

	/* One request on each bus at the same time. Only one has the EEPROM. */
	for (k = 0; k < 4; k++) {
		memcpy(x[k].data, "\x06", 2);
		start(k, 0, ROM, 2, &x[k], 2 + 200);
	}
	for (k = 0; k < 4; k++) {
		finish(k, 0, &x[k]);
		others += k == unit ? x[k].status != UDI_OK || memcmp(x[k].data + 2, rom + 0x600, 200) :
				      x[k].status != UDI_STAT_NOT_RESPONDING;
	}
	qt_check(!others, "four buses at once do not disturb each other");
}

static void h3_sensor(int unit)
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
		       "\"property\": \"temperature\", \"value\": %d}}", set[i].milli);
		x = transfer(unit, SENSOR, "\0", 1, 2);
		qt_check(x->status == UDI_OK && !memcmp(x->data + 1, set[i].bytes, 2), "%d mC reads as %02x %02x", set[i].milli,
			 x->data[1], x->data[2]);
	}
}

static void h3_requests(int unit)
{
	static struct xfer x[MK_GIO_SLOTS];
	unsigned i, n[3] = { 0 };

	/* The expander takes a value for its polarity register, but not for one
	 * that it does not have. */
	x[0] = *transfer(unit, EXPANDER, "\x02\xa5", 2, 0);
	x[1] = *transfer(unit, EXPANDER, "\x02", 1, 1);
	qt_check(x[0].status == UDI_OK && x[1].status == UDI_OK && x[1].data[1] == 0xa5, "the expander keeps a byte");
	x[0] = *transfer(unit, EXPANDER, "\x55\x01\x02", 3, 0);
	qt_check(x[0].status == UDI_STAT_NOT_RESPONDING, "it refuses a byte (status %u)", x[0].status);
	qt_check(rom_reads(unit, 0, 64), "the bus works after it");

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

	n[0] = (unsigned)qt_interrupts("r_twi");
	qt_check(transfer(unit, 0x80 | ROM, "a", 1, 0)->status == UDI_STAT_NOT_UNDERSTOOD &&
		 transfer(unit, 0x20000 | ROM, "a", 1, 0)->status == UDI_STAT_NOT_UNDERSTOOD, "a wrong address is refused");
	start(unit, 0, ROM, 5, &x[0], 4);
	finish(unit, 0, &x[0]);
	qt_check(x[0].status == UDI_STAT_NOT_UNDERSTOOD &&
		 transfer(unit, ROM, NULL, 0, MAX + 1)->status == UDI_STAT_NOT_UNDERSTOOD &&
		 transfer(unit, ROM | I2C_GIO_COUNTED, "a", 1, 32)->status == UDI_STAT_NOT_UNDERSTOOD,
		 "so are three wrong sizes");
	qt_check(mk_gio(unit, UDI_GIO_OP_READ, ROM, x[0].data, 4, 1000) == UDI_STAT_NOT_SUPPORTED, "and another operation");
	qt_check(qt_interrupts("r_twi") == n[0], "without anything on the bus");
}

static void eeprom_h3(void)
{
	int unit;

	eeprom(&h3);
	unit = unit_of("r_twi");
	h3_buses(unit);
	h3_sensor(unit);
	h3_requests(unit);
}

/* ---- errors, injected or caused by the test -------------------------------------- */

static void errors(const struct chip *c)
{
	static const struct { unsigned stat, status; const char *what; } bad[] = {
		{ 0x38, UDI_STAT_ABORTED, "a lost arbitration" }, { 0x00, UDI_STAT_HW_PROBLEM, "a bus error" },
		{ 0x28, UDI_STAT_HW_PROBLEM, "a status out of turn" }, { 0xff, UDI_STAT_HW_PROBLEM, "an unknown status" },
	};
	static struct xfer x[3];
	int unit = unit_of(c->name);
	uint64_t since;
	unsigned i, status;

	for (i = 0; i < 4; i++) {
		qt_inject(c->name, 0, STAT, bad[i].stat, 1);
		status = transfer(unit, ROM, "\0", 2, 16)->status;
		qt_check(status == bad[i].status && !qt_injections_left(), "%s gives status %u", bad[i].what, status);
		qt_check(rom_reads(unit, 0x20 * i, 300), "the next transfer is good");
	}

	/* A slave holds the clock before the STOP. The interrupt handler reads
	 * this register too, three times in each of the four steps, and sees
	 * the two bits that it wants. The next 21 reads take 0.1 ms and the
	 * last 12 come one in a ms. */
	qt_inject(c->name, 0, CNTR, 0xd8, 12 + 21 + 12);
	since = qt_now();
	status = transfer(unit, ROM, "\0", 2, 0)->status;
	since = (qt_now() - since) / 1000000;
	qt_check(status == UDI_OK && !qt_injections_left() && since >= 12 && since <= 30,
		 "a STOP that takes %u ms is waited for", (unsigned)since);
	qt_check(rom_reads(unit, 0, 300), "the next transfer is good");

	/* It does not end. */
	qt_inject(c->name, 0, CNTR, 0xd8, 1000);
	since = qt_now();
	status = transfer(unit, ROM, "\0", 2, 0)->status;
	since = (qt_now() - since) / 1000000;
	qt_check(status == UDI_STAT_TIMEOUT && since >= 50 && since <= 110, "an endless STOP gives status %u after %u ms",
		 status, (unsigned)since);
	qt_inject(c->name, 0, CNTR, 0, 0);
	qt_check(rom_reads(unit, 0, 300), "the next transfer is good");

	/* As when a slave holds the clock. */
	qt_hold_interrupts(true);
	since = qt_now();
	status = transfer(unit, ROM, "\0", 2, 16)->status;
	since = (qt_now() - since) / 1000000;
	qt_check(status == UDI_STAT_TIMEOUT && since >= 50 && since <= 110, "a transfer without progress ends after %u ms",
		 (unsigned)since);
	qt_hold_interrupts(false);
	qt_run(5000);
	qt_check(rom_reads(unit, 0x123, 300) && qt_read(c->base + CCR, 4, QT_LITTLE) == 0x59, "the next transfer is good");

	/* Unbind with one on the bus and two in the queue. */
	qt_hold_interrupts(true);
	for (i = 0; i < 3; i++) {
		memcpy(x[i].data, "\0", 2);
		start(unit, (int)i, ROM, 2, &x[i], 2 + 16);
	}
	qt_run(1000);
	qt_check(!mk_gio_done(unit, 0, &status, NULL), "requests are outstanding");
	qt_unbind_start("mv64xxx_i2c");
	qt_run(5000);
	for (i = 0; i < 3; i++)
		qt_check(mk_gio_done(unit, (int)i, &x[i].status, NULL) && x[i].status == UDI_STAT_TERMINATED,
			 "unbinding returns request %u", i);
	qt_check(!qt_unbound(), "the driver still waits for the bus");
	qt_check(QT_WAIT(qt_unbound(), 200), "but not for ever");
	qt_hold_interrupts(false);
	qt_check(qt_read(c->base + CNTR, 4, QT_LITTLE) == 0, "the controller is switched off");

	/* A gated clock: registers do not keep what is written. */
	qt_inject(c->name, 0, CCR, 0, 1);
	qt_rescan();
	qt_check(!qt_injections_left() && mk_gio_units() == 0, "a controller without clock is refused");
	qt_rescan();
	qt_check(qt_bound("mv64xxx_i2c") == 1 && mk_gio_units() == 1 && rom_reads(0, 0, 300) && image_matches(),
		 "bound again, it works");
	qt_unbind("mv64xxx_i2c");
}

static void errors_h3(void) { errors(&h3); }
static void errors_a10(void) { errors(&a10); }

/* ---- the power management chips ----------------------------------------------------- */

#define PMIC	0x34

struct reg { uint8_t reg, value; };

static void pmic(const struct chip *c, const struct reg *known, unsigned n, unsigned dcdc2, unsigned first,
		 unsigned last)
{
	const uint8_t chip_id = 3;
	int unit = unit_of(c->name);
	const struct xfer *x;
	unsigned i, address, ok;
	uint8_t set[2] = { (uint8_t)dcdc2, 0x12 }, zero = 0;

	for (address = 8, ok = 0; address < 0x78; address++)
		ok += (quick(unit, address) == UDI_OK) == (address == PMIC);
	qt_check(ok == 0x70, "the PMIC answers at 0x34 and nothing elsewhere");
	x = transfer(unit, PMIC, &chip_id, 1, 1);
	qt_check(x->status == UDI_OK && x->data[1] == known[0].value, "its chip ID is 0x%02x", x->data[1]);
	x = transfer(unit, PMIC, &zero, 1, 0xff);
	for (i = ok = 0; i < n; i++)
		ok += x->data[1 + known[i].reg] == known[i].value;
	qt_check(x->status == UDI_OK && ok == n, "%u registers have their reset values", ok);
	for (i = ok = 0; i < 0xff; i++)
		ok += x->data[1 + i] == peek(c, PMIC, i);
	qt_check(ok == 0xff, "all 255 are the same without the driver");

	/* Another voltage, set by the driver. */
	x = transfer(unit, PMIC, set, 2, 0);
	qt_check(x->status == UDI_OK && peek(c, PMIC, dcdc2) == set[1], "DCDC2 set to code 0x%02x", peek(c, PMIC, dcdc2));
	/* And past it. */
	for (i = first, ok = 0; i <= last; i++) {
		poke(c, PMIC, dcdc2, i ^ (qt_fault("changed-voltage") && i == last));
		x = transfer(unit, PMIC, set, 1, 1);
		ok += x->status == UDI_OK && x->data[1] == i;
	}
	qt_check(ok == last - first + 1, "%u codes set without the driver are read", ok);
	qt_unbind("mv64xxx_i2c");
}

/* What the models hold after a reset: the chip ID, the DCDC2 voltage or the
 * power status, and the setup of VBUS, power off and the ADCs. */
static void axp209(void)
{
	static const struct reg known[] = { { 0x03, 0x01 }, { 0x23, 0x16 }, { 0x30, 0x60 }, { 0x32, 0x46 }, { 0x82, 0x83 },
					    { 0x84, 0x32 } };

	pmic(&a10, known, 6, 0x23, 0, 0x3f);
}

static void axp221(void)
{
	static const struct reg known[] = { { 0x03, 0x06 }, { 0x00, 0xc2 }, { 0x30, 0x60 }, { 0x32, 0x43 }, { 0x82, 0xe0 },
					    { 0x84, 0x32 } };

	pmic(&r40, known, 6, 0x22, 0, 0x3f);
}

/* ---- as on a chip ------------------------------------------------------------------ */

/*
 * The driver has another interrupt handler for QEMU, see its bind_step(). Here
 * it is led to believe that it is on a chip, which needs an interrupt that
 * counts edges: the model leaves the line high when it is masked. The writes to
 * the controller are those in QEMU's trace.
 */
static unsigned traced(const char *reg, uint8_t *values, unsigned max)
{
	char line[256], want[32], *at;
	FILE *f = fopen(qt_path("guest-errors.log"), "r");
	unsigned n = 0, value;

	if (!f)
		qt_fatal("there is no trace");
	snprintf(want, sizeof want, "write %s [", reg);
	while (fgets(line, sizeof line, f))
		if (strstr(line, "allwinner_i2c_write") && strstr(line, want) && (at = strstr(line, "<- ")) &&
		    sscanf(at + 3, "%x", &value) == 1 && n < max)
			values[n++] = (uint8_t)value;
	fclose(f);
	return n;
}

/* Read two registers of the PMIC, and compare what the driver writes. */
static void sequence(const uint8_t *control, const char *what)
{
	static const uint8_t data[3] = { PMIC << 1, 0x30, PMIC << 1 | 1 };
	static uint8_t before[2048], after[2048];
	unsigned n[2], k[2], i;
	int unit = unit_of("twi0");
	const struct xfer *x;

	n[0] = traced("CNTR", before, sizeof before);
	k[0] = traced("DATA", before, sizeof before);
	x = transfer(unit, PMIC, data + 1, 1, 2);
	qt_check(x->status == UDI_OK && x->data[1] == 0x60, "%s: two registers are read", what);
	qt_qemu_finish();
	k[1] = traced("DATA", after, sizeof after);
	qt_check(k[1] - k[0] == 3 && !memcmp(after + k[0], data, 3), "address, register number and address are sent");
	n[1] = traced("CNTR", after, sizeof after);
	qt_check(n[1] - n[0] == 15 && !memcmp(after + n[0], control, 15), "the control register is written %u times",
		 n[1] - n[0]);
	for (i = n[0]; i < n[1]; i++)
		if (i - n[0] >= 15 || after[i] != control[i - n[0]])
			qt_log("write %u is 0x%02x", i - n[0], after[i]);
}

/* The region's steps are the same in both, and each but the last is followed
 * by the handler: START, address, number, START, address, two bytes, STOP. */
#define STEPS(clear, h) { 0xe0 | (clear), 0x40 | (h), 0xc0 | (clear), 0x40 | (h), 0xc0 | (clear), 0x40 | (h), \
			  0xe0 | (clear), 0x40 | (h), 0xc0 | (clear), 0x40 | (h), 0xc4 | (clear), 0x44 | (h), \
			  0xc0 | (clear), 0x40 | (h), 0x50 | (clear) }

static void chip(unsigned clear)
{
	/* On a chip the handler must not clear INT_FLAG. In QEMU it does. */
	const uint8_t in_qemu[15] = STEPS(clear, clear), on_chip[15] = STEPS(clear, 8 ^ clear);

	sequence(in_qemu, "in QEMU");
	qt_unbind("mv64xxx_i2c");
	if (!qt_fault("not-a-chip"))
		qt_inject("twi0", 0, 0x20, 0x3a, 3);
	qt_rescan();
	qt_check(qt_bound("mv64xxx_i2c") == 1 && !qt_injections_left(),
		 "bound again, with line states that cannot be written");
	sequence(on_chip, "as on a chip");
	qt_unbind("mv64xxx_i2c");
}

static void chip_a10(void) { chip(0); }
static void chip_a31(void) { chip(8); }

static const struct qt_device
	a10_edge = { .name = "twi0", .compatible = { A10 }, .regs = { { .base = TWI0, .size = 0x400, .widths = 4 } },
		     .irqs = { QT_EDGE(7) } },
	r40_edge = { .name = "twi0", .compatible = { A31 }, .regs = { { .base = TWI0, .size = 0x400, .widths = 4 } },
		     .irqs = { QT_EDGE(7) } };

#define TRACE .args = QT_LIST("-trace", "allwinner_i2c_write"), .guest_errors = "the trace of register writes"
#define ROM_ARGS "-drive", "if=none,id=rom,format=raw,file={dir}/rom.img", \
		 "-device", "at24c-eeprom,bus=i2c,address=0x50,rom-size=4096,drive=rom"
const struct qt_case qt_cases[] = {
	/* On this board bus=i2c is the one of r_twi. */
	{ .name = "eeprom-h3", .board = &orangepi_pc, .devices = QT_DEVICES(&h3_twi0, &h3_twi1, &h3_twi2, &h3_r_twi),
	  .prepare = prepare_rom, .run = eeprom_h3,
	  .args = QT_LIST(ROM_ARGS, "-device", "tmp105,bus=i2c,address=0x48,id=sensor",
			  "-device", "max7310,bus=i2c,address=0x20") },
	{ .name = "eeprom-a10", .board = &a10_board, .devices = QT_DEVICES(&a10_twi0), .prepare = prepare_rom,
	  .run = eeprom_a10, .args = QT_LIST(ROM_ARGS) },
	{ .name = "eeprom-r40", .board = &r40_board, .devices = QT_DEVICES(&r40_twi0), .prepare = prepare_rom,
	  .run = eeprom_r40, .args = QT_LIST(ROM_ARGS) },
	{ .name = "errors-h3", .board = &orangepi_pc, .devices = QT_DEVICES(&h3_r_twi), .prepare = prepare_rom,
	  .run = errors_h3, .args = QT_LIST(ROM_ARGS) },
	{ .name = "errors-a10", .board = &a10_board, .devices = QT_DEVICES(&a10_twi0), .prepare = prepare_rom,
	  .run = errors_a10, .args = QT_LIST(ROM_ARGS) },
	{ .name = "axp209", .board = &a10_board, .devices = QT_DEVICES(&a10_twi0), .run = axp209 },
	{ .name = "axp221", .board = &r40_board, .devices = QT_DEVICES(&r40_twi0), .run = axp221 },
	{ .name = "chip-a10", .board = &a10_board, .devices = QT_DEVICES(&a10_edge), .run = chip_a10, TRACE },
	{ .name = "chip-a31", .board = &r40_board, .devices = QT_DEVICES(&r40_edge), .run = chip_a31, TRACE },
	{0}
};
