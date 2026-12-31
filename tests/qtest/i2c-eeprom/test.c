/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_at24 and udi_i2cbus above udi_mv64xxx_i2c, against QEMU's AT24C EEPROMs
 * on three Allwinner boards. The content of an EEPROM is a file, but QEMU
 * wants no files below 512 bytes. The test fills and reads the smaller ones
 * with an I2C master of its own.
 *
 * QEMU's model has one I2C address and no pages. A chip with several addresses
 * is therefore several models here, and the pages are checked on the bus.
 */
#include <stdio.h>
#include <string.h>
#include <udi.h>
#include "../common/i2c/i2c_gio.h"
#include "boards/cubieboard.h"
#include "boards/orangepi-pc.h"
#include "checks/sunxi_i2c.h"
#include "mk_gio.h"

static const struct qt_board r40_board = {
	.name = "bpim2u", .qemu = "arm", .machine = "bpim2u",
	.ram_base = 0x40000000, .ram_size = 1024 << 20,
	.intercept = { .path = "/machine/soc/gic" },
};

/* ---- the chips and their content --------------------------------------------- */

struct chip {
	unsigned address, size, block;
	uint8_t *data;		/* what it should contain */
	int unit;
};
#define CHIPS_MAX 4
static struct chip chips[CHIPS_MAX + 1];
static uint8_t memory[0x80000];

static const char *file_of(const struct chip *c, unsigned at)
{
	static char name[16];

	snprintf(name, sizeof name, "%02x.img", c->address + at / c->block);
	return name;
}

static void add_chip(unsigned address, unsigned size, unsigned block)
{
	struct chip *c = chips;
	uint8_t *data = memory;
	unsigned at;

	while (c->size)
		data += c++->size;
	*c = (struct chip){ .address = address, .size = size, .block = block, .data = data, .unit = -1 };
	qt_pattern(data, size, address);
	data[size - 3] ^= qt_fault("changed-image");
	for (at = 0; at < size && block >= 512; at += block)
		qt_save(file_of(c, at), data + at, block);
	data[size - 3] ^= qt_fault("changed-image");
}

static void fill_small_chips(void)
{
	struct chip *c;
	unsigned at;

	for (c = chips; c->size; c++) {
		c->data[c->size - 3] ^= qt_fault("changed-image");
		for (at = 0; at < c->size && c->block < 512; at += c->block)
			twi_own_write(c->address + at / c->block, 0, c->data + at, c->block);
		c->data[c->size - 3] ^= qt_fault("changed-image");
	}
}

static bool matches(const struct chip *c)
{
	static uint8_t image[0x10000];
	unsigned at, ok = 0;

	qt_qemu_finish();
	for (at = 0; at < c->size; at += c->block) {
		if (c->block < 512)
			twi_own_read(c->address + at / c->block, 0, image, c->block);
		else
			qt_load(file_of(c, at), 0, image, c->block);
		ok += !memcmp(image, c->data + at, c->block);
	}
	return ok == c->size / c->block;
}

static struct chip *chip_at(unsigned address)
{
	struct chip *c;

	for (c = chips; c->size; c++)
		if (c->address == address)
			return c;
	qt_fatal("the test has no chip at 0x%x", address);
}

/* The client numbers its units as they were bound. In a case the sizes differ. */
static int unit_of(unsigned size)
{
	int unit = MK_GIO_UNITS;

	while (unit-- > 0 && mk_gio_size(unit) != size)
		;
	return unit;
}

static void find_units(void)
{
	struct chip *c;

	for (c = chips; c->size; c++)
		c->unit = unit_of(c->size);
}

/* ---- requests ------------------------------------------------------------------ */

static uint8_t buffer[8192];

static unsigned request(const struct chip *c, unsigned op, unsigned long at, unsigned long size)
{
	return mk_gio(c->unit, op, at, buffer, size, 60000);
}

static bool reads(const struct chip *c, unsigned at, unsigned size)
{
	memset(buffer, 0xee, size + 8);
	return request(c, UDI_GIO_OP_READ, at, size) == UDI_OK && !memcmp(buffer, c->data + at, size) &&
	       buffer[size] == 0xee;
}

static bool writes(struct chip *c, unsigned at, unsigned size, unsigned seed)
{
	qt_pattern(buffer, size, seed);
	memcpy(c->data + at, buffer, size);
	buffer[size / 2] ^= (uint8_t)(qt_fault("changed-write") << 4);
	return request(c, UDI_GIO_OP_WRITE, at, size) == UDI_OK;
}

/* The bus moves without time passing, and the host takes too many interrupts at
 * one instant for a storm. So this lets time pass now and then. A large EEPROM
 * is only read in part: at each end of each address, and in between. */
static bool reads_all(const struct chip *c)
{
	unsigned step = c->size > 16384 ? 16384 : 2048, at, size, ok = 1;

	for (at = 0; at < c->size; at += step) {
		size = c->size - at < 2048 ? c->size - at : 2048;
		ok &= reads(c, at, size) && (step == 2048 || reads(c, at + step - 100, 100));
		qt_run(10);
	}
	return ok;
}

/* ---- every size ------------------------------------------------------------------- */

static void exercise(struct chip *c)
{
	unsigned near = c->block < c->size ? c->block : c->size / 2, i;
	const struct { unsigned at, size; } parts[] = {
		{ 0, 1 }, { c->size - 1, 1 }, { near - 3, 7 }, { near - 50, 111 },
		{ 5, c->size < 4096 ? c->size - 9 : 4087 },
	}, changes[] = {
		{ 0, 1 }, { c->size - 1, 1 }, { near - 5, 11 }, { 17, 45 }, { near - 40, c->size < 2048 ? 99 : 1500 },
	};

	qt_log("%u bytes at 0x%02x, %u address%s", c->size, c->address, c->size / c->block,
	       c->size > c->block ? "es" : "");
	if (!qt_check(c->unit >= 0, "bound, with the right size"))
		return;
	qt_check(reads_all(c), "its content is right");
	for (i = 0; i < 5; i++)
		qt_check(reads(c, parts[i].at, parts[i].size), "read %u bytes at 0x%x", parts[i].size, parts[i].at);
	for (i = 0; i < 5; i++)
		qt_check(writes(c, changes[i].at, changes[i].size, 40 + i) && matches(c),
			 "write %u bytes at 0x%x, and nothing else", changes[i].size, changes[i].at);
	qt_check(reads_all(c), "read everything back");
}

static void all_at_once(void)
{
	static uint8_t data[CHIPS_MAX][MK_GIO_SLOTS][64];
	unsigned status, served = 0, refused = 0, wrong = 0;
	unsigned long size;
	struct chip *c;
	int k;

	for (k = 0; k < MK_GIO_SLOTS; k++)
		for (c = chips; c->size; c++)
			if (mk_gio_start(c->unit, k, UDI_GIO_OP_READ, 5 * (unsigned)k, data[c - chips][k], 64))
				qt_fatal("a request is not taken");
	for (c = chips; c->size; c++)
		for (k = 0; k < MK_GIO_SLOTS; k++) {
			if (!QT_WAIT(mk_gio_done(c->unit, k, &status, &size), 2000))
				qt_fatal("a request is not completed");
			if (status == UDI_STAT_BUSY)
				refused++;
			else if (status == UDI_OK && size == 64 && !memcmp(data[c - chips][k], c->data + 5 * k, 64))
				served++;
			else
				wrong++;
		}
	/* Each driver has one at work and eight waiting. */
	qt_check(!wrong && served >= 9 * (unsigned)(c - chips) && served + refused == MK_GIO_SLOTS * (unsigned)(c - chips),
		 "of %u requests at once to all, %u are served and %u refused",
		 MK_GIO_SLOTS * (unsigned)(c - chips), served, refused);
}

static void sizes(void)
{
	unsigned long before = qt_interrupts("twi");
	unsigned n = 0;
	struct chip *c;

	while (chips[n].size)
		n++;
	qt_check(qt_bound("i2cbus") == 1 && qt_bound("at24") == n, "%u EEPROMs are bound", qt_bound("at24"));
	find_units();
	fill_small_chips();
	for (c = chips; c->size; c++)
		exercise(c);
	all_at_once();
	qt_check(qt_interrupts("twi") > before, "%lu interrupts", qt_interrupts("twi") - before);
	qt_unbind("mv64xxx_i2c");
	for (c = chips; c->size; c++)
		qt_check(matches(c), "0x%02x is right after the unbind", c->address);
}

static const struct qt_device sizes_h3 = TWI(TWI_H3, 44, A31_I2C,
	I2C_SLAVE(0, "atmel,24c02@50"), I2C_SLAVE(1, "atmel,24c32@51"),
	I2C_SLAVE(2, "atmel,24c512@52"), I2C_SLAVE(3, "atmel,24c01@57")),
	sizes_a10 = TWI(TWI_A10, 7, A10_I2C,
		I2C_SLAVE(0, "atmel,24c1024@50"), I2C_SLAVE(1, "atmel,24c04@52"),
	I2C_SLAVE(2, "atmel,24c64@56"), I2C_SLAVE(3, "atmel,24c128@57")),
	sizes_r40 = TWI(TWI_A10, 7, A31_I2C,
		I2C_SLAVE(0, "atmel,24c2048@50"), I2C_SLAVE(1, "atmel,24c08@54"),
	I2C_SLAVE(2, "atmel,24c256@58")),
	sizes_24c16 = TWI(TWI_H3, 44, A31_I2C,
		I2C_SLAVE(0, "atmel,24c16@50"));

static void files_h3(void)
{
	add_chip(0x50, 256, 256);
	add_chip(0x51, 4096, 4096);
	add_chip(0x52, 65536, 65536);
	add_chip(0x57, 128, 128);
}

static void files_a10(void)
{
	add_chip(0x50, 131072, 65536);
	add_chip(0x52, 512, 256);
	add_chip(0x56, 8192, 8192);
	add_chip(0x57, 16384, 16384);
}

static void files_r40(void)
{
	add_chip(0x50, 262144, 65536);
	add_chip(0x54, 1024, 256);
	add_chip(0x58, 32768, 32768);
}

static void files_24c16(void) { add_chip(0x50, 2048, 256); }

/* ---- the bytes on the bus -------------------------------------------------------------- */

/* A write goes out page by page, and each page is read back: address and
 * pointer, then the address again with the read bit. */
static void pages_of(struct chip *c, unsigned page, unsigned at, unsigned size)
{
	static uint8_t want[8192], got[65536];
	unsigned pointer = c->block > 256 ? 2 : 1, end = at + size, first = at, n = 0, k, step, twice, before;

	if (qt_fault("other-page"))
		page *= 2;
	before = twi_sent(got, sizeof got);
	qt_check(writes(c, at, size, at), "write %u bytes at 0x%x", size, at);
	for (; at < end; at += step) {
		uint8_t address = (uint8_t)((c->address + at / c->block) << 1);

		step = page - at % page;
		if (step > end - at)
			step = end - at;
		for (twice = 0; twice < 2; twice++) {
			want[n++] = address;
			if (pointer == 2)
				want[n++] = (uint8_t)(at % c->block >> 8);
			want[n++] = (uint8_t)at;
			for (k = 0; k < step && !twice; k++)
				want[n++] = c->data[at + k];
		}
		want[n++] = address | 1;
	}
	k = twi_sent(got, sizeof got) - before;
	qt_check(k == n && !memcmp(got + before, want, n), "0x%x to 0x%x go out in pages of %u: %u bytes on the bus", first,
		 end - 1, page, k);
	qt_check(matches(c), "and into the EEPROM");
}

static void pages(void)
{
	find_units();
	fill_small_chips();
	pages_of(chip_at(0x50), 8, 3, 30);		/* 24C02 */
	pages_of(chip_at(0x52), 16, 0xf5, 40);		/* 24C04, both addresses */
	pages_of(chip_at(0x54), 32, 0x3f0, 100);	/* 24C32 */
	pages_of(chip_at(0x56), 128, 0xff7f, 129);	/* 24C512, to the end */
}

static const struct qt_device pages_h3 = TWI(TWI_H3, 44, A31_I2C,
	I2C_SLAVE(0, "atmel,24c02@50"), I2C_SLAVE(1, "atmel,24c04@52"),
	I2C_SLAVE(2, "atmel,24c32@54"), I2C_SLAVE(3, "atmel,24c512@56"));

static void files_pages(void)
{
	add_chip(0x50, 256, 256);
	add_chip(0x52, 512, 256);
	add_chip(0x54, 4096, 4096);
	add_chip(0x56, 65536, 65536);
}

/* ---- errors --------------------------------------------------------------------------------- */

#define EXPANDER 0x20

static unsigned long ms_since(uint64_t start) { return (unsigned long)((qt_now() - start) / 1000000); }

static void errors(void)
{
	struct chip *good = chip_at(0x50), *locked = chip_at(0x51), *kept = chip_at(0x52);
	uint8_t old[64];
	const struct chip refusing = { .unit = unit_of(128) };
	unsigned status, i;
	uint64_t since;

	find_units();
	fill_small_chips();
	/* Described are also an address that nobody has, a 24C16 of which half
	 * is missing, and one at an address that no 24C16 can have. */
	qt_check(qt_bound("at24") == 4 && good->unit >= 0 && locked->unit >= 0 && kept->unit >= 0 && refusing.unit >= 0,
		 "four of seven EEPROMs are bound");

	/* QEMU's model takes the data and forgets it, like a chip whose write
	 * protect pin is high. */
	memcpy(old, locked->data + 0x40, sizeof old);
	memset(buffer, 0x5a, 64);
	status = request(locked, UDI_GIO_OP_WRITE, 0x40, 64);
	qt_check(status == UDI_STAT_DATA_ERROR, "a write to a protected EEPROM fails with status %u", status);
	qt_check(reads_all(locked) && !memcmp(old, locked->data + 0x40, 64) && matches(locked),
		 "it still has the old data");
	status = request(kept, UDI_GIO_OP_WRITE, 0x40, 64);
	qt_check(status == UDI_STAT_NOT_SUPPORTED && matches(kept) && reads_all(kept),
		 "one that the board wants left alone is only read (status %u)", status);

	qt_check(request(good, UDI_GIO_OP_READ, good->size, 1) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(good, UDI_GIO_OP_READ, good->size - 10, 11) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(good, UDI_GIO_OP_WRITE, good->size - 10, 11) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(good, UDI_GIO_OP_READ, 1ul << 32, 1) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(good, UDI_GIO_OP_READ, 0xffffffff, 2) == UDI_STAT_NOT_UNDERSTOOD, "nothing behind the end");
	qt_check(request(good, I2C_GIO_OP_XFER, 0, 1) == UDI_STAT_NOT_SUPPORTED, "another operation is refused");
	qt_check(request(good, UDI_GIO_OP_READ, good->size, 0) == UDI_OK, "nothing is nothing, even at the end");
	qt_check(matches(good) && reads_all(good), "the EEPROM is as before");

	/* This one is an I/O expander. It has no such register, and refuses
	 * the byte for it. So does an EEPROM in its write cycle, for a while. */
	since = qt_now();
	status = request(&refusing, UDI_GIO_OP_WRITE, 0x55, 1);
	qt_check(status == UDI_STAT_NOT_RESPONDING && ms_since(since) >= 25 && ms_since(since) <= 60,
		 "a chip that refuses a byte is given up after %lu ms (status %u)", ms_since(since), status);
	/* The model of the EEPROM never refuses one, but a lost arbitration is
	 * treated alike. The transfer is tried three times at once, and that
	 * again six times, and then it works. */
	for (i = 0; i < 2; i++) {
		qt_inject("twi", 0, TWI_STAT, TWI_LOST, 18);
		since = qt_now();
		qt_check((i ? writes(good, 0x20, 8, 77) : reads(good, 0x20, 8)) && !qt_injections_left() &&
			 ms_since(since) >= 6 && ms_since(since) <= 12, "a %s is repeated for %lu ms",
			 i ? "write" : "read", ms_since(since));
	}
	qt_check(matches(good), "and is in the EEPROM");
	qt_inject("twi", 0, TWI_STAT, TWI_LOST, 1000);
	since = qt_now();
	status = request(good, UDI_GIO_OP_READ, 0, 8);
	qt_check(status == UDI_STAT_ABORTED && ms_since(since) >= 25 && ms_since(since) <= 60,
		 "but not for ever: status %u after %lu ms", status, ms_since(since));
	qt_inject("twi", 0, TWI_STAT, 0, 0);
	qt_check(reads_all(good), "the next read is good");
	qt_inject("twi", 0, TWI_STAT, 0, 1);
	qt_check(request(good, UDI_GIO_OP_READ, 0, 8) == UDI_STAT_HW_PROBLEM, "a bus error is reported");
	qt_check(reads_all(good), "the next read is good");
}

static const struct qt_device errors_h3 = TWI(TWI_H3, 44, A31_I2C,
	I2C_SLAVE(0, "atmel,24c02@50"), I2C_SLAVE(1, "atmel,24c32@51"),
	I2C_SLAVE(2, "atmel,24c64@52,ro"),
	I2C_SLAVE(3, "atmel,24c32@53"), I2C_SLAVE(4, "atmel,24c16@60"),
	I2C_SLAVE(5, "atmel,24c16@54"), I2C_SLAVE(6, "atmel,24c01@56"));

static void files_errors(void)
{
	add_chip(0x50, 256, 256);
	add_chip(0x51, 4096, 4096);
	add_chip(0x52, 8192, 8192);
}

/* ---- the bus driver ---------------------------------------------------------------------------- */

static unsigned long raw_size;
static unsigned raw(int unit, unsigned long address, unsigned out, uint8_t *data, unsigned size)
{
	unsigned status;

	if (mk_gio_start(unit, 0, I2C_GIO_OP_XFER, (unsigned long)out << 32 | address, data, size))
		qt_fatal("a request is not taken");
	if (!QT_WAIT(mk_gio_done(unit, 0, &status, &raw_size), 2000))
		qt_fatal("a request is not completed");
	return status;
}

/*
 * One EEPROM has its driver. The expander and the sensor have none, so the
 * test is their driver. Of the seven that are described, two have an address
 * that others have already, one has none and one a reserved one.
 */
static void bus(void)
{
	struct chip *c = chip_at(0x50);
	uint8_t data[64] = { 0 }, more[12][8];
	unsigned status, i, ok = 0;
	int unit, expander = -1, sensor = -1;

	find_units();
	qt_check(qt_bound("i2cbus") == 1 && qt_bound("at24") == 1 && mk_gio_units() == 3,
		 "of seven devices %d are usable", mk_gio_units());
	/* The expander's polarity register keeps a byte, the sensor's
	 * configuration only some of its bits. */
	for (unit = 0; unit < 3; unit++) {
		if (unit == c->unit)
			continue;
		if (raw(unit, EXPANDER, 1, memcpy(data, "\x02", 2), 2) == UDI_OK)
			expander = unit;
		else
			sensor = unit;
	}
	if (!qt_check(expander >= 0 && sensor >= 0, "each may use its own address only"))
		return;
	qt_check(raw(expander, EXPANDER, 2, memcpy(data, "\x02\xa5", 2), 2) == UDI_OK &&
		 raw(expander, EXPANDER, 1, memcpy(data, "\x02\x00", 2), 2) == UDI_OK && data[1] == 0xa5,
		 "the expander keeps a byte");
	qt_qmp("{\"execute\": \"qom-set\", \"arguments\": {\"path\": \"/machine/peripheral/sensor\", "
	       "\"property\": \"temperature\", \"value\": 25500}}");
	qt_check(raw(sensor, 0x48, 1, memcpy(data, "\0\0\0", 3), 3) == UDI_OK && data[1] == 0x19 && data[2] == 0x80,
		 "the sensor says 25.5 degrees");
	status = raw(expander, 0x50, 1, data, 2);
	qt_check(status == UDI_STAT_NOT_UNDERSTOOD && raw(expander, 0x48, 1, data, 2) == UDI_STAT_NOT_UNDERSTOOD,
		 "the addresses of the others are refused (status %u)", status);
	/* Behind the EEPROM's address, where another block could be. */
	qt_check(raw(expander, 0x21, 1, data, 2) == UDI_STAT_NOT_RESPONDING, "one that nobody has is tried");
	status = raw(expander, EXPANDER, 3, memcpy(data, "\x55\x01\x02", 3), 3);
	qt_check(status == UDI_STAT_NOT_RESPONDING, "a refused byte is reported (status %u)", status);
	qt_check(raw(expander, EXPANDER, 5, data, 4) == UDI_STAT_NOT_UNDERSTOOD &&
		 raw(expander, EXPANDER | 0x20000, 1, data, 2) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(expander, UDI_GIO_OP_READ, EXPANDER, data, 1, 1000) == UDI_STAT_NOT_SUPPORTED,
		 "wrong requests are refused");
	memset(data, 0, sizeof data);
	data[0] = (uint8_t)(0x140 >> 8);
	data[1] = (uint8_t)0x140;
	qt_check(reads_all(c), "the EEPROM is not disturbed");

	/* Requests to all three, more than one of them may have waiting. */
	for (i = 0; i < 12; i++) {
		memcpy(more[i], "\x02\x00", 2);
		mk_gio_start(expander, (int)i, I2C_GIO_OP_XFER, 1ul << 32 | EXPANDER, more[i], 2);
	}
	memset(buffer, 0, 4096);
	mk_gio_start(c->unit, 0, UDI_GIO_OP_READ, 0, buffer, 4096);
	mk_gio_start(sensor, 0, I2C_GIO_OP_XFER, 1ul << 32 | 0x48, memcpy(data, "\0\0\0", 3), 3);
	qt_check(QT_WAIT(mk_gio_done(sensor, 0, &status, NULL), 1000) && status == UDI_OK && data[1] == 0x19,
		 "the sensor is served");
	qt_check(QT_WAIT(mk_gio_done(c->unit, 0, &status, NULL), 1000) && status == UDI_OK && !memcmp(buffer, c->data, 4096),
		 "the EEPROM too");
	for (i = 0; i < 12; i++) {
		if (!QT_WAIT(mk_gio_done(expander, (int)i, &status, NULL), 1000))
			qt_fatal("a request is not completed");
		ok += status == UDI_OK ? more[i][1] == 0xa5 : status == UDI_STAT_BUSY ? 100 : 1000;
	}
	qt_check(ok % 100 >= 8 && ok % 100 + ok / 100 == 12 && ok < 1000,
		 "%u requests to the expander are served and %u refused", ok % 100, ok / 100);
}

static const struct qt_device bus_h3 = TWI(TWI_H3, 44, A31_I2C,
	I2C_SLAVE(0, "test,expander@20"),
	I2C_SLAVE(1, "atmel,24c32@50"), I2C_SLAVE(2, "test,taken@50"),
	I2C_SLAVE(3, "test,nowhere"),
	I2C_SLAVE(4, "test,sensor@48"), I2C_SLAVE(5, "test,reserved@78"),
	I2C_SLAVE(6, "test,taken@20"),
	/* not counted, there is a gap */
	I2C_SLAVE(8, "test,other@30"));

static void files_bus(void) { add_chip(0x50, 4096, 4096); }

/* A bus of which nothing is known, for another driver. */
static void unknown(void)
{
	qt_check(qt_bound("mv64xxx_i2c") == 1 && qt_bound("i2cbus") == 0 && mk_gio_units() == 0,
		 "a bus without a description is left alone");
}

static const struct qt_device unknown_h3 = TWI(TWI_H3, 44, A31_I2C,
	{0});

/* ---- unbind -------------------------------------------------------------------------------------- */

static void outstanding(const char *driver, bool waiting)
{
	static uint8_t data[2][3][256];
	struct chip *c;
	unsigned status, i, back = 0, k;
	uint64_t since;

	if (waiting)
		qt_inject("twi", 0, TWI_STAT, TWI_LOST, 1000);
	else
		qt_hold_interrupts(true);
	for (k = 0; k < 2; k++)
		for (i = 0; i < 3; i++)
			mk_gio_start(chips[k].unit, (int)i, UDI_GIO_OP_READ, 0, data[k][i], 256);
	qt_run(1200);
	for (k = 0; k < 2; k++)
		back += (unsigned)mk_gio_done(chips[k].unit, 0, &status, NULL);
	qt_check(!back, "six requests are outstanding");
	since = qt_now();
	qt_unbind_start(driver);
	qt_check(QT_WAIT(qt_unbound(), 500), "%s unbinds in %lu ms while %s", driver, ms_since(since),
		 waiting ? "the chips do not answer" : "nothing moves on the bus");
	for (k = 0; k < 2; k++)
		for (i = 0; i < 3; i++)
			back += mk_gio_done(chips[k].unit, (int)i, &status, NULL) && status == UDI_STAT_TERMINATED;
	qt_check(back == 6, "%u requests come back", back);
	qt_hold_interrupts(false);
	qt_inject("twi", 0, TWI_STAT, 0, 0);
	qt_rescan();
	find_units();
	for (c = chips; c->size; c++)
		qt_check(c->unit >= 0 && reads_all(c) && matches(c), "bound again, %u bytes are right", c->size);
}

static void unbind(void)
{
	find_units();
	fill_small_chips();
	outstanding("mv64xxx_i2c", false);
	outstanding("mv64xxx_i2c", true);
	outstanding("i2cbus", false);
	outstanding("at24", false);
	outstanding("at24", true);
	qt_unbind("mv64xxx_i2c");
}

static const struct qt_device unbind_h3 = TWI(TWI_H3, 44, A31_I2C,
	I2C_SLAVE(0, "atmel,24c02@50"), I2C_SLAVE(1, "atmel,24c32@51"));

static void files_unbind(void)
{
	add_chip(0x50, 256, 256);
	add_chip(0x51, 4096, 4096);
}

/* ---- cases ------------------------------------------------------------------------------------------- */

#define SMALL(address, size) "-device", "at24c-eeprom,bus=i2c,address=0x" #address ",rom-size=" #size
#define ROM(address, size, ...) \
	"-drive", "if=none,id=r" #address ",format=raw,file={dir}/" #address ".img", \
	"-device", "at24c-eeprom,bus=i2c,address=0x" #address ",rom-size=" #size ",drive=r" #address __VA_ARGS__

/* This one is read by .prepare as well, so that a fault can change it. */
static const char *errors_args[] = {
	SMALL(50, 256), ROM(51, 4096, ",writable=off"), ROM(52, 8192),
	SMALL(60, 256), SMALL(61, 256), "-device", "max7310,bus=i2c,address=0x56",
	NULL
};

static void prepare_errors(void)
{
	files_errors();
	if (qt_fault("unprotected"))
		errors_args[5] = "at24c-eeprom,bus=i2c,address=0x51,rom-size=4096,drive=r51";
}

const struct qt_case qt_cases[] = {
	{ .name = "sizes-h3", .board = &orangepi_pc, .devices = QT_DEVICES(&sizes_h3), .prepare = files_h3, .run = sizes,
	  .args = QT_LIST(SMALL(50, 256), ROM(51, 4096), ROM(52, 65536), SMALL(57, 128)) },
	{ .name = "sizes-a10", .board = &cubieboard, .devices = QT_DEVICES(&sizes_a10), .prepare = files_a10, .run = sizes,
	  .args = QT_LIST(ROM(50, 65536), ROM(51, 65536), SMALL(52, 256), SMALL(53, 256), ROM(56, 8192), ROM(57, 16384)) },
	{ .name = "sizes-r40", .board = &r40_board, .devices = QT_DEVICES(&sizes_r40), .prepare = files_r40, .run = sizes,
	  .args = QT_LIST(ROM(50, 65536), ROM(51, 65536), ROM(52, 65536), ROM(53, 65536), SMALL(54, 256), SMALL(55, 256),
			  SMALL(56, 256), SMALL(57, 256), ROM(58, 32768)) },
	{ .name = "sizes-24c16", .board = &orangepi_pc, .devices = QT_DEVICES(&sizes_24c16), .prepare = files_24c16,
	  .run = sizes, .args = QT_LIST(SMALL(50, 256), SMALL(51, 256), SMALL(52, 256), SMALL(53, 256), SMALL(54, 256),
					 SMALL(55, 256), SMALL(56, 256), SMALL(57, 256)) },
	{ .name = "pages", .board = &orangepi_pc, .devices = QT_DEVICES(&pages_h3), .prepare = files_pages, .run = pages,
	  .args = QT_LIST(TWI_TRACE, SMALL(50, 256), SMALL(52, 256), SMALL(53, 256), ROM(54, 4096),
			  ROM(56, 65536)), TWI_TRACED },
	{ .name = "errors", .board = &orangepi_pc, .devices = QT_DEVICES(&errors_h3), .prepare = prepare_errors,
	  .run = errors, .args = errors_args },
	{ .name = "bus", .board = &orangepi_pc, .devices = QT_DEVICES(&bus_h3), .prepare = files_bus, .run = bus,
	  .args = QT_LIST(ROM(50, 4096), "-device", "tmp105,bus=i2c,address=0x48,id=sensor",
			  "-device", "max7310,bus=i2c,address=0x20") },
	{ .name = "unknown", .board = &orangepi_pc, .devices = QT_DEVICES(&unknown_h3), .run = unknown },
	{ .name = "unbind", .board = &orangepi_pc, .devices = QT_DEVICES(&unbind_h3), .prepare = files_unbind,
	  .run = unbind, .args = QT_LIST(SMALL(50, 256), ROM(51, 4096)) },
	{0}
};
