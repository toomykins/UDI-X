/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_versatile_i2c on three boards, with the slaves that they have, an EEPROM
 * whose content is a file, and an I/O expander that refuses bytes.
 */
#include <udi.h>
#include "checks/i2c.h"
#include "checks/versatile_i2c.h"

#define ROM		0x57
#define EXPANDER	0x20
#define NOBODY		0x31
#define ROM_SIZE	4096u
#define BOTH		(WIRE_SCL | WIRE_SDA)

/* Blocks for counted reads, with the count first. */
#define BLOCK_5		0x200
#define BLOCK_32	0x240
#define BLOCK_0		0x280
#define BLOCK_33	0x2c0
#define ZEROES		0x300

static uint8_t rom[ROM_SIZE];

static void prepare(void)
{
	qt_pattern(rom, ROM_SIZE, 9);
	rom[BLOCK_5] = 5;
	rom[BLOCK_32] = 32;
	rom[BLOCK_0] = 0;
	rom[BLOCK_33] = 33;
	memset(rom + ZEROES, 0, 16);
	rom[0x123] ^= qt_fault("changed-image");
	qt_save("rom.img", rom, ROM_SIZE);
	rom[0x123] ^= qt_fault("changed-image");
}

static struct i2c_xfer *rom_read(unsigned at, unsigned size, unsigned long flags)
{
	uint8_t reg[2] = { (uint8_t)(at >> 8), (uint8_t)at };

	return i2c_transfer(0, ROM | flags, reg, 2, size);
}

static bool reads(unsigned at, unsigned size)
{
	const struct i2c_xfer *x = rom_read(at, size, 0);

	return x->status == UDI_OK && x->size == 2 + size && !memcmp(x->data + 2, rom + at, size);
}

static bool idle(void)
{
	return wires() == BOTH;
}

static bool bound(void)
{
	return qt_check(qt_bound("versatile_i2c") == 1 && mk_gio_units() == 1 && mk_gio_size(0) == I2C_MAX && idle(),
			"the driver and its client are bound");
}

/* ---- transfers --------------------------------------------------------------- */

static void data(void)
{
	static uint8_t own[16], page[2 + 16];
	uint64_t began;
	double us;
	unsigned i;

	qt_check(reads(0x100, 200) && idle(), "200 bytes are those of the file");
	began = qt_now();
	qt_check(reads(0, I2C_MAX - 2), "the longest transfer");
	/* and three bytes for addresses and nine clocks for START and STOP */
	us = (double)(qt_now() - began) / 1000 / ((I2C_MAX + 2) * 9);
	qt_check(us >= 10 && us < 12, "with %.2f us for each clock", us);

	page[0] = 0x04;
	qt_pattern(page + 2, 16, 77);
	qt_check(i2c_transfer(0, ROM, page, 18, 0)->status == UDI_OK, "a write of 16 bytes");
	memcpy(rom + 0x400, page + 2, 16);
	wire_read(ROM, 0x400, 2, own, 16);
	qt_check(!memcmp(own, page + 2, 16) && reads(0x3f0, 48), "is in the EEPROM, for the test's own master too");
	qt_check(i2c_transfer(0, ROM, "\x04\x00", 2, 0)->status == UDI_OK &&
		 i2c_transfer(0, ROM, NULL, 0, 16)->status == UDI_OK &&
		 !memcmp(i2c_transfer(0, ROM, NULL, 0, 16)->data, rom + 0x410, 16), "transfers that only write or read");
	qt_check(i2c_transfer(0, ROM, NULL, 0, 0)->status == UDI_OK &&
		 i2c_transfer(0, NOBODY, NULL, 0, 0)->status == UDI_STAT_NOT_RESPONDING, "an address alone");

	for (i = 5; i <= 32; i += 27) {
		const struct i2c_xfer *x = rom_read(i == 5 ? BLOCK_5 : BLOCK_32, 33, I2C_GIO_COUNTED);

		qt_check(x->status == UDI_OK && x->size == 3 + i && x->data[2] == i &&
			 !memcmp(x->data + 3, rom + (i == 5 ? BLOCK_5 : BLOCK_32) + 1, i) && idle(),
			 "the slave asks for %u bytes and gets them read", i);
	}
	qt_check(rom_read(BLOCK_0, 33, I2C_GIO_COUNTED)->status == UDI_STAT_DATA_ERROR && idle() &&
		 rom_read(BLOCK_33, 33, I2C_GIO_COUNTED)->status == UDI_STAT_DATA_ERROR && idle() && reads(0x500, 9),
		 "counts of 0 and 33 are errors, and the bus is free after them");
}

static void refusals(void)
{
	static uint8_t bytes[4];

	qt_check(i2c_transfer(0, NOBODY, "abc", 3, 5)->status == UDI_STAT_NOT_RESPONDING && idle(), "nobody at the address");
	qt_check(i2c_transfer(0, NOBODY, NULL, 0, 5)->status == UDI_STAT_NOT_RESPONDING && idle(), "nor for reading");
	qt_check(i2c_transfer(0, EXPANDER, "\x55\x01\x02", 3, 0)->status == UDI_STAT_NOT_RESPONDING && idle(),
		 "a refused byte");
	qt_check(i2c_transfer(0, 0x80 | ROM, NULL, 0, 1)->status == UDI_STAT_NOT_UNDERSTOOD &&
		 i2c_transfer(0, I2C_SLAVE_HOLD | ROM, NULL, 0, 1)->status == UDI_STAT_NOT_UNDERSTOOD &&
		 rom_read(BLOCK_5, 32, I2C_GIO_COUNTED)->status == UDI_STAT_NOT_UNDERSTOOD &&
		 i2c_transfer(0, ROM, NULL, 0, I2C_MAX + 1)->status == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, I2C_GIO_OP_XFER, 5ul << 32 | ROM, bytes, 4, 1000) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, UDI_GIO_OP_READ, ROM, bytes, 4, 1000) == UDI_STAT_NOT_SUPPORTED, "wrong requests");
	qt_check(reads(0x600, 30), "after all that it works");
}

/* ---- wires that somebody else pulls ---------------------------------------------- */

/* The driver reads the wires twice for a START and twice for each bit: until
 * SCL is high, and for the bit. */
#define READS(bits)	(2 + 2 * (bits))
#define SCL_LOW		WIRE_SDA
#define SDA_LOW		WIRE_SCL
#define IN_LIST		10		/* reads before the driver sleeps */

static bool stretch(unsigned bits, unsigned count, unsigned status, unsigned least_ms, unsigned most_ms)
{
	uint64_t began = qt_now();
	const struct i2c_xfer *x;
	unsigned ms;

	qt_inject("i2c", 0, 0, BOTH, bits ? READS(bits) : 0);
	qt_inject_also("i2c", 0, 0, SCL_LOW, count);
	x = rom_read(0x140, 4, 0);
	ms = (unsigned)((qt_now() - began) / 1000000);
	qt_log("status %u after %u ms, %u reads left", x->status, ms, qt_injections_left());
	return x->status == status && ms >= least_ms && ms <= most_ms && !qt_injections_left() &&
	       (status != UDI_OK || !memcmp(x->data + 2, rom + 0x140, 4));
}

static void stuck_slave(void)
{
	unsigned i;

	/* Stop in the middle of a byte of zeroes that the slave sends. */
	for (i = 0; i < 8; i += 7) {
		wire_start();
		wire_send(ROM << 1);
		wire_send(ZEROES >> 8);
		wire_send(ZEROES & 0xff);
		wire_start();
		wire_send(ROM << 1 | 1);
		wire_bits(0x1ff, i);
		if (qt_fault("no-stuck-slave"))
			wire_stop();
		wire(WIRE_SCL, true);
		qt_check(wires() == WIRE_SCL, "after %u bits the slave keeps SDA low", i);
		qt_check(reads(0x100, 20) && idle(), "the driver gets it back");
	}
}

static void wires_pulled(void)
{
	qt_check(stretch(3, 5, UDI_OK, 0, 2), "SCL is low for 25 us in the address");
	qt_check(stretch(3, IN_LIST + 20, UDI_OK, 20, 23), "for 20 ms");
	qt_check(stretch(0, IN_LIST * 21, UDI_OK, 20, 23), "for 20 ms before the START");
	qt_check(stretch(3, IN_LIST + 35, UDI_STAT_TIMEOUT, 35, 37) && idle(), "for ever");
	qt_check(stretch(0, IN_LIST * 36, UDI_STAT_TIMEOUT, 35, 39) && idle() && reads(0x100, 20), "for ever before the START");

	/* The address begins with a one. */
	qt_inject("i2c", 0, 0, BOTH, READS(0) + 1);
	qt_inject_also("i2c", 0, 0, SDA_LOW, 1);
	qt_check(rom_read(0x140, 4, 0)->status == UDI_STAT_ABORTED && !qt_injections_left() && idle(),
		 "another master wins the bus");
	qt_check(reads(0x100, 20), "and later it is free");

	stuck_slave();
	qt_inject("i2c", 0, 0, SDA_LOW, ~0u);
	qt_check(rom_read(0x140, 4, 0)->status == UDI_STAT_HW_PROBLEM, "SDA is low for ever");
	qt_inject("i2c", 0, 0, 0, 0);
	qt_check(idle() && reads(0x100, 20), "and not any more");
}

/* ---- queue and unbind -------------------------------------------------------------- */

static struct i2c_xfer many[MK_GIO_SLOTS];

/* The first transfer waits for SCL. */
static void ask(void)
{
	unsigned i;

	qt_inject("i2c", 0, 0, BOTH, READS(3));
	qt_inject_also("i2c", 0, 0, SCL_LOW, IN_LIST + 20);
	for (i = 0; i < MK_GIO_SLOTS; i++) {
		many[i].data[0] = (uint8_t)i;
		many[i].data[1] = 0;
		i2c_start(0, (int)i, ROM, 2, &many[i], 2 + 40);
	}
	qt_run(2000);
}

static void queue(void)
{
	unsigned i, good = 0, busy = 0;

	ask();
	for (i = 0; i < MK_GIO_SLOTS; i++) {
		i2c_finish(0, (int)i, &many[i]);
		busy += many[i].status == UDI_STAT_BUSY;
		good += many[i].status == UDI_OK && !memcmp(many[i].data + 2, rom + 0x100 * i, 40);
	}
	qt_check(good >= I2C_GIO_QUEUE && good + busy == MK_GIO_SLOTS, "12 requests at once: %u served, %u refused",
		 good, busy);
}

static void unbind(void)
{
	unsigned i, terminated = 0, busy = 0;

	ask();
	qt_unbind_start("versatile_i2c");
	qt_run(2000);
	qt_check(!qt_unbound(), "the unbind waits for the transfer");
	qt_check(QT_WAIT(qt_unbound(), 500) && idle(), "and is done after it");
	for (i = 0; i < MK_GIO_SLOTS; i++)
		if (mk_gio_done(0, (int)i, &many[i].status, NULL)) {
			terminated += many[i].status == UDI_STAT_TERMINATED;
			busy += many[i].status == UDI_STAT_BUSY;
		}
	qt_check(terminated + busy == MK_GIO_SLOTS && terminated >= I2C_GIO_QUEUE,
		 "%u requests came back as terminated, %u as busy", terminated, busy);
	qt_rescan();
	qt_check(bound() && reads(0x100, 200), "bound again, it works");
}

static void vexpress(void)
{
	uint8_t edid[128];

	if (!bound())
		return;
	qt_check(i2c_transfer(0, 0x39, "\x1b", 1, 1)->data[1] == 0xb0, "the board's HDMI transmitter has its number");
	wire_read(0x50, 0, 1, edid, 128);
	qt_check(!memcmp(i2c_transfer(0, 0x50, "\x00", 1, 128)->data + 1, edid, 128) &&
		 !memcmp(edid, "\x00\xff\xff\xff\xff\xff\xff\x00", 8), "and its display an EDID");
	data();
	refusals();
	wires_pulled();
	queue();
	unbind();
}

/* ---- the clock chip of the older boards --------------------------------------------- */

static bool clock_is(const uint8_t *r, unsigned seconds)
{
	/* Thursday. The model counts Sunday as 1. */
	return r[0] == (seconds / 10 << 4 | seconds % 10) && r[1] == 0x59 && (r[2] & 0x3f) == 0x23 && r[3] == 5 &&
	       r[4] == 0x31 && (r[5] & 0x1f) == 0x12 && r[6] == 0x26;
}

static void versatile(void)
{
	static uint8_t own[8], text[1 + 40];
	const struct i2c_xfer *x;
	unsigned now;

	if (!bound())
		return;
	if (qt_fault("other-date")) {
		wire_start();
		wire_send(0x68 << 1);
		wire_send(4);
		wire_send(0x30);
		wire_stop();
	}
	x = i2c_transfer(0, 0x68, "\x00", 1, 7);
	now = (unsigned)(qt_now() / 1000000000);
	qt_check(x->status == UDI_OK && clock_is(x->data + 1, 10 + now), "20%02x-%02x-%02x %02x:%02x:%02x", x->data[7],
		 x->data[6], x->data[5], x->data[3], x->data[2], x->data[1]);
	qt_run(7000000);
	x = i2c_transfer(0, 0x68, "\x00", 1, 7);
	qt_check(clock_is(x->data + 1, 17 + now), "seven seconds later :%02x", x->data[1]);

	text[0] = 8;
	qt_pattern(text + 1, 40, 3);
	qt_check(i2c_transfer(0, 0x68, text, 41, 0)->status == UDI_OK, "40 bytes to its memory");
	wire_read(0x68, 16, 1, own, 8);
	qt_check(!memcmp(own, text + 9, 8) && !memcmp(i2c_transfer(0, 0x68, "\x08", 1, 40)->data + 1, text + 1, 40),
		 "and back");
	qt_check(i2c_transfer(0, 0x50, "\x00", 1, 1)->status == UDI_STAT_NOT_RESPONDING && idle(), "nobody at another address");
}

/* ---- descriptions and hardware that the driver must refuse --------------------------- */

static struct qt_device odd = QT_VERSATILE_I2C(VEXPRESS_I2C, {0});

static bool refused(void)
{
	qt_rescan();
	qt_run(10000);
	return qt_bound("versatile_i2c") == 0 && mk_gio_units() == 0;
}

static void probe(void)
{
	bound();
	odd.regs[0].size = 4;
	qt_check(refused(), "too few registers");
	odd.regs[0].size = 0x1000;
	qt_inject("i2c", 0, 0, 0xffffffff, ~0u);
	qt_check(refused(), "nothing at this address");
	qt_inject("i2c", 0, 0, 0, ~0u);
	qt_check(refused(), "a clock line that stays low");
	qt_inject("i2c", 0, 0, 0, 0);
	/* A slave may do that for a while. */
	qt_inject("i2c", 0, 0, 0, 1);
	qt_rescan();
	bound();
}

static const struct qt_device vexpress_i2c = QT_VERSATILE_I2C(VEXPRESS_I2C, {0}),
	versatile_i2c = QT_VERSATILE_I2C(VERSATILE_I2C, {0});
static const struct qt_board
	vexpress_a9 = { .name = "vexpress-a9", .qemu = "arm", .machine = "vexpress-a9", .args = QT_LIST("-audio", "none") },
	versatilepb = { .name = "versatilepb", .qemu = "arm", .machine = "versatilepb", .args = QT_LIST("-audio", "none") },
	realview_eb = { .name = "realview-eb", .qemu = "arm", .machine = "realview-eb", .args = QT_LIST("-audio", "none") };

#define DATE QT_LIST("-rtc", "base=2026-12-31T23:59:10,clock=vm")
const struct qt_case qt_cases[] = {
	{ .name = "vexpress", .board = &vexpress_a9, .devices = QT_DEVICES(&vexpress_i2c), .prepare = prepare,
	  .run = vexpress, .args = QT_LIST("-drive", "if=none,id=rom,format=raw,file={dir}/rom.img",
					   "-device", "at24c-eeprom,bus=i2c,address=0x57,rom-size=4096,drive=rom",
					   "-device", "max7310,bus=i2c,address=0x20") },
	{ .name = "versatile", .board = &versatilepb, .devices = QT_DEVICES(&versatile_i2c), .run = versatile, .args = DATE },
	{ .name = "realview", .board = &realview_eb, .devices = QT_DEVICES(&versatile_i2c), .run = versatile, .args = DATE },
	{ .name = "probe", .board = &vexpress_a9, .devices = QT_DEVICES(&odd), .run = probe },
	{0}
};
