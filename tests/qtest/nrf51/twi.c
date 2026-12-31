/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_nrf51_twi. QEMU's microbit.i2c is a stub: all events read as 1, a read
 * gives the first three bytes that the board's firmware wants to see, and nobody
 * is on the bus. twi_board() uses it as it is.
 *
 * The other cases need a bus. For them this file has a model of the interface,
 * written from chapter 28 of the reference manual, with an EEPROM of 256 bytes on
 * the bus. It sits in front of a piece of RAM that keeps the plain registers.
 * It counts what the manual forbids in chip.wrong.
 */
#include <string.h>
#include <udi.h>
#include "nrf51.h"
#include "checks/i2c.h"

#define STARTRX		0x000
#define STARTTX		0x008
#define STOP		0x014
#define RESUME		0x020
#define STOPPED		0x104
#define RXDREADY	0x108
#define TXDSENT		0x11c
#define ERROR		0x124
#define SHORTS		0x200
#define ERRORSRC	0x4c4
#define ENABLE		0x500
#define PSELSCL		0x508
#define PSELSDA		0x50c
#define RXD		0x518
#define TXD		0x51c
#define FREQUENCY	0x524
#define ADDRESS		0x588

#define EEPROM		0x50
#define NEVER		UINT64_MAX

/* ---- the interface and the EEPROM ----------------------------------------------- */

static struct {
	bool on, sending, receiving, suspended;
	bool held;			/* by an error, until RESUME: there is no STOP
					 * before. From Nordic's driver, not the manual */
	bool full;			/* RXD has a byte that nobody has read */
	bool answered;			/* the address was acknowledged */
	bool first;			/* the next byte written is the pointer */
	uint8_t rxd, pointer, memory[256];
	uint64_t stopped, received, sent, error;	/* when each event happens, 0: not */
	uint64_t busy;			/* until then a byte is on its way out */
	unsigned source;		/* ERRORSRC */
	unsigned starts, stops, bytes, taken, wrong;
	/* the slave's behaviour */
	unsigned refuse;		/* this byte of a write, from 1 */
	unsigned hold_at;		/* before the byte with this number in all */
	uint64_t hold;			/* SCL is low for so long */
} chip;

static uint64_t in_us(unsigned us)
{
	uint64_t at = qt_now() + us * 1000ull;

	if (++chip.bytes == chip.hold_at)
		at = chip.hold == NEVER ? NEVER : at + chip.hold;
	return at;
}

static bool happened(uint64_t at) { return at && qt_now() >= at; }

/* A byte comes. What follows is decided now, by the shortcut. */
static void next_byte(unsigned us)
{
	uint32_t shorts = REG(SHORTS);

	chip.wrong += chip.full || (shorts != 1 && shorts != 2);
	chip.rxd = chip.memory[chip.pointer++];
	chip.received = in_us(us);
	chip.full = true;
	chip.suspended = shorts == 1;
	if (shorts == 2) {
		chip.stopped = chip.received == NEVER ? NEVER : chip.received + 10000;
		chip.receiving = false;
		chip.stops++;
	}
}

static void start(bool receive)
{
	chip.wrong += !chip.on || qt_now() < chip.busy || REG(FREQUENCY) != 0x01980000;
	chip.starts++;
	chip.sending = !receive;
	chip.receiving = receive;
	chip.first = true;
	chip.answered = REG(ADDRESS) == EEPROM;
	if (!chip.answered) {
		chip.error = qt_now() + 100000;
		chip.source |= 2;
		chip.held = true;
	} else if (receive) {
		next_byte(190);
	}
}

static void send_byte(uint8_t byte)
{
	chip.wrong += !chip.sending || qt_now() < chip.busy;
	if (!chip.answered)
		return;
	chip.sent = chip.busy = in_us(chip.first ? 190 : 90);
	if (chip.refuse && !--chip.refuse) {
		chip.error = chip.sent;
		chip.source |= 4;
		chip.held = true;
	} else if (chip.first) {
		chip.pointer = byte;
	} else {
		chip.memory[chip.pointer++] = byte;
	}
	chip.first = false;
}

static void written(uint32_t offset, uint32_t v)
{
	switch (offset) {
	case STARTTX: case STARTRX:
		if (v == 1)
			start(offset == STARTRX);
		break;
	case TXD:
		send_byte((uint8_t)v);
		break;
	case RESUME:
		chip.held &= v != 1;
		if (v == 1 && chip.receiving && chip.suspended)
			next_byte(90);
		break;
	case STOP:
		if (chip.held)
			break;
		chip.stops++;
		if (chip.full && !happened(chip.received)) {	/* it never comes */
			chip.full = false;
			chip.received = 0;
		}
		chip.sending = chip.receiving = false;
		chip.stopped = qt_now() + 10000;
		break;
	case ENABLE:
		chip.on = v == 5;
		if (!chip.on) {
			chip.sending = chip.receiving = chip.full = chip.held = false;
			chip.busy = 0;
		}
		break;
	case PSELSCL: case PSELSDA:
		chip.wrong += chip.on;
		break;
	case STOPPED: chip.stopped = v ? chip.stopped : 0; break;
	case RXDREADY: chip.received = v ? chip.received : 0; break;
	case TXDSENT: chip.sent = v ? chip.sent : 0; break;
	case ERROR: chip.error = v ? chip.error : 0; break;
	case ERRORSRC: chip.source &= ~v; break;
	}
}

static void access(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	uint32_t v;

	memcpy(&v, bytes, 4);
	(void)width;
	if (write) {
		written(offset, v);
		return;
	}
	switch (offset) {
	case STOPPED: v = happened(chip.stopped); break;
	case RXDREADY: v = happened(chip.received); break;
	case TXDSENT: v = happened(chip.sent); break;
	case ERROR: v = happened(chip.error); break;
	case ERRORSRC: v = chip.source; break;
	case RXD:
		chip.wrong += !chip.full;
		chip.full = false;
		chip.taken++;
		v = chip.rxd;
		break;
	}
	memcpy(bytes, &v, 4);
}

#define RAM	0x20000000u
#define FIRMWARE	0x20001000u	/* the last description of twi_choice() */
#define SOFT(id, size_, ...)	SOFT_AT(RAM, id, size_, __VA_ARGS__)
#define SOFT_AT(address, id, size_, ...) {							\
	.name = id, .compatible = { "nordic,nrf-twi" }, .attrs = { __VA_ARGS__ },	\
	.regs = { { .base = address, .size = size_, .widths = 4, .extra = access } } }
const struct qt_device twi_soft = SOFT("i2c", 0x1000, QT_U32("nrf51_pin_scl", 0), QT_U32("nrf51_pin_sda", 30));

/* ---- cases ------------------------------------------------------------------------ */

static bool bound(void)
{
	return qt_check(qt_bound("nrf51twi") == 1 && mk_gio_units() == 1 && mk_gio_size(0) == I2C_MAX,
			"driver and client are bound");
}

/* The model's accelerometer: "who am I" and two more bytes */
void twi_board(void)
{
	static const uint8_t setup[] = { 0x2a, 0x01, 0x80 };
	struct i2c_xfer *x;

	if (!bound())
		return;
	qt_check(REG(PSELSCL) == 0 && REG(PSELSDA) == 30 && REG(FREQUENCY) == 0x01980000 && REG(ENABLE) == 5,
		 "the interface has its pins and 100 kHz, and is on");
	if (qt_fault("other-value"))
		qt_inject("i2c", 0, RXD, 0x5b, 1);
	x = i2c_transfer(0, 0x1d, (const uint8_t[]){ 0x0d }, 1, 1);
	qt_check(x->status == UDI_OK && x->size == 2 && x->data[1] == 0x5a && x->data[2] == 0xee,
		 "register 0x0d is 0x%02x", x->data[1]);
	qt_check(REG(ADDRESS) == 0x1d && REG(TXD) == 0x0d && REG(STARTTX) == 1 && REG(STARTRX) == 1 && REG(SHORTS) == 2 &&
		 !REG(STOP), "it was written to slave 0x1d, then came a read of one byte");
	x = i2c_transfer(0, 0x1e, NULL, 0, 2);
	qt_check(x->status == UDI_OK && x->size == 2 && x->data[0] == 0x5a && x->data[1] == 0x40 && x->data[2] == 0xee &&
		 REG(ADDRESS) == 0x1e && REG(RESUME) == 1, "the next two bytes are 0x%02x 0x%02x", x->data[0], x->data[1]);
	x = i2c_transfer(0, 0x1d, setup, 3, 0);
	qt_check(x->status == UDI_OK && x->size == 3 && !memcmp(x->data, setup, 3) && REG(TXD) == 0x80 && REG(STOP) == 1,
		 "a write ends with STOP");

	qt_inject("i2c", 0, ERROR, 1, 1);
	qt_inject_also("i2c", 0, ERRORSRC, 2, 1);
	x = i2c_transfer(0, 0x1d, setup, 3, 0);
	qt_check(x->status == UDI_STAT_NOT_RESPONDING && REG(TXD) == 0x2a && REG(ERRORSRC) == 7,
		 "an address that is not acknowledged ends the transfer");
	qt_inject("i2c", 0, ERROR, 0xffffffff, 1);
	x = i2c_transfer(0, 0x1d, setup, 3, 0);
	qt_check(x->status == UDI_STAT_HW_PROBLEM, "nothing answers");
	x = i2c_transfer(0, 0x1d, setup, 3, 0);
	qt_check(x->status == UDI_OK && REG(ENABLE) == 5, "it works again");
	qt_unbind("nrf51twi");
	qt_check(!REG(ENABLE), "unbinding switches it off");
}

/* Nothing is left on the bus, and the interface was used as it should be. */
static bool proper(unsigned starts, unsigned stops)
{
	bool good = !chip.wrong && chip.starts == starts && chip.stops == stops && !chip.sending && !chip.receiving && !chip.full;

	if (!good)
		qt_log("%u things are wrong, %u starts, %u stops", chip.wrong, chip.starts, chip.stops);
	chip.wrong = chip.starts = chip.stops = 0;
	return good;
}

#define ROUNDS	60

void twi_bus(void)
{
	static uint8_t want[256], out[I2C_MAX], random[ROUNDS][4];
	static const uint8_t at_16[] = { 0x10, 'n', 'R', 'F', '5', '1' };
	struct i2c_xfer *x;
	unsigned i, k, n_out, n_in, good = 0;
	uint64_t began;

	if (!bound())
		return;
	qt_check(chip.on && proper(0, 0), "binding does nothing on the bus");
	qt_pattern(chip.memory, 256, 0x24);
	memcpy(want, chip.memory, 256);

	x = i2c_transfer(0, EEPROM, at_16, sizeof at_16, 0);
	memcpy(want + 0x10, at_16 + 1, 5);
	qt_check(x->status == UDI_OK && !memcmp(chip.memory, want, 256) && proper(1, 1), "five bytes are written");
	x = i2c_transfer(0, EEPROM, at_16, 1, 1);
	qt_check(x->status == UDI_OK && x->data[1] == 'n' && proper(2, 1), "one is read, after a repeated START");
	x = i2c_transfer(0, EEPROM, NULL, 0, 4);
	qt_check(x->status == UDI_OK && !memcmp(x->data, "RF51", 4) && proper(1, 1), "a read alone gives the next");

	began = qt_now();
	x = i2c_transfer(0, EEPROM, at_16, 1, 1023);
	began = qt_now() - began;
	for (i = k = 0; i < 1023; i++)
		k += x->data[1 + i] == want[(0x10 + i) & 0xff];
	qt_check(x->status == UDI_OK && x->size == 1024 && k == 1023 && x->data[1024] == 0xee && proper(2, 1),
		 "%u of 1023 bytes are right", k);
	qt_check(began < 1023 * 130000ull, "each took %u us", (unsigned)(began / 1024 / 1000));

	qt_pattern(random, sizeof random, 0x2701);
	for (i = 0; i < ROUNDS; i++) {
		n_out = random[i][0] % 40;
		n_in = random[i][1] % 40 + !n_out;
		qt_pattern(out, n_out, 0x9900 + i);
		x = i2c_transfer(0, EEPROM, out, n_out, n_in);
		static uint8_t pointer;
		if (i == 0)
			pointer = (uint8_t)(0x10 + 1023);
		if (n_out)
			pointer = out[0];
		for (k = 1; k < n_out; k++)
			want[pointer++] = out[k];
		if (qt_fault("changed-memory") && i == 30)
			chip.memory[random[i][2]] ^= 0x10;
		for (k = 0; k < n_in && x->data[n_out + k] == want[pointer]; k++)
			pointer++;
		good += x->status == UDI_OK && x->size == n_out + n_in && k == n_in && !memcmp(x->data, out, n_out) &&
			!memcmp(chip.memory, want, 256) && proper((n_out != 0) + (n_in != 0), 1);
	}
	qt_check(good == ROUNDS, "%u of %u random transfers do what they should", good, ROUNDS);

	/* The slave says how much. */
	for (n_in = 1, good = 0; n_in <= 32; n_in++) {
		chip.memory[0x40] = (uint8_t)n_in;
		x = i2c_transfer(0, EEPROM | I2C_GIO_COUNTED, (const uint8_t[]){ 0x40 }, 1, 33);
		good += x->status == UDI_OK && x->size == 2 + n_in && !memcmp(x->data + 1, chip.memory + 0x40, 1 + n_in) &&
			proper(2, 1);
	}
	qt_check(good == 32, "%u counted reads", good);
	for (i = good = 0; i < 2; i++) {
		chip.memory[0x40] = i ? 33 : 0;
		x = i2c_transfer(0, EEPROM | I2C_GIO_COUNTED, (const uint8_t[]){ 0x40 }, 1, 33);
		good += x->status == UDI_STAT_DATA_ERROR && proper(2, 1);
	}
	qt_check(good == 2, "a count of 0 or 33 ends the transfer properly");
}

void twi_errors(void)
{
	static const struct { uint32_t lo; unsigned out, size; unsigned op, status; } bad[] = {
		{ 0x80, 1, 2, I2C_GIO_OP_XFER, UDI_STAT_NOT_UNDERSTOOD },
		{ EEPROM, 3, 2, I2C_GIO_OP_XFER, UDI_STAT_NOT_UNDERSTOOD },
		{ EEPROM, 1, I2C_MAX + 1, I2C_GIO_OP_XFER, UDI_STAT_NOT_UNDERSTOOD },
		{ EEPROM | I2C_GIO_COUNTED, 1, 33, I2C_GIO_OP_XFER, UDI_STAT_NOT_UNDERSTOOD },
		{ EEPROM, 0, 0, I2C_GIO_OP_XFER, UDI_STAT_NOT_SUPPORTED },
		{ EEPROM, 0, 4, UDI_GIO_OP_READ, UDI_STAT_NOT_SUPPORTED },
	};
	static uint8_t data[MK_GIO_SLOTS][8], big[I2C_MAX + 1];
	struct i2c_xfer *x;
	unsigned i, n, status, terminated = 0, busy = 0;
	uint64_t began;

	if (!bound())
		return;
	qt_pattern(chip.memory, 256, 0x25);
	for (i = n = 0; i < sizeof bad / sizeof *bad; i++)
		n += mk_gio(0, bad[i].op, (uint64_t)bad[i].out << 32 | bad[i].lo, big, bad[i].size, 10) == bad[i].status;
	qt_check(n == i && proper(0, 0), "%u of %u impossible requests are refused, and nothing reaches the bus", n, i);

	x = i2c_transfer(0, 0x51, big, 2, 1);
	qt_check(x->status == UDI_STAT_NOT_RESPONDING && proper(1, 1), "nobody answers to a write");
	x = i2c_transfer(0, 0x51, NULL, 0, 1);
	qt_check(x->status == UDI_STAT_NOT_RESPONDING && proper(1, 1), "or to a read");
	chip.refuse = 3;
	x = i2c_transfer(0, EEPROM, big, 5, 1);
	qt_check(x->status == UDI_STAT_NOT_RESPONDING && proper(1, 1), "the slave refuses the third byte");
	/* An overrun, at once and with the byte. The driver looks every 10 us. */
	for (i = n = 0; i < 2; i++) {
		qt_inject("i2c", 0, ERRORSRC, 1, 1);
		qt_inject_also("i2c", 0, ERROR, 1, 1);
		qt_inject_skip(i * 19);
		chip.taken = 0;
		x = i2c_transfer(0, EEPROM, NULL, 0, 1);
		n += x->status == UDI_STAT_HW_PROBLEM && !qt_injections_left() && !chip.full && !chip.wrong && chip.taken == i;
		proper(0, 0);
	}
	qt_check(n == 2, "an overrun is a hardware problem, and a byte that has come is not left behind");

	/* A slave that needs time, in a write and in a read */
	for (i = n = 0; i < 2; i++) {
		chip.bytes = 0;
		chip.hold_at = 2 + i;
		chip.hold = 24000000;
		began = qt_now();
		x = i2c_transfer(0, EEPROM, (const uint8_t[]){ 7, 9 }, 2, 3);
		n += x->status == UDI_OK && chip.memory[7] == 9 && !memcmp(x->data + 2, chip.memory + 8, 3) && proper(2, 1) &&
			qt_now() - began > chip.hold;
	}
	qt_check(n == 2, "SCL may be low for 24 ms");
	chip.bytes = 0;
	chip.hold = NEVER;
	chip.hold_at = 2;
	began = qt_now();
	x = i2c_transfer(0, EEPROM, NULL, 0, 3);
	began = qt_now() - began;
	qt_check(x->status == UDI_STAT_TIMEOUT && began > 35000000 && began < 50000000, "but not for ever: %u ms",
		 (unsigned)(began / 1000000));
	proper(0, 0);
	chip.hold_at = 0;
	x = i2c_transfer(0, EEPROM, (const uint8_t[]){ 7 }, 1, 2);
	qt_check(x->status == UDI_OK && x->data[1] == 9 && proper(2, 1), "the next transfer works");

	/* Unbind with a queue, while the first one stands still */
	chip.bytes = 0;
	chip.hold_at = 1;
	for (i = 0; i < MK_GIO_SLOTS; i++)
		mk_gio_start(0, (int)i, I2C_GIO_OP_XFER, EEPROM, data[i], 8);
	qt_run(5000);
	qt_unbind_start("nrf51twi");
	qt_run(5000);
	qt_check(!qt_unbound(), "unbinding waits for the transfer");
	qt_check(QT_WAIT(qt_unbound(), 100), "and ends after it");
	for (i = 0; i < MK_GIO_SLOTS; i++)
		if (mk_gio_done(0, (int)i, &status, NULL)) {
			terminated += status == UDI_STAT_TERMINATED;
			busy += status == UDI_STAT_BUSY;
		}
	qt_check(terminated == 9 && busy == 3 && !chip.on, "%u requests came back as terminated, %u as busy", terminated, busy);

	/* The firmware, or SPI, has left it on. */
	chip.hold_at = chip.wrong = chip.starts = chip.stops = 0;
	chip.on = true;
	qt_rescan();
	qt_check(bound() && proper(0, 0), "it is switched off before it gets its pins");
}

/* The good one is last. The pins of the firmware count if the platform names
 * none, and here there are none. */
const struct qt_device twi_cut = SOFT("cut", 0x588, QT_U32("nrf51_pin_scl", 0), QT_U32("nrf51_pin_sda", 30)),
	twi_one_pin = SOFT("one-pin", 0x1000, QT_U32("nrf51_pin_scl", 0)),
	twi_same_pin = SOFT("same-pin", 0x1000, QT_U32("nrf51_pin_scl", 3), QT_U32("nrf51_pin_sda", 3)),
	twi_no_pin = SOFT("no-pin", 0x1000, QT_U32("nrf51_pin_scl", 0), QT_U32("nrf51_pin_sda", 32)),
	twi_firmware = SOFT_AT(FIRMWARE, "firmware", 0x1000);

void twi_choice(void)
{
	qt_check(!qt_bound("nrf51twi") && !mk_gio_units() && !chip.on, "none of five wrong descriptions is bound");
	qt_write(FIRMWARE + PSELSCL, 4, QT_LITTLE, 4);
	qt_write(FIRMWARE + PSELSDA, 4, QT_LITTLE, 5);
	qt_rescan();
	qt_check(bound() && qt_read(FIRMWARE + PSELSCL, 4, QT_LITTLE) == 4 && qt_read(FIRMWARE + PSELSDA, 4, QT_LITTLE) == 5, "the last is, once the firmware has chosen pins");
	qt_unbind("nrf51twi");
	qt_inject("firmware", 0, ENABLE, 0xffffffff, ~0u);
	qt_rescan();
	qt_run(1000);
	qt_check(!qt_bound("nrf51twi"), "not bound: nothing on the bus");
	qt_inject("firmware", 0, ENABLE, 0, 0);
	qt_inject("firmware", 0, FREQUENCY, 0x04000000, ~0u);
	qt_rescan();
	qt_run(1000);
	qt_check(!qt_bound("nrf51twi"), "not bound: a register does not keep its value");
	qt_inject("firmware", 0, FREQUENCY, 0, 0);
}
static void no_pins(void)
{
	qt_write(FIRMWARE + PSELSCL, 4, QT_LITTLE, 0xffffffff);
	qt_write(FIRMWARE + PSELSDA, 4, QT_LITTLE, 0xffffffff);
}
const struct qt_board twi_reset_board = {
	.name = "microbit", .qemu = "arm", .machine = "microbit", .intercept = { .path = "/machine/nrf51/armv6m" },
	.setup = no_pins,
};
