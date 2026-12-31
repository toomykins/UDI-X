/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_pca95xx and udi_pca954x on an I2C bus, with udi_i2cbus between them and
 * the controller's driver.
 *
 * The test sees the pins of an expander as lines of the QEMU device, and its
 * registers past the driver. Behind the channels of a multiplexer are EEPROMs
 * with the same address and different contents, each from a file.
 */
#include <stdio.h>
#include <udi.h>
#include "checks/i2c.h"
#include "../common/gpio/gpio_gio.h"
#include "../udi_pca95xx/pca9552_gio.h"

#define EXPANDER	"/machine/peripheral/expander"
#define LEDS		"/machine/peripheral/leds"

/* ---- requests for pins ------------------------------------------------------------ */

static unsigned pin_op(int unit, unsigned op, unsigned lo, unsigned hi, void *data, unsigned size)
{
	return mk_gio(unit, op, (unsigned long)hi << 32 | lo, data, size, 2000);
}

static unsigned set_function(int unit, unsigned pin, unsigned function)
{
	return pin_op(unit, GPIO_GIO_OP_SET_FUNCTION, pin, function, NULL, 0);
}

/* The answer, or all ones. */
static unsigned word(int unit, unsigned op, unsigned pin)
{
	uint8_t b[4] = { 0 };

	if (pin_op(unit, op, pin, 0, b, 4) != UDI_OK || b[2] || b[3])
		return ~0u;
	return b[0] | (unsigned)b[1] << 8;
}

#define levels(unit)		word(unit, GPIO_GIO_OP_LEVELS, 0)
#define function(unit, pin)	word(unit, GPIO_GIO_OP_FUNCTION, pin)

static unsigned write_pins(int unit, unsigned mask, unsigned level)
{
	uint8_t b[8] = { (uint8_t)mask, (uint8_t)(mask >> 8), (uint8_t)(mask >> 16), 0,
			 (uint8_t)level, (uint8_t)(level >> 8), 0, 0 };

	return pin_op(unit, GPIO_GIO_OP_WRITE, 0, 0, b, 8);
}

static unsigned lines(unsigned n)
{
	unsigned i, v = 0;

	for (i = 0; i < n; i++)
		v |= (unsigned)qt_line_level(i) << i;
	return v;
}

/* The provider with so many pins. */
static int chip(unsigned pins)
{
	int unit;

	for (unit = 0; unit < mk_gio_units(); unit++)
		if (mk_gio_size(unit) == pins)
			return unit;
	qt_fatal("no expander with %u pins is bound", pins);
}

static void wrong_requests(int unit, unsigned pins)
{
	uint8_t b[12] = { 1 };

	qt_check(set_function(unit, pins, GPIO_GIO_INPUT) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_function(unit, 0, GPIO_GIO_ALT(2)) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_function(unit, 0, GPIO_GIO_INPUT | GPIO_GIO_HIGH) == UDI_STAT_NOT_UNDERSTOOD &&
		 pin_op(unit, GPIO_GIO_OP_FUNCTION, pins, 0, b, 4) == UDI_STAT_NOT_UNDERSTOOD &&
		 pin_op(unit, GPIO_GIO_OP_LEVELS, 1, 0, b, 4) == UDI_STAT_NOT_UNDERSTOOD &&
		 pin_op(unit, GPIO_GIO_OP_LEVELS, 0, 0, b, 5) == UDI_STAT_NOT_UNDERSTOOD &&
		 pin_op(unit, GPIO_GIO_OP_WRITE, 0, 0, b, 4) == UDI_STAT_NOT_UNDERSTOOD &&
		 pin_op(unit, GPIO_GIO_OP_WRITE, 1, 0, b, 8) == UDI_STAT_NOT_UNDERSTOOD &&
		 write_pins(unit, 1u << pins, 0) == UDI_STAT_NOT_UNDERSTOOD &&
		 pin_op(unit, GPIO_GIO_OP_SET_PULL, 0, GPIO_GIO_PULL_UP, NULL, 0) == UDI_STAT_NOT_SUPPORTED &&
		 pin_op(unit, UDI_GIO_OP_READ, 0, 0, b, 4) == UDI_STAT_NOT_SUPPORTED, "wrong requests are refused");
}

/* ---- MAX7310 ------------------------------------------------------------------------ */

static void max7310(void)
{
	unsigned i, wrong, was;
	int u;

	/* The second is described, but not there. */
	qt_check(qt_bound("pca95xx") == 1 && mk_gio_units() == 1 && mk_gio_size(0) == 8,
		 "8 pins, and a chip that is not there is refused");
	u = chip(8);
	for (i = wrong = 0; i < 8; i++)
		wrong += function(u, i) != GPIO_GIO_INPUT;
	qt_check(!wrong && i2c_peek(0x20, 3) == 0xff, "after a reset all pins are inputs");

	for (i = wrong = 0; i < 8; i++) {
		qt_set_line(EXPANDER, NULL, i, true);
		wrong += levels(u) != 1u << i;
		qt_set_line(EXPANDER, NULL, i, false);
	}
	qt_check(!wrong && levels(u) == 0, "each input is read, and none is inverted");

	for (i = wrong = 0; i < 8; i++) {
		wrong += set_function(u, i, i & 1 ? GPIO_GIO_OUTPUT | GPIO_GIO_HIGH : GPIO_GIO_OUTPUT) != UDI_OK;
		wrong += function(u, i) != GPIO_GIO_OUTPUT;
		wrong += lines(8) != (0xaau & ((2u << i) - 1)) || i2c_peek(0x20, 3) != (0xffu & ~((2u << i) - 1));
	}
	qt_check(!wrong, "each pin becomes an output with its first level, and no other changes");
	qt_check(write_pins(u, 0x3c, 0x14) == UDI_OK && lines(8) == 0x96 && levels(u) == 0x96,
		 "a write changes the pins of its mask");
	for (i = wrong = 0; i < 8; i++) {
		wrong += write_pins(u, 0xff, 1u << i) != UDI_OK || lines(8) != 1u << i;
		if (qt_fault("changed-pins") && i == 5)
			i2c_poke(0x20, 1, 0);
		wrong += levels(u) != 1u << i;
	}
	qt_check(!wrong, "each output reaches its line alone");
	qt_check(set_function(u, 6, GPIO_GIO_INPUT) == UDI_OK && function(u, 6) == GPIO_GIO_INPUT &&
		 i2c_peek(0x20, 3) == 0x40, "a pin becomes an input again");
	qt_set_line(EXPANDER, NULL, 6, true);
	qt_check(levels(u) == 0xc0, "inputs and outputs together");
	wrong_requests(u, 8);
	qt_check(set_function(u, 1, GPIO_GIO_ALT(0)) == UDI_STAT_NOT_UNDERSTOOD &&
		 pin_op(u, PCA9552_GIO_OP_BLINKER, 0, 0, NULL, 0) == UDI_STAT_NOT_SUPPORTED, "it has no blinkers");

	/* The chip does not acknowledge. */
	was = lines(8);
	qt_inject("i2c", 0, 0x10, 2, 1);
	qt_check(write_pins(u, 0xff, 0x0f) == UDI_STAT_HW_PROBLEM && lines(8) == was, "a chip that does not answer");
	qt_inject("i2c", 0, 0x10, 2, 1);
	qt_check(pin_op(u, GPIO_GIO_OP_LEVELS, 0, 0, &wrong, 4) == UDI_STAT_HW_PROBLEM, "nor to a read");
	qt_check(write_pins(u, 1, 1) == UDI_OK && lines(8) == (was | 1) && levels(u) == (was | 1 | 0x40),
		 "the next request finds the pins as they were");
	/* Pin 6 is made an output in three writes of four steps. The last fails,
	 * so the chip has an output that the driver does not know of. */
	mk_gio_start(u, 1, GPIO_GIO_OP_SET_FUNCTION, (unsigned long)GPIO_GIO_OUTPUT << 32 | 6, NULL, 0);
	i2c_refuse_after(8);
	qt_check(QT_WAIT(mk_gio_done(u, 1, &i, NULL), 1000) && i == UDI_STAT_HW_PROBLEM && i2c_peek(0x20, 3) == 0 &&
		 function(u, 6) == GPIO_GIO_INPUT, "a change that fails half-way");
	qt_check(write_pins(u, 1, 1) == UDI_OK && i2c_peek(0x20, 3) == 0x40, "the next write puts that pin right too");

	i2c_unbind_busy("pca95xx", u, GPIO_GIO_OP_LEVELS, 0, 4);
	qt_check(lines(8) == (was | 1), "the pins keep their levels");
	qt_rescan();
	u = chip(8);
	qt_check(function(u, 6) == GPIO_GIO_INPUT && function(u, 7) == GPIO_GIO_OUTPUT && lines(8) == (was | 1) &&
		 write_pins(u, 2, 2) == UDI_OK && lines(8) == (was | 3), "bound again, the driver knows what they do");
	i2c_unbind_busy("aspeed_i2c", u, GPIO_GIO_OP_LEVELS, 0, 4);
}

/* ---- PCA9552 ------------------------------------------------------------------------ */

/* The state of an LED as the model reports it. */
static bool led_is(unsigned led, const char *state)
{
	char want[16];

	snprintf(want, sizeof want, "\"%s\"", state);
	return strstr(qt_qmp("{\"execute\": \"qom-get\", \"arguments\": {\"path\": \"" LEDS "\", \"property\": \"led%u\"}}",
			     led), want) != NULL;
}

static unsigned leds_lit(void)
{
	unsigned i, v = 0;

	for (i = 0; i < 16; i++)
		v |= (unsigned)led_is(i, "on") << i;
	return v;
}

/* What works on both boards. A low pin lights its LED. */
static void leds(int u)
{
	unsigned i, wrong;

	for (i = wrong = 0; i < 16; i++) {
		wrong += function(u, i) != GPIO_GIO_INPUT || set_function(u, i, GPIO_GIO_OUTPUT | GPIO_GIO_HIGH) != UDI_OK;
		wrong += function(u, i) != GPIO_GIO_OUTPUT;
	}
	qt_check(!wrong && leds_lit() == 0, "16 outputs start high, with the LEDs off");
	for (i = wrong = 0; i < 16; i++) {
		wrong += write_pins(u, 0xffff, 0xffffu & ~(1u << i)) != UDI_OK;
		if (qt_fault("changed-pins") && i == 9)
			qt_qmp("{\"execute\": \"qom-set\", \"arguments\": {\"path\": \"" LEDS
			       "\", \"property\": \"led3\", \"value\": \"on\"}}");
		wrong += leds_lit() != 1u << i;
	}
	qt_check(!wrong, "each pin lights its LED alone");
	qt_check(write_pins(u, 0x0ff0, 0x0aa0) == UDI_OK && leds_lit() == 0x8550, "a write changes the pins of its mask");
	qt_check(set_function(u, 4, GPIO_GIO_INPUT) == UDI_OK && led_is(4, "off") &&
		 write_pins(u, 0x10, 0) == UDI_OK && led_is(4, "off"), "an input stays open when it is written");

	qt_check(set_function(u, 2, GPIO_GIO_ALT(0)) == UDI_OK && set_function(u, 13, GPIO_GIO_ALT(1)) == UDI_OK &&
		 led_is(2, "pwm0") && led_is(13, "pwm1") && function(u, 2) == GPIO_GIO_ALT(0) &&
		 function(u, 13) == GPIO_GIO_ALT(1), "two LEDs get a blinker");
	qt_check(write_pins(u, 0xffff, 0xffff) == UDI_OK && leds_lit() == 0 && led_is(2, "pwm0") && led_is(13, "pwm1"),
		 "and keep it when all pins are written");
	qt_check(pin_op(u, PCA9552_GIO_OP_BLINKER, 0, PCA9552_GIO_BLINK(43, 128), NULL, 0) == UDI_OK &&
		 pin_op(u, PCA9552_GIO_OP_BLINKER, 1, PCA9552_GIO_BLINK(0, 230), NULL, 0) == UDI_OK,
		 "one blinks once a second, the other is dimmed");
	qt_check(pin_op(u, PCA9552_GIO_OP_BLINKER, 2, 0, NULL, 0) == UDI_STAT_NOT_UNDERSTOOD &&
		 pin_op(u, PCA9552_GIO_OP_BLINKER, 0, 0x10000, NULL, 0) == UDI_STAT_NOT_UNDERSTOOD,
		 "there is no third blinker");
	wrong_requests(u, 16);
}

static void pca9552(void)
{
	static const uint8_t blinkers[4] = { 43, 128, 0, 230 };
	uint8_t swap[8] = { 0x80, 1, 0, 0, 0, 1, 0, 0 };	/* pins 7 and 8, 8 high */
	unsigned i, wrong;
	int u = chip(16);

	qt_check(qt_bound("pca95xx") == 1 && mk_gio_units() == 1, "16 pins");
	leds(u);
	for (i = wrong = 0; i < 4; i++)
		wrong += i2c_peek(0x60, 2 + i) != blinkers[i];
	qt_check(!wrong, "the registers of the blinkers are as asked for");

	/* On the chip a bit of the input registers is the level of its pin.
	 * This QEMU has them the other way around, 1 for a lit LED, as well as
	 * its lines. The driver goes by the chip, so here its answer is the
	 * complement of the levels. Later versions of QEMU are right. */
	for (i = wrong = 0; i < 16; i++) {
		if (i == 2 || i == 13)
			continue;		/* they have blinkers */
		wrong += set_function(u, i, GPIO_GIO_OUTPUT) != UDI_OK || lines(16) != 1u << i;
		wrong += (levels(u) & 0xdffb) != 1u << i;
		wrong += levels(u) != (i2c_peek(0x60, 0) | i2c_peek(0x60, 1) << 8);
		wrong += set_function(u, i, GPIO_GIO_INPUT) != UDI_OK;
	}
	qt_check(!wrong, "the input registers are read, bit by bit");

	qt_check(write_pins(u, 0xffff, 0) == UDI_OK && set_function(u, 7, GPIO_GIO_OUTPUT) == UDI_OK && led_is(7, "on"),
		 "one LED is on");
	qt_check(write_pins(u, 0x80, 0x80) == UDI_OK && set_function(u, 8, GPIO_GIO_OUTPUT) == UDI_OK, "two outputs");
	qt_inject("i2c", 0, 0x10, 2, 1);
	qt_check(write_pins(u, 0x180, 0x100) == UDI_STAT_HW_PROBLEM && leds_lit() == 0x100, "a chip that does not answer");
	/* Two writes of seven steps, the pins that go low first. */
	mk_gio_start(u, 1, GPIO_GIO_OP_WRITE, 0, swap, 8);
	i2c_refuse_after(7);
	qt_check(QT_WAIT(mk_gio_done(u, 1, &i, NULL), 1000) && i == UDI_STAT_HW_PROBLEM && leds_lit() == 0x180,
		 "nor to the second write: one pin is low already, the other still");
	qt_check(write_pins(u, 0x180, 0x100) == UDI_OK && leds_lit() == 0x80, "the same request again");

	i2c_unbind_busy("pca95xx", u, GPIO_GIO_OP_LEVELS, 0, 4);
	qt_check(leds_lit() == 0x80 && led_is(2, "pwm0"), "the LEDs stay as they are");
	qt_rescan();
	u = chip(16);
	qt_check(function(u, 7) == GPIO_GIO_OUTPUT && function(u, 2) == GPIO_GIO_ALT(0) && function(u, 13) == GPIO_GIO_ALT(1) &&
		 set_function(u, 0, GPIO_GIO_OUTPUT) == UDI_OK && leds_lit() == 0x81 && led_is(13, "pwm1"),
		 "bound again, the driver knows what they do");
	qt_unbind("pca95xx");
}

/* Both chips on the other controller. */
static void sunxi(void)
{
	int u;

	qt_check(qt_bound("pca95xx") == 2 && mk_gio_units() == 2, "two expanders on one bus");
	leds(chip(16));
	u = chip(8);
	qt_check(set_function(u, 3, GPIO_GIO_OUTPUT | GPIO_GIO_HIGH) == UDI_OK && levels(u) == 8, "an output");
	qt_set_line(EXPANDER, NULL, 7, true);
	qt_check(levels(u) == 0x88, "an input");
	qt_unbind("pca95xx");
}

/* ---- multiplexers ------------------------------------------------------------------------ */

#define ROM_SIZE	4096u
#define ROMS		4
static uint8_t rom[ROMS][ROM_SIZE];

static void prepare(void)
{
	char name[] = "0.img";
	unsigned i;

	for (i = 0; i < ROMS; i++) {
		qt_pattern(rom[i], ROM_SIZE, 20 + i);
		rom[i][0x105] ^= i == 2 && qt_fault("changed-image");
		name[0] = (char)('0' + i);
		qt_save(name, rom[i], ROM_SIZE);
		rom[i][0x105] ^= i == 2 && qt_fault("changed-image");
	}
}

/* The register of a multiplexer, past the drivers. */
static unsigned connected(unsigned address)
{
	unsigned value;

	i2c_step(0x03, address << 1 | 1);
	value = i2c_step(0x18, 0);
	i2c_step(0x20, 0);
	return value;
}

static void ask(int unit, int slot, unsigned address, unsigned at, struct i2c_xfer *x, unsigned size)
{
	x->data[0] = (uint8_t)(at >> 8);
	x->data[1] = (uint8_t)at;
	i2c_start(unit, slot, address, 2, x, 2 + size);
}

/* The number of the EEPROM that a client reaches, by its content. */
static unsigned which(int unit, unsigned address)
{
	static struct i2c_xfer x;
	unsigned i;

	ask(unit, 0, address, 0x100, &x, 128);
	i2c_finish(unit, 0, &x);
	for (i = 0; i < ROMS; i++)
		if (x.status == UDI_OK && x.size == 130 && !memcmp(x.data + 2, rom[i] + 0x100, 128))
			break;
	return i;
}

/* A read of 40 bytes behind one multiplexer. It has 48 steps until the channel
 * is disconnected: three to connect it, and 45 to read. */
#define READ_STEPS	48

/* The multiplexer refuses so often to disconnect a channel. */
static bool stuck(int unit, unsigned number, unsigned mux, unsigned times)
{
	static struct i2c_xfer x;
	unsigned long before = qt_interrupts("i2c");
	unsigned i;

	ask(unit, 0, 0x50, 0x300, &x, 40);
	for (i = 0; i < times; i++)
		i2c_refuse_after(i ? 2 : READ_STEPS);
	i2c_finish(unit, 0, &x);
	return x.status == UDI_OK && !memcmp(x.data + 2, rom[number] + 0x300, 40) &&
	       qt_interrupts("i2c") == before + READ_STEPS + 2 * times + (times < 3 ? 3 : 0) &&
	       (connected(mux) != 0) == (times == 3);
}

/* A multiplexer with an EEPROM at 0x50 behind four of its channels. */
static void channels(unsigned mux)
{
	static struct i2c_xfer x[ROMS][8];
	unsigned i, k, wrong = 0, seen = 0, unit_rom[ROMS];

	qt_check(qt_bound("pca954x") == 1 && qt_bound("i2cbus") == 5 && mk_gio_units() == ROMS,
		 "%d slaves behind the multiplexer", mk_gio_units());
	for (i = 0; i < ROMS; i++) {
		unit_rom[i] = which((int)i, 0x50);
		if (unit_rom[i] < ROMS)
			seen |= 1u << unit_rom[i];
		wrong += connected(mux) != 0;
	}
	qt_check(seen == 0xf, "all have the same address, and each is reached on its own channel");
	qt_check(!wrong, "afterwards no channel is connected");
	qt_check(unit_rom[0] == 0 && unit_rom[1] == 1 && unit_rom[2] == 2 && unit_rom[3] == 3, "in the order of the channels");

	if (qt_fault("connected")) {
		i2c_step(0x03, mux << 1);
		i2c_step(0x02, 2);
		i2c_step(0x20, 0);
	}
	qt_check(connected(mux) == 0, "nobody else connects one");

	for (i = 0; i < ROMS; i++)
		for (k = 0; k < 8; k++)
			ask((int)i, (int)k, 0x50, 0x20 * k + i, &x[i][k], 40);
	for (i = wrong = 0; i < ROMS; i++)
		for (k = 0; k < 8; k++) {
			i2c_finish((int)i, (int)k, &x[i][k]);
			wrong += x[i][k].status != UDI_OK || memcmp(x[i][k].data + 2, rom[i] + 0x20 * k + i, 40);
		}
	qt_check(!wrong && connected(mux) == 0, "32 requests at once on four channels");

	qt_check(i2c_transfer(1, 0x51, NULL, 0, 0)->status == UDI_STAT_NOT_RESPONDING && connected(mux) == 0,
		 "nobody is at another address, and the channel is disconnected");
	qt_check(i2c_transfer(1, mux, "\1", 1, 0)->status == UDI_STAT_NOT_UNDERSTOOD &&
		 i2c_transfer(1, 0x50, NULL, 0, I2C_MAX + 1)->status == UDI_STAT_NOT_UNDERSTOOD && connected(mux) == 0,
		 "a client cannot reach the multiplexer");
	/* Keep the bus of a channel, which does not keep the one above. */
	qt_check(i2c_transfer(1, 0x50 | I2C_SLAVE_HOLD, "\0", 2, 4)->status == UDI_OK && which(2, 0x50) == 2 &&
		 which(1, 0x50) == 1, "a hold behind one channel leaves the others free");

	/* No answer to the address of the multiplexer. */
	qt_inject("i2c", 0, 0x10, 2, 1);
	qt_check(i2c_transfer(0, 0x50, "\0", 2, 4)->status == UDI_STAT_HW_PROBLEM && connected(mux) == 0,
		 "a multiplexer that does not answer");
	qt_check(which(0, 0x50) == 0 && which(3, 0x50) == 3, "and then does");
	qt_check(stuck(1, 1, mux, 1) && stuck(2, 2, mux, 2), "a channel is disconnected at the second or third try");
	qt_check(stuck(3, 3, mux, 3) && which(0, 0x50) == 0 && connected(mux) == 0,
		 "or stays connected until the next request");

	i2c_unbind_busy("pca954x", 1, I2C_GIO_OP_XFER, 2ul << 32 | 0x50, 40);
	qt_check(connected(mux) == 0, "no channel is left connected");
	/* Firmware did leave one. */
	i2c_step(0x03, mux << 1);
	i2c_step(0x02, 4);
	i2c_step(0x20, 0);
	qt_rescan();
	qt_check(connected(mux) == 0 && mk_gio_units() == ROMS && which(0, 0x50) == 0 && which(3, 0x50) == 3,
		 "bound again, it works, whatever was connected before");
	i2c_unbind_busy("aspeed_i2c", 2, I2C_GIO_OP_XFER, 2ul << 32 | 0x50, 40);
}

static void pca9548(void) { channels(0x70); }
static void pca9546(void) { channels(0x77); }

/* Two multiplexers have an EEPROM with the same address. While the first cannot
 * disconnect its own, nobody may connect the other. */
static bool apart(int first, int second)
{
	static struct i2c_xfer a, b;
	unsigned a_rom = which(first, 0x50), b_rom = which(second, 0x50);

	ask(first, 0, 0x50, 0x400, &a, 40);
	ask(second, 0, 0x50, 0x400, &b, 40);
	i2c_refuse_after(READ_STEPS);
	i2c_finish(first, 0, &a);
	i2c_finish(second, 0, &b);
	return a_rom < ROMS && b_rom < ROMS && a_rom != b_rom && a.status == UDI_OK && b.status == UDI_OK &&
	       !memcmp(a.data + 2, rom[a_rom] + 0x400, 40) && !memcmp(b.data + 2, rom[b_rom] + 0x400, 40);
}

/* Multiplexers behind and beside each other, and other drivers behind them. */
static void nested(void)
{
	unsigned i, k, seen = 0, wrong = 0;
	int u = -1, at[ROMS + 1] = { 0 };

	qt_check(qt_bound("pca954x") == 3 && qt_bound("pca95xx") == 1 && mk_gio_units() == 4,
		 "three multiplexers, three EEPROMs and an expander");
	for (i = 0; i < 4; i++)
		if (mk_gio_size((int)i) == 8)
			u = (int)i;
	if (!qt_check(u >= 0, "the expander is behind two multiplexers"))
		return;
	for (i = 0; i < 4; i++) {
		if ((int)i == u)
			continue;
		k = which((int)i, 0x50);
		at[k] = (int)i;
		seen |= 1u << k;
		wrong += connected(0x70) || connected(0x72);
	}
	qt_check(seen == 7, "each EEPROM is reached: one behind two multiplexers, two behind one");
	qt_check(!wrong, "afterwards nothing is connected");
	qt_check(apart(at[1], at[2]) && apart(at[2], at[1]) && !connected(0x70) && !connected(0x72),
		 "a channel that is slow to disconnect does not mix with another");
	for (i = wrong = 0; i < 8; i++)
		wrong += set_function(u, i, GPIO_GIO_OUTPUT | GPIO_GIO_HIGH) != UDI_OK || lines(8) != (2u << i) - 1;
	qt_check(!wrong, "the expander drives its lines");
	for (i = seen = 0; i < 4; i++)
		if ((int)i != u)
			seen |= 1u << (which((int)i, 0x50) & 7);
	qt_check(seen == 7 && write_pins(u, 0xff, 0x5a) == UDI_OK && lines(8) == 0x5a, "all in turn");
	i2c_unbind_busy("i2cbus", u, GPIO_GIO_OP_LEVELS, 0, 4);
	qt_check(!connected(0x70) && !connected(0x72), "nothing is left connected");
}

/* ---- cases ----------------------------------------------------------------------------- */

static const struct qt_device
	max7310_i2c = QT_I2C_ASPEED(QT_STRING("^i2c_slave0", "maxim,max7310@20"),
				    QT_STRING("^i2c_slave1", "maxim,max7310@21")),
	pca9552_i2c = QT_I2C_ASPEED(QT_STRING("^i2c_slave0", "nxp,pca9552@60")),
	sunxi_i2c = QT_I2C_SUNXI(QT_STRING("^i2c_slave0", "maxim,max7310@20"),
				 QT_STRING("^i2c_slave1", "nxp,pca9552@60")),
	low_i2c = QT_I2C_ASPEED(QT_STRING("^i2c_slave0", "nxp,pca9548@70"),
				QT_STRING("^i2c_slave1", "test,rom@70.0.50"),
				QT_STRING("^i2c_slave2", "test,rom@70.1.50"),
				QT_STRING("^i2c_slave3", "test,rom@70.2.50"),
				QT_STRING("^i2c_slave4", "test,rom@70.3.50")),
	high_i2c = QT_I2C_ASPEED(QT_STRING("^i2c_slave0", "nxp,pca9548@70"),
				 QT_STRING("^i2c_slave1", "test,rom@70.4.50"),
				 QT_STRING("^i2c_slave2", "test,rom@70.5.50"),
				 QT_STRING("^i2c_slave3", "test,rom@70.6.50"),
				 QT_STRING("^i2c_slave4", "test,rom@70.7.50")),
	pca9546_i2c = QT_I2C_ASPEED(QT_STRING("^i2c_slave0", "nxp,pca9546@77"),
				    QT_STRING("^i2c_slave1", "test,rom@77.0.50"),
				    QT_STRING("^i2c_slave2", "test,rom@77.1.50"),
				    QT_STRING("^i2c_slave3", "test,rom@77.2.50"),
				    QT_STRING("^i2c_slave4", "test,rom@77.3.50"),
				    /* It has no such channel. */
				    QT_STRING("^i2c_slave5", "test,rom@77.4.50")),
	nested_i2c = QT_I2C_ASPEED(QT_STRING("^i2c_slave0", "nxp,pca9548@70"),
				   QT_STRING("^i2c_slave1", "nxp,pca9546@72"),
				   QT_STRING("^i2c_slave2", "nxp,pca9546@70.7.71"),
				   QT_STRING("^i2c_slave3", "test,rom@70.7.71.2.50"),
				   QT_STRING("^i2c_slave4", "maxim,max7310@70.7.71.2.20"),
				   QT_STRING("^i2c_slave5", "test,rom@70.1.50"),
				   QT_STRING("^i2c_slave6", "test,rom@72.1.50"));

#define BUS "aspeed.i2c.bus.15"
#define ROM(n, bus) \
	"-drive", "if=none,id=rom" #n ",format=raw,file={dir}/" #n ".img", \
	"-device", "at24c-eeprom,bus=" bus ",address=0x50,rom-size=4096,drive=rom" #n
#define FOUR_ROMS(a, b, c, d) \
	ROM(0, BUS "/mux/i2c." #a), ROM(1, BUS "/mux/i2c." #b), ROM(2, BUS "/mux/i2c." #c), ROM(3, BUS "/mux/i2c." #d)
#define LINES_OF(device) { .path = device, .output = "unnamed-gpio-out" }

const struct qt_case qt_cases[] = {
	{ .name = "max7310", .board = &i2c_ast2600, .devices = QT_DEVICES(&max7310_i2c), .run = max7310,
	  .intercept = LINES_OF(EXPANDER), .args = QT_LIST("-device", "max7310,bus=" BUS ",address=0x20,id=expander") },
	{ .name = "pca9552", .board = &i2c_ast2600, .devices = QT_DEVICES(&pca9552_i2c), .run = pca9552,
	  .intercept = LINES_OF(LEDS), .args = QT_LIST("-device", "pca9552,bus=" BUS ",address=0x60,id=leds") },
	{ .name = "sunxi", .board = &i2c_orangepi, .devices = QT_DEVICES(&sunxi_i2c), .run = sunxi,
	  .args = QT_LIST("-device", "max7310,bus=i2c,address=0x20,id=expander",
			  "-device", "pca9552,bus=i2c,address=0x60,id=leds") },
	{ .name = "pca9548-low", .board = &i2c_ast2600, .devices = QT_DEVICES(&low_i2c), .prepare = prepare, .run = pca9548,
	  .args = QT_LIST("-device", "pca9548,bus=" BUS ",address=0x70,name=mux", FOUR_ROMS(0, 1, 2, 3)) },
	{ .name = "pca9548-high", .board = &i2c_ast2600, .devices = QT_DEVICES(&high_i2c), .prepare = prepare, .run = pca9548,
	  .args = QT_LIST("-device", "pca9548,bus=" BUS ",address=0x70,name=mux", FOUR_ROMS(4, 5, 6, 7)) },
	{ .name = "pca9546", .board = &i2c_ast2600, .devices = QT_DEVICES(&pca9546_i2c), .prepare = prepare, .run = pca9546,
	  .args = QT_LIST("-device", "pca9546,bus=" BUS ",address=0x77,name=mux", FOUR_ROMS(0, 1, 2, 3)) },
	{ .name = "nested", .board = &i2c_ast2600, .devices = QT_DEVICES(&nested_i2c), .prepare = prepare, .run = nested,
	  .intercept = LINES_OF(EXPANDER),
	  .args = QT_LIST("-device", "pca9548,bus=" BUS ",address=0x70,name=mux",
			  "-device", "pca9546,bus=" BUS ",address=0x72,name=beside",
			  "-device", "pca9546,bus=" BUS "/mux/i2c.7,address=0x71,name=behind",
			  ROM(0, BUS "/mux/i2c.7/behind/i2c.2"), ROM(1, BUS "/mux/i2c.1"), ROM(2, BUS "/beside/i2c.1"),
			  "-device", "max7310,bus=" BUS "/mux/i2c.7/behind/i2c.2,address=0x20,id=expander") },
	{0}
};
