/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_nrf51_gpio. qtest reports the level of each output of QEMU's model and
 * drives its inputs, so the test sees the pins from outside. */
#include <string.h>
#include <udi.h>
#include "../common/gpio/gpio_gio.h"
#include "nrf51.h"
#include "mk_gio.h"

#define OUT	0x504
#define DIR	0x514
#define CNF(p)	(0x700 + 4 * (p))
#define PINS	32

static unsigned request(unsigned op, uint32_t lo, uint32_t hi, void *data, unsigned size)
{
	return mk_gio(0, op, (uint64_t)hi << 32 | lo, data, size, 10);
}

/* Which pin became an output, and the level that it had at that moment */
static unsigned opened = PINS, first_level, glitches;
static void watch(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	(void)width;
	if (write && offset >= CNF(0) && offset < CNF(PINS) && bytes[0] & 1) {
		opened = (offset - CNF(0)) / 4;
		first_level = REG(OUT) >> opened & 1;
	}
}
const struct qt_device gpio_watched = {
	.name = "gpio", .compatible = { "nordic,nrf-gpio" }, .attrs = { QT_U32("plat_ngpios", 32) },
	.regs = { { .base = NRF51_GPIO, .size = 0x1000, .widths = 4, .extra = watch } },
};

static unsigned set_function(unsigned pin, unsigned function)
{
	unsigned status;

	opened = PINS;
	status = request(GPIO_GIO_OP_SET_FUNCTION, pin, function, NULL, 0);
	glitches += opened == pin && first_level != (REG(OUT) >> pin & 1);
	return status;
}

static unsigned set_pull(unsigned pin, unsigned pull)
{
	return request(GPIO_GIO_OP_SET_PULL, pin, pull, NULL, 0);
}

static unsigned function_of(unsigned pin)
{
	uint8_t b[4];

	return request(GPIO_GIO_OP_FUNCTION, pin, 0, b, 4) == UDI_OK && !b[1] && !b[2] && !b[3] ? b[0] : ~0u;
}

static unsigned write_pins(uint32_t mask, uint32_t levels)
{
	uint8_t b[8];
	unsigned i;

	for (i = 0; i < 4; i++) {
		b[i] = (uint8_t)(mask >> 8 * i);
		b[4 + i] = (uint8_t)(levels >> 8 * i);
	}
	return request(GPIO_GIO_OP_WRITE, 0, 0, b, 8);
}

static uint32_t levels(void)
{
	uint8_t b[4];

	if (request(GPIO_GIO_OP_LEVELS, 0, 0, b, 4) != UDI_OK)
		qt_fatal("the driver does not tell the levels");
	return (uint32_t)b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;
}

static uint32_t lines(void)
{
	uint32_t v = 0;
	unsigned p;

	for (p = 0; p < PINS; p++)
		v |= (uint32_t)qt_line_level(p) << p;
	return v;
}

static bool bound(const char *when)
{
	return qt_check(qt_bound("nrf51gpio") == 1 && mk_gio_units() == 1, "driver and client are bound %s", when);
}

/* ---- what the pins should be ---------------------------------------------- */

static struct { bool in, out, port; unsigned pull; bool level; } pin[PINS];

/* An open input keeps its last level in the model. */
static void settle(unsigned p)
{
	if (pin[p].out)
		pin[p].level = pin[p].port;
	else if (pin[p].pull != GPIO_GIO_PULL_NONE)
		pin[p].level = pin[p].pull == GPIO_GIO_PULL_UP;
}

static bool as_expected(void)
{
	static const uint32_t pull_bits[] = { 0, 0xc, 0x4 };
	uint32_t in = 0, port = 0, dir = 0, driven = 0, line = 0, bit;
	unsigned p, bad = 0;

	if (qt_fault("other-writer"))
		POKE(OUT, REG(OUT) ^ 1 << 5);
	for (p = 0, bit = 1; p < PINS; p++, bit <<= 1) {
		in |= pin[p].in && pin[p].level ? bit : 0;
		port |= pin[p].port ? bit : 0;
		dir |= pin[p].out ? bit : 0;
		bad += REG(CNF(p)) != (pull_bits[pin[p].pull] | (pin[p].in ? 0 : 2) | pin[p].out);
		if (pin[p].out || (pin[p].in && pin[p].pull != GPIO_GIO_PULL_NONE)) {
			driven |= bit;
			line |= pin[p].level ? bit : 0;
		}
	}
	if (!bad && REG(OUT) == port && REG(DIR) == dir && (lines() & driven) == line && levels() == in)
		return true;
	qt_log("lines %08x for %08x, levels %08x for %08x, out %08x for %08x, dir %08x for %08x, %u configurations wrong",
	       lines() & driven, line, levels(), in, REG(OUT), port, REG(DIR), dir, bad);
	return false;
}

/* ---- cases ------------------------------------------------------------------ */

#define STEPS	600

static bool random_step(const uint8_t *r)
{
	unsigned p = r[1] % PINS, status;
	uint32_t mask, value;
	bool high = r[2] & 1;

	switch (r[0] % 8) {
	case 0: case 1: case 2:
		memcpy(&mask, r + 4, 4);
		memcpy(&value, r + 8, 4);
		status = write_pins(mask, value);
		for (p = 0; p < PINS; p++)
			if (mask >> p & 1) {
				pin[p].port = value >> p & 1;
				settle(p);
			}
		break;
	case 3: case 4:
		status = set_function(p, GPIO_GIO_OUTPUT | (high ? GPIO_GIO_HIGH : 0));
		pin[p].in = pin[p].out = true;
		pin[p].port = high;
		settle(p);
		break;
	case 5:
		status = set_function(p, GPIO_GIO_INPUT);
		pin[p].in = true;
		pin[p].out = false;
		settle(p);
		break;
	default:
		status = set_pull(p, r[3] % 3);
		pin[p].pull = r[3] % 3;
		settle(p);
	}
	return status == UDI_OK && as_expected();
}

void gpio_pins(void)
{
	uint8_t random[STEPS][12];
	unsigned p, i, n, good;
	uint32_t before;
	const uint32_t pattern = 0x5a5ac3c3;

	if (!bound("at first"))
		return;
	qt_check(mk_gio_size(0) == PINS, "the port has %lu pins", mk_gio_size(0));
	qt_check(as_expected(), "binding changes nothing");

	for (p = n = 0; p < PINS; p++) {
		n += set_function(p, GPIO_GIO_OUTPUT) == UDI_OK && function_of(p) == GPIO_GIO_OUTPUT;
		pin[p].in = pin[p].out = true;
	}
	qt_check(n == PINS && as_expected(), "%u pins are outputs and low", n);
	for (p = n = 0; p < PINS; p++)
		n += write_pins(1u << p, ~0u) == UDI_OK && lines() == 1u << p && levels() == 1u << p &&
			write_pins(1u << p, 0) == UDI_OK && lines() == 0;
	qt_check(n == PINS, "%u pins go high and low one by one", n);
	n = write_pins(~0u, pattern) == UDI_OK && lines() == pattern && levels() == pattern &&
		write_pins(~0u, ~pattern) == UDI_OK && lines() == ~pattern;
	qt_check(n, "patterns are on all pins at once");
	n = write_pins(~0u, 0) == UDI_OK;
	qt_check(n && as_expected(), "all pins are low again");

	qt_pattern(random, sizeof random, 0x511);
	for (i = good = 0; i < STEPS; i++)
		good += random_step(random[i]);
	for (p = n = 0; p < PINS; p++)
		n += function_of(p) == (pin[p].out ? GPIO_GIO_OUTPUT : GPIO_GIO_INPUT);
	qt_check(good == STEPS && n == PINS, "after %u of %u random steps all pins are right", good, STEPS);
	qt_check(!glitches, "%u pins became outputs with another level first", glitches);

	/* Firmware's output with a disconnected input, strong drive and SENSE */
	n = write_pins(1 << 7, 1 << 7) == UDI_OK;
	POKE(CNF(7), 0x30303);
	n += (levels() & 1 << 7) && write_pins(1 << 7, 0) == UDI_OK && !(levels() & 1 << 7);
	n += set_function(7, GPIO_GIO_OUTPUT) == UDI_OK && REG(CNF(7)) == 0x30301;
	n += set_pull(7, GPIO_GIO_PULL_DOWN) == UDI_OK && REG(CNF(7)) == 0x30305;
	qt_check(n == 4, "an output without an input has the right level, and drive and SENSE stay");

	before = lines();
	n = REG(DIR);
	qt_unbind("nrf51gpio");
	qt_check(lines() == before && REG(DIR) == n, "unbinding changes no pin");
	qt_rescan();
	if (bound("again"))
		qt_check(lines() == before && REG(DIR) == n, "nor does binding");
}

void gpio_inputs(void)
{
	static const struct { unsigned op; uint32_t lo, hi; unsigned size; udi_status_t status; } bad[] = {
		{ GPIO_GIO_OP_LEVELS, 1, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ GPIO_GIO_OP_LEVELS, 0, 1, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ GPIO_GIO_OP_LEVELS, 0, 0, 5, UDI_STAT_NOT_UNDERSTOOD },
		{ GPIO_GIO_OP_WRITE, 1, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ GPIO_GIO_OP_WRITE, 0, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ GPIO_GIO_OP_WRITE, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ GPIO_GIO_OP_FUNCTION, 32, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ GPIO_GIO_OP_SET_FUNCTION, 32, GPIO_GIO_OUTPUT, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ GPIO_GIO_OP_SET_FUNCTION, 0xffffffff, GPIO_GIO_OUTPUT, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ GPIO_GIO_OP_SET_FUNCTION, 3, GPIO_GIO_ALT(0), 0, UDI_STAT_NOT_UNDERSTOOD },
		{ GPIO_GIO_OP_SET_FUNCTION, 3, GPIO_GIO_HIGH, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ GPIO_GIO_OP_SET_FUNCTION, 3, GPIO_GIO_OUTPUT, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ GPIO_GIO_OP_SET_PULL, 3, 3, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ GPIO_GIO_OP_SET_PULL, 32, GPIO_GIO_PULL_UP, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0, 0, 4, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_CUSTOM + 5, 0, 0, 0, UDI_STAT_NOT_SUPPORTED },
	};
	uint8_t data[8] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
	unsigned p, i, n;
	uint32_t value;

	if (!bound("at first"))
		return;
	for (i = n = 0; i < sizeof bad / sizeof *bad; i++)
		n += request(bad[i].op, bad[i].lo, bad[i].hi, data, bad[i].size) == bad[i].status;
	qt_check(n == i && as_expected(), "%u of %u impossible requests are refused and change nothing", n, i);

	for (p = n = 0; p < PINS; p++)
		n += set_pull(p, GPIO_GIO_PULL_UP) == UDI_OK;
	qt_check(n == PINS && levels() == 0, "reset leaves the inputs off");
	for (p = n = 0; p < PINS; p++)
		n += set_function(p, GPIO_GIO_INPUT) == UDI_OK && levels() == (p == 31 ? ~0u : (2u << p) - 1) &&
			function_of(p) == GPIO_GIO_INPUT;
	qt_check(n == PINS, "%u open inputs are pulled up", n);
	for (p = n = 0; p < PINS; p++)
		n += set_pull(p, GPIO_GIO_PULL_DOWN) == UDI_OK && levels() == (p == 31 ? 0 : ~0u << (p + 1));
	qt_check(n == PINS, "%u are pulled down", n);

	/* The board drives them. */
	for (i = n = 0; i < 40; i++) {
		qt_pattern(&value, sizeof value, 0x310 + i);
		for (p = 0; p < PINS; p++)
			qt_set_line("/machine/nrf51", NULL, p, value >> p & 1);
		if (qt_fault("changed-input"))
			qt_set_line("/machine/nrf51", NULL, 9, !(value >> 9 & 1));
		n += levels() == value;
	}
	qt_check(n == 40, "%u patterns on the inputs are read", n);
	/* The latch may change behind an input. The pin does not. */
	qt_check(write_pins(~0u, ~value) == UDI_OK && levels() == value && REG(OUT) == ~value, "a write does not reach inputs");

	/* An absent block */
	qt_inject(DEVICE->name, 0, CNF(3), ~0u, 3);
	n = request(GPIO_GIO_OP_LEVELS, 0, 0, data, 4) == UDI_STAT_HW_PROBLEM;
	n += request(GPIO_GIO_OP_FUNCTION, 3, 0, data, 4) == UDI_STAT_HW_PROBLEM;
	n += set_function(3, GPIO_GIO_OUTPUT) == UDI_STAT_HW_PROBLEM;
	qt_check(n == 3 && !qt_injections_left() && REG(DIR) == 0 && REG(OUT) == ~value, "%u requests fail when nothing answers", n);
	qt_check(levels() == value, "and work again");
	qt_unbind("nrf51gpio");
	qt_inject(DEVICE->name, 0, CNF(0), ~0u, ~0u);
	qt_rescan();
	qt_run(1000);
	qt_check(!qt_bound("nrf51gpio") && !mk_gio_units(), "an absent port is refused");
	qt_inject(DEVICE->name, 0, CNF(0), 0, 0);
	qt_rescan();
	bound("in the end");
}

/* Unbind when the main loop has run this often since the requests were made. */
static bool unbind_after(unsigned passes, unsigned *served)
{
	static uint8_t b[MK_GIO_SLOTS][8];
	unsigned status, i, n = 0, ended = 0;
	bool right = true;

	write_pins(0xfff, 0);
	memset(b, 0, sizeof b);
	for (i = 0; i < MK_GIO_SLOTS; i++) {
		b[i][i / 8] = b[i][4 + i / 8] = (uint8_t)(1 << i % 8);
		n += !mk_gio_start(0, (int)i, GPIO_GIO_OP_WRITE, 0, b[i], 8);
	}
	while (passes--)
		qt_poll();
	qt_unbind_start("nrf51gpio");
	if (n != MK_GIO_SLOTS || !QT_WAIT(qt_unbound(), 100))
		return false;
	for (i = *served = 0; i < MK_GIO_SLOTS; i++) {
		status = ~0u;
		mk_gio_done(0, (int)i, &status, NULL);
		*served += status == UDI_OK;
		ended += status == UDI_STAT_TERMINATED;
		right &= qt_line_level(i) == (status == UDI_OK);
	}
	return right && *served + ended == MK_GIO_SLOTS;
}

void gpio_inflight(void)
{
	unsigned status, served = 0, i, n = 0;
	uint8_t b[4] = { 0 };

	if (!qt_check(qt_bound("nrf51gpio") == 2 && mk_gio_units() == 2 && mk_gio_size(1) == 8,
		      "two good descriptions of four are bound, one with %lu pins", mk_gio_size(1)))
		return;
	n = mk_gio(1, GPIO_GIO_OP_SET_FUNCTION, 8, NULL, 0, 10) == UDI_STAT_NOT_UNDERSTOOD;
	n += mk_gio(1, GPIO_GIO_OP_WRITE, 0, (uint8_t[8]){ 1, 1 }, 8, 10) == UDI_STAT_NOT_UNDERSTOOD;
	n += mk_gio(1, GPIO_GIO_OP_SET_FUNCTION, 7, NULL, 0, 10) == UDI_OK;
	qt_check(n == 3 && !REG(OUT), "it has no pin 8");
	for (i = n = 0; i < MK_GIO_SLOTS; i++)
		n += !mk_gio_start(0, (int)i, GPIO_GIO_OP_SET_FUNCTION, (uint64_t)GPIO_GIO_OUTPUT << 32 | i, NULL, 0);
	for (i = 0; i < MK_GIO_SLOTS; i++)
		served += QT_WAIT(mk_gio_done(0, (int)i, &status, NULL), 10) && status == UDI_OK;
	qt_check(n == MK_GIO_SLOTS && served == n && REG(DIR) == 0xfff, "%u requests at once make %u outputs", n, served);
	n = write_pins(0xfff, 0xfff) == UDI_OK && levels() == 0xfff && mk_gio(1, GPIO_GIO_OP_LEVELS, 0, b, 4, 10) == UDI_OK;
	qt_check(n && b[0] == 0xff && !b[1] && !b[2] && !b[3], "the port with 8 pins does not show the others");
	for (i = 0; i < 2; i++) {
		if (i)
			qt_rescan();
		n = unbind_after(i, &served);
		/* In the first round the unbind overtakes them, in the second they
		 * are done before it. */
		qt_check(n && served == (i ? MK_GIO_SLOTS : 0),
			 "unbound with %d requests: %u were served, as the pins show", MK_GIO_SLOTS, served);
	}
}

/* Too few registers, more pins than a register has bits, and only 8 pins. */
const struct qt_device gpio_cut = {
	.name = "cut", .compatible = { "nordic,nrf-gpio" },
	.regs = { { .base = NRF51_GPIO, .size = 0x700, .widths = 4 } },
};
const struct qt_device gpio_wide = {
	.name = "wide", .compatible = { "nordic,nrf-gpio" }, .attrs = { QT_U32("plat_ngpios", 33) },
	.regs = NRF51_REGS(NRF51_GPIO),
};
const struct qt_device gpio_small = {
	.name = "small", .compatible = { "nordic,nrf-gpio" }, .attrs = { QT_U32("plat_ngpios", 8) },
	.regs = NRF51_REGS(NRF51_GPIO),
};
