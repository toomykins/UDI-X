/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_sifive_gpio. qtest reports the level of each output of QEMU's model and
 * drives its inputs, so the test sees the pins from outside. */
#include <string.h>
#include <udi.h>
#include "../common/gpio/gpio_gio.h"
#include "sifive.h"
#include "mk_gio.h"

#define INPUT_VAL	0x00
#define INPUT_EN	0x04
#define OUTPUT_EN	0x08
#define OUTPUT_VAL	0x0c
#define PUE		0x10
#define IOF_EN		0x38
#define IOF_SEL		0x3c
#define OUT_XOR		0x40

#define ALT0	GPIO_GIO_ALT(0)
#define ALT1	GPIO_GIO_ALT(1)

static unsigned count;			/* of the pins */
static bool iof;			/* they have other functions */
static uint32_t all;

/* On sifive_u, as on the real board, a low level on pin 10 resets the machine. */
#define RESET_PIN	10
static uint32_t usable;			/* all others */

static unsigned request(unsigned op, uint32_t lo, uint32_t hi, void *data, unsigned size)
{
	return mk_gio(0, op, (uint64_t)hi << 32 | lo, data, size, 10);
}

static unsigned set_function(unsigned pin, unsigned function)
{
	return request(GPIO_GIO_OP_SET_FUNCTION, pin, function, NULL, 0);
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

	for (p = 0; p < count; p++)
		v |= (uint32_t)qt_line_level(p) << p;
	return v;
}

static bool bound(const char *when)
{
	count = !strcmp(DEVICE->name, "gpio-e") ? 32 : 16;
	iof = count == 32;
	all = count == 32 ? ~0u : (1u << count) - 1;
	usable = count == 32 ? all : all & ~(1u << RESET_PIN);
	return qt_check(qt_bound("sfgpio") == 1 && mk_gio_units() == 1, "driver and client are bound %s", when);
}

/* ---- what the pins should be ---------------------------------------------- */

static struct { unsigned function; bool in, out, pull, port, line; } pin[32];

/* An output shows its level, and it shows on the line. */
static void settle(unsigned p)
{
	if (pin[p].out)
		pin[p].line = pin[p].port;
}

static bool as_expected(void)
{
	uint32_t in = 0, out = 0, port = 0, pue = 0, en = 0, sel = 0, line = 0, level = 0, bit;
	unsigned p;

	if (qt_fault("other-writer"))
		POKE(OUTPUT_VAL, REG(OUTPUT_VAL) ^ 1 << 5);
	for (p = 0, bit = 1; p < count; p++, bit <<= 1) {
		in |= pin[p].in ? bit : 0;
		out |= pin[p].out ? bit : 0;
		port |= pin[p].port ? bit : 0;
		pue |= pin[p].pull ? bit : 0;
		en |= pin[p].function >= ALT0 ? bit : 0;
		sel |= REG(IOF_SEL) & bit;
		if (pin[p].function >= ALT0 && !(sel & bit) != (pin[p].function == ALT0))
			return false;
		line |= pin[p].line ? bit : 0;
		level |= pin[p].in && (pin[p].out ? pin[p].port : pin[p].pull) ? bit : 0;
	}
	if (REG(INPUT_EN) == in && REG(OUTPUT_EN) == out && REG(OUTPUT_VAL) == port && REG(PUE) == pue &&
	    REG(IOF_EN) == en && lines() == line && levels() == level)
		return true;
	qt_log("lines %08x for %08x, levels %08x for %08x, output_en %08x for %08x, iof_en %08x for %08x",
	       lines(), line, levels(), level, REG(OUTPUT_EN), out, REG(IOF_EN), en);
	return false;
}

/* ---- cases ------------------------------------------------------------------ */

#define STEPS	600

static bool random_step(const uint8_t *r)
{
	unsigned p = r[1] % count, status;
	uint32_t mask, value;
	bool high = r[2] & 1;

	switch (r[0] % 8) {
	case 0: case 1: case 2:
		memcpy(&mask, r + 4, 4);
		memcpy(&value, r + 8, 4);
		mask &= all;
		status = write_pins(mask, value);
		for (p = 0; p < count; p++)
			if (mask >> p & 1) {
				pin[p].port = value >> p & 1;
				settle(p);
			}
		break;
	case 3: case 4:
		if (!(usable >> p & 1))
			p++;
		status = set_function(p, GPIO_GIO_OUTPUT | (high ? GPIO_GIO_HIGH : 0));
		pin[p].function = GPIO_GIO_OUTPUT;
		pin[p].in = pin[p].out = true;
		pin[p].port = high;
		settle(p);
		break;
	case 5:
		status = set_function(p, GPIO_GIO_INPUT);
		pin[p].function = GPIO_GIO_INPUT;
		pin[p].in = true;
		pin[p].out = false;
		break;
	case 6:
		status = set_pull(p, high ? GPIO_GIO_PULL_UP : GPIO_GIO_PULL_NONE);
		pin[p].pull = high;
		break;
	default:
		status = set_function(p, high ? ALT1 : ALT0);
		if (!iof)
			return status == UDI_STAT_NOT_UNDERSTOOD && as_expected();
		pin[p].function = high ? ALT1 : ALT0;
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
	qt_check(mk_gio_size(0) == count, "the controller has %lu pins", mk_gio_size(0));
	qt_check(as_expected() && REG(INPUT_EN) == 0, "binding changes nothing");

	for (p = n = 0; p < count; p++) {
		if (!(usable >> p & 1))
			continue;
		n += set_function(p, GPIO_GIO_OUTPUT) == UDI_OK && function_of(p) == GPIO_GIO_OUTPUT;
		pin[p].function = GPIO_GIO_OUTPUT;
		pin[p].in = pin[p].out = true;
	}
	good = count == 32 ? 32 : 15;
	qt_check(n == good && as_expected(), "%u pins are outputs and low", n);
	for (p = n = 0; p < count; p++)
		n += (usable >> p & 1) && write_pins(1u << p, ~0u) == UDI_OK && lines() == 1u << p && levels() == 1u << p &&
			write_pins(1u << p, 0) == UDI_OK && lines() == 0;
	qt_check(n == good, "%u pins go high and low one by one", n);
	n = write_pins(all, pattern) == UDI_OK && lines() == (pattern & usable) && levels() == (pattern & usable) &&
		write_pins(all, ~pattern) == UDI_OK && lines() == (~pattern & usable);
	qt_check(n, "patterns are on all pins at once");
	n = write_pins(all, 0) == UDI_OK;
	qt_check(n && as_expected(), "all pins are low again");

	qt_pattern(random, sizeof random, 0x540);
	for (i = good = 0; i < STEPS; i++)
		good += random_step(random[i]);
	for (p = n = 0; p < count; p++)
		n += function_of(p) == pin[p].function;
	qt_check(good == STEPS && n == count, "after %u of %u random steps all pins are right", good, STEPS);

	/* Firmware may have inverted a pin. Levels are those on the pin. */
	n = set_function(2, GPIO_GIO_OUTPUT) == UDI_OK;
	POKE(OUT_XOR, 1 << 2);
	n += qt_line_level(2) && (levels() & 1 << 2) && write_pins(1 << 2, 0) == UDI_OK && !qt_line_level(2) &&
		!(levels() & 1 << 2) && set_function(2, GPIO_GIO_OUTPUT | GPIO_GIO_HIGH) == UDI_OK && qt_line_level(2);
	/* And an output whose input is off. */
	POKE(INPUT_EN, REG(INPUT_EN) & ~(1u << 2));
	n += (levels() & 1 << 2) && write_pins(1 << 2, 0) == UDI_OK && !(levels() & 1 << 2);
	qt_check(n == 3, "an inverted output has the right level");

	before = lines();
	n = REG(OUTPUT_EN);
	qt_unbind("sfgpio");
	qt_check(lines() == before && REG(OUTPUT_EN) == n, "unbinding changes no pin");
	qt_rescan();
	if (bound("again"))
		qt_check(lines() == before && REG(OUTPUT_EN) == n, "nor does binding");

	if (usable == all)
		return;
	/* The level comes before the direction, or this would be a reset. */
	n = set_function(RESET_PIN, GPIO_GIO_OUTPUT | GPIO_GIO_HIGH) == UDI_OK;
	qt_run(1000);
	qt_check(n && REG(OUTPUT_EN) & 1 << RESET_PIN && !qt_qmp_event("RESET"), "the reset pin goes high without a glitch");
	n = write_pins(1 << RESET_PIN, 0) == UDI_OK;
	qt_run(1000);
	qt_check(n && qt_qmp_event("RESET") && !REG(OUTPUT_EN), "and a low level on it resets the machine");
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
		{ GPIO_GIO_OP_SET_FUNCTION, 3, GPIO_GIO_ALT(2), 0, UDI_STAT_NOT_UNDERSTOOD },
		{ GPIO_GIO_OP_SET_FUNCTION, 3, GPIO_GIO_HIGH, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ GPIO_GIO_OP_SET_PULL, 3, GPIO_GIO_PULL_DOWN, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ GPIO_GIO_OP_SET_PULL, 32, GPIO_GIO_PULL_UP, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0, 0, 4, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_CUSTOM + 5, 0, 0, 0, UDI_STAT_NOT_SUPPORTED },
	};
	uint8_t data[8] = { 0 };
	unsigned p, i, n;
	uint32_t value;

	if (!bound("at first"))
		return;
	for (i = n = 0; i < sizeof bad / sizeof *bad; i++)
		n += request(bad[i].op, bad[i].lo, bad[i].hi, data, bad[i].size) == bad[i].status;
	qt_check(n == i, "%u of %u impossible requests are refused", n, i);
	/* A pin that does not exist, among others that do. */
	n = count == 32 || write_pins(1u << count | 1, 1) == UDI_STAT_NOT_UNDERSTOOD;
	qt_check(n && !REG(OUTPUT_VAL) && !REG(OUTPUT_EN) && !REG(PUE), "and change nothing");

	for (p = n = 0; p < count; p++)
		n += set_pull(p, GPIO_GIO_PULL_UP) == UDI_OK;
	qt_check(n == count && levels() == 0, "reset leaves the inputs off");
	for (p = n = 0; p < count; p++)
		n += set_function(p, GPIO_GIO_INPUT) == UDI_OK && levels() == (2u << p) - 1 && function_of(p) == GPIO_GIO_INPUT;
	qt_check(n == count, "%u open inputs are pulled up", n);
	for (p = n = 0; p < count; p++)
		n += set_pull(p, GPIO_GIO_PULL_NONE) == UDI_OK && levels() == (all & ~((2u << p) - 1));
	qt_check(n == count, "%u no longer", n);

	/* The board drives them. */
	for (i = n = 0; i < 40; i++) {
		qt_pattern(&value, sizeof value, 0x310 + i);
		for (p = 0; p < count; p++)
			qt_set_line("/machine/soc", NULL, p, value >> p & 1);
		if (qt_fault("changed-input"))
			qt_set_line("/machine/soc", NULL, 9, !(value >> 9 & 1));
		n += levels() == (value & all);
	}
	qt_check(n == 40, "%u patterns on the inputs are read", n);
	/* The latch may change behind an input. The pin does not. */
	qt_check(write_pins(all, ~value) == UDI_OK && levels() == (value & all) && REG(OUTPUT_VAL) == (~value & all),
		 "a write does not reach inputs");
	qt_unbind("sfgpio");

	/* An absent block, and one with bits where no pins are. */
	qt_inject(DEVICE->name, 0, INPUT_EN, count == 32 ? 0 : 1 << 20, 1);
	qt_rescan();
	qt_check(qt_injections_left() == 0 && qt_bound("sfgpio") == (count == 32), "%s",
		 count == 32 ? "the registers are read at bind" : "a block with more pins than it should have is refused");
	qt_rescan();
	bound("in the end");
}

/* The first twelve pins that can be outputs. */
#define NTH(i)	((i) + ((i) >= RESET_PIN))

/* Unbind when the main loop has run this often since the requests were made. */
static bool unbind_after(unsigned passes, unsigned *served)
{
	static uint8_t b[MK_GIO_SLOTS][8];
	unsigned status, i, n = 0, ended = 0;
	bool right = true;

	write_pins(all, 0);
	memset(b, 0, sizeof b);
	for (i = 0; i < MK_GIO_SLOTS; i++) {
		b[i][NTH(i) / 8] = b[i][4 + NTH(i) / 8] = (uint8_t)(1 << NTH(i) % 8);
		n += !mk_gio_start(0, (int)i, GPIO_GIO_OP_WRITE, 0, b[i], 8);
	}
	while (passes--)
		qt_poll();
	qt_unbind_start("sfgpio");
	if (n != MK_GIO_SLOTS || !QT_WAIT(qt_unbound(), 100))
		return false;
	for (i = *served = 0; i < MK_GIO_SLOTS; i++) {
		status = ~0u;
		mk_gio_done(0, (int)i, &status, NULL);
		*served += status == UDI_OK;
		ended += status == UDI_STAT_TERMINATED;
		right &= qt_line_level(NTH(i)) == (status == UDI_OK);
	}
	return right && *served + ended == MK_GIO_SLOTS;
}

void gpio_inflight(void)
{
	unsigned status, served = 0, i, n = 0;

	if (!bound("to the one good description of three"))
		return;
	for (i = 0; i < MK_GIO_SLOTS; i++)
		n += !mk_gio_start(0, (int)i, GPIO_GIO_OP_SET_FUNCTION, (uint64_t)GPIO_GIO_OUTPUT << 32 | NTH(i),
				   NULL, 0);
	for (i = 0; i < MK_GIO_SLOTS; i++)
		served += QT_WAIT(mk_gio_done(0, (int)i, &status, NULL), 10) && status == UDI_OK;
	qt_check(n == MK_GIO_SLOTS && served == n && REG(OUTPUT_EN) == 0x1bff, "%u requests at once make %u outputs",
		 n, served);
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

/* Too few registers, and more pins than a register has bits. */
const struct qt_device gpio_cut = {
	.name = "cut", .compatible = { "sifive,gpio0" },
	.regs = { { .base = FU540_GPIO, .size = 0x40, .widths = 4 } },
};
const struct qt_device gpio_wide = {
	.name = "wide", .compatible = { "sifive,gpio0" }, .attrs = { QT_U32("plat_ngpios", 33) },
	.regs = { { .base = FU540_GPIO, .size = 0x1000, .widths = 4 } },
};
