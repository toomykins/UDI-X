/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_aspeed_gpio against QEMU's models of the AST2400, AST2500, AST2600 (two
 * controllers) and AST1030. The model has a QOM property for each pin. The test
 * reads and sets these through the monitor, so it sees the pins from outside.
 */
#include <stdio.h>
#include <string.h>
#include <udi.h>
#include "../common/gpio/gpio_gio.h"
#include "../udi_aspeed_gpio/aspeed_gpio_gio.h"
#include "qtest.h"
#include "mk_gio.h"

#define BOTH	(ASPEED_GPIO_GIO_RISING | ASPEED_GPIO_GIO_FALLING)
#define BANKS	8

/* Registers, for each bank */
static const unsigned DATA[BANKS] = { 0x000, 0x020, 0x070, 0x078, 0x080, 0x088, 0x1e0, 0x1e8 };
static const unsigned ENABLE[BANKS] = { 0x008, 0x028, 0x098, 0x0e8, 0x118, 0x148, 0x178, 0x1a8 };
#define DIR(b)		(DATA[b] + 4)
#define TYPE0(b)	(ENABLE[b] + 4)
#define TYPE1(b)	(ENABLE[b] + 8)
#define TYPE2(b)	(ENABLE[b] + 12)
#define STATUS(b)	(ENABLE[b] + 16)
#define LATCH(b)	(0xc0 + 4 * (b))
#define SOURCE0		0x60		/* who controls the groups A to D: 1 is the LPC bus */

/* ---- the devices ------------------------------------------------------------- */

struct chip {
	const struct qt_device *device;
	const char *path;
	const char *group;		/* the name of a group of pins, before its letter */
	unsigned pins, count;		/* the last one + 1, and without the gaps */
	uint32_t in[BANKS], out[BANKS];	/* pins that can be this */
};

#define G4	0x1e780000u
#define M4	0x7e780000u
#define GPIO(id, name_, compatible_, base_, size_, irq_, ...) \
	static const struct qt_device id = { .name = name_, .compatible = { compatible_ }, \
		.regs = { { .base = base_, .size = size_, .widths = 4 } }, .irqs = { irq_ }, .attrs = { __VA_ARGS__ } }
/* The sizes are those of the device trees. */
GPIO(g2400, "gpio", "aspeed,ast2400-gpio", G4, 0x1000, QT_LINE(20), {0});
GPIO(g2500, "gpio", "aspeed,ast2500-gpio", G4, 0x200, QT_LINE(20), {0});
GPIO(g2600, "gpio", "aspeed,ast2600-gpio", G4, 0x400, QT_LINE(40), QT_U32("gpio_ngpios", 208));
GPIO(g1v8, "gpio18", "aspeed,ast2600-gpio", G4 + 0x800, 0x800, QT_LINE(11), QT_U32("gpio_ngpios", 36));
GPIO(g1030, "gpio", "aspeed,ast1030-gpio", M4, 0x400, QT_LINE(11), {0});
/* For cases that intercept the pins. Line 0 is the interrupt. */
GPIO(p2400, "gpio", "aspeed,ast2400-gpio", G4, 0x1000, QT_LINE(0), {0});
GPIO(p2500, "gpio", "aspeed,ast2500-gpio", G4, 0x200, QT_LINE(0), {0});
GPIO(p2600, "gpio", "aspeed,ast2600-gpio", G4, 0x400, QT_LINE(0), QT_U32("gpio_ngpios", 208));
GPIO(p1v8, "gpio18", "aspeed,ast2600-gpio", G4 + 0x800, 0x800, QT_LINE(0), QT_U32("gpio_ngpios", 36));
GPIO(p1030, "gpio", "aspeed,ast1030-gpio", M4, 0x400, QT_LINE(0), {0});

/* Do this while the driver unmasks the pins after an interrupt. What it asks of
 * the driver waits until that has sent an event, and so comes before the
 * client's answer to it. */
static void (*meanwhile)(void);

static void unmasking(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	void (*now)(void) = meanwhile;

	if (!now || !write || offset != ENABLE[0] || width != 4 || !(bytes[0] & 1))
		return;
	meanwhile = NULL;
	now();
}
static const struct qt_device hooked = {
	.name = "gpio", .compatible = { "aspeed,ast2500-gpio" },
	.regs = { { .base = G4, .size = 0x200, .widths = 4, .extra = unmasking } }, .irqs = { QT_LINE(20) },
};

#define PATH	"/machine/soc/gpio"
#define PATH18	"/machine/soc/gpio_1_8v"
#define ALL	0xffffffffu
#define C2400(d) { d, PATH, "", 220, 216, { ALL, ALL, ALL, ALL, ALL, ALL, 0xf }, \
		   { ALL, ALL, ALL, ALL, ALL, 0xffff, 0xfffff0f } }
#define C2500(d) { d, PATH, "", 232, 228, { ALL, ALL, ALL, ALL, ALL, ALL, 0xfffffff, 0xff }, \
		   { ALL, ALL, ALL, ALL, ALL, 0xffff, 0xfffffff, 0xff } }
#define C2600(d) { d, PATH, "", 208, 208, { ALL, ALL, ALL, ALL, ALL, ALL, 0xffff }, \
		   { ALL, ALL, ALL, ALL, 0xffffff, 0xffffff00, 0xffff } }
#define C1V8(d)  { d, PATH18, "18", 36, 36, { ALL, 0xf }, { ALL, 0xf } }
#define C1030(d) { d, PATH, "", 168, 151, { ALL, ALL, ALL, 0xffffff3f, 0xff060c1f, 0xff }, \
		   { ALL, ALL, ALL, 0xffffff3f, 0x60c1f, 0 } }
static const struct chip chips[] = {
	C2400(&g2400), C2500(&g2500), C2600(&g2600), C1V8(&g1v8), C1030(&g1030),
	C2400(&p2400), C2500(&p2500), C2600(&p2600), C1V8(&p1v8), C1030(&p1030),
	C2500(&hooked),
};

static const struct chip *chip;		/* the one under test */

static const struct chip *chip_of(const struct qt_device *d)
{
	unsigned i;

	for (i = 0; i < sizeof chips / sizeof chips[0]; i++)
		if (chips[i].device == d)
			return &chips[i];
	qt_fatal("unknown device %s", d->name);
}

static unsigned banks(void) { return (chip->pins + 31) / 32; }
static uint32_t exist(unsigned b) { return chip->in[b] | chip->out[b]; }
static bool is(const uint32_t *set, unsigned p) { return p < chip->pins && (set[p / 32] >> p % 32 & 1); }
static bool exists(unsigned p) { return is(chip->in, p) || is(chip->out, p); }

static uint32_t reg(unsigned offset)
{
	return (uint32_t)qt_read(chip->device->regs[0].base + offset, 4, QT_LITTLE);
}
static void set_reg(unsigned offset, uint32_t value)
{
	qt_write(chip->device->regs[0].base + offset, 4, QT_LITTLE, value);
}

/* ---- the pins from outside --------------------------------------------------------- */

static const char *pin_name(unsigned p)
{
	static char name[16];
	unsigned g = p / 8;

	if (g < 26)
		snprintf(name, sizeof name, "gpio%s%c%u", chip->group, 'A' + g, p % 8);
	else
		snprintf(name, sizeof name, "gpioA%c%u", 'A' + g - 26, p % 8);
	return name;
}

static bool outside(unsigned p)
{
	return strstr(qt_qmp("{\"execute\": \"qom-get\", \"arguments\": {\"path\": \"%s\", \"property\": \"%s\"}}",
			     chip->path, pin_name(p)), "true") != NULL;
}

/* The model ignores it if the pin is an output. */
static void drive(unsigned p, bool level)
{
	qt_qmp("{\"execute\": \"qom-set\", \"arguments\": {\"path\": \"%s\", \"property\": \"%s\", \"value\": %s}}",
	       chip->path, pin_name(p), level ? "true" : "false");
}

/* The model's outputs are the interrupt and the pins that exist. */
static unsigned line_of(unsigned p)
{
	unsigned i, n = 1;

	for (i = 0; i < p; i++)
		n += exists(i);
	return n;
}

/* ---- requests ------------------------------------------------------------- */

static int unit;			/* of the client */

static unsigned request(unsigned op, uint32_t lo, uint32_t hi, void *data, unsigned size)
{
	return mk_gio(unit, op, (uint64_t)hi << 32 | lo, data, size, 10);
}
static unsigned set_function(unsigned p, unsigned function)
{
	return request(GPIO_GIO_OP_SET_FUNCTION, p, function, NULL, 0);
}
static unsigned set_edges(unsigned p, unsigned edges)
{
	return request(ASPEED_GPIO_GIO_OP_SET_EDGES, p, edges, NULL, 0);
}

/* The one word that an operation returns, or something no operation does. */
static uint32_t word(unsigned op, uint32_t lo)
{
	uint8_t b[4] = { 0xaa, 0xaa, 0xaa, 0xaa };

	if (request(op, lo, 0, b, 4) != UDI_OK)
		return 0xdeadbeef;
	return b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;
}
static uint32_t function_of(unsigned p) { return word(GPIO_GIO_OP_FUNCTION, p); }
static uint32_t levels(unsigned b) { return word(GPIO_GIO_OP_LEVELS, b); }

static void put32(uint8_t *b, uint32_t v)
{
	unsigned i;

	for (i = 0; i < 4; i++)
		b[i] = (uint8_t)(v >> 8 * i);
}

static unsigned write_pins(unsigned bank, uint32_t mask, uint32_t value)
{
	uint8_t b[8];

	put32(b, mask);
	put32(b + 4, value);
	return request(GPIO_GIO_OP_WRITE, bank, 0, b, 8);
}

static bool bound(const char *when)
{
	chip = chip_of(qt_case->devices[0]);
	return qt_check(qt_bound("aspeedgpio") == 1 && mk_gio_units() == 1, "driver and client are bound %s", when);
}

/* ---- what the pins should be ------------------------------------------------ */

/* The test's own record of the controller. */
static struct { uint32_t dir, latch, level, line; } want[BANKS];

/* As the model does it: an output takes its level when DATA is written, and its
 * line only follows a change. A pin that is only an output says so after the
 * first write to DIR. */
static void now_data(unsigned b)
{
	uint32_t moved = (want[b].level ^ want[b].latch) & want[b].dir;

	want[b].level ^= moved;
	want[b].line = (want[b].line & ~moved) | (want[b].latch & moved);
}
static void now_function(unsigned p, unsigned f)
{
	unsigned b = p / 32;
	uint32_t bit = 1u << p % 32;

	want[b].dir = f == GPIO_GIO_INPUT ? want[b].dir & ~bit : want[b].dir | bit;
	want[b].dir |= chip->out[b] & ~chip->in[b];
	if (f != GPIO_GIO_INPUT) {
		want[b].latch = f & GPIO_GIO_HIGH ? want[b].latch | bit : want[b].latch & ~bit;
		now_data(b);
	}
}
static void now_written(unsigned b, uint32_t mask, uint32_t value)
{
	mask &= chip->out[b];
	want[b].latch = (want[b].latch & ~mask) | (value & mask);
	now_data(b);
}
static void now_driven(unsigned p, bool level)
{
	uint32_t bit = 1u << p % 32;

	if (!(want[p / 32].dir & bit))
		want[p / 32].level = level ? want[p / 32].level | bit : want[p / 32].level & ~bit;
}

/* Compares the registers, not going through the driver. */
static bool as_expected(void)
{
	unsigned b;

	if (qt_fault("other-writer"))
		set_reg(DATA[1], reg(LATCH(1)) ^ 4);
	for (b = 0; b < banks(); b++)
		if (reg(DATA[b]) != want[b].level || reg(DIR(b)) != want[b].dir || reg(LATCH(b)) != want[b].latch) {
			qt_log("bank %u: levels %08x of %08x, DIR %08x of %08x, latch %08x of %08x", b, reg(DATA[b]),
			       want[b].level, reg(DIR(b)), want[b].dir, reg(LATCH(b)), want[b].latch);
			return false;
		}
	return true;
}

/* All pins as the monitor sees them, the lines of the outputs, and LEVELS. */
static bool all_as_expected(void)
{
	unsigned p, b, good = 0;

	for (p = 0; p < chip->pins; p++) {
		uint32_t bit = 1u << p % 32;

		good += exists(p) && outside(p) == !!(want[p / 32].level & bit) &&
			qt_line_level(line_of(p)) == !!(want[p / 32].line & bit);
	}
	for (b = 0; b < banks(); b++)
		good += levels(b) == want[b].level;
	return as_expected() && good == chip->count + banks();
}

/* ---- pins ---------------------------------------------------------------------- */

#define STEPS	800

static void pins(void)
{
	uint8_t random[STEPS][10];
	unsigned p, i, b, n, ins = 0, outs = 0, good = 0;
	struct { uint32_t dir, latch, level; } before[BANKS];

	if (!bound("at first"))
		return;
	qt_check(mk_gio_size(0) == chip->pins, "the controller has %lu pins", mk_gio_size(0));
	qt_check(as_expected(), "binding changes no pin");

	/* What comes in from outside. */
	for (p = n = 0; p < chip->pins; p++) {
		if (!is(chip->in, p))
			continue;
		ins++;
		drive(p, true);
		n += function_of(p) == GPIO_GIO_INPUT && levels(p / 32) == 1u << p % 32;
		drive(p, false);
		n += levels(p / 32) == 0;
	}
	qt_check(n == 2 * ins, "%u inputs go high and low one by one", ins);

	/* What goes out. Each pin starts high, as an input that is low. */
	for (p = n = 0; p < chip->pins; p++) {
		if (!is(chip->out, p))
			continue;
		outs++;
		n += set_function(p, GPIO_GIO_OUTPUT | GPIO_GIO_HIGH) == UDI_OK;
		now_function(p, GPIO_GIO_OUTPUT | GPIO_GIO_HIGH);
		n += function_of(p) == GPIO_GIO_OUTPUT && outside(p) && qt_line_level(line_of(p)) && as_expected();
		n += write_pins(p / 32, 1u << p % 32, 0) == UDI_OK;
		now_written(p / 32, 1u << p % 32, 0);
		n += !outside(p) && !qt_line_level(line_of(p)) && as_expected();
	}
	qt_check(n == 4 * outs, "%u outputs start high and go low one by one", outs);

	/* Every request for a function, whether it makes sense or not. */
	for (p = n = 0; p < 256; p++) {
		n += (set_function(p, GPIO_GIO_INPUT) == UDI_OK) == is(chip->in, p);
		if (is(chip->in, p))
			now_function(p, GPIO_GIO_INPUT);
		n += (function_of(p) != 0xdeadbeef) == exists(p);
		n += set_function(p, GPIO_GIO_ALT(0)) == UDI_STAT_NOT_UNDERSTOOD;
		n += is(chip->out, p) || set_function(p, GPIO_GIO_OUTPUT) == UDI_STAT_NOT_UNDERSTOOD;
		n += is(chip->in, p) || set_edges(p, BOTH) == UDI_STAT_NOT_UNDERSTOOD;
		n += request(GPIO_GIO_OP_SET_PULL, p, GPIO_GIO_PULL_UP, NULL, 0) == UDI_STAT_NOT_SUPPORTED;
	}
	for (i = 0; i < 256; i++)
		n += (write_pins(i / 32, 1u << i % 32, 0) == UDI_OK) == exists(i);
	qt_check(n == 7 * 256 && as_expected(), "pins that do not exist or cannot do it are refused");

	/* Anything goes. */
	qt_pattern(random, sizeof random, chip->pins);
	for (i = 0; i < STEPS; i++) {
		const uint8_t *r = random[i];
		uint32_t mask = r[2] | r[3] << 8 | r[4] << 16 | (uint32_t)r[5] << 24;
		uint32_t value = r[6] | r[7] << 8 | r[8] << 16 | (uint32_t)r[9] << 24;
		unsigned status = UDI_OK, f = r[2] & 1 ? GPIO_GIO_INPUT : GPIO_GIO_OUTPUT;

		if (f && r[2] & 2)
			f |= GPIO_GIO_HIGH;
		for (p = r[1] % chip->pins; !exists(p); p = (p + 1) % chip->pins)
			;
		b = p / 32;
		if (r[0] % 3 == 0) {
			status = write_pins(b, mask & exist(b), value);
			now_written(b, mask, value);
		} else if (r[0] % 3 == 1) {
			drive(p, r[2] & 1);
			now_driven(p, r[2] & 1);
		} else if (is(f ? chip->out : chip->in, p)) {
			status = set_function(p, f);
			now_function(p, f);
		}
		good += status == UDI_OK && as_expected() && levels(b) == want[b].level;
	}
	qt_check(good == STEPS, "after %u of %u random steps all pins are right", good, STEPS);
	qt_check(all_as_expected(), "so they are for the monitor");
	for (b = n = 0; b < banks(); b++) {
		qt_inject(chip->device->name, 0, DATA[b], ALL, 1);
		n += levels(b) == exist(b) && !qt_injections_left();
	}
	qt_check(n == banks(), "pins that do not exist have no level, whatever the register says");

	for (b = 0; b < banks(); b++) {
		before[b].dir = reg(DIR(b));
		before[b].latch = reg(LATCH(b));
		before[b].level = reg(DATA[b]);
	}
	qt_unbind("aspeedgpio");
	for (b = n = 0; b < banks(); b++)
		n += before[b].dir == reg(DIR(b)) && before[b].latch == reg(LATCH(b)) && before[b].level == reg(DATA[b]);
	qt_rescan();
	if (bound("again"))
		qt_check(n == banks() && all_as_expected(), "unbinding and binding change no pin");

	/* Does the model have the pins that this test thinks it has? */
	for (b = n = 0; b < banks(); b++) {
		set_reg(DIR(b), 0);
		n += reg(DIR(b)) == (chip->out[b] & ~chip->in[b]);
		set_reg(DIR(b), ALL);
		n += reg(DIR(b)) == chip->out[b];
	}
	qt_check(n == 2 * banks(), "the model agrees which pins can be outputs");
}

/* ---- edges ----------------------------------------------------------------------- */

static unsigned events(void) { return mk_gio_events(unit, NULL); }

/* Move a pin and count the events, which must be from it. */
static bool moves(unsigned p, bool level, unsigned expected)
{
	unsigned before = events(), code = ~0u;

	drive(p, level);
	qt_run(20);
	mk_gio_events(unit, &code);
	return events() == before + expected && (!expected || code == p);
}

static bool all_off(void)
{
	unsigned b, n = 0;

	for (b = 0; b < banks(); b++)
		n += reg(ENABLE[b]) == 0 && reg(STATUS(b)) == 0;
	return n == banks();
}

static void edges(void)
{
	unsigned p, e, n, ins = 0, other = 1, moved, before, last = ~0u;
	unsigned long interrupts;

	if (!bound("at first"))
		return;
	qt_check(all_off(), "all interrupts are off");
	interrupts = qt_interrupts(NULL);
	for (p = n = 0; p < chip->pins; p++) {
		if (!is(chip->in, p))
			continue;
		ins++;
		for (e = 0; e < 4; e++)
			n += set_edges(p, e) == UDI_OK && moves(p, true, e & ASPEED_GPIO_GIO_RISING ? 1 : 0) &&
				moves(p, true, 0) && moves(p, false, e & ASPEED_GPIO_GIO_FALLING ? 1 : 0) &&
				moves(p, false, 0) && moves(other, true, 0) && moves(other, false, 0);
		n += set_edges(p, 0) == UDI_OK && moves(p, true, 0) && moves(p, false, 0);
		other = p;
	}
	interrupts = qt_interrupts(NULL) - interrupts;
	qt_check(n == 5 * ins && interrupts == 4 * ins, "%u inputs report the edges they should: %u settings, %lu interrupts",
		 ins, n, interrupts);

	/* A pin of each group, at once. The model has a defect: a second edge of a
	 * pin before its interrupt is cleared keeps the line up for good. */
	for (p = n = moved = 0; p < chip->pins; p++)
		n += is(chip->in, p) && set_edges(p, BOTH) == UDI_OK;
	before = events();
	qt_hold_interrupts(true);
	for (p = 0; p < chip->pins; p++)
		if (is(chip->in, p) && p / 8 != last) {
			last = p / 8;
			drive(p, true);
			moved++;
		}
	if (qt_fault("extra-edge"))
		drive(chip->pins - 1, true);
	qt_run(100);
	n += events() == before;
	qt_hold_interrupts(false);
	qt_run(100);
	qt_check(n == ins + 1 && events() == before + moved, "all pins watched, %u moved while interrupts were held: %u events",
		 moved, events() - before);
	for (p = n = 0; p < banks(); p++)
		n += reg(ENABLE[p]) == chip->in[p];
	qt_check(n == banks() && moves(1, true, 1), "all pins are unmasked again");

	qt_unbind("aspeedgpio");
	qt_check(all_off(), "unbinding turns the interrupts off");
	drive(0, false);
	drive(0, true);
	qt_rescan();
	if (bound("again")) {
		before = events();
		qt_run(1000);
		qt_check(events() == before && moves(0, false, 0), "no edge outlives a client");
		qt_check(set_edges(0, ASPEED_GPIO_GIO_RISING) == UDI_OK && moves(0, true, 1) && moves(1, false, 0),
			 "they work again, and only for the pin that the new client wants");
	}
}

/* ---- edges of masked pins ------------------------------------------------------------ */

/* The host asks for the interrupt of the second controller right after the
 * preprocessing of the first, before any region runs. */
static bool armed, seen;

static bool between(void)
{
	if (!armed || reg(STATUS(0)) || reg(ENABLE[0]))
		return false;
	armed = false;
	seen = reg(ENABLE[1]) == 0;
	if (!qt_fault("no-move"))
		drive(40, true);
	drive(41, true);
	drive(42, false);
	seen = seen && reg(STATUS(1)) == 0;
	return false;
}
GPIO(watcher, "gpio18", "aspeed,ast2600-gpio", G4 + 0x800, 0x800, QT_ASSERTED(between), QT_U32("gpio_ngpios", 36));

/* The model forgets an edge of a masked pin. The driver sees the new level when
 * it unmasks. */
static void window(void)
{
	unsigned before, code = 0, n = 0;

	chip = chip_of(&g2600);
	if (!qt_check(qt_bound("aspeedgpio") == 2 && mk_gio_units() == 2, "both controllers are bound"))
		return;
	unit = mk_gio_size(0) == 208 ? 0 : 1;
	n += set_edges(3, BOTH) == UDI_OK;
	n += set_edges(40, ASPEED_GPIO_GIO_RISING) == UDI_OK;	/* moves as well */
	n += set_edges(41, ASPEED_GPIO_GIO_FALLING) == UDI_OK;	/* moves the other way */
	n += set_edges(42, ASPEED_GPIO_GIO_FALLING) == UDI_OK;
	drive(42, true);
	qt_run(50);
	before = events();
	qt_check(n == 4 && before == 0, "four pins are watched");

	armed = true;
	drive(3, true);
	qt_run(100);
	mk_gio_events(unit, &code);
	qt_check(!armed && seen, "an interrupt masks the pins of all banks, and the model does not note edges then");
	qt_check(events() == before + 3 && code == 42, "three pins are reported, and not the one that went the other way: %u",
		 events() - before);
	qt_check(reg(ENABLE[0]) == 8 && reg(ENABLE[1]) == 0x700 && moves(41, false, 1) && moves(40, false, 0) &&
		 moves(3, false, 1), "they are unmasked again");

	/* An edge right after that has an interrupt of its own. */
	before = events();
	qt_inject("gpio", 0, DATA[1], 0x100, 1);
	qt_inject_skip(1);
	qt_inject_also("gpio", 0, STATUS(1), 0x100, 1);
	qt_inject_skip(1);
	drive(3, true);
	qt_run(100);
	qt_check(!qt_injections_left() && events() == before + 1, "an edge with its own interrupt is left to that");
	unit = 0;
	qt_unbind("aspeedgpio");
}

/* ---- two controllers ----------------------------------------------------------------- */

static void both(void)
{
	const struct chip *c[2] = { chip_of(&g2600), chip_of(&g1v8) };
	unsigned i, k, n = 0, before[2];
	int units[2];

	if (!qt_check(qt_bound("aspeedgpio") == 2 && mk_gio_units() == 2, "both controllers are bound"))
		return;
	units[0] = mk_gio_size(0) == 208 ? 0 : 1;
	units[1] = !units[0];
	qt_check(mk_gio_size(units[0]) == 208 && mk_gio_size(units[1]) == 36, "with 208 and 36 pins");
	for (i = 0; i < 2; i++) {
		chip = c[i];
		unit = units[i];
		n += set_edges(35, BOTH) == UDI_OK && set_function(2, GPIO_GIO_OUTPUT | GPIO_GIO_HIGH) == UDI_OK;
		n += reg(ENABLE[1]) == 8 && outside(2);
	}
	qt_check(n == 4, "pin 2 of each is an output, pin 35 is watched");
	for (i = n = 0; i < 4; i++) {
		k = i % 2;
		before[0] = mk_gio_events(units[0], NULL);
		before[1] = mk_gio_events(units[1], NULL);
		chip = c[k];
		unit = units[k];
		n += moves(35, i < 2, 1) && write_pins(0, 4, i < 2 ? 0 : 4) == UDI_OK && outside(2) == (i >= 2);
		n += mk_gio_events(units[!k], NULL) == before[!k];
		chip = c[!k];
		n += outside(2) == (i == 0 || i == 3);
	}
	qt_check(n == 12 && qt_interrupts("gpio") == 2 && qt_interrupts("gpio18") == 2,
		 "each has its own pins, edges and interrupt");
	unit = 0;
	qt_unbind("aspeedgpio");
}

/* ---- writes, as QEMU traces them ------------------------------------------------------ */

struct write { unsigned offset; uint32_t value; };
static struct write writes[1000];

/* Returns the number of register writes since the last call. */
static unsigned traced(void)
{
	static unsigned before;
	FILE *log = fopen(qt_path("guest-errors.log"), "r");
	unsigned long long offset, value;
	unsigned n = 0;
	char line[300], *at;

	qt_qemu_finish();
	while (log && fgets(line, sizeof line, log)) {
		if (!(at = strstr(line, "aspeed_gpio_write offset: 0x")) ||
		    sscanf(at, "aspeed_gpio_write offset: 0x%llx value 0x%llx", &offset, &value) != 2)
			continue;
		if (n >= before && n - before < 1000)
			writes[n - before] = (struct write){ (unsigned)offset, (uint32_t)value };
		n++;
	}
	if (log)
		fclose(log);
	n -= before;
	before += n;
	return n;
}

#define WRITES(...) wrote((const struct write[]){ __VA_ARGS__ }, \
			  sizeof((const struct write[]){ __VA_ARGS__ }) / sizeof(struct write))
static bool wrote(const struct write *w, unsigned n)
{
	unsigned i, got = traced();
	bool ok = got == n && !memcmp(writes, w, n * sizeof *w);

	for (i = 0; !ok && i < got && i < 1000; i++)
		qt_log("write %u of %u: %03x = %08x", i, got, writes[i].offset, writes[i].value);
	return ok;
}

/* The controller on a line with another device, which interrupts that many times. */
static unsigned others;

static bool shared_line(void)
{
	if (others) {
		others--;
		return true;
	}
	return qt_read(G4 + 0x818, 4, QT_LITTLE) || qt_read(G4 + 0x838, 4, QT_LITTLE);
}
GPIO(shared, "gpio", "aspeed,ast2600-gpio", G4 + 0x800, 0x800, QT_ASSERTED(shared_line), QT_U32("gpio_ngpios", 36));

#define QUIET	{ 0x08, 0 }, { 0x18, ALL }, { 0x28, 0 }, { 0x38, ALL }

static void registers(void)
{
	uint8_t b[12];
	unsigned n, p, i;
	static const unsigned bad[] = { 36, 63, 64, 208, 0x80000000, ~0u };

	chip = chip_of(&g1v8);
	if (!qt_check(qt_bound("aspeedgpio") == 1 && mk_gio_units() == 1, "driver and client are bound"))
		return;
	qt_check(WRITES(QUIET), "binding only turns the interrupts off, in the two banks there are");

	/* Two inputs are high, which must not get into the latch. */
	drive(0, true);
	drive(9, true);
	set_reg(DATA[0], 0x30);
	set_reg(DIR(0), 0x30);
	traced();
	n = set_function(2, GPIO_GIO_OUTPUT | GPIO_GIO_HIGH);
	qt_check(n == UDI_OK && (qt_fault("other-order") ? WRITES({ 4, 0x34 }, { 0, 0x34 }, { 0, 0x34 }) :
		 WRITES({ 0, 0x34 }, { 4, 0x34 }, { 0, 0x34 })), "a pin has its level before it is an output");
	n = write_pins(0, 0x44, 0x40);
	qt_check(n == UDI_OK && WRITES({ 0, 0x70 }), "one write changes any number of pins");
	n = set_function(4, GPIO_GIO_INPUT);
	qt_check(n == UDI_OK && WRITES({ 4, 0x24 }), "a pin becomes an input");
	n = set_edges(34, ASPEED_GPIO_GIO_FALLING);
	qt_check(n == UDI_OK && WRITES({ 0x28, 0 }, { 0x2c, 0 }, { 0x30, 0 }, { 0x34, 0 }, { 0x38, 4 }, { 0x28, 4 }),
		 "an interrupt is masked while it changes, and cleared before it is on");
	n = set_edges(33, BOTH);
	qt_check(n == UDI_OK && WRITES({ 0x28, 4 }, { 0x2c, 2 }, { 0x30, 0 }, { 0x34, 2 }, { 0x38, 2 }, { 0x28, 6 }),
		 "that leaves the one of another pin alone");
	n = events();
	drive(33, true);
	qt_run(50);
	qt_check(events() == n + 1 && WRITES({ 8, 0 }, { 0x28, 0 }, { 0x18, 0 }, { 0x38, 2 }, { 0x28, 6 }),
		 "an edge is cleared while all pins are masked");

	n = events();
	qt_unclaimed();
	others = 1;
	qt_run(50);
	qt_check(!others && qt_unclaimed() == 1 && traced() == 0 && events() == n, "an interrupt of another device is left alone");

	/* What must not reach the registers. */
	memset(b, 0, sizeof b);
	for (i = n = 0; i < 6; i++) {
		p = bad[i];
		n += set_function(p, GPIO_GIO_OUTPUT) == UDI_STAT_NOT_UNDERSTOOD;
		n += request(GPIO_GIO_OP_FUNCTION, p, 0, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
		n += set_edges(p, 1) == UDI_STAT_NOT_UNDERSTOOD;
		n += request(GPIO_GIO_OP_LEVELS, p, 0, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
		n += request(GPIO_GIO_OP_WRITE, p, 0, b, 8) == UDI_STAT_NOT_UNDERSTOOD;
	}
	n += levels(2) == 0xdeadbeef;
	n += write_pins(1, 0x10, 0) == UDI_STAT_NOT_UNDERSTOOD;
	qt_check(n == 5 * 6 + 2, "pins and banks that do not exist are refused");
	qt_check(set_function(3, GPIO_GIO_HIGH) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_function(3, 0x10001) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_function(3, GPIO_GIO_ALT(0) | GPIO_GIO_HIGH) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_edges(3, 4) == UDI_STAT_NOT_UNDERSTOOD, "so are unknown functions and edges");
	for (p = n = 0; p <= 12; p++) {
		n += p != 4 && request(GPIO_GIO_OP_LEVELS, 0, 0, b, p) == UDI_STAT_NOT_UNDERSTOOD;
		n += p != 4 && request(GPIO_GIO_OP_FUNCTION, 0, 0, b, p) == UDI_STAT_NOT_UNDERSTOOD;
		n += p != 8 && request(GPIO_GIO_OP_WRITE, 0, 0, b, p) == UDI_STAT_NOT_UNDERSTOOD;
	}
	n += request(GPIO_GIO_OP_SET_FUNCTION, 0, 1, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(ASPEED_GPIO_GIO_OP_SET_EDGES, 0, 1, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(GPIO_GIO_OP_LEVELS, 0, 1, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(GPIO_GIO_OP_FUNCTION, 0, 1, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(GPIO_GIO_OP_WRITE, 0, 1, b, 8) == UDI_STAT_NOT_UNDERSTOOD;
	qt_check(n == 3 * 12 + 5, "so are wrong sizes and parameters, %u", n);
	qt_check(request(UDI_GIO_OP_READ, 0, 0, b, 4) == UDI_STAT_NOT_SUPPORTED &&
		 request(UDI_GIO_OP_CUSTOM + 5, 0, 0, NULL, 0) == UDI_STAT_NOT_SUPPORTED, "so are other operations");
	qt_check(traced() == 0, "none of them writes a register");
	qt_unbind("aspeedgpio");
	qt_check(WRITES(QUIET), "unbinding only turns the interrupts off");
}

/* ---- pins of another master ------------------------------------------------------------- */

static void owner(void)
{
	unsigned n;

	if (!bound("at first"))
		return;
	if (!qt_fault("no-owner"))
		set_reg(SOURCE0, 1);		/* A0 to A7 */
	n = set_function(1, GPIO_GIO_OUTPUT | GPIO_GIO_HIGH) == UDI_STAT_HW_PROBLEM;
	n += set_function(1, GPIO_GIO_OUTPUT) == UDI_STAT_HW_PROBLEM;
	n += write_pins(0, 0x102, 0x102) == UDI_STAT_HW_PROBLEM;
	n += set_edges(1, BOTH) == UDI_STAT_HW_PROBLEM;
	qt_check(n == 4 && function_of(1) == GPIO_GIO_INPUT && !outside(1) && reg(ENABLE[0]) == 0,
		 "pins that belong to the LPC bus are left to it, and the driver says so");
	qt_check(moves(1, true, 0) && moves(1, false, 0) && levels(0) == 0, "they have no events");
	qt_check(set_function(8, GPIO_GIO_OUTPUT | GPIO_GIO_HIGH) == UDI_OK && outside(8) &&
		 set_edges(9, BOTH) == UDI_OK && moves(9, true, 1) && reg(SOURCE0) == (qt_fault("no-owner") ? 0 : 1),
		 "the next group works");
	set_reg(SOURCE0, 0);
	qt_check(set_function(1, GPIO_GIO_OUTPUT | GPIO_GIO_HIGH) == UDI_OK && outside(1) &&
		 set_edges(2, BOTH) == UDI_OK && moves(2, true, 1), "and so do they when the CPU has them back");
	/* A pin that is already an output keeps its level. */
	set_reg(SOURCE0, 1);
	qt_check(set_function(1, GPIO_GIO_OUTPUT) == UDI_STAT_HW_PROBLEM && outside(1) &&
		 set_function(1, GPIO_GIO_INPUT) == UDI_STAT_HW_PROBLEM && reg(DIR(0)) == 0x102, "an output stays as it is");
}

/* ---- many requests ------------------------------------------------------------------------ */

/* Unbind when the main loop has run this often since the requests were made. */
static bool unbind_after(unsigned passes, unsigned *served)
{
	static uint8_t b[MK_GIO_SLOTS][8];
	uint32_t level = 0;
	unsigned status, i, n = 0, ended = 0;

	write_pins(1, ALL, 0);
	for (i = 0; i < MK_GIO_SLOTS; i++) {
		put32(b[i], 1u << i % 8);
		put32(b[i] + 4, i < 8 ? ~0u : 0);
		n += !mk_gio_start(0, (int)i, GPIO_GIO_OP_WRITE, 1, b[i], 8);
	}
	drive(0, true);			/* an edge to report */
	while (passes--)
		qt_poll();
	qt_unbind_start("aspeedgpio");
	if (n != MK_GIO_SLOTS || !QT_WAIT(qt_unbound(), 100))
		return false;
	for (i = *served = 0; i < MK_GIO_SLOTS; i++) {
		status = ~0u;
		mk_gio_done(0, (int)i, &status, NULL);
		*served += status == UDI_OK;
		ended += status == UDI_STAT_TERMINATED;
		if (status == UDI_OK)
			level = i < 8 ? level | 1u << i : level & ~(1u << i % 8);
	}
	drive(0, false);
	if (qt_fault("other-writer"))
		set_reg(DATA[1], ~reg(DATA[1]));
	return *served + ended == MK_GIO_SLOTS && reg(DATA[1]) == level && all_off();
}

static void leave(void) { qt_unbind_start("aspeedgpio"); }
static void forget(void)
{
	mk_gio_start(0, 1, ASPEED_GPIO_GIO_OP_SET_EDGES, 2, NULL, 0);
	qt_poll();			/* so that the client sends it now */
}

static void inflight(void)
{
	unsigned i, p, n, before, code = 0, status = ~0u, served = 0;

	for (i = 0; i < 4; i++) {
		if (i)
			qt_rescan();
		if (!bound(i ? "again" : "at first"))
			return;
		for (p = 0, n = 0; p < 8; p++)
			n += set_function(32 + p, GPIO_GIO_OUTPUT) == UDI_OK;
		n += set_edges(0, ASPEED_GPIO_GIO_RISING) == UDI_OK;
		n = n == 9 && unbind_after(i, &served);
		/* In the first round the unbind overtakes them, later they are done
		 * before it. */
		qt_check(n && served == (i ? MK_GIO_SLOTS : 0), "unbound with %d requests and an edge: %u were served, as the pins show",
			 MK_GIO_SLOTS, served);
	}

	qt_rescan();
	if (!bound("once more"))
		return;

	/* Pins 1 and 2 move at once. While the client has the event of pin 1, it no
	 * longer wants the one of pin 2. */
	n = set_edges(0, ASPEED_GPIO_GIO_RISING) == UDI_OK && moves(0, true, 1);
	n += set_edges(1, BOTH) == UDI_OK && set_edges(2, BOTH) == UDI_OK;
	before = events();
	qt_hold_interrupts(true);
	drive(1, true);
	drive(2, true);
	meanwhile = forget;
	qt_hold_interrupts(false);
	qt_run(100);
	mk_gio_events(unit, &code);
	qt_check(n == 2 && !meanwhile && mk_gio_done(0, 1, &status, NULL) && status == UDI_OK &&
		 events() == before + 1 && code == 1 && moves(2, false, 0) && moves(1, false, 1),
		 "an edge that waits is dropped when the client gives up its pin");

	drive(0, false);
	qt_run(100);
	n = events() == before + 2;
	before = events();
	meanwhile = leave;
	drive(0, true);
	qt_run(100);
	qt_check(n == 1 && !meanwhile && QT_WAIT(qt_unbound(), 100) && events() == before + 1 && all_off(),
		 "unbound while the client has an event");
}

/* ---- descriptions --------------------------------------------------------------------------- */

GPIO(cut, "cut", "aspeed,ast2600-gpio", G4, 0x1ec, {0}, QT_U32("gpio_ngpios", 208));
GPIO(nameless, "nameless", "aspeed,ast2600-gpio", G4, 0x400, {0}, {0});
GPIO(odd, "odd", "aspeed,ast2600-gpio", G4, 0x400, {0}, QT_U32("gpio_ngpios", 37));
GPIO(other, "other", "aspeed,ast2400-gpio", G4, 0x400, {0}, QT_U32("gpio_ngpios", 208));
static const struct qt_device second_name = {
	.name = "second", .compatible = { "aspeed,ast2605-gpio", "aspeed,ast2600-gpio" },
	.regs = { { .base = G4, .size = 0x1f0, .widths = 4 } }, .attrs = { QT_U32("gpio_ngpios", 208) },
};

static void choice(void)
{
	chip = chip_of(&g2600);
	if (!qt_check(qt_bound("aspeedgpio") == 1 && mk_gio_units() == 1 && mk_gio_size(0) == 208,
		      "bound to the one good description of five"))
		return;
	qt_check(set_function(207, GPIO_GIO_OUTPUT | GPIO_GIO_HIGH) == UDI_OK && outside(207), "it works");
	qt_check(set_edges(5, ASPEED_GPIO_GIO_RISING) == UDI_STAT_NOT_SUPPORTED && all_off(), "without an interrupt there are no edges");
}

/* It promises an interrupt that the bus cannot attach. */
GPIO(promise, "promise", "aspeed,ast2600-gpio", G4, 0x400, {0}, QT_U32("gpio_ngpios", 208), QT_U32("plat_nirq", 1));

static void refused(void)
{
	chip = chip_of(&g2600);
	set_reg(ENABLE[6], 1);
	qt_rescan();
	qt_check(all_off(), "the driver is tried, and turns the interrupts off");
	qt_check(qt_bound("aspeedgpio") == 0 && mk_gio_units() == 0, "the bind fails without its interrupt");
}

/* ---- cases ------------------------------------------------------------------------------------ */

#define BOARD(id, machine_, controller) static const struct qt_board id = { \
	.name = machine_, .qemu = "arm", .machine = machine_, .intercept = { .path = controller } }
BOARD(palmetto, "palmetto-bmc", "/machine/soc/vic");
BOARD(evb2500, "ast2500-evb", "/machine/soc/vic");
BOARD(evb2600, "ast2600-evb", "/machine/soc/a7mpcore/gic");
BOARD(evb1030, "ast1030-evb", "/machine/soc/armv7m");

#define PINS(name_, board_, device, path_) \
	{ .name = name_ "-pins", .board = &board_, .devices = QT_DEVICES(&device), \
	  .intercept = { path_, "sysbus-irq" }, .run = pins }
#define EDGES(name_, board_, device) \
	{ .name = name_ "-edges", .board = &board_, .devices = QT_DEVICES(&device), .run = edges }
const struct qt_case qt_cases[] = {
	PINS("ast2400", palmetto, p2400, PATH), EDGES("ast2400", palmetto, g2400),
	PINS("ast2500", evb2500, p2500, PATH), EDGES("ast2500", evb2500, g2500),
	PINS("ast2600", evb2600, p2600, PATH), EDGES("ast2600", evb2600, g2600),
	PINS("1v8", evb2600, p1v8, PATH18), EDGES("1v8", evb2600, g1v8),
	PINS("ast1030", evb1030, p1030, PATH), EDGES("ast1030", evb1030, g1030),
	{ .name = "both", .board = &evb2600, .devices = QT_DEVICES(&g2600, &g1v8), .run = both },
	{ .name = "window", .board = &evb2600, .devices = QT_DEVICES(&g2600, &watcher), .run = window },
	{ .name = "registers", .board = &evb2600, .devices = QT_DEVICES(&shared), .run = registers,
	  .args = QT_LIST("-trace", "aspeed_gpio_write"),
	  .guest_errors = "the log holds the trace of register writes" },
	{ .name = "owner", .board = &evb2500, .devices = QT_DEVICES(&g2500), .run = owner },
	{ .name = "inflight", .board = &evb2500, .devices = QT_DEVICES(&hooked), .run = inflight },
	{ .name = "choice", .board = &evb2600, .devices = QT_DEVICES(&cut, &nameless, &odd, &other, &second_name),
	  .run = choice },
	{ .name = "refused", .board = &evb2600, .devices = QT_DEVICES(&promise), .run = refused },
	{0}
};
