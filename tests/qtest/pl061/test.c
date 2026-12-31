/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_pl061 against QEMU's pl061 on Arm virt and pl061_luminary on the
 * lm3s6965evb. qtest reports the level of each output line and drives the
 * inputs, so the test sees the pins from outside. On virt pin 3 is the power
 * button, a gpio-key. On the lm3s6965evb the buttons of the board hang on two of
 * its seven ports.
 */
#include <stdio.h>
#include <string.h>
#include <udi.h>
#include "../common/gpio/gpio_gio.h"
#include "../udi_pl061/pl061_gio.h"
#include "boards/arm-virt.h"
#include "mk_gio.h"

#define PINS	8
#define DATA	0x000			/* + 4 * the pins that are meant */
#define ALL	(DATA + 0x3fc)
#define DIR	0x400
#define IS	0x404
#define IBE	0x408
#define IEV	0x40c
#define IE	0x410
#define RIS	0x414
#define MIS	0x418
#define IC	0x41c
#define AFSEL	0x420
#define PUR	0x510
#define PDR	0x514
#define DEN	0x51c
#define LOCK	0x520
#define CR	0x524

static uint32_t reg(unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[0]->regs[0].base + offset, 4, QT_LITTLE);
}

static void set_reg(unsigned offset, uint32_t value)
{
	qt_write(qt_case->devices[0]->regs[0].base + offset, 4, QT_LITTLE, value);
}

/* ---- the devices ---------------------------------------------------------- */

#define VIRT_GPIO	0x09030000	/* SPI 7 */
#define VIRT_PATH	"/machine/unattached/device[6]"

static const struct qt_device virt_gpio = {
	.name = "gpio", .compatible = { "arm,pl061", "arm,primecell" },
	.regs = { { .base = VIRT_GPIO, .size = 0x1000 } }, .irqs = { QT_LINE(7) },
};
/* For cases that intercept the pins and not the interrupt controller. */
static const struct qt_device virt_gpio_polled = {
	.name = "gpio", .compatible = { "arm,pl061", "arm,primecell" },
	.regs = { { .base = VIRT_GPIO, .size = 0x1000 } }, .irqs = { QT_PENDING(VIRT_GPIO + MIS, 0xff) },
};

/* Port A is device[8], and so on. boards/lm3s6965evb.h sets up pins, which this
 * test wants in their reset state. */
static const struct qt_board lm3s = {
	.name = "lm3s6965evb", .qemu = "arm", .machine = "lm3s6965evb",
};
#define PORT(name_, base_) { \
	.name = name_, .compatible = { "ti,stellaris-gpio" }, \
	.regs = { { .base = base_, .size = 0x1000 } }, .irqs = { QT_PENDING((base_) + MIS, 0xff) } }
static const struct qt_device port_a = PORT("a", 0x40004000);
static const struct qt_device port_e = PORT("e", 0x40024000);
static const struct qt_device port_f = PORT("f", 0x40025000);
#define PORT_A_PATH	"/machine/unattached/device[8]"

/* Port A on a line with another device, which interrupts that many times. */
static unsigned others;

static bool shared_line(void)
{
	if (others) {
		others--;
		return true;
	}
	return reg(MIS) != 0;
}
static const struct qt_device port_a_shared = {
	.name = "a", .compatible = { "ti,stellaris-gpio" }, .regs = { { .base = 0x40004000, .size = 0x1000 } },
	.irqs = { QT_ASSERTED(shared_line) },
};

static bool stellaris(void) { return qt_case->board == &lm3s; }

/* ---- requests ------------------------------------------------------------- */

static unsigned request(unsigned op, uint32_t lo, uint32_t hi, void *data, unsigned size)
{
	return mk_gio(0, op, (uint64_t)hi << 32 | lo, data, size, 10);
}

static unsigned set_function(unsigned pin, unsigned function)
{
	return request(GPIO_GIO_OP_SET_FUNCTION, pin, function, NULL, 0);
}

static unsigned set_pull(unsigned pin, unsigned resistor)
{
	return request(GPIO_GIO_OP_SET_PULL, pin, resistor, NULL, 0);
}

static unsigned set_edges(unsigned pin, unsigned edges)
{
	return request(PL061_GIO_OP_SET_EDGES, pin, edges, NULL, 0);
}

/* The one word that an operation returns, or all ones. */
static uint32_t word_on(int unit, unsigned op, uint32_t lo)
{
	uint8_t b[4] = { 0xaa, 0xaa, 0xaa, 0xaa };

	if (mk_gio(unit, op, lo, b, 4, 10) != UDI_OK)
		return ~0u;
	return b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;
}
static uint32_t function_of(unsigned pin) { return word_on(0, GPIO_GIO_OP_FUNCTION, pin); }
static uint32_t levels(void) { return word_on(0, GPIO_GIO_OP_LEVELS, 0); }

static void put32(uint8_t *b, uint32_t v)
{
	unsigned i;

	for (i = 0; i < 4; i++)
		b[i] = (uint8_t)(v >> 8 * i);
}

static unsigned write_pins(uint32_t mask, uint32_t value)
{
	uint8_t b[8];

	put32(b, mask);
	put32(b + 4, value);
	return request(GPIO_GIO_OP_WRITE, 0, 0, b, 8);
}

static bool bound(const char *when)
{
	return qt_check(qt_bound("pl061") == 1 && mk_gio_units() == 1, "driver and client are bound %s", when);
}

/* ---- what the pins should be ------------------------------------------------ */

/* The test's own record of the port. in is the last level that a line from
 * outside or the pin itself had, out that of the output line. */
static struct { unsigned function; unsigned pull; bool in, out; } pin[PINS];

static void settle(unsigned p, bool was_output)
{
	if (pin[p].function == GPIO_GIO_OUTPUT || (pin[p].function == GPIO_GIO_ALT(0) && was_output))
		pin[p].out = pin[p].in;
	else if (stellaris() && pin[p].pull != GPIO_GIO_PULL_NONE)
		pin[p].out = pin[p].pull == GPIO_GIO_PULL_UP;
	else if (!stellaris())
		pin[p].out = false;			/* virt has pull-downs */
}

/* The direction outlasts the alternate function, and the model still obeys it. */
static bool is_output[PINS];

static void now_function(unsigned p, unsigned f)
{
	if (f == (GPIO_GIO_OUTPUT | GPIO_GIO_HIGH) || f == GPIO_GIO_OUTPUT) {
		pin[p].in = f != GPIO_GIO_OUTPUT;
		f = GPIO_GIO_OUTPUT;
		is_output[p] = true;
	} else if (f == GPIO_GIO_INPUT)
		is_output[p] = false;
	pin[p].function = f;
	settle(p, is_output[p]);
}

static void now_level(unsigned p, bool high)
{
	if (is_output[p])
		pin[p].in = high;
	settle(p, is_output[p]);
}

static uint32_t expected_levels(void)
{
	uint32_t v = 0;
	unsigned p;

	for (p = 0; p < PINS; p++)
		v |= (uint32_t)pin[p].in << p;
	return v;
}

static uint32_t lines(void)
{
	uint32_t v = 0;
	unsigned p;

	for (p = 0; p < PINS; p++)
		v |= (uint32_t)qt_line_level(p) << p;
	return v;
}

/* Compares the lines and the registers, not going through the driver. */
static bool as_expected(void)
{
	uint32_t dir = 0, afsel = 0, up = 0, down = 0, out = 0;
	unsigned p;

	if (qt_fault("other-writer"))
		set_reg(DATA + (4 << 5), ~reg(DATA + (4 << 5)));
	for (p = 0; p < PINS; p++) {
		dir |= (uint32_t)is_output[p] << p;
		afsel |= (uint32_t)(pin[p].function == GPIO_GIO_ALT(0)) << p;
		up |= (uint32_t)(pin[p].pull == GPIO_GIO_PULL_UP) << p;
		down |= (uint32_t)(pin[p].pull == GPIO_GIO_PULL_DOWN) << p;
		out |= (uint32_t)pin[p].out << p;
	}
	if (lines() != out || reg(ALL) != expected_levels() || reg(DIR) != dir || reg(AFSEL) != afsel ||
	    (stellaris() && (reg(PUR) != up || reg(PDR) != down))) {
		qt_log("lines %02x instead of %02x, levels %02x of %02x, DIR %02x of %02x, AFSEL %02x of %02x",
		       lines(), out, reg(ALL), expected_levels(), reg(DIR), dir, reg(AFSEL), afsel);
		return false;
	}
	return true;
}

/* ---- pins ---------------------------------------------------------------------- */

#define STEPS	600

static void pins(void)
{
	static const unsigned function[] = { GPIO_GIO_INPUT, GPIO_GIO_OUTPUT, GPIO_GIO_ALT(0) };
	uint8_t random[STEPS][3];
	const char *path = qt_case->intercept.path;
	unsigned p, i, n = 0, good = 0;
	uint32_t before, afsel, dir;

	if (!bound("at first"))
		return;
	qt_check(mk_gio_size(0) == PINS, "the controller has %lu pins", mk_gio_size(0));
	qt_check(as_expected() && levels() == 0, "all pins are inputs and low");

	/* What comes in from outside. */
	for (p = 0; p < PINS; p++) {
		qt_set_line(path, NULL, p, true);
		n += levels() == 1u << p;
		qt_set_line(path, NULL, p, false);
		n += levels() == 0;
	}
	qt_check(n == 2 * PINS, "%u inputs go high and low one by one", n / 2);

	/* What goes out: one pin at a time, then all together. */
	for (p = n = 0; p < PINS; p++) {
		n += set_function(p, GPIO_GIO_OUTPUT) == UDI_OK;
		now_function(p, GPIO_GIO_OUTPUT);
	}
	qt_check(n == PINS && as_expected(), "%u pins are outputs", n);
	if (stellaris())
		qt_check(reg(DEN) == 0xff, "and digital");
	for (p = n = 0; p < PINS; p++)
		n += write_pins(1u << p, ~0u) == UDI_OK && lines() == 1u << p && levels() == 1u << p &&
			write_pins(1u << p, 0) == UDI_OK && lines() == 0;
	qt_check(n == PINS, "%u outputs go high and low one by one", n);
	for (i = n = 0; i < 256; i++)
		n += write_pins(0xff, 0xffffff00 | i) == UDI_OK && lines() == i && levels() == i;
	qt_check(n == 256 && write_pins(0xff, 0) == UDI_OK && as_expected(), "%u patterns are on all outputs", n);

	/* Anything goes. */
	qt_pattern(random, sizeof random, 0x061);
	for (i = 0; i < STEPS; i++) {
		const uint8_t *r = random[i];
		unsigned status, f;

		p = r[1] % PINS;
		switch (r[0] % 4) {
		case 0:
			status = write_pins(r[1], r[2]);
			for (p = 0; p < PINS; p++)
				if (r[1] >> p & 1)
					now_level(p, r[2] >> p & 1);
			break;
		case 1:
			if (stellaris()) {
				f = r[2] % 3;
				status = set_pull(p, f);
				pin[p].pull = f;
				settle(p, is_output[p]);
				break;
			}
			/* An input line. The model ignores it if the pin is an output. */
			status = UDI_OK;
			qt_set_line(path, NULL, p, r[2] & 1);
			if (!is_output[p])
				pin[p].in = r[2] & 1;
			settle(p, is_output[p]);
			break;
		default:
			f = function[r[2] % 3] | (r[2] % 3 == 1 && (r[2] & 0x80) ? GPIO_GIO_HIGH : 0);
			status = set_function(p, f);
			now_function(p, f);
		}
		good += status == UDI_OK && as_expected() && levels() == expected_levels();
	}
	for (p = n = 0; p < PINS; p++)
		n += function_of(p) == pin[p].function;
	qt_check(good == STEPS && n == PINS, "after %u of %u random steps all pins are right", good, STEPS);
	if (!stellaris()) {
		for (p = n = 0; p < PINS; p++)
			n += set_pull(p, GPIO_GIO_PULL_UP) == UDI_STAT_NOT_SUPPORTED;
		qt_check(n == PINS && as_expected(), "pull resistors are refused");
	}

	write_pins(0xff, 0xff);
	set_function(2, GPIO_GIO_OUTPUT | GPIO_GIO_HIGH);
	set_function(4, GPIO_GIO_OUTPUT);
	before = lines();
	qt_check((before & 0x14) == 4, "pin 2 is high and pin 4 low");
	afsel = reg(AFSEL);
	dir = reg(DIR);
	qt_unbind("pl061");
	n = lines() == before && reg(AFSEL) == afsel && reg(DIR) == dir;
	qt_rescan();
	if (bound("again"))
		qt_check(n && lines() == before && reg(AFSEL) == afsel && reg(DIR) == dir, "unbinding and binding change no pin");
}

/* ---- edges ----------------------------------------------------------------------- */

static unsigned events(void) { return mk_gio_events(0, NULL); }

/* Move a pin and count the events, which must all be from it. */
static bool moves(unsigned p, bool level, unsigned want)
{
	unsigned before = events(), code = p;

	qt_set_line(stellaris() ? PORT_A_PATH : VIRT_PATH, NULL, p, level);
	qt_run(50);
	if (events() != before + want)
		return false;
	mk_gio_events(0, &code);
	return !want || code == p;
}

static void edges(void)
{
	const char *path = stellaris() ? PORT_A_PATH : VIRT_PATH;
	unsigned p, e, n = 0, before;
	unsigned long interrupts = qt_interrupts(NULL);

	if (!bound("at first"))
		return;
	for (p = 0; p < PINS; p++)
		n += moves(p, true, 0) && moves(p, false, 0);
	qt_check(n == PINS && qt_interrupts(NULL) == interrupts, "nothing is reported at first");

	for (p = n = 0; p < PINS; p++)
		for (e = 0; e < 4; e++) {
			unsigned other = (p + 3) % PINS;

			/* An edge from before the request does not count. */
			qt_set_line(path, NULL, p, true);
			qt_set_line(path, NULL, p, false);
			n += set_edges(p, e) == UDI_OK && moves(p, true, e & PL061_GIO_RISING ? 1 : 0) &&
				moves(p, true, 0) && moves(p, false, e & PL061_GIO_FALLING ? 1 : 0) &&
				moves(p, false, 0) && moves(other, true, 0) && moves(other, false, 0);
			n += set_edges(p, 0) == UDI_OK && moves(p, true, 0) && moves(p, false, 0);
		}
	qt_check(n == PINS * 8, "%u of %u settings report the edges they should", n, PINS * 8);
	interrupts = qt_interrupts(NULL) - interrupts;
	qt_check(interrupts == PINS * 4, "%lu interrupts", interrupts);

	/* Pins that move together, and one that moves often. */
	before = events();
	for (p = n = 0; p < PINS; p++)
		n += set_edges(p, PL061_GIO_RISING | PL061_GIO_FALLING) == UDI_OK;
	qt_hold_interrupts(true);
	for (p = 0; p < PINS; p++)
		if (p != 5 || qt_fault("extra-edge"))
			qt_set_line(path, NULL, p, true);
	for (e = 0; e < 6; e++)
		qt_set_line(path, NULL, 1, e & 1);
	qt_run(100);
	n += events() == before;
	qt_hold_interrupts(false);
	qt_run(100);
	qt_check(n == PINS + 1 && events() == before + 7 && levels() == 0xdf,
		 "seven pins moved while the interrupt was held: %u events", events() - before);
	qt_check(reg(IE) == 0xff && moves(5, true, 1), "all pins are unmasked again");

	qt_unbind("pl061");
	qt_check(reg(IE) == 0 && reg(MIS) == 0, "unbinding turns the interrupts off");
	qt_set_line(path, NULL, 0, false);
	qt_set_line(path, NULL, 0, true);
	qt_rescan();
	if (bound("again")) {
		before = events();
		qt_run(1000);
		qt_check(events() == before && moves(0, false, 0), "no edge outlives a client");
		qt_check(set_edges(0, PL061_GIO_RISING) == UDI_OK && moves(0, true, 1), "they work again");
	}
}

/* ---- buttons ------------------------------------------------------------------------ */

/* The power button of virt. QEMU holds it for 100 ms. */
static void power_key(void)
{
	unsigned before, code = 0, i;
	uint64_t start, held;

	if (!bound("at first"))
		return;
	qt_check(set_edges(3, PL061_GIO_RISING | PL061_GIO_FALLING) == UDI_OK && levels() == 0,
		 "the driver watches the power button");
	for (i = 0; i < 2; i++) {
		before = events();
		qt_qmp("{\"execute\": \"system_powerdown\"}");
		qt_check(QT_WAIT(events() == before + 1, 20) && mk_gio_events(0, &code) && code == 3 && levels() == 8,
			 "system_powerdown presses it");
		start = qt_now();
		qt_check(QT_WAIT(events() == before + 2, 200) && levels() == 0, "and releases it");
		held = (qt_now() - start) / 1000000;
		qt_check(held >= 95 && held <= 105, "after %u ms", (unsigned)held);
	}
	qt_unbind("pl061");
}

static void key(const char *name, bool down)
{
	qt_qmp("{\"execute\": \"input-send-event\", \"arguments\": {\"events\": [{\"type\": \"key\", \"data\": "
	       "{\"down\": %s, \"key\": {\"type\": \"qcode\", \"data\": \"%s\"}}}]}}", down ? "true" : "false", name);
	qt_run(50);
}

/* The five buttons of the lm3s6965evb pull their pins low. */
static void buttons(void)
{
	static const struct { const char *key; int unit; unsigned pin; } button[] = {
		{ "up", 0, 0 }, { "down", 0, 1 }, { "left", 0, 2 }, { "right", 0, 3 }, { "ctrl", 1, 1 },
	};
	unsigned i, k, n = 0, before[2], code;

	qt_check(qt_bound("pl061") == 2 && mk_gio_units() == 2, "both ports are bound");
	for (i = 0; i < 5; i++) {
		n += mk_gio(button[i].unit, PL061_GIO_OP_SET_EDGES, (uint64_t)3 << 32 | button[i].pin, NULL, 0, 10) ==
			UDI_OK;
		/* A reset of the model loses the idle level of a button. */
		key(button[i].key, true);
		key(button[i].key, false);
	}
	qt_check(n == 5 && word_on(0, GPIO_GIO_OP_LEVELS, 0) == 0xf && word_on(1, GPIO_GIO_OP_LEVELS, 0) == 2,
		 "no button is pressed");
	for (i = n = 0; i < 10; i++) {
		int unit = button[i % 5].unit, other = !unit;

		for (k = 0; k < 2; k++) {
			before[0] = mk_gio_events(0, NULL);
			before[1] = mk_gio_events(1, NULL);
			key(qt_fault("other-button") ? "up" : button[i % 5].key, !k);
			code = 99;
			n += mk_gio_events(unit, &code) == before[unit] + 1 && code == button[i % 5].pin &&
				mk_gio_events(other, NULL) == before[other] &&
				(word_on(unit, GPIO_GIO_OP_LEVELS, 0) >> code & 1) == k;
		}
	}
	qt_check(n == 20, "%u of 20 presses and releases are events of the right pin", n);
	qt_unbind("pl061");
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
		if (!strstr(line, "pl061_write") || !(at = strstr(line, " offset 0x")) ||
		    sscanf(at, " offset 0x%llx value 0x%llx", &offset, &value) != 2)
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
static bool wrote(const struct write *want, unsigned n)
{
	unsigned i, got = traced();
	bool ok = got == n && !memcmp(writes, want, n * sizeof *want);

	for (i = 0; !ok && i < got && i < 1000; i++)
		qt_log("write %u of %u: %03x = %02x", i, got, writes[i].offset, writes[i].value);
	return ok;
}

/* A register that must not change is not in the lists: writes of what a
 * register already holds are counted too. */
static void registers(void)
{
	uint8_t b[12];
	unsigned n, p;

	if (!bound("at first"))
		return;
	/* Nothing but the interrupts. */
	qt_check(WRITES({ IE, 0 }, { IC, 0xff }), "binding only turns the interrupts off");

	set_reg(DIR, 0xf0);
	set_reg(AFSEL, 0x3c);
	WRITES({ 0, 0 });
	n = set_function(2, GPIO_GIO_OUTPUT | GPIO_GIO_HIGH);
	qt_check(n == UDI_OK && (qt_fault("other-order") ?
		 WRITES({ DEN, 4 }, { DIR, 0xf4 }, { AFSEL, 0x38 }, { 4 << 2, 4 }) :
		 WRITES({ DEN, 4 }, { DIR, 0xf4 }, { 4 << 2, 4 }, { AFSEL, 0x38 })),
		 "a pin has its direction and level before it is let go by the alternate function");
	n = set_function(2, GPIO_GIO_ALT(0));
	qt_check(n == UDI_OK && WRITES({ DEN, 4 }, { DIR, 0xf4 }, { 0, 0 }, { AFSEL, 0x3c }),
		 "the alternate function changes no level");
	n = set_pull(7, GPIO_GIO_PULL_UP);
	qt_check(n == UDI_OK && WRITES({ PDR, 0 }, { PUR, 0x80 }), "a pull-up on pin 7");
	n = set_pull(7, GPIO_GIO_PULL_DOWN);
	qt_check(n == UDI_OK && WRITES({ PUR, 0 }, { PDR, 0x80 }), "a pull-down, after the pull-up is off");
	n = write_pins(0xa5, 0x0f);
	qt_check(n == UDI_OK && WRITES({ 0xa5 << 2, 0x0f }), "one write changes any number of pins");
	n = set_edges(6, PL061_GIO_RISING);
	qt_check(n == UDI_OK && WRITES({ IE, 0 }, { IS, 0 }, { IBE, 0 }, { IEV, 0x40 }, { IC, 0x40 }, { IE, 0x40 }),
		 "an interrupt is masked while it changes, and cleared before it is on");
	n = set_edges(0, PL061_GIO_RISING);
	qt_check(n == UDI_OK && WRITES({ IE, 0x40 }, { IS, 0 }, { IBE, 0 }, { IEV, 0x41 }, { IC, 1 }, { IE, 0x41 }),
		 "that leaves the one of another pin alone");
	n = mk_gio_events(0, NULL);
	qt_set_line(PORT_A_PATH, NULL, 0, true);
	qt_run(50);
	qt_check(mk_gio_events(0, NULL) == n + 1 && WRITES({ IC, 1 }, { IE, 0 }, { IE, 0x41 }),
		 "an edge is cleared, and all pins are masked until the driver has it");

	/* Interrupts of the other device. Pin 1 has an edge that nobody asked for. */
	qt_set_line(PORT_A_PATH, NULL, 1, true);
	qt_set_line(PORT_A_PATH, NULL, 1, false);
	qt_check(reg(RIS) == 2 && reg(MIS) == 0, "pin 1 has an edge that is masked");
	n = mk_gio_events(0, NULL);
	qt_unclaimed();
	others = 1;
	qt_run(50);
	qt_check(!others && qt_unclaimed() == 1 && traced() == 0, "an interrupt of another device is left alone");
	qt_inject("a", 0, MIS, 0xffffffff, 1);
	others = 1;
	qt_run(50);
	qt_check(!qt_injections_left() && qt_unclaimed() == 1 && traced() == 0, "so is one if the registers read as ones");
	qt_check(mk_gio_events(0, NULL) == n, "and there is no event");
	qt_set_line(PORT_A_PATH, NULL, 0, false);
	qt_set_line(PORT_A_PATH, NULL, 0, true);
	qt_run(50);
	qt_check(mk_gio_events(0, NULL) == n + 1 && WRITES({ IC, 1 }, { IE, 0 }, { IE, 0x41 }) && reg(RIS) == 2,
		 "an edge of its own still arrives, and only that is cleared");

	/* What must not reach the registers. */
	memset(b, 0, sizeof b);
	n = 0;
	for (p = PINS; p; p = p == PINS ? 32 : p == 32 ? 0x80000000 : p == 0x80000000 ? ~0u : 0) {
		n += set_function(p, GPIO_GIO_OUTPUT) == UDI_STAT_NOT_UNDERSTOOD;
		n += request(GPIO_GIO_OP_FUNCTION, p, 0, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
		n += set_pull(p, 0) == UDI_STAT_NOT_UNDERSTOOD;
		n += set_edges(p, 1) == UDI_STAT_NOT_UNDERSTOOD;
		n += request(GPIO_GIO_OP_LEVELS, p, 0, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
		put32(b, 1);
		n += request(GPIO_GIO_OP_WRITE, p, 0, b, 8) == UDI_STAT_NOT_UNDERSTOOD;
	}
	qt_check(n == 24, "pins and banks that do not exist are refused");
	qt_check(write_pins(0x100, 0) == UDI_STAT_NOT_UNDERSTOOD && write_pins(0x80000001, 0) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(GPIO_GIO_OP_LEVELS, 1, 0, b, 4) == UDI_STAT_NOT_UNDERSTOOD, "so are pin 8 and bank 1");
	qt_check(set_function(3, GPIO_GIO_ALT(1)) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_function(3, GPIO_GIO_HIGH) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_function(3, GPIO_GIO_ALT(0) | GPIO_GIO_HIGH) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_function(3, 0x10001) == UDI_STAT_NOT_UNDERSTOOD && set_pull(3, 3) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_edges(3, 4) == UDI_STAT_NOT_UNDERSTOOD, "so are unknown functions, resistors and edges");
	for (p = n = 0; p <= 12; p++) {
		n += p != 4 && request(GPIO_GIO_OP_LEVELS, 0, 0, b, p) == UDI_STAT_NOT_UNDERSTOOD;
		n += p != 4 && request(GPIO_GIO_OP_FUNCTION, 0, 0, b, p) == UDI_STAT_NOT_UNDERSTOOD;
		n += p != 8 && request(GPIO_GIO_OP_WRITE, 0, 0, b, p) == UDI_STAT_NOT_UNDERSTOOD;
	}
	n += request(GPIO_GIO_OP_SET_FUNCTION, 0, 1, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(GPIO_GIO_OP_SET_PULL, 0, 1, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(PL061_GIO_OP_SET_EDGES, 0, 1, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(GPIO_GIO_OP_LEVELS, 0, 1, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(GPIO_GIO_OP_FUNCTION, 0, 1, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
	qt_check(n == 3 * 12 + 5, "so are wrong sizes and parameters, %u", n);
	qt_check(request(UDI_GIO_OP_READ, 0, 0, b, 4) == UDI_STAT_NOT_SUPPORTED &&
		 request(UDI_GIO_OP_CUSTOM + 5, 0, 0, NULL, 0) == UDI_STAT_NOT_SUPPORTED, "so are other operations");
	qt_check(traced() == 0, "none of them writes a register");

	qt_unbind("pl061");
	qt_check(WRITES({ IE, 0 }, { IC, 0xff }), "unbinding only turns the interrupts off");
	qt_inject("a", 0, 0xfe0, 0xffffffff, 1);
	qt_rescan();
	qt_check(!qt_injections_left() && mk_gio_units() == 0 && traced() == 0,
		 "a block with another identity is refused and not written to");
	/* The upper bits of the identity are undefined. */
	qt_inject("a", 0, 0xfe0, 0xabcdef61, 1);
	qt_rescan();
	if (bound("after that"))
		qt_check(function_of(2) == GPIO_GIO_ALT(0), "it works");
}

/* ---- a locked pin ------------------------------------------------------------------------ */

static void lock(void)
{
	unsigned n;

	if (!bound("at first"))
		return;
	/* The model wants another key than the chip, 0x1acce551. */
	set_reg(LOCK, 0x0acce551);
	if (!qt_fault("no-lock"))
		set_reg(CR, 0x7f);
	set_reg(LOCK, 0);
	n = set_function(7, GPIO_GIO_ALT(0));
	qt_check(n == UDI_STAT_HW_PROBLEM && function_of(7) == GPIO_GIO_INPUT, "a locked pin keeps its function");
	qt_check(set_function(6, GPIO_GIO_ALT(0)) == UDI_OK && function_of(6) == GPIO_GIO_ALT(0) &&
		 set_function(7, GPIO_GIO_INPUT) == UDI_OK, "its neighbour does not, and what it has can be set");
	set_reg(LOCK, 0x0acce551);
	set_reg(CR, 0xff);
	qt_check(set_function(7, GPIO_GIO_ALT(0)) == UDI_OK && function_of(7) == GPIO_GIO_ALT(0), "unlocked, it changes");
}

/* ---- many requests ------------------------------------------------------------------------ */

/* Unbind when the main loop has run this often since the requests were made. */
static bool unbind_after(unsigned passes, unsigned *served)
{
	static uint8_t b[MK_GIO_SLOTS][8];
	uint32_t want = 0;
	unsigned status, i, n = 0, ended = 0;

	write_pins(0xff, 0);
	for (i = 0; i < MK_GIO_SLOTS; i++) {
		put32(b[i], 1u << i % PINS);
		put32(b[i] + 4, i < PINS ? ~0u : 0);
		n += !mk_gio_start(0, (int)i, GPIO_GIO_OP_WRITE, 0, b[i], 8);
	}
	/* Pin 0 of the port is an input with an edge to report. */
	qt_set_line(PORT_A_PATH, NULL, 0, true);
	while (passes--)
		qt_poll();
	qt_unbind_start("pl061");
	if (n != MK_GIO_SLOTS || !QT_WAIT(qt_unbound(), 100))
		return false;
	for (i = *served = 0; i < MK_GIO_SLOTS; i++) {
		status = ~0u;
		mk_gio_done(0, (int)i, &status, NULL);
		*served += status == UDI_OK;
		ended += status == UDI_STAT_TERMINATED;
		if (status == UDI_OK && i % PINS != 0)
			want = i < PINS ? want | 1u << i : want & ~(1u << i % PINS);
	}
	qt_set_line(PORT_A_PATH, NULL, 0, false);
	if (qt_fault("other-writer"))
		set_reg(ALL, ~reg(ALL));
	return *served + ended == MK_GIO_SLOTS && (lines() & 0xfe) == want && reg(IE) == 0;
}

static void inflight(void)
{
	unsigned i, p, n, served = 0;

	for (i = 0; i < 2; i++) {
		if (i)
			qt_rescan();
		if (!bound(i ? "again" : "at first"))
			return;
		for (p = 1, n = 0; p < PINS; p++)
			n += set_function(p, GPIO_GIO_OUTPUT) == UDI_OK;
		n += set_edges(0, PL061_GIO_RISING) == UDI_OK;
		n = n == PINS && unbind_after(i, &served);
		/* In the first round the unbind overtakes them, in the second they
		 * are done before it. */
		qt_check(n && served == (i ? MK_GIO_SLOTS : 0),
			 "unbound with %d requests and an edge: %u were served, as the pins show", MK_GIO_SLOTS, served);
	}
}

/* ---- descriptions --------------------------------------------------------------------------- */

static const struct qt_device cut = {
	.name = "cut", .compatible = { "arm,pl061" }, .regs = { { .base = VIRT_GPIO, .size = 0xffc, .widths = 4 } },
};
/* A PL011 has the same PrimeCell ID and another part number. */
static const struct qt_device uart = {
	.name = "uart", .compatible = { "arm,pl061" }, .regs = { { .base = ARM_VIRT_UART, .size = 0x1000 } },
};
static const struct qt_device no_interrupt = {
	.name = "gpio", .compatible = { "arm,pl061", "arm,primecell" },
	.regs = { { .base = VIRT_GPIO, .size = 0x1000, .widths = 4 } },
};

static void choice(void)
{
	if (!bound("to the one good description of three"))
		return;
	qt_check(set_function(5, GPIO_GIO_OUTPUT | GPIO_GIO_HIGH) == UDI_OK && lines() == 0x20 && levels() == 0x20,
		 "it works");
	qt_check(set_edges(5, PL061_GIO_RISING) == UDI_STAT_NOT_SUPPORTED && reg(IE) == 0,
		 "without an interrupt there are no edges");
}

#define VIRT_PINS	.board = &arm_virt, .intercept = { VIRT_PATH, "unnamed-gpio-out" }
#define PORT_A_PINS	.board = &lm3s, .intercept = { PORT_A_PATH, "unnamed-gpio-out" }
const struct qt_case qt_cases[] = {
	{ .name = "pins", VIRT_PINS, .devices = QT_DEVICES(&virt_gpio_polled), .run = pins },
	{ .name = "stellaris-pins", PORT_A_PINS, .devices = QT_DEVICES(&port_a), .run = pins },
	{ .name = "edges", .board = &arm_virt, .devices = QT_DEVICES(&virt_gpio), .run = edges },
	{ .name = "stellaris-edges", PORT_A_PINS, .devices = QT_DEVICES(&port_a), .run = edges },
	{ .name = "power-key", .board = &arm_virt, .devices = QT_DEVICES(&virt_gpio), .run = power_key },
	{ .name = "buttons", PORT_A_PINS, .devices = QT_DEVICES(&port_e, &port_f), .run = buttons },
	{ .name = "registers", PORT_A_PINS, .devices = QT_DEVICES(&port_a_shared), .run = registers,
	  .args = QT_LIST("-trace", "pl061_write"),
	  .guest_errors = "the log holds the trace of register writes" },
	{ .name = "lock", PORT_A_PINS, .devices = QT_DEVICES(&port_a), .run = lock },
	{ .name = "inflight", PORT_A_PINS, .devices = QT_DEVICES(&port_a), .run = inflight },
	{ .name = "choice", VIRT_PINS, .devices = QT_DEVICES(&cut, &uart, &no_interrupt), .run = choice },
	{0}
};
