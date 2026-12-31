/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_imx_gpio against QEMU's imx.gpio on five boards. qtest reports the level
 * of each output line and drives the inputs, so the test sees the pins from
 * outside. The model looks for edges only on pins that are outputs, where the
 * chip does it on all, so the edge cases make their pins outputs and
 * still drive them from outside.
 */
#include <stdio.h>
#include <string.h>
#include <udi.h>
#include "../common/gpio/gpio_gio.h"
#include "../udi_imx_gpio/imx_gpio_gio.h"
#include "qtest.h"
#include "mk_gio.h"

#define PINS	32
#define DR	0x00
#define GDIR	0x04
#define ICR1	0x0c
#define ICR2	0x10
#define IMR	0x14
#define ISR	0x18
#define SEL	0x1c

#define BOTH	(IMX_GPIO_GIO_RISING | IMX_GPIO_GIO_FALLING)
#define HIGH_OUTPUT (GPIO_GIO_OUTPUT | GPIO_GIO_HIGH)

static uint64_t base(void) { return qt_case->devices[0]->regs[0].base; }
static uint32_t reg(unsigned offset) { return (uint32_t)qt_read(base() + offset, 4, QT_LITTLE); }
static void set_reg(unsigned offset, uint32_t value) { qt_write(base() + offset, 4, QT_LITTLE, value); }

/* ---- the boards, with their first port -------------------------------------- */

#define BOARD(id, machine_, controller, path_)					\
	static const struct qt_board id = {					\
		.name = machine_, .qemu = "arm", .machine = machine_,		\
		.intercept = { .path = controller } };				\
	static const char id##_path[] = path_
#define PORT(id, base_, size_, ...)						\
	static const struct qt_device id = {					\
		.name = #id, .compatible = { __VA_ARGS__ },			\
		.regs = { { .base = (base_), .size = (size_), .widths = 4 } },	\
		.irqs = { QT_LINE(LOW_LINE), QT_LINE(HIGH_LINE) } }

BOARD(sabrelite, "sabrelite", "/machine/soc/a9mpcore/gic", "/machine/soc/gpio1");
#define LOW_LINE	66
#define HIGH_LINE	67
PORT(mx6_port1, 0x0209c000, 0x4000, "fsl,imx6q-gpio", "fsl,imx35-gpio");
/* The model of this board has both interrupts and uses only the first. */
BOARD(mcimx6ul, "mcimx6ul-evk", "/machine/soc/a7mpcore/gic", "/machine/soc/gpio0");
PORT(mx6ul_port1, 0x0209c000, 0x4000, "fsl,imx6ul-gpio", "fsl,imx35-gpio");
#undef LOW_LINE
#undef HIGH_LINE

/* QEMU 8.2.2 does not connect the interrupts of this board's ports. */
static const struct qt_board mcimx7d = {
	.name = "mcimx7d-sabre", .qemu = "arm", .machine = "mcimx7d-sabre",
	.intercept = { .path = "/machine/soc/gpio0", .output = "sysbus-irq" },
};
static const char mcimx7d_path[] = "/machine/soc/gpio0";
#define LOW_LINE	0
#define HIGH_LINE	1
PORT(mx7_port1, 0x30200000, 0x10000, "fsl,imx7d-gpio", "fsl,imx35-gpio");
#undef LOW_LINE
#undef HIGH_LINE

BOARD(imx25, "imx25-pdk", "/machine/soc/avic", "/machine/soc/gpio[0]");
static const struct qt_device mx25_port1 = {
	.name = "mx25_port1", .compatible = { "fsl,imx25-gpio", "fsl,imx35-gpio" },
	.regs = { { .base = 0x53fcc000, .size = 0x4000, .widths = 4 } }, .irqs = { QT_LINE(52) },
};
BOARD(kzm, "kzm", "/machine/soc/avic", "/machine/soc/gpio[0]");
static const struct qt_device mx31_port1 = {
	.name = "mx31_port1", .compatible = { "fsl,imx31-gpio" },
	.regs = { { .base = 0x53fcc000, .size = 0x4000, .widths = 4 } }, .irqs = { QT_LINE(52) },
};

static const char *path(void)
{
	return qt_case->board == &sabrelite ? sabrelite_path : qt_case->board == &mcimx6ul ? mcimx6ul_path :
	       qt_case->board == &mcimx7d ? mcimx7d_path : qt_case->board == &imx25 ? imx25_path : kzm_path;
}
static bool imx31(void) { return qt_case->board == &kzm; }

/* For the cases that intercept the pins and not an interrupt. The test can
 * also add an interrupt of another device, or of a pin that the model does
 * not look at. */
static unsigned others;
static bool pin_event;

static bool shared_line(void)
{
	if (others) {
		others--;
		return true;
	}
	if (pin_event && !reg(IMR))		/* the driver has masked it */
		pin_event = false;
	return pin_event || (reg(ISR) & reg(IMR)) != 0;
}
#define SHARED(id, base_, ...) \
	static const struct qt_device id = { \
		.name = #id, .compatible = { __VA_ARGS__ }, .irqs = { QT_ASSERTED(shared_line) }, \
		.regs = { { .base = (base_), .size = 0x4000, .widths = 4 } } }
SHARED(mx6_pins, 0x0209c000, "fsl,imx6q-gpio", "fsl,imx35-gpio");
SHARED(mx6ul_pins, 0x0209c000, "fsl,imx6ul-gpio", "fsl,imx35-gpio");
SHARED(mx7_pins, 0x30200000, "fsl,imx7d-gpio", "fsl,imx35-gpio");
SHARED(mx25_pins, 0x53fcc000, "fsl,imx25-gpio", "fsl,imx35-gpio");
SHARED(mx31_pins, 0x53fcc000, "fsl,imx31-gpio");

/* ---- requests ------------------------------------------------------------- */

static unsigned request(unsigned op, uint32_t lo, uint32_t hi, void *data, unsigned size)
{
	return mk_gio(0, op, (uint64_t)hi << 32 | lo, data, size, 10);
}

static unsigned set_function(unsigned pin, unsigned function)
{
	return request(GPIO_GIO_OP_SET_FUNCTION, pin, function, NULL, 0);
}

static unsigned set_edges(unsigned pin, unsigned edges)
{
	return request(IMX_GPIO_GIO_OP_SET_EDGES, pin, edges, NULL, 0);
}

/* The one word that an operation returns. */
static bool returns(unsigned op, uint32_t lo, uint32_t want)
{
	uint8_t b[4] = { 0xaa, 0xaa, 0xaa, 0xaa };
	unsigned status = request(op, lo, 0, b, 4);
	uint32_t got = b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;

	if (status != UDI_OK || got != want)
		qt_log("operation %x of %u: status %u, %08x instead of %08x", op, lo, status, got, want);
	return status == UDI_OK && got == want;
}
static bool levels(uint32_t want) { return returns(GPIO_GIO_OP_LEVELS, 0, want); }

static void put32(uint8_t *b, uint32_t v)
{
	unsigned i;

	for (i = 0; i < 4; i++)
		b[i] = (uint8_t)(v >> 8 * i);
}

static uint32_t get32(const uint8_t *b)
{
	return b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;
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
	return qt_check(qt_bound("imxgpio") == 1 && mk_gio_units() == 1, "driver and client are bound %s", when);
}

static void drive(unsigned p, bool level) { qt_set_line(path(), NULL, p, level); }

/* ---- pins ---------------------------------------------------------------------- */

/* The test's own record. The line of a pin keeps its level when the pin
 * becomes an input. */
static uint32_t is_output, latch, outside, line;

static void now_output(uint32_t mask)
{
	line = (line & ~mask) | (latch & mask);
}

static uint32_t lines(void)
{
	uint32_t v = 0;
	unsigned p;

	for (p = 0; p < PINS; p++)
		v |= (uint32_t)qt_line_level(p) << p;
	return v;
}

static uint32_t expected(void) { return (latch & is_output) | (outside & ~is_output); }

/* Compares the lines and the registers, not going through the driver. */
static bool as_expected(void)
{
	if (qt_fault("other-writer"))
		set_reg(DR, reg(DR) ^ 1u << 13);
	if (lines() == line && reg(GDIR) == is_output && reg(DR) == expected())
		return true;
	qt_log("lines %08x of %08x, GDIR %08x of %08x, DR %08x of %08x", lines(), line, reg(GDIR), is_output,
	       reg(DR), expected());
	return false;
}

#define STEPS	500

static void pins(void)
{
	static uint8_t random[STEPS][12];
	unsigned p, i, n = 0, good = 0;
	uint32_t before;

	if (!bound("at first"))
		return;
	qt_check(mk_gio_size(0) == PINS, "the controller has %lu pins", mk_gio_size(0));
	qt_check(as_expected() && levels(0), "all pins are inputs and low");

	/* What comes in from outside. */
	for (p = 0; p < PINS; p++) {
		drive(p, true);
		n += levels(1u << p);
		drive(p, false);
		n += levels(0);
	}
	qt_check(n == 2 * PINS, "%u inputs go high and low one by one", n / 2);

	/* What goes out. */
	for (p = n = 0; p < PINS; p++)
		n += set_function(p, GPIO_GIO_OUTPUT) == UDI_OK;
	is_output = ~0u;
	qt_check(n == PINS && as_expected(), "%u pins are outputs", n);
	for (p = n = 0; p < PINS; p++)
		n += write_pins(1u << p, ~0u) == UDI_OK && lines() == 1u << p && levels(1u << p) &&
			write_pins(1u << p, 0) == UDI_OK && lines() == 0;
	qt_check(n == PINS, "%u outputs go high and low one by one", n);
	qt_check(write_pins(~0u, 0x9c3a55f1) == UDI_OK && lines() == 0x9c3a55f1 &&
		 write_pins(~0u, ~0x9c3a55f1u) == UDI_OK && lines() == ~0x9c3a55f1u && levels(~0x9c3a55f1u),
		 "two patterns are on all outputs");
	latch = line = ~0x9c3a55f1u;

	/* Anything goes. */
	qt_pattern(random, sizeof random, 0x318);
	for (i = 0; i < STEPS; i++) {
		const uint8_t *r = random[i];
		uint32_t mask = get32(r + 4), value = get32(r + 8);
		unsigned status = UDI_OK;

		p = r[1] % PINS;
		switch (r[0] % 5) {
		case 0:
			status = write_pins(mask, value);
			mask &= is_output;
			latch = (latch & ~mask) | (value & mask);
			now_output(mask);
			break;
		case 1:
			status = set_function(p, GPIO_GIO_INPUT);
			is_output &= ~(1u << p);
			break;
		case 2:
			status = set_function(p, r[2] & 1 ? HIGH_OUTPUT : GPIO_GIO_OUTPUT);
			is_output |= 1u << p;
			latch = (latch & ~(1u << p)) | (uint32_t)(r[2] & 1) << p;
			now_output(1u << p);
			break;
		default:
			drive(p, r[2] & 1);
			outside = (outside & ~(1u << p)) | (uint32_t)(r[2] & 1) << p;
		}
		good += status == UDI_OK && as_expected() && levels(expected());
	}
	for (p = n = 0; p < PINS; p++)
		n += returns(GPIO_GIO_OP_FUNCTION, p, is_output >> p & 1 ? GPIO_GIO_OUTPUT : GPIO_GIO_INPUT);
	qt_check(good == STEPS && n == PINS, "after %u of %u random steps all pins are right", good, STEPS);

	set_function(2, HIGH_OUTPUT);
	set_function(29, GPIO_GIO_OUTPUT);
	before = lines();
	n = reg(GDIR);
	qt_check((before & 0x20000004) == 4, "pin 2 is high and pin 29 low");
	qt_unbind("imxgpio");
	good = lines() == before && reg(GDIR) == n;
	qt_rescan();
	if (bound("again"))
		qt_check(good && lines() == before && reg(GDIR) == n, "unbinding and binding change no pin");
}

/* ---- edges ----------------------------------------------------------------------- */

static unsigned events(void) { return mk_gio_events(0, NULL); }

static void deliver(void)
{
	while (qt_poll())
		;
}

/* Move a pin and count the events, which must all be from it. */
static bool moves(unsigned p, bool level, unsigned want)
{
	unsigned before = events(), code = p;

	drive(p, level);
	deliver();
	if (events() != before + want) {
		qt_log("pin %u goes %s: %u events instead of %u", p, level ? "high" : "low", events() - before, want);
		return false;
	}
	mk_gio_events(0, &code);
	return !want || code == p;
}

/* Ask for edges of a pin that is low or high. Those from before do not count. */
static bool reports(unsigned p, unsigned e, bool first)
{
	unsigned rising = e & IMX_GPIO_GIO_RISING ? 1 : 0, falling = e & IMX_GPIO_GIO_FALLING ? 1 : 0;
	unsigned other = (p + 19) % PINS, before = events();

	/* The driver reads the level in DR, which for an output is what it should
	 * be. An input has no such difference. */
	write_pins(1u << p, first ? ~0u : 0);
	drive(p, !first);
	drive(p, first);
	if (set_edges(p, e) != UDI_OK)
		return false;
	deliver();
	if (events() != before) {
		qt_log("pin %u is %s: an event before it moves", p, first ? "high" : "low");
		return false;
	}
	return moves(p, !first, first ? falling : rising) && moves(p, !first, 0) &&
		moves(p, first, first ? rising : falling) && moves(p, first, 0) &&
		moves(other, true, 0) && moves(other, false, 0);
}

static void edges(void)
{
	unsigned p, e, first, n = 0, before;
	unsigned long interrupts = qt_interrupts(NULL);

	if (!bound("at first"))
		return;
	for (p = 0; p < PINS; p++) {
		n += set_function(p, GPIO_GIO_OUTPUT) == UDI_OK;
		n += moves(p, true, 0) && moves(p, false, 0);
	}
	qt_check(n == 2 * PINS && qt_interrupts(NULL) == interrupts, "nothing is reported at first");

	/* The pin is low when the client asks, and in the second round high. */
	for (first = n = 0; first < 2; first++)
		for (p = 0; p < PINS; p++)
			for (e = 0; e < 4; e++)
				n += reports(p, e, first) && set_edges(p, 0) == UDI_OK &&
					moves(p, true, 0) && moves(p, false, 0);
	qt_check(n == PINS * 8, "%u of %u settings report the edges they should", n, PINS * 8);
	interrupts = qt_interrupts(NULL) - interrupts;
	qt_check(interrupts == PINS * 8, "%lu interrupts", interrupts);

	write_pins(~0u, 0);

	/* Pins that move together, one that comes back and one that does not move. */
	before = events();
	for (p = n = 0; p < PINS; p++)
		n += set_edges(p, BOTH) == UDI_OK;
	qt_check(n == PINS && events() == before && reg(IMR) == ~0u, "all pins are watched");
	qt_hold_interrupts(true);
	for (p = 0; p < PINS; p++)
		if (p != 21 || qt_fault("extra-edge"))
			drive(p, true);
	drive(9, false);
	deliver();
	n = events() - before;
	if (qt_case->board == &sabrelite)
		qt_check(qt_line_level(66) && qt_line_level(67), "both interrupts are asserted");
	qt_hold_interrupts(false);
	deliver();
	/* Without EDGE_SEL the driver waits for the levels in turn, so it sees both
	 * edges of pin 9 where one interrupt says no more than that it moved. */
	qt_check(n == 0 && events() - before == PINS - 1u + imx31(),
		 "%u pins moved while the interrupt was held: %u events", PINS - 1, events() - before);
	for (p = n = 0; p < PINS; p++)
		n += p == 9 || p == 21 ? moves(p, true, 1) : moves(p, false, 1);
	qt_check(n == PINS && reg(IMR) == ~0u, "each still reports its next edge");

	if (qt_case->board == &sabrelite) {
		qt_hold_interrupts(true);
		drive(15, true);
		deliver();
		qt_check(qt_line_level(66) && !qt_line_level(67), "pin 15 is on the first interrupt");
		drive(16, true);
		deliver();
		qt_check(qt_line_level(67), "pin 16 is on the second");
		qt_hold_interrupts(false);
		deliver();
	}

	qt_unbind("imxgpio");
	qt_check(reg(IMR) == 0, "unbinding turns the interrupts off");
	drive(0, true);
	drive(0, false);
	drive(9, false);
	qt_rescan();
	if (bound("again")) {
		before = events();
		qt_run(1000);
		qt_check(events() == before && moves(0, true, 0) && moves(0, false, 0), "no edge outlives a client");
		qt_check(set_edges(0, IMX_GPIO_GIO_RISING) == UDI_OK && moves(0, true, 1), "they work again");
	}
}

/* ---- several ports ------------------------------------------------------------------- */

static const struct qt_device mx6_port3 = {
	.name = "mx6_port3", .compatible = { "fsl,imx6q-gpio", "fsl,imx35-gpio" },
	.regs = { { .base = 0x020a4000, .size = 0x4000, .widths = 4 } }, .irqs = { QT_LINE(70), QT_LINE(71) },
};
static const struct qt_device mx6_port6 = {
	.name = "mx6_port6", .compatible = { "fsl,imx6q-gpio", "fsl,imx35-gpio" },
	.regs = { { .base = 0x020b0000, .size = 0x4000, .widths = 4 } }, .irqs = { QT_LINE(76), QT_LINE(77) },
};
static const struct qt_device mx6_port7 = {
	.name = "mx6_port7", .compatible = { "fsl,imx6q-gpio", "fsl,imx35-gpio" },
	.regs = { { .base = 0x020b4000, .size = 0x4000, .widths = 4 } }, .irqs = { QT_LINE(78), QT_LINE(79) },
};

static void ports(void)
{
	static const char *const gpio[] = {
		"/machine/soc/gpio1", "/machine/soc/gpio3", "/machine/soc/gpio6", "/machine/soc/gpio7"
	};
	static const unsigned pin[] = { 3, 30 };
	unsigned i, k, u, n = 0, code;

	qt_check(qt_bound("imxgpio") == 4 && mk_gio_units() == 4, "four of the seven ports are bound");
	for (i = 0; i < 4; i++)
		for (k = 0; k < 2; k++) {
			uint64_t request = (uint64_t)GPIO_GIO_OUTPUT << 32 | pin[k];

			n += mk_gio((int)i, GPIO_GIO_OP_SET_FUNCTION, request, NULL, 0, 10) == UDI_OK;
			request = (uint64_t)IMX_GPIO_GIO_RISING << 32 | pin[k];
			n += mk_gio((int)i, IMX_GPIO_GIO_OP_SET_EDGES, request, NULL, 0, 10) == UDI_OK;
		}
	qt_check(n == 16, "two pins of each are watched");
	for (i = n = 0; i < 4; i++)
		for (k = 0; k < 2; k++) {
			unsigned long before = qt_interrupts(qt_case->devices[i]->name);

			qt_set_line(gpio[i], NULL, pin[k], true);
			deliver();
			for (u = 0; u < 4; u++) {
				code = 99;
				n += mk_gio_events((int)u, &code) == (u < i ? 2 : u > i ? 0 : k + 1) &&
					(u != i || code == pin[k]);
			}
			n += qt_interrupts(qt_case->devices[i]->name) == before + 1;
		}
	qt_check(n == 40, "an edge interrupts the port that it is on, and no other has an event");
	qt_unbind("imxgpio");
}

/* ---- writes, as QEMU traces them ------------------------------------------------------ */

struct write { unsigned offset; uint32_t value; };
static struct write writes[1000];

/* Returns the number of register writes since the last call. */
static unsigned traced(void)
{
	static unsigned before;
	FILE *log = fopen(qt_path("guest-errors.log"), "r");
	unsigned long long address, value;
	unsigned n = 0;
	char text[300], *at;

	qt_qemu_finish();
	while (log && fgets(text, sizeof text, log)) {
		if (!strstr(text, "memory_region_ops_write") || !(at = strstr(text, " addr 0x")) ||
		    sscanf(at, " addr 0x%llx value 0x%llx", &address, &value) != 2 ||
		    address < base() || address >= base() + 0x20)
			continue;
		if (n >= before && n - before < 1000)
			writes[n - before] = (struct write){ (unsigned)(address - base()), (uint32_t)value };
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
		qt_log("write %u of %u: %02x = %08x", i, got, writes[i].offset, writes[i].value);
	return ok;
}

static void registers(void)
{
	uint8_t b[12];
	unsigned n, p, code = 0;

	if (!bound("at first"))
		return;
	qt_check(WRITES({ IMR, 0 }, { ISR, ~0u }), "binding only turns the interrupts off");

	/* Pin 7 is a low output, pin 8 a high input and pin 9 a high output. */
	set_function(7, GPIO_GIO_OUTPUT);
	set_function(9, HIGH_OUTPUT);
	drive(8, true);
	traced();
	n = set_function(7, HIGH_OUTPUT);
	qt_check(n == UDI_OK && WRITES({ DR, 0x380 }, { GDIR, 0x280 }), "an output changes its level");
	n = set_function(20, HIGH_OUTPUT);
	qt_check(n == UDI_OK && (qt_fault("other-order") ? WRITES({ GDIR, 0x100280 }, { DR, 0x100380 }) :
		 WRITES({ DR, 0x100380 }, { GDIR, 0x100280 })), "a pin has its level before it is an output");
	n = set_function(20, GPIO_GIO_INPUT);
	qt_check(n == UDI_OK && WRITES({ GDIR, 0x280 }), "it becomes an input");
	n = write_pins(0x80000280, 0x80000200);
	qt_check(n == UDI_OK && WRITES({ DR, 0x80000300 }), "one write changes any number of pins");
	n = set_edges(17, IMX_GPIO_GIO_FALLING);
	qt_check(n == UDI_OK && WRITES({ IMR, 0 }, { ICR2, 3 << 2 }, { SEL, 0 }, { ISR, 1 << 17 }, { IMR, 1 << 17 }),
		 "an interrupt is masked while it changes, and cleared before it is on");
	n = set_edges(30, BOTH);
	qt_check(n == UDI_OK && WRITES({ IMR, 1 << 17 }, { ICR2, 2u << 28 | 3 << 2 }, { SEL, 1 << 30 }, { ISR, 1 << 30 },
				       { IMR, 1 << 30 | 1 << 17 }), "that leaves the one of another pin alone");
	n = set_edges(30, 0);
	qt_check(n == UDI_OK && WRITES({ IMR, 1 << 17 }, { ICR2, 2u << 28 | 3 << 2 }, { SEL, 0 }, { ISR, 1 << 30 },
				       { IMR, 1 << 17 }), "and off again");

	/* An input pin. The model does not notice its edge, so the test plays the
	 * controller: ISR is read once to claim the interrupt and once to
	 * collect. */
	n = events();
	qt_inject(qt_case->devices[0]->name, 0, ISR, 1 << 17 | 1 << 3, 2);
	pin_event = true;
	deliver();
	mk_gio_events(0, &code);
	qt_check(events() == n + 1 && code == 17 && !qt_injections_left() &&
		 WRITES({ IMR, 0 }, { ISR, 1 << 17 }, { IMR, 1 << 17 }),
		 "all pins are masked until the driver has an edge, and only what it watches is cleared");

	/* Interrupts of the other device. Pin 3 has an edge that nobody asked for. */
	qt_unclaimed();
	n = events();
	others = 1;
	deliver();
	qt_check(!others && qt_unclaimed() == 1 && traced() == 0, "an interrupt of another device is left alone");
	qt_inject(qt_case->devices[0]->name, 0, ISR, 1 << 3, 1);
	others = 1;
	deliver();
	qt_check(!qt_injections_left() && qt_unclaimed() == 1 && traced() == 0 && events() == n,
		 "so is one with an edge on a pin that is not watched");
	set_edges(17, 0);

	/* What must not reach the registers. */
	traced();
	memset(b, 0, sizeof b);
	n = 0;
	for (p = PINS; p; p = p == PINS ? 0x80000000 : p == 0x80000000 ? ~0u : 0) {
		n += set_function(p, GPIO_GIO_OUTPUT) == UDI_STAT_NOT_UNDERSTOOD;
		n += request(GPIO_GIO_OP_FUNCTION, p, 0, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
		n += set_edges(p, 1) == UDI_STAT_NOT_UNDERSTOOD;
		n += request(GPIO_GIO_OP_LEVELS, p, 0, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
		n += request(GPIO_GIO_OP_WRITE, p, 0, b, 8) == UDI_STAT_NOT_UNDERSTOOD;
	}
	n += request(GPIO_GIO_OP_LEVELS, 1, 0, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(GPIO_GIO_OP_WRITE, 1, 0, b, 8) == UDI_STAT_NOT_UNDERSTOOD;
	qt_check(n == 17, "pins and banks that do not exist are refused");
	qt_check(set_function(3, GPIO_GIO_ALT(0)) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_function(3, GPIO_GIO_HIGH) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_function(3, 0x10001) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_edges(3, 4) == UDI_STAT_NOT_UNDERSTOOD, "so are unknown functions and edges");
	for (p = n = 0; p <= 12; p++) {
		n += p != 4 && request(GPIO_GIO_OP_LEVELS, 0, 0, b, p) == UDI_STAT_NOT_UNDERSTOOD;
		n += p != 4 && request(GPIO_GIO_OP_FUNCTION, 0, 0, b, p) == UDI_STAT_NOT_UNDERSTOOD;
		n += p != 8 && request(GPIO_GIO_OP_WRITE, 0, 0, b, p) == UDI_STAT_NOT_UNDERSTOOD;
	}
	n += request(GPIO_GIO_OP_SET_FUNCTION, 0, 1, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(IMX_GPIO_GIO_OP_SET_EDGES, 0, 1, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(GPIO_GIO_OP_LEVELS, 0, 1, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(GPIO_GIO_OP_FUNCTION, 0, 1, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
	qt_check(n == 3 * 12 + 4, "so are wrong sizes and parameters, %u", n);
	qt_check(request(UDI_GIO_OP_READ, 0, 0, b, 4) == UDI_STAT_NOT_SUPPORTED &&
		 request(GPIO_GIO_OP_SET_PULL, 0, 1, NULL, 0) == UDI_STAT_NOT_SUPPORTED &&
		 request(UDI_GIO_OP_CUSTOM + 5, 0, 0, NULL, 0) == UDI_STAT_NOT_SUPPORTED,
		 "so are pull resistors and other operations");
	qt_check(traced() == 0, "none of them writes a register");
	qt_unbind("imxgpio");
	qt_check(WRITES({ IMR, 0 }, { ISR, ~0u }), "unbinding only turns the interrupts off");
}

/* ---- many requests ------------------------------------------------------------------------ */

/* Unbind when the main loop has run this often since the requests were made. */
static bool unbind_after(unsigned passes, unsigned *served)
{
	static uint8_t b[MK_GIO_SLOTS][8];
	uint32_t want = 0, bit;
	unsigned status, i, n = 0, ended = 0;

	write_pins(~0u, 0);
	for (i = 0; i < MK_GIO_SLOTS; i++) {
		put32(b[i], 5u << i);
		put32(b[i] + 4, 4u << i);
		n += !mk_gio_start(0, (int)i, GPIO_GIO_OP_WRITE, 0, b[i], 8);
	}
	drive(30, true);				/* an edge to report */
	while (passes--)
		qt_poll();
	qt_unbind_start("imxgpio");
	if (n != MK_GIO_SLOTS || !QT_WAIT(qt_unbound(), 100))
		return false;
	for (i = *served = 0; i < MK_GIO_SLOTS; i++) {
		status = ~0u;
		mk_gio_done(0, (int)i, &status, NULL);
		*served += status == UDI_OK;
		ended += status == UDI_STAT_TERMINATED;
		bit = 1u << i;
		if (status == UDI_OK)
			want = (want & ~(5 * bit)) | 4 * bit;
	}
	drive(30, false);
	if (qt_fault("other-writer"))
		set_reg(DR, ~reg(DR));
	return *served + ended == MK_GIO_SLOTS && lines() == want && reg(IMR) == 0;
}

static void inflight(void)
{
	unsigned i, p, n, served = 0;

	for (i = 0; i < 2; i++) {
		if (i)
			qt_rescan();
		if (!bound(i ? "again" : "at first"))
			return;
		for (p = n = 0; p < PINS; p++)
			n += set_function(p, GPIO_GIO_OUTPUT) == UDI_OK;
		n += set_edges(30, BOTH) == UDI_OK;
		n = n == PINS + 1 && unbind_after(i, &served);
		/* In the first round the unbind overtakes them, in the second they
		 * are done before it. */
		qt_check(n && served == (i ? MK_GIO_SLOTS : 0),
			 "unbound with %d requests and an edge: %u were served, as the pins show", MK_GIO_SLOTS, served);
	}
}

/* ---- descriptions --------------------------------------------------------------------------- */

static const struct qt_device cut = {
	.name = "cut", .compatible = { "fsl,imx35-gpio" }, .regs = { { .base = 0x0209c000, .size = 0x1c, .widths = 4 } },
};
/* Other registers. */
static const struct qt_device imx21 = {
	.name = "imx21", .compatible = { "fsl,imx27-gpio", "fsl,imx21-gpio" },
	.regs = { { .base = 0x0209c000, .size = 0x4000, .widths = 4 } },
};
/* The i.MX35 names the i.MX31 as well. */
static const struct qt_device no_interrupt = {
	.name = "gpio", .compatible = { "fsl,imx35-gpio", "fsl,imx31-gpio" },
	.regs = { { .base = 0x0209c000, .size = 0x4000, .widths = 4 } },
};

static void choice(void)
{
	if (!bound("to the one good description of three"))
		return;
	qt_check(set_function(5, HIGH_OUTPUT) == UDI_OK && lines() == 0x20 && levels(0x20), "it works");
	qt_check(set_edges(5, IMX_GPIO_GIO_RISING) == UDI_STAT_NOT_SUPPORTED && reg(IMR) == 0,
		 "without an interrupt there are no edges");
}

/* It promises an interrupt that the bus cannot attach. */
static const struct qt_device half = {
	.name = "half", .compatible = { "fsl,imx6q-gpio", "fsl,imx35-gpio" },
	.regs = { { .base = 0x0209c000, .size = 0x4000, .widths = 4 } }, .irqs = { QT_LINE(66) },
	.attrs = { QT_U32("plat_nirq", 2) },
};

static void refused(void)
{
	set_reg(IMR, 1);
	qt_rescan();
	qt_check(reg(IMR) == 0, "the driver is tried, and turns the interrupts off");
	qt_check(qt_bound("imxgpio") == 0 && mk_gio_units() == 0 && qt_interrupts(NULL) == 0,
		 "the bind fails, and gives the first interrupt back");
}

#define PIN_CASE(name_, board_, device_, path_, run_) \
	{ .name = name_, .board = &board_, .devices = QT_DEVICES(&device_), .run = run_, \
	  .intercept = { path_, "unnamed-gpio-out" } }
#define EDGE_CASE(name_, board_, device_) \
	{ .name = name_, .board = &board_, .devices = QT_DEVICES(&device_), .run = edges }
const struct qt_case qt_cases[] = {
	PIN_CASE("pins", sabrelite, mx6_pins, "/machine/soc/gpio1", pins),
	PIN_CASE("pins-imx6ul", mcimx6ul, mx6ul_pins, "/machine/soc/gpio0", pins),
	PIN_CASE("pins-imx7d", mcimx7d, mx7_pins, "/machine/soc/gpio0", pins),
	PIN_CASE("pins-imx25", imx25, mx25_pins, "/machine/soc/gpio[0]", pins),
	PIN_CASE("pins-imx31", kzm, mx31_pins, "/machine/soc/gpio[0]", pins),
	EDGE_CASE("edges", sabrelite, mx6_port1),
	EDGE_CASE("edges-imx6ul", mcimx6ul, mx6ul_port1),
	EDGE_CASE("edges-imx7d", mcimx7d, mx7_port1),
	EDGE_CASE("edges-imx25", imx25, mx25_port1),
	EDGE_CASE("edges-imx31", kzm, mx31_port1),
	{ .name = "ports", .board = &sabrelite, .run = ports,
	  .devices = QT_DEVICES(&mx6_port1, &mx6_port3, &mx6_port6, &mx6_port7) },
	{ .name = "registers", .board = &sabrelite, .devices = QT_DEVICES(&mx6_pins), .run = registers,
	  .args = QT_LIST("-trace", "memory_region_ops_write"),
	  .guest_errors = "the log holds the trace of register writes" },
	PIN_CASE("inflight", sabrelite, mx6_pins, "/machine/soc/gpio1", inflight),
	PIN_CASE("inflight-imx31", kzm, mx31_pins, "/machine/soc/gpio[0]", inflight),
	{ .name = "choice", .board = &sabrelite, .devices = QT_DEVICES(&cut, &imx21, &no_interrupt), .run = choice,
	  .intercept = { "/machine/soc/gpio1", "unnamed-gpio-out" } },
	{ .name = "refused", .board = &sabrelite, .devices = QT_DEVICES(&half), .run = refused },
	{0}
};
