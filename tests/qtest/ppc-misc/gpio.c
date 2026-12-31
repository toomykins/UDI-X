/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The GPIO controller of ppce500. qtest drives its inputs and sees its outputs. */
#include "../common/gpio/gpio_gio.h"
#include "../udi_ppc_soc/qoriq_gpio_gio.h"
#include "ppc.h"

#define GPIO		0xfe00ff000ull
#define PATH		"/machine/unattached/device[8]"
#define PINS		32
#define GPDIR		0x00
#define GPDAT		0x08
#define GPIER		0x0c
#define GPIMR		0x10
#define GPICR		0x14

#define SET_EDGES	QORIQ_GPIO_GIO_OP_SET_EDGES
#define RISING		QORIQ_GPIO_GIO_RISING
#define FALLING		QORIQ_GPIO_GIO_FALLING
#define BOTH		(RISING | FALLING)
#define HIGH_OUTPUT	(GPIO_GIO_OUTPUT | GPIO_GIO_HIGH)

static uint32_t reg(unsigned r) { return (uint32_t)qt_read(GPIO + r, 4, QT_BIG); }
static bool asserted(void) { return (reg(GPIER) & reg(GPIMR)) != 0; }

/* The registers that the drivers write, in order */
static struct { uint32_t offset, value; } log_[16];
static unsigned n_log;
static bool absent;
static void watch(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	if (absent && !write)
		memset(bytes, 0xff, width);
	if (write && n_log < 16) {
		log_[n_log].offset = offset;
		log_[n_log++].value = (uint32_t)bytes[0] << 24 | (uint32_t)bytes[1] << 16 |
				      (uint32_t)bytes[2] << 8 | bytes[3];
	}
}

/* The outputs of the controller or the inputs of the interrupt controller can be
 * watched, not both. So .run of pins has the interrupt from the registers. */
#define GPIO_DEVICE(id, name_, size_, ...) \
	const struct qt_device id = { \
		.name = name_, .compatible = { "fsl,qoriq-gpio" }, \
		.regs = { { .base = GPIO, .size = size_, .widths = 4, .extra = watch } }, __VA_ARGS__ }
GPIO_DEVICE(gpio, "gpio", 0x1000, .irqs = { QT_LINE(47) });
GPIO_DEVICE(gpio_pins, "gpio", 0x1000, .irqs = { QT_ASSERTED(asserted) });
GPIO_DEVICE(gpio_no_irq, "gpio", 0x1000,);
GPIO_DEVICE(gpio_short, "gpio", 0x18, .irqs = { QT_ASSERTED(asserted) });
/* As in the device tree of a chip whose registers are little-endian */
const struct qt_device gpio_arm = {
	.name = "gpio-arm", .compatible = { "fsl,ls2080a-gpio", "fsl,qoriq-gpio" },
	.regs = { { .base = GPIO, .size = 0x1000, .widths = 4, .extra = watch } }, .irqs = { QT_ASSERTED(asserted) },
};

static uint32_t bits(uint32_t pins_)
{
	uint32_t r = 0;
	unsigned p;

	for (p = 0; p < PINS; p++)
		if (pins_ >> p & 1)
			r |= 0x80000000u >> p;
	return r;
}

static unsigned set_function(unsigned pin, unsigned function)
{
	return request(GPIO_GIO_OP_SET_FUNCTION, pin, function, NULL, 0);
}

static unsigned set_edges(unsigned pin, unsigned which) { return request(SET_EDGES, pin, which, NULL, 0); }

static unsigned write_pins(uint32_t mask, uint32_t value)
{
	uint8_t b[8];

	put32(b, mask);
	put32(b + 4, value);
	return request(GPIO_GIO_OP_WRITE, 0, 0, b, 8);
}

static bool returns(unsigned op, uint32_t lo, uint32_t want)
{
	uint8_t b[4] = { 0xaa, 0xaa, 0xaa, 0xaa };
	unsigned status = request(op, lo, 0, b, 4);

	if (status != UDI_OK || get32(b) != want)
		qt_log("operation %x of %u: status %u, %08x instead of %08x", op, lo, status, get32(b), want);
	return status == UDI_OK && get32(b) == want;
}

/* What the test expects, with pin p as bit p: direction, levels, and the lines
 * that leave the model. */
static uint32_t dir, level, line;

static void drive(unsigned pin, bool high)
{
	qt_set_line(PATH, NULL, pin, high);
	level = (level & ~(1u << pin)) | (uint32_t)high << pin;
}

/* The model drives a line only when the level of an output changes. So that of
 * a new output with another level stays as it was, unlike on the chip. */
static void expect_function(unsigned pin, unsigned function)
{
	uint32_t bit = 1u << pin;
	bool high = (function & GPIO_GIO_HIGH) != 0;

	if (function == GPIO_GIO_INPUT) {
		dir &= ~bit;
		return;
	}
	if ((dir & bit) && high != (level >> pin & 1))
		line = (line & ~bit) | (high ? bit : 0);
	level = (level & ~bit) | (high ? bit : 0);
	dir |= bit;
}

static void expect_write(uint32_t mask, uint32_t value)
{
	uint32_t change = (level ^ value) & mask & dir;

	level ^= change;
	line = (line & ~change) | (level & change);
}

static bool as_expected(void)
{
	uint32_t out = 0;
	unsigned p;

	if (qt_fault("other-writer"))
		qt_write(GPIO + GPDAT, 4, QT_BIG, reg(GPDAT) ^ 0x10);
	for (p = 0; p < PINS; p++)
		out |= (uint32_t)qt_line_level(p) << p;
	if (reg(GPDIR) != bits(dir) || reg(GPDAT) != bits(level) || out != line) {
		qt_log("direction %08x instead of %08x, levels %08x instead of %08x, lines %08x instead of %08x",
		       reg(GPDIR), bits(dir), reg(GPDAT), bits(level), out, line);
		return false;
	}
	return returns(GPIO_GIO_OP_LEVELS, 0, level);
}

#define STEPS	500

void pins(void)
{
	static uint8_t random[STEPS][12];
	unsigned p, i, n, good = 0;

	if (!bound("at first"))
		return;
	qt_check(mk_gio_size(0) == PINS && as_expected(), "there are 32 pins, all inputs and low");
	for (p = n = 0; p < PINS; p++) {
		drive(p, true);
		n += as_expected();
		drive(p, false);
		n += as_expected();
	}
	qt_check(n == 2 * PINS, "each input goes high and low alone");
	/* Pin 0 high switches the machine off. It has a case of its own. */
	for (p = 1, n = 0; p < PINS; p++) {
		n += returns(GPIO_GIO_OP_FUNCTION, p, GPIO_GIO_INPUT) && set_function(p, GPIO_GIO_OUTPUT) == UDI_OK;
		expect_function(p, GPIO_GIO_OUTPUT);
		n += returns(GPIO_GIO_OP_FUNCTION, p, GPIO_GIO_OUTPUT) && as_expected();
		n += write_pins(1u << p, ~0u) == UDI_OK;
		expect_write(1u << p, ~0u);
		n += qt_line_level(p) && as_expected();
		n += write_pins(1u << p, 0) == UDI_OK;
		expect_write(1u << p, 0);
		n += !qt_line_level(p) && as_expected();
	}
	qt_check(n == 6 * (PINS - 1), "each output goes high and low alone");

	qt_pattern(random, sizeof random, 0x8572);
	for (i = 0; i < STEPS; i++) {
		const uint8_t *r = random[i];
		uint32_t mask = get32(r + 4) & ~1u, value = get32(r + 8);
		unsigned status = UDI_OK, function;

		p = 1 + r[1] % (PINS - 1);
		switch (r[0] % 4) {
		case 0:
			status = write_pins(mask, value);
			expect_write(mask, value);
			break;
		case 1:
			if (!(dir >> p & 1))
				drive(p, r[2] & 1);
			break;
		default:
			function = r[0] % 4 == 2 ? GPIO_GIO_INPUT : r[2] & 1 ? HIGH_OUTPUT : GPIO_GIO_OUTPUT;
			status = set_function(p, function);
			expect_function(p, function);
			break;
		}
		good += status == UDI_OK && as_expected();
	}
	qt_check(good == STEPS, "after %u of %u random steps all pins and lines are right", good, STEPS);

	/* The pin has its level before it is an output. */
	set_function(9, GPIO_GIO_INPUT);
	expect_function(9, GPIO_GIO_INPUT);
	n_log = 0;
	set_function(9, HIGH_OUTPUT);
	expect_function(9, HIGH_OUTPUT);
	qt_check(n_log == 2 && log_[0].offset == GPDAT && (log_[0].value & bits(1u << 9)) && log_[1].offset == GPDIR,
		 "a pin gets its level before it is an output");
	qt_unbind("ppc_soc");
	qt_rescan();
	if (bound("again"))
		qt_check(as_expected() && reg(GPIMR) == 0, "unbinding and binding change no pin");
}

/* ---- edges ------------------------------------------------------------------------ */

/* Events since the last call: their number, and the last code */
static unsigned events(unsigned *code)
{
	static unsigned before;
	unsigned now, n;

	qt_run(200);
	now = mk_gio_events(0, code);
	n = now - before;
	before = now;
	return n;
}

static bool one_event(unsigned pin)
{
	unsigned code = 99, n = events(&code);

	if (n != 1 || code != pin)
		qt_log("pin %u: %u events, the last from %u", pin, n, code);
	return n == 1 && code == pin;
}

static bool no_event(void)
{
	unsigned code;

	return events(&code) == 0;
}

static unsigned refused(void)
{
	uint8_t b[12] = { 0 };
	unsigned n;

	n = set_edges(PINS, BOTH) == UDI_STAT_NOT_UNDERSTOOD;
	n += set_edges(4, 4) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(SET_EDGES | UDI_GIO_DIR_WRITE, 4, BOTH, b, 4) != UDI_OK;
	n += set_function(PINS, GPIO_GIO_INPUT) == UDI_STAT_NOT_UNDERSTOOD;
	n += set_function(4, GPIO_GIO_ALT(0)) == UDI_STAT_NOT_UNDERSTOOD;
	n += set_function(4, GPIO_GIO_HIGH) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(GPIO_GIO_OP_WRITE, 1, 0, b, 8) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(GPIO_GIO_OP_WRITE, 0, 0, b, 12) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(GPIO_GIO_OP_LEVELS, 1, 0, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(GPIO_GIO_OP_LEVELS, 0, 0, b, 8) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(GPIO_GIO_OP_FUNCTION, PINS, 0, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(GPIO_GIO_OP_SET_PULL, 4, GPIO_GIO_PULL_UP, NULL, 0) == UDI_STAT_NOT_SUPPORTED;
	n += request(UDI_GIO_OP_READ, 0, 0, b, 4) == UDI_STAT_NOT_SUPPORTED;
	return n;
}

void edges(void)
{
	unsigned p, n, code;
	unsigned long before;

	if (!bound("at first"))
		return;
	for (p = n = 0; p < PINS; p++) {
		n += set_edges(p, BOTH) == UDI_OK && reg(GPIMR) == bits(1u << p) && no_event();
		drive(p, true);
		if (qt_fault("extra-edge") && p == 7) {
			qt_run(200);
			drive(p, false);
		}
		n += one_event(p);
		drive(p, false);
		n += one_event(p);
		n += set_edges(p, 0) == UDI_OK && reg(GPIMR) == 0;
		drive(p, true);
		drive(p, false);
		n += no_event();
	}
	qt_check(n == 5 * PINS, "each pin reports its own edges while it is watched");
	qt_check(qt_interrupts("gpio") == 2 * PINS, "with an interrupt for each (%lu)", qt_interrupts("gpio"));

	/* The model gets this right for the last five pins only. */
	for (p = 0, n = 0; p < 27; p++) {
		n += set_edges(p, FALLING) == UDI_OK && reg(GPICR) == bits(1u << p);
		n += set_edges(p, BOTH) == UDI_OK && reg(GPICR) == 0;
		set_edges(p, 0);
	}
	qt_check(n == 2 * 27, "pins 0 to 26 are set to falling edges and back");
	for (n = 0; p < PINS; p++) {
		n += set_edges(p, FALLING) == UDI_OK;
		drive(p, true);
		n += no_event();
		drive(p, false);
		n += one_event(p);
		n += set_edges(p, BOTH) == UDI_OK && no_event();
		drive(p, true);
		n += one_event(p);
		drive(p, false);
		n += one_event(p) && set_edges(p, 0) == UDI_OK;
	}
	qt_check(n == 6 * 5, "pins 27 to 31 report falling edges only, and then both");
	qt_check(set_edges(5, RISING) == UDI_STAT_NOT_SUPPORTED && reg(GPIMR) == 0, "rising edges alone are refused");

	/* All at once, and none is lost while the interrupt is held back. */
	for (p = 0; p < PINS; p++)
		set_edges(p, BOTH);
	qt_hold_interrupts(true);
	for (p = 0; p < PINS; p++)
		drive(p, true);
	n = no_event();
	qt_hold_interrupts(false);
	n += events(&code) == PINS;
	qt_check(n == 2, "32 pins that move at once cause 32 events");
	qt_check(reg(GPIMR) == ~0u && reg(GPIER) == 0, "all are watched again after that");

	/* An edge of something else on the line */
	before = qt_interrupts("gpio");
	qt_inject("gpio", 0, GPIER, 0, 1);
	drive(3, false);
	n = one_event(3);
	qt_check(n && qt_unclaimed() == 1 && qt_interrupts("gpio") == before + 1,
		 "an interrupt without a cause in the registers is not claimed");

	/* An edge that nobody watches is not reported later. */
	set_edges(11, 0);
	drive(11, false);
	n = no_event();
	set_edges(11, BOTH);
	n += no_event();
	drive(11, true);
	n += one_event(11);
	qt_check(n == 3, "an edge from before is not reported");
	n = refused();
	qt_check(n == 13 && reg(GPIMR) == ~0u && reg(GPDIR) == 0, "%u of 13 wrong requests are refused and change nothing", n);

	qt_unbind("ppc_soc");
	drive(3, true);
	qt_check(reg(GPIMR) == 0 && reg(GPDAT) == bits(level), "no pin is watched after the unbind");
	qt_rescan();
	if (!bound("again"))
		return;
	set_edges(3, BOTH);
	qt_run(200);
	n = mk_gio_events(0, &code) == 0;
	drive(3, false);
	qt_run(200);
	n += mk_gio_events(0, &code) == 1;
	n += code == 3;
	qt_check(n == 3, "the next client gets its own edges only");
}

/* The board switches itself off when pin 0 goes high. */
void power_pin(void)
{
	const char *event;

	if (!bound("at first"))
		return;
	qt_check(set_function(0, GPIO_GIO_OUTPUT) == UDI_OK && write_pins(~1u, ~0u) == UDI_OK, "pin 0 is an output, and low");
	qt_qemu_finish();
	qt_qmp("{\"execute\": \"query-status\"}");
	qt_check(!qt_qmp_event("SHUTDOWN"), "the machine is on");
	qt_check(write_pins(1, 1) == UDI_OK, "pin 0 goes high");
	qt_qemu_finish();
	qt_qmp("{\"execute\": \"query-status\"}");
	event = qt_qmp_event("SHUTDOWN");
	qt_check(event && strstr(event, "guest-shutdown"), "that switches the machine off");
}

/* Unbind right after requests and an edge, before any has an answer. */
void gpio_inflight(void)
{
	static uint8_t b[8][8];
	unsigned i, status, ok = 0, ended = 0;

	if (!bound("at first"))
		return;
	for (i = 8; i < 16; i++)
		set_function(i, GPIO_GIO_OUTPUT);
	set_edges(20, BOTH);
	set_edges(21, BOTH);
	for (i = 0; i < 8; i++) {
		put32(b[i], 1u << (8 + i));
		put32(b[i] + 4, ~0u);
		if (mk_gio_start(0, (int)i, GPIO_GIO_OP_WRITE, 0, b[i], 8))
			qt_fatal("not accepted");
	}
	drive(20, true);
	drive(21, true);
	qt_unbind("ppc_soc");
	for (i = 0; i < 8; i++)
		if (mk_gio_done(0, (int)i, &status, NULL)) {
			bool high = (reg(GPDAT) & bits(1u << (8 + i))) != 0;

			ok += status == UDI_OK && high;
			ended += status == UDI_STAT_TERMINATED && !high;
		}
	qt_check(ok + ended == 8, "an unbind overtakes 8 requests: %u are done, %u ended without a trace", ok, ended);
	qt_check(reg(GPIMR) == 0, "no pin is watched");
	qt_rescan();
	if (!bound("again"))
		return;

	/* The client goes alone, and an interrupt comes after that. */
	set_edges(20, BOTH);
	qt_hold_interrupts(true);
	drive(20, false);
	qt_unbind("giomap");
	qt_hold_interrupts(false);
	drive(20, true);
	qt_run(200);
	qt_check(qt_bound("ppc_soc") == 1 && reg(GPIMR) == 0, "no pin is watched when the client goes alone");
	qt_unbind("ppc_soc");
}

void gpio_no_interrupt(void)
{
	if (!bound("at first"))
		return;
	qt_check(set_function(5, GPIO_GIO_OUTPUT) == UDI_OK && write_pins(1u << 5, ~0u) == UDI_OK &&
		 returns(GPIO_GIO_OP_LEVELS, 0, 1u << 5), "without an interrupt there are pins");
	qt_check(set_edges(6, BOTH) == UDI_STAT_NOT_SUPPORTED && reg(GPIMR) == 0, "and no edges");
	qt_unbind("ppc_soc");
}

void gpio_refused(void)
{
	qt_check(mk_gio_units() == 0 && n_log == 0,
		 "a node with too few registers and one of an ARM chip are refused, and nothing is written");
}
