/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The PL061 of AArch64 virt with its power button, and with secure=on the one
 * whose pins switch the machine off and reset it. drive.py is the other half. */
#include "group.h"
#include <udi.h>
#include "gpio_gio.h"
#include "pl061_gio.h"
#include "mk_gio.h"
#include "mk_udi.h"

#define NODE		"arm,pl061"
#define DIR		0x400
#define IE		0x410
#define PINS		8
#define BUTTON		3		/* of the ordinary one */
#define OFF		0		/* of the secure one */
#define RESET		1

static const volatile mk_u8 *regs;
static mk_u32 reg(unsigned offset) { return *(const volatile mk_u32 *)(regs + offset); }

static unsigned
request(int unit, unsigned op, unsigned pin, unsigned arg, void *data, unsigned long len)
{
	return mk_gio(unit, op, (unsigned long)arg << 32 | pin, data, len, 1000);
}

static unsigned
write_pins(int unit, unsigned pins, unsigned level)
{
	mk_u8 b[8] = { 0 };

	b[0] = (mk_u8)pins;
	b[1] = (mk_u8)(pins >> 8);
	b[4] = (mk_u8)level;
	return request(unit, GPIO_GIO_OP_WRITE, 0, 0, b, 8);
}

static unsigned
levels(int unit)
{
	mk_u8 b[4] = { 0 };

	return request(unit, GPIO_GIO_OP_LEVELS, 0, 0, b, 4) == UDI_OK ? b[0] : ~0U;
}

/* ---- the ordinary one --------------------------------------------------------- */

static unsigned want_events;
static int events_there(void) { return mk_gio_events(0, 0) >= want_events; }

/* The host picks the levels and reads the register. */
static void
outputs(void)
{
	char text[32];
	unsigned i, k, v, n = 0;

	for (i = 0; i < PINS; i++)
		if (i != BUTTON)
			n += request(0, GPIO_GIO_OP_SET_FUNCTION, i, GPIO_GIO_OUTPUT, 0, 0) == UDI_OK;
	for (i = 0; i < 4; i++) {
		if (!mk_host(i ? "next" : "levels", text, sizeof text))
			return;
		for (k = v = 0; text[k] >= '0' && text[k] <= '9'; k++)
			v = v * 10 + (unsigned)(text[k] - '0');
		n += write_pins(0, 0xFF, v) == UDI_OK && levels(0) == v;
	}
	if (mk_host("compare", 0, 0) && n == 11)
		mk_pass("7 outputs take the host's levels");
	else
		mk_fail("outputs: %u of 11 steps", n);
}

static void
button(int line)
{
	mk_u64 irqs = mk_irq_count(line), start;
	unsigned i, code = 99, ok = 1;

	if (request(0, PL061_GIO_OP_SET_EDGES, BUTTON, PL061_GIO_RISING | PL061_GIO_FALLING, 0, 0) != UDI_OK) {
		mk_fail("no edges");
		return;
	}
	for (i = 0; i < 2; i++) {
		want_events = mk_gio_events(0, 0) + 1;
		if (!mk_host("press", 0, 0))
			return;
		ok &= (unsigned)mk_wait(events_there, 5000);
		start = mk_ticks;
		mk_gio_events(0, &code);
		ok &= code == BUTTON;
		want_events++;
		ok &= (unsigned)mk_wait(events_there, 5000) && (levels(0) >> BUTTON & 1) == 0;
		mk_gio_events(0, &code);
		ok &= code == BUTTON;
		mk_printf("released after %lu ticks\n", (unsigned long)(mk_ticks - start));
	}
	irqs = mk_irq_count(line) - irqs;
	if (ok && mk_gio_events(0, 0) == 4 && irqs == 4)
		mk_pass("the power button was pressed and released twice, with %lu interrupts",
			(unsigned long)irqs);
	else
		mk_fail("button: %u events, %lu interrupts, last from pin %u", mk_gio_events(0, 0),
			(unsigned long)irqs, code);
}

static void
errors(void)
{
	mk_u32 dir = reg(DIR), data = reg(0x3FC);
	unsigned n = 0;

	n += request(0, GPIO_GIO_OP_SET_FUNCTION, PINS, GPIO_GIO_OUTPUT, 0, 0) == UDI_STAT_NOT_UNDERSTOOD;
	n += write_pins(0, 0x100, 0) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(0, PL061_GIO_OP_SET_EDGES, PINS, 1, 0, 0) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(0, GPIO_GIO_OP_SET_PULL, 0, GPIO_GIO_PULL_UP, 0, 0) == UDI_STAT_NOT_SUPPORTED;
	if (n == 4 && reg(DIR) == dir && reg(0x3FC) == data)
		mk_pass("pin 8 and pull resistors are refused");
	else
		mk_fail("%u of 4 bad requests refused, DIR %x, DATA %x", n, reg(DIR), reg(0x3FC));
}

static void
unbind(void)
{
	static mk_u8 b[MK_GIO_SLOTS][8];
	unsigned i, status, served = 0, ended = 0, before, after;
	int left = 0;

	write_pins(0, 0xFF, 0);
	before = reg(DIR);
	for (i = 0; i < MK_GIO_SLOTS; i++) {
		b[i][0] = b[i][4] = (mk_u8)(1U << i % PINS);
		left += mk_gio_start(0, (int)i, GPIO_GIO_OP_WRITE, 0, b[i], 8) != 0;
	}
	if (left || !mk_unbind("pl061", 5000)) {
		mk_fail("unbind");
		return;
	}
	after = 0;
	for (i = 0; i < MK_GIO_SLOTS; i++) {
		status = 0;
		left += !mk_gio_done(0, (int)i, &status, 0);
		served += status == UDI_OK;
		ended += status == UDI_STAT_TERMINATED;
		if (status == UDI_OK && i % PINS != BUTTON)
			after |= 1U << i % PINS;
	}
	if (left == 0 && served + ended == MK_GIO_SLOTS && reg(IE) == 0 && reg(DIR) == before && reg(0x3FC) == after)
		mk_pass("unbound with %u requests: %u served, %u ended, interrupts off, pins as they were left",
			(unsigned)MK_GIO_SLOTS, served, ended);
	else
		mk_fail("unbind: %u served, %u ended, IE %x, DIR %x, DATA %x", served, ended, reg(IE),
			reg(DIR), reg(0x3FC));
}

/* ---- the secure one ------------------------------------------------------------- */

static int never(void) { return 0; }

/* Both pins start low. One goes high, and that is the end of this boot. */
static void
pull(int unit, unsigned pin, const char *what)
{
	if (request(unit, GPIO_GIO_OP_SET_FUNCTION, OFF, GPIO_GIO_OUTPUT, 0, 0) != UDI_OK ||
	    request(unit, GPIO_GIO_OP_SET_FUNCTION, RESET, GPIO_GIO_OUTPUT, 0, 0) != UDI_OK || levels(unit) != 0) {
		mk_fail("the pins are no outputs");
		return;
	}
	mk_udi_run(50);		/* nothing may happen yet */
	if (!mk_host(what, 0, 0))
		return;
	(void)write_pins(unit, 1U << pin, 0xFF);
	(void)mk_wait(never, 5000);
	mk_fail("%s: the machine still runs", what);
}

static void
secure(void)
{
	char text[32];
	const mk_plat_dev_t *d;
	int unit;

	/* Find the unit by what it does to the registers. */
	for (unit = 0; (d = mk_plat_by_compatible(NODE, unit)) != 0; unit++)
		if (d->reg[0].base == VIRT_SECURE_GPIO)
			break;
	if (!d || mk_gio_units() != 2) {
		mk_fail("%d controllers, %s secure one", mk_gio_units(), d ? "with a" : "no");
		return;
	}
	regs = mk_mmio_map(d->reg[0].base, 0x1000);
	if (request(unit, GPIO_GIO_OP_SET_FUNCTION, 7, GPIO_GIO_OUTPUT, 0, 0) != UDI_OK || reg(DIR) != 0x80 ||
	    request(unit, GPIO_GIO_OP_SET_FUNCTION, 7, GPIO_GIO_INPUT, 0, 0) != UDI_OK || reg(DIR) != 0) {
		mk_fail("unit %d is not the secure PL061", unit);
		return;
	}
	mk_pass("unit %d drives the secure PL061", unit);
	if (!mk_host("boot", text, sizeof text))
		return;
	switch (text[0]) {
	case '0':
		pull(unit, OFF, "power off");
		return;
	case '1':
		pull(unit, RESET, "reset");
		return;
	default:
		break;
	}
	mk_pass("this is boot 2, after a reset by the driver");
	mk_udi_report();
	/* The other one works in this world too, interrupts included. */
	if (request(!unit, PL061_GIO_OP_SET_EDGES, BUTTON, PL061_GIO_RISING, 0, 0) != UDI_OK)
		mk_fail("the ordinary PL061 has no edges");
	else if (mk_host("press", 0, 0)) {
		mk_udi_run(500);
		if (mk_gio_events(!unit, 0) == 1 && mk_irq_count(mk_plat_by_compatible(NODE, !unit)->irq[0]) == 1)
			mk_pass("the power button works next to it");
		else
			mk_fail("%u events of the power button", mk_gio_events(!unit, 0));
	}
	if (request(unit, GPIO_GIO_OP_SET_FUNCTION, PINS, GPIO_GIO_OUTPUT, 0, 0) == UDI_STAT_NOT_UNDERSTOOD)
		mk_pass("pin 8 is refused");
	else
		mk_fail("pin 8 was accepted");
	if (mk_unbind("pl061", 5000) && mk_unbind("pl061", 5000) && mk_bound("pl061") == 0)
		mk_pass("both are unbound");
	else
		mk_fail("unbind");
	if (reg(DIR) == 0 && reg(IE) == 0)
		mk_pass("the pins are as before");
	else
		mk_fail("DIR %x, IE %x", reg(DIR), reg(IE));
}

static void
test(void)
{
	const mk_plat_dev_t *d = mk_plat_by_compatible(NODE, 0);

	if (mk_variant()[0]) {
		secure();
		return;
	}
	mk_udi_report();
	if (!d || mk_bound("pl061") != 1 || mk_gio_units() != 1 || mk_gio_size(0) != PINS) {
		mk_fail("no PL061 with 8 pins");
		return;
	}
	mk_pass("PL061 with 8 pins on line %d", d->irq[0]);
	regs = mk_mmio_map(d->reg[0].base, 0x1000);
	outputs();
	button(d->irq[0]);
	errors();
	unbind();
}

MK_GROUP = { .name = "pl061", .test = test, .compatible = NODE };
