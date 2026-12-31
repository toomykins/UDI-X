/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_xtfpga against the FPGA registers of QEMU's Xtensa boards. The test reads
 * and writes the registers itself to see what the driver did.
 */
#include <stdio.h>
#include <string.h>
#define UDI_X_CLK_VERSION 0x091
#include <udi.h>
#include <udi_x_clk.h>
#include "../common/gpio/gpio_gio.h"
#include "mk_gio.h"
#include "qt_clk.h"
#include "qtest.h"

#define MMU	0xf0000000u
#define NOMMU	0x90000000u
#define DATE	0x00
#define HZ	0x04
#define LEDS	0x08
#define SWITCHES 0x0c

#define REGS(io)	{ .name = "fpga", .compatible = { "udi,xtfpga-registers" }, \
	.regs = { { .base = (io) + 0x0d020000, .size = 0x14, .widths = 4 } }
#define CLOCK(io)	{ .name = "clock", .compatible = { "cdns,xtfpga-clock" }, \
	.regs = { { .base = (io) + 0x0d020004, .size = 4, .widths = 4 } }
#define BIG	.attrs = { QT_BOOL("plat_big_endian", 1) }

static const struct qt_device regs_le = REGS(MMU) }, clock_le = CLOCK(MMU) };
static const struct qt_device regs_be = REGS(MMU), BIG }, clock_be = CLOCK(MMU), BIG };
static const struct qt_device regs_nommu_be = REGS(NOMMU), BIG }, clock_nommu_be = CLOCK(NOMMU), BIG };
static struct qt_device changing = REGS(MMU) }, changing_clock = CLOCK(MMU) };

static bool big(void) { return qt_case->devices[0]->attrs[0].name != NULL; }

static uint32_t reg(unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[0]->regs[0].base + offset, 4, big() ? QT_BIG : QT_LITTLE);
}

static void set_reg(unsigned offset, uint32_t value)
{
	qt_write(qt_case->devices[0]->regs[0].base + offset, 4, big() ? QT_BIG : QT_LITTLE, value);
}

/* ---- pins ------------------------------------------------------------------ */

static unsigned request(unsigned op, uint32_t lo, uint32_t hi, void *data, unsigned size)
{
	unsigned status = mk_gio(0, op, (uint64_t)hi << 32 | lo, data, size, 10);

	if (qt_fault("other-writer"))
		set_reg(LEDS, reg(LEDS) ^ 0x20);
	return status;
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

static uint32_t word(unsigned op, unsigned n)
{
	uint8_t b[4];

	if (request(op, n, 0, b, 4) != UDI_OK)
		return ~0u;
	return b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;
}

static void leds(void)
{
	static const struct { unsigned op; uint32_t lo, hi; unsigned size, status; const char *what; } bad[] = {
		{ GPIO_GIO_OP_LEVELS, 1, 0, 4, UDI_STAT_NOT_UNDERSTOOD, "bank 1" },
		{ GPIO_GIO_OP_LEVELS, 0, 1, 4, UDI_STAT_NOT_UNDERSTOOD, "a second parameter" },
		{ GPIO_GIO_OP_LEVELS, 0, 0, 8, UDI_STAT_NOT_UNDERSTOOD, "two words of levels" },
		{ GPIO_GIO_OP_WRITE, 1, 0, 8, UDI_STAT_NOT_UNDERSTOOD, "a write to bank 1" },
		{ GPIO_GIO_OP_WRITE, 0, 0, 4, UDI_STAT_NOT_UNDERSTOOD, "a short write" },
		{ GPIO_GIO_OP_WRITE, 0, 0, 8, UDI_STAT_NOT_UNDERSTOOD, "a write to pins that do not exist" },
		{ GPIO_GIO_OP_FUNCTION, 16, 0, 4, UDI_STAT_NOT_UNDERSTOOD, "the function of pin 16" },
		{ GPIO_GIO_OP_SET_FUNCTION, 16, GPIO_GIO_INPUT, 0, UDI_STAT_NOT_UNDERSTOOD, "a function for pin 16" },
		{ GPIO_GIO_OP_SET_FUNCTION, 3, GPIO_GIO_INPUT, 0, UDI_STAT_NOT_UNDERSTOOD, "an LED as input" },
		{ GPIO_GIO_OP_SET_FUNCTION, 3, GPIO_GIO_ALT(0), 0, UDI_STAT_NOT_UNDERSTOOD, "another function" },
		{ GPIO_GIO_OP_SET_FUNCTION, 8, GPIO_GIO_OUTPUT, 0, UDI_STAT_NOT_UNDERSTOOD, "a switch as output" },
		{ GPIO_GIO_OP_SET_PULL, 8, GPIO_GIO_PULL_UP, 0, UDI_STAT_NOT_SUPPORTED, "a resistor" },
		{ UDI_GIO_OP_READ, 0, 0, 4, UDI_STAT_NOT_SUPPORTED, "a plain read" },
	};
	const unsigned n = sizeof bad / sizeof *bad;
	unsigned i, good = 0;
	uint32_t expected = 0x5a, seed = 1;

	qt_check(mk_gio_units() == 1 && mk_gio_size(0) == 16, "16 pins");
	qt_check(reg(LEDS) == 0x5a, "the bind left the LEDs alone: %02x", reg(LEDS));
	qt_check(word(GPIO_GIO_OP_LEVELS, 0) == 0x5a, "the driver reads them");
	for (i = 0; i < 16; i++)
		good += word(GPIO_GIO_OP_FUNCTION, i) == (i < 8 ? GPIO_GIO_OUTPUT : GPIO_GIO_INPUT);
	qt_check(good == 16, "8 outputs and 8 inputs");
	for (i = good = 0; i < 8; i++)
		good += write_pins(0xff, 1u << i) == UDI_OK && reg(LEDS) == 1u << i;
	qt_check(good == 8, "%u LEDs light alone", good);
	for (i = good = 0, expected = 0x80; i < 200; i++) {
		uint32_t mask, value;

		seed = seed * 1103515245 + 12345;
		mask = seed >> 16 & 0xff;
		value = seed >> 8;
		expected = (expected & ~mask) | (value & mask);
		good += write_pins(mask, value) == UDI_OK && reg(LEDS) == expected &&
			word(GPIO_GIO_OP_LEVELS, 0) == expected;
	}
	qt_check(good == 200, "%u of 200 random writes change what they should", good);
	good = write_pins(0xff, 0x0f) == UDI_OK;
	good += request(GPIO_GIO_OP_SET_FUNCTION, 0, GPIO_GIO_OUTPUT, NULL, 0) == UDI_OK && reg(LEDS) == 0x0e;
	good += request(GPIO_GIO_OP_SET_FUNCTION, 7, GPIO_GIO_OUTPUT | GPIO_GIO_HIGH, NULL, 0) == UDI_OK &&
		reg(LEDS) == 0x8e;
	good += request(GPIO_GIO_OP_SET_FUNCTION, 9, GPIO_GIO_INPUT, NULL, 0) == UDI_OK && reg(LEDS) == 0x8e;
	qt_check(good == 4, "a function sets the first level");

	/* The model's switches are all off, so their register is injected. */
	for (i = good = 0; i < 8; i++) {
		qt_inject("fpga", 0, SWITCHES, 1u << i, 1);
		good += word(GPIO_GIO_OP_LEVELS, 0) == (0x8eu | 0x100u << i);
	}
	qt_check(good == 8 && !qt_injections_left(), "%u switches seen", good);
	qt_check(write_pins(0xff00, 0xff00) == UDI_OK && reg(LEDS) == 0x8e, "a write to them does nothing");

	for (i = 0; i < n; i++) {
		uint8_t b[8] = { 0xff, 0, 1, 0, 0, 0, 0, 0 };

		qt_check(request(bad[i].op, bad[i].lo, bad[i].hi, bad[i].size ? b : NULL, bad[i].size) == bad[i].status &&
			 reg(LEDS) == 0x8e, "%s is refused", bad[i].what);
	}
}

/* ---- the clock ------------------------------------------------------------- */

static struct qt_res_answer finish(unsigned slot)
{
	struct qt_res_answer a = { 0 };

	if (!QT_WAIT(qt_res_done(QT_CLK, slot, &a), 1000))
		qt_fatal("no answer from the clock");
	return a;
}

static unsigned grant(unsigned slot, unsigned index, unsigned cells, unsigned count)
{
	struct qt_res_spec spec[9];
	unsigned i;

	for (i = 0; i < 9; i++)
		spec[i] = (struct qt_res_spec){ index, cells, 0 };
	if (qt_res_attach(QT_CLK, slot, spec, count))
		qt_fatal("the client refuses an attach");
	return finish(slot).status;
}

static struct qt_res_answer ask(unsigned slot, unsigned op, unsigned index, unsigned rate)
{
	if (qt_res_start(QT_CLK, slot, op, index, rate))
		qt_fatal("the client refuses a request");
	return finish(slot);
}

static void clock(uint32_t hz)
{
	static const unsigned served[3] = { UDI_X_CLK_OP_ENABLE, UDI_X_CLK_OP_GET_RATE, UDI_X_CLK_OP_DISABLE };
	static const unsigned refused[5] = { UDI_X_CLK_OP_SET_RATE, UDI_X_CLK_OP_ROUND_RATE, UDI_X_CLK_OP_GET_PHASE,
					     UDI_X_CLK_OP_SET_PHASE, 99 };
	struct qt_res_answer a;
	unsigned i, k, good = 0;

	if (qt_fault("other-rate"))
		hz = 100000000;
	for (i = 0; i < QT_RES_SLOTS; i++)
		good += qt_res_bound(QT_CLK, i) && ask(i, UDI_X_CLK_OP_GET_RATE, 3, 0).status == UDI_STAT_NOT_UNDERSTOOD;
	qt_check(good == QT_RES_SLOTS, "%u consumers, none with a clock yet", good);
	qt_check(grant(0, 3, 1, 1) == UDI_STAT_NOT_UNDERSTOOD && grant(0, 3, 0, 2) == UDI_STAT_NOT_UNDERSTOOD &&
		 grant(0, 255, 0, 1) == UDI_STAT_NOT_UNDERSTOOD, "grants that make no sense are refused");
	for (i = good = 0; i < QT_RES_SLOTS; i++) {
		good += grant(i, i, 0, 1) == UDI_OK;
		for (k = 0; k < 3; k++) {
			a = ask(i, served[k], i, 0);
			good += a.status == UDI_OK && a.state == 1 && a.rate == hz;
		}
		good += ask(i, UDI_X_CLK_OP_GET_RATE, i + 1, 0).status == UDI_STAT_NOT_UNDERSTOOD;
	}
	qt_check(good == 5 * QT_RES_SLOTS, "each reads %u Hz, by its own index only", hz);
	for (i = good = 0; i < 5; i++)
		good += ask(0, refused[i], 0, 1000000).status == UDI_STAT_NOT_SUPPORTED;
	qt_check(good == 5, "nothing changes the clock");
	qt_check(grant(0, 0, 0, 1) == UDI_STAT_INVALID_STATE, "a second grant is refused");
	if (qt_res_detach(QT_CLK, 0))
		qt_fatal("the client refuses a detach");
	finish(0);
	qt_check(ask(0, UDI_X_CLK_OP_GET_RATE, 0, 0).status == UDI_STAT_NOT_UNDERSTOOD &&
		 ask(1, UDI_X_CLK_OP_GET_RATE, 1, 0).status == UDI_OK, "a detach ends one grant, not the others");
	qt_check(grant(0, 7, 0, 1) == UDI_OK && ask(0, UDI_X_CLK_OP_GET_RATE, 7, 0).rate == hz, "and another follows");
}

/* ---- the cases ---------------------------------------------------------------- */

static void board(void)
{
	uint32_t hz = reg(HZ);
	unsigned i, status, good = 0, served = 0;

	if (!qt_check(qt_bound("udi_xtfpga") == 2, "both nodes are bound"))
		return;
	leds();
	clock(hz);

	for (i = 0; i < 12; i++) {
		static uint8_t b[12][8];

		b[i][0] = 0xff;
		b[i][4] = (uint8_t)(i + 1);
		good += !mk_gio_start(0, (int)i, GPIO_GIO_OP_WRITE, 0, b[i], 8);
	}
	set_reg(LEDS, 0);
	qt_check(good == 12, "%u writes under way", good);
	qt_unbind("udi_xtfpga");
	/* The driver may serve those that came first. The LEDs show the last one. */
	for (i = good = 0; i < 12; i++) {
		if (!mk_gio_done(0, (int)i, &status, NULL))
			continue;
		good += status == UDI_OK || status == UDI_STAT_TERMINATED;
		served += status == UDI_OK;
	}
	qt_check(good == 12 && reg(LEDS) == served, "the unbind ends all of them, %u were served: %02x", served, reg(LEDS));
	set_reg(LEDS, 0x5a);
	qt_rescan();
	qt_run(10000);
	qt_check(qt_bound("udi_xtfpga") == 2 && word(GPIO_GIO_OP_LEVELS, 0) == 0x5a, "bound again, the LEDs as they were");
}

static int binds(void)
{
	qt_rescan();
	qt_run(10000);
	return (int)qt_bound("udi_xtfpga");
}

static void refused(void)
{
	unsigned i;

	qt_check(qt_bound("udi_xtfpga") == 2 && mk_gio_units() == 1, "both nodes are bound");
	qt_unbind("udi_xtfpga");
	/* one node at a time, and the other one binds */
	for (i = 0; i < 4; i++) {
		bool clk = i & 1;
		uint32_t value = i & 2 ? 0xffffffff : 0;

		qt_inject(clk ? "clock" : "fpga", 0, 0, value, 1);
		qt_check(binds() == 1 && !qt_injections_left() && mk_gio_units() == clk &&
			 qt_res_bound(QT_CLK, 0) == !clk, "%s that reads as %08x is refused", clk ? "a clock" : "a board",
			 value);
		qt_unbind("udi_xtfpga");
	}
	changing.regs[0].size = 0x0f;
	changing_clock.regs[0].size = 3;
	qt_check(!binds(), "too few registers are refused");
	changing.regs[0].size = 0x10;
	changing_clock.regs[0].size = 4;
	qt_check(binds() == 2, "just enough are not");
}

/* what a user of the board had shown there */
static void light(void)
{
	set_reg(LEDS, 0x5a);
}

#define XTENSA(name_, qemu_, machine_, regs_, clock_, run_) \
	{ .name = name_, .board = &(const struct qt_board){ .name = machine_, .qemu = qemu_, .machine = machine_, .setup = light }, \
	  .devices = QT_DEVICES(&regs_, &clock_), .run = run_ }

const struct qt_case qt_cases[] = {
	XTENSA("kc705", "xtensa", "kc705", regs_le, clock_le, board),
	XTENSA("lx60", "xtensa", "lx60", regs_le, clock_le, board),
	XTENSA("lx200", "xtensa", "lx200", regs_le, clock_le, board),
	XTENSA("ml605-be", "xtensaeb", "ml605", regs_be, clock_be, board),
	XTENSA("kc705-nommu-be", "xtensaeb", "kc705-nommu", regs_nommu_be, clock_nommu_be, board),
	XTENSA("refused", "xtensa", "kc705", changing, changing_clock, refused),
	{0}
};
