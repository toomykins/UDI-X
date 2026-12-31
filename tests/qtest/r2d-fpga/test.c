/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_r2d_fpga on the board registers of the R2D-PLUS. The test reads and writes
 * them itself to see what the driver did, and QEMU reports the power-off. */
#include <stdio.h>
#include <string.h>
#include <udi.h>
#include "../common/gpio/gpio_gio.h"
#include "../udi_syscon_power/syscon_power_gio.h"
#include "boards/r2d.h"
#include "mk_gio.h"

#define IRLMSK	0x00
#define POWOFF	0x30
#define VERREG	0x32
#define OUTPORT	0x36

#define PATTERN	0xa53c		/* what someone had shown before */
#define MASK	0x0240		/* and interrupts that were enabled */

static int pins, power;		/* the units */

static enum qt_order order(void)
{
	return qt_case->board->qemu[3] ? QT_BIG : QT_LITTLE;	/* sh4eb */
}

static unsigned reg(unsigned offset)
{
	return (unsigned)qt_read(R2D_FPGA + offset, 2, order());
}

static void set_reg(unsigned offset, unsigned value)
{
	qt_write(R2D_FPGA + offset, 2, order(), value);
}

static void light(void)
{
	set_reg(OUTPORT, PATTERN);
	set_reg(IRLMSK, MASK);
}

/* Which client got which child: only the pins answer LEVELS. */
static bool bound(const char *when)
{
	uint8_t b[4];

	if (!qt_check(qt_bound("r2d_fpga") == 1 && mk_gio_units() == 2, "the driver and two clients are bound %s", when))
		return false;
	pins = mk_gio(0, GPIO_GIO_OP_LEVELS, 0, b, 4, 10) == UDI_OK ? 0 : 1;
	power = 1 - pins;
	return true;
}

static unsigned request(unsigned op, uint32_t lo, uint32_t hi, void *data, unsigned size)
{
	unsigned status = mk_gio(pins, op, (uint64_t)hi << 32 | lo, data, size, 10);

	if (qt_fault("other-writer"))
		set_reg(OUTPORT, reg(OUTPORT) ^ 0x2000);
	return status;
}

static unsigned write_pins(uint32_t mask, uint32_t levels)
{
	uint32_t w[2] = { mask, levels };

	return request(GPIO_GIO_OP_WRITE, 0, 0, w, 8);
}

static uint32_t word(unsigned op, unsigned n)
{
	uint32_t w;

	return request(op, n, 0, &w, 4) == UDI_OK ? w : ~0u;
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
		{ GPIO_GIO_OP_SET_FUNCTION, 16, GPIO_GIO_OUTPUT, 0, UDI_STAT_NOT_UNDERSTOOD, "a function for pin 16" },
		{ GPIO_GIO_OP_SET_FUNCTION, 3, GPIO_GIO_INPUT, 0, UDI_STAT_NOT_UNDERSTOOD, "a pin as input" },
		{ GPIO_GIO_OP_SET_FUNCTION, 3, GPIO_GIO_ALT(0), 0, UDI_STAT_NOT_UNDERSTOOD, "another function" },
		{ GPIO_GIO_OP_SET_PULL, 8, GPIO_GIO_PULL_UP, 0, UDI_STAT_NOT_SUPPORTED, "a resistor" },
		{ POWER_GIO_OP_RESET, 0, 0, 0, UDI_STAT_NOT_SUPPORTED, "a reset" },
		{ UDI_GIO_OP_READ, 0, 0, 4, UDI_STAT_NOT_SUPPORTED, "a plain read" },
	};
	const unsigned n = sizeof bad / sizeof *bad;
	unsigned i, good = 0;
	uint32_t expected = 0x8000, seed = 1;

	qt_check(mk_gio_size(pins) == 16 && reg(OUTPORT) == PATTERN && word(GPIO_GIO_OP_LEVELS, 0) == PATTERN,
		 "16 pins, which the bind left alone: %04x", reg(OUTPORT));
	for (i = 0; i < 16; i++)
		good += word(GPIO_GIO_OP_FUNCTION, i) == GPIO_GIO_OUTPUT;
	qt_check(good == 16, "all are outputs");
	for (i = good = 0; i < 16; i++)
		good += write_pins(0xffff, 1u << i) == UDI_OK && reg(OUTPORT) == 1u << i;
	qt_check(good == 16, "%u pins go high alone", good);
	for (i = good = 0; i < 200; i++) {
		uint32_t mask, value;

		seed = seed * 1103515245 + 12345;
		mask = seed >> 16;
		value = seed >> 8;
		expected = ((expected & ~mask) | (value & mask)) & 0xffff;
		good += write_pins(mask, value) == UDI_OK && reg(OUTPORT) == expected &&
			word(GPIO_GIO_OP_LEVELS, 0) == expected;
	}
	qt_check(good == 200, "%u of 200 random writes change what they should", good);
	good = write_pins(0xffff, 0x0f0f) == UDI_OK;
	good += request(GPIO_GIO_OP_SET_FUNCTION, 0, GPIO_GIO_OUTPUT, NULL, 0) == UDI_OK && reg(OUTPORT) == 0x0f0e;
	good += request(GPIO_GIO_OP_SET_FUNCTION, 15, GPIO_GIO_OUTPUT | GPIO_GIO_HIGH, NULL, 0) == UDI_OK &&
		reg(OUTPORT) == 0x8f0e;
	qt_check(good == 3, "a function sets the first level");
	for (i = 0; i < n; i++) {
		uint32_t w[2] = { 0x10000, 0x10000 };

		qt_check(request(bad[i].op, bad[i].lo, bad[i].hi, bad[i].size ? w : NULL, bad[i].size) == bad[i].status &&
			 reg(OUTPORT) == 0x8f0e, "%s is refused", bad[i].what);
	}
	qt_check(reg(IRLMSK) == MASK, "the interrupt mask was left alone");
}

static bool shut_down(void)
{
	const char *line;

	qt_qemu_finish();
	qt_qmp("{\"execute\": \"query-status\"}");
	line = qt_qmp_event("SHUTDOWN");
	return line && strstr(line, "\"reason\": \"guest-shutdown\"");
}

/* QEMU is told to stop the machine and not to exit. So the driver sees that it
 * goes on. */
static void off(void)
{
	uint64_t start;
	uint32_t w[2] = { 0xffff, 0x1234 };
	unsigned status, refused = 0;

	refused += mk_gio(power, POWER_GIO_OP_RESET, 0, NULL, 0, 10) == UDI_STAT_NOT_SUPPORTED;
	refused += mk_gio(power, POWER_GIO_OP_FAIL, 0, NULL, 0, 10) == UDI_STAT_NOT_SUPPORTED;
	refused += mk_gio(power, GPIO_GIO_OP_WRITE, 0, w, 8, 10) == UDI_STAT_NOT_SUPPORTED;
	refused += mk_gio(power, POWER_GIO_OP_OFF, 1, NULL, 0, 10) == UDI_STAT_NOT_UNDERSTOOD;
	refused += mk_gio(power, POWER_GIO_OP_OFF, 1ull << 32, NULL, 0, 10) == UDI_STAT_NOT_UNDERSTOOD;
	refused += mk_gio(power, POWER_GIO_OP_OFF, 0, w, 4, 10) == UDI_STAT_NOT_UNDERSTOOD;
	qt_check(refused == 6 && !shut_down(), "%u of 6 other requests are refused and do nothing", refused);

	start = qt_now();
	if (mk_gio_start(power, 0, qt_fault("no-switch") ? POWER_GIO_OP_RESET : POWER_GIO_OP_OFF, 0, NULL, 0))
		qt_fatal("not accepted");
	qt_run(1000);
	qt_check(shut_down(), "the board is switched off");
	qt_check(!mk_gio_done(power, 0, &status, NULL), "no answer yet");
	mk_gio_start(pins, 0, GPIO_GIO_OP_WRITE, 0, w, 8);
	qt_check(QT_WAIT(mk_gio_done(power, 0, &status, NULL), 1100) && status == UDI_STAT_NOT_RESPONDING &&
		 qt_now() - start >= 1000000000, "as the machine goes on, there is one after %u ms",
		 (unsigned)((qt_now() - start) / 1000000));
	qt_check(QT_WAIT(mk_gio_done(pins, 0, &status, NULL), 10) && status == UDI_OK && reg(OUTPORT) == 0x1234 &&
		 !shut_down(), "and what waited for it is done");
}

/* Requests on both children, one of them a power-off. */
static void unbind(void)
{
	static uint32_t w[8][2];
	unsigned i, status, good = 0, served = 0;

	mk_gio_start(power, 0, POWER_GIO_OP_OFF, 0, NULL, 0);
	qt_run(1000);
	set_reg(OUTPORT, 0);
	for (i = 0; i < 8; i++) {
		w[i][0] = 0xffff;
		w[i][1] = i + 1;
		good += !mk_gio_start(pins, (int)i, GPIO_GIO_OP_WRITE, 0, w[i], 8);
	}
	qt_check(good == 8 && shut_down(), "a power-off is under way, and %u writes wait", good);
	qt_unbind("r2d_fpga");
	for (i = good = 0; i < 8; i++) {
		if (!mk_gio_done(pins, (int)i, &status, NULL))
			continue;
		good += status == UDI_OK || status == UDI_STAT_TERMINATED;
		served += status == UDI_OK;
	}
	qt_check(good == 8 && reg(OUTPORT) == served && mk_gio_done(power, 0, &status, NULL) &&
		 status == UDI_STAT_TERMINATED, "the unbind ends all of them, %u writes were served", served);
	light();
	qt_rescan();
	qt_run(10000);
	if (bound("again"))
		qt_check(word(GPIO_GIO_OP_LEVELS, 0) == PATTERN && reg(IRLMSK) == MASK, "with the pins as they were");
}

static void board(void)
{
	if (!bound("at first"))
		return;
	qt_check(!shut_down(), "binding does not switch the board off");
	leds();
	off();
	unbind();
}

/* ---- wrong devices ------------------------------------------------------------- */

#define FPGA(...) {									\
	.name = "fpga", .compatible = { "udi,r2d-fpga" },				\
	.regs = { { .base = R2D_FPGA, .size = 0x40, .widths = 2 } },			\
	.attrs = { __VA_ARGS__ },							\
}
static const struct qt_device fpga = FPGA({0}), fpga_eb = FPGA(SH4_BIG);
static struct qt_device fickle = FPGA({0});

static bool absent(void)
{
	qt_rescan();
	qt_run(10000);
	return !qt_bound("r2d_fpga") && !mk_gio_units();
}

static void refused(void)
{
	static const uint32_t versions[] = { 0, 0xffff, 0x1000 };
	unsigned i;

	if (!bound("at first"))
		return;
	for (i = 0; i < 3; i++) {
		qt_inject("fpga", 0, VERREG, versions[i], 1);
		qt_check(absent() && !qt_injections_left(), "not bound: version %04x", versions[i]);
	}
	fickle.attrs[0] = (struct qt_attr)SH4_BIG;
	qt_check(absent(), "not bound: the other byte order");
	fickle.attrs[0] = (struct qt_attr){0};
	fickle.regs[0].size = 0x36;
	qt_check(absent(), "not bound: too few registers");
	fickle.regs[0].size = 0x38;
	fickle.compatible[0] = "renesas,r2d";
	qt_check(absent(), "not bound: another name");
	fickle.compatible[0] = "udi,r2d-fpga";
	qt_rescan();
	qt_run(10000);
	if (bound("again"))
		qt_check(write_pins(0xffff, 0x4321) == UDI_OK && reg(OUTPORT) == 0x4321 && !shut_down(), "and works");
}

/* The boards of the header, with what was there before the driver. */
static const struct qt_board lit = { .name = "r2d", .qemu = "sh4", .machine = "r2d", .setup = light };
static const struct qt_board lit_eb = { .name = "r2d-eb", .qemu = "sh4eb", .machine = "r2d", .setup = light };

#define PAUSE	.args = QT_LIST("-action", "shutdown=pause")

const struct qt_case qt_cases[] = {
	{ .name = "r2d", .board = &lit, .devices = QT_DEVICES(&fpga), .run = board, PAUSE },
	{ .name = "r2d-eb", .board = &lit_eb, .devices = QT_DEVICES(&fpga_eb), .run = board, PAUSE },
	{ .name = "refused", .board = &lit, .devices = QT_DEVICES(&fickle), .run = refused, PAUSE },
	{0}
};
