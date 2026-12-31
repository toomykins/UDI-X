/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_versatile_sysreg on the MPS2 and MPS3 boards: the FPGA's system control
 * and I/O block, and the serial communication controller. What the driver writes
 * is read back from the registers. */
#include <string.h>
#include <udi.h>
#include "cmsdk.h"
#include "mk_gio.h"
#include "../../../drivers/udi_versatile_sysreg/sysreg_gio.h"

enum { FPGAIO, SCC };		/* units */

#define LEDS	(SYSREG_GIO_HAS_LEDS)
#define F_LED0	0x00
#define F_BUTTON	0x08
#define F_COUNTER	0x18
#define F_PRESCALE	0x1c
#define F_PSCNTR	0x20
#define F_SWITCH	0x28
#define S_LEDS	0x04
#define S_SWITCH	0x0c
#define S_RTN	0xa0
#define S_OUT	0xa4
#define S_CTRL	0xa8
#define S_STAT	0xac

#define PAIR(compatible_, fpgaio, scc, hz) {							\
	{ .name = "fpgaio", .compatible = { compatible_ "-fpgaio" },				\
	  .regs = { { .base = (fpgaio), .size = 0x1000, .widths = 4 } },			\
	  .attrs = { QT_U32("plat_clock_frequency", hz) } },					\
	{ .name = "scc", .compatible = { compatible_ "-scc" },					\
	  .regs = { { .base = (scc), .size = 0x1000, .widths = 4 } } } }
const struct qt_device an385_fpga[2] = PAIR("arm,mps2", AN385_FPGAIO, AN385_SCC, AN385_SYSCLK),
	an505_fpga[2] = PAIR("arm,mps2", AN505_FPGAIO, AN505_SCC, AN505_SYSCLK),
	an547_fpga[2] = PAIR("arm,mps3", AN547_FPGAIO, AN547_SCC, AN547_FPGAIOCLK);
/* Without a clock the counter would have no unit. */
const struct qt_device fpga_clockless = {
	.name = "clockless", .compatible = { "arm,mps2-fpgaio" },
	.regs = { { .base = AN385_FPGAIO, .size = 0x1000, .widths = 4 } },
};

static uint32_t reg(int unit, unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[unit]->regs[0].base + offset, 4, QT_LITTLE);
}
static void set_reg(int unit, unsigned offset, uint32_t value)
{
	qt_write(qt_case->devices[unit]->regs[0].base + offset, 4, QT_LITTLE, value);
}

static unsigned request(int unit, unsigned op, uint32_t lo, uint32_t hi, void *data, unsigned size)
{
	return mk_gio(unit, op, (unsigned long)hi << 32 | lo, data, size, 2000);
}

static bool info(int unit, uint32_t features, uint32_t id, uint32_t image, uint32_t leds, uint32_t switches)
{
	uint32_t w[5] = {0}, want[5] = { features, id, image, leds, switches };

	if (request(unit, SYSREG_GIO_OP_INFO, 0, 0, w, sizeof w) == UDI_OK && !memcmp(w, want, sizeof w))
		return true;
	qt_log("INFO: 0x%x 0x%x 0x%x %u %u", w[0], w[1], w[2], w[3], w[4]);
	return false;
}

static bool state_is(int unit, uint32_t leds, uint32_t switches, uint32_t other)
{
	uint32_t w[3] = { ~0u, ~0u, ~0u };

	if (request(unit, SYSREG_GIO_OP_STATE, 0, 0, w, sizeof w) == UDI_OK && w[0] == leds && w[1] == switches && w[2] == other)
		return true;
	qt_log("STATE: 0x%x 0x%x 0x%x", w[0], w[1], w[2]);
	return false;
}

static unsigned leds(int unit, uint32_t mask, uint32_t on)
{
	return request(unit, SYSREG_GIO_OP_SET_LEDS, mask, qt_fault("other-leds") ? mask & ~on : on, NULL, 0);
}

static unsigned clock_get(uint32_t n, uint32_t *hz)
{
	*hz = 0;
	return request(SCC, SYSREG_GIO_OP_VALUE, SYSREG_GIO_ID(SYSREG_GIO_CLOCK, SYSREG_GIO_BOARD, n), 0, hz, 4);
}
static unsigned clock_set(uint32_t n, uint32_t hz)
{
	return request(SCC, SYSREG_GIO_OP_SET_VALUE, SYSREG_GIO_ID(SYSREG_GIO_CLOCK, SYSREG_GIO_BOARD, n),
		       qt_fault("other-clock") ? hz / 2 : hz, NULL, 0);
}

/* By the test's own hand */
static uint32_t oscillator(uint32_t n)
{
	set_reg(SCC, S_CTRL, 1u << 31 | 1u << 20 | n);
	return reg(SCC, S_STAT) == 1 ? reg(SCC, S_RTN) : 0;
}

/* All LEDs one by one, and what is left of them */
static void lights(int unit, unsigned offset, unsigned n)
{
	uint32_t all = (1u << n) - 1, i, right = 0;

	set_reg(unit, offset, 0);
	for (i = 0; i < n; i++)
		right += leds(unit, 1u << i, 1u << i) == UDI_OK && reg(unit, offset) == (2u << i) - 1;
	qt_check(right == n && leds(unit, 1, 0) == UDI_OK && reg(unit, offset) == (all & ~1u) && state_is(unit, all & ~1u, 0, 0),
		 "%s: %u of %u LEDs", qt_case->devices[unit]->name, right, n);
	qt_check(leds(unit, 1u << n, 0) == UDI_STAT_NOT_UNDERSTOOD && reg(unit, offset) == (all & ~1u), "and no more");
}

/* The counter's rate follows the prescaler. */
static void counts(uint32_t clock, uint32_t prescale)
{
	uint32_t a[2] = {0}, b[2] = {0}, hz = (uint32_t)(clock / ((uint64_t)prescale + 1));
	uint64_t began, ns;
	double want;

	set_reg(FPGAIO, F_PRESCALE, qt_fault("other-rate") ? prescale * 2 + 1 : prescale);
	set_reg(FPGAIO, F_PSCNTR, 0);
	request(FPGAIO, SYSREG_GIO_OP_COUNTER, 0, 0, a, 8);
	began = qt_now();
	qt_run(100000);
	request(FPGAIO, SYSREG_GIO_OP_COUNTER, 0, 0, b, 8);
	ns = qt_now() - began;
	want = (double)ns * hz / 1e9;
	qt_check(a[1] == hz && b[0] - a[0] + 2 >= want && b[0] - a[0] <= want + 2 + hz * 5e-6, "prescaler %u: %u Hz, %u in %llu ns",
		 prescale, a[1], b[0] - a[0], (unsigned long long)ns);
}

void fpga_run(void)
{
	bool mps3 = ON("mps3-an547");
	uint32_t clock = DEVICE->attrs[0].value, n = mps3 ? 10 : 2, hz, i, right = 0, w[5];
	uint32_t osc = mps3 ? 6 : 3;

	if (!qt_check(qt_bound("versatile_sysreg") == 2 && mk_gio_units() == 2, "the driver is bound to both"))
		return;
	qt_check(info(FPGAIO, LEDS | SYSREG_GIO_HAS_COUNTER | SYSREG_GIO_HAS_BUTTONS | (mps3 ? SYSREG_GIO_HAS_SWITCHES : 0),
		      0, 0, n, mps3 ? 8 : 0) &&
		 info(SCC, LEDS | SYSREG_GIO_HAS_VALUES | (mps3 ? 0 : SYSREG_GIO_HAS_SWITCHES), reg(SCC, 0xffc), reg(SCC, 0xff8),
		      8, mps3 ? 0 : 8) && reg(SCC, 0xffc) >> 24 == 0x41,
		 "board 0x%08x, image 0x%08x", reg(SCC, 0xffc), reg(SCC, 0xff8));
	lights(FPGAIO, F_LED0, n);
	lights(SCC, S_LEDS, 8);

	/* QEMU has nobody who presses buttons or moves switches. */
	qt_inject("fpgaio", 0, F_BUTTON, 2, 1);
	qt_check(state_is(FPGAIO, (1u << n) - 2, 0, SYSREG_GIO_BUTTON(1)) && !qt_injections_left(), "a button is pressed");
	qt_inject("fpgaio", 0, F_BUTTON, 1, 1);
	qt_check(state_is(FPGAIO, (1u << n) - 2, 0, SYSREG_GIO_BUTTON(0)), "and the other");
	qt_inject(mps3 ? "fpgaio" : "scc", 0, mps3 ? F_SWITCH : S_SWITCH, 0x5c, 1);
	qt_check(state_is(mps3 ? FPGAIO : SCC, mps3 ? 0x3fe : 0xfe, 0x5c, 0) && !qt_injections_left(), "switches");

	counts(clock, 0);
	counts(clock, 24);
	counts(clock, 999);
	set_reg(FPGAIO, F_PRESCALE, 0xffffffff);
	qt_check(request(FPGAIO, SYSREG_GIO_OP_COUNTER, 0, 0, w, 8) == UDI_OK && !w[1], "slower than 1 Hz");
	set_reg(FPGAIO, F_PRESCALE, 0);
	set_reg(FPGAIO, F_PSCNTR, 0);

	for (i = 0; i < osc; i++) {
		uint32_t real = oscillator(i);

		right += real > 1000000 && clock_get(i, &hz) == UDI_OK && hz == real;
		qt_log("clock %u: %u Hz", i, real);
	}
	qt_check(right == osc, "%u of %u clocks", right, osc);
	qt_check(clock_set(1, 12288000) == UDI_OK && oscillator(1) == 12288000 && clock_get(1, &hz) == UDI_OK && hz == 12288000 &&
		 oscillator(0) != 12288000, "one of them is set");
	qt_check(clock_get(osc, &hz) == UDI_STAT_NOT_UNDERSTOOD && clock_set(osc, 1000000) == UDI_STAT_NOT_UNDERSTOOD,
		 "there are no more");
	qt_check(clock_set(0, 0) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(SCC, SYSREG_GIO_OP_VALUE, SYSREG_GIO_ID(SYSREG_GIO_VOLTAGE, 0, 0), 0, w, 4) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(SCC, SYSREG_GIO_OP_VALUE, SYSREG_GIO_ID(SYSREG_GIO_CLOCK, 1, 0), 0, w, 4) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(FPGAIO, SYSREG_GIO_OP_VALUE, SYSREG_GIO_ID(SYSREG_GIO_CLOCK, 0, 0), 0, w, 4) == UDI_STAT_NOT_SUPPORTED &&
		 request(SCC, SYSREG_GIO_OP_COUNTER, 0, 0, w, 8) == UDI_STAT_NOT_SUPPORTED &&
		 request(SCC, SYSREG_GIO_OP_RESET, 0, 0, NULL, 0) == UDI_STAT_NOT_SUPPORTED &&
		 request(FPGAIO, SYSREG_GIO_OP_FLAGS, 0, 0, w, 4) == UDI_STAT_NOT_SUPPORTED, "what they do not have is refused");

	/* The controller takes its time, never answers, or is in use. */
	qt_inject("scc", 0, S_STAT, 0, 6);
	qt_check(clock_get(1, &hz) == UDI_OK && hz == 12288000 && !qt_injections_left(), "a late answer");
	qt_inject("scc", 0, S_STAT, 0, ~0u);
	qt_check(clock_get(1, &hz) == UDI_STAT_TIMEOUT, "none");
	qt_inject("scc", 0, S_CTRL, 1u << 31, 1);
	qt_check(clock_get(1, &hz) == UDI_STAT_BUSY && !qt_injections_left(), "somebody else uses the controller");

	/* What is not there */
	set_reg(FPGAIO, F_LED0, 1);
	set_reg(SCC, S_LEDS, 0x77);
	qt_rescan();
	qt_check(qt_bound("versatile_sysreg") == 2 && state_is(FPGAIO, 1, 0, 0) && state_is(SCC, 0x77, 0, 0),
		 "a bind leaves the LEDs as they are");
	qt_unbind("versatile_sysreg");
	qt_inject("scc", 0, 0xffc, 0xffffffff, 1);
	qt_rescan();
	qt_check(qt_bound("versatile_sysreg") == 1 && !qt_injections_left(), "a wrong ID is refused");
	qt_unbind("versatile_sysreg");
	qt_inject("scc", 0, 0xffc, 0x41045360, 1);
	qt_rescan();
	qt_check(qt_bound("versatile_sysreg") == 1 && !qt_injections_left(), "so is AN536, whose register 1 is not for LEDs");
	qt_unbind("versatile_sysreg");
	qt_inject("fpgaio", 0, F_COUNTER, 5, 2);
	qt_inject_also("fpgaio", 0, F_PSCNTR, 0, 2);
	qt_rescan();
	qt_check(qt_bound("versatile_sysreg") == 1 && !qt_injections_left(), "a counter that stands still, too");
}

void fpga_run_clockless(void)
{
	qt_check(!qt_bound("versatile_sysreg") && !mk_gio_units(), "without its clock the block is not bound");
}
