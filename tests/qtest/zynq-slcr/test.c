/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_zynq_slcr on xilinx-zynq-a9. In QEMU the clocks of the two UARTs follow
 * the registers, and its trace tells their rates. The other registers only keep
 * their values, so for them the test works out the rates by hand. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <udi.h>
#define UDI_X_CLK_VERSION 0x091
#define UDI_X_RESET_VERSION 0x091
#include <udi_x_clk.h>
#include <udi_x_reset.h>
#include "boards/xilinx-zynq-a9.h"
#include "qt_clk.h"
#include "mk_gio.h"
#include "../../../drivers/udi_syscon_power/syscon_power_gio.h"

#define LOCKSTA		0x00c
#define ARM_PLL		0x100
#define DDR_PLL		0x104
#define IO_PLL		0x108
#define ARM_CLK		0x120
#define DDR_CLK		0x124
#define DCI_CLK		0x128
#define APER_CLK	0x12c
#define GEM0_CLK	0x140
#define UART_CLK	0x154
#define CAN_CLK		0x15c
#define CAN_MIOCLK	0x160
#define DBG_CLK		0x164
#define FCLK1		0x180
#define TRUE_621	0x1c4
#define PSS_RST		0x200
#define UART_RST	0x228
#define REBOOT_STATUS	0x258
#define SWDT_SEL	0x304

#define PLL(times)	((uint32_t)(times) << 12)
#define DIV(d0)		((uint32_t)(d0) << 8)
#define DIV2(d0, d1)	(DIV(d0) | (uint32_t)(d1) << 20)

enum { UART0 = 23, UART1 = 24, CLOCKS = 48 };

static uint32_t reg(unsigned offset) { return (uint32_t)qt_read(ZYNQ_SLCR + offset, 4, QT_LITTLE); }
static void poke(unsigned offset, uint32_t value)
{
	qt_write(ZYNQ_SLCR + 0x008, 4, QT_LITTLE, 0xdf0d);
	qt_write(ZYNQ_SLCR + offset, 4, QT_LITTLE, value);
	qt_write(ZYNQ_SLCR + 0x004, 4, QT_LITTLE, 0x767b);
}

/* ---- what QEMU says ------------------------------------------------------------ */

static unsigned long uart_hz[2];	/* the clocks as QEMU computes them */
static unsigned writes, others;		/* to the SLCR, without lock and unlock; other lines */

/* Read on in QEMU's trace. */
static void look(void)
{
	static long position;
	char line[300];
	const char *p;
	FILE *f;

	qt_qemu_finish();
	f = fopen(qt_path("guest-errors.log"), "r");
	if (!f || fseek(f, position, SEEK_SET))
		qt_fatal("QEMU's log cannot be read");
	while (fgets(line, sizeof line, f)) {
		if (!strncmp(line, "clock_set ", 10)) {
			if ((p = strstr(line, "_ref_clk'")) && (p = strstr(p, "->")))
				uart_hz[strstr(line, "uart1_ref") != NULL] = strtoul(p + 2, NULL, 10);
		} else if (!strncmp(line, "memory_region_ops_write ", 24) && (p = strstr(line, " addr 0x"))) {
			uint64_t a = strtoull(p + 6, NULL, 16);

			writes += a >= ZYNQ_SLCR + 0x10 && a < ZYNQ_SLCR + 0x1000;
		} else if (strncmp(line, "clock_", 6) && !strstr(line, "xlnx.ps7-dev-cfg: failed unlock")) {
			/* That one comes with each reset of the machine. */
			others++;
			qt_log("QEMU: %s", line);
		}
	}
	position = ftell(f);
	fclose(f);
}
static void forget(void) { look(); writes = 0; }
static unsigned written(void) { look(); return writes; }

/* ---- calls ----------------------------------------------------------------------- */

static struct qt_res_answer finish(enum qt_res_kind kind, unsigned slot)
{
	struct qt_res_answer a = { 0 };

	if (!QT_WAIT(qt_res_done(kind, slot, &a), 1000))
		qt_fatal("a call of slot %u is not completed", slot);
	return a;
}

static unsigned attach(enum qt_res_kind kind, unsigned slot, const struct qt_res_spec *spec, unsigned n)
{
	if (qt_res_attach(kind, slot, spec, n))
		qt_fatal("slot %u is not bound", slot);
	return finish(kind, slot).status;
}

/* A grant of up to 8 numbers. The consumer's index is 10 more than the place. */
static void grant(enum qt_res_kind kind, unsigned slot, const unsigned *numbers, unsigned n)
{
	struct qt_res_spec spec[8];
	unsigned i;

	qt_res_detach(kind, slot);
	finish(kind, slot);
	for (i = 0; i < n; i++)
		spec[i] = (struct qt_res_spec){ 10 + i, 1, numbers[i] };
	if (attach(kind, slot, spec, n) != UDI_OK)
		qt_fatal("a grant is not accepted");
}

static struct qt_res_answer ask(enum qt_res_kind kind, unsigned slot, unsigned op, unsigned place, unsigned hz)
{
	if (qt_res_start(kind, slot, op, 10 + place, hz))
		qt_fatal("slot %u is not bound", slot);
	return finish(kind, slot);
}
static struct qt_res_answer clk(unsigned slot, unsigned op, unsigned place, unsigned hz) { return ask(QT_CLK, slot, op, place, hz); }

static bool begin(void)
{
	unsigned i, n = 0;

	for (i = 0; i < QT_RES_SLOTS; i++)
		n += (unsigned)(qt_res_bound(QT_CLK, i) + qt_res_bound(QT_RESET, i));
	return qt_check(qt_bound("zynq_slcr") == 1 && n == 8 && mk_gio_units() == 1,
			"the driver, %u consumers and the power client are bound", n);
}

/* ---- all clocks, by number ----------------------------------------------------------- */

struct tree {
	const char *what;
	struct { unsigned reg; uint32_t value; } set[24];
	unsigned hz[CLOCKS];
	uint64_t on;			/* bit n: clock n */
};

/* PS_CLK is F. All rates are F * a / b, rounded down once for the PLL. */
#define F	ZYNQ_PS_CLK
#define BUS(hz)	[28] = hz, hz, hz, hz, hz, hz, hz, hz, hz, hz, hz, hz, hz, hz, hz, hz, hz

static const struct tree trees[] = {
	{ .what = "after a reset", .hz = {
		F * 26, F * 26, F * 26, F * 26 / 4, F * 26 / 8, F * 26 / 12, F * 26 / 24,
		F * 26 / 6, F * 26 / 4, F * 26 / (50 * 30),
		F * 26 / 40, F * 26 / 60, F * 26 / 15, F * 26 / 60, F * 26 / 60,
		F * 26 / 24, F * 26 / 24, F * 26 / 24, F * 26 / 24, F * 26 / 25 / 5, F * 26 / 25 / 5,
		F * 26 / 30, F * 26 / 30, F * 26 / 63, F * 26 / 63, F * 26 / 63, F * 26 / 63,
		F * 26 / 12, BUS(F * 26 / 24), F * 26 / 24, F * 26 / 15, F * 26 / 24 },
	  /* FCLK0 to 3 run without a limit. APER_CLK_CTRL is 01ffcccd. */
	  .on = 0xffffffffffffull },
	/* The values that Xilinx' tools give for a ZC702: 667 MHz CPU, 533 MHz
	 * memory, 1 GHz for the devices. */
	{ .what = "of a ZC702", .set = {
		{ ARM_PLL, PLL(40) }, { DDR_PLL, PLL(32) }, { IO_PLL, PLL(30) }, { ARM_CLK, 0x1f000200 },
		{ DDR_CLK, 0x0c200003 }, { DCI_CLK, 0x00700f01 }, { APER_CLK, 0x01ec044d }, { GEM0_CLK, 0x00100801 },
		{ 0x144, 0x00100140 }, { 0x148, 0x00000a00 }, { 0x14c, 0x00000501 }, { 0x150, 0x00001401 },
		{ UART_CLK, 0x00001402 }, { 0x158, 0x00000620 }, { CAN_CLK, 0x00700e01 }, { CAN_MIOCLK, 0 },
		{ DBG_CLK, 0x00000f41 }, { 0x168, 0x00000501 }, { 0x170, 0x00200500 }, { FCLK1, 0x00100530 },
		{ FCLK1 + 8, 1 }, { TRUE_621, 1 }, { SWDT_SEL, 1 } },
	  .hz = {
		F * 40u, F * 32, F * 30, F * 40u / 2, F * 40u / 4, F * 40u / 6, F * 40u / 12,
		F * 32 / 3, F * 32 / 2, F * 32 / (15 * 7),
		F * 30 / 5, F * 30 / 10, F * 30 / 5, F * 30 / 8, 0,
		F * 30 / 10, F * 32 / 5, F * 26 / 1, F * 26 / 1, F * 30 / (14 * 7), F * 30 / (14 * 7),
		F * 30 / 20, F * 30 / 20, F * 30 / 20, F * 30 / 20, F * 40u / 6, F * 40u / 6,
		F * 40u / 6, BUS(F * 40u / 12), 0, 0, F * 40u / 12 },
	  .on = 0 },
};

/* Tree 2 has these on: all PLLs, the CPU's, the memory's, DCI, and by their
 * registers lqspi, pcap, gem0, fclk0, 2, 3, can0, sdio0, uart1, dbg_trc, the
 * watchdog, and in APER_CLK dma, usb0/1, gem0, sdio0, i2c0/1, uart1, gpio, lqspi, smc. */
static const uint8_t zc702_on[] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 12, 13, 15, 17, 18, 19, 21, 24, 46, 45,
				    27, 28, 29, 30, 32, 38, 39, 41, 42, 43, 44 };

static void check_tree(const struct tree *t, uint64_t on)
{
	unsigned i, k, right = 0, numbers[8];

	for (i = 0; t->set[i].reg; i++)
		poke(t->set[i].reg, t->set[i].value ^ (qt_fault("other-pll") && t->set[i].reg == IO_PLL ? PLL(1) : 0));
	forget();
	for (i = 0; i < CLOCKS; i += 8) {
		for (k = 0; k < 8; k++)
			numbers[k] = i + k;
		grant(QT_CLK, 0, numbers, 8);
		for (k = 0; k < 8; k++) {
			struct qt_res_answer a = clk(0, UDI_X_CLK_OP_GET_RATE, k, 0);

			if (a.status == UDI_OK && a.rate == t->hz[i + k] && a.state == (on >> (i + k) & 1))
				right++;
			else
				qt_log("clock %u: status %u, %u Hz instead of %u, %s", i + k, a.status, a.rate, t->hz[i + k],
				       a.state ? "on" : "off");
		}
	}
	qt_check(right == CLOCKS && !written(), "%u of %u clocks %s are right, and nothing was written", right, CLOCKS, t->what);
}

static void rates(void)
{
	uint64_t on = 0;
	struct qt_res_answer a;
	static const unsigned some[] = { 2, 0, 19, 20 };
	unsigned i;

	if (!begin())
		return;
	check_tree(&trees[0], trees[0].on);
	for (i = 0; i < sizeof zc702_on; i++)
		on |= 1ull << zc702_on[i];
	/* FCLK2 and 3 still have the PLL's reset divider, 24. */
	poke(0x190, DIV2(1, 1));
	poke(0x1a0, 0);
	{
		static struct tree t;

		t = trees[1];
		t.hz[17] = t.hz[18] = F * 30;
		check_tree(&t, on);
	}
	/* A PLL that is bypassed, or off, and CAN clocks from a pin */
	grant(QT_CLK, 0, some, 4);
	poke(IO_PLL, PLL(30) | 0x10);
	a = clk(0, UDI_X_CLK_OP_GET_RATE, 0, 0);
	qt_check(a.rate == F && a.state && clk(0, UDI_X_CLK_OP_GET_RATE, 2, 0).rate == F / 98, "a PLL that is bypassed");
	poke(ARM_PLL, PLL(40) | 2);
	a = clk(0, UDI_X_CLK_OP_GET_RATE, 1, 0);
	qt_check(a.status == UDI_OK && !a.rate && !a.state, "one that is off");
	poke(ARM_PLL, PLL(40) | 0x13);
	a = clk(0, UDI_X_CLK_OP_GET_RATE, 1, 0);
	qt_check(a.rate == F && a.state, "one that is off and bypassed, so its clock runs");
	poke(CAN_MIOCLK, 0x40);
	qt_check(!clk(0, UDI_X_CLK_OP_GET_RATE, 2, 0).rate && clk(0, UDI_X_CLK_OP_GET_RATE, 3, 0).rate == F / 98 &&
		 clk(0, UDI_X_CLK_OP_SET_RATE, 2, 1000000).status == UDI_STAT_NOT_SUPPORTED &&
		 clk(0, UDI_X_CLK_OP_ROUND_RATE, 2, 1000000).status == UDI_STAT_NOT_SUPPORTED, "a CAN clock from a pin");
	look();
	qt_check(!others, "no complaint of the model");
}

/* ---- the UARTs' clocks, which QEMU follows ---------------------------------------------- */

static bool near(unsigned long a, unsigned long b) { return a > b ? a - b <= 1 + b / 100000000 : b - a <= 1 + a / 100000000; }

static void uarts(void)
{
	static const unsigned both[] = { UART0, UART1 }, swapped[] = { UART1, UART0 };
	static const unsigned want[] = { 100000000, 50000000, 48000000, 16000000, 15873016, 333333330, 999999990, 4000000000u };
	const unsigned io = F * 30;
	struct qt_res_answer a, b;
	unsigned i, n = 0, d;

	if (!begin())
		return;
	grant(QT_CLK, 0, qt_fault("other-number") ? swapped : both, 2);
	grant(QT_CLK, 1, both, 2);
	grant(QT_CLK, 2, both, 2);
	look();
	qt_check(near(uart_hz[0], F * 26 / 63) && near(uart_hz[1], F * 26 / 63) &&
		 clk(0, UDI_X_CLK_OP_GET_RATE, 0, 0).rate == F * 26 / 63, "QEMU's UARTs start with %lu Hz", uart_hz[0]);
	poke(IO_PLL, PLL(30));
	poke(UART_CLK, DIV(63) | 3);

	a = clk(0, UDI_X_CLK_OP_ENABLE, 0, 0);
	a = clk(0, UDI_X_CLK_OP_DISABLE, 0, 0);
	look();
	qt_check(a.status == UDI_OK && !a.state && !uart_hz[0] && near(uart_hz[1], io / 63) && reg(UART_CLK) == (DIV(63) | 2),
		 "DISABLE stops the clock of UART 0 and no other");
	a = clk(0, UDI_X_CLK_OP_ENABLE, 0, 0);
	look();
	qt_check(a.status == UDI_OK && a.state && a.rate == io / 63 && near(uart_hz[0], io / 63), "ENABLE starts it: %lu Hz", uart_hz[0]);

	for (i = 0; i < sizeof want / sizeof *want; i++) {
		b = clk(0, UDI_X_CLK_OP_ROUND_RATE, 0, want[i]);
		a = clk(0, UDI_X_CLK_OP_SET_RATE, 0, want[i]);
		if (qt_fault("other-writer"))
			poke(UART_CLK, DIV(7) | 3);
		look();
		for (d = 1; io / d > want[i]; d++)
			;
		if (a.status == UDI_OK && a.rate == io / d && b.rate == a.rate && a.state && near(uart_hz[0], io / d) &&
		    near(uart_hz[1], io / d))
			n++;
		else
			qt_log("%u Hz: %u and %u instead of %u, QEMU has %lu", want[i], a.rate, b.rate, io / d, uart_hz[0]);
	}
	qt_check(n == i, "SET_RATE: %u of %u rates are the best there are, and QEMU's UART has them", n, i);
	/* A rate that was reported is not above itself, though it was rounded down. */
	for (n = 0, d = 1; d < 64; d++) {
		b = clk(0, UDI_X_CLK_OP_ROUND_RATE, 0, io / d);
		a = clk(0, UDI_X_CLK_OP_SET_RATE, 0, io / d);
		n += a.status == UDI_OK && a.rate == io / d && b.rate == a.rate && reg(UART_CLK) == (DIV(d) | 3);
	}
	qt_check(n == 63, "SET_RATE: %u of 63 rates that the clock can have are taken as they are", n);
	clk(0, UDI_X_CLK_OP_SET_RATE, 0, 4000000000u);
	forget();
	qt_check(clk(0, UDI_X_CLK_OP_SET_RATE, 0, 4000000000u).status == UDI_OK && !written(), "the same rate again changes nothing");
	qt_check(clk(0, UDI_X_CLK_OP_SET_RATE, 0, io / 63 - 1).status == UDI_STAT_RESOURCE_UNAVAIL &&
		 clk(0, UDI_X_CLK_OP_SET_RATE, 0, 0).status == UDI_STAT_RESOURCE_UNAVAIL && !written(), "one below the lowest is refused");

	/* Other sources, which the driver leaves as they are */
	poke(ARM_PLL, PLL(40));
	poke(UART_CLK, DIV(10) | 0x23);
	a = clk(0, UDI_X_CLK_OP_SET_RATE, 0, 50000000);
	look();
	qt_check(a.rate == F * 40u / 27 && near(uart_hz[0], a.rate) && reg(UART_CLK) == (DIV(27) | 0x23), "from the CPU's PLL: %u Hz", a.rate);
	poke(DDR_PLL, PLL(32));
	poke(UART_CLK, 0x33);
	a = clk(0, UDI_X_CLK_OP_GET_RATE, 0, 0);
	look();
	qt_check(a.rate == F * 32 && near(uart_hz[0], a.rate), "from the memory's PLL, not divided: %u Hz", a.rate);

	/* The two UARTs have one divider. */
	poke(UART_CLK, DIV(20) | 3);
	clk(1, UDI_X_CLK_OP_ENABLE, 1, 0);
	forget();
	qt_check(clk(0, UDI_X_CLK_OP_SET_RATE, 0, 25000000).status == UDI_STAT_INVALID_STATE && !written() &&
		 clk(0, UDI_X_CLK_OP_ROUND_RATE, 0, 25000000).rate == io / 40, "the rate stays while somebody else has the other UART");
	clk(1, UDI_X_CLK_OP_DISABLE, 1, 0);
	qt_check(clk(0, UDI_X_CLK_OP_SET_RATE, 0, 25000000).rate == io / 40, "and can change when it is released");
	clk(0, UDI_X_CLK_OP_ENABLE, 1, 0);
	qt_check(clk(0, UDI_X_CLK_OP_SET_RATE, 0, 50000000).rate == io / 20, "a consumer that has both itself can change it");
	clk(0, UDI_X_CLK_OP_DISABLE, 1, 0);

	/* Two consumers of one clock */
	clk(1, UDI_X_CLK_OP_ENABLE, 0, 0);
	forget();
	a = clk(0, UDI_X_CLK_OP_DISABLE, 0, 0);
	qt_check(a.state && !written() && clk(1, UDI_X_CLK_OP_SET_RATE, 0, 50000000).status == UDI_OK, "a clock runs until its last holder lets go");
	clk(2, UDI_X_CLK_OP_ENABLE, 0, 0);
	qt_check(clk(1, UDI_X_CLK_OP_SET_RATE, 0, 25000000).status == UDI_STAT_INVALID_STATE, "nobody changes it under another");
	qt_res_detach(QT_CLK, 1);
	finish(QT_CLK, 1);
	look();
	qt_check(uart_hz[0] != 0, "one detaches");
	qt_res_detach(QT_CLK, 2);
	finish(QT_CLK, 2);
	look();
	qt_check(!uart_hz[0] && !(reg(UART_CLK) & 1), "the other too: it stops");
	qt_check(reg(LOCKSTA) == 1, "the registers are locked");
	qt_write(ZYNQ_SLCR + 0x008, 4, QT_LITTLE, 0xdf0d);
	clk(0, UDI_X_CLK_OP_ENABLE, 0, 0);
	qt_check(!reg(LOCKSTA), "and stay unlocked if they were");
	qt_write(ZYNQ_SLCR + 0x004, 4, QT_LITTLE, 0x767b);

	/* A register that does not take the value */
	clk(0, UDI_X_CLK_OP_DISABLE, 0, 0);
	qt_inject("slcr", 0, UART_CLK, DIV(20), 2 + 2);
	a = clk(0, UDI_X_CLK_OP_ENABLE, 0, 0);
	qt_inject("slcr", 0, UART_CLK, 0, 0);
	qt_check(a.status == UDI_STAT_HW_PROBLEM && !(reg(UART_CLK) & 1), "ENABLE fails if the bit does not stay, and holds nothing");
	look();
	qt_check(!others, "no complaint of the model");
}

/* ---- gates and dividers of the others ----------------------------------------------------- */

static void devices(void)
{
	static const unsigned some[] = { 13, 16, 30, 47, 6, 9, 0, 19 };	/* gem0 fclk1 gem0_aper dbg_apb cpu_1x dci armpll can0 */
	static const unsigned bad[] = { 48, 256, 0xffffffff };
	struct qt_res_spec spec[9];
	struct qt_res_answer a;
	unsigned i, k, best, n = 0;

	if (!begin())
		return;
	poke(IO_PLL, PLL(30));
	grant(QT_CLK, 0, some, 8);
	/* Two dividers: the best of all pairs */
	for (i = 1; i < 60; i++) {
		unsigned hz = 250000 * i * i + 77 * i, d0, d1;

		for (best = 0, d0 = 1; d0 < 64; d0++)
			for (d1 = 1; d1 < 64; d1++)
				if (F * 30 / (d0 * d1) <= hz && F * 30 / (d0 * d1) > best)
					best = F * 30 / (d0 * d1);
		a = clk(0, UDI_X_CLK_OP_SET_RATE, 0, hz);
		d0 = reg(GEM0_CLK) >> 8 & 63;
		d1 = reg(GEM0_CLK) >> 20 & 63;
		n += best ? a.status == UDI_OK && a.rate == best && d0 && d1 && F * 30 / (d0 * d1) == best :
			    a.status == UDI_STAT_RESOURCE_UNAVAIL;
	}
	qt_check(n == 59, "two dividers: %u of 59 rates are the best there are", n);
	for (n = 0, i = 1; i < 60; i++) {
		best = F * 30 / (i * 61);
		a = clk(0, UDI_X_CLK_OP_SET_RATE, 0, best);
		n += a.status == UDI_OK && a.rate == best;
	}
	qt_check(n == 59, "%u of 59 that they can have are taken as they are", n);
	qt_check((reg(GEM0_CLK) & ~DIV2(63, 63)) == 1, "the other bits stay");

	a = clk(0, UDI_X_CLK_OP_ENABLE, 1, 0);
	clk(0, UDI_X_CLK_OP_DISABLE, 1, 0);
	qt_check(a.state && reg(FCLK1 + 8) == 1 && !clk(0, UDI_X_CLK_OP_GET_RATE, 1, 0).state, "a clock of the logic is stopped by its counter");
	a = clk(0, UDI_X_CLK_OP_ENABLE, 1, 0);
	qt_check(a.state && !reg(FCLK1 + 8), "and started");
	poke(APER_CLK, 0x01ffcc8d);
	poke(DBG_CLK, DIV(15) | 1);
	a = clk(0, UDI_X_CLK_OP_ENABLE, 2, 0);
	qt_check(a.state && reg(APER_CLK) == 0x01ffcccd, "the gate of an Ethernet controller's bus side");
	a = clk(0, UDI_X_CLK_OP_ENABLE, 3, 0);
	qt_check(a.state && reg(DBG_CLK) == (DIV(15) | 3), "the gate of the debug bus");

	forget();
	for (n = 0, k = 4; k < 7; k++) {
		n += clk(0, UDI_X_CLK_OP_ENABLE, k, 0).status == UDI_OK;
		n += clk(0, UDI_X_CLK_OP_DISABLE, k, 0).state == 1;
		n += clk(0, UDI_X_CLK_OP_SET_RATE, k, 1000000).status == UDI_STAT_NOT_SUPPORTED;
	}
	n += clk(0, UDI_X_CLK_OP_GET_PHASE, 0, 0).status == UDI_STAT_NOT_SUPPORTED;
	qt_check(n == 10 && !written(), "%u of 10: the clocks of the CPU and the memory are left alone", n);

	/* wrong grants */
	for (i = 0; i < 9; i++)
		spec[i] = (struct qt_res_spec){ i, 1, 2 };
	n = ask(QT_CLK, 3, UDI_X_CLK_OP_ENABLE, 0, 0).status == UDI_STAT_NOT_UNDERSTOOD;
	n += attach(QT_CLK, 3, spec, 9) == UDI_STAT_NOT_UNDERSTOOD;
	spec[5].index = 1;
	n += attach(QT_CLK, 3, spec, 8) == UDI_STAT_NOT_UNDERSTOOD;
	spec[1].cells = 2;
	n += attach(QT_CLK, 3, spec + 1, 1) == UDI_STAT_NOT_UNDERSTOOD;
	spec[2].index = 255;
	n += attach(QT_CLK, 3, spec + 2, 1) == UDI_STAT_NOT_UNDERSTOOD;
	for (i = 0; i < 3; i++) {
		spec[3].number = bad[i];
		n += attach(QT_CLK, 3, spec + 3, 1) == UDI_STAT_NOT_UNDERSTOOD;
	}
	n += attach(QT_CLK, 0, spec, 1) == UDI_STAT_INVALID_STATE;
	n += clk(0, UDI_X_CLK_OP_ENABLE, 8, 0).status == UDI_STAT_NOT_UNDERSTOOD;
	qt_check(n == 10, "%u of 10 wrong grants and requests are refused", n);

	/* four calls at once, and an unbind with three holds */
	for (i = 1; i < 4; i++)
		grant(QT_CLK, i, some, 1);
	poke(GEM0_CLK, DIV2(8, 5) | 1);
	qt_res_start(QT_CLK, 0, UDI_X_CLK_OP_SET_RATE, 10, 125000000);
	for (i = 1; i < 4; i++)
		qt_res_start(QT_CLK, i, UDI_X_CLK_OP_GET_RATE, 10, 0);
	qt_poll();
	for (n = 0, i = 0; i < 4; i++)
		n += qt_res_done(QT_CLK, i, &a) && a.status == UDI_OK && a.rate == F * 30 / 8;
	qt_check(n == 4, "%u of 4 calls at once are answered in order", n);
	qt_unbind("zynq_slcr");
	/* gem0 was on before and nobody has asked for it. */
	qt_check(reg(APER_CLK) == 0x01ffcc8d && reg(DBG_CLK) == (DIV(15) | 1) && reg(FCLK1 + 8) == 1 && reg(GEM0_CLK) & 1,
		 "unbind lets go of what is held");
	look();
	qt_check(!others, "no complaint of the model");
}

/* Each gate and each divider by itself. The numbers are those of the device tree
 * binding, so that two devices cannot have changed places. */
static void gates(void)
{
	static const struct { unsigned number, reg, bit, dividers; } all[] = {
		/* lqspi, smc, pcap, gem0, gem1, fclk0 to 3, whose gate is another register */
		{ 10, 0x14c, 0, 1 }, { 11, 0x148, 0, 1 }, { 12, 0x168, 0, 1 }, { 13, 0x140, 0, 2 }, { 14, 0x144, 0, 2 },
		{ 15, 0x170, 0, 2 }, { 16, 0x180, 0, 2 }, { 17, 0x190, 0, 2 }, { 18, 0x1a0, 0, 2 },
		/* can, sdio, uart, spi */
		{ 19, 0x15c, 0, 2 }, { 20, 0x15c, 1, 2 }, { 21, 0x150, 0, 1 }, { 22, 0x150, 1, 1 }, { 23, 0x154, 0, 1 },
		{ 24, 0x154, 1, 1 }, { 25, 0x158, 0, 1 }, { 26, 0x158, 1, 1 },
		/* APER_CLK_CTRL: dma, usb, gem, sdio, spi, can, i2c, uart, gpio, lqspi, smc */
		{ 27, 0x12c, 0, 0 }, { 28, 0x12c, 2, 0 }, { 29, 0x12c, 3, 0 }, { 30, 0x12c, 6, 0 }, { 31, 0x12c, 7, 0 },
		{ 32, 0x12c, 10, 0 }, { 33, 0x12c, 11, 0 }, { 34, 0x12c, 14, 0 }, { 35, 0x12c, 15, 0 }, { 36, 0x12c, 16, 0 },
		{ 37, 0x12c, 17, 0 }, { 38, 0x12c, 18, 0 }, { 39, 0x12c, 19, 0 }, { 40, 0x12c, 20, 0 }, { 41, 0x12c, 21, 0 },
		{ 42, 0x12c, 22, 0 }, { 43, 0x12c, 23, 0 }, { 44, 0x12c, 24, 0 },
		{ 46, 0x164, 0, 1 }, { 47, 0x164, 1, 0 },		/* trace and debug bus */
	};
	const unsigned hz = F * 30 / 50;
	struct qt_res_answer a;
	unsigned i, k, right = 0, set = 0, can = 0;

	if (!begin())
		return;
	poke(IO_PLL, PLL(30));
	for (i = 0; i < sizeof all / sizeof *all; i++) {
		bool fclk = all[i].reg >= 0x170;
		unsigned r = all[i].reg + (fclk ? 8 : 0);
		uint32_t on = fclk ? 0 : 1u << all[i].bit, off = fclk ? 1 : 0;
		uint32_t rest = fclk ? 0 : 0x01000f03 & ~(1u << all[i].bit);

		grant(QT_CLK, 0, &all[i].number, 1);
		for (k = 0; k < 2; k++) {		/* with the other bits 0 and as in rest */
			poke(r, (k ? rest : 0) | off);
			forget();
			a = clk(0, UDI_X_CLK_OP_ENABLE, 0, 0);
			right += a.status == UDI_OK && a.state && reg(r) == ((k ? rest : 0) | on) && written() == 1;
			a = clk(0, UDI_X_CLK_OP_DISABLE, 0, 0);
			right += a.status == UDI_OK && !a.state && reg(r) == ((k ? rest : 0) | off) && written() == 2;
		}
		if (!all[i].dividers)
			continue;
		can++;
		poke(all[i].reg, 0);
		forget();
		a = clk(0, UDI_X_CLK_OP_SET_RATE, 0, hz);
		set += a.status == UDI_OK && a.rate == hz && written() == 1 &&
		       reg(all[i].reg) == (all[i].dividers == 2 ? DIV2(50, 1) : DIV(50));
	}
	qt_check(right == 4 * i, "%u gates: %u of %u steps change the right bit and nothing else", i, right, 4 * i);
	qt_check(set == can, "%u of %u clocks have their own dividers", set, can);
	look();
	qt_check(!others, "no complaint of the model");
}

/* ---- resets ------------------------------------------------------------------------------------ */

static void lines(void)
{
	/* The numbers of the device tree binding, and which may be driven */
	static const struct { unsigned number; bool ours; } all[] = {
		{ 0, 0 }, { 32, 0 }, { 64, 0 }, { 96, 1 }, { 128, 1 }, { 129, 1 }, { 160, 1 }, { 161, 1 }, { 164, 1 }, { 165, 1 },
		{ 166, 1 }, { 167, 1 }, { 192, 1 }, { 193, 1 }, { 196, 1 }, { 197, 1 }, { 224, 1 }, { 225, 1 }, { 226, 1 }, { 227, 1 },
		{ 256, 1 }, { 257, 1 }, { 258, 1 }, { 259, 1 }, { 288, 1 }, { 289, 1 }, { 320, 1 }, { 321, 1 }, { 322, 1 }, { 323, 1 },
		{ 352, 1 }, { 384, 1 }, { 385, 1 }, { 416, 1 }, { 417, 1 }, { 448, 0 }, { 512, 1 }, { 513, 1 }, { 514, 1 }, { 515, 1 },
	};
	static const unsigned bad[] = { 1, 98, 162, 194, 480, 516, 544, 600, 0xffffffe0 };
	static const unsigned uart = 321;
	struct qt_res_spec spec = { 0, 1, 0 };
	struct qt_res_answer a, b, c;
	unsigned i, r, right = 0, n = 0;

	if (!begin())
		return;
	for (i = 0; i < sizeof all / sizeof *all; i++) {
		uint32_t bit = 1u << all[i].number % 32, before;

		r = PSS_RST + all[i].number / 32 * 4;
		grant(QT_RESET, 0, &all[i].number, 1);	/* asserts the line before */
		before = reg(r);
		a = ask(QT_RESET, 0, UDI_X_RESET_OP_DEASSERT, 0, 0);
		if (!all[i].ours) {
			b = ask(QT_RESET, 0, UDI_X_RESET_OP_STATUS, 0, 0);
			right += a.status == UDI_STAT_NOT_SUPPORTED && b.status == UDI_OK && !b.state && reg(r) == before;
			continue;
		}
		right += a.status == UDI_OK && !a.state && reg(r) == (before & ~bit);
		b = ask(QT_RESET, 0, UDI_X_RESET_OP_ASSERT, 0, 0);
		right += b.status == UDI_OK && b.state && reg(r) == ((before & ~bit) | bit);
		c = ask(QT_RESET, 0, UDI_X_RESET_OP_DEASSERT, 0, 0);
		right += c.status == UDI_OK && !c.state && reg(r) == (before & ~bit);
	}
	qt_check(right == 4 + 3 * (i - 4), "%u reset lines, %u of %u steps are right", i, right, 4 + 3 * (i - 4));
	for (i = 0; i < sizeof bad / sizeof *bad; i++) {
		spec.number = bad[i];
		n += attach(QT_RESET, 3, &spec, 1) == UDI_STAT_NOT_UNDERSTOOD;
	}
	n += ask(QT_RESET, 0, 3, 0, 0).status == UDI_STAT_NOT_SUPPORTED;
	qt_check(n == i + 1, "%u of %u numbers and operations that do not exist are refused", n, i + 1);

	for (i = 0; i < 3; i++) {
		grant(QT_RESET, i, &uart, 1);
		ask(QT_RESET, i, UDI_X_RESET_OP_DEASSERT, 0, 0);
	}
	a = ask(QT_RESET, 0, UDI_X_RESET_OP_ASSERT, 0, 0);
	qt_res_detach(QT_RESET, 1);
	finish(QT_RESET, 1);
	qt_check(!a.state && !(reg(UART_RST) & 2), "a line stays released for the last of three holders");
	qt_unbind("zynq_slcr");
	qt_check(reg(UART_RST) & 2, "and is asserted when the driver unbinds");
}

/* ---- resetting the chip ------------------------------------------------------------------------ */

static void power(void)
{
	unsigned n = 0, status;
	uint32_t word = 0;
	uint64_t began;

	if (!begin())
		return;
	poke(REBOOT_STATUS, 0x5f123456);
	poke(IO_PLL, PLL(30));
	n += mk_gio(0, POWER_GIO_OP_OFF, 0, NULL, 0, 100) == UDI_STAT_NOT_SUPPORTED;
	n += mk_gio(0, POWER_GIO_OP_FAIL, 0, NULL, 0, 100) == UDI_STAT_NOT_SUPPORTED;
	n += mk_gio(0, POWER_GIO_OP_RESET, 1, NULL, 0, 100) == UDI_STAT_NOT_UNDERSTOOD;
	n += mk_gio(0, POWER_GIO_OP_RESET | UDI_GIO_DIR_WRITE, 0, &word, 4, 100) == UDI_STAT_NOT_SUPPORTED;
	qt_check(n == 4 && !qt_qmp_event("RESET") && reg(IO_PLL) == PLL(30), "%u of 4 other requests are refused", n);
	/* The trace has the write that the reset undoes. */
	mk_gio_start(0, 0, POWER_GIO_OP_RESET, 0, NULL, 0);
	began = qt_now();
	qt_check(QT_WAIT(qt_qmp_event("RESET"), 100), "QEMU resets the machine");
	qt_check(reg(IO_PLL) == 0x1a008, "and its registers");
	qt_check(QT_WAIT(mk_gio_done(0, 0, &status, NULL), 3000) && status == UDI_STAT_NOT_RESPONDING &&
		 qt_now() - began >= 1000000000, "a client that is still there after a second is told so");
	mk_gio_start(0, 0, POWER_GIO_OP_RESET, 0, NULL, 0);
	mk_gio_start(0, 1, POWER_GIO_OP_RESET, 0, NULL, 0);
	qt_run(1000);
	while (qt_qmp_event("RESET"))
		;
	qt_unbind("zynq_slcr");
	n = 0;
	n += mk_gio_done(0, 0, &status, NULL) && status == UDI_STAT_TERMINATED;
	n += mk_gio_done(0, 1, &status, NULL) && status == UDI_STAT_TERMINATED;
	qt_check(n == 2 && !qt_qmp_event("RESET"), "unbind ends both of two requests, and the second resets nothing");
	look();
	qt_check(!others, "no complaint of the model");
}

/* A chip that does not reset: its register does nothing here. */
static void still(void)
{
	unsigned status;

	if (!begin())
		return;
	poke(REBOOT_STATUS, 0x5f123456);
	qt_inject("slcr", 0, REBOOT_STATUS, 0x0f000000, 2);
	status = mk_gio(0, POWER_GIO_OP_RESET, 0, NULL, 0, 2000);
	qt_check(status == UDI_STAT_HW_PROBLEM && !qt_qmp_event("RESET"), "without the reboot status there is no reset");
	qt_check(reg(REBOOT_STATUS) == 0, "its bits 24 to 27 are cleared");
}

/* ---- wrong devices ------------------------------------------------------------------------------- */

#define SLCR(name_, size_, ...) { .name = name_, .compatible = { "xlnx,zynq-slcr", "syscon" }, \
	.regs = { { .base = ZYNQ_SLCR, .size = size_, .widths = 4 } }, .attrs = { __VA_ARGS__ } }
static const struct qt_device slcr = SLCR("slcr", 0x1000, QT_U32("plat_clock_frequency", ZYNQ_PS_CLK)),
	cut = SLCR("cut", 0x304, QT_U32("plat_clock_frequency", ZYNQ_PS_CLK)),
	slow = SLCR("slow", 0x1000, QT_U32("plat_clock_frequency", 29999999)),
	fast = SLCR("fast", 0x1000, QT_U32("plat_clock_frequency", 60000001)),
	clockless = SLCR("clockless", 0x1000);

static bool absent(void)
{
	qt_rescan();
	QT_WAIT(false, 10);
	return !qt_bound("zynq_slcr");
}

static void choice(void)
{
	qt_check(!qt_bound("zynq_slcr"), "too few registers, no clock, and impossible ones are refused");
}

static void gone(void)
{
	if (!begin())
		return;
	qt_inject("slcr", 0, LOCKSTA, 0xffffffff, ~0u);
	qt_check(absent(), "not bound: nothing on the bus");
	qt_inject("slcr", 0, LOCKSTA, 0, 0);
	qt_inject("slcr", 0, ARM_PLL, 0, ~0u);
	qt_check(absent(), "not bound: a CPU without a clock");
	qt_inject("slcr", 0, ARM_PLL, 0, 0);
	qt_rescan();
	qt_check(QT_WAIT(qt_bound("zynq_slcr") == 1 && qt_res_bound(QT_RESET, 3), 1000), "it binds again");
}

#define TRACED	.args = QT_LIST("-trace", "memory_region_ops_write", "-trace", "clock_set"), \
		.guest_errors = "they are the trace of writes and clocks"
const struct qt_case qt_cases[] = {
	{ .name = "rates", .board = &xilinx_zynq_a9, .devices = QT_DEVICES(&slcr), .run = rates, TRACED },
	{ .name = "uarts", .board = &xilinx_zynq_a9, .devices = QT_DEVICES(&slcr), .run = uarts, TRACED },
	{ .name = "uarts-aarch64", .board = &xilinx_zynq_a9_a64, .devices = QT_DEVICES(&slcr), .run = uarts, TRACED },
	{ .name = "devices", .board = &xilinx_zynq_a9, .devices = QT_DEVICES(&slcr), .run = devices, TRACED },
	{ .name = "gates", .board = &xilinx_zynq_a9, .devices = QT_DEVICES(&slcr), .run = gates, TRACED },
	{ .name = "resets", .board = &xilinx_zynq_a9, .devices = QT_DEVICES(&slcr), .run = lines },
	{ .name = "power", .board = &xilinx_zynq_a9, .devices = QT_DEVICES(&slcr), .run = power,
	  .guest_errors = "the model of the configuration port complains at each reset of the machine" },
	{ .name = "still", .board = &xilinx_zynq_a9, .devices = QT_DEVICES(&slcr), .run = still },
	{ .name = "choice", .board = &xilinx_zynq_a9, .devices = QT_DEVICES(&cut, &slow, &fast, &clockless), .run = choice },
	{ .name = "gone", .board = &xilinx_zynq_a9, .devices = QT_DEVICES(&slcr), .run = gone },
	{0}
};
