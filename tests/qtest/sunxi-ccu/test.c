/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_sun8i_ccu against the clock units of the H3 (orangepi-pc), the R40
 * (bpim2u) and the A10 (cubieboard). QEMU does not gate anything by them, so
 * what counts is the registers: the test sets them past the driver, works out
 * the rates by hand, and sees every write in QEMU's trace. That is the only
 * way to see most of the A10's, which QEMU accepts and reads back as 0. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <udi.h>
#define UDI_X_CLK_VERSION 0x091
#define UDI_X_RESET_VERSION 0x091
#include <udi_x_clk.h>
#include <udi_x_reset.h>
#include "boards/bpim2u.h"
#include "boards/cubieboard.h"
#include "boards/orangepi-pc.h"
#include "qt_clk.h"

#define MHZ	1000000u
#define BASE	0x01c20000	/* of all three */
#define PLL6	0x28		/* the peripheral PLL of all three */
#define SD0	0x88		/* the first SD/MMC clock of all three */
#define ON	0x80000000u

struct reg { unsigned off; uint32_t value; };
/* The rate of a clock. If off is set, the driver reads value there. */
struct rate { unsigned clock, hz, off; uint32_t value; };
struct bit { unsigned number, off, bit; };

struct soc {
	const struct qt_board *board;
	bool reads_zero;		/* the model does not read back gates */
	bool lock;			/* the PLL has a lock bit */
	struct { struct reg regs[12]; struct rate rates[24]; } trees[3];
	struct bit gates[12], resets[12];
	unsigned clocks, n_gates;	/* the binding's numbers, and those with a gate */
	unsigned lines, n_resets;
	unsigned no_clocks[4];		/* numbers that must be refused */
	unsigned no_resets[4];
	unsigned pll, sd0;		/* clock numbers */
	uint32_t pll_off;		/* 600 MHz, but not enabled */
	uint32_t sd_50mhz;		/* source and dividers */
};
#define END	0xFFFF

static const struct soc socs[] = {
{	.board = &orangepi_pc, .lock = true,
	.trees = {
	/* CPU 24*21*2, PLL_PERIPH0 24*25*2/2, PLL_PERIPH1 24*21*2/2 */
	{ .regs = { { 0x00, 0x80001410 }, { 0x28, 0x80041811 }, { 0x44, 0x80041411 }, { 0x50, 0x00020002 },
		    { 0x54, 0x00003180 }, { 0x58, 0x02030001 }, { 0x5c, 1 }, { 0x88, 0x81020003 },
		    { 0x8c, 0x82000004 }, { 0x90, 0x00010001 } },
	  .rates = { { 0, 1008 * MHZ }, { 9, 600 * MHZ }, { 12, 504 * MHZ }, { 14, 1008 * MHZ }, { 15, 336 * MHZ },
		     { 16, 200 * MHZ }, { 17, 100 * MHZ }, { 18, 37500000 }, { 19, 300 * MHZ },
		     { 71, 37500000 }, { 74, 100800000 }, { 77, 6 * MHZ },
		     { 22, 200 * MHZ }, { 27, 300 * MHZ }, { 54, 100 * MHZ }, { 62, 37500000 }, { 88, 24 * MHZ } } },
	/* all from the crystal */
	{ .regs = { { 0x50, 0x00010001 }, { 0x54, 0x00001010 }, { 0x58, 0x01000000 }, { 0x5c, 0 } },
	  .rates = { { 14, 24 * MHZ }, { 15, 12 * MHZ }, { 16, 12 * MHZ }, { 17, 6 * MHZ }, { 18, 24 * MHZ }, { 19, 12 * MHZ } } },
	/* the 32 kHz clock by way of AXI */
	{ .regs = { { 0x50, 0 }, { 0x54, 0x00002300 }, { 0x58, 0 } },
	  .rates = { { 14, 32768 }, { 16, 32768 }, { 17, 4096 }, { 18, 32768 } } },
	},
	/* BUS_DMA, MMC0, EMAC, OHCI3, HDMI, PIO, I2C0, UART3, EPHY, MMC2, USB_PHY0, USB_OHCI3 */
	.gates = { { 21, 0x60, 6 }, { 22, 0x60, 8 }, { 27, 0x60, 17 }, { 40, 0x60, 31 }, { 47, 0x64, 11 }, { 54, 0x68, 5 },
		   { 59, 0x6c, 0 }, { 65, 0x6c, 19 }, { 67, 0x70, 0 }, { 77, 0x90, 31 }, { 88, 0xcc, 8 }, { 95, 0xcc, 19 } },
	/* USB_PHY0, USB_PHY3, MMC0, EMAC, OHCI3, HDMI1, EPHY, CODEC, THS, I2C0, UART3, SCR0 */
	.resets = { { 0, 0xcc, 0 }, { 3, 0xcc, 3 }, { 7, 0x2c0, 8 }, { 12, 0x2c0, 17 }, { 25, 0x2c0, 31 }, { 33, 0x2c4, 11 },
		    { 39, 0x2c8, 2 }, { 40, 0x2d0, 0 }, { 42, 0x2d0, 8 }, { 46, 0x2d8, 0 }, { 52, 0x2d8, 19 }, { 53, 0x2d8, 20 } },
	.clocks = 116, .n_gates = 46, .lines = 54, .n_resets = 52,
	.no_clocks = { 6, 26, 72, 113 },		/* PLL_VIDEO, BUS_DRAM, MMC0_SAMPLE, MBUS */
	.no_resets = { 4, 11, 4, 11 },			/* MBUS, DRAM */
	.pll = 9, .sd0 = 71, .pll_off = 0x00041811, .sd_50mhz = 0x0100000b },	/* 600 / 12 */
{	.board = &bpim2u, .lock = true,
	.trees = {
	/* The same, but APB2 and the SD/MMC clocks come from the PLLs before the division by 2. */
	{ .regs = { { 0x00, 0x80001410 }, { 0x28, 0x80041811 }, { 0x2c, 0x80041411 }, { 0x50, 0x00020002 },
		    { 0x54, 0x00003180 }, { 0x58, 0x02030001 }, { 0x88, 0x81020003 }, { 0x8c, 0x82000004 },
		    { 0x90, 0x00010001 }, { 0x94, 0x01010005 } },
	  .rates = { { 0, 12 * MHZ }, { 1, 1008 * MHZ }, { 11, 600 * MHZ }, { 13, 1200 * MHZ }, { 14, 504 * MHZ },
		     { 15, 1008 * MHZ }, { 24, 1008 * MHZ }, { 25, 336 * MHZ }, { 26, 200 * MHZ }, { 27, 100 * MHZ },
		     { 28, 75 * MHZ }, { 107, 75 * MHZ }, { 108, 201600000 }, { 109, 6 * MHZ }, { 110, 100 * MHZ },
		     { 32, 200 * MHZ }, { 64, 200 * MHZ }, { 79, 100 * MHZ }, { 96, 75 * MHZ }, { 124, 24 * MHZ },
		     { 127, 12 * MHZ } } },
	/* PLL_PERIPH0 is bypassed */
	{ .regs = { { 0x28, 0x82041811 }, { 0x50, 0x00010001 }, { 0x54, 0x00001010 }, { 0x58, 0x02000000 } },
	  .rates = { { 11, 24 * MHZ }, { 13, 24 * MHZ }, { 24, 24 * MHZ }, { 25, 12 * MHZ }, { 26, 12 * MHZ }, { 27, 6 * MHZ },
		     { 28, 24 * MHZ } } },
	{ .regs = { { 0x50, 0 }, { 0x54, 0x00002300 }, { 0x58, 0 } },
	  .rates = { { 24, 32768 }, { 26, 32768 }, { 27, 4096 }, { 28, 32768 } } },
	},
	/* BUS_MMC0, MMC3, SATA, OHCI2, HDMI1, GMAC, THS, I2C4, UART7, DBG, MMC3, USB_OHCI2 */
	.gates = { { 32, 0x60, 8 }, { 35, 0x60, 11 }, { 45, 0x60, 24 }, { 52, 0x60, 31 }, { 58, 0x64, 11 }, { 64, 0x64, 17 },
		   { 82, 0x68, 8 }, { 95, 0x6c, 15 }, { 103, 0x6c, 23 }, { 104, 0x70, 7 }, { 110, 0x94, 31 }, { 129, 0xcc, 18 } },
	/* USB_PHY2, MMC0, MMC3, SATA, OHCI2, GMAC, DBG, LVDS, CODEC, THS, I2C4, UART7 */
	.resets = { { 2, 0xcc, 2 }, { 8, 0x2c0, 8 }, { 11, 0x2c0, 11 }, { 21, 0x2c0, 24 }, { 28, 0x2c0, 31 }, { 40, 0x2c4, 17 },
		    { 52, 0x2c4, 31 }, { 53, 0x2c8, 0 }, { 54, 0x2d0, 0 }, { 59, 0x2d0, 8 }, { 72, 0x2d8, 15 }, { 80, 0x2d8, 23 } },
	.clocks = 166, .n_gates = 84, .lines = 81, .n_resets = 77,
	.no_clocks = { 7, 37, 113, 155 },		/* PLL_VIDEO0, BUS_DRAM, SPI0, MBUS */
	.no_resets = { 3, 4, 13, 68 },			/* DRAM, MBUS, BUS_DRAM, CAN */
	.pll = 11, .sd0 = 107, .pll_off = 0x00041811, .sd_50mhz = 0x0101000b },	/* 1200 / 2 / 12 */
{	.board = &cubieboard, .reads_zero = true,
	.trees = {
	/* PLL1 24*21*2; PLL5 24*25*2, by 3 for DRAM and by 2 for others; PLL6 24*25*2 */
	{ .regs = { { 0x00, 0x80001510 }, { 0x20, 0x80011912 }, { 0x28, 0x80009911 }, { 0x54, 0x00020112 } },
	  .rates = { { 1, 24 * MHZ }, { 2, 1008 * MHZ }, { 12, 400 * MHZ }, { 13, 600 * MHZ }, { 14, 1200 * MHZ },
		     { 15, 600 * MHZ }, { 20, 1008 * MHZ }, { 21, 336 * MHZ }, { 23, 168 * MHZ }, { 24, 84 * MHZ },
		     { 25, 60 * MHZ, 0x58, 0x01010004 }, { 88, 60 * MHZ, 0x58, 0x01010004 },
		     { 98, 100 * MHZ, 0x88, 0x82010002 }, { 101, 100 * MHZ, 0x8c, 0x81000005 },
		     { 107, 3 * MHZ, 0x94, 0x00020001 }, { 34, 168 * MHZ }, { 74, 84 * MHZ }, { 125, 24 * MHZ } } },
	/* The CPU takes PLL6 / 3. PLL5 is bypassed. In PLL1 that bit has no such
	 * meaning. */
	{ .regs = { { 0x20, 0xc0011912 }, { 0x54, 0x00030000 }, { 0x00, 0xc0001510 } },
	  .rates = { { 2, 1008 * MHZ }, { 12, 24 * MHZ }, { 13, 24 * MHZ }, { 20, 200 * MHZ }, { 21, 200 * MHZ }, { 23, 200 * MHZ },
		     { 24, 100 * MHZ }, { 25, 32768, 0x58, 0x02000000 } } },
	/* A factor N of 0 stops PLL1. */
	{ .regs = { { 0x00, 0x80000010 }, { 0x54, 0x00020000 } },
	  .rates = { { 2, 0 }, { 20, 0 }, { 25, 24 * MHZ, 0x58, 0 } } },
	},
	/* OTG, MMC0, EMAC, SATA, HDMI0, GPU, PIO, I2C0, UART7, MMC3, USB_OHCI0, USB_PHY */
	.gates = { { 26, 0x60, 0 }, { 34, 0x60, 8 }, { 42, 0x60, 17 }, { 49, 0x60, 25 }, { 60, 0x64, 11 }, { 68, 0x64, 20 },
		   { 74, 0x68, 5 }, { 79, 0x6c, 0 }, { 95, 0x6c, 23 }, { 107, 0x94, 31 }, { 123, 0xcc, 6 }, { 125, 0xcc, 8 } },
	/* USB_PHY0-2, DE_BE0-1, DE_FE0-1, DE_MP, TCON0-1, LVDS */
	.resets = { { 1, 0xcc, 0 }, { 2, 0xcc, 1 }, { 3, 0xcc, 2 }, { 5, 0x104, 30 }, { 6, 0x108, 30 }, { 7, 0x10c, 30 },
		    { 8, 0x110, 30 }, { 9, 0x114, 30 }, { 11, 0x118, 30 }, { 13, 0x11c, 30 }, { 18, 0x14c, 0 }, { END, 0, 0 } },
	.clocks = 166, .n_gates = 68, .lines = 23, .n_resets = 11,
	.no_clocks = { 3, 40, 99, 112 },		/* an audio PLL, AHB_SDRAM, MMC0_OUTPUT, SPI0 */
	.no_resets = { 0, 4, 10, 22 },			/* those of parts that are not driven */
	.pll = 15, .sd0 = 98, .pll_off = 0x00009911, .sd_50mhz = 0x0100000b },	/* 600 / 12 */
};

static const struct soc *soc;

/* ---- the registers ---------------------------------------------------------- */

static struct reg writes[64];	/* since the last call of forget() */
static unsigned n_writes, others;
static uint32_t last[0x400 / 4];	/* the last write to each register */
static long position;

/* Read on in QEMU's trace. */
static void trace(void)
{
	char line[256];
	const char *addr, *value;
	unsigned long a;
	uint32_t v;
	FILE *f;

	qt_qemu_finish();
	f = fopen(qt_path("guest-errors.log"), "r");
	if (!f || fseek(f, position, SEEK_SET))
		qt_fatal("QEMU's log cannot be read");
	while (fgets(line, sizeof(line), f)) {
		addr = strstr(line, " addr 0x");
		value = strstr(line, " value 0x");
		if (strncmp(line, "memory_region_ops_write ", 24) || !addr || !value) {
			others++;
			qt_log("QEMU: %s", line);
			continue;
		}
		a = strtoul(addr + 6, NULL, 16);
		v = (uint32_t)strtoul(value + 7, NULL, 16);
		if (a < BASE || a >= BASE + 0x400)
			continue;
		last[(a - BASE) / 4] = v;
		if (n_writes < 64)
			writes[n_writes] = (struct reg){ (unsigned)(a - BASE), v };
		n_writes++;
	}
	position = ftell(f);
	fclose(f);
}

static void forget(void) { trace(); n_writes = 0; }
static unsigned written(void) { trace(); return n_writes; }
static void set(unsigned off, uint32_t value) { qt_write(BASE + off, 4, QT_LITTLE, value); }

/* What is in a register as far as QEMU tells, or else what was last written. */
static uint32_t get(unsigned off)
{
	trace();
	return soc->reads_zero ? last[off / 4] : (uint32_t)qt_read(BASE + off, 4, QT_LITTLE);
}

/* Let the driver find this value in a register. The A10's reads as 0, so there
 * the next reads are replaced, and pretend(off, 0) ends that. */
static void pretend(unsigned off, uint32_t value)
{
	if (soc->reads_zero)
		qt_inject("ccu", 0, off, value, value ? 1000 : 0);
	else
		set(off, value);
}

/* ---- the consumers ------------------------------------------------------------ */

static struct qt_res_answer finish(enum qt_res_kind kind, unsigned slot)
{
	struct qt_res_answer a = { 0 };

	if (!QT_WAIT(qt_res_done(kind, slot, &a), 1000))
		qt_fatal("a call of slot %u is not completed", slot);
	return a;
}

static unsigned attach(enum qt_res_kind kind, unsigned slot, const struct qt_res_spec *spec, unsigned count)
{
	if (qt_res_attach(kind, slot, spec, count))
		qt_fatal("slot %u is not bound", slot);
	return finish(kind, slot).status;
}

/* A grant of one number as index 5. */
static void take(enum qt_res_kind kind, unsigned slot, unsigned number)
{
	struct qt_res_spec spec = { 5, 1, number };

	if (attach(kind, slot, &spec, 1) != UDI_OK)
		qt_fatal("number %u is not accepted", number);
}

static void leave(enum qt_res_kind kind, unsigned slot)
{
	if (qt_res_detach(kind, slot))
		qt_fatal("slot %u is not bound", slot);
	finish(kind, slot);
}

static struct qt_res_answer ask(enum qt_res_kind kind, unsigned slot, unsigned op, unsigned index, unsigned rate)
{
	if (qt_res_start(kind, slot, op, index, rate))
		qt_fatal("slot %u is not bound", slot);
	return finish(kind, slot);
}
static struct qt_res_answer clk(unsigned slot, unsigned op, unsigned rate) { return ask(QT_CLK, slot, op, 5, rate); }

/* ---- the checks ------------------------------------------------------------------- */

static void rates(void)
{
	unsigned t, i, n;

	for (t = 0; t < 3; t++) {
		const struct reg *r = soc->trees[t].regs;
		const struct rate *c = soc->trees[t].rates;

		for (i = 0; i < 12 && (!i || r[i].off || r[i].value); i++)
			set(r[i].off, r[i].off == PLL6 && qt_fault("other-pll") ? r[i].value ^ 0x100 : r[i].value);
		forget();
		for (i = n = 0; i < 24 && (!i || c[i].clock); i++) {
			struct qt_res_answer a;

			take(QT_CLK, 0, c[i].clock);
			if (c[i].off)
				qt_inject("ccu", 0, c[i].off, c[i].value, 1);
			a = clk(0, UDI_X_CLK_OP_GET_RATE, 0);
			if (a.status == UDI_OK && a.rate == c[i].hz && !qt_injections_left())
				n++;
			else
				qt_log("clock %u: status %u, %u Hz instead of %u", c[i].clock, a.status, a.rate, c[i].hz);
			leave(QT_CLK, 0);
		}
		qt_check(n == i && !written(), "clock tree %u: %u of %u rates are right, and nothing is written", t + 1, n, i);
	}
}

/* Every number in turn: on sets one bit, off clears it, and no two share one. */
static void sweep(enum qt_res_kind kind)
{
	unsigned on = kind == QT_CLK ? UDI_X_CLK_OP_ENABLE : UDI_X_RESET_OP_DEASSERT;
	unsigned off = kind == QT_CLK ? UDI_X_CLK_OP_DISABLE : UDI_X_RESET_OP_ASSERT;
	unsigned numbers = kind == QT_CLK ? soc->clocks : soc->lines, i, found = 0, bad = 0;
	static uint32_t seen[2][0x400 / 4];

	for (i = 0x60; i < 0x400; i += 4)
		if (i <= 0x70 || (i >= 0x88 && i <= 0x94) || i == 0xcc || (i >= 0x104 && i <= 0x11c && soc->reads_zero) ||
		    (i == 0x14c && soc->reads_zero) || (i >= 0x2c0 && i <= 0x2d8 && !soc->reads_zero))
			set(i, 0);
	for (i = 0; i < numbers; i++) {
		struct qt_res_answer a, b;
		uint32_t bit;
		unsigned reg;

		take(kind, 0, i);
		forget();
		a = ask(kind, 0, on, 5, 0);
		if (!written()) {		/* always on, or refused */
			b = ask(kind, 0, off, 5, 0);
			bad += b.status != a.status || written() || (kind == QT_RESET && a.status == UDI_OK);
			leave(kind, 0);
			continue;
		}
		reg = writes[0].off;
		bit = writes[0].value;
		b = ask(kind, 0, off, 5, 0);
		if (a.status == UDI_OK && b.status == UDI_OK && written() == 2 && bit && !(bit & (bit - 1)) &&
		    !(seen[kind][reg / 4] & bit) && writes[1].off == reg && !writes[1].value &&
		    /* running, or out of reset; the A10's bits are not to be read */
		    (soc->reads_zero || (a.state == (kind == QT_CLK) && b.state != a.state)))
			found++;
		else {
			bad++;
			qt_log("number %u: status %u and %u, %u writes, 0x%x to 0x%x", i, a.status, b.status, n_writes, bit, reg);
		}
		seen[kind][reg / 4] |= bit;
		leave(kind, 0);
	}
	i = kind == QT_CLK ? soc->n_gates : soc->n_resets;
	qt_check(found == i && !bad, "of %u %s, %u switch a bit of their own, %u expected", numbers,
		 kind == QT_CLK ? "clocks" : "resets", found, i);
}

/* Known bits, by the manual, between others that must stay. */
static void known(enum qt_res_kind kind)
{
	const struct bit *b = kind == QT_CLK ? soc->gates : soc->resets;
	unsigned on = kind == QT_CLK ? UDI_X_CLK_OP_ENABLE : UDI_X_RESET_OP_DEASSERT;
	unsigned off = kind == QT_CLK ? UDI_X_CLK_OP_DISABLE : UDI_X_RESET_OP_ASSERT;
	unsigned i, n = 0;

	for (i = 0; i < 12 && b[i].number != END; i++) {
		uint32_t bit = 1u << b[i].bit, rest = 0x5a5aa5a5 & ~bit;
		bool ok;

		take(kind, 0, b[i].number + qt_fault("other-number"));
		pretend(b[i].off, rest);
		forget();
		ask(kind, 0, on, 5, 0);
		ok = written() == 1 && writes[0].off == b[i].off && writes[0].value == (rest | bit);
		pretend(b[i].off, rest | bit);
		forget();
		ask(kind, 0, off, 5, 0);
		ok = ok && written() == 1 && writes[0].off == b[i].off && writes[0].value == rest;
		pretend(b[i].off, 0);
		if (!ok)
			qt_log("number %u: %u writes, 0x%x to 0x%x", b[i].number, n_writes, writes[0].value, writes[0].off);
		n += ok;
		leave(kind, 0);
	}
	qt_check(n == i, "%u of %u %s have the bit of the manual, and the others stay", n, i, kind == QT_CLK ? "gates" : "resets");
}

/* Two consumers hold the same bit. */
static void shared(enum qt_res_kind kind)
{
	const struct bit *b = kind == QT_CLK ? &soc->gates[1] : &soc->resets[0];
	unsigned on = kind == QT_CLK ? UDI_X_CLK_OP_ENABLE : UDI_X_RESET_OP_DEASSERT;
	unsigned off = kind == QT_CLK ? UDI_X_CLK_OP_DISABLE : UDI_X_RESET_OP_ASSERT;
	uint32_t bit = 1u << b->bit;
	bool ok;

	pretend(b->off, 0);
	take(kind, 0, b->number);
	take(kind, 3, b->number);
	ask(kind, 0, on, 5, 0);
	ask(kind, 0, on, 5, 0);
	ask(kind, 3, on, 5, 0);
	ok = get(b->off) == bit;
	forget();
	ask(kind, 0, off, 5, 0);
	ask(kind, 0, off, 5, 0);
	ok = ok && !written();
	ask(kind, 3, off, 5, 0);
	qt_check(ok && written() == 1 && !get(b->off), "a %s stays on until its last holder lets go", kind == QT_CLK ? "clock" : "reset line");
	ask(kind, 0, on, 5, 0);
	leave(kind, 3);
	ok = get(b->off) == bit;
	leave(kind, 0);
	qt_check(ok && !get(b->off), "a holder that detaches lets go");
}

static void refusals(void)
{
	struct qt_res_spec ok = { 5, 1, soc->sd0 }, bad, many[9];
	unsigned i, n = 0;

	for (i = 0; i < 9; i++)
		many[i] = (struct qt_res_spec){ i, 1, soc->sd0 };
	forget();
	qt_check(clk(1, UDI_X_CLK_OP_GET_RATE, 0).status == UDI_STAT_NOT_UNDERSTOOD &&
		 ask(QT_RESET, 1, UDI_X_RESET_OP_STATUS, 5, 0).status == UDI_STAT_NOT_UNDERSTOOD,
		 "no request without a grant");
	bad = ok; bad.cells = 2;
	n += attach(QT_CLK, 1, &bad, 1) == UDI_STAT_NOT_UNDERSTOOD;
	bad = ok; bad.index = 255;
	n += attach(QT_CLK, 1, &bad, 1) == UDI_STAT_NOT_UNDERSTOOD;
	bad = ok; bad.number = soc->clocks;
	n += attach(QT_CLK, 1, &bad, 1) == UDI_STAT_NOT_UNDERSTOOD;
	bad.number = soc->sd0 + 256;
	n += attach(QT_CLK, 1, &bad, 1) == UDI_STAT_NOT_UNDERSTOOD;
	bad.number = soc->lines;
	n += attach(QT_RESET, 1, &bad, 1) == UDI_STAT_NOT_UNDERSTOOD;
	n += attach(QT_CLK, 1, many, 9) == UDI_STAT_NOT_UNDERSTOOD;
	many[7].index = 3;	/* twice */
	n += attach(QT_CLK, 1, many, 8) == UDI_STAT_NOT_UNDERSTOOD;
	take(QT_CLK, 1, soc->sd0);
	n += attach(QT_CLK, 1, &ok, 1) == UDI_STAT_INVALID_STATE;
	qt_check(n == 8, "%u of 8 bad grants are refused", n);
	n = ask(QT_CLK, 1, UDI_X_CLK_OP_ENABLE, 4, 0).status == UDI_STAT_NOT_UNDERSTOOD;
	n += clk(1, 9, 0).status == UDI_STAT_NOT_SUPPORTED;
	n += clk(1, UDI_X_CLK_OP_SET_PHASE, 90).status == UDI_STAT_NOT_SUPPORTED;
	leave(QT_CLK, 1);
	take(QT_CLK, 1, soc->pll);
	n += clk(1, UDI_X_CLK_OP_ENABLE, 0).status == UDI_STAT_NOT_SUPPORTED;
	leave(QT_CLK, 1);
	take(QT_CLK, 1, soc->gates[0].number);
	n += clk(1, UDI_X_CLK_OP_SET_RATE, 50 * MHZ).status == UDI_STAT_NOT_SUPPORTED;
	leave(QT_CLK, 1);
	for (i = 0; i < 4; i++) {
		take(QT_CLK, 1, soc->no_clocks[i]);
		n += clk(1, UDI_X_CLK_OP_ENABLE, 0).status == UDI_STAT_NOT_SUPPORTED;
		leave(QT_CLK, 1);
		take(QT_RESET, 1, soc->no_resets[i]);
		n += ask(QT_RESET, 1, UDI_X_RESET_OP_ASSERT, 5, 0).status == UDI_STAT_NOT_SUPPORTED;
		leave(QT_RESET, 1);
	}
	qt_check(n == 13 && !written(), "%u of 13 bad requests are refused, and nothing is written", n);
}

static void rate_of_sd(void)
{
	static const uint32_t keep = 0x80300700;	/* the gate and the phases */
	const uint32_t sd = keep | soc->sd_50mhz;
	struct qt_res_answer a;
	uint64_t start;
	bool ok;

	take(QT_CLK, 0, soc->sd0);
	take(QT_CLK, 1, soc->sd0);
	set(PLL6, soc->pll_off);
	pretend(SD0, keep);
	forget();
	a = clk(0, UDI_X_CLK_OP_ROUND_RATE, 52 * MHZ);
	qt_check(a.status == UDI_OK && a.rate == 50 * MHZ && !written(), "52 MHz would give %u Hz", a.rate);

	start = qt_now();
	a = clk(0, UDI_X_CLK_OP_SET_RATE, 52 * MHZ);
	qt_check(a.status == UDI_OK && written() == 2 && writes[0].off == PLL6 && writes[0].value == (ON | soc->pll_off) &&
		 writes[1].off == SD0 && writes[1].value == sd,
		 "SET_RATE turns the PLL on, then sets the clock to 0x%x", get(SD0));
	if (!soc->lock)
		qt_check(qt_now() - start >= MHZ, "a PLL without a lock bit gets %u us", (unsigned)((qt_now() - start) / 1000));
	pretend(SD0, sd);
	a = clk(0, UDI_X_CLK_OP_GET_RATE, 0);
	qt_check(a.status == UDI_OK && a.state && a.rate == 50 * MHZ, "then it runs at %u Hz", a.rate);

	forget();
	a = clk(0, UDI_X_CLK_OP_SET_RATE, 400000);
	qt_check(a.status == UDI_OK && written() == 1 && writes[0].off == SD0 && writes[0].value == (keep | 0x0002000e),
		 "400 kHz comes from the crystal, by 4 and by 15");
	pretend(SD0, sd);
	forget();
	qt_check(clk(0, UDI_X_CLK_OP_SET_RATE, 100000).status == UDI_STAT_RESOURCE_UNAVAIL, "100 kHz is refused");
	clk(1, UDI_X_CLK_OP_ENABLE, 0);
	forget();
	qt_check(clk(0, UDI_X_CLK_OP_SET_RATE, 25 * MHZ).status == UDI_STAT_INVALID_STATE && !written(),
		 "the rate stays while another consumer holds the clock");
	clk(1, UDI_X_CLK_OP_DISABLE, 0);

	if (soc->lock) {
		set(PLL6, soc->pll_off);
		set(SD0, keep);
		forget();
		qt_inject("ccu", 0, PLL6, ON | soc->pll_off, 1000);	/* on, but the lock bit stays 0 */
		start = qt_now();
		a = clk(0, UDI_X_CLK_OP_SET_RATE, 50 * MHZ);
		ok = a.status == UDI_STAT_HW_PROBLEM;
		qt_inject("ccu", 0, PLL6, 0, 0);
		qt_check(ok && get(SD0) == keep, "a PLL that does not lock: failed after %u ms, the clock is as it was",
			 (unsigned)((qt_now() - start) / MHZ));
		set(PLL6, soc->pll_off);
		qt_inject("ccu", 0, PLL6, ON | soc->pll_off, 6);
		a = clk(0, UDI_X_CLK_OP_SET_RATE, 50 * MHZ);
		qt_check(a.status == UDI_OK && !qt_injections_left() && a.rate == 50 * MHZ && get(SD0) == sd,
			 "a PLL that locks late: %u Hz", a.rate);
	}
	pretend(SD0, 0);
	leave(QT_CLK, 0);
	leave(QT_CLK, 1);
}

/* Unbind while every consumer holds something and waits for an answer. */
static void unbind(void)
{
	unsigned i, off;
	bool ok;

	set(PLL6, soc->pll_off);
	pretend(SD0, 0);
	take(QT_CLK, 0, soc->sd0);
	for (i = 1; i < QT_RES_SLOTS; i++)
		take(QT_CLK, i, soc->gates[i].number);
	for (i = 0; i < QT_RES_SLOTS; i++) {
		take(QT_RESET, i, soc->resets[i].number);
		if (i)
			clk(i, UDI_X_CLK_OP_ENABLE, 0);
		ask(QT_RESET, i, UDI_X_RESET_OP_DEASSERT, 5, 0);
	}
	clk(0, UDI_X_CLK_OP_ENABLE, 0);
	forget();
	/* This one waits for the PLL. */
	if (soc->lock)
		qt_inject("ccu", 0, PLL6, ON | soc->pll_off, 6);
	qt_res_start(QT_CLK, 0, UDI_X_CLK_OP_SET_RATE, 5, 50 * MHZ);
	for (i = 0; i < QT_RES_SLOTS; i++) {
		if (i)
			qt_res_start(QT_CLK, i, UDI_X_CLK_OP_GET_RATE, 5, 0);
		qt_res_start(QT_RESET, i, UDI_X_RESET_OP_DEASSERT, 5, 0);
	}
	while (qt_poll())	/* let them reach the driver, without time */
		;
	qt_check(written() == 1 && writes[0].off == PLL6, "a clock waits for its PLL, and 7 requests wait behind it");
	qt_unbind("h3ccu");
	ok = !(get(SD0) & ON) && writes[1].off == SD0 && (writes[1].value & 0x0fffffff) == soc->sd_50mhz;
	for (i = 0; i < QT_RES_SLOTS; i++) {
		off = soc->gates[i].off;
		ok = ok && !(get(off) & 1u << soc->gates[i].bit) && !(get(soc->resets[i].off) & 1u << soc->resets[i].bit);
	}
	qt_check(ok, "unbind answers what is out and lets go of all that is held");
	qt_rescan();
	qt_check(QT_WAIT(qt_bound("h3ccu") == 1 && qt_res_bound(QT_RESET, 3), 1000), "it binds again");
	take(QT_CLK, 0, soc->pll);
	qt_check(clk(0, UDI_X_CLK_OP_GET_RATE, 0).rate == 600 * MHZ, "and answers");
}

static void run(void)
{
	unsigned i, n = 0;

	for (soc = socs; soc->board != qt_case->board; soc++)
		;
	for (i = 0; i < QT_RES_SLOTS; i++)
		n += (unsigned)(qt_res_bound(QT_CLK, i) + qt_res_bound(QT_RESET, i));
	if (!qt_check(qt_bound("h3ccu") == 1 && n == 2 * QT_RES_SLOTS && !written(),
		      "the driver and %u consumers are bound, and nothing is written", n))
		return;
	rates();
	sweep(QT_CLK);
	sweep(QT_RESET);
	known(QT_CLK);
	known(QT_RESET);
	shared(QT_CLK);
	shared(QT_RESET);
	refusals();
	rate_of_sd();
	unbind();
	trace();
	qt_check(!others, "no complaint of the model");
}

/* Writes appear in the log for guest errors. run() looks for real ones. */
#define CASE(case_name, on, device) { .name = case_name, .board = &on, .devices = QT_DEVICES(&device), .run = run, \
				      .args = QT_LIST("-trace", "memory_region_ops_write"), \
				      .guest_errors = "they are the trace of writes" }
const struct qt_case qt_cases[] = {
	CASE("h3", orangepi_pc, h3_ccu),
	CASE("r40", bpim2u, r40_ccu),
	CASE("a10", cubieboard, a10_ccm),
	{0}
};
