/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_sifive_prci on sifive_u and sifive_e. QEMU's clocks do not follow these
 * registers. So the test sets them past the driver, works out the rates by hand,
 * and sees each write of the driver in QEMU's trace. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <udi.h>
#define UDI_X_CLK_VERSION 0x091
#define UDI_X_RESET_VERSION 0x091
#include <udi_x_clk.h>
#include <udi_x_reset.h>
#include "sifive.h"
#include "qt_clk.h"

#define MHZ	1000000u
#define LOCK	0x80000000u

/* The FU540's */
#define COREPLL	0x04
#define DDRPLL	0x0c
#define DDRPLL1	0x10
#define GEMPLL	0x1c
#define GEMPLL1	0x20
#define CORESEL	0x24
#define RESET	0x28
#define MUX	0x2c
#define CKE	0x81000000u
#define PLL(r, f, q) ((r) | (f) << 6 | (q) << 15)
/* The manual's setting for 125 MHz, and the filter for 33 MHz */
#define PLL_125	(PLL(0, 59, 5) | 4 << 18 | 1 << 25)
/* The FE310's */
#define ROSC	0x00
#define XOSC	0x04
#define EPLL	0x08
#define OUTDIV	0x0c
#define ON	0x40000000u

struct change { unsigned reg; uint32_t value; };
static struct change writes[32];		/* since the last call of forget() */
static unsigned n_writes, others;
static long position;

/* Read on in QEMU's trace. */
static unsigned written(void)
{
	char line[256];
	const char *addr, *value;
	uint64_t a;
	FILE *f;

	qt_qemu_finish();
	f = fopen(qt_path("guest-errors.log"), "r");
	if (!f || fseek(f, position, SEEK_SET))
		qt_fatal("QEMU's log cannot be read");
	while (fgets(line, sizeof line, f)) {
		addr = strstr(line, " addr 0x");
		value = strstr(line, " value 0x");
		if (strncmp(line, "memory_region_ops_write ", 24) || !addr || !value) {
			others++;
			qt_log("QEMU: %s", line);
			continue;
		}
		a = strtoull(addr + 6, NULL, 16);
		if (a < DEVICE->regs[0].base || a >= DEVICE->regs[0].base + 0x30)
			continue;
		if (n_writes < 32)
			writes[n_writes] = (struct change){ (unsigned)(a - DEVICE->regs[0].base),
							    (uint32_t)strtoul(value + 7, NULL, 16) };
		n_writes++;
	}
	position = ftell(f);
	fclose(f);
	return n_writes;
}

static void forget(void) { written(); n_writes = 0; }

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

/* A grant of all there is. The consumer's index is 10 more than the number. */
static void take_all(enum qt_res_kind kind, unsigned slot)
{
	static const struct qt_res_spec clocks[] = { { 10, 1, 0 }, { 11, 1, 1 }, { 12, 1, 2 }, { 13, 1, 3 } };
	static const struct qt_res_spec resets[] = { { 10, 1, 0 }, { 11, 1, 1 }, { 12, 1, 2 }, { 13, 1, 3 }, { 15, 1, 5 } };

	if (attach(kind, slot, kind == QT_CLK ? clocks : resets, kind == QT_CLK ? 4 : 5) != UDI_OK)
		qt_fatal("the grant is not accepted");
}

static struct qt_res_answer ask(enum qt_res_kind kind, unsigned slot, unsigned op, unsigned number, unsigned hz)
{
	if (qt_res_start(kind, slot, op, 10 + number, hz))
		qt_fatal("slot %u is not bound", slot);
	return finish(kind, slot);
}
static struct qt_res_answer clk(unsigned slot, unsigned op, unsigned number, unsigned hz) { return ask(QT_CLK, slot, op, number, hz); }
static struct qt_res_answer reset(unsigned slot, unsigned op, unsigned number) { return ask(QT_RESET, slot, op, number, 0); }

struct tree { struct change regs[6]; unsigned rate[4], on[4]; };

static void rates(const struct tree *t, unsigned trees)
{
	unsigned i, k, n;

	for (k = 0; k < trees; k++, t++) {
		for (i = 0; i < 6 && (!i || t->regs[i].reg || t->regs[i].value); i++)
			POKE(t->regs[i].reg, t->regs[i].value ^ (qt_fault("other-pll") ? 0x40 : 0));
		forget();
		for (i = n = 0; i < 4; i++) {
			struct qt_res_answer a = clk(0, UDI_X_CLK_OP_GET_RATE, i, 0);

			if (a.status == UDI_OK && a.rate == t->rate[i] && a.state == t->on[i])
				n++;
			else
				qt_log("clock %u: status %u, %u Hz, %s", i, a.status, a.rate, a.state ? "on" : "off");
		}
		qt_check(n == 4 && !written(), "clock tree %u: %u of 4 clocks are right", k + 1, n);
	}
}

/* The highest rate up to hz that the manual's limits allow, by trying all. */
static unsigned best(unsigned hz)
{
	unsigned r, f, q, most = 0;

	for (r = 0; r < 3; r++)
		for (f = 0; f < 512; f++)
			for (q = 1; q <= 6; q++) {
				uint64_t vco = (uint64_t)FU540_HFCLK * 2 * (f + 1) / (r + 1), hz_out = vco >> q;

				if (vco >= 2400000000ull && vco <= 4800000000ull && hz_out <= hz && hz_out > most)
					most = (unsigned)hz_out;
			}
	return most;
}

static void set_rates(void)
{
	static const unsigned want[] = { 125 * MHZ, 124999998, 38 * MHZ, 60 * MHZ, 100 * MHZ, 133 * MHZ, 156250000, 250 * MHZ,
					 777777777, 1200 * MHZ, 2400 * MHZ, 4000000000u };
	struct qt_res_answer a, b;
	unsigned i, n;
	uint64_t start;

	POKE(GEMPLL1, 0);
	POKE(GEMPLL, PLL(1, 31, 3));
	forget();
	a = clk(0, UDI_X_CLK_OP_ROUND_RATE, 2, 125 * MHZ);
	qt_check(a.status == UDI_OK && a.rate == 124999998 && !written(), "125 MHz would give %u Hz", a.rate);
	a = clk(0, UDI_X_CLK_OP_SET_RATE, 2, 125 * MHZ);
	qt_check(a.status == UDI_OK && a.rate == 124999998 && !a.state && written() == 1 && writes[0].reg == GEMPLL &&
		 (writes[0].value & ~LOCK) == PLL_125, "SET_RATE writes the manual's example: %x", REG(GEMPLL));
	forget();
	clk(0, UDI_X_CLK_OP_SET_RATE, 2, 125 * MHZ);
	qt_check(!written(), "a rate that is set already changes nothing");
	clk(0, UDI_X_CLK_OP_ENABLE, 2, 0);
	forget();
	start = qt_now();
	a = clk(0, UDI_X_CLK_OP_SET_RATE, 2, 250 * MHZ);
	qt_check(a.status == UDI_OK && a.state && written() == 3 && writes[0].reg == GEMPLL1 && !writes[0].value &&
		 writes[1].reg == GEMPLL && writes[2].reg == GEMPLL1 && writes[2].value == CKE && qt_now() - start >= 70000,
		 "a running clock is stopped until its PLL has locked");
	for (i = n = 0; i < sizeof want / sizeof *want; i++) {
		a = clk(0, UDI_X_CLK_OP_ROUND_RATE, 2, want[i]);
		b = clk(0, UDI_X_CLK_OP_SET_RATE, 2, want[i]);
		if (a.status == UDI_OK && b.status == UDI_OK && a.rate == b.rate && b.rate == best(want[i]) &&
		    clk(0, UDI_X_CLK_OP_GET_RATE, 2, 0).rate == b.rate)
			n++;
		else
			qt_log("%u Hz: %u and %u instead of %u", want[i], a.rate, b.rate, best(want[i]));
	}
	qt_check(n == i, "%u of %u rates are the best there are", n, i);
	forget();
	qt_check(clk(0, UDI_X_CLK_OP_SET_RATE, 2, 37 * MHZ).status == UDI_STAT_RESOURCE_UNAVAIL && !written(), "37 MHz is refused");
	clk(1, UDI_X_CLK_OP_ENABLE, 2, 0);
	qt_check(clk(0, UDI_X_CLK_OP_SET_RATE, 2, 125 * MHZ).status == UDI_STAT_INVALID_STATE && !written(),
		 "the rate stays while another consumer holds the clock");
	clk(1, UDI_X_CLK_OP_DISABLE, 2, 0);

	qt_inject(DEVICE->name, 0, GEMPLL, PLL_125, 5);
	a = clk(0, UDI_X_CLK_OP_SET_RATE, 2, 125 * MHZ);
	qt_check(a.status == UDI_OK && !qt_injections_left() && a.state, "a PLL that locks late");
	qt_inject(DEVICE->name, 0, GEMPLL, PLL(0, 71, 4) | 4 << 18 | 1 << 25, 1000);
	a = clk(0, UDI_X_CLK_OP_SET_RATE, 2, 300 * MHZ);
	qt_inject(DEVICE->name, 0, GEMPLL, 0, 0);
	qt_check(a.status == UDI_STAT_HW_PROBLEM && !REG(GEMPLL1), "a PLL that does not lock: the clock stays off");
	/* The consumer still holds it. By now the model's PLL has locked. */
	a = clk(0, UDI_X_CLK_OP_SET_RATE, 2, 300 * MHZ);
	qt_check(a.status == UDI_OK && a.state && REG(GEMPLL1) == CKE, "the same rate once more turns it on again");
	POKE(GEMPLL1, 0);
	a = clk(0, UDI_X_CLK_OP_SET_RATE, 2, 125 * MHZ);
	qt_check(a.status == UDI_OK && a.state && REG(GEMPLL1) == CKE, "so does another rate");
	POKE(GEMPLL1, 0);
	qt_inject(DEVICE->name, 0, GEMPLL, PLL_125, 1);
	a = clk(0, UDI_X_CLK_OP_ENABLE, 2, 0);
	qt_check(a.status == UDI_STAT_HW_PROBLEM && !qt_injections_left() && !REG(GEMPLL1),
		 "ENABLE fails while the PLL is not locked");
	a = clk(0, UDI_X_CLK_OP_ENABLE, 2, 0);
	qt_check(a.status == UDI_OK && a.state && REG(GEMPLL1) == CKE, "and works when it is");
	clk(0, UDI_X_CLK_OP_DISABLE, 2, 0);
}

/* One bit that two consumers hold. The rest of its register must stay. */
static void holds(enum qt_res_kind kind, unsigned number, unsigned offset, uint32_t bits, uint32_t rest)
{
	unsigned on = kind == QT_CLK ? UDI_X_CLK_OP_ENABLE : UDI_X_RESET_OP_DEASSERT;
	unsigned off = kind == QT_CLK ? UDI_X_CLK_OP_DISABLE : UDI_X_RESET_OP_ASSERT;
	struct qt_res_answer a, b;
	bool ok;

	number += qt_fault("other-number") ? 1 : 0;
	POKE(offset, rest);
	a = ask(kind, 0, on, number, 0);
	ok = a.status == UDI_OK && a.state == (kind == QT_CLK) && (REG(offset) & ~LOCK) == ((rest | bits) & ~LOCK);
	forget();
	ask(kind, 0, on, number, 0);
	ask(kind, 1, on, number, 0);
	ask(kind, 0, off, number, 0);
	a = ask(kind, 0, off, number, 0);
	qt_check(ok && !written() && a.state == (kind == QT_CLK), "%s %u is on until its last holder lets go",
		 kind == QT_CLK ? "clock" : "reset line", number);
	b = ask(kind, 1, off, number, 0);
	qt_check(b.status == UDI_OK && b.state != a.state && written() == 1 && (REG(offset) & ~LOCK) == (rest & ~LOCK),
		 "then it is off, and other bits stay");
	ask(kind, 1, on, number, 0);
	qt_res_detach(kind, 1);
	finish(kind, 1);
	qt_check((REG(offset) & ~LOCK) == (rest & ~LOCK), "a holder that detaches lets go");
	take_all(kind, 1);
}

static void bad_grants(enum qt_res_kind kind, const unsigned *numbers, unsigned n_numbers)
{
	struct qt_res_spec bad[9];
	unsigned i, n = 0;

	for (i = 0; i < 9; i++)
		bad[i] = (struct qt_res_spec){ i, 1, 2 };
	n += ask(kind, 3, UDI_X_CLK_OP_ENABLE, 0, 0).status == UDI_STAT_NOT_UNDERSTOOD;
	n += attach(kind, 3, bad, 9) == UDI_STAT_NOT_UNDERSTOOD;
	bad[5].index = 1;
	n += attach(kind, 3, bad, 8) == UDI_STAT_NOT_UNDERSTOOD;
	bad[0].index = 255;
	n += attach(kind, 3, bad, 1) == UDI_STAT_NOT_UNDERSTOOD;
	bad[1].cells = 2;
	n += attach(kind, 3, bad + 1, 1) == UDI_STAT_NOT_UNDERSTOOD;
	for (i = 0; i < n_numbers; i++) {
		bad[2].number = numbers[i];
		n += attach(kind, 3, bad + 2, 1) == UDI_STAT_NOT_UNDERSTOOD;
	}
	take_all(kind, 3);
	n += attach(kind, 3, bad + 3, 1) == UDI_STAT_INVALID_STATE;
	n += ask(kind, 3, UDI_X_CLK_OP_ENABLE, 4, 0).status == UDI_STAT_NOT_UNDERSTOOD;
	n += ask(kind, 3, 3 + 6 * (kind == QT_CLK), 0, 0).status == UDI_STAT_NOT_SUPPORTED;
	qt_check(n == 8 + n_numbers, "%u of %u wrong grants and requests are refused", n, 8 + n_numbers);
}

static bool begin(bool resets)
{
	unsigned i, n = 0;

	for (i = 0; i < QT_RES_SLOTS; i++)
		n += (unsigned)(qt_res_bound(QT_CLK, i) + qt_res_bound(QT_RESET, i));
	if (!qt_check(qt_bound("sfprci") == 1 && n == (resets ? 8 : 4) && !written(),
		      "the driver and %u consumers are bound, and nothing is written", n))
		return false;
	for (i = 0; i < 2; i++) {
		take_all(QT_CLK, i);
		if (resets)
			take_all(QT_RESET, i);
	}
	return true;
}

void prci_u(void)
{
	static const struct tree trees[] = {
		/* after a reset: the crystal, and 33.3 MHz / 2 * 64 / 8 */
		{ .regs = { { CORESEL, 1 } }, .rate = { 33333333, 133333332, 133333332, 16666666 }, .on = { 1, 0, 0, 1 } },
		/* the manual's examples, and the memory at 933 MHz */
		{ .regs = { { CORESEL, 0 }, { COREPLL, PLL(0, 59, 2) }, { DDRPLL, PLL(0, 55, 2) }, { GEMPLL, PLL(0, 59, 5) },
			    { DDRPLL1, 0x01000000 }, { GEMPLL1, 0x80000000 } },
		  .rate = { 999999990, 933333324, 124999998, 499999995 }, .on = { 1, 1, 1, 1 } },
		/* tlclk not divided, and a PLL that is bypassed */
		{ .regs = { { CORESEL, 0 }, { COREPLL, PLL(2, 143, 3) }, { MUX, 2 }, { GEMPLL, 1 << 24 | PLL(0, 59, 5) }, { DDRPLL1, 0 } },
		  .rate = { 399999996, 933333324, 33333333, 399999996 }, .on = { 1, 0, 1, 1 } },
	};
	static const unsigned no_clocks[] = { 4, 256, 0xffffffff }, no_resets[] = { 4, 6, 261 };
	unsigned i, n = 0;

	if (!begin(true))
		return;
	rates(trees, 3);
	holds(QT_CLK, 2, GEMPLL1, CKE, 0x00123456);
	holds(QT_RESET, 5, RESET, 0x20, 0x0f);
	set_rates();
	POKE(RESET, 0x0b);
	forget();
	for (i = 0; i < 4; i++) {
		n += reset(0, UDI_X_RESET_OP_STATUS, i).state == (i == 2);
		n += reset(0, UDI_X_RESET_OP_DEASSERT, i).status == UDI_STAT_NOT_SUPPORTED;
		n += reset(0, UDI_X_RESET_OP_ASSERT, i).status == UDI_STAT_NOT_SUPPORTED;
		n += i == 2 || clk(0, UDI_X_CLK_OP_SET_RATE, i, 100 * MHZ).status == UDI_STAT_NOT_SUPPORTED;
	}
	n += clk(0, UDI_X_CLK_OP_DISABLE, 0, 0).status == UDI_OK;
	n += clk(0, UDI_X_CLK_OP_DISABLE, 1, 0).status == UDI_STAT_NOT_SUPPORTED;
	qt_check(n == 18 && !written(), "%u of 18: the clocks and resets of the CPU and the memory are left alone", n);
	bad_grants(QT_CLK, no_clocks, 3);
	bad_grants(QT_RESET, no_resets, 3);
	qt_inject(DEVICE->name, 0, RESET, 0, 1000);
	n = reset(0, UDI_X_RESET_OP_DEASSERT, 5).status;
	qt_inject(DEVICE->name, 0, RESET, 0, 0);
	qt_check(n == UDI_STAT_HW_PROBLEM, "a reset register that does not change is noticed");

	/* Unbind while all hold something and one waits for its PLL. */
	POKE(RESET, 0x0f);
	POKE(GEMPLL1, 0);
	take_all(QT_CLK, 2);
	take_all(QT_RESET, 2);
	for (i = 0; i < QT_RES_SLOTS; i++)
		reset(i, UDI_X_RESET_OP_DEASSERT, 5);
	clk(0, UDI_X_CLK_OP_ENABLE, 2, 0);
	qt_check(REG(RESET) == 0x2f && REG(GEMPLL1) == CKE, "the clock runs and the reset is off");
	forget();
	qt_inject(DEVICE->name, 0, GEMPLL, PLL_125, 6);
	qt_res_start(QT_CLK, 0, UDI_X_CLK_OP_SET_RATE, 12, 125 * MHZ);
	for (i = 0; i < QT_RES_SLOTS; i++) {
		if (i)
			qt_res_start(QT_CLK, i, UDI_X_CLK_OP_ENABLE, 12, 0);
		qt_res_start(QT_RESET, i, UDI_X_RESET_OP_STATUS, 15, 0);
	}
	while (qt_poll())
		;
	qt_check(written() == 2 && writes[1].reg == GEMPLL, "a clock waits for its PLL, and 7 requests wait behind it");
	qt_unbind("sfprci");
	qt_check(REG(RESET) == 0x0f && !REG(GEMPLL1) && (REG(GEMPLL) & ~LOCK) == PLL_125,
		 "unbind finishes them and lets go of all that is held");
	qt_inject(DEVICE->name, 0, 0, 0xffffffff, 1);
	qt_rescan();
	qt_check(!qt_bound("sfprci"), "registers that read as ones are refused");
	qt_rescan();
	qt_check(QT_WAIT(qt_bound("sfprci") == 1 && qt_res_bound(QT_RESET, 3), 1000), "without that it binds again");
	written();
	qt_check(!others, "no complaint of the model");
}

void prci_e(void)
{
	static const struct tree trees[] = {
		/* after a reset of the model */
		{ .regs = { { ROSC, ON } }, .rate = { 72 * MHZ, 16 * MHZ, 72 * MHZ, 16 * MHZ }, .on = { 1, 1, 1, 1 } },
		/* after a reset of the chip */
		{ .regs = { { ROSC, ON | 4 }, { XOSC, 0 } }, .rate = { 14400000, 16 * MHZ, 14400000, 16 * MHZ }, .on = { 1, 0, 1, 1 } },
		/* 16 MHz / 2 * 64 / 2 */
		{ .regs = { { XOSC, ON }, { EPLL, 0x305f1 }, { OUTDIV, 0x100 } },
		  .rate = { 256 * MHZ, 16 * MHZ, 14400000, 256 * MHZ }, .on = { 1, 1, 1, 1 } },
		/* / 4 on top */
		{ .regs = { { EPLL, 0x305f1 }, { OUTDIV, 1 } }, .rate = { 64 * MHZ, 16 * MHZ, 14400000, 64 * MHZ }, .on = { 1, 1, 1, 1 } },
		/* 14.4 MHz / 2 * 64 / 2 / 4, not used */
		{ .regs = { { EPLL, 0x005f1 } }, .rate = { 14400000, 16 * MHZ, 14400000, 57600000 }, .on = { 1, 1, 1, 1 } },
		/* bypassed, and / 2 */
		{ .regs = { { EPLL, 0x70000 }, { OUTDIV, 0 } }, .rate = { 8 * MHZ, 16 * MHZ, 14400000, 8 * MHZ }, .on = { 1, 1, 1, 1 } },
		/* no such divider */
		{ .regs = { { EPLL, 0x201f1 } }, .rate = { 14400000, 16 * MHZ, 14400000, 0 }, .on = { 1, 1, 1, 1 } },
	};
	static const unsigned no_clocks[] = { 4, 257 };
	struct qt_res_answer a;
	unsigned n = 0;

	if (!begin(false))
		return;
	rates(trees, 7);
	POKE(EPLL, 0);
	holds(QT_CLK, 1, XOSC, ON, 0x55);
	POKE(EPLL, 0x305f1);
	holds(QT_CLK, 2, ROSC, ON, 0x100004);

	/* The CPU's oscillator stays, whichever it is. */
	clk(0, UDI_X_CLK_OP_ENABLE, 1, 0);
	forget();
	a = clk(0, UDI_X_CLK_OP_DISABLE, 1, 0);
	qt_check(a.status == UDI_OK && a.state && !written(), "the crystal stays on while the CPU's PLL needs it");
	POKE(EPLL, 0x205f1);
	clk(0, UDI_X_CLK_OP_ENABLE, 2, 0);
	forget();
	a = clk(0, UDI_X_CLK_OP_DISABLE, 2, 0);
	qt_check(a.status == UDI_OK && a.state && !written(), "so does the ring oscillator when it clocks the CPU");

	POKE(XOSC, 0);
	qt_inject(DEVICE->name, 0, XOSC, ON, 4);
	a = clk(0, UDI_X_CLK_OP_ENABLE, 1, 0);
	qt_check(a.status == UDI_OK && a.state && !qt_injections_left(), "a crystal that starts slowly");
	clk(0, UDI_X_CLK_OP_DISABLE, 1, 0);
	qt_inject(DEVICE->name, 0, XOSC, ON, 14);
	a = clk(0, UDI_X_CLK_OP_ENABLE, 1, 0);
	qt_inject(DEVICE->name, 0, XOSC, 0, 0);
	qt_check(a.status == UDI_STAT_HW_PROBLEM && !(REG(XOSC) & ON), "one that does not start is turned off again");
	a = clk(0, UDI_X_CLK_OP_ENABLE, 1, 0);
	qt_check(a.status == UDI_OK && a.state && REG(XOSC) & ON, "and can be tried once more");

	n += clk(0, UDI_X_CLK_OP_ENABLE, 3, 0).status == UDI_STAT_NOT_SUPPORTED;
	n += clk(0, UDI_X_CLK_OP_SET_RATE, 0, 16 * MHZ).status == UDI_STAT_NOT_SUPPORTED;
	n += clk(0, UDI_X_CLK_OP_ROUND_RATE, 2, 16 * MHZ).status == UDI_STAT_NOT_SUPPORTED;
	n += clk(0, UDI_X_CLK_OP_GET_PHASE, 0, 0).status == UDI_STAT_NOT_SUPPORTED;
	qt_check(n == 4, "%u of 4: nobody can set a rate here", n);
	bad_grants(QT_CLK, no_clocks, 2);
	qt_unbind("sfprci");
	qt_check(!(REG(XOSC) & ON) && REG(ROSC) & ON, "unbind lets go of what is held");
	written();
	qt_check(!others, "no complaint of the model");
}

#define PRCI(name_, chip, base_, size_, hz) { .name = name_, .compatible = { "sifive," chip "-prci" }, \
	.regs = { { .base = base_, .size = size_, .widths = 4 } }, .attrs = { QT_U32("plat_clock_frequency", hz) } }
const struct qt_device prci_cut = PRCI("cut", "fu540-c000", FU540_PRCI, 0x2c, FU540_HFCLK),
	prci_slow = PRCI("slow", "fu540-c000", FU540_PRCI, 0x1000, 32768);

void prci_choice(void)
{
	qt_check(!qt_bound("sfprci"), "too few registers and a crystal of 32 kHz are refused");
}
