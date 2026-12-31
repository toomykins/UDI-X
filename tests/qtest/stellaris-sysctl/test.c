/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_stellaris_sysctl on both Stellaris boards. In QEMU the system clock follows
 * the registers, which a timer of the board shows. The gates are only bits there,
 * and the resets are not in the model: they read as 0 and ignore what is written.
 */
#include <string.h>
#include <udi.h>
#define UDI_X_CLK_VERSION 0x091
#define UDI_X_RESET_VERSION 0x091
#include <udi_x_clk.h>
#include <udi_x_reset.h>
#include "boards/stellaris.h"
#include "qt_clk.h"

#define DID0	0x000
#define SRCR	0x040
#define RCC	0x060
#define RCC2	0x070
#define RCGC	0x100
#define ONES	0xffffffffu
#define NAME	"lm3s_sysctl"
#define SYSTEM	96

static uint32_t reg(uint32_t offset) { return (uint32_t)qt_read(LM3S_SYSCTL + offset, 4, QT_LITTLE); }
static void poke(uint32_t offset, uint32_t v) { qt_write(LM3S_SYSCTL + offset, 4, QT_LITTLE, v); }

/* ---- between the driver and the device ------------------------------------------------ */

static unsigned writes;			/* by the driver */
static bool with_resets;		/* the test has them */
static uint32_t resets[3];

static void watch(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	bool is_reset = offset >= SRCR && offset < SRCR + 12;

	(void)width;
	writes += write;
	if (!with_resets || !is_reset)
		return;
	if (write)
		memcpy(&resets[(offset - SRCR) / 4], bytes, 4);
	else
		memcpy(bytes, &resets[(offset - SRCR) / 4], 4);
}

static uint32_t reset_reg(unsigned i) { return with_resets ? resets[i] : reg(SRCR + 4 * i); }

#define SYSCTL(name_, compat, size_) { .name = name_, .compatible = { compat }, \
	.regs = { { .base = LM3S_SYSCTL, .size = size_, .widths = 4, .extra = watch } } }
static const struct qt_device sysctl = SYSCTL("sysctl", "ti,lm3s-sysctl", 0x1000),
	cut = SYSCTL("cut", "ti,lm3s-sysctl", 0x108), other = SYSCTL("other", "ti,tm4c-sysctl", 0x1000);

/* ---- consumers ---------------------------------------------------------------------------- */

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

static void detach(enum qt_res_kind kind, unsigned slot)
{
	qt_res_detach(kind, slot);
	finish(kind, slot);
}

/* A grant of one thing, with the index 7 */
static unsigned take(enum qt_res_kind kind, unsigned slot, unsigned number)
{
	struct qt_res_spec spec = { 7, 1, number };

	return attach(kind, slot, &spec, 1);
}

static struct qt_res_answer ask(enum qt_res_kind kind, unsigned slot, unsigned op, unsigned index)
{
	if (qt_res_start(kind, slot, op, index, 0))
		qt_fatal("slot %u is not bound", slot);
	return finish(kind, slot);
}

static bool begin(void)
{
	unsigned i, n = 0;

	for (i = 0; i < QT_RES_SLOTS; i++)
		n += (unsigned)(qt_res_bound(QT_CLK, i) + qt_res_bound(QT_RESET, i));
	return qt_check(qt_bound(NAME) == 1 && n == 8 && !writes, "the driver and %u consumers are bound, nothing is written", n);
}

/* ---- the system clock ------------------------------------------------------------------------ */

struct tree { uint32_t rcc, rcc2; unsigned rate, pwm; bool same; };	/* same: in QEMU */

/* Timer 0 counts the system clock, once. */
static bool runs_at(unsigned hz)
{
	unsigned ticks = hz / 50;		/* 20 ms */
	uint64_t t = LM3S_TIMER(0);
	bool early, late;

	qt_write(t + 0x0c, 4, QT_LITTLE, 0);
	qt_write(t + 0x24, 4, QT_LITTLE, 1);
	qt_write(t + 0x00, 4, QT_LITTLE, 0);
	qt_write(t + 0x04, 4, QT_LITTLE, 1);
	qt_write(t + 0x28, 4, QT_LITTLE, ticks);
	qt_write(t + 0x0c, 4, QT_LITTLE, 1);
	qt_run(19900);
	early = qt_read(t + 0x1c, 4, QT_LITTLE) & 1;
	qt_run(200);
	late = qt_read(t + 0x1c, 4, QT_LITTLE) & 1;
	return !early && late;
}

static void rates(const struct tree *t, unsigned trees)
{
	const struct qt_res_spec spec[] = { { 0, 1, SYSTEM }, { 1, 1, 20 }, { 2, 1, 32 }, { 3, 1, 16 } };
	struct qt_res_answer a, pwm, uart, adc;
	unsigned i;

	if (attach(QT_CLK, 0, spec, 4) != UDI_OK)
		qt_fatal("the grant is not accepted");
	for (i = 0; i < trees; i++, t++) {
		poke(RCC, t->rcc);
		poke(RCC2, t->rcc2);
		if (qt_fault("other-divider"))
			poke(t->rcc2 ? RCC2 : RCC, (t->rcc2 ? t->rcc2 : t->rcc) ^ 0x02000000);
		a = ask(QT_CLK, 0, UDI_X_CLK_OP_GET_RATE, 0);
		pwm = ask(QT_CLK, 0, UDI_X_CLK_OP_GET_RATE, 1);
		uart = ask(QT_CLK, 0, UDI_X_CLK_OP_GET_RATE, 2);
		adc = ask(QT_CLK, 0, UDI_X_CLK_OP_GET_RATE, 3);
		qt_check(a.status == UDI_OK && a.state && a.rate == t->rate && pwm.rate == t->pwm && uart.rate == a.rate &&
			 !uart.state && !adc.rate, "RCC %08x, RCC2 %08x: %u Hz, and %u for the PWM unit", t->rcc, t->rcc2, a.rate, pwm.rate);
		if (t->same)
			qt_check(runs_at(a.rate), "which is what a timer counts");
	}
	qt_check(!writes, "nothing was written");
	detach(QT_CLK, 0);
}

/* ---- gates and resets ------------------------------------------------------------------------- */

static uint32_t bits(enum qt_res_kind kind, unsigned i) { return kind == QT_CLK ? reg(RCGC + 4 * i) : reset_reg(i); }

/* Every number: those of the units switch their own bit only, the rest is refused. */
static void every_unit(enum qt_res_kind kind, const uint32_t units[3])
{
	unsigned on = kind == QT_CLK ? UDI_X_CLK_OP_ENABLE : UDI_X_RESET_OP_DEASSERT;
	unsigned off = kind == QT_CLK ? UDI_X_CLK_OP_DISABLE : UDI_X_RESET_OP_ASSERT;
	unsigned n, i, good = 0, there = 0, refused = 0;
	uint32_t before[3], after[3], bit;
	struct qt_res_answer a, b;

	for (n = 0; n < 96; n++) {
		bit = 1u << n % 32;
		if (!(units[n / 32] & bit)) {
			refused += take(kind, 0, n) == UDI_STAT_NOT_UNDERSTOOD;
			continue;
		}
		there++;
		if (take(kind, 0, n + (qt_fault("other-number") ? 1 : 0)) != UDI_OK)
			continue;
		for (i = 0; i < 3; i++)
			before[i] = bits(kind, i);
		a = ask(kind, 0, on, 7);
		for (i = 0; i < 3; i++)
			after[i] = bits(kind, i);
		b = ask(kind, 0, off, 7);
		if (kind == QT_CLK)
			good += a.status == UDI_OK && a.state && after[n / 32] == (before[n / 32] | bit) && b.status == UDI_OK &&
				!b.state && bits(kind, n / 32) == (before[n / 32] & ~bit);
		else
			good += a.status == UDI_OK && !a.state && after[n / 32] == (before[n / 32] & ~bit) && b.status == UDI_OK &&
				b.state && bits(kind, n / 32) == (before[n / 32] | bit);
		for (i = 0; i < 3; i++)
			if (i != n / 32 && (after[i] != before[i] || bits(kind, i) != before[i]))
				good = 0;
		detach(kind, 0);
	}
	qt_check(good == there && there && refused == 96 - there, "%u of %u %s switch, %u other numbers are refused", good, there,
		 kind == QT_CLK ? "clocks" : "resets", refused);
}

/* One bit that two consumers hold */
static void holds(enum qt_res_kind kind, unsigned n)
{
	unsigned on = kind == QT_CLK ? UDI_X_CLK_OP_ENABLE : UDI_X_RESET_OP_DEASSERT;
	unsigned off = kind == QT_CLK ? UDI_X_CLK_OP_DISABLE : UDI_X_RESET_OP_ASSERT;
	bool clk = kind == QT_CLK;
	struct qt_res_answer a, b;

	take(kind, 0, n);
	take(kind, 1, n);
	a = ask(kind, 0, on, 7);
	writes = 0;
	ask(kind, 0, on, 7);
	ask(kind, 1, on, 7);
	b = ask(kind, 0, off, 7);
	qt_check(a.status == UDI_OK && a.state == clk && b.state == clk && !writes, "%s %u stays on for its other holder",
		 clk ? "clock" : "reset line", n);
	b = ask(kind, 0, off, 7);
	qt_check(b.status == UDI_OK && b.state == clk && !writes, "who does not hold it cannot let go of it");
	detach(kind, 1);
	qt_check(writes == 1 && (bits(kind, n / 32) >> n % 32 & 1) != clk, "the last one detaches: off");
	detach(kind, 0);
}

static void bad_grants(enum qt_res_kind kind)
{
	struct qt_res_spec bad[9];
	unsigned i, n = 0;

	for (i = 0; i < 9; i++)
		bad[i] = (struct qt_res_spec){ i, 1, 32 };
	n += ask(kind, 3, UDI_X_CLK_OP_ENABLE, 0).status == UDI_STAT_NOT_UNDERSTOOD;
	n += attach(kind, 3, bad, 9) == UDI_STAT_NOT_UNDERSTOOD;
	bad[5].index = 1;
	n += attach(kind, 3, bad, 8) == UDI_STAT_NOT_UNDERSTOOD;
	bad[0].index = 255;
	n += attach(kind, 3, bad, 1) == UDI_STAT_NOT_UNDERSTOOD;
	bad[1].cells = 2;
	n += attach(kind, 3, bad + 1, 1) == UDI_STAT_NOT_UNDERSTOOD;
	n += take(kind, 3, 97) == UDI_STAT_NOT_UNDERSTOOD;
	n += take(kind, 3, 256 + 32) == UDI_STAT_NOT_UNDERSTOOD;
	n += take(kind, 3, ONES) == UDI_STAT_NOT_UNDERSTOOD;
	n += take(kind, 3, SYSTEM) == (kind == QT_CLK ? UDI_OK : UDI_STAT_NOT_UNDERSTOOD);
	if (kind == QT_CLK)
		detach(kind, 3);
	take(kind, 3, 32);
	n += take(kind, 3, 33) == UDI_STAT_INVALID_STATE;
	n += ask(kind, 3, UDI_X_CLK_OP_ENABLE, 6).status == UDI_STAT_NOT_UNDERSTOOD;
	n += ask(kind, 3, kind == QT_CLK ? UDI_X_CLK_OP_SET_RATE : 3, 7).status == UDI_STAT_NOT_SUPPORTED;
	detach(kind, 3);
	qt_check(n == 12, "%u of 12 wrong grants and requests are refused, or right", n);
}

/* ---- cases ----------------------------------------------------------------------------------------- */

static void run_lm3s6965(void)
{
	static const struct tree trees[] = {
		{ 0x078e3ac0, 0, 6000000, 6000000, false },	/* QEMU after a reset: the crystal */
		{ 0x078e3ad1, 0, 12000000, 12000000, false },	/* the chip: its own oscillator */
		{ 0x01c002c0, 0, 50000000, 50000000, true },	/* the PLL: 200 MHz, divided */
		{ 0x04d202c0, 0, 20000000, 5000000, true },
		{ 0x07de02c0, 0, 12500000, 195312, true },
		{ 0x00c002c0, 0, 50000000, 50000000, false },	/* less than the least divisor */
		{ 0x01c00b80, 0, 2000000, 2000000, false },	/* a crystal of 8 MHz, divided */
		{ 0x078e3ae0, 0, 3000000, 3000000, false },
		{ 0x078e3af0, 0, 30000, 30000, false },
		{ 0x01c002c0, 0x83800000, 25000000, 25000000, true },	/* RCC2 goes before RCC */
		{ 0x01c002c0, 0x93800000, 5000000, 5000000, true },
		{ 0x018002c0, 0x80000870, 32768, 32768, false },
		{ 0x018002c0, 0x80000840, 0, 0, false },	/* no such oscillator */
		{ 0x01c002c0, 0x03800000, 50000000, 50000000, true },	/* RCC2 not used */
	};
	static const uint32_t units[3] = { 0x00110048, 0x030f5317, 0x5000007f };

	if (!begin())
		return;
	rates(trees, sizeof trees / sizeof *trees);
	every_unit(QT_CLK, units);
	holds(QT_CLK, 32 + 12);
	bad_grants(QT_CLK);
	qt_unbind(NAME);
	qt_check(!qt_bound(NAME), "unbound");
}

static void run_lm3s811(void)
{
	static const struct tree trees[] = {
		{ 0x01c002c0, 0, 50000000, 50000000, true }, { 0x04d202c0, 0, 20000000, 5000000, true },
		{ 0x078e3ac0, 0, 6000000, 6000000, false },
	};
	/* two timers and one unit of each kind less */
	static const uint32_t units[3] = { 0x00110008, 0x01071013, 0x0000001f };

	if (!begin())
		return;
	rates(trees, sizeof trees / sizeof *trees);
	every_unit(QT_CLK, units);
	holds(QT_CLK, 64 + 3);
	qt_unbind(NAME);
	qt_check(!qt_bound(NAME), "unbound");
}

static void run_resets(void)
{
	static const uint32_t units[3] = { 0x00110048, 0x030f5317, 0x5000007f };
	struct qt_res_answer a, b, c;

	if (!begin())
		return;
	/* As QEMU has it: no unit is ever in reset. */
	take(QT_RESET, 0, 44);
	a = ask(QT_RESET, 0, UDI_X_RESET_OP_STATUS, 7);
	b = ask(QT_RESET, 0, UDI_X_RESET_OP_DEASSERT, 7);
	qt_check(a.status == UDI_OK && !a.state && b.status == UDI_OK && !b.state && !writes, "QEMU's units are not in reset");
	c = ask(QT_RESET, 0, UDI_X_RESET_OP_ASSERT, 7);
	qt_check(c.status == UDI_STAT_HW_PROBLEM && writes == 1, "and cannot be put into it, which the driver reports");
	detach(QT_RESET, 0);
	/* With registers of the test in their place */
	with_resets = true;
	every_unit(QT_RESET, units);
	resets[1] = 0x000f0000;
	holds(QT_RESET, 32 + 12);
	qt_check(resets[1] == 0x000f1000, "other resets stay as they are");
	bad_grants(QT_RESET);
	qt_unbind(NAME);
	qt_check(!qt_bound(NAME), "unbound");
}

static void run_errors(void)
{
	static const struct qt_res_spec all[] = { { 0, 1, 16 }, { 1, 1, 48 }, { 2, 1, 49 }, { 3, 1, 50 }, { 4, 1, 51 },
						  { 5, 1, 44 }, { 6, 1, 68 }, { 7, 1, 69 } };
	unsigned i, n = 0;
	struct qt_res_answer a;

	if (!begin())
		return;
	take(QT_CLK, 0, 32 + 12);
	qt_inject("sysctl", 0, RCGC + 4, 0, 1000);
	a = ask(QT_CLK, 0, UDI_X_CLK_OP_ENABLE, 7);
	qt_inject("sysctl", 0, RCGC + 4, 0, 0);
	qt_check(a.status == UDI_STAT_HW_PROBLEM && !reg(RCGC + 4), "a gate that does not open is noticed, and closed again");
	a = ask(QT_CLK, 0, UDI_X_CLK_OP_ENABLE, 7);
	qt_check(a.status == UDI_OK && a.state && reg(RCGC + 4) == 0x1000, "the next time it opens");
	writes = 0;
	qt_inject("sysctl", 0, RCC, ONES, 1000);
	a = ask(QT_CLK, 0, UDI_X_CLK_OP_DISABLE, 7);
	qt_inject("sysctl", 0, RCC, 0, 0);
	qt_check(a.status == UDI_STAT_HW_PROBLEM && !writes, "registers that are gone: status %u", a.status);
	detach(QT_CLK, 0);
	qt_check(!reg(RCGC + 4), "a holder that detaches lets go");

	/* Unbind while two hold eight clocks each and calls are waiting. */
	poke(RCGC, 0x40);
	for (i = 0; i < 2; i++) {
		n += attach(QT_CLK, i, all, 8) == UDI_OK;
		for (unsigned k = 0; k < 8; k++)
			n += ask(QT_CLK, i, UDI_X_CLK_OP_ENABLE, k).state;
	}
	qt_check(n == 18 && reg(RCGC) == 0x10040 && reg(RCGC + 4) == 0xf1000 && reg(RCGC + 8) == 0x30, "eight clocks run for two consumers");
	for (i = 0; i < 4; i++) {
		if (i > 1)
			attach(QT_CLK, i, all, 8);
		attach(QT_RESET, i, all, 8);
	}
	for (i = 0; i < 4; i++) {
		qt_res_start(QT_CLK, i, UDI_X_CLK_OP_ENABLE, i, 0);
		qt_res_start(QT_RESET, i, UDI_X_RESET_OP_STATUS, i, 0);
	}
	qt_check(!qt_res_done(QT_CLK, 0, &a) && !qt_res_done(QT_RESET, 3, &a), "eight requests wait");
	qt_unbind(NAME);
	qt_check(!qt_bound(NAME) && reg(RCGC) == 0x40 && !reg(RCGC + 4) && !reg(RCGC + 8),
		 "unbind finishes the calls and stops all that was held, and nothing else");

	qt_inject("sysctl", 0, DID0, ONES, 1);
	qt_rescan();
	qt_check(!qt_bound(NAME) && !qt_injections_left(), "no registers: not bound");
	qt_inject("sysctl", 0, 0x10, 0, 1);
	qt_inject_also("sysctl", 0, 0x14, 0, 1);
	qt_inject_also("sysctl", 0, 0x1c, 0, 1);
	qt_rescan();
	qt_check(!qt_bound(NAME) && !qt_injections_left(), "a part without units: not bound");
	qt_rescan();
	qt_check(QT_WAIT(qt_bound(NAME) == 1 && qt_res_bound(QT_RESET, 3), 1000), "without that it binds again");
	take(QT_CLK, 0, 32);
	a = ask(QT_CLK, 0, UDI_X_CLK_OP_ENABLE, 7);
	qt_check(a.status == UDI_OK && a.state && reg(RCGC + 4) == 1, "and works");
}

static void run_refused(void)
{
	qt_check(!qt_bound(NAME) && !qt_res_bound(QT_CLK, 0), "too few registers and another name are refused");
}

const struct qt_case qt_cases[] = {
	{ .name = "lm3s6965", .board = &lm3s6965evb, .devices = QT_DEVICES(&sysctl), .run = run_lm3s6965 },
	{ .name = "lm3s811", .board = &lm3s811evb, .devices = QT_DEVICES(&sysctl), .run = run_lm3s811 },
	{ .name = "resets", .board = &lm3s6965evb, .devices = QT_DEVICES(&sysctl), .run = run_resets },
	{ .name = "errors", .board = &lm3s6965evb, .devices = QT_DEVICES(&sysctl), .run = run_errors },
	{ .name = "refused", .board = &lm3s6965evb, .devices = QT_DEVICES(&cut, &other), .run = run_refused },
	{0}
};
