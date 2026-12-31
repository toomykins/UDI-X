/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_bcm2835_cprman. QEMU works out the frequency of every clock from the
 * registers by itself and says so in its trace. The test compares that with what
 * the driver tells its consumers. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "soc.h"
#define UDI_X_CLK_VERSION 0x091
#include <udi_x_clk.h>
#include "qt_clk.h"

#define ENABLE	UDI_X_CLK_OP_ENABLE
#define DISABLE	UDI_X_CLK_OP_DISABLE
#define GET	UDI_X_CLK_OP_GET_RATE
#define SET	UDI_X_CLK_OP_SET_RATE
#define ROUND	UDI_X_CLK_OP_ROUND_RATE

#define PASSWORD	0x5a000000u
#define BUSY		0x80u
#define ON		0x10u
#define UART		0x0f0
#define PWM		0x0a0
#define LOCK		0x114
#define MHZ		1000000u

#define CPRMAN_AT(name_, base_, size_, osc) { .name = name_, .compatible = { "brcm,bcm2835-cprman" }, \
	.regs = { { .base = (base_) + CPRMAN, .size = size_, .widths = 4 } }, \
	.attrs = { QT_U32("plat_clock_frequency", osc) } }
const struct qt_device
cprman_old = CPRMAN_AT("cprman", OLD, 0x2000, 19200000),
cprman_new = CPRMAN_AT("cprman", NEW, 0x2000, 19200000),
cprman_short = CPRMAN_AT("short", NEW, 0x1000, 19200000),
cprman_slow = CPRMAN_AT("slow", NEW, 0x2000, 32768);

/* The clocks by their numbers in the device tree binding, with QEMU's names.
 * bits: the integer and fractional bits of a generator's divider, from the
 * table in the driver's PROVENANCE.md. */
enum { FIXED = 1, MASH = 2, OSC = 4, CORE = 8,
       OTHER = 16 };	/* the model's frequency is another one: README.md */
static const struct { const char *name; uint8_t whole, fraction; uint16_t reg; unsigned flags; } clock[] = {
	{ "plla", 0, 0, 0, 0 }, { "pllb", 0, 0, 0, 0 }, { "pllc", 0, 0, 0, 0 }, { "plld", 0, 0, 0, 0 }, { "pllh", 0, 0, 0, 0 },
	{ "plla-core", 0, 0, 0, 0 }, { "plla-per", 0, 0, 0, OTHER }, { "pllb-arm", 0, 0, 0, 0 },
	{ "pllc-core0", 0, 0, 0, 0 }, { "pllc-core1", 0, 0, 0, 0 }, { "pllc-core2", 0, 0, 0, 0 }, { "pllc-per", 0, 0, 0, 0 },
	{ "plld-core", 0, 0, 0, 0 }, { "plld-per", 0, 0, 0, 0 },
	{ "pllh-rcal", 0, 0, 0, OTHER }, { "pllh-aux", 0, 0, 0, 0 }, { "pllh-pix", 0, 0, 0, OTHER },
	{ "timer", 6, 12, 0x0e8, FIXED | OSC }, { "otp", 4, 0, 0x090, FIXED | OSC }, { "uart", 10, 12, 0x0f0, 0 },
	{ "vpu", 12, 8, 0x008, FIXED | CORE }, { "v3d", 4, 8, 0x038, CORE | OTHER }, { "isp", 4, 8, 0x030, CORE },
	{ "h264", 4, 8, 0x028, CORE }, { "vec", 4, 0, 0x0f8, OTHER }, { "hsm", 4, 8, 0x088, 0 },
	{ "sdram", 6, 0, 0x1a8, FIXED | CORE }, { "tsens", 5, 0, 0x0e0, OSC }, { "emmc", 4, 8, 0x1c0, 0 },
	{ NULL, 0, 0, 0x020, FIXED }, { "pwm", 12, 12, 0x0a0, MASH }, { "pcm", 12, 12, 0x098, MASH },
	{ "plla-dsi0", 0, 0, 0, 0 }, { "plla-ccp2", 0, 0, 0, 0 }, { "plld-dsi0", 0, 0, 0, 0 }, { "plld-dsi1", 0, 0, 0, 0 },
	{ "aveo", 4, 0, 0x1b8, 0 }, { NULL, 5, 0, 0x168, 0 }, { "gp0", 12, 12, 0x070, MASH }, { "gp1", 12, 12, 0x078, MASH },
	{ "gp2", 12, 12, 0x080, 0 }, { "slim", 12, 12, 0x0a8, MASH }, { "smi", 4, 8, 0x0b0, 0 }, { "tec", 6, 0, 0x0c8, OSC },
	{ "dpi", 4, 8, 0x068, 0 }, { "cam0", 4, 8, 0x040, 0 }, { "cam1", 4, 8, 0x048, 0 }, { "dsi0e", 4, 8, 0x058, OTHER },
	{ NULL, 4, 8, 0x158, 0 },
};
#define CLOCKS	(sizeof clock / sizeof *clock)
#define C_UART	19
#define C_VPU	20
#define C_PWM	30

/* ---- QEMU's trace --------------------------------------------------------------- */

static struct { unsigned long hz; unsigned changes; } model[CLOCKS];
static unsigned n_writes, n_bad;	/* accepted, and without the password */
static unsigned n_live;			/* that change a generator while it is enabled */
static uint32_t control[CLOCKS];	/* the last write to each control register */
static long position;

/* A generator may only get another source or divider while it is off. */
static void written(unsigned offset, uint32_t value)
{
	unsigned i;

	for (i = 0; i < CLOCKS; i++) {
		if (!clock[i].reg)
			continue;
		if (offset == clock[i].reg) {
			n_live += ((control[i] ^ value) & 0x60f) && (control[i] & value & ON);
			control[i] = value;
		} else if (offset == clock[i].reg + 4u)
			n_live += (control[i] & ON) != 0;
	}
}

static void trace(void)
{
	char line[256], *p, *end;
	unsigned i, offset, value;
	FILE *f;

	qt_qemu_finish();
	f = fopen(qt_path("guest-errors.log"), "r");
	if (!f || fseek(f, position, SEEK_SET))
		qt_fatal("QEMU's log cannot be read");
	while (fgets(line, sizeof line, f)) {
		if (sscanf(line, "bcm2835_cprman_write offset:0x%x value:0x%x", &offset, &value) == 2) {
			n_writes++;
			written(offset, value);
		}
		else if (!strncmp(line, "bcm2835_cprman_write_invalid", 28))
			n_bad++;
		else if (strncmp(line, "clock_set '", 11))
			qt_log("QEMU: %s", line);
		p = strstr(line, "/peripherals/cprman/");
		if (!p || !(end = strstr(p, "/out', ")) || !strstr(end, "Hz->"))
			continue;
		p += 20;
		*end = 0;
		for (i = 0; i < CLOCKS; i++)
			if (clock[i].name && !strcmp(clock[i].name, p)) {
				model[i].hz = strtoul(strstr(end + 1, "Hz->") + 4, NULL, 10);
				model[i].changes++;
			}
	}
	position = ftell(f);
	fclose(f);
}

static void forget(void)
{
	unsigned i;

	trace();
	for (i = 0; i < CLOCKS; i++)
		model[i].changes = 0;
	n_writes = 0;
}

/* Only this clock has changed, or none. */
static bool alone(unsigned number)
{
	unsigned i;

	trace();
	for (i = 0; i < CLOCKS; i++)
		if (i != number && model[i].changes) {
			qt_log("%s has changed as well", clock[i].name);
			return false;
		}
	return true;
}

/* QEMU 8.2.2 updates the wrong clock at a write to a generator: the first in
 * its table whose control register is at this offset or 16 bytes, not 4, before
 * it. Mostly that is another one. So write the register 16 bytes behind the
 * generator again, as it is, or switch PLL D's channel off and on, which updates
 * what depends on it. FALSE: neither helps, and the model's frequency is old. */
static bool settle(unsigned number)
{
	unsigned reg = clock[number].reg, behind = reg + 16;

	if (!reg || !clock[number].name)
		return false;
	if (behind < 0xb8 || (behind >= 0xc4 && behind < 0x100) || behind == 0x1d0)
		POKE(behind, PASSWORD | REG(behind));
	else if ((REG(reg) & 0xf) == 6) {
		uint32_t channel = REG(0x1540);

		POKE(0x1540, PASSWORD | 0x100 | channel);
		POKE(0x1540, PASSWORD | channel);
	} else
		return false;
	trace();
	return true;
}

/* QEMU rounds at each step. */
static bool near(unsigned long a, unsigned long b)
{
	return a <= b + 2 && b <= a + 2;
}

/* ---- the consumers ---------------------------------------------------------------- */

static struct qt_res_answer finish(unsigned slot)
{
	struct qt_res_answer a = { 0 };

	if (!QT_WAIT(qt_res_done(QT_CLK, slot, &a), 1000))
		qt_fatal("a call of slot %u is not completed", slot);
	return a;
}

static unsigned attach(unsigned slot, const struct qt_res_spec *spec, unsigned count)
{
	if (qt_res_attach(QT_CLK, slot, spec, count))
		qt_fatal("slot %u is not bound", slot);
	return finish(slot).status;
}

/* A grant of one clock as index 5 */
static void take(unsigned slot, unsigned number)
{
	struct qt_res_spec spec = { 5, 1, number };

	if (attach(slot, &spec, 1) != UDI_OK)
		qt_fatal("clock %u is not accepted", number);
}

static void leave(unsigned slot)
{
	if (qt_res_detach(QT_CLK, slot))
		qt_fatal("slot %u is not bound", slot);
	finish(slot);
}

static struct qt_res_answer ask(unsigned slot, unsigned op, unsigned rate)
{
	if (qt_res_start(QT_CLK, slot, op, 5, rate))
		qt_fatal("slot %u is not bound", slot);
	return finish(slot);
}

static void ready(void)
{
	unsigned i;

	if (qt_bound("bcm2835_cprman") != 1)
		qt_fatal("the driver is not bound");
	for (i = 0; i < QT_RES_SLOTS; i++)
		if (!qt_res_bound(QT_CLK, i))
			qt_fatal("consumer %u is not bound", i);
	qt_check(true, "the driver and 4 consumers are bound");
	forget();
}

/* ---- the checks --------------------------------------------------------------------- */

/* Ask for every clock. Those that run in the model have its frequency. */
static void compare(const char *tree)
{
	unsigned i, running = 0, good = 0;
	struct qt_res_answer a;

	for (i = 0; i < CLOCKS; i++)
		settle(i);
	forget();
	for (i = 0; i < CLOCKS; i++) {
		unsigned on;

		take(0, i);
		a = ask(0, GET, 0);
		leave(0);
		if (a.status != UDI_OK)
			qt_log("clock %u: status %u", i, a.status);
		if (!clock[i].name || (clock[i].flags & OTHER)) {
			good++;
			continue;
		}
		running += model[i].hz != 0;
		on = !clock[i].reg ? model[i].hz != 0 : i == C_VPU || (REG(clock[i].reg) & ON);
		if (a.state == on && (near(a.rate, model[i].hz) || !model[i].hz))
			good++;
		else
			qt_log("%s: %u Hz, state %u, and %lu Hz in the model", clock[i].name, a.rate, a.state, model[i].hz);
	}
	qt_check(good == CLOCKS && running > 10 && alone(CLOCKS) && !n_writes,
		 "%s: %u of %u clocks as in the model, %u of them run", tree, good, (unsigned)CLOCKS, running);
}

static void poke(unsigned offset, uint32_t value)
{
	POKE(offset, PASSWORD | value);
}

/* By hand, from the registers after a reset */
static bool rate_is(unsigned number, unsigned hz, unsigned state)
{
	struct qt_res_answer a;

	take(0, number);
	a = ask(0, GET, 0);
	leave(0);
	if (a.status == UDI_OK && a.rate == hz && a.state == state)
		return true;
	qt_log("clock %u: status %u, %u Hz, state %u", number, a.status, a.rate, a.state);
	return false;
}

/* The best rate up to want. Every divider is tried where there are few, and
 * the numbers around the quotient where there are many. */
static uint32_t best(unsigned number, uint32_t want, uint32_t plld)
{
	const unsigned whole = clock[number].whole, fraction = clock[number].fraction;
	uint32_t from[2] = { 19200000, clock[number].flags & OSC ? 0 : plld }, top = 0;
	uint64_t n, low, high, r;
	int i;

	for (i = 0; i < 2; i++) {
		low = 1ull << fraction;
		high = (1ull << (whole + fraction)) - 1;
		if (high > 4096 && ((uint64_t)from[i] << fraction) / want > low + 2)
			low = ((uint64_t)from[i] << fraction) / want - 2;
		for (n = low; n <= high && n <= low + 4096; n++) {
			if ((clock[number].flags & MASH) && n < 2ull << fraction && n != 1ull << fraction)
				continue;
			r = ((uint64_t)from[i] << fraction) / n;
			/* less than 1 Hz too much is right without a fraction */
			if (r <= want && r > top && ((uint64_t)from[i] << fraction <= want * n || !(n & ((1u << fraction) - 1))))
				top = (uint32_t)r;
		}
	}
	return top;
}

static uint32_t exact(unsigned number, uint32_t want)
{
	return best(number, want, 500000006);
}

/* The rate by the registers, with a source of 19.2 MHz or of PLL D */
static uint32_t works_out(unsigned number)
{
	unsigned fraction = clock[number].fraction, ctl = REG(clock[number].reg), div = REG(clock[number].reg + 4);
	uint64_t from = (ctl & 0xf) == 1 ? 19200000 : (ctl & 0xf) == 6 ? 500000006 : 0;

	div = div >> (12 - fraction) & ((1u << (clock[number].whole + fraction)) - 1);
	/* the fraction counts only if it is switched on */
	if (!div || !(ctl & ON) || (!(ctl & 0x600) && (div & ((1u << fraction) - 1))))
		return 0;
	return (uint32_t)((from << fraction) / div);
}

static void set_rates(void)
{
	static const uint32_t want[] = { 500 * MHZ, 300 * MHZ, 100 * MHZ, 48 * MHZ, 25000001, 19200000, 12 * MHZ, 3071999, 32768 };
	unsigned i, k, n = 0, good = 0, none = 0, clocks = 0, seen = 0;
	struct qt_res_answer a, b, c;
	uint32_t top;

	for (i = 17; i < CLOCKS; i++) {
		if (!clock[i].reg || (clock[i].flags & FIXED))
			continue;
		clocks++;
		take(0, i);
		ask(0, ENABLE, 0);		/* some run after a reset */
		for (k = 0; k < sizeof want / sizeof *want; k++) {
			bool on = k & 1, only, see;

			ask(0, on ? ENABLE : DISABLE, 0);
			top = best(i, want[k], 500000006);
			forget();
			a = ask(0, ROUND, want[k]);
			trace();
			if (n_writes)
				qt_log("ROUND_RATE has written");
			b = ask(0, SET, want[k]);
			if (qt_fault("other-rate") && i == C_PWM && k == 3)
				top--;
			n++;
			if (!top) {
				trace();
				good += a.status == UDI_STAT_RESOURCE_UNAVAIL && b.status == UDI_STAT_RESOURCE_UNAVAIL && !n_writes;
				none++;
				continue;
			}
			c = ask(0, ENABLE, 0);
			only = alone(i);
			see = settle(i) && !(clock[i].flags & OTHER);
			seen += see;
			if (a.status == UDI_OK && b.status == UDI_OK && c.status == UDI_OK && a.rate == top && b.rate == top &&
			    c.rate == top && b.state == on && c.state == 1 && only && (!see || near(model[i].hz, top)) &&
			    works_out(i) == top)
				good++;
			else
				qt_log("clock %u, %u Hz: %u, %u and %u Hz, %lu Hz in the model, and %u expected", i, want[k],
				       a.rate, b.rate, c.rate, model[i].hz, top);
		}
		a = ask(0, DISABLE, 0);
		if (a.status != UDI_OK || a.state || (REG(clock[i].reg) & ON))
			good--;
		settle(i);
		leave(0);
	}
	qt_check(good == n && none > 0 && none < n / 2, "%u of %u rates of %u clocks are the best, %u of them seen in the model, and %u are not possible",
		 good, n, clocks, seen, none);
	qt_check(seen > (n - none) / 2, "the model shows most of them");
	qt_check(!n_live, "no clock is changed while it is enabled (%u)", n_live);
	qt_check(!n_bad, "every write has the password");
}

void cprman_rates(void)
{
	ready();
	qt_check(rate_is(0, 2250000000u, 1) && rate_is(1, 0, 0) && rate_is(2, 2400000000u, 1) && rate_is(3, 2000000024, 1) &&
		 rate_is(4, 864 * MHZ, 1), "PLLs A, C, D and H run at 2250, 2400, 2000 and 864 MHz");
	qt_check(rate_is(13, 500000006, 1) && rate_is(12, 500000006, 1) && rate_is(8, 1200 * MHZ, 1) && rate_is(32, 0, 0) &&
		 rate_is(14, 337500, 1), "their channels divide them, a divider of 0 by 256");
	qt_check(rate_is(C_UART, 47999625, 1) && rate_is(20, 400 * MHZ, 1) && rate_is(17, 1000002, 1) && rate_is(24, 108 * MHZ, 1) &&
		 rate_is(29, 400 * MHZ, 0), "the generators too: the UART has 47999625 Hz");
	compare("after a reset");
	/* PLL A slower and D without the doubler, one channel off, others divide
	 * more, some generators from other sources */
	poke(0x1100, 0x2203a);
	poke(0x1054, 0);
	poke(0x1500, 9);
	poke(0x1420, 7);
	poke(0x1520, 0x102);
	poke(0x078, 0x94);
	poke(0x07c, 0x3456);
	poke(0x028, 0x018);
	poke(0x030, 0x017);
	poke(0x034, 0x1230);
	poke(0x080, 0x211);
	poke(0x084, 0x2345678 & 0xffffff);
	if (qt_fault("other-rate"))	/* the driver sees another multiplier than the model */
		qt_inject("cprman", 0, 0x1100, 0x2203b, ~0u);
	compare("another tree");
	poke(0x110, 0x100);
	poke(0x104, 0x02a);
	poke(0x170, 0);
	poke(0x11e0, 0x21034);
	poke(0x12e0, 0xaaaab);
	poke(0x13e0, 2);
	compare("a third");
	qt_check(rate_is(4, 0, 0) && rate_is(1, 1011200006, 1) && rate_is(7, 505600003, 1), "PLL H stands, PLL B runs at 1011.2 MHz");
	qt_unbind("bcm2835_cprman");
}

void cprman_control(void)
{
	static const unsigned fixed[] = { 0, 3, 13, 17, 18, 20, 26, 29 };
	struct qt_res_spec two[2] = { { 5, 1, C_PWM }, { 9, 1, C_UART } };
	struct qt_res_answer a, b;
	uint32_t ctl, div;
	unsigned i, good;

	ready();
	set_rates();
	for (i = 0, good = 0; i < sizeof fixed / sizeof *fixed; i++) {
		take(0, fixed[i]);
		forget();
		a = ask(0, SET, 50 * MHZ);
		b = ask(0, ENABLE, 0);
		good += a.status == UDI_STAT_NOT_SUPPORTED && b.status == (fixed[i] < 26 ? UDI_OK : UDI_STAT_NOT_SUPPORTED) &&
			ask(0, DISABLE, 0).status == UDI_OK;
		trace();
		good += !n_writes;
		leave(0);
	}
	qt_check(good == 2 * i, "the %u clocks of the firmware are not changed. Those that run can be used", i);

	/* Two consumers of one clock */
	qt_check(attach(0, two, 2) == UDI_OK, "a consumer with two clocks");
	take(1, C_PWM);
	forget();
	a = ask(0, SET, MHZ);
	qt_check(a.status == UDI_OK && !a.state && (REG(PWM) & 0x61f) == 6 && REG(PWM + 4) == 500 << 12, "1 MHz: control %x, divider %x",
		 REG(PWM), REG(PWM + 4));
	a = ask(0, ENABLE, 0);
	b = ask(1, GET, 0);
	settle(C_PWM);
	qt_check(a.status == UDI_OK && a.state && b.state && near(b.rate, MHZ) && near(model[C_PWM].hz, MHZ), "one consumer enables it, the other sees it run");
	a = ask(1, SET, 2 * MHZ);
	b = ask(1, ROUND, 2 * MHZ);
	settle(C_PWM);
	qt_check(a.status == UDI_STAT_INVALID_STATE && b.status == UDI_OK && b.rate == exact(C_PWM, 2 * MHZ) && model[C_PWM].changes == 1,
		 "and cannot change its rate: status %u, %u", a.status, b.status);
	ask(1, ENABLE, 0);
	ask(1, ENABLE, 0);
	a = ask(0, DISABLE, 0);
	qt_check(a.status == UDI_OK && a.state && (REG(PWM) & ON), "it runs on until both have disabled it");
	a = ask(1, SET, 2 * MHZ);
	settle(C_PWM);
	qt_check(a.status == UDI_OK && a.state && a.rate == 2 * MHZ && near(model[C_PWM].hz, a.rate), "now the last holder may change the rate");
	ask(0, ENABLE, 0);
	leave(1);
	qt_check(REG(PWM) & ON, "one leaves without disabling it");
	qt_res_start(QT_CLK, 0, SET, 9, 48 * MHZ);
	finish(0);
	qt_res_start(QT_CLK, 0, ENABLE, 9, 0);
	finish(0);
	qt_check(REG(UART) & ON, "it has enabled its other clock too");
	leave(0);
	settle(C_PWM);
	settle(C_UART);
	qt_check(!(REG(PWM) & ON) && !(REG(UART) & ON) && !model[C_PWM].hz && !model[C_UART].hz && model[13].hz,
		 "with the other, both its clocks stop");

	/* A slow clock takes time to stop. */
	take(0, C_PWM);
	ask(0, SET, 5000);
	ask(0, ENABLE, 0);
	settle(C_PWM);
	ctl = REG(PWM) | BUSY;
	qt_inject("cprman", 0, PWM, ctl, 25);
	qt_inject_skip(1);
	a = ask(0, SET, 6000);
	settle(C_PWM);
	qt_check(a.status == UDI_OK && !qt_injections_left() && near(model[C_PWM].hz, 6000) && near(a.rate, 6000),
		 "the driver waits for it, and then it has %lu Hz", model[C_PWM].hz);
	ctl = REG(PWM) | BUSY;
	div = REG(PWM + 4);
	qt_inject("cprman", 0, PWM, ctl, ~0u);
	a = ask(0, SET, 7000);
	qt_inject("cprman", 0, PWM, 0, 0);
	qt_check(a.status == UDI_STAT_HW_PROBLEM && (REG(PWM) | BUSY) == ctl && REG(PWM + 4) == div, "but not for ever: status %u, and it runs as before",
		 a.status);

	/* The registers are gone. */
	forget();
	qt_inject("cprman", 0, LOCK, ONES, 1);
	a = ask(0, GET, 0);
	qt_check(a.status == UDI_STAT_HW_PROBLEM && !qt_injections_left(), "registers that are gone: status %u", a.status);

	/* Unbind in the middle of a change */
	qt_inject("cprman", 0, PWM, ctl, 60);
	qt_res_start(QT_CLK, 0, SET, 5, 9000);
	qt_run(2500);
	qt_check(!qt_res_done(QT_CLK, 0, &a) && qt_injections_left(), "a change waits for the clock");
	qt_unbind("bcm2835_cprman");
	qt_check(REG(PWM + 4) == 0x855556 && !(REG(PWM) & ON), "unbind waits until it is made, and then what its consumer held is off");
	trace();
	qt_check(!n_bad && !n_live, "every write had the password, and no clock was changed while it was enabled");

	qt_inject("cprman", 0, LOCK, ONES, 1);
	qt_rescan();
	qt_check(!qt_bound("bcm2835_cprman") && !qt_injections_left(), "no registers: not bound");
	qt_inject("cprman", 0, LOCK, 0, 1);
	qt_rescan();
	qt_check(!qt_bound("bcm2835_cprman") && !qt_injections_left(), "no PLL that runs: not bound");
	qt_rescan();
	ready();
	take(3, C_PWM);
	a = ask(3, SET, 10 * MHZ);
	qt_check(a.status == UDI_OK && a.rate == exact(C_PWM, 10 * MHZ) && ask(3, ENABLE, 0).state == 1, "bound again, it works: status %u, %u Hz", a.status, a.rate);
}

void cprman_refused(void)
{
	struct qt_res_spec bad[][2] = {
		{ { 1, 1, 51 }, { 0, 0, 0 } }, { { 1, 1, ONES }, { 0, 0, 0 } }, { { 1, 2, 3 }, { 0, 0, 0 } },
		{ { 1, 0, 3 }, { 0, 0, 0 } }, { { 1, 1, 3 }, { 1, 1, 4 } }, { { 255, 1, 3 }, { 0, 0, 0 } },
	};
	unsigned i, k, good;

	ready();
	for (i = 0, good = 0; i < sizeof bad / sizeof *bad; i++)
		good += attach(0, bad[i], bad[i][1].index ? 2 : 1) == UDI_STAT_NOT_UNDERSTOOD;
	qt_check(good == i, "%u of %u wrong grants are not understood", good, i);
	qt_check(ask(0, GET, 0).status == UDI_STAT_NOT_UNDERSTOOD, "nor is a request without a grant");
	take(0, C_PWM);
	qt_res_start(QT_CLK, 0, GET, 6, 0);
	qt_check(finish(0).status == UDI_STAT_NOT_UNDERSTOOD, "or for another index");
	qt_check(attach(0, bad[0], 1) == UDI_STAT_INVALID_STATE, "a second grant is refused");
	qt_check(ask(0, 0, 0).status == UDI_STAT_NOT_SUPPORTED && ask(0, 8, 0).status == UDI_STAT_NOT_SUPPORTED &&
		 ask(0, UDI_X_CLK_OP_GET_PHASE, 0).status == UDI_STAT_NOT_SUPPORTED &&
		 ask(0, UDI_X_CLK_OP_SET_PHASE, 90).status == UDI_STAT_NOT_SUPPORTED, "no other operation, and no phases");
	qt_check(ask(0, SET, 0).status == UDI_STAT_RESOURCE_UNAVAIL && ask(0, SET, 4000).status == UDI_STAT_RESOURCE_UNAVAIL,
		 "no rate that is too low");
	take(1, 49);
	take(2, 50);
	qt_check(ask(1, GET, 0).status == UDI_STAT_NOT_SUPPORTED && ask(2, ENABLE, 0).status == UDI_STAT_NOT_SUPPORTED,
		 "the byte clocks of the DSI ports are not supported");
	trace();
	qt_check(!n_writes, "none of this wrote anything");

	/* Many requests at the same time, in order */
	for (k = 1; k < 4; k++)
		leave(k);
	for (k = 0; k < 4; k++) {
		if (k)
			take(k, C_PWM);
	}
	for (k = 0; k < 4; k++)
		qt_res_start(QT_CLK, k, ENABLE, 5, 0);
	for (k = 0, good = 0; k < 4; k++)
		good += finish(k).state == 1;
	for (k = 0; k < 4; k++)
		qt_res_start(QT_CLK, k, DISABLE, 5, 0);
	for (k = 0; k < 4; k++)
		good += finish(k).state == (k != 3);
	qt_check(good == 8 && !(REG(PWM) & ON), "4 consumers enable and disable one clock at the same time");
}

void cprman_choice(void)
{
	ready();
	qt_check(rate_is(C_UART, 47999625, 1), "too few registers and a slow oscillator are refused, the right one works");
}
