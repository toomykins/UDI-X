/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_sifive_pwm. The outputs are the interrupt lines of QEMU's model: line N
 * rises when output N does. It falls only at the next write to CFG, and the
 * model has no other sign of an output. Line 0 rises at the end of a period.
 * Once an output is high, the model forgets to raise those with a higher
 * number, so here the higher ones always come first. */
#include <string.h>
#include <udi.h>
#include "../common/pwm/pwm_gio.h"
#include "sifive.h"
#include "mk_gio.h"

#define CFG	0x00
#define COUNT	0x08
#define CMP(n)	(0x20 + 4 * (n))
#define ZERO	0x200		/* CFG: start again after comparator 0 */
#define DEGLITCH 0x400
#define ALWAYS	0x1000
#define ONCE	0x2000
#define US	1000u
#define NEVER	~0u
#define TICK	(1000000000u / FU540_TLCLK)	/* ns */

static void words(uint8_t *b, uint32_t a, uint32_t c, uint32_t d)
{
	uint32_t v[3] = { a, c, d };
	unsigned i;

	for (i = 0; i < 12; i++)
		b[i] = (uint8_t)(v[i / 4] >> 8 * (i % 4));
}

static unsigned long mode_period(unsigned mode, uint32_t period)
{
	return (unsigned long)mode << 32 | period;
}

static unsigned run(unsigned mode, uint32_t period, uint32_t a, uint32_t b, uint32_t c)
{
	uint8_t high[12];

	words(high, a, b, c);
	return mk_gio(0, PWM_GIO_OP_RUN, mode_period(mode, period), high, 12, 100);
}

static void once(uint32_t period, uint32_t a, uint32_t b, uint32_t c)
{
	static uint8_t high[12];

	words(high, a, b, c);
	if (mk_gio_start(0, 1, PWM_GIO_OP_RUN, mode_period(PWM_GIO_ONCE, period), high, 12))
		qt_fatal("no request");
}

static unsigned stop(void)
{
	return mk_gio(0, PWM_GIO_OP_STOP, 0, NULL, 0, 100);
}

static uint32_t state(unsigned which)
{
	uint8_t b[PWM_STATE_SIZE];

	if (mk_gio(0, PWM_GIO_OP_STATE, 0, b, sizeof b, 100) != UDI_OK)
		qt_fatal("no state");
	return b[which] | b[which + 1] << 8 | b[which + 2] << 16 | (uint32_t)b[which + 3] << 24;
}

static bool is(uint32_t value, uint32_t want, uint32_t off)
{
	return value + off >= want && value <= want + off;
}

static void ready(void)
{
	if (qt_bound("sfpwm") != 1 || mk_gio_units() != 1)
		qt_fatal("the driver or its client is not bound");
	qt_check(true, "the driver and its client are bound");
}

/* When the period in which we are began. */
static uint64_t began(void)
{
	return qt_now() - (uint64_t)REG(COUNT) * TICK;
}

/* Look every microsecond when the outputs rise, up to a time after start. */
static void watch(uint64_t start, uint32_t until, uint32_t *at)
{
	int i;

	for (i = 0; i < 4; i++)
		at[i] = NEVER;
	for (;;) {
		for (i = 0; i < 4; i++)
			if (at[i] == NEVER && qt_line_level((unsigned)i))
				at[i] = (uint32_t)(qt_now() - start);
		if (qt_now() - start >= until)
			return;
		qt_run(1);
	}
}

void pwm_run(void)
{
	/* period, scale, comparator 0 at 500 MHz */
	static const struct { uint32_t ns, scale, cmp; } set[] = {
		{ 6, 0, 2 }, { 1000, 0, 499 }, { 131070, 0, 65534 }, { 131072, 1, 32767 },
		{ 1000000, 3, 62499 }, { 20000000, 8, 39062 }, { 1000000000, 13, 61035 }, { 4294836000, 15, 65533 },
	};
	uint32_t at[4];
	uint64_t start;
	unsigned status, i, good = 0;

	ready();
	qt_check(state(PWM_STATE_MODE) == PWM_GIO_STOPPED && state(PWM_STATE_CLOCK) == FU540_TLCLK, "nothing runs");

	/* A single pulse. The high parts come last. */
	once(100 * US, 25 * US, 50 * US, 0);
	qt_poll();
	qt_check(REG(CFG) == (ZERO | DEGLITCH | ONCE) && state(PWM_STATE_MODE) == PWM_GIO_ONCE, "a single period runs");
	start = began();
	watch(start, 98 * US, at);
	qt_check(is(at[1], 75 * US, 2 * US) && is(at[2], 50 * US, 2 * US) && at[3] == NEVER && at[0] == NEVER,
		 "outputs 1 and 2 rise after %u and %u ns, output 3 does not", at[1], at[2]);
	qt_check(!mk_gio_done(0, 1, &status, NULL) && run(PWM_GIO_REPEAT, US, 0, 0, 0) == UDI_STAT_BUSY,
		 "it is not over yet");
	qt_check(QT_WAIT(mk_gio_done(0, 1, &status, NULL), 1) && status == UDI_OK && is((uint32_t)(qt_now() - start), 115 * US, 15 * US),
		 "it is over after %u ns", (unsigned)(qt_now() - start));
	qt_check(!REG(CFG) && !REG(COUNT) && !qt_line_level(1) && !qt_line_level(2), "and leaves all outputs low");

	/* A repeating wave. */
	qt_check(run(PWM_GIO_REPEAT, 100 * US, 10 * US, 40 * US, 100 * US) == UDI_OK, "a wave of 10 kHz");
	start = began();
	if (qt_fault("other-writer"))
		POKE(CMP(1), REG(CMP(1)) - 2500);
	watch(start, 98 * US, at);
	qt_check(is(at[1], 90 * US, 2 * US) && is(at[2], 60 * US, 2 * US) && at[3] < 3 * US,
		 "outputs 1 to 3 are high after %u, %u and %u ns", at[1], at[2], at[3]);
	qt_check(state(PWM_STATE_MODE) == PWM_GIO_REPEAT && state(PWM_STATE_PERIOD) == 100 * US &&
		 state(PWM_STATE_HIGH(1)) == 10 * US && state(PWM_STATE_HIGH(2)) == 40 * US &&
		 state(PWM_STATE_HIGH(3)) == 100 * US, "the driver says the same");
	qt_run(1000);
	i = (uint32_t)(began() - start) + 50;
	qt_check(is(i % (100 * US), 50, 50) && i / (100 * US) >= 10, "after %u periods they begin in time", i / (100 * US));

	/* Another high time does not disturb the period. */
	start = began();
	qt_check(mk_gio(0, PWM_GIO_OP_HIGH, mode_period(70 * US, 2), NULL, 0, 100) == UDI_OK &&
		 mk_gio(0, PWM_GIO_OP_HIGH, mode_period(0, 3), NULL, 0, 100) == UDI_OK && is((uint32_t)(began() - start), 0, 10),
		 "output 2 gets longer, 3 stays low");
	for (i = 0; i < 200 && REG(COUNT) > 2 * US / TICK; i++)
		qt_run(1);
	POKE(CFG, REG(CFG) & 0x0fffffff);			/* the lines fall */
	start = began();
	watch(start, 98 * US, at);
	qt_check(is(at[1], 90 * US, 2 * US) && is(at[2], 30 * US, 2 * US) && at[3] == NEVER,
		 "they rise after %u and %u ns, and never", at[1], at[2]);
	qt_check(stop() == UDI_OK && !REG(CFG) && !REG(COUNT) && !qt_line_level(1) && !qt_line_level(2),
		 "stopped, all are low");
	qt_run(200);
	qt_check(!qt_line_level(1) && !qt_line_level(2) && !qt_line_level(3), "and stay low");

	for (i = 0; i < sizeof set / sizeof *set; i++) {
		uint32_t step = TICK << set[i].scale, half = set[i].ns / 2, quarter = set[i].ns / 4;
		bool ok = run(PWM_GIO_REPEAT, set[i].ns, half, quarter, TICK) == UDI_OK &&
			REG(CFG) % 16 == set[i].scale && REG(CMP(0)) == set[i].cmp && REG(CMP(3)) == set[i].cmp;

		ok = ok && is(state(PWM_STATE_PERIOD), set[i].ns, step) && is(state(PWM_STATE_HIGH(1)), half, step) &&
			is(state(PWM_STATE_HIGH(2)), quarter, step) && state(PWM_STATE_HIGH(3)) == TICK;
		if (!ok)
			qt_log("%u ns: CFG %x, comparators %u %u %u %u", set[i].ns, REG(CFG), REG(CMP(0)), REG(CMP(1)),
			       REG(CMP(2)), REG(CMP(3)));
		good += ok;
		stop();
	}
	qt_check(good == i, "%u of %u periods from 6 ns to 4.3 s are as near as possible", good, i);
	qt_unbind("sfpwm");
}

void pwm_errors(void)
{
	static const struct { unsigned op, size; uint32_t lo, hi; unsigned status; const char *what; } bad[] = {
		{ PWM_GIO_OP_RUN, 8, US, 1, UDI_STAT_NOT_UNDERSTOOD, "2 high times" },
		{ PWM_GIO_OP_RUN, 12, US, 0, UDI_STAT_NOT_UNDERSTOOD, "mode 0" },
		{ PWM_GIO_OP_RUN, 12, US, 3, UDI_STAT_NOT_UNDERSTOOD, "mode 3" },
		{ PWM_GIO_OP_RUN, 12, 5, 1, UDI_STAT_NOT_UNDERSTOOD, "a period of 5 ns" },
		{ PWM_GIO_OP_RUN, 12, 0xffffffff, 1, UDI_STAT_NOT_UNDERSTOOD, "one of 4294967295 ns" },
		{ PWM_GIO_OP_HIGH, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD, "output 0" },
		{ PWM_GIO_OP_HIGH, 0, 4, 0, UDI_STAT_NOT_UNDERSTOOD, "output 4" },
		{ PWM_GIO_OP_HIGH, 0, 1, 100 * US + 1, UDI_STAT_NOT_UNDERSTOOD, "high for longer than the period" },
		{ PWM_GIO_OP_HIGH, 4, 1, 0, UDI_STAT_NOT_UNDERSTOOD, "a buffer that is not needed" },
		{ PWM_GIO_OP_STOP, 0, 1, 0, UDI_STAT_NOT_UNDERSTOOD, "a parameter that is not known" },
		{ PWM_GIO_OP_STATE, PWM_STATE_SIZE - 1, 0, 0, UDI_STAT_NOT_UNDERSTOOD, "a short buffer" },
		{ UDI_GIO_OP_READ, 4, 0, 0, UDI_STAT_NOT_SUPPORTED, "another operation" },
	};
	uint8_t b[PWM_STATE_SIZE] = { 0 };
	uint32_t before[5];
	unsigned i, st;

	ready();
	qt_check(mk_gio(0, PWM_GIO_OP_HIGH, mode_period(0, 1), NULL, 0, 100) == UDI_STAT_NOT_UNDERSTOOD, "no wave to change");
	run(PWM_GIO_REPEAT, 100 * US, 10 * US, 40 * US, 90 * US);
	for (i = 0; i < 5; i++)
		before[i] = REG(i ? CMP(i - 1) : CFG) & 0x0fffffff;
	for (i = 0; i < sizeof bad / sizeof *bad; i++) {
		st = mk_gio(0, bad[i].op, mode_period(bad[i].hi, bad[i].lo), b, bad[i].size, 100);
		qt_check(st == bad[i].status, "%s: status %u", bad[i].what, st);
	}
	qt_check(run(PWM_GIO_REPEAT, US, 0, US + 1, 0) == UDI_STAT_NOT_UNDERSTOOD &&
		 run(PWM_GIO_ONCE, US, 0, US, 0) == UDI_STAT_NOT_UNDERSTOOD, "high times that are too long");
	for (i = 0; i < 5 && before[i] == (REG(i ? CMP(i - 1) : CFG) & 0x0fffffff); i++)
		;
	qt_check(i == 5, "none of them changed a register");

	/* Unbind leaves the wave alone, and the next driver sees it. */
	qt_unbind("sfpwm");
	qt_check(REG(CFG) & ALWAYS, "the wave goes on after unbind");
	qt_rescan();
	ready();
	qt_check(state(PWM_STATE_MODE) == PWM_GIO_REPEAT && state(PWM_STATE_PERIOD) == 100 * US &&
		 state(PWM_STATE_HIGH(2)) == 40 * US, "the driver finds it again");
	qt_check(mk_gio(0, PWM_GIO_OP_HIGH, mode_period(0, 1), NULL, 0, 100) == UDI_STAT_NOT_UNDERSTOOD, "but did not start it");
	POKE(CFG, ALWAYS | ZERO | 1 << 17);
	qt_check(state(PWM_STATE_MODE) == PWM_GIO_FOREIGN && !state(PWM_STATE_PERIOD), "a centered wave is foreign");
	stop();

	once(1000 * US, 10 * US, 0, 0);
	qt_run(100);
	qt_check(REG(CFG) & ONCE && stop() == UDI_OK && QT_WAIT(mk_gio_done(0, 1, &st, NULL), 1) && st == UDI_STAT_ABORTED &&
		 !REG(CFG), "stop ends a single period: status %u", st);
	qt_inject(DEVICE->name, 0, CFG, ONCE, ~0u);
	st = run(PWM_GIO_ONCE, 100 * US, 10 * US, 0, 0);
	qt_check(st == UDI_STAT_TIMEOUT && REG(COUNT) == 0, "one that does not end: status %u", st);
	qt_inject(DEVICE->name, 0, CFG, 0xffffffff, ~0u);
	qt_check(run(PWM_GIO_ONCE, 100 * US, 10 * US, 0, 0) == UDI_STAT_HW_PROBLEM &&
		 mk_gio(0, PWM_GIO_OP_STATE, 0, b, sizeof b, 100) == UDI_STAT_HW_PROBLEM, "a device that is gone is noticed");
	qt_inject(DEVICE->name, 0, CFG, 0, 0);
	stop();
	qt_check(run(PWM_GIO_ONCE, 100 * US, 10 * US, 0, 0) == UDI_OK, "and works when it is back");

	qt_inject(DEVICE->name, 0, CMP(0), 0xff, 1);
	qt_check(run(PWM_GIO_REPEAT, 100 * US, 10 * US, 0, 0) == UDI_STAT_HW_PROBLEM && !(REG(CFG) & (ALWAYS | ONCE)),
		 "comparators of 8 bits are not used");

	/* Unbind at once, while it runs, and near its end. */
	for (i = st = 0; i < 3; i++) {
		unsigned status = UDI_OK;

		once(100 * US, 10 * US, 0, 0);
		qt_run(i * 49);
		qt_unbind("sfpwm");
		st += mk_gio_done(0, 1, &status, NULL) && status == UDI_STAT_TERMINATED && !REG(CFG) && !REG(COUNT);
		qt_rescan();
	}
	qt_check(st == 3, "unbind ended %u of 3 single periods", st);
	ready();
	qt_unbind("sfpwm");
	qt_inject(DEVICE->name, 0, CFG, 0xffffffff, 1);
	qt_rescan();
	qt_check(!qt_bound("sfpwm") && !qt_injections_left(), "registers that read as ones are refused");
}

/* Boards described wrongly. */
#define PWM(name_, size_, clock) { .name = name_, .compatible = { "sifive,pwm0" }, \
	.regs = { { .base = FU540_PWM0, .size = size_, .widths = 4 } }, .attrs = { QT_U32("plat_clock_frequency", clock) } }
const struct qt_device pwm_cut = PWM("cut", 0x20, FU540_TLCLK), pwm_slow = PWM("slow", 0x1000, 999),
		       pwm_fast = PWM("fast", 0x1000, 1000000001);

void pwm_choice(void)
{
	ready();
	qt_check(!strcmp(DEVICE->name, "cut"), "too few registers, 999 Hz and more than 1 GHz are refused");
	qt_check(run(PWM_GIO_REPEAT, 100 * US, 10 * US, 0, 0) == UDI_OK && REG(CFG) & ALWAYS, "the right one works");
	stop();
}
