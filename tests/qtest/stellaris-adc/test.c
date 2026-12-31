/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_stellaris_adc on both Stellaris boards. QEMU's converter gives numbers from
 * 512 to 519 for every input, and only a timer can start it. The test sees each
 * number as the driver takes it from the device, and can put others there. The
 * model takes two for one trigger. The driver drops the second before the next.
 */
#include <string.h>
#include <udi.h>
#include "boards/stellaris.h"
#include "../common/hwmon/hwmon_gio.h"
#include "mk_gio.h"

#define ACTSS	0x00
#define IM	0x08
#define EMUX	0x14
#define SSPRI	0x20
#define PSSI	0x28
#define SSMUX	0x40
#define SSCTL	0x44
#define FIFO	0x48
#define FSTAT	0x4c
#define ONES	0xffffffffu
#define NAME	"stellaris_adc"

static uint32_t reg(uint32_t offset) { return (uint32_t)qt_read(LM3S_ADC + offset, 4, QT_LITTLE); }

/* ---- between the driver and the device --------------------------------------------- */

static struct {
	uint32_t sample, mux, ctl, emux;	/* seen */
	unsigned taken;
	bool change, software;			/* give other[mux] instead. PSSI works */
	bool full;
	uint32_t other[5];
} seen;

static void watch(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	uint32_t v, input = seen.ctl & 8 ? 4 : seen.mux & 3;

	(void)width;
	memcpy(&v, bytes, 4);
	if (write) {
		if (offset == SSMUX)
			seen.mux = v;
		else if (offset == SSCTL)
			seen.ctl = v;
		else if (offset == EMUX)
			seen.emux = v;
		else if (offset == PSSI && seen.software)
			seen.full = true;
		return;
	}
	if (offset == FSTAT && seen.software)
		v = seen.full ? 0x10 : 0x100;
	if (offset == FIFO) {
		if (seen.change)
			v = seen.other[input];
		seen.sample = v;
		seen.taken++;
		seen.full = false;
	}
	memcpy(bytes, &v, 4);
}

/* ---- boards -------------------------------------------------------------------------- */

#define ADC_REGS	{ .base = LM3S_ADC, .size = 0x1000, .widths = 4, .extra = watch }
#define TIMER_REGS	{ .base = LM3S_TIMER(0), .size = 0x1000, .widths = 4 }
#define ADC(name_, rate) { .name = name_, .compatible = { "ti,lm3s-adc" }, .regs = { ADC_REGS, TIMER_REGS }, \
	.irqs = { QT_LINE(14) }, .attrs = { QT_U32("plat_clock_frequency", rate) } }
static const struct qt_device adc_50 = ADC("adc", 50000000), adc_12 = ADC("adc", 12500000),
no_timer = { .name = "adc", .compatible = { "ti,lm3s-adc" }, .regs = { ADC_REGS }, .irqs = { QT_LINE(14) } },
short_regs = { .name = "short", .compatible = { "ti,lm3s-adc" },
	.regs = { { .base = LM3S_ADC, .size = 0x40, .widths = 4 } }, .irqs = { QT_LINE(14) } },
no_irq = { .name = "no-irq", .compatible = { "ti,lm3s-adc" }, .regs = { ADC_REGS } },
other = { .name = "other", .compatible = { "ti,tm4c-adc" }, .regs = { ADC_REGS }, .irqs = { QT_LINE(14) } };

/* ---- helpers --------------------------------------------------------------------------- */

static uint32_t word(const uint8_t *b, unsigned i)
{
	b += 4 * i;
	return b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;
}

static unsigned measure(unsigned channel, int *value, unsigned *flags)
{
	uint8_t b[8] = { 0 };
	unsigned st = mk_gio(0, HWMON_GIO_OP_READ, channel, b, 8, 200);

	*value = (int)word(b, 0);
	*flags = word(b, 1);
	return st;
}

/* 3 V at 1023, and 2.7 V - (T + 55) / 75 from the temperature sensor */
static bool right(unsigned channel, int value, uint32_t sample)
{
	double volt = 3.0 * sample / 1023, want = channel < 4 ? volt * 1000 : ((2.7 - volt) * 75 - 55) * 1000;

	if (qt_fault("other-scale"))
		want = want * 2.5 / 3;
	return value - want < 1.01 && want - value < 1.01;
}

static void ready(void)
{
	if (qt_bound(NAME) != 1 || mk_gio_units() != 1)
		qt_fatal("the driver or its client is not bound");
}

static void channels(void)
{
	uint8_t b[4];
	unsigned i, good = 0;

	ready();
	qt_check(mk_gio_size(0) == 5, "the driver and a client are bound, 5 channels");
	for (i = 0; i < 5; i++)
		good += mk_gio(0, HWMON_GIO_OP_CHANNEL, i, b, 4, 100) == UDI_OK &&
			word(b, 0) == (i < 4 ? HWMON_VOLTAGE : HWMON_TEMPERATURE);
	qt_check(good == 5, "4 voltages and a temperature");
}

/* Every channel, with the numbers that the device has or that the test puts there. */
static void values(unsigned trigger)
{
	unsigned i, flags, st, before;
	int v;

	for (i = 0; i < 5; i++) {
		before = seen.taken;
		st = measure(i, &v, &flags);
		qt_check(st == UDI_OK && !flags && seen.taken > before && right(i, v, seen.sample) &&
			 (seen.emux & 15) == trigger && (i == 4 ? seen.ctl == 14 : seen.ctl == 6 && seen.mux == i),
			 "channel %u: %d from the number %u", i, v, seen.sample);
	}
	qt_check(reg(ACTSS) == 0 && reg(IM) == 0, "the sequencer is off again");
}

static void other_values(void)
{
	static const uint32_t set[] = { 0, 1, 341, 682, 1022 };
	unsigned i, k, flags, good = 0;
	int v;

	seen.change = true;
	for (k = 0; k < 5; k++)
		for (i = 0; i < 5; i++) {
			memset(seen.other, 0xff, sizeof seen.other);
			seen.other[i] = set[k];
			good += measure(i, &v, &flags) == UDI_OK && !flags && right(i, v, set[k]);
		}
	qt_check(good == 25 && v < 0, "%u of 25 other numbers, the last is %d", good, v);
	seen.other[2] = 1023;
	qt_check(measure(2, &v, &flags) == UDI_OK && flags == HWMON_RANGE && v == 0, "3 V or more is beyond the range");
	seen.change = false;
}

/* ---- cases ------------------------------------------------------------------------------ */

static void run_board(void)
{
	unsigned long irqs;
	unsigned i, flags, differ = 0;
	uint32_t first;
	uint64_t start;
	int v;

	channels();
	irqs = qt_interrupts(NULL);
	start = qt_now();
	values(5);
	qt_check(qt_interrupts(NULL) == irqs + 5 && qt_now() - start < 4000000, "an interrupt for each, no waiting");
	measure(0, &v, &flags);
	first = seen.sample;
	for (i = 0; i < 20; i++) {
		measure(0, &v, &flags);
		differ += seen.sample != first && right(0, v, seen.sample);
	}
	qt_check(first >= 512 && first < 520 && differ > 5, "the numbers are QEMU's: %u of 20 differ from %u", differ, first);
	other_values();
	qt_unbind(NAME);
	qt_check(!qt_bound(NAME) && reg(ACTSS) == 0 && reg(IM) == 0 && !qt_line_level(14), "unbound, and off");
	qt_rescan();
	ready();
	qt_check(measure(1, &v, &flags) == UDI_OK && right(1, v, seen.sample), "bound again, it works");
}

static void run_errors(void)
{
	uint8_t b[8];
	unsigned i, st, flags, all = 0, good = 0;
	unsigned long irqs;
	int v;

	ready();
	qt_check(mk_gio(0, HWMON_GIO_OP_READ, 5, b, 8, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, HWMON_GIO_OP_READ, 1ul << 32, b, 8, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, HWMON_GIO_OP_READ, 0, b, 4, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, HWMON_GIO_OP_READ, 0, NULL, 0, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, HWMON_GIO_OP_CHANNEL, 0, b, 8, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, HWMON_GIO_OP_SET_LIMIT, 1ul << 32, b, 4, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, UDI_GIO_OP_READ, 0, b, 8, 100) == UDI_STAT_NOT_SUPPORTED, "wrong requests are refused");

	qt_hold_interrupts(true);
	st = measure(0, &v, &flags);
	qt_check(st == UDI_OK && right(0, v, seen.sample), "a lost interrupt: the sample is found later");
	qt_hold_interrupts(false);
	qt_run(2000);

	qt_inject("adc", 0, FSTAT, 0x100, ~0u);
	st = measure(0, &v, &flags);
	qt_check(st == UDI_STAT_HW_PROBLEM && reg(ACTSS) == 0, "no sample: status %u after %u looks", st, ~0u - qt_injections_left());
	qt_inject("adc", 0, FSTAT, ONES, ~0u);
	st = measure(0, &v, &flags);
	qt_check(st == UDI_STAT_HW_PROBLEM, "registers that are gone: status %u", st);
	qt_inject("adc", 0, FSTAT, 0, 0);
	qt_check(measure(0, &v, &flags) == UDI_OK && right(0, v, seen.sample), "then it works again");

	qt_inject("adc", 0, FSTAT, 0x100, ~0u);
	for (i = 0; i < 4; i++)
		mk_gio_start(0, (int)i, HWMON_GIO_OP_READ, i, b, 8);
	qt_run(2000);
	for (i = 0; i < 4; i++)
		good += mk_gio_done(0, (int)i, &st, NULL);
	qt_check(good == 0, "4 requests wait for a sample");
	qt_unbind(NAME);
	for (i = 0; i < 4; i++)
		if (mk_gio_done(0, (int)i, &st, NULL)) {
			all++;
			good += st == UDI_STAT_TERMINATED;
		}
	qt_check(all == 4 && good == 4 && !qt_bound(NAME), "unbind ends all 4, %u as terminated", good);
	qt_check(reg(ACTSS) == 0 && reg(IM) == 0, "and the converter is off");
	qt_inject("adc", 0, FSTAT, 0, 0);
	irqs = qt_interrupts(NULL);
	qt_run(20000);
	qt_check(qt_interrupts(NULL) == irqs, "nothing comes later");

	qt_inject("adc", 0, ACTSS, ONES, 1);
	qt_rescan();
	qt_check(!qt_bound(NAME) && !qt_injections_left(), "no registers: not bound");
	qt_inject("adc", 0, SSPRI, 0x3210, 1);
	qt_rescan();
	qt_check(!qt_bound(NAME) && !qt_injections_left(), "a dead register: not bound");
	qt_inject("adc", 1, 0x28, 5, 1);
	qt_rescan();
	qt_check(!qt_bound(NAME) && !qt_injections_left(), "a timer that does not answer: not bound");
	qt_rescan();
	ready();
	qt_check(measure(0, &v, &flags) == UDI_OK, "bound again, it works");
}

/* The software trigger is not in the model. Here the test stands in for it. */
static void run_software(void)
{
	unsigned flags, st;
	int v;

	channels();
	st = measure(0, &v, &flags);
	qt_check(st == UDI_STAT_HW_PROBLEM && seen.emux == 0, "QEMU's converter does not start by software: status %u", st);
	seen.software = true;
	seen.change = true;
	seen.other[0] = 100;
	seen.other[1] = 300;
	seen.other[2] = 500;
	seen.other[3] = 700;
	seen.other[4] = 512;
	values(0);
	qt_unbind(NAME);
	qt_check(!qt_bound(NAME), "unbound");
}

static void run_refused(void)
{
	qt_check(!qt_bound(NAME) && !mk_gio_units(), "too few registers, no interrupt and another converter are refused");
}

const struct qt_case qt_cases[] = {
	{ .name = "lm3s811", .board = &lm3s811evb, .devices = QT_DEVICES(&adc_12), .run = run_board },
	{ .name = "lm3s6965", .board = &lm3s6965evb, .devices = QT_DEVICES(&adc_50), .run = run_board },
	{ .name = "errors", .board = &lm3s6965evb, .devices = QT_DEVICES(&adc_50), .run = run_errors },
	{ .name = "software", .board = &lm3s6965evb, .devices = QT_DEVICES(&no_timer), .run = run_software },
	{ .name = "refused", .board = &lm3s6965evb, .devices = QT_DEVICES(&short_regs, &no_irq, &other), .run = run_refused },
	{0}
};
