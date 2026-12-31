/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_hwmon_i2c/dps310.c -- Infineon DPS310. Channel 0 is the
 * temperature, 1 the pressure.
 *
 * The chip measures two numbers, and a client gets what the datasheet's
 * formulas make of them and the chip's calibration. The scaled values p and t
 * are between -1 and 1. They are kept as counts of 2^-19, which is the scale
 * factor of the chip for single measurements.
 */

#include "hwmon.h"

#define REG_PRESSURE	0x00		/* 3 bytes, then the temperature's 3 */
#define REG_PRS_CFG	0x06
#define REG_TMP_CFG	0x07
#define REG_MEAS_CFG	0x08
#define REG_CFG		0x09		/* interrupts, shifts, FIFO */
#define REG_RESET	0x0C
#define REG_COEF	0x10
#define REG_COEF_SOURCE	0x28
#define REG_TRIMMED	0x32

#define RATE_4		0x20		/* a second, with single precision */
#define TMP_EXTERNAL	0x80		/* the sensor that was calibrated */
#define MEAS_READY	0xC0		/* coefficients and sensor */
#define MEAS_RESULTS	0x30		/* a pressure and a temperature */
#define MEAS_BOTH	0x07		/* measure all the time */
#define RESET_SOFT	0x09
#define TRIMMED		0x02

#define RESET_MS	40
/* 3.6 ms for each of the two. The datasheet does not say whether the first come
 * at once or after a period of 250 ms. */
#define FIRST_MS	300

#define ONE		(1L << 19)

enum { C0, C1, C00, C10, C01, C11, C20, C21, C30 };

/* a * b / 2^19, rounded. The result must have 31 bits. */
static udi_sbit32_t
scaled(udi_sbit32_t a, udi_sbit32_t b)
{
	udi_boolean_t negative = (a < 0) != (b < 0);
	udi_ubit32_t ua = (udi_ubit32_t)(a < 0 ? -a : a);
	udi_ubit32_t ub = (udi_ubit32_t)(b < 0 ? -b : b);
	udi_ubit32_t low, mid, mid2, high;

	/* a product of 64 bits in halves of 16 */
	low = (ua & 0xFFFF) * (ub & 0xFFFF);
	mid = (ua >> 16) * (ub & 0xFFFF) + (low >> 16);
	mid2 = (ua & 0xFFFF) * (ub >> 16) + (mid & 0xFFFF);
	high = (ua >> 16) * (ub >> 16) + (mid >> 16) + (mid2 >> 16);
	low = (mid2 << 16) | (low & 0xFFFF);

	low = (high << 13 | low >> 19) + (low >> 18 & 1);
	return negative ? -(udi_sbit32_t)low : (udi_sbit32_t)low;
}

/* ---- bind --------------------------------------------------------------------------- */

static void
bind_measured(hwmon_t *h)
{
	if ((h->data[0] & MEAS_RESULTS) != MEAS_RESULTS)
		hwmon_refuse(h, "does not measure");
	else
		hwmon_found(h);
}

static void
bind_waited(hwmon_t *h)
{
	hwmon_get(h, REG_MEAS_CFG, 1, bind_measured);
}

static void
bind_started(hwmon_t *h)
{
	hwmon_restore(h, REG_MEAS_CFG, 0);
	hwmon_wait(h, FIRST_MS, bind_waited);
}

static void
bind_start(hwmon_t *h)
{
	/* The upper bits are read-only in the chip, but not in QEMU. */
	hwmon_put_byte(h, REG_MEAS_CFG, h->config | MEAS_BOTH, bind_started);
}

static void
bind_shifts(hwmon_t *h)
{
	hwmon_put_byte(h, REG_CFG, 0, bind_start);
}

static void
bind_pressure(hwmon_t *h)
{
	hwmon_put_byte(h, REG_PRS_CFG, RATE_4, bind_shifts);
}

static void
bind_source(hwmon_t *h)
{
	/* The coefficients are for one of two temperature sensors. */
	hwmon_put_byte(h, REG_TMP_CFG, (h->data[0] & TMP_EXTERNAL) | RATE_4,
		       bind_pressure);
}

/* Linux says that chips without this bit show a wrong temperature, and has a
 * sequence that corrects it. The datasheet mentions neither. */
static void
bind_trimmed(hwmon_t *h)
{
	if ((h->data[0] & TRIMMED) == 0)
		hwmon_refuse(h, "needs a correction that the driver does not have");
	else
		hwmon_get(h, REG_COEF_SOURCE, 1, bind_source);
}

static void
bind_coefficients(hwmon_t *h)
{
	const udi_ubit8_t *b = h->data;
	udi_ubit32_t any = 0, all = 0xFF;
	unsigned i;

	for (i = 0; i < HWMON_DATA; i++) {
		any |= b[i];
		all &= b[i];
	}
	if (any == 0 || all == 0xFF) {
		hwmon_refuse(h, "has no calibration");
		return;
	}
	h->coef[C0] = hwmon_signed((udi_ubit32_t)b[0] << 4 | b[1] >> 4, 12);
	h->coef[C1] = hwmon_signed((udi_ubit32_t)b[1] << 8 | b[2], 12);
	h->coef[C00] = hwmon_signed((udi_ubit32_t)b[3] << 12 |
				    (udi_ubit32_t)b[4] << 4 | b[5] >> 4, 20);
	h->coef[C10] = hwmon_signed((udi_ubit32_t)b[5] << 16 |
				    (udi_ubit32_t)b[6] << 8 | b[7], 20);
	for (i = C01; i <= C30; i++)
		h->coef[i] = hwmon_signed((udi_ubit32_t)b[2 * i] << 8 |
					  b[2 * i + 1], 16);
	hwmon_get(h, REG_TRIMMED, 1, bind_trimmed);
}

static void
bind_ready(hwmon_t *h)
{
	h->config = h->data[0];
	if ((h->config & MEAS_READY) != MEAS_READY)
		hwmon_refuse(h, "does not get ready");
	else
		hwmon_get(h, REG_COEF, HWMON_DATA, bind_coefficients);
}

static void
bind_awake(hwmon_t *h)
{
	hwmon_get(h, REG_MEAS_CFG, 1, bind_ready);
}

static void
bind_reset(hwmon_t *h)
{
	hwmon_wait(h, RESET_MS, bind_awake);
}

static void
bind(hwmon_t *h)
{
	hwmon_put_byte(h, REG_RESET, RESET_SOFT, bind_reset);
}

/* ---- read ---------------------------------------------------------------------------- */

static udi_ubit32_t
kind(const hwmon_t *h)
{
	return h->channel == 0 ? HWMON_TEMPERATURE : HWMON_PRESSURE;
}

static void
got(hwmon_t *h)
{
	const udi_ubit8_t *b = h->data;
	const udi_sbit32_t *c = h->coef;
	udi_sbit32_t p = hwmon_signed((udi_ubit32_t)b[0] << 16 |
				      (udi_ubit32_t)b[1] << 8 | b[2], 24);
	udi_sbit32_t t = hwmon_signed((udi_ubit32_t)b[3] << 16 |
				      (udi_ubit32_t)b[4] << 8 | b[5], 24);
	udi_sbit32_t sum;

	if (t < -ONE || t > ONE || (h->channel == 1 && (p < -ONE || p > ONE))) {
		hwmon_value(h, 0, HWMON_RANGE);
		return;
	}
	if (h->channel == 0) {
		hwmon_value(h, c[C0] * 500 + scaled(c[C1] * 1000, t), 0);
		return;
	}
	/* In 0.001 Pa, less than 2^31 with any coefficients:
	 * c00 + p (c10 + p (c20 + p c30)) + t c01 + t p (c11 + p c21) */
	sum = c[C20] * 1000 + scaled(c[C30] * 1000, p);
	sum = c[C10] * 1000 + scaled(sum, p);
	sum = c[C00] * 1000 + scaled(sum, p);
	sum += scaled(c[C01] * 1000 +
		      scaled(c[C11] * 1000 + scaled(c[C21] * 1000, p), p), t);
	hwmon_value(h, sum, 0);
}

static void
read(hwmon_t *h)
{
	hwmon_get(h, REG_PRESSURE, 6, got);
}

const hwmon_family_t hwmon_dps310 = { bind, kind, read, NULL, NULL };
