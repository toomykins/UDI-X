/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_hwmon_i2c/lsm303.c -- the magnetometer of an ST LSM303DLHC, which
 * is a slave of its own. Channels 0 to 2 are X, Y and Z. 12-bit numbers, with
 * fewer to the gauss (100 microtesla) for Z.
 */

#include "hwmon.h"

#define REG_CRA		0x00
#define REG_CRB		0x01
#define REG_MR		0x02
#define REG_OUT		0x03		/* X, Z, Y, the high byte first */
#define REG_ID		0x0A

#define CRA_15HZ	0x10
#define CRB_1300MG	0x20		/* up to 1.3 gauss: the finest */
#define MR_RUN		0x00
#define LSB_XY		1100		/* per gauss */
#define LSB_Z		980

#define FIRST_MS	150		/* two periods */

static void
bind_started(hwmon_t *h)
{
	hwmon_wait(h, FIRST_MS, hwmon_found);
}

static void
bind_gain(hwmon_t *h)
{
	hwmon_put_byte(h, REG_MR, MR_RUN, bind_started);
}

static void
bind_rate(hwmon_t *h)
{
	hwmon_put_byte(h, REG_CRB, CRB_1300MG, bind_gain);
}

static void
bind_mode(hwmon_t *h)
{
	hwmon_restore(h, REG_MR, h->data[0]);
	hwmon_put_byte(h, REG_CRA, CRA_15HZ, bind_rate);
}

static void
bind_id(hwmon_t *h)
{
	if (h->data[0] != 0x48 || h->data[1] != 0x34 || h->data[2] != 0x33)
		hwmon_refuse(h, "is another chip");
	else
		hwmon_get(h, REG_MR, 1, bind_mode);
}

static void
bind(hwmon_t *h)
{
	hwmon_get(h, REG_ID, 3, bind_id);
}

static udi_ubit32_t
kind(const hwmon_t *h)
{
	(void)h;
	return HWMON_MAGNETIC;
}

static void
got(hwmon_t *h)
{
	static const udi_ubit8_t at[3] = { 0, 4, 2 };
	const udi_ubit8_t *b = h->data + at[h->channel];
	udi_sbit32_t raw = hwmon_signed((udi_ubit32_t)b[0] << 8 | b[1], 16);

	if (raw < -2048 || raw > 2047)
		hwmon_value(h, 0, HWMON_RANGE);
	else
		hwmon_value(h, hwmon_ratio(raw, 100000L,
					   h->channel == 2 ? LSB_Z : LSB_XY), 0);
}

/* All six bytes, for the chip updates none until the last is read. */
static void
read(hwmon_t *h)
{
	hwmon_get(h, REG_OUT, 6, got);
}

const hwmon_family_t hwmon_lsm303 = { bind, kind, read, NULL, NULL };
