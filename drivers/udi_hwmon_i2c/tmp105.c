/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_hwmon_i2c/tmp105.c -- TI TMP105. Four registers: temperature,
 * configuration and two limits. Temperatures have 16 bits, 1/256 degree, of
 * which the lowest four are 0.
 */

#include "hwmon.h"

#define REG_TEMP	0
#define REG_CONFIG	1
#define REG_LIMIT(high)	((high) ? 3 : 2)

#define CONFIG_SD	0x01		/* shut down */
#define CONFIG_12BIT	0x60
#define CONFIG_OS	0x80		/* starts one conversion */

#define CONVERSION_MS	300		/* with 12 bits, at most */

static void
bind_check(hwmon_t *h)
{
	if ((h->data[0] & ~CONFIG_OS) != h->config)
		hwmon_refuse(h, "does not keep its configuration");
	else
		hwmon_wait(h, CONVERSION_MS, hwmon_found);
}

static void
bind_written(hwmon_t *h)
{
	hwmon_get(h, REG_CONFIG, 1, bind_check);
}

/* The chip has no ID. */
static void
bind_config(hwmon_t *h)
{
	unsigned was = h->data[0] & ~CONFIG_OS;

	/* The thermostat bits are the firmware's. */
	h->config = (udi_ubit8_t)((was & ~CONFIG_SD) | CONFIG_12BIT);
	if (h->config == was) {
		hwmon_found(h);
		return;
	}
	hwmon_restore(h, REG_CONFIG, was);
	hwmon_put_byte(h, REG_CONFIG, h->config, bind_written);
}

static void
bind(hwmon_t *h)
{
	hwmon_get(h, REG_CONFIG, 1, bind_config);
}

static udi_ubit32_t
kind(const hwmon_t *h)
{
	(void)h;
	return HWMON_TEMPERATURE | HWMON_LIMIT_LOW | HWMON_LIMIT_HIGH;
}

static udi_sbit32_t
temperature(const hwmon_t *h)
{
	udi_ubit32_t raw = (udi_ubit32_t)h->data[0] << 8 | h->data[1];

	return hwmon_ratio(hwmon_signed(raw >> 4, 12), 125, 2);
}

static void got(hwmon_t *h) { hwmon_value(h, temperature(h), 0); }
static void got_limit(hwmon_t *h) { hwmon_limit(h, temperature(h)); }
static void written(hwmon_t *h) { hwmon_done(h, UDI_OK); }

static void
read(hwmon_t *h)
{
	hwmon_get(h, REG_TEMP, 2, got);
}

static void
limit(hwmon_t *h)
{
	hwmon_get(h, REG_LIMIT(h->high), 2, got_limit);
}

static void
set_limit(hwmon_t *h)
{
	udi_sbit32_t raw;

	if (h->value < -128000L || h->value > 127937L) {
		hwmon_done(h, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	raw = hwmon_ratio(h->value, 2, 125) * 16;
	h->data[0] = (udi_ubit8_t)((udi_ubit32_t)raw >> 8);
	h->data[1] = (udi_ubit8_t)raw;
	hwmon_put(h, REG_LIMIT(h->high), 2, written);
}

const hwmon_family_t hwmon_tmp105 = { bind, kind, read, limit, set_limit };
