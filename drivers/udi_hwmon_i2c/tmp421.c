/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_hwmon_i2c/tmp421.c -- TI TMP421, TMP422 and TMP423. Channel 0 is
 * the chip itself, the others are diodes elsewhere. A value has 12 bits, 1/16
 * degree, and is a signed number or, with the RANGE bit, counts from -64
 * degrees.
 */

#include "hwmon.h"

#define REG_HIGH	0x00		/* with the low byte after it */
#define REG_CONFIG1	0x09
#define REG_CONFIG2	0x0A
#define REG_MAKER	0xFE
#define REG_ID		0xFF

#define LOW_OPEN	0x01		/* no diode */
#define LOW_PVLD	0x02		/* the supply was too low */
#define CONFIG1_RANGE	0x04
#define CONFIG1_SD	0x40
#define MAKER_TI	0x55

#define CONVERSION_MS	550		/* four channels, 130 ms each at most */

static void
bind_settled(hwmon_t *h)
{
	if (h->changed)
		hwmon_wait(h, CONVERSION_MS, hwmon_found);
	else
		hwmon_found(h);
}

static void
bind_config2(hwmon_t *h)
{
	/* Bits 3 to 6 enable the channels. */
	unsigned was = h->data[0], want;

	want = was | (((1U << h->chip->channels) - 1) << 3);
	if (want == was) {
		bind_settled(h);
		return;
	}
	h->changed = TRUE;
	hwmon_restore(h, REG_CONFIG2, was);
	hwmon_put_byte(h, REG_CONFIG2, want, bind_settled);
}

static void
bind_running(hwmon_t *h)
{
	hwmon_get(h, REG_CONFIG2, 1, bind_config2);
}

static void
bind_config1(hwmon_t *h)
{
	unsigned was = h->data[0];

	/* The range is the firmware's choice. */
	h->extended = (was & CONFIG1_RANGE) != 0;
	if ((was & CONFIG1_SD) == 0) {
		bind_running(h);
		return;
	}
	h->changed = TRUE;
	hwmon_restore(h, REG_CONFIG1, was);
	hwmon_put_byte(h, REG_CONFIG1, was & ~CONFIG1_SD, bind_running);
}

static void
bind_id(hwmon_t *h)
{
	if (h->data[0] != h->chip->id)
		hwmon_refuse(h, "is another chip");
	else
		hwmon_get(h, REG_CONFIG1, 1, bind_config1);
}

static void
bind_maker(hwmon_t *h)
{
	if (h->data[0] != MAKER_TI)
		hwmon_refuse(h, "is another chip");
	else
		hwmon_get(h, REG_ID, 1, bind_id);
}

static void
bind(hwmon_t *h)
{
	hwmon_get(h, REG_MAKER, 1, bind_maker);
}

static udi_ubit32_t
kind(const hwmon_t *h)
{
	(void)h;
	return HWMON_TEMPERATURE;
}

static void
got(hwmon_t *h)
{
	udi_ubit32_t raw = (udi_ubit32_t)h->data[0] << 4 | h->data[1] >> 4;
	udi_sbit32_t sixteenths = h->extended ?
		(udi_sbit32_t)raw - 64 * 16 : hwmon_signed(raw, 12);

	hwmon_value(h, hwmon_ratio(sixteenths, 125, 2),
		    h->data[1] & (LOW_OPEN | LOW_PVLD) ? HWMON_FAULT : 0);
}

static void
read(hwmon_t *h)
{
	hwmon_get(h, REG_HIGH + h->channel, 2, got);
}

const hwmon_family_t hwmon_tmp421 = { bind, kind, read, NULL, NULL };
