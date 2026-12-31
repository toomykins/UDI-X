/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_hwmon_i2c/emc141x.c -- Microchip EMC1413 and EMC1414. Channel 0
 * is the chip itself, the others are diodes elsewhere. A value has a register
 * for whole degrees and one for eighths, in its upper bits. It counts from 0
 * or, with the RANGE bit, from -64 degrees. Each transfer moves one byte.
 */

#include "hwmon.h"

#define REG_CONFIG	0x03
#define REG_FAULTS	0x1B		/* reading clears it */
#define REG_ID		0xFD
#define REG_MAKER	0xFE

#define CONFIG_RANGE	0x04
#define CONFIG_STOP	0x40
#define MAKER		0x5D

#define CONVERSION_MS	300		/* 150 is typical */

static const struct {
	udi_ubit8_t	high, low;	/* whole degrees, eighths */
	struct {
		udi_ubit8_t	high, low;
	} limit[2];			/* low is 0 if there is none */
} reg[4] = {
	{ 0x00, 0x29, { { 0x06, 0 }, { 0x05, 0 } } },
	{ 0x01, 0x10, { { 0x08, 0x14 }, { 0x07, 0x13 } } },
	{ 0x23, 0x24, { { 0x16, 0x18 }, { 0x15, 0x17 } } },
	{ 0x2A, 0x2B, { { 0x2D, 0x2F }, { 0x2C, 0x2E } } }
};
#define LIMIT(h)	reg[(h)->channel].limit[(h)->high ? 1 : 0]

/* ---- bind --------------------------------------------------------------------------- */

static void
bind_started(hwmon_t *h)
{
	hwmon_wait(h, CONVERSION_MS, hwmon_found);
}

static void
bind_config(hwmon_t *h)
{
	unsigned was = h->data[0];

	/* The range is the firmware's choice, as the limits depend on it. */
	h->extended = (was & CONFIG_RANGE) != 0;
	if ((was & CONFIG_STOP) == 0) {
		hwmon_found(h);
		return;
	}
	hwmon_restore(h, REG_CONFIG, was);
	hwmon_put_byte(h, REG_CONFIG, was & ~CONFIG_STOP, bind_started);
}

static void
bind_id(hwmon_t *h)
{
	if (h->data[0] != h->chip->id)
		hwmon_refuse(h, "is another chip");
	else
		hwmon_get(h, REG_CONFIG, 1, bind_config);
}

static void
bind_maker(hwmon_t *h)
{
	if (h->data[0] != MAKER)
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
	return HWMON_TEMPERATURE | HWMON_LIMIT_LOW | HWMON_LIMIT_HIGH;
}

/* h->raw has the whole degrees, the last byte read the eighths. */
static udi_sbit32_t
temperature(const hwmon_t *h)
{
	udi_sbit32_t eighths = (udi_sbit32_t)h->raw * 8 + (h->data[0] >> 5);

	return (eighths - (h->extended ? 64 * 8 : 0)) * 125;
}

/* ---- read ---------------------------------------------------------------------------- */

static void
got_faults(hwmon_t *h)
{
	unsigned bit = 1U << h->channel;

	/* Keep those of the other channels for them. */
	h->faults = (udi_ubit8_t)(h->faults | h->data[0]);
	hwmon_value(h, h->value, h->faults & bit ? HWMON_FAULT : 0);
	h->faults = (udi_ubit8_t)(h->faults & ~bit);
}

static void
got_low(hwmon_t *h)
{
	h->value = temperature(h);
	if (h->channel == 0)
		hwmon_value(h, h->value, 0);
	else
		hwmon_get(h, REG_FAULTS, 1, got_faults);
}

static void
got_high(hwmon_t *h)
{
	/* The chip keeps the low byte that belongs to this one. */
	h->raw = h->data[0];
	hwmon_get(h, reg[h->channel].low, 1, got_low);
}

static void
read(hwmon_t *h)
{
	hwmon_get(h, reg[h->channel].high, 1, got_high);
}

/* ---- limits ---------------------------------------------------------------------------- */

static void
got_limit(hwmon_t *h)
{
	hwmon_limit(h, temperature(h));
}

static void
got_limit_high(hwmon_t *h)
{
	h->raw = h->data[0];
	if (LIMIT(h).low != 0) {
		hwmon_get(h, LIMIT(h).low, 1, got_limit);
		return;
	}
	h->data[0] = 0;
	got_limit(h);
}

static void
limit(hwmon_t *h)
{
	hwmon_get(h, LIMIT(h).high, 1, got_limit_high);
}

static void
written(hwmon_t *h)
{
	hwmon_done(h, UDI_OK);
}

static void
written_high(hwmon_t *h)
{
	hwmon_put_byte(h, LIMIT(h).low, h->raw, written);
}

static void
set_limit(hwmon_t *h)
{
	/* The standard range ends at 127.875 degrees. */
	udi_sbit32_t lowest = h->extended ? -64000L : 0;
	udi_sbit32_t highest = h->extended ? 191875L : 127875L;
	udi_ubit32_t eighths;

	if (LIMIT(h).low == 0)
		highest -= 875;
	if (h->value < lowest || h->value > highest) {
		hwmon_done(h, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (LIMIT(h).low == 0)
		eighths = (udi_ubit32_t)hwmon_ratio(h->value - lowest, 1, 1000) * 8;
	else
		eighths = (udi_ubit32_t)hwmon_ratio(h->value - lowest, 1, 125);
	h->raw = (udi_ubit16_t)((eighths & 7) << 5);
	hwmon_put_byte(h, LIMIT(h).high, (unsigned)(eighths >> 3),
		       LIMIT(h).low != 0 ? written_high : written);
}

const hwmon_family_t hwmon_emc141x = { bind, kind, read, limit, set_limit };
