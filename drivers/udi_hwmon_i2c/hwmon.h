/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_hwmon_i2c/hwmon.h -- between hwmon.c, which has the UDI side, and
 * a file for each family of chips.
 *
 * A family's function starts one transfer and names the function that goes on
 * after it. The last one of a chain ends it. If a transfer fails, hwmon.c ends
 * the chain instead.
 */
#ifndef HWMON_H
#define HWMON_H

#define UDI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include "../common/i2c/i2c_client.h"
#include "../common/gio/gio_children.h"
#include "../common/hwmon/hwmon_gio.h"

#define HWMON_DATA	18		/* the longest read */

typedef struct hwmon hwmon_t;
typedef void hwmon_step_t(hwmon_t *h);

typedef struct {
	hwmon_step_t	*bind;		/* ends with hwmon_found() or _refuse() */
	/* The rest are for h->channel. */
	udi_ubit32_t	(*kind)(const hwmon_t *h);	/* as OP_CHANNEL returns */
	hwmon_step_t	*read;		/* ends with hwmon_value() */
	/* NULL if there are none. For h->high */
	hwmon_step_t	*limit;		/* ends with hwmon_limit() */
	hwmon_step_t	*set_limit;	/* to h->value, ends with hwmon_done() */
} hwmon_family_t;

typedef struct {
	const char	*compatible;
	const hwmon_family_t *family;
	udi_ubit8_t	channels;
	udi_ubit8_t	id;
} hwmon_chip_t;

struct hwmon {
	i2c_client_t	c;		/* first: i2c_client.h */
	gio_children_t	g;
	gio_child_t	child[1];
	const hwmon_chip_t *chip;
	udi_boolean_t	enumerated;
	hwmon_step_t	*next;
	udi_mgmt_cb_t	*unbind;

	/* the request */
	udi_ubit32_t	channel;
	udi_boolean_t	high;
	udi_sbit32_t	value;
	udi_ubit8_t	reply[8];

	/* The register number, and what is read or written */
	udi_ubit8_t	bytes[1 + HWMON_DATA];
	udi_ubit8_t	*data;		/* the latter */

	/* Registers to put back at unbind */
	struct {
		udi_ubit8_t	reg, value;
	} restore[2];
	udi_ubit8_t	n_restore;

	/* the family's */
	udi_ubit8_t	config;
	udi_boolean_t	changed;
	udi_boolean_t	extended;	/* values count from -64 degrees */
	udi_ubit16_t	raw;
	udi_ubit8_t	faults;
	udi_sbit32_t	coef[9];
};

/* Read or write n bytes from a register on, or wait. */
void hwmon_get(hwmon_t *h, unsigned reg, udi_ubit32_t n, hwmon_step_t *next);
void hwmon_put(hwmon_t *h, unsigned reg, udi_ubit32_t n, hwmon_step_t *next);
void hwmon_put_byte(hwmon_t *h, unsigned reg, unsigned value, hwmon_step_t *next);
void hwmon_wait(hwmon_t *h, udi_ubit32_t ms, hwmon_step_t *next);
void hwmon_restore(hwmon_t *h, unsigned reg, unsigned value);

void hwmon_found(hwmon_t *h);
void hwmon_refuse(hwmon_t *h, const char *why);
void hwmon_value(hwmon_t *h, udi_sbit32_t value, udi_ubit32_t flags);
void hwmon_limit(hwmon_t *h, udi_sbit32_t value);
void hwmon_done(hwmon_t *h, udi_status_t st);

/* n * mul / div to the nearest. The product must have 31 bits, div is > 0. */
udi_sbit32_t hwmon_ratio(udi_sbit32_t n, udi_sbit32_t mul, udi_sbit32_t div);
/* The number in the lowest bits of a word */
udi_sbit32_t hwmon_signed(udi_ubit32_t word, unsigned bits);

extern const hwmon_family_t hwmon_tmp105, hwmon_tmp421, hwmon_emc141x,
	hwmon_dps310, hwmon_lsm303;

#endif
