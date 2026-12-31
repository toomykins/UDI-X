/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_pmbus/pmbus.h -- between pmbus.c, which has the UDI side and
 * what all PMBus chips have in common, and chips.c, which says what each chip
 * measures and how to recognise it.
 *
 * A step starts one transfer and names the step that goes on after it. The last
 * one of a chain ends it. If a transfer fails, pmbus.c ends the chain instead.
 */
#ifndef PMBUS_H
#define PMBUS_H

#define UDI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include "../common/i2c/i2c_client.h"
#include "../common/gio/gio_children.h"
#include "../common/hwmon/hwmon_gio.h"
#include "pmbus_gio.h"

/* Commands that PMBus defines for all chips */
#define PMBUS_PAGE		0x00
#define PMBUS_CLEAR_FAULTS	0x03
#define PMBUS_VOUT_MODE		0x20
#define PMBUS_FAN_CONFIG_1_2	0x3A
#define PMBUS_FAN_COMMAND_1	0x3B
#define PMBUS_VOUT_OV_WARN	0x42
#define PMBUS_VOUT_UV_WARN	0x43
#define PMBUS_IOUT_OC_FAULT	0x46
#define PMBUS_IOUT_OC_WARN	0x4A
#define PMBUS_OT_WARN		0x51
#define PMBUS_VIN_OV_WARN	0x57
#define PMBUS_VIN_UV_WARN	0x58
#define PMBUS_PIN_OP_WARN	0x6B
#define PMBUS_STATUS_WORD	0x79
#define PMBUS_READ_VIN		0x88
#define PMBUS_READ_IIN		0x89
#define PMBUS_READ_VOUT		0x8B
#define PMBUS_READ_IOUT		0x8C
#define PMBUS_READ_TEMPERATURE_1 0x8D
#define PMBUS_READ_TEMPERATURE_2 0x8E
#define PMBUS_READ_TEMPERATURE_3 0x8F
#define PMBUS_READ_FAN_SPEED_1	0x90
#define PMBUS_READ_POUT		0x96
#define PMBUS_READ_PIN		0x97
#define PMBUS_REVISION		0x98
#define PMBUS_MFR_ID		0x99
#define PMBUS_MFR_MODEL		0x9A
#define PMBUS_MFR_REVISION	0x9B
#define PMBUS_IC_DEVICE_ID	0xAD

#define VOUT_MODE_FORMAT	0xE0	/* 0: linear, 0x40: direct */
#define VOUT_MODE_EXPONENT	0x1F
#define VOUT_MODE_DIRECT	0x40
#define FAN_CONFIG_ENABLED	0x80	/* of fan 1 */
#define FAN_CONFIG_SPEED	0x40

#define PMBUS_CHANNELS		23	/* the most a chip has */
#define PMBUS_FANS		6
#define PMBUS_DATA		(1 + I2C_GIO_BLOCK_MAX)

typedef struct pmbus pmbus_t;
typedef void pmbus_step_t(pmbus_t *h);

/*
 * How a chip writes a number. DIRECT is Y = (m * X + b) * 10^R in volts,
 * amperes, watts, degrees or revolutions per minute. Where a current is
 * measured as the voltage over a resistor, m is for one of 1 milliohm.
 */
typedef struct {
	udi_ubit16_t	m;		/* 0: linear, with VOUT_MODE */
	udi_ubit16_t	b;		/* 0 unless R is negative */
	udi_sbit8_t	R;
	udi_boolean_t	shunt;
	udi_boolean_t	is_signed;
	udi_ubit16_t	lowest, highest;	/* that a limit can be */
	udi_ubit16_t	broken;		/* 0, or what a missing sensor reads as */
} pmbus_format_t;

typedef struct {
	udi_ubit8_t	quantity;	/* HWMON_xxx */
	udi_ubit8_t	command;
	udi_ubit8_t	low, high;	/* limits that only warn, or 0 */
	const pmbus_format_t *format;	/* with h->variant as index */
} pmbus_sensor_t;

typedef struct {
	const char	*compatible;
	pmbus_step_t	*bind;	/* ends with pmbus_found() or _refuse() */
	udi_ubit8_t	pages;	/* 1: it has no PAGE command */
	udi_boolean_t	pause;	/* it needs a moment after each transfer */
	const void	*detail;	/* for bind */
} pmbus_chip_t;

struct pmbus {
	i2c_client_t	c;		/* first: i2c_client.h */
	gio_children_t	g;
	gio_child_t	child[1];
	const pmbus_chip_t *chip;
	udi_boolean_t	enumerated;
	udi_mgmt_cb_t	*unbind;

	struct {
		const pmbus_sensor_t *sensor;
		udi_ubit8_t	page;
	} channel[PMBUS_CHANNELS];
	udi_ubit32_t	channels;
	udi_ubit8_t	variant;
	udi_ubit32_t	shunt;		/* microohms */
	udi_ubit8_t	attr[4];	/* the same, as attributes have it */

	/* the transfer */
	pmbus_step_t	*next;
	udi_status_t	status;
	udi_ubit32_t	address, n_out, n_in;
	udi_boolean_t	pausing;
	udi_ubit8_t	bytes[1 + PMBUS_DATA];	/* the command, then data */
	udi_ubit8_t	*data;		/* the latter */

	/* the request */
	const pmbus_sensor_t *sensor;
	udi_ubit8_t	page;
	udi_ubit8_t	command;
	udi_sbit32_t	exponent;	/* of a linear number */
	udi_boolean_t	setting;
	udi_sbit32_t	value;
	udi_ubit32_t	mode;
	udi_ubit16_t	raw;
	udi_ubit8_t	reply[8];

	/* What to put back at unbind, the last first */
	struct {
		udi_ubit8_t	page, command, n;
		udi_ubit16_t	value;
	} restore[2 * PMBUS_FANS];
	udi_ubit8_t	n_restore;
	udi_ubit8_t	fans_saved;	/* a bit for each page */
	udi_ubit8_t	fans_speed;	/* likewise: the firmware had set
					 * FAN_CONFIG_SPEED */

	udi_ubit16_t	config;		/* chips.c, during bind. Then: of a fan */
};

/* Send a command and read or write n bytes of data. */
void pmbus_get(pmbus_t *h, unsigned command, udi_ubit32_t n, pmbus_step_t *next);
void pmbus_put(pmbus_t *h, unsigned command, udi_ubit32_t n, pmbus_step_t *next);
void pmbus_put_value(pmbus_t *h, unsigned command, udi_ubit32_t n, unsigned value,
		     pmbus_step_t *next);
/* A Block Read: data[0] is the length, and that many bytes follow. */
void pmbus_get_block(pmbus_t *h, unsigned command, pmbus_step_t *next);
/* What comes next is about this page. */
void pmbus_page(pmbus_t *h, unsigned page, pmbus_step_t *next);
void pmbus_wait(pmbus_t *h, udi_ubit32_t ms, pmbus_step_t *next);

udi_ubit16_t pmbus_word(const pmbus_t *h);	/* the data as such */
void pmbus_restore(pmbus_t *h, unsigned page, unsigned command, unsigned n,
		   unsigned value);
void pmbus_add(pmbus_t *h, unsigned page, const pmbus_sensor_t *sensor);

void pmbus_found(pmbus_t *h);
void pmbus_refuse(pmbus_t *h, const char *why);

/* n * mul / div, to the nearest, or the end of the range. div is not 0. */
udi_sbit32_t pmbus_ratio(udi_sbit32_t n, udi_ubit32_t mul, udi_ubit32_t div);
/* From the chip's numbers to thousandths and back. */
udi_sbit32_t pmbus_decode(const pmbus_t *h, unsigned raw);
udi_sbit32_t pmbus_encode(const pmbus_t *h, udi_sbit32_t value);

extern const pmbus_chip_t pmbus_chips[];	/* ends with a NULL name */

#endif
