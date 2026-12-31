/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_pmbus/chips.c -- the chips: how to recognise each, what it
 * measures on which page, and its numbers. PROVENANCE.md has the sources.
 *
 * Only limits that warn are listed. Those for faults switch supplies off.
 */

#include "pmbus.h"

#define ANY16		TRUE, 0x8000, 0x7FFF

/* ---- Renesas digital multiphase regulators ------------------------------------------- */

static const pmbus_format_t
	volt_10mv[] = { { 1, 0, 2, FALSE, ANY16, 0 } },
	volt_1mv[] = { { 1, 0, 3, FALSE, ANY16, 0 } },
	ampere_10ma[] = { { 1, 0, 2, FALSE, ANY16, 0 } },
	ampere_100ma[] = { { 1, 0, 1, FALSE, ANY16, 0 } },
	watt_1[] = { { 1, 0, 0, FALSE, ANY16, 0 } },
	degree_1[] = { { 1, 0, 0, FALSE, ANY16, 0 } },
	/* those of the types for high voltage */
	volt_100mv[] = { { 1, 0, 1, FALSE, ANY16, 0 } },
	volt_5mv[] = { { 2, 0, 2, FALSE, ANY16, 0 } },
	ampere_5ma[] = { { 2, 0, 2, FALSE, ANY16, 0 } },
	watt_5[] = { { 2, 0, -1, FALSE, ANY16, 0 } };

#define VIN(format) \
	{ HWMON_VOLTAGE, PMBUS_READ_VIN, PMBUS_VIN_UV_WARN, PMBUS_VIN_OV_WARN, format }
#define TEMPERATURE(format) \
	{ HWMON_TEMPERATURE, PMBUS_READ_TEMPERATURE_1, 0, PMBUS_OT_WARN, format }

static const pmbus_sensor_t dmpvr[] = {
	VIN(volt_10mv),
	{ HWMON_VOLTAGE, PMBUS_READ_VOUT, 0, 0, volt_1mv },
	{ HWMON_CURRENT, PMBUS_READ_IIN, 0, 0, ampere_10ma },
	{ HWMON_CURRENT, PMBUS_READ_IOUT, 0, 0, ampere_100ma },
	{ HWMON_POWER, PMBUS_READ_PIN, 0, 0, watt_1 },
	{ HWMON_POWER, PMBUS_READ_POUT, 0, 0, watt_1 },
	TEMPERATURE(degree_1),
	{ HWMON_TEMPERATURE, PMBUS_READ_TEMPERATURE_2, 0, 0, degree_1 },
	{ HWMON_TEMPERATURE, PMBUS_READ_TEMPERATURE_3, 0, 0, degree_1 }
}, dmpvr_hv[] = {
	VIN(volt_100mv),
	{ HWMON_VOLTAGE, PMBUS_READ_VOUT, 0, 0, volt_5mv },
	{ HWMON_CURRENT, PMBUS_READ_IIN, 0, 0, ampere_5ma },
	{ HWMON_CURRENT, PMBUS_READ_IOUT, 0, 0, ampere_100ma },
	{ HWMON_POWER, PMBUS_READ_PIN, 0, 0, watt_5 },
	{ HWMON_POWER, PMBUS_READ_POUT, 0, 0, watt_5 },
	TEMPERATURE(degree_1),
	{ HWMON_TEMPERATURE, PMBUS_READ_TEMPERATURE_2, 0, 0, degree_1 },
	{ HWMON_TEMPERATURE, PMBUS_READ_TEMPERATURE_3, 0, 0, degree_1 }
};
#define DMPVR_SENSORS	9
#define DMPVR_VIN	0		/* indices of what only page 0 has */
#define DMPVR_TEMPERATURE_2 7

static void
dmpvr_mode(pmbus_t *h)
{
	const pmbus_sensor_t *sensors = h->chip->detail;
	unsigned page, i;

	/* The numbers above are for this mode only. */
	if (h->data[0] != VOUT_MODE_DIRECT) {
		pmbus_refuse(h, "is another chip, or set up for other numbers");
		return;
	}
	for (page = 0; page < h->chip->pages; page++)
		for (i = 0; i < DMPVR_SENSORS; i++)
			if (page == 0 || (i != DMPVR_VIN && i != DMPVR_TEMPERATURE_2))
				pmbus_add(h, page, &sensors[i]);
	pmbus_found(h);
}

static void
dmpvr_revision(pmbus_t *h)
{
	if (h->data[0] != 0x33)			/* 1.3, parts I and II */
		pmbus_refuse(h, "is another chip");
	else
		pmbus_get(h, PMBUS_VOUT_MODE, 1, dmpvr_mode);
}

static void
dmpvr_paged(pmbus_t *h)
{
	pmbus_get(h, PMBUS_REVISION, 1, dmpvr_revision);
}

static void
dmpvr_bind(pmbus_t *h)
{
	pmbus_page(h, 0, dmpvr_paged);
}

/* ---- ADM1266, sequencer for 17 supplies ------------------------------------------------ */

static const pmbus_format_t linear[] = { { 0, 0, 0, FALSE, FALSE, 0, 0xFFFF, 0 } };
static const pmbus_sensor_t adm1266_vout = {
	HWMON_VOLTAGE, PMBUS_READ_VOUT, PMBUS_VOUT_UV_WARN, PMBUS_VOUT_OV_WARN, linear
};

static void
adm1266_id(pmbus_t *h)
{
	unsigned page;

	if (h->data[0] != 3 || h->data[1] != 0x41 || h->data[2] != 0x12 ||
	    h->data[3] != 0x66) {
		pmbus_refuse(h, "is another chip");
		return;
	}
	for (page = 0; page < h->chip->pages; page++)
		pmbus_add(h, page, &adm1266_vout);
	pmbus_found(h);
}

static void
adm1266_bind(pmbus_t *h)
{
	pmbus_get_block(h, PMBUS_IC_DEVICE_ID, adm1266_id);
}

/* ---- ADM1272, hot swap controller -------------------------------------------------------- */

#define ADM1272_PMON_CONTROL	0xD3	/* byte */
#define CONTROL_CONVERT		0x01
#define ADM1272_PMON_CONFIG	0xD4	/* word */
#define CONFIG_CURRENT_30MV	0x0001	/* else 15 mV over the shunt */
#define CONFIG_VOUT		0x0002
#define CONFIG_VIN		0x0004
#define CONFIG_TEMPERATURE	0x0008
#define CONFIG_CONTINUOUS	0x0010	/* else it measures once and stops */
#define CONFIG_100V		0x0020	/* else 60 V */
#define CONFIG_WANTED		(CONFIG_VOUT | CONFIG_VIN | CONFIG_TEMPERATURE | \
				 CONFIG_CONTINUOUS)

#define ADM1272_CONVERSION_MS	50	/* 128 times 160 + 87 + 87 us */

#define BITS12		TRUE, 0, 0x0FFF
#define BITS15		TRUE, 0, 0x7FFF

/* The index has bit 0 for 30 mV and bit 1 for 100 V. */
static const pmbus_format_t
	adm1272_volt[4] = {
		{ 6770, 0, -2, FALSE, BITS12, 0 }, { 6770, 0, -2, FALSE, BITS12, 0 },
		{ 4062, 0, -2, FALSE, BITS12, 0 }, { 4062, 0, -2, FALSE, BITS12, 0 }
	},
	adm1272_ampere[4] = {
		{ 1326, 20480, -1, TRUE, BITS12, 0 }, { 663, 20480, -1, TRUE, BITS12, 0 },
		{ 1326, 20480, -1, TRUE, BITS12, 0 }, { 663, 20480, -1, TRUE, BITS12, 0 }
	},
	adm1272_watt[4] = {
		{ 3512, 0, -2, TRUE, BITS15, 0 }, { 17561, 0, -3, TRUE, BITS15, 0 },
		{ 21071, 0, -3, TRUE, BITS15, 0 }, { 10535, 0, -3, TRUE, BITS15, 0 }
	},
	adm1272_degree[4] = {
		{ 42, 31871, -1, FALSE, BITS12, 0 }, { 42, 31871, -1, FALSE, BITS12, 0 },
		{ 42, 31871, -1, FALSE, BITS12, 0 }, { 42, 31871, -1, FALSE, BITS12, 0 }
	};

static const pmbus_sensor_t
	adm1272_vin = VIN(adm1272_volt),
	adm1272_vout = { HWMON_VOLTAGE, PMBUS_READ_VOUT, PMBUS_VOUT_UV_WARN,
			 PMBUS_VOUT_OV_WARN, adm1272_volt },
	adm1272_iout = { HWMON_CURRENT, PMBUS_READ_IOUT, 0, PMBUS_IOUT_OC_WARN,
			 adm1272_ampere },
	adm1272_pin = { HWMON_POWER, PMBUS_READ_PIN, 0, PMBUS_PIN_OP_WARN,
			adm1272_watt },
	adm1272_temperature = TEMPERATURE(adm1272_degree);

static void
adm1272_running(pmbus_t *h)
{
	h->variant = (udi_ubit8_t)((h->config & CONFIG_CURRENT_30MV ? 1 : 0) |
				   (h->config & CONFIG_100V ? 2 : 0));
	if (h->config & CONFIG_VIN)
		pmbus_add(h, 0, &adm1272_vin);
	if (h->config & CONFIG_VOUT)
		pmbus_add(h, 0, &adm1272_vout);
	pmbus_add(h, 0, &adm1272_iout);
	pmbus_add(h, 0, &adm1272_pin);
	if (h->config & CONFIG_TEMPERATURE)
		pmbus_add(h, 0, &adm1272_temperature);
	pmbus_found(h);
}

static void
adm1272_started(pmbus_t *h)
{
	pmbus_wait(h, ADM1272_CONVERSION_MS, adm1272_running);
}

static void
adm1272_configured(pmbus_t *h)
{
	pmbus_put_value(h, ADM1272_PMON_CONTROL, 1, CONTROL_CONVERT, adm1272_started);
}

static void
adm1272_stopped(pmbus_t *h)
{
	h->config |= CONFIG_WANTED;
	pmbus_put_value(h, ADM1272_PMON_CONFIG, 2, h->config, adm1272_configured);
}

static void
adm1272_control(pmbus_t *h)
{
	unsigned was = h->data[0];

	if (h->c.read_only || ((h->config & CONFIG_WANTED) == CONFIG_WANTED &&
			       (was & CONTROL_CONVERT))) {
		adm1272_running(h);
		return;
	}
	/* The configuration may only change while it does not measure. */
	pmbus_restore(h, 0, ADM1272_PMON_CONTROL, 1, was);
	pmbus_restore(h, 0, ADM1272_PMON_CONFIG, 2, h->config);
	pmbus_restore(h, 0, ADM1272_PMON_CONTROL, 1, 0);
	pmbus_put_value(h, ADM1272_PMON_CONTROL, 1, 0, adm1272_stopped);
}

static void
adm1272_config(pmbus_t *h)
{
	h->config = pmbus_word(h);
	pmbus_get(h, ADM1272_PMON_CONTROL, 1, adm1272_control);
}

/* The model has a suffix for the revision. */
static udi_boolean_t
begins(const pmbus_t *h, const char *text)
{
	udi_size_t n = udi_strlen(text);

	return h->data[0] >= n && udi_memcmp(h->data + 1, text, n) == 0;
}

static void
adm1272_model(pmbus_t *h)
{
	if (!begins(h, "ADM1272"))
		pmbus_refuse(h, "is another chip");
	else
		pmbus_get(h, ADM1272_PMON_CONFIG, 2, adm1272_config);
}

static void
adm1272_maker(pmbus_t *h)
{
	if (!begins(h, "ADI"))
		pmbus_refuse(h, "is another chip");
	else
		pmbus_get_block(h, PMBUS_MFR_MODEL, adm1272_model);
}

static void
adm1272_bind(pmbus_t *h)
{
	pmbus_get_block(h, PMBUS_MFR_ID, adm1272_maker);
}

/* ---- Maxim, common ------------------------------------------------------------------------ */

#define MAXIM		0x4D

typedef struct {
	udi_ubit8_t	model;
	pmbus_step_t	*look;		/* at the first of these pages */
	udi_ubit8_t	pages;
	pmbus_step_t	*looked;	/* at all */
} maxim_t;

/* 327.67 degrees is beyond any sensor of these chips. */
static const pmbus_format_t centidegree[] = { { 1, 0, 2, FALSE, ANY16, 0x7FFF } };
static const pmbus_sensor_t maxim_temperature = TEMPERATURE(centidegree);

/* With both chips the board decides what a page is for, and the firmware has
 * told the chip. Look at one page after the other. */
static void
maxim_next(pmbus_t *h)
{
	const maxim_t *maxim = h->chip->detail;

	if (++h->page < maxim->pages)
		pmbus_page(h, h->page, maxim->look);
	else
		maxim->looked(h);
}

static void
maxim_model(pmbus_t *h)
{
	const maxim_t *maxim = h->chip->detail;

	if (h->data[0] != maxim->model) {
		pmbus_refuse(h, "is another chip");
		return;
	}
	h->page = 0;
	pmbus_page(h, 0, maxim->look);
}

static void
maxim_maker(pmbus_t *h)
{
	if (h->data[0] != MAXIM)
		pmbus_refuse(h, "is another chip");
	else
		pmbus_get(h, PMBUS_MFR_MODEL, 1, maxim_model);
}

static void
maxim_paged(pmbus_t *h)
{
	pmbus_get(h, PMBUS_MFR_ID, 1, maxim_maker);
}

static void
maxim_bind(pmbus_t *h)
{
	pmbus_page(h, 0, maxim_paged);
}

/* ---- MAX31785, 6 fans, 11 temperatures and 6 voltages --------------------------------------- */

static const pmbus_format_t rpm[] = { { 1, 0, 0, FALSE, ANY16, 0 } };
static const pmbus_sensor_t
	max31785_fan = { HWMON_FAN, PMBUS_READ_FAN_SPEED_1, 0, 0, rpm },
	maxim_voltage = { HWMON_VOLTAGE, PMBUS_READ_VOUT, PMBUS_VOUT_UV_WARN,
			  PMBUS_VOUT_OV_WARN, volt_1mv };

static void
max31785_looked(pmbus_t *h)
{
	unsigned page;

	for (page = 6; page < 17; page++)
		pmbus_add(h, page, &maxim_temperature);
	for (; page < 23; page++)
		pmbus_add(h, page, &maxim_voltage);
	pmbus_found(h);
}

static void
max31785_fan_config(pmbus_t *h)
{
	if (h->data[0] & FAN_CONFIG_ENABLED)
		pmbus_add(h, h->page, &max31785_fan);
	maxim_next(h);
}

static void
max31785_look(pmbus_t *h)
{
	pmbus_get(h, PMBUS_FAN_CONFIG_1_2, 1, max31785_fan_config);
}

static const maxim_t max31785 = { 0x53, max31785_look, PMBUS_FANS, max31785_looked };

/* ---- MAX34451, 16 voltages or currents, 5 temperatures ----------------------------------------- */

#define MAX34451_CHANNEL_CONFIG	0xE4	/* word */
#define CHANNEL_SELECT		0x3F
#define CHANNEL_SEQUENCED	0x10	/* a voltage, and the supply is switched */
#define CHANNEL_VOLTAGE		0x20
#define CHANNEL_VOLTAGE_ONLY	0x21	/* no limits */
#define CHANNEL_CURRENT		0x22
#define CHANNEL_CURRENT_ONLY	0x23
#define MAX34451_NA6		0x0012	/* the first revision with the commands for
					 * current limits where PMBus has them */

static const pmbus_sensor_t
	max34451_voltage = { HWMON_VOLTAGE, PMBUS_READ_VOUT, 0, 0, volt_1mv },
	max34451_current = { HWMON_CURRENT, PMBUS_READ_IOUT, 0, 0, ampere_10ma },
	max34451_current_limit = { HWMON_CURRENT, PMBUS_READ_IOUT, 0,
				   PMBUS_IOUT_OC_WARN, ampere_10ma },
	max34451_current_swapped = { HWMON_CURRENT, PMBUS_READ_IOUT, 0,
				     PMBUS_IOUT_OC_FAULT, ampere_10ma };

static void
max34451_temperatures(pmbus_t *h)
{
	unsigned page;

	for (page = 16; page < 21; page++)
		pmbus_add(h, page, &maxim_temperature);
	pmbus_found(h);
}

static void
max34451_revision(pmbus_t *h)
{
	const pmbus_sensor_t *current = &max34451_current_limit;
	udi_ubit32_t i;

	/* If the revision is not known, do not touch a limit that may be the
	 * one that switches the supply off. */
	if (pmbus_word(h) == 0xFFFF)
		current = &max34451_current;
	else if (pmbus_word(h) < MAX34451_NA6)
		current = &max34451_current_swapped;
	for (i = 0; i < h->channels; i++)
		if (h->channel[i].sensor == &max34451_current_limit)
			h->channel[i].sensor = current;
	max34451_temperatures(h);
}

static void
max34451_looked(pmbus_t *h)
{
	udi_ubit32_t i;

	for (i = 0; i < h->channels; i++)
		if (h->channel[i].sensor == &max34451_current_limit) {
			pmbus_get(h, PMBUS_MFR_REVISION, 2, max34451_revision);
			return;
		}
	max34451_temperatures(h);
}

static void
max34451_channel_config(pmbus_t *h)
{
	switch (pmbus_word(h) & CHANNEL_SELECT) {
	case CHANNEL_SEQUENCED:
	case CHANNEL_VOLTAGE:
		pmbus_add(h, h->page, &maxim_voltage);
		break;
	case CHANNEL_VOLTAGE_ONLY:
		pmbus_add(h, h->page, &max34451_voltage);
		break;
	case CHANNEL_CURRENT:
		pmbus_add(h, h->page, &max34451_current_limit);
		break;
	case CHANNEL_CURRENT_ONLY:
		pmbus_add(h, h->page, &max34451_current);
		break;
	default:			/* off, or an input for signals */
		break;
	}
	maxim_next(h);
}

static void
max34451_look(pmbus_t *h)
{
	pmbus_get(h, MAX34451_CHANNEL_CONFIG, 2, max34451_channel_config);
}

static const maxim_t max34451 = { 0x59, max34451_look, 16, max34451_looked };

/* ---- all ------------------------------------------------------------------------------------------ */

const pmbus_chip_t pmbus_chips[] = {
	{ "renesas,isl69259", dmpvr_bind, 2, FALSE, dmpvr },
	{ "isil,isl69260", dmpvr_bind, 2, FALSE, dmpvr },
	{ "renesas,raa229004", dmpvr_bind, 2, FALSE, dmpvr },
	{ "renesas,raa228000", dmpvr_bind, 1, FALSE, dmpvr_hv },
	{ "adi,adm1266", adm1266_bind, 17, FALSE, NULL },
	{ "adi,adm1272", adm1272_bind, 1, FALSE, NULL },
	{ "maxim,max31785", maxim_bind, 23, TRUE, &max31785 },
	{ "maxim,max34451", maxim_bind, 21, TRUE, &max34451 },
	{ NULL, NULL, 0, FALSE, NULL }
};
