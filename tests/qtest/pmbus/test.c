/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_pmbus with each PMBus chip that QEMU has. The test sets a measurement as a
 * property of the QEMU device, in the chip's own units or in millivolts, and
 * compares it with what the client gets. Where the model has no way to set one,
 * the test puts bytes on the bus.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <udi.h>
#include "checks/i2c.h"
#include "../common/hwmon/hwmon_gio.h"
#include "../udi_pmbus/pmbus_gio.h"

/* The driver's arithmetic a second time, for numbers that QEMU cannot cause */
#define pmbus_ratio	test_ratio
#define pmbus_decode	test_decode
#define pmbus_encode	test_encode
#include "../udi_pmbus/number.c"

#define DEVICE(id)	"/machine/peripheral/" id
#define NO_VALUE	INT32_MIN
#define LOW		HWMON_LIMIT_LOW
#define HIGH		HWMON_LIMIT_HIGH

/* bits of STATUS_WORD */
#define STATUS_VOUT	0x8000
#define STATUS_INPUT	0x2000
#define STATUS_TEMPERATURE 0x0004

static int step(int by) { return qt_fault("wrong-value") ? by : 0; }

/* ---- requests ------------------------------------------------------------------------- */

static unsigned request(int unit, unsigned op, unsigned channel, unsigned which, int32_t *data, unsigned words)
{
	uint8_t b[12];
	unsigned i, status;

	for (i = 0; i < 4 * words; i++)
		b[i] = (uint8_t)((uint32_t)data[i / 4] >> 8 * (i % 4));
	status = mk_gio(unit, op, (unsigned long)which << 32 | channel, b, 4 * words, 2000);
	for (i = 0; i < words; i++)
		data[i] = (int32_t)(b[4 * i] | (uint32_t)b[4 * i + 1] << 8 | (uint32_t)b[4 * i + 2] << 16 |
				    (uint32_t)b[4 * i + 3] << 24);
	return status;
}

/* A measurement without flags. */
static int32_t value(int unit, unsigned channel)
{
	int32_t d[2] = { 0, 0 };

	return request(unit, HWMON_GIO_OP_READ, channel, 0, d, 2) == UDI_OK && !d[1] ? d[0] : NO_VALUE;
}

static int flags(int unit, unsigned channel)
{
	int32_t d[2] = { 0, 0 };

	return request(unit, HWMON_GIO_OP_READ, channel, 0, d, 2) == UDI_OK && (!d[1] || !d[0]) ? d[1] : -1;
}

static int32_t limit(int unit, unsigned channel, unsigned which)
{
	int32_t d = 0;

	return request(unit, HWMON_GIO_OP_LIMIT, channel, which, &d, 1) == UDI_OK ? d : NO_VALUE;
}

static unsigned set_limit(int unit, unsigned channel, unsigned which, int32_t to)
{
	return request(unit, HWMON_GIO_OP_SET_LIMIT, channel, which, &to, 1);
}

static int32_t status_word(int unit, unsigned page)
{
	int32_t d = 0;

	return request(unit, PMBUS_GIO_OP_STATUS, page, 0, &d, 1) == UDI_OK ? d : -1;
}

/* Whether a status bit is set. After an error all are. */
static bool has(int unit, unsigned page, int32_t bit) { return status_word(unit, page) & bit; }

static unsigned clear(int unit, unsigned page) { return request(unit, PMBUS_GIO_OP_CLEAR, page, 0, NULL, 0); }

static unsigned set_fan(int unit, unsigned channel, int32_t mode, int32_t to)
{
	int32_t d[2] = { mode, to };

	return request(unit, PMBUS_GIO_OP_SET_FAN, channel, 0, d, 2);
}

static bool fan_is(int unit, unsigned channel, int32_t mode, int32_t at)
{
	int32_t d[2] = { -1, -1 };

	return request(unit, PMBUS_GIO_OP_FAN, channel, 0, d, 2) == UDI_OK && d[0] == mode && d[1] == at;
}

/* ---- the chip's registers, past all drivers ----------------------------------------------- */

/* A read has to take all bytes of a register: the model keeps the rest for the
 * next read. */
static unsigned chip(unsigned address, unsigned page, unsigned command, unsigned bytes)
{
	unsigned i, v = 0;

	i2c_poke(address, 0x00, page);
	i2c_step(0x03, address << 1);
	i2c_step(0x02, command);
	i2c_step(0x03, address << 1 | 1);
	for (i = 0; i < bytes; i++)
		v |= i2c_step(i + 1 < bytes ? 0x08 : 0x18, 0) << 8 * i;
	i2c_step(0x20, 0);
	return v;
}

static void chip_set(unsigned address, unsigned page, unsigned command, unsigned bytes, unsigned v)
{
	unsigned i;

	i2c_poke(address, 0x00, page);
	i2c_step(0x03, address << 1);
	i2c_step(0x02, command);
	for (i = 0; i < bytes; i++)
		i2c_step(0x02, v >> 8 * i & 0xff);
	i2c_step(0x20, 0);
}

/* From here on every byte that the controller receives is this one, or, with
 * -1, what the slave sends. */
static void all_bytes(int byte)
{
	qt_inject("i2c", 0, 0x20, (uint32_t)(byte & 0xff) << 8, byte < 0 ? 0 : 1000);
}

/* The controller receives this word instead of what the slave sends, after so
 * many steps on the bus. The driver looks at the received byte in each. */
#define WRITE_STEPS(bytes)	(3 + (bytes))	/* START, command, data, STOP */
#define READ_STEPS(bytes)	(4 + (bytes))	/* START, command, START, data, STOP */
static void later_word(unsigned steps, unsigned word)
{
	qt_inject("i2c", 0, 0x20, (word & 0xff) << 8, 1);
	qt_inject_skip(steps + 3);
	qt_inject_also("i2c", 0, 0x20, word & 0xff00, 1);
}
/* The value of the next request for a channel, after the page */
static void next_word(unsigned word) { later_word(WRITE_STEPS(1), word); }

/* ---- checks for all chips -------------------------------------------------------------------- */

struct place {
	uint8_t page, command;
	uint16_t kind;
};

static bool places(int unit, const struct place *p, unsigned n)
{
	unsigned i, wrong = mk_gio_size(unit) != n;
	struct place q;
	int32_t d;

	for (i = 0; i < n; i++) {
		q = p[qt_fault("wrong-place") && i < 2 ? 1 - i : i];
		wrong += request(unit, HWMON_GIO_OP_CHANNEL, i, 0, &d, 1) != UDI_OK || d != q.kind;
		wrong += request(unit, PMBUS_GIO_OP_PLACE, i, 0, &d, 1) != UDI_OK || d != (q.page | q.command << 8);
	}
	return !wrong;
}

static void wrong_requests(int unit, unsigned channels, unsigned pages, unsigned without_limit)
{
	int32_t d[3] = { 0, 0, 0 };

	qt_check(request(unit, HWMON_GIO_OP_READ, channels, 0, d, 2) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(unit, HWMON_GIO_OP_READ, 0, 1, d, 2) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(unit, HWMON_GIO_OP_READ, 0, 0, d, 1) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(unit, HWMON_GIO_OP_CHANNEL, channels, 0, d, 1) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(unit, HWMON_GIO_OP_LIMIT, 0, 0, d, 1) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(unit, HWMON_GIO_OP_LIMIT, 0, LOW | HIGH, d, 1) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(unit, HWMON_GIO_OP_LIMIT, without_limit, LOW, d, 1) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(unit, HWMON_GIO_OP_SET_LIMIT, without_limit, LOW, d, 1) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(unit, PMBUS_GIO_OP_STATUS, pages, 0, d, 1) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(unit, PMBUS_GIO_OP_STATUS, 0, 0, d, 2) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(unit, PMBUS_GIO_OP_CLEAR, pages, 0, NULL, 0) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(unit, PMBUS_GIO_OP_CLEAR, 0, 1, NULL, 0) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(unit, UDI_GIO_OP_READ, 0, 0, d, 1) == UDI_STAT_NOT_SUPPORTED, "wrong requests are refused");
}

/* A chip that does not acknowledge its address, and a bus that is lost. */
static void no_answer(int unit)
{
	int32_t d[2];

	qt_inject("i2c", 0, 0x10, 2, 1);
	qt_check(request(unit, HWMON_GIO_OP_READ, 0, 0, d, 2) == UDI_STAT_HW_PROBLEM && value(unit, 0) != NO_VALUE,
		 "a chip that does not answer, and then does");
	qt_inject("i2c", 0, 0x10, 8, 1);
	qt_check(value(unit, 0) != NO_VALUE && !qt_injections_left(), "a transfer that loses the bus is repeated");
	qt_inject("i2c", 0, 0x10, 8, 1000);
	qt_check(request(unit, HWMON_GIO_OP_READ, 0, 0, d, 2) == UDI_STAT_HW_PROBLEM, "but not forever");
	qt_inject("i2c", 0, 0x10, 0, 0);
	qt_check(value(unit, 0) != NO_VALUE, "and the next works");
}

/* ---- ISL69259, ISL69260, RAA229004, RAA228000 -------------------------------------------------- */

#define VOLT	HWMON_VOLTAGE
#define AMPERE	HWMON_CURRENT
#define WATT	HWMON_POWER
#define DEGREE	HWMON_TEMPERATURE

static const struct place dmpvr_places[] = {
	{ 0, 0x88, VOLT | LOW | HIGH }, { 0, 0x8b, VOLT }, { 0, 0x89, AMPERE }, { 0, 0x8c, AMPERE }, { 0, 0x97, WATT },
	{ 0, 0x96, WATT }, { 0, 0x8d, DEGREE | HIGH }, { 0, 0x8e, DEGREE }, { 0, 0x8f, DEGREE },
	{ 1, 0x8b, VOLT }, { 1, 0x89, AMPERE }, { 1, 0x8c, AMPERE }, { 1, 0x97, WATT }, { 1, 0x96, WATT },
	{ 1, 0x8d, DEGREE | HIGH }, { 1, 0x8f, DEGREE }
};
static const char *const dmpvr_property[16] = {
	"vin[0]", "vout[0]", "iin[0]", "iout[0]", "pin[0]", "pout[0]", "temp1[0]", "temp2[0]", "temp3[0]",
	"vout[1]", "iin[1]", "iout[1]", "pin[1]", "pout[1]", "temp1[1]", "temp3[1]"
};
/* One step of the chip, in thousandths */
static const int dmpvr_step[16] = { 10, 1, 10, 100, 1000, 1000, 1000, 1000, 1000, 1, 10, 100, 1000, 1000, 1000, 1000 },
		 dmpvr_hv_step[9] = { 100, 5, 5, 100, 5000, 5000, 1000, 1000, 1000 };

static unsigned dmpvr_wrong(int unit, const char *path, const int *steps, unsigned n, int from)
{
	unsigned i, wrong = 0;
	int raw;

	for (i = 0; i < n; i++)
		i2c_set(path, dmpvr_property[i], (from + 37 * (int)i + step(1)) & 0xffff);
	for (i = 0; i < n; i++) {
		raw = from + 37 * (int)i;
		if ((dmpvr_places[i].kind & HWMON_QUANTITY) == DEGREE && raw < -273)
			wrong += flags(unit, i) != HWMON_RANGE;
		else
			wrong += value(unit, i) != raw * steps[i];
	}
	return wrong;
}

static unsigned dmpvr_all(int from)
{
	return dmpvr_wrong(0, DEVICE("a"), dmpvr_step, 16, from) + dmpvr_wrong(1, DEVICE("b"), dmpvr_step, 16, from + 5) +
	       dmpvr_wrong(2, DEVICE("c"), dmpvr_step, 16, from + 11) + dmpvr_wrong(3, DEVICE("d"), dmpvr_hv_step, 9, from + 17);
}

static void dmpvr(void)
{
	unsigned wrong = 0;
	int raw;

	qt_check(places(0, dmpvr_places, 16) && places(1, dmpvr_places, 16) && places(2, dmpvr_places, 16) &&
		 places(3, dmpvr_places, 9), "16 channels on two pages, and 9 on one");
	for (raw = -32768; raw < 32000; raw += 4621)
		wrong += dmpvr_all(raw);
	qt_check(!wrong, "each channel of the four, over the whole range");

	/* Now within the limits after a reset, 80 and 140 V. */
	dmpvr_all(8100);
	for (raw = 0; raw < 4; raw++)
		wrong += clear(raw, 0) != UDI_OK;
	qt_check(!wrong && limit(0, 0, LOW) == 80000 && limit(0, 0, HIGH) == 140000 && limit(3, 0, LOW) == 800000,
		 "the limits after a reset");
	qt_check(set_limit(0, 0, HIGH, 123456) == UDI_OK && limit(0, 0, HIGH) == 123460 && chip(0x60, 0, 0x57, 2) == 12346 &&
		 set_limit(0, 0, LOW, -14) == UDI_OK && limit(0, 0, LOW) == -10 && chip(0x60, 0, 0x58, 2) == 0xffff &&
		 set_limit(0, 14, HIGH, 95400) == UDI_OK && limit(0, 14, HIGH) == 95000 && chip(0x60, 1, 0x51, 2) == 95 &&
		 chip(0x60, 0, 0x51, 2) == 2000 && set_limit(3, 0, HIGH, 54321) == UDI_OK && chip(0x63, 0, 0x57, 2) == 543,
		 "new ones, rounded, on their page only");
	qt_check(set_limit(0, 0, HIGH, 327675) == UDI_STAT_NOT_UNDERSTOOD && set_limit(0, 0, HIGH, INT32_MAX) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_limit(0, 0, LOW, INT32_MIN) == UDI_STAT_NOT_UNDERSTOOD && set_limit(0, 0, HIGH, 327670) == UDI_OK &&
		 chip(0x60, 0, 0x57, 2) == 0x7fff && set_limit(0, 0, LOW, -327680) == UDI_OK && chip(0x60, 0, 0x58, 2) == 0x8000,
		 "limits that do not fit are refused");
	all_bytes(0x11);
	qt_check(set_limit(0, 0, HIGH, 100000) == UDI_STAT_HW_PROBLEM, "a limit that the chip did not take");
	all_bytes(-1);

	/* The model compares without a sign. */
	set_limit(0, 0, LOW, 0);
	set_limit(0, 0, HIGH, 100000);
	set_limit(0, 14, HIGH, 95000);
	i2c_set(DEVICE("a"), "vin[0]", 9999);
	i2c_set(DEVICE("a"), "temp1[1]", 95);
	i2c_set(DEVICE("a"), "temp1[0]", 95);
	qt_check(clear(0, 0) == UDI_OK && clear(0, 1) == UDI_OK && status_word(0, 0) == 0 && status_word(0, 1) == 0,
		 "the status is cleared");
	/* The model now looks at its limits, also at those that nobody has set. */
	i2c_set(DEVICE("a"), "pin[0]", 0);
	i2c_set(DEVICE("a"), "pin[1]", 0);
	clear(0, 0);
	i2c_set(DEVICE("a"), "vin[0]", 9998);
	qt_check(!has(0, 0, STATUS_INPUT) && !has(0, 0, STATUS_TEMPERATURE) && !has(0, 1, STATUS_TEMPERATURE),
		 "no fault within the limits");
	i2c_set(DEVICE("a"), "vin[0]", 10001);
	i2c_set(DEVICE("a"), "temp1[1]", 96);
	qt_check(has(0, 0, STATUS_INPUT) && has(0, 1, STATUS_TEMPERATURE) && !has(0, 0, STATUS_TEMPERATURE),
		 "one on each page beyond them");
	i2c_set(DEVICE("a"), "vin[0]", 9999);
	i2c_set(DEVICE("a"), "temp1[1]", 95);
	qt_check(has(0, 0, STATUS_INPUT) && clear(0, 0) == UDI_OK && clear(0, 1) == UDI_OK &&
		 status_word(0, 0) == 0 && status_word(0, 1) == 0, "which stays until it is cleared");

	wrong_requests(1, 16, 2, 1);
	wrong_requests(3, 9, 1, 1);
	qt_check(request(1, PMBUS_GIO_OP_FAN, 0, 0, (int32_t[2]){ 0 }, 2) == UDI_STAT_NOT_UNDERSTOOD, "no fan here");
	no_answer(1);
	i2c_unbind_busy("pmbus", 2, HWMON_GIO_OP_READ, 12, 8);
	qt_rescan();
	qt_check(mk_gio_units() == 4 && !dmpvr_all(20), "bound again, they work");
	i2c_unbind_busy("aspeed_i2c", 0, HWMON_GIO_OP_READ, 12, 8);
}

/* ---- ADM1266 --------------------------------------------------------------------------------------- */

static void adm1266(void)
{
	static struct place p[17];
	static const int exponent[5] = { 0, -9, -13, -16, 3 };
	char name[16];
	unsigned i, k, wrong = 0;
	double volts, unit;
	int32_t v;

	for (i = 0; i < 17; i++)
		p[i] = (struct place){ (uint8_t)i, 0x8b, VOLT | LOW | HIGH };
	qt_check(places(0, p, 17), "17 voltages");
	/* The property is in whole volts, and scaled with the exponent of page 0. */
	for (i = 0; i < 17; i++) {
		snprintf(name, sizeof name, "vout[%u]", i);
		i2c_set(DEVICE("a"), name, 3 + 2 * (int)i + step(1));
	}
	for (i = 0; i < 17; i++)
		wrong += value(0, i) != 1000 * (3 + 2 * (int)i);
	qt_check(!wrong, "each voltage");
	/* Each page has an exponent of its own. */
	for (k = 0; k < 5; k++) {
		unit = exponent[k] < 0 ? 1.0 / (1 << -exponent[k]) : 1 << exponent[k];
		for (i = 0; i < 17; i++)
			chip_set(0x40, i, 0x20, 1, (unsigned)(i % 2 ? exponent[k] : 0) & 0x1f);
		for (i = 0; i < 17; i++) {
			snprintf(name, sizeof name, "vout[%u]", i);
			i2c_set(DEVICE("a"), name, 1000 + 3001 * (int)i);
		}
		for (i = 0; i < 17; i++) {
			volts = (1000 + 3001 * (int)i + step(1)) * (i % 2 ? unit : 1);
			v = value(0, i);
			wrong += v == NO_VALUE || fabs(v - 1000 * volts) > 0.501;
		}
	}
	qt_check(!wrong, "with the exponents 0, -9, -13, -16 and 3, which each page has for itself");
	chip_set(0x40, 6, 0x20, 1, 0x14);		/* 2^-12 */
	qt_check(set_limit(0, 6, HIGH, 3465) == UDI_OK && chip(0x40, 6, 0x42, 2) == 14193 && limit(0, 6, HIGH) == 3465 &&
		 set_limit(0, 6, LOW, 3135) == UDI_OK && chip(0x40, 6, 0x43, 2) == 12841 && limit(0, 6, LOW) == 3135 &&
		 chip(0x40, 7, 0x42, 2) == 0, "limits of 3.465 and 3.135 V");
	qt_check(set_limit(0, 6, HIGH, 16000) == UDI_STAT_NOT_UNDERSTOOD && set_limit(0, 6, HIGH, -1) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_limit(0, 6, HIGH, 15999) == UDI_OK && chip(0x40, 6, 0x42, 2) == 65532, "16 V do not fit, nor less than 0");
	chip_set(0x40, 2, 0x20, 1, 0x40);
	qt_check(request(0, HWMON_GIO_OP_READ, 2, 0, (int32_t[2]){ 0 }, 2) == UDI_STAT_HW_PROBLEM, "a page with another format");
	chip_set(0x40, 2, 0x20, 1, 0);

	/* A limit of 0 for pages that nobody has set up is exceeded. */
	qt_check(has(0, 9, STATUS_VOUT) && clear(0, 9) == UDI_OK && status_word(0, 9) == 0, "status");
	wrong_requests(0, 17, 17, 99);
	no_answer(0);
	i2c_unbind_busy("pmbus", 0, HWMON_GIO_OP_READ, 16, 8);
	qt_rescan();
	i2c_set(DEVICE("a"), "vout[16]", 12);
	qt_check(mk_gio_units() == 1 && value(0, 16) == 12000, "bound again, it works");
	qt_unbind("pmbus");
}

/* ---- ADM1272 ---------------------------------------------------------------------------------------- */

static const struct place adm1272_places[5] = {
	{ 0, 0x88, VOLT | LOW | HIGH }, { 0, 0x8b, VOLT | LOW | HIGH }, { 0, 0x8c, AMPERE | HIGH }, { 0, 0x97, WATT | HIGH },
	{ 0, 0x8d, DEGREE | HIGH }
};

/* The formula X = (Y 10^-R - b) / m, with thousandths as unit, for a shunt of 1
 * milliohm. ranges is bit 5 and bit 0 of PMON_CONFIG. */
static double adm1272_right(unsigned channel, unsigned ranges, unsigned raw)
{
	double y = (int16_t)raw;

	switch (channel) {
	case 0:
	case 1:
		return 1000 * y * 100 / (ranges & 0x20 ? 4062 : 6770);
	case 2:
		return 1000 * (y * 10 - 20480) / (ranges & 1 ? 663 : 1326);
	case 3:
		return 1000 * y / (ranges == 0 ? 35.12 : ranges == 0x20 ? 21.071 : ranges == 1 ? 17.561 : 10.535);
	default:
		return 1000 * (y * 10 - 31871) / 42;
	}
}

static unsigned adm1272_wrong(unsigned ranges)
{
	unsigned i, raw, wrong = 0;
	int32_t v;

	for (i = 0; i < 4; i++) {
		raw = chip(0x10, 0, adm1272_places[i].command, 2) + (unsigned)step(1);
		v = value(0, i);
		wrong += v == NO_VALUE || fabs(v - adm1272_right(i, ranges, raw)) > 0.51;
	}
	return wrong;
}

/* The model rounds down its coefficients and then the value. */
static bool about(int32_t v, double right) { return v != NO_VALUE && fabs(v - right) <= right / 100; }

/* No host here can set the size of the shunt. So check the arithmetic alone. */
static void shunt(void)
{
	static const uint32_t micro_ohms[6] = { 1, 137, 300, 1000, 5000, 100000 };
	pmbus_format_t current = { 663, 20480, -1, TRUE, TRUE, 0, 0xfff, 0 }, power = { 10535, 0, -3, TRUE, TRUE, 0, 0x7fff, 0 };
	pmbus_sensor_t s[2] = { { AMPERE, 0, 0, 0, &current }, { WATT, 0, 0, 0, &power } };
	static pmbus_t h;
	unsigned i, k, raw, wrong = 0, back = 0;
	double right;
	int32_t v;

	for (i = 0; i < 6; i++)
		for (k = 0; k < 2; k++)
			for (raw = 0; raw <= s[k].format->highest; raw += k ? 97 : 7) {
				h.shunt = micro_ohms[i];
				h.sensor = &s[k];
				right = adm1272_right(2 + k, 0x21, raw) * (1000 + step(10)) / micro_ohms[i];
				v = test_decode(&h, raw);
				wrong += fabs(right) > INT32_MAX ? v != (right > 0 ? INT32_MAX : -INT32_MAX) : fabs(v - right) > 0.51;
				/* and back, where a step is more than a thousandth */
				back += i < 4 && v != INT32_MAX && v != -INT32_MAX && test_encode(&h, v) != (int32_t)raw;
			}
	qt_check(!wrong && !back, "current and power with shunts from 1 microohm to 0.1 ohm");
}

static void adm1272(void)
{
	static const unsigned command[5] = { 0x57, 0x42, 0x4a, 0x6b, 0x51 };
	static const int32_t to[5] = { 56000, 13200, 21000, 600000, 85000 };
	unsigned i, k, ranges, wrong = 0;
	int32_t v;

	shunt();
	qt_check(places(0, adm1272_places, 5), "five channels");
	qt_check(chip(0x10, 0, 0xd4, 2) == 0x3f3f && chip(0x10, 0, 0xd3, 1) == 1, "it measures them all");
	/* The model has a shunt of 0.3 milliohms, and the driver counts with 1. */
	for (i = 1; i < 10; i++) {
		i2c_set(DEVICE("a"), "vin", 6500 * (int)i);
		i2c_set(DEVICE("a"), "vout", 5900 * (int)i);
		i2c_set(DEVICE("a"), "iout", 7100 * (int)i);
		i2c_set(DEVICE("a"), "pin", 310 * (int)i);
		wrong += !about(value(0, 0), 6500.0 * i) || !about(value(0, 1), 5900.0 * i) ||
			 !about(value(0, 2), 0.3 * 7100 * i) || !about(value(0, 3), 0.3 * 310000 * i);
		wrong += adm1272_wrong(0x21);
	}
	qt_check(!wrong, "voltages, current and power that the model was told");
	qt_check(flags(0, 4) == HWMON_RANGE, "a temperature below absolute zero");
	for (k = 0x0b; k < 0x10; k++) {
		all_bytes((int)k);
		v = value(0, 4);
		wrong += v == NO_VALUE || fabs(v - adm1272_right(4, 0, k * 0x101 + (unsigned)step(1))) > 0.51;
	}
	/* Less than the middle of the range is a current that flows back. */
	all_bytes(0x07);
	v = value(0, 2);
	wrong += v >= 0 || fabs(v - adm1272_right(2, 1, 0x0707)) > 0.51;
	all_bytes(-1);
	qt_check(!wrong, "temperatures, and a current backwards");

	for (i = 0; i < 5; i++) {
		wrong += set_limit(0, i, HIGH, to[i]) != UDI_OK;
		k = chip(0x10, 0, command[i], 2);
		wrong += fabs(adm1272_right(i, 0x21, k) - to[i]) > (adm1272_right(i, 0x21, 101) - adm1272_right(i, 0x21, 100)) * 0.56;
		wrong += fabs(limit(0, i, HIGH) - adm1272_right(i, 0x21, k)) > 0.51;
	}
	wrong += set_limit(0, 0, LOW, 40000) != UDI_OK || chip(0x10, 0, 0x58, 2) != 1625;
	wrong += set_limit(0, 1, LOW, 11000) != UDI_OK || chip(0x10, 0, 0x43, 2) != 447;
	qt_check(!wrong, "all seven limits");
	qt_check(set_limit(0, 0, HIGH, 100900) == UDI_STAT_NOT_UNDERSTOOD && set_limit(0, 0, HIGH, -100) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_limit(0, 2, HIGH, INT32_MAX) == UDI_STAT_NOT_UNDERSTOOD && set_limit(0, 2, HIGH, INT32_MIN) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_limit(0, 3, HIGH, 3200000) == UDI_STAT_NOT_UNDERSTOOD, "limits that do not fit are refused");
	i2c_set(DEVICE("a"), "vout", 12000);
	i2c_set(DEVICE("a"), "vin", 48000);
	i2c_set(DEVICE("a"), "pin", 100);
	chip_set(0x10, 0, 0x40, 2, 0xfff);	/* the fault limit is 0 in the model */
	qt_check(clear(0, 0) == UDI_OK && status_word(0, 0) == 0, "the status is cleared");
	i2c_set(DEVICE("a"), "vout", 12100);
	qt_check(!has(0, 0, STATUS_VOUT) && !has(0, 0, STATUS_INPUT), "no fault within the limits");
	i2c_set(DEVICE("a"), "vout", 10900);
	i2c_set(DEVICE("a"), "vin", 39900);
	qt_check(has(0, 0, STATUS_VOUT) && has(0, 0, STATUS_INPUT), "a low output, and a low input");
	wrong_requests(0, 5, 1, 2);
	no_answer(0);

	i2c_unbind_busy("pmbus", 0, HWMON_GIO_OP_READ, 0, 8);
	qt_check(chip(0x10, 0, 0xd4, 2) == 0x3f35 && chip(0x10, 0, 0xd3, 1) == 1, "the configuration is as before");
	/* The other ranges, on a chip that measures the input voltage only, and
	 * just once. The last time it was stopped as well. */
	for (k = 0; k < 4; k++) {
		ranges = (k & 1) | (k & 2) << 4;
		chip_set(0x10, 0, 0xd4, 2, 0x0004 | ranges);
		chip_set(0x10, 0, 0xd3, 1, k < 3);
		qt_rescan();
		wrong += !places(0, adm1272_places, 5) || chip(0x10, 0, 0xd4, 2) != (0x001e | ranges) || chip(0x10, 0, 0xd3, 1) != 1;
		wrong += adm1272_wrong(ranges);
		qt_unbind("pmbus");
		wrong += chip(0x10, 0, 0xd4, 2) != (0x0004 | ranges) || chip(0x10, 0, 0xd3, 1) != (k < 3);
	}
	qt_check(!wrong, "each combination of its ranges, and it goes on measuring");
}

/* The board wants it left alone. */
static void read_only(void)
{
	static const struct place p[3] = {
		{ 0, 0x88, VOLT | LOW | HIGH }, { 0, 0x8c, AMPERE | HIGH }, { 0, 0x97, WATT | HIGH }
	};

	qt_check(places(0, p, 3), "only what it measures already");
	i2c_set(DEVICE("a"), "vin", 24000);
	qt_check(about(value(0, 0), 24000) && limit(0, 0, LOW) == 0, "a voltage and a limit");
	qt_check(set_limit(0, 0, LOW, 20000) == UDI_STAT_NOT_SUPPORTED && clear(0, 0) == UDI_STAT_NOT_SUPPORTED &&
		 chip(0x10, 0, 0x58, 2) == 0, "but nothing can be changed");
	qt_unbind("pmbus");
	qt_check(chip(0x10, 0, 0xd4, 2) == 0x3f35 && chip(0x10, 0, 0xd3, 1) == 1, "and nothing has been");
}

/* ---- MAX31785 ------------------------------------------------------------------------------------------- */

static void max31785(void)
{
	static struct place p[23];
	unsigned i, wrong = 0;

	for (i = 0; i < 23; i++)
		p[i] = i < 6 ? (struct place){ (uint8_t)i, 0x90, HWMON_FAN } :
		       i < 17 ? (struct place){ (uint8_t)i, 0x8d, DEGREE | HIGH } : (struct place){ (uint8_t)i, 0x8b, VOLT | LOW | HIGH };
	qt_check(places(0, p, 23), "6 fans, 11 temperatures and 6 voltages");

	qt_check(fan_is(0, 0, PMBUS_FAN_DUTY, 10000) && value(0, 0) == 0x7fff, "the fans run at full speed");
	/* A fan of the model makes three turns for each step. */
	for (i = 0; i < 6; i++)
		wrong += set_fan(0, i, PMBUS_FAN_DUTY, 1500 + 700 * (int)i + step(1)) != UDI_OK;
	for (i = 0; i < 6; i++)
		wrong += value(0, i) != 3 * (1500 + 700 * (int)i) || !fan_is(0, i, PMBUS_FAN_DUTY, 1500 + 700 * (int)i) ||
			 chip(0x52, i, 0x3a, 1) != 0x80 || chip(0x52, i, 0x3b, 2) != 1500 + 700 * i;
	qt_check(!wrong, "each fan at a duty of its own");
	qt_check(set_fan(0, 2, PMBUS_FAN_SPEED, 4200) == UDI_OK && fan_is(0, 2, PMBUS_FAN_SPEED, 4200) && chip(0x52, 2, 0x3a, 1) == 0xc0 &&
		 chip(0x52, 2, 0x3b, 2) == 4200 && value(0, 2) == 12600, "one with a speed to keep");
	qt_check(set_fan(0, 3, PMBUS_FAN_AUTO, 0) == UDI_OK && fan_is(0, 3, PMBUS_FAN_AUTO, 0) && chip(0x52, 3, 0x3b, 2) == 0xffff,
		 "one that the chip controls");
	/* The configuration that comes back is not the one that was written,
	 * although the speed is. */
	all_bytes(0x11);
	qt_check(set_fan(0, 1, PMBUS_FAN_SPEED, 0x1111) == UDI_STAT_HW_PROBLEM &&
		 set_fan(0, 1, PMBUS_FAN_SPEED, 0x1112) == UDI_STAT_HW_PROBLEM, "one whose setting the chip did not take");
	all_bytes(-1);
	chip_set(0x52, 1, 0x3a, 1, 0x80);
	qt_check(set_fan(0, 2, PMBUS_FAN_DUTY, 0) == UDI_OK && fan_is(0, 2, PMBUS_FAN_DUTY, 0) && value(0, 2) == 0 &&
		 chip(0x52, 2, 0x3a, 1) == 0x80, "one that stands still");
	qt_check(set_fan(0, 0, PMBUS_FAN_DUTY, 10001) == UDI_STAT_NOT_UNDERSTOOD && set_fan(0, 0, PMBUS_FAN_DUTY, -1) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_fan(0, 0, PMBUS_FAN_SPEED, 0x8000) == UDI_STAT_NOT_UNDERSTOOD && set_fan(0, 0, PMBUS_FAN_AUTO, 1) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_fan(0, 0, 3, 0) == UDI_STAT_NOT_UNDERSTOOD && set_fan(0, 6, PMBUS_FAN_DUTY, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 fan_is(0, 0, PMBUS_FAN_DUTY, 1500), "wrong settings are refused");

	/* The model has no way to set a temperature or voltage. */
	qt_check(value(0, 6) == 0 && value(0, 16) == 0 && value(0, 17) == 0 && value(0, 22) == 0, "temperatures and voltages of 0");
	next_word(4711 + (unsigned)step(1));
	wrong += value(0, 9) != 47110;
	next_word(0x10000 - 1234);
	wrong += value(0, 12) != -12340;
	next_word(0x7fff);
	wrong += flags(0, 7) != HWMON_FAULT;
	next_word(3465);
	wrong += value(0, 19) != 3465;
	qt_check(!wrong, "47.11 and -12.34 degrees, a missing sensor, and 3.465 V, from the bus");

	for (i = 6; i < 23; i++)
		wrong += limit(0, i, HIGH) != (i < 17 ? 327670 : 32767) || set_limit(0, i, HIGH, 3000 + 10 * (int)i) != UDI_OK;
	for (i = 6; i < 23; i++) {
		wrong += limit(0, i, HIGH) != 3000 + 10 * (int)i;
		wrong += chip(0x52, i, i < 17 ? 0x51 : 0x42, 2) != (i < 17 ? 300 + i : 3000 + 10 * i);
	}
	wrong += set_limit(0, 18, LOW, 1170) != UDI_OK || chip(0x52, 18, 0x43, 2) != 1170 || limit(0, 18, LOW) != 1170;
	qt_check(!wrong, "each limit");
	wrong_requests(0, 23, 23, 0);
	no_answer(0);

	i2c_unbind_busy("pmbus", 0, HWMON_GIO_OP_READ, 5, 8);
	for (i = 0; i < 6; i++)
		wrong += chip(0x52, i, 0x3a, 1) != 0x80 || chip(0x52, i, 0x3b, 2) != 0x7fff;
	qt_check(!wrong, "the fans are as before");
	chip_set(0x52, 1, 0x3a, 1, 0);		/* no fan there */
	chip_set(0x52, 4, 0x3a, 1, 0xc0);
	chip_set(0x52, 4, 0x3b, 2, 900);
	qt_rescan();
	qt_check(mk_gio_units() == 1 && mk_gio_size(0) == 22 && fan_is(0, 3, PMBUS_FAN_SPEED, 900) && value(0, 3) == 2700,
		 "bound again, with five fans, one of which keeps its speed");
	qt_check(set_fan(0, 3, PMBUS_FAN_DUTY, 5000) == UDI_OK && chip(0x52, 4, 0x3a, 1) == 0x80 &&
		 set_fan(0, 3, PMBUS_FAN_AUTO, 0) == UDI_OK && fan_is(0, 3, PMBUS_FAN_AUTO, 0) && chip(0x52, 4, 0x3a, 1) == 0xc0 &&
		 chip(0x52, 4, 0x3b, 2) == 0xffff, "back to automatic, by speed as the firmware had it");
	set_fan(0, 3, PMBUS_FAN_DUTY, 5000);
	/* It does not answer when its settings should come back. The driver must
	 * go on, and not write to another page. */
	qt_inject("i2c", 0, 0x10, 2, 1);
	qt_unbind("pmbus");
	qt_check(!qt_injections_left() && chip(0x52, 4, 0x3a, 1) == 0x80 && chip(0x52, 4, 0x3b, 2) == 900 &&
		 chip(0x52, 3, 0x3a, 1) == 0x80 && chip(0x52, 5, 0x3a, 1) == 0x80, "unbound although the chip does not answer once");
}

/* ---- MAX34451 -------------------------------------------------------------------------------------------- */

static void max34451_list(struct place *p)
{
	unsigned i;

	for (i = 0; i < 21; i++)
		p[i] = i < 16 ? (struct place){ (uint8_t)i, 0x8b, VOLT | LOW | HIGH } : (struct place){ (uint8_t)i, 0x8d, DEGREE | HIGH };
}

static void max34451(void)
{
	static struct place p[21];
	char name[24];
	unsigned i, wrong = 0;

	max34451_list(p);
	qt_check(places(0, p, 21), "16 voltages and 5 temperatures");
	qt_check(value(0, 16) == 25000, "25 degrees after a reset");
	for (i = 0; i < 21; i++) {
		snprintf(name, sizeof name, i < 16 ? "vout[%u]" : "temperature[%u]", i < 16 ? i : i - 16);
		i2c_set(DEVICE("a"), name, 1100 + 977 * (int)i + step(1));
	}
	for (i = 0; i < 21; i++)
		wrong += value(0, i) != (1100 + 977 * (int)i) * (i < 16 ? 1 : 10);
	qt_check(!wrong, "each of them");
	i2c_set(DEVICE("a"), "temperature[4]", 0x7fff);
	i2c_set(DEVICE("a"), "temperature[3]", 0xf000);
	qt_check(flags(0, 20) == HWMON_FAULT && value(0, 19) == -40960, "a missing sensor, and a cold one");

	for (i = 0; i < 21; i++)
		wrong += set_limit(0, i, HIGH, 20000 + 100 * (int)i) != UDI_OK;
	for (i = 0; i < 21; i++)
		wrong += limit(0, i, HIGH) != 20000 + 100 * (int)i ||
			 chip(0x4e, i, i < 16 ? 0x42 : 0x51, 2) != (i < 16 ? 20000 + 100 * i : 2000 + 10 * i);
	wrong += set_limit(0, 15, LOW, 900) != UDI_OK || chip(0x4e, 15, 0x43, 2) != 900;
	qt_check(!wrong, "each limit");
	for (i = 0; i < 21; i++) {
		snprintf(name, sizeof name, i < 16 ? "vout[%u]" : "temperature[%u]", i < 16 ? i : i - 16);
		i2c_set(DEVICE("a"), name, 1000);
	}
	qt_check(clear(0, 0) == UDI_OK && status_word(0, 5) == 0 && status_word(0, 17) == 0, "the status is cleared");
	i2c_set(DEVICE("a"), "vout[5]", 20500);
	i2c_set(DEVICE("a"), "temperature[1]", 2170);
	qt_check(status_word(0, 5) == 0 && status_word(0, 17) == 0, "no fault within the limits");
	i2c_set(DEVICE("a"), "vout[5]", 20501);
	i2c_set(DEVICE("a"), "temperature[1]", 2171);
	qt_check(status_word(0, 5) == STATUS_VOUT && status_word(0, 17) == STATUS_TEMPERATURE && status_word(0, 6) == 0,
		 "two pages beyond them");
	wrong_requests(0, 21, 21, 99);
	no_answer(0);
	i2c_unbind_busy("pmbus", 0, HWMON_GIO_OP_READ, 20, 8);
}

/* Inputs for other things: page 1 for a current, 2 for one without limits, 3
 * for a voltage without, 4 and 5 for none. The model has neither a current nor
 * a revision, so both come from the bus. */
static void currents(void)
{
	static struct place p[19];
	static struct place all[21];
	unsigned revision;

	qt_unbind("pmbus");
	chip_set(0x4e, 1, 0xe4, 2, 0x22);
	chip_set(0x4e, 2, 0xe4, 2, 0x23);
	chip_set(0x4e, 3, 0xe4, 2, 0x21);
	chip_set(0x4e, 4, 0xe4, 2, 0x00);
	chip_set(0x4e, 5, 0xe4, 2, 0x34);
	max34451_list(all);
	memcpy(p, all, 4 * sizeof *p);
	memcpy(p + 4, all + 6, 15 * sizeof *p);
	p[1] = (struct place){ 1, 0x8c, AMPERE };
	p[2] = (struct place){ 2, 0x8c, AMPERE };
	p[3].kind = VOLT;
	qt_rescan();
	qt_check(places(0, p, 19), "14 inputs, without a limit for the current, as the chip's revision is not known");
	next_word(1234);
	qt_check(value(0, 1) == 12340, "12.34 A");

	p[1].kind = AMPERE | HIGH;
	for (revision = 0x11; revision <= 0x12; revision++) {
		qt_unbind("pmbus");
		chip_set(0x4e, 1, 0x46, 2, 0x7fff);
		chip_set(0x4e, 1, 0x4a, 2, 0x7fff);
		/* after the maker, the model and what 16 pages are for */
		later_word(WRITE_STEPS(1) + 2 * READ_STEPS(1) + 16 * (WRITE_STEPS(1) + READ_STEPS(2)), revision);
		qt_rescan();
		qt_check(places(0, p, 19) && !qt_injections_left() && set_limit(0, 1, HIGH, 7500) == UDI_OK &&
			 chip(0x4e, 1, revision == 0x11 ? 0x46 : 0x4a, 2) == 750 &&
			 chip(0x4e, 1, revision == 0x11 ? 0x4a : 0x46, 2) == 0x7fff,
			 "revision 0x%x has the limit that warns at 0x%x", revision, revision == 0x11 ? 0x46 : 0x4a);
	}
	qt_unbind("pmbus");
}

/* ---- all together -------------------------------------------------------------------------------------------- */

static void sunxi(void)
{
	static uint8_t data[4][8][8];
	unsigned i, k, status, wrong = 0;

	i2c_set(DEVICE("r"), "vin[0]", 480);
	i2c_set(DEVICE("s"), "vout[11]", 5);
	i2c_set(DEVICE("h"), "vin", 48000);
	i2c_set(DEVICE("m"), "vout[7]", 1234);
	qt_check(mk_gio_units() == 4 && value(0, 0) == 48000 && value(1, 11) == 5000 && about(value(2, 0), 48000) &&
		 value(3, 7) == 1234 && set_limit(3, 7, HIGH, 1300) == UDI_OK && limit(3, 7, HIGH) == 1300, "four chips on one bus");
	for (i = 0; i < 4; i++)
		for (k = 0; k < 8; k++)
			mk_gio_start((int)i, (int)k, HWMON_GIO_OP_READ, i == 1 ? 11 : i == 3 ? 7 : 0, data[i][k], 8);
	for (i = 0; i < 4; i++)
		for (k = 0; k < 8; k++) {
			wrong += !QT_WAIT(mk_gio_done((int)i, (int)k, &status, NULL), 1000) || status != UDI_OK;
			wrong += memcmp(data[i][k], data[i][0], 8) != 0;
		}
	qt_check(!wrong && (data[1][7][0] | data[1][7][1] << 8) == 5000 && (data[3][7][0] | data[3][7][1] << 8) == 1234,
		 "32 measurements at once");
	qt_unbind("pmbus");
}

static void wrong(void)
{
	qt_check(qt_bound("i2cbus") == 1 && qt_bound("pmbus") == 0, "other chips, and one that is not there, are refused");
}

/* ---- cases ------------------------------------------------------------------------------------------------------ */

static const struct qt_device
	dmpvr_i2c = QT_I2C_ASPEED(QT_STRING("^i2c_slave0", "renesas,isl69259@60"),
				  QT_STRING("^i2c_slave1", "isil,isl69260@61"),
				  QT_STRING("^i2c_slave2", "renesas,raa229004@62"),
				  QT_STRING("^i2c_slave3", "renesas,raa228000@63")),
	adm1266_i2c = QT_I2C_ASPEED(QT_STRING("^i2c_slave0", "adi,adm1266@40")),
	adm1272_i2c = QT_I2C_ASPEED(QT_STRING("^i2c_slave0", "adi,adm1272@10")),
	read_only_i2c = QT_I2C_ASPEED(QT_STRING("^i2c_slave0", "adi,adm1272@10,ro")),
	max31785_i2c = QT_I2C_ASPEED(QT_STRING("^i2c_slave0", "maxim,max31785@52")),
	max34451_i2c = QT_I2C_ASPEED(QT_STRING("^i2c_slave0", "maxim,max34451@4e")),
	sunxi_i2c = QT_I2C_SUNXI(QT_STRING("^i2c_slave0", "renesas,raa228000@63"),
				 QT_STRING("^i2c_slave1", "adi,adm1266@40"),
				 QT_STRING("^i2c_slave2", "adi,adm1272@10"),
				 QT_STRING("^i2c_slave3", "maxim,max34451@4e")),
	wrong_i2c = QT_I2C_ASPEED(QT_STRING("^i2c_slave0", "renesas,isl69259@52"),
				  QT_STRING("^i2c_slave1", "adi,adm1272@40"),
				  QT_STRING("^i2c_slave2", "adi,adm1266@10"),
				  QT_STRING("^i2c_slave3", "maxim,max31785@4e"),
				  QT_STRING("^i2c_slave4", "maxim,max34451@53"),
				  QT_STRING("^i2c_slave5", "renesas,raa228000@63"));

#define ON_ASPEED(model, address, id) "-device", model ",bus=aspeed.i2c.bus.15,address=" address ",id=" id
#define ON_SUNXI(model, address, id) "-device", model ",bus=i2c,address=" address ",id=" id

const struct qt_case qt_cases[] = {
	{ .name = "dmpvr", .board = &i2c_ast2600, .devices = QT_DEVICES(&dmpvr_i2c), .run = dmpvr,
	  .args = QT_LIST(ON_ASPEED("isl69259", "0x60", "a"), ON_ASPEED("isl69260", "0x61", "b"),
			  ON_ASPEED("raa229004", "0x62", "c"), ON_ASPEED("raa228000", "0x63", "d")) },
	{ .name = "adm1266", .board = &i2c_ast2600, .devices = QT_DEVICES(&adm1266_i2c), .run = adm1266,
	  .args = QT_LIST(ON_ASPEED("adm1266", "0x40", "a")) },
	{ .name = "adm1272", .board = &i2c_ast2600, .devices = QT_DEVICES(&adm1272_i2c), .run = adm1272,
	  .args = QT_LIST(ON_ASPEED("adm1272", "0x10", "a")) },
	{ .name = "read-only", .board = &i2c_ast2600, .devices = QT_DEVICES(&read_only_i2c), .run = read_only,
	  .args = QT_LIST(ON_ASPEED("adm1272", "0x10", "a")) },
	{ .name = "max31785", .board = &i2c_ast2600, .devices = QT_DEVICES(&max31785_i2c), .run = max31785,
	  .args = QT_LIST(ON_ASPEED("max31785", "0x52", "a")) },
	{ .name = "max34451", .board = &i2c_ast2600, .devices = QT_DEVICES(&max34451_i2c), .run = max34451,
	  .args = QT_LIST(ON_ASPEED("max34451", "0x4e", "a")) },
	{ .name = "currents", .board = &i2c_ast2600, .devices = QT_DEVICES(&max34451_i2c), .run = currents,
	  .args = QT_LIST(ON_ASPEED("max34451", "0x4e", "a")), .guest_errors = "the model has no MFR_REVISION" },
	{ .name = "sunxi", .board = &i2c_orangepi, .devices = QT_DEVICES(&sunxi_i2c), .run = sunxi,
	  .args = QT_LIST(ON_SUNXI("raa228000", "0x63", "r"), ON_SUNXI("adm1266", "0x40", "s"),
			  ON_SUNXI("adm1272", "0x10", "h"), ON_SUNXI("max34451", "0x4e", "m")) },
	{ .name = "wrong", .board = &i2c_ast2600, .devices = QT_DEVICES(&wrong_i2c), .run = wrong,
	  .args = QT_LIST(ON_ASPEED("max31785", "0x52", "a"), ON_ASPEED("adm1266", "0x40", "b"),
			  ON_ASPEED("adm1272", "0x10", "c"), ON_ASPEED("max34451", "0x4e", "d"),
			  ON_ASPEED("max31785", "0x53", "e")),
	  .guest_errors = "the models complain about identification commands that they lack" },
	{0}
};
