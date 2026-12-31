/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_hwmon_i2c with each sensor that QEMU has for it. The test sets what the
 * sensor feels as a property of the QEMU device and compares it with what the
 * client gets. A DPS310 always feels the same, so its formulas are checked
 * against the test's own, also for bytes that the test puts on the bus.
 */
#include <math.h>
#include <stdlib.h>
#include <udi.h>
#include "checks/i2c.h"
#include "../common/hwmon/hwmon_gio.h"

#define DEVICE(id)	"/machine/peripheral/" id
#define NO_VALUE	INT32_MIN

/* ---- requests ------------------------------------------------------------------------- */

static unsigned request(int unit, unsigned op, unsigned channel, unsigned which, int32_t *data, unsigned words)
{
	uint8_t b[8];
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

/* From here on every byte that the controller receives is this one, or, with
 * -1, what the slave sends. */
static void all_bytes(int byte)
{
	qt_inject("i2c", 0, 0x20, (uint32_t)(byte & 0xff) << 8, byte < 0 ? 0 : 1000);
}

static bool kinds(int unit, unsigned channels, int32_t kind)
{
	unsigned i, wrong = mk_gio_size(unit) != channels;
	int32_t d;

	for (i = 0; i < channels; i++)
		wrong += request(unit, HWMON_GIO_OP_CHANNEL, i, 0, &d, 1) != UDI_OK || d != kind;
	return !wrong;
}

static void wrong_requests(int unit, unsigned channels, bool limits)
{
	int32_t d[3] = { 0, 0, 0 };

	qt_check(request(unit, HWMON_GIO_OP_READ, channels, 0, d, 2) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(unit, HWMON_GIO_OP_READ, 0, 1, d, 2) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(unit, HWMON_GIO_OP_READ, 0, 0, d, 1) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(unit, HWMON_GIO_OP_CHANNEL, channels, 0, d, 1) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(unit, HWMON_GIO_OP_CHANNEL, 0, 0, d, 2) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(unit, HWMON_GIO_OP_LIMIT, 0, 0, d, 1) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(unit, HWMON_GIO_OP_LIMIT, 0, HWMON_LIMIT_LOW | HWMON_LIMIT_HIGH, d, 1) == UDI_STAT_NOT_UNDERSTOOD &&
		 (request(unit, HWMON_GIO_OP_LIMIT, 0, HWMON_LIMIT_LOW, d, 1) == UDI_OK) == limits &&
		 request(unit, UDI_GIO_OP_READ, 0, 0, d, 1) == UDI_STAT_NOT_SUPPORTED, "wrong requests are refused");
}

/* A chip that does not acknowledge its address, and a bus that is lost. */
static void no_answer(int unit)
{
	int32_t d[2];

	qt_inject("i2c", 0, 0x10, 2, 1);
	qt_check(request(unit, HWMON_GIO_OP_READ, 0, 0, d, 2) == UDI_STAT_HW_PROBLEM && value(unit, 0) != NO_VALUE,
		 "a chip that does not answer, and then does");

	/* Another master wins the bus, once and then always. */
	qt_inject("i2c", 0, 0x10, 8, 1);
	qt_check(value(unit, 0) != NO_VALUE && !qt_injections_left(), "a transfer that loses the bus is repeated");
	qt_inject("i2c", 0, 0x10, 8, 1000);
	qt_check(request(unit, HWMON_GIO_OP_READ, 0, 0, d, 2) == UDI_STAT_HW_PROBLEM, "but not forever");
	qt_inject("i2c", 0, 0x10, 0, 0);
	qt_check(value(unit, 0) != NO_VALUE, "and the next works");
}

static int offset(int by) { return qt_fault("wrong-value") ? by : 0; }

/* ---- TMP105 ------------------------------------------------------------------------------ */

/* The alert pin is active low. Reading a register gets the last change of the
 * line from QEMU too. */
static bool alert(void)
{
	i2c_peek(0x48, 1);
	return !qt_line_level(0);
}

static void tmp105(void)
{
	unsigned wrong = 0;
	int t;

	qt_check(kinds(0, 1, HWMON_TEMPERATURE | HWMON_LIMIT_LOW | HWMON_LIMIT_HIGH), "one temperature with limits");
	for (t = -128000; t < 128000; t += 7500) {
		i2c_set(DEVICE("sensor"), "temperature", t + offset(500));
		wrong += value(0, 0) != t;
	}
	i2c_set(DEVICE("sensor"), "temperature", 63);
	qt_check(!wrong && value(0, 0) == 63, "temperatures from -128 to 127 degrees, and one step of 1/16");

	qt_check(limit(0, 0, HWMON_LIMIT_LOW) == 75000 && limit(0, 0, HWMON_LIMIT_HIGH) == 80000, "the limits after a reset");
	qt_check(set_limit(0, 0, HWMON_LIMIT_LOW, -10470) == UDI_OK && set_limit(0, 0, HWMON_LIMIT_HIGH, 30250) == UDI_OK &&
		 limit(0, 0, HWMON_LIMIT_LOW) == -10500 && limit(0, 0, HWMON_LIMIT_HIGH) == 30250 &&
		 i2c_peek(0x48, 2) == 0xf5 && i2c_peek(0x48, 3) == 0x1e, "new ones, rounded");
	i2c_set(DEVICE("sensor"), "temperature", 30000);
	qt_check(!alert(), "no alert below the limit");
	i2c_set(DEVICE("sensor"), "temperature", 30500);
	qt_check(alert(), "alert above it");
	i2c_set(DEVICE("sensor"), "temperature", -10000);
	qt_check(alert(), "still, until the low limit");
	i2c_set(DEVICE("sensor"), "temperature", -11000);
	qt_check(!alert(), "and over");
	qt_check(set_limit(0, 0, HWMON_LIMIT_HIGH, 128000) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_limit(0, 0, HWMON_LIMIT_HIGH, -128001) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_limit(0, 0, HWMON_LIMIT_HIGH, INT32_MIN) == UDI_STAT_NOT_UNDERSTOOD &&
		 limit(0, 0, HWMON_LIMIT_HIGH) == 30250, "limits that do not fit are refused");
	wrong_requests(0, 1, true);
	no_answer(0);

	qt_check(i2c_peek(0x48, 1) == 0x60, "12 bits");
	i2c_unbind_busy("hwmon_i2c", 0, HWMON_GIO_OP_READ, 0, 8);
	qt_check(i2c_peek(0x48, 1) == 0, "the configuration is as before");
	i2c_poke(0x48, 1, 0x19);		/* shut down, with a fault queue of 6 */
	qt_rescan();
	i2c_set(DEVICE("sensor"), "temperature", 20000);
	qt_check(i2c_peek(0x48, 1) == 0x78 && value(0, 0) == 20000, "bound again, it is woken up");
	i2c_unbind_busy("aspeed_i2c", 0, HWMON_GIO_OP_READ, 0, 8);
	qt_rescan();
	qt_unbind("hwmon_i2c");
	qt_check(i2c_peek(0x48, 1) == 0x19, "and left as it was");
}

/* ---- TMP421, TMP422, TMP423 --------------------------------------------------------------- */

static const char *const property[4] = { "temperature0", "temperature1", "temperature2", "temperature3" };

/* The model rounds down, to 1/16 degree. */
static unsigned tmp42x_wrong(int unit, const char *path, unsigned channels, int from)
{
	unsigned i, wrong = 0;
	int32_t v;

	for (i = 0; i < channels; i++)
		i2c_set(path, property[i], from + 11300 * (int)i + offset(500));
	for (i = 0; i < channels; i++) {
		v = value(unit, i);
		wrong += v == NO_VALUE || abs(v - (from + 11300 * (int)i)) > 66;
	}
	return wrong;
}

static unsigned tmp42x_all(int from)
{
	return tmp42x_wrong(0, DEVICE("a"), 2, from) + tmp42x_wrong(1, DEVICE("b"), 3, from + 3000) +
	       tmp42x_wrong(2, DEVICE("c"), 4, from + 6000);
}

static void tmp42x(void)
{
	unsigned wrong = 0;
	int t;

	qt_check(kinds(0, 2, HWMON_TEMPERATURE) && kinds(1, 3, HWMON_TEMPERATURE) && kinds(2, 4, HWMON_TEMPERATURE),
		 "2, 3 and 4 temperatures");
	for (t = -40000; t < 86000; t += 9100)
		wrong += tmp42x_all(t);
	qt_check(!wrong, "each channel, from -40 to 125 degrees");
	all_bytes(0x01);
	qt_check(flags(0, 1) == HWMON_FAULT, "a missing diode");
	all_bytes(0x02);
	qt_check(flags(2, 3) == HWMON_FAULT, "a low supply");
	all_bytes(-1);
	qt_check(!tmp42x_all(20000), "and values again");
	wrong_requests(2, 4, false);
	no_answer(1);

	i2c_unbind_busy("hwmon_i2c", 2, HWMON_GIO_OP_READ, 3, 8);
	i2c_poke(0x4c, 0x09, 0x44);		/* shut down, extended range */
	i2c_poke(0x4d, 0x09, 0x04);
	i2c_poke(0x4e, 0x0a, 0x0c);		/* only the chip itself */
	qt_rescan();
	qt_check(i2c_peek(0x4c, 0x09) == 0x04 && i2c_peek(0x4e, 0x0a) == 0x7c, "all are running with all channels");
	for (t = -55000; t < 107000; t += 9100)
		wrong += tmp42x_wrong(0, DEVICE("a"), 2, t) + tmp42x_wrong(1, DEVICE("b"), 3, t + 3000);
	qt_check(!wrong, "two with the extended range, from -55 to 130 degrees");
	qt_check(!tmp42x_wrong(2, DEVICE("c"), 4, -39000), "the third without");
	qt_unbind("hwmon_i2c");
	qt_check(i2c_peek(0x4c, 0x09) == 0x44 && i2c_peek(0x4d, 0x09) == 0x04 && i2c_peek(0x4e, 0x0a) == 0x0c,
		 "their configuration is as before");
}

/* ---- EMC1413, EMC1414 ------------------------------------------------------------------------ */

static void emc141x(void)
{
	static const uint8_t high[4] = { 0x05, 0x07, 0x15, 0x2c }, low[4] = { 0x06, 0x08, 0x16, 0x2d };
	unsigned i, unit, wrong = 0;
	int t;

	qt_check(kinds(0, 3, HWMON_TEMPERATURE | HWMON_LIMIT_LOW | HWMON_LIMIT_HIGH) &&
		 kinds(1, 4, HWMON_TEMPERATURE | HWMON_LIMIT_LOW | HWMON_LIMIT_HIGH), "3 and 4 temperatures with limits");
	/* The model has whole degrees only. */
	for (t = 0; t < 100; t += 9)
		for (unit = 0; unit < 2; unit++) {
			for (i = 0; i < 3 + unit; i++)
				i2c_set(unit ? DEVICE("b") : DEVICE("a"), property[i],
					1000 * (t + 7 * (int)i + 3 * (int)unit) + offset(1000));
			for (i = 0; i < 3 + unit; i++)
				wrong += value((int)unit, i) != 1000 * (t + 7 * (int)i + 3 * (int)unit);
		}
	qt_check(!wrong, "each channel, from 0 to 127 degrees");

	for (i = wrong = 0; i < 4; i++) {
		wrong += limit(1, i, HWMON_LIMIT_HIGH) != 85000 || limit(1, i, HWMON_LIMIT_LOW) != 0;
		wrong += set_limit(1, i, HWMON_LIMIT_HIGH, 61000 + 1000 * (int)i) != UDI_OK;
		wrong += set_limit(1, i, HWMON_LIMIT_LOW, 11000 + 1000 * (int)i) != UDI_OK;
	}
	for (i = 0; i < 4; i++) {
		wrong += limit(1, i, HWMON_LIMIT_HIGH) != 61000 + 1000 * (int)i ||
			 limit(1, i, HWMON_LIMIT_LOW) != 11000 + 1000 * (int)i;
		wrong += i2c_peek(0x4d, high[i]) != 61 + i || i2c_peek(0x4d, low[i]) != 11 + i;
	}
	qt_check(!wrong, "each limit");
	qt_check(set_limit(1, 0, HWMON_LIMIT_HIGH, 126600) == UDI_OK && limit(1, 0, HWMON_LIMIT_HIGH) == 127000 &&
		 set_limit(1, 0, HWMON_LIMIT_HIGH, 127500) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_limit(1, 1, HWMON_LIMIT_HIGH, 127876) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_limit(1, 1, HWMON_LIMIT_LOW, -1) == UDI_STAT_NOT_UNDERSTOOD, "limits are rounded, or refused");

	/* All registers read as 0x46: 70 degrees and 2/8, and diodes 1 and 2
	 * are missing. Reading that clears it, so diode 2 has to be told later. */
	all_bytes(0x46);
	qt_check(value(1, 0) == 70250, "fractions of a degree");
	qt_check(flags(1, 1) == HWMON_FAULT, "a missing diode");
	all_bytes(-1);
	qt_check(flags(1, 1) == 0 && flags(1, 3) == 0, "which is back, and one that was never missing");
	qt_check(flags(1, 2) == HWMON_FAULT && flags(1, 2) == 0, "a second one that was missing in the meantime");
	wrong_requests(1, 4, true);
	no_answer(0);
	i2c_unbind_busy("hwmon_i2c", 1, HWMON_GIO_OP_READ, 3, 8);
	qt_rescan();
	i2c_set(DEVICE("b"), property[3], 42000);
	qt_check(mk_gio_units() == 2 && value(1, 3) == 42000, "bound again, it works");
	qt_unbind("hwmon_i2c");
}

/* ---- DPS310 ------------------------------------------------------------------------------------ */

static double number(const uint8_t *b, unsigned from, unsigned bits)
{
	int32_t v = 0;
	unsigned i;

	for (i = from; i < from + bits; i++)
		v = v << 1 | (b[i / 8] >> (7 - i % 8) & 1);
	return v >= 1 << (bits - 1) ? v - (1 << bits) : v;
}

/* The formulas of the datasheet, 4.9.1 and 4.9.2, with 0.001 as unit. */
static double dps310_right(unsigned channel, const uint8_t *raw)
{
	double c0, c1, c00, c10, c01, c11, c20, c21, c30, p, t;
	uint8_t coef[18];
	unsigned i;

	for (i = 0; i < 18; i++)
		coef[i] = (uint8_t)i2c_peek(0x76, 0x10 + i);
	c0 = number(coef, 0, 12);
	c1 = number(coef, 12, 12);
	c00 = number(coef, 24, 20);
	c10 = number(coef, 44, 20);
	c01 = number(coef, 64, 16);
	c11 = number(coef, 80, 16);
	c20 = number(coef, 96, 16);
	c21 = number(coef, 112, 16);
	c30 = number(coef, 128, 16);
	if (qt_fault("wrong-value"))
		c30 = c21;
	p = number(raw, 0, 24) / 524288;
	t = number(raw, 24, 24) / 524288;
	return 1000 * (channel == 0 ? c0 * 0.5 + c1 * t :
		       c00 + p * (c10 + p * (c20 + p * c30)) + t * c01 + t * p * (c11 + p * c21));
}

static void dps310(void)
{
	uint8_t raw[6];
	unsigned i, k, wrong = 0;
	int32_t d, v;

	qt_check(mk_gio_size(0) == 2 && request(0, HWMON_GIO_OP_CHANNEL, 0, 0, &d, 1) == UDI_OK && d == HWMON_TEMPERATURE &&
		 request(0, HWMON_GIO_OP_CHANNEL, 1, 0, &d, 1) == UDI_OK && d == HWMON_PRESSURE,
		 "a temperature and a pressure");
	qt_check(i2c_peek(0x76, 6) == 0x20 && i2c_peek(0x76, 7) == 0xa0 && i2c_peek(0x76, 9) == 0 &&
		 (i2c_peek(0x76, 8) & 7) == 7, "it measures both, with the sensor of the calibration");
	for (i = 0; i < 6; i++)
		raw[i] = (uint8_t)i2c_peek(0x76, i);
	for (i = 0; i < 2; i++) {
		v = value(0, i);
		qt_check(fabs(v - dps310_right(i, raw)) <= 3, "%s is %.3f", i ? "pressure" : "temperature", v / 1000.0);
	}
	/* Both numbers from 0xf7f7f7 to 0x080808. The first and the last are just
	 * beyond the range. */
	for (k = 0; k < 18; k++) {
		memset(raw, (int)k - 9, 6);
		for (i = 0; i < 2; i++) {
			all_bytes(raw[0]);
			v = value(0, i);
			d = flags(0, i);
			all_bytes(-1);
			if (k == 0 || k == 17)
				wrong += d != HWMON_RANGE;
			else
				wrong += v == NO_VALUE || fabs(v - dps310_right(i, raw)) > 3;
		}
	}
	qt_check(!wrong, "16 other measurements, and two beyond the range");
	wrong_requests(0, 2, false);
	no_answer(0);
	i2c_unbind_busy("hwmon_i2c", 0, HWMON_GIO_OP_READ, 1, 8);
	qt_check(i2c_peek(0x76, 8) == 0, "it stops measuring");
	qt_rescan();
	qt_check(mk_gio_units() == 1 && value(0, 1) != NO_VALUE, "bound again, it works");
	qt_unbind("hwmon_i2c");
}

/* ---- LSM303DLHC --------------------------------------------------------------------------------- */

static void lsm303(void)
{
	static const char *const axis[3] = { "mag-x", "mag-y", "mag-z" };
	unsigned i, wrong = 0;
	int32_t v;
	int t;

	qt_check(kinds(0, 3, HWMON_MAGNETIC), "three axes");
	/* In 0.001 microtesla. A step is 91 for X and Y and 102 for Z. */
	for (t = 0; t < 160000; t += 7300) {
		for (i = 0; i < 3; i++)
			i2c_set(DEVICE("sensor"), axis[i], t + 9000 * (int)i + offset(5000));
		for (i = 0; i < 3; i++) {
			v = value(0, i);
			wrong += v == NO_VALUE || abs(v - (t + 9000 * (int)i)) > 103;
		}
	}
	qt_check(!wrong, "each axis, from 0 to 178 microtesla");
	/* The property takes no negative values. */
	all_bytes(0xff);
	qt_check(value(0, 0) == -91 && value(0, 1) == -91 && value(0, 2) == -102, "one step below 0");
	all_bytes(0xf0);
	qt_check(flags(0, 0) == HWMON_RANGE && flags(0, 2) == HWMON_RANGE, "beyond the range");
	all_bytes(-1);
	wrong_requests(0, 3, false);
	no_answer(0);
	i2c_unbind_busy("hwmon_i2c", 0, HWMON_GIO_OP_READ, 2, 8);
	i2c_poke(0x1e, 2, 3);
	qt_rescan();
	i2c_set(DEVICE("sensor"), "mag-y", 50000);
	qt_check(i2c_peek(0x1e, 2) == 0 && abs(value(0, 1) - 50000) < 92, "bound again, it is woken up");
	qt_unbind("hwmon_i2c");
	qt_check(i2c_peek(0x1e, 2) == 3, "and left asleep");
}

/* ---- all together --------------------------------------------------------------------------------- */

static void sunxi(void)
{
	static uint8_t data[4][8][8];
	unsigned i, k, status, wrong = 0;

	i2c_set(DEVICE("t"), "temperature", 21500);
	i2c_set(DEVICE("e"), "temperature2", 33000);
	i2c_set(DEVICE("m"), "mag-x", 40000);
	/* The case dps310 calculates what that chip measures. */
	qt_check(mk_gio_units() == 4 && value(0, 0) == 21500 && value(1, 2) == 33000 && abs(value(3, 0) - 40000) < 92 &&
		 abs(value(2, 0) - 24738) <= 3 && abs(value(2, 1) - 92946312) <= 3, "four sensors on one bus");
	for (i = 0; i < 4; i++)
		for (k = 0; k < 8; k++)
			mk_gio_start((int)i, (int)k, HWMON_GIO_OP_READ, 0, data[i][k], 8);
	for (i = 0; i < 4; i++)
		for (k = 0; k < 8; k++) {
			wrong += !QT_WAIT(mk_gio_done((int)i, (int)k, &status, NULL), 1000) || status != UDI_OK;
			wrong += memcmp(data[i][k], data[i][0], 8) != 0;
		}
	qt_check(!wrong && (data[0][7][0] | data[0][7][1] << 8) == 21500, "32 measurements at once");
	qt_unbind("hwmon_i2c");
}

static void wrong(void)
{
	qt_check(qt_bound("i2cbus") == 1 && qt_bound("hwmon_i2c") == 0,
		 "chips with another ID, and one that is not there, are refused");
}

/* ---- cases ------------------------------------------------------------------------------------------ */

static const struct qt_device
	tmp105_i2c = QT_I2C_ASPEED(QT_STRING("^i2c_slave0", "ti,tmp105@48")),
	tmp42x_i2c = QT_I2C_ASPEED(QT_STRING("^i2c_slave0", "ti,tmp421@4c"),
				   QT_STRING("^i2c_slave1", "ti,tmp422@4d"),
				   QT_STRING("^i2c_slave2", "ti,tmp423@4e")),
	emc141x_i2c = QT_I2C_ASPEED(QT_STRING("^i2c_slave0", "microchip,emc1413@4c"),
				    QT_STRING("^i2c_slave1", "microchip,emc1414@4d")),
	dps310_i2c = QT_I2C_ASPEED(QT_STRING("^i2c_slave0", "infineon,dps310@76")),
	lsm303_i2c = QT_I2C_ASPEED(QT_STRING("^i2c_slave0", "st,lsm303dlhc-magn@1e")),
	sunxi_i2c = QT_I2C_SUNXI(QT_STRING("^i2c_slave0", "ti,tmp105@48"),
				 QT_STRING("^i2c_slave1", "microchip,emc1414@4d"),
				 QT_STRING("^i2c_slave2", "infineon,dps310@76"),
				 QT_STRING("^i2c_slave3", "st,lsm303dlhc-magn@1e")),
	wrong_i2c = QT_I2C_ASPEED(QT_STRING("^i2c_slave0", "ti,tmp422@4c"),
				  QT_STRING("^i2c_slave1", "microchip,emc1414@4d"),
				  QT_STRING("^i2c_slave2", "microchip,emc1413@4e"),
				  QT_STRING("^i2c_slave3", "st,lsm303dlhc-magn@48"),
				  QT_STRING("^i2c_slave4", "infineon,dps310@77"),
				  QT_STRING("^i2c_slave5", "ti,tmp105@4a"));

#define ON_ASPEED(model, address, id) "-device", model ",bus=aspeed.i2c.bus.15,address=" address ",id=" id
#define ON_SUNXI(model, address, id) "-device", model ",bus=i2c,address=" address ",id=" id

const struct qt_case qt_cases[] = {
	{ .name = "tmp105", .board = &i2c_ast2600, .devices = QT_DEVICES(&tmp105_i2c), .run = tmp105,
	  .intercept = { .path = DEVICE("sensor"), .output = "unnamed-gpio-out" },
	  .args = QT_LIST(ON_ASPEED("tmp105", "0x48", "sensor")) },
	{ .name = "tmp42x", .board = &i2c_ast2600, .devices = QT_DEVICES(&tmp42x_i2c), .run = tmp42x,
	  .args = QT_LIST(ON_ASPEED("tmp421", "0x4c", "a"), ON_ASPEED("tmp422", "0x4d", "b"),
			  ON_ASPEED("tmp423", "0x4e", "c")) },
	{ .name = "emc141x", .board = &i2c_ast2600, .devices = QT_DEVICES(&emc141x_i2c), .run = emc141x,
	  .args = QT_LIST(ON_ASPEED("emc1413", "0x4c", "a"), ON_ASPEED("emc1414", "0x4d", "b")) },
	{ .name = "dps310", .board = &i2c_ast2600, .devices = QT_DEVICES(&dps310_i2c), .run = dps310,
	  .args = QT_LIST(ON_ASPEED("dps310", "0x76", "sensor")) },
	{ .name = "lsm303", .board = &i2c_ast2600, .devices = QT_DEVICES(&lsm303_i2c), .run = lsm303,
	  .args = QT_LIST(ON_ASPEED("lsm303dlhc_mag", "0x1e", "sensor")) },
	{ .name = "sunxi", .board = &i2c_orangepi, .devices = QT_DEVICES(&sunxi_i2c), .run = sunxi,
	  .args = QT_LIST(ON_SUNXI("tmp105", "0x48", "t"), ON_SUNXI("emc1414", "0x4d", "e"),
			  ON_SUNXI("dps310", "0x76", "p"), ON_SUNXI("lsm303dlhc_mag", "0x1e", "m")) },
	{ .name = "wrong", .board = &i2c_ast2600, .devices = QT_DEVICES(&wrong_i2c), .run = wrong,
	  .args = QT_LIST(ON_ASPEED("tmp421", "0x4c", "a"), ON_ASPEED("emc1413", "0x4d", "b"),
			  ON_ASPEED("tmp423", "0x4e", "c"), ON_ASPEED("tmp105", "0x48", "d")) },
	{0}
};
