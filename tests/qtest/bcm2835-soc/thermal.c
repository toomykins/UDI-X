/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_bcm2835_thermal. The model is always at 25 degrees of a BCM2837. */
#include "soc.h"
#include "../common/hwmon/hwmon_gio.h"
#include "mk_gio.h"

#define CTL	0x0
#define STAT	0x4
#define RSTB	0x2u
#define VALID	0x400u
/* what the driver starts a sensor with */
#define STARTED	(1u << 2 | 0xfeu << 18 | RSTB)

#define THERMAL_AT(name_, base_, chip, size_) { .name = name_, .compatible = { chip }, \
	.regs = { { .base = (base_) + THERMAL, .size = size_, .widths = 4 } } }
const struct qt_device
thermal_2835 = THERMAL_AT("thermal", OLD, "brcm,bcm2835-thermal", 8),
thermal_2836 = THERMAL_AT("thermal", NEW, "brcm,bcm2836-thermal", 8),
thermal_2837 = THERMAL_AT("thermal", NEW, "brcm,bcm2837-thermal", 8),
thermal_short = THERMAL_AT("short", NEW, "brcm,bcm2837-thermal", 4),
thermal_2711 = THERMAL_AT("other", NEW, "brcm,bcm2711-thermal", 8);

static unsigned bound(void)
{
	return qt_bound("bcm2835_thermal");
}

static unsigned measure(int *value, unsigned *flags)
{
	uint8_t b[8] = { 0 };
	unsigned st = mk_gio(0, HWMON_GIO_OP_READ, 0, b, 8, 200);

	*value = (int)word(b, 0);
	*flags = word(b, 1);
	return st;
}

/* The formula of the device tree, from the register that the test reads. */
static int expected(uint32_t stat)
{
	int offset = DEVICE == &thermal_2837 ? 412000 : 407000;

	if (qt_fault("warm"))
		offset += 1000;
	return offset - 538 * (int)(stat & 0x3ff);
}

static void ready(void)
{
	if (bound() != 1 || mk_gio_units() != 1)
		qt_fatal("the driver or its client is not bound");
	qt_check(mk_gio_size(0) == 1, "the driver and a client are bound, one channel");
}

void thermal_run(void)
{
	static const uint32_t adc[] = { 0, 1, 538, 756, 757, 1023 };
	uint8_t b[4] = { 0 };
	unsigned st, flags, i, good = 0;
	uint32_t stat;
	int v;

	ready();
	qt_check(REG(CTL) == STARTED, "the sensor was off and now runs: %x", REG(CTL));
	st = mk_gio(0, HWMON_GIO_OP_CHANNEL, 0, b, 4, 100);
	qt_check(st == UDI_OK && word(b, 0) == HWMON_TEMPERATURE, "channel 0 is a temperature without limits");
	stat = REG(STAT);
	st = measure(&v, &flags);
	qt_check(st == UDI_OK && !flags && (stat & VALID) && v == expected(stat), "%d.%03d degrees from the reading %u",
		 v / 1000, v % 1000, stat & 0x3ff);
	qt_check(v == (DEVICE == &thermal_2837 ? 25178 : 20178), "which is right for QEMU's sensor and this chip");
	/* The model knows one temperature. The register takes the others. */
	for (i = 0; i < sizeof adc / sizeof *adc; i++) {
		qt_inject("thermal", 0, STAT, VALID | adc[i], 1);
		good += measure(&v, &flags) == UDI_OK && !flags && v == expected(adc[i]) && !qt_injections_left();
	}
	qt_check(good == i && v < 0, "%u of %u other readings, the last is %d", good, i, v);
	qt_unbind("bcm2835_thermal");
	qt_check(REG(CTL) == 0, "after unbind it is off again");
}

void thermal_errors(void)
{
	uint8_t b[8];
	unsigned st, flags, i, good, all;
	int v;

	ready();
	qt_check(mk_gio(0, HWMON_GIO_OP_READ, 1, b, 8, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, HWMON_GIO_OP_READ, 1ul << 32, b, 8, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, HWMON_GIO_OP_READ, 0, b, 7, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, HWMON_GIO_OP_READ, 0, NULL, 0, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, HWMON_GIO_OP_CHANNEL, 1, b, 4, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, HWMON_GIO_OP_CHANNEL, 0, b, 8, 100) == UDI_STAT_NOT_UNDERSTOOD,
		 "other channels and sizes are not understood");
	qt_check(mk_gio(0, HWMON_GIO_OP_LIMIT, (unsigned long)HWMON_LIMIT_HIGH << 32, b, 4, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, HWMON_GIO_OP_SET_LIMIT, (unsigned long)HWMON_LIMIT_LOW << 32, b, 4, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, UDI_GIO_OP_READ, 0, b, 4, 100) == UDI_STAT_NOT_SUPPORTED, "nor are limits, and there is no other operation");

	/* Not yet a measurement, and none at all. */
	qt_inject("thermal", 0, STAT, 700, 3);
	st = measure(&v, &flags);
	qt_check(st == UDI_OK && !flags && v == 20178 && !qt_injections_left(), "it waits for a valid measurement");
	qt_inject("thermal", 0, STAT, 700, ~0u);
	st = measure(&v, &flags);
	qt_check(st == UDI_OK && flags == HWMON_FAULT && v == 0 && ~0u - qt_injections_left() == 20,
		 "but not for ever: status %u, flags %x after %u looks", st, flags, ~0u - qt_injections_left());
	qt_inject("thermal", 0, STAT, ONES, 1);
	st = measure(&v, &flags);
	qt_check(st == UDI_STAT_HW_PROBLEM && !qt_injections_left(), "registers that are gone: status %u", st);
	st = measure(&v, &flags);
	qt_check(st == UDI_OK && !flags && v == 20178, "then it works again");

	/* Unbind with one request that waits and others behind it. */
	qt_inject("thermal", 0, STAT, 700, ~0u);
	for (i = 0; i < 4; i++)
		mk_gio_start(0, (int)i, HWMON_GIO_OP_READ, 0, b, 8);
	qt_run(3000);
	for (i = 0, good = 0; i < 4; i++)
		good += mk_gio_done(0, (int)i, &st, NULL);
	qt_check(good == 0, "4 requests wait for a measurement");
	qt_unbind("bcm2835_thermal");
	for (i = 0, good = 0, all = 0; i < 4; i++)
		if (mk_gio_done(0, (int)i, &st, NULL)) {
			all++;
			good += st == UDI_STAT_TERMINATED;
		}
	qt_check(all == 4 && good == 4, "unbind ends all 4, %u as terminated", good);
	qt_check(REG(CTL) == 0, "and switches the sensor off");

	/* One that the firmware has started is left alone. */
	qt_inject("thermal", 0, STAT, 0, 0);
	POKE(CTL, RSTB | 3u << 2);
	qt_rescan();
	ready();
	qt_check(measure(&v, &flags) == UDI_OK && v == 20178 && REG(CTL) == (RSTB | 3u << 2), "a sensor that runs is used as it is");
	qt_unbind("bcm2835_thermal");
	qt_check(REG(CTL) == (RSTB | 3u << 2), "and still runs after unbind");

	qt_inject("thermal", 0, CTL, ONES, 1);
	qt_rescan();
	qt_check(!bound() && !qt_injections_left(), "no registers: not bound");
	qt_inject("thermal", 0, STAT, ONES, 1);
	qt_rescan();
	qt_check(!bound() && !qt_injections_left() && REG(CTL) == (RSTB | 3u << 2), "half of them neither");
	POKE(CTL, 0);
	qt_inject("thermal", 0, CTL, 0, 2);
	qt_rescan();
	qt_check(!bound() && !qt_injections_left() && REG(CTL) == 0, "one that does not start: not bound, and off");
	qt_rescan();
	ready();
	qt_check(measure(&v, &flags) == UDI_OK && v == 20178, "bound again, it works");
}

void thermal_choice(void)
{
	unsigned flags;
	int v;

	qt_check(bound() == 1 && mk_gio_units() == 1 && measure(&v, &flags) == UDI_OK && v == 20178,
		 "too few registers and the sensor of a BCM2711 are refused, the right one works");
}
