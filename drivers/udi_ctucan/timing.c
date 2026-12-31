/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_ctucan/timing.c -- bit timing for CTU CAN FD cores.
 *
 * A bit is 1 + PROP + PH1 + PH2 time quanta of BRP clocks. It is sampled
 * after PH1. This looks for the smallest prescaler that gives the exact rate
 * within the fields, and puts the sample point near 80 %, as in the examples
 * of the data sheet (2.8.1).
 */

#define UDI_VERSION	0x101
#include <udi.h>
#include "timing.h"

#define MIN_QUANTA	8
#define SSP_NONE	(1UL << 8)	/* no secondary sample point */

typedef struct {
	udi_ubit32_t prop, ph1, ph2, sjw;	/* limits */
} limits_t;

typedef struct {
	udi_ubit32_t brp, prop, ph1, ph2, sjw;
} timing_t;

static udi_boolean_t
find(udi_ubit32_t rate, const limits_t *max, timing_t *t)
{
	udi_ubit32_t n;

	for (t->brp = 1; t->brp <= 255; t->brp++) {
		n = CTUCAN_CLOCK / (t->brp * rate);
		if (n < MIN_QUANTA)
			return FALSE;
		if (n * t->brp * rate != CTUCAN_CLOCK)
			continue;
		t->ph2 = n / 5 < 2 ? 2 : n / 5;
		t->ph1 = t->ph2;
		t->prop = n - 1 - t->ph1 - t->ph2;
		if (t->prop > max->prop || t->ph1 > max->ph1 || t->ph2 > max->ph2)
			continue;
		t->sjw = t->ph2 / 2 > max->sjw ? max->sjw : t->ph2 / 2;
		return TRUE;
	}
	return FALSE;
}

udi_ubit32_t
ctucan_btr(udi_ubit32_t bitrate)
{
	static const limits_t max = { 127, 63, 63, 31 };
	timing_t t;

	if (bitrate == 0 || bitrate > CTUCAN_MAX_BITRATE || !find(bitrate, &max, &t))
		return 0;
	return t.prop | t.ph1 << 7 | t.ph2 << 13 | t.brp << 19 | t.sjw << 27;
}

udi_ubit32_t
ctucan_btr_fd(udi_ubit32_t bitrate)
{
	static const limits_t max = { 63, 31, 31, 31 };
	timing_t t;

	if (bitrate == 0 || bitrate > CTUCAN_MAX_DATA_RATE || !find(bitrate, &max, &t))
		return 0;
	return t.prop | t.ph1 << 7 | t.ph2 << 13 | t.brp << 19 | t.sjw << 27;
}

/*
 * Above about 1 Mbit/s a transmitter sees its own bits too late for the
 * ordinary sample point. The core measures that delay and adds the offset,
 * in clocks: here the ordinary sample point. Slower rates do without.
 */
udi_ubit32_t
ctucan_ssp(udi_ubit32_t btr_fd)
{
	udi_ubit32_t brp = btr_fd >> 19 & 0xFF;
	udi_ubit32_t sample = 1 + (btr_fd & 0x3F) + (btr_fd >> 7 & 0x1F);
	udi_ubit32_t bit = brp * (sample + (btr_fd >> 13 & 0x1F));

	return bit < CTUCAN_CLOCK / 1000000UL ? brp * sample : SSP_NONE;
}
