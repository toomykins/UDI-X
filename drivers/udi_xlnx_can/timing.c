/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_xlnx_can/timing.c -- bit timing.
 *
 * A bit is 1 + TS1 + TS2 time quanta of BRP clocks, and is sampled after TS1.
 * This looks for the setting closest to the rate, with the smallest prescaler,
 * and puts the sample point near 80 %. It may be off by 0.1 %, because clocks
 * are often described as 99990001 Hz or similar. The registers hold all values
 * less one.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#include <udi.h>
#include <udi_physio.h>
#include "xlnx_can.h"

static const struct {
	udi_ubit32_t max_rate, min_quanta, ts1, ts2, sjw;	/* limits */
	udi_ubit8_t ts2_shift, sjw_shift;
} fields[] = {
	{ XCAN_MAX_BITRATE, 8, 16, 8, 4, 4, 7 },		/* XCAN_FIFO */
	{ XCAN_MAX_BITRATE, 8, 256, 128, 128, 8, 16 },		/* XCAN_FD */
	{ XCAN_MAX_DATA_RATE, 5, 32, 16, 16, 8, 16 }		/* XCAN_FD_DATA */
};

#define MAX_TDC_OFFSET	63
#define MAX_CLOCK	1000000000UL

udi_boolean_t
xcan_timing(udi_ubit32_t clock, udi_ubit32_t bitrate, xcan_phase_t phase,
	    xcan_timing_t *t)
{
	udi_ubit32_t brp, n, got, off, ts1, ts2, sjw, offset;
	udi_ubit32_t best = clock / 1000 + 1;

	/* The products below fit into 32 bits. */
	if (bitrate == 0 || bitrate > fields[phase].max_rate ||
	    clock > MAX_CLOCK)
		return FALSE;
	for (brp = 1; brp <= 256; brp++) {
		n = (clock + brp * bitrate / 2) / (brp * bitrate);
		if (n < fields[phase].min_quanta)
			break;
		got = n * brp * bitrate;
		off = got > clock ? got - clock : clock - got;
		if (off >= best)
			continue;
		ts2 = (n + 2) / 5;
		ts1 = n - 1 - ts2;
		if (ts1 > fields[phase].ts1 || ts2 > fields[phase].ts2)
			continue;
		best = off;
		sjw = ts2 < 2 ? 1 : ts2 / 2;
		if (sjw > fields[phase].sjw)
			sjw = fields[phase].sjw;
		t->brpr = brp - 1;
		t->btr = (ts1 - 1) | (ts2 - 1) << fields[phase].ts2_shift |
			(sjw - 1) << fields[phase].sjw_shift;
		/*
		 * Above 1 Mbit/s a transmitter sees its own bits too late for
		 * the ordinary sample point. The controller measures the delay
		 * and adds this offset, in clocks: the ordinary sample point.
		 * ISO 11898-1 allows it for prescalers of 1 and 2.
		 */
		if (phase == XCAN_FD_DATA && bitrate > XCAN_MAX_BITRATE && brp <= 2) {
			offset = brp * (1 + ts1);
			if (offset > MAX_TDC_OFFSET)
				offset = MAX_TDC_OFFSET;
			t->brpr |= F_BRPR_TDC | offset << 8;
		}
	}
	return best <= clock / 1000;
}
