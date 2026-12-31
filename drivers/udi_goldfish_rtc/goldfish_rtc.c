/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_goldfish_rtc/goldfish_rtc.c -- the registers of the real-time
 * clock of Google's Goldfish virtual platform, a 64-bit counter of
 * nanoseconds with an alarm. The rest of the driver is
 * ../common/countrtc/countrtc.c. PROVENANCE.md has the sources.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/countrtc/countrtc.h"

#define TIME_LOW	0x00	/* read: also latches TIME_HIGH */
#define TIME_HIGH	0x04
#define ALARM_LOW	0x08	/* write: arms the alarm */
#define ALARM_HIGH	0x0C
#define IRQ_ENABLED	0x10
#define CLEAR_ALARM	0x14	/* write: disarm */
#define ALARM_STATUS	0x18	/* 1: armed and not reached */
#define CLEAR_INTERRUPT	0x1C	/* write */
#define WINDOW		0x20

#define PATTERN_1	0x2A5A	/* for ALARM_HIGH, which arms nothing */
#define PATTERN_2	0x15A5

static udi_pio_trans_t regs[] = {
	LABEL(CRTC_L_READ),
	RD(TIME_LOW, CRTC_M_LO),
	RD(TIME_HIGH, CRTC_M_HI),
	ENDI(0),

	/* The clock runs between the writes. From a lower half of 0 it takes
	 * 4 s to carry into the upper one, so that cannot go wrong. */
	LABEL(CRTC_L_SET),
	WRI(TIME_LOW, 0),
	WR(TIME_HIGH, CRTC_M_HI),
	WR(TIME_LOW, CRTC_M_LO),
	ENDI(0),

	LABEL(CRTC_L_ARM),
	WRI(IRQ_ENABLED, 0),
	WRI(CLEAR_ALARM, 1),
	WRI(CLEAR_INTERRUPT, 1),
	WR(ALARM_HIGH, CRTC_M_HI),
	WR(ALARM_LOW, CRTC_M_LO),
	WRI(IRQ_ENABLED, 1),
	BR(CRTC_L_READ),

	LABEL(CRTC_L_OFF),
	WRI(IRQ_ENABLED, 0),
	WRI(CLEAR_ALARM, 1),
	WRI(CLEAR_INTERRUPT, 1),
	ENDI(0),

	LABEL(CRTC_L_PROBE),
	WRI(IRQ_ENABLED, 0),
	WRI(CLEAR_ALARM, 1),
	WRI(ALARM_HIGH, PATTERN_1),
	RD(ALARM_HIGH, CRTC_M_PROBE),
	WRI(ALARM_HIGH, PATTERN_2),
	RD(ALARM_HIGH, CRTC_M_PROBE + 1),
	WRI(ALARM_HIGH, 0),
	BR(CRTC_L_READ)
};

/* No register shows a pending interrupt. But the driver enables it only with
 * an alarm that is armed, and the alarm is over when it interrupts. */
static udi_pio_trans_t intr[] = {
	CRTC_INTR_HEAD,
	IN(R0, IRQ_ENABLED),
	SKIPNZ(R0), BR(9),
	IN(R0, ALARM_STATUS),
	SKIPZ(R0), BR(9),
	WRI(IRQ_ENABLED, 0),
	WRI(CLEAR_INTERRUPT, 1),
	ENDI(0),
	CRTC_INTR_TAIL
};

static unsigned
probe(const udi_ubit32_t *mem)
{
	/* The first version of the device has no alarm. */
	if (mem[CRTC_M_PROBE] == PATTERN_1 && mem[CRTC_M_PROBE + 1] == PATTERN_2)
		return CRTC_PRESENT | CRTC_ALARM;
	/* There is no ID. Nothing there would read as zeroes or ones. */
	if (mem[CRTC_M_HI] == 0 || mem[CRTC_M_HI] == 0xFFFFFFFFUL) {
		udi_debug_printf("goldfish-rtc: no clock answers\n");
		return 0;
	}
	return CRTC_PRESENT;
}

const countrtc_hw_t countrtc_hw = {
	"goldfish-rtc", regs, intr, NELEM(regs), NELEM(intr), WINDOW,
	TRUE, 0x7FFFFFFFUL, 2262,	/* signed, until 2262-04-11 23:47:16 */
	probe
};
