/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_ls7a_rtc/ls7a_rtc.c -- the registers of the real-time clock of
 * Loongson's LS7A bridge: its "time of year" calendar and the first of the
 * three alarms of that. The rest of the driver is
 * ../common/countrtc/countrtc.c. PROVENANCE.md has the sources.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/countrtc/countrtc.h"

#define TOYTRIM		0x20
#define TOYWRITE0	0x24	/* month to tenth of a second, from bit 0 up: */
				/* 4 tenth, 6 s, 6 min, 5 hour, 5 day, 6 month */
#define TOYWRITE1	0x28	/* the year, from 1900 */
#define TOYREAD0	0x2C
#define TOYREAD1	0x30
#define TOYMATCH0	0x34	/* 6 s, 6 min, 5 hour, 5 day, 4 month, 6 year */
#define RTCCTRL		0x40
#define WINDOW		0x78

#define TOYEN		0x0800
#define OSCEN		0x0100
#define RUNS		(TOYEN | OSCEN)
#define BUSY_TIME	0x0001	/* TOYWRITE is on its way to the 32 kHz side */
#define BUSY_MATCH	0x0002	/* TOYMATCH0 is */

#define M_CTRL		CRTC_M_PROBE

#define R2		UDI_PIO_R2
#define R3		UDI_PIO_R3
#define R4		UDI_PIO_R4
#define R5		UDI_PIO_R5
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (udi_ubit16_t)(v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ORI(r, v)	{ UDI_PIO_OR_IMM + (r), B4, (v) }
#define XOR(r, s)	{ UDI_PIO_XOR + (r), B4, (s) }
#define OR(r, s)	{ UDI_PIO_OR + (r), B4, (s) }
#define SUB(r, s)	{ UDI_PIO_SUB + (r), B4, (s) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define LDM(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STM(r, w)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }

/* Wait until a write has arrived, normally two or three periods of 32 kHz and
 * at most 1 ms. Uses R4, R5 and the labels n and n + 1. */
#define WAIT(bit, n) \
	IMM(R5, 40), \
	LABEL(n), \
	IN(R4, RTCCTRL), ANDI(R4, bit), \
	SKIPNZ(R4), BR((n) + 1), \
	{ UDI_PIO_DELAY, 0, 25 }, \
	ADDI(R5, -1), \
	SKIPZ(R5), BR(n), \
	LABEL((n) + 1)

static udi_pio_trans_t regs[] = {
	/* Again if a new year began between the two. */
	LABEL(CRTC_L_READ),
	IN(R2, TOYREAD1),
	IN(R0, TOYREAD0),
	IN(R3, TOYREAD1),
	XOR(R2, R3),
	SKIPZ(R2), IN(R0, TOYREAD0),
	SHR(R0, 4), STM(R0, CRTC_M_LO),
	ADDI(R3, 1900), STM(R3, CRTC_M_HI),
	ENDI(0),

	/* Each write takes effect alone, and the clock runs. QEMU's corrects a
	 * date that the year does not have. So the year is written while it is
	 * 15 June, which every year has and which is far from its ends. */
	LABEL(CRTC_L_SET),
	WAIT(BUSY_TIME, 10),
	IMM(R0, 0x19E0), SHL(R0, 16), OUT(R0, TOYWRITE0),
	WAIT(BUSY_TIME, 12),
	LDM(R0, CRTC_M_HI), ADDI(R0, -1900), OUT(R0, TOYWRITE1),
	WAIT(BUSY_TIME, 14),
	LDM(R0, CRTC_M_LO), SHL(R0, 4), OUT(R0, TOYWRITE0),
	WAIT(BUSY_TIME, 16),
	ENDI(0),

	/* The match is an equality of whole seconds. */
	LABEL(CRTC_L_ARM),
	WAIT(BUSY_MATCH, 20),
	LDM(R0, CRTC_M_HI), ADDI(R0, -1900), SHL(R0, 26),
	LDM(R1, CRTC_M_LO), OR(R0, R1), OUT(R0, TOYMATCH0),
	WAIT(BUSY_MATCH, 22),
	BR(CRTC_L_READ),

	/* There is no enable bit. Month 0 never comes. */
	LABEL(CRTC_L_OFF),
	WAIT(BUSY_MATCH, 24),
	WRI(TOYMATCH0, 0),
	WAIT(BUSY_MATCH, 26),
	ENDI(0),

	LABEL(CRTC_L_PROBE),
	RD(RTCCTRL, M_CTRL),
	BR(CRTC_L_READ),

	/* The other bits belong to the 32-bit counter beside this clock. */
	LABEL(CRTC_L_START),
	WRI(TOYTRIM, 0),
	IN(R0, RTCCTRL), ORI(R0, RUNS), OUT(R0, RTCCTRL),
	IN(R0, RTCCTRL), ANDI(R0, RUNS),
	IMM(R1, RUNS), XOR(R0, R1),
	SKIPZ(R0), ENDI(1),
	ENDI(0)
};

/*
 * No register shows a pending interrupt. It is this clock's if an alarm is set
 * and its time has come. TOYREAD0 without the tenths has the layout of
 * TOYMATCH0, and the sign of the difference is right for less than 32 years:
 * CRTC_CALENDAR_AHEAD. (If the clock is set back by more with an alarm on, the
 * worst is that the core looks and arms it again.) TOYREAD0 is read first: if
 * the year ends in between, the time is too late and not too early, and the core
 * looks again.
 */
static udi_pio_trans_t intr[] = {
	CRTC_INTR_HEAD,
	IN(R2, TOYMATCH0),
	SKIPNZ(R2), BR(9),
	IN(R0, TOYREAD0), SHR(R0, 4),
	IN(R1, TOYREAD1), SHL(R1, 26),
	OR(R0, R1), SUB(R0, R2),
	{ UDI_PIO_CSKIP + R0, B4, UDI_PIO_NNEG }, BR(9),
	WRI(TOYMATCH0, 0),
	ENDI(0),
	CRTC_INTR_TAIL
};

static unsigned
probe(const udi_ubit32_t *mem)
{
	/* There is no ID. Most bits of RTCCTRL are reserved. */
	if (mem[M_CTRL] == 0xFFFFFFFFUL) {
		udi_debug_printf("ls7a-rtc: no clock answers\n");
		return 0;
	}
	return CRTC_PRESENT | CRTC_ALARM |
	       ((mem[M_CTRL] & RUNS) == RUNS ? 0 : CRTC_STOPPED);
}

const countrtc_hw_t countrtc_hw = {
	"ls7a-rtc", regs, intr, NELEM(regs), NELEM(intr), WINDOW,
	CRTC_CALENDAR, 2099, 2099,	/* what it takes 2100 for is not known */
	probe
};
