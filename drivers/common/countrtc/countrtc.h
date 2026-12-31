/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/common/countrtc/countrtc.h -- a real-time clock on the platform bus
 * that is one counter from 1970-01-01 00:00:00 UTC, in seconds or
 * nanoseconds, or a binary calendar, with one alarm. countrtc.c is the whole
 * driver except for the registers. A package adds one file that defines
 * countrtc_hw.
 */
#ifndef COUNTRTC_H
#define COUNTRTC_H

/* The memory of the register list, in 32-bit words. */
#define CRTC_M_LO	0		/* a count: the lower half */
#define CRTC_M_HI	1		/* and the upper, 0 if there is none */
#define CRTC_M_PROBE	2		/* what probe() looks at */
#define CRTC_M_WORDS	16

/* The units of a time in M_LO and M_HI. */
#define CRTC_SECONDS	0
#define CRTC_NANOSECONDS 1
#define CRTC_CALENDAR	2		/* M_HI is the year, M_LO as below */
#define CRTC_PACK(month, day, hour, min, sec) \
	((udi_ubit32_t)(month) << 22 | (udi_ubit32_t)(day) << 17 | \
	 (udi_ubit32_t)(hour) << 12 | (udi_ubit32_t)(min) << 6 | (sec))
/* The alarm of a calendar only has to tell 64 years apart. Less than half of
 * them ahead, the sign of a difference shows whether its time has come. */
#define CRTC_CALENDAR_AHEAD	(31 * 365UL * 86400UL)

/*
 * The entry labels of the register list. Its own labels start at 10.
 *   READ   the time to M_LO and M_HI
 *   SET    set the time from there. A result other than 0: it was not taken
 *   ARM    set the alarm from there, enable its interrupt, then as READ.
 *          The core looks at that time: if the alarm's has come meanwhile, it
 *          does not wait for the interrupt.
 *   OFF    disable the alarm and take back an interrupt
 *   PROBE  read what probe() needs. The device may be another one
 *   START  start a clock that stands still. It ends with 1 if that fails
 */
#define CRTC_L_READ	1
#define CRTC_L_SET	2
#define CRTC_L_ARM	3
#define CRTC_L_OFF	4
#define CRTC_L_PROBE	5
#define CRTC_L_START	6

/* The answer of probe(). */
#define CRTC_PRESENT	0x1		/* the device is there */
#define CRTC_ALARM	0x2		/* and has an alarm */
#define CRTC_STOPPED	0x4		/* START it. Its time means nothing */

typedef struct {
	const char	*name;		/* also the child's "identifier" */
	udi_pio_trans_t	*regs;
	udi_pio_trans_t	*intr;		/* interrupt preprocessing */
	udi_ubit16_t	regs_len, intr_len;
	udi_ubit32_t	window;		/* bytes of registers needed */
	udi_ubit8_t	unit;		/* CRTC_SECONDS and so on */
	udi_ubit32_t	max_hi;		/* the largest M_HI of a time */
	udi_ubit16_t	max_year;	/* that it falls in */
	unsigned	(*probe)(const udi_ubit32_t *mem);
} countrtc_hw_t;

extern const countrtc_hw_t countrtc_hw;

/* ---- PIO ------------------------------------------------------------------ */

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))
#define B1		UDI_PIO_1BYTE
#define B2		UDI_PIO_2BYTE
#define B4		UDI_PIO_4BYTE
#define R0		UDI_PIO_R0
#define R1		UDI_PIO_R1
#define R6		UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
/* mem word w = register, and back */
#define RD(reg, w)	IN(R1, reg), IMM(R6, (w) * 4), \
			{ UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, R1 }
#define WR(reg, w)	IMM(R6, (w) * 4), \
			{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, R1 }, \
			{ UDI_PIO_OUT + UDI_PIO_DIRECT + R1, B4, (reg) }
/* register = 16-bit constant */
#define WRI(reg, v)	IMM(R1, v), \
			{ UDI_PIO_OUT + UDI_PIO_DIRECT + R1, B4, (reg) }

/*
 * An interrupt list is CRTC_INTR_HEAD, code that goes to label 9 if the
 * interrupt is not the device's, or else silences it and ends, and
 * CRTC_INTR_TAIL. Entry 0 runs once at the attachment.
 */
#define CRTC_INTR_HEAD	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0), \
			{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, \
			ENDI(0), \
			LABEL(1), LABEL(2), LABEL(3)
#define CRTC_INTR_TAIL	LABEL(9), \
			IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0), \
			{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, \
			ENDI(0)

#endif
