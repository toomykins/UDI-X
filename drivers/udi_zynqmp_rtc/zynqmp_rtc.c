/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_zynqmp_rtc/zynqmp_rtc.c -- the registers of the real-time clock
 * in Xilinx's Zynq UltraScale+ and Versal chips, a 32-bit counter of seconds
 * with an alarm. The rest of the driver is ../common/countrtc/countrtc.c. See
 * PROVENANCE.md.
 *
 * The counter takes a new time only when its current second ends. The driver
 * therefore writes the time of that moment, one second more. Until then
 * CURRENT_TIME still has the old time, and the new one is SET_TIME_READ less
 * that second. The seconds status, cleared when the time is set, tells when the
 * moment has come. Its interrupt is never used.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/countrtc/countrtc.h"

#define SET_TIME_WRITE	0x00
#define SET_TIME_READ	0x04		/* what was written there */
#define CALIB_WRITE	0x08
#define CALIB_READ	0x0C		/* cycles of the oscillator in a second, less 1 */
#define  CALIB_DEFAULT	0x7FFF
#define CURRENT_TIME	0x10
#define ALARM		0x18
#define INT_STATUS	0x20		/* write 1 to clear */
#define  SECONDS	1
#define  ALARMED	2
#define INT_MASK	0x24		/* 1: interrupt disabled */
#define INT_EN		0x28		/* write 1 to enable */
#define INT_DIS		0x2C		/* and to disable */
#define CONTROL		0x40
#define  OSC_EN_HIGH	0x0100		/* the upper halves of these bits */
#define  BATTERY_HIGH	0x8000		/* run from the battery when power fails */
#define WINDOW		0x44

#define M_CONTROL	CRTC_M_PROBE
#define M_FRESH		(CRTC_M_PROBE + 1)	/* 1: set, and the second goes on */

#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }	/* v is signed */
#define MINUS_1		0xFFFF
#define R2		UDI_PIO_R2
/* Set bits of the upper half of CONTROL. */
#define CONTROL_ON(high) \
	IMM(R2, high), { UDI_PIO_SHIFT_LEFT + R2, B4, 16 }, \
	IN(R1, CONTROL), { UDI_PIO_OR + R1, B4, R2 }, OUT(R1, CONTROL)

static udi_pio_trans_t regs[] = {
	LABEL(CRTC_L_READ),
	LOAD(R0, M_FRESH), SKIPNZ(R0), BR(10),
	IN(R0, INT_STATUS), ANDI(R0, SECONDS), SKIPZ(R0), BR(10),
	IN(R1, SET_TIME_READ), ADDI(R1, MINUS_1), BR(11),
	LABEL(10),
	IMM(R0, 0), STORE(M_FRESH, R0),
	IN(R1, CURRENT_TIME),
	LABEL(11),
	STORE(CRTC_M_LO, R1),
	IMM(R1, 0), STORE(CRTC_M_HI, R1),
	ENDI(0),

	/* QEMU's clock cannot be set. It shows in SET_TIME_READ. */
	LABEL(CRTC_L_SET),
	IMM(R0, 0), STORE(M_FRESH, R0),
	LOAD(R2, CRTC_M_LO), ADDI(R2, 1), OUT(R2, SET_TIME_WRITE),
	WRI(INT_STATUS, SECONDS),
	IN(R1, SET_TIME_READ), { UDI_PIO_XOR + R1, B4, R2 },
	SKIPZ(R1), ENDI(1),
	IMM(R0, 1), STORE(M_FRESH, R0),
	ENDI(0),

	/* The alarm compares for equality. The core sees in the time read last
	 * if its second is over. */
	LABEL(CRTC_L_ARM),
	WRI(INT_DIS, ALARMED),
	WR(ALARM, CRTC_M_LO),
	WRI(INT_STATUS, ALARMED),
	WRI(INT_EN, ALARMED),
	BR(CRTC_L_READ),

	/* Also at bind, where the seconds' interrupt may be on. */
	LABEL(CRTC_L_OFF),
	WRI(INT_DIS, ALARMED | SECONDS),
	WRI(INT_STATUS, ALARMED),
	ENDI(0),

	/* No register identifies the device. One that reads as all ones is absent
	 * and gets no writes. */
	LABEL(CRTC_L_PROBE),
	RD(CONTROL, M_CONTROL),
	ADDI(R1, 1), SKIPNZ(R1), ENDI(0),
	CONTROL_ON(BATTERY_HIGH),
	IN(R1, CALIB_READ), SKIPNZ(R1), BR(12),
	ENDI(0),
	LABEL(12),
	WRI(CALIB_WRITE, CALIB_DEFAULT),
	ENDI(0),

	LABEL(CRTC_L_START),
	CONTROL_ON(OSC_EN_HIGH),
	ENDI(0)
};

static udi_pio_trans_t intr[] = {
	CRTC_INTR_HEAD,
	IN(R0, INT_STATUS), ANDI(R0, ALARMED), SKIPNZ(R0), BR(9),
	/* The status stays for the whole second, even if it is cleared. So an
	 * alarm that was dealt with may still be there on a shared line. */
	IN(R0, INT_MASK), ANDI(R0, ALARMED), SKIPZ(R0), BR(9),
	WRI(INT_DIS, ALARMED),
	WRI(INT_STATUS, ALARMED),
	ENDI(0),
	CRTC_INTR_TAIL
};

static unsigned
probe(const udi_ubit32_t *mem)
{
	udi_ubit32_t control = mem[M_CONTROL];

	if (control == 0xFFFFFFFFUL) {
		udi_debug_printf("zynqmp-rtc: no clock answers\n");
		return 0;
	}
	return CRTC_PRESENT | CRTC_ALARM |
	       ((control >> 16 & OSC_EN_HIGH) ? 0 : CRTC_STOPPED);
}

const countrtc_hw_t countrtc_hw = {
	"zynqmp-rtc", regs, intr, NELEM(regs), NELEM(intr), WINDOW,
	FALSE, 0, 2106,		/* until 2106-02-07 06:28:15 */
	probe
};
