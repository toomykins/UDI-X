/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_pl031/pl031.c -- the registers of the Arm PrimeCell Real Time
 * Clock (PL031), a 32-bit counter of seconds with a match register. The rest
 * of the driver is ../common/countrtc/countrtc.c.
 *
 * Written from the technical reference manual, Arm DDI 0224C.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/countrtc/countrtc.h"

#define DR	0x000		/* the time */
#define MR	0x004		/* interrupt when the time equals this */
#define LR	0x008		/* write: set the time */
#define CR	0x00C		/* bit 0: runs */
#define IMSC	0x010		/* 1: interrupt enabled */
#define MIS	0x018		/* 1: interrupt pending and enabled */
#define ICR	0x01C		/* write 1: clear it */
#define PERIPHID 0xFE0		/* 4 registers of 8 bits, then PCELLID */
#define WINDOW	0x1000

#define M_CR	CRTC_M_PROBE
#define M_ID	(CRTC_M_PROBE + 1)

#define ID(n)	RD(PERIPHID + 4 * (n), M_ID + (n))

static udi_pio_trans_t regs[] = {
	LABEL(CRTC_L_READ),
	RD(DR, CRTC_M_LO),
	IMM(R1, 0), IMM(R6, CRTC_M_HI * 4),
	{ UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, R1 },
	ENDI(0),

	/* RTCDR shows the new time two cycles of PCLK later. An alarm is
	 * compared with it next, so spend them on a read. */
	LABEL(CRTC_L_SET),
	WR(LR, CRTC_M_LO),
	IN(R1, LR),
	ENDI(0),

	/* The match is an equality, so a time that has passed gives no
	 * interrupt for 136 years. A match between the writes of MR and ICR is
	 * lost. The core sees both in the time read last. */
	LABEL(CRTC_L_ARM),
	WRI(IMSC, 0),
	WR(MR, CRTC_M_LO),
	WRI(ICR, 1),
	WRI(IMSC, 1),
	BR(CRTC_L_READ),

	LABEL(CRTC_L_OFF),
	WRI(IMSC, 0),
	WRI(ICR, 1),
	ENDI(0),

	LABEL(CRTC_L_PROBE),
	RD(CR, M_CR),
	ID(0), ID(1), ID(2), ID(3), ID(4), ID(5), ID(6), ID(7),
	ENDI(0),

	LABEL(CRTC_L_START),
	WRI(CR, 1),
	ENDI(0)
};

static udi_pio_trans_t intr[] = {
	CRTC_INTR_HEAD,
	IN(R0, MIS),
	{ UDI_PIO_AND_IMM + R0, B4, 1 },
	SKIPNZ(R0), BR(9),
	WRI(IMSC, 0),
	WRI(ICR, 1),
	ENDI(0),
	CRTC_INTR_TAIL
};

static unsigned
probe(const udi_ubit32_t *mem)
{
	udi_ubit32_t periph = 0, pcell = 0;
	int i;

	for (i = 3; i >= 0; i--) {
		periph = periph << 8 | (mem[M_ID + i] & 0xFF);
		pcell = pcell << 8 | (mem[M_ID + 4 + i] & 0xFF);
	}
	/* Part 0x031 by Arm (0x41), any revision and configuration. ST's
	 * variants have another designer, and one has other registers. */
	if ((periph & 0xFFFFFUL) != 0x41031UL || pcell != 0xB105F00DUL) {
		udi_debug_printf("pl031: PeriphID %08x PCellID %08x is another device\n",
				 (unsigned)periph, (unsigned)pcell);
		return 0;
	}
	/* START only if it stands still: writing CR again would reset the
	 * time. The other bits of CR are not defined. */
	return CRTC_PRESENT | CRTC_ALARM | ((mem[M_CR] & 1) ? 0 : CRTC_STOPPED);
}

const countrtc_hw_t countrtc_hw = {
	"pl031", regs, intr, NELEM(regs), NELEM(intr), WINDOW,
	FALSE, 0, 2106,		/* until 2106-02-07 06:28:15 */
	probe
};
