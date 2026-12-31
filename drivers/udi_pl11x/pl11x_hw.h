/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Registers of the Arm PrimeCell colour LCD controllers PL110 (ARM DDI 0161E)
 * and PL111 (ARM DDI 0293C). All are 32 bits wide.
 */
#ifndef PL11X_HW_H
#define PL11X_HW_H

#define R_TIMING0	0x00		/* horizontal, in pixels */
#define TIMING0(ppl, sync, front, back) \
	(((ppl) / 16 - 1) << 2 | ((sync) - 1) << 8 | ((front) - 1) << 16 | \
	 ((back) - 1) << 24)
#define R_TIMING1	0x04		/* vertical, in lines */
#define TIMING1(lpp, sync, front, back) \
	(((lpp) - 1) | ((sync) - 1) << 10 | (front) << 16 | (back) << 24)
#define R_TIMING2	0x08		/* clock and polarity */
#define T2_PCD(pcd)	(((pcd) & 31) | ((pcd) >> 5) << 27)
#define T2_IVS		0x00000800UL	/* vertical sync is active low */
#define T2_IHS		0x00001000UL	/* and so is horizontal sync */
#define T2_CPL(clocks)	(((clocks) - 1) << 16)
#define T2_BCD		0x04000000UL	/* bypass the pixel clock divider */
#define R_TIMING3	0x0C		/* line end signal */
#define R_UPBASE	0x10		/* upper panel, or the whole screen */
#define R_LPBASE	0x14
#define R_18		0x18		/* these two change places, see below */
#define R_1C		0x1C
#define R_RIS		0x20		/* raw interrupt status */
#define R_MIS		0x24		/* the same, only what IMSC lets through */
#define R_ICR		0x28
#define R_PERIPHID0	0xFE0		/* four registers of 8 bits */
#define R_PCELLID0	0xFF0		/* four more */
#define REGS_LEN	0x1000

/* What the timing registers can hold. */
#define MAX_WIDTH	1024
#define MAX_HEIGHT	1024
#define MAX_HPORCH	256		/* also horizontal sync */
#define MAX_VSYNC	64
#define MAX_VPORCH	255
#define MAX_DIVISOR	1025		/* PCD + 2 */

/*
 * LCDControl is register 0x1C and the interrupt mask LCDIMSC 0x18 in the
 * PL110. In the PL111 it is the other way round, and so it is in the PL110 of
 * the Versatile boards, although it identifies itself as an ordinary one.
 */
#define CR_EN		0x0001UL
#define CR_BPP(code)	((udi_ubit32_t)(code) << 1)
#define BPP_1555	4
#define BPP_888		5
#define BPP_565		6		/* PL111 only */
#define CR_TFT		0x0020UL
#define CR_BGR		0x0100UL	/* red and blue change places */
#define CR_PWR		0x0800UL
#define CR_VCOMP_FRONT	0x3000UL	/* interrupt when the front porch starts */

#define INT_LNBU	0x04		/* the base address was taken over */
#define INT_VCOMP	0x08
#define INT_MBERROR	0x10		/* the DMA met a bus error and stopped */
#define INT_ALL		0x1E		/* these and FIFO underflow */

#define PCELLID		0xB105F00DUL
#define ID_MASK		0x000FFFFFUL	/* part number and designer (Arm) */
#define ID_PL110	0x00041110UL
#define ID_PL111	0x00041111UL

/*
 * SYS_CLCD of the Versatile boards' system registers (ARM DUI 0225D and
 * DUI 0224I). It controls the logic between the PL110 and the connectors, which
 * among other things makes 5:6:5 pixels out of the PL110's 1:5:5:5 mode.
 */
#define SYS_CLCD_LEN	4
#define CLCD_MODE_888	0x00UL
#define CLCD_MODE_565	0x03UL		/* blue in the low bits */
#define CLCD_IO_ON	0x04UL
#define CLCD_PWR3V5	0x10UL
#define CLCD_CONTROL	0x3FUL		/* the mode and the four power switches */

#endif
