/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Registers and memory of Sun's TCX and S24 (SUNW,tcx) and of the cgthree.
 * Everything is big-endian. PROVENANCE.md names the sources.
 */
#ifndef SUNFB_HW_H
#define SUNFB_HW_H

/* ---- SUNW,tcx: register sets in the order of the PROM's "reg" property ---- */

#define TCX_DFB8	0		/* the low 8 bits of each pixel, one byte */
#define TCX_DFB24	1		/* 24 bits, one word. The top byte is not written */
#define TCX_STIP	2		/* stippler */
#define TCX_RDFB32	4		/* 24 bits and the control bits, one word */
#define TCX_RSTIP	5		/* stippler that writes the control bits as well */
#define TCX_CMAP	8		/* RAMDAC */
#define TCX_THC		9		/* timing, hardware cursor */
#define TCX_NREG	10		/* the driver uses none after these */

/* A pixel of the 24-bit planes */
#define TCX_PIXEL(r, g, b) \
	((udi_ubit32_t)(b) << 16 | (udi_ubit32_t)(g) << 8 | (udi_ubit32_t)(r))
#define TCX_PIXEL_MASK	0x00FFFFFFUL

/*
 * The stipplers have 8 bytes for each pixel. A 64-bit store at that of pixel n
 * writes a colour, in its high half, to those of the pixels n to n + 31 whose
 * bit is set in the low half. The colour of a TCX has a raster operation in its
 * upper four bits, where 3 is "copy". Bits 25:24 are the control bits of an S24.
 */
#define STIP_PIXELS	32
#define STIP_STEP	(STIP_PIXELS * 8)
#define STIP_BLACK	0x3000		/* bits 63:48, control bits 0 */
#define STIP_BLACK_24	0x3300		/* control bits 3: direct colour */

#define THC_MISC	0x818
#define MISC_ERR_IENAB	0x20000000UL	/* "software error" interrupt */
#define MISC_VSYNC_OFF	0x02000000UL
#define MISC_HSYNC_OFF	0x01000000UL
#define MISC_VIDEO	0x00000400UL
#define MISC_IENAB	0x00000020UL
#define THC_CURSXY	0x8FC		/* S24 only */
#define CURSOR_AWAY	0x7FFF7FFFUL	/* all ones could mean -1,-1 */
#define THC_LEN		0x81C		/* without the cursor */
#define THC_LEN_S24	0xA00

/* ---- cgthree: one register set, the whole SBus slot ------------------------ */

#define CG3_REGS	0x400000UL
#define CG3_MEM		0x800000UL
#define CG3_REGS_LEN	0x20

#define CG3_CTRL	0x10		/* bytes from here on */
#define CTRL_IENAB	0x80		/* vertical blank interrupt */
#define CTRL_VIDEO	0x40
#define CTRL_CURSOR	0x10		/* interrupt at a line, not wanted */
#define CG3_STATUS	0x11
#define STATUS_INTR	0x80		/* pending. A write clears it */
#define STATUS_ID	0x0F
#define ID_COLOUR	0x01
#define CG3_TIMING	0x14		/* to 0x1F */
#define N_TIMING	12

/* ---- the palette of both --------------------------------------------------- */

#define DAC_ADDR	0x0
#define DAC_CMAP	0x4
#define DAC_LEN		0x8

#endif
