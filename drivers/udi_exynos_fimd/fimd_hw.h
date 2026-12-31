/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Registers of the FIMD, the display controller of the Samsung Exynos 4210.
 * All are 32 bits wide. It has five windows, n = 0 to 4, laid over each other.
 * This driver shows window 0 and leaves the others off.
 */
#ifndef FIMD_HW_H
#define FIMD_HW_H

#define WINDOWS		5

#define R_VIDCON0	0x00
#define V0_ENVID_F	0x00000001UL	/* go on after this frame */
#define V0_ENVID	0x00000002UL	/* the output runs */
#define V0_CLKSEL_SCLK	0x00000004UL	/* the clock is SCLK_FIMD, not the bus's */
#define V0_CLKDIR	0x00000010UL	/* divide it */
#define V0_CLKVAL(d)	((udi_ubit32_t)((d) - 1) << 6)
	/* the other fields are 0: a parallel RGB interface, progressive */
#define R_VIDCON1	0x04
#define V1_INV_VDEN	0x00000010UL
#define V1_INV_VSYNC	0x00000020UL
#define V1_INV_HSYNC	0x00000040UL
#define V1_INV_VCLK	0x00000080UL
#define R_VIDTCON0	0x10		/* vertical, in lines */
#define R_VIDTCON1	0x14		/* horizontal, in pixel clocks */
#define TIMING(back, front, sync) \
	(((back) - 1) << 16 | ((front) - 1) << 8 | ((sync) - 1))
#define R_VIDTCON2	0x18
#define SIZE(w, h)	((udi_ubit32_t)((h) - 1) << 11 | ((w) - 1))

#define R_WINCON(n)	(0x20 + 4 * (n))
#define WC_ENWIN	0x00000001UL
#define WC_BPP(code)	((udi_ubit32_t)(code) << 2)
#define BPP_565		5
#define BPP_888		11		/* in 32 bits */
/* The DMA takes the first pixel from the high end of 64 bits. These change the
 * places of the halves, or of the quarters. */
#define WC_WSWP		0x00008000UL
#define WC_HAWSWP	0x00010000UL
#define R_SHADOWCON	0x34
#define SH_CHANNEL0	0x00000001UL	/* the DMA of window 0 */
#define SH_PROTECT0	0x00000400UL	/* its registers are not taken over yet */
#define R_VIDOSD0A	0x40		/* left and top */
#define R_VIDOSD0B	0x44		/* right and bottom, inclusive */
#define POSITION(x, y)	((udi_ubit32_t)(x) << 11 | (y))
#define R_VIDOSD0C	0x48		/* pixels in the window */
#define R_VIDW00ADD0	0xA0		/* where the picture starts */
#define R_VIDW00ADD1	0xD0		/* and ends */
#define R_VIDW00ADD2	0x100		/* bytes to show of a line, and to skip */
#define LINE(show, skip) ((udi_ubit32_t)(skip) << 13 | (show))

#define R_VIDINTCON0	0x130
#define IC_ENABLE	0x00000001UL	/* any interrupt */
/* The level at which the FIFO interrupt comes. That is never enabled here, so
 * the field is free, and the driver numbers its waits for a frame in it. */
#define IC_NUMBER(n)	((udi_ubit32_t)(n) << 2)
#define IC_NUMBER_MASK	0x0000001cUL
#define IC_NUMBERS	5		/* 5 to 7 are no level */
#define IC_FRAME	0x00001000UL	/* the one for each frame */
#define IC_FRONT_PORCH	0x00018000UL	/* it comes when the picture is out */
#define R_VIDINTCON1	0x134		/* pending; write 1 to clear */
#define IP_FRAME	0x02
#define IP_ALL		0x07		/* and FIFO underrun, I80 done */

#define R_DITHMODE	0x170
#define R_WINMAP0	0x180		/* one colour instead of the picture */

#define REGS_LEN	0x200

/* What the registers can hold. */
#define MAX_PORCH	256		/* also sync */
#define MAX_DIVISOR	256
#define MAX_LINE	8191		/* bytes, to show or to skip */
#define MIN_WIDTH	128		/* for bursts of 16 words */
#define MAX_WIDTH	2044		/* so MAX_LINE holds it in 32 bits */
#define MAX_HEIGHT	2048

#endif
