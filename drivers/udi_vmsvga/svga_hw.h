/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The part of the VMware SVGA II register interface that svga.c uses. The
 * names follow VMware's "SVGA Device Interface and Programming Model". */
#ifndef SVGA_HW_H
#define SVGA_HW_H

/* BAR 0, I/O. Both are 32 bits wide, so the second one is not aligned. */
#define SVGA_INDEX		0
#define SVGA_VALUE		1
#define SVGA_IO_LEN		5

/* Registers, by index */
#define SVGA_REG_ID		0
#define SVGA_REG_ENABLE		1
#define SVGA_REG_WIDTH		2
#define SVGA_REG_HEIGHT		3
#define SVGA_REG_MAX_WIDTH	4
#define SVGA_REG_MAX_HEIGHT	5
#define SVGA_REG_BPP		7
#define SVGA_REG_PSEUDOCOLOR	8
#define SVGA_REG_RED_MASK	9
#define SVGA_REG_GREEN_MASK	10
#define SVGA_REG_BLUE_MASK	11
#define SVGA_REG_PITCH		12	/* BYTES_PER_LINE */
#define SVGA_REG_FB_OFFSET	14
#define SVGA_REG_VRAM_SIZE	15
#define SVGA_REG_FB_SIZE	16
#define SVGA_REG_CAPS		17
#define SVGA_REG_MEM_SIZE	19	/* of the FIFO's BAR */
#define SVGA_REG_CONFIG_DONE	20	/* 1: the FIFO is set up */
#define SVGA_REG_SYNC		21	/* write: work on the FIFO now */
#define SVGA_REG_BUSY		22	/* 0: done with that */

#define SVGA_ID_2		0x90000002UL

/* BAR 2, the command FIFO. It starts with four registers: byte offsets of the
 * first command word, of the end, of the driver's next word and of the word
 * that the device reads next. */
#define SVGA_FIFO_MIN		0x0
#define SVGA_FIFO_MAX		0x4
#define SVGA_FIFO_NEXT		0x8
#define SVGA_FIFO_STOP		0xC
#define SVGA_FIFO_START		0x10	/* the smallest MIN */
#define SVGA_FIFO_LEAST		10240	/* the smallest MAX - MIN */

#define SVGA_CMD_UPDATE		1	/* x, y, width, height */
#define SVGA_UPDATE_WORDS	5

#endif
