/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The ATA cell of Apple's mac-io chips and its channel of the descriptor-
 * based DMA controller (DBDMA). PROVENANCE.md names the sources.
 */
#ifndef MACIO_IDE_REG_H
#define MACIO_IDE_REG_H

/* ---- register set 0: the ATA cell --------------------------------------- */

/* The ATA registers are 16 bytes apart. All are bytes but Data, 16 bits. */
#define R_DATA		0x000
#define R_ERR		0x010	/* read: Error, write: Features */
#define R_CNT		0x020	/* ATAPI: Interrupt Reason */
#define R_LBAL		0x030
#define R_LBAM		0x040	/* ATAPI: Byte Count low */
#define R_LBAH		0x050	/* ATAPI: Byte Count high */
#define R_DEV		0x060
#define R_STAT		0x070	/* read: Status, write: Command */
#define R_CTL		0x160	/* read: Alternate Status, write: Control */

/* 32 bits, little-endian */
#define R_TIMING	0x200
#define R_INTR		0x300	/* KeyLargo and later only */
#define INTR_DEVICE_BIT	30	/* the drive's INTRQ */

#define IDE_LEN		0x204	/* what the driver maps, without */
#define IDE_LEN_INTR	0x304	/* and with R_INTR */

#define DC_NIEN		0x02
#define DC_SRST		0x04
#define IR_COD		0x01
#define IR_IO		0x02

/*
 * R_TIMING counts periods of the cell's clock: access is how long a strobe
 * is active, recovery the rest of the cycle. It holds one setting each for
 * PIO and multiword DMA, and the one of an "ata-4" cell another for Ultra
 * DMA with an enable bit.
 */
#define T33_CLOCK_NS		30
#define T33_ACCESS_SHIFT	11
#define T33_RECOVERY_SHIFT	16
#define T33_DMA_MASK		0x003ff800UL	/* with the half-tick bit */
#define T66_CLOCK_NS		15
#define T66_ACCESS_SHIFT	10
#define T66_RECOVERY_SHIFT	15
#define T66_DMA_MASK		0x1ffffc00UL	/* with all of Ultra DMA */

/* ---- register set 1: one DBDMA channel, 32 bits, little-endian ----------- */

#define D_CONTROL	0x00	/* upper half: which bits to write */
#define D_STATUS	0x04
#define D_CMDPTR	0x0c	/* 16-byte aligned */
#define D_INTR_SEL	0x10
#define D_BRANCH_SEL	0x14
#define D_WAIT_SEL	0x18
#define DBDMA_LEN	0x1c

#define DS_RUN		0x8000
#define DS_PAUSE	0x4000
#define DS_FLUSH	0x2000
#define DS_WAKE		0x1000
#define DS_DEAD		0x0800
#define DS_ACTIVE	0x0400

/* A command: 16 bytes, all fields little-endian. */
#define CMD_COUNT	0	/* 16 bits: bytes to transfer */
#define CMD_OP		2	/* 16 bits */
#define CMD_ADDR	4	/* 32 bits */
#define CMD_DEP		8	/* 32 bits: branch address and the like */
#define CMD_RESIDUE	12	/* 16 bits, written back: bytes left */
#define CMD_STATUS	14	/* 16 bits, written back: D_STATUS */
#define CMD_SIZE	16

/* Without interrupt, branch and wait conditions, on the data stream. */
#define OP_OUTPUT_LAST	0x1000
#define OP_INPUT_LAST	0x3000
#define OP_STOP		0x7000

#endif
