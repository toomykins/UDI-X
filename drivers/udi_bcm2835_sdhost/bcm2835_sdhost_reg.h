/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Registers of the BCM2835 SDHOST controller. The "BCM2835 ARM Peripherals"
 * manual leaves this block out. PROVENANCE.md says where the facts come from.
 * All registers are 32 bits wide and little-endian.
 */
#ifndef BCM2835_SDHOST_REG_H
#define BCM2835_SDHOST_REG_H

#define SDH_CMD		0x00
#define  SDH_CMD_NEW		0x8000	/* start; reads 1 until the command ended */
#define  SDH_CMD_FAIL		0x4000
#define  SDH_CMD_BUSYWAIT	0x0800	/* wait for the end of busy (R1b) */
#define  SDH_CMD_NO_RESP	0x0400
#define  SDH_CMD_LONG_RESP	0x0200
#define  SDH_CMD_WRITE		0x0080
#define  SDH_CMD_READ		0x0040
#define SDH_ARG		0x04
#define SDH_TOUT	0x08		/* data and busy timeout, card clocks */
#define  SDH_TOUT_RESET		0xf00000UL
#define SDH_CDIV	0x0c		/* card clock = core clock / (n + 2) */
#define  SDH_CDIV_MAX		0x7ff
#define SDH_RSP0	0x10		/* bits 31..0 of the response, RSP3 127..96 */
#define SDH_RSP1	0x14
#define SDH_RSP2	0x18
#define SDH_RSP3	0x1c
#define SDH_HSTS	0x20		/* write 1 to clear */
#define  SDH_HSTS_BUSY		0x0400	/* the end of busy */
#define  SDH_HSTS_BLOCK		0x0200	/* the end of a block */
#define  SDH_HSTS_SDIO		0x0100
#define  SDH_HSTS_DATA_TOUT	0x0080
#define  SDH_HSTS_CMD_TOUT	0x0040
#define  SDH_HSTS_CRC16		0x0020
#define  SDH_HSTS_CRC7		0x0010
#define  SDH_HSTS_FIFO		0x0008	/* overrun or underrun */
#define  SDH_HSTS_DATA		0x0001	/* the FIFO wants service */
#define SDH_VDD		0x30
#define  SDH_VDD_ON		0x0001
#define SDH_EDM		0x34		/* state machine and FIFO */
#define  SDH_EDM_FORCE_DATA	0x00080000UL	/* go to the data state */
#define  SDH_EDM_RD_THR_SHIFT	14
#define  SDH_EDM_WR_THR_SHIFT	9
#define  SDH_EDM_THR_MASK	0x1fUL
#define  SDH_EDM_COUNT_SHIFT	4	/* words in the FIFO */
#define  SDH_EDM_COUNT_MASK	0x1f
#define  SDH_EDM_FSM_MASK	0x0f
#define  SDH_FSM_IDENT		0x0
#define  SDH_FSM_DATA		0x1
#define  SDH_FSM_READWAIT	0x4
#define  SDH_FSM_WRITESTART1	0xa
#define SDH_HCFG	0x38
#define  SDH_HCFG_BUSY_EN	0x0400
#define  SDH_HCFG_BLOCK_EN	0x0100
#define  SDH_HCFG_SDIO_EN	0x0020
#define  SDH_HCFG_DATA_EN	0x0010
#define  SDH_HCFG_SLOW		0x0008	/* CDIV also in the data state */
#define  SDH_HCFG_WIDE_EXT	0x0004	/* 4 data lines */
#define  SDH_HCFG_WIDE_INT	0x0002	/* 32-bit FIFO accesses */
#define SDH_HBCT	0x3c		/* bytes per block */
#define SDH_DATA	0x40		/* the FIFO */
#define SDH_HBLC	0x50		/* blocks */
#define SDH_REG_SIZE	0x54		/* what the driver maps */

#define SDH_FIFO_WORDS	16

#endif
