/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Registers of the ARM PrimeCell Multimedia Card Interface, PL180 and PL181,
 * from the PL180 Technical Reference Manual (ARM DDI 0172A), chapter 3.
 * All are 32 bits wide and little-endian.
 */
#ifndef PL181_REG_H
#define PL181_REG_H

#define MCI_POWER	0x00
#define MCI_CLOCK	0x04
#define MCI_ARGUMENT	0x08
#define MCI_COMMAND	0x0C
#define MCI_RESPONSE0	0x14		/* to 0x20 */
#define MCI_DATATIMER	0x24
#define MCI_DATALENGTH	0x28
#define MCI_DATACTRL	0x2C
#define MCI_STATUS	0x34
#define MCI_CLEAR	0x38
#define MCI_MASK0	0x3C
#define MCI_MASK1	0x40
#define MCI_FIFO	0x80		/* the same FIFO up to 0xBC */
#define MCI_ID		0xFE0		/* eight registers of one byte */
#define MCI_REGS_LEN	0x1000

#define POWER_UP	0x02		/* supply on, card bus still off */
#define POWER_ON	0x03

/* card clock = MCLK / (2 * (divider + 1)) */
#define CLOCK_DIV_MAX	255
#define CLOCK_ENABLE	0x100

#define COMMAND_RESPONSE 0x040
#define COMMAND_LONG	0x080
#define COMMAND_ENABLE	0x400

#define DATACTRL_ENABLE	0x01
#define DATACTRL_READ	0x02
#define DATACTRL_BLOCK_SHIFT 4		/* log2 of the block length */

/* STATUS, and the same bits in MASK0, MASK1 and (0 to 10) CLEAR */
#define ST_CMDCRCFAIL	0x00000001UL
#define ST_DATACRCFAIL	0x00000002UL
#define ST_CMDTIMEOUT	0x00000004UL
#define ST_DATATIMEOUT	0x00000008UL
#define ST_TXUNDERRUN	0x00000010UL
#define ST_RXOVERRUN	0x00000020UL
#define ST_CMDRESPEND	0x00000040UL
#define ST_CMDSENT	0x00000080UL
#define ST_DATAEND	0x00000100UL
#define ST_STARTBITERR	0x00000200UL
#define ST_TXHALFEMPTY_BIT 14
#define ST_RXHALFFULL_BIT 15
#define ST_TXDATAAVLBL_BIT 20
#define ST_RXDATAAVLBL_BIT 21
#define ST_STATIC	0x7FF

#define ST_CMD_ANY	(ST_CMDCRCFAIL | ST_CMDTIMEOUT | ST_CMDRESPEND | \
			 ST_CMDSENT)
#define ST_DATA_ERROR	0x023A		/* CRC, timeout, FIFO, start bit */

/*
 * Peripheral identification: configuration 31:24, revision 23:20, designer
 * 19:12 (0x41, ARM), part 11:0.  Other designers' versions differ in their
 * registers, and other configurations in the depth of the FIFO.
 */
#define ID_MASK		0xFF0FFFFEUL	/* any revision, PL180 or PL181 */
#define ID_PL180	0x00041180UL
#define ID_PRIMECELL	0xB105F00DUL

#endif
