/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Registers of the Ethernet controller in Stellaris LM3S6000 to LM3S9000 parts,
 * all of 32 bits: chapter 15 of the LM3S6965 data sheet. */
#ifndef STELLARIS_ENET_HW_H
#define STELLARIS_ENET_HW_H

#define ENET_REGS	0x3c

/* The status holds events also while they are masked. Write 1 to clear. */
#define MAC_RIS		0x00
#define MAC_IM		0x04		/* 1 lets an interrupt through */
#define  INT_RX		0x01		/* a frame is in the FIFO */
#define  INT_TXER	0x02		/* clearing it also empties the transmit FIFO */
#define  INT_TXEMP	0x04		/* the frame was sent */
#define  INT_FOV	0x08		/* no room for a frame */
#define  INT_RXER	0x10		/* a damaged frame, which is not in the FIFO */
#define  INT_MD		0x20		/* a management access has ended */
#define  INT_PHY	0x40
#define  INT_BITS	0x7f
#define MAC_RCTL	0x08
#define  RCTL_RXEN	0x01
#define  RCTL_AMUL	0x02		/* all multicasts */
#define  RCTL_PRMS	0x04
#define  RCTL_BADCRC	0x08		/* refuse frames with a wrong FCS */
#define  RCTL_RSTFIFO	0x10
#define MAC_TCTL	0x0c
#define  TCTL_TXEN	0x01
#define  TCTL_PADEN	0x02
#define  TCTL_CRC	0x04
#define  TCTL_DUPLEX	0x10

/* The two FIFOs of 2 KB. The first word of a frame has 16 bits of length and the
 * first two bytes of the frame. Sent, the length is that of the data after the
 * type field. Received, it is that of all in the FIFO: length, frame and FCS. */
#define MAC_DATA	0x10
#define  LEN_SIZE	2
#define MAC_IA0		0x14		/* the station address, first byte lowest */
#define MAC_IA1		0x18
#define MAC_THR		0x1c
#define  THR_OFF	0x3f		/* send only when told to */
#define MAC_MCTL	0x20
#define  MCTL_START	0x01		/* 0 again when it has ended */
#define  MCTL_WRITE	0x02
#define  MCTL_REG(r)	((r) << 3)
#define MAC_MDV		0x24		/* MDC = system clock / (2 * (MDV + 1)) */
#define  MDC_MAX	2500000UL	/* Hz */
#define MAC_MTXD	0x2c
#define MAC_MRXD	0x30
#define MAC_NP		0x34		/* frames in the receive FIFO */
#define  NP_MAX		31
#define MAC_TR		0x38
#define  TR_NEWTX	0x01

/* The PHY is on the chip. Registers of IEEE 802.3 and one of its own. */
#define PHY_BMCR	0
#define  BMCR_ANENABLE	0x1000
#define  BMCR_ANRESTART	0x0200
#define PHY_BMSR	1
#define  BMSR_ANEGDONE	0x0020
#define  BMSR_LINK	0x0004
#define PHY_ID1		2
#define PHY_ANAR	4
#define  AN_ALL		0x01e1		/* 10 and 100 Mbit/s, half and full duplex */
#define PHY_DIAG	18		/* what was agreed on */
#define  DIAG_DPLX	0x0800
#define  DIAG_RATE	0x0400		/* 100 Mbit/s */

/* The two user registers of the flash controller, in which the parts are
 * delivered with their station address: three bytes each, the first lowest. */
#define USER_REGS	8
#define  USER_NW	0x80000000UL	/* never written */

#endif
