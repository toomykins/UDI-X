/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Registers of the SMSC LAN9118 family. The datasheet's names, shortened. */
#ifndef LAN9118_HW_H
#define LAN9118_HW_H

#define LAN_REGS	0x100

/* FIFO ports. All addresses of a data port are the same port. */
#define RX_DATA		0x00
#define TX_DATA		0x20
#define FIFO_WINDOW	32
#define RX_STATUS	0x40
#define TX_STATUS	0x48

#define ID_REV		0x50
#define IRQ_CFG		0x54
#define  IRQ_EN		0x100UL
#define  IRQ_HIGH	0x10UL		/* counts for push-pull only */
#define  IRQ_PUSH_PULL	0x01UL
#define INT_STS		0x58		/* write 1 to clear */
#define INT_EN		0x5c
#define  INT_RXSTOP	0x01000000UL
#define  INT_RXE	0x4000
#define  INT_TXE	0x2000
#define  INT_TDFO	0x0400		/* transmit data FIFO overrun */
#define  INT_TSFL	0x0080		/* transmit status above its level */
#define  INT_RSFL	0x0008		/* receive status above its level */
#define  INT_ALL	(INT_RXE | INT_TXE | INT_TDFO | INT_TSFL | INT_RSFL)
#define BYTE_TEST	0x64
#define  BYTE_TEST_VALUE 0x87654321UL
#define FIFO_INT	0x68
#define  FIFO_INT_VALUE	0x48000000UL	/* both status levels are 0 */
#define RX_CFG		0x6c
#define TX_CFG		0x70
#define  TX_CFG_ON	2
#define  TX_CFG_STOP	1
#define HW_CFG		0x74
#define  HW_CFG_VALUE	0x00150000UL	/* bit 20 must be 1; the default FIFO sizes */
#define  HW_CFG_SRST_TO	2
#define  HW_CFG_SRST	1
#define RX_FIFO_INF	0x7c		/* 23-16 statuses, 15-0 bytes */
#define TX_FIFO_INF	0x80		/* 23-16 statuses, 15-0 bytes free */
#define PMT_CTRL	0x84
#define  PMT_READY	1
#define RX_DROP		0xa0		/* reading clears it */
#define MAC_CMD		0xa4
#define  MAC_BUSY	0x80000000UL
#define  MAC_READ	0x40000000UL
#define MAC_DATA	0xa8
#define E2P_CMD		0xb0
#define  E2P_BUSY	0x80000000UL

/* MAC registers, behind MAC_CMD and MAC_DATA */
#define MAC_CR		1
#define  CR_RCVOWN	0x00800000UL	/* do not receive what we send; half duplex */
#define  CR_FDPX	0x00100000UL
#define  CR_MCPAS	0x00080000UL	/* all multicasts */
#define  CR_PRMS	0x00040000UL
#define  CR_HPFILT	0x00002000UL	/* multicasts by hash, the rest exactly */
#define  CR_TXEN	0x8
#define  CR_RXEN	0x4
#define MAC_ADDRH	2
#define MAC_ADDRL	3
#define MAC_HASHH	4
#define MAC_HASHL	5
#define MII_ACC		6
#define  MII_PHY	(1 << 11)	/* the internal PHY */
#define  MII_WRITE	2
#define  MII_BUSY	1
#define MII_DATA	7
#define MAC_FLOW	8
#define MAC_VLAN1	9

/* PHY registers */
#define PHY_BMCR	0
#define  BMCR_ANENABLE	0x1000
#define  BMCR_ANRESTART	0x0200
#define PHY_BMSR	1
#define  BMSR_ANEGDONE	0x0020
#define  BMSR_LINK	0x0004
#define PHY_ANAR	4
#define  AN_100FD	0x0100
#define  AN_100		0x0080
#define  AN_10FD	0x0040
#define  AN_ALL		0x01E1		/* these, 10 half and IEEE 802.3 */
#define PHY_ANLPAR	5
#define PHY_MODE	17
#define  PHY_EDPWRDOWN	0x2000		/* power down without a cable */

/* Transmit commands */
#define TXA_WHOLE	0x3000UL	/* first and last segment */
#define TXB_TAG_SHIFT	16
#define TXS_ERROR	0x8000UL
#define TXS_COLL_SHIFT	3		/* 4 bits */
#define TXS_NO_COUNT	0x0100UL	/* 16 collisions: the count is not valid */

/* Receive status */
#define RXS_LEN(s)	((s) >> 16 & 0x3FFF)	/* with FCS */
#define RXS_ERROR	0x8000UL
#define RXS_BROADCAST	0x2000UL
#define RXS_MULTICAST	0x0400UL

#endif
