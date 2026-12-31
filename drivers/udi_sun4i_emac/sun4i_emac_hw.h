/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Registers of the Allwinner A10's EMAC, all of 32 bits. Allwinner has not
 * published them: PROVENANCE.md names the sources. From MAC_CTL0 on they look
 * like those of the Ethernet block in NXP's LPC17xx. */
#ifndef SUN4I_EMAC_HW_H
#define SUN4I_EMAC_HW_H

#define EMAC_REGS	0xc4

#define EMAC_CTL	0x00
#define  CTL_RUN	0x01		/* 0 holds the EMAC in reset. In QEMU
					 * writing 1 resets it and reads as 0 */
#define  CTL_TX		0x02
#define  CTL_RX		0x04

/* Transmitter: two channels, each with room for one frame */
#define TX_MODE		0x04
#define  TX_MODE_ABORTED 0x01		/* report aborted frames */
#define  TX_MODE_DMA	0x02
#define TX_CTL(n)	(0x0c + 4 * (n))
#define  TX_CTL_START	0x01
#define TX_INS		0x14		/* the channel that TX_DATA fills */
#define TX_PL(n)	(0x18 + 4 * (n))	/* bytes in the frame */
#define TX_DATA		0x24

/* Receiver: one FIFO. Each frame is RX_MAGIC, a word with length and status,
 * and the frame with its FCS, filled up to a multiple of 4 bytes. */
#define RX_CTL		0x3c
#define  RX_AUTO_DRQ	0x00000002UL
#define  RX_DMA		0x00000004UL
#define  RX_FLUSH	0x00000008UL	/* clears itself; not in QEMU */
#define  RX_ALL		0x00000010UL	/* promiscuous */
#define  RX_CONTROL	0x00000020UL
#define  RX_BAD_FCS	0x00000040UL
#define  RX_BAD_LEN	0x00000080UL
#define  RX_TYPED	0x00000100UL	/* the length field is out of range, as
					 * it is in every frame with a type */
#define  RX_UNICAST	0x00010000UL
#define  RX_DA_FILTER	0x00020000UL
#define  RX_MULTICAST	0x00100000UL
#define  RX_HASH	0x00200000UL
#define  RX_BROADCAST	0x00400000UL
#define  RX_SA_FILTER	0x01000000UL
#define  RX_SA_INVERT	0x02000000UL
#define  RX_KNOWN	0x037301feUL	/* all of these */
#define RX_DATA		0x4c
#define  RX_MAGIC	0x0143414dUL
#define  RXH_LEN(h)	((h) & 0xFFFF)	/* with FCS */
#define  RXH_OK		0x00800000UL
#define RX_COUNT	0x50		/* frames in the FIFO; write 0 to clear */

/* Interrupts. The status holds events also while they are not enabled. */
#define INT_CTL		0x54
#define INT_STA		0x58		/* write 1 to clear */
#define  INT_TX(n)	(1U << (n))	/* frame sent */
#define  INT_ABORT(n)	(4U << (n))	/* frame aborted */
#define  INT_RX		0x100
#define  INT_ALL	0x10f

/* MAC */
#define MAC_CTL0	0x5c
#define  CTL0_FLOW	0x000cUL	/* pause frames, both directions */
#define  CTL0_RESET	0x8000UL
#define MAC_CTL1	0x60
#define  CTL1_FD	0x01UL
#define  CTL1_CHECK_LEN	0x02UL
#define  CTL1_CRC	0x10UL
#define  CTL1_PAD	0x20UL
#define MAC_IPGT	0x64		/* gap between frames */
#define  IPGT_FD	0x15
#define  IPGT_HD	0x12
#define MAC_IPGR	0x68		/* the same in half duplex */
#define  IPGR_VALUE	0x0c12
#define MAC_CLRT	0x6c		/* collision window and retries */
#define  CLRT_VALUE	0x370f
#define MAC_MAXF	0x70		/* longest frame with FCS */
#define  MAXF_VALUE	0x600		/* what other drivers set */
#define MAC_SUPP	0x74
#define  SUPP_100	0x100UL
#define MAC_A0		0x98		/* bytes 3, 4, 5 of the address, 5 lowest */
#define MAC_A1		0x9c		/* bytes 0, 1, 2 */

/* Management port */
#define MII_CFG		0x7c
#define  MII_CFG_CLOCK	0x3cUL
#define  MII_CFG_DIV72	0x34UL		/* AHB clock / 72 */
#define MII_CMD		0x80
#define  MII_CMD_READ	1
#define MII_ADDR	0x84		/* PHY << 8 | register */
#define MII_WRITE	0x88		/* starts the write */
#define MII_READ	0x8c
#define MII_IND		0x90
#define  MII_IND_BUSY	1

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

#endif
