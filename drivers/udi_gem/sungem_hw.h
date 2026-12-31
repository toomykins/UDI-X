/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Sun's GEM Ethernet MAC as Apple built it into its Uni-N bridges ("GMAC"),
 * and the IEEE 802.3 clause 22 and 40 registers of its PHY. PROVENANCE.md
 * names the sources.
 */
#ifndef SUNGEM_HW_H
#define SUNGEM_HW_H

/* ---- registers in BAR 0, 32 bits each, little-endian --------------------- */

#define GEM_CFG		0x0004
#define  GEM_CFG_BURST		0x0001UL	/* bursts without limit. Reads
						 * as 0 if the chip cannot. */
#define  GEM_CFG_TX_LIMIT(n)	((udi_ubit32_t)(n) << 1)	/* 64 bytes */
#define  GEM_CFG_RX_LIMIT(n)	((udi_ubit32_t)(n) << 6)
#define  GEM_CFG_READ_MULTIPLE	0x0800UL	/* PCI memory read multiple */
#define  GEM_CFG_RX_FIX		0x1000UL	/* receiver after an overflow */
/* Interrupt status. Reading GEM_STAT clears bits 0 to 6, reading GEM_STAT2
 * nothing. The others go away when the register that they stand for is read. */
#define GEM_STAT	0x000c
#define GEM_MASK	0x0010	/* set bits do not interrupt */
#define GEM_STAT2	0x001c
#define  GEM_INT_TX		0x00000001UL	/* a frame that asked for it */
#define  GEM_INT_RX		0x00000010UL	/* a frame is in its buffer */
#define  GEM_INT_NO_RXBUF	0x00000020UL	/* no free receive descriptor */
#define  GEM_INT_RX_TAG		0x00000040UL	/* the receive FIFO is garbled */
#define  GEM_INT_TXMAC		0x00004000UL	/* see GEM_TXMAC_STAT */
#define  GEM_INT_RXMAC		0x00008000UL	/* see GEM_RXMAC_STAT */
#define  GEM_INT_PCI		0x00040000UL	/* see GEM_PCI_STAT */
#define GEM_PCI_STAT	0x1000	/* cleared by reading */
#define GEM_RESET	0x1010
#define  GEM_RESET_BOTH		0x3UL		/* sender 1, receiver 2 */

#define GEM_TX_KICK	0x2000	/* the descriptor after the last valid one */
#define GEM_TX_CFG	0x2004
#define  GEM_DMA_ENABLE		0x1UL		/* and a ring of 32 */
#define  GEM_TX_CFG_THRESHOLD	(0x7ffUL << 10)	/* a frame is sent when it is
						 * complete in the FIFO */
#define GEM_TX_RING	0x2008	/* bus address, 2 KiB aligned */
#define GEM_TX_RING_HI	0x200c
#define GEM_TX_DONE	0x2100	/* the descriptor after the last one sent */

#define GEM_WOL_CSR	0x3010	/* Wake-on-LAN, 0: off */

#define GEM_RX_CFG	0x4000
#define  GEM_RX_CFG_128		0x01000000UL	/* DMA starts at 128 bytes */
#define GEM_RX_RING	0x4004
#define GEM_RX_RING_HI	0x4008
#define GEM_RX_KICK	0x4100	/* as GEM_TX_KICK, a multiple of 4 */
#define GEM_RX_DONE	0x4104
#define GEM_RX_BLANK	0x4108	/* interrupt after so many frames, or a time */
#define  GEM_RX_BLANK_1		0x1001UL	/* 1 frame or 2048 PCI clocks */

#define GEM_TXMAC_RESET	0x6000	/* write 1, reads 0 when done */
#define GEM_RXMAC_RESET	0x6004
#define GEM_SEND_PAUSE	0x6008
#define GEM_TXMAC_STAT	0x6010	/* these three are cleared by reading */
#define  GEM_TXMAC_UNDERRUN	0x0002UL
#define  GEM_TXMAC_TOO_LONG	0x0004UL
#define GEM_RXMAC_STAT	0x6014
#define  GEM_RXMAC_OVERFLOW	0x0002UL
#define GEM_CTRL_STAT	0x6018
#define GEM_TXMAC_MASK	0x6020	/* set bits do not reach GEM_STAT */
#define GEM_RXMAC_MASK	0x6024
#define GEM_CTRL_MASK	0x6028
#define GEM_TXMAC_CFG	0x6030
#define GEM_RXMAC_CFG	0x6034	/* bit 0 must read 0 before others change */
#define  GEM_MAC_ENABLE		0x0001UL	/* in both */
#define  GEM_TXMAC_NO_CARRIER	0x0002UL	/* ignore the carrier */
#define  GEM_TXMAC_NO_COLL	0x0004UL	/* ignore collisions */
#define  GEM_TXMAC_IPG0		0x0008UL
#define  GEM_TXMAC_PERSIST	0x0010UL	/* never give a frame up */
#define  GEM_TXMAC_EXTEND	0x0200UL	/* 1000 Mbit/s half duplex */
#define  GEM_RXMAC_ALL		0x0008UL
#define  GEM_RXMAC_GROUPS	0x0010UL
#define  GEM_RXMAC_HASH		0x0020UL
#define  GEM_RXMAC_EXTEND	0x0100UL
#define GEM_CTRL_CFG	0x6038	/* pause frames, 0: none */
#define GEM_XIF_CFG	0x603c
#define  GEM_XIF_MII_OUT	0x0001UL
#define  GEM_XIF_NO_ECHO	0x0004UL	/* deaf while sending */
#define  GEM_XIF_GMII		0x0008UL	/* 1000 Mbit/s */
#define  GEM_XIF_LINK_LED	0x0020UL
#define  GEM_XIF_FULL_LED	0x0040UL
#define GEM_IPG0	0x6040
#define GEM_IPG1	0x6044
#define GEM_IPG2	0x6048
#define GEM_SLOT_TIME	0x604c
#define GEM_MIN_FRAME	0x6050
#define GEM_MAX_FRAME	0x6054
#define  GEM_MAX_BURST		0x20000000UL
#define GEM_PREAMBLE	0x6058
#define GEM_JAM		0x605c
#define GEM_ATTEMPTS	0x6060
#define GEM_CTRL_TYPE	0x6064
#define GEM_ADDR(n)	(0x6080 + 4 * (udi_ubit32_t)(n))
				/* 16 bits each, 0 has the last two bytes of
				 * the station's address. 3 to 5 are a second
				 * one, 6 to 8 that of pause frames, 9 to 13 a
				 * pattern and its mask. */
#define GEM_HASH(n)	(0x60c0 + 4 * (udi_ubit32_t)(n))	/* 16 of 16 bits */
#define GEM_COUNTER(n)	(0x6100 + 4 * (udi_ubit32_t)(n))	/* 11 of them */
#define GEM_SEED	0x6130

#define GEM_MIF_FRAME	0x620c
#define  GEM_MIF_READ		0x60020000UL
#define  GEM_MIF_WRITE		0x50020000UL
#define  GEM_MIF_PHY(a)		((udi_ubit32_t)(a) << 23)
#define  GEM_MIF_REG(r)		((udi_ubit32_t)(r) << 18)
#define  GEM_MIF_DONE		0x00010000UL
#define GEM_MIF_CFG	0x6210
#define  GEM_MIF_CFG_AUTO	0x0007UL	/* second bus, polling and
						 * bit-banging */
#define GEM_PCS_MODE	0x9050
#define  GEM_PCS_MODE_MII	0x4UL		/* MII or GMII, no SerDes */
#define GEM_REGS	0x9060	/* the driver uses nothing from here on */

/* ---- descriptors: four little-endian words ------------------------------- */

#define GD_STATUS	0
#define GD_MORE		1
#define GD_BUFFER	2	/* bus address, word 3 has its high half */
#define GD_WORDS	4

#define GD_TX_LAST	0x40000000UL	/* of the frame. Bits 14:0 the length */
#define GD_TX_FIRST	0x80000000UL
#define GD_TX_INT	0x1UL		/* in GD_MORE: interrupt when sent */
#define GD_RX_OWN	0x80000000UL	/* the chip clears it */
#define GD_RX_LENGTH(w)	((w) >> 16 & 0x7fff)	/* with the FCS */
#define GD_RX_SIZE(n)	((udi_ubit32_t)(n) << 16)	/* of the buffer */
#define GD_RX_BAD	0x40000000UL	/* in GD_MORE: a bad FCS */

/* ---- the PHY ------------------------------------------------------------- */

#define PHY_BMCR	0
#define  BMCR_RESTART		0x0200
#define  BMCR_ISOLATE		0x0400
#define  BMCR_POWER_DOWN	0x0800
#define  BMCR_AUTO		0x1000
#define PHY_BMSR	1
#define  BMSR_LINK		0x0004
#define  BMSR_AUTO_DONE		0x0020
#define  BMSR_EXTENDED		0x0100	/* registers 9, 10 and 15 exist */
#define PHY_ID1		2
#define PHY_ID2		3
#define PHY_ANAR	4
#define PHY_ANLPAR	5
#define  AN_802_3		0x0001
#define  AN_10_HALF		0x0020
#define  AN_10_FULL		0x0040
#define  AN_100_HALF		0x0080
#define  AN_100_FULL		0x0100
#define  AN_ALL			(AN_802_3 | AN_10_HALF | AN_10_FULL | \
				 AN_100_HALF | AN_100_FULL)
#define PHY_GBCR	9
#define  GBCR_1000_FULL		0x0200
#define PHY_GBSR	10
#define  GBSR_1000_HALF		0x0400
#define  GBSR_1000_FULL		0x0800

#endif
