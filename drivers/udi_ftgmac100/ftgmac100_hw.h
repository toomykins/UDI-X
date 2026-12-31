/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The Faraday FTGMAC100 Ethernet MAC as Aspeed builds it into its BMC chips,
 * the MDIO controller of the AST2600, and the IEEE 802.3 clause 22 and 40
 * registers of a PHY. PROVENANCE.md names the sources.
 */
#ifndef FTGMAC100_HW_H
#define FTGMAC100_HW_H

/* ---- registers of the MAC, 32 bits each, little-endian -------------------- */

#define FT_ISR		0x00	/* interrupt status, write 1 to clear */
#define FT_IER		0x04	/* interrupt enable, same bits */
#define  FT_INT_RX		0x001UL	/* a frame is in its buffer */
#define  FT_INT_NO_RXBUF	0x004UL	/* no free receive descriptor */
#define  FT_INT_RX_LOST		0x008UL	/* receive FIFO full */
#define  FT_INT_TX		0x010UL	/* a frame has left */
#define  FT_INT_TX_LOST		0x080UL	/* collisions or underrun */
#define  FT_INT_BUS_ERR		0x100UL	/* the DMA got an AHB error */
#define FT_MAC_HIGH	0x08	/* address bytes 0 and 1 */
#define FT_MAC_LOW	0x0c	/* address bytes 2 to 5 */
#define FT_HASH0	0x10	/* multicast hash, bins 0 to 31 */
#define FT_HASH1	0x14	/* bins 32 to 63 */
#define FT_TX_POLL	0x18	/* write: look at the transmit ring */
#define FT_RX_POLL	0x1c	/* write: look at the receive ring */
#define FT_TX_RING	0x20	/* bus address, 16-byte aligned */
#define FT_RX_RING	0x24
#define FT_ITC		0x30	/* interrupt timer */
#define  FT_ITC_EACH_FRAME	0x1010UL	/* no coalescing, both ways */
#define FT_APTC		0x34	/* automatic polling */
#define  FT_APTC_RX_1		0x1UL	/* receive ring, shortest period */
#define FT_DBLAC	0x38	/* DMA bursts and descriptor sizes */
#define  FT_DBLAC_RX_LOW(n)	((udi_ubit32_t)(n))		/* eighths */
#define  FT_DBLAC_RX_HIGH(n)	((udi_ubit32_t)(n) << 3)	/* eighths */
#define  FT_DBLAC_RX_THR_EN	0x40UL
#define  FT_DBLAC_BURST_512	0xf00UL	/* both directions */
#define  FT_DBLAC_RXDES(bytes)	((udi_ubit32_t)(bytes) / 8 << 12)
#define  FT_DBLAC_TXDES(bytes)	((udi_ubit32_t)(bytes) / 8 << 16)
#define FT_REVR		0x40	/* revision, and a switch on the AST2500 */
#define  FT_REVR_NEW_MDIO	0x80000000UL
#define FT_FEAR		0x44	/* features: FIFO sizes, RX 2:0, TX 5:3 */
#define FT_TPAFCR	0x48	/* FIFO sizes in use, RX 26:24, TX 29:27 */
#define  FT_TPAFCR_FIFOS	0x3f000000UL
#define FT_RBSR		0x4c	/* receive buffer size, a multiple of 8 */
#define FT_MACCR	0x50
#define  FT_MACCR_TXDMA		0x00000001UL
#define  FT_MACCR_RXDMA		0x00000002UL
#define  FT_MACCR_TXMAC		0x00000004UL
#define  FT_MACCR_RXMAC		0x00000008UL
#define  FT_MACCR_FULL_DUPLEX	0x00000100UL
#define  FT_MACCR_GIGA		0x00000200UL
#define  FT_MACCR_ADD_CRC	0x00000400UL
#define  FT_MACCR_LINK_LEVEL	0x00000800UL	/* PHY link input is a level */
#define  FT_MACCR_RX_RUNT	0x00001000UL	/* deliver and mark them */
#define  FT_MACCR_RX_ALL	0x00004000UL
#define  FT_MACCR_RX_HASH	0x00008000UL
#define  FT_MACCR_RX_MULTI	0x00010000UL
#define  FT_MACCR_RX_BROAD	0x00020000UL
#define  FT_MACCR_FAST		0x00080000UL	/* 100 Mbit/s */
#define  FT_MACCR_RESET		0x80000000UL
#define FT_TM		0x58	/* test mode */
#define  FT_TM_AST2600		0x18000000UL	/* no TX valid and no idle
						 * check in the arbiter, which
						 * can hang the transmitter */
#define FT_PHYCR	0x60
#define  FT_PHYCR_CLOCK		0x3fUL		/* MDC divider */
#define  FT_PHYCR_PHY(a)	((udi_ubit32_t)(a) << 16)
#define  FT_PHYCR_REG(r)	((udi_ubit32_t)(r) << 21)
#define  FT_PHYCR_READ		0x04000000UL
#define  FT_PHYCR_WRITE		0x08000000UL
#define FT_PHYDATA	0x64	/* 15:0 to write, 31:16 as read */
#define FT_REGS		0x6c	/* the driver uses nothing from here on */

/* ---- the MDIO controller of the AST2600 ------------------------------------ */

#define AM_CTRL		0x00
#define  AM_CTRL_FIRE		0x80000000UL
#define  AM_CTRL_C22		0x10000000UL
#define  AM_CTRL_READ		0x08000000UL
#define  AM_CTRL_WRITE		0x04000000UL
#define  AM_CTRL_PHY(a)		((udi_ubit32_t)(a) << 21)
#define  AM_CTRL_REG(r)		((udi_ubit32_t)(r) << 16)
#define AM_DATA		0x04	/* 15:0 as read */
#define  AM_DATA_IDLE		0x00010000UL
#define AM_REGS		0x08

/* ---- descriptors: four little-endian words ------------------------------------ */

#define FD_STATUS	0	/* word 0 */
#define FD_OPTIONS	1
#define FD_BUFFER	3	/* bus address */

#define FD_LAST_IN_RING	0x40000000UL	/* Aspeed; bit 15 in other builds */
#define FD_FIRST	0x20000000UL	/* of the frame */
#define FD_LAST		0x10000000UL	/* of the frame */
#define FD_LENGTH	0x00003fffUL
#define FD_TX_OWN	0x80000000UL	/* set: the MAC's */
#define FD_TX_INT	0x80000000UL	/* word 1: interrupt when sent */
#define FD_RX_READY	0x80000000UL	/* set: the driver's */
#define FD_RX_RUNT	0x00200000UL
/* odd nibble, runt, too long, bad CRC, receive error */
#define FD_RX_ERRORS	0x007c0000UL

/* ---- the PHY ---------------------------------------------------------------- */

#define PHY_BMCR	0
#define  BMCR_1000		0x0040
#define  BMCR_FULL		0x0100
#define  BMCR_RESTART		0x0200
#define  BMCR_ISOLATE		0x0400
#define  BMCR_POWER_DOWN	0x0800
#define  BMCR_AUTO		0x1000
#define  BMCR_100		0x2000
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
#define  GBCR_1000_HALF		0x0100
#define  GBCR_1000_FULL		0x0200
#define PHY_GBSR	10
#define  GBSR_1000_HALF		0x0400
#define  GBSR_1000_FULL		0x0800

#endif
