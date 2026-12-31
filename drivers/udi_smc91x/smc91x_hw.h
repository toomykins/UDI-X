/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_smc91x/smc91x_hw.h -- registers and packet memory of the SMSC
 * LAN91C111, and the PHY registers of IEEE 802.3 clause 22. From the data sheet
 * DS00002276A, see PROVENANCE.md.
 *
 * The chip shows one of four banks of seven 16-bit registers at a time. The
 * eighth word selects the bank. REG() has the bank in its high digit. All
 * registers are little-endian and used 16 bits wide here, which every board
 * can do.
 */
#ifndef SMC91X_HW_H
#define SMC91X_HW_H

#define REG(bank, offset)	((bank) << 4 | (offset))
#define REG_OFFSET(r)		((r) & 15)

#define R_BANK		14		/* in every bank */
#define  BANK_ID	0x3300		/* its high byte, always */

#define R_TCR		REG(0, 0)
#define  TCR_TXENA	0x0001
#define  TCR_SWFDUP	0x8000		/* full duplex */
#define R_EPHSR		REG(0, 2)
#define  EPH_LINK_OK	0x4000		/* the nLNK pin */
#define R_RCR		REG(0, 4)
#define  RCR_PRMS	0x0002		/* promiscuous */
#define  RCR_ALMUL	0x0004		/* all multicast */
#define  RCR_RXEN	0x0100
#define  RCR_STRIP_CRC	0x0200
#define  RCR_SOFT_RST	0x8000		/* does not clear itself */
#define R_RPCR		REG(0, 10)
#define  RPCR_ANEG	0x0800		/* the internal PHY negotiates */
#define  RPCR_LEDS	0x00fc

#define R_CONFIG	REG(1, 0)
#define  CONFIG_EXT_PHY	0x0200
#define  CONFIG_POWER	0x8000		/* off: the chip sleeps */
#define R_IA(i)		REG(1, 4 + 2 * (i))	/* station address, 3 words */
#define R_CTR		REG(1, 12)
#define  CTR_DEFAULT	0x1210		/* no automatic release, no extra events */

#define R_MMUCR		REG(2, 0)
#define  MMU_BUSY	0x0001		/* read */
#define  MMU_ALLOC	0x0020		/* one packet to send */
#define  MMU_RESET	0x0040		/* free everything */
#define  MMU_RX_RELEASE	0x0080		/* the oldest received packet */
#define  MMU_RELEASE	0x00a0		/* the packet in PNR */
#define  MMU_ENQUEUE	0x00c0		/* send the packet in PNR */
#define R_PNR		REG(2, 2)	/* low: packet to access, high: allocated */
#define  ARR_FAILED	0x8000
#define R_FIFO		REG(2, 4)	/* low: packet sent, high: packet received */
#define  FIFO_TEMPTY	0x0080
#define  FIFO_REMPTY	0x8000
#define R_PTR		REG(2, 6)
#define  PTR_RCV	0x8000		/* in the oldest received packet, not PNR's */
#define  PTR_AUTO	0x4000		/* count up */
#define  PTR_READ	0x2000
#define  PTR_NOT_EMPTY	0x0800		/* written data is on its way to memory */
#define R_DATA		REG(2, 8)
#define R_INT		REG(2, 12)	/* low: status, acknowledge; high: mask */
#define  INT_RCV	0x0001		/* the receive FIFO is not empty */
#define  INT_TX		0x0002		/* the completion FIFO is not empty */
#define  INT_ALLOC	0x0008		/* an allocation succeeded */
#define  INT_RX_OVRN	0x0010

#define R_MT(i)		REG(3, 2 * (i))	/* multicast table, 4 words */
#define R_MGMT		REG(3, 8)
#define  MGMT_MDO	0x0001
#define  MGMT_MDI	0x0002
#define  MGMT_MCLK	0x0004
#define  MGMT_MDOE	0x0008
#define R_REV		REG(3, 10)
#define  REV_CHIP(r)	((r) >> 4 & 15)
#define  CHIP_91C111	9

/*
 * A packet in the chip's memory: status word, byte count, data, and a last
 * word that has the control byte in its high half and, if the length is odd,
 * the last byte of data in its low half. The count includes all of these.
 */
#define PKT_OVERHEAD	6
#define PKT_SIZE	2048
#define CONTROL_ODD	0x20

#define TS_TX_SUC	0x0001		/* sent */

#define RS_ALGNERR	0x8000
#define RS_BADCRC	0x2000
#define RS_TOOSHORT	0x0400

#define MII_BMCR	0
#define  BMCR_ANRESTART	0x0200
#define  BMCR_ANEN	0x1000
#define MII_BMSR	1
#define  BMSR_LINK	0x0004
#define MII_PHYID1	2
#define MII_ANAR	4
#define  AN_802_3	0x0001
#define  AN_10		0x0020
#define  AN_10_FULL	0x0040
#define  AN_100		0x0080
#define  AN_100_FULL	0x0100
#define MII_ANLPAR	5
/* management frames, turnaround included */
#define MII_READ(phy, reg) \
	(0x60000000UL | (udi_ubit32_t)(phy) << 23 | (udi_ubit32_t)(reg) << 18)
#define MII_WRITE(phy, reg, v) \
	(0x50020000UL | (udi_ubit32_t)(phy) << 23 | (udi_ubit32_t)(reg) << 18 | (v))

#endif
