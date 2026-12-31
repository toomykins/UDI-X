/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_ethoc/ethoc_hw.h -- registers and buffer descriptors of the
 * OpenCores Ethernet MAC, from its specification, revision 1.19, and the PHY
 * registers of IEEE 802.3 clause 22.
 *
 * Registers and descriptors are 32 bits wide and take no other access. Their
 * byte order depends on how the chip connects the core to its bus.
 */
#ifndef ETHOC_HW_H
#define ETHOC_HW_H

#define R_MODER		0x00
#define  MODER_RXEN	0x00000001UL
#define  MODER_TXEN	0x00000002UL
#define  MODER_PRO	0x00000020UL	/* take frames for any station */
#define  MODER_FULLD	0x00000400UL
#define  MODER_CRCEN	0x00002000UL	/* append the checksum */
#define  MODER_PAD	0x00008000UL	/* fill up short frames */
#define R_INT_SOURCE	0x04		/* events, write 1 to clear */
#define R_INT_MASK	0x08		/* events that interrupt */
#define  INT_TXB	0x0001		/* a frame was sent */
#define  INT_TXE	0x0002		/* or could not be sent */
#define  INT_RXB	0x0004		/* a frame was received */
#define  INT_RXE	0x0008		/* with an error */
#define  INT_BUSY	0x0010		/* a frame was lost: no descriptor */
#define  INT_ALL	0x007f		/* these and those of PAUSE frames */
#define R_IPGT		0x0c		/* gap between frames */
#define  IPGT_HALF	0x12
#define  IPGT_FULL	0x15
#define R_IPGR1		0x10
#define  IPGR1_USUAL	0x0c
#define R_IPGR2		0x14
#define  IPGR2_USUAL	0x12
#define R_PACKETLEN	0x18		/* shortest << 16, longest */
#define R_COLLCONF	0x1c
#define  COLLCONF_USUAL	0x000f003fUL	/* 15 retries, 64-byte window */
#define R_TX_BD_NUM	0x20		/* the first ones send, the rest receive */
#define R_CTRLMODER	0x24		/* PAUSE frames */
#define R_MIIMODER	0x28		/* divisor of the management clock, even */
#define R_MIICOMMAND	0x2c
#define  MIICMD_READ	0x00000002UL
#define  MIICMD_WRITE	0x00000004UL
#define R_MIIADDRESS	0x30
#define  MIIADDR(phy, reg) ((udi_ubit32_t)(reg) << 8 | (phy))
#define R_MIITX_DATA	0x34
#define R_MIIRX_DATA	0x38
#define R_MIISTATUS	0x3c
#define  MIISTAT_BUSY	0x00000002UL
#define R_MAC_ADDR0	0x40		/* bytes 2 to 5 of the address, 5 lowest */
#define R_MAC_ADDR1	0x44		/* bytes 0 and 1, 1 lowest */
#define R_HASH0		0x48		/* group addresses, bins 0 to 31 */
#define R_HASH1		0x4c		/* 32 to 63 */

/* 128 descriptors in the MAC: a word with the length in the upper half and
 * these flags, and a word with the address of the frame. */
#define R_BD(n)		(0x400 + (udi_ubit32_t)(n) * 8)
#define R_END		0x800
#define BD_LEN(n)	((udi_ubit32_t)(n) << 16)
#define BD_OWN		0x8000		/* the MAC's: ready to send, or empty */
#define BD_IRQ		0x4000
#define BD_WRAP		0x2000		/* the last one of its ring */
#define BD_TX_CRC	0x0800
#define BD_TX_RETRIES(s) ((s) >> 4 & 15)
#define BD_TX_ERRORS	0x010d		/* underrun, retry limit, late
					 * collision, no carrier */
#define BD_RX_ERRORS	0x006f		/* overrun, invalid symbol, too long,
					 * too short, checksum, late collision.
					 * An odd nibble at the end is none. */

/* PHY */
#define MII_BMCR	0
#define  BMCR_100	0x2000
#define  BMCR_ANEN	0x1000
#define  BMCR_ANRESTART	0x0200
#define  BMCR_FULL	0x0100
#define MII_BMSR	1
#define  BMSR_ESTATEN	0x0100		/* knows 1000 Mbit/s */
#define  BMSR_ACOMP	0x0020
#define  BMSR_LINK	0x0004		/* stays 0 after a loss until read */
#define MII_PHYID1	2
#define MII_ANAR	4
#define  AN_802_3	0x0001
#define  AN_10		0x0020
#define  AN_10_FULL	0x0040
#define  AN_100		0x0080
#define  AN_100_FULL	0x0100
#define MII_ANLPAR	5
#define MII_CTRL1000	9

#endif
