/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_etsec/etsec_hw.h -- registers and buffer descriptors of the
 * Freescale enhanced Three-Speed Ethernet Controller (eTSEC), and the PHY
 * registers of IEEE 802.3 clauses 22 and 28. See PROVENANCE.md for where the
 * facts come from.
 *
 * All registers are 32 bits wide, big-endian, and take no other access.
 */
#ifndef ETSEC_HW_H
#define ETSEC_HW_H

#define R_TSEC_ID	0x000
#define  ID_ETSEC	0x0124		/* upper half */
#define R_IEVENT	0x010		/* events, write 1 to clear */
#define R_IMASK		0x014		/* events that interrupt */
#define  EV_BSY		0x20000000UL	/* frame lost: no empty descriptor */
#define  EV_EBERR	0x10000000UL	/* bus error */
#define  EV_GTSC	0x02000000UL	/* graceful transmit stop complete */
#define  EV_TXE		0x00400000UL	/* transmission stopped by an error */
#define  EV_TXF		0x00100000UL	/* a frame was sent */
#define  EV_LC		0x00040000UL	/* late collision */
#define  EV_CRL		0x00020000UL	/* too many collisions */
#define  EV_XFUN	0x00010000UL	/* transmit FIFO ran dry */
#define  EV_GRSC	0x00000100UL	/* graceful receive stop complete */
#define  EV_RXF		0x00000080UL	/* a frame was received */
#define R_ECNTRL	0x020
#define  ECNTRL_TBIM	0x00000020UL	/* ten-bit interface */
#define  ECNTRL_R100	0x00000008UL	/* reduced interface: 100, not 10 Mbit/s */
#define  ECNTRL_SGMIIM	0x00000002UL
#define R_MINFLR	0x024
#define R_DMACTRL	0x02c
#define  DMA_TDSEN	0x00000080UL	/* snoop transmit data */
#define  DMA_TBDSEN	0x00000040UL	/* snoop transmit descriptors */
#define  DMA_GRS	0x00000010UL	/* stop receiving after this frame */
#define  DMA_GTS	0x00000008UL	/* the same for sending */
#define  DMA_WWR	0x00000002UL	/* events follow the data they tell of */
#define  DMA_WOP	0x00000001UL	/* do not poll the transmit ring */
#define R_TBIPA		0x030		/* MII address of the TBI's own PHY */
#define R_TCTRL		0x100
#define R_TSTAT		0x104
#define  TSTAT_THLT0	0x80000000UL	/* ring 0 has halted; 1 starts it */
#define R_TXIC		0x110
#define R_TQUEUE	0x114
#define  TQUEUE_EN0	0x00008000UL
#define R_TBDBPH	0x17c		/* address bits 35:32 of data buffers */
#define R_TBASEH	0x200		/* and of the ring */
#define R_TBASE0	0x204
#define R_RCTRL		0x300
#define  RCTRL_PROM	0x00000008UL
#define R_RSTAT		0x304
#define  RSTAT_QHLT0	0x00800000UL	/* ring 0 has halted; 1 starts it */
#define R_RXIC		0x310
#define R_RQUEUE	0x314
#define  RQUEUE_EN0	0x00000080UL
#define  RQUEUE_EX0	0x00800000UL	/* data may go to the L2 cache */
#define R_MRBLR		0x340		/* receive buffer size, times 64 */
#define R_RBDBPH	0x37c
#define R_RBASEH	0x400
#define R_RBASE0	0x404
#define R_MACCFG1	0x500
#define  MAC1_RESET	0x80000000UL
#define  MAC1_RX_EN	0x00000004UL
#define  MAC1_TX_EN	0x00000001UL
#define R_MACCFG2	0x504
#define  MAC2_PREAMBLE	0x00007000UL	/* 7 bytes */
#define  MAC2_GMII	0x00000200UL	/* 1000 Mbit/s: bytes */
#define  MAC2_MII	0x00000100UL	/* 10 and 100 Mbit/s: nibbles */
#define  MAC2_PADCRC	0x00000004UL
#define  MAC2_FULL	0x00000001UL
#define R_MAXFRM	0x510
#define R_MIIMCFG	0x520
#define  MIIMCFG_SLOW	0x00000007UL	/* the largest clock divisor */
#define R_MIIMCOM	0x524
#define  MIIMCOM_READ	0x00000001UL
#define R_MIIMADD	0x528		/* PHY << 8 | register */
#define R_MIIMCON	0x52c
#define R_MIIMSTAT	0x530
#define R_MIIMIND	0x534
#define  MIIMIND_BUSY	0x00000001UL
#define  MIIMIND_NOTVALID 0x00000004UL
#define R_MACSTNADDR1	0x540		/* last byte of the address highest */
#define R_MACSTNADDR2	0x544		/* its first two bytes */
#define R_IGADDR0	0x800		/* 8 registers: hash of unicast addresses */
#define R_GADDR0	0x880		/* 8 registers: hash of group addresses */
#define R_ATTR		0xbf8
#define  ATTR_SNOOP	0x000000c0UL	/* received data and descriptors */

/* A descriptor: 16 bits of flags, 16 bits of length, the 32-bit address. */
#define BD_SIZE		8
#define BD_LEN		2
#define BD_ADDR		4
#define BD_OWN		0x8000		/* the controller's: ready or empty */
#define BD_TX_PADCRC	0x4000
#define BD_WRAP		0x2000		/* the last of the ring */
#define BD_INT		0x1000		/* set TXF or RXF */
#define BD_LAST		0x0800		/* the frame ends here */
#define BD_TX_ERRORS	0x00c2		/* afterwards: late collision, too many
					 * of them, underrun */
#define BD_RX_ERRORS	0x003f		/* long, unaligned, short, checksum,
					 * overrun, cut off */

/* PHY */
#define MII_BMCR	0
#define  BMCR_100	0x2000
#define  BMCR_ANEN	0x1000
#define  BMCR_PDOWN	0x0800
#define  BMCR_ISOLATE	0x0400
#define  BMCR_ANRESTART	0x0200
#define  BMCR_FULL	0x0100
#define  BMCR_1000	0x0040
#define MII_BMSR	1
#define  BMSR_ESTATEN	0x0100		/* has registers 9, 10 and 15 */
#define  BMSR_ACOMP	0x0020
#define  BMSR_LINK	0x0004		/* stays 0 after a loss until read */
#define MII_ANAR	4
#define  AN_10_FULL	0x0040
#define  AN_100		0x0080
#define  AN_100_FULL	0x0100
#define MII_ANLPAR	5
#define MII_CTRL1000	9
#define  CTRL1000_FULL	0x0200
#define MII_STAT1000	10
#define  STAT1000_FULL	0x0800

#endif
