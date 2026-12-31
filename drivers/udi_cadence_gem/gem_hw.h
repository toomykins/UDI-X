/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Registers and descriptors of the Cadence Gigabit Ethernet MAC (GEM), as far
 * as udi_cadence_gem uses them, and of its PHY (IEEE 802.3 clause 22). The
 * names are those of the Zynq-7000 manual where it has any. */
#ifndef GEM_HW_H
#define GEM_HW_H

#define NWCTRL		0x000
#define NWCTRL_RXEN	0x0004
#define NWCTRL_TXEN	0x0008
#define NWCTRL_MDEN	0x0010		/* management port */
#define NWCTRL_CLRSTAT	0x0020
#define NWCTRL_TSTART	0x0200
#define NWCFG		0x004
#define NWCFG_100	0x00000001UL
#define NWCFG_FD	0x00000002UL
#define NWCFG_PROMISC	0x00000010UL
#define NWCFG_MCAST	0x00000040UL	/* multicast by the hash registers */
#define NWCFG_1536	0x00000100UL	/* frames of up to 1536 bytes */
#define NWCFG_1000	0x00000400UL
#define NWCFG_PCS	0x00000800UL
#define NWCFG_NOFCS	0x00020000UL	/* leave the FCS out of the buffer */
#define NWCFG_MDC_SHIFT	18
#define NWCFG_BUS_SHIFT	21		/* 0: 32, 1: 64, 2: 128 bits */
#define NWCFG_NOPAUSE	0x00800000UL	/* do not receive pause frames */
#define NWCFG_SGMII	0x08000000UL
#define NWSTATUS	0x008
#define NWSTATUS_IDLE	0x0004		/* no management frame on its way */
#define DMACFG		0x010
#define DMACFG_INCR16	0x00000010UL
#define DMACFG_FIFO	0x00000700UL	/* use all packet memory */
#define DMACFG_RXBUF(n)	((udi_ubit32_t)(n) / 64 << 16)
#define TXSTATUS	0x014
#define RXQBASE		0x018
#define TXQBASE		0x01C
#define RXSTATUS	0x020
#define RXSTATUS_NOBUF	0x0001
#define ISR		0x024
#define IER		0x028
#define IDR		0x02C
#define PHYMNTNC	0x034
#define PHYMNTNC_READ	0x60020000UL
#define PHYMNTNC_WRITE	0x50020000UL
#define HASHLO		0x080
#define HASHHI		0x084
#define SA1LO		0x088		/* station address; HI switches it on */
#define SA1HI		0x08C
#define SA2LO		0x090		/* three more, 8 apart */
#define SA3LO		0x098
#define SA4LO		0x0A0
#define MODID		0x0FC
#define STAT_COLL	0x138		/* 4 counters of collisions */
#define STAT_COLL_N	4
#define STAT_RXERR	0x184		/* 7 of damaged frames */
#define STAT_RXERR_N	7
#define STAT_RXLOST	0x1A0		/* 2 of frames without room */
#define STAT_RXLOST_N	2
#define DCFG1		0x280
#define DCFG1_ISR_RC	0x00800000UL	/* reading ISR clears it */
#define DCFG1_BUS_SHIFT	25
#define DCFG6		0x294		/* bit N: queue N exists */
/* of queue 1; the next queues follow */
#define Q1_ISR		0x400
#define Q1_TXQBASE	0x440
#define Q1_RXQBASE	0x480
#define Q1_IDR		0x620
#define GEM_REGS	0x800

/* ISR, IER and IDR */
#define INT_RXDONE	0x0002
#define INT_TXUSED	0x0008		/* the transmitter found no more frames */
#define INT_TXURUN	0x0010
#define INT_TXRETRY	0x0020
#define INT_TXAHB	0x0040
#define INT_TXDONE	0x0080
#define INT_AHB		0x0800
#define INT_TXFAIL	(INT_TXURUN | INT_TXRETRY | INT_TXAHB)
#define INT_ALL		(INT_RXDONE | INT_TXUSED | INT_TXFAIL | INT_TXDONE | INT_AHB)

/* Descriptors: two little-endian words, the address first. */
#define DESC_SIZE	8
/* word 0 of a receive descriptor, in byte 0 */
#define RXD0_USED	0x01		/* the driver's */
#define RXD0_WRAP	0x02
/* word 1 of a receive descriptor */
#define RXD1_LEN	0x1FFFUL
#define RXD1_SOF	0x4000UL
#define RXD1_EOF	0x8000UL
#define RXD1_UNIHASH	0x20000000UL
#define RXD1_MULTIHASH	0x40000000UL
#define RXD1_BROADCAST	0x80000000UL
/* word 1 of a transmit descriptor */
#define TXD1_LAST	0x8000UL
/* the same, in byte 3 */
#define TXD1_USED	0x80		/* the driver's */
#define TXD1_WRAP	0x40
#define TXD1_ERRORS	0x3C		/* retries, underrun, bus error, late collision */
#define TXD1_UNDERRUN	0x10

/* the PHY */
#define PHY_BMCR	0
#define BMCR_ANEG	0x1200		/* enable and restart autonegotiation */
#define PHY_BMSR	1
#define BMSR_LINK	0x0004
#define BMSR_ANEGDONE	0x0020
#define BMSR_EXTENDED	0x0100		/* has the 1000BASE-T registers */
#define PHY_ID1		2
#define PHY_ANAR	4
#define PHY_ANLPAR	5
#define AN_CSMA		0x0001
#define AN_10		0x0020
#define AN_10FD		0x0040
#define AN_100		0x0080
#define AN_100FD	0x0100
#define PHY_GBCR	9
#define GBCR_1000FD	0x0200
#define PHY_GBSR	10
#define GBSR_1000FD	0x0800

#endif
