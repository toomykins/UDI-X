/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The Ethernet MAC controller (EMC) of Nuvoton's NPCM7xx BMC chips, and the
 * IEEE 802.3 clause 22 registers of a PHY. PROVENANCE.md names the sources.
 */
#ifndef NPCM_EMC_HW_H
#define NPCM_EMC_HW_H

/* ---- registers, 32 bits each, little-endian ------------------------------- */

#define NE_CAMCMR	0x00	/* which frames to receive */
#define  NE_CAMCMR_UNICAST	0x01UL		/* all of them */
#define  NE_CAMCMR_MULTICAST	0x02UL
#define  NE_CAMCMR_BROADCAST	0x04UL
#define  NE_CAMCMR_COMPARE	0x10UL		/* those with an address in the CAM */
#define NE_CAMEN	0x04	/* CAM entries in use, a bit each */
#define  NE_CAMEN_0		0x01UL
#define NE_CAM0M	0x08	/* entry 0: address bytes 0 to 3, 0 on top */
#define NE_CAM0L	0x0c	/* bytes 4 and 5 in 31:16 */
#define NE_TXDLSA	0x88	/* first descriptors: bus addresses */
#define NE_RXDLSA	0x8c
#define NE_MCMDR	0x90
#define  NE_MCMDR_RXON		0x00000001UL
#define  NE_MCMDR_LONG		0x00000002UL	/* receive more than 1518 bytes */
#define  NE_MCMDR_STRIP_FCS	0x00000020UL
#define  NE_MCMDR_TXON		0x00000100UL
#define  NE_MCMDR_FULL_DUPLEX	0x00040000UL
#define  NE_MCMDR_MDC		0x00080000UL	/* clock for the PHY's registers */
#define  NE_MCMDR_100		0x00100000UL	/* Mbit/s, else 10 */
#define  NE_MCMDR_RESET		0x01000000UL
#define NE_MIID		0x94	/* data to or from the PHY */
#define NE_MIIDA	0x98
#define  NE_MIIDA_REG(r)	((udi_ubit32_t)(r))
#define  NE_MIIDA_PHY(a)	((udi_ubit32_t)(a) << 8)
#define  NE_MIIDA_WRITE		0x00010000UL
#define  NE_MIIDA_BUSY		0x00020000UL
#define  NE_MIIDA_CLOCK		0x00900000UL	/* divider, as after a reset */
#define NE_FFTCR	0x9c	/* FIFO thresholds and burst length */
#define  NE_FFTCR_AFTER_RESET	0x00000101UL
#define  NE_FFTCR_USED		0x00200203UL	/* as the vendor's driver has it */
#define NE_TSDR		0xa0	/* write: look at the transmit descriptors */
#define NE_RSDR		0xa4	/* write: look at the receive descriptors */
#define NE_DMARFC	0xa8	/* longest frame to receive, with FCS */
#define NE_MIEN		0xac	/* interrupt enable */
#define NE_MISTA	0xb0	/* interrupt status, same bits, write 1 to clear */
#define  NE_RX_INTR		0x0001UL	/* any of the enabled ones below */
#define  NE_RX_CRC		0x0002UL
#define  NE_RX_FIFO_FULL	0x0004UL
#define  NE_RX_GOOD		0x0010UL
#define  NE_RX_ALIGN		0x0020UL
#define  NE_RX_NO_DESC		0x0400UL	/* the receiver has halted */
#define  NE_RX_BUS_ERR		0x0800UL
/* The transmitter's are in 31:16 and named here as the driver gets them. */
#define  NE_TX(bits)		((udi_ubit32_t)(bits) << 16)
#define  NE_TX_INTR		0x0001UL
#define  NE_TX_FIFO_EMPTY	0x0002UL
#define  NE_TX_DONE		0x0004UL
#define  NE_TX_DEFERRED		0x0008UL	/* for too long */
#define  NE_TX_NO_CARRIER	0x0010UL
#define  NE_TX_ABORTED		0x0020UL	/* 16 collisions */
#define  NE_TX_LATE		0x0040UL	/* collision */
#define  NE_TX_BUS_ERR		0x0100UL
#define NE_CRXDSA	0xd4	/* the receiver's current descriptor */
#define NE_REGS		0xdc	/* the registers end here */
#define NE_RXFSM	0x200	/* diagnostic: state of the receiver */
#define  NE_RXFSM_MASK		0xfffff000UL
#define  NE_RXFSM_HUNG		0x08044000UL	/* if it stays: erratum 1.36 */
#define NE_ALL_REGS	0x204

/* ---- descriptors: four little-endian words -------------------------------- */

#define TD_FLAGS	0
#define  TD_OWN			0x80000000UL	/* set: the EMC's */
#define  TD_INTR		0x00000004UL	/* interrupt when sent */
#define  TD_FCS			0x00000002UL	/* append it */
#define TD_BUFFER	1	/* bus address */
#define TD_STATUS	2	/* length in 15:0 */
#define  TD_DONE		0x00080000UL	/* sent without an error */
#define TD_NEXT		3	/* bus address of the next descriptor */

#define RD_STATUS	0	/* length in 15:0 */
#define  RD_OWNER		0xc0000000UL	/* 0: the driver's */
#define  RD_OWN			0x80000000UL	/* the EMC's */
#define  RD_GOOD		0x00100000UL
#define  RD_ERRORS		0x00620000UL	/* runt, odd nibble, CRC */
#define  RD_LENGTH		0x0000ffffUL
#define RD_BUFFER	1
#define RD_NEXT		3

/* ---- the PHY -------------------------------------------------------------- */

#define PHY_BMCR	0
#define  BMCR_FULL		0x0100
#define  BMCR_RESTART		0x0200
#define  BMCR_ISOLATE		0x0400
#define  BMCR_POWER_DOWN	0x0800
#define  BMCR_AUTO		0x1000
#define  BMCR_100		0x2000
#define PHY_BMSR	1
#define  BMSR_LINK		0x0004
#define  BMSR_AUTO_DONE		0x0020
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

#endif
