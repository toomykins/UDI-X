/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_fec/fec_hw.h -- registers and buffer descriptors of the
 * Freescale Fast Ethernet Controller (FEC: MCF5208, i.MX25) and of ENET
 * (i.MX6, i.MX7), and the PHY registers of IEEE 802.3 clause 22. See
 * PROVENANCE.md for where the facts come from.
 *
 * All registers are 32 bits wide and take no other access. They have the
 * chip's byte order: big-endian on ColdFire, little-endian on i.MX.
 */
#ifndef FEC_HW_H
#define FEC_HW_H

#define R_EIR		0x004	/* events, write 1 to clear */
#define R_EIMR		0x008	/* events that interrupt */
#define  EV_TXF		0x08000000UL	/* a frame was sent */
#define  EV_RXF		0x02000000UL	/* a frame was received */
#define  EV_MII		0x00800000UL	/* the management frame has ended */
#define  EV_EBERR	0x00400000UL	/* bus error; the controller stops */
#define  EV_LC		0x00200000UL	/* late collision */
#define  EV_RL		0x00100000UL	/* too many collisions */
#define  EV_UN		0x00080000UL	/* transmit FIFO ran dry */
#define R_RDAR		0x010	/* a write: empty receive descriptors added */
#define R_TDAR		0x014	/* a write: ready transmit descriptors added */
#define R_ECR		0x024
#define  ECR_RESET	0x00000001UL
#define  ECR_ETHEREN	0x00000002UL
#define  ECR_EN1588	0x00000010UL	/* ENET: 32-byte descriptors */
#define  ECR_DBSWP	0x00000100UL	/* ENET: little-endian descriptors */
#define R_MMFR		0x040	/* a write starts a management frame */
#define  MMFR_READ	0x60020000UL
#define  MMFR_WRITE	0x50020000UL
#define  MMFR_PHY(n)	((udi_ubit32_t)(n) << 23)
#define  MMFR_REG(n)	((udi_ubit32_t)(n) << 18)
#define R_MSCR		0x044	/* management clock: speed << 1, hold << 8 */
#define R_RCR		0x084
#define  RCR_DRT	0x00000002UL	/* half duplex: deaf while sending */
#define  RCR_MII	0x00000004UL
#define  RCR_PROM	0x00000008UL
#define  RCR_RGMII	0x00000040UL	/* ENET */
#define  RCR_RMII	0x00000100UL	/* ENET */
#define  RCR_10T	0x00000200UL	/* ENET: 10 Mbit/s on RMII or RGMII */
#define  RCR_MAX_FL(n)	((udi_ubit32_t)(n) << 16)
#define R_TCR		0x0c4
#define  TCR_GTS	0x00000001UL	/* stop after the frame being sent */
#define  TCR_FDEN	0x00000004UL
#define R_PALR		0x0e4	/* station address, first byte highest */
#define R_PAUR		0x0e8	/* its last two bytes, and 0x8808 */
#define R_IAUR		0x118	/* hash of further unicast addresses */
#define R_IALR		0x11c
#define R_GAUR		0x120	/* hash of group addresses, 63 to 32 */
#define R_GALR		0x124	/* 31 to 0 */
#define R_TFWR		0x144
#define  TFWR_STRFWD	0x00000100UL	/* ENET: send whole frames only */
#define R_RDSR		0x180	/* receive ring */
#define R_TDSR		0x184	/* transmit ring */
#define R_MRBR		0x188	/* receive buffer size, bits 10:4 */
#define R_FTRL		0x1b0	/* ENET: longer frames are cut off here */
#define R_TACC		0x1c0	/* ENET: checksums and shift when sending */
#define R_RACC		0x1c4	/* ENET: the same when receiving */
#define  RACC_SHIFT16	0x00000080UL	/* two bytes before each frame */
#define R_MIIGSK_CFGR	0x300	/* i.MX25: between the MII and the pins */
#define  GSK_RMII	0x00000001UL
#define  GSK_10T	0x00000040UL
#define R_MIIGSK_ENR	0x308
#define  GSK_EN		0x00000002UL
#define  GSK_READY	0x00000004UL

/*
 * A descriptor starts with 16 bits of flags, 16 bits of length and the 32-bit
 * address. The first two change places with the byte order, as the
 * controller reads them as one 32-bit word. ENET adds 24 bytes, of which the
 * first word asks for interrupts and gets errors.
 */
#define BD_SIZE		8
#define BD_SIZE_ENET	32
#define BD_ADDR		4
#define BD_ESC		8
#define BD_OWN		0x8000	/* the controller's: empty or ready */
#define BD_WRAP		0x2000	/* the last of the ring */
#define BD_LAST		0x0800	/* the frame ends here */
#define BD_TX_TC	0x0400	/* append the checksum */
#define BD_RX_ERRORS	0x003f	/* long, unaligned, short, checksum, overrun,
				 * cut off or collision */
#define BD_ESC_TX_INT	0x40000000UL
#define BD_ESC_TX_ERROR	0x00008000UL
#define BD_ESC_RX_INT	0x00800000UL

/* PHY */
#define MII_BMCR	0
#define  BMCR_100	0x2000
#define  BMCR_ANEN	0x1000
#define  BMCR_ANRESTART	0x0200
#define  BMCR_FULL	0x0100
#define MII_BMSR	1
#define  BMSR_ESTATEN	0x0100	/* knows 1000 Mbit/s */
#define  BMSR_ACOMP	0x0020
#define  BMSR_LINK	0x0004	/* stays 0 after a loss until read */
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
