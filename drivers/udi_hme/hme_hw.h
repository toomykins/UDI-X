/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_hme/hme_hw.h -- registers and descriptors of Sun's "Happy Meal"
 * Ethernet controller as a PCI function. PROVENANCE.md names the sources.
 * All registers have 32 bits. On PCI they and the descriptors are
 * little-endian.
 */
#ifndef HME_HW_H
#define HME_HW_H

#define HME_BAR_SIZE	0x8000

/* ---- shared by all units ---------------------------------------------------- */

#define H_RESET		0x0000		/* reads 0 when the reset is over */
#define RESET_ALL	0x0003		/* transmit and receive unit */
#define H_CFG		0x0004
#define CFG_BURST64	0x0002
#define H_STAT		0x0100		/* a read clears it */
#define H_IMASK		0x0104		/* 1: no interrupt */
#define ST_RFIFOVF	0x00000020UL	/* receive FIFO overflow */
#define ST_TFIFOUND	0x00000200UL	/* transmit FIFO underrun */
#define ST_TXMAX	0x00000400UL	/* frame too long to send */
#define ST_RX		0x00010000UL	/* a frame is in memory */
#define ST_NORXD	0x00020000UL	/* no free receive descriptor */
#define ST_RXERR	0x00040000UL	/* receive DMA: error, late, parity, tag */
#define ST_RXLATE	0x00080000UL
#define ST_RXPAR	0x00100000UL
#define ST_RXTAG	0x00200000UL
#define ST_NOEOP	0x00400000UL	/* a transmit descriptor without EOP */
#define ST_MIF		0x00800000UL
#define ST_TX		0x01000000UL	/* a frame has left memory */
#define ST_TXALL	0x02000000UL	/* the transmit FIFO is empty */
#define ST_TXERR	0x04000000UL	/* transmit DMA: error, late, parity, tag */
#define ST_TXLATE	0x08000000UL
#define ST_TXPAR	0x10000000UL
#define ST_TXTAG	0x20000000UL
#define ST_SLAVE	0x40000000UL	/* register access: error, parity */
#define ST_SLAVEPAR	0x80000000UL

/* ---- transmit DMA ------------------------------------------------------------ */

#define H_TX_PENDING	0x2000		/* 1: look at the ring */
#define H_TX_CFG	0x2004
#define TX_CFG_DMA	0x0001
#define TX_CFG_FIFO	0x03FE		/* threshold; all ones after a reset */
#define H_TX_RING	0x2008
#define H_TX_RSIZE	0x202C		/* descriptors / 16 - 1 */

/* ---- receive DMA ------------------------------------------------------------- */

#define H_RX_CFG	0x4000
#define RX_CFG_DMA	0x0001		/* and a ring of 32 */
#define H_RX_RING	0x4004

/* ---- MAC --------------------------------------------------------------------- */

#define H_XIF		0x6000
#define XIF_OUTPUT	0x0001
#define XIF_NO_MII	0x0008		/* internal MII buffers off */
#define H_TXMAC_CFG	0x620C
#define TXMAC_ON	0x0001
#define TXMAC_FULL	0x0200
#define H_IPG1		0x6210
#define H_IPG2		0x6214
#define H_ATTEMPTS	0x6218
#define H_JAM		0x622C
#define H_TXMAX		0x6230
#define H_COLL		0x6240		/* counters: collisions */
#define H_COLL_EXCESS	0x6248		/* frames given up after 16 */
#define H_COLL_LATE	0x624C
#define H_SEED		0x6250		/* back-off, 10 bits */
#define H_RXMAC_CFG	0x630C
#define RXMAC_ON	0x0001
#define RXMAC_PROMISC	0x0040
#define RXMAC_NOT_OWN	0x0200		/* drop frames that we have sent */
#define RXMAC_HASH	0x0800
#define H_RXMAX		0x6310
#define H_ADDR2		0x6318		/* bytes 4 and 5, 4 in the upper half */
#define H_ADDR1		0x631C		/* bytes 2 and 3 */
#define H_ADDR0		0x6320		/* bytes 0 and 1 */
#define H_RX_LONG	0x6328		/* counters: too long */
#define H_RX_ALIGN	0x632C
#define H_RX_CRC	0x6330
#define H_HASH3		0x6340		/* bits 48 to 63 */
#define H_HASH2		0x6344
#define H_HASH1		0x6348
#define H_HASH0		0x634C

/* ---- MII management ----------------------------------------------------------- */

#define H_MIF_FRAME	0x700C
#define MIF_READ	0x60020000UL
#define MIF_WRITE	0x50020000UL
#define MIF_PHY(n)	((udi_ubit32_t)(n) << 23)
#define MIF_REG(n)	((udi_ubit32_t)(n) << 18)
#define MIF_DONE	0x00010000UL
#define H_MIF_CFG	0x7010
#define MIF_CFG_EXT	0x0001		/* use MDIO1, the external transceiver */
#define MIF_CFG_MDIO0	0x0100		/* read-only: something is connected */
#define MIF_CFG_MDIO1	0x0200
#define H_MIF_IMASK	0x7014		/* 1: no interrupt */

#define PHY_EXTERNAL	0		/* addresses */
#define PHY_INTERNAL	1

#define MII_BMCR	0
#define BMCR_NEGOTIATE	0x1200		/* enable and restart */
#define MII_BMSR	1
#define BMSR_LINK	0x0004
#define BMSR_DONE	0x0020
#define MII_ANAR	4
#define MII_ANLPAR	5
#define AN_CSMA		0x0001
#define AN_10		0x0020
#define AN_10_FULL	0x0040
#define AN_100		0x0080
#define AN_100_FULL	0x0100

/* ---- descriptors ---------------------------------------------------------------- */

/* Two words: flags, address. The flags are in the upper byte, with OWN. The
 * length takes the rest of the upper half when receiving, where the lower half
 * is a checksum, and the lower 14 bits when sending. */
#define DESC_SIZE	8
#define D_OWN		0x80		/* the chip's */
#define D_RX_OVERFLOW	0x40		/* longer than the buffer */
#define D_RX_LEN	0x3F
#define D_TX_FIRST	0x40
#define D_TX_LAST	0x20

#endif
