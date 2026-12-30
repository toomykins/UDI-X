/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The parts of the Intel 8255x (PRO/100) that i8255x.c uses. PROVENANCE.md
 * names the sources of these facts. All memory structures are little endian. */
#ifndef I8255X_HW_H
#define I8255X_HW_H

/* ---- registers in BAR 0 ------------------------------------------------------ */

#define REG_SIZE	0x20
#define SCB_STATUS	0x00	/* low byte of the status word: unit states */
#define  CUS_ACTIVE	0x80	/* command unit, both active states */
#define  RUS_MASK	0x3C
#define  RUS_READY	0x10
#define SCB_ACK		0x01	/* its high byte: events, write 1 to clear */
/* The events as the status word shows them */
#define  EV_CX		0x8000	/* a command with the I bit has finished */
#define  EV_FR		0x4000	/* a frame has arrived */
#define  EV_CNA		0x2000	/* the command unit has stopped */
#define  EV_RNR		0x1000	/* the receive unit has stopped */
#define  EV_MDI		0x0800	/* a PHY access has finished */
#define  EV_SWI		0x0400
#define  EV_FCP		0x0100	/* 82558 and later */
#define  EV_ALL		(EV_CX | EV_FR | EV_CNA | EV_RNR | EV_MDI | EV_SWI | EV_FCP)
#define SCB_CMD		0x02	/* reads 0 when the last command was accepted */
#define  CMD_RU_START	0x01
#define  CMD_RU_BASE	0x06
#define  CMD_CU_START	0x10
#define  CMD_STATS_ADDR	0x40
#define  CMD_CU_BASE	0x60
#define  CMD_STATS	0x70	/* dump the counters and clear them */
#define SCB_MASK	0x03
#define  MASK_ALL	0x01
#define SCB_POINTER	0x04
#define PORT		0x08
#define  PORT_RESET	0
#define  PORT_SELECTIVE	2	/* stop both units and the bus master first */
#define EEPROM		0x0E
#define  EE_SK		0x1
#define  EE_CS		0x2
#define  EE_DI		0x4
#define  EE_DO		0x8
#define MDI		0x10
#define  MDI_READ	0x08000000UL
#define  MDI_READY_BIT	28

/* ---- EEPROM words --------------------------------------------------------------- */

#define EEW_MAC		0	/* three words, low byte first */
#define EEW_PHY		6	/* primary PHY */
#define  EEPHY_SERIAL	0x8000	/* no MII */
#define  EEPHY_DEVICE(w) (((w) >> 8) & 0x3F)
#define  EEPHY_82503	3	/* a serial transceiver, no MII either */
#define  EEPHY_ADDR	0x1F
#define EE_SUM		0xBABA	/* of all words, the last one makes it so */

/* ---- command blocks ---------------------------------------------------------------- */

#define CB_STATUS	0	/* 16 bits, written by the device */
#define  CBS_DONE	0x8000
#define  CBS_OK		0x2000
#define CB_COMMAND	2
#define  CB_IA		1	/* set the station address */
#define  CB_CONFIGURE	2
#define  CB_MULTICAST	3
#define  CB_TRANSMIT	4
#define  CB_EL		0x8000	/* end of list */
#define CB_LINK		4
#define CB_ARGS		8

#define CONFIG_BYTES	22

/* transmit, simplified mode: the frame follows the 16 byte block */
#define TCB_TBD		8	/* all ones: no descriptors */
#define TCB_COUNT	12
#define  TCB_EOF	0x8000
#define TCB_THRESHOLD	14	/* in 8 bytes; above the longest frame */
#define TCB_TBD_COUNT	15
#define TCB_FRAME	16

/* receive, simplified mode: the frame follows as well */
#define RFD_STATUS	0
#define  RFD_DONE	0x8000
#define  RFD_OK		0x2000
#define RFD_COMMAND	2
#define  RFD_EL		0x8000
#define RFD_LINK	4
#define RFD_RBD		8
#define RFD_COUNT	12
#define  RFD_COUNT_MASK	0x3FFF
#define RFD_SIZE	14
#define RFD_FRAME	16

/* ---- the counters, 16 words in the layout that every chip has ------------------------- */

#define ST_TX_MAXCOL	1
#define ST_TX_LATECOL	2
#define ST_TX_UNDERRUN	3
#define ST_COLLISIONS	8
#define ST_RX_CRC	10
#define ST_RX_ALIGN	11
#define ST_RX_NOBUF	12
#define ST_RX_OVERRUN	13
#define ST_RX_SHORT	15
#define ST_MARK		16	/* written last */
#define  ST_MARK_DONE	0xA007UL
#define ST_WORDS	20	/* a 82559 can write this many */

/* ---- MII registers -------------------------------------------------------------------------- */

#define MII_BMCR	0
#define  BMCR_100	0x2000
#define  BMCR_ANEG	0x1000
#define  BMCR_FULL	0x0100
#define MII_BMSR	1
#define  BMSR_LINK	0x0004	/* latches low */
#define MII_ANAR	4
#define MII_LPAR	5
#define  AN_100FULL	0x0100
#define  AN_100HALF	0x0080
#define  AN_10FULL	0x0040

#endif
