/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Registers and descriptors of the Intel 82576 that igb.c uses. */
#ifndef IGB_HW_H
#define IGB_HW_H

#define R_CTRL		0x0000
#define  CTRL_GIO_DIS	0x00000004UL	/* stop bus mastering */
#define  CTRL_SLU	0x00000040UL	/* set link up */
#define  CTRL_FRCSPD	0x00000800UL
#define  CTRL_FRCDPX	0x00001000UL
#define  CTRL_RST	0x04000000UL	/* clears itself */
#define  CTRL_RFCE	0x08000000UL	/* receive, transmit pause frames */
#define  CTRL_TFCE	0x10000000UL
#define  CTRL_VME	0x40000000UL	/* strip VLAN tags */
#define R_STATUS	0x0008
#define  STATUS_FD	0x00000001UL
#define  STATUS_LU	0x00000002UL
#define  STATUS_FUNC(s)	((s) >> 2 & 3)
#define  STATUS_SPEED(s) ((s) >> 6 & 3)	/* 0: 10, 1: 100, 2 and 3: 1000 */
#define  STATUS_GIO_ON	0x00080000UL	/* bus master requests are pending */
#define R_EECD		0x0010
#define  EECD_AUTO_RD	0x00000200UL	/* loaded the NVM after a reset */
#define R_CTRL_EXT	0x0018
#define  CTRL_EXT_MODE	0x00C00000UL	/* 0: copper PHY */
#define  CTRL_EXT_DRV	0x10000000UL	/* tells the firmware of a driver */
#define R_MDIC		0x0020
#define  MDIC_REG(r)	((udi_ubit32_t)(r) << 16)
#define  MDIC_PHY1	0x00200000UL	/* the internal PHY has address 1 */
#define  MDIC_WRITE	0x04000000UL
#define  MDIC_READ	0x08000000UL
#define  MDIC_READY	0x10000000UL
#define  MDIC_ERROR	0x40000000UL
/* These three also exist at 0x1500 on, but not in QEMU. */
#define R_ICR		0x00C0		/* read to clear */
#define R_IMS		0x00D0
#define R_IMC		0x00D8
#define  INT_TXDW	0x0001
#define  INT_LSC	0x0004
#define  INT_RXDMT0	0x0010		/* few receive descriptors left */
#define  INT_RXO	0x0040		/* receive overrun */
#define  INT_RXDW	0x0080
#define  INT_USED	(INT_TXDW | INT_LSC | INT_RXDMT0 | INT_RXO | INT_RXDW)
#define R_RCTL		0x0100
#define  RCTL_EN	0x00000002UL
#define  RCTL_UPE	0x00000008UL	/* all unicast */
#define  RCTL_MPE	0x00000010UL	/* all multicast */
#define  RCTL_BAM	0x00008000UL	/* broadcast */
#define  RCTL_SECRC	0x04000000UL	/* strip the FCS */
#define R_FCT		0x0030
#define R_FCTTV		0x0170
#define R_TCTL		0x0400
#define  TCTL_EN	0x00000002UL
#define  TCTL_PSP	0x00000008UL
#define  TCTL_RETRY	0x010400F0UL	/* RTLC, COLD 64 bytes, CT 15 */
#define R_GPIE		0x1514
#define R_EITR0		0x1680
#define  EITR_US(n)	((udi_ubit32_t)(n) << 2)
#define R_IVAR0		0x1700
#define  IVAR0_QUEUE0	0x00008080UL	/* RX and TX queue 0: cause 0, valid */
#define R_RXCSUM	0x5000
#define R_MTA		0x5200
#define  MTA_WORDS	128
#define R_RAL0		0x5400
#define R_RAH0		0x5404
#define  RAH_AV		0x80000000UL
#define R_RA_REST	0x5408		/* addresses 1 to 15 */
#define R_RA2		0x54E0		/* addresses 16 to 23 */
#define R_MRQC		0x5818
#define R_SWSM		0x5B50
#define  SWSM_SMBI	0x00000001UL	/* set by a read */
#define  SWSM_SWESMBI	0x00000002UL	/* sticks unless firmware has it */
#define R_SW_FW_SYNC	0x5B5C
#define  SYNC_PHY(f)	(2UL << (f))	/* ours; the firmware's 16 above */
#define R_UTA		0xA000
#define  UTA_WORDS	128

/* queue 0 */
#define R_RDBAL		0xC000
#define R_RDBAH		0xC004
#define R_RDLEN		0xC008
#define R_SRRCTL	0xC00C
#define  SRRCTL_2K_ADV	0x02000002UL	/* 2 KiB buffers, advanced, one each */
#define R_RDH		0xC010
#define R_RDT		0xC018
#define R_RXDCTL	0xC028
#define  RXDCTL_THRESH	0x00010808UL	/* write back one at a time */
#define R_TDBAL		0xE000
#define R_TDBAH		0xE004
#define R_TDLEN		0xE008
#define R_TDH		0xE010
#define R_TDT		0xE018
#define R_TXDCTL	0xE028
#define  TXDCTL_THRESH	0x00000108UL
#define  QUEUE_ENABLE	0x02000000UL	/* RXDCTL and TXDCTL */
#define R_TDWBAL	0xE038
#define R_TDWBAH	0xE03C
#define REG_SIZE	0x10000UL

/* The words of an advanced descriptor, little-endian. */
#define DESC_SIZE	16
/* transmit: address, 0, command, status; written back: the status */
#define TXD_COMMAND	0x2B300000UL	/* DEXT, RS, IFCS, EOP, data */
#define TXD_PAYLEN(n)	((udi_ubit32_t)(n) << 14)
#define TXD_DD		0x1UL
/* receive: address, 0, 0, 0; written back: RSS, RSS, status, length and VLAN */
#define RXD_DD		0x1UL
#define RXD_EOP		0x2UL
#define RXD_ERRORS	0x97000000UL	/* RXE, CXE, SEQ, SE, CE */

/* PHY registers of IEEE 802.3 */
#define PHY_BMCR	0
#define  BMCR_RESTART	0x0200
#define  BMCR_AUTONEG	0x1000
#define PHY_ID1		2
#define PHY_ID2		3

#endif
