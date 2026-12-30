/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_atl1e/atl1e_hw.h -- Atheros L1E/L2E (AR8121/AR8113/AR8114)
 * registers and DMA layouts, as used by the UDI driver.
 *
 * Clean-room hardware description and section numbers are explained
 * in PROVENANCE.md.
 */
#ifndef _ATL1E_HW_H
#define _ATL1E_HW_H

/* §1.1 */
#define ATL_PCI_VENDOR		0x1969
#define ATL_PCI_DEVICE		0x1026
#define ATL_REV_L2E_B		0xF0	/* rev >= this: L2E rev B (§1.2) */

/* §2.2 register offsets in BAR0 */
#define ATL_PCIE_CAP_LIST	0x0058	/* 16: high byte 0x6C = VPD/EEPROM */
#define ATL_SPI_FLASH_CTRL	0x0200
#define  ATL_SPI_VPD_EN		 (1U << 13)
#define ATL_TWSI_CTRL		0x0218
#define  ATL_TWSI_SW_LOAD	 (1U << 11)
#define ATL_PCIE_PHYMISC	0x1000
#define  ATL_PHYMISC_FORCE_RCV_DET (1U << 2)
#define ATL_PCIE_MAGIC		0x1008	/* bit 15 set before reset (§3.2) */
#define  ATL_PCIE_MAGIC_BIT	 0x8000U
#define ATL_MASTER_CTRL		0x1400
#define  ATL_MASTER_SOFT_RST	 (1U << 0)
#define  ATL_MASTER_MANUAL_INT	 (1U << 3)
#define  ATL_MASTER_RESET_VAL	 0x00000201U
#define  ATL_MASTER_RUN_VAL	 0x00000224U
#define ATL_IM_TIMER_TX		0x1408	/* 16 */
#define ATL_IM_TIMER_RX		0x140A	/* 16 */
#define ATL_GPHY_CTRL		0x140C	/* 16 */
#define  ATL_GPHY_RST1		 0x3C00U
#define  ATL_GPHY_RST2		 0x3C01U
#define  ATL_GPHY_PWRDOWN	 0x7E81U
#define ATL_INT_CLEAR_TIMER	0x140E	/* 16 */
#define ATL_IDLE_STATUS		0x1410
#define ATL_MDIO_CTRL		0x1414
#define  ATL_MDIO_START		 (1U << 23)
#define  ATL_MDIO_SUP_PREAMBLE	 (1U << 22)
#define  ATL_MDIO_READ		 (1U << 21)
#define  ATL_MDIO_BUSY		 (1U << 27)
#define ATL_PHY_STATUS		0x1418
#define  ATL_PHY_STATUS_L1E	 (1U << 17)	/* set: gigabit L1E */
#define ATL_MAC_CTRL		0x1480
#define ATL_MAC_ADDR_LO		0x1488
#define ATL_MAC_ADDR_HI		0x148C
#define ATL_MCAST_HASH0		0x1490
#define ATL_MCAST_HASH1		0x1494
#define ATL_MAX_FRAME_SIZE	0x149C
#define ATL_WOL_CTRL		0x14A0
#define ATL_LOAD_PTR		0x1534
#define ATL_RING_ADDR_HI	0x1540
#define ATL_RXF0_PAGE0_ADDR	0x1544
#define ATL_RXF0_PAGE1_ADDR	0x1548
#define ATL_TPD_ADDR_LO		0x154C
#define ATL_RXF_PAGE_SIZE	0x1558
#define ATL_TPD_RING_COUNT	0x155C
#define ATL_RSS_IDT0		0x1560
#define ATL_RSS_BASE_CPU	0x157C
#define ATL_TXQ_CTRL		0x1580
#define ATL_TXQ_CTRL_HI		0x1582	/* 16: burst size */
#define ATL_TX_EARLY_TH		0x1584
#define ATL_RXQ_CTRL		0x15A0
#define  ATL_RXQ_RUN_VAL	 0xC0000080U
#define ATL_RXQ_JUMBO_TH	0x15A4	/* 16 */
#define ATL_DMA_CTRL		0x15C0
#define ATL_SMB_TIMER		0x15C4
#define ATL_TRIG_TPD_TH		0x15C8	/* 16 */
#define ATL_TRIG_RRD_TH		0x15CA	/* 16 */
#define ATL_TRIG_TX_TIMER	0x15CC	/* 16 */
#define ATL_TRIG_RX_TIMER	0x15CE	/* 16 */
#define ATL_TPD_PROD_IDX	0x15F0
#define ATL_RXF0_PAGE0_VALID	0x15F4	/* 8 */
#define ATL_RXF0_PAGE1_VALID	0x15F5	/* 8 */
#define ATL_ISR			0x1600
#define ATL_IMR			0x1604
#define ATL_TPD_CONS_IDX	0x1804	/* 16 */
#define ATL_RXF0_PAGE0_MBOX	0x1820
#define ATL_RXF0_PAGE1_MBOX	0x1824
#define ATL_TX_CMB_ADDR_LO	0x1840

#define ATL_BAR0_MAP_LEN	0x2000	/* highest register 0x1904 (§1.3) */

/* §2.5 MAC_CTRL */
#define ATL_MAC_TX_EN		(1U << 0)
#define ATL_MAC_RX_EN		(1U << 1)
#define ATL_MAC_TX_FLOW		(1U << 2)
#define ATL_MAC_RX_FLOW		(1U << 3)
#define ATL_MAC_DUPLEX		(1U << 5)
#define ATL_MAC_ADD_CRC		(1U << 6)
#define ATL_MAC_PAD		(1U << 7)
#define ATL_MAC_PREAMBLE7	(7U << 10)
#define ATL_MAC_PROMISC		(1U << 15)
#define ATL_MAC_SPEED_10_100	(1U << 20)
#define ATL_MAC_SPEED_1000	(2U << 20)
#define ATL_MAC_ALLMULTI	(1U << 25)
#define ATL_MAC_BCAST		(1U << 26)

/* §7.1/§7.2 ISR / IMR */
#define ATL_ISR_MANUAL		(1U << 2)
#define ATL_ISR_RXF_OV		(1U << 3)
#define ATL_ISR_HOST_RXF0_OV	(1U << 4)
#define ATL_ISR_TXF_UR		(1U << 8)
#define ATL_ISR_DMAR_TO		(1U << 10)
#define ATL_ISR_DMAW_TO		(1U << 11)
#define ATL_ISR_PHY		(1U << 12)
#define ATL_ISR_RX_PKT		(1U << 16)
#define ATL_ISR_TX_PKT		(1U << 17)
#define ATL_ISR_PHY_LINKDOWN	(1U << 28)	/* PCIe link down: fatal */
#define ATL_ISR_GATE		(1U << 31)
#define ATL_IMR_NORMAL		0x10031D1CU	/* §7.2 recommendation */

/* §5 PHY registers (MDIO, no address field) */
#define ATL_PHY_BMCR		0x00
#define ATL_PHY_BMSR		0x01
#define  ATL_BMSR_LINK		 (1U << 2)
#define ATL_PHY_ANAR		0x04
#define ATL_PHY_GBCR		0x09
#define ATL_PHY_SPECSTAT	0x11
#define  ATL_SPEC_RESOLVED	 (1U << 11)
#define  ATL_SPEC_FULL		 (1U << 13)
#define  ATL_SPEC_SPEED(x)	 (((x) >> 14) & 3)	/* 0 10, 1 100, 2 1000 */
#define ATL_PHY_INT_EN		0x12
#define ATL_PHY_INT_STAT	0x13
#define ATL_PHY_DBG_ADDR	0x1D
#define ATL_PHY_DBG_DATA	0x1E

/* §6.2 TPD: four little-endian 32-bit words */
#define ATL_TPD_SIZE		16
#define ATL_TPD_EOP		(1U << 0)	/* word 3 */

/* §6.3 RX record header: 16 bytes before each frame */
#define ATL_RRS_SIZE		16
#define ATL_RRS_SEQ(w0)		((w0) & 0xFFFFU)
#define ATL_RRS_LEN(w1)		(((w1) >> 16) & 0x3FFFU)	/* incl. FCS */
#define ATL_RRS_PKT_ERR		(1U << 9)	/* w2 bits 15:0 */
#define ATL_RRS_BCAST		(1U << 13)
#define ATL_RRS_MCAST		(1U << 14)
/* w2 bits 31:16: drop on CRC, code, dribble, truncated, runt, overflow */
#define ATL_RRS_ERR_DROP	(((1U << 0) | (1U << 1) | (1U << 2) | \
				  (1U << 3) | (1U << 4) | (1U << 5)) << 16)

#endif /* _ATL1E_HW_H */
