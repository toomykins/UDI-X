/*
 * drivers/udi_sun8i_emac/sxiemac_hw.h -- registers and descriptors of
 * the Allwinner sun8i EMAC (H3/H5/A64/R40 "EMAC"/"GMAC").
 *
 * The register and descriptor definitions are taken from OpenBSD's
 * sys/dev/fdt/if_dwxe.c (revision 1.26), whose notice follows:
 *
 * Copyright (c) 2008 Mark Kettenis
 * Copyright (c) 2017 Patrick Wildt <patrick@blueri.se>
 *
 * Permission to use, copy, modify, and distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 *
 * The MII definitions at the end are the IEEE 802.3 clause 22 register
 * set (public).  Adapted for the UDI port (C90 constants, names).
 */
#ifndef SXIEMAC_HW_H
#define SXIEMAC_HW_H

/* ---- MAC registers (register set 0) ------------------------------------ */

#define SX_BASIC_CTL0		0x00
#define  SX_CTL0_DUPLEX			0x00000001UL
#define  SX_CTL0_LOOPBACK		0x00000002UL
#define  SX_CTL0_SPEED_1000		0x00000000UL
#define  SX_CTL0_SPEED_10		0x00000008UL
#define  SX_CTL0_SPEED_100		0x0000000CUL
#define  SX_CTL0_SPEED_MASK		0x0000000CUL
#define SX_BASIC_CTL1		0x04
#define  SX_CTL1_SOFT_RST		0x00000001UL
#define  SX_CTL1_RX_TX_PRI		0x00000002UL
#define  SX_CTL1_BURST_LEN(x)		((udi_ubit32_t)(x) << 24)
#define SX_INT_STA		0x08	/* write 1 to clear */
#define SX_INT_EN		0x0C
#define  SX_INT_TX			0x00000001UL
#define  SX_INT_TX_DMA_STOP		0x00000002UL
#define  SX_INT_TX_BUF_UA		0x00000004UL
#define  SX_INT_TX_TIMEOUT		0x00000008UL
#define  SX_INT_TX_UNDERFLOW		0x00000010UL
#define  SX_INT_TX_EARLY		0x00000020UL
#define  SX_INT_RX			0x00000100UL
#define  SX_INT_RX_BUF_UA		0x00000200UL
#define  SX_INT_RX_DMA_STOP		0x00000400UL
#define  SX_INT_RX_TIMEOUT		0x00000800UL
#define  SX_INT_RX_OVERFLOW		0x00001000UL
#define  SX_INT_RX_EARLY		0x00002000UL
#define  SX_INT_RGMII_STA		0x00010000UL
#define SX_TX_CTL0		0x10
#define  SX_TX_CTL0_TX_EN		0x80000000UL
#define SX_TX_CTL1		0x14
#define  SX_TX_CTL1_FIFO_FLUSH		0x00000001UL
#define  SX_TX_CTL1_TX_MD		0x00000002UL
#define  SX_TX_CTL1_NEXT_FRM		0x00000004UL
#define  SX_TX_CTL1_DMA_EN		0x40000000UL
#define  SX_TX_CTL1_DMA_START		0x80000000UL
#define SX_TX_FLOW_CTL		0x1C
#define SX_TX_DESC_LIST		0x20
#define SX_RX_CTL0		0x24
#define  SX_RX_CTL0_FLOW_CTL_EN		0x00010000UL
#define  SX_RX_CTL0_DO_CRC		0x08000000UL	/* IPv4 csum offload */
#define  SX_RX_CTL0_STRIP_FCS		0x10000000UL
#define  SX_RX_CTL0_RX_EN		0x80000000UL
#define SX_RX_CTL1		0x28
#define  SX_RX_CTL1_RX_MD		0x00000002UL
#define  SX_RX_CTL1_DMA_EN		0x40000000UL
#define  SX_RX_CTL1_DMA_START		0x80000000UL
#define SX_RX_DESC_LIST		0x34
#define SX_RX_FRM_FLT		0x38
#define  SX_FLT_RX_ALL			0x00000001UL
#define  SX_FLT_HASH_UNICAST		0x00000100UL
#define  SX_FLT_HASH_MULTICAST		0x00000200UL
#define  SX_FLT_CTL			0x00002000UL
#define  SX_FLT_RX_ALL_MULTICAST	0x00010000UL
#define  SX_FLT_DIS_BROADCAST		0x00020000UL
#define  SX_FLT_DIS_ADDR_FILTER		0x80000000UL
#define SX_RX_HASH0		0x40
#define SX_RX_HASH1		0x44
#define SX_MDIO_CMD		0x48
#define  SX_MDIO_BUSY			0x00000001UL
#define  SX_MDIO_WRITE			0x00000002UL
#define  SX_MDIO_REG(r)			((udi_ubit32_t)(r) << 4)
#define  SX_MDIO_PHY(a)			((udi_ubit32_t)(a) << 12)
#define  SX_MDIO_DIV(m)			((udi_ubit32_t)(m) << 20)
#define  SX_MDIO_DIV_16			0
#define  SX_MDIO_DIV_32			1
#define  SX_MDIO_DIV_64			2
#define  SX_MDIO_DIV_128		3
#define SX_MDIO_DATA		0x4C
#define SX_MACADDR_HI		0x50
#define SX_MACADDR_LO		0x54
#define SX_TX_DMA_STA		0xB0
#define SX_TX_CUR_DESC		0xB4
#define SX_TX_CUR_BUF		0xB8
#define SX_RX_DMA_STA		0xC0
#define SX_RX_CUR_DESC		0xC4
#define SX_RX_CUR_BUF		0xC8

#define SX_REGS_LEN		0x100	/* what the driver maps of reg[0] */

/* ---- descriptors: 4 little-endian words, chained through `next' ---------- */

#define SX_DESC_SIZE		16
#define SX_D_STATUS		0
#define SX_D_LEN		4
#define SX_D_ADDR		8
#define SX_D_NEXT		12

#define SX_DESC_CTL		0x80000000UL	/* status: owned by the DMA */

/* TX status */
#define SX_TXS_UNDERFLOW_ERR	0x00000002UL
#define SX_TXS_DEFER_ERR	0x00000004UL
#define SX_TXS_COL_ERR_1	0x00000100UL
#define SX_TXS_COL_ERR_0	0x00000200UL
#define SX_TXS_CRS_ERR		0x00000400UL
#define SX_TXS_PAYLOAD_ERR	0x00001000UL
#define SX_TXS_LENGTH_ERR	0x00004000UL
#define SX_TXS_HEADER_ERR	0x00010000UL
#define SX_TXS_ERRORS		(SX_TXS_UNDERFLOW_ERR | SX_TXS_DEFER_ERR | \
				 SX_TXS_COL_ERR_1 | SX_TXS_COL_ERR_0 | \
				 SX_TXS_CRS_ERR | SX_TXS_LENGTH_ERR)

/* TX length word */
#define SX_TXL_BUF_SIZE		0x000007FFUL	/* 11 bits (QEMU: 0x7FF) */
#define SX_TXL_CRC_CTL		0x04000000UL
#define SX_TXL_CSUM_MASK	0x18000000UL	/* 0: no checksum insertion */
#define SX_TXL_FIR_DESC		0x20000000UL
#define SX_TXL_LAST_DESC	0x40000000UL
#define SX_TXL_INT_CTL		0x80000000UL

/* RX status */
#define SX_RXS_PAYLOAD_ERR	0x00000001UL
#define SX_RXS_CRC_ERR		0x00000002UL
#define SX_RXS_PHY_ERR		0x00000008UL
#define SX_RXS_LENGTH_ERR	0x00000010UL
#define SX_RXS_FRM_TYPE		0x00000020UL
#define SX_RXS_COL_ERR		0x00000040UL
#define SX_RXS_HEADER_ERR	0x00000080UL
#define SX_RXS_LAST_DESC	0x00000100UL
#define SX_RXS_FIR_DESC		0x00000200UL
#define SX_RXS_OVERFLOW_ERR	0x00000800UL
#define SX_RXS_SAF_FAIL		0x00002000UL
#define SX_RXS_NO_ENOUGH_BUF	0x00004000UL
#define SX_RXS_FRM_LEN(s)	(((s) >> 16) & 0x3FFFUL)
#define SX_RXS_DAF_FAIL		0x40000000UL
/* frames dropped by the driver (payload/header/length errors are IP
 * checksum or 802.3 length-field results, informational without DO_CRC) */
#define SX_RXS_DROP		(SX_RXS_CRC_ERR | SX_RXS_PHY_ERR | \
				 SX_RXS_COL_ERR | SX_RXS_OVERFLOW_ERR | \
				 SX_RXS_NO_ENOUGH_BUF)

/* RX length word */
#define SX_RXL_BUF_SIZE		0x000007FFUL
#define SX_RXL_INT_CTL		0x80000000UL	/* 1: no RX interrupt */

/* ---- syscon (NOT this driver's register set: the OS / tier 1) --------------
 * H3 system control, offset 0x30 (EMAC clock / PHY select), as OpenBSD's
 * dwxe_phy_setup_emac programs it for phy-mode "mii" with the internal
 * PHY: ETCS = 0 (MII), EPIT = 0, RMII_EN = 0, EPHY_SELECT = 1 (internal),
 * EPHY_SHUTDOWN = 0 (powered), EPHY_CLK_SEL = 1 (24 MHz), LED_POL from
 * allwinner,leds-active-low, EPHY_ADDR = the PHY's MDIO address (1).
 * Listed for the hardware test plan; this driver never touches it. */
#define SX_SYSCON_EMAC		0x30
#define  SX_SYSCON_ETCS_MASK		0x00000003UL
#define  SX_SYSCON_EPIT			0x00000004UL
#define  SX_SYSCON_RMII_EN		0x00002000UL
#define  SX_SYSCON_EPHY_SELECT		0x00008000UL
#define  SX_SYSCON_EPHY_SHUTDOWN	0x00010000UL
#define  SX_SYSCON_EPHY_LED_POL		0x00020000UL
#define  SX_SYSCON_EPHY_CLK_SEL		0x00040000UL
#define  SX_SYSCON_EPHY_ADDR(a)		((udi_ubit32_t)(a) << 20)

/* ---- IEEE 802.3 clause 22 MII registers ------------------------------------ */

#define MII_BMCR		0x00
#define  BMCR_RESET			0x8000
#define  BMCR_LOOP			0x4000
#define  BMCR_S100			0x2000
#define  BMCR_ANEN			0x1000
#define  BMCR_PDOWN			0x0800
#define  BMCR_ISO			0x0400
#define  BMCR_ANRESTART			0x0200
#define  BMCR_FDX			0x0100
#define  BMCR_S1000			0x0040
#define MII_BMSR		0x01
#define  BMSR_ACOMP			0x0020
#define  BMSR_LINK			0x0004
#define  BMSR_ESTATEN			0x0100	/* register 15, and so 9, exist */
#define MII_PHYID1		0x02
#define MII_PHYID2		0x03
#define MII_ANAR		0x04
#define MII_ANLPAR		0x05
#define  ANAR_SEL_8023			0x0001
#define  ANAR_10			0x0020
#define  ANAR_10_FD			0x0040
#define  ANAR_TX			0x0080
#define  ANAR_TX_FD			0x0100
#define  ANAR_PAUSE			0x0400
#define MII_CTRL1000		0x09

#endif /* SXIEMAC_HW_H */
