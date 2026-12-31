/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Xilinx' AXI Ethernet, the AXI DMA engine that serves it, and the IEEE 802.3
 * clause 22 and 40 registers of a PHY. PROVENANCE.md names the sources.
 */
#ifndef AXIENET_HW_H
#define AXIENET_HW_H

/* ---- registers of the MAC, 32 bits each, little-endian -------------------- */

#define AE_RAF		0x000	/* reset and address filter */
#define AE_IS		0x00c	/* interrupt status, write 1 to clear */
#define  AE_INT_RX_LOST		0x010UL	/* receive FIFO full */
#define  AE_INT_PHY_RESET	0x100UL	/* the reset of the PHY is over */
#define AE_IE		0x014	/* interrupt enable */
#define AE_RCW1		0x404	/* receiver */
#define AE_TC		0x408	/* transmitter, same bits */
#define  AE_VLAN		0x08000000UL	/* 1518 bytes with a tag */
#define  AE_ON			0x10000000UL
#define AE_FCC		0x40c	/* pause frames */
#define AE_EMMC		0x410
#define  AE_EMMC_SPEED		0xc0000000UL
#define  AE_EMMC_100		0x40000000UL
#define  AE_EMMC_1000		0x80000000UL
#define AE_MC		0x500	/* management bus */
#define  AE_MC_ON		0x40UL
#define  AE_MC_SLOWEST		0x3fUL	/* bus clock / 128 */
#define AE_MCR		0x504
#define  AE_MCR_PHY(a)		((udi_ubit32_t)(a) << 24)
#define  AE_MCR_REG(r)		((udi_ubit32_t)(r) << 16)
#define  AE_MCR_READ		0x8000UL
#define  AE_MCR_WRITE		0x4000UL
#define  AE_MCR_GO		0x0800UL
#define  AE_MCR_READY		0x0080UL
#define AE_MWD		0x508
#define AE_MRD		0x50c
#define AE_UAW0		0x700	/* station address, bytes 3 to 0 */
#define AE_UAW1		0x704	/* bytes 5 and 4 */
#define AE_FMI		0x708	/* the multicast filter that follows */
#define  AE_FMI_PROMISC		0x80000000UL
#define AE_FFE		0x70c	/* use it. Not in early versions */
#define AE_AF0		0x710	/* its address, as in AE_UAW0 and 1 */
#define AE_AF1		0x714
#define AE_FILTERS	4
#define AE_REGS		0x718	/* the driver uses nothing from here on */

/* ---- registers of the DMA engine: one set for each direction ---------------- */

#define AD_TX		0x00
#define AD_RX		0x30
#define AD_CR		0x00
#define  AD_CR_RUN		0x1UL
#define  AD_CR_RESET		0x4UL	/* of both directions */
#define  AD_CR_EACH_FRAME	0x10000UL	/* no coalescing */
#define AD_SR		0x04	/* interrupts: write 1 to clear */
#define  AD_SR_HALTED		0x1UL
#define  AD_SR_ERRORS		0x770UL
#define  AD_INT_DONE		0x1000UL	/* same bits in AD_CR */
#define  AD_INT_ERROR		0x4000UL
#define AD_CURRENT	0x08	/* bus address of a descriptor */
#define AD_TAIL		0x10	/* the last one that is ready. Writing starts it. */
#define AD_REGS		0x44

/* ---- descriptors: 16 little-endian words, 64-byte aligned -------------------- */

#define DESC_SIZE	64
#define D_NEXT		0	/* bus address */
#define D_BUFFER	2	/* bus address */
#define D_CONTROL	6	/* flags, buffer size */
#define D_STATUS	7
#define D_APP4		12	/* received: 15:0 length of the frame */

#define D_FIRST		0x08000000UL	/* of the frame. Status and control */
#define D_LAST		0x04000000UL
#define D_DONE		0x80000000UL	/* status */
#define D_ERRORS	0x70000000UL
#define D_APP4_LENGTH	0xffffUL

/* ---- the PHY ---------------------------------------------------------------- */

#define PHY_BMCR	0
#define  BMCR_1000		0x0040
#define  BMCR_FULL		0x0100
#define  BMCR_RESTART		0x0200
#define  BMCR_ISOLATE		0x0400
#define  BMCR_POWER_DOWN	0x0800
#define  BMCR_AUTO		0x1000
#define  BMCR_100		0x2000
#define PHY_BMSR	1
#define  BMSR_LINK		0x0004
#define  BMSR_AUTO_DONE		0x0020
#define  BMSR_EXTENDED		0x0100	/* registers 9, 10 and 15 exist */
#define PHY_ID1		2
#define PHY_ID2		3
#define PHY_ANAR	4
#define PHY_ANLPAR	5
#define  AN_802_3		0x0001
#define  AN_10_FULL		0x0040
#define  AN_100_FULL		0x0100
#define PHY_GBCR	9
#define  GBCR_1000_HALF		0x0100
#define  GBCR_1000_FULL		0x0200
#define PHY_GBSR	10
#define  GBSR_1000_FULL		0x0800

#endif
