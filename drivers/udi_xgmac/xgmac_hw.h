/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The 10 Gbit/s Ethernet MAC (XGMAC) of the Calxeda ECX-1000 and ECX-2000.
 * All registers have 32 bits. PROVENANCE.md names the sources.
 */
#ifndef XGMAC_HW_H
#define XGMAC_HW_H

/* ---- MAC ----------------------------------------------------------------- */

#define XG_CONTROL	0x000
#define  XG_CONTROL_SPEED	0x60000000UL
#define   XG_SPEED_1G		0x60000000UL
#define   XG_SPEED_2G5		0x40000000UL	/* 0: 10 Gbit/s */
#define  XG_CONTROL_ADD_CRC	0x04000000UL	/* and pad short frames */
#define  XG_CONTROL_NO_DIC	0x00000010UL	/* no deficit idle count */
#define  XG_CONTROL_TX		0x00000008UL
#define  XG_CONTROL_RX		0x00000004UL
#define XG_FILTER	0x004
#define  XG_FILTER_ALL		0x00000001UL	/* promiscuous */
#define  XG_FILTER_HASH_MULTI	0x00000004UL	/* groups by the hash */
#define  XG_FILTER_ALL_MULTI	0x00000010UL
#define  XG_FILTER_EITHER	0x00000400UL	/* hash or address registers */
#define XG_FLOW		0x018	/* pause frames */
#define XG_VERSION	0x020
#define XG_INT_CTRL	0x03c
#define  XG_INT_NO_PMT		0x00800000UL	/* mask wake-up interrupts */
#define XG_ADDR_HIGH	0x040	/* address bytes 4 and 5 in 15:0 */
#define XG_ADDR_LOW	0x044	/* bytes 0 to 3, byte 0 lowest */
#define XG_HASH(n)	(0x300 + 4 * (udi_ubit32_t)(n))	/* 16 registers */
#define XG_OPMODE	0x400
#define  XG_OPMODE_TX_WHOLE	0x00200000UL	/* send a frame once all of
						 * it is in the FIFO */
#define  XG_OPMODE_RX_256	0x00000018UL	/* start a receive DMA after
						 * 256 bytes */
#define XG_MMC_MASK_RX	0x80c	/* interrupts of the statistics counters */
#define XG_MMC_MASK_TX	0x810

/* ---- DMA ----------------------------------------------------------------- */

#define XG_BUS_MODE	0xf00
#define  XG_BUS_RESET		0x00000001UL	/* of all of the MAC */
#define  XG_BUS_DESC_32		0x00000080UL	/* descriptors of 32 bytes */
#define  XG_BUS_BURST(n)	((udi_ubit32_t)(n) << 8 | (udi_ubit32_t)(n) << 17)
#define  XG_BUS_FIXED		0x00010000UL
#define  XG_BUS_ALIGNED		0x02000000UL
#define XG_TX_POLL	0xf04	/* write: look at the transmit ring */
#define XG_RX_POLL	0xf08	/* write: look at the receive ring */
#define XG_RX_RING	0xf0c	/* bus address */
#define XG_TX_RING	0xf10
#define XG_STATUS	0xf14	/* write 1 to clear */
#define XG_INTR_ENA	0xf1c	/* same bits as the status */
#define  XG_INT_TX		0x00000001UL	/* a frame has left */
#define  XG_INT_TX_JABBER	0x00000008UL	/* the transmitter gave up */
#define  XG_INT_RX_OVERFLOW	0x00000010UL	/* receive FIFO full */
#define  XG_INT_RX		0x00000040UL	/* a frame is in its buffer */
#define  XG_INT_NO_RXBUF	0x00000080UL	/* no free receive descriptor */
#define  XG_INT_BUS_ERR		0x00002000UL	/* the DMA has stopped */
#define  XG_INT_ABNORMAL	0x00008000UL	/* summaries, which pass the */
#define  XG_INT_NORMAL		0x00010000UL	/* causes on to the line */
#define XG_DMA_CONTROL	0xf18
#define  XG_DMA_RX		0x00000002UL
#define  XG_DMA_SECOND		0x00000004UL	/* fetch the next frame early */
#define  XG_DMA_TX		0x00002000UL
#define XG_AXI_MODE	0xf28
#define  XG_AXI_CALXEDA		0x0077000eUL	/* from Linux, which does not
						 * explain it either */
#define XG_REGS		0x1000

/* ---- descriptors: eight little-endian words -------------------------------- */

#define XD_STATUS	0
#define XD_SIZE		1	/* of the buffer, 12:0 */
#define XD_BUFFER	2	/* bus address */
#define XD_WORDS	8

#define XD_OWN		0x80000000UL	/* the MAC's */

/* transmit, word 0 */
#define XD_TX_INT	0x40000000UL	/* interrupt when sent */
#define XD_TX_LAST	0x20000000UL	/* of the frame */
#define XD_TX_FIRST	0x10000000UL
#define XD_TX_END	0x00200000UL	/* last in the ring */
#define XD_TX_ERROR	0x00008000UL	/* summary of all errors */

/* receive, word 0 */
#define XD_RX_FILTERED	0x40000000UL	/* the address filter says no */
#define XD_RX_LENGTH(v)	((v) >> 16 & 0x3fff)	/* with FCS */
#define XD_RX_ERROR	0x00008000UL
#define XD_RX_FIRST	0x00000200UL
#define XD_RX_LAST	0x00000100UL
/* word 1 */
#define XD_RX_END	0x00008000UL	/* last in the ring */

#endif
