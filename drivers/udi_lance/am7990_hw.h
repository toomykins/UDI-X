/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_lance/am7990_hw.h -- registers of the LANCE and of the Ethernet
 * half of the DMA2 controller that connects it to the SBus. Big-endian. The
 * memory format is in ../udi_pcnet/lance.h.
 */
#ifndef AM7990_HW_H
#define AM7990_HW_H

/* ---- LANCE, 16 bits wide --------------------------------------------------- */

#define LE_RDP		0x0		/* the CSR that RAP selects */
#define LE_RAP		0x2
#define LE_SIZE		0x4

#define CSR0_INIT	0x0001
#define CSR0_STRT	0x0002
#define CSR0_STOP	0x0004
#define CSR0_TDMD	0x0008
#define CSR0_TXON	0x0010
#define CSR0_RXON	0x0020
#define CSR0_IENA	0x0040
#define CSR0_IDON	0x0100
#define CSR0_MERR	0x0800		/* no answer from memory; stops both */
#define CSR0_MISS	0x1000		/* a frame lost for want of a buffer */
#define CSR0_EVENTS	0x7F00		/* written back to clear them */
#define CSR0_ON		(CSR0_STOP | CSR0_TXON | CSR0_RXON)
#define CSR3_BCON	0x0001		/* these two: how the pins are wired */
#define CSR3_ACON	0x0002
#define CSR3_BSWP	0x0004		/* exchange the bytes of frames */

/* ---- DMA2, 32 bits wide ---------------------------------------------------- */

#define DMA_CSR		0x0
#define DMA_BASE	0xC		/* bits 31-24 of all DMA addresses */
#define DMA_SIZE	0x10

#define DMA_INT_PEND	0x00000001UL	/* the LANCE's */
#define DMA_ERR_PEND	0x00000002UL	/* a memory error */
#define DMA_DRAINING	0x0000000CUL
#define DMA_INT_EN	0x00000010UL
#define DMA_RESET	0x00000080UL	/* until it is written 0 */
#define DMA_TP_AUI	0x00400000UL	/* 1: twisted pair, 0: AUI */
#define DMA_ID_MASK	0xF0000000UL
#define DMA_ID_DMA2	0xA0000000UL

#endif
