/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_xlnx_can/xlnx_can.h -- registers of the two controllers, and their
 * bit timing.
 *
 * Both have the same registers up to 0x24 and the same frame layout. "FIFO" is
 * the controller of Zynq and Zynq UltraScale+, "FD" the one of Versal.
 */
#ifndef XLNX_CAN_H
#define XLNX_CAN_H

#define X_SRR		0x00
#define  SRR_SRST	0x1		/* clears itself */
#define  SRR_CEN	0x2
#define X_MSR		0x04
#define  MSR_SNOOP	0x4
#define X_BRPR		0x08		/* prescaler - 1 */
#define X_BTR		0x0C
#define X_ECR		0x10		/* TEC, REC << 8 */
#define X_ESR		0x14
#define X_SR		0x18
#define  SR_CONFIG	0x1
#define  SR_ERRWRN	0x40
#define  SR_ESTAT	0x180		/* 1: active, 2: bus-off, 3: passive */
#define  SR_BUS_OFF	0x100
#define X_ISR		0x1C
#define X_IER		0x20
#define X_ICR		0x24		/* write 1 to clear in ISR */
#define  INT_TXOK	0x002
#define  INT_RXOK	0x010
#define  INT_RXOFLW	0x040
#define  INT_RXNEMP	0x080		/* FIFO only */
#define  INT_BSOFF	0x200

/* FIFO: four words for each frame, all of which have to be accessed */
#define F_TXFIFO	0x30
#define F_RXFIFO	0x50
#define F_AFR		0x60		/* 0: receive all */
#define F_SIZE		0x84

/* FD: transmit buffers and a ring of receive buffers */
#define D_F_BRPR	0x88		/* data phase */
#define  F_BRPR_TDC	0x10000UL	/* with the offset << 8 */
#define D_F_BTR		0x8C
#define D_TRR		0x90		/* a bit for each buffer to be sent */
#define D_TCR		0x98		/* cancel */
#define D_AFR		0xE0		/* 0: receive none */
#define D_FSR		0xE8
#define  FSR_RI		0x3F		/* read index */
#define  FSR_IRI	0x80		/* write: advance it */
#define  FSR_FL		0x7F00		/* fill level */
#define D_WMR		0xEC
#define  WMR_RXFP	0x1F		/* << 16: filters up to this one feed
					 * the first of the two rings */
#define D_TXMSG		0x100
#define D_AFMR		0xA00
#define D_AFIR		0xA04
#define D_RXMSG		0x2100
#define D_MSG_SIZE	0x48
#define D_RX_RING	64
#define D_SIZE		(D_RXMSG + D_RX_RING * D_MSG_SIZE)

/* the first word of a frame */
#define ID_STD_SHIFT	21		/* identifier bits 28-18, or 10-0 */
#define ID_SRR		0x100000UL	/* set if extended, else remote frame */
#define ID_IDE		0x80000UL
#define ID_EXT_SHIFT	1		/* bits 17-0 */
#define ID_RTR		0x1		/* extended remote frame */
/* the second */
#define DLC_SHIFT	28
#define DLC_FDF		0x8000000UL
#define DLC_BRS		0x4000000UL
#define DLC_ESI		0x2000000UL
/* The data follows, the first byte in bits 31-24. */

/* ---- timing.c -------------------------------------------------------------- */

#define XCAN_MAX_BITRATE	1000000UL
#define XCAN_MAX_DATA_RATE	8000000UL

typedef struct {
	udi_ubit32_t	brpr, btr;
} xcan_timing_t;

typedef enum { XCAN_FIFO, XCAN_FD, XCAN_FD_DATA } xcan_phase_t;

/* The registers for a bit rate. FALSE if none is within 0.1 %. */
udi_boolean_t xcan_timing(udi_ubit32_t clock, udi_ubit32_t bitrate,
			  xcan_phase_t phase, xcan_timing_t *t);

#endif
