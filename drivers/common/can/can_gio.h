/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * CAN controllers over the UDI 1.01 udi_gio metalanguage, for drivers and
 * their clients. Version 0.9, DRAFT: a CAN metalanguage may replace it.
 *
 * Each controller is one child with the attribute gio_type = "can". One
 * client binds to it. device_size in bind_ack is the size of the largest
 * frame record the controller handles: CAN_FRAME_SIZE, or CAN_FD_FRAME_SIZE
 * if it can do CAN FD. All data is in data_buf, in little-endian fields at
 * the byte offsets below. tr_params has the udi_gio_rw_params_t layout and is
 * ignored.
 *
 * A controller is off the bus until CAN_OP_START, because a node with the
 * wrong bit rate disturbs all others. When its client unbinds it leaves the
 * bus again.
 *
 *   UDI_GIO_OP_WRITE  Send one frame. data_buf is exactly one record. The
 *                     ack means that the frame was sent and, on a real bus,
 *                     acknowledged by another node. Frames are sent in order.
 *   UDI_GIO_OP_READ   Receive one frame. data_buf has at least device_size
 *                     bytes. The request waits until a frame arrives and
 *                     returns with exactly one record. A client that keeps
 *                     several READs outstanding gets the frames in order.
 *                     READs may also wait while the controller is stopped.
 *   CAN_OP_START      Join the bus with the settings in data_buf. Empties
 *                     the driver's receive queue.
 *   CAN_OP_STOP       Leave the bus. Frames not sent yet are returned with
 *                     UDI_STAT_TERMINATED. READs stay.
 *   CAN_OP_STATUS     Read the state and the counters.
 *
 * A request is answered by udi_gio_xfer_ack or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_SUPPORTED   an operation, bit rate, mode or FD frame that
 *                            the controller cannot do
 *   UDI_STAT_NOT_UNDERSTOOD  a malformed record or a wrong length
 *   UDI_STAT_INVALID_STATE   WRITE while stopped or in listen-only mode, or
 *                            START while not stopped
 *   UDI_STAT_BUSY            the driver's queue for this kind is full
 *   UDI_STAT_TIMEOUT         the frame could not be sent in time, for
 *                            instance because no other node acknowledged it
 *   UDI_STAT_HW_PROBLEM      the controller is bus-off or does not answer.
 *                            STOP and then START to try again
 *   UDI_STAT_TERMINATED      STOP, or the client or the driver was unbound
 */
#ifndef CAN_GIO_H
#define CAN_GIO_H

#define CAN_GIO_VERSION		0x090
#define CAN_GIO_TYPE		"can"

/* ---- the frame record ---------------------------------------------------- */

#define CAN_F_ID		0	/* 4 bytes: identifier and CAN_ID_* */
#define CAN_F_LEN		4	/* 1 byte: data length in bytes */
#define CAN_F_FLAGS		5	/* 1 byte: CAN_FLAG_* */
#define CAN_F_RESERVED		6	/* 2 bytes: zero */
#define CAN_F_DATA		8	/* unused bytes up to the end are zero */

#define CAN_MAX_LEN		8	/* data bytes of a classic frame */
#define CAN_FD_MAX_LEN		64
#define CAN_FRAME_SIZE		(CAN_F_DATA + CAN_MAX_LEN)	/* 16 */
#define CAN_FD_FRAME_SIZE	(CAN_F_DATA + CAN_FD_MAX_LEN)	/* 72 */

/* Bits 0-10 of the identifier word are a standard identifier, bits 0-28 with
 * CAN_ID_EXTENDED an extended one. Bits that do not belong to it are zero. */
#define CAN_ID_EXTENDED		0x80000000UL
#define CAN_ID_REMOTE		0x40000000UL	/* remote request: CAN_F_LEN
						 * is the length asked for,
						 * there is no data */
#define CAN_ID_STD_MASK		0x000007FFUL
#define CAN_ID_EXT_MASK		0x1FFFFFFFUL

/* A frame with CAN_FLAG_FD has a CAN_FD_FRAME_SIZE record. Its length is
 * 0-8, 12, 16, 20, 24, 32, 48 or 64, and it cannot be a remote request. */
#define CAN_FLAG_FD		0x01
#define CAN_FLAG_BRS		0x02	/* FD: data at the data bit rate */
#define CAN_FLAG_ESI		0x04	/* FD, received: sender error passive */

/* ---- operations ------------------------------------------------------------ */

#define CAN_OP_START	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_WRITE)
#define CAN_OP_STOP	(UDI_GIO_OP_CUSTOM + 1)		/* no data */
#define CAN_OP_STATUS	((UDI_GIO_OP_CUSTOM + 2) | UDI_GIO_DIR_READ)

/* CAN_OP_START: five 32-bit fields */
#define CAN_S_BITRATE		0	/* bit/s */
#define CAN_S_DATA_BITRATE	4	/* bit/s of the FD data phase; 0: no FD */
#define CAN_S_MODE		8	/* CAN_MODE_* */
/* A frame is received if its identifier word, CAN_ID_* included, equals
 * FILTER_ID in all bits that are set in FILTER_MASK. Mask 0: every frame. */
#define CAN_S_FILTER_ID		12
#define CAN_S_FILTER_MASK	16
#define CAN_START_SIZE		20

#define CAN_MODE_LISTEN_ONLY	0x1	/* never drive the bus */

/* CAN_OP_STATUS: eight 32-bit fields. The counters start at zero when the
 * driver binds to the device. */
#define CAN_T_STATE		0	/* CAN_STATE_* */
#define CAN_T_RX_ERRORS		4	/* the controller's error counters */
#define CAN_T_TX_ERRORS		8
#define CAN_T_RECEIVED		12	/* passed the filter and were kept */
#define CAN_T_SENT		16
#define CAN_T_DROPPED		20	/* passed it, but the driver was full */
#define CAN_T_OVERRUNS		24	/* times the controller was full */
#define CAN_T_TIMEOUTS		28	/* frames given up */
#define CAN_STATUS_SIZE		32

#define CAN_STATE_STOPPED	0
#define CAN_STATE_ACTIVE	1	/* on the bus */
#define CAN_STATE_WARNING	2	/* on the bus with many errors */
#define CAN_STATE_BUS_OFF	3	/* too many errors: off the bus */
#define CAN_STATE_FAULT		4	/* the controller does not answer */

#endif
