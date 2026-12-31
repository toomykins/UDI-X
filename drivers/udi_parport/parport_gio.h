/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The GIO operations of drivers/udi_parport, for its clients. Version 0.9,
 * DRAFT. The child has the attribute gio_type = PARPORT_GIO_TYPE.
 *
 * UDI_GIO_OP_WRITE sends data_buf to the printer, in the order of the
 * requests. The port is a stream: bind_ack reports size 0 and the offset is
 * ignored. The answer comes when the printer has taken the last byte.
 *
 * The two custom operations do not wait behind the writes, so a client can
 * ask what is wrong while one hangs. They ignore tr_params, which has the
 * udi_gio_rw_params_t layout as for WRITE.
 *
 * A request is answered by udi_gio_xfer_ack or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_SUPPORTED   an operation not listed here, READ included
 *   UDI_STAT_NOT_UNDERSTOOD  a data_buf of the wrong size
 *   UDI_STAT_BUSY            PARPORT_QUEUE writes are already waiting, or
 *                            another STATUS or RESET is
 *   UDI_STAT_HW_PROBLEM      out of paper, off line or fault, for a second
 *   UDI_STAT_TIMEOUT         the printer took nothing for 30 seconds
 *   UDI_STAT_ABORTED         a RESET came
 *   UDI_STAT_TERMINATED      the client or the driver was unbound
 * A write that fails takes those behind it with it, with the same status. The
 * byte counter of STATUS tells how far it came.
 */
#ifndef PARPORT_GIO_H
#define PARPORT_GIO_H

#define PARPORT_GIO_VERSION	0x090
#define PARPORT_GIO_TYPE	"parport"

#define PARPORT_QUEUE		8

/* Fills data_buf with two 32-bit little-endian words: PARPORT_ST_* and the
 * number of bytes sent since the driver was bound, modulo 2^32. */
#define PARPORT_OP_STATUS	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ)
#define PARPORT_STATUS_SIZE	8
#define  PARPORT_ST_BUSY	0x01
#define  PARPORT_ST_PAPER_OUT	0x02
#define  PARPORT_ST_OFFLINE	0x04
#define  PARPORT_ST_FAULT	0x08

/* Pulses the printer's nInit line. Ends all writes. No data_buf. */
#define PARPORT_OP_RESET	(UDI_GIO_OP_CUSTOM + 1)

#endif
