/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The operations of udi_sse_counter for its udi_gio client. Version 0.9, DRAFT.
 *
 * The child has the attribute gio_type "sse_counter". tr_params is
 * udi_gio_rw_params_t, as for UDI_GIO_OP_READ. Words in data_buf have 32 bits and
 * are little-endian.
 *
 *   operation                     offset_lo  offset_hi  data_buf
 *   SSE_COUNTER_GIO_OP_READ       0          0          returns 4 words
 *   SSE_COUNTER_GIO_OP_SET        the new count         none
 *   SSE_COUNTER_GIO_OP_SET_SCALE  the scale  0          none
 *
 * READ gives the count, low and high half, its rate in Hz, and the scale.
 * The counter advances by scale / 0x01000000 with each clock. The time in which
 * SET and SET_SCALE stop it, some register accesses, is lost.
 *
 * All system timers of the machine compare with this counter. Who sets it or its
 * scale has to know about them: their expiries move, and udi_sse_timer goes on
 * to reckon with the rate it was told.
 *
 * The request is answered by udi_gio_xfer_ack, or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_UNDERSTOOD  a wrong parameter or size, or a scale that makes a
 *                            rate below 100 kHz or of 2^32 Hz and more
 *   UDI_STAT_NOT_SUPPORTED   another operation, or this counter has no scale
 *   UDI_STAT_BUSY            eight requests wait already
 *   UDI_STAT_HW_PROBLEM      the counter is off, gone, or keeps its scale
 *   UDI_STAT_TERMINATED      the client was unbound
 */
#ifndef SSE_COUNTER_GIO_H
#define SSE_COUNTER_GIO_H

#define SSE_COUNTER_GIO_VERSION		0x090

#define SSE_COUNTER_GIO_TYPE		"sse_counter"	/* the gio_type attribute */

#define SSE_COUNTER_GIO_OP_READ		((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ)
#define SSE_COUNTER_GIO_OP_SET		(UDI_GIO_OP_CUSTOM + 1)
#define SSE_COUNTER_GIO_OP_SET_SCALE	(UDI_GIO_OP_CUSTOM + 2)

#define SSE_COUNTER_GIO_READ_SIZE	16

#endif
