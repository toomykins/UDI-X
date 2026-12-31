/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The udi_gio operations of udi_pl08x. Version 0.9, DRAFT.
 *
 * The driver has one child, with the attribute gio_type "pl08x". It copies
 * within, into and out of one window of memory, register set 1 of the device.
 * Offsets count bytes from the start of the window. bind_ack reports its size.
 *
 * UDI_GIO_OP_READ and UDI_GIO_OP_WRITE copy between data_buf and the window,
 * with the usual udi_gio_rw_params_t: offset_lo is the place in the window and
 * offset_hi is 0.
 *
 * PL08X_GIO_OP_COPY copies from one place in the window to another. data_buf
 * holds PL08X_GIO_COPY_SIZE bytes: three 32-bit little-endian words, the
 * offset to copy from, the offset to copy to and the number of bytes. The two
 * places must not overlap. tr_params is not used.
 *
 * Any offset and length inside the window will do. A copy between places whose
 * offsets differ by a multiple of 4 is the fastest.
 *
 * Each request gets a channel of its own while there is a free one, two on a
 * PL081 and eight on a PL080. So requests can overtake each other: if one needs
 * the result of another, send it after the answer.
 *
 * The answer is udi_gio_xfer_ack, or udi_gio_xfer_nak with
 *   UDI_STAT_NOT_UNDERSTOOD  not inside the window, places that overlap, or a
 *                            data_buf of the wrong size
 *   UDI_STAT_NOT_SUPPORTED   another operation
 *   UDI_STAT_BUSY            PL08X_GIO_QUEUE requests wait for a channel
 *   UDI_STAT_HW_PROBLEM      an error on the bus
 *   UDI_STAT_TIMEOUT         no progress for a second
 *   UDI_STAT_NOT_RESPONDING  the controller is gone or was reset
 *   UDI_STAT_TERMINATED      the client was unbound
 * After an error an unknown part has been copied.
 */
#ifndef PL08X_GIO_H
#define PL08X_GIO_H

#define PL08X_GIO_VERSION	0x090

#define PL08X_GIO_TYPE		"pl08x"		/* the gio_type attribute */
#define PL08X_GIO_QUEUE		8

#define PL08X_GIO_OP_COPY	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_WRITE)
#define PL08X_GIO_COPY_SIZE	12

#endif
