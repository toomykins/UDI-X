/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The GIO operations of drivers/udi_vio9p, for its clients. Version 0.9,
 * DRAFT.
 *
 * The child's gio_type attribute is "9p". The driver is a 9P transport: the
 * client speaks the protocol (9P2000.L or another dialect of the server) and
 * owns the tags and fids. bind_ack reports the length of the mount tag, the
 * export's name.
 *
 * UDI_GIO_OP_READ returns bytes of the mount tag, which has no final zero.
 *
 * V9P_OP_RPC sends one T-message and returns the reply in the same buffer.
 *   - The message starts at byte 0 of data_buf and its size[4] field says how
 *     long it is. Bytes after it are not sent.
 *   - The length of data_buf is the room for the reply. On success the driver
 *     sets it to the length of the R-message. An error that the server
 *     reports is such a message too (Rlerror or Rerror).
 *   - No message is longer than V9P_MSIZE. The driver lowers a greater msize
 *     in Tversion, so that the server negotiates one that fits.
 *   - A Tread, Treaddir or Twrite whose count does not fit is refused. The
 *     device may stop working when it gets one.
 *   - tr_params is ignored. It has the udi_gio_rw_params_t layout.
 *   - V9P_ACTIVE requests are in the device and V9P_QUEUE wait. They are sent
 *     in order. A Tflush overtakes the ones that wait. If its oldtag is one of
 *     them, that request ends with UDI_STAT_ABORTED and is never sent.
 *   - A cancelled request still has its own answer, which may come after the
 *     Rflush. Its tag is free when both have come.
 *
 * A request is answered by udi_gio_xfer_ack or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_SUPPORTED   an operation not listed here
 *   UDI_STAT_NOT_UNDERSTOOD  no complete message, or a length out of range
 *   UDI_STAT_BUSY            V9P_QUEUE requests are already waiting
 *   UDI_STAT_ABORTED         a Tflush cancelled it: there is no reply
 *   UDI_STAT_DATA_OVERRUN    executed, but data_buf is too small for the reply
 *   UDI_STAT_TIMEOUT         no reply for V9P_TIMEOUT seconds, or none of the
 *                            V9P_ACTIVE places in the device was free for so
 *                            long. The server may still execute the request
 *   UDI_STAT_HW_PROBLEM      the reply is not one, or the device has failed.
 *                            It works again after a new bind
 *   UDI_STAT_NOT_RESPONDING  the device is gone
 *   UDI_STAT_TERMINATED      the client or the driver was unbound. The server
 *                            may have executed the request
 */
#ifndef V9P_GIO_H
#define V9P_GIO_H

#define V9P_GIO_VERSION	0x090

#define V9P_MSIZE	16384
#define V9P_ACTIVE	4
#define V9P_QUEUE	4
#define V9P_TIMEOUT	20

#define V9P_OP_RPC	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ | UDI_GIO_DIR_WRITE)

#endif
