/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The GIO operations of drivers/udi_umtp, for its clients. Version 0.9,
 * DRAFT. The child's gio_type attribute is "mtp". It carries MTP 1.1
 * transactions (PIMA 15740 with Microsoft's extensions): the client chooses
 * the operation, its parameters and the data, the driver has the transport,
 * the transaction numbers and the session, which is open all the time.
 *
 * bind_ack reports size 0. READ and WRITE are refused: all operations are
 * custom. tr_params has the udi_gio_rw_params_t layout. Words are 32-bit
 * little-endian, and so is all that MTP puts into its datasets.
 *
 * Requests are carried out in order, one at a time. udi_gio_xfer_ack means
 * that the device has answered, with UMTP_RC_OK or with an error of its own:
 * look at the response code. udi_gio_xfer_nak has one of
 *   UDI_STAT_NOT_SUPPORTED    another GIO operation, an MTP operation that
 *                             would end the session, or an object of a size
 *                             that the device cannot take, see UMTP_OP_SEND
 *   UDI_STAT_NOT_UNDERSTOOD   a data_buf of the wrong size, an MTP operation
 *                             code above 0xFFFF, an ObjectInfo that is too
 *                             short for its strings, or an object whose size
 *                             is not the announced one
 *   UDI_STAT_INVALID_STATE    SendObject without a SendObjectInfo before it
 *   UDI_STAT_BUSY             UMTP_QUEUE requests are waiting
 *   UDI_STAT_DATA_OVERRUN     the device's data did not fit into data_buf
 *   UDI_STAT_TIMEOUT          the device stopped answering
 *   UDI_STAT_HW_PROBLEM       a transfer failed, or the answer made no sense
 *   UDI_STAT_NOT_RESPONDING   the device has gone, or does not even react to
 *                             the request to cancel a transaction
 *   UDI_STAT_TERMINATED       the client was unbound
 * The contents of data_buf are undefined then. After the last six the
 * transaction was cancelled, but the device may have carried it out. The
 * session goes on, except after NOT_RESPONDING.
 */
#ifndef UMTP_GIO_H
#define UMTP_GIO_H

#define UMTP_GIO_VERSION	0x090

#define UMTP_QUEUE		8

/*
 * A transaction. data_buf starts with UMTP_HEADER bytes:
 *   word 0	 MTP operation code. The answer has the response code here
 *   words 1-5	 its parameters, 0 if it has fewer. The answer's likewise
 * COMMAND: the rest of data_buf is room for the data that the device sends,
 * if any. In the answer data_buf ends after the data.
 * SEND: the rest is the data for the device, in one piece. The answer has the
 * header only.
 *
 * SendObject (0x100D) needs a SendObjectInfo (0x100C) that succeeded as the
 * transaction before it, and data of the size announced there, unless that was
 * 0xFFFFFFFF.
 * QEMU's device cannot take objects of every size. PROVENANCE.md lists them.
 */
#define UMTP_OP_COMMAND		((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ | UDI_GIO_DIR_WRITE)
#define UMTP_OP_SEND		((UDI_GIO_OP_CUSTOM + 1) | UDI_GIO_DIR_READ | UDI_GIO_DIR_WRITE)
#define UMTP_HEADER		24
#define UMTP_RC_OK		0x2001

typedef struct {
	udi_ubit32_t	timeout_ms;	/* for each USB transfer, of 4 KiB at
					 * most. 0: UMTP_DEFAULT_MS */
	udi_ubit32_t	reserved;	/* 0 */
} umtp_gio_params_t;

#define UMTP_DEFAULT_MS		10000
#define UMTP_MAX_MS		300000	/* longer ones are cut to this */

/*
 * Event UMTP_EVENT_QUEUED says that the device has reported something, such as
 * a new object. EVENT takes the oldest report out of the driver's queue,
 * UMTP_EVENT_SIZE bytes. tr_params is not used.
 *   word 0	 MTP event code, 0 if there is none
 *   words 1-3	 its parameters
 *   word 4	 reports lost before this one because the queue was full
 */
#define UMTP_OP_EVENT		((UDI_GIO_OP_CUSTOM + 2) | UDI_GIO_DIR_READ)
#define UMTP_EVENT_SIZE		20
#define UMTP_EVENT_QUEUED	1
#define UMTP_MAX_EVENTS		16	/* that wait in the driver */

#endif
