/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The GIO operations of drivers/udi_erst, for its clients. Version 0.9,
 * DRAFT. The child has the attribute gio_type "erst". bind_ack reports size
 * 0: the store holds records, not a range of bytes. All operations are custom.
 *
 * A record is a Common Platform Error Record as in UEFI, appendix N: "CPER",
 * its own length at byte 20 and a 64-bit ID at byte 96, all little-endian. The
 * ID names the record in the store. 0 and ERST_NO_ID are not valid IDs.
 *
 * tr_params is a udi_gio_rw_params_t. READ and CLEAR take the ID from it,
 * offset_lo and offset_hi. The others ignore it.
 *
 * A request is answered by udi_gio_xfer_ack or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_SUPPORTED     an operation not listed here
 *   UDI_STAT_NOT_UNDERSTOOD    a bad length, ID or record header
 *   UDI_STAT_INVALID_STATE     no record has this ID
 *   UDI_STAT_RESOURCE_UNAVAIL  the store is full
 *   UDI_STAT_DATA_OVERRUN      READ: the record is longer than data_buf
 *   UDI_STAT_DATA_ERROR        READ: the stored header is wrong
 *   UDI_STAT_HW_PROBLEM        the device failed, is gone or is still busy
 *                              with a request that timed out. READ of a record
 *                              with an impossible length ends like this too
 *   UDI_STAT_TIMEOUT           the device did not finish within a second. A
 *                              WRITE or CLEAR may still take effect
 *   UDI_STAT_BUSY              ERST_QUEUE requests already wait
 *   UDI_STAT_TERMINATED        the client was unbound
 */
#ifndef ERST_GIO_H
#define ERST_GIO_H

#define ERST_GIO_VERSION	0x090

#define ERST_QUEUE		8
#define ERST_NO_ID		0xFFFFFFFFUL	/* in both halves */
#define ERST_RECORD_MIN		128		/* a record's header */

/*
 * data_buf, ERST_INFO_SIZE bytes, becomes four little-endian 32-bit numbers:
 * records in the store, the largest record in bytes, and the usual and the
 * longest time for one operation in microseconds, as the device states them.
 */
#define ERST_INFO_SIZE		16
#define ERST_OP_INFO	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ)
/*
 * data_buf, a multiple of 8 bytes, becomes the IDs of the records in the
 * store, from its start. It gets shorter if there are fewer, down to 0. With
 * more than 65535 records in the store it fails with UDI_STAT_HW_PROBLEM.
 */
#define ERST_OP_LIST	((UDI_GIO_OP_CUSTOM + 1) | UDI_GIO_DIR_READ)
/*
 * data_buf, at least ERST_RECORD_MIN bytes, becomes the record and as long
 * as that. ID 0 means the first record.
 */
#define ERST_OP_READ	((UDI_GIO_OP_CUSTOM + 2) | UDI_GIO_DIR_READ)
/* data_buf is one record. It replaces a record with the same ID. */
#define ERST_OP_WRITE	((UDI_GIO_OP_CUSTOM + 3) | UDI_GIO_DIR_WRITE)
/* Remove a record. The device forgets the ID and may keep the data. */
#define ERST_OP_CLEAR	(UDI_GIO_OP_CUSTOM + 4)

#endif
