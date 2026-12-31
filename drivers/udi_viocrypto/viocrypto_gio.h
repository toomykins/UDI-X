/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The GIO operations of drivers/udi_viocrypto, for its clients. Version 0.9,
 * DRAFT. The child's gio_type attribute is "crypto".
 *
 * bind_ack reports size 0: the device has no storage. READ and WRITE are
 * refused. All operations are custom and tr_params has the
 * udi_gio_rw_params_t layout. "Session" below means offset_lo, which holds
 * the handle that OPEN returned. offset_hi must be 0. Words in data_buf are
 * 32-bit little-endian.
 *
 * A request is answered by udi_gio_xfer_ack or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_SUPPORTED     another operation, or a cipher, direction or
 *                              key length that the driver or device lacks
 *   UDI_STAT_NOT_UNDERSTOOD    a data_buf of the wrong size, or offset_hi
 *   UDI_STAT_INVALID_STATE     the handle names no open session
 *   UDI_STAT_BUSY              the queue is full, or CLOSE of a session that
 *                              still has requests
 *   UDI_STAT_RESOURCE_UNAVAIL  VIOCRYPTO_SESSIONS are open, or the device
 *                              has no room for another one
 *   UDI_STAT_TIMEOUT           no answer from the device within 5 seconds
 *   UDI_STAT_NOT_RESPONDING    everything the driver could use is held by
 *                              requests that timed out, the device's
 *                              accelerator is not ready, or the device is gone
 *   UDI_STAT_HW_PROBLEM        the device reported an error or broke down
 *   UDI_STAT_TERMINATED        the client was unbound
 * A failed CRYPT leaves data_buf undefined.
 */
#ifndef VIOCRYPTO_GIO_H
#define VIOCRYPTO_GIO_H

#define VIOCRYPTO_GIO_VERSION	0x090

#define VIOCRYPTO_SESSIONS	16	/* open at a time */
#define VIOCRYPTO_ACTIVE	4	/* CRYPT requests in the device ... */
#define VIOCRYPTO_QUEUE		8	/* ... and waiting; also OPEN etc. */
#define VIOCRYPTO_BLOCK		16	/* AES block, and size of the IV */
#define VIOCRYPTO_MAX_DATA	16384	/* data bytes in one CRYPT */

/*
 * INFO: fills in a data_buf of VIOCRYPTO_INFO_SIZE bytes.
 *   word 0  VIOCRYPTO_GIO_VERSION
 *   word 1  ciphers on offer: bit n for VIOCRYPTO_AES_CBC == n and so on
 *   word 2  most data bytes in one CRYPT (at most VIOCRYPTO_MAX_DATA)
 *   word 3  sessions open now
 */
#define VIOCRYPTO_OP_INFO	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ)
#define VIOCRYPTO_INFO_SIZE	16

/*
 * OPEN: a cipher, a direction and a key become a session. data_buf holds two
 * words, cipher and direction, and then the key of 16, 24 or 32 bytes. The
 * answer replaces all of it by one word, the handle. Handles are never 0.
 * Sessions end with CLOSE or when the client unbinds.
 */
#define VIOCRYPTO_OP_OPEN	((UDI_GIO_OP_CUSTOM + 1) | UDI_GIO_DIR_READ | UDI_GIO_DIR_WRITE)
#define VIOCRYPTO_OPEN_KEY	8	/* where the key starts */
#define VIOCRYPTO_AES_CBC	3	/* ciphers: the numbers of VIRTIO 1.2 */
#define VIOCRYPTO_ENCRYPT	1	/* directions */
#define VIOCRYPTO_DECRYPT	2

/* CLOSE: ends the session. No data_buf. */
#define VIOCRYPTO_OP_CLOSE	(UDI_GIO_OP_CUSTOM + 2)

/*
 * CRYPT: runs the session's cipher. data_buf holds the IV and then one or
 * more whole blocks, which the result replaces. The IV stays. There is no
 * padding. The next request of a longer message takes the last block of
 * ciphertext as its IV. Requests can complete out of order.
 */
#define VIOCRYPTO_OP_CRYPT	((UDI_GIO_OP_CUSTOM + 3) | UDI_GIO_DIR_READ | UDI_GIO_DIR_WRITE)

#endif
