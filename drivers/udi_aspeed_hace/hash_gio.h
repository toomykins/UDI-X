/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The GIO operations of drivers/udi_aspeed_hace, for its clients. Version 0.9,
 * DRAFT. The child's gio_type attribute is "hash".
 *
 * bind_ack reports the longest message in bytes. All operations are custom
 * and tr_params has the udi_gio_rw_params_t layout. offset_hi must be 0.
 *
 * A request is answered by udi_gio_xfer_ack or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_SUPPORTED   another operation, or an algorithm that this
 *                            engine lacks
 *   UDI_STAT_NOT_UNDERSTOOD  a data_buf of the wrong size, or offset_hi
 *   UDI_STAT_BUSY            the queue is full
 *   UDI_STAT_TIMEOUT         the engine did not finish within half a second
 *   UDI_STAT_NOT_RESPONDING  it is still busy with a request that timed out
 *   UDI_STAT_HW_PROBLEM      it finished without a digest
 *   UDI_STAT_TERMINATED      the client was unbound
 */
#ifndef HASH_GIO_H
#define HASH_GIO_H

#define HASH_GIO_TYPE		"hash"
#define HASH_GIO_VERSION	0x090

#define HASH_GIO_QUEUE		8	/* requests waiting, besides the one served */
#define HASH_GIO_MAX_MESSAGE	65536UL

/* algorithms, and the size of a digest */
#define HASH_GIO_MD5		0	/* 16 */
#define HASH_GIO_SHA1		1	/* 20 */
#define HASH_GIO_SHA224		2	/* 28 */
#define HASH_GIO_SHA256		3	/* 32 */
#define HASH_GIO_SHA384		4	/* 48 */
#define HASH_GIO_SHA512		5	/* 64 */
#define HASH_GIO_ALGORITHMS	6
#define HASH_GIO_MAX_DIGEST	64

/*
 * INFO: fills in a data_buf of HASH_GIO_INFO_SIZE bytes, 32-bit little-endian
 * words.
 *   word 0  HASH_GIO_VERSION
 *   word 1  algorithms on offer: bit n for number n
 *   word 2  the longest message in bytes
 *   word 3  0
 */
#define HASH_GIO_OP_INFO	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ)
#define HASH_GIO_INFO_SIZE	16

/*
 * DIGEST: offset_lo is the algorithm. data_buf holds the whole message, which
 * may be empty, and then as many bytes as the digest has. The digest replaces
 * these. The message stays.
 */
#define HASH_GIO_OP_DIGEST	((UDI_GIO_OP_CUSTOM + 1) | UDI_GIO_DIR_READ | UDI_GIO_DIR_WRITE)

#endif
