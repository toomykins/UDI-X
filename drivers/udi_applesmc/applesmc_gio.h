/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The GIO operations of drivers/udi_applesmc, for its clients. Version 0.9,
 * DRAFT. The child has the attribute gio_type "applesmc". bind_ack reports
 * size 0.
 *
 * The controller (SMC) keeps its values under keys of four characters. A key
 * is passed as a number with the first character in the top byte, as
 * APPLESMC_KEY() makes it. tr_params is an applesmc_gio_params_t, which has
 * the layout of udi_gio_rw_params_t.
 *
 * All operations are custom and only read. data_buf gives the room for the
 * answer and comes back with exactly the bytes that the SMC sent. They are in
 * the SMC's order: numbers have their most significant byte first.
 *
 * A request is answered by udi_gio_xfer_ack or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_SUPPORTED   an operation not listed here, a command that this
 *                            SMC does not have, or a key that cannot be read
 *   UDI_STAT_NOT_UNDERSTOOD  no data_buf, or one of a wrong size
 *   UDI_STAT_RESOURCE_UNAVAIL  there is no such key or index
 *   UDI_STAT_BUSY            APPLESMC_QUEUE requests are already waiting
 *   UDI_STAT_DATA_OVERRUN    the value is longer than data_buf
 *   UDI_STAT_TIMEOUT         the SMC did not go on within half a second
 *   UDI_STAT_NOT_RESPONDING  its registers are gone
 *   UDI_STAT_HW_PROBLEM      another error
 *   UDI_STAT_TERMINATED      the client was unbound
 */
#ifndef APPLESMC_GIO_H
#define APPLESMC_GIO_H

#define APPLESMC_GIO_VERSION	0x090

typedef struct {
	udi_ubit32_t	key;		/* or an index for APPLESMC_OP_INDEX */
	udi_ubit32_t	reserved;	/* 0 */
} applesmc_gio_params_t;

#define APPLESMC_KEY(a, b, c, d) \
	((udi_ubit32_t)(a) << 24 | (udi_ubit32_t)(b) << 16 | \
	 (udi_ubit32_t)(c) << 8 | (udi_ubit32_t)(d))

#define APPLESMC_QUEUE		8
#define APPLESMC_MAX_DATA	32	/* bytes in a value */
#define APPLESMC_INDEX_SIZE	4
#define APPLESMC_INFO_SIZE	6

/* The value of a key. data_buf has 1 to APPLESMC_MAX_DATA bytes. An older SMC
 * may insist on the exact length, see APPLESMC_OP_INFO. */
#define APPLESMC_OP_READ	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ)
/* The key with this index. data_buf has APPLESMC_INDEX_SIZE bytes. */
#define APPLESMC_OP_INDEX	((UDI_GIO_OP_CUSTOM + 1) | UDI_GIO_DIR_READ)
/* A key's length (1 byte), type (4 characters) and flags (1 byte). data_buf
 * has APPLESMC_INFO_SIZE bytes. */
#define APPLESMC_OP_INFO	((UDI_GIO_OP_CUSTOM + 2) | UDI_GIO_DIR_READ)

#endif
