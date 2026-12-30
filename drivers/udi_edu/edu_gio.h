/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The GIO operations of drivers/udi_edu, for its clients. Version 0.9, DRAFT.
 *
 * bind_ack reports a device of EDU_MEM_SIZE bytes, the buffer inside the
 * device. READ and WRITE move data_buf by DMA at the given offset. The two
 * custom operations replace the 32-bit little-endian word in data_buf by the
 * device's answer. They ignore tr_params, which has the udi_gio_rw_params_t
 * layout as for READ and WRITE.
 *
 * A request is answered by udi_gio_xfer_ack or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_SUPPORTED   an operation not listed here
 *   UDI_STAT_NOT_UNDERSTOOD  outside the buffer, or no 4-byte data_buf
 *   UDI_STAT_BUSY            EDU_QUEUE requests are already waiting
 *   UDI_STAT_TIMEOUT         the device did not finish within a second
 *   UDI_STAT_HW_PROBLEM      it is still busy with a request that timed out
 *   UDI_STAT_TERMINATED      the client or the driver was unbound
 */
#ifndef EDU_GIO_H
#define EDU_GIO_H

#define EDU_GIO_VERSION	0x090

#define EDU_MEM_SIZE	4096
#define EDU_QUEUE	8

/* n becomes n! modulo 2^32, computed by the device */
#define EDU_OP_FACTORIAL ((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ | UDI_GIO_DIR_WRITE)
/* x becomes ~x: the device's liveness check */
#define EDU_OP_INVERT	((UDI_GIO_OP_CUSTOM + 1) | UDI_GIO_DIR_READ | UDI_GIO_DIR_WRITE)

#endif
