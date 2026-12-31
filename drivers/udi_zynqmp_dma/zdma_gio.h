/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The udi_gio operations of udi_zynqmp_dma. Each channel is a device of its
 * own, with one child whose gio_type attribute is "zdma".
 *
 * The channel reaches one window of memory, register set 1 of the device.
 * udi_gio_rw_params_t says where: offset_lo counts bytes from the start of the
 * window and offset_hi is 0. bind_ack reports the size of the window.
 *
 *   UDI_GIO_OP_READ, UDI_GIO_OP_WRITE
 *	copy between data_buf and the window. Any offset and length will do.
 *   ZDMA_GIO_OP_COPY
 *	copies inside the window, to the offset. data_buf has
 *	ZDMA_GIO_COPY_SIZE bytes: the offset to copy from, and the length, each
 *	32 bits, little-endian. The two ranges must not overlap.
 *   ZDMA_GIO_OP_FILL
 *	fills the window from the offset on. data_buf has ZDMA_GIO_FILL_SIZE
 *	bytes: the length, 32 bits, little-endian, and the 8 bytes to repeat.
 *	The bus address of the start, and the length, are multiples of
 *	ZDMA_GIO_FILL_ALIGN.
 *
 * The answer is udi_gio_xfer_ack, or udi_gio_xfer_nak with
 *   UDI_STAT_NOT_UNDERSTOOD  not inside the window, or against the rules above
 *   UDI_STAT_NOT_SUPPORTED   another operation
 *   UDI_STAT_BUSY            ZDMA_GIO_QUEUE requests wait
 *   UDI_STAT_HW_PROBLEM      an error on the bus, or the channel still works
 *                            on something that timed out
 *   UDI_STAT_TIMEOUT         no end within a second
 *   UDI_STAT_NOT_RESPONDING  the registers are gone
 *   UDI_STAT_TERMINATED      the client was unbound
 * After an error an unknown part has been copied.
 */
#ifndef ZDMA_GIO_H
#define ZDMA_GIO_H

#define ZDMA_GIO_TYPE		"zdma"	/* the gio_type attribute */
#define ZDMA_GIO_QUEUE		8

#define ZDMA_GIO_OP_COPY	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_WRITE)
#define ZDMA_GIO_COPY_SIZE	8
#define ZDMA_GIO_OP_FILL	((UDI_GIO_OP_CUSTOM + 1) | UDI_GIO_DIR_WRITE)
#define ZDMA_GIO_FILL_SIZE	12
#define ZDMA_GIO_FILL_ALIGN	16

#endif
