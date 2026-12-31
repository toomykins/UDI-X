/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The GIO operations of drivers/udi_viopmem, for its clients. Version 0.9,
 * DRAFT.
 *
 * The device is a range of persistent memory in the physical address space.
 * A client that can map physical memory gets the range from GEOMETRY, stores
 * to it directly and uses FLUSH to make the stores durable.
 *
 * READ and WRITE copy between data_buf and the range. They exist only in the
 * build with VIOPMEM_WINDOW_REGSET (window.txt), because the driver
 * itself can reach the range only if the host publishes it as a register set.
 * bind_ack then reports the size of the range, and otherwise 0.
 *
 * READ and WRITE have tr_params of udi_gio_rw_params_t. The others ignore
 * tr_params.
 *
 * A request is answered by udi_gio_xfer_ack or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_SUPPORTED   an operation not listed here, or READ or WRITE
 *                            without the register set
 *   UDI_STAT_NOT_UNDERSTOOD  outside the range, or a wrong length
 *   UDI_STAT_BUSY            VIOPMEM_FLUSHES flushes are unanswered already,
 *                            or VIOPMEM_QUEUE copies wait
 *   UDI_STAT_HW_PROBLEM      the device could not flush, or it has failed
 *   UDI_STAT_TIMEOUT         no answer to a flush. The device has failed
 *   UDI_STAT_NOT_RESPONDING  the device was removed during a flush
 *   UDI_STAT_TERMINATED      the client was unbound
 * A device that has failed refuses every FLUSH until the driver is bound
 * again.
 */
#ifndef VIOPMEM_GIO_H
#define VIOPMEM_GIO_H

#define VIOPMEM_GIO_VERSION	0x090

#define VIOPMEM_FLUSHES		8
#define VIOPMEM_QUEUE		8

/* Two little-endian 64-bit numbers: the physical address of the first byte
 * and the size in bytes. */
#define VIOPMEM_OP_GEOMETRY	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ)
#define VIOPMEM_GEOMETRY_SIZE	16

/* No data_buf. An ack says that everything stored before the request was sent,
 * and every WRITE acknowledged before that, is durable. Requests can finish in
 * any order. */
#define VIOPMEM_OP_FLUSH	(UDI_GIO_OP_CUSTOM + 1)

#endif
