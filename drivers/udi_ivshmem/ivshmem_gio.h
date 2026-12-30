/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The GIO operations of drivers/udi_ivshmem, for its clients. Version 0.9,
 * DRAFT.
 *
 * bind_ack reports the size of the shared memory. READ and WRITE copy data_buf
 * from or to the given offset. Peers can see a copy half done, so they need a
 * protocol of their own. For that, each aligned 32-bit word that lies inside
 * the request is read or written with one access, in ascending order.
 * All operations have tr_params with the udi_gio_rw_params_t layout. INFO and
 * RING ignore it.
 *
 * udi_gio_event_ind says that peers have rung this device: event_code is the
 * vector. Rings of one vector can merge into one event, and rings before the
 * client was bound can be lost. So the client looks at the shared memory once
 * after bind_ack and after each event. An event may find nothing new.
 *
 * A request is answered by udi_gio_xfer_ack or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_SUPPORTED   an operation not listed here, or RING on a
 *                            device without a doorbell
 *   UDI_STAT_NOT_UNDERSTOOD  outside the memory, a wrong length or vector
 *   UDI_STAT_BUSY            IVSHMEM_QUEUE requests are already waiting
 *   UDI_STAT_HW_PROBLEM      register access failed
 *   UDI_STAT_TERMINATED      the client was unbound. A WRITE may be half done
 */
#ifndef IVSHMEM_GIO_H
#define IVSHMEM_GIO_H

#define IVSHMEM_GIO_VERSION	0x090

#define IVSHMEM_QUEUE		8

/*
 * Three little-endian 32-bit words:
 *   0  this device's ID, which peers use to ring it. 0 without a doorbell
 *   4  vectors in the MSI-X table, at most 256. 0: no doorbell
 *   8  vectors that can receive. The driver counts those that it could ring
 *      itself. Peers may have more or fewer
 */
#define IVSHMEM_OP_INFO		((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ)
#define IVSHMEM_INFO_SIZE	12

/*
 * One little-endian 32-bit word: IVSHMEM_RING(peer, vector), vector 0 to 255.
 * All earlier WRITEs are visible to the peer before the ring. The device does
 * not tell whether that peer and vector exist: an ack means only that the
 * doorbell register was written.
 */
#define IVSHMEM_OP_RING		((UDI_GIO_OP_CUSTOM + 1) | UDI_GIO_DIR_WRITE)
#define IVSHMEM_RING(peer, vector) ((udi_ubit32_t)(peer) << 16 | (vector))
#define IVSHMEM_VECTORS		256

#endif
