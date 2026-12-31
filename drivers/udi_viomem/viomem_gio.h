/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The GIO operations of drivers/udi_viomem, for its clients. Version 0.9,
 * DRAFT.
 *
 * The child's gio_type attribute is "memory". The device has a range of
 * physical memory, divided into blocks of equal size. A block that is plugged
 * is ordinary RAM. The host asks for a certain number of plugged blocks, and
 * the client decides which ones: only the system knows what it can use, and
 * what is in use. The driver never plugs or unplugs a block by itself. Blocks
 * stay plugged, with their contents, when the client or the driver is unbound,
 * so a new client has to look at VIOMEM_STATE_PLUGGED first.
 *
 * Rules for the client (VIRTIO 1.2 section 5.15.6.1):
 *   - Do not touch a block that is not plugged. Without
 *     VIOMEM_F_INACCESSIBLE the CPU may read it, but not a device by DMA.
 *   - The contents of a block are undefined after PLUG and lost after UNPLUG.
 *   - Stop using a block before UNPLUG.
 *
 * Block n is at VIOMEM_STATE_ADDR + n * VIOMEM_STATE_BLOCK. All numbers are
 * little-endian. tr_params has the udi_gio_rw_params_t layout and only READ
 * looks at it.
 *
 * UDI_GIO_OP_READ returns bytes of the state, which is VIOMEM_STATE_SIZE long,
 * as bind_ack reports. The numbers that can change are read from the device
 * each time.
 *
 * VIOMEM_OP_PLUG and VIOMEM_OP_UNPLUG take the number of the first block and
 * the number of blocks, 1 to VIOMEM_BLOCKS_MAX, as two 32-bit words. Either
 * all of them change or none.
 *
 * VIOMEM_OP_UNPLUG_ALL has no buffer. The device may also shrink the usable
 * part of the range, which happens at no other time.
 *
 * VIOMEM_OP_QUERY takes the same two words as PLUG and replaces the first one
 * by VIOMEM_PLUGGED, VIOMEM_UNPLUGGED or VIOMEM_MIXED.
 *
 * udi_gio_event_ind with VIOMEM_EV_REQUESTED in event_code says that the host
 * asks for another number of blocks. Several changes may arrive as one event.
 * Changes before the bind are not reported.
 *
 * Requests are executed in order. One is answered by udi_gio_xfer_ack or by
 * udi_gio_xfer_nak with
 *   UDI_STAT_NOT_SUPPORTED   an operation not listed here
 *   UDI_STAT_NOT_UNDERSTOOD  a wrong length, no blocks, too many, or blocks
 *                            outside the range
 *   UDI_STAT_INVALID_STATE   a block is not in the usable part, is plugged
 *                            already, or is not plugged and cannot be unplugged
 *   UDI_STAT_RESOURCE_UNAVAIL  PLUG: more than the host has asked for
 *   UDI_STAT_BUSY            the device cannot do it now, for instance during
 *                            a migration, or VIOMEM_QUEUE requests are already
 *                            waiting. Try again later
 *   UDI_STAT_TIMEOUT         no answer from the device for VIOMEM_TIMEOUT
 *                            seconds. The blocks may have changed. QUERY tells
 *   UDI_STAT_HW_PROBLEM      the device has failed, or still owes the answer
 *                            to a request that timed out
 *   UDI_STAT_NOT_RESPONDING  the device is gone
 *   UDI_STAT_TERMINATED      the client or the driver was unbound. The blocks
 *                            may have changed
 */
#ifndef VIOMEM_GIO_H
#define VIOMEM_GIO_H

#define VIOMEM_GIO_VERSION	0x090

#define VIOMEM_QUEUE		8
#define VIOMEM_TIMEOUT		30
#define VIOMEM_BLOCKS_MAX	0xFFFFUL

/* the state */
#define VIOMEM_STATE_ADDR	0	/* 64 bits: where block 0 is */
#define VIOMEM_STATE_BLOCK	8	/* 64 bits: bytes, a power of two */
/* 32-bit numbers of blocks */
#define VIOMEM_STATE_RANGE	16	/* in the whole range */
#define VIOMEM_STATE_USABLE	20	/* only the first ones can be plugged */
#define VIOMEM_STATE_PLUGGED	24
#define VIOMEM_STATE_REQUESTED	28	/* what the host asks for */
/* 32 bits */
#define VIOMEM_STATE_FLAGS	32
#define  VIOMEM_F_NODE		0x1	/* VIOMEM_STATE_NODE is valid */
#define  VIOMEM_F_INACCESSIBLE	0x2	/* do not even read unplugged blocks */
#define VIOMEM_STATE_NODE	36	/* ACPI proximity domain */
#define VIOMEM_STATE_SIZE	40

#define VIOMEM_OP_PLUG		((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_WRITE)
#define VIOMEM_OP_UNPLUG	((UDI_GIO_OP_CUSTOM + 1) | UDI_GIO_DIR_WRITE)
#define VIOMEM_OP_UNPLUG_ALL	(UDI_GIO_OP_CUSTOM + 2)
#define VIOMEM_OP_QUERY \
	((UDI_GIO_OP_CUSTOM + 3) | UDI_GIO_DIR_READ | UDI_GIO_DIR_WRITE)

#define VIOMEM_PLUGGED		0	/* all of them */
#define VIOMEM_UNPLUGGED	1	/* none */
#define VIOMEM_MIXED		2

#define VIOMEM_EV_REQUESTED	0x1

#endif
