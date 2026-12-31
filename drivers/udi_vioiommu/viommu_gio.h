/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The GIO operations of drivers/udi_vioiommu, for its clients. Version 0.9,
 * DRAFT. The gio_type attribute is "iommu".
 *
 * All operations are custom ones. They ignore tr_params, and data_buf holds
 * the structure given below with little-endian fields. bind_ack reports an
 * unsized device.
 *
 * An endpoint is a device whose DMA the IOMMU translates. Its number is the
 * platform's: for PCI bus << 8 | device << 3 | function. A domain is an
 * address space, with a number that the client chooses. It begins with the
 * first ATTACH and ends with the last DETACH. The driver keeps no list of
 * either. Requests run at the same time, so a client waits for the answer to
 * ATTACH before it sends the first MAP of a new domain.
 *
 * Address ranges include their last byte. Start and end + 1 are multiples of
 * the smallest page size.
 *
 * An operation is answered by udi_gio_xfer_ack or by udi_gio_xfer_nak with
 *   VIOMMU_STAT(n)           the device refused it with virtio status n
 *   UDI_STAT_NOT_SUPPORTED   an operation or a flag that is not listed here,
 *                            or whose feature the device lacks
 *   UDI_STAT_NOT_UNDERSTOOD  the driver refused it: wrong length of data_buf,
 *                            a misaligned or empty range, or one that the
 *                            device cannot translate
 *   UDI_STAT_BUSY            too many of them are running, see below
 *   UDI_STAT_TIMEOUT         no answer within VIOMMU_SECONDS. Later requests,
 *                            other than GEOMETRY and FAULT, get
 *                            UDI_STAT_HW_PROBLEM until the next bind
 *   UDI_STAT_HW_PROBLEM      the device failed, or gave an impossible answer
 *   UDI_STAT_NOT_RESPONDING  it is gone
 *   UDI_STAT_TERMINATED      the client or the driver was unbound. The device
 *                            may have carried out the request
 */
#ifndef VIOMMU_GIO_H
#define VIOMMU_GIO_H

#define VIOMMU_GIO_VERSION	0x090

#define VIOMMU_REQUESTS	8	/* ATTACH, DETACH, MAP and UNMAP together */
#define VIOMMU_SECONDS	5

/* The device's status codes, VIRTIO 1.2 section 5.13.6 */
#define VIOMMU_STAT(n)	(UDI_STAT_META_SPECIFIC | (n))
#define VIOMMU_S_IOERR	1
#define VIOMMU_S_UNSUPP	2
#define VIOMMU_S_DEVERR	3
#define VIOMMU_S_INVAL	4
#define VIOMMU_S_RANGE	5
#define VIOMMU_S_NOENT	6	/* no such endpoint or domain */
#define VIOMMU_S_FAULT	7
#define VIOMMU_S_NOMEM	8

/*
 * What the device can do:
 *    0 le64 page_sizes		a bit for each. The lowest is the granule
 *    8 le64 first address, 16 le64 last address that it translates
 *   24 le32 first domain, 28 le32 last domain
 *   32 le32 VIOMMU_CAN_* flags
 *   36 le32 bypass		1: unattached endpoints reach all memory
 */
#define VIOMMU_OP_GEOMETRY	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ)
#define VIOMMU_GEOMETRY_SIZE	40
#define VIOMMU_CAN_MAP		0x01	/* MAP and UNMAP */
#define VIOMMU_CAN_PROBE	0x02	/* PROBE */
#define VIOMMU_CAN_MMIO		0x04	/* VIOMMU_MAP_MMIO */
#define VIOMMU_CAN_BYPASS	0x08	/* BYPASS and VIOMMU_ATTACH_BYPASS */

/*
 * The address ranges of an endpoint that must not be mapped. One at a time.
 * To the driver:
 *    0 le32 endpoint
 * and back:
 *    0 le32 number of ranges, which may be more than there was room for
 *    4 le32 0
 *    8 the ranges, VIOMMU_RANGE_SIZE bytes each, unused ones are zero:
 *	    0 le32 VIOMMU_RANGE_*, 4 le32 0, 8 le64 start, 16 le64 end
 * data_buf has room for 0 to VIOMMU_MAX_RANGES of them. A client should ask
 * before it attaches the endpoint. The driver does not check MAP against the
 * answer, as it does not know which endpoints a domain will get.
 */
#define VIOMMU_OP_PROBE		((UDI_GIO_OP_CUSTOM + 1) | UDI_GIO_DIR_READ | UDI_GIO_DIR_WRITE)
#define VIOMMU_PROBE_SIZE(n)	(8 + VIOMMU_RANGE_SIZE * (n))
#define VIOMMU_RANGE_SIZE	24
#define VIOMMU_MAX_RANGES	32
#define VIOMMU_RANGE_RESERVED	0
#define VIOMMU_RANGE_MSI	1	/* the doorbell. It works unmapped */

/* 0 le32 domain, 4 le32 endpoint, 8 le32 flags. An endpoint that was attached
 * elsewhere is detached first. */
#define VIOMMU_OP_ATTACH	((UDI_GIO_OP_CUSTOM + 2) | UDI_GIO_DIR_WRITE)
#define VIOMMU_ATTACH_SIZE	12
#define VIOMMU_ATTACH_BYPASS	0x1	/* this domain reaches all memory */

/* 0 le32 domain, 4 le32 endpoint */
#define VIOMMU_OP_DETACH	((UDI_GIO_OP_CUSTOM + 3) | UDI_GIO_DIR_WRITE)
#define VIOMMU_DETACH_SIZE	8

/* 0 le32 domain, 4 le32 flags, 8 le64 start, 16 le64 end, 24 le64 physical */
#define VIOMMU_OP_MAP		((UDI_GIO_OP_CUSTOM + 4) | UDI_GIO_DIR_WRITE)
#define VIOMMU_MAP_SIZE		32
#define VIOMMU_MAP_READ		0x1	/* by the endpoint */
#define VIOMMU_MAP_WRITE	0x2
#define VIOMMU_MAP_MMIO		0x4	/* the physical range is registers */

/* 0 le32 domain, 4 le32 0, 8 le64 start, 16 le64 end. Removes the mappings in
 * the range. It must not contain a part of one. */
#define VIOMMU_OP_UNMAP		((UDI_GIO_OP_CUSTOM + 5) | UDI_GIO_DIR_WRITE)
#define VIOMMU_UNMAP_SIZE	24

/* 0 le32: 1 lets unattached endpoints reach all memory, 0 stops them. The
 * device keeps this over an unbind. One at a time. */
#define VIOMMU_OP_BYPASS	((UDI_GIO_OP_CUSTOM + 6) | UDI_GIO_DIR_WRITE)
#define VIOMMU_BYPASS_SIZE	4

/*
 * The oldest fault that was not read yet. One at a time.
 *    0 le32 VIOMMU_FAULT_* reason
 *    4 le32 flags
 *    8 le32 endpoint
 *   12 le32 faults lost after this one, because VIOMMU_FAULTS were waiting.
 *	     The device drops others without telling
 *   16 le64 address, if there is VIOMMU_FAULT_ADDRESS
 * The event VIOMMU_EVENT_FAULT says that there are new ones. Its handler
 * should read until it gets VIOMMU_FAULT_NONE. The next event comes after
 * udi_gio_event_res.
 */
#define VIOMMU_OP_FAULT		((UDI_GIO_OP_CUSTOM + 7) | UDI_GIO_DIR_READ)
#define VIOMMU_FAULT_SIZE	24
#define VIOMMU_FAULTS		16
#define VIOMMU_FAULT_UNKNOWN	0
#define VIOMMU_FAULT_DOMAIN	1	/* the endpoint has no domain */
#define VIOMMU_FAULT_MAPPING	2	/* not mapped, or not for this access */
#define VIOMMU_FAULT_NONE	0xFFFFFFFFUL
#define VIOMMU_FAULT_READ	0x001	/* flags */
#define VIOMMU_FAULT_WRITE	0x002
#define VIOMMU_FAULT_ADDRESS	0x100

#define VIOMMU_EVENT_FAULT	1

#endif
