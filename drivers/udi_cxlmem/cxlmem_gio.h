/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The GIO operations of drivers/udi_cxlmem, for its clients. Version 0.9,
 * DRAFT.
 *
 * The driver has two kinds of child. gio_type "cxlmem" is a CXL memory
 * expander (type 3 device), "cxlswitch" the management mailbox of a CXL
 * switch. Section and table numbers below are those of the CXL 3.1
 * specification. All numbers in buffers are little-endian. A device address
 * (DPA) counts from the device's first byte, volatile memory first. A host
 * address (HPA) is where the processor sees that memory.
 *
 * READ and WRITE copy the label storage area of a memory device, whose size
 * bind_ack reports. It is 0 for a switch and for a device without
 * labels.
 *
 * tr_params is a udi_gio_rw_params_t for every operation. Its offset is
 * ignored where the text does not mention it.
 *
 * A request is answered by udi_gio_xfer_ack or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_SUPPORTED   not an operation of this child, or the device
 *                            lacks the command
 *   UDI_STAT_NOT_UNDERSTOOD  wrong length, or arguments that the driver or the
 *                            device refuses
 *   UDI_STAT_INVALID_STATE   see SANITIZE, MAP and UNMAP
 *   UDI_STAT_RESOURCE_UNAVAIL no decoder is free, or no room for more poison
 *   UDI_STAT_BUSY            a background command runs, the device still has a
 *                            command that timed out, or
 *                            GIO_CHILDREN_QUEUE requests wait
 *   UDI_STAT_TIMEOUT         no answer from the device within two seconds
 *   UDI_STAT_NOT_RESPONDING  the registers are gone
 *   UDI_STAT_HW_PROBLEM      any other failure that the device reports, and
 *                            answers that make no sense
 *   UDI_STAT_TERMINATED      the client was unbound
 */
#ifndef CXLMEM_GIO_H
#define CXLMEM_GIO_H

#define CXLMEM_GIO_VERSION	0x090

#define CXLMEM_OP(n)		(UDI_GIO_OP_CUSTOM + (n))

/* ---- both kinds --------------------------------------------------------- */

#define CXLMEM_OP_INFO		(CXLMEM_OP(0) | UDI_GIO_DIR_READ)
#define CXLMEM_INFO_SERIAL	0	/* 64 bits */
#define CXLMEM_INFO_TOTAL	8	/* 64 bits, bytes. 0 for a switch, as are */
#define CXLMEM_INFO_VOLATILE	16	/*   all others but PAYLOAD */
#define CXLMEM_INFO_PERSISTENT	24
#define CXLMEM_INFO_LSA		32	/* 32 bits, bytes */
#define CXLMEM_INFO_PAYLOAD	36	/* 32 bits: of the mailbox, as used */
#define CXLMEM_INFO_STATUS	40	/* 32 bits: memory device status, 8.2.8.5.1 */
#define CXLMEM_INFO_DECODERS	44	/* 32 bits: that the device has */
#define CXLMEM_INFO_COMMITTED	48	/* 32 bits: of them in use */
#define CXLMEM_INFO_FIRMWARE	52	/* 16 characters */
#define CXLMEM_INFO_SIZE	68

/* ---- a switch ----------------------------------------------------------- */

/* The answer to Identify Switch Device, section 7.6.7.1.1 */
#define CXLMEM_OP_SWITCH	(CXLMEM_OP(1) | UDI_GIO_DIR_READ)
#define CXLMEM_SWITCH_SIZE	0x49

/* Table 7-19: the state of the physical port that the offset names */
#define CXLMEM_OP_PORT		(CXLMEM_OP(2) | UDI_GIO_DIR_READ)
#define CXLMEM_PORT_SIZE	16

/* ---- a memory device: events and errors --------------------------------- */

/* The codes of udi_gio_event_ind. The driver looks every second. */
#define CXLMEM_EVENT_LOG	0	/* a log has records: EVENTS */
#define CXLMEM_EVENT_ERROR	1	/* a link or protocol error: ERRORS */
#define CXLMEM_EVENT_BACKGROUND	2	/* a background command ended */

/*
 * The offset is the log: 0 information, 1 warning, 2 failure, 3 fatal. The
 * answer is table 8-53, a header of 32 bytes and as many of the oldest
 * records of 128 bytes as fit into the buffer and into INFO_PAYLOAD bytes, which
 * is also the most that POISON_LIST returns. The records stay in the device until
 * EVENTS_CLEAR, which takes their handles (16 bits each) in the same order.
 */
#define CXLMEM_OP_EVENTS	(CXLMEM_OP(3) | UDI_GIO_DIR_READ)
#define CXLMEM_OP_EVENTS_CLEAR	(CXLMEM_OP(4) | UDI_GIO_DIR_WRITE)
#define CXLMEM_EVENTS_FLAGS	0	/* 8 bits: 1 overflow, 2 more records */
#define CXLMEM_EVENTS_LOST	2	/* 16 bits: records lost by overflow */
#define CXLMEM_EVENTS_COUNT	20	/* 16 bits */
#define CXLMEM_EVENTS_HEADER	32
#define CXLMEM_EVENT_SIZE	128
#define CXLMEM_EVENT_HANDLE	20	/* 16 bits, in a record */

/*
 * Read and clear the RAS registers, section 8.2.4.17. If several uncorrectable
 * errors are pending, only the one that FIRST names is cleared, and another
 * ERRORS returns the next.
 */
#define CXLMEM_OP_ERRORS	(CXLMEM_OP(5) | UDI_GIO_DIR_READ)
#define CXLMEM_ERRORS_FATAL	0	/* 32 bits: uncorrectable error status */
#define CXLMEM_ERRORS_CORRECTED	4	/* 32 bits: correctable error status */
#define CXLMEM_ERRORS_FIRST	8	/* 32 bits: number of the first, or 63 */
#define CXLMEM_ERRORS_LOG	12	/* 64 bytes: the header log of that */
#define CXLMEM_ERRORS_SIZE	76

/* The device's clock, 64 bits, nanoseconds since 1970. 0: never set. The
 * driver does not set it, as UDI has no such clock. */
#define CXLMEM_OP_TIME_GET	(CXLMEM_OP(6) | UDI_GIO_DIR_READ)
#define CXLMEM_OP_TIME_SET	(CXLMEM_OP(7) | UDI_GIO_DIR_WRITE)
#define CXLMEM_TIME_SIZE	8

/* ---- a memory device: its contents -------------------------------------- */

/* For these three the offset is a DPA, a multiple of 64. LIST answers with the
 * list of section 8.2.9.9.4.1 from there to the end of the memory: a header of
 * 32 bytes and records of 16, in no particular order. If they do not all fit,
 * flag 1 is set. INJECT
 * poisons 64 bytes. CLEAR replaces them with its data and takes the poison
 * away. */
#define CXLMEM_OP_POISON_LIST	(CXLMEM_OP(8) | UDI_GIO_DIR_READ)
#define CXLMEM_OP_POISON_INJECT	CXLMEM_OP(9)
#define CXLMEM_OP_POISON_CLEAR	(CXLMEM_OP(10) | UDI_GIO_DIR_WRITE)
#define CXLMEM_POISON_FLAGS	0	/* 8 bits: 1 more, 2 overflow, 4 scanning */
#define CXLMEM_POISON_COUNT	10	/* 16 bits */
#define CXLMEM_POISON_HEADER	32
#define CXLMEM_POISON_SIZE	16	/* 64 bits DPA and type, 32 bits number of
					 * 64-byte units, 32 bits reserved */
#define CXLMEM_LINE		64

/* Erase all memory and labels. UDI_STAT_INVALID_STATE if any of the memory is
 * mapped. An ack says that the device has started. EVENT_BACKGROUND follows. */
#define CXLMEM_OP_SANITIZE	CXLMEM_OP(11)

/* Section 8.2.8.4.7: the background command status register. 16 bits command,
 * 16 bits percentage, 16 bits return code, 16 bits vendor's return code. */
#define CXLMEM_OP_BACKGROUND	(CXLMEM_OP(12) | UDI_GIO_DIR_READ)
#define CXLMEM_BACKGROUND_SIZE	8

/* ---- a memory device: the decoders -------------------------------------- */

/*
 * MAP makes the device answer for a range of host addresses. The caller must
 * have the same range routed to the device by the host bridge and by any
 * switches between, which are not this driver's. Base, size and DPA are
 * multiples of 256 MiB. With interleaving the size is that of all WAYS
 * together (1, 2, 4 or 8), and the device contributes size / WAYS from DPA on.
 * GRANULARITY is 256 to 16384 bytes and ignored for one way.
 *
 * The hardware wants ranges in ascending order: base and DPA must not be below
 * the end of the previous decoder's. One range cannot have both volatile and
 * persistent memory.
 *
 * UNMAP takes back the last MAP. UDI_STAT_INVALID_STATE: there is none. What
 * the firmware has mapped stays. A client that unbinds loses its mappings.
 * MAP too has UDI_STAT_INVALID_STATE if the firmware maps the memory with the
 * range registers of CXL 1.1, which cannot be used together with decoders.
 *
 * DECODER returns the same structure for the decoder that the offset names,
 * with size 0 if it is not in use.
 */
#define CXLMEM_OP_MAP		(CXLMEM_OP(13) | UDI_GIO_DIR_WRITE)
#define CXLMEM_OP_UNMAP		CXLMEM_OP(14)
#define CXLMEM_OP_DECODER	(CXLMEM_OP(15) | UDI_GIO_DIR_READ)
#define CXLMEM_MAP_BASE		0	/* 64 bits */
#define CXLMEM_MAP_BYTES	8	/* 64 bits */
#define CXLMEM_MAP_DPA		16	/* 64 bits */
#define CXLMEM_MAP_WAYS		24	/* 32 bits */
#define CXLMEM_MAP_GRANULARITY	28	/* 32 bits */
#define CXLMEM_MAP_SIZE		32

#endif
