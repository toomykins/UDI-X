/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * What udi_sun4m offers to its udi_gio clients. Version 0.9, DRAFT.
 *
 * Each device has one child. Its attribute gio_type says which operations it
 * has:
 *
 *   device                       gio_type           operations
 *   counters                     "timer"            ../common/timer/timer_gio.h
 *   LEDs and lines (auxio)       "gpio"             ../common/gpio/gpio_gio.h,
 *                                                   see below for the pins
 *   power and reset              "power"            ../udi_syscon_power/
 *                                                   syscon_power_gio.h, OFF and
 *                                                   RESET, and the event below
 *   IOMMU                        "sun4m-iommu"      below
 *   memory controller            "sun4m-eccmemctl"  below
 *   CPU standby (APC)            "sun4m-apc"        below
 *
 * tr_params is udi_gio_rw_params_t, as for UDI_GIO_OP_READ. A part of it that is
 * not mentioned must be 0. Data is in 32-bit little-endian words. Requests run
 * in order, one at a time. They are answered by udi_gio_xfer_ack, or by
 * udi_gio_xfer_nak with
 *   UDI_STAT_NOT_UNDERSTOOD  a parameter or a size of data_buf that is not allowed
 *   UDI_STAT_NOT_SUPPORTED   another operation, or one that the device lacks
 *   UDI_STAT_HW_PROBLEM      the registers could not be reached
 *   UDI_STAT_TERMINATED      the client or the driver was unbound
 *
 * An event is a udi_gio_event_ind without event_params. While the client keeps
 * it, further ones with the same code become one.
 */
#ifndef SUN4M_GIO_H
#define SUN4M_GIO_H

#define SUN4M_GIO_VERSION	0x090

/*
 * IOMMU. It translates the addresses of all DMA on the SBus. The window goes up
 * to the end of the 32-bit bus addresses, in pages of 4 KiB. bind_ack reports
 * its size in bytes. Nothing is mapped when a client binds, and again after it
 * unbinds. The client decides about bus addresses, and stops the DMA to a page
 * before it unmaps it.
 *
 *   operation            offset_lo    offset_hi  data_buf
 *   SUN4M_IOMMU_INFO                             returns 3 words: the first bus
 *                                                address, the size in bytes, and
 *                                                the chip's implementation << 4 |
 *                                                version
 *   SUN4M_IOMMU_MAP      bus address  flags      the physical page number (bits
 *                                                35 to 12 of the address) of each
 *                                                page, 1 to SUN4M_IOMMU_PAGES
 *                                                words
 *   SUN4M_IOMMU_UNMAP    bus address  pages      none
 *   SUN4M_IOMMU_FAULTS                           returns 3 words: the number of
 *                                                faults since the last FAULTS, and
 *                                                the status register (AFSR) and
 *                                                address (AFAR) of the last one
 *
 * MAP takes only pages that are not mapped, and UNMAP only ones that are.
 * Otherwise they change nothing and are not understood. After UDI_STAT_HW_PROBLEM
 * they have changed the table, but the IOMMU may not know. The event
 * SUN4M_IOMMU_EVENT_FAULT says that there are faults to read.
 *
 * QEMU reports here the DMA that it stops, with the bus address of the page. In the
 * hardware these registers seem to be about late writes of the CPU to the SBus: their
 * bits tell of the CPU's mode, and Linux calls the address a physical one. So a client
 * must not rely on a fault for each DMA that is stopped. The device gets an error from
 * the bus as well.
 */
#define SUN4M_IOMMU_TYPE	"sun4m-iommu"
#define SUN4M_IOMMU_INFO	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ)
#define SUN4M_IOMMU_MAP		((UDI_GIO_OP_CUSTOM + 1) | UDI_GIO_DIR_WRITE)
#define SUN4M_IOMMU_UNMAP	(UDI_GIO_OP_CUSTOM + 2)
#define SUN4M_IOMMU_FAULTS	((UDI_GIO_OP_CUSTOM + 3) | UDI_GIO_DIR_READ)
#define SUN4M_IOMMU_PAGES	1024
#define SUN4M_IOMMU_WRITE	0x1	/* flags: devices may write */
#define SUN4M_IOMMU_CACHE	0x2	/* the CPU caches this memory */
#define SUN4M_IOMMU_EVENT_FAULT	1
/* bits of the AFSR */
#define SUN4M_AFSR_ERROR	0x80000000UL
#define SUN4M_AFSR_READ		0x00040000UL	/* it was a read, or else a write */

/*
 * Memory controller of the SPARCstation 10 and 20 and the SPARCserver 600MP. The
 * driver has the controller check memory and counts the errors.
 *
 *   SUN4M_ECC_STATUS	returns 6 words: the controller's implementation << 4 |
 *			version, the number of errors that it corrected, the
 *			number of others, and of the last error the fault status,
 *			the first and the second fault address register. Bits 0-3
 *			of the first are bits 32-35 of the address.
 *
 * The events are SUN4M_ECC_EVENT_CORRECTED and SUN4M_ECC_EVENT_ERROR. Errors that
 * come close together may count as one.
 */
#define SUN4M_ECC_TYPE		"sun4m-eccmemctl"
#define SUN4M_ECC_STATUS	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ)
#define SUN4M_ECC_EVENT_CORRECTED 1
#define SUN4M_ECC_EVENT_ERROR	2

/*
 * SUN4M_APC_STANDBY stops the CPU that writes the register until its next
 * interrupt. That is the CPU on which the driver runs, so this is for a machine
 * with one. The answer comes after the CPU has gone on. No data_buf.
 */
#define SUN4M_APC_TYPE		"sun4m-apc"
#define SUN4M_APC_STANDBY	(UDI_GIO_OP_CUSTOM + 0)

/* The event of "power": the power supply announces that it will fail. */
#define SUN4M_POWER_EVENT_FAILING 1

/*
 * The pins of "gpio" are the bits of the first auxiliary I/O register, and from
 * 16 on the diagnostic LEDs of a SPARCserver 600MP. The others do not exist, nor
 * does any pin change its function or have a resistor.
 */
#define SUN4M_PIN_LED		0	/* the system LED, 1: on */
#define SUN4M_PIN_MONITOR_MOUSE	2	/* what that connector's pins carry */
#define SUN4M_PIN_LINK_TEST	3	/* enables the Ethernet's link test */
#define SUN4M_PIN_DENSITY	5	/* input: a high-density floppy disk */
#define SUN4M_PIN_DIAG_LED(n)	(16 + (n))	/* 0 to 15 */

#endif
