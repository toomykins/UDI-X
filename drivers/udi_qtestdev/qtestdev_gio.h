/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The GIO operations of drivers/udi_qtestdev, for its clients. Version 0.9,
 * DRAFT. The gio_type attribute tells the devices apart. Numbers in data_buf
 * are little-endian. Each data_buf that a custom operation gets is replaced
 * by the answer, of the same length. The custom operations ignore tr_params,
 * which has the udi_gio_rw_params_t layout as for READ and WRITE.
 *
 * A request is answered by udi_gio_xfer_ack or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_SUPPORTED   an operation that this device does not have
 *   UDI_STAT_NOT_UNDERSTOOD  wrong length, range or parameter
 *   UDI_STAT_BUSY            QTD_QUEUE requests are already waiting
 *   UDI_STAT_TIMEOUT         no interrupt arrived within a second
 *   UDI_STAT_HW_PROBLEM      the device described a test that cannot be
 *   UDI_STAT_TERMINATED      the client or the driver was unbound
 */
#ifndef QTESTDEV_GIO_H
#define QTESTDEV_GIO_H

#define QTD_GIO_VERSION	0x090

#define QTD_QUEUE	4
#define QTD_CUSTOM(n)	((UDI_GIO_OP_CUSTOM + (n)) | UDI_GIO_DIR_READ | UDI_GIO_DIR_WRITE)

/* ---- gio_type "pci-testdev" ---------------------------------------------- */

/*
 * Select a test, read its description, write to its address and read how many
 * writes the device has counted. The test stays selected.
 *   in:  0     test: 0 to 2 use the memory BAR, 3 to 5 the I/O BAR
 *        1     QTD_OTHER_VALUE or 0
 *        4..7  writes, up to QTD_MAX_WRITES
 *   out: 0     test, as the device numbers it
 *        1     access width in bytes
 *        4..7  writes counted
 *        8..11 offset of the address in the BAR
 *        12    value that the test expects
 *        16..  name, padded with zeros
 */
#define QTD_OP_RUN	QTD_CUSTOM(0)
#define QTD_RUN_SIZE	48
#define QTD_TESTS	6
#define QTD_OTHER_VALUE	0x01		/* write another value than expected */
#define QTD_MAX_WRITES	100000UL

/* ---- gio_type "pc-testdev" ------------------------------------------------
 *
 * bind_ack reports a device of QTD_MEM_SIZE bytes, its memory. READ and WRITE
 * move data_buf from and to the given offset. */
#define QTD_MEM_SIZE	0x10000UL

/*
 * Write a 32-bit number to the register that two port ranges share.
 *   in:  0..3  the number
 *        4     access width at the first range, 1, 2 or 4, or 0 to write
 *              bytes through the second range
 *   out: 0..3  read from the first range, 32 bits at once
 *        4..7  read from the second range, byte by byte
 */
#define QTD_OP_LATCH	QTD_CUSTOM(1)
#define QTD_LATCH_SIZE	8

/*
 * Put data_buf in a page, have the device flush that page from the
 * hypervisor's page tables and read it back. 1 to QTD_PAGE bytes.
 */
#define QTD_OP_FLUSH	QTD_CUSTOM(2)
#define QTD_PAGE	4096

/* Raise the interrupt line and wait. out: 0..3 interrupts since the bind. */
#define QTD_OP_INTERRUPT QTD_CUSTOM(3)
#define QTD_INTERRUPT_SIZE 4

#endif
