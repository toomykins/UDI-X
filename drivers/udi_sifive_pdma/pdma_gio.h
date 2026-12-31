/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The udi_gio operations of udi_sifive_pdma.
 *
 * The driver has one child for each of its four channels, with the attributes
 * gio_type "pdma" and address_locator "0" to "3". They work at the same time.
 *
 * UDI_GIO_OP_READ and UDI_GIO_OP_WRITE copy between data_buf and the window
 * of memory that is register set 1 of the device, with the usual
 * udi_gio_rw_params_t: offset_lo counts bytes from its start and offset_hi is
 * 0. Any offset and length inside the window will do. Multiples of 64 bytes
 * are the fastest. bind_ack reports the size of the window.
 *
 * The answer is udi_gio_xfer_ack, or udi_gio_xfer_nak with
 *   UDI_STAT_NOT_UNDERSTOOD  not inside the window
 *   UDI_STAT_NOT_SUPPORTED   another operation
 *   UDI_STAT_BUSY            PDMA_GIO_QUEUE requests of this child wait
 *   UDI_STAT_HW_PROBLEM      an error on the bus, or the channel still works
 *                            on something that timed out
 *   UDI_STAT_TIMEOUT         no end within a second
 *   UDI_STAT_NOT_RESPONDING  the registers are gone
 *   UDI_STAT_TERMINATED      the client was unbound
 * After an error an unknown part has been copied.
 */
#ifndef PDMA_GIO_H
#define PDMA_GIO_H

#define PDMA_GIO_TYPE	"pdma"		/* the gio_type attribute */
#define PDMA_GIO_QUEUE	8		/* of each child */

#endif
