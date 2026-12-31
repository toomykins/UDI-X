/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The udi_gio operations of udi_bcm2835_dma.
 *
 * The driver has one child for each channel that it uses, with the attributes
 * gio_type "bcm2835_dma" and address_locator, the number of the channel. They
 * work at the same time.
 *
 * UDI_GIO_OP_READ and UDI_GIO_OP_WRITE copy between data_buf and the window of
 * bus addresses that the platform has named, with the usual
 * udi_gio_rw_params_t: offset_lo counts bytes from its start and offset_hi is
 * 0. Offset and length are multiples of 4. bind_ack reports the size of the
 * window.
 *
 * The answer is udi_gio_xfer_ack, or udi_gio_xfer_nak with
 *   UDI_STAT_NOT_UNDERSTOOD  not inside the window, or not a multiple of 4
 *   UDI_STAT_NOT_SUPPORTED   another operation
 *   UDI_STAT_BUSY            DMA_GIO_QUEUE requests of this child wait
 *   UDI_STAT_HW_PROBLEM      an error on the bus, or a channel that could not
 *                            be stopped
 *   UDI_STAT_TIMEOUT         no end within a second. The channel was reset
 *   UDI_STAT_NOT_RESPONDING  the registers are gone
 *   UDI_STAT_TERMINATED      the client was unbound
 * After an error an unknown part has been copied.
 */
#ifndef DMA_GIO_H
#define DMA_GIO_H

#define DMA_GIO_TYPE	"bcm2835_dma"	/* the gio_type attribute */
#define DMA_GIO_QUEUE	8		/* of each child */

#endif
