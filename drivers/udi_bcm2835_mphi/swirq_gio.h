/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The udi_gio operations of udi_bcm2835_mphi. Version 0.9, DRAFT.
 *
 * An interrupt that software raises. The driver has one child with the
 * attribute gio_type "swirq" and 16 signals. Whoever writes to the register,
 * the client or a processor that does not run UDI, interrupts the driver, and
 * the client gets a udi_gio_event_ind whose event_code is the signal, 0 to 15.
 * bind_ack reports the number of signals.
 *
 * Data is in 32-bit little-endian words. offset_lo and offset_hi of the
 * udi_gio_rw_params_t in tr_params are 0:
 *
 *   operation          data_buf
 *   SWIRQ_GIO_OP_RAISE  1 word: the signals to raise, a bit for each, at least
 *                       one
 *   SWIRQ_GIO_OP_READ   returns 2 words: the signals that have arrived since the
 *                       last READ or the client's bind, and the number of
 *                       interrupts since the driver was bound
 *
 * A signal that is raised again before its interrupt is served, or while the
 * client keeps an event, is reported once. The answer to RAISE may come before
 * or after the events.
 *
 * The request is answered by udi_gio_xfer_ack, or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_UNDERSTOOD  no such signals, or a data_buf of the wrong size
 *   UDI_STAT_NOT_SUPPORTED   another operation
 *   UDI_STAT_HW_PROBLEM      the registers could not be reached
 *   UDI_STAT_BUSY            too many requests are waiting
 *   UDI_STAT_TERMINATED      the client or the driver was unbound
 */
#ifndef SWIRQ_GIO_H
#define SWIRQ_GIO_H

#define SWIRQ_GIO_VERSION	0x090

#define SWIRQ_GIO_TYPE		"swirq"		/* the gio_type attribute */

#define SWIRQ_GIO_OP_RAISE	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_WRITE)
#define SWIRQ_GIO_OP_READ	((UDI_GIO_OP_CUSTOM + 1) | UDI_GIO_DIR_READ)

#define SWIRQ_GIO_SIGNALS	16

/* bytes in data_buf */
#define SWIRQ_GIO_RAISE_SIZE	4
#define SWIRQ_GIO_READ_SIZE	8

#endif
