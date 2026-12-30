/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The GIO operations of drivers/udi_pvpanic, for its clients. Version 0.9,
 * DRAFT. The child has the attribute gio_type "pvpanic". bind_ack reports
 * size 0. Both operations are custom, take a data_buf of exactly one byte and
 * ignore tr_params.
 *
 * A request is answered by udi_gio_xfer_ack or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_SUPPORTED   an operation not listed here, or an event that
 *                            this device does not take
 *   UDI_STAT_NOT_UNDERSTOOD  another length than 1, or not exactly one event
 *   UDI_STAT_HW_PROBLEM      the register access failed
 *   UDI_STAT_TERMINATED      the client was unbound
 */
#ifndef PVPANIC_GIO_H
#define PVPANIC_GIO_H

#define PVPANIC_GIO_VERSION	0x090

/* Events, one bit each, with the values of the device's register. */
#define PVPANIC_PANICKED	0x01	/* the guest has crashed */
#define PVPANIC_CRASH_LOADED	0x02	/* it has, and handles that itself */
#define PVPANIC_SHUTDOWN	0x04	/* it shuts down normally */

/* data_buf becomes the set of events that the device takes */
#define PVPANIC_OP_EVENTS	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ)
/*
 * Tell the host about the one event in data_buf. The host may pause, reset or
 * end the machine at this point, so an answer is not certain to arrive.
 */
#define PVPANIC_OP_NOTIFY	((UDI_GIO_OP_CUSTOM + 1) | UDI_GIO_DIR_WRITE)

#endif
