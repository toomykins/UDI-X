/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The GIO operation of drivers/udi_ipmi and drivers/udi_ssif, for their
 * clients. Version 0.9, DRAFT. It is the same for every system interface (KCS,
 * BT, SSIF).
 *
 * IPMI_OP_COMMAND sends one request to the BMC, the board's management
 * controller, and returns its response:
 *
 *   request   NetFn << 2 | LUN, command, data
 *   response  the same two bytes with bit 2 of the first set, completion
 *             code, data
 *
 * On the way in data_buf starts with the request. Its size is the room for the
 * response and may be larger than the request. On the way back it holds the
 * response and nothing else. tr_params is an ipmi_gio_params_t, which has the
 * layout of udi_gio_rw_params_t.
 *
 * The driver does not look at the completion code: udi_gio_xfer_ack means that
 * the BMC has answered. udi_gio_xfer_nak carries
 *   UDI_STAT_NOT_SUPPORTED   another operation
 *   UDI_STAT_NOT_UNDERSTOOD  a request that is too short, too long, larger
 *                            than data_buf, or that has an odd NetFn
 *   UDI_STAT_BUSY            IPMI_QUEUE requests are already waiting
 *   UDI_STAT_TIMEOUT         no response in time. The BMC may have acted on
 *                            the request
 *   UDI_STAT_DATA_OVERRUN    the response did not fit into data_buf or was
 *                            longer than IPMI_MAX_RESPONSE
 *   UDI_STAT_NOT_RESPONDING  udi_ssif: the BMC refused the request several
 *                            times and has not acted on it
 *   UDI_STAT_HW_PROBLEM      the interface broke the protocol, or it has not
 *                            recovered from an earlier failure yet
 *   UDI_STAT_TERMINATED      the client or the driver was unbound
 * The driver never repeats a request that the BMC may have seen. An SSIF can
 * have a lower limit for requests than IPMI_MAX_REQUEST, down to 32 bytes.
 *
 * bind_ack reports size 0.
 *
 * Event IPMI_EVENT_ATTENTION says that the BMC has set SMS_ATN: it holds a
 * message or an event, or a watchdog pre-timeout has passed. The client then
 * sends Get Message Flags and fetches or clears what these name, until none is
 * left. No second event is promised while flags are set.
 *
 * SSIF has no SMS_ATN. There the driver reads the message flags itself, when it
 * has been idle for a second, and the event says that some are set. It does not
 * need the interrupts of the next paragraph and leaves the byte alone.
 *
 * Interrupts depend on bits 0 and 1 of the BMC Global Enables. The driver sets
 * them when it binds and restores the byte when it unbinds. A client that
 * changes the other bits should read the byte first and keep these two.
 */
#ifndef IPMI_GIO_H
#define IPMI_GIO_H

#define IPMI_GIO_VERSION	0x090

#define IPMI_OP_COMMAND	(UDI_GIO_OP_CUSTOM | UDI_GIO_DIR_READ | UDI_GIO_DIR_WRITE)

#define IPMI_EVENT_ATTENTION	1

typedef struct {
	udi_ubit32_t	request_length;
	udi_ubit32_t	timeout_ms;	/* from the start of the transfer.
					 * 0: IPMI_DEFAULT_MS */
} ipmi_gio_params_t;

#define IPMI_QUEUE		8
#define IPMI_MAX_REQUEST	254	/* bytes */
#define IPMI_MAX_RESPONSE	272
#define IPMI_DEFAULT_MS		5000
#define IPMI_MAX_MS		60000	/* longer ones are cut to this */

#endif
