/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * GPIO controllers as udi_gio providers. Version 0.9, DRAFT.
 *
 * Every controller driver offers the same operations, so a client works with
 * all of them. A driver has one child for the whole controller, with the
 * attribute gio_type "gpio". bind_ack reports the number of pins.
 *
 * Pins count from 0 in the order of the controller's manual. For operations
 * on many pins at once they form banks of 32: bit b of bank n is pin
 * 32 * n + b. Data is in 32-bit little-endian words. Levels are those on the
 * pins, 1 for high. tr_params is udi_gio_rw_params_t, as for UDI_GIO_OP_READ,
 * and a part of it that is not mentioned must be 0:
 *
 *   operation                offset_lo  offset_hi  data_buf
 *   GPIO_GIO_OP_LEVELS       bank                  returns 1 word: the levels
 *   GPIO_GIO_OP_WRITE        bank                  2 words: which pins, and
 *                                                  their new levels
 *   GPIO_GIO_OP_FUNCTION     pin                   returns 1 word: what the
 *                                                  pin does
 *   GPIO_GIO_OP_SET_FUNCTION pin        function   none
 *   GPIO_GIO_OP_SET_PULL     pin        resistor   none
 *
 * A pin's function is GPIO_GIO_INPUT, GPIO_GIO_OUTPUT or, on a controller that
 * also connects pins to other devices, GPIO_GIO_ALT(n) with n as in the
 * manual. FUNCTION reports it as SET_FUNCTION takes it. To make a pin an
 * output, add its first level: GPIO_GIO_OUTPUT starts low, and
 * GPIO_GIO_OUTPUT | GPIO_GIO_HIGH high. The pin goes there without the other
 * level in between. FUNCTION does not return GPIO_GIO_HIGH.
 *
 * WRITE changes only the pins whose bit is set in the first word. They change
 * at nearly the same time, but not in one step: those that go low are first.
 * It is meant for outputs. What it does to a pin with another function
 * depends on the controller and does not outlast SET_FUNCTION.
 *
 * LEVELS returns 0 for pins that do not exist.
 *
 * The request is answered by udi_gio_xfer_ack, or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_UNDERSTOOD  no such pin, bank, function or resistor, or a
 *                            data_buf of the wrong size
 *   UDI_STAT_NOT_SUPPORTED   another operation, or one that this controller
 *                            does not have
 *   UDI_STAT_HW_PROBLEM      the registers could not be reached
 *   UDI_STAT_TERMINATED      the client or the driver was unbound
 * Only HW_PROBLEM may leave something changed. Requests run in order.
 *
 * Pins keep their function and level when the client or the driver goes: a
 * power switch or a reset line may hang on them. A client should know the
 * board. Other devices lose their connection when their pins get another
 * function.
 *
 * Version 0.9 has no events for edges yet.
 */
#ifndef GPIO_GIO_H
#define GPIO_GIO_H

#define GPIO_GIO_VERSION	0x090

#define GPIO_GIO_TYPE		"gpio"		/* the gio_type attribute */

#define GPIO_GIO_OP_LEVELS	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ)
#define GPIO_GIO_OP_WRITE	((UDI_GIO_OP_CUSTOM + 1) | UDI_GIO_DIR_WRITE)
#define GPIO_GIO_OP_FUNCTION	((UDI_GIO_OP_CUSTOM + 2) | UDI_GIO_DIR_READ)
#define GPIO_GIO_OP_SET_FUNCTION (UDI_GIO_OP_CUSTOM + 3)
#define GPIO_GIO_OP_SET_PULL	(UDI_GIO_OP_CUSTOM + 4)

/* functions */
#define GPIO_GIO_INPUT		0
#define GPIO_GIO_OUTPUT		1
#define GPIO_GIO_ALT(n)		(2 + (n))
#define GPIO_GIO_HIGH		0x100		/* with GPIO_GIO_OUTPUT */

/* resistors */
#define GPIO_GIO_PULL_NONE	0
#define GPIO_GIO_PULL_UP	1
#define GPIO_GIO_PULL_DOWN	2

#endif
