/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * What udi_aspeed_gpio offers beyond the shared GPIO operations of
 * ../common/gpio/gpio_gio.h, which come first. Version 0.9, DRAFT.
 *
 *   operation                    offset_lo  offset_hi  data_buf
 *   ASPEED_GPIO_GIO_OP_SET_EDGES pin        edges      none
 *
 * edges is the sum of ASPEED_GPIO_GIO_RISING and ASPEED_GPIO_GIO_FALLING, or 0
 * to stop. Each such edge on the pin then causes a udi_gio_event_ind whose
 * event_code is the pin. event_params is not used. While the client keeps an
 * event, or one is on its way, further edges of a pin are reported as one: read
 * the level to learn how it ended. The request drops earlier edges of its pin
 * that were not reported, but the next event may still be from one just before
 * it. All pins are without edges when a client binds.
 *
 * The answers are as for the other operations. UDI_STAT_NOT_SUPPORTED also
 * means that the controller has no interrupt line. The number and meaning are
 * those of udi_pl061's operation for edges, so that all can move to the
 * shared header.
 *
 * An edge that comes while SET_EDGES is under way for its pin may be reported
 * twice.
 *
 * On these controllers
 * - pin 0 is A0, pin 8 is B0, pin 208 is AA0. Bank 0 holds the groups A to D.
 *   The 1.8 V controller of the AST2600 counts from 0 again.
 * - bind_ack reports the pins with the gaps between them. A pin in a gap does
 *   not exist.
 * - some pins are only inputs and some only outputs. The other function, and
 *   edges on a pin that is only an output, are UDI_STAT_NOT_UNDERSTOOD.
 * - there is no GPIO_GIO_ALT(n). The pin multiplexer is in another device, the
 *   system control unit, and so are the pull resistors: SET_PULL is answered
 *   with UDI_STAT_NOT_SUPPORTED. A pin that the multiplexer gives to another
 *   device does not follow the settings here.
 * - WRITE changes all its pins in one step. An input keeps the level for
 *   later, but SET_FUNCTION sets another one before it is used.
 * - groups of eight pins may belong to the host's LPC bus or to a coprocessor.
 *   The hardware then ignores what this driver writes, and the answer is
 *   UDI_STAT_HW_PROBLEM. The driver does not take such pins away.
 */
#ifndef ASPEED_GPIO_GIO_H
#define ASPEED_GPIO_GIO_H

#define ASPEED_GPIO_GIO_OP_SET_EDGES	(UDI_GIO_OP_CUSTOM + 32)

#define ASPEED_GPIO_GIO_RISING	1
#define ASPEED_GPIO_GIO_FALLING	2

#endif
