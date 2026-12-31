/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * What udi_pl061 offers beyond the shared GPIO operations of
 * ../common/gpio/gpio_gio.h, which come first. Version 0.9, DRAFT.
 *
 *   operation                offset_lo  offset_hi  data_buf
 *   PL061_GIO_OP_SET_EDGES   pin        edges      none
 *
 * edges is the sum of PL061_GIO_RISING and PL061_GIO_FALLING, or 0 to stop.
 * Each such edge on the pin then causes a udi_gio_event_ind whose event_code
 * is the pin. event_params is not used. While the client keeps an event, or
 * one is on its way, further edges of a pin are reported as one: read the
 * level to learn how it ended. The request drops earlier edges of its pin that
 * were not reported, but the next event may still be from one just before it.
 * All pins are without edges when a client binds.
 *
 * The answers are as for the other operations. UDI_STAT_NOT_SUPPORTED also
 * means that the controller has no interrupt line.
 *
 * On this controller
 * - GPIO_GIO_ALT(0) is the only alternate function, "hardware control".
 * - WRITE changes all its pins in one step. It does nothing to pins that are
 *   not outputs.
 * - an input that becomes an output shows the level that it had before for
 *   the moment between two register writes. The hardware stores no level for
 *   an input.
 * - only the Stellaris variant has pull resistors. The other one answers
 *   SET_PULL with UDI_STAT_NOT_SUPPORTED.
 * - SET_FUNCTION is answered with UDI_STAT_HW_PROBLEM if the controller did
 *   not take the function. Stellaris parts lock the pins of the debug port.
 */
#ifndef PL061_GIO_H
#define PL061_GIO_H

#define PL061_GIO_OP_SET_EDGES	(UDI_GIO_OP_CUSTOM + 32)

#define PL061_GIO_RISING	1
#define PL061_GIO_FALLING	2

#endif
