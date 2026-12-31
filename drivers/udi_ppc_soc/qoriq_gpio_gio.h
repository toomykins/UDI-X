/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * What udi_ppc_soc offers for the pins of a QorIQ beyond the shared GPIO
 * operations of ../common/gpio/gpio_gio.h, which come first. Version 0.9, DRAFT.
 *
 *   operation                   offset_lo  offset_hi  data_buf
 *   QORIQ_GPIO_GIO_OP_SET_EDGES pin        edges      none
 *
 * edges is QORIQ_GPIO_GIO_FALLING, that plus QORIQ_GPIO_GIO_RISING, or 0 to
 * stop. The chip cannot report rising edges alone: UDI_STAT_NOT_SUPPORTED, as
 * without an interrupt. Each such edge on the pin then causes a
 * udi_gio_event_ind whose event_code is the pin. event_params is not used. While
 * the client keeps an event, or one is on its way, further edges of a pin are
 * reported as one: read the level to learn how it ended. The request drops
 * earlier edges of its pin that were not reported, but the next event may still
 * be from one just before it. All pins are without edges when a client binds.
 *
 * The number and meaning are those of the operations of udi_pl061 and
 * udi_imx_gpio, so that all can move to the shared header.
 *
 * On this controller
 * - pin 0 is the highest bit of a register, as in Freescale's manuals.
 * - there is no GPIO_GIO_ALT(n) and no resistor. Both are for other devices.
 * - WRITE changes all its pins in one step. It does nothing to inputs.
 */
#ifndef QORIQ_GPIO_GIO_H
#define QORIQ_GPIO_GIO_H

#define QORIQ_GPIO_GIO_OP_SET_EDGES	(UDI_GIO_OP_CUSTOM + 32)

#define QORIQ_GPIO_GIO_RISING	1
#define QORIQ_GPIO_GIO_FALLING	2

#endif
