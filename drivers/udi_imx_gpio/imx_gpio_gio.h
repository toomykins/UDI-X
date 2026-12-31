/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * What udi_imx_gpio offers beyond the shared GPIO operations of
 * ../common/gpio/gpio_gio.h, which come first. Version 0.9, DRAFT.
 *
 *   operation                 offset_lo  offset_hi  data_buf
 *   IMX_GPIO_GIO_OP_SET_EDGES pin        edges      none
 *
 * edges is the sum of IMX_GPIO_GIO_RISING and IMX_GPIO_GIO_FALLING, or 0 to
 * stop. Each such edge on the pin then causes a udi_gio_event_ind whose
 * event_code is the pin. event_params is not used. While the client keeps an
 * event, or one is on its way, further edges of a pin are reported as one: read
 * the level to learn how it ended. The request drops earlier edges of its pin
 * that were not reported, but the next event may still be from one just before
 * it. All pins are without edges when a client binds.
 *
 * The answers are as for the other operations. UDI_STAT_NOT_SUPPORTED also
 * means that the controller has no interrupt line. The number and meaning are
 * those of udi_pl061's operation for edges, so that both can move to the
 * shared header.
 *
 * On this controller
 * - there is no GPIO_GIO_ALT(n). The pin multiplexer is another device (IOMUXC),
 *   and so are the pull resistors: SET_PULL is answered with
 *   UDI_STAT_NOT_SUPPORTED. A pin that the multiplexer gives to another device
 *   does not follow the settings here.
 * - WRITE changes all its pins in one step. It does nothing to inputs.
 * - LEVELS returns for an output what it was told to be, not what is on it.
 */
#ifndef IMX_GPIO_GIO_H
#define IMX_GPIO_GIO_H

#define IMX_GPIO_GIO_OP_SET_EDGES	(UDI_GIO_OP_CUSTOM + 32)

#define IMX_GPIO_GIO_RISING	1
#define IMX_GPIO_GIO_FALLING	2

#endif
