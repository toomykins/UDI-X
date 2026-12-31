/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The external interrupt lines of an STM32 as a udi_gio provider. Version 0.9,
 * DRAFT.
 *
 * Line N, from 0 to 15, watches pin N of one of the GPIO ports: PA3, PB3 or
 * PC3 can be on line 3, but not two of them. SYSCFG holds the choice, EXTI
 * watches the lines. The driver has one child with the attribute gio_type
 * "stm32-exti". bind_ack reports the number of lines, 16. tr_params is
 * udi_gio_rw_params_t, as for UDI_GIO_OP_READ:
 *
 *   operation              offset_lo  offset_hi  data_buf
 *   EXTI_GIO_OP_PORT       line       0          returns the port as a 32-bit
 *                                                little-endian word
 *   EXTI_GIO_OP_SET_PORT   line       port       none
 *   EXTI_GIO_OP_SET_EDGES  line       edges      none
 *
 * Ports count from 0 for A to 8 for I. The pin itself has to be an input, which
 * is up to the driver of the GPIO ports.
 *
 * edges is the sum of EXTI_GIO_RISING and EXTI_GIO_FALLING, or 0 to stop. Each
 * such edge then causes a udi_gio_event_ind whose event_code is the line.
 * event_params is not used. While the client keeps an event, or one is on
 * its way, further edges of a line are reported as one: read the level to learn
 * how it ended. The request drops earlier edges of its line that were not
 * reported, but the next event may still be from one just before it. Choose
 * the port first, as a change can look like an edge.
 *
 * No line has edges when a client binds, or after it has unbound. The ports
 * stay as they are.
 *
 * The request is answered by udi_gio_xfer_ack, or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_UNDERSTOOD  no such line, port or edges, or a data_buf of the
 *                            wrong size
 *   UDI_STAT_NOT_SUPPORTED   another operation, no SYSCFG for the first two, or
 *                            no EXTI or no interrupt for the line for the last
 *   UDI_STAT_HW_PROBLEM      the registers did not take the value
 *   UDI_STAT_BUSY            too many requests are waiting
 *   UDI_STAT_TERMINATED      the client or the driver was unbound
 */
#ifndef EXTI_GIO_H
#define EXTI_GIO_H

#define EXTI_GIO_TYPE		"stm32-exti"	/* the gio_type attribute */

#define EXTI_GIO_OP_PORT	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ)
#define EXTI_GIO_OP_SET_PORT	(UDI_GIO_OP_CUSTOM + 1)
#define EXTI_GIO_OP_SET_EDGES	(UDI_GIO_OP_CUSTOM + 2)

#define EXTI_GIO_RISING		1
#define EXTI_GIO_FALLING	2

#define EXTI_GIO_LINES		16
#define EXTI_GIO_PORTS		9

#endif
