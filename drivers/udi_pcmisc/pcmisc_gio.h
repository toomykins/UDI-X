/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The udi_gio children of drivers/udi_pcmisc, for their clients. Version 0.9,
 * DRAFT. tr_params is always a udi_gio_rw_params_t.
 *
 * gio_type PCMISC_CONSOLE_TYPE: a debug console, write-only.
 *   UDI_GIO_OP_WRITE    the bytes of data_buf, in order. offset is 0. Any
 *                       length. Up to eight requests wait for their turn.
 *
 * gio_type POWER_GIO_TYPE ("power"): the operations and answers of
 * drivers/udi_syscon_power/syscon_power_gio.h. The debug exit device has OFF
 * and FAIL, and system control port A has RESET.
 *   POWER_GIO_OP_OFF    QEMU's exit status is 1. The device cannot say 0.
 *   POWER_GIO_OP_FAIL   the exit status is 2 * code + 1, of which a host
 *                       sees 8 bits. So a code above PCMISC_EXIT_MAX gets
 *                       UDI_STAT_NOT_SUPPORTED.
 *
 * gio_type PCMISC_A20_TYPE: the gate of address line 20 in system control
 * port A.
 *   A20_GIO_OP_ENABLE   let the line through. No data_buf, offset 0.
 *   A20_GIO_OP_STATUS   data_buf: one byte, 1 if this gate lets it through,
 *                       otherwise 0. The keyboard controller has a gate of its
 *                       own, which this one does not show.
 * No operation closes the gate. Every other megabyte would be gone, and with
 * it the code that asked.
 *
 * Other answers for the first and the last: UDI_STAT_NOT_UNDERSTOOD for a bad
 * parameter or data_buf, UDI_STAT_NOT_SUPPORTED for another operation,
 * UDI_STAT_BUSY if too many wait, UDI_STAT_HW_PROBLEM, and
 * UDI_STAT_TERMINATED after an unbind. Part of a write may be out by then.
 */
#ifndef PCMISC_GIO_H
#define PCMISC_GIO_H

#define PCMISC_GIO_VERSION	0x090

#define PCMISC_CONSOLE_TYPE	"debugcon"
#define PCMISC_A20_TYPE		"a20"

#define PCMISC_EXIT_MAX		127

#define A20_GIO_OP_ENABLE	(UDI_GIO_OP_CUSTOM + 0)
#define A20_GIO_OP_STATUS	((UDI_GIO_OP_CUSTOM + 1) | UDI_GIO_DIR_READ)

#endif
