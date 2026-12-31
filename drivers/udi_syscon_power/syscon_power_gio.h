/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The operations of udi_syscon_power for its udi_gio clients. Version 0.9,
 * DRAFT. The child has the attribute gio_type "power". No operation has a
 * data_buf. tr_params is udi_gio_rw_params_t, as for UDI_GIO_OP_READ, and
 * offset_hi is always 0.
 *
 *   operation              offset_lo
 *   POWER_GIO_OP_OFF       0           switch the machine off
 *   POWER_GIO_OP_RESET     0           reset it
 *   POWER_GIO_OP_FAIL      code        switch it off and tell the emulator that
 *                                      the software failed. The code, 0 to
 *                                      65535, is for its exit status.
 *
 * The machine stops at once, so there is no answer that means success: write
 * back caches, stop DMA and tell the user before. The request is only ever
 * answered by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_UNDERSTOOD  a parameter or a data_buf that is not allowed
 *   UDI_STAT_NOT_SUPPORTED   another operation, or one that this device does
 *                            not have. virt-ctrl takes no code but 0,
 *                            "sifive,test0" has no reset, and
 *                            "fsl,mpc8544-guts" has nothing else.
 *   UDI_STAT_BUSY            an earlier request is not over yet
 *   UDI_STAT_NOT_RESPONDING  the machine still runs after a second
 *   UDI_STAT_HW_PROBLEM      the register could not be reached
 *   UDI_STAT_TERMINATED      the client was unbound in this second. The machine
 *                            may still stop.
 */
#ifndef SYSCON_POWER_GIO_H
#define SYSCON_POWER_GIO_H

#define POWER_GIO_VERSION	0x090

#define POWER_GIO_TYPE		"power"		/* the gio_type attribute */

#define POWER_GIO_OP_OFF	(UDI_GIO_OP_CUSTOM + 0)
#define POWER_GIO_OP_RESET	(UDI_GIO_OP_CUSTOM + 1)
#define POWER_GIO_OP_FAIL	(UDI_GIO_OP_CUSTOM + 2)

#endif
