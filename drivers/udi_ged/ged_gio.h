/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The events and operations of udi_ged for its udi_gio clients. Version 0.9,
 * DRAFT. The child has the attribute gio_type "ged". Boards that can be
 * switched off through the same device have a second child, with gio_type
 * "power" and POWER_GIO_OP_OFF and POWER_GIO_OP_RESET of
 * ../udi_syscon_power/syscon_power_gio.h.
 *
 * Events
 *
 * udi_gio_event_ind has one of GED_GIO_EVENT_* as its event_code, the number
 * of the bit in QEMU's event selector. Numbers up to 15 without a name here are
 * passed on as well. event_params is not used. While the client keeps an event,
 * or one is on its way, more of the same kind are reported as one. What came
 * before the client was bound is reported after bind_ack.
 *
 * Operations
 *
 * They are for memory slots, which only some boards have. tr_params is
 * udi_gio_rw_params_t, as for UDI_GIO_OP_READ. offset_lo is the slot, from 0:
 *
 *   operation            offset_hi       data_buf
 *   GED_GIO_OP_SLOT      0               returns GED_GIO_SLOT_SIZE bytes
 *   GED_GIO_OP_SEEN      GED_GIO_SLOT_*  none: the client has seen that the
 *                                        module was inserted, or that it is
 *                                        to be removed. This clears that flag.
 *   GED_GIO_OP_STATUS    event << 16 | status
 *                                        none: what became of a request, with
 *                                        the numbers of ACPI's _OST
 *   GED_GIO_OP_EJECT     0               none: remove the module now. Its
 *                                        memory is gone at once.
 *
 * After GED_GIO_EVENT_MEMORY, read each slot and look at the flags. SLOT
 * returns six 32-bit little-endian words: the address (low, high), the size in
 * bytes (low, high), the proximity domain and the flags. The device
 * does not say how many slots there are. One that does not exist reads
 * as an empty one, all zeroes, and SEEN and STATUS do nothing to it.
 *
 * A request is answered by udi_gio_xfer_ack, or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_UNDERSTOOD  a parameter or a data_buf that is not allowed
 *   UDI_STAT_NOT_SUPPORTED   another operation, or a board without slots
 *   UDI_STAT_INVALID_STATE   EJECT: the slot is empty
 *   UDI_STAT_HW_PROBLEM      the registers could not be reached, or the module
 *                            is still there after EJECT
 *   UDI_STAT_TERMINATED      the client was unbound
 */
#ifndef GED_GIO_H
#define GED_GIO_H

#define GED_GIO_VERSION		0x090

#define GED_GIO_TYPE		"ged"		/* the gio_type attribute */

/* event codes */
#define GED_GIO_EVENT_MEMORY	0	/* a memory slot changed */
#define GED_GIO_EVENT_POWER	1	/* the power button was pressed */
#define GED_GIO_EVENT_NVDIMM	2	/* an NVDIMM was plugged in */
#define GED_GIO_EVENT_CPU	3	/* a processor was added or is to go */

/* apart from those of POWER_GIO_OP_*, which would do harm on the wrong child */
#define GED_GIO_OP_SLOT		((UDI_GIO_OP_CUSTOM + 32) | UDI_GIO_DIR_READ)
#define GED_GIO_OP_SEEN		(UDI_GIO_OP_CUSTOM + 33)
#define GED_GIO_OP_STATUS	(UDI_GIO_OP_CUSTOM + 34)
#define GED_GIO_OP_EJECT	(UDI_GIO_OP_CUSTOM + 35)

#define GED_GIO_SLOT_SIZE	24

/* flags of a slot */
#define GED_GIO_SLOT_USED	1	/* there is a module */
#define GED_GIO_SLOT_INSERTED	2	/* since the last SEEN */
#define GED_GIO_SLOT_REMOVE	4	/* it is to be removed */

#endif
