/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * What udi_pmbus offers besides ../common/hwmon/hwmon_gio.h, on the same
 * udi_gio child. Version 0.9, DRAFT.
 *
 * PMBus chips have pages, one for each supply, fan or sensor that they look
 * after. A channel is one measurement on one page.
 *
 * tr_params is udi_gio_rw_params_t. offset_hi is 0. Words are 32 bits,
 * little-endian:
 *
 *   operation            offset_lo  data_buf
 *   PMBUS_GIO_OP_PLACE   channel    returns 1 word: the page, and the PMBus
 *                                   command that reads the channel << 8
 *   PMBUS_GIO_OP_STATUS  page       returns 1 word: STATUS_WORD of the PMBus
 *                                   specification. Its bits stay set until
 *                                   the next operation
 *   PMBUS_GIO_OP_CLEAR   page       none. Clears the status, on some chips
 *                                   that of all pages. A fault that persists
 *                                   comes back
 *   PMBUS_GIO_OP_FAN     channel    returns 2 words: PMBUS_FAN_xxx, and the
 *                                   value that goes with it
 *   PMBUS_GIO_OP_SET_FAN channel    2 words, as before
 *
 * The fan operations are for channels with HWMON_FAN. What the firmware had
 * set comes back when the driver is unbound, not when only the client goes.
 *
 * The errors are those of hwmon_gio.h. Operations that change something return
 * UDI_STAT_NOT_SUPPORTED if the board wants the chip left alone, and
 * UDI_STAT_HW_PROBLEM if the chip did not take the value, for example because
 * it is write protected.
 */
#ifndef PMBUS_GIO_H
#define PMBUS_GIO_H

#define PMBUS_GIO_VERSION	0x090

#define PMBUS_GIO_OP_PLACE	((UDI_GIO_OP_CUSTOM + 16) | UDI_GIO_DIR_READ)
#define PMBUS_GIO_OP_STATUS	((UDI_GIO_OP_CUSTOM + 17) | UDI_GIO_DIR_READ)
#define PMBUS_GIO_OP_CLEAR	(UDI_GIO_OP_CUSTOM + 18)
#define PMBUS_GIO_OP_FAN	((UDI_GIO_OP_CUSTOM + 19) | UDI_GIO_DIR_READ)
#define PMBUS_GIO_OP_SET_FAN	((UDI_GIO_OP_CUSTOM + 20) | UDI_GIO_DIR_WRITE)

#define PMBUS_FAN_AUTO		0	/* the chip decides, with the firmware's
					 * table. The value is 0 */
#define PMBUS_FAN_DUTY		1	/* 0 to 10000, in 0.01 % */
#define PMBUS_FAN_SPEED		2	/* revolutions per minute, up to 32767 */

#endif
