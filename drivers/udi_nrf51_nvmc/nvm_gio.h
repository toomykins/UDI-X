/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The nRF51's non-volatile memory as a udi_gio provider. Version 0.9, DRAFT.
 * The gio_type attribute is NVM_GIO_TYPE. bind_ack reports the size of the code
 * flash in bytes. tr_params is udi_gio_rw_params_t:
 *
 *   operation          offset_lo        offset_hi  data_buf
 *   UDI_GIO_OP_READ    where to begin   area       filled
 *   UDI_GIO_OP_WRITE   where to begin   area       the data
 *   NVM_GIO_OP_ERASE   where the first  area       none
 *                      page begins
 *
 * Offsets are in bytes from the start of the area. Offsets and sizes of data
 * are multiples of 4, and no access goes beyond the area:
 *
 *   NVM_GIO_CODE       the code flash. Pages of NVM_GIO_PAGE bytes
 *   NVM_GIO_UICR       the user's configuration, 256 bytes. WRITE only takes the
 *                      part for the customer, from NVM_GIO_CUSTOMER on. What
 *                      is in front of that can lock the chip or keep it from
 *                      starting
 *   NVM_GIO_FICR       the factory's, 256 bytes. READ only
 *
 * WRITE can only turn ones into zeroes. It first looks at all of the area it is
 * to write, and changes nothing if a zero would have to become a one. Words that
 * hold the data already are not written. All others are compared afterwards.
 *
 * ERASE turns one page of the code flash into ones. The UICR can only be erased
 * together with everything else, which is not offered.
 *
 * On the real chip a word takes 46 us and an erase 22 ms. Whoever reads the flash
 * then has to wait, and the CPU normally runs from this very flash. A client
 * must know which pages are not in use.
 *
 * The request is answered by udi_gio_xfer_ack, or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_UNDERSTOOD  no such area, or an offset or size that is wrong
 *   UDI_STAT_NOT_SUPPORTED   another operation, or one that the area does not take
 *   UDI_STAT_DATA_ERROR      WRITE: the area is not erased. Nothing was changed
 *   UDI_STAT_HW_PROBLEM      the registers do not answer, or the memory does not
 *                            hold what was written. It may be protected
 *   UDI_STAT_TIMEOUT         the controller stays busy
 *   UDI_STAT_BUSY            eight requests are waiting already
 *   UDI_STAT_TERMINATED      the client or the driver was unbound. A WRITE may
 *                            have written the first part
 * Requests run one at a time, in order.
 */
#ifndef NVM_GIO_H
#define NVM_GIO_H

#define NVM_GIO_VERSION		0x090

#define NVM_GIO_TYPE		"nrf51_nvm"

#define NVM_GIO_OP_ERASE	(UDI_GIO_OP_CUSTOM + 0)

/* areas */
#define NVM_GIO_CODE		0
#define NVM_GIO_UICR		1
#define NVM_GIO_FICR		2

#define NVM_GIO_PAGE		1024
#define NVM_GIO_CUSTOMER	0x80

#endif
