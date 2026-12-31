/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * What udi_mcf_sdramc offers. Version 0.9, DRAFT.
 *
 * The child has the attribute gio_type "mcf-sdramc". bind_ack reports the
 * number of chip selects. There is one operation, with udi_gio_rw_params_t as
 * tr_params:
 *
 *   MCF_SDRAMC_GIO_OP_BANK  offset_lo: the chip select. offset_hi: 0.
 *                           data_buf returns two 32-bit little-endian words: the
 *                           address, and n if the bank has 2^n bytes. Both are 0
 *                           if the chip select is off.
 *
 * Other requests are answered with UDI_STAT_NOT_SUPPORTED, a wrong chip select or
 * size of the buffer with UDI_STAT_NOT_UNDERSTOOD, and registers that cannot be
 * reached or make no sense with UDI_STAT_HW_PROBLEM.
 */
#ifndef MCF_SDRAMC_GIO_H
#define MCF_SDRAMC_GIO_H

#define MCF_SDRAMC_GIO_TYPE	"mcf-sdramc"
#define MCF_SDRAMC_GIO_OP_BANK	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ)
#define MCF_SDRAMC_GIO_SIZE	8	/* bytes in data_buf */

#endif
