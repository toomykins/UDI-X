/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Bit rates of drivers/udi_ctucan, apart so that a test can check them. */
#ifndef CTUCAN_TIMING_H
#define CTUCAN_TIMING_H

#define CTUCAN_CLOCK		100000000UL	/* the PCI card's cores, Hz */
#define CTUCAN_MAX_BITRATE	1000000UL
#define CTUCAN_MAX_DATA_RATE	8000000UL

/* The BTR or BTR_FD word for a bit rate, or 0 if there is no exact one. */
udi_ubit32_t ctucan_btr(udi_ubit32_t bitrate);
udi_ubit32_t ctucan_btr_fd(udi_ubit32_t bitrate);
/* The SSP_CFG field that goes with a BTR_FD word. */
udi_ubit32_t ctucan_ssp(udi_ubit32_t btr_fd);

#endif
