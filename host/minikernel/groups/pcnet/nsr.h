/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What the shared network client (mk_nic.h) does not offer to a test. Each
 * call waits for the driver's answer. All return a udi_status_t, or NSR_LATE. */
#ifndef NSR_H
#define NSR_H

#define NSR_LATE	0xFFFFFFFFU	/* no answer */

/* A control request with len bytes of data. An answer of up to len bytes
 * replaces them. */
unsigned nsr_ctrl(int nic, unsigned command, void *data, unsigned len, unsigned indicator);
unsigned nsr_info(int nic, udi_nic_info_cb_t *info, int reset);
unsigned nsr_disable(int nic);
unsigned nsr_enable(int nic);

/* Unload a driver, which unbinds its devices, and load it again. A device that
 * refuses to bind makes that fail. */
void nsr_unload(const char *driver);
unsigned nsr_load(const char *driver);

#endif
