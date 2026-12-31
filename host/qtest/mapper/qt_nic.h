/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What mk_nic.h does not offer: the requests of udi_nic other than sending and
 * receiving, for "client netctl", which has all of mk_nic.h as well. Each call
 * runs the main loop until the driver has answered and returns its
 * udi_status_t, or QT_NIC_LATE after a virtual second. */
#ifndef QT_NIC_H
#define QT_NIC_H
#include <udi.h>
#ifndef UDI_NIC_VERSION
#define UDI_NIC_VERSION 0x101
#endif
#include <udi_nic.h>

#define QT_NIC_LATE	0xffffffffu

/* A UDI_NIC_* command with size bytes of data. An answer of up to size bytes
 * replaces them. */
unsigned qt_nic_ctrl(int nic, unsigned command, void *data, unsigned size, unsigned indicator);
unsigned qt_nic_info(int nic, udi_nic_info_cb_t *info, bool reset);
unsigned qt_nic_disable(int nic);
unsigned qt_nic_enable(int nic);

#endif
