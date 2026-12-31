/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* netmap_mk.c includes "netmap.c" and finds this one. It is the shared mapper,
 * but acknowledged control requests go to netctl.c. */
#define osnsr_ctrl_ack	netctl_ack
#include "../../../../udiref-2001-09-30/mapper/common/net/netmap.c"
#undef osnsr_ctrl_ack
