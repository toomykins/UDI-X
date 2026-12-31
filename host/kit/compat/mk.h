/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What the minikernel's clients want from their kernel (host/minikernel/mapper/), here
 * from the kit. */
#ifndef KIT_COMPAT_MK_H
#define KIT_COMPAT_MK_H

#include "kit.h"

typedef uint64_t mk_u64;
/* Stage 1 has no clock. Then a request has no limit but the kit's own. */
#define mk_ticks		(kit_has_time() ? osdep_ticks() : 0UL)
#define mk_idle()		kit_wait_idle()
#define mk_ramdisk_boot()	1	/* writes only go to udi_ramdisk's disks */

#endif
