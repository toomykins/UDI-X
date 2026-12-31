/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The common SCSI disk client of UDI in a PD: how it waits. */
#include <udi_env.h>
#include "osdep.h"

static void
smap_wait(void)
{
	if (!osdep_poll())
		osdep_idle();
}

#include "smap_disk.c"
