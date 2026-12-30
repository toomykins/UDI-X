/* SPDX-License-Identifier: BSD-2-Clause */
#include "mk.h"
#include "mk_udi.h"

static void
smap_wait(void)
{
	(void)mk_udi_poll();
	mk_idle();
}

#include "smap_disk.c"
