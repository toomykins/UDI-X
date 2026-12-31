/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The unmodified station build. */
#include "radio.c"
#include "boot.c"

const void *pc_where(void *context);
const void *
pc_where(void *context)
{
	(void)context;
	return NULL;		/* the calls say where, not the entry of a table */
}
