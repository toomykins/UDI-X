/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The unmodified driver, and which entry of its tables it works on, so that a
 * difference can be shown with the line of that entry. */
#include "ure.c"

const void *pc_where(void *context);
const void *
pc_where(void *context)
{
	un_chip_t *c = &((un_rdata_t *)context)->c;

	return c->ti < 4 && c->tab[c->ti] != NULL ? &c->tab[c->ti][c->ip] : NULL;
}
