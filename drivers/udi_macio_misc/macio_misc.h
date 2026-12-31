/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

#ifndef MACIO_MISC_H
#define MACIO_MISC_H

extern const gio_platform_kind_t macio_gpio, macio_nvram;

/* The region data */
typedef struct {
	gio_platform_t	p;		/* first */
	udi_ubit8_t	stride;		/* NVRAM: registers from one byte to the next */
	udi_ubit32_t	done, part;	/* bytes of the request, before and in this
					 * transaction */
} macio_misc_t;

#endif
