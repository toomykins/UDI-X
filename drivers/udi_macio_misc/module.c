/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_macio_misc -- UDI driver for two small parts of Apple's mac-io
 * chips: the GPIO cell of KeyLargo (gpio.c) and the NVRAM (nvram.c). An
 * instance is one of them. See PROVENANCE.md. One region, strict C90. The
 * frame is ../common/gio/gio_platform.c.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/gio/gio_platform.h"
#include "macio_misc.h"

const char gio_platform_name[] = "udi_macio_misc";
const gio_platform_kind_t *const gio_platform_kinds[] = {
	&macio_gpio, &macio_nvram, NULL
};

GIO_PLATFORM_DRIVER(macio_misc_t);
