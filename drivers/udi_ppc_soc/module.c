/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_ppc_soc -- UDI driver for small devices of embedded PowerPC
 * chips and their boards:
 *   gpio.c	the pins of Freescale's QorIQ
 *   iic.c	the I2C controller of the PowerPC 4xx
 *   gpt.c	the general-purpose timers of the PowerPC 405EP
 *   fpga.c	the board registers of the 405EP evaluation board
 * An instance is one of them. See PROVENANCE.md. One region, strict C90. The
 * frame is ../common/gio/gio_platform.c.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/gio/gio_platform.h"
#include "ppc_soc.h"

const char gio_platform_name[] = "udi_ppc_soc";
const gio_platform_kind_t *const gio_platform_kinds[] = {
	&qoriq_gpio, &ppc4xx_iic, &ppc405_gpt, &bubinga_fpga, NULL
};

GIO_PLATFORM_DRIVER(ppc_soc_t);
