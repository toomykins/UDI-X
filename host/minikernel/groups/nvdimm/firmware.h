/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef FIRMWARE_H
#define FIRMWARE_H

#include "mk.h"

#define NVDIMM_ACPI_ID	0x0012		/* of ACPI0012, see udiprops.txt */

/* What publish_nvdimms() found in the ACPI tables */
struct memory {
	mk_u64	base, size;
};
extern mk_u8 *nfit;			/* the table itself */
extern mk_u32 nfit_size;
extern struct memory nvdimm[5];		/* the persistent ranges in it */
extern int nvdimms;

/* Find the NFIT and give the device ACPI0012 its register sets. */
void publish_nvdimms(void);

#endif
