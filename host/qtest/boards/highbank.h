/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Calxeda's ECX-1000 ("Highbank") and ECX-2000 ("Midway"), as in their device
 * trees. They differ in their CPUs, and have the same devices at the same
 * places. Interrupts are the SPIs of the GIC. */
#ifndef QT_HIGHBANK_H
#define QT_HIGHBANK_H
#include "qtest.h"

#define HIGHBANK_SREGS	0xfff3c000
#define HIGHBANK_ETH0	0xfff50000
#define HIGHBANK_ETH1	0xfff51000

static const struct qt_board highbank = {
	.name = "highbank", .qemu = "arm", .machine = "highbank", .ram_base = 0, .ram_size = 128 << 20,
	.intercept = { .path = "/machine/unattached/device[2]/gic" },
};
static const struct qt_board midway = {
	.name = "midway", .qemu = "arm", .machine = "midway", .ram_base = 0, .ram_size = 128 << 20,
	.intercept = { .path = "/machine/unattached/device[1]/gic" },
};
#endif
