/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The PC's TPM with FIFO registers, QEMU's tpm-tis. SeaBIOS starts it. */
#include "group.h"
#include "tpm_test.h"

#define BASE	0xFED40000U
#define IRQ	5

static void
test(void)
{
	static const struct tpm_test tis = {
		.driver = "udi_tpm", .base = BASE, .line = IRQ, .firmware = 1
	};

	tpm_test(&tis);
}

/* PNP0C31 */
static const mk_isa_dev_t isa[] = {
	{ .vendor = MK_ISA_VENDOR, .device = 0x0C31,
	  .reg = { { BASE, 0x5000, 1 } }, .irq = { IRQ } },
	{ 0 }
};

MK_GROUP = { .name = "tpm-tis", .test = test, .isa = isa };
