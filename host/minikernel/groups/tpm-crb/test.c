/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The PC's TPM with a command response buffer, QEMU's tpm-crb. */
#include "group.h"
#include "tpm_test.h"

#define BASE	0xFED40000U

static void
test(void)
{
	static const struct tpm_test crb = {
		.driver = "udi_tpm", .base = BASE, .crb = 1, .firmware = 1
	};

	tpm_test(&crb);
}

static const mk_isa_dev_t isa[] = {
	{ .vendor = MK_ISA_VENDOR, .device = 0x0C31, .reg = { { BASE, 0x1000, 1 } } },
	{ 0 }
};

MK_GROUP = { .name = "tpm-crb", .test = test, .isa = isa };
