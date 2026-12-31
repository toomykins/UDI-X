/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's tpm-tis-device on the platform bus of the virt boards. The device
 * tree gives no interrupt for it, and there is no firmware. */
#include "group.h"
#include "tpm_test.h"

static void
test(void)
{
	const mk_plat_dev_t *d = mk_plat_by_compatible("tcg,tpm-tis-mmio", 0);
	struct tpm_test tis = { .driver = "udi_tpm" };

	if (!d) {
		mk_fail("no tcg,tpm-tis-mmio in the device tree");
		return;
	}
	tis.base = d->reg[0].base;
	tpm_test(&tis);
}

MK_GROUP = { .name = "plat-tpm", .test = test, .compatible = "tcg,tpm-tis-mmio" };
