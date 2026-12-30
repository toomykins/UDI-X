/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* NVMe-only boot: two read-only namespaces behind one controller. Neither
 * is ever armed for writes. Units are told apart by what is on them. */
#include "mk.h"
#include "mk_udi.h"
#include "smap_disk.h"

int
mk_nvme_tests(unsigned irq)
{
	mk_u64 until = mk_ticks + 15000;
	unsigned u, units, seen = 0;
	int tag;

	do {
		mk_udi_run(10);
		units = smap_units();
		for (u = 0; u < units && smap_ready(u); u++)
			;
	} while ((units < 2 || u < units) && mk_ticks < until);
	mk_udi_run(100);		/* let an unexpected third unit show up */
	mk_udi_report();

	units = smap_units();
	if (units != 2 || !smap_ready(0) || !smap_ready(1)) {
		mk_printf("FAIL: NVMe: %u unit(s), ready %d %d, expected 2 namespaces\n",
			  units, smap_ready(0), smap_ready(1));
		return 1;
	}
	for (u = 0; u < units; u++) {
		tag = mk_nvme_disk(u);
		if (!tag)
			return 1;
		if (seen & (1U << tag)) {
			mk_printf("FAIL: NVMe tag %d found twice\n", tag);
			return 1;
		}
		seen |= 1U << tag;
	}
	if (irq >= 16 || !mk_irq_count((int)irq)) {
		mk_printf("FAIL: no NVMe interrupt on line %u\n", irq);
		return 1;
	}
	mk_printf("PASS: NVMe IRQ %u delivered %lu interrupts\n", irq,
		  mk_irq_count((int)irq));
	mk_printf("MK NVME RESULT: 7 passed, 0 failed\n");
	return 0;
}
