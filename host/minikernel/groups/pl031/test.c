/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The PL031 clock of AArch64 virt with udi_pl031, on the platform bus. */
#include "group.h"
#include "clock_test.h"

static mk_uptr regs;

#define DR	REG32(regs + 0x00)
#define MR	REG32(regs + 0x04)
#define IMSC	REG32(regs + 0x10)

static mk_u64 now(void) { return DR; }
static mk_u64 alarm_at(void) { return MR; }
static int enabled(void) { return IMSC != 0; }
static void mask(void) { IMSC = 0; }

static void
test(void)
{
	static const struct mk_rtc_time last = { 2106, 2, 7, 6, 28, 16, 0 };
	const mk_plat_dev_t *dev = mk_plat_by_compatible("arm,pl031", 0);
	struct clock_test t = {
		.driver = "udi_pl031", .step_ms = 1000, .last = &last,
		.now = now, .alarm = alarm_at, .enabled = enabled, .mask = mask
	};

	if (!dev) {
		mk_fail("no arm,pl031 in the device tree");
		return;
	}
	regs = dev->reg[0].base;
	t.line = dev->irq[0];
	clock_test(&t);
}

MK_GROUP = { .name = "pl031", .test = test, .compatible = "arm,pl031" };
