/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The Goldfish clock of RV64 virt with udi_goldfish_rtc, on the platform bus. */
#include "group.h"
#include "clock_test.h"

#define NS	1000000000UL

static mk_uptr regs;

/* Two halves. Reading the lower one latches the upper one of the time. */
static mk_u64
seconds(unsigned at)
{
	mk_u32 low = REG32(regs + at);

	return ((mk_u64)REG32(regs + at + 4) << 32 | low) / NS;
}

static mk_u64 now(void) { return seconds(0x00); }
static mk_u64 alarm_at(void) { return seconds(0x08); }
static int enabled(void) { return REG32(regs + 0x10) != 0; }
static void mask(void) { REG32(regs + 0x10) = 0; }

static void
test(void)
{
	static const struct mk_rtc_time last = { 2262, 4, 11, 23, 47, 17, 0 };
	const mk_plat_dev_t *dev = mk_plat_by_compatible("google,goldfish-rtc", 0);
	struct clock_test t = {
		.driver = "udi_goldfish_rtc", .step_ms = 1, .last = &last,
		.now = now, .alarm = alarm_at, .enabled = enabled, .mask = mask
	};

	if (!dev) {
		mk_fail("no google,goldfish-rtc in the device tree");
		return;
	}
	regs = dev->reg[0].base;
	t.line = dev->irq[0];
	clock_test(&t);
}

MK_GROUP = { .name = "goldfish-rtc", .test = test, .compatible = "google,goldfish-rtc" };
