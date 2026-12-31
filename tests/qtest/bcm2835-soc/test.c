/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The cases for five blocks of the BCM2835. Each has a file of its own. */
#include "soc.h"
#include "boards/raspi0.h"
#include "boards/raspi2b.h"

static const struct qt_board raspi3b = {
	.name = "raspi3b", .qemu = "aarch64", .machine = "raspi3b",
	.ram_base = 0, .ram_size = 1024 << 20, .dma_offset = 0xc0000000,
};

/* QEMU's own frequencies and the accepted writes, in its log */
#define CLOCKS(case_, board_, function, ...) { .name = case_, .board = &board_, .devices = QT_DEVICES(__VA_ARGS__), \
	.run = function, .args = QT_LIST("-trace", "clock_set", "-trace", "bcm2835_cprman_write*"), \
	.guest_errors = "they are the trace of clocks and writes" }

const struct qt_case qt_cases[] = {
	{ .name = "timer", .board = &raspi2b, .devices = QT_DEVICES(&systimer_new), .run = systimer_run,
	  .intercept = PERIPHERAL("systimer"), .max_step_us = 100 },
	{ .name = "timer-old", .board = &raspi0, .devices = QT_DEVICES(&systimer_old), .run = systimer_run,
	  .intercept = PERIPHERAL("systimer"), .max_step_us = 100 },
	{ .name = "timer-errors", .board = &raspi2b, .devices = QT_DEVICES(&systimer_new), .run = systimer_errors,
	  .intercept = PERIPHERAL("systimer"), .max_step_us = 100 },
	{ .name = "timer-wrap", .board = &raspi2b, .devices = QT_DEVICES(&systimer_new), .run = systimer_wrap,
	  .intercept = PERIPHERAL("systimer"), .max_step_us = 10000000 },
	{ .name = "timer-choice", .board = &raspi2b, .run = systimer_choice, .intercept = PERIPHERAL("systimer"),
	  .devices = QT_DEVICES(&systimer_new, &systimer_short, &systimer_deaf, &systimer_fast) },

	{ .name = "thermal", .board = &raspi2b, .devices = QT_DEVICES(&thermal_2836), .run = thermal_run },
	{ .name = "thermal-2835", .board = &raspi0, .devices = QT_DEVICES(&thermal_2835), .run = thermal_run },
	{ .name = "thermal-2837", .board = &raspi3b, .devices = QT_DEVICES(&thermal_2837), .run = thermal_run },
	{ .name = "thermal-errors", .board = &raspi2b, .devices = QT_DEVICES(&thermal_2836), .run = thermal_errors },
	{ .name = "thermal-choice", .board = &raspi2b, .run = thermal_choice,
	  .devices = QT_DEVICES(&thermal_2836, &thermal_short, &thermal_2711) },

	{ .name = "swirq", .board = &raspi2b, .devices = QT_DEVICES(&mphi_new), .run = mphi_run,
	  .intercept = PERIPHERAL("mphi") },
	{ .name = "swirq-old", .board = &raspi0, .devices = QT_DEVICES(&mphi_old), .run = mphi_run,
	  .intercept = PERIPHERAL("mphi") },
	{ .name = "swirq-errors", .board = &raspi2b, .devices = QT_DEVICES(&mphi_new), .run = mphi_errors,
	  .intercept = PERIPHERAL("mphi") },
	{ .name = "swirq-choice", .board = &raspi2b, .run = mphi_choice, .intercept = PERIPHERAL("mphi"),
	  .devices = QT_DEVICES(&mphi_new, &mphi_short, &mphi_deaf) },

	{ .name = "dma", .board = &raspi2b, .devices = QT_DEVICES(&dma_new), .run = dma_copy, .intercept = PERIPHERAL("dma") },
	{ .name = "dma-old", .board = &raspi0, .devices = QT_DEVICES(&dma_old), .run = dma_copy, .intercept = PERIPHERAL("dma") },
	{ .name = "dma-peripheral", .board = &raspi2b, .devices = QT_DEVICES(&dma_two), .run = dma_peripheral,
	  .intercept = PERIPHERAL("dma") },
	{ .name = "dma-errors", .board = &raspi2b, .devices = QT_DEVICES(&dma_new), .run = dma_errors,
	  .intercept = PERIPHERAL("dma"), .max_step_us = 10000 },
	{ .name = "dma-dead", .board = &raspi2b, .devices = QT_DEVICES(&dma_new), .run = dma_dead,
	  .intercept = PERIPHERAL("dma"), .max_step_us = 10000 },
	{ .name = "dma-choice", .board = &raspi2b, .run = dma_choice, .intercept = PERIPHERAL("dma"),
	  .devices = QT_DEVICES(&dma_none, &dma_short, &dma_deaf, &dma_blind, &dma_odd, &dma_long, &dma_new) },

	CLOCKS("clocks", raspi2b, cprman_rates, &cprman_new),
	CLOCKS("clocks-old", raspi0, cprman_rates, &cprman_old),
	CLOCKS("clocks-control", raspi2b, cprman_control, &cprman_new),
	CLOCKS("clocks-refused", raspi2b, cprman_refused, &cprman_new),
	CLOCKS("clocks-choice", raspi2b, cprman_choice, &cprman_short, &cprman_slow, &cprman_new),
	{0}
};
