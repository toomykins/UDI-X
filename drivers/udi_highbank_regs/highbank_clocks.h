/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The clocks of udi_highbank_regs for its udi_x_clk consumers. Version 0.9,
 * DRAFT. The device trees of these chips give each clock a node of its own
 * instead of a number, so the numbers are ours. A grant has one cell, the number.
 */
#ifndef HIGHBANK_CLOCKS_H
#define HIGHBANK_CLOCKS_H

#define HB_CLK_DDRPLL		0	/* memory: rate only */
#define HB_CLK_A9PLL		1	/* the CPUs: rate only */
#define HB_CLK_A9PERIPH		2	/* their timers: rate only */
#define HB_CLK_A9BUS		3	/* their AXI bus: rate only */
#define HB_CLK_EMMCPLL		4	/* source of the next one: all operations */
#define HB_CLK_EMMC		5	/* the SD/MMC controller: all operations */
#define HB_NCLKS		6

#endif
