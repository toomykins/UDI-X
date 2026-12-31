/*
 * drivers/udi_sun8i_ccu/a10ccu_tables.h -- Allwinner A10 clock-gate,
 * module-clock and soft-reset tables for the UDI h3ccu provider.
 *
 * The tables (register, bit and parent of each clock; register and bit
 * of each reset) are ported from NetBSD's
 * sys/arch/arm/sunxi/sun4i_a10_ccu.c v1.16 (2021/01/27) and reformatted
 * into this driver's flat entries.  They were checked against chapter 6
 * of the A10 User Manual V1.50; the bits that it calls unused (the A20's)
 * and the SDRAM's gate, which must stay on, are left out, and PATA's gate
 * was added.  Clock and reset numbers are the device-tree ABI of
 * include/dt-bindings/{clock,reset}/sun4i-a10-ccu.h (numbers only).
 *
 * SPDX-License-Identifier: BSD-3-Clause AND BSD-2-Clause
 * The additions are Copyright (c) 2026 the UDI-X port authors
 * (BSD-3-Clause).  NetBSD's copyright and licence follow.
 *
 * Copyright (c) 2017 Jared McNeill <jmcneill@invisible.ca>
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 * OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 * IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */
#ifndef A10CCU_TABLES_H
#define A10CCU_TABLES_H

static const udi_ubit16_t a10_regs[S_N] = {
	R(0x000), R(0x028), 0, 0,		/* PLL1, PLL6 */
	R(0x054), R(0x058), 0,			/* CPU_AHB_APB0, APB1 */
	R(0x060), R(0x064), R(0x068), R(0x06c), 0,
	R(0x088), R(0x08c), R(0x090), R(0x0cc),
	0, 0, 0, 0, 0,				/* no reset registers */
	R(0x020), R(0x094),			/* PLL5, SD3 */
	R(0x104), R(0x108), R(0x10c), R(0x110), R(0x114),
	R(0x118), R(0x11c), R(0x14c)
};

#define A10_CLK_HOSC		1
#define A10_CLK_PLL_CORE	2
#define A10_CLK_PLL_DDR		12
#define A10_CLK_PLL_DDR_OTHER	13
#define A10_CLK_PLL_PERIPH_BASE	14
#define A10_CLK_PLL_PERIPH	15
#define A10_CLK_CPU		20
#define A10_CLK_AXI		21
#define A10_CLK_AHB		23
#define A10_CLK_APB0		24
#define A10_CLK_APB1		25
#define A10_CLK_NUMBER		166

#define G(id, reg, bit, parent)	{ id, K_GATE, reg, bit, parent }

static const h3_clk_t a10_clks[] = {
	{ A10_CLK_HOSC, K_HOSC, 0, 0, 0 },
	{ H3_CLK_LOSC, K_LOSC, 0, 0, 0 },
	/* hosc*N*K, with N = 0 for no output; the last field: what divides it */
	{ A10_CLK_PLL_CORE, K_A10_PLL, S_PLL_CPUX, 31,
	  A10_DIV_M | A10_DIV_P | A10_NO_BYPASS },
	{ A10_CLK_PLL_DDR, K_A10_PLL, S_PLL_DDR, 31, A10_DIV_M },
	{ A10_CLK_PLL_DDR_OTHER, K_A10_PLL, S_PLL_DDR, 31, A10_DIV_P },
	{ A10_CLK_PLL_PERIPH_BASE, K_A10_PLL, S_PLL_PERIPH0, 31, 0 },
	{ A10_CLK_PLL_PERIPH, K_A10_PLL, S_PLL_PERIPH0, 31, A10_DIV_2 },
	{ A10_CLK_CPU, K_A10_CPU, S_AHB1_APB1, 0, A10_CLK_PLL_CORE },
	{ A10_CLK_AXI, K_AXI, S_AHB1_APB1, 0, A10_CLK_CPU },
	{ A10_CLK_AHB, K_A10_AHB, S_AHB1_APB1, 0, A10_CLK_AXI },
	{ A10_CLK_APB0, K_APB1, S_AHB1_APB1, 0, A10_CLK_AHB },
	{ A10_CLK_APB1, K_A10_APB1, S_APB2, 0, A10_CLK_PLL_PERIPH },

	/* AHB_GATING_REG0 */
	G(26, S_GATE0, 0, A10_CLK_AHB),		/* OTG */
	G(27, S_GATE0, 1, A10_CLK_AHB),		/* EHCI0 */
	G(28, S_GATE0, 2, A10_CLK_AHB),		/* OHCI0 */
	G(29, S_GATE0, 3, A10_CLK_AHB),		/* EHCI1 */
	G(30, S_GATE0, 4, A10_CLK_AHB),		/* OHCI1 */
	G(31, S_GATE0, 5, A10_CLK_AHB),		/* SS */
	G(32, S_GATE0, 6, A10_CLK_AHB),		/* DMA */
	G(33, S_GATE0, 7, A10_CLK_AHB),		/* BIST */
	G(34, S_GATE0, 8, A10_CLK_AHB),		/* MMC0 */
	G(35, S_GATE0, 9, A10_CLK_AHB),		/* MMC1 */
	G(36, S_GATE0, 10, A10_CLK_AHB),	/* MMC2 */
	G(37, S_GATE0, 11, A10_CLK_AHB),	/* MMC3 */
	G(38, S_GATE0, 12, A10_CLK_AHB),	/* MS */
	G(39, S_GATE0, 13, A10_CLK_AHB),	/* NAND */
	G(41, S_GATE0, 16, A10_CLK_AHB),	/* ACE */
	G(42, S_GATE0, 17, A10_CLK_AHB),	/* EMAC */
	G(43, S_GATE0, 18, A10_CLK_AHB),	/* TS */
	G(44, S_GATE0, 20, A10_CLK_AHB),	/* SPI0 */
	G(45, S_GATE0, 21, A10_CLK_AHB),	/* SPI1 */
	G(46, S_GATE0, 22, A10_CLK_AHB),	/* SPI2 */
	G(47, S_GATE0, 23, A10_CLK_AHB),	/* SPI3 */
	G(48, S_GATE0, 24, A10_CLK_AHB),	/* PATA */
	G(49, S_GATE0, 25, A10_CLK_AHB),	/* SATA */
	/* AHB_GATING_REG1 */
	G(52, S_GATE1, 0, A10_CLK_AHB),		/* VE */
	G(53, S_GATE1, 1, A10_CLK_AHB),		/* TVD */
	G(54, S_GATE1, 2, A10_CLK_AHB),		/* TVE0 */
	G(55, S_GATE1, 3, A10_CLK_AHB),		/* TVE1 */
	G(56, S_GATE1, 4, A10_CLK_AHB),		/* LCD0 */
	G(57, S_GATE1, 5, A10_CLK_AHB),		/* LCD1 */
	G(58, S_GATE1, 8, A10_CLK_AHB),		/* CSI0 */
	G(59, S_GATE1, 9, A10_CLK_AHB),		/* CSI1 */
	G(60, S_GATE1, 11, A10_CLK_AHB),	/* HDMI0 */
	G(62, S_GATE1, 12, A10_CLK_AHB),	/* DE_BE0 */
	G(63, S_GATE1, 13, A10_CLK_AHB),	/* DE_BE1 */
	G(64, S_GATE1, 14, A10_CLK_AHB),	/* DE_FE0 */
	G(65, S_GATE1, 15, A10_CLK_AHB),	/* DE_FE1 */
	G(67, S_GATE1, 18, A10_CLK_AHB),	/* MP */
	G(68, S_GATE1, 20, A10_CLK_AHB),	/* GPU */
	/* APB0_GATING_REG */
	G(69, S_GATE2, 0, A10_CLK_APB0),	/* CODEC */
	G(70, S_GATE2, 1, A10_CLK_APB0),	/* SPDIF */
	G(71, S_GATE2, 3, A10_CLK_APB0),	/* I2S0 */
	G(72, S_GATE2, 2, A10_CLK_APB0),	/* AC97 */
	G(74, S_GATE2, 5, A10_CLK_APB0),	/* PIO */
	G(75, S_GATE2, 6, A10_CLK_APB0),	/* IR0 */
	G(76, S_GATE2, 7, A10_CLK_APB0),	/* IR1 */
	G(78, S_GATE2, 10, A10_CLK_APB0),	/* KEYPAD */
	/* APB1_GATING_REG */
	G(79, S_GATE3, 0, A10_CLK_APB1),	/* I2C0 */
	G(80, S_GATE3, 1, A10_CLK_APB1),	/* I2C1 */
	G(81, S_GATE3, 2, A10_CLK_APB1),	/* I2C2 */
	G(83, S_GATE3, 4, A10_CLK_APB1),	/* CAN */
	G(84, S_GATE3, 5, A10_CLK_APB1),	/* SCR */
	G(85, S_GATE3, 6, A10_CLK_APB1),	/* PS20 */
	G(86, S_GATE3, 7, A10_CLK_APB1),	/* PS21 */
	G(88, S_GATE3, 16, A10_CLK_APB1),	/* UART0 */
	G(89, S_GATE3, 17, A10_CLK_APB1),	/* UART1 */
	G(90, S_GATE3, 18, A10_CLK_APB1),	/* UART2 */
	G(91, S_GATE3, 19, A10_CLK_APB1),	/* UART3 */
	G(92, S_GATE3, 20, A10_CLK_APB1),	/* UART4 */
	G(93, S_GATE3, 21, A10_CLK_APB1),	/* UART5 */
	G(94, S_GATE3, 22, A10_CLK_APB1),	/* UART6 */
	G(95, S_GATE3, 23, A10_CLK_APB1),	/* UART7 */

	/* SDn_CLK_REG: parents hosc, PLL6, PLL5 (P); the rest as in the H3 */
	{ 98, K_MOD, S_MMC0, 31, 0 },
	{ 99, K_PHASE, S_MMC0, 8, 98 },		/* MMC0_OUTPUT */
	{ 100, K_PHASE, S_MMC0, 20, 98 },	/* MMC0_SAMPLE */
	{ 101, K_MOD, S_MMC1, 31, 0 },
	{ 102, K_PHASE, S_MMC1, 8, 101 },
	{ 103, K_PHASE, S_MMC1, 20, 101 },
	{ 104, K_MOD, S_MMC2, 31, 0 },
	{ 105, K_PHASE, S_MMC2, 8, 104 },
	{ 106, K_PHASE, S_MMC2, 20, 104 },
	{ 107, K_MOD, S_MMC3, 31, 0 },
	{ 108, K_PHASE, S_MMC3, 8, 107 },
	{ 109, K_PHASE, S_MMC3, 20, 107 },

	/* USB_CLK_REG */
	G(123, S_USBPHY, 6, A10_CLK_HOSC),	/* USB_OHCI0 */
	G(124, S_USBPHY, 7, A10_CLK_HOSC),	/* USB_OHCI1 */
	G(125, S_USBPHY, 8, A10_CLK_HOSC)	/* USB_PHY */
};

#undef G

#define A10_RST_NUMBER		23

static const h3_rst_t a10_rsts[] = {
	{ 1, S_USBPHY, 0 },			/* USB_PHY0 */
	{ 2, S_USBPHY, 1 },			/* USB_PHY1 */
	{ 3, S_USBPHY, 2 },			/* USB_PHY2 */
	{ 5, S_BE0, 30 },			/* DE_BE0 */
	{ 6, S_BE1, 30 },			/* DE_BE1 */
	{ 7, S_FE0, 30 },			/* DE_FE0 */
	{ 8, S_FE1, 30 },			/* DE_FE1 */
	{ 9, S_MP, 30 },			/* DE_MP */
	{ 11, S_LCD0, 30 },			/* TCON0 */
	{ 13, S_LCD1, 30 },			/* TCON1 */
	{ 18, S_LVDS, 0 }			/* LVDS */
};

#endif /* A10CCU_TABLES_H */
