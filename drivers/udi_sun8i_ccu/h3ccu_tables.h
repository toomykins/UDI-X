/*
 * drivers/udi_sun8i_ccu/h3ccu_tables.h -- Allwinner H3 CCU clock-gate,
 * module-clock and soft-reset tables for the UDI h3ccu provider, and
 * the types that the tables of the other SoCs share with it.
 *
 * The tables (register, bit and parent of each clock; register and bit
 * of each reset) are ported from NetBSD's
 * sys/arch/arm/sunxi/sun8i_h3_ccu.c v1.18 (2021/04/24) and reformatted
 * into this driver's flat entries; see PROVENANCE.md for the two
 * deliberate differences (THS bus gate parent, protected resets).
 * Clock and reset numbers are the device-tree ABI of
 * include/dt-bindings/{clock,reset}/sun8i-h3-ccu.h (numbers only).
 * NetBSD's copyright and licence follow; this file's own additions are
 * Copyright (c) 2026 the UDI-X port authors under the same terms.
 *
 * Copyright (c) 2017 Jared McNeill <jmcneill@invisible.ca>
 * Copyright (c) 2017 Emmanuel Vadot <manu@freebsd.org>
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
#ifndef H3CCU_TABLES_H
#define H3CCU_TABLES_H

/* ---- registers the driver reads: index into its snapshot -------------
 * The offsets are the H3's.  Each SoC has its own list; a register that
 * means the same elsewhere keeps its index. */
#define S_PLL_CPUX	0	/* 0x000 */
#define S_PLL_PERIPH0	1	/* 0x028 */
#define S_PLL_PERIPH1	2	/* 0x044 */
#define S_CPUX_AXI	3	/* 0x050 */
#define S_AHB1_APB1	4	/* 0x054 */
#define S_APB2		5	/* 0x058 */
#define S_AHB2		6	/* 0x05c */
#define S_GATE0		7	/* 0x060 BUS_CLK_GATING_REG0 */
#define S_GATE1		8	/* 0x064 */
#define S_GATE2		9	/* 0x068 */
#define S_GATE3		10	/* 0x06c */
#define S_GATE4		11	/* 0x070 */
#define S_MMC0		12	/* 0x088 SDMMC0_CLK_REG */
#define S_MMC1		13	/* 0x08c */
#define S_MMC2		14	/* 0x090 */
#define S_USBPHY	15	/* 0x0cc USBPHY_CFG_REG */
#define S_RST0		16	/* 0x2c0 BUS_SOFT_RST_REG0 */
#define S_RST1		17	/* 0x2c4 */
#define S_RST2		18	/* 0x2c8 */
#define S_RST3		19	/* 0x2d0 */
#define S_RST4		20	/* 0x2d8 */
/* not on the H3 */
#define S_PLL_DDR	21	/* A10: 0x020 PLL5 */
#define S_MMC3		22	/* 0x094 */
#define S_BE0		23	/* A10: module clocks with a reset bit */
#define S_BE1		24
#define S_FE0		25
#define S_FE1		26
#define S_MP		27
#define S_LCD0		28
#define S_LCD1		29
#define S_LVDS		30
#define S_N		31

/* a register list's entry: the offset + 1, or 0 where the SoC has none */
#define R(off)		((off) + 1)

static const udi_ubit16_t h3_regs[S_N] = {
	R(0x000), R(0x028), R(0x044), R(0x050), R(0x054), R(0x058),
	R(0x05c), R(0x060), R(0x064), R(0x068), R(0x06c), R(0x070),
	R(0x088), R(0x08c), R(0x090), R(0x0cc),
	R(0x2c0), R(0x2c4), R(0x2c8), R(0x2d0), R(0x2d8)
};

/* ---- clock numbers (dt-bindings/clock/sun8i-h3-ccu.h; the ones below
 * 20 that the binding does not export are the CCU's internal numbers,
 * reachable only through a grant that names them) ---------------------- */
#define H3_CLK_PLL_CPUX		0
#define H3_CLK_PLL_PERIPH0	9
#define H3_CLK_PLL_PERIPH1	12
#define H3_CLK_CPUX		14
#define H3_CLK_AXI		15
#define H3_CLK_AHB1		16
#define H3_CLK_APB1		17
#define H3_CLK_APB2		18
#define H3_CLK_AHB2		19
#define H3_CLK_MMC0		71
#define H3_CLK_MMC0_SAMPLE	72
#define H3_CLK_MMC0_OUTPUT	73
#define H3_CLK_MMC1		74
#define H3_CLK_MMC1_SAMPLE	75
#define H3_CLK_MMC1_OUTPUT	76
#define H3_CLK_MMC2		77
#define H3_CLK_MMC2_SAMPLE	78
#define H3_CLK_MMC2_OUTPUT	79
#define H3_CLK_NUMBER		116	/* 0..115 are binding numbers */
/* the CCU's inputs (separate fixed-clock / RTC nodes in the DT; given
 * numbers here as OpenBSD's sxiccmu does, for diagnostics) */
#define H3_CLK_HOSC		253	/* "hosc": osc24M */
#define H3_CLK_LOSC		254	/* "losc": 32768 Hz from the RTC */

/* clock kinds */
#define K_GATE		1	/* bus/special gate: reg, bit, parent */
#define K_MOD		2	/* N-M module clock, gate bit 31 (SD/MMC) */
#define K_HOSC		3
#define K_LOSC		4
#define K_PLL_CPUX	5	/* NKMP: hosc*N*K/(M*P) */
#define K_PLL_P		6	/* PERIPH0/1: hosc*N*K/2 */
#define K_CPUX		7
#define K_AXI		8
#define K_AHB1		9
#define K_AHB2		10
#define K_APB1		11
#define K_APB2		12
#define K_PHASE		13	/* MMCn sample/output phase: not driven */
#define K_HOSC2		14	/* hosc / 2 */
#define K_PLL_P2X	15	/* PERIPH0/1 before the "/2" */
#define K_A10_PLL	16	/* hosc*N*K, divided as `parent' says */
#define K_A10_CPU	17
#define K_A10_AHB	18
#define K_A10_APB1	19

/* K_A10_PLL's `parent' */
#define A10_DIV_M	1	/* by the M field, 1:0 */
#define A10_DIV_P	2	/* by 2^P, 17:16 */
#define A10_DIV_2	4
#define A10_NO_BYPASS	8	/* bit 30 is not a bypass */

typedef struct {
	udi_ubit8_t	id;
	udi_ubit8_t	kind;
	udi_ubit8_t	reg;		/* S_* */
	udi_ubit8_t	bit;
	udi_ubit8_t	parent;		/* clock id; of a source mux: the one
					   that is not an oscillator */
} h3_clk_t;

#define G(id, reg, bit, parent)	{ id, K_GATE, reg, bit, parent }

static const h3_clk_t h3_clks[] = {
	{ H3_CLK_HOSC, K_HOSC, 0, 0, 0 },
	{ H3_CLK_LOSC, K_LOSC, 0, 0, 0 },
	{ H3_CLK_PLL_CPUX, K_PLL_CPUX, S_PLL_CPUX, 31, 0 },
	{ H3_CLK_PLL_PERIPH0, K_PLL_P, S_PLL_PERIPH0, 31, 0 },
	{ H3_CLK_PLL_PERIPH1, K_PLL_P, S_PLL_PERIPH1, 31, 0 },
	{ H3_CLK_CPUX, K_CPUX, S_CPUX_AXI, 0, H3_CLK_PLL_CPUX },
	{ H3_CLK_AXI, K_AXI, S_CPUX_AXI, 0, H3_CLK_CPUX },
	{ H3_CLK_AHB1, K_AHB1, S_AHB1_APB1, 0, H3_CLK_AXI },
	{ H3_CLK_APB1, K_APB1, S_AHB1_APB1, 0, H3_CLK_AHB1 },
	{ H3_CLK_APB2, K_APB2, S_APB2, 0, H3_CLK_PLL_PERIPH0 },
	{ H3_CLK_AHB2, K_AHB2, S_AHB2, 0, H3_CLK_AHB1 },

	/* BUS_CLK_GATING_REG0 */
	G(20, S_GATE0, 5, H3_CLK_AHB1),		/* BUS_CE */
	G(21, S_GATE0, 6, H3_CLK_AHB1),		/* BUS_DMA */
	G(22, S_GATE0, 8, H3_CLK_AHB1),		/* BUS_MMC0 */
	G(23, S_GATE0, 9, H3_CLK_AHB1),		/* BUS_MMC1 */
	G(24, S_GATE0, 10, H3_CLK_AHB1),	/* BUS_MMC2 */
	G(27, S_GATE0, 17, H3_CLK_AHB2),	/* BUS_EMAC */
	G(30, S_GATE0, 20, H3_CLK_AHB1),	/* BUS_SPI0 */
	G(31, S_GATE0, 21, H3_CLK_AHB1),	/* BUS_SPI1 */
	G(32, S_GATE0, 23, H3_CLK_AHB1),	/* BUS_OTG */
	G(33, S_GATE0, 24, H3_CLK_AHB1),	/* BUS_EHCI0 */
	G(34, S_GATE0, 25, H3_CLK_AHB2),	/* BUS_EHCI1 */
	G(35, S_GATE0, 26, H3_CLK_AHB2),	/* BUS_EHCI2 */
	G(36, S_GATE0, 27, H3_CLK_AHB2),	/* BUS_EHCI3 */
	G(37, S_GATE0, 28, H3_CLK_AHB1),	/* BUS_OHCI0 */
	G(38, S_GATE0, 29, H3_CLK_AHB2),	/* BUS_OHCI1 */
	G(39, S_GATE0, 30, H3_CLK_AHB2),	/* BUS_OHCI2 */
	G(40, S_GATE0, 31, H3_CLK_AHB2),	/* BUS_OHCI3 */
	/* BUS_CLK_GATING_REG1 */
	G(42, S_GATE1, 3, H3_CLK_AHB1),		/* BUS_TCON0 */
	G(43, S_GATE1, 4, H3_CLK_AHB1),		/* BUS_TCON1 */
	G(44, S_GATE1, 5, H3_CLK_AHB1),		/* BUS_DEINTERLACE */
	G(46, S_GATE1, 9, H3_CLK_AHB1),		/* BUS_TVE */
	G(47, S_GATE1, 11, H3_CLK_AHB1),	/* BUS_HDMI */
	G(48, S_GATE1, 12, H3_CLK_AHB1),	/* BUS_DE */
	G(49, S_GATE1, 20, H3_CLK_AHB1),	/* BUS_GPU */
	/* BUS_CLK_GATING_REG2 */
	G(52, S_GATE2, 0, H3_CLK_APB1),		/* BUS_CODEC */
	G(54, S_GATE2, 5, H3_CLK_APB1),		/* BUS_PIO */
	G(55, S_GATE2, 8, H3_CLK_APB1),		/* BUS_THS (NetBSD: apb2) */
	/* BUS_CLK_GATING_REG3 */
	G(59, S_GATE3, 0, H3_CLK_APB2),		/* BUS_I2C0 */
	G(60, S_GATE3, 1, H3_CLK_APB2),		/* BUS_I2C1 */
	G(61, S_GATE3, 2, H3_CLK_APB2),		/* BUS_I2C2 */
	G(62, S_GATE3, 16, H3_CLK_APB2),	/* BUS_UART0 */
	G(63, S_GATE3, 17, H3_CLK_APB2),	/* BUS_UART1 */
	G(64, S_GATE3, 18, H3_CLK_APB2),	/* BUS_UART2 */
	G(65, S_GATE3, 19, H3_CLK_APB2),	/* BUS_UART3 */
	/* BUS_CLK_GATING_REG4 */
	G(67, S_GATE4, 0, H3_CLK_AHB1),		/* BUS_EPHY */

	/* SD/MMC module clocks: SDMMCn_CLK_REG, parents hosc, pll_periph0,
	 * pll_periph1 (bits 25:24), N = 2^(17:16), M = (3:0) + 1, gate 31 */
	{ H3_CLK_MMC0, K_MOD, S_MMC0, 31, 0 },
	{ H3_CLK_MMC1, K_MOD, S_MMC1, 31, 0 },
	{ H3_CLK_MMC2, K_MOD, S_MMC2, 31, 0 },
	{ H3_CLK_MMC0_SAMPLE, K_PHASE, S_MMC0, 20, H3_CLK_MMC0 },
	{ H3_CLK_MMC0_OUTPUT, K_PHASE, S_MMC0, 8, H3_CLK_MMC0 },
	{ H3_CLK_MMC1_SAMPLE, K_PHASE, S_MMC1, 20, H3_CLK_MMC1 },
	{ H3_CLK_MMC1_OUTPUT, K_PHASE, S_MMC1, 8, H3_CLK_MMC1 },
	{ H3_CLK_MMC2_SAMPLE, K_PHASE, S_MMC2, 20, H3_CLK_MMC2 },
	{ H3_CLK_MMC2_OUTPUT, K_PHASE, S_MMC2, 8, H3_CLK_MMC2 },

	/* USBPHY_CFG_REG special clocks, all from hosc */
	G(88, S_USBPHY, 8, H3_CLK_HOSC),	/* USB_PHY0 */
	G(89, S_USBPHY, 9, H3_CLK_HOSC),	/* USB_PHY1 */
	G(90, S_USBPHY, 10, H3_CLK_HOSC),	/* USB_PHY2 */
	G(91, S_USBPHY, 11, H3_CLK_HOSC),	/* USB_PHY3 */
	G(92, S_USBPHY, 16, H3_CLK_HOSC),	/* USB_OHCI0 */
	G(93, S_USBPHY, 17, H3_CLK_HOSC),	/* USB_OHCI1 */
	G(94, S_USBPHY, 18, H3_CLK_HOSC),	/* USB_OHCI2 */
	G(95, S_USBPHY, 19, H3_CLK_HOSC)	/* USB_OHCI3 */
};

#undef G

/* ---- resets (dt-bindings/reset/sun8i-h3-ccu.h); bit set = deasserted -- */
#define H3_RST_NUMBER		54
#define H3_RST_PROTECTED	0xFF	/* reg: refused (MBUS, DRAM) */

typedef struct {
	udi_ubit8_t	id;
	udi_ubit8_t	reg;		/* S_*, or H3_RST_PROTECTED */
	udi_ubit8_t	bit;
} h3_rst_t;

static const h3_rst_t h3_rsts[] = {
	{ 0, S_USBPHY, 0 }, { 1, S_USBPHY, 1 },		/* USB_PHY0, 1 */
	{ 2, S_USBPHY, 2 }, { 3, S_USBPHY, 3 },		/* USB_PHY2, 3 */
	{ 4, H3_RST_PROTECTED, 31 },			/* MBUS (0x0fc) */
	{ 5, S_RST0, 5 }, { 6, S_RST0, 6 },		/* BUS_CE, DMA */
	{ 7, S_RST0, 8 }, { 8, S_RST0, 9 },		/* BUS_MMC0, 1 */
	{ 9, S_RST0, 10 }, { 10, S_RST0, 13 },		/* BUS_MMC2, NAND */
	{ 11, H3_RST_PROTECTED, 14 },			/* BUS_DRAM */
	{ 12, S_RST0, 17 }, { 13, S_RST0, 18 },		/* BUS_EMAC, TS */
	{ 14, S_RST0, 19 }, { 15, S_RST0, 20 },		/* HSTIMER, SPI0 */
	{ 16, S_RST0, 21 }, { 17, S_RST0, 23 },		/* SPI1, OTG */
	{ 18, S_RST0, 24 }, { 19, S_RST0, 25 },		/* EHCI0, 1 */
	{ 20, S_RST0, 26 }, { 21, S_RST0, 27 },		/* EHCI2, 3 */
	{ 22, S_RST0, 28 }, { 23, S_RST0, 29 },		/* OHCI0, 1 */
	{ 24, S_RST0, 30 }, { 25, S_RST0, 31 },		/* OHCI2, 3 */
	{ 26, S_RST1, 0 }, { 27, S_RST1, 3 },		/* VE, TCON0 */
	{ 28, S_RST1, 4 }, { 29, S_RST1, 5 },		/* TCON1, DEINTERLACE */
	{ 30, S_RST1, 8 }, { 31, S_RST1, 9 },		/* CSI, TVE */
	{ 32, S_RST1, 10 }, { 33, S_RST1, 11 },		/* HDMI0, HDMI1 */
	{ 34, S_RST1, 12 }, { 35, S_RST1, 20 },		/* DE, GPU */
	{ 36, S_RST1, 21 }, { 37, S_RST1, 22 },		/* MSGBOX, SPINLOCK */
	{ 38, S_RST1, 31 },				/* DBG */
	{ 39, S_RST2, 2 },				/* EPHY */
	{ 40, S_RST3, 0 }, { 41, S_RST3, 1 },		/* CODEC, SPDIF */
	{ 42, S_RST3, 8 },				/* THS */
	{ 43, S_RST3, 12 }, { 44, S_RST3, 13 },		/* I2S0, 1 */
	{ 45, S_RST3, 14 },				/* I2S2 */
	{ 46, S_RST4, 0 }, { 47, S_RST4, 1 },		/* I2C0, 1 */
	{ 48, S_RST4, 2 },				/* I2C2 */
	{ 49, S_RST4, 16 }, { 50, S_RST4, 17 },		/* UART0, 1 */
	{ 51, S_RST4, 18 }, { 52, S_RST4, 19 },		/* UART2, 3 */
	{ 53, S_RST4, 20 }				/* SCR0 */
};

#endif /* H3CCU_TABLES_H */
