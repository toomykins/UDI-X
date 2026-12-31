/*
 * drivers/udi_sun8i_ccu/r40ccu_tables.h -- Allwinner R40 clock-gate,
 * module-clock and soft-reset tables for the UDI h3ccu provider.
 *
 * Registers, bits and clock sources are those of the R40 User Manual V1.0
 * (3.3.3 and 3.3.4); clock and reset numbers are the device-tree ABI of
 * include/dt-bindings/{clock,reset}/sun8i-r40-ccu.h (numbers only).  The
 * entries that OpenBSD's sxiccmu_clocks.h (public domain) also has agree
 * with it.
 *
 * Not listed, and so NOT_SUPPORTED: the DRAM's bus gate, which must stay
 * on; CAN, whose bits the manual calls reserved; and every module clock
 * but SD/MMC and USB.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) 2026 the UDI-X port authors.
 */
#ifndef R40CCU_TABLES_H
#define R40CCU_TABLES_H

static const udi_ubit16_t r40_regs[S_N] = {
	R(0x000), R(0x028), R(0x02c), R(0x050), R(0x054), R(0x058),
	0,					/* no AHB2 */
	R(0x060), R(0x064), R(0x068), R(0x06c), R(0x070),
	R(0x088), R(0x08c), R(0x090), R(0x0cc),
	R(0x2c0), R(0x2c4), R(0x2c8), R(0x2d0), R(0x2d8),
	0, R(0x094)				/* no PLL_DDR; SDMMC3 */
};

#define R40_CLK_OSC12M		0
#define R40_CLK_PLL_CPUX	1
#define R40_CLK_PLL_PERIPH0	11
#define R40_CLK_PLL_PERIPH0_2X	13
#define R40_CLK_PLL_PERIPH1	14
#define R40_CLK_PLL_PERIPH1_2X	15
#define R40_CLK_CPUX		24
#define R40_CLK_AXI		25
#define R40_CLK_AHB1		26
#define R40_CLK_APB1		27
#define R40_CLK_APB2		28
#define R40_CLK_NUMBER		166

#define G(id, reg, bit, parent)	{ id, K_GATE, reg, bit, parent }

static const h3_clk_t r40_clks[] = {
	{ H3_CLK_HOSC, K_HOSC, 0, 0, 0 },
	{ H3_CLK_LOSC, K_LOSC, 0, 0, 0 },
	{ R40_CLK_OSC12M, K_HOSC2, 0, 0, 0 },
	{ R40_CLK_PLL_CPUX, K_PLL_CPUX, S_PLL_CPUX, 31, 0 },
	{ R40_CLK_PLL_PERIPH0, K_PLL_P, S_PLL_PERIPH0, 31, 0 },
	{ R40_CLK_PLL_PERIPH0_2X, K_PLL_P2X, S_PLL_PERIPH0, 31, 0 },
	{ R40_CLK_PLL_PERIPH1, K_PLL_P, S_PLL_PERIPH1, 31, 0 },
	{ R40_CLK_PLL_PERIPH1_2X, K_PLL_P2X, S_PLL_PERIPH1, 31, 0 },
	{ R40_CLK_CPUX, K_CPUX, S_CPUX_AXI, 0, R40_CLK_PLL_CPUX },
	{ R40_CLK_AXI, K_AXI, S_CPUX_AXI, 0, R40_CLK_CPUX },
	{ R40_CLK_AHB1, K_AHB1, S_AHB1_APB1, 0, R40_CLK_AXI },
	{ R40_CLK_APB1, K_APB1, S_AHB1_APB1, 0, R40_CLK_AHB1 },
	/* the double rate, unlike on the H3 */
	{ R40_CLK_APB2, K_APB2, S_APB2, 0, R40_CLK_PLL_PERIPH0_2X },

	/* BUS_CLK_GATING_REG0 */
	G(29, S_GATE0, 1, R40_CLK_AHB1),	/* MIPI_DSI */
	G(30, S_GATE0, 5, R40_CLK_AHB1),	/* CE */
	G(31, S_GATE0, 6, R40_CLK_AHB1),	/* DMA */
	G(32, S_GATE0, 8, R40_CLK_AHB1),	/* MMC0 */
	G(33, S_GATE0, 9, R40_CLK_AHB1),	/* MMC1 */
	G(34, S_GATE0, 10, R40_CLK_AHB1),	/* MMC2 */
	G(35, S_GATE0, 11, R40_CLK_AHB1),	/* MMC3 */
	G(36, S_GATE0, 13, R40_CLK_AHB1),	/* NAND */
	G(38, S_GATE0, 17, R40_CLK_AHB1),	/* EMAC */
	G(39, S_GATE0, 18, R40_CLK_AHB1),	/* TS */
	G(40, S_GATE0, 19, R40_CLK_AHB1),	/* HSTIMER */
	G(41, S_GATE0, 20, R40_CLK_AHB1),	/* SPI0 */
	G(42, S_GATE0, 21, R40_CLK_AHB1),	/* SPI1 */
	G(43, S_GATE0, 22, R40_CLK_AHB1),	/* SPI2 */
	G(44, S_GATE0, 23, R40_CLK_AHB1),	/* SPI3 */
	G(45, S_GATE0, 24, R40_CLK_AHB1),	/* SATA */
	G(46, S_GATE0, 25, R40_CLK_AHB1),	/* OTG */
	G(47, S_GATE0, 26, R40_CLK_AHB1),	/* EHCI0 */
	G(48, S_GATE0, 27, R40_CLK_AHB1),	/* EHCI1 */
	G(49, S_GATE0, 28, R40_CLK_AHB1),	/* EHCI2 */
	G(50, S_GATE0, 29, R40_CLK_AHB1),	/* OHCI0 */
	G(51, S_GATE0, 30, R40_CLK_AHB1),	/* OHCI1 */
	G(52, S_GATE0, 31, R40_CLK_AHB1),	/* OHCI2 */
	/* BUS_CLK_GATING_REG1 */
	G(53, S_GATE1, 0, R40_CLK_AHB1),	/* VE */
	G(54, S_GATE1, 2, R40_CLK_AHB1),	/* MP */
	G(55, S_GATE1, 5, R40_CLK_AHB1),	/* DEINTERLACE */
	G(56, S_GATE1, 8, R40_CLK_AHB1),	/* CSI0 */
	G(57, S_GATE1, 9, R40_CLK_AHB1),	/* CSI1 */
	G(58, S_GATE1, 11, R40_CLK_AHB1),	/* HDMI1 */
	G(59, S_GATE1, 10, R40_CLK_AHB1),	/* HDMI0 */
	G(60, S_GATE1, 12, R40_CLK_AHB1),	/* DE */
	G(61, S_GATE1, 13, R40_CLK_AHB1),	/* TVE0 */
	G(62, S_GATE1, 14, R40_CLK_AHB1),	/* TVE1 */
	G(63, S_GATE1, 15, R40_CLK_AHB1),	/* TVE_TOP */
	G(64, S_GATE1, 17, R40_CLK_AHB1),	/* GMAC */
	G(65, S_GATE1, 20, R40_CLK_AHB1),	/* GPU */
	G(66, S_GATE1, 21, R40_CLK_AHB1),	/* TVD0 */
	G(67, S_GATE1, 22, R40_CLK_AHB1),	/* TVD1 */
	G(68, S_GATE1, 23, R40_CLK_AHB1),	/* TVD2 */
	G(69, S_GATE1, 24, R40_CLK_AHB1),	/* TVD3 */
	G(70, S_GATE1, 25, R40_CLK_AHB1),	/* TVD_TOP */
	G(71, S_GATE1, 26, R40_CLK_AHB1),	/* TCON_LCD0 */
	G(72, S_GATE1, 27, R40_CLK_AHB1),	/* TCON_LCD1 */
	G(73, S_GATE1, 28, R40_CLK_AHB1),	/* TCON_TV0 */
	G(74, S_GATE1, 29, R40_CLK_AHB1),	/* TCON_TV1 */
	G(75, S_GATE1, 30, R40_CLK_AHB1),	/* TCON_TOP */
	/* BUS_CLK_GATING_REG2 */
	G(76, S_GATE2, 0, R40_CLK_APB1),	/* CODEC */
	G(77, S_GATE2, 1, R40_CLK_APB1),	/* SPDIF */
	G(78, S_GATE2, 2, R40_CLK_APB1),	/* AC97 */
	G(79, S_GATE2, 5, R40_CLK_APB1),	/* PIO */
	G(80, S_GATE2, 6, R40_CLK_APB1),	/* IR0 */
	G(81, S_GATE2, 7, R40_CLK_APB1),	/* IR1 */
	G(82, S_GATE2, 8, R40_CLK_APB1),	/* THS */
	G(83, S_GATE2, 10, R40_CLK_APB1),	/* KEYPAD */
	G(84, S_GATE2, 12, R40_CLK_APB1),	/* I2S0 */
	G(85, S_GATE2, 13, R40_CLK_APB1),	/* I2S1 */
	G(86, S_GATE2, 14, R40_CLK_APB1),	/* I2S2 */
	/* BUS_CLK_GATING_REG3 */
	G(87, S_GATE3, 0, R40_CLK_APB2),	/* I2C0 */
	G(88, S_GATE3, 1, R40_CLK_APB2),	/* I2C1 */
	G(89, S_GATE3, 2, R40_CLK_APB2),	/* I2C2 */
	G(90, S_GATE3, 3, R40_CLK_APB2),	/* I2C3 */
	G(92, S_GATE3, 5, R40_CLK_APB2),	/* SCR */
	G(93, S_GATE3, 6, R40_CLK_APB2),	/* PS20 */
	G(94, S_GATE3, 7, R40_CLK_APB2),	/* PS21 */
	G(95, S_GATE3, 15, R40_CLK_APB2),	/* I2C4 */
	G(96, S_GATE3, 16, R40_CLK_APB2),	/* UART0 */
	G(97, S_GATE3, 17, R40_CLK_APB2),	/* UART1 */
	G(98, S_GATE3, 18, R40_CLK_APB2),	/* UART2 */
	G(99, S_GATE3, 19, R40_CLK_APB2),	/* UART3 */
	G(100, S_GATE3, 20, R40_CLK_APB2),	/* UART4 */
	G(101, S_GATE3, 21, R40_CLK_APB2),	/* UART5 */
	G(102, S_GATE3, 22, R40_CLK_APB2),	/* UART6 */
	G(103, S_GATE3, 23, R40_CLK_APB2),	/* UART7 */
	/* BUS_CLK_GATING_REG4 */
	G(104, S_GATE4, 7, R40_CLK_AHB1),	/* DBG */

	/* SDMMCn_CLK_REG: as in the H3, but from the PLLs' double rate */
	{ 107, K_MOD, S_MMC0, 31, 0 },
	{ 108, K_MOD, S_MMC1, 31, 0 },
	{ 109, K_MOD, S_MMC2, 31, 0 },
	{ 110, K_MOD, S_MMC3, 31, 0 },

	/* USBPHY_CFG_REG */
	G(124, S_USBPHY, 8, H3_CLK_HOSC),	/* USB_PHY0 */
	G(125, S_USBPHY, 9, H3_CLK_HOSC),	/* USB_PHY1 */
	G(126, S_USBPHY, 10, H3_CLK_HOSC),	/* USB_PHY2 */
	G(127, S_USBPHY, 16, R40_CLK_OSC12M),	/* USB_OHCI0 */
	G(128, S_USBPHY, 17, R40_CLK_OSC12M),	/* USB_OHCI1 */
	G(129, S_USBPHY, 18, R40_CLK_OSC12M)	/* USB_OHCI2 */
};

#undef G

#define R40_RST_NUMBER		81

static const h3_rst_t r40_rsts[] = {
	{ 0, S_USBPHY, 0 }, { 1, S_USBPHY, 1 }, { 2, S_USBPHY, 2 },
	/* DRAM (0x0f4), MBUS (0x0fc) */
	{ 3, H3_RST_PROTECTED, 31 }, { 4, H3_RST_PROTECTED, 31 },
	/* MIPI_DSI, CE, DMA, MMC0-3, NAND, DRAM, EMAC, TS, HSTIMER,
	 * SPI0-3, SATA, OTG, EHCI0-2, OHCI0-2 */
	{ 5, S_RST0, 1 }, { 6, S_RST0, 5 }, { 7, S_RST0, 6 },
	{ 8, S_RST0, 8 }, { 9, S_RST0, 9 }, { 10, S_RST0, 10 },
	{ 11, S_RST0, 11 }, { 12, S_RST0, 13 }, { 13, H3_RST_PROTECTED, 14 },
	{ 14, S_RST0, 17 }, { 15, S_RST0, 18 }, { 16, S_RST0, 19 },
	{ 17, S_RST0, 20 }, { 18, S_RST0, 21 }, { 19, S_RST0, 22 },
	{ 20, S_RST0, 23 }, { 21, S_RST0, 24 }, { 22, S_RST0, 25 },
	{ 23, S_RST0, 26 }, { 24, S_RST0, 27 }, { 25, S_RST0, 28 },
	{ 26, S_RST0, 29 }, { 27, S_RST0, 30 }, { 28, S_RST0, 31 },
	/* VE, MP, DEINTERLACE, CSI0-1, HDMI0-1, DE, TVE0-1, TVE_TOP,
	 * GMAC, GPU, TVD0-3, TVD_TOP, TCON_LCD0-1, TCON_TV0-1, TCON_TOP,
	 * DBG */
	{ 29, S_RST1, 0 }, { 30, S_RST1, 2 }, { 31, S_RST1, 5 },
	{ 32, S_RST1, 8 }, { 33, S_RST1, 9 }, { 34, S_RST1, 10 },
	{ 35, S_RST1, 11 }, { 36, S_RST1, 12 }, { 37, S_RST1, 13 },
	{ 38, S_RST1, 14 }, { 39, S_RST1, 15 }, { 40, S_RST1, 17 },
	{ 41, S_RST1, 20 }, { 42, S_RST1, 21 }, { 43, S_RST1, 22 },
	{ 44, S_RST1, 23 }, { 45, S_RST1, 24 }, { 46, S_RST1, 25 },
	{ 47, S_RST1, 26 }, { 48, S_RST1, 27 }, { 49, S_RST1, 28 },
	{ 50, S_RST1, 29 }, { 51, S_RST1, 30 }, { 52, S_RST1, 31 },
	{ 53, S_RST2, 0 },			/* LVDS */
	/* CODEC, SPDIF, AC97, IR0-1, THS, KEYPAD, I2S0-2 */
	{ 54, S_RST3, 0 }, { 55, S_RST3, 1 }, { 56, S_RST3, 2 },
	{ 57, S_RST3, 6 }, { 58, S_RST3, 7 }, { 59, S_RST3, 8 },
	{ 60, S_RST3, 10 }, { 61, S_RST3, 12 }, { 62, S_RST3, 13 },
	{ 63, S_RST3, 14 },
	/* I2C0-3, SCR, PS20-21, I2C4, UART0-7 */
	{ 64, S_RST4, 0 }, { 65, S_RST4, 1 }, { 66, S_RST4, 2 },
	{ 67, S_RST4, 3 }, { 69, S_RST4, 5 }, { 70, S_RST4, 6 },
	{ 71, S_RST4, 7 }, { 72, S_RST4, 15 }, { 73, S_RST4, 16 },
	{ 74, S_RST4, 17 }, { 75, S_RST4, 18 }, { 76, S_RST4, 19 },
	{ 77, S_RST4, 20 }, { 78, S_RST4, 21 }, { 79, S_RST4, 22 },
	{ 80, S_RST4, 23 }
};

#endif /* R40CCU_TABLES_H */
