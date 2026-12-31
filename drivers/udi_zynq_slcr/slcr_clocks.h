/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The clocks and resets of the Zynq-7000, by the numbers of the device tree
 * bindings "xlnx,ps7-clkc" and "xlnx,zynq-reset". PROVENANCE.md
 * says where the addresses and bits come from.
 */
#ifndef SLCR_CLOCKS_H
#define SLCR_CLOCKS_H

#define R_ARM_PLL	0x100		/* control registers of the PLLs */
#define R_DDR_PLL	0x104
#define R_IO_PLL	0x108
#define R_ARM_CLK	0x120
#define R_DDR_CLK	0x124
#define R_DCI_CLK	0x128
#define R_APER_CLK	0x12C		/* gates of the bus side of the devices */
#define R_CAN_MIOCLK	0x160
#define R_DBG_CLK	0x164
#define R_FCLK(n)	(0x170 + 0x10 * (n))
#define R_621		0x1C4
#define R_SWDT_SEL	0x304

/* What a clock is made from */
enum {
	K_PLL,			/* arg: which */
	K_CPU,			/* arg: the first bit of its gate and its ratio */
	K_DDR,			/* arg: the first bit of the divider in ctl */
	K_DCI,			/* two dividers behind the memory's PLL */
	K_WATCHDOG,
	K_ONE,			/* a PLL and a divider */
	K_TWO,			/* a PLL and two dividers */
	K_BUS			/* a gate behind cpu_1x, or cpu_2x if arg is 2 */
};

#define F_EXTERNAL	1	/* bit 6 of ctl selects a clock from outside */
#define F_CAN		2	/* so do bits 6 and 22 of R_CAN_MIOCLK, by gate */
#define F_INVERTED	4	/* the clock runs while the gate's field is 0 */

typedef struct {
	udi_ubit8_t	kind;
	udi_ubit8_t	arg;
	udi_ubit16_t	ctl;		/* source and dividers */
	udi_ubit16_t	gate_reg;	/* 0: this driver does not switch it */
	udi_ubit8_t	gate;		/* bit */
	udi_ubit8_t	flags;
} clk_t;

#define SLCR_CLOCKS	48

static const clk_t clocks[SLCR_CLOCKS] = {
	{ K_PLL, 0, R_ARM_PLL, 0, 0, 0 },		/* 0 armpll */
	{ K_PLL, 1, R_DDR_PLL, 0, 0, 0 },		/* 1 ddrpll */
	{ K_PLL, 2, R_IO_PLL, 0, 0, 0 },		/* 2 iopll */
	{ K_CPU, 0, R_ARM_CLK, 0, 24, 0 },		/* 3 cpu_6or4x */
	{ K_CPU, 1, R_ARM_CLK, 0, 25, 0 },		/* 4 cpu_3or2x */
	{ K_CPU, 2, R_ARM_CLK, 0, 26, 0 },		/* 5 cpu_2x */
	{ K_CPU, 3, R_ARM_CLK, 0, 27, 0 },		/* 6 cpu_1x */
	{ K_DDR, 26, R_DDR_CLK, 0, 1, 0 },		/* 7 ddr2x */
	{ K_DDR, 20, R_DDR_CLK, 0, 0, 0 },		/* 8 ddr3x */
	{ K_DCI, 0, R_DCI_CLK, 0, 0, 0 },		/* 9 dci */
	{ K_ONE, 0, 0x14C, 0x14C, 0, 0 },		/* 10 lqspi */
	{ K_ONE, 0, 0x148, 0x148, 0, 0 },		/* 11 smc */
	{ K_ONE, 0, 0x168, 0x168, 0, 0 },		/* 12 pcap */
	{ K_TWO, 0, 0x140, 0x140, 0, F_EXTERNAL },	/* 13 gem0 */
	{ K_TWO, 0, 0x144, 0x144, 0, F_EXTERNAL },	/* 14 gem1 */
	/* These have no enable bit. FPGAn_THR_CNT stops them after a number
	 * of cycles, and 0 lets them run. */
	{ K_TWO, 0, R_FCLK(0), R_FCLK(0) + 8, 0, F_INVERTED },	/* 15 fclk0 */
	{ K_TWO, 0, R_FCLK(1), R_FCLK(1) + 8, 0, F_INVERTED },	/* 16 fclk1 */
	{ K_TWO, 0, R_FCLK(2), R_FCLK(2) + 8, 0, F_INVERTED },	/* 17 fclk2 */
	{ K_TWO, 0, R_FCLK(3), R_FCLK(3) + 8, 0, F_INVERTED },	/* 18 fclk3 */
	{ K_TWO, 0, 0x15C, 0x15C, 0, F_CAN },		/* 19 can0 */
	{ K_TWO, 0, 0x15C, 0x15C, 1, F_CAN },		/* 20 can1 */
	{ K_ONE, 0, 0x150, 0x150, 0, 0 },		/* 21 sdio0 */
	{ K_ONE, 0, 0x150, 0x150, 1, 0 },		/* 22 sdio1 */
	{ K_ONE, 0, 0x154, 0x154, 0, 0 },		/* 23 uart0 */
	{ K_ONE, 0, 0x154, 0x154, 1, 0 },		/* 24 uart1 */
	{ K_ONE, 0, 0x158, 0x158, 0, 0 },		/* 25 spi0 */
	{ K_ONE, 0, 0x158, 0x158, 1, 0 },		/* 26 spi1 */
	{ K_BUS, 2, R_APER_CLK, R_APER_CLK, 0, 0 },	/* 27 dma */
	{ K_BUS, 1, R_APER_CLK, R_APER_CLK, 2, 0 },	/* 28 usb0_aper */
	{ K_BUS, 1, R_APER_CLK, R_APER_CLK, 3, 0 },	/* 29 usb1_aper */
	{ K_BUS, 1, R_APER_CLK, R_APER_CLK, 6, 0 },	/* 30 gem0_aper */
	{ K_BUS, 1, R_APER_CLK, R_APER_CLK, 7, 0 },	/* 31 gem1_aper */
	{ K_BUS, 1, R_APER_CLK, R_APER_CLK, 10, 0 },	/* 32 sdio0_aper */
	{ K_BUS, 1, R_APER_CLK, R_APER_CLK, 11, 0 },	/* 33 sdio1_aper */
	{ K_BUS, 1, R_APER_CLK, R_APER_CLK, 14, 0 },	/* 34 spi0_aper */
	{ K_BUS, 1, R_APER_CLK, R_APER_CLK, 15, 0 },	/* 35 spi1_aper */
	{ K_BUS, 1, R_APER_CLK, R_APER_CLK, 16, 0 },	/* 36 can0_aper */
	{ K_BUS, 1, R_APER_CLK, R_APER_CLK, 17, 0 },	/* 37 can1_aper */
	{ K_BUS, 1, R_APER_CLK, R_APER_CLK, 18, 0 },	/* 38 i2c0_aper */
	{ K_BUS, 1, R_APER_CLK, R_APER_CLK, 19, 0 },	/* 39 i2c1_aper */
	{ K_BUS, 1, R_APER_CLK, R_APER_CLK, 20, 0 },	/* 40 uart0_aper */
	{ K_BUS, 1, R_APER_CLK, R_APER_CLK, 21, 0 },	/* 41 uart1_aper */
	{ K_BUS, 1, R_APER_CLK, R_APER_CLK, 22, 0 },	/* 42 gpio_aper */
	{ K_BUS, 1, R_APER_CLK, R_APER_CLK, 23, 0 },	/* 43 lqspi_aper */
	{ K_BUS, 1, R_APER_CLK, R_APER_CLK, 24, 0 },	/* 44 smc_aper */
	{ K_WATCHDOG, 0, R_SWDT_SEL, 0, 0, 0 },		/* 45 swdt */
	{ K_ONE, 0, R_DBG_CLK, R_DBG_CLK, 0, F_EXTERNAL },	/* 46 dbg_trc */
	{ K_BUS, 1, R_DBG_CLK, R_DBG_CLK, 1, 0 }	/* 47 dbg_apb */
};

/* Reset lines are bits in registers from here. Number: 32 * register + bit */
#define R_RESETS	0x200
#define RESET_BANKS	17

static const struct {
	udi_ubit8_t	lines;		/* the bits that are one */
	udi_boolean_t	fixed;		/* consumers may only look */
} resets[RESET_BANKS] = {
	{ 0x01, TRUE },			/* the whole chip */
	{ 0x01, TRUE },			/* memory */
	{ 0x01, TRUE },			/* interconnect */
	{ 0x01, FALSE },		/* 96 DMA controller */
	{ 0x03, FALSE },		/* 128 USB */
	{ 0xF3, FALSE },		/* 160 Ethernet */
	{ 0x33, FALSE },		/* 192 SD/MMC */
	{ 0x0F, FALSE },		/* 224 SPI */
	{ 0x0F, FALSE },		/* 256 CAN */
	{ 0x03, FALSE },		/* 288 I2C */
	{ 0x0F, FALSE },		/* 320 UART */
	{ 0x01, FALSE },		/* 352 GPIO */
	{ 0x03, FALSE },		/* 384 flash */
	{ 0x03, FALSE },		/* 416 static memory */
	{ 0x01, TRUE },			/* 448 on-chip memory */
	{ 0x00, TRUE },
	{ 0x0F, FALSE }			/* 512 programmable logic */
};

#endif
