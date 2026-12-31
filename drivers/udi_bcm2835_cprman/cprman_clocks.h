/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The clocks of the BCM2835's clock manager. PROVENANCE.md has the sources. The
 * numbers of the clocks are those of the device tree binding.
 */
#ifndef CPRMAN_CLOCKS_H
#define CPRMAN_CLOCKS_H

/* What a clock is. The last three are clock generators, which differ in the
 * sources that they can choose. */
enum { K_NONE, K_PLL, K_CHANNEL, K_IMAGE, K_OSC, K_PER, K_CORE };

/* Generators that this driver only reports: somebody depends on them who has
 * no channel to this driver. */
#define F_FIXED		0x01
/* The fraction comes from a noise shaper, which wants a divider of 2 or more */
#define F_MASH		0x02
#define F_TENTH		0x04	/* a channel with a divider of 10 behind it */

/* The PLLs, in the order of their tables */
enum { PLLA, PLLB, PLLC, PLLD, PLLH, N_PLLS };

typedef struct {
	udi_ubit16_t	cm, ctrl, ana1, frac;	/* registers */
	udi_ubit16_t	prediv;		/* bit in ana1: the feedback is halved first */
	udi_ubit8_t	lock;		/* bit in CM_LOCK */
} pll_t;

static const pll_t plls[N_PLLS] = {
	{ 0x104, 0x1100, 0x1014, 0x1200, 1 << 14, 8 },
	{ 0x170, 0x11E0, 0x10F4, 0x12E0, 1 << 14, 9 },
	{ 0x108, 0x1120, 0x1034, 0x1220, 1 << 14, 10 },
	{ 0x10C, 0x1140, 0x1054, 0x1240, 1 << 14, 11 },
	{ 0x110, 0x1160, 0x1074, 0x1260, 1 << 11, 12 }
};

/*
 *			PLL		channel			generator
 * a			its index	its PLL			bits of the divider
 * b			-		hold bit in CM_PLLx	bits of its fraction
 * reg			-		divider register	control, then divider
 */
typedef struct {
	udi_ubit8_t	kind, flags, a, b;
	udi_ubit16_t	reg;
} clock_t;

#define PLL(n)			{ K_PLL, 0, n, 0, 0 }
#define CHANNEL(n, reg, hold)	{ K_CHANNEL, 0, n, hold, reg }
#define TENTH(n, reg)		{ K_CHANNEL, F_TENTH, n, 0, reg }

/* numbers used by the driver */
#define C_PLLA_CORE	5
#define C_PLLC_CORE0	8
#define C_PLLD_CORE	12
#define C_PLLH_AUX	15
#define C_VPU		20

static const clock_t clocks[] = {
	PLL(PLLA), PLL(PLLB), PLL(PLLC), PLL(PLLD), PLL(PLLH),
	/* 5 */
	CHANNEL(PLLA, 0x1400, 1 << 5),		/* core */
	CHANNEL(PLLA, 0x1500, 1 << 7),		/* per */
	CHANNEL(PLLB, 0x13E0, 1 << 1),		/* arm */
	CHANNEL(PLLC, 0x1620, 1 << 1),		/* core0 */
	CHANNEL(PLLC, 0x1420, 1 << 3),		/* core1 */
	/* 10 */
	CHANNEL(PLLC, 0x1320, 1 << 5),		/* core2 */
	CHANNEL(PLLC, 0x1520, 1 << 7),		/* per */
	CHANNEL(PLLD, 0x1440, 1 << 5),		/* core */
	CHANNEL(PLLD, 0x1540, 1 << 7),		/* per */
	TENTH(PLLH, 0x1460),			/* rcal */
	/* 15 */
	CHANNEL(PLLH, 0x1360, 0),		/* aux */
	TENTH(PLLH, 0x1560),			/* pix */
	{ K_OSC, F_FIXED, 6, 12, 0x0E8 },	/* the system timer */
	{ K_OSC, F_FIXED, 4, 0, 0x090 },	/* OTP */
	{ K_PER, 0, 10, 12, 0x0F0 },		/* UART */
	/* 20 */
	{ K_CORE, F_FIXED, 12, 8, 0x008 },	/* VPU, and all the buses */
	{ K_CORE, 0, 4, 8, 0x038 },		/* V3D */
	{ K_CORE, 0, 4, 8, 0x030 },		/* ISP */
	{ K_CORE, 0, 4, 8, 0x028 },		/* H264 */
	{ K_PER, 0, 4, 0, 0x0F8 },		/* VEC */
	/* 25 */
	{ K_PER, 0, 4, 8, 0x088 },		/* HSM */
	{ K_CORE, F_FIXED, 6, 0, 0x1A8 },	/* SDRAM */
	{ K_OSC, 0, 5, 0, 0x0E0 },		/* TSENS */
	{ K_PER, 0, 4, 8, 0x1C0 },		/* EMMC */
	{ K_IMAGE, 0, 0, 0, 0x020 },		/* PERI_IMAGE, a gate behind VPU */
	/* 30 */
	{ K_PER, F_MASH, 12, 12, 0x0A0 },	/* PWM */
	{ K_PER, F_MASH, 12, 12, 0x098 },	/* PCM */
	CHANNEL(PLLA, 0x1300, 1 << 1),		/* dsi0 */
	CHANNEL(PLLA, 0x1600, 1 << 3),		/* ccp2 */
	CHANNEL(PLLD, 0x1340, 1 << 1),		/* dsi0 */
	/* 35 */
	CHANNEL(PLLD, 0x1640, 1 << 3),		/* dsi1 */
	{ K_PER, 0, 4, 0, 0x1B8 },		/* AVEO */
	{ K_PER, 0, 5, 0, 0x168 },		/* DFT */
	{ K_PER, F_MASH, 12, 12, 0x070 },	/* GP0 */
	{ K_PER, F_MASH, 12, 12, 0x078 },	/* GP1 */
	/* 40 */
	{ K_PER, 0, 12, 12, 0x080 },		/* GP2 */
	{ K_PER, F_MASH, 12, 12, 0x0A8 },	/* SLIM */
	{ K_PER, 0, 4, 8, 0x0B0 },		/* SMI */
	{ K_OSC, 0, 6, 0, 0x0C8 },		/* TEC */
	{ K_PER, 0, 4, 8, 0x068 },		/* DPI */
	/* 45 */
	{ K_PER, 0, 4, 8, 0x040 },		/* CAM0 */
	{ K_PER, 0, 4, 8, 0x048 },		/* CAM1 */
	{ K_PER, 0, 4, 8, 0x058 },		/* DSI0E */
	{ K_PER, 0, 4, 8, 0x158 },		/* DSI1E */
	/* The byte clocks of the DSI ports come from the ports. */
	{ K_NONE, 0, 0, 0, 0 }, { K_NONE, 0, 0, 0, 0 }
};

/* The sources from 4 on, by the number of the clock */
#define SOURCES		6
#define NO_SOURCE	0xFF
static const udi_ubit8_t per_sources[SOURCES] = {
	6, 11, 13, C_PLLH_AUX, NO_SOURCE, NO_SOURCE
};
static const udi_ubit8_t core_sources[SOURCES] = {
	C_PLLA_CORE, C_PLLC_CORE0, C_PLLD_CORE, C_PLLH_AUX, 9, 10
};

#endif
