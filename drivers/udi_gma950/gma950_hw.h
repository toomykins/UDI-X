/*
 * drivers/udi_gma950/gma950_hw.h -- Intel GMA 950 (945G/GM/GSE, "gen3")
 * display registers used by udi_gma950.
 *
 * Offsets into MMADR (BAR0) and bit definitions as published in Intel's
 * "Intel 945 Express Chipset Family Programmer's Reference Manual,
 * Volume 3: Display Registers" and as used by the MIT-licensed i915 /
 * inteldrm code (i915_reg.h); see PROVENANCE.md.  Names follow i915's
 * where one exists, so the two can be compared.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */
#ifndef GMA950_HW_H
#define GMA950_HW_H

/* ---- PCI configuration (IGD, device 2 function 0) --------------------- */
#define GMA_CFG_ID		0x00
#define GMA_CFG_SUBSYS		0x2C
#define GMA_CFG_GGC		0x52	/* GMCH graphics control */
#define   GGC_GMS_SHIFT		4	/* bits 6:4 graphics mode select */
#define   GGC_GMS_MASK		7
#define GMA_CFG_BSM		0x5C	/* base of stolen memory */
#define GMA_CFG_LBPC		0xF4	/* legacy backlight control */

/* ---- GMBUS (DDC) -------------------------------------------------------- */
#define GMBUS0			0x5100	/* clock/port select */
#define   GMBUS_PIN_VGADDC	2
#define   GMBUS_PIN_PANEL	3
#define GMBUS1			0x5104	/* command/status */
#define   GMBUS_SW_CLR_INT	(1UL << 31)
#define   GMBUS_SW_RDY		(1UL << 30)
#define   GMBUS_CYCLE_STOP	(1UL << 27)
#define   GMBUS_CYCLE_INDEX	(1UL << 26)
#define   GMBUS_CYCLE_WAIT	(1UL << 25)
#define   GMBUS_COUNT_SHIFT	16
#define   GMBUS_INDEX_SHIFT	8
#define   GMBUS_SLAVE_READ	1UL
#define GMBUS2			0x5108	/* status */
#define   GMBUS_HW_WAIT_PHASE	(1UL << 14)
#define   GMBUS_HW_RDY		(1UL << 11)
#define   GMBUS_SATOER		(1UL << 10)	/* slave NAK / timeout */
#define   GMBUS_ACTIVE		(1UL << 9)
#define GMBUS3			0x510C	/* data buffer */
#define DDC_ADDR		0x50

/* ---- PLLs --------------------------------------------------------------- */
#define DPLL_A			0x6014
#define DPLL_B			0x6018
#define   DPLL_VCO_ENABLE	(1UL << 31)
#define   DPLL_VGA_MODE_DIS	(1UL << 28)
#define   DPLLB_MODE_DAC_SERIAL	(1UL << 26)
#define   DPLLB_MODE_LVDS	(2UL << 26)
#define   DPLL_P2_SHIFT		24	/* DAC: 0 /10, 1 /5; LVDS: 0 /14, 1 /7 */
#define   DPLL_P1_SHIFT		16	/* one-hot: bit (p1 - 1) */
#define   PLL_REF_INPUT_DREFCLK	(0UL << 13)	/* 96 MHz */
#define   PLL_REF_INPUT_MASK	(3UL << 13)
#define   PLLB_REF_INPUT_SSC	(3UL << 13)	/* LVDS spread spectrum */
#define FPA0			0x6040
#define FPA1			0x6044
#define FPB0			0x6048
#define FPB1			0x604C
#define   FP_N_SHIFT		16
#define   FP_M1_SHIFT		8

/* ---- pipe timing (pipe B = pipe A + 0x1000) ------------------------------ */
#define HTOTAL_A		0x60000
#define HBLANK_A		0x60004
#define HSYNC_A			0x60008
#define VTOTAL_A		0x6000C
#define VBLANK_A		0x60010
#define VSYNC_A			0x60014
#define PIPEASRC		0x6001C
#define PIPE_TIMING_STRIDE	0x1000

/* ---- ports ---------------------------------------------------------------- */
#define ADPA			0x61100	/* analog (VGA) port */
#define   ADPA_DAC_ENABLE	(1UL << 31)
#define   ADPA_PIPE_B_SELECT	(1UL << 30)
#define   ADPA_DPMS_OFF		(3UL << 10)
#define   ADPA_VSYNC_ACTIVE_HIGH (1UL << 4)
#define   ADPA_HSYNC_ACTIVE_HIGH (1UL << 3)
#define PGTBL_CTL		0x02020	/* GTT physical base | enable */
#define PORT_HOTPLUG_EN		0x61110
#define   CRT_HOTPLUG_INT_EN	(1UL << 9)
#define   CRT_HOTPLUG_FORCE_DETECT (1UL << 3)
#define PORT_HOTPLUG_STAT	0x61114
#define   CRT_HOTPLUG_INT_STATUS (1UL << 11)
#define   CRT_HOTPLUG_MONITOR_SHIFT 8	/* 3 colour, 2 mono, 0 none */
#define LVDS			0x61180
#define   LVDS_PORT_EN		(1UL << 31)
#define   LVDS_PIPEB_SELECT	(1UL << 30)
#define   LVDS_VSYNC_POLARITY	(1UL << 21)	/* set: active low */
#define   LVDS_HSYNC_POLARITY	(1UL << 20)
#define   LVDS_BORDER_ENABLE	(1UL << 15)
#define   LVDS_A0A2_CLKA_POWER_UP (3UL << 8)
#define   LVDS_A3_POWER_UP	(3UL << 6)	/* 24-bit panel */
#define   LVDS_CLKB_POWER_UP	(3UL << 4)	/* dual channel */
#define   LVDS_B0B3_POWER_UP	(3UL << 2)

/* ---- panel power and backlight ------------------------------------------- */
#define PP_STATUS		0x61200
#define   PP_ON			(1UL << 31)
#define PP_CONTROL		0x61204
#define   POWER_TARGET_ON	(1UL << 0)
#define   PANEL_UNLOCK_MASK	(0xFFFFUL << 16)
#define   PANEL_UNLOCK_REGS	(0xABCDUL << 16)	/* PLL/pipe writable */
#define BLC_PWM_CTL		0x61254
#define   BLM_LEGACY_MODE	(1UL << 16)
#define   BLC_FREQ_SHIFT	17	/* modulation frequency: 31:17 */
#define   BLC_DUTY_MASK		0xFFFEUL /* duty cycle, bits 15:1 */

/* ---- pipe configuration, status, frame counter ---------------------------- */
#define PIPEACONF		0x70008
#define PIPEBCONF		0x71008
#define   PIPECONF_ENABLE	(1UL << 31)
/* no pipe-active bit on the 945 (gen4's bit 30 reads 0 on the 901) */
#define PIPEAFRAMEHIGH		0x70040	/* frame count 23:8 in bits 15:0 */
#define PIPEAFRAMEPIXEL		0x70044	/* frame count 7:0 in bits 31:24 */
#define PIPE_STRIDE		0x1000	/* pipe B registers: + 0x1000 */

/* ---- display planes ------------------------------------------------------ */
#define DSPACNTR		0x70180
#define DSPBCNTR		0x71180
#define   DISPLAY_PLANE_ENABLE	(1UL << 31)
#define   DISPPLANE_16BPP	(5UL << 26)	/* RGB565 */
#define   DISPPLANE_32BPP_NO_ALPHA (6UL << 26)	/* xRGB8888 */
#define   DISPPLANE_SEL_PIPE_B	(1UL << 24)
#define DSPAADDR		0x70184	/* base; write arms the update */
#define DSPASTRIDE		0x70188
#define DSPAPOS			0x7018C
#define DSPASIZE		0x70190
#define PLANE_STRIDE		0x1000	/* plane B: + 0x1000 */

#define VGACNTRL		0x71400
/* the VGA sequencer, memory-mapped at its I/O address in MMADR */
#define VGA_SEQ_I		0x003C4
#define VGA_SEQ_D		0x003C5
#define   VGA_SR01_SCREEN_OFF	(1UL << 5)
#define VGA_MSR_WRITE		0x003C2
#define VGA_MSR_READ		0x003CC
#define   VGA_MSR_MEM_EN	(1UL << 1)
#define PFIT_CONTROL		0x61230
#define   PFIT_ENABLE		(1UL << 31)
/* diagnostics only (i915 names); read, and PIPEBSTAT's write-1-to-clear
 * underrun bit written */
#define CURACNTR		0x70080
#define CURBCNTR		0x700C0
#define DSPARB			0x70030
#define FW_BLC			0x020D8
#define FW_BLC2			0x020DC
#define FW_BLC_SELF		0x020E0
#define OVADD			0x30000
#define PIPEBSTAT		0x71024
#define   PIPE_FIFO_UNDERRUN	(1UL << 31)
#define   VGA_DISP_DISABLE	(1UL << 31)

/* ---- gen3 (i9xx) PLL limits, 96 MHz reference, kHz -------------------- */
#define GMA_REFCLK		96000UL
#define GMA_VCO_MIN		1400000UL
#define GMA_VCO_MAX		2800000UL
#define GMA_DOT_MIN		20000UL
#define GMA_DOT_MAX		400000UL
#define GMA_N_MIN		1	/* register values: divider is N + 2 */
#define GMA_N_MAX		6
#define GMA_M_MIN		70
#define GMA_M_MAX		120
#define GMA_M1_MIN		8
#define GMA_M1_MAX		18
#define GMA_M2_MIN		3
#define GMA_M2_MAX		7
#define GMA_P1_MIN		1
#define GMA_P1_MAX		8
/* DAC: P 5..80, P2 10 below 200 MHz else 5; LVDS: P 7..98, P2 14 single
 * channel, 7 dual (dual above 112 MHz) */

#endif /* GMA950_HW_H */
