/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Registers of the Silicon Motion SM501, from its databook (version B-1).
 * Offsets are from the start of the register space, which is the second BAR on
 * PCI. All are 32 bits wide except those of the I2C master, which take bytes.
 */
#ifndef SM501_HW_H
#define SM501_HW_H

#define PCI_ID_SM501	0x0501126FUL
#define PCI_BARS	0x10

/* ---- system configuration, chapter 2 ----------------------------------------- */

#define SYSTEM_CONTROL	0x000
#define  SYS_DPMS(n)	((udi_ubit32_t)(n) << 30)	/* VESA's level: 1 no hsync, 2 no vsync */
#define  SYS_PANEL_FLIP	0x00800000UL	/* read only: a new address waits */
#define  SYS_CRT_FLIP	0x00020000UL
#define  SYS_CRT_OFF	0x00000004UL	/* its pins are not driven */
#define  SYS_PANEL_OFF	0x00000001UL
#define MISC_CONTROL	0x004
#define  MISC_DAC_OFF	0x00001000UL
#define GPIO63_32_CTL	0x00C
#define  GPIO_I2C	0x0000C000UL	/* pins 46 and 47 are SCL and SDA */
#define DRAM_CONTROL	0x010
#define  DRAM_SIZE(v)	((v) >> 13 & 7)
#define CURRENT_GATE	0x038
#define  GATE_DISPLAY	0x00000004UL
#define  GATE_GPIO	0x00000040UL	/* also PWM and I2C */
#define CURRENT_CLOCK	0x03C
#define MODE_GATE(n)	(0x040 + 8 * (n))	/* of power mode 0 or 1 */
#define MODE_CLOCK(n)	(0x044 + 8 * (n))
#define POWER_MODE	0x054
#define DEVICE_ID	0x060
#define  ID_MASK	0xFFFF0000UL
#define  ID_SM501	0x05010000UL
#define MISC_TIMING	0x068
#define  PLL2_MHZ(v)	((7 - ((v) >> 4 & 3)) * 48)

/* A clock's field: three bits of shift, the odd divider, and which PLL. The
 * pixel clock is half of the clock that they select. */
#define PLL1_MHZ	288
#define DIV_BY_3	0x08
#define DIV_BY_5	0x10		/* panel only */

/* ---- I2C master, chapter 9 ------------------------------------------------------ */

#define I2C_COUNT	0x10040		/* bytes - 1 */
#define I2C_CONTROL	0x10041
#define  I2C_ENABLE	0x01
#define  I2C_START	0x04		/* or else stop */
#define I2C_STATUS	0x10042		/* write 0 to clear an error */
#define  I2C_ERROR	0x04
#define  I2C_COMPLETE	0x08
#define I2C_ADDRESS	0x10043
#define I2C_DATA	0x10044
#define I2C_FIFO	16

/* ---- display controller, chapter 5 ------------------------------------------------- */

#define DC		0x80000

/* The panel and the CRT have the same registers in other places. */
#define DC_PANEL	(DC + 0x000)
#define DC_CRT		(DC + 0x200)
#define  DC_8BPP	0x00000000UL
#define  DC_16BPP	0x00000001UL
#define  DC_32BPP	0x00000002UL
#define  DC_PLANE	0x00000004UL
#define  DC_TIMING	0x00000100UL
#define  DC_HSYNC_LOW	0x00001000UL
#define  DC_VSYNC_LOW	0x00002000UL
#define  DC_FIFO	0x00010000UL	/* ask for data when 3 entries are empty */
#define  CRT_OWN_DATA	0x00000200UL	/* or else that of the panel */
#define  CRT_BLANK	0x00000400UL
#define  CRT_VSYNC	0x00000800UL	/* read only */
#define  PANEL_VDD	0x01000000UL
#define  PANEL_SIGNALS	0x02000000UL
#define  PANEL_BIAS	0x04000000UL
#define  PANEL_ENABLE	0x08000000UL
#define  PANEL_POWER	0x0F000000UL
#define  PANEL_WIRING	0x00FC4000UL	/* its kind and clock edge */

#define PANEL_PANNING	(DC + 0x004)
#define PANEL_WIDTH	(DC + 0x014)
#define PANEL_HEIGHT	(DC + 0x018)
#define PANEL_TOP_LEFT	(DC + 0x01C)
#define PANEL_BOTTOM_RIGHT (DC + 0x020)
/* the planes above the panel's */
#define VIDEO_CONTROL	(DC + 0x040)
#define VIDEO_ALPHA	(DC + 0x080)
#define ALPHA_CONTROL	(DC + 0x100)

/* in the FB address registers */
#define FB_FLIP		0x80000000UL
#define FB_ADDRESS	0x03FFFFF0UL

/* from the timing's first register */
#define H_TOTAL		0x0		/* displayed, and total << 16, both - 1 */
#define H_SYNC		0x4		/* start - 1, and width << 16 */
#define V_TOTAL		0x8
#define V_SYNC		0xC

#define REGS_LEN	(DC + 0x1000)

#endif
