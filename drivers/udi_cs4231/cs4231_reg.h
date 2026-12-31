/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* drivers/udi_cs4231/cs4231_reg.h -- registers of the Crystal CS4231 family,
 * for any bus. Volumes are attenuations. */
#ifndef CS4231_REG_H
#define CS4231_REG_H

/* direct registers, in this order on every bus */
#define CS_INDEX	0
#define  INDEX_INIT	0x80		/* read: it does not listen now */
#define  INDEX_MCE	0x40		/* I8 and I9 may change */
#define CS_DATA		1
#define CS_STATUS	2		/* write: acknowledge all interrupts */
#define  STATUS_INT	0x01

/* indirect registers. Pairs are left, right. */
#define I_ADC		0
#define I_AUX1		2
#define I_AUX2		4
#define  INPUT_MUTED	0x88
#define I_DAC		6		/* bits 0 to 5: 1.5 dB each */
#define  DAC_MUTED	0x80
#define I_FORMAT	8		/* playback. Bit 0 to 3: the rate */
#define  FORMAT_STEREO	0x10
#define  FORMAT_U8	0x00
#define  FORMAT_S16	0x40
#define  FORMAT_S16_BE	0xC0
#define I_CONFIG	9
#define  CONFIG_PEN	0x01		/* playback runs */
#define  CONFIG_ACAL	0x08		/* calibrate when MCE is cleared */
#define I_PIN		10
#define  PIN_IEN	0x02		/* the interrupt line works */
#define I_ERROR		11
#define  ERROR_ACI	0x20		/* it calibrates */
#define I_MODE		12
#define  MODE_2		0x40		/* there are registers above 15 */
#define I_LOOPBACK	13
#define I_COUNT_HIGH	14		/* playback: frames less one */
#define I_COUNT_LOW	15
#define I_FEATURE1	16
#define  FEATURE1_DACZ	0x01		/* silence after an underrun */
#define  FEATURE1_OLB	0x80		/* line level of 2.8 V */
#define I_LINE		18
#define I_FEATURE_STAT	24
#define  STAT_PI	0x10		/* playback interrupt */
#define I_VERSION	25
#define  VERSION_MASK	0xE7
#define  VERSION_CS4231	0x80
#define  VERSION_CS4231A 0xA0
#define I_MONO		26
#define  MONO_MUTED	0xC0		/* input and output */

#endif
