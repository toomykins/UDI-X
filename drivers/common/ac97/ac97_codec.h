/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/common/ac97/ac97_codec.h -- the primary AC'97 codec behind a
 * udi_x_audio provider: how to bring it up, and its volume, mute and input
 * controls. Shared by udi_ac97, udi_via82xx and udi_aaci in drivers/. Not a UDI
 * module: each driver compiles ac97_codec.c into its own. C90, no globals.
 *
 * How a codec register is reached is the controller's business. This code
 * only says which access comes next and what a value means:
 *
 *   ac97_bring()     call it once with 0. On AC97_ACCESS do the access in
 *                    how, reg and val, then call again with the register's
 *                    content. On AC97_AGAIN do the same access after a pause.
 *                    AC97_READY ends it: everything is muted at 0 dB, and
 *                    each converter runs at 48 kHz.
 *   ac97_control_*   what control IDs of the client mean. The driver writes
 *                    the value from ac97_control_new(), reads it back and
 *                    stores it with ac97_control_store().
 *
 * Define UDI_X_AUDIO_VERSION and include udi_x_audio.h first.
 */
#ifndef AC97_CODEC_H
#define AC97_CODEC_H

/* ---- registers, all 16 bits ---------------------------------------------- */

#define AC97_RESET		0x00
#define AC97_MASTER		0x02
#define AC97_PCM_OUT		0x18
#define AC97_REC_SELECT		0x1A
#define AC97_REC_GAIN		0x1C
#define  AC97_MUTE		0x8000
#define AC97_POWER		0x26
#define  AC97_POWER_READY	0x000F	/* ADC, DAC, mixer, reference */
#define AC97_EXT_ID		0x28
#define AC97_EXT_CTL		0x2A
#define  AC97_EXT_VRA		0x0001	/* variable rate audio */
#define AC97_DAC_RATE		0x2C
#define AC97_ADC_RATE		0x32
#define AC97_VENDOR1		0x7C
#define AC97_VENDOR2		0x7E

/* ---- controls -------------------------------------------------------------- */

/* The converters, also the endpoints of the driver. */
#define AC97_DAC	0
#define AC97_ADC	1

/* The IDs of the controls. A driver without capture has the first four. */
enum { AC97_CTL_MASTER, AC97_CTL_MASTER_MUTE, AC97_CTL_PCM, AC97_CTL_PCM_MUTE,
       AC97_PLAY_CONTROLS, AC97_CTL_GAIN = AC97_PLAY_CONTROLS,
       AC97_CTL_GAIN_MUTE, AC97_CTL_INPUT, AC97_CONTROLS };

/* Terminal 0 must be the output. An input's ID is its Record Select code + 1. */
#define AC97_T_OUT	0

/* ---- the codec -------------------------------------------------------------- */

enum { AC97_READ, AC97_WRITE, AC97_SET };	/* SET: write and read back */
enum { AC97_ACCESS, AC97_AGAIN, AC97_READY, AC97_ABSENT };

typedef struct {
	udi_ubit8_t	converters;	/* set by the driver: 1 DAC, 2 and ADC */
	udi_ubit8_t	step, rate;	/* bringing it up */

	udi_ubit8_t	how;		/* the next access */
	udi_ubit16_t	reg, val;

	udi_ubit32_t	id;		/* vendor ID */
	udi_boolean_t	vra;		/* it has rate registers */
	udi_ubit32_t	rates[2];	/* what the converters take, UDI_X_AUDIO_RATE_* */
	udi_ubit8_t	master_max;	/* 31 or 63 steps */
	udi_ubit16_t	shadow[AC97_CONTROLS];	/* a register, at its first control */
} ac97_codec_t;

int ac97_bring(ac97_codec_t *c, udi_ubit16_t val);

/* The UDI_X_AUDIO_RATE_* bit of a rate, or 0. */
udi_ubit32_t ac97_rate_bit(udi_ubit32_t hz);

/* Whether a request for a control that the driver has can be done: UDI_OK or
 * the answer. inputs is the set of input terminals, a bit for each ID. */
udi_status_t ac97_control_check(const udi_x_audio_control_cb_t *cb, udi_ubit32_t inputs);
/* Fill in INFO. */
void ac97_control_info(const ac97_codec_t *c, udi_x_audio_control_cb_t *cb);
/* The register of a control, and what SET has to write there. */
udi_ubit16_t ac97_control_reg(udi_ubit16_t id);
udi_ubit16_t ac97_control_new(const ac97_codec_t *c, const udi_x_audio_control_cb_t *cb);
/* The register's content now: remember it and fill in the values. */
void ac97_control_store(ac97_codec_t *c, udi_x_audio_control_cb_t *cb, udi_ubit16_t val);

#endif
