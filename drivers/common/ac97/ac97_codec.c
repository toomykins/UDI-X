/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* drivers/common/ac97/ac97_codec.c -- see ac97_codec.h. */

#define UDI_VERSION		0x101
#define UDI_X_AUDIO_VERSION	0x091
#include <udi.h>
#include <udi_x_audio.h>
#include "ac97_codec.h"

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))
#define STEP		384		/* 1.5 dB */

static const struct {
	udi_ubit8_t	reg, tkind, target;
	udi_ubit16_t	usage;
	/* volumes: field value 0, in dB steps, and the largest field value;
	 * attenuations count down from the first, gains up */
	udi_sbit16_t	first;
	udi_ubit8_t	largest, gain;
} controls[AC97_CONTROLS] = {
	/* the master volume may have 63 steps, see S_WIDTH */
	{ AC97_MASTER, UDI_X_AUDIO_TGT_TERMINAL, AC97_T_OUT, UDI_X_AUDIO_CU_VOLUME, 0, 31, 0 },
	{ AC97_MASTER, UDI_X_AUDIO_TGT_TERMINAL, AC97_T_OUT, UDI_X_AUDIO_CU_MUTE, 0, 0, 0 },
	{ AC97_PCM_OUT, UDI_X_AUDIO_TGT_ENDPOINT, AC97_DAC, UDI_X_AUDIO_CU_VOLUME, 8, 31, 0 },
	{ AC97_PCM_OUT, UDI_X_AUDIO_TGT_ENDPOINT, AC97_DAC, UDI_X_AUDIO_CU_MUTE, 0, 0, 0 },
	{ AC97_REC_GAIN, UDI_X_AUDIO_TGT_ENDPOINT, AC97_ADC, UDI_X_AUDIO_CU_VOLUME, 0, 15, 1 },
	{ AC97_REC_GAIN, UDI_X_AUDIO_TGT_ENDPOINT, AC97_ADC, UDI_X_AUDIO_CU_MUTE, 0, 0, 0 },
	{ AC97_REC_SELECT, UDI_X_AUDIO_TGT_ENDPOINT, AC97_ADC, UDI_X_AUDIO_CU_INPUT_SELECT, 0, 0, 0 }
};

static const struct {
	udi_ubit16_t	hz;
	udi_ubit32_t	bit;
} rates[] = {
	{ 8000, UDI_X_AUDIO_RATE_8000 }, { 11025, UDI_X_AUDIO_RATE_11025 },
	{ 16000, UDI_X_AUDIO_RATE_16000 }, { 22050, UDI_X_AUDIO_RATE_22050 },
	{ 32000, UDI_X_AUDIO_RATE_32000 }, { 44100, UDI_X_AUDIO_RATE_44100 },
	{ 48000, UDI_X_AUDIO_RATE_48000 }	/* last: the converters stay there */
};

udi_ubit32_t
ac97_rate_bit(udi_ubit32_t hz)
{
	unsigned i;

	for (i = 0; i < NELEM(rates); i++)
		if (rates[i].hz == hz)
			return rates[i].bit;
	return 0;
}

/* ---- bringing it up --------------------------------------------------------- */

enum { S_START, S_RESET, S_POWER, S_VENDOR1, S_VENDOR2, S_EXT_ID, S_VRA, S_VRA_SET,
       S_RATE, S_WIDTH, S_MASTER, S_PCM, S_GAIN, S_SELECT };

static int
next(ac97_codec_t *c, int step, int how, udi_ubit16_t reg, udi_ubit16_t val)
{
	c->step = (udi_ubit8_t)step;
	c->how = (udi_ubit8_t)how;
	c->reg = reg;
	c->val = val;
	return AC97_ACCESS;
}

/* Try each rate on each converter. */
static int
next_rate(ac97_codec_t *c)
{
	return next(c, S_RATE, AC97_SET, c->rate % c->converters == AC97_DAC ?
		    AC97_DAC_RATE : AC97_ADC_RATE, rates[c->rate / c->converters].hz);
}

/* A codec with 31 steps does not keep the sixth bit. */
static int
next_width(ac97_codec_t *c)
{
	return next(c, S_WIDTH, AC97_SET, AC97_MASTER, AC97_MUTE | 0x2020);
}

/* The access of the step has given val. */
int
ac97_bring(ac97_codec_t *c, udi_ubit16_t val)
{
	switch (c->step) {
	case S_START:
		return next(c, S_RESET, AC97_WRITE, AC97_RESET, 0);
	case S_RESET:
		return next(c, S_POWER, AC97_READ, AC97_POWER, 0);
	case S_POWER:
		if ((val & AC97_POWER_READY) != AC97_POWER_READY)
			return AC97_AGAIN;
		return next(c, S_VENDOR1, AC97_READ, AC97_VENDOR1, 0);
	case S_VENDOR1:
		c->id = (udi_ubit32_t)val << 16;
		return next(c, S_VENDOR2, AC97_READ, AC97_VENDOR2, 0);
	case S_VENDOR2:
		c->id |= val;
		if (c->id == 0 || c->id == 0xFFFFFFFFUL)
			return AC97_ABSENT;
		return next(c, S_EXT_ID, AC97_READ, AC97_EXT_ID, 0);
	case S_EXT_ID:
		c->vra = (val & AC97_EXT_VRA) != 0;
		if (c->vra)
			return next(c, S_VRA, AC97_READ, AC97_EXT_CTL, 0);
		c->rates[AC97_DAC] = c->rates[AC97_ADC] = UDI_X_AUDIO_RATE_48000;
		return next_width(c);
	case S_VRA:
		return next(c, S_VRA_SET, AC97_SET, AC97_EXT_CTL,
			    (udi_ubit16_t)(val | AC97_EXT_VRA));
	case S_VRA_SET:
		c->rate = 0;
		return next_rate(c);
	case S_RATE:
		/* A converter that cannot do a rate shows another one. */
		if (c->val == val)
			c->rates[c->rate % c->converters] |= rates[c->rate / c->converters].bit;
		if (++c->rate < NELEM(rates) * c->converters)
			return next_rate(c);
		return next_width(c);
	case S_WIDTH:
		c->master_max = (val & 0x2020) == 0x2020 ? 63 : 31;
		/* As after the codec's reset: muted, and 0 dB. */
		return next(c, S_MASTER, AC97_SET, AC97_MASTER, AC97_MUTE);
	case S_MASTER:
		c->shadow[AC97_CTL_MASTER] = val;
		return next(c, S_PCM, AC97_SET, AC97_PCM_OUT, AC97_MUTE | 0x0808);
	case S_PCM:
		c->shadow[AC97_CTL_PCM] = val;
		if (c->converters == 1)
			return AC97_READY;
		return next(c, S_GAIN, AC97_SET, AC97_REC_GAIN, AC97_MUTE);
	case S_GAIN:
		c->shadow[AC97_CTL_GAIN] = val;
		return next(c, S_SELECT, AC97_SET, AC97_REC_SELECT, 0);
	default:			/* S_SELECT */
		c->shadow[AC97_CTL_INPUT] = val;
		return AC97_READY;
	}
}

/* ---- controls --------------------------------------------------------------- */

/* The first control of a register has its shadow. */
static int
shadow_of(int id)
{
	return id == AC97_CTL_INPUT ? id : id & ~1;
}

static udi_sbit32_t
largest(const ac97_codec_t *c, int id)
{
	return id == AC97_CTL_MASTER ? c->master_max : controls[id].largest;
}

static udi_sbit32_t
to_db(int id, unsigned field)
{
	return controls[id].gain ? (udi_sbit32_t)field * STEP :
	       (controls[id].first - (udi_sbit32_t)field) * STEP;
}

static unsigned
from_db(const ac97_codec_t *c, int id, udi_sbit32_t v)
{
	udi_sbit32_t top = largest(c, id);
	udi_sbit32_t lo = controls[id].gain ? 0 : to_db(id, (unsigned)top);
	udi_sbit32_t hi = controls[id].gain ? top * STEP : to_db(id, 0);

	v = v < lo ? lo : v > hi ? hi : v;
	v = controls[id].gain ? v : hi - v;	/* now 0 or more */
	return (unsigned)((v + STEP / 2) / STEP);
}

static void
values(const ac97_codec_t *c, udi_x_audio_control_cb_t *cb)
{
	udi_ubit16_t v = c->shadow[shadow_of(cb->id)];
	unsigned mask = cb->id == AC97_CTL_MASTER ? 0x3F : 0x1F;
	int i;

	for (i = 0; i < UDI_X_AUDIO_CH_MAX; i++)
		cb->value[i] = 0;
	switch (controls[cb->id].usage) {
	case UDI_X_AUDIO_CU_VOLUME:
		cb->value[0] = to_db(cb->id, (unsigned)v >> 8 & mask);
		cb->value[1] = to_db(cb->id, v & mask);
		break;
	case UDI_X_AUDIO_CU_MUTE:
		cb->value[0] = (v & AC97_MUTE) != 0;
		break;
	default:
		cb->value[0] = (v & 7) + 1;
	}
}

udi_status_t
ac97_control_check(const udi_x_audio_control_cb_t *cb, udi_ubit32_t inputs)
{
	if (cb->op > UDI_X_AUDIO_CTL_SET)
		return UDI_STAT_NOT_SUPPORTED;
	if (cb->op != UDI_X_AUDIO_CTL_INFO && cb->first_channel != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (cb->op == UDI_X_AUDIO_CTL_SET && cb->id == AC97_CTL_INPUT &&
	    (cb->value[0] <= AC97_T_OUT || cb->value[0] > 31 ||
	     !(inputs >> cb->value[0] & 1)))
		return UDI_STAT_NOT_UNDERSTOOD;
	return UDI_OK;
}

void
ac97_control_info(const ac97_codec_t *c, udi_x_audio_control_cb_t *cb)
{
	int id = cb->id;

	cb->usage = controls[id].usage;
	cb->target_kind = controls[id].tkind;
	cb->target = controls[id].target;
	cb->flags = UDI_X_AUDIO_CF_READ | UDI_X_AUDIO_CF_WRITE;
	cb->n_values = 1;
	cb->min = 0;
	cb->max = cb->step = 1;
	cb->label_msg = cb->reserved = 0;
	switch (cb->usage) {
	case UDI_X_AUDIO_CU_VOLUME:
		cb->type = UDI_X_AUDIO_CT_DB;
		cb->flags |= UDI_X_AUDIO_CF_PER_CHANNEL;
		cb->n_values = 2;
		cb->min = controls[id].gain ? 0 : to_db(id, (unsigned)largest(c, id));
		cb->max = to_db(id, controls[id].gain ? controls[id].largest : 0);
		cb->step = STEP;
		break;
	case UDI_X_AUDIO_CU_MUTE:
		cb->type = UDI_X_AUDIO_CT_BOOL;
		break;
	default:
		cb->type = UDI_X_AUDIO_CT_ENUM;
		cb->max = 31;		/* a terminal ID, see the interface */
	}
	values(c, cb);
}

udi_ubit16_t
ac97_control_reg(udi_ubit16_t id)
{
	return controls[id].reg;
}

udi_ubit16_t
ac97_control_new(const ac97_codec_t *c, const udi_x_audio_control_cb_t *cb)
{
	udi_ubit16_t v = c->shadow[shadow_of(cb->id)];

	switch (controls[cb->id].usage) {
	case UDI_X_AUDIO_CU_VOLUME:
		return (udi_ubit16_t)((v & AC97_MUTE) | from_db(c, cb->id, cb->value[0]) << 8 |
				      from_db(c, cb->id, cb->value[1]));
	case UDI_X_AUDIO_CU_MUTE:
		return (udi_ubit16_t)((v & ~AC97_MUTE & 0xFFFF) |
				      (cb->value[0] ? AC97_MUTE : 0));
	default:			/* see ac97_control_check() */
		return (udi_ubit16_t)((cb->value[0] - 1) * 0x101);
	}
}

void
ac97_control_store(ac97_codec_t *c, udi_x_audio_control_cb_t *cb, udi_ubit16_t val)
{
	c->shadow[shadow_of(cb->id)] = val;
	values(c, cb);
}
