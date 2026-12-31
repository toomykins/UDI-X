/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_cs4231/cs4231.c -- UDI driver for Crystal's CS4231 and CS4231A
 * codecs on the ISA bus, a udi_x_audio provider for playback. The stream, the
 * bind and the client are in ../common/pcmring. See PROVENANCE.md.
 *
 * The 8237 goes round the ring in main memory by itself, and its count is the
 * position. The codec counts frames and interrupts after each period.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_X_AUDIO_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_audio.h>
#include "pcmring.h"
#include "pcmring_pio.h"
#include "cs4231_reg.h"

#define REGS_SIZE	4
#define PERIOD_MIN	512U		/* frames, as QEMU moves 10 ms at once */
#define PERIOD_MAX	1024U
#define RING_SIZE	(PCMRING_PERIODS * PERIOD_MAX * 4)	/* <= ISADMA_MAX */
#define CALIBRATE_MS	5		/* between looks, */
#define CALIBRATE_LOOKS	60		/* and so many */

/* The trans memory: pairs of indirect register and value. 0xFF ends them. */
#define M_PAIRS		0
#define PAIRS_MAX	20
#define M_SIZE		(2 * (PAIRS_MAX + 1))

/* 10 ms at most, until the codec listens. Otherwise the list ends. */
#define LISTEN(again, ready, result) \
	IMM(R5, 1000), \
	LABEL(again), \
	IN(R1, CS_INDEX), ANDI(R1, INDEX_INIT), SKIPNZ(R1), BR(ready), \
	DELAY(10), ADDI(R5, 0xFFFF), SKIPZ(R5), BR(again), \
	ENDI(result), \
	LABEL(ready)
#define PUT(reg, v)	IMM(R0, (reg)), OUT(R0, CS_INDEX), IMM(R0, (v)), OUT(R0, CS_DATA)

#define L_PROBE		1	/* result: I12's mode and ID, and I25 */
#define L_WRITE		2	/* the pairs. Result 1: it does not listen */
#define L_SETTLE	3	/* leave MCE */
#define L_BUSY		4	/* result: not 0 while it calibrates */
#define L_STOP		5
#define L_ACK		6

static udi_pio_trans_t trans_list[] = {
	LABEL(L_PROBE),
	LISTEN(10, 11, 0),
	PUT(I_MODE, MODE_2),
	IN(R2, CS_DATA),
	IMM(R0, I_VERSION), OUT(R0, CS_INDEX), IN(R3, CS_DATA),
	SHL(R2, 8), OR(R2, R3),
	END(R2),

	/* A rate change makes it deaf for a moment. */
	LABEL(L_WRITE),
	IMM(R3, M_PAIRS),
	LABEL(20),
	LISTEN(21, 22, 1),
	LOAD1(R0, R3), MOV(R1, R0), ADDI(R1, 0x10000 - 0xFF), SKIPNZ(R1), ENDI(0),
	OUT(R0, CS_INDEX), ADDI(R3, 1),
	LOAD1(R0, R3), OUT(R0, CS_DATA), ADDI(R3, 1),
	BR(20),

	LABEL(L_SETTLE),
	LISTEN(30, 31, 1),
	IMM(R0, I_ERROR), OUT(R0, CS_INDEX),
	ENDI(0),

	LABEL(L_BUSY),
	IN(R1, CS_INDEX), ANDI(R1, INDEX_INIT), SKIPZ(R1), END(R1),
	IMM(R0, I_ERROR), OUT(R0, CS_INDEX),
	IN(R1, CS_DATA), ANDI(R1, ERROR_ACI),
	END(R1),

	LABEL(L_STOP),
	PUT(I_CONFIG, 0),
	PUT(I_PIN, 0),
	/* FALLTHROUGH */
	LABEL(L_ACK),
	IMM(R0, 0), OUT(R0, CS_STATUS),
	ENDI(0)
};

/* Interrupt preprocessing. Result: I24. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R2, CS_STATUS), ANDI(R2, STATUS_INT), SKIPNZ(R2), BR(9),
	IMM(R0, I_FEATURE_STAT), OUT(R0, CS_INDEX), IN(R2, CS_DATA),
	IMM(R0, 0), OUT(R0, CS_STATUS),
	END(R2),
	LABEL(9),
	NO_EVENT(UDI_INTR_UNCLAIMED)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

static udi_ubit8_t *
pair(udi_ubit8_t *p, unsigned reg, unsigned value)
{
	p[0] = (udi_ubit8_t)reg;
	p[1] = (udi_ubit8_t)value;
	p[2] = 0xFF;
	return p + 2;
}

static udi_ubit8_t *
levels(const pcmring_t *r, udi_ubit8_t *p)
{
	int i;

	for (i = 0; i < 2; i++)
		p = pair(p, (unsigned)(I_DAC + i), r->att[i] | (r->mute[i] ? DAC_MUTED : 0U));
	return p;
}

/* The two crystals and their dividers, as in I8. 0xFF: no such rate. The codec
 * has seven more, for which the interface has no names. */
static udi_ubit8_t
rate_code(udi_ubit32_t rate)
{
	switch (rate) {
	case 8000:  return 0x0;
	case 16000: return 0x2;
	case 11025: return 0x3;
	case 32000: return 0x6;
	case 22050: return 0x7;
	case 44100: return 0xB;
	case 48000: return 0xC;
	default:    return 0xFF;
	}
}

static udi_boolean_t
rate_ok(udi_ubit32_t rate)
{
	return rate_code(rate) != 0xFF;
}

/* The codec calibrates after MCE is cleared: the steps from `first' on, right
 * after an L_WRITE. */
static udi_boolean_t
settle(pcmring_t *r, unsigned step, unsigned first, udi_ubit16_t result)
{
	if (step == first) {
		if (result != 0) {
			udi_debug_printf("udi_cs4231: the codec does not listen\n");
			r->status = UDI_STAT_HW_PROBLEM;
			return FALSE;
		}
		pcmring_list(r, 0, L_SETTLE);
		return TRUE;
	}
	step -= first + 1;
	if (step % 2 == 0) {
		if (step == 0 || result != 0) {
			if (step / 2 == CALIBRATE_LOOKS) {
				udi_debug_printf("udi_cs4231: the codec stays busy\n");
				r->status = UDI_STAT_HW_PROBLEM;
				return FALSE;
			}
			pcmring_wait(r, step == 0 ? 2 : CALIBRATE_MS);
			return TRUE;
		}
		return FALSE;
	}
	pcmring_list(r, 0, L_BUSY);
	return TRUE;
}

static udi_boolean_t
bind_step(pcmring_t *r, unsigned step, udi_ubit16_t result)
{
	udi_ubit8_t *p = r->mem + M_PAIRS;
	unsigned i;

	switch (step) {
	case 0:
		pcmring_list(r, 0, L_PROBE);
		return TRUE;
	case 1:
		r->rev = result & VERSION_MASK;
		if ((result & 0x4F00) != 0x4A00 ||
		    (r->rev != VERSION_CS4231 && r->rev != VERSION_CS4231A)) {
			udi_debug_printf("udi_cs4231: no CS4231, ID %x\n", result);
			r->status = UDI_STAT_CANNOT_BIND;
			return FALSE;
		}
		udi_debug_printf("udi_cs4231: CS4231%s, version %x, IRQ %u, DMA %u\n",
				 r->rev == VERSION_CS4231A ? "A" : "", result & 0xFF,
				 (unsigned)r->irq, (unsigned)r->channel);
		r->touched = TRUE;
		/* Only the DAC is heard. The interface has no controls for the
		 * other sources. */
		for (i = 0; i < 2; i++) {
			p = pair(p, I_AUX1 + i, INPUT_MUTED);
			p = pair(p, I_AUX2 + i, INPUT_MUTED);
			p = pair(p, I_LINE + i, INPUT_MUTED);
			p = pair(p, I_ADC + i, 0);
		}
		p = pair(p, I_MONO, MONO_MUTED);
		p = pair(p, I_LOOPBACK, 0);
		p = pair(p, I_PIN, 0);
		p = pair(p, I_FEATURE1, FEATURE1_DACZ | FEATURE1_OLB);
		p = levels(r, p);
		(void)pair(p, INDEX_MCE | I_CONFIG, CONFIG_ACAL);
		pcmring_list(r, 0, L_WRITE);
		return TRUE;
	default:
		return settle(r, step, 2, result);
	}
}

static udi_boolean_t
start_step(pcmring_t *r, unsigned step, udi_ubit16_t result)
{
	pcmring_stream_t *st = &r->st;
	udi_ubit8_t *p = r->mem + M_PAIRS;
	unsigned format;

	if (step >= 2 && !settle(r, step, 2, result)) {
		/* It is ready. The last step is recognized by its number. */
		if (r->status != UDI_OK)
			return FALSE;
		p = pair(p, I_COUNT_LOW, (st->frames - 1) & 0xFF);
		p = pair(p, I_COUNT_HIGH, (st->frames - 1) >> 8);
		p = pair(p, I_PIN, PIN_IEN);
		(void)pair(p, I_CONFIG, CONFIG_PEN);
		r->step = 1000;
		pcmring_list(r, 0, L_WRITE);
		return TRUE;
	}
	if (step >= 2)
		return TRUE;
	if (step == 0) {
		/* cannot fail: the bind has tried it with the whole ring */
		(void)isadma_setup(r->scratch, r->channel, r->bus,
				   st->periods * st->frames * st->frame,
				   ISADMA_SINGLE | ISADMA_AUTO | ISADMA_TO_DEVICE);
		pcmring_dma(r, ISADMA_PROGRAM);
		return TRUE;
	}
	format = st->format == UDI_X_AUDIO_FMT_U8 ? FORMAT_U8 :
		 st->format == UDI_X_AUDIO_FMT_S16 ? FORMAT_S16 : FORMAT_S16_BE;
	if (st->channels == 2)
		format |= FORMAT_STEREO;
	/* no calibration, which would take a while. The bind did it. */
	p = pair(p, INDEX_MCE | I_CONFIG, 0);
	(void)pair(p, INDEX_MCE | I_FORMAT, format | rate_code(st->rate));
	pcmring_list(r, 0, L_WRITE);
	return TRUE;
}

/* The frame of the ring that a DMA count stands for. */
static udi_ubit32_t
frame_at(const pcmring_t *r, udi_ubit16_t result)
{
	const pcmring_stream_t *st = &r->st;
	udi_ubit32_t left = isadma_left(r->channel, result);
	udi_ubit32_t ring = st->periods * st->frames;

	return left > ring * st->frame ? PCMRING_LOST :
	       (ring - (left + st->frame - 1) / st->frame) % ring;
}

static void
fill(pcmring_t *r)
{
	pcmring_stream_t *st = &r->st;
	udi_size_t size = st->frames * st->frame, n = pcmring_fill_size(r);
	udi_ubit8_t *to = r->dma + r->fill_slot * size;

	if (n > 0)
		udi_buf_read(r->fill_cb->buf, 0, n, to);
	udi_memset(to + n, st->format == UDI_X_AUDIO_FMT_U8 ? 0x80 : 0, size - n);
	udi_dma_mem_barrier(r->dmah);
}

static udi_boolean_t
step_fn(pcmring_t *r, int seq, unsigned step, udi_ubit16_t result)
{
	switch (seq) {
	case PCMRING_BIND:
		return bind_step(r, step, result);
	case PCMRING_START:
		if (step == 1000) {
			if (result != 0)
				r->status = UDI_STAT_HW_PROBLEM;
			return FALSE;
		}
		return start_step(r, step, result);
	case PCMRING_STOP:
		if (step == 0)
			pcmring_list(r, 0, L_STOP);
		else if (step == 1)
			pcmring_dma(r, ISADMA_STOP);
		else
			r->at = frame_at(r, result);
		return step < 2;
	case PCMRING_LOOK:
		if (step == 0)
			pcmring_dma(r, ISADMA_COUNT);
		else
			r->at = frame_at(r, result);
		return step == 0;
	case PCMRING_FILL:
		fill(r);
		return FALSE;
	case PCMRING_LEVELS:
		if (step == 0) {
			(void)levels(r, r->mem + M_PAIRS);
			pcmring_list(r, 0, L_WRITE);
		} else if (result != 0) {
			udi_debug_printf("udi_cs4231: the levels are not set\n");
			r->status = UDI_STAT_HW_PROBLEM;
		}
		return step == 0;
	case PCMRING_ACK:
		if (step == 0)
			pcmring_list(r, 0, L_ACK);
		return step == 0;
	default:			/* PCMRING_OFF */
		if (step == 0) {
			r->mute[0] = r->mute[1] = 1;
			(void)levels(r, r->mem + M_PAIRS);
			pcmring_list(r, 0, L_WRITE);
		} else if (step == 1)
			pcmring_list(r, 0, L_STOP);
		return step < 2;
	}
}

static int
irq(pcmring_t *r, udi_ubit16_t result)
{
	(void)r;
	return result & STAT_PI ? PCMRING_PERIOD : 0;
}

#define F(format)	(1UL << UDI_X_AUDIO_FMT_##format)

const pcmring_hw_t pcmring_hw = {
	"udi_cs4231", 0x5043B007UL, "5043b007",
	F(U8) | F(S16) | F(S16_BE),
	UDI_X_AUDIO_RATE_8000 | UDI_X_AUDIO_RATE_11025 | UDI_X_AUDIO_RATE_16000 |
	UDI_X_AUDIO_RATE_22050 | UDI_X_AUDIO_RATE_32000 | UDI_X_AUDIO_RATE_44100 |
	UDI_X_AUDIO_RATE_48000, 8000, 48000,
	PERIOD_MIN, PERIOD_MAX, 1,
	384, 63,			/* 1.5 dB */
	1U << 5 | 1U << 7 | 1U << 9 | 1U << 10 | 1U << 11, 1U << 0 | 1U << 1 | 1U << 3,
	M_SIZE, RING_SIZE,
	{ { UDI_PCI_BAR_0, REGS_SIZE, trans_list, NELEM(trans_list) }, { 0, 0, NULL, 0 } },
	{ UDI_PCI_BAR_0, REGS_SIZE, intr_list, NELEM(intr_list) },
	step_fn, irq, rate_ok
};

static udi_primary_init_t primary_init = {
	&pcmring_mgmt_ops, pcmring_op_flags, 0, PCMRING_ATTRS, sizeof (pcmring_t), 0, 0
};

udi_init_t udi_init_info = {
	&primary_init, NULL, pcmring_ops_init, pcmring_cb_init, pcmring_gcb_init, NULL
};
