/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's gus through udi_gus and the shared audio client. The tests are in
 * ../common/pcm_test.c. wave_check.py knows what is played, so keep the two in
 * step. The GF1's registers are read here, behind the driver's back. */
#include "group.h"
#include "mk_udi.h"
#include "pcm_test.h"

/* Where the card is: variant "moved" has everything somewhere else. */
static mk_isa_dev_t card[] = {
	{ .vendor = MK_ISA_VENDOR, .device = 0x4746,
	  .reg = { { 0x240, 16, 0 }, { 0x340, 8, 0 } }, .irq = { 7 }, .dma = 1 << 3 },
	{ 0 }
};
static mk_u16 port = 0x240;
static unsigned channel = 3;

#define CONTROL		0x00		/* bits 0 and 1: stopped */
#define VOLUME		0x09
#define ADDRESS		0x0A

static void
select(unsigned voice, unsigned reg)
{
	mk_outb((mk_u16)(port + 0x102), (mk_u8)voice);
	mk_outb((mk_u16)(port + 0x103), (mk_u8)reg);
}

static unsigned
get(unsigned voice, unsigned reg)
{
	unsigned low;

	select(voice, reg | 0x80);
	low = mk_inb((mk_u16)(port + 0x104));
	return low | (unsigned)mk_inb((mk_u16)(port + 0x105)) << 8;
}

static int
stopped(unsigned voice)
{
	return (get(voice, CONTROL) & 0x300) == 0x300;
}

static int
running(void)
{
	int n = !stopped(0) + !stopped(1) + !stopped(2);

	return n == 3 ? 1 : n != 0 ? 2 : 0;
}

/* the voices' bit of the status that acknowledges nothing */
static int
pending(void)
{
	return mk_inb((mk_u16)(port + 6)) & 0x20;
}

/* the same for the DMA channel's bit */
static int
uploaded(void)
{
	return mk_inb((mk_u16)(port + 6)) & 0x80;
}

static pcm_card_t gus = {
	"gus", "udi_gus", 7, 1U << PCM_U8 | 1U << PCM_S16, 0x8000007F, 32, 48, 4999, 1, 0x1000,
	running, pending
};

static int
volumes(unsigned left, unsigned right)
{
	return (get(0, VOLUME) == left && get(1, VOLUME) == right && get(2, VOLUME) == 0) ||
	       mk_fail("gus: volume registers %x %x %x, expected %x %x 0", get(0, VOLUME),
		       get(1, VOLUME), get(2, VOLUME), left, right);
}

/* While a stream runs, and before one starts. */
static int
levels(void)
{
	struct mk_audio_stream st;
	unsigned v;

	for (v = 0; v < 14; v++)
		if (!stopped(v))
			return mk_fail("gus: voice %u runs before there is a stream", v);
	if (!pcm_silent(&gus, &st, PCM_S16, 0) || !pcm_op(&gus, MK_AUDIO_START, &st) ||
	    !volumes(0, 0) ||
	    !pcm_set(&gus, PCM_VOLUME, -384, -48 * 384, -384, -48 * 384) || !volumes(0, 0) ||
	    !pcm_set(&gus, PCM_MUTE, 0, 1, 0, 1) || !volumes(0xFAF0, 0) ||
	    !pcm_set(&gus, PCM_VOLUME, -5 * 384 - 191, -99999, -5 * 384, -48 * 384) ||
	    !volumes(0xEAF0, 0) ||
	    !pcm_set(&gus, PCM_MUTE, 0, 0, 0, 0) || !volumes(0xEAF0, 0x3FF0) ||
	    !pcm_op(&gus, MK_AUDIO_CLOSE, &st) ||
	    !pcm_set(&gus, PCM_VOLUME, 99999, -3 * 384, 0, -3 * 384) ||
	    !pcm_silent(&gus, &st, PCM_S16, 0) || !pcm_op(&gus, MK_AUDIO_START, &st) ||
	    !volumes(0xFFF0, 0xF300) || !pcm_op(&gus, MK_AUDIO_CLOSE, &st) ||
	    !pcm_set(&gus, PCM_VOLUME, 0, 0, 0, 0))
		return 0;
	return mk_pass("gus levels set the volumes of two voices");
}

static const pcm_segment_t plain[] = {
	{ "S16 stereo", 44100, PCM_S16, 2, 1, 30001, 36, 1024, 8 },
	{ "U8 stereo", 44100, PCM_U8, 2, 3, 15001, 21, 1024, 8 },
	{ "S16 mono", 44100, PCM_S16, 1, 2, 15001, 21, 1024, 8 },
	{ "U8 mono", 44100, PCM_U8, 1, 4, 15001, 21, 1024, 8 },
	{ "7 periods of 1000 frames", 44100, PCM_S16, 2, 5, 35001, 42, 1000, 7 },
	{ "2 periods of 512 frames", 44100, PCM_S16, 2, 10, 30001, 66, 512, 2 },
	{ "5 periods of 800 bytes", 44100, PCM_U8, 1, 6, 20001, 32, 800, 5 },
	{ "48000 Hz", 48000, PCM_S16, 2, 13, 30001, 36, 1024, 8 },
	{ "32000 Hz", 32000, PCM_U8, 2, 14, 12001, 18, 1024, 8 },
	{ "22050 Hz", 22050, PCM_S16, 2, 15, 12001, 18, 1024, 4 },
	{ "16000 Hz", 16000, PCM_S16, 1, 16, 8001, 14, 1024, 4 },
	{ "11025 Hz", 11025, PCM_S16, 2, 17, 6001, 16, 512, 4 },
	{ "8000 Hz", 8000, PCM_U8, 1, 18, 6001, 16, 512, 4 },
	{ "5000 Hz", 5000, PCM_S16, 2, 19, 4001, 14, 512, 4 },
};
static const pcm_segment_t quieter =
	{ "at -7.5 and -1.5 dB", 44100, PCM_S16, 2, 20, 10001, 16, 1024, 8 };
static const pcm_segment_t half =
	{ "with the right side muted", 44100, PCM_S16, 2, 21, 10001, 16, 1024, 8 };
static const pcm_segment_t polled =
	{ "without interrupts", 44100, PCM_S16, 2, 7, 20001, 26, 1024, 8 };
static const pcm_segment_t again =
	{ "with interrupts again", 44100, PCM_U8, 2, 8, 20001, 26, 1024, 8 };

static int
heard_levels(void)
{
	return pcm_set(&gus, PCM_VOLUME, -5 * 384, -384, -5 * 384, -384) &&
	       pcm_play(&gus, &quieter, 1) && pcm_set(&gus, PCM_VOLUME, 0, 0, 0, 0) &&
	       pcm_set(&gus, PCM_MUTE, 0, 1, 0, 1) && pcm_play(&gus, &half, 1) &&
	       pcm_set(&gus, PCM_MUTE, 0, 0, 0, 0);
}

static void
stop_voice(void)
{
	select(0, CONTROL);
	mk_outb((mk_u16)(port + 0x105), 3);
}

/* to the start of the card's memory, where silence is */
static void
move_voice(void)
{
	select(0, ADDRESS);
	mk_outb((mk_u16)(port + 0x104), 0);
	mk_outb((mk_u16)(port + 0x105), 0);
}

static int
unbind(void)
{
	return pcm_unbind(&gus) &&
	       (!mk_inb((mk_u16)(port + 6)) || mk_fail("gus: an interrupt after unbind"));
}

static int
everything(void)
{
	unsigned long heap;
	unsigned i;

	if (!pcm_function(&gus))
		return 0;
	heap = mk_udi_heap_used();
	if (!levels() || !pcm_refusals(&gus) || !pcm_abort(&gus))
		return 0;
	for (i = 0; i < sizeof plain / sizeof plain[0]; i++)
		if (!pcm_play(&gus, &plain[i], 1))
			return 0;
	return heard_levels() && pcm_underrun(&gus) &&
	       pcm_no_interrupt(&gus, &polled, &again) && pcm_stop_start(&gus) &&
	       pcm_lost_interrupt(&gus) && pcm_lost_upload(&gus, uploaded) &&
	       pcm_laps(&gus) &&
	       pcm_broken(&gus, "a stopped voice", PCM_U8, 11, stop_voice) &&
	       pcm_broken(&gus, "a voice elsewhere", PCM_S16, 12, move_voice) &&
	       pcm_no_leak(&gus, heap) && unbind();
}

/* The first segment has to fail, once. */
static void
wrong_channel(void)
{
	if (!pcm_function(&gus) || pcm_play(&gus, &plain[0], 1))
		return;
	mk_udi_run(10);
	if (running() || pcm_dma_open(channel))
		mk_fail("gus: the DMA channel stays open");
	else
		mk_pass("gus closes the DMA channel after the error");
}

static void
test(void)
{
	mk_udi_report();
	if (mk_variant()[0] == 'a') {
		if (mk_bound("udi_gus") || mk_bound("audiomap") || pcm_dma_open(channel))
			mk_fail("gus: bound without a card");
		else
			mk_pass("gus does not bind without a card");
	} else if (!mk_bound("udi_gus"))
		mk_fail("gus: no driver");
	else if (mk_variant()[0] == 'm')
		(void)(pcm_function(&gus) && levels() && pcm_play(&gus, &plain[0], 1) &&
		       pcm_play(&gus, &plain[1], 1) && pcm_rebind(&gus, &plain[1]) &&
		       unbind());
	else if (mk_variant()[0])		/* the DMA channel is wrong */
		wrong_channel();
	else
		(void)everything();
}

static void
setup(void)
{
	if (mk_variant()[0] == 'm') {
		port = 0x260;
		channel = 1;
		gus.line = 5;
	}
	card[0].reg[0].base = port;
	card[0].reg[1].base = port + 0x100U;
	card[0].irq[0] = (mk_u8)gus.line;
	card[0].dma = (mk_u8)(1U << channel);
	mk_isa_add(card);
}

MK_GROUP = { .name = "gus", .test = test, .setup = setup };
