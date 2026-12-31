/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's cs4231a through udi_cs4231 and the shared audio client. The tests are
 * in ../common/pcm_test.c. wave_check.py knows what is played, so keep the two
 * in step. The codec's registers are read here, behind the driver's back. */
#include "group.h"
#include "mk_udi.h"
#include "pcm_test.h"
#include "cs4231_reg.h"

/* Where the codec is: variant "moved" has everything somewhere else. Line 9 is
 * the usual one, but free only without ACPI, see run.sh. */
static mk_isa_dev_t card[] = {
	{ .vendor = MK_ISA_VENDOR, .device = 0xB007,
	  .reg = { { 0x534, 4, 0 } }, .irq = { 9 }, .dma = 1 << 3 },
	{ 0 }
};
static mk_u16 port = 0x534;
static unsigned channel = 3;

static unsigned
get(unsigned reg)
{
	mk_outb((mk_u16)(port + CS_INDEX), (mk_u8)reg);
	return mk_inb((mk_u16)(port + CS_DATA));
}

static void
put(unsigned reg, unsigned value)
{
	mk_outb((mk_u16)(port + CS_INDEX), (mk_u8)reg);
	mk_outb((mk_u16)(port + CS_DATA), (mk_u8)value);
}

/* The codec and the DMA channel must agree. */
static int
running(void)
{
	int codec = get(I_CONFIG) & CONFIG_PEN, dma = pcm_dma_open(channel);

	return codec && dma ? 1 : codec || dma ? 2 : 0;
}

static int
pending(void)
{
	return mk_inb((mk_u16)(port + CS_STATUS)) & STATUS_INT;
}

static pcm_card_t cs = {
	"cs4231", "udi_cs4231", 9, 1U << PCM_U8 | 1U << PCM_S16 | 1U << PCM_S16_BE, 0x7F, 1, 63,
	9600, 0, 0x8000, running, pending
};

/* QEMU has the registers, but the levels do not change the sound. */
static int
registers(void)
{
	static const mk_u8 want[][2] = {
		{ I_AUX1, INPUT_MUTED }, { I_AUX1 + 1, INPUT_MUTED },
		{ I_AUX2, INPUT_MUTED }, { I_AUX2 + 1, INPUT_MUTED },
		{ I_LINE, INPUT_MUTED }, { I_LINE + 1, INPUT_MUTED },
		{ I_MONO, MONO_MUTED }, { I_LOOPBACK, 0 }, { I_PIN, 0 },
		{ I_FEATURE1, FEATURE1_DACZ | FEATURE1_OLB }, { I_CONFIG, CONFIG_ACAL },
		{ I_DAC, DAC_MUTED }, { I_DAC + 1, DAC_MUTED }
	};
	unsigned i;

	for (i = 0; i < sizeof want / sizeof want[0]; i++)
		if (get(want[i][0]) != want[i][1])
			return mk_fail("cs4231: register %u is %x at first", want[i][0],
				       get(want[i][0]));
	/* rounded to a step, and limited */
	if (!pcm_set(&cs, PCM_VOLUME, -384, -63 * 384, -384, -63 * 384) ||
	    get(I_DAC) != (DAC_MUTED | 1) || get(I_DAC + 1) != (DAC_MUTED | 63) ||
	    !pcm_set(&cs, PCM_MUTE, 0, 1, 0, 1) ||
	    get(I_DAC) != 1 || get(I_DAC + 1) != (DAC_MUTED | 63) ||
	    !pcm_set(&cs, PCM_VOLUME, -20 * 384 - 193, -99999, -21 * 384, -63 * 384) ||
	    get(I_DAC) != 21 || !pcm_set(&cs, PCM_MUTE, 0, 0, 0, 0) ||
	    get(I_DAC + 1) != 63 || !pcm_set(&cs, PCM_VOLUME, 99999, 0, 0, 0) ||
	    get(I_DAC) != 0 || get(I_DAC + 1) != 0)
		return mk_fail("cs4231: level registers %x and %x", get(I_DAC), get(I_DAC + 1));
	return mk_pass("cs4231 levels set the codec's registers, other sources are off");
}

/* The format and the count while a stream runs: 44100 Hz, 1024 frames. */
static int
programmed(void)
{
	static const struct { mk_u8 format, code; } f[] = {
		{ PCM_U8, 0x1B }, { PCM_S16, 0x5B }, { PCM_S16_BE, 0xDB }
	};
	struct mk_audio_stream st;
	struct mk_audio_ack a;
	unsigned i;

	for (i = 0; i < 3; i++) {
		if (!pcm_silent(&cs, &st, f[i].format, 2) || !pcm_op(&cs, MK_AUDIO_START, &st))
			return 0;
		if (get(I_FORMAT) != f[i].code || get(I_COUNT_HIGH) != 3 ||
		    get(I_COUNT_LOW) != 0xFF || get(I_PIN) != PIN_IEN)
			return mk_fail("cs4231: format %u is %x, count %x%02x, pin %x", f[i].format,
				       get(I_FORMAT), get(I_COUNT_HIGH), get(I_COUNT_LOW),
				       get(I_PIN));
		if (!pcm_op(&cs, MK_AUDIO_CLOSE, &st))
			return 0;
		while (mk_audio_returned(&a))
			;
	}
	return mk_pass("cs4231 has the right format and count for 3 formats");
}

static const pcm_segment_t plain[] = {
	{ "S16 stereo", 44100, PCM_S16, 2, 1, 30001, 36, 1024, 8 },
	{ "U8 stereo", 44100, PCM_U8, 2, 3, 15001, 21, 1024, 8 },
	{ "S16 mono", 44100, PCM_S16, 1, 2, 15001, 21, 1024, 8 },
	{ "U8 mono", 44100, PCM_U8, 1, 4, 15001, 21, 1024, 8 },
	{ "S16 big-endian stereo", 44100, PCM_S16_BE, 2, 13, 15001, 21, 1024, 8 },
	{ "S16 big-endian mono", 44100, PCM_S16_BE, 1, 14, 15001, 21, 1024, 8 },
	{ "7 periods of 999 frames", 44100, PCM_S16, 2, 5, 35001, 42, 999, 7 },
	{ "2 periods of 512 frames", 44100, PCM_S16, 2, 10, 30001, 66, 512, 2 },
	{ "48000 Hz", 48000, PCM_S16, 2, 0, 30000, 36, 1024, 8 },
	{ "32000 Hz", 32000, PCM_S16, 2, 0, 12000, 18, 1024, 8 },
	{ "22050 Hz", 22050, PCM_S16, 2, 0, 12000, 18, 1024, 4 },
	{ "16000 Hz", 16000, PCM_S16, 2, 0, 8000, 14, 1024, 4 },
	{ "11025 Hz", 11025, PCM_S16, 2, 0, 6000, 16, 512, 4 },
	{ "8000 Hz", 8000, PCM_S16, 2, 0, 4000, 14, 512, 4 },
};
static const pcm_segment_t odd8 =
	{ "5 periods of 777 bytes", 44100, PCM_U8, 1, 6, 20001, 32, 777, 5 };
static const pcm_segment_t polled =
	{ "without interrupts", 44100, PCM_S16, 2, 7, 20001, 26, 1024, 8 };
static const pcm_segment_t again =
	{ "with interrupts again", 44100, PCM_U8, 2, 8, 20001, 26, 1024, 8 };

static void
stop_codec(void)
{
	put(I_CONFIG, 0);
}

/* A count beyond the ring. */
static void
reload_dma(void)
{
	mk_outb(0x0C, 0);
	mk_outb((mk_u16)(2 * channel + 1), 0xFF);
	mk_outb((mk_u16)(2 * channel + 1), 0xFE);
}

/* After unbind the codec is muted and stopped. */
static int
unbind(void)
{
	return pcm_unbind(&cs) &&
	       ((get(I_DAC) & get(I_DAC + 1) & DAC_MUTED && get(I_PIN) == 0 && !pending()) ||
		mk_fail("cs4231: not silent after unbind"));
}

static int
everything(void)
{
	unsigned long heap;
	unsigned i;

	if (!pcm_function(&cs))
		return 0;
	heap = mk_udi_heap_used();
	if (!registers() || !programmed() || !pcm_refusals(&cs) || !pcm_abort(&cs))
		return 0;
	for (i = 0; i < sizeof plain / sizeof plain[0]; i++)
		if (!pcm_play(&cs, &plain[i], 1))
			return 0;
	return pcm_underrun(&cs) && pcm_play(&cs, &odd8, 1) &&
	       pcm_no_interrupt(&cs, &polled, &again) && pcm_stop_start(&cs) &&
	       pcm_laps(&cs) && pcm_broken(&cs, "a stopped codec", PCM_U8, 11, stop_codec) &&
	       pcm_broken(&cs, "a bad DMA count", PCM_S16, 12, reload_dma) &&
	       pcm_no_leak(&cs, heap) && unbind();
}

/* The first segment has to fail, once. */
static void
wrong_channel(void)
{
	if (!pcm_function(&cs) || pcm_play(&cs, &plain[0], 1))
		return;
	mk_udi_run(10);
	if (running() || pcm_dma_open(channel))
		mk_fail("cs4231: the DMA channel stays open");
	else
		mk_pass("cs4231 closes the DMA channel after the error");
}

static void
test(void)
{
	mk_udi_report();
	if (mk_variant()[0] == 'a') {
		if (mk_bound("udi_cs4231") || mk_bound("audiomap") || pcm_dma_open(channel))
			mk_fail("cs4231: bound without a codec");
		else
			mk_pass("cs4231 does not bind without a codec");
	} else if (!mk_bound("udi_cs4231"))
		mk_fail("cs4231: no driver");
	else if (mk_variant()[0] == 'm')
		(void)(pcm_function(&cs) && registers() && pcm_play(&cs, &plain[0], 1) &&
		       pcm_play(&cs, &plain[1], 1) && pcm_lost_interrupt(&cs) &&
		       pcm_rebind(&cs, &plain[1]) && unbind());
	else if (mk_variant()[0])		/* the DMA channel is wrong */
		wrong_channel();
	else
		(void)everything();
}

static void
setup(void)
{
	if (mk_variant()[0] == 'm') {
		port = 0xE84;
		channel = 1;
		cs.line = 7;
	}
	card[0].reg[0].base = port;
	card[0].irq[0] = (mk_u8)cs.line;
	card[0].dma = (mk_u8)(1U << channel);
	mk_isa_add(card);
}

MK_GROUP = { .name = "cs4231", .test = test, .setup = setup };
