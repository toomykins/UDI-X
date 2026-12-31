/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef PCM_TEST_H
#define PCM_TEST_H

/* The guest's half of a test for a sound card whose driver uses
 * drivers/common/pcmring. The guest plays computed signals into a WAV file, and
 * the group's wave_check.py computes them again with pcm_wave.py. */
#include "mk_audio.h"

#define PCM_PERIOD	1024U		/* frames */
#define PCM_PERIODS	8U		/* in the driver's ring */
#define PCM_TIMEOUT	5000		/* ms, per request */
#define PCM_U8		0		/* UDI_X_AUDIO_FMT_* */
#define PCM_S16		MK_AUDIO_S16
#define PCM_S16_BE	8
#define PCM_DB		256		/* the unit of volumes */
enum { PCM_VOLUME, PCM_MUTE, PCM_CONTROLS };

typedef struct {
	const char *name, *driver;
	unsigned line;
	unsigned formats, rates;	/* of the endpoint */
	unsigned align;
	int steps;			/* of 1.5 dB */
	unsigned bad_rate;
	int uploads;			/* an interrupt per period and channel more */
	unsigned long memory;		/* DMA memory that unbind gives back */
	int (*running)(void);		/* read from the hardware. 0: all of it is
					 * stopped, 1: all runs, 2: neither */
	int (*pending)(void);		/* an interrupt of a running stream */
} pcm_card_t;

/* QEMU can drop what it still buffers when a stream stops. Each segment
 * therefore ends with several periods of silence. */
typedef struct {
	const char *name;
	unsigned rate, format, channels, seed;	/* seed 0: triangle waves */
	unsigned frames, count;		/* signal; periods with the silence */
	unsigned period, periods;
} pcm_segment_t;

int pcm_function(const pcm_card_t *c);
int pcm_refusals(const pcm_card_t *c);
int pcm_set(const pcm_card_t *c, unsigned control, int left, int right, int want_left,
	    int want_right);
int pcm_play(const pcm_card_t *c, const pcm_segment_t *s, int interrupts);
int pcm_underrun(const pcm_card_t *c);		/* seed 9 */
int pcm_no_interrupt(const pcm_card_t *c, const pcm_segment_t *polled,
		     const pcm_segment_t *again);
int pcm_abort(const pcm_card_t *c);
int pcm_stop_start(const pcm_card_t *c);
int pcm_lost_interrupt(const pcm_card_t *c);
/* The same for the first period that goes to a card with memory of its own. */
int pcm_lost_upload(const pcm_card_t *c, int (*uploaded)(void));
int pcm_laps(const pcm_card_t *c);
/* A fault that the driver has to report, with buffers queued. Then it plays
 * 4 periods and a frame of the seed. */
int pcm_broken(const pcm_card_t *c, const char *what, unsigned format, unsigned seed,
	       void (*fault)(void));
/* Open a stream and queue n silent buffers. */
int pcm_silent(const pcm_card_t *c, struct mk_audio_stream *st, unsigned format, unsigned n);
int pcm_op(const pcm_card_t *c, enum mk_audio_stream_op op, struct mk_audio_stream *st);
enum mk_audio_status pcm_finish(int queued);
int pcm_unbind(const pcm_card_t *c);
/* Unload the driver and load it again, twice. Each time it plays the segment, and
 * the second time takes no more memory than the first. */
int pcm_rebind(const pcm_card_t *c, const pcm_segment_t *s);
int pcm_no_leak(const pcm_card_t *c, unsigned long heap);

/* QEMU shows the mask of the first 8237 at 0x09. Channels 0 to 3. */
int pcm_dma_open(unsigned channel);

#endif
