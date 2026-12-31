/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The signals that the test plays, and a reader that compares frames that came
 * out, in order: those of QEMU's WAV file, or those that link.c has received.
 */
#ifndef WAV_H
#define WAV_H
#include <stdbool.h>
#include <stdint.h>

#define WAV_RATE	48000u
#define WAV_AUDIO	"wav,id=wav,path={dir}/out.wav,out.frequency=48000,out.channels=2,out.format=s16"

/* Noise that is never 0, so that silence is recognised. */
int wav_noise(unsigned seed, unsigned frame, unsigned channel);
/* A slow triangle wave, for rates that QEMU has to convert. */
int wav_triangle(unsigned frame, unsigned channel);

void wav_load(void);				/* QEMU's file */
void wav_set(const int16_t *frames, unsigned count);	/* or these, both channels in turn */

/* Skip silence and return the number of frames. */
unsigned wav_silence(void);
/* How many of the next frames are noise from frame first on, at most count. */
unsigned wav_match(unsigned seed, unsigned first, unsigned count);
/* These, with a check. */
bool wav_noisy(const char *name, unsigned seed, unsigned first, unsigned count);
void wav_converted(unsigned rate, unsigned count);
/* Nothing but silence is left. */
void wav_end(void);

#endif
