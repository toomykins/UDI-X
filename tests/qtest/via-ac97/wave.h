/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The signals that the test plays, and a check of the WAV file that QEMU made
 * of them. The file is read past the driver and compared from its start to
 * its end. Between the signals, all must be silent.
 */
#ifndef WAVE_H
#define WAVE_H
#include <stdint.h>

#define WAVE_FILE "out.wav"
#define WAVE_AUDIO "wav,path={dir}/" WAVE_FILE ",out.frequency=48000,out.channels=2,out.format=s16"

/* Never 0, so that the first and the last frame are known. */
int wave_noise(unsigned seed, unsigned frame, unsigned channel);
/* A triangle wave of so many frames. */
int wave_triangle(unsigned frame, unsigned length);

/* Read the file. QEMU's last block of 4 KiB may still be in its memory, so
 * play silence at the end. */
void wave_load(void);
/* Skip silence and return the number of frames. */
unsigned wave_silence(void);
/* The next count frames are noise, from frame first on, with a volume in
 * 255ths. mono: both channels are the left one. */
void wave_check_noise(const char *name, unsigned seed, unsigned first, unsigned count, unsigned left,
		      unsigned right, int mono);
/* The same with silence at the start of some periods. Returns how many frames
 * of it, and in *gaps how many times. */
unsigned wave_check_gaps(const char *name, unsigned seed, unsigned periods, unsigned period, unsigned *gaps);
/* Triangle waves of another rate, as QEMU interpolates them. */
void wave_check_rate(unsigned rate, unsigned frames);
/* Nothing but silence is left. */
void wave_check_end(void);

#endif
