/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* See wav.h. */
#include <math.h>
#include <string.h>
#include <sys/stat.h>
#include "qtest.h"
#include "wav.h"

#define HEADER	44u

static int16_t out[2 * 60 * WAV_RATE];
static unsigned frames, at;

int wav_noise(unsigned seed, unsigned frame, unsigned channel)
{
	uint32_t x = (seed * 0x10001u + frame * 2 + channel + 1) * 0x9e3779b1u;

	x = (x ^ x >> 16) * 0x7feb352du;
	x ^= x >> 15;
	return (int16_t)(x | 1);
}

/* 80 up, 80 down, from 0: twice as steep on the right. */
int wav_triangle(unsigned frame, unsigned channel)
{
	int k = (int)(frame % 160), v = k < 40 ? k : k < 120 ? 80 - k : k - 160;

	return v * (channel ? 600 : 300);
}

void wav_set(const int16_t *from, unsigned count)
{
	if (count * 4u > sizeof out)
		qt_fatal("too much sound");
	if (from != out)
		memcpy(out, from, count * 4u);
	frames = count;
	at = 0;
	wav_silence();
	if (qt_fault("wrong-sample"))
		out[2 * (at + 5000) + 1] ^= 1;
	if (qt_fault("lost-frame"))
		memmove(out + 2 * (at + 5000), out + 2 * (at + 5001), 4u * (--frames - at - 5000));
	at = 0;
}

void wav_load(void)
{
	struct stat s;

	if (stat(qt_path("out.wav"), &s) || s.st_size <= HEADER || (size_t)s.st_size > sizeof out)
		qt_fatal("QEMU made no WAV file, or a long one");
	qt_load("out.wav", HEADER, out, ((size_t)s.st_size - HEADER) & ~3ul);
	wav_set(out, (unsigned)(s.st_size - HEADER) / 4);
	qt_log("%u frames in the WAV file", frames);
}

unsigned wav_silence(void)
{
	unsigned from = at;

	while (at < frames && !out[2 * at] && !out[2 * at + 1])
		at++;
	return at - from;
}

unsigned wav_match(unsigned seed, unsigned first, unsigned count)
{
	unsigned i;

	for (i = 0; i < count && at < frames; i++, at++)
		if (out[2 * at] != wav_noise(seed, first + i, 0) || out[2 * at + 1] != wav_noise(seed, first + i, 1))
			break;
	return i;
}

bool wav_noisy(const char *name, unsigned seed, unsigned first, unsigned count)
{
	unsigned from = at, n = wav_match(seed, first, count);

	return qt_check(n == count, "sound: %s: %u of %u frames are right, from frame %u of %u", name, n, count, from,
			frames);
}

/* QEMU interpolates between two frames. Where its first one lies between them
 * follows from the start, which rises by 300 a frame. */
void wav_converted(unsigned rate, unsigned count)
{
	double step = (double)rate / WAV_RATE, phase, x, d, worst = 0;
	unsigned i, k, c, total, from;

	wav_silence();
	from = at;
	if (!qt_check(at + 8 < frames, "sound: %u Hz: there is some", rate))
		return;
	phase = out[2 * (at + 4)] / 300.0 - 4 * step;
	total = (unsigned)((count - 1 - phase) / step);
	for (i = 0; i < total && at < frames; i++, at++) {
		x = phase + i * step;
		k = (unsigned)x;
		for (c = 0; c < 2; c++) {
			d = wav_triangle(k, c) * (k + 1 - x) + wav_triangle(k + 1, c) * (x - k) - out[2 * at + c];
			if (fabs(d) > worst)
				worst = fabs(d);
		}
	}
	/* 0.01 frames for the phase, and rounding */
	qt_check(phase >= 0 && phase < 1 && i == total && worst < 9,
		 "sound: %u Hz: %u frames of %u from %u on, wrong by at most %.1f, start %.3f", rate, i, total, from, worst,
		 phase);
	/* The rest of the last frames fades out. */
	at = at + 8 < frames ? at + 8 : frames;
}

void wav_end(void)
{
	wav_silence();
	qt_check(at == frames, "sound: nothing else, up to frame %u of %u", at, frames);
}
