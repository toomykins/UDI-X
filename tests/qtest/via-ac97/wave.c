/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* See wave.h. */
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include "qtest.h"
#include "wave.h"

#define RATE	48000
#define HEADER	44

static int16_t pcm[2 * 60 * RATE];
static unsigned frames, at;

int wave_noise(unsigned seed, unsigned frame, unsigned channel)
{
	uint32_t x = (seed << 20 | frame << 1 | channel) * 0x9e3779b1u;

	x ^= x >> 15;
	x *= 0x85ebca6bu;
	x ^= x >> 13;
	return ((int)(x & 0x3fff) - 0x2000) | 1;
}

int wave_triangle(unsigned frame, unsigned length)
{
	int v = (int)(frame % length * 48000 / length);

	return v < 12000 ? v : v < 36000 ? 24000 - v : v - 48000;
}

void wave_load(void)
{
	struct stat s;
	size_t size;

	if (stat(qt_path(WAVE_FILE), &s) || s.st_size <= HEADER || (size_t)s.st_size - HEADER > sizeof pcm)
		qt_fatal("QEMU made no WAV file, or a long one");
	size = (size_t)s.st_size - HEADER;
	frames = (unsigned)(size / 4);
	qt_load(WAVE_FILE, HEADER, pcm, frames * 4u);
	at = 0;
	wave_silence();
	if (qt_fault("wrong-sample"))
		pcm[2 * (at + 12345) + 1]++;
	if (qt_fault("lost-frame"))
		memmove(pcm + 2 * (at + 9999), pcm + 2 * (at + 10000), 4u * (--frames - at - 9999));
	at = 0;
	qt_log("%u frames in the WAV file", frames);
}

unsigned wave_silence(void)
{
	unsigned from = at;

	while (at < frames && !pcm[2 * at] && !pcm[2 * at + 1])
		at++;
	return at - from;
}

/* The left and right sample of the next frame, give or take. */
static bool frame_is(double left, double right, double most_left, double most_right)
{
	double l, r;

	if (at >= frames)
		return false;
	l = pcm[2 * at] - left;
	r = pcm[2 * at + 1] - right;
	if (l > most_left || l < -most_left || r > most_right || r < -most_right)
		return false;
	at++;
	return true;
}

/* How many frames of noise follow, at most count. */
static unsigned noise_here(unsigned seed, unsigned first, unsigned count, unsigned left, unsigned right, int mono)
{
	unsigned i;

	for (i = 0; i < count; i++)
		if (!frame_is(wave_noise(seed, first + i, 0) * (double)left / 255,
			      wave_noise(seed, first + i, !mono) * (double)right / 255, left != 255, right != 255))
			break;
	return i;
}

static bool report(const char *name, unsigned n, unsigned count)
{
	if (n == count)
		return qt_check(true, "WAV: %s, all %u frames", name, count);
	return qt_check(false, "WAV: %s: frame %u of %u is %d, %d, at %u of the file's %u", name, n, count,
			at < frames ? pcm[2 * at] : 0, at < frames ? pcm[2 * at + 1] : 0, at, frames);
}

void wave_check_noise(const char *name, unsigned seed, unsigned first, unsigned count, unsigned left,
		      unsigned right, int mono)
{
	report(name, noise_here(seed, first, count, left, right, mono), count);
}

unsigned wave_check_gaps(const char *name, unsigned seed, unsigned periods, unsigned period, unsigned *gaps)
{
	unsigned i, n = 0, gap, silent = 0;

	*gaps = 0;
	for (i = 0; i < periods; i++) {
		gap = i ? wave_silence() : 0;
		silent += gap;
		*gaps += gap != 0;
		n += noise_here(seed, i * period, period, 255, 255, 0);
		if (n != (i + 1) * period)
			break;
	}
	report(name, n, periods * period);
	return silent;
}

/* QEMU resamples by linear interpolation. The left channel rises by 480 a frame
 * at first, which gives the resampler's phase. The tolerance is 2 for rounding
 * and what an error of 0.003 frames in the phase explains. */
void wave_check_rate(unsigned rate, unsigned count)
{
	static const unsigned lengths[2] = { 100, 63 };
	double step = (double)rate / RATE, phase = 0, x, value[2], most[2];
	unsigned i, c, k, total;
	char name[32];

	snprintf(name, sizeof name, "%u Hz", rate);
	if (!qt_check(at + 22 < frames, "WAV: %s: there is a signal", name))
		return;
	for (i = 2; i < 22; i++)
		phase += (pcm[2 * (at + i)] / 480.0 - i * step) / 20;
	if (!qt_check(phase >= 0 && phase < 2, "WAV: %s: starts at frame %.3f", name, phase))
		return;
	total = (unsigned)((count - phase) / step) + 1;
	for (i = 0; i < total; i++) {
		x = i * step + phase;
		k = (unsigned)x;
		for (c = 0; c < 2; c++) {
			double a = k < count ? wave_triangle(k, lengths[c]) : 0;
			double b = k + 1 < count ? wave_triangle(k + 1, lengths[c]) : 0;

			value[c] = a + (b - a) * (x - k);
			most[c] = 2 + 0.003 * (b > a ? b - a : a - b);
		}
		if (!frame_is(value[0], value[1], most[0], most[1]))
			break;
	}
	report(name, i, total);
}

void wave_check_end(void)
{
	wave_silence();
	qt_check(at == frames, "WAV: nothing else in it, up to frame %u of %u", at, frames);
}
