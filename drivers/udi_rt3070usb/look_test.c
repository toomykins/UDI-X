/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
/* The radio has to stop, and to change the channel, after a look at the chip
 * that failed at any of its steps. Built with RT_STATION and RT_WATCH. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "boot.c"

static unsigned char chip[65536];

/* Answers all requests, but fails the one after `good` others. */
static int run(struct rt_boot *b, int result, int good)
{
	int limit = 5000;
	while (result == RT_CONTROL || result == RT_WAIT) {
		assert(limit--);
		if (result == RT_CONTROL && !good--) {
			result = rt_complete(b, 0, 0);
			continue;
		}
		if (result == RT_CONTROL && b->input)
			memcpy(b->data, chip + b->index, b->length);
		else if (result == RT_CONTROL) {
			memcpy(chip + b->index, b->data, b->length);
			if (b->index == 0x500 || b->index == 0x101c)
				chip[b->index + 2] &= ~2;	/* no longer busy */
		}
		result = rt_complete(b, 1, b->length);
	}
	return result;
}

int main(void)
{
	static struct rt_boot b;
	unsigned freq;
	int good, result;
	for (freq = 0; freq <= 2437; freq += 2437)
		for (good = 0, result = RT_FAILED; result != RT_READY; ++good) {
			memset(&b, 0, sizeof b);
			memset(chip, 0, sizeof chip);
			b.running = b.prepared = 1;
			chip[0x1004] = 12;
			chip[0x2a2] = 0xc0;
			result = run(&b, rt_look(&b), good);
			assert(chip[0x1004] == 12);
			assert(run(&b, rt_station(&b, !!freq, freq, 0, NULL), -1) == RT_READY);
			assert(b.running == !!freq && b.freq == freq);
			assert(chip[0x1004] == (freq ? 12 : 0) && chip[0x2a2] == (freq ? 0xc0 : 0));
		}
	assert(good > RT_COUNTERS);
	puts("PASS RT3070 stops and tunes after a failed look");
	return 0;
}
