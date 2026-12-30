/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* HD Audio boot: playback through udi_hda into QEMU's WAV file backend. The
 * samples are computed test patterns. hda_wave.py computes them again on the
 * host and compares them with the file, so keep the two in step. */
#include "mk.h"
#include "mk_udi.h"
#include "mk_audio.h"

#define PERIOD		1024U		/* frames */
#define PERIODS		8U		/* in the driver's ring */
#define DEPTH		10U		/* buffers in flight, at most MK_AUDIO_BUFFERS */
#define FRAME		4U		/* bytes: two S16 channels */
#define LAST_FRAMES	(PERIOD / 2)	/* the driver pads the last period */
#define TIMEOUT		5000		/* ms, per request */

/* The codec model drops what it still buffers when a stream stops. Each
 * segment therefore ends with several periods of silence. */
static const struct segment {
	const char *name;
	unsigned rate, seed;		/* seed 0: triangle waves */
	unsigned frames, periods;	/* signal; all, with the silence */
	int mute, left, right;		/* volume in dB */
} segments[] = {
	{ "48000 Hz", 48000, 1, 30001, 36, 0, 0, 0 },
	{ "muted", 48000, 2, 20001, 26, 1, 0, 0 },
	{ "left -37 dB", 48000, 3, 20001, 26, 0, -37, 0 },
	{ "44100 Hz", 44100, 0, 30000, 36, 0, 0, 0 },
};
#define NSEGMENTS	(sizeof segments / sizeof segments[0])

static mk_u8 pcm[DEPTH][PERIOD * FRAME];
static unsigned volume, mute;		/* control IDs */
static int passes;

static int
noise(unsigned seed, unsigned frame, unsigned channel)
{
	mk_u32 x = (seed << 20 | frame << 1 | channel) * 0x9E3779B1U;

	x ^= x >> 15;
	x *= 0x85EBCA6BU;
	x ^= x >> 13;
	return ((int)(x & 0x3FFF) - 0x2000) | 1;	/* never 0 */
}

static int
triangle(unsigned frame, unsigned length)
{
	int v = (int)(frame % length * 48000 / length);

	return v < 12000 ? v : v < 36000 ? 24000 - v : v - 48000;
}

static void
fill(mk_u8 *p, const struct segment *s, unsigned first)
{
	unsigned i, c;
	int v;

	for (i = first; i < first + PERIOD; i++)
		for (c = 0; c < 2; c++) {
			v = i >= s->frames ? 0 : s->seed ? noise(s->seed, i, c) :
			    triangle(i, c ? 63 : 100);
			*p++ = (mk_u8)v;
			*p++ = (mk_u8)((unsigned)v >> 8);
		}
}

static void
step(void)
{
	if (!mk_udi_poll())
		mk_idle();
}

/* The status of the request just queued. */
static enum mk_audio_status
finish(int queued)
{
	enum mk_audio_status status;
	mk_u64 until = mk_ticks + TIMEOUT;

	if (queued != 0) {
		mk_printf("FAIL: hda: request not accepted\n");
		return MK_AUDIO_FAILED;
	}
	while (!mk_audio_done(&status)) {
		if (mk_ticks >= until) {
			mk_printf("FAIL: hda: request timeout\n");
			return MK_AUDIO_FAILED;
		}
		step();
	}
	return status;
}

static int
stream_op(enum mk_audio_stream_op op, struct mk_audio_stream *st)
{
	enum mk_audio_status status = finish(mk_audio_stream(op, st));

	if (status != MK_AUDIO_OK)
		mk_printf("FAIL: hda: stream request %d: status %d\n", op, status);
	return status == MK_AUDIO_OK;
}

static struct mk_audio_stream
format(unsigned rate)
{
	struct mk_audio_stream st = {
		.endpoint = 0, .format = MK_AUDIO_S16, .channels = 2,
		.periods = PERIODS, .rate = rate, .period_frames = PERIOD
	};

	return st;
}

static int
wait_returned(struct mk_audio_ack *a)
{
	mk_u64 until = mk_ticks + TIMEOUT;

	while (!mk_audio_returned(a)) {
		if (mk_ticks >= until) {
			mk_printf("FAIL: hda: no buffer returned\n");
			return 0;
		}
		step();
	}
	return 1;
}

static int
function_check(void)
{
	mk_u64 until = mk_ticks + TIMEOUT;
	struct mk_audio_endpoint e;
	struct mk_audio_control c;
	unsigned endpoints, controls, i, found = 0;

	while (!mk_audio_ready(&endpoints, &controls)) {
		if (mk_ticks >= until) {
			mk_printf("FAIL: hda: no client bound to an audio function\n");
			return 0;
		}
		mk_udi_run(1);
	}
	mk_udi_report();
	if (endpoints != 1 || finish(mk_audio_endpoint(0, &e)) != MK_AUDIO_OK ||
	    e.direction != MK_AUDIO_PLAYBACK || e.formats != 1U << MK_AUDIO_S16 ||
	    e.rates != (MK_AUDIO_RATE_44100 | MK_AUDIO_RATE_48000) ||
	    e.channels_min != 2 || e.channels_max != 2 || e.period_min > PERIOD ||
	    e.period_max < PERIOD || e.periods_max < PERIODS) {
		mk_printf("FAIL: hda: not one stereo S16 playback endpoint (%u)\n", endpoints);
		return 0;
	}
	for (i = 0; i < controls; i++) {
		if (finish(mk_audio_control(MK_AUDIO_INFO, i, &c)) != MK_AUDIO_OK) {
			mk_printf("FAIL: hda: control %u\n", i);
			return 0;
		}
		if (c.usage == MK_AUDIO_VOLUME && c.values == 2 && c.min <= -37 * 256 &&
		    c.max == 0 && c.step == 256) {
			volume = i;
			found |= 1;
		} else if (c.usage == MK_AUDIO_MUTE && c.values == 1) {
			mute = i;
			found |= 2;
		}
	}
	if (found != 3) {
		mk_printf("FAIL: hda: no stereo volume or no mute among %u controls\n", controls);
		return 0;
	}
	mk_printf("PASS: hda playback endpoint, volume and mute controls\n");
	passes++;
	return 1;
}

static int
refused(const char *what, struct mk_audio_stream st, enum mk_audio_status want)
{
	enum mk_audio_status status = finish(mk_audio_stream(MK_AUDIO_OPEN, &st));

	if (status == want)
		return 1;
	mk_printf("FAIL: hda: open with %s: status %d, expected %d\n", what, status, want);
	return 0;
}

static int
refusal_check(void)
{
	struct mk_audio_stream st = format(22050), open = format(48000);
	struct mk_audio_ack a;
	int ok;

	ok = refused("22050 Hz", st, MK_AUDIO_UNSUPPORTED);
	st = open;
	st.channels = 1;
	ok &= refused("one channel", st, MK_AUDIO_UNSUPPORTED);
	st = open;
	st.format = MK_AUDIO_S32;
	ok &= refused("S32", st, MK_AUDIO_UNSUPPORTED);
	st = open;
	st.period_frames = PERIOD - 1;
	ok &= refused("a misaligned period", st, MK_AUDIO_INVALID);
	st = open;
	st.endpoint = 1;
	ok &= refused("a missing endpoint", st, MK_AUDIO_INVALID);
	if (!ok || !stream_op(MK_AUDIO_OPEN, &open))
		return 0;
	ok = refused("the endpoint in use", format(48000), MK_AUDIO_UNAVAILABLE);
	if (mk_audio_play(open.stream, 99, pcm[0], sizeof pcm[0] / 2, 0) != 0 ||
	    !wait_returned(&a))
		return 0;
	if (a.tag != 99 || a.status != MK_AUDIO_INVALID || a.frames != 0) {
		mk_printf("FAIL: hda: short buffer: status %d, %u frames\n", a.status, a.frames);
		ok = 0;
	}
	if (!stream_op(MK_AUDIO_CLOSE, &open) || !ok)
		return 0;
	mk_printf("PASS: hda refuses 6 bad streams and a short buffer\n");
	passes++;
	return 1;
}

/* Close a running stream. The host file gets silence. */
static int
abort_check(void)
{
	struct mk_audio_stream st = format(48000);
	struct mk_audio_ack a;
	unsigned i, played = 1, aborted = 0;

	memset(pcm, 0, sizeof pcm);
	if (!stream_op(MK_AUDIO_OPEN, &st))
		return 0;
	for (i = 0; i < PERIODS; i++)
		if (mk_audio_play(st.stream, i, pcm[i], sizeof pcm[i], 0) != 0) {
			mk_printf("FAIL: hda: buffer %u not accepted\n", i);
			return 0;
		}
	if (!stream_op(MK_AUDIO_START, &st) || !wait_returned(&a))
		return 0;
	if (a.tag != 0 || a.status != MK_AUDIO_OK) {
		mk_printf("FAIL: hda: first buffer: tag %u status %d\n", a.tag, a.status);
		return 0;
	}
	if (!stream_op(MK_AUDIO_CLOSE, &st))
		return 0;
	/* On a slow host a few more may have been played before the close. */
	for (i = 1; mk_audio_returned(&a); i++)
		if (a.tag == i && a.status == MK_AUDIO_ABORTED && a.frames == 0)
			aborted++;
		else if (a.tag == i && a.status == MK_AUDIO_OK && !aborted)
			played++;
	if (i != PERIODS || !aborted || played + aborted != PERIODS) {
		mk_printf("FAIL: hda: close returned %u of %u buffers, %u aborted\n",
			  i, PERIODS, aborted);
		return 0;
	}
	mk_printf("PASS: hda close aborts %u queued buffers\n", aborted);
	passes++;
	return 1;
}

static int
set_control(unsigned id, int left, int right)
{
	struct mk_audio_control c = { .value = { left, right } };

	if (finish(mk_audio_control(MK_AUDIO_SET, id, &c)) == MK_AUDIO_OK) {
		c.value[0] = c.value[1] = 1;
		if (finish(mk_audio_control(MK_AUDIO_GET, id, &c)) == MK_AUDIO_OK &&
		    c.value[0] == left && c.value[1] == right)
			return 1;
	}
	mk_printf("FAIL: hda: control %u did not take %d, %d\n", id, left, right);
	return 0;
}

/* Keep DEPTH buffers queued, then drain. Every buffer must come back in
 * order, played in full and at the right position. */
static int
stream_segment(const struct segment *s, struct mk_audio_stream *st)
{
	unsigned sent = 0, done = 0, frames;
	int started = 0, draining = 0, last;
	enum mk_audio_status status;
	struct mk_audio_ack a;
	mk_u64 until = 0;

	for (;;) {
		while (sent < s->periods && sent - done < DEPTH) {
			last = sent == s->periods - 1;
			frames = last ? LAST_FRAMES : PERIOD;
			fill(pcm[sent % DEPTH], s, sent * PERIOD);
			if (mk_audio_play(st->stream, sent, pcm[sent % DEPTH],
					  frames * FRAME, last) != 0) {
				mk_printf("FAIL: hda %s: buffer %u not accepted\n", s->name, sent);
				return 0;
			}
			sent++;
		}
		if (!started) {
			if (!stream_op(MK_AUDIO_START, st))
				return 0;
			started = 1;
			until = mk_ticks + s->periods * PERIOD * 1000UL / s->rate + TIMEOUT;
		}
		if (sent == s->periods && !draining) {
			if (mk_audio_stream(MK_AUDIO_DRAIN, st) != 0) {
				mk_printf("FAIL: hda %s: drain not accepted\n", s->name);
				return 0;
			}
			draining = 1;
		}
		while (mk_audio_returned(&a)) {
			frames = done == s->periods - 1 ? LAST_FRAMES : PERIOD;
			if (a.tag != done || a.status != MK_AUDIO_OK || a.frames != frames ||
			    a.discontinuity || a.position != (done + 1UL) * PERIOD) {
				mk_printf("FAIL: hda %s: buffer %u: tag %u status %d, %u frames, "
					  "gap %u, position %lu\n", s->name, done, a.tag,
					  a.status, a.frames, a.discontinuity, a.position);
				return 0;
			}
			done++;
		}
		if (draining && mk_audio_done(&status))
			break;
		if (mk_ticks >= until) {
			mk_printf("FAIL: hda %s: timeout after %u of %u buffers\n",
				  s->name, done, s->periods);
			return 0;
		}
		step();
	}
	/* The ring runs on, silent, until the driver has stopped it. */
	if (status != MK_AUDIO_OK || done != s->periods || st->xruns || mk_audio_faults() ||
	    st->position < (mk_u64)s->periods * PERIOD ||
	    st->position >= (mk_u64)(s->periods + PERIODS) * PERIOD) {
		mk_printf("FAIL: hda %s: drain status %d, %u of %u buffers, %u xruns, %u faults, "
			  "position %lu\n", s->name, status, done, s->periods, st->xruns,
			  mk_audio_faults(), st->position);
		return 0;
	}
	return 1;
}

static int
play(const struct segment *s, unsigned irq)
{
	struct mk_audio_stream st = format(s->rate);
	mk_u64 irqs, start, ms, want = s->periods * PERIOD * 1000UL / s->rate;

	if (!stream_op(MK_AUDIO_OPEN, &st) || !set_control(mute, s->mute, 0) ||
	    !set_control(volume, s->left * 256, s->right * 256))
		return 0;
	irqs = mk_irq_count((int)irq);
	start = mk_ticks;
	if (!stream_segment(s, &st))
		return 0;
	ms = mk_ticks - start;
	irqs = mk_irq_count((int)irq) - irqs;
	if (!stream_op(MK_AUDIO_CLOSE, &st))
		return 0;
	/* One completion interrupt a period: a tick alone would be too slow. */
	if (irqs < s->periods) {
		mk_printf("FAIL: hda %s: %lu interrupts for %u periods\n", s->name, irqs, s->periods);
		return 0;
	}
	if (ms < want * 8 / 10 || ms > want * 13 / 10) {
		mk_printf("FAIL: hda %s: played in %lu ms, expected %lu\n", s->name, ms, want);
		return 0;
	}
	mk_printf("PASS: hda play %s: %u frames in %u periods, %lu interrupts, %lu ms\n",
		  s->name, s->frames, s->periods, irqs, ms);
	passes++;
	return 1;
}

static int
run(unsigned irq)
{
	unsigned i;

	if (irq >= 16) {
		mk_printf("FAIL: hda: no interrupt line\n");
		return 0;
	}
	if (!function_check() || !refusal_check() || !abort_check())
		return 0;
	for (i = 0; i < NSEGMENTS; i++)
		if (!play(&segments[i], irq))
			return 0;
	return 1;
}

int
mk_hda_tests(unsigned irq)
{
	int failed = !run(irq);

	mk_printf("MK HDA RESULT: %d passed, %d failed\n", passes, failed);
	return failed;
}
