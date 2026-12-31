/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's sb16 through udi_sb16 and the shared audio client. The guest plays
 * computed patterns into a WAV file. wave_check.py computes them again and
 * compares, so keep the two in step. The card's mixer and the PC's DMA
 * controllers are read here as well, behind the driver's back. */
#include "group.h"
#include "mk_udi.h"
#include "mk_audio.h"

#define PERIOD		1024U		/* frames */
#define PERIODS		8U		/* in the driver's ring */
#define DEPTH		10U		/* buffers in flight, at most MK_AUDIO_BUFFERS */
#define TIMEOUT		5000		/* ms, per request */
#define U8		0		/* UDI_X_AUDIO_FMT_U8 */
#define S16		MK_AUDIO_S16
#define DB		256		/* the unit of volumes */

enum { MASTER, VOICE, CONTROLS };

/* Where the card is: variant "moved" has everything somewhere else. */
static mk_isa_dev_t card[] = {
	{ .vendor = MK_ISA_VENDOR, .device = 0xB003,
	  .reg = { { 0x220, 16, 0 } }, .irq = { 5 }, .dma = 1 << 1 | 1 << 5 },
	{ 0 }
};
static mk_u16 port = 0x220;
static unsigned line = 5, narrow = 1, wide = 5;

static mk_u8 pcm[MK_AUDIO_BUFFERS][PERIOD * 4];

/* ---- the hardware ------------------------------------------------------- */

static unsigned
mixer(unsigned reg)
{
	mk_outb((mk_u16)(port + 4), (mk_u8)reg);
	return mk_inb((mk_u16)(port + 5));
}

/* QEMU shows the masks of the two controllers at 0x09 and 0xD2. */
static int
dma_open(unsigned channel)
{
	return !(mk_inb(channel < 4 ? 0x09 : 0xD2) >> (channel & 3) & 1);
}

/* transfers left in a lap of a channel, less one */
static unsigned
dma_count(unsigned channel)
{
	mk_u16 reg = (mk_u16)(channel < 4 ? 2 * channel + 1 : 0xC2 + 4 * (channel - 4));
	unsigned low;

	mk_outb(channel < 4 ? 0x0C : 0xD8, 0);
	low = mk_inb(reg);
	return low | (unsigned)mk_inb(reg) << 8;
}

/* ---- signals ------------------------------------------------------------ */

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

/* seed 0: triangle waves. Silence from frame `end' on. 8 bits get the upper
 * half of the noise, and are never 0x80, which is silent. */
static void
fill(mk_u8 *p, const struct mk_audio_stream *st, unsigned seed, unsigned first,
     unsigned count, unsigned end)
{
	unsigned i, c;
	int v;

	for (i = first; i < first + count; i++)
		for (c = 0; c < st->channels; c++) {
			v = i >= end ? 0 : seed ? noise(seed, i, c) :
			    triangle(i, c ? 63 : 100);
			if (st->format == U8) {
				*p++ = (mk_u8)(0x80 + (v ? (v >> 7) | 1 : 0));
				continue;
			}
			*p++ = (mk_u8)v;
			*p++ = (mk_u8)((unsigned)v >> 8);
		}
}

/* ---- requests ----------------------------------------------------------- */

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
		mk_printf("sb16: request not accepted\n");
		return MK_AUDIO_FAILED;
	}
	while (!mk_audio_done(&status)) {
		if (mk_ticks >= until) {
			mk_printf("sb16: request timeout\n");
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

	return status == MK_AUDIO_OK ||
	       mk_fail("sb16: stream request %d: status %d", op, status);
}

static struct mk_audio_stream
format(unsigned rate, unsigned fmt, unsigned channels)
{
	struct mk_audio_stream st = {
		.format = fmt, .channels = channels, .periods = PERIODS, .rate = rate,
		.period_frames = PERIOD
	};

	return st;
}

static unsigned
frame_size(const struct mk_audio_stream *st)
{
	return st->channels * (st->format == S16 ? 2U : 1U);
}

/* Queue buffer `tag' with what pcm[index] has, a whole period. */
static int
queue(const struct mk_audio_stream *st, unsigned tag, unsigned index, int last)
{
	return mk_audio_play(st->stream, tag, pcm[index], st->period_frames * frame_size(st),
			     last) == 0 ||
	       mk_fail("sb16: buffer %u not accepted", tag);
}

static int
wait_returned(struct mk_audio_ack *a)
{
	mk_u64 until = mk_ticks + TIMEOUT;

	while (!mk_audio_returned(a)) {
		if (mk_ticks >= until)
			return mk_fail("sb16: no buffer returned");
		step();
	}
	return 1;
}

/* A buffer must have come back in order, done in full and at its position. */
static int
good(const struct mk_audio_ack *a, unsigned tag, unsigned frames, unsigned long position)
{
	return (a->tag == tag && a->status == MK_AUDIO_OK && a->frames == frames &&
		!a->discontinuity && a->position == position) ||
	       mk_fail("sb16: buffer %u: tag %u status %d, %u frames, gap %u, position %lu",
		       tag, a->tag, a->status, a->frames, a->discontinuity, a->position);
}

/* ---- function, mixer, refusals ------------------------------------------ */

static int
function(void)
{
	unsigned endpoints = 0, controls = 0, i;
	struct mk_audio_endpoint e;
	struct mk_audio_control c;

	if (!mk_audio_ready(&endpoints, &controls) || endpoints != 1 || controls != CONTROLS)
		return mk_fail("sb16: %u endpoints, %u controls", endpoints, controls);
	if (finish(mk_audio_endpoint(0, &e)) != MK_AUDIO_OK || e.direction != MK_AUDIO_PLAYBACK ||
	    e.formats != (1U << U8 | 1U << S16) || e.rates != 0x8000003F ||
	    e.channels_min != 1 || e.channels_max != 2 || e.period_min != 512 ||
	    e.period_max != PERIOD || e.periods_max != PERIODS)
		return mk_fail("sb16: the endpoint is not as expected");
	if (finish(mk_audio_endpoint(1, &e)) != MK_AUDIO_INVALID)
		return mk_fail("sb16: a second endpoint");
	for (i = 0; i < controls; i++)
		if (finish(mk_audio_control(MK_AUDIO_INFO, i, &c)) != MK_AUDIO_OK ||
		    c.usage != MK_AUDIO_VOLUME || c.values != 2 || c.min != -62 * DB ||
		    c.max != 0 || c.step != 2 * DB || c.value[0] != c.min ||
		    c.value[1] != c.min || c.target != 0 ||
		    c.target_kind != (i == MASTER ? MK_AUDIO_ON_TERMINAL : MK_AUDIO_ON_ENDPOINT))
			return mk_fail("sb16: control %u is not as expected", i);
	return mk_pass("sb16 has a playback endpoint and 2 volumes");
}

static int
volume(unsigned id, int left, int right, int want_left, int want_right)
{
	struct mk_audio_control c = { .value = { left, right } };
	int i;

	for (i = 0; i < 2; i++)
		if (finish(mk_audio_control(i ? MK_AUDIO_GET : MK_AUDIO_SET, id, &c)) !=
		    MK_AUDIO_OK || c.value[0] != want_left || c.value[1] != want_right)
			return mk_fail("sb16: volume %u, set to %d and %d, is %d and %d", id, left,
				       right, c.value[0], c.value[1]);
	return 1;
}

/* QEMU's card has the mixer's registers, but they do not change the sound. */
static int
registers(void)
{
	static const mk_u8 quiet[] = {
		0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3A, 0x3B, 0x3C,
		0x41, 0x42
	};
	static const mk_u8 flat[] = { 0x44, 0x45, 0x46, 0x47 };
	struct mk_audio_control c = { .value = { 0, 0 } };
	unsigned i, irq = mixer(0x80), dma = mixer(0x81);

	if (irq != (line == 5 ? 2 : 4) || dma != (1U << narrow | 1U << wide))
		return mk_fail("sb16: mixer has IRQ %x, DMA %x", irq, dma);
	for (i = 0; i < sizeof quiet; i++)
		if (mixer(quiet[i]) != 0)
			return mk_fail("sb16: mixer register %x is %x at first", quiet[i],
				       mixer(quiet[i]));
	for (i = 0; i < sizeof flat; i++)
		if (mixer(flat[i]) != 0x80)
			return mk_fail("sb16: tone register %x is %x", flat[i], mixer(flat[i]));
	/* rounded to a step, and limited */
	if (!volume(MASTER, 0, -62 * DB, 0, -62 * DB) ||
	    !volume(VOICE, -3 * DB - 1, 99999, -4 * DB, 0) ||
	    !volume(MASTER, -2 * DB, -99999, -2 * DB, -62 * DB))
		return 0;
	if (mixer(0x30) != 0xF0 || mixer(0x31) != 0 || mixer(0x32) != 0xE8 || mixer(0x33) != 0xF8)
		return mk_fail("sb16: volume registers %x %x %x %x", mixer(0x30), mixer(0x31),
			       mixer(0x32), mixer(0x33));
	if (finish(mk_audio_control(MK_AUDIO_GET, CONTROLS, &c)) != MK_AUDIO_INVALID)
		return mk_fail("sb16: a third control");
	return volume(MASTER, 0, 0, 0, 0) && volume(VOICE, 0, 0, 0, 0) &&
	       mk_pass("sb16 volumes set the mixer's registers, other sources are off");
}

static int
refusals(void)
{
	static const struct {
		const char *what;
		unsigned endpoint, rate, format, channels, period, periods;
		enum mk_audio_status want;
	} bad[] = {
		{ "4999 Hz", 0, 4999, S16, 2, PERIOD, 8, MK_AUDIO_UNSUPPORTED },
		{ "45001 Hz", 0, 45001, S16, 2, PERIOD, 8, MK_AUDIO_UNSUPPORTED },
		{ "S32", 0, 44100, MK_AUDIO_S32, 2, PERIOD, 8, MK_AUDIO_UNSUPPORTED },
		{ "3 channels", 0, 44100, U8, 3, PERIOD, 8, MK_AUDIO_UNSUPPORTED },
		{ "no channel", 0, 44100, U8, 0, PERIOD, 8, MK_AUDIO_UNSUPPORTED },
		{ "a long period", 0, 44100, S16, 2, PERIOD + 1, 8, MK_AUDIO_INVALID },
		{ "a short period", 0, 44100, S16, 2, 511, 8, MK_AUDIO_INVALID },
		{ "9 periods", 0, 44100, S16, 2, PERIOD, 9, MK_AUDIO_INVALID },
		{ "1 period", 0, 44100, S16, 2, PERIOD, 1, MK_AUDIO_INVALID },
		{ "a missing endpoint", 1, 44100, S16, 2, PERIOD, 8, MK_AUDIO_INVALID }
	};
	struct mk_audio_stream st, open = format(44100, S16, 2);
	enum mk_audio_status status;
	struct mk_audio_ack a;
	unsigned i;

	for (i = 0; i < sizeof bad / sizeof bad[0]; i++) {
		st = format(bad[i].rate, bad[i].format, bad[i].channels);
		st.endpoint = bad[i].endpoint;
		st.period_frames = bad[i].period;
		st.periods = bad[i].periods;
		status = finish(mk_audio_stream(MK_AUDIO_OPEN, &st));
		if (status != bad[i].want)
			return mk_fail("sb16: open with %s: status %d", bad[i].what, status);
	}
	st = open;
	if (finish(mk_audio_stream(MK_AUDIO_START, &st)) != MK_AUDIO_INVALID)
		return mk_fail("sb16: start of a closed stream accepted");
	if (!stream_op(MK_AUDIO_OPEN, &open))
		return 0;
	if (finish(mk_audio_stream(MK_AUDIO_OPEN, &st)) != MK_AUDIO_UNAVAILABLE)
		return mk_fail("sb16: opened twice");
	if (mk_audio_play(open.stream, 99, pcm[0], sizeof pcm[0] / 2, 0) != 0 ||
	    !wait_returned(&a))
		return 0;
	if (a.tag != 99 || a.status != MK_AUDIO_INVALID || a.frames != 0)
		return mk_fail("sb16: short buffer: status %d, %u frames", a.status, a.frames);
	return stream_op(MK_AUDIO_CLOSE, &open) &&
	       mk_pass("sb16 refuses 12 bad streams and a short buffer");
}

/* ---- playback, compared by the host ------------------------------------- */

/* QEMU drops what it still buffers when a stream stops. Each segment
 * therefore ends with several periods of silence. */
struct segment {
	const char *name;
	unsigned rate, format, channels, seed;
	unsigned frames, count;		/* signal; periods with the silence */
	unsigned period, periods;
};
static const struct segment plain[] = {
	{ "S16 stereo", 44100, S16, 2, 1, 30001, 36, PERIOD, 8 },
	{ "U8 stereo", 44100, U8, 2, 3, 15001, 21, PERIOD, 8 },
	{ "S16 mono", 44100, S16, 1, 2, 15001, 21, PERIOD, 8 },
	{ "U8 mono", 44100, U8, 1, 4, 15001, 21, PERIOD, 8 },
	{ "7 periods of 999 frames", 44100, S16, 2, 5, 35001, 42, 999, 7 },
	{ "2 periods of 512 frames", 44100, S16, 2, 10, 15001, 40, 512, 2 },
	{ "45000 Hz", 45000, S16, 2, 0, 30000, 36, PERIOD, 8 },
	{ "22050 Hz", 22050, S16, 2, 0, 12000, 18, PERIOD, 4 },
	{ "5000 Hz", 5000, S16, 2, 0, 4000, 14, 512, 4 },
};
static const struct segment moved[] = {
	{ "S16 stereo", 44100, S16, 2, 1, 30001, 36, PERIOD, 8 },
	{ "U8 stereo", 44100, U8, 2, 3, 15001, 21, PERIOD, 8 },
};
static const struct segment odd8 =
	{ "5 periods of 777 bytes", 44100, U8, 1, 6, 20001, 32, 777, 5 };
static const struct segment polled =
	{ "without interrupts", 44100, S16, 2, 7, 20001, 26, PERIOD, 8 };
static const struct segment again =
	{ "with interrupts again", 44100, U8, 2, 8, 20001, 26, PERIOD, 8 };

/* Keep DEPTH buffers queued, then drain. */
static int
stream_segment(const struct segment *s, struct mk_audio_stream *st)
{
	unsigned sent = 0, done = 0, frames;
	int started = 0, draining = 0, last;
	enum mk_audio_status status;
	struct mk_audio_ack a;
	mk_u64 until = 0;

	for (;;) {
		while (sent < s->count && sent - done < DEPTH) {
			last = sent == s->count - 1;
			frames = last ? s->period / 2 : s->period;	/* it pads this */
			fill(pcm[sent % DEPTH], st, s->seed, sent * s->period, s->period,
			     s->frames);
			if (mk_audio_play(st->stream, sent, pcm[sent % DEPTH],
					  frames * frame_size(st), last) != 0)
				return mk_fail("sb16 %s: buffer %u not accepted", s->name, sent);
			sent++;
		}
		if (!started) {
			if (!stream_op(MK_AUDIO_START, st))
				return 0;
			started = 1;
			until = mk_ticks + s->count * s->period * 1000UL / s->rate + TIMEOUT;
			if (dma_open(narrow) != (s->format == U8) ||
			    dma_open(wide) != (s->format == S16))
				return mk_fail("sb16 %s: not on its DMA channel", s->name);
		}
		if (sent == s->count && !draining) {
			if (mk_audio_stream(MK_AUDIO_DRAIN, st) != 0)
				return mk_fail("sb16 %s: drain not accepted", s->name);
			draining = 1;
		}
		while (mk_audio_returned(&a)) {
			frames = done == s->count - 1 ? s->period / 2 : s->period;
			if (!good(&a, done, frames, (done + 1UL) * s->period))
				return 0;
			done++;
		}
		if (draining && mk_audio_done(&status))
			break;
		if (mk_ticks >= until)
			return mk_fail("sb16 %s: timeout after %u of %u buffers", s->name, done,
				       s->count);
		step();
	}
	/* The ring runs on, silent, until the driver has stopped it. */
	if (status != MK_AUDIO_OK || done != s->count || st->xruns ||
	    st->position < (mk_u64)s->count * s->period ||
	    st->position > (mk_u64)(s->count + s->periods) * s->period)
		return mk_fail("sb16 %s: drain status %d, %u of %u buffers, %u xruns, "
			       "position %lu", s->name, status, done, s->count, st->xruns,
			       st->position);
	return 1;
}

static int
play(const struct segment *s, int interrupts)
{
	mk_u64 irqs = mk_irq_count((int)line), start = mk_ticks, ms;
	mk_u64 want = s->count * s->period * 1000UL / s->rate;
	struct mk_audio_stream st = format(s->rate, s->format, s->channels);
	unsigned faults = mk_audio_faults();

	st.period_frames = s->period;
	st.periods = s->periods;
	if (!stream_op(MK_AUDIO_OPEN, &st) || !stream_segment(s, &st))
		return 0;
	ms = mk_ticks - start;
	irqs = mk_irq_count((int)line) - irqs;
	if (!stream_op(MK_AUDIO_CLOSE, &st))
		return 0;
	if (dma_open(narrow) || dma_open(wide))
		return mk_fail("sb16 %s: a DMA channel stays open", s->name);
	/* QEMU takes 10 ms of sound at a time, which may end two periods. */
	if (interrupts ? irqs < s->count / 2 : irqs != 0)
		return mk_fail("sb16 %s: %lu interrupts for %u periods", s->name, irqs, s->count);
	if (ms < want * 8 / 10 || ms > want * 13 / 10)
		return mk_fail("sb16 %s: played in %lu ms, expected %lu", s->name, ms, want);
	if (mk_audio_faults() != faults)
		return mk_fail("sb16 %s: %u error events", s->name, mk_audio_faults() - faults);
	return mk_pass("sb16 play %s: %u frames in %u periods, %lu interrupts, %lu ms", s->name,
		       s->frames, s->count, irqs, ms);
}

/* Three periods, nothing for a while, then five more and silence. */
static int
underrun(void)
{
	struct mk_audio_stream st = format(44100, S16, 2);
	unsigned i, faults = mk_audio_faults(), xruns = 0;
	unsigned long at = 0;
	struct mk_audio_ack a;

	if (!stream_op(MK_AUDIO_OPEN, &st))
		return 0;
	for (i = 0; i < MK_AUDIO_BUFFERS; i++) {
		if (i == 3) {
			if (!stream_op(MK_AUDIO_START, &st))
				return 0;
			mk_udi_run(150);
			if (!stream_op(MK_AUDIO_POSITION, &st))
				return 0;
			xruns = st.xruns;
			at = st.position / PERIOD;
		}
		fill(pcm[i], &st, 9, i * PERIOD, PERIOD, 8 * PERIOD);
		if (!queue(&st, i, i, i == MK_AUDIO_BUFFERS - 1))
			return 0;
	}
	/* 150 ms are 6.5 periods. Those after the third were silent. */
	if (xruns < 3 || xruns > 6 || st.position < 6 * PERIOD || st.position > 9 * PERIOD ||
	    mk_audio_faults() == faults)
		return mk_fail("sb16 underrun: %u reported at %lu, %u events", xruns, st.position,
			       mk_audio_faults() - faults);
	if (!stream_op(MK_AUDIO_DRAIN, &st))
		return 0;
	/* The card may have been about to begin its next period, so the first late
	 * buffer has to leave that one out. */
	for (i = 0; mk_audio_returned(&a); i++)
		if (a.tag != i || a.status != MK_AUDIO_OK || a.discontinuity != (i == 3) ||
		    a.position % PERIOD || (a.position == (i + 1UL) * PERIOD) != (i < 3) ||
		    (i == 3 && a.position < (at + 3) * PERIOD))
			return mk_fail("sb16 underrun: buffer %u: status %d, gap %u, position %lu, "
				       "queued in period %lu", a.tag, a.status, a.discontinuity,
				       a.position, at);
	if (i != MK_AUDIO_BUFFERS)
		return mk_fail("sb16 underrun: %u buffers returned", i);
	return stream_op(MK_AUDIO_CLOSE, &st) &&
	       mk_pass("sb16 underrun: silence, then the late buffers");
}

/* With the line masked at the interrupt controller, only the timer can tell. */
static int
no_interrupt(void)
{
	int ok;

	mk_irq_release((int)line);
	ok = play(&polled, 0);
	mk_irq_claim((int)line, 0);
	return ok && play(&again, 1);
}

/* ---- silent for the host ------------------------------------------------ */

/* Open a stream and queue n silent buffers. */
static int
silent(struct mk_audio_stream *st, unsigned n)
{
	unsigned i;

	memset(pcm, st->format == U8 ? 0x80 : 0, sizeof pcm);
	if (!stream_op(MK_AUDIO_OPEN, st))
		return 0;
	for (i = 0; i < n; i++)
		if (!queue(st, i, i, 0))
			return 0;
	return 1;
}

/* End a running stream with FLUSH or CLOSE. */
static int
abort_check(enum mk_audio_stream_op op)
{
	const char *name = op == MK_AUDIO_FLUSH ? "flush" : "close";
	struct mk_audio_stream st = format(44100, S16, 2);
	unsigned i, done = 1, aborted = 0;
	struct mk_audio_ack a;

	if (!silent(&st, PERIODS) || !stream_op(MK_AUDIO_START, &st) || !wait_returned(&a) ||
	    !good(&a, 0, PERIOD, PERIOD) || !stream_op(op, &st))
		return 0;
	for (i = 1; mk_audio_returned(&a); i++)
		if (a.tag == i && a.status == MK_AUDIO_ABORTED && a.frames == 0)
			aborted++;
		else if (a.tag == i && a.status == MK_AUDIO_OK && !aborted)
			done++;
	if (i != PERIODS || !aborted || done + aborted != PERIODS || dma_open(wide))
		return mk_fail("sb16: %s returned %u of %u buffers, %u aborted", name, i, PERIODS,
			       aborted);
	if (finish(mk_audio_stream(MK_AUDIO_CLOSE, &st)) !=
	    (op == MK_AUDIO_FLUSH ? MK_AUDIO_OK : MK_AUDIO_INVALID))
		return mk_fail("sb16: wrong state after %s", name);
	return mk_pass("sb16 %s aborts %u queued buffers", name, aborted);
}

/* STOP keeps what was not played, START goes on with it from position 0. */
static int
stop_start(void)
{
	struct mk_audio_stream st = format(44100, U8, 2);
	unsigned long at, count;
	unsigned i, before;
	struct mk_audio_ack a;

	if (!silent(&st, 10) || !stream_op(MK_AUDIO_START, &st))
		return 0;
	mk_udi_run(80);			/* 3.4 periods */
	if (!stream_op(MK_AUDIO_POSITION, &st))
		return 0;
	at = st.position;
	if (!stream_op(MK_AUDIO_STOP, &st))
		return 0;
	if (at < 2 * PERIOD || st.position < at || st.position > 6 * PERIOD || dma_open(narrow))
		return mk_fail("sb16 stop: position %lu, then %lu", at, st.position);
	at = st.position;
	/* what the controller has left must agree, and not change any more */
	count = PERIODS * PERIOD * 2 - at % (PERIODS * PERIOD) * 2 - 1;
	mk_udi_run(50);
	if (dma_count(narrow) != count)
		return mk_fail("sb16 stop: DMA count %u, expected %lu", dma_count(narrow), count);
	for (before = 0; mk_audio_returned(&a); before++)
		if (!good(&a, before, PERIOD, (before + 1UL) * PERIOD))
			return 0;
	if (before != at / PERIOD)
		return mk_fail("sb16 stop: %u buffers returned at %lu", before, at);
	if (finish(mk_audio_stream(MK_AUDIO_STOP, &st)) == MK_AUDIO_OK)
		return mk_fail("sb16 stop: accepted twice");
	if (!stream_op(MK_AUDIO_START, &st) || !stream_op(MK_AUDIO_DRAIN, &st))
		return 0;
	for (i = before; mk_audio_returned(&a); i++)
		if (!good(&a, i, PERIOD, (i - before + 1UL) * PERIOD))
			return 0;
	if (i != 10 || st.xruns)
		return mk_fail("sb16 stop: %u of 10 buffers, %u xruns", i, st.xruns);
	return stream_op(MK_AUDIO_CLOSE, &st) &&
	       mk_pass("sb16 stopped after %u buffers, then played the other %u", before,
		       10 - before);
}

/* Take the edge of a pending interrupt from the 8259 (poll command, end of
 * interrupt), as if it had been lost. The card keeps its line up until someone
 * acknowledges, so no other edge comes by itself. */
static int
lost_interrupt(void)
{
	struct mk_audio_stream st = format(44100, S16, 2);
	unsigned mask, pending, polled_line;
	mk_u64 until, irqs;

	if (!stream_op(MK_AUDIO_OPEN, &st) || !stream_op(MK_AUDIO_START, &st))
		return 0;
	mk_irq_release((int)line);
	for (until = mk_ticks + 100; mk_ticks < until && !(mixer(0x82) & 2); )
		mk_idle();
	pending = mixer(0x82) & 2;
	__asm__ __volatile__("cli");
	mask = mk_inb(0x21);
	mk_outb(0x21, (mk_u8)~(1U << line));
	mk_outb(0x20, 0x0C);
	polled_line = mk_inb(0x20);
	mk_outb(0x20, 0x20);
	mk_outb(0x21, (mk_u8)mask);
	__asm__ __volatile__("sti");
	mk_irq_claim((int)line, 0);
	mk_udi_run(400);
	irqs = mk_irq_count((int)line);
	mk_udi_run(400);		/* 17 periods */
	irqs = mk_irq_count((int)line) - irqs;
	if (!pending || polled_line != (0x80 | line) || irqs < 14)
		return mk_fail("sb16 lost interrupt: status %x, 8259 %x, then %lu in 17 periods",
			       pending, polled_line, irqs);
	return stream_op(MK_AUDIO_CLOSE, &st) &&
	       mk_pass("sb16 gets its interrupts back after a lost one");
}

/* Again and again the driver is late by about one ring, less or more. The count
 * is then found in the period it was in before, often at an earlier place.
 * Nothing is queued, so each period counts as lost. */
static int
laps(void)
{
	struct mk_audio_stream st = format(44100, S16, 2);
	unsigned ring = PERIOD * PERIODS * 1000 / 44100, i;
	unsigned long at;
	mk_u64 start, until;

	if (!stream_op(MK_AUDIO_OPEN, &st) || !stream_op(MK_AUDIO_START, &st))
		return 0;
	start = mk_ticks;
	for (i = 0; i < 16; i++) {
		for (until = mk_ticks + ring * (70 + 5 * i) / 100; mk_ticks < until; )
			mk_idle();
		if (!stream_op(MK_AUDIO_POSITION, &st))
			return 0;
		at = (unsigned long)(mk_ticks - start) * 44100 / 1000;
		if (st.position + 2 * PERIOD < at || st.position > at + 3 * PERIOD)
			return mk_fail("sb16 laps: position %lu instead of %lu in round %u",
				       st.position, at, i);
	}
	return stream_op(MK_AUDIO_CLOSE, &st) &&
	       mk_pass("sb16 counts laps of %u ms while the driver is late 16 times", ring);
}

/* Break a running stream in one of two ways. The driver has to stop it and
 * report it, and the stream has to start again. The host compares what is
 * played then, so the card must have got its commands right. */
static int
broken(const char *what, unsigned fmt, unsigned seed, void (*fault)(void))
{
	struct mk_audio_stream st = format(44100, fmt, 2);
	unsigned channel = fmt == S16 ? wide : narrow, i, n = 0, faults = mk_audio_faults();
	struct mk_audio_ack a;

	if (!silent(&st, 10) || !stream_op(MK_AUDIO_START, &st) || !wait_returned(&a) ||
	    !good(&a, 0, PERIOD, PERIOD))
		return 0;
	fault();
	for (i = 1; i < 10; i++) {
		if (!wait_returned(&a))
			return 0;
		if (a.status == MK_AUDIO_HARDWARE)
			n++;
		if (a.tag != i || (n == 0 ? a.status != MK_AUDIO_OK : a.status != MK_AUDIO_HARDWARE))
			return mk_fail("sb16 %s: buffer %u: status %d", what, i, a.status);
	}
	mk_udi_run(10);
	if (n == 0 || mk_audio_faults() != faults + 1 || dma_open(channel))
		return mk_fail("sb16 %s: %u buffers failed, %u events", what, n,
			       mk_audio_faults() - faults);
	for (i = 0; i < 8; i++) {
		fill(pcm[i], &st, seed, i * PERIOD, PERIOD, 4 * PERIOD + 1);
		if (!queue(&st, i, i, 0))
			return 0;
	}
	if (!stream_op(MK_AUDIO_START, &st) || !stream_op(MK_AUDIO_DRAIN, &st))
		return 0;
	for (i = 0; mk_audio_returned(&a); i++)
		if (!good(&a, i, PERIOD, (i + 1UL) * PERIOD))
			return 0;
	return (i == 8 || mk_fail("sb16 %s: %u of 8 buffers after it", what, i)) &&
	       stream_op(MK_AUDIO_CLOSE, &st) &&
	       mk_pass("sb16 %s is reported, and the stream starts again", what);
}

static void
reset_dsp(void)
{
	mk_outb((mk_u16)(port + 6), 1);
	mk_outb((mk_u16)(port + 6), 0);
}

/* A count beyond the ring, and a DSP that waits for the rest of a command. It
 * would take the next two bytes for a sample rate. */
static void
reload_dma(void)
{
	mk_outb((mk_u16)(port + 0xC), 0x41);
	mk_outb(0xD8, 0);
	mk_outb((mk_u16)(0xC2 + 4 * (wide - 4)), 0xFF);
	mk_outb((mk_u16)(0xC2 + 4 * (wide - 4)), 0x7F);
}

/* Unbind with buffers and a drain outstanding. */
static int
unbind(void)
{
	struct mk_audio_stream st = format(44100, S16, 2);
	unsigned long heap = mk_udi_heap_used();
	enum mk_audio_status status;
	unsigned i, n = 0, count;
	struct mk_audio_ack a;
	int running;

	if (!silent(&st, 10) || !stream_op(MK_AUDIO_START, &st))
		return 0;
	if (mk_audio_stream(MK_AUDIO_DRAIN, &st) != 0)
		return mk_fail("sb16 unbind: drain not accepted");
	(void)mk_udi_poll();
	running = dma_open(wide);
	if (!mk_unbind("udi_sb16", TIMEOUT))
		return mk_fail("sb16 unbind did not finish");
	if (!mk_audio_done(&status) || status != MK_AUDIO_TERMINATED)
		return mk_fail("sb16 unbind: the drain did not come back as terminated");
	for (i = 0; mk_audio_returned(&a); i++)
		n += a.status == MK_AUDIO_TERMINATED;
	count = dma_count(wide);
	mk_udi_run(100);
	if (i != 10 || n < 7 || !running || dma_open(wide) || dma_count(wide) != count ||
	    mk_bound("udi_sb16") || mk_bound("audiomap") ||
	    mk_udi_heap_used() + PERIODS * PERIOD * 4 > heap)
		return mk_fail("sb16 unbind: %u buffers, %u terminated, running %d -> %d, "
			       "heap %lu -> %lu", i, n, running, dma_open(wide), heap,
			       mk_udi_heap_used());
	return mk_pass("sb16 unbound while it played, %u buffers terminated", n);
}

static int
no_leak(unsigned long heap)
{
	unsigned long now = mk_udi_heap_used();

	return now == heap ? mk_pass("sb16 streams leave no memory behind") :
	       mk_fail("sb16: heap %lu before the streams, %lu after", heap, now);
}

/* ---- the boots ---------------------------------------------------------- */

static int
everything(void)
{
	unsigned long heap;
	unsigned i;

	if (!function())
		return 0;
	heap = mk_udi_heap_used();
	if (!registers() || !refusals() ||
	    !abort_check(MK_AUDIO_FLUSH) || !abort_check(MK_AUDIO_CLOSE))
		return 0;
	for (i = 0; i < sizeof plain / sizeof plain[0]; i++)
		if (!play(&plain[i], 1))
			return 0;
	return underrun() && play(&odd8, 1) && no_interrupt() &&
	       stop_start() && lost_interrupt() && laps() &&
	       broken("DSP reset by others", U8, 11, reset_dsp) &&
	       broken("bad DMA count", S16, 12, reload_dma) && no_leak(heap) && unbind();
}

/* There is an older card, or none. */
static void
no_card(void)
{
	if (mk_bound("udi_sb16") || mk_bound("audiomap") || dma_open(narrow) || dma_open(wide))
		mk_fail("sb16: bound without a Sound Blaster 16");
	else
		mk_pass("sb16 does not bind without a Sound Blaster 16");
}

static void
test(void)
{
	mk_udi_report();
	if (mk_variant()[0] == 'o' || mk_variant()[0] == 'a')
		no_card();
	else if (!mk_bound("udi_sb16"))
		mk_fail("sb16: no driver");
	else if (mk_variant()[0] == 'm')
		(void)(function() && registers() && play(&moved[0], 1) && play(&moved[1], 1) &&
		       unbind());
	else if (mk_variant()[0])	/* 8 bits work, 16 bits do not */
		(void)(function() && play(&moved[1], 1) && play(&moved[0], 1));
	else
		(void)everything();
}

static void
setup(void)
{
	if (mk_variant()[0] == 'm') {
		port = 0x240;
		line = 7;
		narrow = 3;
		wide = 7;
	}
	card[0].reg[0].base = port;
	card[0].irq[0] = (mk_u8)line;
	card[0].dma = (mk_u8)(1U << narrow | 1U << wide);
	mk_isa_add(card);
}

MK_GROUP = { .name = "sb16", .test = test, .setup = setup };
