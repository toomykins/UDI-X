/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* See pcm_test.h. It started as the test of udi_sb16. */
#include <udi_env.h>
#include "group.h"
#include "mk_udi.h"
#include "pcm_test.h"

#define PERIOD		PCM_PERIOD
#define PERIODS		PCM_PERIODS
#define DEPTH		10U		/* buffers in flight, at most MK_AUDIO_BUFFERS */

static mk_u8 pcm[MK_AUDIO_BUFFERS][PERIOD * 4];

int
pcm_dma_open(unsigned channel)
{
	return !(mk_inb(0x09) >> channel & 1);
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

/* Silence from frame `end' on. 8 bits get the upper half of the noise, and are
 * never 0x80, which is silent. */
static void
fill(mk_u8 *p, const struct mk_audio_stream *st, unsigned seed, unsigned first,
     unsigned count, unsigned end)
{
	unsigned i, c, big = st->format == PCM_S16_BE;
	int v;

	for (i = first; i < first + count; i++)
		for (c = 0; c < st->channels; c++) {
			v = i >= end ? 0 : seed ? noise(seed, i, c) :
			    triangle(i, c ? 63 : 100);
			if (st->format == PCM_U8) {
				*p++ = (mk_u8)(0x80 + (v ? (v >> 7) | 1 : 0));
				continue;
			}
			p[big] = (mk_u8)v;
			p[!big] = (mk_u8)((unsigned)v >> 8);
			p += 2;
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
enum mk_audio_status
pcm_finish(int queued)
{
	enum mk_audio_status status;
	mk_u64 until = mk_ticks + PCM_TIMEOUT;

	if (queued != 0) {
		mk_printf("pcm: request not accepted\n");
		return MK_AUDIO_FAILED;
	}
	while (!mk_audio_done(&status)) {
		if (mk_ticks >= until) {
			mk_printf("pcm: request timeout\n");
			return MK_AUDIO_FAILED;
		}
		step();
	}
	return status;
}

int
pcm_op(const pcm_card_t *c, enum mk_audio_stream_op op, struct mk_audio_stream *st)
{
	enum mk_audio_status status = pcm_finish(mk_audio_stream(op, st));

	return status == MK_AUDIO_OK ||
	       mk_fail("%s: stream request %d: status %d", c->name, op, status);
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
	return st->channels * (st->format == PCM_U8 ? 1U : 2U);
}

/* Queue buffer `tag' with what pcm[index] has, a whole period. */
static int
queue(const pcm_card_t *c, const struct mk_audio_stream *st, unsigned tag, unsigned index,
      int last)
{
	return mk_audio_play(st->stream, tag, pcm[index], st->period_frames * frame_size(st),
			     last) == 0 ||
	       mk_fail("%s: buffer %u not accepted", c->name, tag);
}

static int
wait_returned(const pcm_card_t *c, struct mk_audio_ack *a)
{
	mk_u64 until = mk_ticks + PCM_TIMEOUT;

	while (!mk_audio_returned(a)) {
		if (mk_ticks >= until)
			return mk_fail("%s: no buffer returned", c->name);
		step();
	}
	return 1;
}

/* A buffer must have come back in order, done in full and at its position. */
static int
good(const pcm_card_t *c, const struct mk_audio_ack *a, unsigned tag, unsigned frames,
     unsigned long position)
{
	return (a->tag == tag && a->status == MK_AUDIO_OK && a->frames == frames &&
		!a->discontinuity && a->position == position) ||
	       mk_fail("%s: buffer %u: tag %u status %d, %u frames, gap %u, position %lu",
		       c->name, tag, a->tag, a->status, a->frames, a->discontinuity,
		       a->position);
}

/* ---- function, levels, refusals ----------------------------------------- */

int
pcm_function(const pcm_card_t *c)
{
	unsigned endpoints = 0, controls = 0;
	struct mk_audio_endpoint e;
	struct mk_audio_control v, m;

	if (!mk_audio_ready(&endpoints, &controls) || endpoints != 1 ||
	    controls != PCM_CONTROLS)
		return mk_fail("%s: %u endpoints, %u controls", c->name, endpoints, controls);
	if (pcm_finish(mk_audio_endpoint(0, &e)) != MK_AUDIO_OK ||
	    e.direction != MK_AUDIO_PLAYBACK || e.formats != c->formats ||
	    e.rates != c->rates || e.channels_min != 1 || e.channels_max != 2 ||
	    e.period_min != 512 || e.period_max != PERIOD || e.period_align != c->align ||
	    e.periods_max != PERIODS)
		return mk_fail("%s: the endpoint is not as expected", c->name);
	if (pcm_finish(mk_audio_endpoint(1, &e)) != MK_AUDIO_INVALID)
		return mk_fail("%s: a second endpoint", c->name);
	if (pcm_finish(mk_audio_control(MK_AUDIO_INFO, PCM_VOLUME, &v)) != MK_AUDIO_OK ||
	    pcm_finish(mk_audio_control(MK_AUDIO_INFO, PCM_MUTE, &m)) != MK_AUDIO_OK ||
	    v.usage != MK_AUDIO_VOLUME || m.usage != MK_AUDIO_MUTE ||
	    v.target_kind != MK_AUDIO_ON_ENDPOINT || m.target_kind != MK_AUDIO_ON_ENDPOINT ||
	    v.values != 2 || m.values != 2 || v.step != PCM_DB * 3 / 2 ||
	    v.min != -c->steps * v.step || v.max != 0)
		return mk_fail("%s: the controls are not as expected", c->name);
	if (v.value[0] != 0 || v.value[1] != 0 || m.value[0] != 1 || m.value[1] != 1)
		return mk_fail("%s: not at 0 dB and muted at first", c->name);
	if (pcm_finish(mk_audio_control(MK_AUDIO_GET, PCM_CONTROLS, &v)) != MK_AUDIO_INVALID)
		return mk_fail("%s: a third control", c->name);
	return mk_pass("%s has a playback endpoint, a volume and a mute control, and is muted",
		       c->name);
}

int
pcm_set(const pcm_card_t *c, unsigned control, int left, int right, int want_left,
	int want_right)
{
	struct mk_audio_control v = { .value = { left, right } };
	int i;

	for (i = 0; i < 2; i++)
		if (pcm_finish(mk_audio_control(i ? MK_AUDIO_GET : MK_AUDIO_SET, control, &v)) !=
		    MK_AUDIO_OK || v.value[0] != want_left || v.value[1] != want_right)
			return mk_fail("%s: control %u, set to %d and %d, is %d and %d", c->name,
				       control, left, right, v.value[0], v.value[1]);
	return 1;
}

int
pcm_refusals(const pcm_card_t *c)
{
	const struct {
		const char *what;
		unsigned endpoint, rate, format, channels, period, periods;
		enum mk_audio_status want;
	} bad[] = {
		{ "a wrong rate", 0, c->bad_rate, PCM_S16, 2, PERIOD, 8, MK_AUDIO_UNSUPPORTED },
		{ "48001 Hz", 0, 48001, PCM_S16, 2, PERIOD, 8, MK_AUDIO_UNSUPPORTED },
		{ "S32", 0, 44100, MK_AUDIO_S32, 2, PERIOD, 8, MK_AUDIO_UNSUPPORTED },
		{ "format 33", 0, 44100, 33, 2, PERIOD, 8, MK_AUDIO_UNSUPPORTED },
		{ "3 channels", 0, 44100, PCM_U8, 3, PERIOD, 8, MK_AUDIO_UNSUPPORTED },
		{ "no channel", 0, 44100, PCM_U8, 0, PERIOD, 8, MK_AUDIO_UNSUPPORTED },
		{ "a long period", 0, 44100, PCM_S16, 2, PERIOD + 32, 8, MK_AUDIO_INVALID },
		{ "a short period", 0, 44100, PCM_S16, 2, 480, 8, MK_AUDIO_INVALID },
		{ "9 periods", 0, 44100, PCM_S16, 2, PERIOD, 9, MK_AUDIO_INVALID },
		{ "1 period", 0, 44100, PCM_S16, 2, PERIOD, 1, MK_AUDIO_INVALID },
		{ "a missing endpoint", 1, 44100, PCM_S16, 2, PERIOD, 8, MK_AUDIO_INVALID },
		{ "an unaligned period", 0, 44100, PCM_S16, 2, 1001, 8, MK_AUDIO_INVALID }
	};
	unsigned n = sizeof bad / sizeof bad[0] - (c->align == 1), i;
	struct mk_audio_stream st, open = format(44100, PCM_S16, 2);
	enum mk_audio_status status;
	struct mk_audio_ack a;

	for (i = 0; i < n; i++) {
		st = format(bad[i].rate, bad[i].format, bad[i].channels);
		st.endpoint = bad[i].endpoint;
		st.period_frames = bad[i].period;
		st.periods = bad[i].periods;
		status = pcm_finish(mk_audio_stream(MK_AUDIO_OPEN, &st));
		if (status != bad[i].want)
			return mk_fail("%s: open with %s: status %d", c->name, bad[i].what,
				       status);
	}
	st = open;
	if (pcm_finish(mk_audio_stream(MK_AUDIO_START, &st)) != MK_AUDIO_INVALID)
		return mk_fail("%s: start of a closed stream accepted", c->name);
	if (!pcm_op(c, MK_AUDIO_OPEN, &open))
		return 0;
	if (pcm_finish(mk_audio_stream(MK_AUDIO_OPEN, &st)) != MK_AUDIO_UNAVAILABLE)
		return mk_fail("%s: opened twice", c->name);
	if (mk_audio_play(open.stream, 99, pcm[0], sizeof pcm[0] / 2, 0) != 0 ||
	    !wait_returned(c, &a))
		return 0;
	if (a.tag != 99 || a.status != MK_AUDIO_INVALID || a.frames != 0)
		return mk_fail("%s: short buffer: status %d, %u frames", c->name, a.status,
			       a.frames);
	return pcm_op(c, MK_AUDIO_CLOSE, &open) &&
	       mk_pass("%s refuses %u bad streams and a short buffer", c->name, n + 2);
}

/* ---- playback, compared by the host ------------------------------------- */

/* Keep DEPTH buffers queued, then drain. */
static int
stream_segment(const pcm_card_t *c, const pcm_segment_t *s, struct mk_audio_stream *st)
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
				return mk_fail("%s %s: buffer %u not accepted", c->name, s->name,
					       sent);
			sent++;
		}
		if (!started) {
			if (!pcm_op(c, MK_AUDIO_START, st))
				return 0;
			started = 1;
			until = mk_ticks + s->count * s->period * 1000UL / s->rate + PCM_TIMEOUT;
			if (c->running() != 1)
				return mk_fail("%s %s: does not run", c->name, s->name);
		}
		if (sent == s->count && !draining) {
			if (mk_audio_stream(MK_AUDIO_DRAIN, st) != 0)
				return mk_fail("%s %s: drain not accepted", c->name, s->name);
			draining = 1;
		}
		while (mk_audio_returned(&a)) {
			frames = done == s->count - 1 ? s->period / 2 : s->period;
			if (!good(c, &a, done, frames, (done + 1UL) * s->period))
				return 0;
			done++;
		}
		if (draining && mk_audio_done(&status))
			break;
		if (mk_ticks >= until)
			return mk_fail("%s %s: timeout after %u of %u buffers", c->name, s->name,
				       done, s->count);
		step();
	}
	/* The ring runs on, silent, until the driver has stopped it. */
	if (status != MK_AUDIO_OK || done != s->count || st->xruns ||
	    st->position < (mk_u64)s->count * s->period ||
	    st->position > (mk_u64)(s->count + s->periods) * s->period)
		return mk_fail("%s %s: drain status %d, %u of %u buffers, %u xruns, "
			       "position %lu", c->name, s->name, status, done, s->count,
			       st->xruns, st->position);
	return 1;
}

int
pcm_play(const pcm_card_t *c, const pcm_segment_t *s, int interrupts)
{
	mk_u64 irqs = mk_irq_count((int)c->line), start = mk_ticks, ms;
	mk_u64 want = s->count * s->period * 1000UL / s->rate;
	struct mk_audio_stream st = format(s->rate, s->format, s->channels);
	unsigned faults = mk_audio_faults(), least = s->count / 2;

	if (c->uploads)
		least += s->count * s->channels;
	st.period_frames = s->period;
	st.periods = s->periods;
	if (!pcm_op(c, MK_AUDIO_OPEN, &st) || !stream_segment(c, s, &st))
		return 0;
	ms = mk_ticks - start;
	irqs = mk_irq_count((int)c->line) - irqs;
	if (!pcm_op(c, MK_AUDIO_CLOSE, &st))
		return 0;
	if (c->running())
		return mk_fail("%s %s: does not stop", c->name, s->name);
	/* QEMU takes 10 ms of sound at a time, which may end two periods. */
	if (interrupts ? irqs < least : irqs != 0)
		return mk_fail("%s %s: %lu interrupts for %u periods", c->name, s->name, irqs,
			       s->count);
	if (ms < want * 8 / 10 || ms > want * 13 / 10)
		return mk_fail("%s %s: played in %lu ms, expected %lu", c->name, s->name, ms,
			       want);
	if (mk_audio_faults() != faults)
		return mk_fail("%s %s: %u error events", c->name, s->name,
			       mk_audio_faults() - faults);
	return mk_pass("%s play %s: %u frames in %u periods, %lu interrupts, %lu ms", c->name,
		       s->name, s->frames, s->count, irqs, ms);
}

/* Three periods, nothing for a while, then five more and silence. */
int
pcm_underrun(const pcm_card_t *c)
{
	struct mk_audio_stream st = format(44100, PCM_S16, 2);
	unsigned i, faults = mk_audio_faults(), xruns = 0;
	unsigned long at = 0;
	struct mk_audio_ack a;

	if (!pcm_op(c, MK_AUDIO_OPEN, &st))
		return 0;
	for (i = 0; i < MK_AUDIO_BUFFERS; i++) {
		if (i == 3) {
			if (!pcm_op(c, MK_AUDIO_START, &st))
				return 0;
			mk_udi_run(150);
			if (!pcm_op(c, MK_AUDIO_POSITION, &st))
				return 0;
			xruns = st.xruns;
			at = st.position / PERIOD;
		}
		fill(pcm[i], &st, 9, i * PERIOD, PERIOD, 8 * PERIOD);
		if (!queue(c, &st, i, i, i == MK_AUDIO_BUFFERS - 1))
			return 0;
	}
	/* 150 ms are 6.5 periods. Those after the third were silent. */
	if (xruns < 3 || xruns > 6 || st.position < 6 * PERIOD || st.position > 9 * PERIOD ||
	    mk_audio_faults() == faults)
		return mk_fail("%s underrun: %u reported at %lu, %u events", c->name, xruns,
			       st.position, mk_audio_faults() - faults);
	if (!pcm_op(c, MK_AUDIO_DRAIN, &st))
		return 0;
	/* The card may have been about to begin its next period, so the first late
	 * buffer has to leave that one out. */
	for (i = 0; mk_audio_returned(&a); i++)
		if (a.tag != i || a.status != MK_AUDIO_OK || a.discontinuity != (i == 3) ||
		    a.position % PERIOD || (a.position == (i + 1UL) * PERIOD) != (i < 3) ||
		    (i == 3 && a.position < (at + 3) * PERIOD))
			return mk_fail("%s underrun: buffer %u: status %d, gap %u, position %lu, "
				       "queued in period %lu", c->name, a.tag, a.status,
				       a.discontinuity, a.position, at);
	if (i != MK_AUDIO_BUFFERS)
		return mk_fail("%s underrun: %u buffers returned", c->name, i);
	return pcm_op(c, MK_AUDIO_CLOSE, &st) &&
	       mk_pass("%s underrun: silence, then the late buffers", c->name);
}

/* With the line masked at the interrupt controller, only the timers can tell. */
int
pcm_no_interrupt(const pcm_card_t *c, const pcm_segment_t *polled, const pcm_segment_t *again)
{
	int ok;

	mk_irq_release((int)c->line);
	ok = pcm_play(c, polled, 0);
	mk_irq_claim((int)c->line, 0);
	return ok && pcm_play(c, again, 1);
}

/* ---- silent for the host ------------------------------------------------ */

int
pcm_silent(const pcm_card_t *c, struct mk_audio_stream *st, unsigned fmt, unsigned n)
{
	unsigned i;

	*st = format(44100, fmt, 2);
	memset(pcm, fmt == PCM_U8 ? 0x80 : 0, sizeof pcm);
	if (!pcm_op(c, MK_AUDIO_OPEN, st))
		return 0;
	for (i = 0; i < n; i++)
		if (!queue(c, st, i, i, 0))
			return 0;
	return 1;
}

/* End a running stream with FLUSH and with CLOSE. */
int
pcm_abort(const pcm_card_t *c)
{
	struct mk_audio_stream st;
	unsigned i, done, aborted, flush;
	struct mk_audio_ack a;

	for (flush = 0; flush < 2; flush++) {
		done = 1;
		aborted = 0;
		if (!pcm_silent(c, &st, PCM_S16, PERIODS) || !pcm_op(c, MK_AUDIO_START, &st) ||
		    !wait_returned(c, &a) || !good(c, &a, 0, PERIOD, PERIOD) ||
		    !pcm_op(c, flush ? MK_AUDIO_FLUSH : MK_AUDIO_CLOSE, &st))
			return 0;
		for (i = 1; mk_audio_returned(&a); i++)
			if (a.tag == i && a.status == MK_AUDIO_ABORTED && a.frames == 0)
				aborted++;
			else if (a.tag == i && a.status == MK_AUDIO_OK && !aborted)
				done++;
		if (i != PERIODS || !aborted || done + aborted != PERIODS || c->running())
			return mk_fail("%s: %u of %u buffers returned, %u aborted", c->name, i,
				       PERIODS, aborted);
		if (pcm_finish(mk_audio_stream(MK_AUDIO_CLOSE, &st)) !=
		    (flush ? MK_AUDIO_OK : MK_AUDIO_INVALID))
			return mk_fail("%s: wrong state after %s", c->name,
				       flush ? "flush" : "close");
	}
	return mk_pass("%s: flush and close abort a running stream", c->name);
}

/* STOP keeps what was not played, START goes on with it from position 0. */
int
pcm_stop_start(const pcm_card_t *c)
{
	struct mk_audio_stream st;
	unsigned long at;
	unsigned i, before;
	struct mk_audio_ack a;

	if (!pcm_silent(c, &st, PCM_U8, 10) || !pcm_op(c, MK_AUDIO_START, &st))
		return 0;
	mk_udi_run(80);			/* 3.4 periods */
	if (!pcm_op(c, MK_AUDIO_POSITION, &st))
		return 0;
	at = st.position;
	if (!pcm_op(c, MK_AUDIO_STOP, &st))
		return 0;
	if (at < 2 * PERIOD || st.position < at || st.position > 6 * PERIOD || c->running())
		return mk_fail("%s stop: position %lu, then %lu", c->name, at, st.position);
	at = st.position;
	mk_udi_run(50);
	if (!pcm_op(c, MK_AUDIO_POSITION, &st) || st.position != at)
		return mk_fail("%s stop: the position moves on to %lu", c->name, st.position);
	for (before = 0; mk_audio_returned(&a); before++)
		if (!good(c, &a, before, PERIOD, (before + 1UL) * PERIOD))
			return 0;
	if (before != at / PERIOD)
		return mk_fail("%s stop: %u buffers returned at %lu", c->name, before, at);
	if (pcm_finish(mk_audio_stream(MK_AUDIO_STOP, &st)) == MK_AUDIO_OK)
		return mk_fail("%s stop: accepted twice", c->name);
	if (!pcm_op(c, MK_AUDIO_START, &st) || !pcm_op(c, MK_AUDIO_DRAIN, &st))
		return 0;
	for (i = before; mk_audio_returned(&a); i++)
		if (!good(c, &a, i, PERIOD, (i - before + 1UL) * PERIOD))
			return 0;
	if (i != 10 || st.xruns)
		return mk_fail("%s stop: %u of 10 buffers, %u xruns", c->name, i, st.xruns);
	return pcm_op(c, MK_AUDIO_CLOSE, &st) &&
	       mk_pass("%s stopped after %u buffers, then played the other %u", c->name, before,
		       10 - before);
}

/* Take the edge of a pending interrupt from the 8259 (poll command, end of
 * interrupt), as if it had been lost. The card keeps its line up until someone
 * acknowledges, so no other edge comes by itself. Lines 0 to 7 only. The line is
 * released before, and claimed again here. Returns what the 8259 said. */
static unsigned
take_edge(const pcm_card_t *c)
{
	unsigned mask, polled_line;

	__asm__ __volatile__("cli");
	mask = mk_inb(0x21);
	mk_outb(0x21, (mk_u8)~(1U << c->line));
	mk_outb(0x20, 0x0C);
	polled_line = mk_inb(0x20);
	mk_outb(0x20, 0x20);
	mk_outb(0x21, (mk_u8)mask);
	__asm__ __volatile__("sti");
	mk_irq_claim((int)c->line, 0);
	return polled_line;
}

int
pcm_lost_interrupt(const pcm_card_t *c)
{
	struct mk_audio_stream st = format(44100, PCM_S16, 2);
	unsigned pending, polled_line;
	mk_u64 until, irqs;

	if (!pcm_op(c, MK_AUDIO_OPEN, &st) || !pcm_op(c, MK_AUDIO_START, &st))
		return 0;
	mk_irq_release((int)c->line);
	for (until = mk_ticks + 100; mk_ticks < until && !c->pending(); )
		mk_idle();
	pending = c->pending() != 0;
	polled_line = take_edge(c);
	mk_udi_run(400);
	irqs = mk_irq_count((int)c->line);
	mk_udi_run(400);		/* 17 periods */
	irqs = mk_irq_count((int)c->line) - irqs;
	if (!pending || polled_line != (0x80 | c->line) || irqs < 14)
		return mk_fail("%s lost interrupt: pending %u, 8259 %x, then %lu in 17 periods",
			       c->name, pending, polled_line, irqs);
	return pcm_op(c, MK_AUDIO_CLOSE, &st) &&
	       mk_pass("%s gets its interrupts back after a lost one", c->name);
}

/* START sends 8 silent periods to the card, one transfer per channel. The driver
 * has to acknowledge after the lost one, or the other 15 have no interrupt. */
int
pcm_lost_upload(const pcm_card_t *c, int (*uploaded)(void))
{
	struct mk_audio_stream st = format(44100, PCM_S16, 2);
	unsigned pending, polled_line;
	enum mk_audio_status status;
	mk_u64 until, irqs;

	if (!pcm_op(c, MK_AUDIO_OPEN, &st))
		return 0;
	mk_irq_release((int)c->line);
	if (mk_audio_stream(MK_AUDIO_START, &st) != 0)
		return mk_fail("%s lost upload: start not accepted", c->name);
	for (until = mk_ticks + 100; mk_ticks < until && !uploaded(); )
		(void)mk_udi_poll();
	pending = uploaded() != 0;
	polled_line = take_edge(c);
	irqs = mk_irq_count((int)c->line);
	status = pcm_finish(0);
	irqs = mk_irq_count((int)c->line) - irqs;
	if (!pending || polled_line != (0x80 | c->line) || status != MK_AUDIO_OK || irqs < 15)
		return mk_fail("%s lost upload: pending %u, 8259 %x, status %d, then %lu interrupts",
			       c->name, pending, polled_line, status, irqs);
	return pcm_op(c, MK_AUDIO_CLOSE, &st) &&
	       mk_pass("%s goes on with interrupts after a lost one of an upload", c->name);
}

/* Again and again the driver is late by about one ring, less or more. The card
 * is then found in the period it was in before, often at an earlier place.
 * Nothing is queued, so each period counts as lost. */
int
pcm_laps(const pcm_card_t *c)
{
	struct mk_audio_stream st = format(44100, PCM_S16, 2);
	unsigned ring = PERIOD * PERIODS * 1000 / 44100, i;
	unsigned long at;
	mk_u64 start, until;

	if (!pcm_op(c, MK_AUDIO_OPEN, &st) || !pcm_op(c, MK_AUDIO_START, &st))
		return 0;
	start = mk_ticks;
	for (i = 0; i < 16; i++) {
		for (until = mk_ticks + ring * (70 + 5 * i) / 100; mk_ticks < until; )
			mk_idle();
		if (!pcm_op(c, MK_AUDIO_POSITION, &st))
			return 0;
		at = (unsigned long)(mk_ticks - start) * 44100 / 1000;
		if (st.position + 2 * PERIOD < at || st.position > at + 3 * PERIOD)
			return mk_fail("%s laps: position %lu instead of %lu in round %u", c->name,
				       st.position, at, i);
	}
	return pcm_op(c, MK_AUDIO_CLOSE, &st) &&
	       mk_pass("%s counts laps of %u ms while the driver is late 16 times", c->name,
		       ring);
}

int
pcm_broken(const pcm_card_t *c, const char *what, unsigned fmt, unsigned seed,
	   void (*fault)(void))
{
	struct mk_audio_stream st;
	unsigned i, n = 0, faults = mk_audio_faults();
	struct mk_audio_ack a;

	if (!pcm_silent(c, &st, fmt, 10) || !pcm_op(c, MK_AUDIO_START, &st) ||
	    !wait_returned(c, &a) || !good(c, &a, 0, PERIOD, PERIOD))
		return 0;
	fault();
	for (i = 1; i < 10; i++) {
		if (!wait_returned(c, &a))
			return 0;
		if (a.status == MK_AUDIO_HARDWARE)
			n++;
		if (a.tag != i || a.status != (n ? MK_AUDIO_HARDWARE : MK_AUDIO_OK))
			return mk_fail("%s %s: buffer %u: status %d", c->name, what, i, a.status);
	}
	mk_udi_run(10);
	if (n == 0 || mk_audio_faults() != faults + 1 || c->running())
		return mk_fail("%s %s: %u buffers failed, %u events", c->name, what, n,
			       mk_audio_faults() - faults);
	for (i = 0; i < 8; i++) {
		fill(pcm[i], &st, seed, i * PERIOD, PERIOD, 4 * PERIOD + 1);
		if (!queue(c, &st, i, i, 0))
			return 0;
	}
	if (!pcm_op(c, MK_AUDIO_START, &st) || !pcm_op(c, MK_AUDIO_DRAIN, &st))
		return 0;
	for (i = 0; mk_audio_returned(&a); i++)
		if (!good(c, &a, i, PERIOD, (i + 1UL) * PERIOD))
			return 0;
	return (i == 8 || mk_fail("%s %s: %u of 8 buffers after it", c->name, what, i)) &&
	       pcm_op(c, MK_AUDIO_CLOSE, &st) &&
	       mk_pass("%s: %s is reported, and the stream starts again", c->name, what);
}

/* ---- the end ------------------------------------------------------------ */

/* Unbind with buffers and a drain outstanding. */
int
pcm_unbind(const pcm_card_t *c)
{
	unsigned long heap = mk_udi_heap_used();
	enum mk_audio_status status;
	struct mk_audio_stream st;
	struct mk_audio_ack a;
	unsigned i, n = 0;
	int running;

	if (!pcm_silent(c, &st, PCM_S16, 10) || !pcm_op(c, MK_AUDIO_START, &st))
		return 0;
	if (mk_audio_stream(MK_AUDIO_DRAIN, &st) != 0)
		return mk_fail("%s unbind: drain not accepted", c->name);
	(void)mk_udi_poll();
	running = c->running();
	if (!mk_unbind(c->driver, PCM_TIMEOUT))
		return mk_fail("%s unbind did not finish", c->name);
	if (!mk_audio_done(&status) || status != MK_AUDIO_TERMINATED)
		return mk_fail("%s unbind: the drain did not come back as terminated", c->name);
	for (i = 0; mk_audio_returned(&a); i++)
		n += a.status == MK_AUDIO_TERMINATED;
	if (i != 10 || n < 7 || running != 1 || c->running() || mk_bound(c->driver) ||
	    mk_bound("audiomap") || mk_udi_heap_used() + c->memory > heap)
		return mk_fail("%s unbind: %u buffers, %u terminated, running %d -> %d, "
			       "heap %lu -> %lu", c->name, i, n, running, c->running(), heap,
			       mk_udi_heap_used());
	return mk_pass("%s unbound while it played, %u buffers terminated", c->name, n);
}

int
pcm_rebind(const pcm_card_t *c, const pcm_segment_t *s)
{
	unsigned long heap[2];
	unsigned st;
	int k;

	for (k = 0; k < 2; k++) {
		_udi_MA_destroy_driver_by_name(c->driver);
		if (mk_bound(c->driver) || mk_bound("audiomap") || c->running())
			return mk_fail("%s: unloaded, but %d bound", c->name, mk_bound(c->driver));
		st = mk_load(c->driver);
		if (st != 0 || mk_bound(c->driver) != 1 || mk_bound("audiomap") != 1)
			return mk_fail("%s: loaded again: status %x, %d bound", c->name, st,
				       mk_bound(c->driver));
		if (!pcm_function(c) || !pcm_set(c, PCM_MUTE, 0, 0, 0, 0) || !pcm_play(c, s, 1))
			return 0;
		heap[k] = mk_udi_heap_used();
	}
	return heap[0] == heap[1] ?
	       mk_pass("%s was loaded again twice, without a leak", c->name) :
	       mk_fail("%s: loaded again: heap %lu -> %lu", c->name, heap[0], heap[1]);
}

int
pcm_no_leak(const pcm_card_t *c, unsigned long heap)
{
	unsigned long now = mk_udi_heap_used();

	return now == heap ? mk_pass("%s: the streams leave no memory behind", c->name) :
	       mk_fail("%s: heap %lu before the streams, %lu after", c->name, heap, now);
}
