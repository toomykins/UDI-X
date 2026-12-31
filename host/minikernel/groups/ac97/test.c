/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's AC97 through udi_ac97 and the shared audio client. The plain boot
 * plays computed patterns into a WAV file. wave_check.py computes them again
 * and compares, so keep the two in step. The capture boot records. The
 * device's own registers are read here as well, behind the driver's back. */
#include "group.h"
#include "mk_udi.h"
#include "mk_audio.h"

#define PERIOD		1024U		/* frames */
#define PERIODS		8U		/* in the driver's ring */
#define DEPTH		10U		/* buffers in flight, at most MK_AUDIO_BUFFERS */
#define FRAME		4U		/* bytes: two S16 channels */
#define TIMEOUT		5000		/* ms, per request */

#define PLAY		0		/* endpoints */
#define CAPTURE		1
enum { MASTER, MASTER_MUTE, PCM, PCM_MUTE, GAIN, GAIN_MUTE, INPUT, CONTROLS };
#define UNITY		(12 * 256)	/* QEMU does not scale at +12 dB */

/* codec and bus master registers */
#define C_MASTER	0x02
#define C_PCM		0x18
#define C_SELECT	0x1A
#define C_GAIN		0x1C
#define PI		0x00
#define PO		0x10
#define X_BDBAR		0x00
#define X_CIV		0x04
#define X_SR		0x06
#define X_CR		0x0B
#define GLOB_STA	0x30
#define  STA_BOTH	0x60	/* interrupts of PCM in and PCM out */

static const mk_pci_dev_t *dev;
static mk_u8 pcm[MK_AUDIO_BUFFERS][PERIOD * FRAME];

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

/* seed 0: triangle waves. Silence from frame `end' on. */
static void
fill(mk_u8 *p, unsigned seed, unsigned first, unsigned count, unsigned end)
{
	unsigned i, c;
	int v;

	for (i = first; i < first + count; i++)
		for (c = 0; c < 2; c++) {
			v = i >= end ? 0 : seed ? noise(seed, i, c) :
			    triangle(i, c ? 63 : 100);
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
		mk_printf("ac97: request not accepted\n");
		return MK_AUDIO_FAILED;
	}
	while (!mk_audio_done(&status)) {
		if (mk_ticks >= until) {
			mk_printf("ac97: request timeout\n");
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
	       mk_fail("ac97: stream request %d: status %d", op, status);
}

static struct mk_audio_stream
format(unsigned endpoint, unsigned rate)
{
	struct mk_audio_stream st = {
		.endpoint = endpoint, .format = MK_AUDIO_S16, .channels = 2,
		.periods = PERIODS, .rate = rate, .period_frames = PERIOD
	};

	return st;
}

static int
wait_returned(struct mk_audio_ack *a)
{
	mk_u64 until = mk_ticks + TIMEOUT;

	while (!mk_audio_returned(a)) {
		if (mk_ticks >= until)
			return mk_fail("ac97: no buffer returned");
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
	       mk_fail("ac97: buffer %u: tag %u status %d, %u frames, gap %u, position %lu",
		       tag, a->tag, a->status, a->frames, a->discontinuity, a->position);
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
	return mk_fail("ac97: control %u did not take %d, %d", id, left, right);
}

static unsigned
codec_reg(unsigned reg)
{
	return mk_inw((mk_u16)(dev->bar[0].base + reg));
}

static unsigned
engine_reg(unsigned reg)
{
	return mk_inb((mk_u16)(dev->bar[1].base + reg));
}

/* ---- the checks of both boots ------------------------------------------- */

static int
function(void)
{
	static const struct { mk_u8 usage, values; int min, max, step; } want[CONTROLS] = {
		{ MK_AUDIO_VOLUME, 2, -63 * 384, 0, 384 },
		{ MK_AUDIO_MUTE, 1, 0, 1, 1 },
		{ MK_AUDIO_VOLUME, 2, -23 * 384, 8 * 384, 384 },
		{ MK_AUDIO_MUTE, 1, 0, 1, 1 },
		{ MK_AUDIO_VOLUME, 2, 0, 15 * 384, 384 },
		{ MK_AUDIO_MUTE, 1, 0, 1, 1 },
		{ MK_AUDIO_INPUT_SELECT, 1, 0, 31, 1 }
	};
	unsigned endpoints = 0, controls = 0, i;
	struct mk_audio_endpoint e;
	struct mk_audio_control c;

	if (!mk_audio_ready(&endpoints, &controls) || endpoints != 2 || controls != CONTROLS)
		return mk_fail("ac97: %u endpoints, %u controls", endpoints, controls);
	for (i = 0; i < endpoints; i++)
		if (finish(mk_audio_endpoint(i, &e)) != MK_AUDIO_OK || e.direction != i ||
		    e.formats != 1U << MK_AUDIO_S16 || e.rates != 0x7F ||
		    e.channels_min != 2 || e.channels_max != 2 || e.period_min > 64 ||
		    e.period_max != PERIOD || e.periods_max != 16)
			return mk_fail("ac97: endpoint %u is not as expected", i);
	for (i = 0; i < controls; i++)
		if (finish(mk_audio_control(MK_AUDIO_INFO, i, &c)) != MK_AUDIO_OK ||
		    c.usage != want[i].usage || c.values != want[i].values ||
		    c.min != want[i].min || c.max != want[i].max || c.step != want[i].step)
			return mk_fail("ac97: control %u: usage %u, %u values, %d to %d by %d",
				       i, c.usage, c.values, c.min, c.max, c.step);
	return mk_pass("ac97 playback and capture endpoints, 7 controls");
}

static int
refused(const char *what, struct mk_audio_stream st, enum mk_audio_status want)
{
	enum mk_audio_status status = finish(mk_audio_stream(MK_AUDIO_OPEN, &st));

	return status == want ||
	       mk_fail("ac97: open with %s: status %d, expected %d", what, status, want);
}

/* Unbind with buffers of both streams and a drain outstanding. */
static int
unbind(void)
{
	struct mk_audio_stream out = format(PLAY, 48000), in = format(CAPTURE, 48000);
	unsigned long heap = mk_udi_heap_used();
	enum mk_audio_status status;
	struct mk_audio_ack a;
	unsigned i, running, still, n = 0;

	memset(pcm, 0, sizeof pcm);
	if (!stream_op(MK_AUDIO_OPEN, &out) || !stream_op(MK_AUDIO_OPEN, &in))
		return 0;
	for (i = 0; i < 6; i++)
		if (mk_audio_play(out.stream, i, pcm[i], sizeof pcm[i], 0) != 0 ||
		    mk_audio_record(in.stream, 6 + i, pcm[6 + i], sizeof pcm[i]) != 0)
			return mk_fail("ac97 unbind: buffer %u not accepted", i);
	if (!stream_op(MK_AUDIO_START, &out) || !stream_op(MK_AUDIO_START, &in))
		return 0;
	if (mk_audio_stream(MK_AUDIO_DRAIN, &out) != 0)
		return mk_fail("ac97 unbind: drain not accepted");
	(void)mk_udi_poll();
	running = engine_reg(PO + X_CR) & engine_reg(PI + X_CR) & 1;
	if (!mk_unbind("udi_ac97", TIMEOUT))
		return mk_fail("ac97 unbind did not finish");
	if (!mk_audio_done(&status) || status != MK_AUDIO_TERMINATED)
		return mk_fail("ac97 unbind: the drain did not come back as terminated");
	for (i = 0; mk_audio_returned(&a); i++)
		n += a.status == MK_AUDIO_TERMINATED;
	still = (engine_reg(PO + X_CR) | engine_reg(PI + X_CR)) & 0x1F;
	if (i != 12 || n < 8 || !running || still || mk_bound("udi_ac97") ||
	    mk_bound("audiomap") || mk_udi_heap_used() + 2 * 16 * 4096 > heap)
		return mk_fail("ac97 unbind: %u buffers, %u terminated, running %u -> %x, "
			       "heap %lu -> %lu", i, n, running, still, heap, mk_udi_heap_used());
	return mk_pass("ac97 unbound with both engines running, %u buffers terminated", n);
}

/* ---- playback ----------------------------------------------------------- */

/* QEMU drops what it still buffers when a stream stops. Each segment
 * therefore ends with several periods of silence. */
struct segment {
	const char *name;
	unsigned rate, seed;
	unsigned frames, count;		/* signal; periods with the silence */
	unsigned period, periods;
	int mute, left, right;		/* master mute and left, PCM right volume */
};
static const struct segment plain[] = {
	{ "48000 Hz", 48000, 1, 30001, 36, PERIOD, PERIODS, 0, 0, UNITY },
	{ "muted", 48000, 2, 20001, 26, PERIOD, PERIODS, 1, 0, UNITY },
	{ "attenuated", 48000, 3, 20001, 26, PERIOD, PERIODS, 0, -25 * 384, -384 },
	{ "44100 Hz", 44100, 0, 30000, 36, PERIOD, PERIODS, 0, 0, UNITY },
	{ "22050 Hz", 22050, 0, 12000, 18, PERIOD, 4, 0, 0, UNITY },
	{ "8000 Hz", 8000, 0, 5000, 24, 256, 16, 0, 0, UNITY },
};
/* 7 does not divide the 32 descriptors, and this goes round more than once */
static const struct segment odd =
	{ "7 periods of 999 frames", 48000, 8, 35001, 42, 999, 7, 0, 0, UNITY };
static const struct segment polled =
	{ "without interrupts", 48000, 9, 20001, 26, PERIOD, PERIODS, 0, 0, UNITY };
static const struct segment again =
	{ "with interrupts again", 48000, 10, 20001, 26, PERIOD, PERIODS, 0, 0, UNITY };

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
			fill(pcm[sent % DEPTH], s->seed, sent * s->period, s->period, s->frames);
			if (mk_audio_play(st->stream, sent, pcm[sent % DEPTH],
					  frames * FRAME, last) != 0)
				return mk_fail("ac97 %s: buffer %u not accepted", s->name, sent);
			sent++;
		}
		if (!started) {
			if (!stream_op(MK_AUDIO_START, st))
				return 0;
			started = 1;
			until = mk_ticks + s->count * s->period * 1000UL / s->rate + TIMEOUT;
		}
		if (sent == s->count && !draining) {
			if (mk_audio_stream(MK_AUDIO_DRAIN, st) != 0)
				return mk_fail("ac97 %s: drain not accepted", s->name);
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
			return mk_fail("ac97 %s: timeout after %u of %u buffers", s->name,
				       done, s->count);
		step();
	}
	/* The ring runs on, silent, until the driver has stopped it. */
	if (status != MK_AUDIO_OK || done != s->count || st->xruns ||
	    st->position < (mk_u64)s->count * s->period ||
	    st->position > (mk_u64)(s->count + s->periods) * s->period)
		return mk_fail("ac97 %s: drain status %d, %u of %u buffers, %u xruns, "
			       "position %lu", s->name, status, done, s->count, st->xruns,
			       st->position);
	return 1;
}

static int
play(const struct segment *s, int interrupts)
{
	struct mk_audio_stream st = format(PLAY, s->rate);
	mk_u64 irqs, start, ms, want = s->count * s->period * 1000UL / s->rate;
	unsigned faults = mk_audio_faults();

	st.period_frames = s->period;
	st.periods = s->periods;
	if (!stream_op(MK_AUDIO_OPEN, &st) || !set_control(MASTER_MUTE, s->mute, 0) ||
	    !set_control(PCM_MUTE, 0, 0) || !set_control(MASTER, s->left, 0) ||
	    !set_control(PCM, UNITY, s->right))
		return 0;
	irqs = mk_irq_count(dev->irq);
	start = mk_ticks;
	if (!stream_segment(s, &st))
		return 0;
	ms = mk_ticks - start;
	irqs = mk_irq_count(dev->irq) - irqs;
	if (!stream_op(MK_AUDIO_CLOSE, &st))
		return 0;
	/* QEMU takes 10 ms of sound at a time, which may end two periods. */
	if (interrupts ? irqs < s->count / 2 : irqs != 0)
		return mk_fail("ac97 %s: %lu interrupts for %u periods", s->name, irqs, s->count);
	if (ms < want * 8 / 10 || ms > want * 13 / 10)
		return mk_fail("ac97 %s: played in %lu ms, expected %lu", s->name, ms, want);
	if (mk_audio_faults() != faults)
		return mk_fail("ac97 %s: %u error events", s->name, mk_audio_faults() - faults);
	return mk_pass("ac97 play %s: %u frames in %u periods, %lu interrupts, %lu ms", s->name,
		       s->frames, s->count, irqs, ms);
}

static int
registers(void)
{
	unsigned muted = codec_reg(C_MASTER) & codec_reg(C_PCM) & codec_reg(C_GAIN);
	struct mk_audio_control c = { .value = { 0, 0 } };
	unsigned i;

	if (!(muted & 0x8000))
		return mk_fail("ac97: not muted at first");
	if (!set_control(MASTER, -384, -63 * 384) || !set_control(PCM, 8 * 384, -23 * 384) ||
	    !set_control(GAIN, 15 * 384, 384) || !set_control(INPUT, 5, 0) ||
	    !set_control(GAIN_MUTE, 0, 0))
		return 0;
	if (codec_reg(C_MASTER) != 0x813F || codec_reg(C_PCM) != 0x801F ||
	    codec_reg(C_GAIN) != 0x0F01 || codec_reg(C_SELECT) != 0x0404)
		return mk_fail("ac97: codec registers %x %x %x %x", codec_reg(C_MASTER),
			       codec_reg(C_PCM), codec_reg(C_GAIN), codec_reg(C_SELECT));
	/* rounded to a step, and limited */
	c.value[0] = -200;
	c.value[1] = 99999;
	if (finish(mk_audio_control(MK_AUDIO_SET, MASTER, &c)) != MK_AUDIO_OK ||
	    c.value[0] != -384 || c.value[1] != 0 || codec_reg(C_MASTER) != 0x8100)
		return mk_fail("ac97: rounded to %d and %d, register %x", c.value[0], c.value[1],
			       codec_reg(C_MASTER));
	for (i = 0; i < 2; i++) {		/* no such terminal: the output, 6 */
		c.value[0] = i ? 6 : 0;
		if (finish(mk_audio_control(MK_AUDIO_SET, INPUT, &c)) != MK_AUDIO_INVALID)
			return mk_fail("ac97: input %d accepted", i ? 6 : 0);
	}
	if (finish(mk_audio_control(MK_AUDIO_GET, CONTROLS, &c)) != MK_AUDIO_INVALID)
		return mk_fail("ac97: control %d accepted", CONTROLS);
	return mk_pass("ac97 volume, mute and input controls set the codec's registers");
}

static int
refusals(void)
{
	struct mk_audio_stream st, open = format(PLAY, 48000);
	struct mk_audio_ack a;
	enum mk_audio_status status;

	if (!refused("12000 Hz", format(PLAY, 12000), MK_AUDIO_UNSUPPORTED) ||
	    !refused("a missing endpoint", format(2, 48000), MK_AUDIO_INVALID))
		return 0;
	st = open;
	st.channels = 1;
	if (!refused("one channel", st, MK_AUDIO_UNSUPPORTED))
		return 0;
	st = open;
	st.format = MK_AUDIO_S32;
	if (!refused("S32", st, MK_AUDIO_UNSUPPORTED))
		return 0;
	st = open;
	st.period_frames = PERIOD + 1;
	if (!refused("a long period", st, MK_AUDIO_INVALID))
		return 0;
	st = open;
	st.periods = 17;
	if (!refused("17 periods", st, MK_AUDIO_INVALID))
		return 0;
	st = open;
	status = finish(mk_audio_stream(MK_AUDIO_START, &st));
	if (status != MK_AUDIO_INVALID)
		return mk_fail("ac97: start of a closed stream: status %d", status);
	if (!stream_op(MK_AUDIO_OPEN, &open) ||
	    !refused("the endpoint in use", format(PLAY, 48000), MK_AUDIO_UNAVAILABLE))
		return 0;
	if (mk_audio_play(open.stream, 99, pcm[0], sizeof pcm[0] / 2, 0) != 0 ||
	    !wait_returned(&a))
		return 0;
	if (a.tag != 99 || a.status != MK_AUDIO_INVALID || a.frames != 0)
		return mk_fail("ac97: short buffer: status %d, %u frames", a.status, a.frames);
	return stream_op(MK_AUDIO_CLOSE, &open) &&
	       mk_pass("ac97 refuses 8 bad streams and a short buffer");
}

/* Close a running stream. The host file gets silence. */
static int
close_check(void)
{
	struct mk_audio_stream st = format(PLAY, 48000);
	struct mk_audio_ack a;
	unsigned i, played = 1, aborted = 0;

	memset(pcm, 0, sizeof pcm);
	if (!stream_op(MK_AUDIO_OPEN, &st))
		return 0;
	for (i = 0; i < PERIODS; i++)
		if (mk_audio_play(st.stream, i, pcm[i], sizeof pcm[i], 0) != 0)
			return mk_fail("ac97: buffer %u not accepted", i);
	if (!stream_op(MK_AUDIO_START, &st) || !wait_returned(&a) || !good(&a, 0, PERIOD, PERIOD) ||
	    !stream_op(MK_AUDIO_CLOSE, &st))
		return 0;
	for (i = 1; mk_audio_returned(&a); i++)
		if (a.tag == i && a.status == MK_AUDIO_ABORTED && a.frames == 0)
			aborted++;
		else if (a.tag == i && a.status == MK_AUDIO_OK && !aborted)
			played++;
	if (i != PERIODS || !aborted || played + aborted != PERIODS)
		return mk_fail("ac97: close returned %u of %u buffers, %u aborted", i, PERIODS,
			       aborted);
	return mk_pass("ac97 close aborts %u queued buffers", aborted);
}

/* Three periods, nothing for a while, then five more and silence. */
static int
underrun(void)
{
	struct mk_audio_stream st = format(PLAY, 48000);
	unsigned i, faults = mk_audio_faults(), xruns;
	unsigned long at;
	struct mk_audio_ack a;

	if (!stream_op(MK_AUDIO_OPEN, &st))
		return 0;
	for (i = 0; i < MK_AUDIO_BUFFERS; i++) {
		if (i == 3) {
			if (!stream_op(MK_AUDIO_START, &st))
				return 0;
			mk_udi_run(140);
			if (!stream_op(MK_AUDIO_POSITION, &st))
				return 0;
		}
		fill(pcm[i], 7, i * PERIOD, PERIOD, 8 * PERIOD);
		if (mk_audio_play(st.stream, i, pcm[i], sizeof pcm[i],
				  i == MK_AUDIO_BUFFERS - 1) != 0)
			return mk_fail("ac97 underrun: buffer %u not accepted", i);
	}
	xruns = st.xruns;
	at = st.position / PERIOD;
	/* 140 ms are 6.5 periods. Those after the third were silent. */
	if (xruns < 3 || xruns > 6 || st.position < 6 * PERIOD || st.position > 9 * PERIOD ||
	    mk_audio_faults() == faults)
		return mk_fail("ac97 underrun: %u reported at %lu, %u events", xruns, st.position,
			       mk_audio_faults() - faults);
	if (!stream_op(MK_AUDIO_DRAIN, &st))
		return 0;
	/* The card may have been about to begin its next period, so the first late
	 * buffer has to leave that one out. */
	for (i = 0; mk_audio_returned(&a); i++)
		if (a.tag != i || a.status != MK_AUDIO_OK || a.discontinuity != (i == 3) ||
		    a.position % PERIOD || (a.position == (i + 1UL) * PERIOD) != (i < 3) ||
		    (i == 3 && a.position < (at + 3) * PERIOD))
			return mk_fail("ac97 underrun: buffer %u: status %d, gap %u, position %lu, "
				       "queued in period %lu", a.tag, a.status, a.discontinuity,
				       a.position, at);
	if (i != MK_AUDIO_BUFFERS)
		return mk_fail("ac97 underrun: %u buffers returned", i);
	return stream_op(MK_AUDIO_CLOSE, &st) &&
	       mk_pass("ac97 underrun: silence, then the late buffers");
}

/* The WAV backend has no input, so the capture engine starts and never moves. */
static int
stuck_engine(void)
{
	struct mk_audio_stream st = format(CAPTURE, 48000);
	unsigned i, faults = mk_audio_faults();
	struct mk_audio_ack a;

	if (!stream_op(MK_AUDIO_OPEN, &st))
		return 0;
	for (i = 0; i < 3; i++)
		if (mk_audio_record(st.stream, i, pcm[i], sizeof pcm[i]) != 0)
			return mk_fail("ac97 stuck engine: buffer %u not accepted", i);
	if (!stream_op(MK_AUDIO_START, &st))
		return 0;
	for (i = 0; i < 3; i++)
		if (!wait_returned(&a) || a.tag != i || a.status != MK_AUDIO_HARDWARE)
			return mk_fail("ac97 stuck engine: buffer %u: status %d", i, a.status);
	if (mk_audio_faults() != faults + 1 || (engine_reg(PI + X_CR) & 1))
		return mk_fail("ac97 stuck engine: %u events", mk_audio_faults() - faults);
	return stream_op(MK_AUDIO_CLOSE, &st) &&
	       mk_pass("ac97 engine without progress is stopped and reported");
}

/* With INTx off in the PCI command register, only the timer can tell. */
static int
no_interrupt(void)
{
	mk_u32 cmd = mk_pci_read(dev->bdf, 4, 2);
	int ok;

	mk_pci_write(dev->bdf, 4, 2, cmd | 0x400);
	ok = play(&polled, 0);
	mk_pci_write(dev->bdf, 4, 2, cmd);
	return ok && play(&again, 1);
}

static int
playback(void)
{
	unsigned i;

	if (!registers() || !refusals() || !close_check())
		return 0;
	for (i = 0; i < sizeof plain / sizeof plain[0]; i++)
		if (!play(&plain[i], 1))
			return 0;
	return underrun() && play(&odd, 1) && no_interrupt() && stuck_engine();
}

/* ---- capture ------------------------------------------------------------ */

static int
record(struct mk_audio_stream *st, unsigned tag)
{
	mk_u8 *p = pcm[tag % MK_AUDIO_BUFFERS];

	memset(p, 0x5A, PERIOD * FRAME);
	return mk_audio_record(st->stream, tag, p, PERIOD * FRAME) == 0 ||
	       mk_fail("ac97: capture buffer %u not accepted", tag);
}

/* Where the driver has its periods: ask the engine's own descriptors. */
static mk_u8 *ring[16];

static void
find_ring(unsigned engine, unsigned periods)
{
	const mk_u32 *bd = (const mk_u32 *)(unsigned long)
		mk_inl((mk_u16)(dev->bar[1].base + engine + X_BDBAR));

	while (periods-- > 0)
		ring[periods] = (mk_u8 *)(unsigned long)bd[2 * periods];
}

/* QEMU's null backend delivers silence at the right pace. Silence proves
 * nothing in memory that was silent before, so the test fills each period in
 * the driver's ring with something else before the engine gets to it.
 * 7 periods do not divide the 32 descriptors. */
static int
capture(unsigned rate, unsigned count, unsigned frames, unsigned periods)
{
	struct mk_audio_stream st = format(CAPTURE, rate);
	mk_u64 irqs = mk_irq_count(dev->irq), start, ms, want = count * frames * 1000UL / rate;
	unsigned i, k, sent = 0, n, past = 0, bytes = frames * FRAME;
	struct mk_audio_ack a;

	st.period_frames = frames;
	st.periods = periods;
	if (!stream_op(MK_AUDIO_OPEN, &st))
		return 0;
	while (sent < DEPTH)
		if (!record(&st, sent++))
			return 0;
	start = mk_ticks;
	if (!stream_op(MK_AUDIO_START, &st))
		return 0;
	find_ring(PI, periods);
	for (i = 0; i < periods; i++)
		memset(ring[i], 0xA5, 4096);
	if (engine_reg(PI + X_CIV) != 0)
		return mk_fail("ac97 capture: too late to fill the ring");
	for (i = 0; i < count; i++) {
		if (!wait_returned(&a) || !good(&a, i, frames, (i + 1UL) * frames))
			return 0;
		if (a.bytes != bytes)
			return mk_fail("ac97 capture: %lu bytes in buffer %u", a.bytes, i);
		for (k = n = 0; k < bytes; k++)
			n += pcm[i % MK_AUDIO_BUFFERS][k] != 0;
		if (n != 0)
			return mk_fail("ac97 capture: %u wrong bytes in buffer %u", n, i);
		for (k = bytes; k < 4096; k++)
			past += ring[i % periods][k] != 0xA5;
		memset(ring[i % periods], 0xA5, bytes);
		if (sent < count && !record(&st, sent++))
			return 0;
	}
	ms = mk_ticks - start;
	irqs = mk_irq_count(dev->irq) - irqs;
	if (!stream_op(MK_AUDIO_CLOSE, &st))
		return 0;
	if (past != 0)
		return mk_fail("ac97 capture: %u bytes written past the periods", past);
	if (ms < want * 8 / 10 || ms > want * 13 / 10 || irqs < count / 2 || st.xruns)
		return mk_fail("ac97 capture: %lu ms, expected %lu, %lu interrupts, %u xruns", ms,
			       want, irqs, st.xruns);
	return mk_pass("ac97 capture %u Hz: %u periods of %u frames, %lu interrupts, %lu ms", rate,
		       count, frames, irqs, ms);
}

/* Nobody takes the frames for a while. */
static int
overrun(void)
{
	struct mk_audio_stream st = format(CAPTURE, 48000);
	unsigned i, faults = mk_audio_faults(), dropped;
	unsigned long first = 0;
	struct mk_audio_ack a;

	if (!stream_op(MK_AUDIO_OPEN, &st) || !stream_op(MK_AUDIO_START, &st))
		return 0;
	mk_udi_run(400);		/* 18 periods */
	if (!stream_op(MK_AUDIO_POSITION, &st))
		return 0;
	if (st.xruns < 8 || st.xruns > 13 || st.position < 17 * PERIOD ||
	    st.position > 21 * PERIOD || mk_audio_faults() == faults)
		return mk_fail("ac97 overrun: %u reported at %lu, %u events", st.xruns, st.position,
			       mk_audio_faults() - faults);
	dropped = st.xruns;
	for (i = 0; i < 10; i++)
		if (!record(&st, i))
			return 0;
	for (i = 0; i < 10; i++) {
		if (!wait_returned(&a))
			return 0;
		if (i == 0)
			first = a.position;
		if (a.tag != i || a.status != MK_AUDIO_OK || a.discontinuity != (i == 0) ||
		    a.position != first + i * PERIOD)
			return mk_fail("ac97 overrun: buffer %u: status %d, gap %u, position %lu",
				       a.tag, a.status, a.discontinuity, a.position);
	}
	if (first != (dropped + 1UL) * PERIOD)
		return mk_fail("ac97 overrun: %u periods dropped, then position %lu", dropped, first);
	return stream_op(MK_AUDIO_CLOSE, &st) &&
	       mk_pass("ac97 overrun: %u periods dropped, then the oldest full ones", dropped);
}

/* UDI does not run for so long that the engine empties or fills the ring and
 * halts. It has to go on afterwards, with the gap where it was. */
static int
late_driver(unsigned endpoint)
{
	struct mk_audio_stream st = format(endpoint, 48000);
	struct mk_audio_ack a;
	unsigned i, halted;
	mk_u64 until;

	if (!stream_op(MK_AUDIO_OPEN, &st))
		return 0;
	for (i = 0; i < MK_AUDIO_BUFFERS; i++)
		if (endpoint == CAPTURE ? !record(&st, i) :
		    mk_audio_play(st.stream, i, pcm[0], sizeof pcm[0], 0) != 0)
			return mk_fail("ac97 late driver: buffer %u not accepted", i);
	if (!stream_op(MK_AUDIO_START, &st))
		return 0;
	for (until = mk_ticks + 400; mk_ticks < until; )	/* 18 periods */
		mk_idle();
	halted = engine_reg((endpoint == PLAY ? PO : PI) + X_SR) & 1;
	for (i = 0; i < MK_AUDIO_BUFFERS; i++)
		if (!wait_returned(&a) || a.tag != i || a.status != MK_AUDIO_OK ||
		    a.discontinuity != (i == PERIODS) || a.position != (i + 1UL) * PERIOD)
			return mk_fail("ac97 late driver: buffer %u: status %d, gap %u, position %lu",
				       i, a.status, a.discontinuity, a.position);
	if (!stream_op(MK_AUDIO_POSITION, &st))
		return 0;
	if (!halted || st.xruns != 1)
		return mk_fail("ac97 late driver: halted %u, %u xruns", halted, st.xruns);
	return stream_op(MK_AUDIO_CLOSE, &st) &&
	       mk_pass("ac97 %s goes on after the driver was late",
		       endpoint == PLAY ? "playback" : "capture");
}

/* The same with a drain waiting. The driver first sees that all is played, then
 * stops the engine, which still stands where it was. No period counts twice. */
static int
late_drain(void)
{
	struct mk_audio_stream st = format(PLAY, 48000);
	enum mk_audio_status status;
	struct mk_audio_ack a;
	unsigned i, halted;
	mk_u64 until;

	if (!stream_op(MK_AUDIO_OPEN, &st))
		return 0;
	for (i = 0; i < 6; i++)
		if (mk_audio_play(st.stream, i, pcm[0], sizeof pcm[0], 0) != 0)
			return mk_fail("ac97 late drain: buffer %u not accepted", i);
	if (!stream_op(MK_AUDIO_START, &st))
		return 0;
	if (mk_audio_stream(MK_AUDIO_DRAIN, &st) != 0)
		return mk_fail("ac97 late drain: not accepted");
	(void)mk_udi_poll();
	for (until = mk_ticks + 400; mk_ticks < until; )	/* 18 periods */
		mk_idle();
	halted = engine_reg(PO + X_SR) & 1;
	status = finish(0);
	for (i = 0; mk_audio_returned(&a); i++)
		if (!good(&a, i, PERIOD, (i + 1UL) * PERIOD))
			return 0;
	if (!halted || status != MK_AUDIO_OK || i != 6 || st.xruns ||
	    st.position != PERIODS * PERIOD)
		return mk_fail("ac97 late drain: halted %u, status %d, %u buffers, %u xruns, "
			       "position %lu", halted, status, i, st.xruns, st.position);
	return stream_op(MK_AUDIO_CLOSE, &st) &&
	       mk_pass("ac97 drain ends once after the driver was late");
}

/* QEMU drops the interrupt line when the status of one engine is cleared, and
 * does not raise it again for a status that the other one has already. Close
 * capture at such a moment, with the line masked. Playback must get its
 * interrupts back. */
static int
lost_interrupt(void)
{
	struct mk_audio_stream out = format(PLAY, 48000), in = format(CAPTURE, 48000);
	mk_u16 sta = (mk_u16)(dev->bar[1].base + GLOB_STA);
	unsigned both, left, line;
	mk_u64 until, irqs;

	if (!stream_op(MK_AUDIO_OPEN, &out) || !stream_op(MK_AUDIO_OPEN, &in) ||
	    !stream_op(MK_AUDIO_START, &out) || !stream_op(MK_AUDIO_START, &in))
		return 0;
	mk_irq_release(dev->irq);
	for (until = mk_ticks + 100; mk_ticks < until && (mk_inl(sta) & STA_BOTH) != STA_BOTH; )
		mk_idle();
	both = mk_inl(sta) & STA_BOTH;
	if (!stream_op(MK_AUDIO_CLOSE, &in))
		return 0;
	left = mk_inl(sta) & STA_BOTH;
	line = mk_pci_read(dev->bdf, 6, 2) >> 3 & 1;	/* INTx, as the device has it */
	mk_irq_claim(dev->irq, 1);
	mk_udi_run(400);
	irqs = mk_irq_count(dev->irq);
	mk_udi_run(430);		/* 20 periods */
	irqs = mk_irq_count(dev->irq) - irqs;
	if (both != STA_BOTH || left != 0x40 || irqs < 15)
		return mk_fail("ac97 lost interrupt: status %x, then %x, INTx %u, %lu interrupts "
			       "in 20 periods", both, left, line, irqs);
	return stream_op(MK_AUDIO_CLOSE, &out) &&
	       mk_pass("ac97 lost interrupt: INTx %u with a status, later %lu in 20 periods", line,
		       irqs);
}

/* STOP keeps what was not played, START goes on with it from position 0. */
static int
stop_start(void)
{
	struct mk_audio_stream st = format(PLAY, 48000);
	unsigned i, before;
	struct mk_audio_ack a;
	unsigned long at;

	if (!stream_op(MK_AUDIO_OPEN, &st))
		return 0;
	for (i = 0; i < 10; i++)
		if (mk_audio_play(st.stream, i, pcm[i], sizeof pcm[i], i == 9) != 0)
			return mk_fail("ac97 stop: buffer %u not accepted", i);
	if (!stream_op(MK_AUDIO_START, &st))
		return 0;
	mk_udi_run(75);			/* 3.5 periods */
	if (!stream_op(MK_AUDIO_POSITION, &st))
		return 0;
	at = st.position;
	if (!stream_op(MK_AUDIO_STOP, &st))
		return 0;
	if (at < 2 * PERIOD || st.position < at || st.position > 6 * PERIOD ||
	    engine_reg(PO + X_CR) != 0)
		return mk_fail("ac97 stop: position %lu, then %lu", at, st.position);
	at = st.position;
	mk_udi_run(50);
	for (before = 0; mk_audio_returned(&a); before++)
		if (!good(&a, before, PERIOD, (before + 1UL) * PERIOD))
			return 0;
	if (before != at / PERIOD)
		return mk_fail("ac97 stop: %u buffers returned at %lu", before, at);
	if (finish(mk_audio_stream(MK_AUDIO_STOP, &st)) == MK_AUDIO_OK)
		return mk_fail("ac97 stop: accepted twice");
	if (!stream_op(MK_AUDIO_START, &st) || !stream_op(MK_AUDIO_DRAIN, &st))
		return 0;
	for (i = before; mk_audio_returned(&a); i++)
		if (!good(&a, i, PERIOD, (i - before + 1UL) * PERIOD))
			return 0;
	if (i != 10 || st.xruns)
		return mk_fail("ac97 stop: %u of 10 buffers, %u xruns", i, st.xruns);
	return stream_op(MK_AUDIO_CLOSE, &st) &&
	       mk_pass("ac97 stopped after %u buffers, then played the other %u", before,
		       10 - before);
}

/* Both engines at once, with different periods. */
static int
duplex(void)
{
	struct mk_audio_stream out = format(PLAY, 44100), in = format(CAPTURE, 32000);
	unsigned heard = 0, played = 0, sent = 0;
	struct mk_audio_ack a;
	mk_u64 until;

	out.period_frames = 441;	/* 10 ms */
	in.period_frames = 1000;	/* 31.25 ms */
	if (!stream_op(MK_AUDIO_OPEN, &out) || !stream_op(MK_AUDIO_OPEN, &in))
		return 0;
	/* tags below 100 play */
	for (; sent < 8; sent++)
		if (mk_audio_play(out.stream, sent, pcm[0], 441 * FRAME, 0) != 0)
			return mk_fail("ac97 duplex: buffer %u not accepted", sent);
	if (!record(&in, 100) || !record(&in, 101) || !stream_op(MK_AUDIO_START, &out) ||
	    !stream_op(MK_AUDIO_START, &in))
		return 0;
	until = mk_ticks + TIMEOUT;
	while (heard < 20 || played < 64) {
		if (mk_ticks >= until)
			return mk_fail("ac97 duplex: %u and %u buffers in time", played, heard);
		if (!mk_audio_returned(&a)) {
			step();
			continue;
		}
		if (a.tag >= 100) {
			if (!good(&a, 100 + heard, 1000, (heard + 1UL) * 1000))
				return 0;
			heard++;
			if (!record(&in, 101 + heard))
				return 0;
		} else {
			if (!good(&a, played, 441, (played + 1UL) * 441))
				return 0;
			played++;
			if (mk_audio_play(out.stream, sent++, pcm[0], 441 * FRAME, 0) != 0)
				return mk_fail("ac97 duplex: buffer %u not accepted", sent);
		}
	}
	if (!stream_op(MK_AUDIO_CLOSE, &in) || !stream_op(MK_AUDIO_CLOSE, &out))
		return 0;
	while (mk_audio_returned(&a))
		;
	if (in.xruns || out.xruns || in.position < heard * 1000 || out.position < played * 441)
		return mk_fail("ac97 duplex: %u and %u xruns, closed at %lu and %lu", out.xruns,
			       in.xruns, out.position, in.position);
	return mk_pass("ac97 plays at 44100 Hz and records at 32000 Hz at once");
}

static void
test(void)
{
	mk_udi_report();
	dev = mk_pci_by_id(0x8086, 0x2415, 0);
	if (!dev || !mk_bound("udi_ac97") || !function())
		mk_fail("ac97: no device, driver or function");
	else if (memcmp(mk_variant(), "capture", 8) == 0)
		(void)(capture(48000, 40, PERIOD, PERIODS) && capture(8000, 40, 500, 7) && overrun() &&
		       late_driver(PLAY) && late_driver(CAPTURE) && late_drain() && stop_start() &&
		       duplex() && lost_interrupt() && capture(48000, 40, PERIOD, PERIODS) &&
		       unbind());
	else
		(void)(playback() && unbind());
}

/* On AArch64 only a poll makes time pass with -icount and sleep=off. */
static void
setup(void)
{
	mk_idle_poll();
}

MK_GROUP = { .name = "ac97", .test = test, .setup = setup };
