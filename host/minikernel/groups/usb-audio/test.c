/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's usb-audio through udi_uaudio and the shared audio client. The guest
 * plays noise into a WAV file. wave_check.py computes it again and compares,
 * so keep the two in step. */
#include "group.h"
#include "mk_udi.h"
#include "mk_audio.h"

#define PERIOD		1024U		/* frames */
#define PERIODS		8U
#define DEPTH		10U		/* buffers in flight, at most MK_AUDIO_BUFFERS */
#define CHANNELS	8U		/* at most */
#define TIMEOUT		5000		/* ms, per request */

enum { VOLUME, MUTE, CONTROLS };
#define LOUDEST		(8 * 256)	/* QEMU does not scale at +8 dB */

static mk_u8 pcm[MK_AUDIO_BUFFERS][PERIOD * CHANNELS * 2];
static const mk_pci_dev_t *hc;

/* ---- signals ------------------------------------------------------------ */

static int
noise(unsigned seed, unsigned frame, unsigned channel)
{
	mk_u32 x = (seed << 24 | frame << 3 | channel) * 0x9E3779B1U;

	x ^= x >> 15;
	x *= 0x85EBCA6BU;
	x ^= x >> 13;
	return ((int)(x & 0x3FFF) - 0x2000) | 1;	/* never 0 */
}

/* Silence from frame `end' on. */
static void
fill(mk_u8 *p, unsigned channels, unsigned seed, unsigned first, unsigned count, unsigned end)
{
	unsigned i, c;
	int v;

	for (i = first; i < first + count; i++)
		for (c = 0; c < channels; c++) {
			v = i >= end ? 0 : noise(seed, i, c);
			*p++ = (mk_u8)v;
			*p++ = (mk_u8)((unsigned)v >> 8);
		}
}

static int
variant(const char *name)
{
	return mk_word_in(name, mk_variant());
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
		mk_printf("usb-audio: request not accepted\n");
		return MK_AUDIO_FAILED;
	}
	while (!mk_audio_done(&status)) {
		if (mk_ticks >= until) {
			mk_printf("usb-audio: request timeout\n");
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
	       mk_fail("usb-audio: stream request %d: status %d", op, status);
}

static struct mk_audio_stream
format(unsigned channels)
{
	struct mk_audio_stream st = {
		.format = MK_AUDIO_S16, .channels = channels,
		.periods = PERIODS, .rate = 48000, .period_frames = PERIOD
	};

	return st;
}

static int
wait_returned(struct mk_audio_ack *a)
{
	mk_u64 until = mk_ticks + TIMEOUT;

	while (!mk_audio_returned(a)) {
		if (mk_ticks >= until)
			return mk_fail("usb-audio: no buffer returned");
		step();
	}
	return 1;
}

/* What QEMU makes of a volume: it keeps 0 to 255, for -128 to +8 dB. */
static int
device_volume(int v)
{
	int kept = ((v + 0x8000) * 255 + 0x4400) / 0x8800;

	return (kept * 0x8800 + 127) / 255 - 0x8000;
}

static int
set_control(unsigned id, int left, int right, int want_left, int want_right)
{
	struct mk_audio_control set = { .value = { left, right } }, get = { .value = { 1, 1 } };

	if (finish(mk_audio_control(MK_AUDIO_SET, id, &set)) != MK_AUDIO_OK ||
	    finish(mk_audio_control(MK_AUDIO_GET, id, &get)) != MK_AUDIO_OK ||
	    set.value[0] != want_left || set.value[1] != want_right ||
	    get.value[0] != want_left || get.value[1] != want_right)
		return mk_fail("usb-audio: control %u: %d, %d gave %d, %d, then %d, %d", id,
			       left, right, set.value[0], set.value[1], get.value[0],
			       get.value[1]);
	return 1;
}

/* A volume of the device's scale is a multiple of its step from its minimum. */
static int
set_volume(int left, int right)
{
	return set_control(VOLUME, left, right, device_volume(left), device_volume(right));
}

/* ---- the function -------------------------------------------------------- */

static int
function(unsigned channels)
{
	unsigned endpoints = 0, controls = 0;
	struct mk_audio_endpoint e;
	struct mk_audio_control v, m;

	if (!mk_audio_ready(&endpoints, &controls) || endpoints != 1 || controls != CONTROLS)
		return mk_fail("usb-audio: %u endpoints, %u controls", endpoints, controls);
	if (finish(mk_audio_endpoint(0, &e)) != MK_AUDIO_OK ||
	    e.direction != MK_AUDIO_PLAYBACK || e.formats != 1U << MK_AUDIO_S16 ||
	    e.rates != MK_AUDIO_RATE_48000 || e.channels_min != 2 || e.channels_max != channels)
		return mk_fail("usb-audio: the endpoint is not as expected");
	if (finish(mk_audio_control(MK_AUDIO_INFO, VOLUME, &v)) != MK_AUDIO_OK ||
	    v.usage != MK_AUDIO_VOLUME || v.values != channels || v.min != -0x7FFF ||
	    v.max != LOUDEST || v.step != 0x88 ||
	    finish(mk_audio_control(MK_AUDIO_INFO, MUTE, &m)) != MK_AUDIO_OK ||
	    m.usage != MK_AUDIO_MUTE || m.values != 1 || m.min != 0 || m.max != 1)
		return mk_fail("usb-audio: volume of %u values from %d to %d by %d, mute of %u",
			       v.values, v.min, v.max, v.step, m.values);
	/* what the device starts with */
	if (finish(mk_audio_control(MK_AUDIO_GET, VOLUME, &v)) != MK_AUDIO_OK ||
	    v.value[0] != 0 || v.value[1] != 0 ||
	    finish(mk_audio_control(MK_AUDIO_GET, MUTE, &m)) != MK_AUDIO_OK || m.value[0] != 0)
		return mk_fail("usb-audio: starts at volume %d, %d, mute %d", v.value[0],
			       v.value[1], m.value[0]);
	return mk_pass("usb-audio has one endpoint of up to %u channels, volume and mute",
		       channels);
}

static int
controls(void)
{
	struct mk_audio_control c = { .value = { 0, 0 } };

	/* kept to the range, and to the steps from its lower end */
	if (!set_control(VOLUME, 99999, -99999, LOUDEST, device_volume(-0x7FFF)) ||
	    !set_control(VOLUME, -0x7FFF + 100 * 0x88 + 60, -0x7FFF + 100 * 0x88 + 80,
			 device_volume(-0x7FFF + 100 * 0x88),
			 device_volume(-0x7FFF + 101 * 0x88)) ||
	    !set_control(MUTE, 7, 0, 1, 0) || !set_control(MUTE, 0, 0, 0, 0))
		return 0;
	if (finish(mk_audio_control(MK_AUDIO_GET, CONTROLS, &c)) != MK_AUDIO_INVALID)
		return mk_fail("usb-audio: control %d accepted", CONTROLS);
	return mk_pass("usb-audio volume and mute are set and read back");
}

static int
refused(const char *what, struct mk_audio_stream st, enum mk_audio_status want)
{
	enum mk_audio_status status = finish(mk_audio_stream(MK_AUDIO_OPEN, &st));

	return status == want || mk_fail("usb-audio: %s: status %d", what, status);
}

static int
refusals(void)
{
	struct mk_audio_stream st, open = format(2);
	struct mk_audio_ack a;

#define REFUSE(field, value, why) \
	(st = format(2), st.field = (value), refused(#field " = " #value, st, why))
	if (!REFUSE(rate, 44100, MK_AUDIO_UNSUPPORTED) ||
	    !REFUSE(channels, 1, MK_AUDIO_UNSUPPORTED) ||
	    !REFUSE(channels, 9, MK_AUDIO_UNSUPPORTED) ||
	    !REFUSE(format, MK_AUDIO_S32, MK_AUDIO_UNSUPPORTED) ||
	    !REFUSE(endpoint, 1, MK_AUDIO_INVALID) ||
	    !REFUSE(period_frames, 15, MK_AUDIO_INVALID) ||
	    !REFUSE(period_frames, 8193, MK_AUDIO_INVALID) ||
	    !REFUSE(periods, 33, MK_AUDIO_INVALID))
		return 0;
#undef REFUSE
	st = open;
	if (finish(mk_audio_stream(MK_AUDIO_START, &st)) != MK_AUDIO_INVALID)
		return mk_fail("usb-audio: a closed stream started");
	if (!stream_op(MK_AUDIO_OPEN, &open) ||
	    !refused("the endpoint in use", format(2), MK_AUDIO_UNAVAILABLE))
		return 0;
	if (mk_audio_play(open.stream, 99, pcm[0], PERIOD * 2, 0) != 0 || !wait_returned(&a))
		return 0;
	if (a.tag != 99 || a.status != MK_AUDIO_INVALID || a.frames != 0)
		return mk_fail("usb-audio: short buffer: status %d, %u frames", a.status,
			       a.frames);
	return stream_op(MK_AUDIO_CLOSE, &open) &&
	       mk_pass("usb-audio refuses 10 bad requests and a short buffer");
}

/* ---- playback ----------------------------------------------------------- */

/* The device drops what it still holds, up to 32 ms, when a stream is closed.
 * Each segment therefore ends with silence. */
struct segment {
	const char *name;
	unsigned seed, channels;
	unsigned frames, count;		/* signal; periods with the silence */
	unsigned period, periods;
	int mute, left, right;
};
static const struct segment stereo[] = {
	{ "full volume", 1, 2, 30001, 34, PERIOD, PERIODS, 0, LOUDEST, LOUDEST },
	{ "muted", 2, 2, 20001, 24, PERIOD, PERIODS, 1, LOUDEST, LOUDEST },
	/* these are 200 and 88 of 255 in QEMU */
	{ "attenuated", 3, 2, 20001, 24, PERIOD, PERIODS, 0, -5461, -20798 },
	{ "7 periods of 999 frames", 4, 2, 20001, 26, 999, 7, 0, LOUDEST, LOUDEST },
	/* too few for a safe distance: the driver asks for more */
	{ "2 periods of 100 frames", 5, 2, 5001, 80, 100, 2, 0, LOUDEST, LOUDEST }
};
static const struct segment many[] = {
	{ "full volume", 1, 8, 20001, 24, PERIOD, PERIODS, 0, LOUDEST, LOUDEST },
	{ "6 channels", 2, 6, 9001, 14, 777, 9, 0, LOUDEST, LOUDEST }
};

static int
stream_segment(const struct segment *s, struct mk_audio_stream *st)
{
	unsigned sent = 0, done = 0, frames, bytes = 2 * s->channels;
	int started = 0, draining = 0, last;
	enum mk_audio_status status;
	struct mk_audio_ack a;
	mk_u64 until = 0;

	for (;;) {
		while (sent < s->count && sent - done < DEPTH) {
			last = sent == s->count - 1;
			frames = last ? s->period / 2 : s->period;	/* it pads this */
			fill(pcm[sent % DEPTH], s->channels, s->seed, sent * s->period,
			     s->period, s->frames);
			if (mk_audio_play(st->stream, sent, pcm[sent % DEPTH], frames * bytes,
					  last) != 0)
				return mk_fail("usb-audio %s: buffer %u not accepted", s->name,
					       sent);
			sent++;
		}
		if (!started) {
			if (!stream_op(MK_AUDIO_START, st))
				return 0;
			started = 1;
			until = mk_ticks + s->count * s->period / 48 + TIMEOUT;
		}
		if (sent == s->count && !draining) {
			if (mk_audio_stream(MK_AUDIO_DRAIN, st) != 0)
				return mk_fail("usb-audio %s: drain not accepted", s->name);
			draining = 1;
		}
		while (mk_audio_returned(&a)) {
			frames = done == s->count - 1 ? s->period / 2 : s->period;
			/* A transfer has at most 8 ms, and it ends as a whole. */
			if (a.tag != done || a.status != MK_AUDIO_OK || a.frames != frames ||
			    a.discontinuity || a.position < (done + 1UL) * s->period ||
			    a.position >= (done + 1UL) * s->period + 8 * 48)
				return mk_fail("usb-audio %s: buffer %u: tag %u status %d, %u "
					       "frames, gap %u, position %lu", s->name, done,
					       a.tag, a.status, a.frames, a.discontinuity,
					       a.position);
			done++;
		}
		if (draining && mk_audio_done(&status))
			break;
		if (mk_ticks >= until)
			return mk_fail("usb-audio %s: timeout after %u of %u buffers", s->name,
				       done, s->count);
		step();
	}
	if (status != MK_AUDIO_OK || done != s->count || st->xruns)
		return mk_fail("usb-audio %s: drain status %d, %u of %u buffers, %u xruns",
			       s->name, status, done, s->count, st->xruns);
	return 1;
}

static int
play(const struct segment *s)
{
	struct mk_audio_stream st = format(s->channels);
	mk_u64 irqs, start, ms, want = s->count * s->period / 48;
	unsigned faults = mk_audio_faults();

	st.period_frames = s->period;
	st.periods = s->periods;
	if (!stream_op(MK_AUDIO_OPEN, &st) ||
	    !set_control(MUTE, s->mute, 0, s->mute, 0) || !set_volume(s->left, s->right))
		return 0;
	irqs = mk_irq_count(hc->irq);
	start = mk_ticks;
	if (!stream_segment(s, &st))
		return 0;
	ms = mk_ticks - start;
	irqs = mk_irq_count(hc->irq) - irqs;
	if (!stream_op(MK_AUDIO_CLOSE, &st))
		return 0;
	/* one for each transfer of 8 packets, or more */
	if (irqs < want / 8 * 9 / 10)
		return mk_fail("usb-audio %s: %lu interrupts in %lu ms", s->name, irqs, want);
	if (ms < want * 9 / 10 || ms > want * 12 / 10)
		return mk_fail("usb-audio %s: played in %lu ms, expected %lu", s->name, ms, want);
	if (mk_audio_faults() != faults)
		return mk_fail("usb-audio %s: %u error events", s->name,
			       mk_audio_faults() - faults);
	return mk_pass("usb-audio play %s: %u frames in %u periods, %lu interrupts, %lu ms",
		       s->name, s->frames, s->count, irqs, ms);
}

/* Three periods, nothing for a while, then five more and silence. */
static int
underrun(void)
{
	struct mk_audio_stream st = format(2);
	unsigned i, faults = mk_audio_faults(), xruns;
	struct mk_audio_ack a;

	if (!stream_op(MK_AUDIO_OPEN, &st) || !set_volume(LOUDEST, LOUDEST))
		return 0;
	for (i = 0; i < MK_AUDIO_BUFFERS; i++) {
		if (i == 3) {
			if (!stream_op(MK_AUDIO_START, &st))
				return 0;
			mk_udi_run(200);
			if (!stream_op(MK_AUDIO_POSITION, &st))
				return 0;
		}
		fill(pcm[i], 2, 7, i * PERIOD, PERIOD, 8 * PERIOD);
		if (mk_audio_play(st.stream, i, pcm[i], PERIOD * 4,
				  i == MK_AUDIO_BUFFERS - 1) != 0)
			return mk_fail("usb-audio underrun: buffer %u not accepted", i);
	}
	xruns = st.xruns;
	/* The position goes on through the silence: 200 ms are 9600 frames. */
	if (xruns != 1 || st.position < 8600 || st.position > 9800 ||
	    mk_audio_faults() == faults)
		return mk_fail("usb-audio underrun: %u reported at %lu, %u events", xruns,
			       st.position, mk_audio_faults() - faults);
	if (!stream_op(MK_AUDIO_DRAIN, &st))
		return 0;
	for (i = 0; mk_audio_returned(&a); i++)
		if (a.tag != i || a.status != MK_AUDIO_OK || a.discontinuity != (i == 3) ||
		    (a.position < (i + 1UL) * PERIOD + 384) != (i < 3))
			return mk_fail("usb-audio underrun: buffer %u: status %d, gap %u, "
				       "position %lu", a.tag, a.status, a.discontinuity,
				       a.position);
	if (i != MK_AUDIO_BUFFERS || st.xruns != 1)
		return mk_fail("usb-audio underrun: %u buffers, %u xruns", i, st.xruns);
	return stream_op(MK_AUDIO_CLOSE, &st) &&
	       mk_pass("usb-audio underrun: silence, then the late buffers");
}

/* STOP in the middle of a buffer, and START. That buffer plays again from its
 * beginning, and the position counts from there. */
static int
restart(void)
{
	struct mk_audio_stream st = format(2);
	unsigned i, n = 0;
	unsigned long stopped;
	struct mk_audio_ack a;

	if (!stream_op(MK_AUDIO_OPEN, &st) || !set_volume(LOUDEST, LOUDEST))
		return 0;
	for (i = 0; i < DEPTH; i++) {
		fill(pcm[i], 2, 8, i * PERIOD, PERIOD, 7 * PERIOD);
		if (mk_audio_play(st.stream, i, pcm[i], PERIOD * 4, i == DEPTH - 1) != 0)
			return mk_fail("usb-audio restart: buffer %u not accepted", i);
	}
	if (!stream_op(MK_AUDIO_START, &st))
		return 0;
	do {
		if (!wait_returned(&a))
			return 0;
	} while (a.status == MK_AUDIO_OK && ++n < 3);
	mk_udi_run(12);			/* more than one transfer, less than a buffer */
	if (!stream_op(MK_AUDIO_STOP, &st))
		return 0;
	stopped = st.position;
	mk_udi_run(100);
	if (!stream_op(MK_AUDIO_POSITION, &st))
		return 0;
	if (n != 3 || st.position != stopped || stopped <= 3 * PERIOD || stopped >= 4 * PERIOD ||
	    finish(mk_audio_stream(MK_AUDIO_STOP, &st)) == MK_AUDIO_OK)
		return mk_fail("usb-audio restart: stopped at %lu, then %lu, %u buffers",
			       stopped, st.position, n);
	for (; mk_audio_returned(&a); n++)
		if (a.tag != n || a.status != MK_AUDIO_OK)
			return mk_fail("usb-audio restart: buffer %u: status %d", a.tag, a.status);
	mk_printf("usb-audio: %lu frames, stopped, and again from buffer %u\n", stopped, n);
	if (!stream_op(MK_AUDIO_START, &st) || !stream_op(MK_AUDIO_DRAIN, &st))
		return 0;
	for (i = n; mk_audio_returned(&a); i++)
		if (a.tag != i || a.status != MK_AUDIO_OK ||
		    a.position < (i - n + 1UL) * PERIOD || a.position >= (i - n + 1UL) * PERIOD + 384)
			return mk_fail("usb-audio restart: buffer %u: tag %u status %d, position "
				       "%lu", i, a.tag, a.status, a.position);
	if (i != DEPTH)
		return mk_fail("usb-audio restart: %u buffers returned", i);
	return stream_op(MK_AUDIO_CLOSE, &st) &&
	       mk_pass("usb-audio stopped at %lu frames and started again", stopped);
}

/* Close a running stream. The WAV file gets silence. */
static int
close_check(unsigned channels)
{
	struct mk_audio_stream st = format(channels);
	struct mk_audio_ack a;
	unsigned i, played = 1, aborted = 0;

	memset(pcm, 0, sizeof pcm);
	if (!stream_op(MK_AUDIO_OPEN, &st))
		return 0;
	for (i = 0; i < PERIODS; i++)
		if (mk_audio_play(st.stream, i, pcm[i], PERIOD * 2 * channels, 0) != 0)
			return mk_fail("usb-audio: buffer %u not accepted", i);
	if (!stream_op(MK_AUDIO_START, &st) || !wait_returned(&a))
		return 0;
	if (a.tag != 0 || a.status != MK_AUDIO_OK || !stream_op(MK_AUDIO_CLOSE, &st))
		return mk_fail("usb-audio close: buffer %u: status %d", a.tag, a.status);
	for (i = 1; mk_audio_returned(&a); i++)
		if (a.tag == i && a.status == MK_AUDIO_ABORTED && a.frames == 0)
			aborted++;
		else if (a.tag == i && a.status == MK_AUDIO_OK && !aborted)
			played++;
	if (i != PERIODS || aborted < 4 || played + aborted != PERIODS)
		return mk_fail("usb-audio: close returned %u of %u buffers, %u aborted", i,
			       PERIODS, aborted);
	return mk_pass("usb-audio close aborts %u queued buffers", aborted);
}

/* ---- the end ------------------------------------------------------------- */

static struct mk_audio_stream running;	/* outlives a drain that never ends */

/* Silence, running, with a drain that waits for it. */
static int
start_silence(void)
{
	unsigned i;

	running = format(2);
	memset(pcm, 0, sizeof pcm);
	if (!stream_op(MK_AUDIO_OPEN, &running))
		return 0;
	for (i = 0; i < DEPTH; i++)
		if (mk_audio_play(running.stream, i, pcm[i], PERIOD * 4, 0) != 0)
			return mk_fail("usb-audio: buffer %u not accepted", i);
	if (!stream_op(MK_AUDIO_START, &running))
		return 0;
	mk_udi_run(50);
	return mk_audio_stream(MK_AUDIO_DRAIN, &running) == 0 ||
	       mk_fail("usb-audio: drain not accepted");
}

/* Every buffer comes back, in order, most of them not played. The client's
 * own memory goes at the end, so take them as they come. */
static int
all_back(const char *what, int (*over)(void))
{
	mk_u64 until = mk_ticks + TIMEOUT;
	enum mk_audio_status status = MK_AUDIO_OK;
	unsigned n = 0, cut = 0, disorder = 0, drained = 0, was_over = 0;
	struct mk_audio_ack a;

	while (!was_over || n < DEPTH || !drained) {
		was_over = was_over || over();
		while (mk_audio_returned(&a)) {
			disorder += a.tag != n++ || (a.status == MK_AUDIO_OK && cut > 0);
			cut += a.status != MK_AUDIO_OK;
		}
		drained = drained || mk_audio_done(&status);
		if (mk_ticks >= until)
			break;
		step();
	}
	if (!was_over || n != DEPTH || cut < 4 || disorder || !drained || status == MK_AUDIO_OK)
		return mk_fail("usb-audio %s: over %u, %u buffers, %u cut, %u out of order, "
			       "drain %u status %d", what, was_over, n, cut, disorder, drained,
			       status);
	return 1;
}

static int
gone(void)
{
	return !mk_bound("udi_uaudio") && !mk_bound("audiomap");
}

static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();

	if (!start_silence())
		return 0;
	if (!mk_unbind_start("udi_uaudio"))
		return mk_fail("usb-audio: nothing to unbind");
	if (!all_back("unbind", mk_unbind_done))
		return 0;
	if (!gone() || mk_udi_heap_used() >= heap)
		return mk_fail("usb-audio unbind: heap %lu -> %lu", heap, mk_udi_heap_used());
	return mk_pass("usb-audio unbound while it played, heap %lu -> %lu", heap,
		       mk_udi_heap_used());
}

static int
present(void)
{
	unsigned a, b;

	return mk_bound("udi_uaudio") && mk_audio_ready(&a, &b);
}

static void
unplug(void)
{
	unsigned faults = mk_audio_faults();
	unsigned long heap = mk_udi_heap_used(), again;

	if (!function(2) || !start_silence() || !mk_host("unplug", 0, 0) ||
	    !all_back("unplug", gone))
		return;
	if (mk_audio_faults() == faults) {
		mk_fail("usb-audio unplug: no event");
		return;
	}
	mk_pass("usb-audio unplugged while it played");
	if (!mk_host("plug", 0, 0))
		return;
	if (!mk_wait(present, TIMEOUT)) {
		mk_fail("usb-audio: not there again");
		return;
	}
	mk_udi_run(100);
	again = mk_udi_heap_used();
	if (again > heap + 4096) {
		mk_fail("usb-audio unplug: heap %lu -> %lu", heap, again);
		return;
	}
	if (close_check(2))
		(void)unbind();
}

/* Two cards. The client serves one function and refuses the other after the
 * driver has bound it: that channel closes without an unbind request. */
static int
both(void)
{
	return mk_bound("udi_uaudio") == 2 && present();
}

static void
pair(void)
{
	int i;

	if (mk_bound("audiomap") != 1) {
		mk_fail("usb-audio pair: %d clients", mk_bound("audiomap"));
		return;
	}
	if (!function(2) || !close_check(2))
		return;
	for (i = 1; i >= 0; i--)
		if (!mk_unbind("udi_uaudio", TIMEOUT) || mk_bound("udi_uaudio") != i) {
			mk_fail("usb-audio pair: %d drivers left", mk_bound("udi_uaudio"));
			return;
		} else
			mk_pass("usb-audio pair: %d cards left", i);
}

/* ---- cards that QEMU does not have --------------------------------------- */

/* redir_card.py is the sound card behind usb-redir: another path of units, S24,
 * a choice of rates, and requests that fail. The host checks what arrives. */
#define S24_3		2		/* UDI_X_AUDIO_FMT_S24_3 */
#define NOISE		11000U		/* frames of signal in a stream */
#define BROKEN		40		/* cards with damaged descriptors */

/* mk_host() with a formatted request. */
static int __attribute__((format(printf, 1, 2)))
host(const char *fmt, ...)
{
	char text[48];
	__builtin_va_list ap;

	__builtin_va_start(ap, fmt);
	mk_vsnprintf(text, sizeof text, fmt, ap);
	__builtin_va_end(ap);
	return mk_host(text, 0, 0);
}

static int
pull(void)
{
	return mk_host("unplug", 0, 0) &&
	       (mk_wait(gone, TIMEOUT) || mk_fail("usb-audio cards: still bound"));
}

static int
card_controls(void)
{
	/* in the order of the path */
	enum { CARD_MUTE, CARD_VOLUME };
	unsigned endpoints = 0, controls = 0;
	struct mk_audio_endpoint e;
	struct mk_audio_control v, m;

	if (!mk_audio_ready(&endpoints, &controls) || endpoints != 1 || controls != 2 ||
	    finish(mk_audio_endpoint(0, &e)) != MK_AUDIO_OK ||
	    e.formats != (1U << MK_AUDIO_S16 | 1U << S24_3) ||
	    e.rates != (0x80000000U | MK_AUDIO_RATE_44100 | MK_AUDIO_RATE_48000) ||
	    e.channels_min != 2 || e.channels_max != 8)
		return mk_fail("usb-audio cards: %u controls, formats %x, rates %x, %u to %u "
			       "channels", controls, e.formats, e.rates, e.channels_min,
			       e.channels_max);
	if (finish(mk_audio_control(MK_AUDIO_INFO, CARD_VOLUME, &v)) != MK_AUDIO_OK ||
	    v.usage != MK_AUDIO_VOLUME || v.values != 1 || v.min != -12800 || v.max != 0 ||
	    v.step != 256 ||
	    finish(mk_audio_control(MK_AUDIO_INFO, CARD_MUTE, &m)) != MK_AUDIO_OK ||
	    m.usage != MK_AUDIO_MUTE || m.values != 2)
		return mk_fail("usb-audio cards: volume of %u values from %d to %d by %d, mute "
			       "of %u", v.values, v.min, v.max, v.step, m.values);
	return set_control(CARD_VOLUME, -1000, 0, -1024, 0) &&
	       set_control(CARD_MUTE, 1, 0, 1, 0) && mk_host("controls", 0, 0) &&
	       mk_pass("usb-audio cards: one volume for all channels, a mute for each");
}

/* All buffers at once, so the client cannot be late. lose: a packet that the
 * card reports as lost. */
static int
card_play(unsigned alt, unsigned fmt, unsigned channels, unsigned rate, unsigned seed,
	  unsigned lose)
{
	unsigned sample = fmt == S24_3 ? 3 : 2, i, f, c, gaps = 0, faults = mk_audio_faults();
	struct mk_audio_stream st = format(channels);
	struct mk_audio_ack a;
	mk_u8 *p;
	int v;

	st.format = fmt;
	st.rate = rate;
	if ((lose && !host("lose %u", lose)) || !stream_op(MK_AUDIO_OPEN, &st))
		return 0;
	for (i = 0; i < MK_AUDIO_BUFFERS; i++) {
		for (p = pcm[i], f = i * PERIOD; f < (i + 1) * PERIOD; f++)
			for (c = 0; c < channels; c++) {
				v = f < NOISE ? noise(seed, f, c) : 0;
				if (sample == 3 && v != 0)
					*p++ = (mk_u8)(f * 5 + c);
				else if (sample == 3)
					*p++ = 0;
				*p++ = (mk_u8)v;
				*p++ = (mk_u8)((unsigned)v >> 8);
			}
		if (mk_audio_play(st.stream, i, pcm[i], PERIOD * channels * sample, 0) != 0)
			return mk_fail("usb-audio cards: buffer %u not accepted", i);
	}
	if (!stream_op(MK_AUDIO_START, &st) || !stream_op(MK_AUDIO_DRAIN, &st))
		return 0;
	for (i = 0; mk_audio_returned(&a); i++) {
		if (a.tag != i || a.status != MK_AUDIO_OK || a.frames != PERIOD)
			return mk_fail("usb-audio cards: buffer %u: tag %u status %d, %u frames",
				       i, a.tag, a.status, a.frames);
		gaps += a.discontinuity;
	}
	if (i != MK_AUDIO_BUFFERS ||
	    (lose && (st.xruns == 0 || gaps == 0 || mk_audio_faults() == faults)))
		return mk_fail("usb-audio cards: %u buffers, %u xruns, %u gaps", i, st.xruns,
			       gaps);
	return stream_op(MK_AUDIO_CLOSE, &st) &&
	       host("played %u %u %u %u %u", alt, rate, channels, sample, seed) &&
	       mk_pass("usb-audio cards: %u Hz, %u channels of %u bits%s", rate,
		       channels, 8 * sample, lose ? ", with a packet lost" : "");
}

/* Whatever a damaged card offers may be tried. */
static void
poke(void)
{
	struct mk_audio_stream st = format(2);
	struct mk_audio_control c = { .value = { 0, 0 } };
	struct mk_audio_endpoint e;
	struct mk_audio_ack a;
	unsigned i;

	(void)finish(mk_audio_endpoint(0, &e));
	for (i = 0; i < 2; i++)
		(void)finish(mk_audio_control(MK_AUDIO_SET, i, &c));
	memset(pcm, 0, sizeof pcm);
	if (finish(mk_audio_stream(MK_AUDIO_OPEN, &st)) != MK_AUDIO_OK)
		return;
	for (i = 0; i < 3; i++)
		(void)mk_audio_play(st.stream, i, pcm[i], PERIOD * 4, 0);
	(void)finish(mk_audio_stream(MK_AUDIO_START, &st));
	mk_udi_run(20);
	(void)finish(mk_audio_stream(MK_AUDIO_CLOSE, &st));
	while (mk_audio_returned(&a))
		;
}

static void
cards(void)
{
	struct mk_audio_stream st = format(2);
	enum mk_audio_status status;
	unsigned i, a, b = 0, n = 0;
	unsigned long heap;

	if (!mk_host("card studio", 0, 0) || !mk_wait(present, TIMEOUT)) {
		mk_fail("usb-audio cards: not bound");
		return;
	}
	mk_udi_report();
	if (!card_controls())
		return;
	/* rates and channels belong to one alternate setting each */
	st.format = S24_3;
	st.rate = 32000;
	if (!refused("S24 at 32000 Hz", st, MK_AUDIO_UNSUPPORTED))
		return;
	st = format(1);
	if (!refused("an asynchronous endpoint", st, MK_AUDIO_UNSUPPORTED))
		return;
	/* the card stalls this one */
	st = format(2);
	st.rate = 22050;
	status = finish(mk_audio_stream(MK_AUDIO_OPEN, &st));
	if (status == MK_AUDIO_OK || status == MK_AUDIO_UNSUPPORTED || !mk_host("closed", 0, 0)) {
		mk_fail("usb-audio cards: a rate that the card refuses: status %d", status);
		return;
	}
	mk_pass("usb-audio cards: refused rates");
	if (!card_play(1, S24_3, 2, 44100, 10, 0) ||
	    !card_play(3, MK_AUDIO_S16, 2, 11025, 11, 0) ||
	    !card_play(3, MK_AUDIO_S16, 2, 48000, 12, 100) ||
	    !card_play(4, MK_AUDIO_S16, 8, 48000, 14, 0) || !pull())
		return;
	heap = mk_udi_heap_used();
	if (!mk_host("card novolume", 0, 0) || !mk_wait(present, TIMEOUT) ||
	    !mk_audio_ready(&a, &b) || b != 1) {
		mk_fail("usb-audio cards: without a volume range: %u controls", b);
		return;
	}
	mk_pass("usb-audio cards: no volume if its range cannot be read");
	if (!pull())
		return;
	for (i = 0; i < BROKEN; i++) {
		if (!host("broken %u", i))
			return;
		mk_udi_run(100);
		if (present()) {
			n++;
			poke();
		}
		if (!pull())
			return;
	}
	if (n == 0 || n == BROKEN) {
		mk_fail("usb-audio cards: %u of %u damaged cards bound", n, BROKEN);
		return;
	}
	mk_udi_run(100);
	if (mk_udi_heap_used() > heap + 4096) {
		mk_fail("usb-audio cards: heap %lu -> %lu", heap, mk_udi_heap_used());
		return;
	}
	if (!mk_host("card studio", 0, 0) || !mk_wait(present, TIMEOUT)) {
		mk_fail("usb-audio cards: not bound after the damaged ones");
		return;
	}
	mk_pass("usb-audio cards: %u of %u damaged cards bound, and a sound one after them", n,
		BROKEN);
	if (card_play(1, S24_3, 2, 48000, 13, 0))
		(void)mk_host("end", 0, 0);
}

static int
absent(void)
{
	return 0;
}

static void
test(void)
{
	int multi = variant("multi");
	const struct segment *s = multi ? many : stereo;
	unsigned i, a, b, n = multi ? sizeof many / sizeof many[0] : sizeof stereo / sizeof stereo[0];

	if (variant("cards")) {
		cards();
		return;
	}
	if (!variant("ohci") && !mk_wait(present, TIMEOUT))
		mk_fail("usb-audio: not bound");
	if (variant("pair") && !mk_wait(both, TIMEOUT))
		mk_fail("usb-audio: not two of them");
	mk_udi_report();
	if (variant("pair")) {
		pair();
		return;
	}
	if (variant("ohci")) {
		/* no isochronous transfers in the host controller driver */
		(void)mk_wait(absent, 200);
		if (mk_bound("udi_usbd") != 1 || mk_bound("udi_uaudio") || mk_audio_ready(&a, &b))
			mk_fail("usb-audio on OHCI: bound");
		else
			mk_pass("usb-audio is refused on OHCI");
		return;
	}
	if (variant("unplug")) {
		unplug();
		return;
	}
	hc = mk_pci_by_id(0x1B36, 0x000D, 0);
	if (hc == 0)
		hc = mk_pci_by_id(0x8086, 0x7020, 0);
	if (hc == 0) {
		mk_fail("usb-audio: no host controller");
		return;
	}
	if (!function(multi ? 8 : 2) || !controls() || !refusals() || !close_check(multi ? 6 : 2))
		return;
	for (i = 0; i < n; i++)
		if (!play(&s[i]))
			return;
	if (!multi && (!underrun() || !restart() || !close_check(2)))
		return;
	(void)unbind();
}

static void
setup(void)
{
	if (!variant("unplug") && !variant("cards"))
		mk_idle_poll();
}

MK_GROUP = { .name = "usb-audio", .test = test, .setup = setup };
