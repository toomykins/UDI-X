/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Capture and playback through udi_hda with QEMU's codecs that do both.
 * drive.py is the other end of the cable. Every frame of the signal names
 * itself: the left channel is its number and the right one a hash of that. A
 * frame that is lost, repeated, swapped or altered cannot go unnoticed. */
#include "group.h"
#include "mk_udi.h"
#include "mk_audio.h"

#define PERIOD		1024U		/* frames */
#define FRAME		4U		/* bytes: two S16 channels */
#define BYTES		(PERIOD * FRAME)
#define RING		8U		/* periods in the driver's ring */
#define DEPTH		(RING + 2)	/* buffers in flight for one stream */
#define DUPLEX		(MK_AUDIO_BUFFERS / 2)	/* for each of two */
#define MS		5000UL		/* ms, per request or buffer */
#define DB		256		/* the unit of a gain */
#define PLAY		1000U		/* tags of playback buffers start here */
#define NOISE_IN	5U		/* seeds, as in drive.py */
#define NOISE_OUT	6U
#define TAIL		8U		/* periods of silence behind a signal */

/* What the codec may drop when a stream stops, besides the rest of the
 * period: its 8 KiB buffer and one block of 480 frames in QEMU's backend. */
#define CODEC_LOSS	(8192 / FRAME + 2 * 480)

static mk_u8 pcm[MK_AUDIO_BUFFERS][BYTES];
static const mk_pci_dev_t *hda;
static unsigned volume[2], mute[2];	/* control IDs, by endpoint */
static int mixer = 1;

/* ---- the signal ---------------------------------------------------------- */

static mk_u16
noise(mk_u32 seed, mk_u32 frame)
{
	mk_u32 x = (seed << 16 | (frame & 0xFFFF)) * 0x9E3779B1U;

	x ^= x >> 15;
	x *= 0x85EBCA6BU;
	x ^= x >> 13;
	return (mk_u16)(x | 1);
}

/* Period n of the played signal: frames from 0 to count - 1, then silence. */
static void
fill(mk_u8 *p, unsigned n, unsigned count)
{
	unsigned i, f;
	mk_u16 l, r;

	for (i = 0; i < PERIOD; i++) {
		f = n * PERIOD + i;
		l = f < count ? (mk_u16)f : 0;
		r = f < count ? noise(NOISE_OUT, f) : 0;
		*p++ = (mk_u8)l;
		*p++ = (mk_u8)(l >> 8);
		*p++ = (mk_u8)r;
		*p++ = (mk_u8)(r >> 8);
	}
}

/* ---- requests ------------------------------------------------------------ */

static enum mk_audio_status result;
static struct mk_audio_ack ack;

static int request_done(void) { return mk_audio_done(&result); }
static int returned(void) { return mk_audio_returned(&ack); }

/* The status of the request just queued. */
static enum mk_audio_status
finish(int queued)
{
	if (queued != 0)
		mk_fail("hda: request not accepted");
	else if (!mk_wait(request_done, MS))
		mk_fail("hda: request timeout");
	else
		return result;
	return MK_AUDIO_FAILED;
}

static int
stream_op(enum mk_audio_stream_op op, struct mk_audio_stream *st)
{
	enum mk_audio_status status = finish(mk_audio_stream(op, st));

	return status == MK_AUDIO_OK || mk_fail("hda: stream request %d: status %d", op, status);
}

static struct mk_audio_stream
format(unsigned endpoint, unsigned rate, unsigned periods)
{
	struct mk_audio_stream st = {
		.endpoint = endpoint, .format = MK_AUDIO_S16, .channels = 2,
		.periods = periods, .rate = rate, .period_frames = PERIOD
	};

	return st;
}

static int
next_buffer(const char *what)
{
	return mk_wait(returned, MS) || mk_fail("hda %s: no buffer returned", what);
}

/* ---- a capture stream ------------------------------------------------------ */

static struct capture {
	const char *name;
	struct mk_audio_stream st;
	unsigned sent, done;		/* buffers; buffer n uses pcm[n % depth] */
	unsigned depth;
	int cut;			/* frames were lost before this buffer */
	int synced;
	mk_u16 next;			/* number of the next frame */
	unsigned jump;			/* frames missing at the last cut */
} cap;

static int
cap_send(void)
{
	unsigned i = cap.sent % cap.depth;

	memset(pcm[i], 0xA5, BYTES);
	if (mk_audio_record(cap.st.stream, cap.sent, pcm[i], BYTES) != 0)
		return mk_fail("hda %s: buffer %u not accepted", cap.name, cap.sent);
	cap.sent++;
	return 1;
}

static int
cap_open(const char *name, unsigned rate, unsigned periods, unsigned depth)
{
	memset(&cap, 0, sizeof cap);
	cap.name = name;
	cap.depth = depth;
	cap.st = format(MK_AUDIO_CAPTURE, rate, periods);
	return stream_op(MK_AUDIO_OPEN, &cap.st);
}

/* Check the buffer in ack. Each frame must follow the one before it, across
 * buffers too, except in the first one and after a cut. */
static int
cap_check(void)
{
	const mk_u8 *p = pcm[cap.done % cap.depth];
	unsigned i;
	mk_u16 l, r;

	if (ack.tag != cap.done || ack.status != MK_AUDIO_OK || ack.frames != PERIOD)
		return mk_fail("hda %s: buffer %u: tag %u, status %d, %u frames", cap.name,
			       cap.done, ack.tag, ack.status, ack.frames);
	if ((int)ack.discontinuity != cap.cut)
		return mk_fail("hda %s: buffer %u: discontinuity %u, expected %d", cap.name,
			       cap.done, ack.discontinuity, cap.cut);
	for (i = 0; i < PERIOD; i++, p += FRAME) {
		l = (mk_u16)(p[0] | p[1] << 8);
		r = (mk_u16)(p[2] | p[3] << 8);
		if (i == 0 && (!cap.synced || cap.cut)) {
			cap.jump = (mk_u16)(l - cap.next);
			cap.next = l;
		}
		if (l != cap.next || r != noise(NOISE_IN, l))
			return mk_fail("hda %s: frame %u of buffer %u is %x, %x, expected %x, %x",
				       cap.name, i, cap.done, l, r, cap.next,
				       noise(NOISE_IN, cap.next));
		cap.next++;
	}
	cap.synced = 1;
	cap.cut = 0;
	cap.done++;
	return 1;
}

/* Receive n more buffers and keep the queue filled. */
static int
cap_run(unsigned n)
{
	for (n += cap.done; cap.done < n; )
		if (!next_buffer(cap.name) || !cap_check() || !cap_send())
			return 0;
	return 1;
}

static int
cap_start(void)
{
	while (cap.sent - cap.done < cap.depth)
		if (!cap_send())
			return 0;
	return stream_op(MK_AUDIO_START, &cap.st);
}

/* Close the stream. Whatever is queued must come back, in order. */
static int
cap_close(void)
{
	unsigned aborted = 0;

	if (!stream_op(MK_AUDIO_CLOSE, &cap.st))
		return 0;
	while (mk_audio_returned(&ack))
		if (ack.status == MK_AUDIO_OK && !aborted) {
			if (!cap_check())
				return 0;
		} else if (ack.status == MK_AUDIO_ABORTED && ack.frames == 0 &&
			   ack.tag == cap.done + aborted)
			aborted++;
		else
			return mk_fail("hda %s: close: tag %u, status %d, %u frames", cap.name,
				       ack.tag, ack.status, ack.frames);
	if (cap.done + aborted != cap.sent)
		return mk_fail("hda %s: close returned %u of %u buffers", cap.name,
			       cap.done + aborted, cap.sent);
	return 1;
}

/* ---- checks ----------------------------------------------------------------- */

static int
audio_ready(void)
{
	unsigned endpoints, controls;

	return mk_audio_ready(&endpoints, &controls);
}

static int
function(void)
{
	unsigned endpoints, controls, i, want = mixer ? 4 : 1, found = 0;
	struct mk_audio_endpoint e;
	struct mk_audio_control c;

	if (!mk_wait(audio_ready, MS))
		return mk_fail("hda: no client bound to an audio function");
	mk_udi_report();
	mk_audio_ready(&endpoints, &controls);
	if (endpoints != 2 || controls != want)
		return mk_fail("hda: %u endpoints, %u controls", endpoints, controls);
	for (i = 0; i < 2; i++)
		if (finish(mk_audio_endpoint(i, &e)) != MK_AUDIO_OK || e.direction != i ||
		    e.formats != 1U << MK_AUDIO_S16 || e.channels_min != 2 || e.channels_max != 2 ||
		    e.rates != (MK_AUDIO_RATE_44100 | MK_AUDIO_RATE_48000) ||
		    e.period_min > PERIOD || e.period_max < PERIOD || e.periods_max < RING)
			return mk_fail("hda: endpoint %u is not stereo S16 in direction %u", i, i);
	for (i = 0; i < controls; i++) {
		if (finish(mk_audio_control(MK_AUDIO_INFO, i, &c)) != MK_AUDIO_OK || c.target > 1)
			return mk_fail("hda: control %u", i);
		if (c.usage == MK_AUDIO_VOLUME && c.target_kind == MK_AUDIO_ON_ENDPOINT &&
		    c.values == 2 && c.min == -74 * DB && c.max == 0 && c.step == DB) {
			volume[c.target] = i;
			found |= 1U << c.target;
		} else if (c.usage == MK_AUDIO_MUTE && c.values == 1 &&
			   c.target_kind == (c.target ? MK_AUDIO_ON_ENDPOINT : MK_AUDIO_ON_TERMINAL)) {
			mute[c.target] = i;
			found |= 4U << c.target;
		}
	}
	if (found != (mixer ? 15 : 4))
		return mk_fail("hda: controls found: %x", found);
	return mk_pass("hda playback and capture endpoints, %u controls", controls);
}

static int
set(unsigned id, int left, int right)
{
	struct mk_audio_control c = { .value = { left, right } };

	if (finish(mk_audio_control(MK_AUDIO_SET, id, &c)) == MK_AUDIO_OK) {
		c.value[0] = c.value[1] = 1;
		if (finish(mk_audio_control(MK_AUDIO_GET, id, &c)) == MK_AUDIO_OK &&
		    c.value[0] == left && c.value[1] == right)
			return 1;
	}
	return mk_fail("hda: control %u did not take %d, %d", id, left, right);
}

/* drive.py checks the gains that reach the codec. The playback one starts at
 * -20 dB. The signals need both at 0 dB, where these settings end. */
static int
controls(void)
{
	unsigned i;

	for (i = 0; mixer && i < 2; i++)
		if (!set(volume[i], -37 * DB, 0) || !set(mute[i], 1, 0) || !set(mute[i], 0, 0) ||
		    !set(volume[i], 0, -74 * DB) || !set(volume[i], 0, 0))
			return 0;
	if (!mixer && (!set(mute[0], 1, 0) || !set(mute[0], 0, 0)))
		return 0;
	return mk_pass("hda controls keep their values");
}

static int
refused(const char *what, struct mk_audio_stream st, enum mk_audio_status want)
{
	enum mk_audio_status status = finish(mk_audio_stream(MK_AUDIO_OPEN, &st));

	return status == want ||
	    mk_fail("hda: capture with %s: status %d, expected %d", what, status, want);
}

static int
refusals(void)
{
	struct mk_audio_stream st = format(MK_AUDIO_CAPTURE, 96000, RING);
	enum mk_audio_status status;

	if (!refused("96000 Hz", st, MK_AUDIO_UNSUPPORTED))
		return 0;
	st = format(MK_AUDIO_CAPTURE, 48000, RING);
	st.channels = 1;
	if (!refused("one channel", st, MK_AUDIO_UNSUPPORTED))
		return 0;
	st = format(MK_AUDIO_CAPTURE, 48000, 1);
	if (!refused("one period", st, MK_AUDIO_INVALID))
		return 0;
	if (!cap_open("refusals", 48000, RING, DEPTH) ||
	    !refused("the endpoint in use", format(MK_AUDIO_CAPTURE, 48000, RING),
		     MK_AUDIO_UNAVAILABLE))
		return 0;
	/* a playback buffer for a capture stream */
	if (mk_audio_play(cap.st.stream, 0, pcm[0], BYTES, 0) != 0 || !next_buffer("refusals"))
		return 0;
	if (ack.status != MK_AUDIO_INVALID)
		return mk_fail("hda: playback buffer for a capture stream: status %d", ack.status);
	status = finish(mk_audio_stream(MK_AUDIO_STOP, &cap.st));
	if (status == MK_AUDIO_OK)
		return mk_fail("hda: stopped a stream that was not started");
	return cap_close() && mk_pass("hda refuses 4 capture streams, a playback buffer and a stop");
}

/* A new stream starts at position 0, whatever the descriptor's last one did. */
static int
fresh(struct mk_audio_stream *st)
{
	return stream_op(MK_AUDIO_POSITION, st) && (st->position < PERIOD ||
	    mk_fail("hda: position %lu after the start", st->position));
}

static int
record(const char *name, unsigned rate, unsigned periods)
{
	mk_u64 irqs, start, ms, want = periods * PERIOD * 1000UL / rate;

	if (!cap_open(name, rate, RING, DEPTH))
		return 0;
	irqs = mk_irq_count(hda->irq);
	start = mk_ticks;
	if (!cap_start() || !fresh(&cap.st) || !cap_run(periods))
		return 0;
	ms = mk_ticks - start;
	irqs = mk_irq_count(hda->irq) - irqs;
	if (!stream_op(MK_AUDIO_POSITION, &cap.st))
		return 0;
	if (cap.st.position < (mk_u64)periods * PERIOD ||
	    cap.st.position >= (mk_u64)(periods + 2) * PERIOD || cap.st.xruns || mk_audio_faults())
		return mk_fail("hda %s: position %lu after %u periods, %u overruns", name,
			       cap.st.position, periods, cap.st.xruns);
	if (!cap_close())
		return 0;
	/* One interrupt a period: the driver's tick alone would be too slow. */
	if (irqs < periods)
		return mk_fail("hda %s: %lu interrupts for %u periods", name, irqs, periods);
	if (ms < want * 8 / 10 || ms > want * 13 / 10)
		return mk_fail("hda %s: took %lu ms, expected %lu", name, ms, want);
	return mk_pass("hda %s: %u frames in sequence, %lu interrupts, %lu ms", name,
		       periods * PERIOD, irqs, ms);
}

/* Stop in the middle of a period and go on, three times, then once right behind
 * the end of a period. Only the interrupted period and what the codec had
 * buffered may be missing, and there is a gap even if no period was cut. */
static int
capture_pause(void)
{
	unsigned long at, part, dropped = 0;
	int i;

	if (!cap_open("capture pause", 48000, RING, DEPTH) || !cap_start())
		return 0;
	for (i = 0; i < 4; i++) {
		if (!cap_run(5 + i))
			return 0;
		if (i < 3)
			mk_udi_run(7);	/* 336 frames into the next period */
		if (!stream_op(MK_AUDIO_STOP, &cap.st))
			return 0;
		at = cap.st.position;
		while (mk_audio_returned(&ack))		/* finished before the stop */
			if (!cap_check() || !cap_send())
				return 0;
		mk_udi_run(100);
		if (mk_audio_returned(&ack))
			return mk_fail("hda: a stopped stream returned a buffer");
		/* The position counts the dropped frames too. */
		part = at - dropped - cap.done * PERIOD;
		if (i < 3 ? part < 100 || part >= PERIOD : part >= 100)
			return mk_fail("hda: stopped at %lu after %u periods", at, cap.done);
		dropped += part;
		if (!stream_op(MK_AUDIO_START, &cap.st))
			return 0;
		cap.cut = 1;
		if (!cap_run(1))
			return 0;
		if (cap.jump == 0 || cap.jump > PERIOD + CODEC_LOSS)
			return mk_fail("hda: %u frames missing after a stop", cap.jump);
		if (ack.position < at + PERIOD || ack.position >= at + 2 * PERIOD)
			return mk_fail("hda: position %lu, stopped at %lu", ack.position, at);
	}
	return cap_run(RING + 1) && cap_close() && mk_pass("hda capture stops and goes on 4 times");
}

/* Leave a ring of four periods without buffers. The driver drops the oldest
 * periods, says so, and goes on with whole periods. */
static int
overrun(void)
{
	unsigned faults = mk_audio_faults(), lost;

	if (!cap_open("overrun", 48000, 4, 6))
		return 0;
	while (cap.sent < 2)
		if (!cap_send())
			return 0;
	if (!stream_op(MK_AUDIO_START, &cap.st))
		return 0;
	while (cap.done < 2)
		if (!next_buffer("overrun") || !cap_check())
			return 0;
	mk_udi_run(300);			/* 14 periods */
	if (mk_audio_returned(&ack))
		return mk_fail("hda: overrun: a buffer came back twice");
	if (!stream_op(MK_AUDIO_POSITION, &cap.st))
		return 0;
	lost = cap.st.xruns;
	if (lost < 8 || mk_audio_faults() == faults)
		return mk_fail("hda: %u overruns, %u events", lost, mk_audio_faults() - faults);
	cap.cut = 1;
	while (cap.sent - cap.done < cap.depth)
		if (!cap_send())
			return 0;
	if (!cap_run(1))
		return 0;
	if (cap.jump != lost * PERIOD)
		return mk_fail("hda: %u frames missing after %u overruns", cap.jump, lost);
	return cap_run(12) && cap_close() &&
	    mk_pass("hda capture drops %u periods without buffers, then goes on", lost);
}

/* ---- playback, alone and next to capture --------------------------------------- */

static struct playback {
	struct mk_audio_stream st;
	unsigned sent, done, periods, frames;
	unsigned unplayed;		/* frames cut off by earlier stops */
	unsigned depth, first;		/* uses pcm[first] and the next depth - 1 */
} play;

static int
play_send(void)
{
	mk_u8 *p = pcm[play.first + play.sent % play.depth];
	int last = play.sent == play.periods - 1;

	fill(p, play.sent, play.frames);
	if (mk_audio_play(play.st.stream, PLAY + play.sent, p, BYTES, last) != 0)
		return mk_fail("hda playback: buffer %u not accepted", play.sent);
	play.sent++;
	return 1;
}

static int
play_start(unsigned periods, unsigned frames, unsigned depth, unsigned first)
{
	play.st = format(MK_AUDIO_PLAYBACK, 48000, RING);
	play.sent = play.done = play.unplayed = 0;
	play.periods = periods;
	play.frames = frames;
	play.depth = depth;
	play.first = first;
	if (!stream_op(MK_AUDIO_OPEN, &play.st))
		return 0;
	while (play.sent < depth)
		if (!play_send())
			return 0;
	return stream_op(MK_AUDIO_START, &play.st) && fresh(&play.st);
}

static int
play_check(unsigned frames)
{
	if (ack.tag != PLAY + play.done || ack.status != MK_AUDIO_OK || ack.frames != frames ||
	    ack.discontinuity)
		return mk_fail("hda playback: buffer %u: tag %u, status %d, %u frames, gap %u",
			       play.done, ack.tag, ack.status, ack.frames, ack.discontinuity);
	play.done++;
	return 1;
}

static int
play_run(unsigned until)
{
	while (play.done < until)
		if (!next_buffer("playback") || !play_check(PERIOD) ||
		    (play.sent < play.periods && !play_send()))
			return 0;
	return 1;
}

static int
duplex(void)
{
	unsigned faults = mk_audio_faults(), periods = 40;

	/* The capture stream runs first: its interrupts must not make the driver
	 * look at a playback position from before the start. */
	if (!cap_open("duplex", 48000, RING, DUPLEX) || !cap_start() || !cap_run(3) ||
	    !play_start(periods, (periods - TAIL) * PERIOD - 5, DUPLEX, DUPLEX))
		return 0;
	while (play.done < periods) {
		if (!next_buffer("duplex"))
			return 0;
		if (ack.tag < PLAY ? !cap_check() || !cap_send() :
		    !play_check(PERIOD) || (play.sent < periods && !play_send()))
			return 0;
	}
	if (!stream_op(MK_AUDIO_POSITION, &play.st) || !stream_op(MK_AUDIO_POSITION, &cap.st))
		return 0;
	if (mk_audio_faults() != faults || play.st.xruns || cap.st.xruns ||
	    play.st.position < (mk_u64)periods * PERIOD ||
	    play.st.position >= (mk_u64)(periods + 2) * PERIOD || cap.done < periods + 1)
		return mk_fail("hda: duplex: playback at %lu, %u periods recorded, %u xruns",
			       play.st.position, cap.done, play.st.xruns + cap.st.xruns);
	if (!stream_op(MK_AUDIO_CLOSE, &play.st) || !cap_close())
		return 0;
	return mk_pass("hda duplex: %u periods played, %u recorded", play.done, cap.done);
}

/* Stop playback in the middle of a period, wait, and go on. The interrupted
 * buffer comes back with the number of frames played, and the others wait for
 * the next start. The number of the period, or -1. */
static int
pause_once(void)
{
	unsigned long at;
	unsigned paused;

	mk_udi_run(9);
	if (!stream_op(MK_AUDIO_STOP, &play.st))
		return -1;
	at = play.st.position;
	while (next_buffer("playback pause") && ack.frames == PERIOD)
		if (!play_check(PERIOD))
			return -1;
	paused = play.done;
	if (ack.frames < 100 || !play_check(ack.frames)) {
		mk_fail("hda: playback paused after %u frames", ack.frames);
		return -1;
	}
	if (at != (mk_u64)paused * PERIOD - play.unplayed + ack.frames) {
		mk_fail("hda: playback paused in period %u at %lu, %u frames in", paused, at,
			ack.frames);
		return -1;
	}
	play.unplayed += PERIOD - ack.frames;
	mk_udi_run(100);
	if (mk_audio_returned(&ack)) {
		mk_fail("hda: paused playback returned a buffer");
		return -1;
	}
	while (play.sent < play.periods && play.sent - play.done < play.depth)
		if (!play_send())
			return -1;
	if (!stream_op(MK_AUDIO_START, &play.st) || !stream_op(MK_AUDIO_POSITION, &play.st))
		return -1;
	if (play.st.position < at || play.st.position >= at + PERIOD) {
		mk_fail("hda: playback goes on at %lu, paused at %lu", play.st.position, at);
		return -1;
	}
	return (int)paused;
}

static int
playback_pause(void)
{
	unsigned periods = 32, faults = mk_audio_faults();
	int paused;

	if (!play_start(periods, (periods - TAIL) * PERIOD, DEPTH, 0) || !play_run(7) ||
	    (paused = pause_once()) < 0)
		return 0;
	mk_printf("hda: playback paused in period %d\n", paused);
	/* Once more with the last buffer already in the ring. The silence behind
	 * the end of the stream must still not count as an underrun. */
	if (!play_run(periods - 4) || pause_once() < 0 || !play_run(periods))
		return 0;
	mk_udi_run(100);
	if (!stream_op(MK_AUDIO_POSITION, &play.st))
		return 0;
	if (play.st.xruns || mk_audio_faults() != faults)
		return mk_fail("hda: %u underruns, %u events after the end of the playback",
			       play.st.xruns, mk_audio_faults() - faults);
	return stream_op(MK_AUDIO_DRAIN, &play.st) && stream_op(MK_AUDIO_CLOSE, &play.st) &&
	    mk_pass("hda playback pauses twice and goes on");
}

/* Unbind the driver under two running streams with every buffer queued. */
static int
unbind(void)
{
	unsigned terminated = 0;
	mk_u64 irqs;

	if (!cap_open("unbind", 48000, RING, DUPLEX) || !cap_start() || !cap_run(2) ||
	    !play_start(100, 0, DUPLEX, DUPLEX))
		return 0;
	if (!mk_unbind("udi_hda", MS))
		return mk_fail("hda: unbind takes too long");
	while (mk_audio_returned(&ack))
		if (ack.status == MK_AUDIO_TERMINATED && ack.frames == 0)
			terminated++;
		else if (ack.status == MK_AUDIO_OK)
			ack.tag < PLAY ? cap.done++ : play.done++;
		else
			return mk_fail("hda: unbind: tag %u, status %d", ack.tag, ack.status);
	if (cap.done + play.done + terminated != cap.sent + play.sent ||
	    terminated < 2 * DUPLEX - 2)
		return mk_fail("hda: unbind returned %u buffers", terminated);
	irqs = mk_irq_count(hda->irq);
	mk_udi_run(200);
	if (mk_bound("udi_hda") || mk_bound("audiomap") || mk_irq_count(hda->irq) != irqs)
		return mk_fail("hda: still active after the unbind");
	return mk_pass("hda unbind terminates %u buffers of 2 running streams", terminated);
}

/* The host connects while the guest boots. Waiting must take real time: with
 * QEMU's -icount sleep=off an idle guest sees the seconds fly by. */
static int
host_listens(void)
{
	mk_u64 until = mk_ticks + 60000;

	mk_printf("HOST: listeners\n");
	while (mk_ticks < until) {
		mk_udi_poll();
		if (mk_getc() == '\n')
			return 1;
	}
	return mk_fail("hda: the host is not listening");
}

/* The streams so far have given back all their memory. */
static int
no_leak(unsigned long heap)
{
	return mk_udi_heap_used() == heap ? mk_pass("hda streams leave no memory behind") :
	    mk_fail("hda: heap %lu before the streams, %lu after", heap, mk_udi_heap_used());
}

static void
test(void)
{
	unsigned long heap;

	mixer = mk_variant()[0] != 'n';		/* nomixer */
	hda = mk_pci_by_id(0x8086, mixer ? 0x293E : 0x2668, 0);
	if (hda == 0 || hda->irq >= 16) {
		mk_fail("hda: no controller, or no interrupt line");
		return;
	}
	if (!host_listens() || !function() || !controls() || !refusals())
		return;
	heap = mk_udi_heap_used();
	(void)(record("capture 48000 Hz", 48000, 43) && record("capture 44100 Hz", 44100, 40) &&
	       capture_pause() && overrun() && duplex() && playback_pause() &&
	       no_leak(heap) && unbind());
}

MK_GROUP = { .name = "hda-codecs", .test = test, .setup = mk_idle_poll };
