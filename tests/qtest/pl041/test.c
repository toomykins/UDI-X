/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_aaci against the PL041 and LM4549 of five Arm boards. The test plays
 * computed signals and compares each frame that comes out: of QEMU's WAV
 * file, or in the case "link" of the model in link.c.
 */
#include <string.h>
#include "qtest.h"
#include "mk_audio.h"
#include "link.h"
#include "wav.h"

#define DRIVER	"udi_aaci"
#define PERIOD	1024u			/* frames */
#define BUFFERS	MK_AUDIO_BUFFERS
#define TIMEOUT	5000			/* ms, per request */
enum { MASTER, MASTER_MUTE, PCM, PCM_MUTE, CONTROLS };

/* Registers. */
#define TXCR	0x004
#define SR	0x008
#define ISR	0x00c
#define IE	0x010
#define SL1TX	0x054
#define SL2RX	0x058
#define SLFR	0x068
#define MAINCR	0x078
#define PERIPHID1 0xfe4

/* What the main loop of the host does, for a time without UDI. */
int qt_run_isrs(void);
void qt_clock_step(uint64_t ns);

static uint8_t pcm[BUFFERS][4096 * 4];

/* ---- the hardware ------------------------------------------------------------ */

static uint64_t base(void) { return qt_case->devices[0]->regs[0].base; }
static unsigned reg(unsigned offset) { return (unsigned)qt_read(base() + offset, 4, QT_LITTLE); }
static bool on_link(void) { return qt_case->devices[0]->regs[0].extra != NULL; }

/* The codec's registers, which QEMU's device answers at once. */
static unsigned codec(unsigned number)
{
	qt_write(base() + SL1TX, 4, QT_LITTLE, 0x80000 | number << 12);
	return reg(SL2RX) >> 4;
}

/* ---- requests ----------------------------------------------------------------- */

static enum mk_audio_status finish(int queued)
{
	enum mk_audio_status status = MK_AUDIO_FAILED;

	if (queued)
		qt_fatal("the client did not take a request");
	if (!QT_WAIT(mk_audio_done(&status), TIMEOUT))
		qt_fatal("a request was not answered");
	return status;
}

static bool stream(enum mk_audio_stream_op op, struct mk_audio_stream *st)
{
	static const char *const name[] = { "open", "start", "stop", "drain", "flush", "position", "close" };
	enum mk_audio_status status = finish(mk_audio_stream(op, st));

	return status == MK_AUDIO_OK || qt_check(false, "%s: status %d", name[op], status);
}

static struct mk_audio_stream format(unsigned rate, unsigned period)
{
	return (struct mk_audio_stream){
		.format = MK_AUDIO_S16, .channels = 2, .periods = 8, .rate = rate, .period_frames = period
	};
}

/* Buffer tag of a signal: noise, silence for seed 0, or triangles. */
#define TRIANGLE 0xffffu
static bool queue(const struct mk_audio_stream *st, unsigned tag, unsigned seed, unsigned frames, bool last)
{
	unsigned i, c, first = tag * st->period_frames;
	uint8_t *p = pcm[tag % BUFFERS];
	int v;

	for (i = 0; i < frames; i++)
		for (c = 0; c < 2; c++) {
			v = !seed ? 0 : seed == TRIANGLE ? wav_triangle(first + i, c) : wav_noise(seed, first + i, c);
			*p++ = (uint8_t)v;
			*p++ = (uint8_t)((unsigned)v >> 8);
		}
	return !mk_audio_play(st->stream, tag, pcm[tag % BUFFERS], frames * 4, last) ||
	       qt_check(false, "buffer %u is taken", tag);
}

/* The next buffer has come back, played in full and at its position. */
static bool good(const struct mk_audio_ack *a, unsigned tag, unsigned frames, unsigned long position)
{
	return (a->tag == tag && a->status == MK_AUDIO_OK && a->frames == frames && !a->discontinuity &&
		a->position == position) ||
	       qt_check(false, "buffer %u: tag %u, status %d, %u frames, gap %u, position %lu", tag, a->tag, a->status,
			a->frames, a->discontinuity, a->position);
}

/* ---- what the driver offers ------------------------------------------------------ */

static bool function(void)
{
	static const struct { unsigned usage, values; int min, max; } want[CONTROLS] = {
		{ MK_AUDIO_VOLUME, 2, -63 * 384, 0 }, { MK_AUDIO_MUTE, 1, 0, 1 },
		{ MK_AUDIO_VOLUME, 2, -23 * 384, 8 * 384 }, { MK_AUDIO_MUTE, 1, 0, 1 },
	};
	unsigned endpoints = 0, controls = 0, i, n;
	struct mk_audio_endpoint e = { 0 };
	struct mk_audio_control c = { 0 };

	if (!qt_check(qt_bound(DRIVER) == 1 && mk_audio_ready(&endpoints, &controls) && endpoints == 1 &&
		      controls == CONTROLS, "the audio function is bound: %u endpoint, %u controls", endpoints, controls))
		return false;
	qt_check(finish(mk_audio_endpoint(0, &e)) == MK_AUDIO_OK && e.direction == MK_AUDIO_PLAYBACK &&
		 e.formats == 1u << MK_AUDIO_S16 && e.rates == 0x7f && e.channels_min == 2 && e.channels_max == 2 &&
		 e.period_min == 64 && e.period_max == 4096 && e.periods_max == 32, "the endpoint: rates 0x%x", e.rates);
	for (i = n = 0; i < CONTROLS; i++)
		n += finish(mk_audio_control(MK_AUDIO_INFO, i, &c)) == MK_AUDIO_OK && c.usage == want[i].usage &&
		     c.values == want[i].values && c.min == want[i].min && c.max == want[i].max;
	qt_check(n == CONTROLS, "%u controls are as expected", n);
	return true;
}

static void set(unsigned id, int left, int right)
{
	struct mk_audio_control c = { .value = { left, right } };

	if (finish(mk_audio_control(MK_AUDIO_SET, id, &c)) != MK_AUDIO_OK || c.value[0] != left || c.value[1] != right)
		qt_check(false, "control %u takes %d, %d: it is %d, %d", id, left, right, c.value[0], c.value[1]);
}

static void registers(void)
{
	struct mk_audio_control c = { 0 };

	qt_check(codec(0x02) == 0x8000 && codec(0x18) == 0x8808 && codec(0x2a) == 1 && codec(0x2c) == 48000,
		 "the codec is muted at 0 dB, with variable rates, at 48000 Hz");
	set(MASTER, -384, -63 * 384);
	set(PCM, 8 * 384, -23 * 384);
	qt_check(codec(0x02) == 0x813f && codec(0x18) == 0x801f, "volumes: the codec has %04x and %04x", codec(0x02),
		 codec(0x18));
	set(MASTER_MUTE, 0, 0);
	set(PCM_MUTE, 0, 0);
	qt_check(codec(0x02) == 0x013f && codec(0x18) == 0x001f, "unmuted: the codec has %04x and %04x", codec(0x02),
		 codec(0x18));
	/* Behind the driver's back: GET asks the codec. */
	qt_write(base() + 0x5c, 4, QT_LITTLE, 0x8203u << 4);
	qt_write(base() + SL1TX, 4, QT_LITTLE, 0x02 << 12);
	qt_check(finish(mk_audio_control(MK_AUDIO_GET, MASTER, &c)) == MK_AUDIO_OK && c.value[0] == -2 * 384 &&
		 c.value[1] == -3 * 384, "the volume read back is %d, %d", c.value[0], c.value[1]);
	qt_check(finish(mk_audio_control(MK_AUDIO_GET, CONTROLS, &c)) == MK_AUDIO_INVALID, "there is no control 4");
}

static void refused(const char *what, struct mk_audio_stream st, enum mk_audio_status want)
{
	enum mk_audio_status status = finish(mk_audio_stream(MK_AUDIO_OPEN, &st));

	qt_check(status == want, "%s is refused (%d)", what, status);
}

static void refusals(void)
{
	struct mk_audio_stream st = format(48000, PERIOD), bad;
	struct mk_audio_ack a = { 0 };

	refused("12000 Hz", format(12000, PERIOD), MK_AUDIO_UNSUPPORTED);
	bad = st, bad.endpoint = 1;
	refused("endpoint 1", bad, MK_AUDIO_INVALID);
	bad = st, bad.channels = 1;
	refused("mono", bad, MK_AUDIO_UNSUPPORTED);
	bad = st, bad.format = MK_AUDIO_S32;
	refused("S32", bad, MK_AUDIO_UNSUPPORTED);
	refused("a period of 63", format(48000, 63), MK_AUDIO_INVALID);
	refused("a period of 4097", format(48000, 4097), MK_AUDIO_INVALID);
	bad = st, bad.periods = 33;
	refused("a ring of 33", bad, MK_AUDIO_INVALID);
	bad = st;
	qt_check(finish(mk_audio_stream(MK_AUDIO_START, &bad)) == MK_AUDIO_INVALID, "a closed stream does not start");
	if (!stream(MK_AUDIO_OPEN, &st))
		return;
	refused("the endpoint in use", format(48000, PERIOD), MK_AUDIO_UNAVAILABLE);
	mk_audio_play(st.stream, 99, pcm[0], PERIOD * 2, 0);
	qt_check(QT_WAIT(mk_audio_returned(&a), TIMEOUT) && a.tag == 99 && a.status == MK_AUDIO_INVALID && !a.frames,
		 "a short buffer is refused");
	stream(MK_AUDIO_CLOSE, &st);
}

/* ---- playing --------------------------------------------------------------------------- */

struct signal {
	const char *name;
	unsigned rate, seed, period, count;	/* count: buffers */
	unsigned short_by;			/* frames that the last one lacks */
	unsigned depth;				/* buffers in flight, 0: all */
};
static const struct signal
	loud = { "48000 Hz", 48000, 1, PERIOD, 40, 100, 0 },
	cd = { "44100 Hz", 44100, TRIANGLE, PERIOD, 30, 0, 0 },
	slow = { "8000 Hz", 8000, TRIANGLE, 256, 20, 0, 0 },
	middle = { "22050 Hz", 22050, TRIANGLE, 999, 14, 0, 0 },
	tiny = { "periods of 64", 48000, 2, 64, 200, 63, 0 },
	large = { "periods of 4096", 48000, 3, 4096, 6, 4096, 2 },
	brief = { "brief", 48000, 9, 100, 1, 0, 0 },
	polled = { "no interrupts", 48000, 4, PERIOD, 20, 0, 0 },
	again = { "interrupts again", 48000, 5, PERIOD, 20, 0, 0 };

static unsigned length(const struct signal *s) { return s->count * s->period - s->short_by; }

static bool play_through(const struct signal *s, struct mk_audio_stream *st)
{
	unsigned sent = 0, done = 0, frames, depth = s->depth ? s->depth : BUFFERS;
	bool started = false, draining = false, last;
	enum mk_audio_status status = MK_AUDIO_FAILED;
	struct mk_audio_ack a;
	uint64_t until = 0;

	for (;;) {
		for (; sent < s->count && sent - done < depth; sent++) {
			last = sent == s->count - 1;
			if (!queue(st, sent, s->seed, s->period - (last ? s->short_by : 0), last))
				return false;
		}
		if (!started) {
			if (!stream(MK_AUDIO_START, st))
				return false;
			started = true;
			until = qt_now() + s->count * s->period * 1000000000ull / s->rate + TIMEOUT * 1000000ull;
		}
		if (sent == s->count && !draining) {
			if (mk_audio_stream(MK_AUDIO_DRAIN, st))
				return qt_check(false, "%s: drain is taken", s->name);
			draining = true;
		}
		while (mk_audio_returned(&a)) {
			frames = s->period - (done == s->count - 1 ? s->short_by : 0);
			if (!good(&a, done, frames, (done + 1ul) * s->period))
				return false;
			done++;
		}
		if (draining && mk_audio_done(&status))
			break;
		if (qt_now() >= until)
			return qt_check(false, "%s: %u of %u buffers in time", s->name, done, s->count);
		if (!qt_poll())
			qt_idle(until);
	}
	while (mk_audio_returned(&a))
		if (!good(&a, done++, s->period - s->short_by, (unsigned long)s->count * s->period))
			return false;
	return (status == MK_AUDIO_OK && done == s->count && !st->xruns && st->position == s->count * s->period) ||
	       qt_check(false, "%s: drain status %d, %u of %u buffers, %u xruns, position %lu", s->name, status, done,
			s->count, st->xruns, st->position);
}

static void play(const struct signal *s, bool interrupts)
{
	struct mk_audio_stream st = format(s->rate, s->period);
	unsigned long irqs = qt_interrupts("aaci"), ms, want = s->count * s->period * 1000ul / s->rate;
	unsigned faults = mk_audio_faults();
	uint64_t start;
	bool ok;

	if (!stream(MK_AUDIO_OPEN, &st))
		return;
	start = qt_now();
	ok = play_through(s, &st);
	ms = (unsigned long)((qt_now() - start) / 1000000);
	irqs = qt_interrupts("aaci") - irqs;
	stream(MK_AUDIO_CLOSE, &st);
	/* QEMU's codec and mixer hold up to about 100 ms, less the silence. */
	qt_check(ok && mk_audio_faults() == faults && ms <= want + 200 && ms + 150 >= want &&
		 (interrupts ? (want < 100 || irqs >= ms / 25) && irqs <= ms * 2 + 10 : !irqs) && !(reg(IE) | (reg(TXCR) & 1)),
		 "played %s: %u buffers, %lu interrupts, %lu ms for %lu", s->name, s->count, irqs, ms, want);
}

static void sound_of(const struct signal *s)
{
	wav_silence();
	if (s->seed == TRIANGLE)
		wav_converted(s->rate, length(s));
	else
		wav_noisy(s->name, s->seed, 0, length(s));
}

/* Three periods, nothing for a while, then five more. Returns the silence. */
#define LATE	7
static unsigned underrun(void)
{
	struct mk_audio_stream st = format(48000, PERIOD);
	unsigned i, n = 0, faults = mk_audio_faults(), xruns = 0;
	struct mk_audio_ack a;

	if (!stream(MK_AUDIO_OPEN, &st))
		return 0;
	for (i = 0; i < 8; i++) {
		if (i == 3) {
			if (!stream(MK_AUDIO_START, &st))
				return 0;
			/* 64 ms of sound: late, but not too late */
			qt_run(30000);
			stream(MK_AUDIO_POSITION, &st);
			qt_check(!st.xruns, "a late client: still in time after 30 ms, %u xruns", st.xruns);
			qt_run(200000);
			stream(MK_AUDIO_POSITION, &st);
			xruns = st.xruns;
			qt_check(xruns >= 6 && xruns <= 12 && st.position >= (xruns + 2ul) * PERIOD &&
				 st.position <= (xruns + 3ul) * PERIOD && mk_audio_faults() > faults,
				 "a late client: %u periods of silence, position %lu, %u events", xruns, st.position,
				 mk_audio_faults() - faults);
		}
		if (!queue(&st, i, LATE, PERIOD, i == 7))
			return 0;
	}
	if (!stream(MK_AUDIO_DRAIN, &st))
		return 0;
	for (i = 0; mk_audio_returned(&a); i++)
		n += a.tag == i && a.status == MK_AUDIO_OK && a.discontinuity == (i == 3) &&
		     a.position == (i + 1ul + (i < 3 ? 0 : st.xruns)) * PERIOD;
	qt_check(n == 8 && i == 8, "a late client: %u of %u buffers played, a gap before the fourth", n, i);
	xruns = st.xruns;
	stream(MK_AUDIO_CLOSE, &st);
	return xruns * PERIOD;
}

static void sound_underrun(unsigned gap)
{
	unsigned silent;

	wav_silence();
	wav_noisy("before the gap", LATE, 0, 3 * PERIOD);
	silent = wav_silence();
	qt_check(silent >= gap && silent <= gap + (on_link() ? 60 : 0), "sound: a gap of %u frames for %u", silent, gap);
	wav_noisy("after the gap", LATE, 3 * PERIOD, 5 * PERIOD);
}

/* STOP keeps what was not played, START goes on with it from position 0.
 * Returns the buffers played before. */
#define STOPPED	8
static unsigned stop_start(void)
{
	struct mk_audio_stream st = format(48000, PERIOD);
	unsigned i, before;
	struct mk_audio_ack a;
	unsigned long at;

	if (!stream(MK_AUDIO_OPEN, &st))
		return 0;
	for (i = 0; i < 10; i++)
		if (!queue(&st, i, STOPPED, PERIOD, i == 9))
			return 0;
	if (!stream(MK_AUDIO_START, &st))
		return 0;
	qt_run(75000);
	stream(MK_AUDIO_POSITION, &st);
	at = st.position;
	if (!stream(MK_AUDIO_STOP, &st))
		return 0;
	qt_check(at >= 3 * PERIOD && st.position >= at && st.position < 9 * PERIOD && !(reg(TXCR) & 1) && !reg(IE),
		 "stopped at %lu, just after %lu", st.position, at);
	at = st.position;
	qt_run(100000);
	for (before = 0; mk_audio_returned(&a); before++)
		if (!good(&a, before, PERIOD, (before + 1ul) * PERIOD))
			return 0;
	qt_check(before == at / PERIOD, "%u buffers were played until then", before);
	qt_check(finish(mk_audio_stream(MK_AUDIO_STOP, &st)) == MK_AUDIO_FAILED, "a second stop is refused");
	if (!stream(MK_AUDIO_START, &st))
		return 0;
	qt_check(finish(mk_audio_stream(MK_AUDIO_START, &st)) == MK_AUDIO_FAILED, "a second start is refused");
	if (!stream(MK_AUDIO_DRAIN, &st))
		return 0;
	for (i = before; mk_audio_returned(&a); i++)
		if (!good(&a, i, PERIOD, (i - before + 1ul) * PERIOD))
			return 0;
	qt_check(i == 10 && !st.xruns && st.position == (10 - before) * PERIOD, "started again, the other %u are played",
		 i - before);
	stream(MK_AUDIO_CLOSE, &st);
	return before;
}

static void sound_stopped(unsigned before)
{
	unsigned n;

	wav_silence();
	n = wav_match(STOPPED, 0, 10 * PERIOD);
	qt_check(n >= before * PERIOD && n < 10 * PERIOD, "sound: stopped after %u frames", n);
	wav_silence();
	wav_noisy("started again", STOPPED, before * PERIOD, (10 - before) * PERIOD);
}

/* The client only waits for its buffers, the last of which ends the sound. */
static void no_drain(void)
{
	struct mk_audio_stream st = format(48000, 300);
	struct mk_audio_ack a;
	unsigned i, n = 0, faults = mk_audio_faults();

	if (!stream(MK_AUDIO_OPEN, &st))
		return;
	for (i = 0; i < 3; i++)
		queue(&st, i, 6, 300, i == 2);
	stream(MK_AUDIO_START, &st);
	for (i = 0; i < 3 && QT_WAIT(mk_audio_returned(&a), 500); i++)
		n += good(&a, i, 300, (i + 1) * 300);
	qt_run(3000000);
	stream(MK_AUDIO_POSITION, &st);
	qt_check(n == 3 && !st.xruns && mk_audio_faults() == faults && st.position == 900,
		 "the end without a drain: %u buffers, %u xruns, position %lu", n, st.xruns, st.position);
	stream(MK_AUDIO_STOP, &st);
	stream(MK_AUDIO_CLOSE, &st);
}

/* Close and flush a running stream. Its rest is silent. */
static void abort_running(void)
{
	struct mk_audio_stream st = format(48000, 4096);
	enum mk_audio_stream_op op[2] = { MK_AUDIO_FLUSH, MK_AUDIO_CLOSE };
	unsigned i, k, aborted;
	struct mk_audio_ack a;

	if (!stream(MK_AUDIO_OPEN, &st))
		return;
	for (k = 0; k < 2; k++) {
		for (i = 0; i < 5; i++)
			queue(&st, i, 0, 4096, false);
		stream(MK_AUDIO_START, &st);
		QT_WAIT(mk_audio_returned(&a), TIMEOUT);
		good(&a, 0, 4096, 4096);
		stream(op[k], &st);
		for (i = 1, aborted = 0; mk_audio_returned(&a); i++)
			aborted += a.tag == i && a.status == MK_AUDIO_ABORTED && !a.frames;
		qt_check(i == 5 && aborted >= 2 && !(reg(TXCR) & 1) && !reg(IE), "%s: %u of 5 buffers come back as aborted",
			 k ? "closed" : "flushed", aborted);
	}
}

/* Unbind with a drain and buffers outstanding. */
static void unbind(void)
{
	struct mk_audio_stream st = format(48000, 4096);
	enum mk_audio_status status = MK_AUDIO_FAILED;
	struct mk_audio_ack a;
	unsigned i, active, n = 0;

	if (!stream(MK_AUDIO_OPEN, &st))
		return;
	for (i = 0; i < 6; i++)
		queue(&st, i, 0, 4096, false);
	if (!stream(MK_AUDIO_START, &st) || mk_audio_stream(MK_AUDIO_DRAIN, &st))
		return;
	qt_run(20000);
	active = reg(TXCR) & 1;
	qt_unbind(DRIVER);
	qt_check(mk_audio_done(&status) && status == MK_AUDIO_TERMINATED, "the drain comes back as terminated (%d)",
		 status);
	for (i = 0; mk_audio_returned(&a); i++)
		n += a.status == MK_AUDIO_TERMINATED;
	qt_check(i == 6 && n >= 4 && active && !(reg(TXCR) & 1) && !(reg(MAINCR) & 1) && !reg(IE),
		 "unbound while it played, %u of %u buffers terminated", n, i);
}

/* ---- cases ---------------------------------------------------------------------------------- */

static void full(void)
{
	unsigned gap, before;

	if (!function())
		return;
	registers();
	refusals();
	abort_running();
	play(&loud, true);
	play(&cd, true);
	play(&middle, true);
	play(&slow, true);
	play(&tiny, true);
	play(&large, true);
	play(&brief, true);
	no_drain();
	gap = underrun();
	before = stop_start();
	qt_hold_interrupts(true);
	play(&polled, false);
	qt_hold_interrupts(false);
	play(&again, true);
	unbind();

	wav_load();
	sound_of(&loud);
	sound_of(&cd);
	sound_of(&middle);
	sound_of(&slow);
	sound_of(&tiny);
	sound_of(&large);
	sound_of(&brief);
	wav_silence();
	wav_noisy("the end without a drain", 6, 0, 900);
	sound_underrun(gap);
	sound_stopped(before);
	sound_of(&polled);
	sound_of(&again);
	wav_end();
}

static void other(void)
{
	if (!function())
		return;
	play(&loud, true);
	/* Bound again at once, while the codec still has frames. */
	unbind();
	qt_rescan();
	if (!function())
		return;
	set(MASTER_MUTE, 0, 0);
	play(&cd, true);
	play(&again, true);
	unbind();
	wav_load();
	sound_of(&loud);
	sound_of(&cd);
	sound_of(&again);
	wav_end();
}

/* The driver is late: only the interrupt handler runs for 30 ms, or nothing. */
static void hold_up(bool isrs)
{
	unsigned i;

	for (i = 0; i < 300; i++) {
		qt_clock_step(100000);
		if (isrs)
			qt_run_isrs();
	}
}

#define STALLED	10
static void stall(void)
{
	struct mk_audio_stream st = format(48000, PERIOD);
	unsigned i, n = 0, gaps = 0;
	struct mk_audio_ack a;

	if (!stream(MK_AUDIO_OPEN, &st))
		return;
	for (i = 0; i < 10; i++)
		queue(&st, i, STALLED, PERIOD, i == 9);
	stream(MK_AUDIO_START, &st);
	qt_run(50000);
	hold_up(true);
	stream(MK_AUDIO_DRAIN, &st);
	for (i = 0; mk_audio_returned(&a); i++) {
		n += a.tag == i && a.status == MK_AUDIO_OK && a.position == (i + 1ul) * PERIOD;
		gaps += a.discontinuity;
	}
	qt_check(i == 10 && n == 10 && gaps == 1 && st.xruns == 1, "a late driver: %u buffers played, %u gap, %u xrun", n,
		 gaps, st.xruns);
	stream(MK_AUDIO_CLOSE, &st);
}

/* It is late when it has no more data, and the client sends some before the
 * interrupt gets through. The gap must not go unnoticed. */
#define DRY	11
static void run_dry(void)
{
	struct mk_audio_stream st = format(48000, PERIOD);
	unsigned i, n = 0, silent;
	struct mk_audio_ack a;

	if (!stream(MK_AUDIO_OPEN, &st))
		return;
	for (i = 0; i < 3; i++)
		queue(&st, i, DRY, PERIOD, false);
	stream(MK_AUDIO_START, &st);
	/* 64 ms of sound, of which the FIFO holds 1.3 */
	qt_run(63300);
	hold_up(false);
	for (; i < 8; i++)
		queue(&st, i, DRY, PERIOD, i == 7);
	stream(MK_AUDIO_DRAIN, &st);
	/* It may add silence of its own, in whole periods. */
	silent = (unsigned)st.position - 8 * PERIOD;
	for (i = 0; mk_audio_returned(&a); i++)
		n += a.tag == i && a.status == MK_AUDIO_OK && a.discontinuity == (i == 3) &&
		     a.position == (i + 1ul) * PERIOD + (i < 3 ? 0 : silent);
	qt_check(i == 8 && n == 8 && st.xruns >= 1 && silent <= PERIOD && silent % PERIOD == 0,
		 "a late driver without data: %u of %u buffers, a gap before the fourth, %u xruns", n, i, st.xruns);
	stream(MK_AUDIO_CLOSE, &st);
}

/* The FIFO always claims to be empty. The driver must not write without end. */
static void bottomless(void)
{
	struct mk_audio_stream st = format(48000, PERIOD);
	struct mk_audio_ack a;
	unsigned i;

	if (!function() || !stream(MK_AUDIO_OPEN, &st))
		return;
	for (i = 0; i < 8; i++)
		queue(&st, i, 0, PERIOD, false);
	qt_inject("aaci", 0, SR, 0x0a, 100000000);
	stream(MK_AUDIO_START, &st);
	qt_run(100000);
	stream(MK_AUDIO_POSITION, &st);
	/* 2048 frames at each tick, the shortest being 3 ms */
	qt_check(st.position >= 4800 && st.position < 70000, "a FIFO that is always empty: at frame %lu after 100 ms",
		 st.position);
	stream(MK_AUDIO_CLOSE, &st);
	qt_inject("aaci", 0, 0x100, 0, 0);
	while (mk_audio_returned(&a))
		;
}

static void link_case(void)
{
	unsigned gap, before, mistakes, count, n;
	const int16_t *sound;
	const char *what;

	if (!function())
		return;
	link_sound(&count);
	abort_running();
	play(&loud, true);
	play(&tiny, true);
	play(&large, true);
	play(&brief, true);
	no_drain();
	gap = underrun();
	before = stop_start();
	stall();
	run_dry();
	unbind();
	mistakes = link_mistakes(&what);
	qt_check(!mistakes, "the driver kept to the manual: %u mistakes, first: %s", mistakes, what);

	sound = link_sound(&count);
	wav_set(sound, count);
	sound_of(&loud);
	sound_of(&tiny);
	sound_of(&large);
	sound_of(&brief);
	wav_silence();
	wav_noisy("the end without a drain", 6, 0, 900);
	sound_underrun(gap);
	sound_stopped(before);
	wav_silence();
	n = wav_match(STALLED, 0, 10 * PERIOD);
	gap = wav_silence();
	qt_check(n > 2 * PERIOD && gap > 28 * 48 && gap < 31 * 48, "sound: a late driver: %u silent frames after %u", gap, n);
	wav_noisy("after the late driver", STALLED, n, 10 * PERIOD - n);
	wav_silence();
	wav_noisy("a late driver without data", DRY, 0, 3 * PERIOD);
	gap = wav_silence();
	qt_check(gap > 28 * 48 && gap < 31 * 48 + PERIOD, "sound: then %u silent frames", gap);
	wav_noisy("more data", DRY, 3 * PERIOD, 5 * PERIOD);
	wav_end();
}

/* A running stream fails: the buffers come back, with an event. */
static void fails(const char *how, struct mk_audio_stream *st, unsigned offset, uint32_t value, unsigned least,
		  unsigned most)
{
	unsigned i, bad = 0, faults = mk_audio_faults(), ms;
	struct mk_audio_ack a;
	uint64_t start;

	for (i = 0; i < 8; i++)
		queue(st, i, 0, PERIOD, false);
	if (!stream(MK_AUDIO_START, st))
		return;
	qt_run(20000);
	start = qt_now();
	qt_inject("aaci", 0, offset, value, 1000000);
	QT_WAIT(mk_audio_faults() > faults, 10000);
	ms = (unsigned)((qt_now() - start) / 1000000);
	qt_run(1000);
	for (i = 0; mk_audio_returned(&a); i++)
		bad += a.status == MK_AUDIO_HARDWARE;
	qt_inject("aaci", 0, 0x100, 0, 0);
	qt_check(mk_audio_faults() == faults + 1 && i == 8 && bad && ms >= least && ms <= most && !(reg(TXCR) & 1),
		 "%s: %u buffers returned with an error after %u ms", how, bad, ms);
}

static void unusable(const char *why, unsigned skip, unsigned offset, uint32_t value, unsigned count)
{
	qt_inject("aaci", 0, offset, value, count);
	qt_inject_skip(skip);
	qt_rescan();
	qt_check(QT_WAIT(qt_bound(DRIVER), 3000) == 0, "%s: not bound", why);
	qt_inject("aaci", 0, 0x100, 0, 0);
}

static void errors(void)
{
	struct mk_audio_stream st = format(48000, PERIOD);
	struct mk_audio_control c = { 0 };
	enum mk_audio_status status;
	struct mk_audio_ack a;

	if (!function())
		return;
	/* The codec. */
	qt_inject("aaci", 0, SLFR, 0x2, 1000000);
	status = finish(mk_audio_control(MK_AUDIO_SET, MASTER, &c));
	qt_check(status == MK_AUDIO_HARDWARE, "a slot that is never sent: the control fails (%d)", status);
	qt_inject("aaci", 0, SLFR, 0, 1000000);
	status = finish(mk_audio_stream(MK_AUDIO_OPEN, &st));
	qt_check(status == MK_AUDIO_HARDWARE, "a codec that does not answer: the stream does not open (%d)", status);
	qt_inject("aaci", 0, SLFR, 0, 8);
	qt_inject_also("aaci", 0, 0x50, 0x7c << 12, 2);		/* the answer to something else */
	status = finish(mk_audio_control(MK_AUDIO_GET, MASTER_MUTE, &c));
	qt_check(status == MK_AUDIO_OK && c.value[0] == 1 && !qt_injections_left(), "a late answer after another (%d)",
		 status);

	/* The FIFO. */
	if (!stream(MK_AUDIO_OPEN, &st))
		return;
	qt_hold_interrupts(true);	/* the real FIFO goes on */
	fails("a FIFO that stands still", &st, SR, 0x80, 1900, 2200);
	qt_hold_interrupts(false);
	fails("an impossible status", &st, SR, 0xffffffff, 0, 30);

	/* Another device on the line: the interrupt is not this one's at first. */
	qt_check(!qt_unclaimed(), "no interrupt was refused so far");
	qt_inject("aaci", 0, ISR, 0, 1);
	queue(&st, 0, 0, PERIOD, true);
	stream(MK_AUDIO_START, &st);
	stream(MK_AUDIO_DRAIN, &st);
	qt_check(QT_WAIT(mk_audio_returned(&a), 1000) && good(&a, 0, PERIOD, PERIOD) && qt_unclaimed() == 1,
		 "an interrupt without a cause here is refused, and sound goes on");
	stream(MK_AUDIO_CLOSE, &st);

	/* Failures while it is being bound. Nothing may be left of it. */
	qt_unbind(DRIVER);
	unusable("another part", 0, PERIPHID1, 0x11, 1);
	unusable("a codec that is always busy", 0, SLFR, 0xa, 1000000);
	unusable("no codec", 0, SL2RX, 0, 1000000);
	unusable("a FIFO that is never full", 0, SR, 0, 1000000);
	unusable("a FIFO of 6 samples", 7, SR, 0x20, 1);
	/* The reset, then the first two reads of the power register. */
	qt_inject("aaci", 0, SLFR, 0, 40);
	qt_rescan();
	qt_check(QT_WAIT(qt_bound(DRIVER) == 1, 3000), "a codec that answers later: bound");

	/* QEMU's codec, but it is full when the driver looks, and at the next look the
	 * last frames of the test filled it again. Each look reads SR before it
	 * starts, 513 times to find a FIFO of 512 full, and at the end. */
	qt_unbind(DRIVER);
	qt_inject("aaci", 0, SR, 0x08, 1);
	qt_inject_skip(514);
	qt_inject_also("aaci", 0, SR, 0x08, 1);
	qt_inject_skip(514);
	qt_rescan();
	if (qt_check(QT_WAIT(qt_bound(DRIVER) == 1, 3000) && !qt_injections_left(), "a codec that is full twice: bound"))
		play(&again, true);
}

/* The bus refuses the interrupt, after the driver has set up the codec for variable
 * rates. Nothing may be left, see the end of the log. */
static void no_line(void)
{
	qt_check(QT_WAIT(qt_bound(DRIVER), 3000) == 0 && !(reg(MAINCR) & 1) && codec(0x2a) == 1,
		 "no interrupt: set up, but not bound, and switched off");
}

/* ---- boards ------------------------------------------------------------------------------------- */

#define DEVICE(tag, address) \
static const struct qt_device tag = { \
	.name = "aaci", .compatible = { "arm,pl041", "arm,primecell" }, \
	.regs = { { .base = address, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(0) } }
DEVICE(motherboard, 0x10004000);
DEVICE(rs1, 0x1c040000);
DEVICE(cp, 0x1d000000);
static const struct qt_device no_irq = {
	.name = "aaci", .compatible = { "arm,pl041", "arm,primecell" },
	.regs = { { .base = 0x10004000, .size = 0x1000, .widths = 4 } }
};
static const struct qt_device slow_link = {
	.name = "aaci", .compatible = { "arm,pl041", "arm,primecell" },
	.regs = { { .base = 0x10004000, .size = 0x1000, .widths = 4, .extra = link_access } },
	.irqs = { QT_ASSERTED(link_interrupt) },
};

/* The PL041 has no path of its own in QEMU's object tree. */
#define BOARD(tag, qemu_name, number) \
static const struct qt_board tag = { \
	.name = qemu_name, .qemu = "arm", .machine = qemu_name ",audiodev=wav", \
	.intercept = { .path = "/machine/unattached/device[" number "]", .output = "sysbus-irq" } }
BOARD(versatilepb, "versatilepb", "25");
BOARD(vexpress_a9, "vexpress-a9", "6");
BOARD(vexpress_a15, "vexpress-a15", "3");
BOARD(integratorcp, "integratorcp", "13");
BOARD(realview_eb, "realview-eb", "3");

#define WAV	"-audiodev", WAV_AUDIO
#define NONE	"-audiodev", "none,id=wav"
#define DEEP(n)	"-global", "pl041.nc_fifo_depth=" #n
#define CASE(title, on, device, function, ...) \
	{ .name = title, .board = &on, .devices = QT_DEVICES(&device), .run = function, .args = QT_LIST(__VA_ARGS__) }

const struct qt_case qt_cases[] = {
	CASE("versatilepb", versatilepb, motherboard, full, WAV),
	CASE("vexpress-a9", vexpress_a9, motherboard, full, WAV),
	CASE("integratorcp", integratorcp, cp, full, WAV),
	CASE("vexpress-a15", vexpress_a15, rs1, other, WAV),
	CASE("realview-eb", realview_eb, motherboard, other, WAV),
	/* The other depths of the FIFO. */
	CASE("depth-32", integratorcp, cp, other, WAV, DEEP(32)),
	CASE("depth-1024", integratorcp, cp, other, WAV, DEEP(1024)),
	CASE("errors", versatilepb, motherboard, errors, NONE),
	CASE("no-interrupt", versatilepb, no_irq, no_line, NONE),
	{ .name = "link", .board = &versatilepb, .devices = QT_DEVICES(&slow_link), .run = link_case,
	  .args = QT_LIST(NONE), .max_step_us = 250 },
	CASE("always-empty", versatilepb, slow_link, bottomless, NONE),
	{0}
};
