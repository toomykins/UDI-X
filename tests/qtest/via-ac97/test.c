/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_via82xx on the AC'97 function of the VIA south bridges, which QEMU has
 * on three boards without a UDI guest kernel. The test plays computed signals
 * into a WAV file and compares the file with them, see wave.h. The registers
 * are read here as well, past the driver.
 */
#include <string.h>
#include <udi.h>
#define UDI_X_AUDIO_VERSION 0x091
#include <udi_x_audio.h>
#include "qtest.h"
#include "boards/amigaone.h"
#include "boards/fuloong2e.h"
#include "boards/pegasos2.h"
#include "mk_audio.h"
#include "wave.h"

#define DRIVER	"udi_via82xx"
#define PERIOD	1024u			/* frames */
#define PERIODS	8u			/* in the driver's ring */
#define DEPTH	10u			/* buffers in flight, at most MK_AUDIO_BUFFERS */
#define TIMEOUT	5000			/* ms, per request */
enum { MASTER, MASTER_MUTE, PCM, PCM_MUTE, CONTROLS };
#define UNITY	(12 * 256)		/* QEMU does not scale at +12 dB */

/* The functions of the south bridge, and registers of the audio one's BAR 0. */
#define AUDIO	5
#define MODEM	6
#define STATUS	0x00
#define  ACTIVE	0x80
#define  PAUSED	0x40
#define CONTROL	0x01
#define TYPE	0x02
#define CURRENT	0x04
#define CODEC	0x80
#define  BUSY	0x01000000u

/* What the main loop of the host does, for a time without UDI. */
int qt_run_isrs(void);
void qt_clock_step(uint64_t ns);

static uint8_t pcm[MK_AUDIO_BUFFERS][PERIOD * 4];
static const char *device;		/* as the host names the audio function */
static unsigned bridge;			/* bdf of function 0 */

/* ---- the hardware -------------------------------------------------------------- */

static uint64_t bar(void)
{
	const struct qt_window *io = &qt_case->board->pci->io;

	return io->cpu + (qt_pci_read(bridge | AUDIO, 0x10, 4) & ~3u) - io->bus;
}

static unsigned sgd(unsigned reg) { return (unsigned)qt_read(bar() + reg, reg == CURRENT ? 4 : 1, QT_LITTLE); }

static unsigned codec(unsigned reg)
{
	qt_write(bar() + CODEC, 4, QT_LITTLE, 0x02800000u | reg << 16);
	return (unsigned)qt_read(bar() + CODEC, 4, QT_LITTLE) & 0xffff;
}

/* ---- requests ------------------------------------------------------------------- */

/* The status of the request just queued. */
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

static struct mk_audio_stream format(unsigned rate)
{
	struct mk_audio_stream st = {
		.format = MK_AUDIO_S16, .channels = 2, .periods = PERIODS, .rate = rate, .period_frames = PERIOD
	};

	return st;
}

static void set(unsigned id, int left, int right)
{
	struct mk_audio_control c = { .value = { left, right } }, now = { .value = { 1, 1 } };

	if (finish(mk_audio_control(MK_AUDIO_SET, id, &c)) != MK_AUDIO_OK ||
	    finish(mk_audio_control(MK_AUDIO_GET, id, &now)) != MK_AUDIO_OK || now.value[0] != left ||
	    now.value[1] != right)
		qt_check(false, "control %u takes %d, %d: it is %d, %d", id, left, right, now.value[0], now.value[1]);
}

/* A buffer has come back in order, played in full and at its position. */
static bool good(const struct mk_audio_ack *a, unsigned tag, unsigned frames, unsigned long position)
{
	return (a->tag == tag && a->status == MK_AUDIO_OK && a->frames == frames && !a->discontinuity &&
		a->position == position) ||
	       qt_check(false, "buffer %u: tag %u, status %d, %u frames, gap %u, position %lu", tag, a->tag, a->status,
			a->frames, a->discontinuity, a->position);
}

static bool queue(const struct mk_audio_stream *st, unsigned tag, bool last)
{
	return !mk_audio_play(st->stream, tag, pcm[tag % MK_AUDIO_BUFFERS], st->period_frames * st->channels * 2, last) ||
	       qt_check(false, "buffer %u is taken", tag);
}

/* seed 0: triangle waves. Silence from frame `end' on. */
static void fill(uint8_t *p, unsigned seed, unsigned first, unsigned count, unsigned channels, unsigned end)
{
	unsigned i, c;
	int v;

	for (i = first; i < first + count; i++)
		for (c = 0; c < channels; c++) {
			v = i >= end ? 0 : seed ? wave_noise(seed, i, c) : wave_triangle(i, c ? 63 : 100);
			*p++ = (uint8_t)v;
			*p++ = (uint8_t)((unsigned)v >> 8);
		}
}

/* ---- what the driver offers --------------------------------------------------------- */

static void refused(const char *what, struct mk_audio_stream st, enum mk_audio_status want)
{
	enum mk_audio_status status = finish(mk_audio_stream(MK_AUDIO_OPEN, &st));

	qt_check(status == want, "%s is refused (%d)", what, status);
}

static bool function(void)
{
	static const struct { unsigned usage, values; int min, max, step; } want[CONTROLS] = {
		{ MK_AUDIO_VOLUME, 2, -31 * 384, 0, 384 }, { MK_AUDIO_MUTE, 1, 0, 1, 1 },
		{ MK_AUDIO_VOLUME, 2, -23 * 384, 8 * 384, 384 }, { MK_AUDIO_MUTE, 1, 0, 1, 1 },
	};
	unsigned endpoints = 0, controls = 0, i, n;
	struct mk_audio_endpoint e = { 0 };
	struct mk_audio_control c = { 0 };

	if (!qt_check(qt_bound(DRIVER) == 1 && mk_audio_ready(&endpoints, &controls) && endpoints == 1 &&
		      controls == CONTROLS, "the audio function is bound: %u endpoint, %u controls", endpoints, controls))
		return false;
	qt_check(finish(mk_audio_endpoint(0, &e)) == MK_AUDIO_OK && e.direction == MK_AUDIO_PLAYBACK &&
		 e.formats == 1u << MK_AUDIO_S16 && e.rates == 0x7f && e.channels_min == 1 && e.channels_max == 2 &&
		 e.period_min == 64 && e.period_max == PERIOD && e.periods_max == 16,
		 "the endpoint: rates 0x%x, %u to %u channels", e.rates, e.channels_min, e.channels_max);
	for (i = n = 0; i < CONTROLS; i++)
		n += finish(mk_audio_control(MK_AUDIO_INFO, i, &c)) == MK_AUDIO_OK && c.usage == want[i].usage &&
		     c.values == want[i].values && c.min == want[i].min && c.max == want[i].max && c.step == want[i].step;
	qt_check(n == CONTROLS, "%u controls are as expected", n);

	/* The modem next to it is a bare configuration space in QEMU. */
	for (i = n = 0; i < 6; i++)
		n += qt_pci_read(bridge | MODEM, 0x10 + 4 * i, 4) != 0;
	qt_check(qt_pci_read(bridge | MODEM, 0, 4) == 0x30681106 && !n, "the modem is there, has %u BARs and no driver", n);
	return true;
}

static void registers(void)
{
	struct mk_audio_control c = { 0 };

	qt_check(codec(0x02) == 0x8000 && codec(0x18) == 0x8808, "muted at 0 dB at first");
	set(MASTER, -384, -31 * 384);
	set(PCM, 8 * 384, -23 * 384);
	qt_check(codec(0x02) == 0x811f && codec(0x18) == 0x801f, "volumes: the codec has %04x and %04x", codec(0x02),
		 codec(0x18));
	set(MASTER_MUTE, 0, 0);
	qt_check(codec(0x02) == 0x011f && codec(0x18) == 0x801f, "mute: the codec has %04x and %04x", codec(0x02),
		 codec(0x18));
	c.value[0] = -200;
	c.value[1] = 99999;
	qt_check(finish(mk_audio_control(MK_AUDIO_SET, MASTER, &c)) == MK_AUDIO_OK && c.value[0] == -384 && !c.value[1] &&
		 codec(0x02) == 0x0100, "a volume is rounded and limited to %d, %d", c.value[0], c.value[1]);
	qt_check(finish(mk_audio_control(MK_AUDIO_GET, CONTROLS, &c)) == MK_AUDIO_INVALID, "there is no control 4");
}

static void refusals(void)
{
	struct mk_audio_stream st = format(48000), bad;
	struct mk_audio_ack a = { 0 };

	refused("12000 Hz", format(12000), MK_AUDIO_UNSUPPORTED);
	bad = st, bad.endpoint = 1;
	refused("endpoint 1", bad, MK_AUDIO_INVALID);
	bad = st, bad.channels = 3;
	refused("3 channels", bad, MK_AUDIO_UNSUPPORTED);
	bad = st, bad.format = MK_AUDIO_S32;
	refused("S32", bad, MK_AUDIO_UNSUPPORTED);
	bad = st, bad.period_frames = PERIOD + 1;
	refused("a long period", bad, MK_AUDIO_INVALID);
	bad = st, bad.periods = 17;
	refused("a ring of 17", bad, MK_AUDIO_INVALID);
	bad = st;
	qt_check(finish(mk_audio_stream(MK_AUDIO_START, &bad)) == MK_AUDIO_INVALID, "a closed stream does not start");
	if (!stream(MK_AUDIO_OPEN, &st))
		return;
	refused("the endpoint in use", format(48000), MK_AUDIO_UNAVAILABLE);
	mk_audio_play(st.stream, 99, pcm[0], sizeof pcm[0] / 2, 0);
	qt_check(QT_WAIT(mk_audio_returned(&a), TIMEOUT) && a.tag == 99 && a.status == MK_AUDIO_INVALID && !a.frames,
		 "a short buffer is refused");
	stream(MK_AUDIO_CLOSE, &st);
}

/* ---- playing --------------------------------------------------------------------------- */

/* QEMU drops what it still buffers when a stream stops. Each segment
 * therefore ends with several periods of silence. */
struct segment {
	const char *name;
	unsigned rate, channels, seed;
	unsigned frames, count;		/* signal; periods with the silence */
	unsigned period, periods;
	int mute, left, right;		/* master mute and left, PCM right volume */
};
static const struct segment
	loud = { "48000 Hz", 48000, 2, 1, 30001, 36, PERIOD, PERIODS, 0, 0, UNITY },
	muted = { "muted", 48000, 2, 2, 20001, 26, PERIOD, PERIODS, 1, 0, UNITY },
	quiet = { "attenuated", 48000, 2, 3, 20001, 26, PERIOD, PERIODS, 0, -12 * 384, -384 },
	mono = { "mono", 48000, 1, 4, 20001, 26, PERIOD, PERIODS, 0, 0, UNITY },
	cd = { "44100 Hz", 44100, 2, 0, 30000, 36, PERIOD, PERIODS, 0, 0, UNITY },
	half = { "22050 Hz", 22050, 2, 0, 12000, 18, PERIOD, 4, 0, 0, UNITY },
	slow = { "8000 Hz", 8000, 2, 0, 5000, 24, 256, 16, 0, 0, UNITY },
	odd = { "7 periods of 999 frames", 48000, 2, 8, 35001, 42, 999, 7, 0, 0, UNITY },
	two = { "a ring of 2", 48000, 2, 12, 20001, 26, PERIOD, 2, 0, 0, UNITY },
	polled = { "without interrupts", 48000, 2, 9, 20001, 26, PERIOD, PERIODS, 0, 0, UNITY },
	again = { "with interrupts again", 48000, 2, 10, 20001, 26, PERIOD, PERIODS, 0, 0, UNITY };

/* Keep DEPTH buffers queued, then drain. */
static bool play_through(const struct segment *s, struct mk_audio_stream *st)
{
	unsigned sent = 0, done = 0, frames;
	bool started = false, draining = false, last;
	enum mk_audio_status status = MK_AUDIO_FAILED;
	uint64_t until = 0;
	struct mk_audio_ack a;

	for (;;) {
		for (; sent < s->count && sent - done < DEPTH; sent++) {
			last = sent == s->count - 1;
			frames = last ? s->period / 2 : s->period;	/* the driver pads this */
			fill(pcm[sent % DEPTH], s->seed, sent * s->period, s->period, s->channels, s->frames);
			if (mk_audio_play(st->stream, sent, pcm[sent % DEPTH], frames * s->channels * 2, last))
				return qt_check(false, "%s: buffer %u is taken", s->name, sent);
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
			frames = done == s->count - 1 ? s->period / 2 : s->period;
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
	/* The channel goes on, silent, until the driver has stopped it. */
	return (status == MK_AUDIO_OK && done == s->count && !st->xruns && st->position >= s->count * s->period &&
		st->position <= (s->count + 2ul) * s->period) ||
	       qt_check(false, "%s: drain status %d, %u of %u buffers, %u xruns, position %lu", s->name, status, done,
			s->count, st->xruns, st->position);
}

static void play(const struct segment *s, bool interrupts)
{
	struct mk_audio_stream st = format(s->rate);
	unsigned long irqs = qt_interrupts(device), ms, want = s->count * s->period * 1000ul / s->rate;
	unsigned faults = mk_audio_faults();
	uint64_t start;
	bool ok;

	st.channels = s->channels;
	st.period_frames = s->period;
	st.periods = s->periods;
	if (!stream(MK_AUDIO_OPEN, &st))
		return;
	set(MASTER_MUTE, s->mute, 0);
	set(PCM_MUTE, 0, 0);
	set(MASTER, s->left, 0);
	set(PCM, UNITY, s->right);
	start = qt_now();
	ok = play_through(s, &st);
	ms = (unsigned long)((qt_now() - start) / 1000000);
	irqs = qt_interrupts(device) - irqs;
	stream(MK_AUDIO_CLOSE, &st);
	qt_check(ok && (interrupts ? irqs >= s->count && irqs <= s->count + 3 : !irqs) && ms >= want * 8 / 10 &&
		 ms <= want * 13 / 10 && mk_audio_faults() == faults,
		 "played %s: %u periods, %lu interrupts, %lu ms for %lu, %u error events", s->name, s->count, irqs, ms, want,
		 mk_audio_faults() - faults);
}

/* Three periods, nothing for a while, then five more and silence. */
static void underrun(void)
{
	struct mk_audio_stream st = format(48000);
	unsigned i, n, faults = mk_audio_faults(), xruns = 0;
	unsigned long at = 0, fourth = 0;
	struct mk_audio_ack a;

	if (!stream(MK_AUDIO_OPEN, &st))
		return;
	for (i = 0; i < MK_AUDIO_BUFFERS; i++) {
		if (i == 3) {
			if (!stream(MK_AUDIO_START, &st))
				return;
			qt_run(180000);
			if (!stream(MK_AUDIO_POSITION, &st))
				return;
			xruns = st.xruns;
			at = st.position / PERIOD;
			qt_check(xruns >= 5 && st.position >= (xruns + 3ul) * PERIOD &&
				 st.position <= (xruns + 4ul) * PERIOD && mk_audio_faults() > faults,
				 "underrun: %u periods too late at position %lu, %u events", xruns, st.position,
				 mk_audio_faults() - faults);
		}
		fill(pcm[i], 7, i * PERIOD, PERIOD, 2, 8 * PERIOD);
		if (!queue(&st, i, i == MK_AUDIO_BUFFERS - 1))
			return;
	}
	if (!stream(MK_AUDIO_DRAIN, &st))
		return;
	for (i = n = 0; mk_audio_returned(&a); i++) {
		n += a.tag == i && a.status == MK_AUDIO_OK && a.discontinuity == (i == 3) && a.position % PERIOD == 0 &&
		     (a.position == (i + 1ul) * PERIOD) == (i < 3);
		if (i == 3)
			fourth = a.position / PERIOD;
	}
	/* The card may have been about to begin its next period. */
	qt_check(fourth >= at + 3, "underrun: queued in period %lu, the 4th buffer leaves the next one out and ends with period %lu",
		 at, fourth);
	qt_check(i == MK_AUDIO_BUFFERS && n == i, "underrun: %u buffers played, %u as expected, the gap before the 4th", i,
		 n);
	stream(MK_AUDIO_CLOSE, &st);
}

/* UDI does not run for longer than the ring, only the interrupt handler does.
 * The channel has to wait when the driver has no control block left for the
 * next event. Nothing may be lost, repeated or counted twice. */
static void stall(void)
{
	struct mk_audio_stream st = format(48000);
	unsigned long before, irqs;
	unsigned i, n = 0, k;
	struct mk_audio_ack a;

	if (!stream(MK_AUDIO_OPEN, &st))
		return;
	for (i = 0; i < MK_AUDIO_BUFFERS; i++) {
		fill(pcm[i], 11, i * PERIOD, PERIOD, 2, 8 * PERIOD);
		if (!queue(&st, i, i == MK_AUDIO_BUFFERS - 1))
			return;
	}
	if (!stream(MK_AUDIO_START, &st))
		return;
	before = qt_interrupts(device);
	for (i = 0; i < 400; i++) {
		qt_clock_step(1000000);
		qt_run_isrs();
	}
	irqs = qt_interrupts(device) - before;
	k = sgd(STATUS);
	qt_check(irqs == 3 && (k & 0xc7) == PAUSED, "stall: after %lu interrupts the channel waits, status %02x", irqs, k);
	if (!stream(MK_AUDIO_DRAIN, &st))
		return;
	for (i = 0; mk_audio_returned(&a); i++)
		n += good(&a, i, PERIOD, (i + 1ul) * PERIOD);
	irqs = qt_interrupts(device) - before;
	/* One more, if the driver missed the period that ended without an event. */
	qt_check(i == MK_AUDIO_BUFFERS && n == i && !st.xruns && irqs == n,
		 "stall: all %u buffers are played, with %lu interrupts", n, irqs);
	stream(MK_AUDIO_CLOSE, &st);
}

/* STOP keeps what was not played, START goes on with it from position 0. */
static void stop_start(void)
{
	struct mk_audio_stream st = format(48000);
	unsigned i, before;
	struct mk_audio_ack a;
	unsigned long at;

	memset(pcm, 0, sizeof pcm);
	if (!stream(MK_AUDIO_OPEN, &st))
		return;
	for (i = 0; i < 10; i++)
		if (!queue(&st, i, i == 9))
			return;
	if (!stream(MK_AUDIO_START, &st))
		return;
	qt_run(75000);
	if (!stream(MK_AUDIO_POSITION, &st))
		return;
	at = st.position;
	if (!stream(MK_AUDIO_STOP, &st))
		return;
	qt_check(at >= 3 * PERIOD && st.position >= at && st.position <= 9 * PERIOD &&
		 !(sgd(STATUS) & ACTIVE) && !sgd(TYPE), "stopped at %lu, just after %lu", st.position, at);
	at = st.position;
	qt_run(100000);
	for (before = 0; mk_audio_returned(&a); before++)
		if (!good(&a, before, PERIOD, (before + 1ul) * PERIOD))
			return;
	qt_check(before == at / PERIOD, "%u buffers were played until then", before);
	qt_check(finish(mk_audio_stream(MK_AUDIO_STOP, &st)) == MK_AUDIO_FAILED, "a second stop is refused");
	if (!stream(MK_AUDIO_START, &st) || !stream(MK_AUDIO_DRAIN, &st))
		return;
	for (i = before; mk_audio_returned(&a); i++)
		if (!good(&a, i, PERIOD, (i - before + 1ul) * PERIOD))
			return;
	qt_check(i == 10 && !st.xruns, "started again, the other %u are played", i - before);
	stream(MK_AUDIO_CLOSE, &st);
}

/* Close a running stream. The file gets silence. */
static void close_running(void)
{
	struct mk_audio_stream st = format(48000);
	unsigned i, aborted = 0;
	struct mk_audio_ack a;

	memset(pcm, 0, sizeof pcm);
	if (!stream(MK_AUDIO_OPEN, &st))
		return;
	for (i = 0; i < PERIODS; i++)
		if (!queue(&st, i, false))
			return;
	if (!stream(MK_AUDIO_START, &st))
		return;
	QT_WAIT(mk_audio_returned(&a), TIMEOUT);
	good(&a, 0, PERIOD, PERIOD);
	if (!stream(MK_AUDIO_CLOSE, &st))
		return;
	for (i = 1; mk_audio_returned(&a); i++)
		aborted += a.tag == i && a.status == MK_AUDIO_ABORTED && !a.frames;
	qt_check(i == PERIODS && aborted && !(sgd(STATUS) & ACTIVE), "closed: %u of %u buffers come back as aborted",
		 aborted, i);
}

/* Unbind with a drain and buffers outstanding. */
static void unbind(void)
{
	struct mk_audio_stream st = format(48000);
	enum mk_audio_status status = MK_AUDIO_FAILED;
	struct mk_audio_ack a;
	unsigned i, active, n = 0;

	memset(pcm, 0, sizeof pcm);
	if (!stream(MK_AUDIO_OPEN, &st))
		return;
	for (i = 0; i < 6; i++)
		if (!queue(&st, i, false))
			return;
	if (!stream(MK_AUDIO_START, &st) || mk_audio_stream(MK_AUDIO_DRAIN, &st))
		return;
	qt_run(15000);
	active = sgd(STATUS) & ACTIVE;
	qt_unbind(DRIVER);
	qt_check(mk_audio_done(&status) && status == MK_AUDIO_TERMINATED, "the drain comes back as terminated (%d)",
		 status);
	for (i = 0; mk_audio_returned(&a); i++)
		n += a.status == MK_AUDIO_TERMINATED;
	qt_check(i == 6 && n >= 3 && active && !(sgd(STATUS) & ACTIVE) && !sgd(TYPE),
		 "unbound while it played, %u of %u buffers terminated", n, i);
}

/* ---- the file --------------------------------------------------------------------------------- */

static void check_noise(const struct segment *s, unsigned left, unsigned right)
{
	wave_silence();
	wave_check_noise(s->name, s->seed, 0, s->frames, left, right, s->channels == 1);
}

static void check_rate(const struct segment *s)
{
	wave_silence();
	wave_check_rate(s->rate, s->frames);
}

/* QEMU has 5 bits for each volume v, leaves 255 - 255 * v / 31 of 255, and
 * multiplies the two. */
static void check_quiet(void)
{
	check_noise(&quiet, 255 - 255 * 12 / 31, 255 - 255 * (qt_fault("wrong-volume") ? 10 : 9) / 31);
}

/* ---- cases ------------------------------------------------------------------------------------- */

static bool begin(const char *name, unsigned slot)
{
	device = name;
	bridge = slot << 3;
	return function();
}

static void all(void)
{
	unsigned gap, gaps;

	if (!begin("00:07.5", 7))
		return;
	registers();
	refusals();
	close_running();
	stop_start();
	play(&loud, true);
	play(&muted, true);
	play(&quiet, true);
	play(&mono, true);
	play(&cd, true);
	play(&half, true);
	play(&slow, true);
	underrun();
	play(&odd, true);
	play(&two, true);
	stall();
	qt_hold_interrupts(true);
	play(&polled, false);
	qt_hold_interrupts(false);
	play(&again, true);
	unbind();

	wave_load();
	check_noise(&loud, 255, 255);
	gap = wave_silence();
	qt_check(gap >= muted.frames, "WAV: muted, %u silent frames", gap);
	check_quiet();
	check_noise(&mono, 255, 255);
	check_rate(&cd);
	check_rate(&half);
	check_rate(&slow);
	wave_silence();
	gap = wave_check_gaps("underrun", 7, 8, PERIOD, &gaps);
	qt_check(gaps == 1 && gap >= PERIOD && gap % PERIOD == 0, "WAV: %u gap, %u frames", gaps, gap);
	check_noise(&odd, 255, 255);
	check_noise(&two, 255, 255);
	/* The WAV backend writes nothing while the channel waits. */
	wave_silence();
	wave_check_noise("stall", 11, 0, 8 * PERIOD, 255, 255, 0);
	check_noise(&polled, 255, 255);
	check_noise(&again, 255, 255);
	wave_check_end();
}

static void board(const char *name, unsigned slot)
{
	unsigned gap;

	if (!begin(name, slot))
		return;
	registers();
	close_running();
	play(&loud, true);
	play(&muted, true);
	play(&quiet, true);
	play(&mono, true);
	play(&cd, true);
	unbind();
	wave_load();
	check_noise(&loud, 255, 255);
	gap = wave_silence();
	qt_check(gap >= muted.frames, "WAV: muted, %u silent frames", gap);
	check_quiet();
	check_noise(&mono, 255, 255);
	check_rate(&cd);
	wave_check_end();
}
static void pegasos(void) { board("00:0c.5", 12); }
static void fuloong(void) { board("00:05.5", 5); }

/* A running stream fails: the buffers come back, with an event. */
static void fails(const char *how)
{
	unsigned i, bad = 0, faults = mk_audio_faults();
	struct mk_audio_ack a;
	uint64_t start = qt_now();

	QT_WAIT(mk_audio_faults() > faults, 10000);
	for (i = 0; mk_audio_returned(&a); i++)
		bad += a.status == MK_AUDIO_HARDWARE;
	qt_check(mk_audio_faults() == faults + 1 && bad && !(sgd(STATUS) & ACTIVE),
		 "%s: %u buffers returned with an error after %u ms", how, bad, (unsigned)((qt_now() - start) / 1000000));
}

static bool running(struct mk_audio_stream *st)
{
	unsigned i;

	*st = format(48000);
	memset(pcm, 0, sizeof pcm);
	if (!stream(MK_AUDIO_OPEN, st))
		return false;
	for (i = 0; i < MK_AUDIO_BUFFERS; i++)
		if (!queue(st, i, false))
			return false;
	return stream(MK_AUDIO_START, st);
}

static void errors(void)
{
	struct mk_audio_control c = { 0 };
	struct mk_audio_stream st;
	enum mk_audio_status status;
	struct mk_audio_ack a;
	unsigned n;

	if (!begin("00:07.5", 7))
		return;
	/* The channel is stopped behind the driver's back. */
	if (!running(&st))
		return;
	qt_run(30000);
	qt_write(bar() + CONTROL, 1, QT_LITTLE, 0x40);
	fails("a dead channel");
	/* The same stream starts again, and then seems to be elsewhere. */
	for (n = 0; n < MK_AUDIO_BUFFERS; n++)
		queue(&st, n, false);
	stream(MK_AUDIO_START, &st);
	qt_inject(device, 0, CURRENT, 0x100, 1000000);
	fails("an impossible position");
	qt_inject(device, 0, 0x60, 0, 1);
	stream(MK_AUDIO_CLOSE, &st);

	qt_inject(device, 0, CODEC, BUSY, 1000000);
	status = finish(mk_audio_control(MK_AUDIO_GET, MASTER, &c));
	qt_check(status == MK_AUDIO_HARDWARE, "a busy codec: the control fails (%d)", status);
	st = format(48000);
	status = finish(mk_audio_stream(MK_AUDIO_OPEN, &st));
	qt_check(status == MK_AUDIO_HARDWARE, "a busy codec: the stream does not open (%d)", status);
	qt_inject(device, 0, CODEC, 0, 250);		/* not valid until the third request */
	c.value[0] = 1;
	status = finish(mk_audio_control(MK_AUDIO_GET, MASTER, &c));
	qt_check(status == MK_AUDIO_OK && !c.value[0] && !qt_injections_left(),
		 "a codec that answers late: the control works (%d)", status);
	if (running(&st)) {
		QT_WAIT(mk_audio_returned(&a), TIMEOUT);
		good(&a, 0, PERIOD, PERIOD);
	}
	/* Its status says that it runs on. */
	n = mk_audio_faults();
	qt_inject(device, 0, STATUS, ACTIVE, 1000000);
	status = finish(mk_audio_stream(MK_AUDIO_STOP, &st));
	qt_check(status == MK_AUDIO_HARDWARE && !sgd(TYPE) && mk_audio_faults() == n + 1,
		 "a channel that does not halt: the stop fails (%d), its interrupts are off", status);
	for (n = 0; mk_audio_returned(&a); n++)
		qt_check(a.tag == n + 1 && a.status == MK_AUDIO_HARDWARE && !a.frames, "buffer %u comes back (%d)", a.tag,
			 a.status);
	qt_check(n == MK_AUDIO_BUFFERS - 1, "%u buffers come back", n);
	status = finish(mk_audio_stream(MK_AUDIO_START, &st));
	qt_check(status == MK_AUDIO_HARDWARE, "it does not start again (%d)", status);
	/* Until it has halted, its memory is not free. The host checks that it is later. */
	qt_inject(device, 0, 0x60, 0, 1);
	stream(MK_AUDIO_CLOSE, &st);
	qt_unbind(DRIVER);

	/* Failures while it is being bound. Nothing may be left of it. */
	qt_inject(device, 0, STATUS, ACTIVE, 1000000);
	qt_rescan();
	qt_check(QT_WAIT(qt_bound(DRIVER), 5000) == 0, "a channel that does not stop: not bound");
	qt_inject(device, 255, 0x40, 0, 1000000);
	qt_rescan();
	qt_check(QT_WAIT(qt_bound(DRIVER), 5000) == 0, "a link without a codec: not bound");
	qt_inject(device, 0, CODEC, BUSY, 1000000);
	qt_rescan();
	qt_check(QT_WAIT(qt_bound(DRIVER), 5000) == 0, "a codec that is always busy: not bound");
	qt_inject(device, 255, 0x40, 0, 5);	/* the codec takes 50 ms */
	qt_rescan();
	qt_check(QT_WAIT(qt_bound(DRIVER) == 1, 5000), "a codec that is ready later: bound");
}

/* The driver sees another codec, without variable rates and with 63 volume
 * steps: two of its answers are changed. It reads the codec register twice for
 * a write and three times for a read, the last time for the data. */
static void other_codec(void)
{
	struct mk_audio_control c = { 0 };
	struct mk_audio_endpoint e = { 0 };
	struct mk_audio_stream st;
	struct mk_audio_ack a;

	if (!begin("00:07.5", 7))
		return;
	qt_unbind(DRIVER);
	qt_inject(device, 0, CODEC, 0x02000a04, 1);	/* after a reset and three reads */
	qt_inject_skip(2 + 3 * 3 + 2);
	qt_inject_also(device, 0, CODEC, 0x0200a020, 1);	/* the master volume, set and read */
	qt_inject_skip(2 + 2);
	qt_rescan();
	if (!qt_check(QT_WAIT(qt_bound(DRIVER) == 1, 5000) && !qt_injections_left(), "another codec: bound"))
		return;
	qt_check(finish(mk_audio_endpoint(0, &e)) == MK_AUDIO_OK && e.rates == 0x40, "it has one rate, 0x%x", e.rates);
	qt_check(finish(mk_audio_control(MK_AUDIO_INFO, MASTER, &c)) == MK_AUDIO_OK && c.min == -63 * 384 && !c.max,
		 "its volume goes down to %d", c.min);
	c.value[0] = -20 * 384;
	c.value[1] = -45 * 384;		/* QEMU's codec makes 31 of 32 steps and more */
	qt_check(finish(mk_audio_control(MK_AUDIO_SET, MASTER, &c)) == MK_AUDIO_OK && codec(0x02) == 0x941f &&
		 c.value[1] == -31 * 384, "the volume is set: %04x", codec(0x02));
	refused("44100 Hz", format(44100), MK_AUDIO_UNSUPPORTED);
	if (running(&st)) {
		QT_WAIT(mk_audio_returned(&a), TIMEOUT);
		good(&a, 0, PERIOD, PERIOD);
		qt_check(codec(0x2c) == 48000, "it plays at %u Hz", codec(0x2c));
	}
	stream(MK_AUDIO_CLOSE, &st);
}

/* The bus refuses the interrupt. The host looks for what is left behind. */
static void no_interrupt(void)
{
	bridge = 7 << 3;
	qt_check(qt_bound(DRIVER) == 0 && !(sgd(STATUS) & ACTIVE) && !sgd(TYPE), "without an interrupt: not bound");
}
static int no_line(unsigned slot, unsigned pin) { (void)slot, (void)pin; return -1; }
static const struct qt_pci_host no_line_pci = AMIGAONE_PCI(no_line);
static const struct qt_board amigaone_no_line = AMIGAONE(no_line_pci);

#define PLAYS(b, r)	{ .name = #b, .board = &b, .run = r, .args = QT_LIST("-audio", WAVE_AUDIO) }

const struct qt_case qt_cases[] = {
	PLAYS(amigaone, all),
	PLAYS(pegasos2, pegasos),
	PLAYS(fuloong2e, fuloong),
	{ .name = "errors", .board = &amigaone, .run = errors, .args = QT_LIST("-audio", "none") },
	{ .name = "other-codec", .board = &amigaone, .run = other_codec, .args = QT_LIST("-audio", "none") },
	{ .name = "no-interrupt", .board = &amigaone_no_line, .run = no_interrupt, .args = QT_LIST("-audio", "none") },
	{0}
};
