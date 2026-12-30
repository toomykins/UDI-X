/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's virtio-sound-pci through udi_viosnd. This boot plays computed
 * signals into a WAV file. wave_check.py computes them again and compares, so
 * keep the two in step. */
#include "common.h"

#define DEPTH		10U		/* buffers out per stream, at most */

static tap_t dev;

/* ---- signals ---------------------------------------------------------------- */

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

/* v / 32768 as an IEEE 754 single, without a floating point unit */
static mk_u32
float_bits(int v)
{
	mk_u32 m = (mk_u32)(v < 0 ? -v : v), e = 127 - 15 + 23;

	if (m == 0)
		return 0;
	while (!(m & 0x800000)) {
		m <<= 1;
		e--;
	}
	return (v < 0 ? 0x80000000U : 0) | e << 23 | (m & 0x7FFFFF);
}

/* Frames first..first + count - 1. Seed 0: triangle waves. */
static void
fill(mk_u8 *p, const pcm_t *s, unsigned seed, unsigned first, unsigned count)
{
	unsigned i, c;
	int v;

	for (i = first; i < first + count; i++)
		for (c = 0; c < s->channels; c++) {
			v = seed ? noise(seed, i, c) : triangle(i, c ? 63 : 100);
			switch (s->format) {
			case UDI_X_AUDIO_FMT_U8:
				*p++ = (mk_u8)((v >> 8) + 0x80);
				break;
			case UDI_X_AUDIO_FMT_S16:
				*p++ = (mk_u8)v;
				*p++ = (mk_u8)((unsigned)v >> 8);
				break;
			default:
				set32(p, s->format == UDI_X_AUDIO_FMT_F32 ? float_bits(v) :
				      (mk_u32)v << 16);
				p += 4;
				break;
			}
		}
}

/* ---- playing ------------------------------------------------------------------ */

/* Play a signal on an open stream: START with DEPTH buffers out, collect and
 * send, and DRAIN. The last buffer is marked as such and may be short. */
static int
feed(pcm_t *s, unsigned seed, unsigned frames)
{
	static mk_u8 data[DEPTH][4096];
	unsigned sent = 0, back = 0, tag = 0, n;

	while (back < frames) {
		while (sent < frames && tag - back / s->frames < DEPTH) {
			n = frames - sent < s->frames ? frames - sent : s->frames;
			fill(data[tag % DEPTH], s, seed, sent, n);
			sent += n;
			REQUIRE(snd_play(s->unit, s->stream, tag, data[tag % DEPTH],
					 (unsigned long)n * s->bytes / s->frames,
					 sent == frames ? UDI_X_AUDIO_DF_LAST : 0));
			tag++;
		}
		if (back == 0)
			REQUIRE(pcm_op(s, UDI_X_AUDIO_ST_START) == UDI_OK);
		n = frames - back < s->frames ? frames - back : s->frames;
		REQUIRE(returned(s, back / s->frames, UDI_OK, n, 0,
				 (back / s->frames + 1UL) * s->frames));
		back += n;
	}
	return pcm_op(s, UDI_X_AUDIO_ST_DRAIN) == UDI_OK;
}

/* A whole signal on a stream of its own, with the time it takes. */
static int
play(pcm_t s, unsigned seed, unsigned frames)
{
	mk_u64 irqs = mk_irq_count(dev.dev->irq), start;
	unsigned long heap = mk_udi_heap_used(), ms, want = frames * 1000UL / s.rate;

	REQUIRE(open_pcm(&s) == UDI_OK);
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_POSITION) == UDI_OK && s.position == 0);
	start = mk_ticks;
	REQUIRE(feed(&s, seed, frames));
	ms = mk_ticks - start;
	/* the first buffers go to QEMU's mixer faster than they are heard */
	mk_printf("virtio-sound: %lu ms for %lu ms\n", ms, want);
	REQUIRE(ms + 150 > want && ms < want + 400);
	REQUIRE(s.position == (frames + s.frames - 1UL) / s.frames * s.frames);
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_CLOSE) == UDI_OK);
	REQUIRE(mk_udi_heap_used() == heap);
	mk_printf("virtio-sound: %lu interrupts\n", mk_irq_count(dev.dev->irq) - irqs);
	return s.xruns == 0 && mk_irq_count(dev.dev->irq) - irqs > frames / s.frames / 4;
}

static pcm_t
pcm(unsigned endpoint, unsigned format, unsigned channels, unsigned rate, unsigned frames,
    unsigned periods)
{
	pcm_t s = { .endpoint = endpoint, .format = format, .channels = channels, .rate = rate,
		    .frames = frames, .periods = periods };

	return s;
}
#define S16_48(ep)	pcm(ep, UDI_X_AUDIO_FMT_S16, 2, HZ48, 1024, 8)

/* ---- checks --------------------------------------------------------------------- */

static int
binding(void)
{
	udi_x_audio_bind_cb_t b;

	memset(&b, 0, sizeof b);
	b.meta_version = 0x090;
	REQUIRE(call(0, SND_BIND, &b) == UDI_STAT_ATTR_MISMATCH);
	REQUIRE(b.meta_version == UDI_X_AUDIO_VERSION);
	REQUIRE(bind(0, &b) == UDI_OK);
	REQUIRE(b.meta_version == UDI_X_AUDIO_VERSION && b.max_req == 32 && b.n_ind == 4);
	REQUIRE(b.function_id == 0x1AF41059 && b.bus_type == UDI_X_AUDIO_BUS_UNKNOWN);
	REQUIRE(b.subsystem_id == ((mk_u32)dev.dev->sid << 16 | dev.dev->svid));
	REQUIRE(b.n_endpoints == 3 && b.n_terminals == 2 && b.n_controls == 0);
	return 1;
}

/* Of three streams QEMU makes two for output. */
static int
description(void)
{
	udi_x_audio_endpoint_cb_t e;
	udi_x_audio_terminal_cb_t t;
	udi_x_audio_control_cb_t c;
	unsigned i, in;

	for (i = 0; i < 3; i++) {
		in = i == 2;
		memset(&e, 0xEE, sizeof e);
		e.id = (udi_ubit16_t)i;
		REQUIRE(call(0, SND_ENDPOINT, &e) == UDI_OK);
		REQUIRE(e.id == i && e.direction == in);
		REQUIRE(e.formats == (1U << UDI_X_AUDIO_FMT_U8 | 1U << UDI_X_AUDIO_FMT_S16 |
				      1U << UDI_X_AUDIO_FMT_S32 | 1U << UDI_X_AUDIO_FMT_F32));
		REQUIRE(e.valid_bits_max == 32 && e.rates == 0xFFF);
		REQUIRE(e.channels_min == 1 && e.channels_max == 2);
		REQUIRE(e.chmap[0] == UDI_X_AUDIO_CH_FL && e.chmap[1] == UDI_X_AUDIO_CH_FR &&
			e.chmap[2] == UDI_X_AUDIO_CH_NONE);
		REQUIRE(e.terminals == 1U << in);
		REQUIRE(e.period_min == 1 && e.period_max == 512 && e.periods_max == 8);
	}
	e.id = 3;
	REQUIRE(call(0, SND_ENDPOINT, &e) == UDI_STAT_NOT_UNDERSTOOD);
	for (i = 0; i < 2; i++) {
		memset(&t, 0xEE, sizeof t);
		t.id = (udi_ubit16_t)i;
		REQUIRE(call(0, SND_TERMINAL, &t) == UDI_OK);
		REQUIRE(t.direction == i && t.usage == UDI_X_AUDIO_TT_UNDEFINED);
		REQUIRE(t.flags == (UDI_X_AUDIO_TF_FIXED | UDI_X_AUDIO_TF_PRESENT));
		REQUIRE(t.jack_control == UDI_X_AUDIO_NONE && t.endpoints == (i ? 4U : 3U));
	}
	t.id = 2;
	REQUIRE(call(0, SND_TERMINAL, &t) == UDI_STAT_NOT_UNDERSTOOD);
	memset(&c, 0, sizeof c);
	c.op = UDI_X_AUDIO_CTL_INFO;
	REQUIRE(call(0, SND_CONTROL, &c) == UDI_STAT_NOT_UNDERSTOOD);
	return 1;
}

static int
refusals(void)
{
	static const struct {
		unsigned status, endpoint, format, channels, rate, frames, periods, flags;
	} bad[] = {
		{ UDI_STAT_NOT_UNDERSTOOD, 3, UDI_X_AUDIO_FMT_S16, 2, HZ48, 1024, 8, 0 },
		{ UDI_STAT_NOT_SUPPORTED, 0, UDI_X_AUDIO_FMT_S24_3, 2, HZ48, 1024, 8, 0 },
		{ UDI_STAT_NOT_SUPPORTED, 0, 32 + UDI_X_AUDIO_FMT_S16, 2, HZ48, 1024, 8, 0 },
		{ UDI_STAT_NOT_SUPPORTED, 0, UDI_X_AUDIO_FMT_S16, 0, HZ48, 1024, 8, 0 },
		{ UDI_STAT_NOT_SUPPORTED, 0, UDI_X_AUDIO_FMT_S16, 3, HZ48, 1024, 8, 0 },
		{ UDI_STAT_NOT_SUPPORTED, 0, UDI_X_AUDIO_FMT_S16, 2, 64000, 1024, 8, 0 },
		{ UDI_STAT_NOT_SUPPORTED, 0, UDI_X_AUDIO_FMT_S16, 2, HZ48, 1024, 8,
		  UDI_X_AUDIO_SF_MAPPED_RING },
		{ UDI_STAT_NOT_UNDERSTOOD, 0, UDI_X_AUDIO_FMT_S16, 2, HZ48, 0, 8, 0 },
		{ UDI_STAT_NOT_UNDERSTOOD, 0, UDI_X_AUDIO_FMT_S16, 2, HZ48, 1025, 8, 0 },
		{ UDI_STAT_NOT_UNDERSTOOD, 0, UDI_X_AUDIO_FMT_S16, 2, HZ48, 0x40000400, 8, 0 },
		{ UDI_STAT_NOT_UNDERSTOOD, 0, UDI_X_AUDIO_FMT_S16, 2, HZ48, 1024, 1, 0 },
		{ UDI_STAT_NOT_UNDERSTOOD, 0, UDI_X_AUDIO_FMT_S16, 2, HZ48, 1024, 9, 0 }
	};
	static mk_u8 data[4096];
	udi_x_audio_stream_cb_t cb;
	pcm_t s, twice;
	unsigned i;

	for (i = 0; i < sizeof bad / sizeof bad[0]; i++) {
		s = pcm(bad[i].endpoint, bad[i].format, bad[i].channels, bad[i].rate, bad[i].frames,
			bad[i].periods);
		s.flags = bad[i].flags;
		if (open_pcm(&s) != bad[i].status) {
			mk_printf("virtio-sound: bad stream %u was not refused\n", i);
			return 0;
		}
	}
	s = twice = S16_48(0);
	s.stream = 0;
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_START) == UDI_STAT_NOT_UNDERSTOOD);	/* not open */
	REQUIRE(open_pcm(&s) == UDI_OK);
	REQUIRE(open_pcm(&twice) == UDI_STAT_RESOURCE_UNAVAIL);
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_STOP) == UDI_STAT_INVALID_STATE);
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_DRAIN) == UDI_OK);
	memset(&cb, 0, sizeof cb);
	cb.op = 200;
	REQUIRE(call(0, SND_STREAM, &cb) == UDI_STAT_NOT_SUPPORTED);
	/* half a period, a broken frame at the end, too much, and the wrong stream */
	REQUIRE(snd_play(0, 0, 1, data, 2048, 0) && snd_play(0, 0, 2, data, 2047, UDI_X_AUDIO_DF_LAST));
	REQUIRE(returned(&s, 1, UDI_STAT_NOT_UNDERSTOOD, 0, 0, 0));
	REQUIRE(returned(&s, 2, UDI_STAT_NOT_UNDERSTOOD, 0, 0, 0));
	REQUIRE(snd_record(0, 0, 3, data, 4096) && returned(&s, 3, UDI_STAT_NOT_UNDERSTOOD, 0, 0, 0));
	twice.stream = 1;
	REQUIRE(snd_play(0, 1, 4, data, 4096, 0) && returned(&twice, 4, UDI_STAT_NOT_UNDERSTOOD, 0, 0, 0));
	/* a waiting buffer, and a DRAIN that cannot end */
	REQUIRE(snd_play(0, 0, 5, data, 4096, 0));
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_DRAIN) == UDI_STAT_INVALID_STATE);
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_CLOSE) == UDI_OK);
	return returned(&s, 5, UDI_STAT_ABORTED, 0, 0, 0);
}

/* The second stream starts in the middle of the first. QEMU adds them. */
static int
mixing(void)
{
	static mk_u8 a[8][4096], b[4096 * 5];
	pcm_t one = S16_48(0), two = pcm(1, UDI_X_AUDIO_FMT_S16, 2, HZ48, 512, 4);
	unsigned i, sent = 0, backa = 0, backb = 0;
	mk_u64 until = mk_ticks + TIMEOUT;
	snd_ack_t k;

	REQUIRE(open_pcm(&one) == UDI_OK && open_pcm(&two) == UDI_OK);
	fill(b, &two, 12, 0, 8 * 512);
	for (i = 0; i < 8; i++) {
		fill(a[i], &one, 11, 1024 * i, 1024);
		REQUIRE(snd_play(0, 0, i, a[i], 4096, 0));
	}
	sent = 8;
	REQUIRE(pcm_op(&one, UDI_X_AUDIO_ST_START) == UDI_OK);
	while (backa < 24 || backb < 8) {
		REQUIRE(mk_ticks < until);
		if (!snd_returned(0, &k)) {
			step();
			continue;
		}
		REQUIRE(k.status == UDI_OK && k.flags == 0);
		if (k.stream == 1) {
			REQUIRE(k.tag == 100 + backb && k.position == 512UL * ++backb);
			continue;
		}
		REQUIRE(k.tag == backa && k.position == 1024UL * ++backa);
		if (sent < 24) {
			fill(a[sent % 8], &one, 11, 1024 * sent, 1024);
			REQUIRE(snd_play(0, 0, sent, a[sent % 8], 4096,
					 sent == 23 ? UDI_X_AUDIO_DF_LAST : 0));
			sent++;
		}
		if (backa == 5) {
			for (i = 0; i < 8; i++)
				REQUIRE(snd_play(0, 1, 100 + i, b + 2048 * i, 2048,
						 i == 7 ? UDI_X_AUDIO_DF_LAST : 0));
			REQUIRE(pcm_op(&two, UDI_X_AUDIO_ST_START) == UDI_OK);
			/* now: QEMU's mixer waits for a running stream without
			 * data, and the other one would stand still */
			send_op(&two, SND_STREAM2, UDI_X_AUDIO_ST_DRAIN);
		}
	}
	REQUIRE(answer_op(&two, SND_STREAM2) == UDI_OK && pcm_op(&one, UDI_X_AUDIO_ST_DRAIN) == UDI_OK);
	REQUIRE(pcm_op(&two, UDI_X_AUDIO_ST_CLOSE) == UDI_OK && pcm_op(&one, UDI_X_AUDIO_ST_CLOSE) == UDI_OK);
	return no_event(0);
}

/* Three periods, nothing for a while, and five more. */
static int
underrun(void)
{
	static mk_u8 data[8][4096];
	pcm_t s = S16_48(0);
	unsigned i, lost = 0;
	mk_u64 until;
	snd_event_t e;
	snd_ack_t a;

	REQUIRE(open_pcm(&s) == UDI_OK);
	for (i = 0; i < 8; i++)
		fill(data[i], &s, 7, 1024 * i, 1024);
	for (i = 0; i < 3; i++)
		REQUIRE(snd_play(0, 0, i, data[i], 4096, 0));
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_START) == UDI_OK);
	for (i = 0; i < 3; i++)
		REQUIRE(returned(&s, i, UDI_OK, 1024, 0, 1024 * (i + 1UL)));
	mk_udi_run(150);
	for (; i < 8; i++)
		REQUIRE(snd_play(0, 0, i, data[i], 4096, i == 7 ? UDI_X_AUDIO_DF_LAST : 0));
	until = mk_ticks + TIMEOUT;
	while (!snd_returned(0, &a)) {
		REQUIRE(mk_ticks < until);
		step();
	}
	REQUIRE(a.tag == 3 && a.status == UDI_OK && a.flags == UDI_X_AUDIO_DF_DISCONT);
	REQUIRE(a.position % 1024 == 0 && a.position > 4 * 1024);
	lost = (unsigned)(a.position / 1024 - 4);
	for (i = 4; i < 8; i++)
		REQUIRE(returned(&s, i, UDI_OK, 1024, 0, 1024 * (lost + i + 1UL)));
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_POSITION) == UDI_OK && s.xruns == lost);
	/* one event for each silent period, merged or not */
	for (i = 0; i < lost; i += (unsigned)e.value[0] / 1024) {
		REQUIRE(snd_event(0, &e));
		REQUIRE(e.event == UDI_X_AUDIO_EV_XRUN && e.id == 0 && e.value[0] % 1024 == 0);
	}
	mk_printf("virtio-sound: underrun of %u periods\n", lost);
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_DRAIN) == UDI_OK);
	return pcm_op(&s, UDI_X_AUDIO_ST_CLOSE) == UDI_OK && no_event(0);
}

/* STOP with buffers queued loses nothing, and the position goes on. */
static int
pause(void)
{
	static mk_u8 data[12][4096];
	pcm_t s = S16_48(0);
	unsigned long at;
	unsigned i;

	REQUIRE(open_pcm(&s) == UDI_OK);
	for (i = 0; i < 12; i++) {
		fill(data[i], &s, 13, 1024 * i, 1024);
		REQUIRE(snd_play(0, 0, i, data[i], 4096, i == 11 ? UDI_X_AUDIO_DF_LAST : 0));
	}
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_START) == UDI_OK);
	for (i = 0; i < 4; i++)
		REQUIRE(returned(&s, i, UDI_OK, 1024, 0, 1024 * (i + 1UL)));
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_STOP) == UDI_OK);
	mk_udi_run(20);
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_POSITION) == UDI_OK);
	at = s.position;
	mk_udi_run(200);
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_POSITION) == UDI_OK && s.position == at && at < 12 * 1024);
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_START) == UDI_OK);
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_START) == UDI_STAT_INVALID_STATE);
	/* a DRAIN waits, and a second one is refused */
	send_op(&s, SND_STREAM2, UDI_X_AUDIO_ST_DRAIN);
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_DRAIN) == UDI_STAT_INVALID_STATE);
	REQUIRE(idle(0, SND_STREAM2));
	for (; i < 12; i++)
		REQUIRE(returned(&s, i, UDI_OK, 1024, 0, 1024 * (i + 1UL)));
	REQUIRE(answer_op(&s, SND_STREAM2) == UDI_OK && s.position == 12 * 1024);
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_STOP) == UDI_STAT_INVALID_STATE);
	return pcm_op(&s, UDI_X_AUDIO_ST_CLOSE) == UDI_OK && no_event(0);
}

/* FLUSH gives back what was not played. The stream starts again at 0. */
static int
flush(void)
{
	static mk_u8 silence[4096];
	pcm_t s = S16_48(0);
	unsigned i, n;
	snd_ack_t a;

	REQUIRE(open_pcm(&s) == UDI_OK);
	for (i = 0; i < 16; i++)
		REQUIRE(snd_play(0, 0, i, silence, 4096, 0));
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_START) == UDI_OK);
	REQUIRE(returned(&s, 0, UDI_OK, 1024, 0, 1024));
	send_op(&s, SND_STREAM2, UDI_X_AUDIO_ST_DRAIN);
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_FLUSH) == UDI_OK && s.position == 0);
	REQUIRE(answer_op(&s, SND_STREAM2) == UDI_STAT_ABORTED);
	for (i = 1, n = 0; i < 16; i++) {
		REQUIRE(snd_returned(0, &a) && a.tag == i);
		REQUIRE(a.status == (n ? UDI_STAT_ABORTED : a.status));
		n += a.status == UDI_STAT_ABORTED;
	}
	REQUIRE(n >= 8);		/* the device cannot have played more */
	mk_printf("virtio-sound: FLUSH returned %u buffers\n", n);
	REQUIRE(feed(&s, 14, 9000));
	return pcm_op(&s, UDI_X_AUDIO_ST_CLOSE) == UDI_OK && no_event(0);
}

/* Without interrupts the driver's timer finds the finished periods. */
static int
polled(void)
{
	pcm_t s = S16_48(0);
	mk_u64 irqs;

	tap_intx(&dev, 0);
	irqs = mk_irq_count(dev.dev->irq);
	REQUIRE(open_pcm(&s) == UDI_OK && feed(&s, 9, 20001));
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_CLOSE) == UDI_OK);
	REQUIRE(mk_irq_count(dev.dev->irq) == irqs);
	tap_intx(&dev, 1);
	return 1;
}

/* The WAV backend has no input: a capture stream starts and stands still. */
static int
standstill(void)
{
	static mk_u8 data[4096];
	pcm_t s = S16_48(2);
	snd_event_t e;

	REQUIRE(open_pcm(&s) == UDI_OK);
	REQUIRE(snd_record(0, 2, 1, data, 4096) && pcm_op(&s, UDI_X_AUDIO_ST_START) == UDI_OK);
	REQUIRE(event(0, UDI_X_AUDIO_EV_STREAM_ERROR, 2, UDI_STAT_HW_PROBLEM, &e));
	REQUIRE(e.value[1] == UDI_X_AUDIO_SE_HW);
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_STOP) == UDI_STAT_INVALID_STATE);
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_CLOSE) == UDI_OK);
	return returned(&s, 1, UDI_STAT_ABORTED, 0, 0, 0);
}

/* The driver goes away while two streams run and a DRAIN waits. */
static int
unbinding(void)
{
	static mk_u8 silence[4096], into[4096];
	pcm_t out = S16_48(0), in = S16_48(2);
	unsigned i, n = 0;
	snd_ack_t a;

	REQUIRE(open_pcm(&out) == UDI_OK && open_pcm(&in) == UDI_OK);
	for (i = 0; i < 10; i++)
		REQUIRE(snd_play(0, 0, i, silence, 4096, 0));
	REQUIRE(snd_record(0, 2, 10, into, 4096) && snd_record(0, 2, 11, into, 4096));
	REQUIRE(pcm_op(&in, UDI_X_AUDIO_ST_START) == UDI_OK && pcm_op(&out, UDI_X_AUDIO_ST_START) == UDI_OK);
	send_op(&out, SND_STREAM2, UDI_X_AUDIO_ST_DRAIN);
	REQUIRE(returned(&out, 0, UDI_OK, 1024, 0, 1024) && idle(0, SND_STREAM2));
	REQUIRE(tap_status(&dev) == 0x0F);
	REQUIRE(mk_unbind("viosnd", 5000));
	REQUIRE(answer_op(&out, SND_STREAM2) == UDI_STAT_TERMINATED);
	for (i = 1; i < 12; i++) {
		REQUIRE(snd_returned(0, &a));
		n += a.status == UDI_STAT_TERMINATED;
		REQUIRE(a.status == UDI_STAT_TERMINATED || (a.stream == 0 && a.status == UDI_OK));
	}
	mk_printf("virtio-sound: unbind returned %u buffers\n", n);
	REQUIRE(n >= 4 && !snd_returned(0, &a));
	return tap_status(&dev) == 0 && mk_bound("viosnd") == 0;
}

void
play_tests(void)
{
	static const struct {
		unsigned seed, format, channels, rate, frames, period, periods;
		const char *name;
	} list[] = {
		{ 1, UDI_X_AUDIO_FMT_S16, 2, HZ48, 30001, 1024, 8, "S16" },
		{ 2, UDI_X_AUDIO_FMT_S16, 2, HZ48, 35001, 999, 7, "7 periods of 999 frames" },
		{ 3, UDI_X_AUDIO_FMT_S32, 2, HZ48, 20001, 512, 8, "S32" },
		{ 4, UDI_X_AUDIO_FMT_F32, 1, HZ48, 20001, 1024, 8, "F32 mono" },
		{ 5, UDI_X_AUDIO_FMT_U8, 2, HZ48, 20001, 2048, 4, "U8" },
		{ 0, UDI_X_AUDIO_FMT_S16, 2, 44100, 30000, 1024, 8, "S16 at 44100 Hz" },
		{ 0, UDI_X_AUDIO_FMT_S16, 2, 22050, 12000, 512, 8, "S16 at 22050 Hz" },
		{ 0, UDI_X_AUDIO_FMT_S16, 2, 8000, 5000, 256, 8, "S16 at 8000 Hz" }
	};
	unsigned i;

	CHECK(binding(), "bind: version, IDs, 3 endpoints, 2 terminals");
	CHECK(description(), "the streams as endpoints, terminals for want of jacks");
	CHECK(refusals(), "bad requests are refused");
	for (i = 0; i < sizeof list / sizeof list[0]; i++)
		CHECK(play(pcm(0, list[i].format, list[i].channels, list[i].rate, list[i].period,
			       list[i].periods), list[i].seed, list[i].frames), "play %s", list[i].name);
	CHECK(mixing(), "two streams at once");
	CHECK(underrun(), "an underrun is bridged and reported");
	CHECK(pause(), "STOP, START and DRAIN");
	CHECK(flush(), "FLUSH");
	CHECK(polled(), "play without interrupts");
	CHECK(play(S16_48(1), 10, 20001), "play on the second stream");
	CHECK(standstill(), "a stream that stands still is reported");
	CHECK(unbinding(), "unbind with both directions running");
}

static void
test(void)
{
	mk_udi_report();
	if (!tap(&dev, 0) || !snd_units()) {
		mk_fail("virtio-sound: no device or no client");
		return;
	}
	if (mk_variant()[0] == 'c')
		capture_tests();
	else if (mk_variant()[0] == 'f')
		fault_tests();
	else
		play_tests();
}

/* The shared audio client would take the audio functions. */
MK_GROUP = { .name = "virtio-sound", .test = test, .setup = mk_idle_poll, .skip = "audiomap" };
