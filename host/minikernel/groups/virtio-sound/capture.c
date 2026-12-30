/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Recording from QEMU's null backend, which delivers silence at the right
 * pace. Silence alone proves little. The driver's pages are therefore filled
 * with other bytes while the device has them, so that only the device can have
 * made them silent, and signals are put into some of them afterwards. */
#include "common.h"
#include "../../../../drivers/udi_viosnd/viosnd_hw.h"

#define MARK	0x55
#define GUARD	0xAA

static tap_t dev;
static ring_t rx;
static mk_u8 into[SND_BUFFERS][4096 + 16];

static int
record(pcm_t *s, unsigned tag)
{
	memset(into[tag % SND_BUFFERS], GUARD, sizeof into[0]);
	return snd_record(s->unit, s->stream, tag, into[tag % SND_BUFFERS], 4096);
}

/* Fill the pages of the entries that the device still has. */
static void
mark(unsigned from)
{
	unsigned len;

	for (; (mk_u16)(AVAIL_IDX(&rx) - from) != 0 && (mk_u16)(AVAIL_IDX(&rx) - from) < 64; from++) {
		mk_uptr page = (mk_uptr)tap_part(&rx, tap_head(&rx, from), 1, &len);

		memset((void *)page, MARK, 4096);
	}
}

/* Record `count' periods with all pages marked. Everything in the period must
 * be `silence', and what lies behind it in the page and the buffer untouched. */
static int
recording(pcm_t s, unsigned silence, unsigned count)
{
	unsigned i, len, seen;
	mk_u64 irqs = mk_irq_count(dev.dev->irq), start;
	unsigned long ms, want;
	mk_uptr page[64];

	REQUIRE(open_pcm(&s) == UDI_OK);
	for (i = 0; i < 12; i++)
		REQUIRE(record(&s, i));
	seen = AVAIL_IDX(&rx);
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_START) == UDI_OK);
	start = mk_ticks;
	mark(seen);
	for (i = 0; i < count; i++) {
		page[i % 64] = (mk_uptr)tap_part(&rx, tap_head(&rx, seen + i), 1, &len);
		REQUIRE(len == s.bytes);
		REQUIRE(returned(&s, i, UDI_OK, s.frames, 0, (i + 1UL) * s.frames));
		REQUIRE(filled(into[i % SND_BUFFERS], silence, s.bytes));
		REQUIRE(filled(into[i % SND_BUFFERS] + s.bytes, GUARD, sizeof into[0] - s.bytes));
		if (i < s.periods)
			REQUIRE(filled((mk_u8 *)page[i] + s.bytes, MARK, 4096 - s.bytes));
		if (i + 12 < count)
			REQUIRE(record(&s, i + 12));
	}
	ms = mk_ticks - start;
	want = count * s.frames * 1000UL / s.rate;
	mk_printf("virtio-sound: %u periods in %lu ms, %lu ms of sound, %lu interrupts\n", count, ms, want,
		  mk_irq_count(dev.dev->irq) - irqs);
	REQUIRE(ms + 50 > want && ms < want + 100);
	REQUIRE(mk_irq_count(dev.dev->irq) - irqs >= count / 2);
	return pcm_op(&s, UDI_X_AUDIO_ST_CLOSE) == UDI_OK;
}

/* Signals put into the driver's pages after the device is done with them, while
 * the driver does not know yet, arrive at the client byte for byte. */
static int
injected(void)
{
	pcm_t s = { .endpoint = 1, .format = UDI_X_AUDIO_FMT_S16, .channels = 2, .rate = HZ48,
		    .frames = 1024, .periods = 4 };
	unsigned i, k, seen, bad = 0;
	mk_u8 *page;

	REQUIRE(open_pcm(&s) == UDI_OK);
	for (i = 0; i < 4; i++)
		REQUIRE(record(&s, i));
	seen = AVAIL_IDX(&rx);
	REQUIRE(start_unseen(&dev, &s));
	for (i = 0; i < 3; i++) {
		REQUIRE(tap_used(&rx, seen + i));
		page = (mk_u8 *)(mk_uptr)tap_part(&rx, tap_head(&rx, seen + i), 1, 0);
		REQUIRE(filled(page, 0, 4096));
		for (k = 0; k < 4096; k++)
			page[k] = mk_pattern(70 + i, k);
	}
	tap_intx(&dev, 1);
	REQUIRE(answer_op(&s, SND_STREAM) == UDI_OK);
	for (i = 0; i < 3; i++) {
		REQUIRE(returned(&s, i, UDI_OK, 1024, 0, 1024 * (i + 1UL)));
		for (k = 0; k < 4096; k++)
			bad += into[i][k] != mk_pattern(70 + i, k);
	}
	REQUIRE(bad == 0 && returned(&s, 3, UDI_OK, 1024, 0, 4096) && filled(into[3], 0, 4096));
	return pcm_op(&s, UDI_X_AUDIO_ST_CLOSE) == UDI_OK;
}

/* Nobody reads for a while: the oldest periods are dropped and counted. */
static int
overrun(void)
{
	pcm_t s = { .endpoint = 1, .format = UDI_X_AUDIO_FMT_S16, .channels = 2, .rate = HZ48,
		    .frames = 512, .periods = 4 };
	unsigned i, lost = 0;
	mk_u64 until = mk_ticks + TIMEOUT;
	snd_event_t e;
	snd_ack_t a;

	REQUIRE(open_pcm(&s) == UDI_OK && pcm_op(&s, UDI_X_AUDIO_ST_START) == UDI_OK);
	mk_udi_run(200);
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_POSITION) == UDI_OK && s.xruns >= 10);
	REQUIRE(s.position == 512UL * s.xruns);
	for (i = 0; i < 4; i++)
		REQUIRE(record(&s, i));
	while (!snd_returned(0, &a)) {
		REQUIRE(mk_ticks < until);
		step();
	}
	REQUIRE(a.tag == 0 && a.status == UDI_OK && a.flags == UDI_X_AUDIO_DF_DISCONT);
	for (i = 1; i < 4; i++)
		REQUIRE(returned(&s, i, UDI_OK, 512, 0, a.position + 512 * i));
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_STOP) == UDI_OK);
	REQUIRE(s.position == a.position + 3 * 512 + 512UL * (s.xruns - (a.position / 512 - 1)));
	while (snd_event(0, &e)) {
		REQUIRE(e.event == UDI_X_AUDIO_EV_XRUN && e.id == 1 && e.value[0] % 512 == 0);
		lost += (unsigned)e.value[0] / 512;
	}
	mk_printf("virtio-sound: overrun of %u periods\n", lost);
	REQUIRE(lost == s.xruns);
	return pcm_op(&s, UDI_X_AUDIO_ST_CLOSE) == UDI_OK;
}

/* Both directions at once, with different rates and periods. */
static int
duplex(void)
{
	static mk_u8 silence[4096];
	pcm_t out = { .endpoint = 0, .format = UDI_X_AUDIO_FMT_S16, .channels = 2, .rate = 44100,
		      .frames = 441, .periods = 8 };
	pcm_t in = { .endpoint = 1, .format = UDI_X_AUDIO_FMT_S16, .channels = 1, .rate = 16000,
		     .frames = 320, .periods = 8 };
	unsigned i, back[2] = { 0, 0 };
	mk_u64 until = mk_ticks + TIMEOUT, start;
	unsigned long ms;
	snd_ack_t a;

	REQUIRE(open_pcm(&out) == UDI_OK && open_pcm(&in) == UDI_OK);
	for (i = 0; i < 10; i++)
		REQUIRE(snd_play(0, 0, i, silence, out.bytes, 0) && record(&in, i));
	start = mk_ticks;
	REQUIRE(pcm_op(&out, UDI_X_AUDIO_ST_START) == UDI_OK && pcm_op(&in, UDI_X_AUDIO_ST_START) == UDI_OK);
	while (back[1] < 50) {
		REQUIRE(mk_ticks < until);
		if (!snd_returned(0, &a)) {
			step();
			continue;
		}
		REQUIRE(a.status == UDI_OK && a.flags == 0 && a.tag == back[a.stream]);
		REQUIRE(a.position == (unsigned long)(a.stream ? in.frames : out.frames) * ++back[a.stream]);
		if (a.stream == 0) {
			REQUIRE(snd_play(0, 0, a.tag + 10, silence, out.bytes, 0));
			continue;
		}
		REQUIRE(a.bytes == in.bytes && filled(into[a.tag % SND_BUFFERS], 0, in.bytes));
		REQUIRE(record(&in, a.tag + 10));
	}
	ms = mk_ticks - start;
	mk_printf("virtio-sound: %u played, %u recorded in %lu ms\n", back[0], back[1], ms);
	REQUIRE(ms >= 950 && ms < 1100 && back[0] >= 95 && back[0] <= 120);
	/* the client leaves with everything out and comes back */
	REQUIRE(call(0, SND_UNBIND, NULL) == UDI_OK);
	for (i = 0; i < 20; i++) {
		REQUIRE(snd_returned(0, &a));
		REQUIRE(a.status == UDI_STAT_TERMINATED || a.status == UDI_OK);
	}
	return !snd_returned(0, &a) && no_event(0);
}

/* The device is gone from under a running stream, seen from the client. */
static int
unbinding(void)
{
	pcm_t s = { .endpoint = 1, .format = UDI_X_AUDIO_FMT_S16, .channels = 2, .rate = HZ48,
		    .frames = 1024, .periods = 8 };
	unsigned i, n = 0;
	snd_ack_t a;

	REQUIRE(open_pcm(&s) == UDI_OK);
	for (i = 0; i < 20; i++)
		REQUIRE(record(&s, i));
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_START) == UDI_OK && returned(&s, 0, UDI_OK, 1024, 0, 1024));
	REQUIRE(mk_unbind("viosnd", 5000));
	for (i = 1; i < 20; i++) {
		REQUIRE(snd_returned(0, &a));
		n += a.status == UDI_STAT_TERMINATED;
	}
	return n >= 15 && !snd_returned(0, &a) && tap_status(&dev) == 0;
}

void
capture_tests(void)
{
	pcm_t s16 = { .endpoint = 1, .format = UDI_X_AUDIO_FMT_S16, .channels = 2, .rate = HZ48,
		      .frames = 1024, .periods = 8 };
	pcm_t odd = s16, u8 = s16, s32 = s16;
	udi_x_audio_bind_cb_t b;
	unsigned long heap;

	(void)tap(&dev, 0);
	rx = tap_ring(&dev, VSND_VQ_RX);
	CHECK(bind(0, &b) == UDI_OK && b.n_endpoints == 2, "one endpoint for each direction");
	heap = mk_udi_heap_used();
	CHECK(recording(s16, 0, 40), "record S16 at 48000 Hz");
	odd.frames = 999;
	odd.periods = 7;
	odd.rate = 44100;
	CHECK(recording(odd, 0, 30), "record 7 periods of 999 frames at 44100 Hz");
	u8.format = UDI_X_AUDIO_FMT_U8;
	u8.channels = 1;
	u8.rate = 8000;
	u8.frames = 160;
	/* the middle of the unsigned range is 0x80, but not for QEMU */
	CHECK(recording(u8, 0x7F, 40), "record U8 mono at 8000 Hz");
	s32.format = UDI_X_AUDIO_FMT_S32;
	s32.frames = 512;
	CHECK(recording(s32, 0, 40), "record S32");
	CHECK(injected(), "injected signals arrive");
	CHECK(overrun(), "an overrun is counted and marked");
	CHECK(mk_udi_heap_used() == heap, "no memory lost");
	CHECK(duplex(), "both directions, then the client unbinds");
	CHECK(bind(0, &b) == UDI_OK && b.n_endpoints == 2 && recording(s16, 0, 20), "bind and record again");
	CHECK(unbinding(), "unbind while recording");
}
