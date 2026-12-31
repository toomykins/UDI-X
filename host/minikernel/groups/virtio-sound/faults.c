/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Bad answers and lost devices. QEMU gives few of them by itself:
 *
 *   - It answers NOT_SUPP to the questions about jacks and channel maps.
 *   - Its configuration space can be written. With fewer streams there it
 *     answers BAD_MSG to a request for one of the others, or stops with
 *     DEVICE_NEEDS_RESET. The number is never raised, and no I/O message may
 *     name a stream that is hidden this way: either would crash QEMU.
 *
 * The others are made here. While INTx is off the driver looks at its rings
 * only when its timer runs, and UDI only runs when this file lets it. So an
 * answer of the device can be replaced in memory before the driver sees it.
 * The device never uses the event queue, so this file does it in its place. */
#include "common.h"
#include "../../../../drivers/udi_viosnd/viosnd_hw.h"

#define CONTROL	(&ctl)
#define GARBAGE	0x12345678U

static tap_t dev;			/* the first device */
static ring_t ctl, evt, tx, rx;
static unsigned ctl_seen;		/* control requests looked at */
static mk_u8 data[8][4096];

/* ---- control requests ------------------------------------------------------- */

/* The answer to one request. */
typedef struct {
	volatile mk_u8 *request, *reply;
	volatile mk_u32 *used;
	unsigned size;
} msg_t;

/* From now on requests are held, until pass(). */
static void
hold(const tap_t *t, const ring_t *r)
{
	tap_intx(t, 0);
	ctl_seen = AVAIL_IDX(r);
}

/* Let UDI run until the driver has sent a request with this code, and the
 * device answer it. The driver does not know the answer yet. */
static int
held(const ring_t *r, unsigned code, msg_t *m)
{
	mk_u64 until = mk_ticks + TIMEOUT;
	unsigned head;

	do {
		while (AVAIL_IDX(r) == (mk_u16)ctl_seen) {
			if (mk_ticks >= until) {
				mk_printf("virtio-sound: no request %x\n", code);
				return 0;
			}
			step();
		}
		REQUIRE(AVAIL_IDX(r) == (mk_u16)(ctl_seen + 1));
		REQUIRE(tap_used(r, ctl_seen));
		head = tap_head(r, ctl_seen);
		m->request = tap_part(r, head, 0, 0);
		m->reply = tap_part(r, head, 1, &m->size);
		m->used = USED_ENTRY(r, ctl_seen);
		REQUIRE(m->used[0] == head);
		ctl_seen++;
	} while (get32(m->request) != code);
	return 1;
}

static void
pass(const tap_t *t)
{
	tap_intx(t, 1);
}

/* The replies that are no success, and what the client should hear. */
static const struct { unsigned code, used, status; } replies[] = {
	{ VSND_S_BAD_MSG, 4, UDI_STAT_HW_PROBLEM },
	{ VSND_S_NOT_SUPP, 4, UDI_STAT_NOT_SUPPORTED },
	{ VSND_S_IO_ERR, 4, UDI_STAT_HW_PROBLEM },
	{ GARBAGE, 4, UDI_STAT_HW_PROBLEM },
	{ 0, 4, UDI_STAT_HW_PROBLEM },
	{ VSND_S_OK, 3, UDI_STAT_HW_PROBLEM },		/* too short */
	{ VSND_S_OK, 0, UDI_STAT_HW_PROBLEM }
};
#define NREPLIES	(sizeof replies / sizeof replies[0])

static void
falsify(const msg_t *m, unsigned i)
{
	set32(m->reply, replies[i].code);
	m->used[1] = replies[i].used;
}

/* ---- the description ------------------------------------------------------------- */

/* Nothing works without the streams, and the next bind asks again. */
static int
streams_unknown(void)
{
	udi_x_audio_bind_cb_t b;
	unsigned i, k;
	msg_t m;

	for (i = 0; i <= NREPLIES; i++) {
		memset(&b, 0, sizeof b);
		b.meta_version = UDI_X_AUDIO_VERSION;
		hold(&dev, CONTROL);
		REQUIRE(snd_send(0, SND_BIND, &b) && held(CONTROL, VSND_R_PCM_INFO, &m));
		REQUIRE(get32(m.request + VSND_Q_COUNT) == 4 && get32(m.request + VSND_Q_SIZE) == 32);
		REQUIRE(get32(m.reply) == VSND_S_OK && m.size == 4 + 4 * 32);
		if (i < NREPLIES)
			falsify(&m, i);
		else			/* success, and four useless streams */
			for (k = 0; k < 4; k++) {
				volatile mk_u8 *p = m.reply + 4 + 32 * k;

				if (k == 0)
					set32(p + VSND_PCM_FORMATS, 1);	/* IMA ADPCM */
				if (k == 1)
					set32(p + VSND_PCM_RATES, 0);
				if (k == 2)
					p[VSND_PCM_CH_MIN] = 3;		/* above the most */
				if (k == 3)
					p[VSND_PCM_DIR] = 2;
			}
		pass(&dev);
		REQUIRE(answer(0, SND_BIND, &b) == UDI_STAT_CANNOT_BIND);
	}
	return 1;
}

/* QEMU's own answers: four streams, NOT_SUPP for the rest. */
static int
nothing_known(void)
{
	udi_x_audio_bind_cb_t b;
	msg_t m;

	memset(&b, 0, sizeof b);
	b.meta_version = UDI_X_AUDIO_VERSION;
	hold(&dev, CONTROL);
	REQUIRE(snd_send(0, SND_BIND, &b) && held(CONTROL, VSND_R_JACK_INFO, &m));
	REQUIRE(get32(m.request + VSND_Q_COUNT) == 2 && get32(m.request + VSND_Q_SIZE) == 24);
	REQUIRE(get32(m.reply) == VSND_S_NOT_SUPP);
	REQUIRE(held(CONTROL, VSND_R_CHMAP_INFO, &m));
	REQUIRE(get32(m.request + VSND_Q_COUNT) == 2 && get32(m.request + VSND_Q_SIZE) == 24);
	REQUIRE(get32(m.reply) == VSND_S_NOT_SUPP);
	pass(&dev);
	REQUIRE(answer(0, SND_BIND, &b) == UDI_OK);
	REQUIRE(b.n_endpoints == 4 && b.n_terminals == 2 && b.n_controls == 0);
	return call(0, SND_UNBIND, NULL) == UDI_OK;
}

static void
item(volatile mk_u8 *p, unsigned size)
{
	while (size-- > 0)
		*p++ = 0;
}

/* Two jacks and two channel maps, as a device that knows them would answer. */
static int
everything_known(void)
{
	static const mk_u8 map[] = { UDI_X_AUDIO_CH_RL, UDI_X_AUDIO_CH_RR };
	udi_x_audio_bind_cb_t b;
	udi_x_audio_endpoint_cb_t e;
	udi_x_audio_terminal_cb_t t;
	volatile mk_u8 *p;
	unsigned i;
	msg_t m;

	memset(&b, 0, sizeof b);
	b.meta_version = UDI_X_AUDIO_VERSION;
	hold(&dev, CONTROL);
	REQUIRE(snd_send(0, SND_BIND, &b) && held(CONTROL, VSND_R_JACK_INFO, &m));
	REQUIRE(m.size == 4 + 2 * 24);
	set32(m.reply, VSND_S_OK);
	p = m.reply + 4;
	item(p, 48);
	/* jack, external front, headphone out, 1/8", green, association 2, sequence 1 */
	set32(p + VSND_JACK_DEFCONF, 0x02214021);
	set32(p + VSND_JACK_CAPS, 0x1C);
	p[VSND_JACK_CONNECTED] = 1;
	/* jack, external rear, microphone, 1/8", pink, association 3 */
	set32(p + 24 + VSND_JACK_DEFCONF, 0x01A19030);
	set32(p + 24 + VSND_JACK_CAPS, 0x24);
	REQUIRE(held(CONTROL, VSND_R_CHMAP_INFO, &m));
	REQUIRE(m.size == 4 + 2 * 24);
	set32(m.reply, VSND_S_OK);
	p = m.reply + 4;
	item(p, 48);
	p[VSND_CHMAP_DIR] = VSND_D_OUTPUT;
	p[VSND_CHMAP_CHANNELS] = 2;
	p[VSND_CHMAP_POS] = map[0];
	p[VSND_CHMAP_POS + 1] = map[1];
	/* the second one fits no stream */
	p[24 + VSND_CHMAP_DIR] = VSND_D_INPUT;
	p[24 + VSND_CHMAP_CHANNELS] = 6;
	pass(&dev);
	REQUIRE(answer(0, SND_BIND, &b) == UDI_OK);
	REQUIRE(b.n_endpoints == 4 && b.n_terminals == 2 && b.n_controls == 2);
	for (i = 0; i < 4; i++) {
		memset(&e, 0, sizeof e);
		e.id = (udi_ubit16_t)i;
		REQUIRE(call(0, SND_ENDPOINT, &e) == UDI_OK && e.direction == i / 2);
		REQUIRE(e.terminals == 1U << i / 2);
		REQUIRE(e.chmap[0] == (i < 2 ? map[0] : UDI_X_AUDIO_CH_FL));
		REQUIRE(e.chmap[1] == (i < 2 ? map[1] : UDI_X_AUDIO_CH_FR) && e.chmap[2] == 0);
	}
	memset(&t, 0, sizeof t);
	REQUIRE(call(0, SND_TERMINAL, &t) == UDI_OK);
	REQUIRE(t.usage == UDI_X_AUDIO_TT_HEADPHONES && t.direction == UDI_X_AUDIO_DIR_PLAYBACK);
	REQUIRE(t.location == (UDI_X_AUDIO_LOC_EXTERNAL | UDI_X_AUDIO_LOC_FRONT));
	REQUIRE(t.flags == (UDI_X_AUDIO_TF_JACK_DETECT | UDI_X_AUDIO_TF_PRESENT | UDI_X_AUDIO_TF_HP_DRIVE));
	REQUIRE(t.color == 0x00FF00 && t.group == 2 && t.sequence == 1);
	REQUIRE(t.jack_control == 0 && t.endpoints == 3);
	t.id = 1;
	REQUIRE(call(0, SND_TERMINAL, &t) == UDI_OK);
	REQUIRE(t.usage == UDI_X_AUDIO_TT_MIC && t.direction == UDI_X_AUDIO_DIR_CAPTURE);
	REQUIRE(t.location == (UDI_X_AUDIO_LOC_EXTERNAL | UDI_X_AUDIO_LOC_REAR));
	REQUIRE(t.flags == UDI_X_AUDIO_TF_JACK_DETECT);
	REQUIRE(t.color == 0xFFC0CB && t.group == 3 && t.sequence == 0);
	return t.jack_control == 1 && t.endpoints == 12;
}

static int
jack(unsigned id)			/* -1: no answer */
{
	udi_x_audio_control_cb_t c;

	memset(&c, 0, sizeof c);
	c.op = UDI_X_AUDIO_CTL_GET;
	c.id = (udi_ubit16_t)id;
	return call(0, SND_CONTROL, &c) == UDI_OK ? c.value[0] : -1;
}

static int
jack_controls(void)
{
	udi_x_audio_control_cb_t c;
	unsigned i;

	for (i = 0; i < 2; i++) {
		memset(&c, 0, sizeof c);
		c.op = UDI_X_AUDIO_CTL_INFO;
		c.id = (udi_ubit16_t)i;
		REQUIRE(call(0, SND_CONTROL, &c) == UDI_OK);
		REQUIRE(c.usage == UDI_X_AUDIO_CU_JACK_PRESENT && c.type == UDI_X_AUDIO_CT_BOOL);
		REQUIRE(c.target_kind == UDI_X_AUDIO_TGT_TERMINAL && c.target == i && c.n_values == 1);
		REQUIRE(c.flags == (UDI_X_AUDIO_CF_READ | UDI_X_AUDIO_CF_EVENT));
		c.op = UDI_X_AUDIO_CTL_SET;
		REQUIRE(call(0, SND_CONTROL, &c) == UDI_STAT_NOT_SUPPORTED);
	}
	c.id = 2;
	c.op = UDI_X_AUDIO_CTL_GET;
	REQUIRE(call(0, SND_CONTROL, &c) == UDI_STAT_NOT_UNDERSTOOD);
	c.op = 9;
	REQUIRE(call(0, SND_CONTROL, &c) == UDI_STAT_NOT_SUPPORTED);
	return jack(0) == 1 && jack(1) == 0;
}

/* ---- events ------------------------------------------------------------------------ */

static unsigned ev_used;		/* entries used up here */

/* What the device would do with a buffer of the event queue. */
static int
device_event(unsigned code, unsigned value, unsigned size)
{
	unsigned head, len;
	volatile mk_u8 *p;

	REQUIRE(AVAIL_IDX(&evt) != (mk_u16)ev_used);
	head = tap_head(&evt, ev_used);
	p = tap_part(&evt, head, 0, &len);
	REQUIRE(len == VSND_EVENT_LEN);
	set32(p, code);
	set32(p + 4, value);
	USED_ENTRY(&evt, ev_used)[0] = head;
	USED_ENTRY(&evt, ev_used)[1] = size;
	__sync_synchronize();
	USED_IDX(&evt) = (mk_u16)++ev_used;
	return 1;
}

/* This file cannot raise the interrupt of an event. Any other one will do. */
static int
nudge(void)
{
	pcm_t s = { .endpoint = 1, .format = UDI_X_AUDIO_FMT_S16, .channels = 2, .rate = HZ48,
		    .frames = 64, .periods = 2 };

	return open_pcm(&s) == UDI_OK && pcm_op(&s, UDI_X_AUDIO_ST_CLOSE) == UDI_OK;
}

static int
jack_events(void)
{
	snd_event_t e;
	unsigned i;

	REQUIRE(device_event(VSND_EVT_JACK_DISCONNECTED, 0, 8));
	REQUIRE(device_event(VSND_EVT_JACK_CONNECTED, 1, 8));
	REQUIRE(nudge());
	REQUIRE(event(0, UDI_X_AUDIO_EV_JACK, 0, 0, &e) && e.flags == 0);
	REQUIRE(event(0, UDI_X_AUDIO_EV_JACK, 1, 1, &e) && e.flags == 0);
	REQUIRE(jack(0) == 0 && jack(1) == 1);
	/* no such jack, no such event, no whole event */
	REQUIRE(device_event(VSND_EVT_JACK_CONNECTED, 2, 8));
	REQUIRE(device_event(VSND_EVT_JACK_CONNECTED, 0xFFFFFFFF, 8));
	REQUIRE(device_event(0x4321, 0, 8) && device_event(VSND_EVT_JACK_CONNECTED, 0, 4));
	REQUIRE(nudge() && no_event(0) && jack(0) == 0);
	/* more than there are buffers, with a client that keeps the first
	 * four: what comes then is merged */
	snd_hold(0, 1);
	for (i = 0; i < 10; i++) {
		REQUIRE(device_event(i % 2 ? VSND_EVT_JACK_DISCONNECTED : VSND_EVT_JACK_CONNECTED, 0, 8));
		if (i % 5 == 4)
			REQUIRE(nudge());
	}
	for (i = 0; i < 4; i++)
		REQUIRE(event(0, UDI_X_AUDIO_EV_JACK, 0, !(i % 2), &e) && e.flags == 0);
	REQUIRE(no_event(0) && jack(0) == 0);
	snd_hold(0, 0);
	REQUIRE(event(0, UDI_X_AUDIO_EV_JACK, 0, 0, &e) && e.flags == UDI_X_AUDIO_EVF_COALESCED);
	mk_udi_run(20);
	return no_event(0);
}

/* Jacks change after the device has described them, but before the driver sees
 * the answer. The events are newer. */
static int
jacks_while_binding(void)
{
	udi_x_audio_bind_cb_t b;
	msg_t m;

	REQUIRE(call(0, SND_UNBIND, NULL) == UDI_OK);
	memset(&b, 0, sizeof b);
	b.meta_version = UDI_X_AUDIO_VERSION;
	hold(&dev, CONTROL);
	REQUIRE(snd_send(0, SND_BIND, &b) && held(CONTROL, VSND_R_JACK_INFO, &m));
	set32(m.reply, VSND_S_OK);
	item(m.reply + 4, 48);
	m.reply[4 + VSND_JACK_CONNECTED] = 1;
	REQUIRE(device_event(VSND_EVT_JACK_DISCONNECTED, 0, 8));
	REQUIRE(device_event(VSND_EVT_JACK_CONNECTED, 1, 8));
	pass(&dev);
	REQUIRE(answer(0, SND_BIND, &b) == UDI_OK && b.n_controls == 2);
	return jack(0) == 0 && jack(1) == 1 && no_event(0);
}

/* ---- streams ------------------------------------------------------------------------- */

static pcm_t
pcm(int unit, unsigned endpoint)
{
	pcm_t s = { .unit = unit, .endpoint = endpoint, .format = UDI_X_AUDIO_FMT_S16, .channels = 2,
		    .rate = HZ48, .frames = 1024, .periods = 4 };

	return s;
}

static void
open_send(const pcm_t *s)
{
	udi_x_audio_stream_cb_t cb;

	memset(&cb, 0, sizeof cb);
	cb.op = UDI_X_AUDIO_ST_OPEN;
	cb.endpoint = (udi_ubit16_t)s->endpoint;
	cb.format = (udi_ubit8_t)s->format;
	cb.channels = (udi_ubit8_t)s->channels;
	cb.rate = s->rate;
	cb.period_frames = s->frames;
	cb.periods = (udi_ubit16_t)s->periods;
	(void)snd_send(s->unit, SND_STREAM, &cb);
}

/* Each kind of bad reply to both requests of an OPEN. The endpoint is free
 * again every time. */
static int
open_refused(void)
{
	static const unsigned codes[] = { VSND_R_PCM_SET_PARAMS, VSND_R_PCM_PREPARE };
	pcm_t s = pcm(0, 0);
	unsigned long heap = mk_udi_heap_used();
	unsigned i, k;
	msg_t m;

	for (k = 0; k < 2; k++)
		for (i = 0; i < NREPLIES; i++) {
			hold(&dev, CONTROL);
			open_send(&s);
			REQUIRE(held(CONTROL, codes[k], &m) && get32(m.reply) == VSND_S_OK);
			falsify(&m, i);
			pass(&dev);
			REQUIRE(answer(0, SND_STREAM, NULL) == replies[i].status);
		}
	REQUIRE(mk_udi_heap_used() == heap);
	return open_pcm(&s) == UDI_OK && pcm_op(&s, UDI_X_AUDIO_ST_CLOSE) == UDI_OK;
}

/* The parameters as the device got them. */
static int
parameters(void)
{
	pcm_t s = pcm(0, 3);
	msg_t m;

	s.format = UDI_X_AUDIO_FMT_S32;
	s.channels = 1;
	s.rate = 192000;
	s.frames = 777;
	s.periods = 5;
	hold(&dev, CONTROL);
	open_send(&s);
	REQUIRE(held(CONTROL, VSND_R_PCM_SET_PARAMS, &m));
	REQUIRE(get32(m.request + VSND_P_STREAM) == 3);
	REQUIRE(get32(m.request + VSND_SP_BUFFER) == 777 * 4 * 5);
	REQUIRE(get32(m.request + VSND_SP_PERIOD) == 777 * 4 && get32(m.request + VSND_SP_FEATURES) == 0);
	REQUIRE(m.request[VSND_SP_CHANNELS] == 1 && m.request[VSND_SP_FORMAT] == VSND_FMT_S32);
	REQUIRE(m.request[VSND_SP_RATE] == 12);
	pass(&dev);
	REQUIRE(answer(0, SND_STREAM, NULL) == UDI_OK);
	s.stream = 3;
	return pcm_op(&s, UDI_X_AUDIO_ST_CLOSE) == UDI_OK;
}

/* The device itself refuses PREPARE and START for a stream it does not have. */
static int
bad_stream(void)
{
	pcm_t s = pcm(0, 3);
	volatile mk_u32 *streams = (volatile mk_u32 *)(dev.config + 4);
	msg_t m;

	REQUIRE(*streams == 4);
	hold(&dev, CONTROL);
	open_send(&s);
	REQUIRE(held(CONTROL, VSND_R_PCM_SET_PARAMS, &m) && get32(m.reply) == VSND_S_OK);
	*streams = 3;
	REQUIRE(held(CONTROL, VSND_R_PCM_PREPARE, &m) && get32(m.reply) == VSND_S_BAD_MSG);
	*streams = 4;
	pass(&dev);
	REQUIRE(answer(0, SND_STREAM, NULL) == UDI_STAT_HW_PROBLEM);
	/* a capture stream would send messages before START, so take one for
	 * playback that has nothing to play */
	s = pcm(0, 1);
	REQUIRE(open_pcm(&s) == UDI_OK);
	*streams = 1;
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_START) == UDI_STAT_HW_PROBLEM);
	*streams = 4;
	/* the stream is still open, and works */
	REQUIRE(snd_play(0, 1, 1, data[0], 4096, UDI_X_AUDIO_DF_LAST));
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_START) == UDI_OK && returned(&s, 1, UDI_OK, 1024, 0, 1024));
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_DRAIN) == UDI_OK);
	return pcm_op(&s, UDI_X_AUDIO_ST_CLOSE) == UDI_OK && no_event(0);
}

/* A STOP that fails leaves the stream running. A RELEASE that fails does not
 * matter, as long as the buffers came back. */
static int
stop_refused(void)
{
	pcm_t s = pcm(0, 0);
	unsigned i;
	msg_t m;
	snd_ack_t a;

	REQUIRE(open_pcm(&s) == UDI_OK);
	for (i = 0; i < 20; i++)
		REQUIRE(snd_play(0, 0, i, data[0], 4096, 0));
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_START) == UDI_OK);
	hold(&dev, CONTROL);
	send_op(&s, SND_STREAM, UDI_X_AUDIO_ST_STOP);
	REQUIRE(held(CONTROL, VSND_R_PCM_STOP, &m));
	falsify(&m, 2);
	pass(&dev);
	REQUIRE(answer_op(&s, SND_STREAM) == UDI_STAT_HW_PROBLEM);
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_STOP) == UDI_OK);	/* QEMU had stopped */
	hold(&dev, CONTROL);
	send_op(&s, SND_STREAM, UDI_X_AUDIO_ST_CLOSE);
	REQUIRE(held(CONTROL, VSND_R_PCM_RELEASE, &m));
	falsify(&m, 0);
	pass(&dev);
	REQUIRE(answer_op(&s, SND_STREAM) == UDI_OK);
	for (i = 0; i < 20; i++)
		REQUIRE(snd_returned(0, &a) && (a.status == UDI_OK || a.status == UDI_STAT_ABORTED));
	return no_event(0);
}

/* ---- periods ----------------------------------------------------------------------------- */

/* Play four periods. The answers to the first three are replaced. */
static int
bad_playback(void)
{
	pcm_t s = pcm(0, 0);
	unsigned seen = AVAIL_IDX(&tx), i;

	REQUIRE(open_pcm(&s) == UDI_OK);
	for (i = 0; i < 4; i++)
		REQUIRE(snd_play(0, 0, i, data[0], 4096, i == 3 ? UDI_X_AUDIO_DF_LAST : 0));
	REQUIRE(start_unseen(&dev, &s));
	for (i = 0; i < 3; i++) {
		volatile mk_u8 *status;

		REQUIRE(tap_used(&tx, seen + i));
		status = tap_part(&tx, tap_head(&tx, seen + i), 2, 0);
		REQUIRE(get32(status) == VSND_S_OK && USED_ENTRY(&tx, seen + i)[1] == 8);
		if (i == 0)
			set32(status, VSND_S_IO_ERR);
		else if (i == 1)
			set32(status, GARBAGE);
		else
			USED_ENTRY(&tx, seen + i)[1] = 7;
	}
	tap_intx(&dev, 1);
	REQUIRE(answer_op(&s, SND_STREAM) == UDI_OK);
	for (i = 0; i < 3; i++)
		REQUIRE(returned(&s, i, UDI_STAT_HW_PROBLEM, 0, 0, 0));
	REQUIRE(returned(&s, 3, UDI_OK, 1024, UDI_X_AUDIO_DF_DISCONT, 1024));
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_DRAIN) == UDI_OK);
	return pcm_op(&s, UDI_X_AUDIO_ST_CLOSE) == UDI_OK && no_event(0);
}

static int
bad_capture(void)
{
	pcm_t s = pcm(0, 2);
	unsigned seen = AVAIL_IDX(&rx), i;
	static mk_u8 into[4][4096];

	REQUIRE(open_pcm(&s) == UDI_OK);
	for (i = 0; i < 4; i++)
		REQUIRE(snd_record(0, 2, i, into[i], 4096));
	REQUIRE(start_unseen(&dev, &s));
	for (i = 0; i < 3; i++) {
		volatile mk_u8 *status;

		REQUIRE(tap_used(&rx, seen + i));
		status = tap_part(&rx, tap_head(&rx, seen + i), 2, 0);
		REQUIRE(get32(status) == VSND_S_OK && USED_ENTRY(&rx, seen + i)[1] == 4096 + 8);
		if (i == 0)
			set32(status, VSND_S_IO_ERR);
		else
			USED_ENTRY(&rx, seen + i)[1] = i == 1 ? 4096 + 7 : 0;
	}
	tap_intx(&dev, 1);
	REQUIRE(answer_op(&s, SND_STREAM) == UDI_OK);
	for (i = 0; i < 3; i++)
		REQUIRE(returned(&s, i, UDI_STAT_HW_PROBLEM, 0, 0, 0));
	REQUIRE(returned(&s, 3, UDI_OK, 1024, UDI_X_AUDIO_DF_DISCONT, 1024));
	return pcm_op(&s, UDI_X_AUDIO_ST_CLOSE) == UDI_OK;
}

/* When even silence fails the stream ends, and START begins again. The
 * device's own report of an underrun is passed on. */
static int
bad_silence(void)
{
	pcm_t s = pcm(0, 0);
	unsigned seen = AVAIL_IDX(&tx), xruns;
	snd_event_t e;

	REQUIRE(open_pcm(&s) == UDI_OK);
	tap_intx(&dev, 0);
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_START) == UDI_OK);
	REQUIRE(event(0, UDI_X_AUDIO_EV_XRUN, 0, 1024, &e));
	REQUIRE(tap_used(&tx, seen));
	set32(tap_part(&tx, tap_head(&tx, seen), 2, 0), VSND_S_IO_ERR);
	tap_intx(&dev, 1);
	REQUIRE(event(0, UDI_X_AUDIO_EV_STREAM_ERROR, 0, UDI_STAT_HW_PROBLEM, &e));
	REQUIRE(e.value[1] == UDI_X_AUDIO_SE_HW && no_event(0));
	REQUIRE(snd_play(0, 0, 1, data[0], 4096, UDI_X_AUDIO_DF_LAST));
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_START) == UDI_OK);
	REQUIRE(returned(&s, 1, UDI_OK, 1024, UDI_X_AUDIO_DF_DISCONT, 1024));
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_POSITION) == UDI_OK);
	xruns = s.xruns;
	REQUIRE(device_event(VSND_EVT_PCM_XRUN, 0, 8) && device_event(VSND_EVT_PCM_XRUN, 1, 8) && nudge());
	REQUIRE(event(0, UDI_X_AUDIO_EV_XRUN, 0, 0, &e) && no_event(0));
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_POSITION) == UDI_OK && s.xruns == xruns + 1);
	return pcm_op(&s, UDI_X_AUDIO_ST_CLOSE) == UDI_OK && no_event(0);
}

/* ---- many streams ----------------------------------------------------------------------- */

/* The last device has five streams each way. A queue has room for 21 periods,
 * so of streams with 8 the third gets 5 and the fourth nothing. All 21 can then
 * be with the device at once. */
static int
shared_queues(void)
{
	static const unsigned periods[] = { 8, 8, 5 };
	udi_x_audio_bind_cb_t b;
	pcm_t s[2][4];
	unsigned long heap;
	unsigned i, d, k, seen, back[3] = { 0, 0, 0 };
	mk_u64 until = mk_ticks + TIMEOUT;
	static mk_u8 into[3][4096];
	snd_event_t e;
	snd_ack_t a;
	ring_t q[2];
	tap_t t;

	REQUIRE(tap(&t, 3) && bind(3, &b) == UDI_OK && b.n_endpoints == 10);
	heap = mk_udi_heap_used();
	for (d = 0; d < 2; d++) {
		q[d] = tap_ring(&t, d ? VSND_VQ_RX : VSND_VQ_TX);
		REQUIRE(q[d].size == 64);
		for (i = 0; i < 4; i++) {
			s[d][i] = pcm(3, 5 * d + i);
			s[d][i].periods = 8;
			if (i == 3)
				REQUIRE(open_pcm(&s[d][i]) == UDI_STAT_RESOURCE_UNAVAIL);
			else
				REQUIRE(open_pcm(&s[d][i]) == UDI_OK && s[d][i].periods == periods[i]);
		}
	}
	for (i = 0; i < 3; i++)
		for (k = 0; k < periods[i]; k++)
			REQUIRE(snd_play(3, i, k, data[0], 4096,
					 k + 1 == periods[i] ? UDI_X_AUDIO_DF_LAST : 0));
	seen = AVAIL_IDX(&q[0]);
	for (i = 0; i < 3; i++)
		REQUIRE(pcm_op(&s[0][i], UDI_X_AUDIO_ST_START) == UDI_OK);
	REQUIRE((mk_u16)(AVAIL_IDX(&q[0]) - seen) == 21);
	/* the short one first: QEMU's mixer waits for a stream that has ended */
	send_op(&s[0][2], SND_STREAM, UDI_X_AUDIO_ST_DRAIN);
	send_op(&s[0][0], SND_STREAM2, UDI_X_AUDIO_ST_DRAIN);
	REQUIRE(answer_op(&s[0][2], SND_STREAM) == UDI_OK && s[0][2].position == 5 * 1024);
	REQUIRE(pcm_op(&s[0][1], UDI_X_AUDIO_ST_DRAIN) == UDI_OK && s[0][1].position == 8 * 1024);
	REQUIRE(answer_op(&s[0][0], SND_STREAM2) == UDI_OK && s[0][0].position == 8 * 1024);
	for (i = 0; i < 21; i++) {
		REQUIRE(snd_returned(3, &a) && a.stream < 3 && a.status == UDI_OK && a.flags == 0);
		REQUIRE(a.tag == back[a.stream] && a.position == 1024UL * ++back[a.stream]);
	}
	/* what one stream gives back another can have */
	REQUIRE(pcm_op(&s[0][1], UDI_X_AUDIO_ST_CLOSE) == UDI_OK);
	REQUIRE(open_pcm(&s[0][3]) == UDI_OK && s[0][3].periods == 8);

	seen = AVAIL_IDX(&q[1]);
	for (i = 0; i < 3; i++) {
		REQUIRE(pcm_op(&s[1][i], UDI_X_AUDIO_ST_START) == UDI_OK);
		REQUIRE((mk_u16)(AVAIL_IDX(&q[1]) - seen) >= 8 * i + periods[i]);
	}
	for (i = 0; i < 3; i++) {
		memset(into[i], 0x55, sizeof into[i]);
		REQUIRE(snd_record(3, s[1][i].stream, i, into[i], 4096));
	}
	for (k = 0; k < 3; ) {
		REQUIRE(mk_ticks < until);
		if (!snd_returned(3, &a)) {
			step();
			continue;
		}
		REQUIRE(a.stream == 5 + a.tag && a.status == UDI_OK && a.bytes == 4096);
		REQUIRE(filled(into[a.tag], 0, 4096));
		k++;
	}
	for (i = 0; i < 3; i++)
		REQUIRE(pcm_op(&s[1][i], UDI_X_AUDIO_ST_CLOSE) == UDI_OK);
	REQUIRE(pcm_op(&s[0][0], UDI_X_AUDIO_ST_CLOSE) == UDI_OK);
	REQUIRE(pcm_op(&s[0][2], UDI_X_AUDIO_ST_CLOSE) == UDI_OK);
	REQUIRE(pcm_op(&s[0][3], UDI_X_AUDIO_ST_CLOSE) == UDI_OK);
	while (snd_event(3, &e))		/* nobody read at times */
		REQUIRE(e.event == UDI_X_AUDIO_EV_XRUN && e.id >= 5);
	REQUIRE(mk_udi_heap_used() == heap);
	return call(3, SND_UNBIND, NULL) == UDI_OK;
}

/* ---- the end of a device ------------------------------------------------------------------- */

/* A client with a running playback stream on another device. */
static int
begin(int unit, unsigned endpoints, tap_t *t, ring_t *r, pcm_t *s)
{
	udi_x_audio_bind_cb_t b;
	unsigned i;

	REQUIRE(tap(t, unit));
	*r = tap_ring(t, VSND_VQ_CONTROL);
	REQUIRE(bind(unit, &b) == UDI_OK && b.n_endpoints == endpoints);
	*s = pcm(unit, 0);
	REQUIRE(open_pcm(s) == UDI_OK);
	for (i = 0; i < SND_BUFFERS; i++)
		REQUIRE(snd_play(unit, 0, i, data[0], 4096, 0));
	return pcm_op(s, UDI_X_AUDIO_ST_START) == UDI_OK;
}

/* All requests come back with an error, from buffer `first' on, and so does
 * everything that follows. The client can still leave, but not come back. */
static int
over(const tap_t *t, pcm_t *s, unsigned first)
{
	pcm_t again = *s;
	udi_x_audio_bind_cb_t b;
	unsigned i, bad = 0;
	snd_event_t e;
	snd_ack_t a;

	REQUIRE(event(s->unit, UDI_X_AUDIO_EV_STREAM_ERROR, 0, UDI_STAT_HW_PROBLEM, &e));
	REQUIRE(e.value[1] == UDI_X_AUDIO_SE_HW && no_event(s->unit));
	for (i = 0; i < SND_BUFFERS; i++) {
		REQUIRE(snd_returned(s->unit, &a) && a.tag == first + i);
		REQUIRE(a.status == UDI_STAT_HW_PROBLEM || (a.status == UDI_OK && !bad));
		bad += a.status == UDI_STAT_HW_PROBLEM;
	}
	REQUIRE(bad > 0 && !snd_returned(s->unit, &a));
	REQUIRE(snd_play(s->unit, 0, 999, data[0], 4096, 0) &&
		returned(s, 999, UDI_STAT_HW_PROBLEM, 0, 0, 0));
	REQUIRE(pcm_op(s, UDI_X_AUDIO_ST_CLOSE) == UDI_STAT_HW_PROBLEM);
	again.endpoint = 1;
	REQUIRE(open_pcm(&again) == UDI_STAT_HW_PROBLEM);
	REQUIRE(call(s->unit, SND_UNBIND, NULL) == UDI_OK);
	REQUIRE(bind(s->unit, &b) == UDI_STAT_CANNOT_BIND);
	return tap_status(t) != 0;	/* the driver resets it when it goes */
}

/* A request for a stream that does not exist makes QEMU give up the device. */
static int
needs_reset(void)
{
	tap_t t;
	ring_t r;
	pcm_t s, in;
	volatile mk_u32 *streams;

	REQUIRE(begin(1, 2, &t, &r, &s));
	streams = (volatile mk_u32 *)(t.config + 4);
	REQUIRE(*streams == 2);
	*streams = 1;
	in = pcm(1, 1);
	REQUIRE(open_pcm(&in) == UDI_STAT_HW_PROBLEM);
	*streams = 2;
	REQUIRE((tap_status(&t) & 0x40) != 0);
	return over(&t, &s, 0);
}

/* The device returns a descriptor that it does not have. */
static int
bad_id(void)
{
	tap_t t;
	ring_t r, q;
	pcm_t s;
	unsigned next;

	REQUIRE(begin(2, 2, &t, &r, &s));
	q = tap_ring(&t, VSND_VQ_TX);
	tap_intx(&t, 0);
	next = USED_IDX(&q);
	REQUIRE(tap_used(&q, next));
	USED_ENTRY(&q, next)[0] = 0x10000;
	tap_intx(&t, 1);
	mk_udi_run(100);
	return over(&t, &s, 0);
}

/* A request that is never answered. The other stream plays on until the driver
 * gives up. */
static int
no_answer(void)
{
	tap_t t;
	ring_t r;
	pcm_t s, in;
	msg_t m;
	mk_u64 start;
	unsigned long ms;
	unsigned next = 0;
	udi_status_t status;
	snd_ack_t a;

	REQUIRE(begin(3, 10, &t, &r, &s));
	in = pcm(3, 1);
	hold(&t, &r);
	open_send(&in);
	REQUIRE(held(&r, VSND_R_PCM_SET_PARAMS, &m));
	USED_IDX(&r)--;
	tap_intx(&t, 1);
	start = mk_ticks;
	while (!snd_done(3, SND_STREAM, &status, NULL)) {
		REQUIRE(mk_ticks < start + TIMEOUT);
		if (!snd_returned(3, &a)) {
			step();
			continue;
		}
		REQUIRE(a.tag == next && a.flags == 0 && a.position == 1024UL * ++next);
		REQUIRE(a.status == UDI_OK && snd_play(3, 0, a.tag + SND_BUFFERS, data[0], 4096, 0));
	}
	REQUIRE(status == UDI_STAT_HW_PROBLEM);
	ms = mk_ticks - start;
	mk_printf("virtio-sound: gave up after %lu ms\n", ms);
	REQUIRE(ms >= 2900 && ms < 3500);
	return over(&t, &s, next);
}

/* All four devices go, the first one with everything running and an event
 * that the client has not returned. The driver has to wait for that. */
static int
unbinding(void)
{
	pcm_t s = pcm(0, 0), in = pcm(0, 2);
	unsigned i, n = 0;
	snd_event_t e;
	snd_ack_t a;
	tap_t t;

	snd_hold(0, 1);
	REQUIRE(device_event(VSND_EVT_JACK_CONNECTED, 0, 8) && nudge());
	REQUIRE(event(0, UDI_X_AUDIO_EV_JACK, 0, 1, &e));
	REQUIRE(open_pcm(&s) == UDI_OK && open_pcm(&in) == UDI_OK);
	for (i = 0; i < 10; i++)
		REQUIRE(snd_play(0, 0, i, data[0], 4096, 0) && snd_record(0, 2, i, data[1], 4096));
	REQUIRE(pcm_op(&s, UDI_X_AUDIO_ST_START) == UDI_OK && pcm_op(&in, UDI_X_AUDIO_ST_START) == UDI_OK);
	send_op(&s, SND_STREAM2, UDI_X_AUDIO_ST_DRAIN);
	mk_udi_run(30);
	REQUIRE(idle(0, SND_STREAM2) && mk_unbind_start("viosnd"));
	mk_udi_run(100);
	REQUIRE(!mk_unbind_done() && answer_op(&s, SND_STREAM2) == UDI_STAT_TERMINATED);
	snd_hold(0, 0);
	REQUIRE(mk_wait(mk_unbind_done, 5000));
	for (i = 0; i < 20; i++) {
		REQUIRE(snd_returned(0, &a));
		REQUIRE(a.status == UDI_STAT_TERMINATED || a.status == UDI_OK);
		n += a.status == UDI_STAT_TERMINATED;
	}
	REQUIRE(n >= 12 && !snd_returned(0, &a));
	for (i = 1; i < 4; i++)
		REQUIRE(mk_unbind("viosnd", 5000));
	for (i = 0; i < 4; i++)
		REQUIRE(tap(&t, (int)i) && tap_status(&t) == 0);
	return mk_bound("viosnd") == 0;
}

void
fault_tests(void)
{
	(void)tap(&dev, 0);
	ctl = tap_ring(&dev, VSND_VQ_CONTROL);
	evt = tap_ring(&dev, VSND_VQ_EVENT);
	tx = tap_ring(&dev, VSND_VQ_TX);
	rx = tap_ring(&dev, VSND_VQ_RX);
	if (!CHECK(snd_units() == 4 && dev.config && ctl.used && ctl.size == 4, "four devices"))
		return;
	CHECK(streams_unknown(), "bad PCM_INFO replies: no bind");
	CHECK(nothing_known(), "JACK_INFO and CHMAP_INFO not supported");
	CHECK(everything_known(), "jacks and channel maps");
	CHECK(jack_controls(), "a presence control for each jack");
	CHECK(jack_events(), "jack events");
	CHECK(jacks_while_binding(), "jack events while the client binds");
	CHECK(open_refused(), "bad SET_PARAMS and PREPARE replies");
	CHECK(parameters(), "SET_PARAMS as the device gets it");
	CHECK(bad_stream(), "the device refuses PREPARE and START");
	CHECK(stop_refused(), "bad STOP and RELEASE replies");
	CHECK(bad_playback(), "bad status of played periods");
	CHECK(bad_capture(), "bad status of recorded periods");
	CHECK(bad_silence(), "bad status of silence, XRUN event");
	CHECK(shared_queues(), "streams share a queue's descriptors");
	CHECK(needs_reset(), "DEVICE_NEEDS_RESET");
	CHECK(bad_id(), "bad descriptor in the used ring");
	CHECK(no_answer(), "a request without an answer");
	CHECK(unbinding(), "unbind all, one of them busy");
}
