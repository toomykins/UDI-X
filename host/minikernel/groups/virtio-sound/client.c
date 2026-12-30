/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The test's udi_x_audio client, see client.h. All state but the region's
 * number is static: the kernel and the regions share one thread, and answers
 * can still be read after an unbind. */
#include <udi_env.h>
#include <udi_x_audio.h>
#include "region_callback.h"
#include "client.h"

#define META	1
#define OPS	1
#define CB_BIND	1
#define CB_DATA	6

typedef struct {
	udi_init_context_t init;
	int unit;
} region_t;

typedef struct {
	udi_x_audio_data_cb_t *cb;
	int busy;
	const void *data;
	void *into;
	unsigned long size;
	unsigned tag;
} buffer_t;

static struct unit {
	int present, bound;
	udi_channel_event_cb_t *channel;
	udi_cb_t *cb[SND_KINDS];		/* SND_UNBIND uses SND_BIND's */
	unsigned ncbs;
	int busy[SND_KINDS], done[SND_KINDS];
	udi_status_t status[SND_KINDS];
	unsigned char image[SND_KINDS][128];
	buffer_t buffer[SND_BUFFERS];
	udi_buf_path_t path;
	udi_mgmt_cb_t *unbind;
	snd_ack_t ack[SND_BUFFERS * 2];
	unsigned ack_head, ack_tail;
	snd_event_t event[SND_EVENTS];
	unsigned ev_head, ev_tail;
	int hold;
	udi_x_audio_event_cb_t *held[8];
	unsigned nheld;
} units[SND_UNITS];
static int nunits;

/* By kind: the index in cbs[] and the size of the visible part. */
#define VISIBLE(type)	(sizeof(type) - sizeof(udi_cb_t))
static const struct { udi_index_t cb; unsigned long size; } kinds[SND_KINDS] = {
	{ CB_BIND, VISIBLE(udi_x_audio_bind_cb_t) }, { 0, VISIBLE(udi_x_audio_bind_cb_t) },
	{ 2, VISIBLE(udi_x_audio_endpoint_cb_t) }, { 3, VISIBLE(udi_x_audio_terminal_cb_t) },
	{ 4, VISIBLE(udi_x_audio_control_cb_t) }, { 5, VISIBLE(udi_x_audio_stream_cb_t) },
	{ 5, VISIBLE(udi_x_audio_stream_cb_t) }
};

static struct unit *
unit_of(udi_cb_t *gcb)
{
	return &units[((region_t *)gcb->context)->unit];
}

/* ---- client.h -------------------------------------------------------------- */

int
snd_units(void)
{
	return nunits;
}

static void
send(udi_cb_t *gcb)
{
	struct unit *u = unit_of(gcb);
	int k;

	for (k = SND_BIND; u->cb[k] != gcb; k++)
		;
	if (k == SND_BIND && u->busy[SND_UNBIND])
		k = SND_UNBIND;
	switch (k) {
	case SND_BIND:
		udi_x_audio_bind_req(UDI_MCB(gcb, udi_x_audio_bind_cb_t));
		break;
	case SND_UNBIND:
		udi_x_audio_unbind_req(UDI_MCB(gcb, udi_x_audio_bind_cb_t));
		break;
	case SND_ENDPOINT:
		udi_x_audio_endpoint_req(UDI_MCB(gcb, udi_x_audio_endpoint_cb_t));
		break;
	case SND_TERMINAL:
		udi_x_audio_terminal_req(UDI_MCB(gcb, udi_x_audio_terminal_cb_t));
		break;
	case SND_CONTROL:
		udi_x_audio_control_req(UDI_MCB(gcb, udi_x_audio_control_cb_t));
		break;
	default:
		udi_x_audio_stream_req(UDI_MCB(gcb, udi_x_audio_stream_cb_t));
		break;
	}
}

int
snd_send(int unit, int kind, const void *cb)
{
	struct unit *u = &units[unit];
	udi_cb_t *gcb = u->cb[kind == SND_UNBIND ? SND_BIND : kind];

	if (!u->present || u->busy[kind] || (kind <= SND_UNBIND && u->busy[SND_UNBIND - kind]))
		return 0;
	u->busy[kind] = 1;
	u->done[kind] = 0;
	if (cb != NULL)
		udi_memcpy(gcb + 1, (const udi_cb_t *)cb + 1, kinds[kind].size);
	region_callback(gcb, send);
	return 1;
}

static void
answer(udi_cb_t *gcb, int kind, udi_status_t status)
{
	struct unit *u = unit_of(gcb);

	udi_memcpy(u->image[kind], gcb + 1, kinds[kind].size);
	u->status[kind] = status;
	u->done[kind] = 1;
}

int
snd_done(int unit, int kind, udi_status_t *status, void *cb)
{
	struct unit *u = &units[unit];

	if (!u->busy[kind] || !u->done[kind])
		return 0;
	u->busy[kind] = 0;
	*status = u->status[kind];
	if (cb != NULL)
		udi_memcpy((udi_cb_t *)cb + 1, u->image[kind], kinds[kind].size);
	return 1;
}

static buffer_t *
buffer_of(udi_cb_t *gcb)
{
	struct unit *u = unit_of(gcb);
	int i;

	for (i = 0; UDI_GCB(u->buffer[i].cb) != gcb; i++)
		udi_assert(i + 1 < SND_BUFFERS);
	return &u->buffer[i];
}

static void
send_data(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_x_audio_data_cb_t *cb = UDI_MCB(gcb, udi_x_audio_data_cb_t);

	cb->buf = buf;
	udi_x_audio_data_req(cb);
}

static void
start_data(udi_cb_t *gcb)
{
	buffer_t *b = buffer_of(gcb);

	if (b->into != NULL)
		send_data(gcb, NULL);		/* the driver brings a buffer */
	else
		UDI_BUF_ALLOC(send_data, gcb, (void *)b->data, b->size, unit_of(gcb)->path);
}

static int
queue(int unit, unsigned stream, unsigned tag, const void *data, void *into,
      unsigned long size, unsigned flags)
{
	struct unit *u = &units[unit];
	buffer_t *b;
	int i;

	for (i = 0; u->present && i < SND_BUFFERS && u->buffer[i].busy; i++)
		;
	if (!u->present || i == SND_BUFFERS)
		return 0;
	b = &u->buffer[i];
	b->busy = 1;
	b->tag = tag;
	b->data = data;
	b->into = into;
	b->size = size;
	b->cb->stream = (udi_ubit16_t)stream;
	b->cb->dir = into != NULL ? UDI_X_AUDIO_DIR_CAPTURE : UDI_X_AUDIO_DIR_PLAYBACK;
	b->cb->flags = (udi_ubit8_t)flags;
	b->cb->frames = 0;
	region_callback(UDI_GCB(b->cb), start_data);
	return 1;
}

int
snd_play(int unit, unsigned stream, unsigned tag, const void *data, unsigned long size,
	 unsigned flags)
{
	return queue(unit, stream, tag, data, NULL, size, flags);
}

int
snd_record(int unit, unsigned stream, unsigned tag, void *data, unsigned long size)
{
	return queue(unit, stream, tag, NULL, data, size, 0);
}

static void
data_ack(udi_x_audio_data_cb_t *cb, udi_status_t status)
{
	struct unit *u = unit_of(UDI_GCB(cb));
	buffer_t *b = buffer_of(UDI_GCB(cb));
	snd_ack_t *a = &u->ack[u->ack_tail++ % (SND_BUFFERS * 2)];

	udi_assert(u->ack_tail - u->ack_head <= SND_BUFFERS * 2);
	a->tag = b->tag;
	a->stream = cb->stream;
	a->flags = cb->flags;
	a->frames = cb->frames;
	a->position = (unsigned long)cb->pos_hi << 32 | cb->pos_lo;
	a->status = status;
	a->bytes = cb->buf != NULL ? cb->buf->buf_size : 0;
	if (b->into != NULL && status == UDI_OK && a->bytes > 0)
		udi_buf_read(cb->buf, 0, a->bytes < b->size ? a->bytes : b->size, b->into);
	if (cb->buf != NULL)
		udi_buf_free(cb->buf);
	cb->buf = NULL;
	b->busy = 0;
}

int
snd_returned(int unit, snd_ack_t *ack)
{
	struct unit *u = &units[unit];

	if (u->ack_head == u->ack_tail)
		return 0;
	*ack = u->ack[u->ack_head++ % (SND_BUFFERS * 2)];
	return 1;
}

static void
event_ind(udi_x_audio_event_cb_t *cb)
{
	struct unit *u = unit_of(UDI_GCB(cb));
	snd_event_t *e = &u->event[u->ev_tail++ % SND_EVENTS];

	if (u->ev_tail - u->ev_head > SND_EVENTS)
		u->ev_head++;
	e->event = cb->event;
	e->flags = cb->flags;
	e->id = cb->id;
	e->value[0] = cb->value[0];
	e->value[1] = cb->value[1];
	if (u->hold && u->nheld < 8)
		u->held[u->nheld++] = cb;
	else
		udi_x_audio_event_res(cb);
}

int
snd_event(int unit, snd_event_t *event)
{
	struct unit *u = &units[unit];

	if (u->ev_head == u->ev_tail)
		return 0;
	*event = u->event[u->ev_head++ % SND_EVENTS];
	return 1;
}

static void
return_event(udi_cb_t *gcb)
{
	udi_x_audio_event_res(UDI_MCB(gcb, udi_x_audio_event_cb_t));
}

void
snd_hold(int unit, int hold)
{
	struct unit *u = &units[unit];

	u->hold = hold;
	while (!hold && u->nheld > 0)
		region_callback(UDI_GCB(u->held[--u->nheld]), return_event);
}

/* ---- the driver's answers ----------------------------------------------------- */

static void
bind_ack(udi_x_audio_bind_cb_t *cb, udi_status_t status)
{
	if (status == UDI_OK)
		unit_of(UDI_GCB(cb))->bound = 1;
	answer(UDI_GCB(cb), SND_BIND, status);
}

static void
unbind_ack(udi_x_audio_bind_cb_t *cb)
{
	struct unit *u = unit_of(UDI_GCB(cb));

	u->bound = 0;
	if (u->unbind != NULL)
		udi_devmgmt_ack(u->unbind, 0, UDI_OK);
	else
		answer(UDI_GCB(cb), SND_UNBIND, UDI_OK);
}

static void
endpoint_ack(udi_x_audio_endpoint_cb_t *cb, udi_status_t status)
{
	answer(UDI_GCB(cb), SND_ENDPOINT, status);
}

static void
terminal_ack(udi_x_audio_terminal_cb_t *cb, udi_status_t status)
{
	answer(UDI_GCB(cb), SND_TERMINAL, status);
}

static void
control_ack(udi_x_audio_control_cb_t *cb, udi_status_t status)
{
	answer(UDI_GCB(cb), SND_CONTROL, status);
}

static void
stream_ack(udi_x_audio_stream_cb_t *cb, udi_status_t status)
{
	struct unit *u = unit_of(UDI_GCB(cb));
	int k;

	for (k = SND_STREAM; u->cb[k] != UDI_GCB(cb); k++)
		udi_assert(k + 1 < SND_KINDS);
	answer(UDI_GCB(cb), k, status);
}

/* ---- the region ------------------------------------------------------------------ */

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	struct unit *u = unit_of(gcb);

	u->path = path;
	u->present = 1;
	udi_channel_event_complete(u->channel, UDI_OK);
}

/* One control block of each kind but SND_BIND, which the environment made, and
 * SND_UNBIND, then those for data. */
static void
got_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	struct unit *u = unit_of(gcb);

	if (new_cb != NULL) {
		new_cb->context = gcb->context;
		if (u->ncbs < SND_KINDS) {
			u->cb[u->ncbs++] = new_cb;
		} else {
			u->buffer[u->ncbs - SND_KINDS].cb = UDI_MCB(new_cb, udi_x_audio_data_cb_t);
			u->buffer[u->ncbs++ - SND_KINDS].cb->buf = NULL;
		}
	}
	if (u->ncbs < SND_KINDS + SND_BUFFERS)
		udi_cb_alloc(got_cb, gcb, u->ncbs < SND_KINDS ? kinds[u->ncbs].cb : CB_DATA,
			     gcb->channel);
	else
		udi_buf_path_alloc(got_path, gcb);
}

static void
channel_event(udi_channel_event_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;
	struct unit *u;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	udi_assert(nunits < SND_UNITS);
	r->unit = nunits++;
	u = &units[r->unit];
	u->channel = cb;
	u->cb[SND_BIND] = cb->params.parent_bound.bind_cb;
	u->ncbs = SND_ENDPOINT;
	got_cb(u->cb[SND_BIND], NULL);
}

static void
usage(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
enumerate(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_enumerate_ack(cb, UDI_ENUMERATE_LEAF, 0);
}

static void
management(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent)
{
	struct unit *u = unit_of(UDI_GCB(cb));

	(void)parent;
	if (op == UDI_DMGMT_UNBIND && u->present) {
		u->present = 0;
		if (u->bound) {
			u->unbind = cb;
			udi_x_audio_unbind_req(UDI_MCB(u->cb[SND_BIND], udi_x_audio_bind_cb_t));
			return;
		}
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
cleanup(udi_mgmt_cb_t *cb)
{
	struct unit *u = unit_of(UDI_GCB(cb));
	int i;

	for (i = 0; i < SND_KINDS; i++)
		if (u->cb[i] != NULL)
			udi_cb_free(u->cb[i]);
	for (i = 0; i < SND_BUFFERS; i++)
		udi_cb_free(UDI_GCB(u->buffer[i].cb));
	udi_buf_path_free(u->path);
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t mgmt = { usage, enumerate, management, cleanup };
static udi_x_audio_client_ops_t client = {
	channel_event, bind_ack, unbind_ack, endpoint_ack, terminal_ack,
	control_ack, stream_ack, data_ack, event_ind
};
static udi_ubit8_t flags[9];
static udi_primary_init_t primary = {
	&mgmt, flags, 0, 0, sizeof(region_t), 0, 0
};
static udi_ops_init_t ops[] = {
	{OPS, META, UDI_X_AUDIO_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&client, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{CB_BIND, META, UDI_X_AUDIO_BIND_CB_NUM, 0, 0, NULL},
	{2, META, UDI_X_AUDIO_ENDPOINT_CB_NUM, 0, 0, NULL},
	{3, META, UDI_X_AUDIO_TERMINAL_CB_NUM, 0, 0, NULL},
	{4, META, UDI_X_AUDIO_CONTROL_CB_NUM, 0, 0, NULL},
	{5, META, UDI_X_AUDIO_STREAM_CB_NUM, 0, 0, NULL},
	{CB_DATA, META, UDI_X_AUDIO_DATA_CB_NUM, 0, 0, NULL},
	{0}
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
