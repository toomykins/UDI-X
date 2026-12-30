/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_x_audio client, serving client.h. It binds to every ES1370 and uses the
 * first one. The kernel and all regions run on the same thread. */
#include <udi_env.h>
#include "region_callback.h"
#include "client.h"

#define AUDIO_META	1
#define AUDIO_OPS	1
#define REQUESTS	4
#define ALL_CBS		(REQUESTS + CLIENT_BUFFERS)

typedef struct {
	udi_x_audio_data_cb_t *cb;
	int busy;			/* until the caller has seen the ack */
	void *data;
	unsigned long size;
	unsigned tag;
} buffer_t;

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_x_audio_bind_cb_t *bind;
	udi_cb_t *cbs[ALL_CBS];
	unsigned ncbs;
	buffer_t buffers[CLIENT_BUFFERS];
	udi_buf_path_t path;
	int active;			/* bound, so there is a peer to leave */
	udi_mgmt_cb_t *unbind;
} region_t;

struct client_events client_events;

static region_t *bound;
static struct {
	int busy, done;
	udi_status_t status;
	enum client_request kind;
	void *cb;
} request;
static struct client_ack acks[CLIENT_BUFFERS];
static buffer_t *acked[CLIENT_BUFFERS];
static unsigned ack_head, ack_tail;

/* ---- requests ------------------------------------------------------------ */

static const udi_size_t sizes[REQUESTS] = {
	sizeof (udi_x_audio_endpoint_cb_t), sizeof (udi_x_audio_terminal_cb_t),
	sizeof (udi_x_audio_control_cb_t), sizeof (udi_x_audio_stream_cb_t)
};

const udi_x_audio_bind_cb_t *
client_bound(void)
{
	return bound != NULL ? bound->bind : NULL;
}

/* A control block's fields follow its gcb. */
static void
copy(void *to, const void *from)
{
	udi_memcpy((char *)to + sizeof (udi_cb_t), (const char *)from + sizeof (udi_cb_t),
		   sizes[request.kind] - sizeof (udi_cb_t));
}

static void
send(udi_cb_t *gcb)
{
	switch (request.kind) {
	case CLIENT_ENDPOINT:
		udi_x_audio_endpoint_req(UDI_MCB(gcb, udi_x_audio_endpoint_cb_t));
		break;
	case CLIENT_TERMINAL:
		udi_x_audio_terminal_req(UDI_MCB(gcb, udi_x_audio_terminal_cb_t));
		break;
	case CLIENT_CONTROL:
		udi_x_audio_control_req(UDI_MCB(gcb, udi_x_audio_control_cb_t));
		break;
	default:
		udi_x_audio_stream_req(UDI_MCB(gcb, udi_x_audio_stream_cb_t));
		break;
	}
}

int
client_send(enum client_request kind, void *cb)
{
	if (bound == NULL || request.busy)
		return -1;
	request.busy = 1;
	request.done = 0;
	request.kind = kind;
	request.cb = cb;
	copy(bound->cbs[kind], cb);
	region_callback(bound->cbs[kind], send);
	return 0;
}

static void
answered(udi_cb_t *gcb, udi_status_t status)
{
	copy(request.cb, gcb);
	request.status = status;
	request.done = 1;
}

int
client_done(udi_status_t *status)
{
	if (!request.busy || !request.done)
		return 0;
	*status = request.status;
	request.busy = 0;
	return 1;
}

static void
endpoint_ack(udi_x_audio_endpoint_cb_t *cb, udi_status_t status)
{
	answered(UDI_GCB(cb), status);
}

static void
terminal_ack(udi_x_audio_terminal_cb_t *cb, udi_status_t status)
{
	answered(UDI_GCB(cb), status);
}

static void
control_ack(udi_x_audio_control_cb_t *cb, udi_status_t status)
{
	answered(UDI_GCB(cb), status);
}

static void
stream_ack(udi_x_audio_stream_cb_t *cb, udi_status_t status)
{
	answered(UDI_GCB(cb), status);
}

/* ---- data ---------------------------------------------------------------- */

static buffer_t *
buffer_of(udi_cb_t *gcb)
{
	region_t *r = gcb->context;
	unsigned i;

	for (i = 0; UDI_GCB(r->buffers[i].cb) != gcb; i++)
		udi_assert(i + 1 < CLIENT_BUFFERS);
	return &r->buffers[i];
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
	region_t *r = gcb->context;
	buffer_t *b = buffer_of(gcb);

	if (b->cb->dir == UDI_X_AUDIO_DIR_CAPTURE)
		send_data(gcb, NULL);		/* the ack brings a buffer */
	else
		UDI_BUF_ALLOC(send_data, gcb, b->data, b->size, r->path);
}

int
client_data(unsigned stream, unsigned dir, unsigned tag, void *data,
	    unsigned long size, unsigned flags)
{
	buffer_t *b;
	unsigned i;

	for (i = 0; bound != NULL && i < CLIENT_BUFFERS && bound->buffers[i].busy; i++)
		;
	if (bound == NULL || i == CLIENT_BUFFERS)
		return -1;
	b = &bound->buffers[i];
	b->busy = 1;
	b->tag = tag;
	b->data = data;
	b->size = size;
	b->cb->stream = (udi_ubit16_t)stream;
	b->cb->dir = (udi_ubit8_t)dir;
	b->cb->flags = (udi_ubit8_t)flags;
	b->cb->frames = 0;
	region_callback(UDI_GCB(b->cb), start_data);
	return 0;
}

static void
data_ack(udi_x_audio_data_cb_t *cb, udi_status_t status)
{
	buffer_t *b = buffer_of(UDI_GCB(cb));
	struct client_ack *a = &acks[ack_tail % CLIENT_BUFFERS];

	/* A buffer has at most one entry here, so the queue cannot overflow. */
	acked[ack_tail++ % CLIENT_BUFFERS] = b;
	a->stream = cb->stream;
	a->tag = b->tag;
	a->frames = cb->frames;
	a->flags = cb->flags;
	a->position = (unsigned long)cb->pos_hi << 32 | cb->pos_lo;
	a->status = status;
	a->bytes = 0;
	if (cb->buf != NULL) {
		if (cb->dir == UDI_X_AUDIO_DIR_CAPTURE && status == UDI_OK) {
			a->bytes = cb->buf->buf_size;
			udi_buf_read(cb->buf, 0, a->bytes < b->size ? a->bytes : b->size,
				     b->data);
		}
		udi_buf_free(cb->buf);
	}
	cb->buf = NULL;
}

int
client_returned(struct client_ack *ack)
{
	if (ack_head == ack_tail)
		return 0;
	*ack = acks[ack_head % CLIENT_BUFFERS];
	if (bound != NULL)		/* else the buffers have gone with it */
		acked[ack_head % CLIENT_BUFFERS]->busy = 0;
	ack_head++;
	return 1;
}

static void
event_ind(udi_x_audio_event_cb_t *cb)
{
	if (cb->event == UDI_X_AUDIO_EV_XRUN) {
		client_events.xruns++;
		client_events.lost += (unsigned long)cb->value[0];
	} else if (cb->event == UDI_X_AUDIO_EV_STREAM_ERROR)
		client_events.errors++;
	else
		client_events.others++;
	udi_x_audio_event_res(cb);
}

/* ---- binding ------------------------------------------------------------- */

static void
channel_event(udi_channel_event_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	r->channel = cb;
	r->path = UDI_NULL_BUF_PATH;
	r->bind = UDI_MCB(cb->params.parent_bound.bind_cb, udi_x_audio_bind_cb_t);
	r->bind->meta_version = UDI_X_AUDIO_VERSION;
	r->bind->max_req = r->bind->n_ind = 0;
	r->bind->instance_flags = 0;
	udi_x_audio_bind_req(r->bind);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	region_t *r = gcb->context;

	r->path = path;
	if (bound == NULL)
		bound = r;
	udi_channel_event_complete(r->channel, UDI_OK);
}

/* The index in cbs[] (udi_cb_init_t) of the nth control block. */
static udi_index_t
cb_index(unsigned n)
{
	return (udi_index_t)(2 + (n < REQUESTS ? n : REQUESTS));
}

static void
got_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	region_t *r = gcb->context;

	new_cb->context = r;
	if (r->ncbs >= REQUESTS) {
		udi_x_audio_data_cb_t *cb = UDI_MCB(new_cb, udi_x_audio_data_cb_t);

		cb->buf = NULL;
		r->buffers[r->ncbs - REQUESTS].cb = cb;
	}
	r->cbs[r->ncbs++] = new_cb;
	if (r->ncbs < ALL_CBS)
		udi_cb_alloc(got_cb, gcb, cb_index(r->ncbs), gcb->channel);
	else
		udi_buf_path_alloc(got_path, gcb);
}

static void
bind_ack(udi_x_audio_bind_cb_t *cb, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;

	r->active = status == UDI_OK;
	if (status == UDI_OK && cb->max_req < ALL_CBS)
		status = UDI_STAT_CANNOT_BIND;
	if (status != UDI_OK) {
		udi_channel_event_complete(r->channel, status);
		return;
	}
	udi_cb_alloc(got_cb, UDI_GCB(cb), cb_index(0), UDI_GCB(cb)->channel);
}

static void
unbind_ack(udi_x_audio_bind_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	udi_devmgmt_ack(r->unbind, 0, UDI_OK);
}

/* ---- management ----------------------------------------------------------- */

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
	region_t *r = UDI_GCB(cb)->context;

	(void)parent;
	if (op == UDI_DMGMT_UNBIND && r->active) {
		r->active = 0;
		if (bound == r)
			bound = NULL;
		r->unbind = cb;
		udi_x_audio_unbind_req(r->bind);
		return;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
cleanup(udi_mgmt_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	while (r->ncbs > 0)
		udi_cb_free(r->cbs[--r->ncbs]);
	if (r->path != UDI_NULL_BUF_PATH)
		udi_buf_path_free(r->path);
	if (r->bind != NULL)
		udi_cb_free(UDI_GCB(r->bind));
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t mgmt = { usage, enumerate, management, cleanup };
static udi_x_audio_client_ops_t client = {
	channel_event, bind_ack, unbind_ack, endpoint_ack, terminal_ack,
	control_ack, stream_ack, data_ack, event_ind
};
static udi_ubit8_t flags[9];
static udi_primary_init_t primary = {
	&mgmt, flags, 0, 0, sizeof (region_t), 0, 0
};
static udi_ops_init_t ops[] = {
	{AUDIO_OPS, AUDIO_META, UDI_X_AUDIO_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&client, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{1, AUDIO_META, UDI_X_AUDIO_BIND_CB_NUM, 0, 0, NULL},
	/* in the order of enum client_request and cb_index() */
	{2, AUDIO_META, UDI_X_AUDIO_ENDPOINT_CB_NUM, 0, 0, NULL},
	{3, AUDIO_META, UDI_X_AUDIO_TERMINAL_CB_NUM, 0, 0, NULL},
	{4, AUDIO_META, UDI_X_AUDIO_CONTROL_CB_NUM, 0, 0, NULL},
	{5, AUDIO_META, UDI_X_AUDIO_STREAM_CB_NUM, 0, 0, NULL},
	{6, AUDIO_META, UDI_X_AUDIO_DATA_CB_NUM, 0, 0, NULL},
	{0}
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
