/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Minimal udi_x_audio client for playback and capture, serving mk_audio.h. */
#define UDI_X_AUDIO_VERSION 0x091
#include <udi_env.h>
#include <udi_x_audio.h>
#include "region_callback.h"
#include "mk_audio.h"

#define AUDIO_META	1
#define AUDIO_OPS	1

/* One control block for each kind of request, the rest carry buffers. */
#define REQUEST_CBS	3
#define ALL_CBS		(REQUEST_CBS + MK_AUDIO_BUFFERS)

typedef struct {
	udi_x_audio_data_cb_t *cb;
	int busy;			/* until the caller has seen the ack */
	const void *data;		/* playback */
	void *into;			/* capture */
	unsigned long size;
	unsigned tag;
} audio_buffer_t;

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_x_audio_bind_cb_t *bind;
	int accepted;			/* the driver counts on an unbind */
	udi_cb_t *cbs[ALL_CBS];
	unsigned ncbs;
	audio_buffer_t buffers[MK_AUDIO_BUFFERS];
	udi_buf_path_t path;
	udi_mgmt_cb_t *unbind;
} audio_region_t;

/* The kernel and all regions run on the same thread. */
static audio_region_t *bound;
static struct {
	int busy, done;
	enum mk_audio_status status;
	struct mk_audio_endpoint *endpoint;
	struct mk_audio_control *control;
	struct mk_audio_stream *stream;
} request;
static struct mk_audio_ack acks[MK_AUDIO_BUFFERS];
static audio_buffer_t *acked[MK_AUDIO_BUFFERS];
static unsigned ack_head, ack_tail, faults;

static enum mk_audio_status
convert(udi_status_t status)
{
	switch (status) {
	case UDI_OK:			return MK_AUDIO_OK;
	case UDI_STAT_NOT_SUPPORTED:	return MK_AUDIO_UNSUPPORTED;
	case UDI_STAT_NOT_UNDERSTOOD:	return MK_AUDIO_INVALID;
	case UDI_STAT_RESOURCE_UNAVAIL:	return MK_AUDIO_UNAVAILABLE;
	case UDI_STAT_ABORTED:		return MK_AUDIO_ABORTED;
	case UDI_STAT_TERMINATED:	return MK_AUDIO_TERMINATED;
	case UDI_STAT_HW_PROBLEM:	return MK_AUDIO_HARDWARE;
	default:			return MK_AUDIO_FAILED;
	}
}

/* ---- mk_audio.h: requests ------------------------------------------------ */

int
mk_audio_ready(unsigned *endpoints, unsigned *controls)
{
	if (bound == NULL)
		return 0;
	*endpoints = bound->bind->n_endpoints;
	*controls = bound->bind->n_controls;
	return 1;
}

static udi_cb_t *
request_cb(unsigned index)
{
	if (bound == NULL || request.busy)
		return NULL;
	request.busy = 1;
	request.done = 0;
	return bound->cbs[index];
}

static void
request_done(udi_status_t status)
{
	request.status = convert(status);
	request.done = 1;
}

int
mk_audio_done(enum mk_audio_status *status)
{
	if (!request.busy || !request.done)
		return 0;
	*status = request.status;
	request.busy = 0;
	return 1;
}

static void
send_endpoint(udi_cb_t *gcb)
{
	udi_x_audio_endpoint_req(UDI_MCB(gcb, udi_x_audio_endpoint_cb_t));
}

int
mk_audio_endpoint(unsigned id, struct mk_audio_endpoint *endpoint)
{
	udi_cb_t *gcb = request_cb(0);

	if (gcb == NULL)
		return -1;
	request.endpoint = endpoint;
	UDI_MCB(gcb, udi_x_audio_endpoint_cb_t)->id = (udi_ubit16_t)id;
	region_callback(gcb, send_endpoint);
	return 0;
}

static void
endpoint_ack(udi_x_audio_endpoint_cb_t *cb, udi_status_t status)
{
	struct mk_audio_endpoint *e = request.endpoint;

	if (status == UDI_OK) {
		e->direction = cb->direction;
		e->formats = cb->formats;
		e->rates = cb->rates;
		e->channels_min = cb->channels_min;
		e->channels_max = cb->channels_max;
		e->period_min = cb->period_min;
		e->period_max = cb->period_max;
		e->period_align = cb->period_align;
		e->periods_max = cb->periods_max;
	}
	request_done(status);
}

static void
send_control(udi_cb_t *gcb)
{
	udi_x_audio_control_req(UDI_MCB(gcb, udi_x_audio_control_cb_t));
}

int
mk_audio_control(enum mk_audio_control_op op, unsigned id, struct mk_audio_control *control)
{
	udi_cb_t *gcb = request_cb(1);
	udi_x_audio_control_cb_t *cb;
	unsigned i;

	if (gcb == NULL)
		return -1;
	request.control = control;
	cb = UDI_MCB(gcb, udi_x_audio_control_cb_t);
	cb->id = (udi_ubit16_t)id;
	cb->op = (udi_ubit8_t)op;
	cb->first_channel = 0;
	for (i = 0; i < UDI_X_AUDIO_CH_MAX; i++)
		cb->value[i] = i < 2 && op == MK_AUDIO_SET ? control->value[i] : 0;
	region_callback(gcb, send_control);
	return 0;
}

static void
control_ack(udi_x_audio_control_cb_t *cb, udi_status_t status)
{
	struct mk_audio_control *c = request.control;

	if (status == UDI_OK) {
		if (cb->op == UDI_X_AUDIO_CTL_INFO) {
			c->usage = cb->usage;
			c->values = cb->n_values;
			c->target_kind = cb->target_kind;
			c->target = cb->target;
			c->min = cb->min;
			c->max = cb->max;
			c->step = cb->step;
		}
		c->value[0] = cb->value[0];
		c->value[1] = cb->value[1];
	}
	request_done(status);
}

static void
send_stream(udi_cb_t *gcb)
{
	udi_x_audio_stream_req(UDI_MCB(gcb, udi_x_audio_stream_cb_t));
}

int
mk_audio_stream(enum mk_audio_stream_op op, struct mk_audio_stream *stream)
{
	udi_cb_t *gcb = request_cb(2);
	udi_x_audio_stream_cb_t *cb;

	if (gcb == NULL)
		return -1;
	request.stream = stream;
	cb = UDI_MCB(gcb, udi_x_audio_stream_cb_t);
	cb->op = (udi_ubit8_t)op;
	cb->stream = (udi_ubit16_t)stream->stream;
	cb->endpoint = (udi_ubit16_t)stream->endpoint;
	cb->format = (udi_ubit8_t)stream->format;
	cb->channels = (udi_ubit8_t)stream->channels;
	cb->periods = (udi_ubit16_t)stream->periods;
	cb->rate = stream->rate;
	cb->period_frames = stream->period_frames;
	cb->flags = 0;
	cb->valid_bits = 0;
	cb->link_mask = 0;
	region_callback(gcb, send_stream);
	return 0;
}

static void
stream_ack(udi_x_audio_stream_cb_t *cb, udi_status_t status)
{
	struct mk_audio_stream *s = request.stream;

	if (status == UDI_OK && cb->op == UDI_X_AUDIO_ST_OPEN)
		s->stream = cb->stream;
	s->position = (unsigned long)cb->pos_hi << 32 | cb->pos_lo;
	s->xruns = cb->xruns;
	request_done(status);
}

/* ---- mk_audio.h: buffers ------------------------------------------------- */

static audio_buffer_t *
buffer_of(udi_cb_t *gcb)
{
	audio_region_t *r = gcb->context;
	unsigned i;

	for (i = 0; UDI_GCB(r->buffers[i].cb) != gcb; i++)
		udi_assert(i + 1 < MK_AUDIO_BUFFERS);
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
	audio_region_t *r = gcb->context;
	audio_buffer_t *b = buffer_of(gcb);

	UDI_BUF_ALLOC(send_data, gcb, (void *)b->data, b->size, r->path);
}

static audio_buffer_t *
free_buffer(unsigned stream, unsigned tag, unsigned long size)
{
	audio_buffer_t *b;
	unsigned i;

	for (i = 0; bound != NULL && i < MK_AUDIO_BUFFERS && bound->buffers[i].busy; i++)
		;
	if (bound == NULL || i == MK_AUDIO_BUFFERS)
		return NULL;
	b = &bound->buffers[i];
	b->busy = 1;
	b->tag = tag;
	b->size = size;
	b->cb->stream = (udi_ubit16_t)stream;
	b->cb->flags = 0;
	b->cb->frames = 0;
	return b;
}

int
mk_audio_play(unsigned stream, unsigned tag, const void *data, unsigned long size, int last)
{
	audio_buffer_t *b = free_buffer(stream, tag, size);

	if (b == NULL)
		return -1;
	b->data = data;
	b->cb->dir = UDI_X_AUDIO_DIR_PLAYBACK;
	if (last)
		b->cb->flags = UDI_X_AUDIO_DF_LAST;
	region_callback(UDI_GCB(b->cb), start_data);
	return 0;
}

/* A capture request needs no buffer: the ack brings one. */
static void
start_capture(udi_cb_t *gcb)
{
	send_data(gcb, NULL);
}

int
mk_audio_record(unsigned stream, unsigned tag, void *data, unsigned long size)
{
	audio_buffer_t *b = free_buffer(stream, tag, size);

	if (b == NULL)
		return -1;
	b->into = data;
	b->cb->dir = UDI_X_AUDIO_DIR_CAPTURE;
	region_callback(UDI_GCB(b->cb), start_capture);
	return 0;
}

static void
data_ack(udi_x_audio_data_cb_t *cb, udi_status_t status)
{
	audio_buffer_t *b = buffer_of(UDI_GCB(cb));
	struct mk_audio_ack *a = &acks[ack_tail % MK_AUDIO_BUFFERS];

	/* A buffer has at most one entry here, so the queue cannot overflow. */
	acked[ack_tail++ % MK_AUDIO_BUFFERS] = b;
	a->tag = b->tag;
	a->frames = cb->frames;
	a->discontinuity = !!(cb->flags & UDI_X_AUDIO_DF_DISCONT);
	a->position = (unsigned long)cb->pos_hi << 32 | cb->pos_lo;
	a->status = convert(status);
	a->bytes = 0;
	if (cb->dir == UDI_X_AUDIO_DIR_CAPTURE && status == UDI_OK) {
		if (cb->buf != NULL)
			a->bytes = cb->buf->buf_size;
		if (a->bytes != 0 && a->bytes <= b->size)
			udi_buf_read(cb->buf, 0, a->bytes, b->into);
		else
			a->status = MK_AUDIO_FAILED;	/* no data, or too much */
	}
	if (cb->buf != NULL)
		udi_buf_free(cb->buf);
	cb->buf = NULL;
}

int
mk_audio_returned(struct mk_audio_ack *ack)
{
	if (ack_head == ack_tail)
		return 0;
	*ack = acks[ack_head % MK_AUDIO_BUFFERS];
	if (bound != NULL)		/* else the buffers have gone with it */
		acked[ack_head % MK_AUDIO_BUFFERS]->busy = 0;
	ack_head++;
	return 1;
}

unsigned
mk_audio_faults(void)
{
	return faults;
}

static void
event_ind(udi_x_audio_event_cb_t *cb)
{
	if (cb->event == UDI_X_AUDIO_EV_XRUN || cb->event == UDI_X_AUDIO_EV_STREAM_ERROR ||
	    cb->event == UDI_X_AUDIO_EV_GONE || (cb->flags & UDI_X_AUDIO_EVF_OVERFLOW))
		faults++;
	udi_x_audio_event_res(cb);
}

/* ---- binding ------------------------------------------------------------- */

static void
channel_event(udi_channel_event_cb_t *cb)
{
	audio_region_t *r = UDI_GCB(cb)->context;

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
	audio_region_t *r = gcb->context;

	r->path = path;
	bound = r;
	udi_channel_event_complete(r->channel, UDI_OK);
}

/* The index in cbs[] (udi_cb_init_t) of the nth control block. */
static udi_index_t
cb_index(unsigned n)
{
	return (udi_index_t)(2 + (n < REQUEST_CBS ? n : REQUEST_CBS));
}

static void
got_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	audio_region_t *r = gcb->context;

	new_cb->context = r;
	if (r->ncbs >= REQUEST_CBS) {
		udi_x_audio_data_cb_t *cb = UDI_MCB(new_cb, udi_x_audio_data_cb_t);

		cb->buf = NULL;
		r->buffers[r->ncbs - REQUEST_CBS].cb = cb;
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
	audio_region_t *r = UDI_GCB(cb)->context;

	r->accepted = status == UDI_OK;
	/* Serve one function, with room for every buffer and a request. */
	if (status == UDI_OK && (bound != NULL ||
	    (cb->max_req != 0 && cb->max_req < MK_AUDIO_BUFFERS + 1)))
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
	audio_region_t *r = UDI_GCB(cb)->context;

	udi_devmgmt_ack(r->unbind, 0, UDI_OK);
}

static void
terminal_ack(udi_x_audio_terminal_cb_t *cb, udi_status_t status)
{
	(void)status;
	udi_cb_free(UDI_GCB(cb));	/* never requested */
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
	audio_region_t *r = UDI_GCB(cb)->context;

	(void)parent;
	if (op == UDI_DMGMT_UNBIND && r->accepted) {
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
	audio_region_t *r = UDI_GCB(cb)->context;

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
	&mgmt, flags, 0, 0, sizeof(audio_region_t), 0, 0
};
static udi_ops_init_t ops[] = {
	{AUDIO_OPS, AUDIO_META, UDI_X_AUDIO_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&client, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{1, AUDIO_META, UDI_X_AUDIO_BIND_CB_NUM, 0, 0, NULL},
	/* in the order of cb_index() */
	{2, AUDIO_META, UDI_X_AUDIO_ENDPOINT_CB_NUM, 0, 0, NULL},
	{3, AUDIO_META, UDI_X_AUDIO_CONTROL_CB_NUM, 0, 0, NULL},
	{4, AUDIO_META, UDI_X_AUDIO_STREAM_CB_NUM, 0, 0, NULL},
	{5, AUDIO_META, UDI_X_AUDIO_DATA_CB_NUM, 0, 0, NULL},
	{0}
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
