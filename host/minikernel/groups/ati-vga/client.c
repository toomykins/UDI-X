/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The udi_x_display client of client.h. The kernel and all regions share one
 * thread, so plain variables connect them. */
#include <udi_env.h>
#include "mk.h"
#include "mk_udi.h"
#include "region_callback.h"
#include "client.h"

#define META		1
#define OPS		1
#define CB_STARTER	9		/* after the numbers of the request cbs */
#define EVENT_CBS	8		/* more than any driver's n_ind */

enum { FREE, STARTING, SENT, DONE };

typedef struct {
	int state;
	unsigned kind, status;
	request_t *r;
	const void *data;
	unsigned long size;
	udi_cb_t *starter;		/* carries a callback into the region */
} slot_t;

/* These outlive the region: the test collects answers after an unbind. */
static struct unit {
	udi_x_display_bind_cb_t *bound;	/* 0: not bound */
	unsigned device;
	slot_t req[REQUESTS];
	mk_u8 edid[EDID_MAX];
	unsigned edid_size;
	events_t events;
	int hold, n_held;
	udi_x_display_event_cb_t *held[EVENT_CBS];
} units[UNITS];

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_x_display_bind_cb_t *bind;
	udi_buf_path_t path;
	udi_mgmt_cb_t *unbind;
	struct unit *u;
	int starters;
} region_t;

static udi_size_t
visible_size(unsigned kind)
{
	static const unsigned short size[] = {
		0, 0, sizeof (udi_x_display_conn_cb_t), sizeof (udi_x_display_modes_cb_t),
		sizeof (udi_x_display_modeset_cb_t), sizeof (udi_x_display_flip_cb_t),
		sizeof (udi_x_display_flush_cb_t), sizeof (udi_x_display_ctrl_cb_t)
	};

	return size[kind] - sizeof (udi_cb_t);
}

static slot_t *
slot(udi_cb_t *gcb)
{
	return gcb->initiator_context;
}

/* ---- requests ------------------------------------------------------------------ */

/* The driver gets the unbind after every request that was started before. */
static void
try_unbind(region_t *rg)
{
	int k;

	for (k = 0; k < REQUESTS; k++)
		if (rg->u->req[k].state == STARTING)
			return;
	udi_x_display_unbind_req(rg->bind);
}

static void
send(udi_cb_t *gcb, udi_buf_t *buf)
{
	region_t *rg = gcb->context;
	slot_t *s = slot(gcb);

	s->state = SENT;
	switch (s->kind) {
	case UDI_X_DISPLAY_CONN_CB_NUM:
		udi_x_display_connector_req(UDI_MCB(gcb, udi_x_display_conn_cb_t));
		break;
	case UDI_X_DISPLAY_MODES_CB_NUM:
		udi_x_display_modes_req(UDI_MCB(gcb, udi_x_display_modes_cb_t));
		break;
	case UDI_X_DISPLAY_MODESET_CB_NUM:
		udi_x_display_modeset_req(UDI_MCB(gcb, udi_x_display_modeset_cb_t));
		break;
	case UDI_X_DISPLAY_FLIP_CB_NUM:
		udi_x_display_flip_req(UDI_MCB(gcb, udi_x_display_flip_cb_t));
		break;
	case UDI_X_DISPLAY_FLUSH_CB_NUM:
		UDI_MCB(gcb, udi_x_display_flush_cb_t)->data_buf = buf;
		udi_x_display_flush_req(UDI_MCB(gcb, udi_x_display_flush_cb_t));
		break;
	default:
		udi_x_display_ctrl_req(UDI_MCB(gcb, udi_x_display_ctrl_cb_t));
		break;
	}
	if (rg->unbind != NULL)
		try_unbind(rg);
}

static void
got_request(udi_cb_t *gcb, udi_cb_t *cb)
{
	slot_t *s = slot(gcb);

	cb->context = gcb->context;
	cb->initiator_context = s;
	udi_memcpy(cb + 1, &s->r->gcb + 1, visible_size(s->kind));
	if (s->kind == UDI_X_DISPLAY_FLUSH_CB_NUM && s->data != NULL)
		UDI_BUF_ALLOC(send, cb, (void *)s->data, s->size,
			      ((region_t *)gcb->context)->path);
	else
		send(cb, NULL);
}

static void
start(udi_cb_t *gcb)
{
	udi_cb_alloc(got_request, gcb, (udi_index_t)slot(gcb)->kind, gcb->channel);
}

static void
answered(udi_cb_t *gcb, udi_status_t status)
{
	slot_t *s = slot(gcb);

	udi_memcpy(&s->r->gcb + 1, gcb + 1, visible_size(s->kind));
	udi_cb_free(gcb);
	s->status = status;
	s->state = DONE;
}

int
client_unit(unsigned device)
{
	int i;

	for (i = 0; i < UNITS; i++)
		if (units[i].bound != NULL && units[i].device == device)
			return i;
	return -1;
}

const udi_x_display_bind_cb_t *
client_bound(int unit)
{
	return units[unit].bound;
}

unsigned
client_edid(int unit, const mk_u8 **edid)
{
	*edid = units[unit].edid;
	return units[unit].edid_size;
}

events_t *
client_events(int unit)
{
	return &units[unit].events;
}

void
client_hold(int unit, int hold)
{
	struct unit *u = &units[unit];

	u->hold = hold;
	while (!hold && u->n_held > 0)
		udi_x_display_event_res(u->held[--u->n_held]);
}

int
client_send(int unit, int k, unsigned kind, request_t *r, const void *data,
	    unsigned long size)
{
	struct unit *u = &units[unit];

	if (u->bound == NULL || u->req[k].state != FREE)
		return 0;
	u->req[k].state = STARTING;
	u->req[k].kind = kind;
	u->req[k].r = r;
	u->req[k].data = data;
	u->req[k].size = size;
	region_callback(u->req[k].starter, start);
	return 1;
}

int
client_done(int unit, int k, unsigned *status)
{
	slot_t *s = &units[unit].req[k];

	if (s->state != DONE)
		return 0;
	*status = s->status;
	s->state = FREE;
	return 1;
}

unsigned
client_call(int unit, unsigned kind, request_t *r, const void *data, unsigned long size)
{
	mk_u64 end = mk_ticks + 20000;
	unsigned status;

	if (!client_send(unit, 0, kind, r, data, size))
		return CLIENT_LOST;
	while (!client_done(unit, 0, &status)) {
		if (mk_ticks > end)
			return CLIENT_LOST;
		if (!mk_udi_poll())
			mk_idle();
	}
	return status;
}

/* ---- udi_x_display client ops ------------------------------------------------------ */

static void
connector_ack(udi_x_display_conn_cb_t *cb, udi_status_t st)
{
	struct unit *u = ((region_t *)UDI_GCB(cb)->context)->u;

	u->edid_size = 0;
	if (cb->edid_buf != NULL) {
		u->edid_size = (unsigned)cb->edid_buf->buf_size;
		if (u->edid_size > EDID_MAX || st != UDI_OK) {
			mk_printf("FAIL: ati client: %u bytes of EDID\n", u->edid_size);
			u->edid_size = 0;
		}
		udi_buf_read(cb->edid_buf, 0, u->edid_size, u->edid);
		udi_buf_free(cb->edid_buf);
		cb->edid_buf = NULL;
	}
	answered(UDI_GCB(cb), st);
}

static void
modes_ack(udi_x_display_modes_cb_t *cb, udi_status_t st)
{
	answered(UDI_GCB(cb), st);
}

static void
modeset_ack(udi_x_display_modeset_cb_t *cb, udi_status_t st)
{
	answered(UDI_GCB(cb), st);
}

static void
flip_ack(udi_x_display_flip_cb_t *cb, udi_status_t st)
{
	answered(UDI_GCB(cb), st);
}

static void
flush_ack(udi_x_display_flush_cb_t *cb, udi_status_t st)
{
	if (cb->data_buf != NULL)
		mk_printf("FAIL: ati client: flush_ack came with a buffer\n");
	answered(UDI_GCB(cb), st);
}

static void
ctrl_ack(udi_x_display_ctrl_cb_t *cb, udi_status_t st)
{
	answered(UDI_GCB(cb), st);
}

static void
event_ind(udi_x_display_event_cb_t *cb)
{
	struct unit *u = ((region_t *)UDI_GCB(cb)->context)->u;
	events_t *e = &u->events;

	if (cb->kind != UDI_X_DISPLAY_EV_VBLANK || cb->connector != 0 || cb->frame_hi != 0)
		e->other++;
	else {
		if (e->n++ != 0 && cb->frame_lo != e->frame + 1)
			e->gaps++;
		e->frame = cb->frame_lo;
		e->stamp = cb->stamp;
	}
	if (u->hold && u->n_held < EVENT_CBS)
		u->held[u->n_held++] = cb;
	else
		udi_x_display_event_res(cb);
}

/* bind_req, bind_ack, got_path, got_starter for each request */
static void
channel_event(udi_channel_event_cb_t *cb)
{
	region_t *rg = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rg->channel = cb;
	rg->path = UDI_NULL_BUF_PATH;
	rg->bind = UDI_MCB(cb->params.parent_bound.bind_cb, udi_x_display_bind_cb_t);
	udi_memset(&rg->bind->gcb + 1, 0, sizeof *rg->bind - sizeof (udi_cb_t));
	rg->bind->meta_version = UDI_X_DISPLAY_VERSION;
	rg->bind->client_flags = UDI_X_DISPLAY_CLIENT_MAPS_FB;
	udi_x_display_bind_req(rg->bind);
}

static void
got_starter(udi_cb_t *gcb, udi_cb_t *cb)
{
	region_t *rg = gcb->context;

	cb->context = rg;
	cb->initiator_context = &rg->u->req[rg->starters];
	rg->u->req[rg->starters++].starter = cb;
	if (rg->starters < REQUESTS) {
		udi_cb_alloc(got_starter, gcb, CB_STARTER, gcb->channel);
		return;
	}
	rg->u->device = rg->bind->device_id;
	rg->u->bound = rg->bind;
	udi_channel_event_complete(rg->channel, UDI_OK);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	((region_t *)gcb->context)->path = path;
	udi_cb_alloc(got_starter, gcb, CB_STARTER, gcb->channel);
}

static void
bind_ack(udi_x_display_bind_cb_t *cb, udi_status_t st)
{
	static int n;
	region_t *rg = UDI_GCB(cb)->context;

	if (st == UDI_OK && n == UNITS)
		st = UDI_STAT_CANNOT_BIND;
	if (st != UDI_OK) {
		udi_channel_event_complete(rg->channel, st);
		return;
	}
	rg->u = &units[n++];
	udi_buf_path_alloc(got_path, UDI_GCB(cb));
}

static void
unbind_ack(udi_x_display_bind_cb_t *cb)
{
	region_t *rg = UDI_GCB(cb)->context;

	udi_devmgmt_ack(rg->unbind, 0, UDI_OK);
}

/* ---- management ---------------------------------------------------------------------- */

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
	region_t *rg = UDI_GCB(cb)->context;

	(void)parent;
	if (op != UDI_DMGMT_UNBIND || rg->u == NULL || rg->u->bound == NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rg->u->bound = NULL;
	rg->unbind = cb;
	try_unbind(rg);
}

static void
cleanup(udi_mgmt_cb_t *cb)
{
	region_t *rg = UDI_GCB(cb)->context;
	int k;

	for (k = 0; k < rg->starters; k++) {
		if (rg->u->req[k].state == SENT)
			mk_printf("FAIL: ati client: request %d was not returned\n", k);
		udi_cb_free(rg->u->req[k].starter);
	}
	if (rg->path != UDI_NULL_BUF_PATH)
		udi_buf_path_free(rg->path);
	if (rg->bind != NULL)
		udi_cb_free(UDI_GCB(rg->bind));
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t mgmt = { usage, enumerate, management, cleanup };
static udi_x_display_client_ops_t client_ops = {
	channel_event, bind_ack, unbind_ack, connector_ack, modes_ack, modeset_ack,
	flip_ack, flush_ack, ctrl_ack, event_ind
};
static udi_ubit8_t flags[10];
static udi_primary_init_t primary = { &mgmt, flags, 0, 0, sizeof (region_t), 0, 0 };
static udi_ops_init_t ops[] = {
	{ OPS, META, UDI_X_DISPLAY_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&client_ops, flags },
	{ 0, 0, 0, 0, NULL, NULL }
};
#define CB(num)	{ num, META, num, 0, 0, NULL }
static udi_cb_init_t cbs[] = {
	CB(UDI_X_DISPLAY_BIND_CB_NUM), CB(UDI_X_DISPLAY_CONN_CB_NUM),
	CB(UDI_X_DISPLAY_MODES_CB_NUM), CB(UDI_X_DISPLAY_MODESET_CB_NUM),
	CB(UDI_X_DISPLAY_FLIP_CB_NUM), CB(UDI_X_DISPLAY_FLUSH_CB_NUM),
	CB(UDI_X_DISPLAY_CTRL_CB_NUM), { 0, 0, 0, 0, 0, NULL }
};
static udi_gcb_init_t gcbs[] = { { CB_STARTER, 0 }, { 0, 0 } };
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, gcbs, NULL };
