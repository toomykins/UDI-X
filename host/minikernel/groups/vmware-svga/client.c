/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The udi_x_display client behind client.h, for one display. The kernel and
 * every region run on one thread, so the test reads the slots directly. */
#include <udi_env.h>
#include "mk.h"
#include "mk_udi.h"
#include "region_callback.h"
#include "client.h"

#define SC_META		1
#define SC_OPS		1
#define SC_CB_SLOT	9		/* after the UDI_X_DISPLAY_*_CB_NUMs */

#define TIMEOUT		20000		/* ms */

/* Where a request is. DONE keeps the answer until the test takes it. */
enum { FREE, WAITING, SENT, DONE };

typedef struct {
	udi_cb_t *gcb;			/* allocates the request's cb */
	int state;
	int forgotten;			/* timed out: nobody takes the answer */
	unsigned kind, status;
	svgaclient_cb_t cb;
	const void *data;
	unsigned long size;
} slot_t;

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_x_display_bind_cb_t *bind;
	udi_buf_path_t path;
	udi_mgmt_cb_t *unbind;
	int nslots;
} region_t;

/* These outlive the region, as the answers have to. */
static region_t *bound;
static udi_x_display_bind_cb_t info;
static slot_t slots[SVGACLIENT_SLOTS];

/* The size of a request without the common part. */
static udi_size_t
visible(unsigned kind)
{
	udi_size_t n;

	switch (kind) {
	case UDI_X_DISPLAY_CONN_CB_NUM: n = sizeof (udi_x_display_conn_cb_t); break;
	case UDI_X_DISPLAY_MODES_CB_NUM: n = sizeof (udi_x_display_modes_cb_t); break;
	case UDI_X_DISPLAY_MODESET_CB_NUM: n = sizeof (udi_x_display_modeset_cb_t); break;
	case UDI_X_DISPLAY_FLIP_CB_NUM: n = sizeof (udi_x_display_flip_cb_t); break;
	case UDI_X_DISPLAY_FLUSH_CB_NUM: n = sizeof (udi_x_display_flush_cb_t); break;
	default: n = sizeof (udi_x_display_ctrl_cb_t); break;
	}
	return n - sizeof (udi_cb_t);
}

/* ---- requests -------------------------------------------------------------- */

/* The unbind goes to the driver after the last request that was started. */
static void
unbind_try(region_t *r)
{
	int i;

	if (r->unbind == NULL)
		return;
	for (i = 0; i < SVGACLIENT_SLOTS; i++)
		if (slots[i].state == WAITING)
			return;
	udi_x_display_unbind_req(r->bind);
}

static void
send(udi_cb_t *gcb, udi_buf_t *buf)
{
	region_t *r = gcb->context;
	slot_t *s = gcb->initiator_context;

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
	unbind_try(r);
}

static void
got_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	region_t *r = gcb->context;
	slot_t *s = gcb->initiator_context;

	new_cb->context = r;
	new_cb->initiator_context = s;
	udi_memcpy(new_cb + 1, &s->cb.gcb + 1, visible(s->kind));
	if (s->kind == UDI_X_DISPLAY_CONN_CB_NUM)
		UDI_MCB(new_cb, udi_x_display_conn_cb_t)->edid_buf = NULL;
	if (s->kind == UDI_X_DISPLAY_FLUSH_CB_NUM && s->size != 0)
		UDI_BUF_ALLOC(send, new_cb, (void *)s->data, s->size, r->path);
	else
		send(new_cb, NULL);
}

static void
start(udi_cb_t *gcb)
{
	slot_t *s = gcb->initiator_context;

	udi_cb_alloc(got_cb, gcb, (udi_index_t)s->kind, gcb->channel);
}

static void
complete(udi_cb_t *gcb, udi_status_t status)
{
	slot_t *s = gcb->initiator_context;

	udi_memcpy(&s->cb.gcb + 1, gcb + 1, visible(s->kind));
	s->status = status;
	if ((s->kind == UDI_X_DISPLAY_CONN_CB_NUM && s->cb.conn.edid_buf != NULL) ||
	    (s->kind == UDI_X_DISPLAY_FLUSH_CB_NUM && s->cb.flush.data_buf != NULL))
		mk_printf("FAIL: svgaclient: a buffer came back\n");
	udi_cb_free(gcb);
	s->state = s->forgotten ? FREE : DONE;
}

/* ---- client.h -------------------------------------------------------------- */

const udi_x_display_bind_cb_t *
svgaclient_info(void)
{
	return bound != NULL ? &info : NULL;
}

int
svgaclient_start(int slot, unsigned kind, const svgaclient_cb_t *cb, const void *data,
	     unsigned long size)
{
	slot_t *s = &slots[slot];

	if (bound == NULL || s->state != FREE)
		return -1;
	s->state = WAITING;
	s->forgotten = 0;
	s->kind = kind;
	s->cb = *cb;
	s->data = data;
	s->size = size;
	region_callback(s->gcb, start);
	return 0;
}

int
svgaclient_done(int slot, unsigned *status, svgaclient_cb_t *cb)
{
	slot_t *s = &slots[slot];

	if (s->state != DONE)
		return 0;
	*status = s->status;
	if (cb != NULL)
		*cb = s->cb;
	s->state = FREE;
	return 1;
}

unsigned
svgaclient_request(unsigned kind, svgaclient_cb_t *cb, const void *data, unsigned long size)
{
	mk_u64 end = mk_ticks + TIMEOUT;
	unsigned status;

	if (svgaclient_start(0, kind, cb, data, size) != 0)
		return SVGACLIENT_FAILED;
	while (!svgaclient_done(0, &status, cb)) {
		if (mk_ticks >= end) {
			slots[0].forgotten = 1;
			return SVGACLIENT_TIMEOUT;
		}
		if (!mk_udi_poll())
			mk_idle();
	}
	return status;
}

/* ---- udi_x_display client ops ---------------------------------------------- */

static void
connector_ack(udi_x_display_conn_cb_t *cb, udi_status_t status)
{
	complete(UDI_GCB(cb), status);
}

static void
modes_ack(udi_x_display_modes_cb_t *cb, udi_status_t status)
{
	complete(UDI_GCB(cb), status);
}

static void
modeset_ack(udi_x_display_modeset_cb_t *cb, udi_status_t status)
{
	complete(UDI_GCB(cb), status);
}

static void
flip_ack(udi_x_display_flip_cb_t *cb, udi_status_t status)
{
	complete(UDI_GCB(cb), status);
}

static void
flush_ack(udi_x_display_flush_cb_t *cb, udi_status_t status)
{
	complete(UDI_GCB(cb), status);
}

static void
ctrl_ack(udi_x_display_ctrl_cb_t *cb, udi_status_t status)
{
	complete(UDI_GCB(cb), status);
}

static void
event_ind(udi_x_display_event_cb_t *cb)
{
	udi_x_display_event_res(cb);
}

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
	r->bind = UDI_MCB(cb->params.parent_bound.bind_cb, udi_x_display_bind_cb_t);
	r->bind->meta_version = UDI_X_DISPLAY_VERSION;
	r->bind->max_req = 0;
	r->bind->n_ind = 0;
	r->bind->instance_flags = 0;
	r->bind->fw_buf = NULL;
	r->bind->fw_kind = UDI_X_DISPLAY_FW_NONE;
	r->bind->client_flags = UDI_X_DISPLAY_CLIENT_MAPS_FB;
	udi_x_display_bind_req(r->bind);
}

static void
got_slot(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	region_t *r = gcb->context;
	slot_t *s = &slots[r->nslots++];

	new_cb->context = r;
	new_cb->initiator_context = s;
	s->gcb = new_cb;
	if (r->nslots < SVGACLIENT_SLOTS) {
		udi_cb_alloc(got_slot, gcb, SC_CB_SLOT, gcb->channel);
		return;
	}
	bound = r;
	udi_channel_event_complete(r->channel, UDI_OK);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	region_t *r = gcb->context;

	r->path = path;
	udi_cb_alloc(got_slot, gcb, SC_CB_SLOT, gcb->channel);
}

static void
bind_ack(udi_x_display_bind_cb_t *cb, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;

	if (status == UDI_OK && slots[0].gcb != NULL)
		status = UDI_STAT_RESOURCE_UNAVAIL;	/* one display only */
	if (status != UDI_OK) {
		udi_channel_event_complete(r->channel, status);
		return;
	}
	info = *cb;
	udi_buf_path_alloc(got_path, UDI_GCB(cb));
}

static void
unbind_ack(udi_x_display_bind_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	udi_devmgmt_ack(r->unbind, 0, UDI_OK);
}

/* ---- management ------------------------------------------------------------ */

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
	if (op == UDI_DMGMT_UNBIND && bound == r) {
		bound = NULL;
		r->unbind = cb;
		unbind_try(r);
		return;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

/* The driver must have returned every request before unbind_ack. */
static void
cleanup(udi_mgmt_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;
	int i, kept = 0;

	for (i = 0; i < r->nslots; i++) {
		kept += slots[i].state == SENT;
		udi_cb_free(slots[i].gcb);
		slots[i].gcb = NULL;
	}
	if (kept != 0)
		mk_printf("FAIL: svgaclient: the driver kept %d requests at unbind\n", kept);
	if (r->path != UDI_NULL_BUF_PATH)
		udi_buf_path_free(r->path);
	if (r->bind != NULL)
		udi_cb_free(UDI_GCB(r->bind));
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t mgmt = { usage, enumerate, management, cleanup };
static udi_x_display_client_ops_t client = {
	channel_event, bind_ack, unbind_ack, connector_ack, modes_ack,
	modeset_ack, flip_ack, flush_ack, ctrl_ack, event_ind
};
static udi_ubit8_t flags[10];
static udi_primary_init_t primary = {
	&mgmt, flags, 0, 0, sizeof (region_t), 0, 0
};
static udi_ops_init_t ops[] = {
	{SC_OPS, SC_META, UDI_X_DISPLAY_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&client, flags},
	{0, 0, 0, 0, NULL, NULL}
};
/* The requests' indices are their UDI_X_DISPLAY_*_CB_NUMs. */
#define CB(num)	{num, SC_META, num, 0, 0, NULL}
static udi_cb_init_t cbs[] = {
	CB(UDI_X_DISPLAY_BIND_CB_NUM), CB(UDI_X_DISPLAY_CONN_CB_NUM),
	CB(UDI_X_DISPLAY_MODES_CB_NUM), CB(UDI_X_DISPLAY_MODESET_CB_NUM),
	CB(UDI_X_DISPLAY_FLIP_CB_NUM), CB(UDI_X_DISPLAY_FLUSH_CB_NUM),
	CB(UDI_X_DISPLAY_CTRL_CB_NUM),
	{0, 0, 0, 0, 0, NULL}
};
static udi_gcb_init_t gcbs[] = { {SC_CB_SLOT, 0}, {0, 0} };
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, gcbs, NULL };
