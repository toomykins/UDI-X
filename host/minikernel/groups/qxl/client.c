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

enum { FREE, STARTING, SENT, DONE };

/* These outlive the region: the test collects answers after an unbind. */
static struct {
	int state;
	unsigned kind, status;
	request_t *r;
	const void *data;
	unsigned long size;
	udi_cb_t *starter;		/* carries a callback into the region */
} req[REQUESTS];

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_x_display_bind_cb_t *bind;
	udi_buf_path_t path;
	udi_mgmt_cb_t *unbind;
	udi_boolean_t accepted;
	int starters;
} region_t;

static region_t *bound;
static unsigned n_hotplugs;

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

/* ---- requests ------------------------------------------------------------------ */

/* The driver gets the unbind after every request that was started before. */
static void
try_unbind(region_t *rg)
{
	int k;

	for (k = 0; k < REQUESTS; k++)
		if (req[k].state == STARTING)
			return;
	udi_x_display_unbind_req(rg->bind);
}

static void
send(udi_cb_t *gcb, udi_buf_t *buf)
{
	region_t *rg = gcb->context;
	const int k = (int)(long)gcb->initiator_context;

	req[k].state = SENT;
	switch (req[k].kind) {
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
	const int k = (int)(long)gcb->initiator_context;

	cb->context = gcb->context;
	cb->initiator_context = gcb->initiator_context;
	udi_memcpy(cb + 1, &req[k].r->gcb + 1, visible_size(req[k].kind));
	if (req[k].kind == UDI_X_DISPLAY_FLUSH_CB_NUM && req[k].data != NULL)
		UDI_BUF_ALLOC(send, cb, (void *)req[k].data, req[k].size,
			      ((region_t *)gcb->context)->path);
	else
		send(cb, NULL);
}

static void
start(udi_cb_t *gcb)
{
	udi_cb_alloc(got_request, gcb,
		     (udi_index_t)req[(int)(long)gcb->initiator_context].kind, gcb->channel);
}

static void
answered(udi_cb_t *gcb, udi_status_t status)
{
	const int k = (int)(long)gcb->initiator_context;

	udi_memcpy(&req[k].r->gcb + 1, gcb + 1, visible_size(req[k].kind));
	if ((req[k].kind == UDI_X_DISPLAY_FLUSH_CB_NUM && req[k].r->flush.data_buf != NULL) ||
	    (req[k].kind == UDI_X_DISPLAY_CONN_CB_NUM && req[k].r->conn.edid_buf != NULL))
		mk_printf("FAIL: qxl client: an answer came with a buffer\n");
	udi_cb_free(gcb);
	req[k].status = status;
	req[k].state = DONE;
}

const udi_x_display_bind_cb_t *
client_bound(void)
{
	return bound != NULL ? bound->bind : NULL;
}

unsigned
client_hotplugs(void)
{
	return n_hotplugs;
}

int
client_send(int k, unsigned kind, request_t *r, const void *data, unsigned long size)
{
	if (bound == NULL || req[k].state != FREE)
		return 0;
	req[k].state = STARTING;
	req[k].kind = kind;
	req[k].r = r;
	req[k].data = data;
	req[k].size = size;
	region_callback(req[k].starter, start);
	return 1;
}

int
client_done(int k, unsigned *status)
{
	if (req[k].state != DONE)
		return 0;
	*status = req[k].status;
	req[k].state = FREE;
	return 1;
}

unsigned
client_call(unsigned kind, request_t *r, const void *data, unsigned long size)
{
	mk_u64 end = mk_ticks + 60000;
	unsigned status;

	if (!client_send(0, kind, r, data, size))
		return CLIENT_LOST;
	while (!client_done(0, &status)) {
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
	if (cb->kind == UDI_X_DISPLAY_EV_HOTPLUG && cb->connector == 0 &&
	    cb->status == UDI_X_DISPLAY_CONNECTED)
		n_hotplugs++;
	else
		mk_printf("FAIL: qxl client: event %d\n", cb->kind);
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
	cb->initiator_context = (void *)(long)rg->starters;
	req[rg->starters++].starter = cb;
	if (rg->starters < REQUESTS) {
		udi_cb_alloc(got_starter, gcb, CB_STARTER, gcb->channel);
		return;
	}
	bound = rg;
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
	region_t *rg = UDI_GCB(cb)->context;

	rg->accepted = st == UDI_OK;
	/* A second display is bound and left alone. */
	if (st != UDI_OK || bound != NULL)
		udi_channel_event_complete(rg->channel, st);
	else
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
	if (op != UDI_DMGMT_UNBIND || !rg->accepted) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rg->unbind = cb;
	if (bound != rg) {
		udi_x_display_unbind_req(rg->bind);
		return;
	}
	bound = NULL;
	try_unbind(rg);
}

static void
cleanup(udi_mgmt_cb_t *cb)
{
	region_t *rg = UDI_GCB(cb)->context;
	int k;

	for (k = 0; k < rg->starters; k++) {
		if (req[k].state == SENT)
			mk_printf("FAIL: qxl client: request %d was not returned\n", k);
		udi_cb_free(req[k].starter);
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
