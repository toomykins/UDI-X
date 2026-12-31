/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* See gio_events.h. */

#define UDI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include "gio_events.h"

static void *
rdata_of(udi_cb_t *gcb)
{
	return ((gio_child_chan_t *)gcb->context)->rdata;
}

static void
send(gio_events_t *e)
{
	udi_gio_event_cb_t *cb = e->cb;
	udi_ubit8_t code = 0;

	if (cb == NULL || e->due == 0 || e->unbind != NULL)
		return;
	while (!(e->due >> code & 1))
		code++;
	e->due &= ~(1UL << code);
	e->cb = NULL;
	cb->event_code = code;
	udi_gio_event_ind(cb);
}

void
gio_events_send(gio_events_t *e, udi_ubit8_t code)
{
	e->due |= 1UL << code;
	send(e);
}

udi_boolean_t
gio_events_refuse(gio_events_t *e, gio_children_t *g)
{
	if (e->unbind == NULL)
		return FALSE;
	gio_children_done(g, UDI_STAT_TERMINATED);
	return TRUE;
}

void
gio_events_settle(void *rdata)
{
	gio_events_t *e = gio_events_of(rdata);

	if (e->unbind == NULL || e->stopping || e->cb == NULL ||
	    gio_children_of(rdata)->req != NULL)
		return;
	udi_cb_free(UDI_GCB(e->cb));
	e->cb = NULL;
	e->stopping = TRUE;
	gio_events_quiet(rdata);
}

static void
replied(udi_cb_t *gcb, udi_buf_t *buf)
{
	void *rdata = rdata_of(gcb);
	gio_children_t *g = gio_children_of(rdata);

	g->req->data_buf = buf;
	gio_children_done(g, UDI_OK);
	gio_events_settle(rdata);
}

void
gio_events_reply(void *rdata, const void *bytes, udi_size_t size, udi_buf_path_t path)
{
	udi_gio_xfer_cb_t *cb = gio_children_of(rdata)->req;

	udi_buf_write(replied, UDI_GCB(cb), bytes, size, cb->data_buf, 0,
		      cb->data_buf != NULL ? cb->data_buf->buf_size : 0, path);
}

void
gio_events_stopped(void *rdata)
{
	gio_events_t *e = gio_events_of(rdata);
	udi_gio_bind_cb_t *cb = e->unbind;

	e->unbind = NULL;
	e->stopping = FALSE;
	gio_children_ops.gio_unbind_req_op(cb);
}

/* ---- channel operations -------------------------------------------------------- */

static void
channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	gio_events_t *e = gio_events_of(rdata_of(gcb));

	new_cb->context = gcb->context;
	e->cb = UDI_MCB(new_cb, udi_gio_event_cb_t);
	e->due = 0;
	gio_children_ops.gio_bind_req_op(UDI_MCB(gcb, udi_gio_bind_cb_t));
}

static void
bind_req(udi_gio_bind_cb_t *cb)
{
	void *rdata = rdata_of(UDI_GCB(cb));
	gio_children_t *g = gio_children_of(rdata);

	if (!g->open || g->child[0].bound)
		gio_children_ops.gio_bind_req_op(cb);	/* refuses it */
	else
		udi_cb_alloc(got_cb, UDI_GCB(cb), gio_events_of(rdata)->cb_idx,
			     UDI_GCB(cb)->channel);
}

static void
unbind_req(udi_gio_bind_cb_t *cb)
{
	void *rdata = rdata_of(UDI_GCB(cb));

	gio_events_of(rdata)->unbind = cb;
	gio_events_settle(rdata);
}

static void
xfer_req(udi_gio_xfer_cb_t *cb)
{
	gio_children_ops.gio_xfer_req_op(cb);
}

static void
event_res(udi_gio_event_cb_t *cb)
{
	void *rdata = rdata_of(UDI_GCB(cb));
	gio_events_t *e = gio_events_of(rdata);

	e->cb = cb;
	send(e);
	gio_events_settle(rdata);
}

udi_gio_provider_ops_t gio_events_ops = {
	channel_event_ind, bind_req, unbind_req, xfer_req, event_res
};
