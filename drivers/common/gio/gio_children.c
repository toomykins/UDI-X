/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* See gio_children.h. */

#define UDI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include "gio_children.h"

static udi_gio_xfer_cb_t *
dequeue(gio_child_t *c)
{
	udi_gio_xfer_cb_t *cb = c->q[c->q_head];

	c->q_head = (udi_ubit8_t)((c->q_head + 1) % GIO_CHILDREN_QUEUE);
	c->q_n--;
	return cb;
}

/* The next child with a request, in turns. */
static udi_boolean_t
pick(gio_children_t *g)
{
	udi_ubit32_t i, k;

	for (i = 1; i <= g->n; i++) {
		k = (g->from + i) % g->n;
		if (g->child[k].q_n != 0 &&
		    (g->only == GIO_CHILDREN_ANY || g->only == k)) {
			g->from = k;
			return TRUE;
		}
	}
	return FALSE;
}

/* A request may end before gio_children_start() returns. That comes back here,
 * and the loop goes on with the next. */
static void
next(gio_children_t *g, void *rdata)
{
	if (g->looping)
		return;
	g->looping = TRUE;
	while (g->req == NULL && pick(g)) {
		g->req = dequeue(&g->child[g->from]);
		gio_children_start(rdata);
	}
	g->looping = FALSE;
}

void
gio_children_done(gio_children_t *g, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = g->req;
	void *rdata = ((gio_child_chan_t *)UDI_GCB(cb)->context)->rdata;
	gio_child_t *c = &g->child[g->from];
	udi_gio_bind_cb_t *unbind = c->unbind;

	g->req = NULL;
	c->unbind = NULL;
	if (unbind != NULL)
		st = UDI_STAT_TERMINATED;
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
	if (unbind != NULL) {
		if (g->only == g->from)
			g->only = GIO_CHILDREN_ANY;
		udi_gio_unbind_ack(unbind);
	}
	next(g, rdata);
}

static void
replied(udi_cb_t *gcb, udi_buf_t *buf)
{
	gio_children_t *g =
		gio_children_of(((gio_child_chan_t *)gcb->context)->rdata);

	g->req->data_buf = buf;
	gio_children_done(g, UDI_OK);
}

void
gio_children_reply(gio_children_t *g, const void *bytes, udi_size_t size,
		   udi_buf_path_t path)
{
	udi_buf_t *buf = g->req->data_buf;

	udi_buf_write(replied, UDI_GCB(g->req), bytes, size, buf, 0,
		      buf != NULL ? buf->buf_size : 0, path);
}

/* ---- channel operations -------------------------------------------------------- */

static void
channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
bind_req(udi_gio_bind_cb_t *cb)
{
	gio_child_chan_t *chan = UDI_GCB(cb)->context;
	gio_children_t *g = gio_children_of(chan->rdata);

	if (!g->open || chan->child_ID >= g->n || g->child[chan->child_ID].bound) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	g->child[chan->child_ID].bound = TRUE;
	udi_gio_bind_ack(cb, g->size_lo, g->size_hi, UDI_OK);
}

static void
unbind_req(udi_gio_bind_cb_t *cb)
{
	gio_child_chan_t *chan = UDI_GCB(cb)->context;
	gio_children_t *g = gio_children_of(chan->rdata);
	gio_child_t *c = &g->child[chan->child_ID];

	c->bound = FALSE;
	while (c->q_n > 0)
		udi_gio_xfer_nak(dequeue(c), UDI_STAT_TERMINATED);
	if (g->req != NULL && g->from == chan->child_ID) {
		c->unbind = cb;		/* gio_children_done() answers both */
		return;
	}
	if (g->only == chan->child_ID)
		g->only = GIO_CHILDREN_ANY;
	udi_gio_unbind_ack(cb);
	next(g, chan->rdata);
}

static void
xfer_req(udi_gio_xfer_cb_t *cb)
{
	gio_child_chan_t *chan = UDI_GCB(cb)->context;
	gio_children_t *g = gio_children_of(chan->rdata);
	gio_child_t *c;

	if (!g->open || chan->child_ID >= g->n || !g->child[chan->child_ID].bound) {
		udi_gio_xfer_nak(cb, UDI_STAT_TERMINATED);
		return;
	}
	c = &g->child[chan->child_ID];
	if (c->q_n == GIO_CHILDREN_QUEUE) {
		udi_gio_xfer_nak(cb, UDI_STAT_BUSY);
		return;
	}
	c->q[(c->q_head + c->q_n) % GIO_CHILDREN_QUEUE] = cb;
	c->q_n++;
	next(g, chan->rdata);
}

udi_gio_provider_ops_t gio_children_ops = {
	channel_event_ind, bind_req, unbind_req, xfer_req, udi_gio_event_res_unused
};

/* ---- attributes ------------------------------------------------------------------- */

udi_instance_attr_list_t *
gio_children_string(udi_instance_attr_list_t *a, const char *name, const char *value)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, value);
	a->attr_length = (udi_ubit8_t)(udi_strlen(value) + 1);
	a->attr_type = UDI_ATTR_STRING;
	return a + 1;
}

udi_instance_attr_list_t *
gio_children_ubit32(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t value)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, value);
	a->attr_length = 4;
	a->attr_type = UDI_ATTR_UBIT32;
	return a + 1;
}

udi_instance_attr_list_t *
gio_children_true(udi_instance_attr_list_t *a, const char *name)
{
	udi_strcpy(a->attr_name, name);
	a->attr_value[0] = TRUE;
	a->attr_length = 1;
	a->attr_type = UDI_ATTR_BOOLEAN;
	return a + 1;
}
