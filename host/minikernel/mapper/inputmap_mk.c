/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#define UDI_X_INPUT_VERSION 0x091
#include <udi.h>
#include <udi_x_input.h>
#include "mk_input.h"

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_x_input_bind_cb_t *bind;
	udi_mgmt_cb_t *unbind;
	unsigned id, keyboard;
} input_region_t;

/* The mapper copies reports before returning the provider's control block.
 * All regions and the reader run on the same thread. */
#define CAPACITY 128
static struct mk_input queue[CAPACITY];
static unsigned head, tail, next_id;
static int lost;

int
mk_input_read(struct mk_input *event)
{
	if (lost)
		return -1;
	if (head == tail)
		return 0;
	*event = queue[head++ % CAPACITY];
	return 1;
}

static void
push(input_region_t *r, enum mk_input_type type, unsigned page, unsigned usage, int value,
     unsigned event_flags)
{
	struct mk_input *e;

	if (tail - head >= CAPACITY || !r->id) {
		lost = 1;
		return;
	}
	e = &queue[tail++ % CAPACITY];
	e->type = type;
	e->id = r->id;
	e->keyboard = r->keyboard;
	e->page = page;
	e->usage = usage;
	e->value = value;
	e->flags = event_flags;
}

static void
remove_device(input_region_t *r)
{
	if (r->id) {
		push(r, MK_REMOVE, 0, 0, 0, 0);
		r->id = 0;
	}
}

static void
channel_event(udi_channel_event_cb_t *cb)
{
	input_region_t *r = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	r->channel = cb;
	r->bind = UDI_MCB(cb->params.parent_bound.bind_cb, udi_x_input_bind_cb_t);
	r->bind->meta_version = UDI_X_INPUT_VERSION;
	udi_x_input_bind_req(r->bind);
}

static void
bind_ack(udi_x_input_bind_cb_t *cb, udi_status_t status)
{
	input_region_t *r = UDI_GCB(cb)->context;
	udi_channel_event_cb_t *event = r->channel;

	r->channel = NULL;
	if (status == UDI_OK) {
		r->id = ++next_id;
		r->keyboard = !!(cb->kinds & UDI_X_INPUT_KIND_KEYBOARD);
		push(r, MK_ATTACH, 0, 0, 0, 0);
	}
	udi_channel_event_complete(event, status);
}

static void
input_event(udi_x_input_event_cb_t *cb)
{
	input_region_t *r = UDI_GCB(cb)->context;
	unsigned i;

	if (cb->count > UDI_X_INPUT_MAX_EVENTS ||
	    (cb->flags & (UDI_X_INPUT_DROPPED | UDI_X_INPUT_STATE_LOST))) {
		lost = 1;
	} else {
		for (i = 0; i < cb->count; i++) {
			udi_x_input_event_t *e = &cb->ev[i];
			push(r, MK_REPORT, e->page, e->usage, e->value, e->flags);
		}
	}
	if (cb->flags & UDI_X_INPUT_GONE)
		remove_device(r);
	udi_x_input_event_res(cb);
}

static void
management(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent)
{
	input_region_t *r = UDI_GCB(cb)->context;

	(void)parent;
	if (op == UDI_DMGMT_UNBIND && r->bind && !r->unbind) {
		r->unbind = cb;
		udi_x_input_unbind_req(r->bind);
		return;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
unbind_ack(udi_x_input_bind_cb_t *cb)
{
	input_region_t *r = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = r->unbind;

	remove_device(r);
	r->unbind = NULL;
	r->bind = NULL;
	udi_cb_free(UDI_GCB(cb));
	udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
cleanup(udi_mgmt_cb_t *cb)
{
	input_region_t *r = UDI_GCB(cb)->context;

	remove_device(r);
	if (r->bind)
		udi_cb_free(UDI_GCB(r->bind));
	udi_final_cleanup_ack(cb);
}

static void usage(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}
static void enumerate(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_enumerate_ack(cb, UDI_ENUMERATE_LEAF, 0);
}
static void ctrl_ack(udi_x_input_ctrl_cb_t *cb, udi_status_t status)
{
	(void)status;
	udi_cb_free(UDI_GCB(cb));
}

static udi_mgmt_ops_t mgmt = { usage, enumerate, management, cleanup };
static udi_x_input_client_ops_t client = {
	channel_event, bind_ack, unbind_ack, ctrl_ack, input_event
};
static udi_ubit8_t flags[5];
static udi_primary_init_t primary = {
	&mgmt, flags, 0, 0, sizeof(input_region_t), 0, 0
};
static udi_ops_init_t ops[] = {
	{1, 1, UDI_X_INPUT_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&client, flags}, {0}
};
static udi_cb_init_t cbs[] = {
	{1, 1, UDI_X_INPUT_BIND_CB_NUM, 0, 0, NULL}, {0}
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
