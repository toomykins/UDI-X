/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_x_input client, serving qt_input.h. */
#define UDI_X_INPUT_VERSION 0x091
#include <udi_env.h>
#include <udi_x_input.h>
#include "region_callback.h"
#include "qt_input.h"

/* env/common/udi_MA_util.c. No header declares it. */
void _udi_sync_devmgmt_req(_udi_dev_node_t *node, _OSDEP_EVENT_T *event, udi_status_t *status,
			   udi_ubit8_t *flags, udi_ubit8_t mgmt_op, udi_ubit8_t parent_ID);

#define IN_META		1
#define IN_OPS		1
#define IN_CB_BIND	1
#define IN_CB_CTRL	2

#define N_CTRL		16
#define N_HELD		16
#define N_EVENTS	1024

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_x_input_bind_cb_t *bind;
	udi_mgmt_cb_t *unbind;
	udi_x_input_ctrl_cb_t *ctrl[N_CTRL];	/* those the driver has not */
	unsigned n_ctrl;
	int returning;		/* a callback on the bind cb is queued */
	int which;
} in_region_t;

/* The host and all regions run on the same thread. */
static struct {
	in_region_t *bound;
	struct qt_input_info info;
	struct qt_input events[N_EVENTS];
	unsigned head, tail, flags;
	int hold;
	udi_x_input_event_cb_t *held[N_HELD];
	unsigned n_held;
	unsigned long status[64];
	unsigned status_head, status_tail;
} dev[2];

/* ---- qt_input.h ------------------------------------------------------- */

const struct qt_input_info *
qt_input_info(enum qt_input_device d)
{
	return dev[d].bound != NULL ? &dev[d].info : NULL;
}

int
qt_input_read(enum qt_input_device d, struct qt_input *event)
{
	if (dev[d].head == dev[d].tail)
		return 0;
	*event = dev[d].events[dev[d].head++ % N_EVENTS];
	return 1;
}

unsigned
qt_input_flags(enum qt_input_device d)
{
	unsigned flags = dev[d].flags;

	dev[d].flags = 0;
	return flags;
}

static void
return_events(int d)
{
	unsigned i, n = dev[d].n_held;
	udi_x_input_event_cb_t *cbs[N_HELD];

	for (i = 0; i < n; i++)
		cbs[i] = dev[d].held[i];
	dev[d].n_held = 0;
	for (i = 0; i < n; i++)
		udi_x_input_event_res(cbs[i]);
}

static void
return_callback(udi_cb_t *gcb)
{
	in_region_t *r = gcb->context;

	r->returning = 0;
	return_events(r->which);
}

void
qt_input_hold(enum qt_input_device d, int hold)
{
	in_region_t *r = dev[d].bound;

	dev[d].hold = hold;
	if (!hold && r != NULL && dev[d].n_held > 0 && !r->returning) {
		r->returning = 1;
		region_callback(UDI_GCB(r->bind), return_callback);
	}
}

unsigned
qt_input_held(enum qt_input_device d)
{
	return dev[d].n_held;
}

static void
send_control(udi_cb_t *gcb)
{
	udi_x_input_ctrl_req(UDI_MCB(gcb, udi_x_input_ctrl_cb_t));
}

int
qt_input_control(enum qt_input_device d, unsigned op, unsigned argument)
{
	in_region_t *r = dev[d].bound;
	udi_x_input_ctrl_cb_t *cb;

	if (r == NULL || r->n_ctrl == 0)
		return -1;
	cb = r->ctrl[--r->n_ctrl];
	cb->op = (udi_ubit8_t)op;
	cb->arg = (udi_ubit8_t)argument;
	cb->reserved = cb->page = cb->usage = 0;
	cb->value = 0;
	region_callback(UDI_GCB(cb), send_control);
	return 0;
}

int
qt_input_controlled(enum qt_input_device d, unsigned long *status)
{
	if (dev[d].status_head == dev[d].status_tail)
		return 0;
	*status = dev[d].status[dev[d].status_head++ % 64];
	return 1;
}

unsigned long
qt_input_power(enum qt_input_device d, int resume)
{
	_udi_channel_t *channel = UDI_GCB(dev[d].bound->bind)->channel;
	_OSDEP_EVENT_T event;
	udi_status_t status;
	udi_ubit8_t ack_flags;

	_OSDEP_EVENT_INIT(&event);
	_udi_sync_devmgmt_req(channel->chan_region->reg_node->parent_node, &event, &status, &ack_flags,
			      resume ? UDI_DMGMT_RESUME : UDI_DMGMT_SUSPEND, 0);
	return status;
}

/* ---- udi_x_input client ops --------------------------------------------- */

static void
channel_event(udi_channel_event_cb_t *cb)
{
	in_region_t *r = UDI_GCB(cb)->context;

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
got_ctrl(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	in_region_t *r = gcb->context;

	new_cb->context = r;
	r->ctrl[r->n_ctrl++] = UDI_MCB(new_cb, udi_x_input_ctrl_cb_t);
	if (r->n_ctrl < N_CTRL) {
		udi_cb_alloc(got_ctrl, gcb, IN_CB_CTRL, gcb->channel);
		return;
	}
	dev[r->which].bound = r;
	udi_channel_event_complete(r->channel, UDI_OK);
}

static void
bind_ack(udi_x_input_bind_cb_t *cb, udi_status_t status)
{
	in_region_t *r = UDI_GCB(cb)->context;
	struct qt_input_info *info;

	r->which = !(cb->kinds & UDI_X_INPUT_KIND_KEYBOARD);
	if (status == UDI_OK && dev[r->which].bound != NULL)
		status = UDI_STAT_CANNOT_BIND;		/* a second one */
	if (status != UDI_OK) {
		udi_channel_event_complete(r->channel, status);
		return;
	}
	info = &dev[r->which].info;
	info->kinds = cb->kinds;
	info->buttons = cb->n_buttons;
	info->leds = cb->leds;
	info->max_requests = cb->max_req;
	info->bus = cb->bus_type;
	udi_cb_alloc(got_ctrl, UDI_GCB(cb), IN_CB_CTRL, UDI_GCB(cb)->channel);
}

static void
input_event(udi_x_input_event_cb_t *cb)
{
	in_region_t *r = UDI_GCB(cb)->context;
	unsigned i;

	udi_assert(cb->count <= UDI_X_INPUT_MAX_EVENTS);
	dev[r->which].flags |= cb->flags;
	for (i = 0; i < cb->count; i++) {
		struct qt_input *e = &dev[r->which].events[dev[r->which].tail++ % N_EVENTS];

		udi_assert(dev[r->which].tail - dev[r->which].head <= N_EVENTS);
		e->page = cb->ev[i].page;
		e->usage = cb->ev[i].usage;
		e->flags = cb->ev[i].flags;
		e->value = cb->ev[i].value;
		e->batch = cb->frame_seq;
	}
	if (dev[r->which].hold && dev[r->which].n_held < N_HELD)
		dev[r->which].held[dev[r->which].n_held++] = cb;
	else
		udi_x_input_event_res(cb);
}

static void
ctrl_ack(udi_x_input_ctrl_cb_t *cb, udi_status_t status)
{
	in_region_t *r = UDI_GCB(cb)->context;

	r->ctrl[r->n_ctrl++] = cb;
	dev[r->which].status[dev[r->which].status_tail++ % 64] = status;
}

static void
unbind_ack(udi_x_input_bind_cb_t *cb)
{
	in_region_t *r = UDI_GCB(cb)->context;

	/* The driver has returned all requests before it lets go. */
	udi_assert(r->n_ctrl == N_CTRL);
	udi_devmgmt_ack(r->unbind, 0, UDI_OK);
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
	in_region_t *r = UDI_GCB(cb)->context;

	(void)parent;
	if (op == UDI_DMGMT_UNBIND && dev[r->which].bound == r) {
		dev[r->which].bound = NULL;
		dev[r->which].hold = 0;
		r->unbind = cb;
		/* Events come back while the driver already waits for them. */
		udi_x_input_unbind_req(r->bind);
		return_events(r->which);
		return;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
cleanup(udi_mgmt_cb_t *cb)
{
	in_region_t *r = UDI_GCB(cb)->context;

	while (r->n_ctrl > 0)
		udi_cb_free(UDI_GCB(r->ctrl[--r->n_ctrl]));
	if (r->bind != NULL)
		udi_cb_free(UDI_GCB(r->bind));
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t mgmt = { usage, enumerate, management, cleanup };
static udi_x_input_client_ops_t client = {
	channel_event, bind_ack, unbind_ack, ctrl_ack, input_event
};
static udi_ubit8_t flags[5];
static udi_primary_init_t primary = {
	&mgmt, flags, 0, 0, sizeof(in_region_t), 0, 0
};
static udi_ops_init_t ops[] = {
	{IN_OPS, IN_META, UDI_X_INPUT_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&client, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{IN_CB_BIND, IN_META, UDI_X_INPUT_BIND_CB_NUM, 0, 0, NULL},
	{IN_CB_CTRL, IN_META, UDI_X_INPUT_CTRL_CB_NUM, 0, 0, NULL},
	{0}
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
