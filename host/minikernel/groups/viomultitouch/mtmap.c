/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

#define UDI_X_INPUT_VERSION 0x091
#include <udi_env.h>
#include <udi_x_input.h>
#include "region_callback.h"
#include "mtmap.h"

#define MT_CB_BIND	1
#define MT_CB_CTRL	2
#define MAX_HELD	16

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_x_input_bind_cb_t *bind;
	udi_x_input_ctrl_cb_t *ctrl;	/* NULL while the driver has it */
	udi_mgmt_cb_t *unbind;
} mt_region_t;

/* The kernel and all regions run on the same thread. */
static mt_region_t *bound;
static struct mt_info info;
static struct mt_batch batch_log[MT_LOG];
static unsigned batches, held;
static udi_x_input_event_cb_t *held_cb[MAX_HELD];
static int hold, leds_status, unbinding;

const struct mt_info *mt_bound(void) { return bound != NULL ? &info : NULL; }
unsigned mt_batches(void) { return batches; }
void mt_clear(void) { batches = 0; }
unsigned mt_held(void) { return held; }
int mt_leds_status(void) { return leds_status; }
int mt_unbinding(void) { return unbinding; }

const struct mt_batch *
mt_batch(unsigned n)
{
	return n < batches && n < MT_LOG ? &batch_log[n] : NULL;
}

/* ---- calls from the kernel, continued in the region --------------------- */

static void
release(udi_cb_t *gcb)
{
	unsigned i, n = held;

	(void)gcb;
	held = 0;
	for (i = 0; i < n; i++)
		udi_x_input_event_res(held_cb[i]);
}

void
mt_hold(int on)
{
	hold = on;
	if (!on && held != 0 && bound != NULL && bound->ctrl != NULL)
		region_callback(UDI_GCB(bound->ctrl), release);
}

static void
send_leds(udi_cb_t *gcb)
{
	mt_region_t *r = gcb->context;
	udi_x_input_ctrl_cb_t *cb = r->ctrl;

	r->ctrl = NULL;
	udi_x_input_ctrl_req(cb);
}

int
mt_set_leds(unsigned bits)
{
	if (bound == NULL || bound->ctrl == NULL)
		return 0;
	leds_status = -1;
	bound->ctrl->op = UDI_X_INPUT_CTRL_SET_LEDS;
	bound->ctrl->arg = (udi_ubit8_t)bits;
	region_callback(UDI_GCB(bound->ctrl), send_leds);
	return 1;
}

/* ---- udi_x_input client ops ---------------------------------------------- */

static void
channel_event(udi_channel_event_cb_t *cb)
{
	mt_region_t *r = UDI_GCB(cb)->context;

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
	mt_region_t *r = gcb->context;

	new_cb->context = r;
	r->ctrl = UDI_MCB(new_cb, udi_x_input_ctrl_cb_t);
	bound = r;
	udi_channel_event_complete(r->channel, UDI_OK);
}

static void
bind_ack(udi_x_input_bind_cb_t *cb, udi_status_t status)
{
	mt_region_t *r = UDI_GCB(cb)->context;

	if (status == UDI_OK && bound != NULL)
		status = UDI_STAT_CANNOT_BIND;		/* one is enough */
	if (status != UDI_OK) {
		udi_channel_event_complete(r->channel, status);
		return;
	}
	info.kinds = cb->kinds;
	info.contacts = cb->max_contacts;
	info.buttons = cb->n_buttons;
	info.leds = cb->leds;
	info.props = cb->props;
	info.bus = cb->bus_type;
	info.vendor = cb->vendor_id;
	info.product = cb->product_id;
	info.version = cb->version;
	info.events = cb->n_ind;
	udi_cb_alloc(got_ctrl, UDI_GCB(cb), MT_CB_CTRL, UDI_GCB(cb)->channel);
}

static void
input_event(udi_x_input_event_cb_t *cb)
{
	unsigned i;

	if (batches < MT_LOG && cb->count <= MT_EVENTS) {
		struct mt_batch *b = &batch_log[batches];

		b->count = cb->count;
		b->flags = cb->flags;
		b->seq = cb->frame_seq;
		for (i = 0; i < cb->count; i++) {
			b->ev[i].page = cb->ev[i].page;
			b->ev[i].usage = cb->ev[i].usage;
			b->ev[i].flags = cb->ev[i].flags;
			b->ev[i].slot = cb->ev[i].slot;
			b->ev[i].value = cb->ev[i].value;
		}
	}
	batches++;
	if (hold && held < MAX_HELD)
		held_cb[held++] = cb;
	else
		udi_x_input_event_res(cb);
}

static void
ctrl_ack(udi_x_input_ctrl_cb_t *cb, udi_status_t status)
{
	mt_region_t *r = UDI_GCB(cb)->context;

	r->ctrl = cb;
	leds_status = (int)status;
}

/* The driver may only answer once it has all its event control blocks. */
static void
unbind_ack(udi_x_input_bind_cb_t *cb)
{
	mt_region_t *r = UDI_GCB(cb)->context;

	bound = NULL;
	unbinding = 0;
	udi_devmgmt_ack(r->unbind, 0, UDI_OK);
}

/* ---- management --------------------------------------------------------- */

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
	mt_region_t *r = UDI_GCB(cb)->context;

	(void)parent;
	if (op == UDI_DMGMT_UNBIND && bound == r) {
		r->unbind = cb;
		unbinding = 1;
		udi_x_input_unbind_req(r->bind);
		return;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
cleanup(udi_mgmt_cb_t *cb)
{
	mt_region_t *r = UDI_GCB(cb)->context;

	if (r->ctrl != NULL)
		udi_cb_free(UDI_GCB(r->ctrl));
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
	&mgmt, flags, 0, 0, sizeof(mt_region_t), 0, 0
};
static udi_ops_init_t ops[] = {
	{1, 1, UDI_X_INPUT_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&client, flags}, {0}
};
static udi_cb_init_t cbs[] = {
	{MT_CB_BIND, 1, UDI_X_INPUT_BIND_CB_NUM, 0, 0, NULL},
	{MT_CB_CTRL, 1, UDI_X_INPUT_CTRL_CB_NUM, 0, 0, NULL},
	{0}
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
