/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Minimal udi_x_wdt client, serving qt_wdt.h. */
#define UDI_X_WDT_VERSION 0x091
#include <udi_env.h>
#include <udi_x_wdt.h>
#include "region_callback.h"
#include "qt_wdt.h"

#define WDT_META	1
#define WDT_OPS		1
#define WDT_CB_BIND	1
#define WDT_CB_CTRL	2

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_x_wdt_bind_cb_t *bind;
	udi_x_wdt_ctrl_cb_t *ctrl;	/* NULL while the driver has it */
	udi_mgmt_cb_t *unbind;
} wdt_region_t;

/* The host and all regions run on the same thread. */
static wdt_region_t *bound;
static struct qt_wdt_info info;
static struct {
	unsigned op, timeout_ms;
	int busy, done;
	struct qt_wdt_state state;
} io;

/* ---- qt_wdt.h --------------------------------------------------------- */

const struct qt_wdt_info *
qt_wdt_info(void)
{
	return bound != NULL ? &info : NULL;
}

static void
start(udi_cb_t *gcb)
{
	wdt_region_t *r = gcb->context;
	udi_x_wdt_ctrl_cb_t *cb = UDI_MCB(gcb, udi_x_wdt_ctrl_cb_t);

	cb->op = (udi_ubit8_t)io.op;
	cb->flags = cb->boot_status = cb->reserved = 0;
	cb->timeout_ms = io.timeout_ms;
	cb->time_left_ms = 0;
	r->ctrl = NULL;
	udi_x_wdt_ctrl_req(cb);
}

int
qt_wdt_start(unsigned op, unsigned timeout_ms)
{
	if (bound == NULL || bound->ctrl == NULL || io.busy)
		return -1;
	io.op = op;
	io.timeout_ms = timeout_ms;
	io.busy = 1;
	io.done = 0;
	region_callback(UDI_GCB(bound->ctrl), start);
	return 0;
}

int
qt_wdt_done(struct qt_wdt_state *state)
{
	if (!io.busy || !io.done)
		return 0;
	*state = io.state;
	io.busy = 0;
	return 1;
}

/* ---- udi_x_wdt client ops ---------------------------------------------- */

static void
ctrl_ack(udi_x_wdt_ctrl_cb_t *cb, udi_status_t status)
{
	wdt_region_t *r = UDI_GCB(cb)->context;

	io.state.status = status;
	io.state.running = (cb->flags & UDI_X_WDT_F_RUNNING) != 0;
	io.state.timeout_ms = cb->timeout_ms;
	io.state.left_ms = cb->flags & UDI_X_WDT_F_TIME_LEFT ? (int)cb->time_left_ms : -1;
	io.state.boot_status = cb->boot_status;
	r->ctrl = cb;
	io.done = 1;
}

static void
channel_event(udi_channel_event_cb_t *cb)
{
	wdt_region_t *r = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	r->channel = cb;
	r->bind = UDI_MCB(cb->params.parent_bound.bind_cb, udi_x_wdt_bind_cb_t);
	r->bind->meta_version = UDI_X_WDT_VERSION;
	udi_x_wdt_bind_req(r->bind);
}

static void
got_ctrl(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	wdt_region_t *r = gcb->context;

	new_cb->context = r;
	r->ctrl = UDI_MCB(new_cb, udi_x_wdt_ctrl_cb_t);
	bound = r;
	udi_channel_event_complete(r->channel, UDI_OK);
}

static void
bind_ack(udi_x_wdt_bind_cb_t *cb, udi_status_t status)
{
	wdt_region_t *r = UDI_GCB(cb)->context;

	if (status == UDI_OK && bound != NULL)
		status = UDI_STAT_CANNOT_BIND;
	if (status != UDI_OK) {
		udi_channel_event_complete(r->channel, status);
		return;
	}
	info.caps = cb->caps;
	info.min_ms = cb->min_timeout_ms;
	info.max_ms = cb->max_timeout_ms;
	info.step_ms = cb->step_ms;
	info.running = (cb->flags & UDI_X_WDT_F_RUNNING) != 0;
	info.boot_status = cb->boot_status;
	udi_cb_alloc(got_ctrl, UDI_GCB(cb), WDT_CB_CTRL, UDI_GCB(cb)->channel);
}

static void
unbind_ack(udi_x_wdt_bind_cb_t *cb)
{
	wdt_region_t *r = UDI_GCB(cb)->context;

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
	wdt_region_t *r = UDI_GCB(cb)->context;

	(void)parent;
	if (op == UDI_DMGMT_UNBIND && bound == r) {
		bound = NULL;
		r->unbind = cb;
		udi_x_wdt_unbind_req(r->bind);
		return;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
cleanup(udi_mgmt_cb_t *cb)
{
	wdt_region_t *r = UDI_GCB(cb)->context;

	if (r->ctrl != NULL)
		udi_cb_free(UDI_GCB(r->ctrl));
	if (r->bind != NULL)
		udi_cb_free(UDI_GCB(r->bind));
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t mgmt = { usage, enumerate, management, cleanup };
static udi_x_wdt_client_ops_t client = {
	channel_event, bind_ack, unbind_ack, ctrl_ack
};
static udi_ubit8_t flags[4];
static udi_primary_init_t primary = {
	&mgmt, flags, 0, 0, sizeof(wdt_region_t), 0, 0
};
static udi_ops_init_t ops[] = {
	{WDT_OPS, WDT_META, UDI_X_WDT_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&client, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{WDT_CB_BIND, WDT_META, UDI_X_WDT_BIND_CB_NUM, 0, 0, NULL},
	{WDT_CB_CTRL, WDT_META, UDI_X_WDT_CTRL_CB_NUM, 0, 0, NULL},
	{0}
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
