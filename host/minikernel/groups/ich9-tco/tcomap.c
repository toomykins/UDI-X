/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Minimal udi_x_wdt client, serving tcomap.h. */
#define UDI_X_WDT_VERSION 0x091
#include <udi_env.h>
#include <udi_x_wdt.h>
#include <udi_std_sprops.h>
#include "mk_modules.h"
#include "region_callback.h"
#include "tcomap.h"

#define WDT_META	1
#define WDT_OPS		1
#define WDT_CB_BIND	1
#define WDT_CB_CTRL	2

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_x_wdt_bind_cb_t *bind;
	udi_x_wdt_ctrl_cb_t *req[TCO_SLOTS];	/* NULL while the driver has it */
	int n_req;
	udi_mgmt_cb_t *unbind;
} wdt_region_t;

/* env/common/udi_MA_util.c exports it, but no header declares it. */
extern void _udi_sync_devmgmt_req(_udi_dev_node_t *node, _OSDEP_EVENT_T *event,
				  udi_status_t *status, udi_ubit8_t *flags,
				  udi_ubit8_t mgmt_op, udi_ubit8_t parent_ID);

/* The kernel and all regions run on the same thread. */
static wdt_region_t *bound;
static struct tco_info info;
static struct {
	int busy, done;
	unsigned op, ms;
	struct tco_result result;
} io[TCO_SLOTS];

/* ---- tcomap.h --------------------------------------------------------- */

int
tco_info(struct tco_info *to)
{
	*to = info;
	return bound != NULL;
}

static void
send(udi_cb_t *gcb)
{
	wdt_region_t *r = gcb->context;
	udi_x_wdt_ctrl_cb_t *cb = UDI_MCB(gcb, udi_x_wdt_ctrl_cb_t);
	int i;

	for (i = 0; r->req[i] != cb; i++)
		;
	r->req[i] = NULL;
	cb->op = (udi_ubit8_t)io[i].op;
	cb->flags = 0xFF;		/* the driver has to fill these */
	cb->boot_status = 0xFF;
	cb->reserved = 0;
	cb->timeout_ms = io[i].ms;
	cb->time_left_ms = 0xFFFFFFFF;
	gcb->initiator_context = &io[i];
	udi_x_wdt_ctrl_req(cb);
}

int
tco_start(int slot, unsigned op, unsigned ms)
{
	if (bound == NULL || io[slot].busy || bound->req[slot] == NULL)
		return -1;
	io[slot].op = op;
	io[slot].ms = ms;
	io[slot].busy = 1;
	io[slot].done = 0;
	region_callback(UDI_GCB(bound->req[slot]), send);
	return 0;
}

int
tco_done(int slot, struct tco_result *result)
{
	if (!io[slot].busy || !io[slot].done)
		return 0;
	*result = io[slot].result;
	io[slot].busy = 0;
	return 1;
}

unsigned
tco_power(int resume)
{
	_udi_driver_t *drv = _udi_driver_lookup_by_name("udi_itco");
	_OSDEP_EVENT_T event;
	udi_status_t status;
	udi_ubit8_t ack_flags;

	_OSDEP_EVENT_INIT(&event);
	_udi_sync_devmgmt_req(UDI_BASE_STRUCT(UDI_FIRST_ELEMENT(&drv->node_list),
					      _udi_dev_node_t, drv_node_list),
			      &event, &status, &ack_flags,
			      resume ? UDI_DMGMT_RESUME : UDI_DMGMT_SUSPEND, 0);
	return status;
}

unsigned
tco_reload(void)
{
	const mk_module_t *m = mk_modules;
	_OSDEP_DRIVER_T props;

	_udi_MA_destroy_driver_by_name("udi_itco");
	while (udi_strcmp(m->name, "udi_itco") != 0)
		m++;
	props.sprops = udi_std_sprops_parse((char *)m->sprops, (int)m->sprops_len, NULL);
	return _udi_MA_install_driver(_udi_MA_driver_load(m->name, (udi_init_t *)m->info,
							  props));
}

/* ---- udi_x_wdt client ops ---------------------------------------------- */

static void
ctrl_ack(udi_x_wdt_ctrl_cb_t *cb, udi_status_t status)
{
	wdt_region_t *r = UDI_GCB(cb)->context;
	int i;

	for (i = 0; UDI_GCB(cb)->initiator_context != &io[i]; i++)
		;
	_OSDEP_ASSERT(io[i].busy && !io[i].done);	/* one answer each */
	io[i].result.status = status;
	io[i].result.flags = cb->flags;
	io[i].result.boot_status = cb->boot_status;
	io[i].result.timeout_ms = cb->timeout_ms;
	io[i].result.left_ms = cb->time_left_ms;
	io[i].done = 1;
	r->req[i] = cb;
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
got_req(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	wdt_region_t *r = gcb->context;

	new_cb->context = r;
	r->req[r->n_req++] = UDI_MCB(new_cb, udi_x_wdt_ctrl_cb_t);
	if (r->n_req < TCO_SLOTS) {
		udi_cb_alloc(got_req, gcb, WDT_CB_CTRL, gcb->channel);
		return;
	}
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
	info.max_req = cb->max_req;
	info.caps = cb->caps;
	info.flags = cb->flags;
	info.boot_status = cb->boot_status;
	info.min_ms = cb->min_timeout_ms;
	info.max_ms = cb->max_timeout_ms;
	info.step_ms = cb->step_ms;
	info.timeout_ms = cb->timeout_ms;
	udi_cb_alloc(got_req, UDI_GCB(cb), WDT_CB_CTRL, UDI_GCB(cb)->channel);
}

static void
unbind_ack(udi_x_wdt_bind_cb_t *cb)
{
	wdt_region_t *r = UDI_GCB(cb)->context;
	int i;

	for (i = 0; i < r->n_req; i++)
		_OSDEP_ASSERT(r->req[i] != NULL);	/* the driver kept none */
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
	int i;

	for (i = 0; i < r->n_req; i++)
		udi_cb_free(UDI_GCB(r->req[i]));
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
