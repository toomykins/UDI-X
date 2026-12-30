/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The shared udi_x_wdt client behind mk_wdt.h. The kernel and every region run
 * on one thread, so the tests read the unit table directly. */
#ifndef UDI_X_WDT_VERSION
#define UDI_X_WDT_VERSION 0x091
#endif
#include <udi_env.h>
#include <udi_x_wdt.h>
#include "mk.h"
#include "mk_udi.h"
#include "region_callback.h"
#include "mk_wdt.h"

#define WDT_META	1
#define WDT_OPS		1
#define WDT_CB_BIND	1
#define WDT_CB_CTRL	2

#define WAIT_MS		5000
#define STOP_SLOT	MK_WDT_SLOTS	/* for the STOP at unbind */

/* Where a request is. DONE keeps the answer until the test takes it. */
enum { FREE, SENT, DONE };

typedef struct {
	udi_x_wdt_ctrl_cb_t *cb;	/* NULL while the driver has it */
	int state;
	unsigned op, ms;
	struct mk_wdt_result result;
} slot_t;

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_x_wdt_bind_cb_t *bind;
	udi_mgmt_cb_t *unbind;
	struct unit *unit;		/* NULL: refused */
	int ncbs;
} region_t;

/* The answers have to outlive the region. */
typedef struct unit {
	int claimed;			/* by a region, until its cleanup */
	int bound;
	int keep, suspended;
	_udi_dev_node_t *driver;	/* the watchdog's node */
	struct mk_wdt_info info;
	slot_t slot[MK_WDT_SLOTS + 1];
} unit_t;
static unit_t units[MK_WDT_UNITS];

/* env/common/udi_MA_util.c exports it, but no header declares it. */
extern void _udi_sync_devmgmt_req(_udi_dev_node_t *node, _OSDEP_EVENT_T *event,
				  udi_status_t *status, udi_ubit8_t *flags,
				  udi_ubit8_t mgmt_op, udi_ubit8_t parent_ID);

/* ---- mk_wdt.h ----------------------------------------------------------------- */

int
mk_wdt_units(void)
{
	int i, n = 0;

	for (i = 0; i < MK_WDT_UNITS; i++)
		n += units[i].bound;
	return n;
}

static unit_t *
unit_of(int unit)
{
	return unit >= 0 && unit < MK_WDT_UNITS ? &units[unit] : NULL;
}

int
mk_wdt_info(int unit, struct mk_wdt_info *info)
{
	unit_t *u = unit_of(unit);

	if (u == NULL || u->driver == NULL)
		return 0;
	*info = u->info;
	return 1;
}

static void
send(udi_cb_t *gcb)
{
	slot_t *s = gcb->initiator_context;
	udi_x_wdt_ctrl_cb_t *cb = UDI_MCB(gcb, udi_x_wdt_ctrl_cb_t);

	cb->op = (udi_ubit8_t)s->op;
	cb->flags = 0xFF;		/* the driver has to fill these */
	cb->boot_status = 0xFF;
	cb->reserved = 0;
	cb->timeout_ms = s->ms;
	cb->time_left_ms = 0xFFFFFFFFUL;
	s->cb = NULL;
	udi_x_wdt_ctrl_req(cb);
}

int
mk_wdt_start(int unit, int slot, unsigned op, unsigned ms)
{
	unit_t *u = unit_of(unit);
	slot_t *s;

	if (u == NULL || !u->bound || slot < 0 || slot >= MK_WDT_SLOTS)
		return -1;
	s = &u->slot[slot];
	if (s->state != FREE)
		return -1;
	s->state = SENT;
	s->op = op;
	s->ms = ms;
	region_callback(UDI_GCB(s->cb), send);
	return 0;
}

int
mk_wdt_done(int unit, int slot, struct mk_wdt_result *result)
{
	unit_t *u = unit_of(unit);

	if (u == NULL || slot < 0 || slot >= MK_WDT_SLOTS || u->slot[slot].state != DONE)
		return 0;
	*result = u->slot[slot].result;
	u->slot[slot].state = FREE;
	return 1;
}

unsigned
mk_wdt(int unit, unsigned op, unsigned ms, struct mk_wdt_result *result)
{
	mk_u64 end = mk_ticks + WAIT_MS;

	udi_memset(result, 0, sizeof *result);
	if (mk_wdt_start(unit, 0, op, ms) != 0)
		return result->status = MK_WDT_FAILED;
	while (!mk_wdt_done(unit, 0, result)) {
		if (mk_ticks >= end)
			return result->status = MK_WDT_TIMEOUT;
		if (!mk_udi_poll())
			mk_idle();
	}
	return result->status;
}

void
mk_wdt_keep(int unit, int keep)
{
	unit_t *u = unit_of(unit);

	if (u != NULL)
		u->keep = keep;
}

unsigned
mk_wdt_power(int unit, int resume)
{
	unit_t *u = unit_of(unit);
	_OSDEP_EVENT_T event;
	udi_status_t status;
	udi_ubit8_t ack_flags;

	if (u == NULL || !u->bound)
		return MK_WDT_FAILED;
	_OSDEP_EVENT_INIT(&event);
	_udi_sync_devmgmt_req(u->driver, &event, &status, &ack_flags,
			      resume ? UDI_DMGMT_RESUME : UDI_DMGMT_SUSPEND, 0);
	if (resume)
		u->suspended = 0;
	else if (status == UDI_OK)
		u->suspended = 1;
	return status;
}

/* ---- udi_x_wdt client ops ---------------------------------------------------------- */

static void
ctrl_ack(udi_x_wdt_ctrl_cb_t *cb, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;
	slot_t *s = UDI_GCB(cb)->initiator_context;

	s->result.status = status;
	s->result.flags = cb->flags;
	s->result.boot_status = cb->boot_status;
	s->result.timeout_ms = cb->timeout_ms;
	s->result.left_ms = cb->time_left_ms;
	s->cb = cb;
	if (s != &r->unit->slot[STOP_SLOT]) {
		s->state = DONE;
		return;
	}
	if (status != UDI_OK || (cb->flags & UDI_X_WDT_F_RUNNING))
		mk_printf("FAIL: wdtmap: STOP at unbind: status %x, flags %x\n",
			  (unsigned)status, cb->flags);
	udi_x_wdt_unbind_req(r->bind);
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
	r->bind = UDI_MCB(cb->params.parent_bound.bind_cb, udi_x_wdt_bind_cb_t);
	r->bind->meta_version = UDI_X_WDT_VERSION;
	udi_x_wdt_bind_req(r->bind);
}

static void
got_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	region_t *r = gcb->context;
	slot_t *s = &r->unit->slot[r->ncbs++];

	new_cb->context = r;
	new_cb->initiator_context = s;
	s->cb = UDI_MCB(new_cb, udi_x_wdt_ctrl_cb_t);
	if (r->ncbs <= MK_WDT_SLOTS) {
		udi_cb_alloc(got_cb, gcb, WDT_CB_CTRL, gcb->channel);
		return;
	}
	r->unit->bound = 1;
	udi_channel_event_complete(r->channel, UDI_OK);
}

static void
bind_ack(udi_x_wdt_bind_cb_t *cb, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;
	unit_t *u;
	int i;

	for (i = 0; i < MK_WDT_UNITS && units[i].claimed; i++)
		;
	if (status == UDI_OK && i == MK_WDT_UNITS)
		status = UDI_STAT_RESOURCE_UNAVAIL;
	if (status != UDI_OK) {
		udi_channel_event_complete(r->channel, status);
		return;
	}
	u = r->unit = &units[i];
	udi_memset(u, 0, sizeof *u);
	u->claimed = 1;
	u->driver = ((_udi_channel_t *)UDI_GCB(cb)->channel)->chan_region->reg_node->parent_node;
	u->info.max_req = cb->max_req;
	u->info.caps = cb->caps;
	u->info.flags = cb->flags;
	u->info.boot_status = cb->boot_status;
	u->info.min_ms = cb->min_timeout_ms;
	u->info.max_ms = cb->max_timeout_ms;
	u->info.step_ms = cb->step_ms;
	u->info.timeout_ms = cb->timeout_ms;
	udi_cb_alloc(got_cb, UDI_GCB(cb), WDT_CB_CTRL, UDI_GCB(cb)->channel);
}

static void
unbind_ack(udi_x_wdt_bind_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	udi_devmgmt_ack(r->unbind, 0, UDI_OK);
}

/* ---- management ------------------------------------------------------------------- */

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
	unit_t *u = r->unit;
	slot_t *s;

	(void)parent;
	if (op != UDI_DMGMT_UNBIND || u == NULL || !u->bound) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	u->bound = 0;
	r->unbind = cb;
	if (u->keep || u->suspended || !(u->info.caps & UDI_X_WDT_CAP_STOP)) {
		udi_x_wdt_unbind_req(r->bind);
		return;
	}
	s = &u->slot[STOP_SLOT];
	s->op = UDI_X_WDT_STOP;
	send(UDI_GCB(s->cb));
}

/* The driver must have returned every request before unbind_ack. */
static void
cleanup(udi_mgmt_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;
	int i, kept = 0;

	for (i = 0; i < r->ncbs; i++)
		if (r->unit->slot[i].cb != NULL) {
			udi_cb_free(UDI_GCB(r->unit->slot[i].cb));
			r->unit->slot[i].cb = NULL;
		} else
			kept++;
	if (r->unit != NULL)
		r->unit->claimed = 0;
	if (kept != 0)
		mk_printf("FAIL: wdtmap: the driver kept %d requests at unbind\n", kept);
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
	&mgmt, flags, 0, 0, sizeof(region_t), 0, 0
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
