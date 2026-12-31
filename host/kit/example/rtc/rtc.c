/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * An example of an adapter: a small UDI module that uses a driver of another class, here a
 * clock, and one simple function for the kernel. Copy it to begin your own. For a class that
 * sends by itself, as a keyboard does, copy ../keys instead.
 *
 * The driver and this module talk through control blocks. A request goes to the driver with
 * one, and the driver gives it back with the answer, in time_ack(). This module has one, so
 * there is one request at a time.
 */
#define UDI_X_RTC_VERSION 0x091
#include "kit.h"
#include <udi_x_rtc.h>
#include "region_callback.h"
#include "kit_rtc.h"

#define META		1	/* "meta 1" in udiprops.txt */
#define OPS		1	/* "parent_bind_ops 1 0 1 1" there: these ops, ... */
#define CB_BIND		1	/* ... and this control block */
#define CB_TIME		2

struct region {				/* the memory of this module. UDI clears it */
	udi_init_context_t init;
	udi_channel_event_cb_t *event;
	udi_x_rtc_bind_cb_t *bind;
	udi_x_rtc_time_cb_t *request;
	udi_mgmt_cb_t *unbind;
};

static struct region *clock;		/* the first clock with a driver, or NULL */
static struct { int done, result; struct kit_rtc_time time; } answer;

/* ---- for the kernel ---- */

/* This runs inside the module, where a request may be sent. */
static void
ask(udi_cb_t *gcb)
{
	udi_x_rtc_time_cb_t *cb = UDI_MCB(gcb, udi_x_rtc_time_cb_t);

	cb->op = UDI_X_RTC_GET_TIME;
	cb->flags = 0;
	cb->reserved = 0;
	udi_x_rtc_time_req(cb);
}

int
kit_rtc_read(struct kit_rtc_time *time)
{
	int result = KIT_NONE;

	kit_enter("kit_rtc_read");
	if (clock != NULL) {
		answer.done = 0;
		region_callback(UDI_GCB(clock->request), ask);
		kit_wait_begin("the clock");
		while (!answer.done)
			kit_wait_turn();
		result = answer.result;
		*time = answer.time;
	}
	kit_leave();
	return result;
}

/* ---- what the driver calls ---- */

static void
time_ack(udi_x_rtc_time_cb_t *cb, udi_status_t status)
{
	answer.result = status != UDI_OK || (cb->flags & UDI_X_RTC_F_INVALID) ? KIT_FAILED : 0;
	answer.time.year = cb->time.year;
	answer.time.month = cb->time.month;
	answer.time.day = cb->time.day;
	answer.time.hour = cb->time.hour;
	answer.time.minute = cb->time.min;
	answer.time.second = cb->time.sec;
	answer.done = 1;
}

static void event_ind(udi_x_rtc_event_cb_t *cb) { udi_x_rtc_event_res(cb); }	/* an alarm */

/* The start: the channel to the driver is there, so say hello, and take a control block. */
static void
channel_event(udi_channel_event_cb_t *cb)
{
	struct region *r = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	r->event = cb;
	r->bind = UDI_MCB(cb->params.parent_bound.bind_cb, udi_x_rtc_bind_cb_t);
	r->bind->meta_version = UDI_X_RTC_VERSION;
	udi_x_rtc_bind_req(r->bind);
}

static void
got_request(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	struct region *r = gcb->context;

	new_cb->context = r;
	r->request = UDI_MCB(new_cb, udi_x_rtc_time_cb_t);
	clock = r;
	udi_channel_event_complete(r->event, UDI_OK);
}

static void
bind_ack(udi_x_rtc_bind_cb_t *cb, udi_status_t status)
{
	struct region *r = UDI_GCB(cb)->context;

	if (status == UDI_OK && clock != NULL)
		status = UDI_STAT_CANNOT_BIND;		/* one is enough here */
	if (status != UDI_OK)
		udi_channel_event_complete(r->event, status);
	else
		udi_cb_alloc(got_request, UDI_GCB(cb), CB_TIME, UDI_GCB(cb)->channel);
}

static void
unbind_ack(udi_x_rtc_bind_cb_t *cb)
{
	struct region *r = UDI_GCB(cb)->context;

	udi_devmgmt_ack(r->unbind, 0, UDI_OK);
}

/* ---- what the environment calls ---- */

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
	udi_enumerate_ack(cb, UDI_ENUMERATE_LEAF, 0);	/* nothing is behind this module */
}

static void
management(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent)
{
	struct region *r = UDI_GCB(cb)->context;

	(void)parent;
	if (op == UDI_DMGMT_UNBIND && clock == r) {
		clock = NULL;
		r->unbind = cb;
		udi_x_rtc_unbind_req(r->bind);
	} else
		udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
cleanup(udi_mgmt_cb_t *cb)
{
	struct region *r = UDI_GCB(cb)->context;

	if (r->request != NULL)
		udi_cb_free(UDI_GCB(r->request));
	if (r->bind != NULL)
		udi_cb_free(UDI_GCB(r->bind));
	udi_final_cleanup_ack(cb);
}

/* ---- the tables that UDI starts a module with ---- */

static udi_mgmt_ops_t mgmt = { usage, enumerate, management, cleanup };
static udi_x_rtc_client_ops_t client = { channel_event, bind_ack, unbind_ack, time_ack, event_ind };
/* At least one for each function in either table. 0: nothing special. */
static udi_ubit8_t flags[(sizeof mgmt + sizeof client) / sizeof client.channel_event_ind_op];
static udi_primary_init_t primary = { &mgmt, flags, 0, 0, sizeof(struct region), 0, 0 };
static udi_ops_init_t ops[] = {
	{ OPS, META, UDI_X_RTC_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&client, flags },
	{ 0 }
};
/* Only the control blocks that this module makes itself. The driver makes those of events. */
static udi_cb_init_t cbs[] = {
	{ CB_BIND, META, UDI_X_RTC_BIND_CB_NUM, 0, 0, NULL },
	{ CB_TIME, META, UDI_X_RTC_TIME_CB_NUM, 0, 0, NULL },
	{ 0 }
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
