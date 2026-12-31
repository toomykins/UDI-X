/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Minimal udi_x_rtc client, serving mk_rtc.h. */
#define UDI_X_RTC_VERSION 0x091
#include <udi_env.h>
#include <udi_x_rtc.h>
#include "region_callback.h"
#include "mk_rtc.h"

#define RTC_META	1
#define RTC_OPS		1
#define RTC_CB_BIND	1
#define RTC_CB_TIME	2

/* The PC test needs an alarm that is reported while running. host/qtest also
 * tests clocks without one. */
#ifdef RTCMAP_ANY
#define NEEDED	0
#else
#define NEEDED	(UDI_X_RTC_CAP_ALARM | UDI_X_RTC_CAP_ALARM_IRQ)
#endif

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_x_rtc_bind_cb_t *bind;
	udi_x_rtc_time_cb_t *req;	/* NULL while the driver has it */
	udi_mgmt_cb_t *unbind;
} rtc_region_t;

/* The kernel and all regions run on the same thread. */
static rtc_region_t *bound;
static struct {
	enum mk_rtc_op op;
	int busy, done;
	struct mk_rtc_time time;
	struct mk_rtc_result result;
} io;
static struct mk_rtc_result last_event;
static unsigned n_events;

/* All are allocated before the first is sent. */
static struct {
	unsigned count, allocated;
	udi_x_rtc_time_cb_t *cb[MK_RTC_BURST_MAX];
	struct mk_rtc_burst result;
} burst;

/* ---- mk_rtc.h --------------------------------------------------------- */

static void
start(udi_cb_t *gcb)
{
	static const udi_ubit8_t codes[] = {
		UDI_X_RTC_GET_TIME, UDI_X_RTC_SET_TIME, UDI_X_RTC_GET_ALARM, UDI_X_RTC_SET_ALARM,
		UDI_X_RTC_ALARM_OFF
	};
	rtc_region_t *r = gcb->context;
	udi_x_rtc_time_cb_t *cb = UDI_MCB(gcb, udi_x_rtc_time_cb_t);

	cb->op = codes[io.op];
	cb->flags = 0;
	cb->reserved = 0;
	cb->time.year = (udi_ubit16_t)io.time.year;
	cb->time.month = (udi_ubit8_t)io.time.month;
	cb->time.day = (udi_ubit8_t)io.time.day;
	cb->time.hour = (udi_ubit8_t)io.time.hour;
	cb->time.min = (udi_ubit8_t)io.time.min;
	cb->time.sec = (udi_ubit8_t)io.time.sec;
	cb->time.wday = UDI_X_RTC_ANY;
	cb->time.msec = 0;
	r->req = NULL;
	udi_x_rtc_time_req(cb);
}

int
mk_rtc_ready(void)
{
	return bound != NULL && bound->req != NULL && !io.busy;
}

int
mk_rtc_start(enum mk_rtc_op op, const struct mk_rtc_time *t)
{
	if (!mk_rtc_ready())
		return -1;
	if (t != NULL)
		io.time = *t;
	else
		udi_memset(&io.time, 0, sizeof io.time);
	io.op = op;
	io.busy = 1;
	io.done = 0;
	region_callback(UDI_GCB(bound->req), start);
	return 0;
}

int
mk_rtc_done(struct mk_rtc_result *result)
{
	if (!io.busy || !io.done)
		return 0;
	*result = io.result;
	io.busy = 0;
	return 1;
}

static void
burst_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_x_rtc_time_cb_t *cb = UDI_MCB(new_cb, udi_x_rtc_time_cb_t);
	unsigned i;

	new_cb->context = gcb->context;
	new_cb->initiator_context = &burst;
	cb->op = UDI_X_RTC_GET_TIME;
	cb->flags = 0;
	cb->reserved = 0;
	burst.cb[burst.allocated] = cb;
	if (++burst.allocated < burst.count) {
		udi_cb_alloc(burst_got, gcb, RTC_CB_TIME, gcb->channel);
		return;
	}
	for (i = 0; i < burst.count; i++) {
		burst.result.sent++;
		udi_x_rtc_time_req(burst.cb[i]);
	}
}

static void
burst_alloc(udi_cb_t *gcb)
{
	udi_cb_alloc(burst_got, gcb, RTC_CB_TIME, gcb->channel);
}

int
mk_rtc_burst_start(unsigned count)
{
	const struct mk_rtc_burst *b = &burst.result;

	if (bound == NULL || count == 0 || count > MK_RTC_BURST_MAX ||
	    b->ok + b->busy + b->terminated + b->other != burst.count)
		return -1;
	udi_memset(&burst, 0, sizeof burst);
	burst.count = count;
	region_callback(UDI_GCB(bound->bind), burst_alloc);
	return 0;
}

void
mk_rtc_burst_result(struct mk_rtc_burst *result)
{
	*result = burst.result;
}

unsigned
mk_rtc_events(struct mk_rtc_result *last)
{
	*last = last_event;
	return n_events;
}

/* ---- udi_x_rtc client ops ---------------------------------------------- */

static void
save(struct mk_rtc_result *to, const udi_x_rtc_time_t *t, udi_ubit8_t rtc_flags,
     int ok, udi_status_t status)
{
	to->ok = ok;
	to->status = status;
	to->invalid = (rtc_flags & UDI_X_RTC_F_INVALID) != 0;
	to->armed = (rtc_flags & UDI_X_RTC_F_ALARM_ON) != 0;
	to->time.year = t->year;
	to->time.month = t->month;
	to->time.day = t->day;
	to->time.hour = t->hour;
	to->time.min = t->min;
	to->time.sec = t->sec;
	to->time.wday = t->wday;
	to->msec = t->msec;
}

static void
time_ack(udi_x_rtc_time_cb_t *cb, udi_status_t status)
{
	rtc_region_t *r = UDI_GCB(cb)->context;

	if (UDI_GCB(cb)->initiator_context == &burst) {
		if (status == UDI_OK)
			burst.result.ok++;
		else if (status == UDI_STAT_BUSY)
			burst.result.busy++;
		else if (status == UDI_STAT_TERMINATED)
			burst.result.terminated++;
		else
			burst.result.other++;
		udi_cb_free(UDI_GCB(cb));
		return;
	}
	save(&io.result, &cb->time, cb->flags, status == UDI_OK, status);
	io.result.events = n_events;
	r->req = cb;
	io.done = 1;
}

static void
event_ind(udi_x_rtc_event_cb_t *cb)
{
	save(&last_event, &cb->time, cb->flags, cb->kind == UDI_X_RTC_EV_ALARM, UDI_OK);
	n_events++;
	udi_x_rtc_event_res(cb);
}

static void
channel_event(udi_channel_event_cb_t *cb)
{
	rtc_region_t *r = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	r->channel = cb;
	r->bind = UDI_MCB(cb->params.parent_bound.bind_cb, udi_x_rtc_bind_cb_t);
	r->bind->meta_version = UDI_X_RTC_VERSION;
	udi_x_rtc_bind_req(r->bind);
}

static void
got_req(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rtc_region_t *r = gcb->context;

	new_cb->context = r;
	r->req = UDI_MCB(new_cb, udi_x_rtc_time_cb_t);
	bound = r;
	udi_channel_event_complete(r->channel, UDI_OK);
}

static void
bind_ack(udi_x_rtc_bind_cb_t *cb, udi_status_t status)
{
	rtc_region_t *r = UDI_GCB(cb)->context;

	if (status == UDI_OK && (bound != NULL || (cb->caps & NEEDED) != NEEDED))
		status = UDI_STAT_CANNOT_BIND;
	if (status != UDI_OK) {
		udi_channel_event_complete(r->channel, status);
		return;
	}
	udi_cb_alloc(got_req, UDI_GCB(cb), RTC_CB_TIME, UDI_GCB(cb)->channel);
}

static void
unbind_ack(udi_x_rtc_bind_cb_t *cb)
{
	rtc_region_t *r = UDI_GCB(cb)->context;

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
	rtc_region_t *r = UDI_GCB(cb)->context;

	(void)parent;
	if (op == UDI_DMGMT_UNBIND && bound == r) {
		bound = NULL;
		r->unbind = cb;
		udi_x_rtc_unbind_req(r->bind);
		return;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
cleanup(udi_mgmt_cb_t *cb)
{
	rtc_region_t *r = UDI_GCB(cb)->context;

	if (r->req != NULL)
		udi_cb_free(UDI_GCB(r->req));
	if (r->bind != NULL)
		udi_cb_free(UDI_GCB(r->bind));
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t mgmt = { usage, enumerate, management, cleanup };
static udi_x_rtc_client_ops_t client = {
	channel_event, bind_ack, unbind_ack, time_ack, event_ind
};
static udi_ubit8_t flags[5];
static udi_primary_init_t primary = {
	&mgmt, flags, 0, 0, sizeof(rtc_region_t), 0, 0
};
static udi_ops_init_t ops[] = {
	{RTC_OPS, RTC_META, UDI_X_RTC_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&client, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{RTC_CB_BIND, RTC_META, UDI_X_RTC_BIND_CB_NUM, 0, 0, NULL},
	{RTC_CB_TIME, RTC_META, UDI_X_RTC_TIME_CB_NUM, 0, 0, NULL},
	{0}
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
