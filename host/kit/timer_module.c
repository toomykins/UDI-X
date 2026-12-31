/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The smallest UDI driver that can start a timer: it has no device and no parent. The
 * check of stage 2 uses it, so that the time is tried as real drivers use it. */
#include "kit.h"
#include "region_callback.h"

#define TIMER_CB	1

typedef struct {
	udi_init_context_t init;
	udi_usage_cb_t *usage;
	udi_cb_t *cb;
} region_t;

static region_t *region;
static unsigned wanted;			/* ms */
static int done = 1;

static void
expired(udi_cb_t *cb)
{
	(void)cb;
	done = 1;
}

static void
start(udi_cb_t *cb)
{
	udi_time_t time;

	time.seconds = wanted / 1000;
	time.nanoseconds = wanted % 1000 * 1000000;
	udi_timer_start(expired, cb, time);
}

void
kit_timer_start(unsigned milliseconds)
{
	if (region == NULL || region->cb == NULL || !done)
		kit_stop("the kit's timer driver did not start");
	wanted = milliseconds;
	done = 0;
	region_callback(region->cb, start);
}

int kit_timer_done(void) { return done; }

static void
got_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	region_t *r = gcb->context;

	r->cb = new_cb;
	region = r;
	udi_usage_res(r->usage);
}

static void
usage(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	region_t *r = UDI_GCB(cb)->context;

	(void)level;
	cb->trace_mask = 0;
	if (r->cb != NULL) {
		udi_usage_res(cb);
		return;
	}
	r->usage = cb;
	udi_cb_alloc(got_cb, UDI_GCB(cb), TIMER_CB, UDI_GCB(cb)->channel);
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
	(void)op;
	(void)parent;
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
cleanup(udi_mgmt_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	if (r->cb != NULL)
		udi_cb_free(r->cb);
	region = NULL;
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t operations = { usage, enumerate, management, cleanup };
static udi_ubit8_t flags[4];
static udi_primary_init_t primary = { &operations, flags, 0, 0, sizeof(region_t), 0, 0 };
static udi_ops_init_t no_ops[] = { {0} };
static udi_cb_init_t no_cbs[] = { {0} };
static udi_gcb_init_t cbs[] = { { TIMER_CB, 0 }, {0} };
udi_init_t udi_init_info = { &primary, NULL, no_ops, no_cbs, cbs, NULL };
