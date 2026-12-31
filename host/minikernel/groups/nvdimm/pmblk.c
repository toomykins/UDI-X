/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The client behind pmblk.h. Kernel and regions share one thread. */
#define UDI_X_BLK_VERSION 0x091
#include <udi_env.h>
#include <udi_x_blk.h>
#include "mk.h"
#include "mk_udi.h"
#include "region_callback.h"
#include "pmblk.h"

#define META		1
#define OPS		1
#define CB_INFO		1
#define CB_IO		2

enum { FREE, SENT, DONE };

typedef struct {
	udi_x_blk_io_cb_t *cb;		/* NULL while the driver has it */
	int state;
	struct pm_request r;
	unsigned status, done;
} slot_t;

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_x_blk_info_cb_t *info;
	udi_buf_path_t path;
	int unit, ncbs;
} region_t;

struct pm_unit pm[PM_UNITS];
static slot_t slots[PM_UNITS][PM_SLOTS];
static int units, regions;	/* numbers given, and clients that exist */

/* ---- pmblk.h ------------------------------------------------------------- */

static void
send(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_x_blk_io_cb_t *cb = UDI_MCB(gcb, udi_x_blk_io_cb_t);
	slot_t *s = gcb->initiator_context;

	cb->op = (udi_ubit8_t)s->r.op;
	cb->flags = (udi_ubit8_t)s->r.flags;
	cb->reserved = 0;
	cb->lba_lo = s->r.lba;
	cb->lba_hi = s->r.lba_hi;
	cb->count = s->r.count;
	cb->media_gen = s->r.media_gen;
	cb->done = cb->detail = 0;
	cb->data_buf = buf;
	s->cb = NULL;
	udi_x_blk_io_req(cb);
}

static void
start(udi_cb_t *gcb)
{
	region_t *r = gcb->context;
	slot_t *s = gcb->initiator_context;

	if (s->r.op == UDI_X_BLK_OP_WRITE && s->r.len != 0)
		UDI_BUF_ALLOC(send, gcb, s->r.buf, s->r.len, r->path);
	else
		send(gcb, NULL);
}

int
pm_start(int unit, int slot, const struct pm_request *request)
{
	slot_t *s = &slots[unit][slot];

	if (!pm[unit].bound || s->state != FREE)
		return -1;
	s->state = SENT;
	s->r = *request;
	region_callback(UDI_GCB(s->cb), start);
	return 0;
}

int
pm_done(int unit, int slot, unsigned *status, unsigned *blocks)
{
	slot_t *s = &slots[unit][slot];

	if (s->state != DONE)
		return 0;
	s->state = FREE;
	*status = s->status;
	*blocks = s->done;
	return 1;
}

/* ---- udi_x_blk client ops ------------------------------------------------- */

static void
io_ack(udi_x_blk_io_cb_t *cb, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;
	slot_t *s = UDI_GCB(cb)->initiator_context;
	udi_buf_t *buf = cb->data_buf;
	udi_size_t size = buf != NULL ? buf->buf_size : 0;

	if (cb->op != s->r.op || cb->lba_lo != s->r.lba || cb->count != s->r.count ||
	    cb->media_gen != s->r.media_gen || cb->done > cb->count)
		mk_printf("FAIL: pmblk: the driver changed the request\n");
	if (status == UDI_OK && s->r.op == UDI_X_BLK_OP_READ) {
		if (size == (udi_size_t)s->r.count * pm[r->unit].block_size)
			udi_buf_read(buf, 0, size, s->r.buf);
		else
			mk_printf("FAIL: pmblk: %lu bytes for %u blocks\n",
				  (unsigned long)size, s->r.count);
	}
	if (buf != NULL)
		udi_buf_free(buf);
	cb->data_buf = NULL;
	s->status = status;
	s->done = cb->done;
	s->cb = cb;
	s->state = DONE;
}

static void
got_io(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	region_t *r = gcb->context;
	slot_t *s = &slots[r->unit][r->ncbs++];

	new_cb->context = r;
	new_cb->initiator_context = s;
	s->cb = UDI_MCB(new_cb, udi_x_blk_io_cb_t);
	s->cb->data_buf = NULL;
	s->state = FREE;
	if (r->ncbs < PM_SLOTS) {
		udi_cb_alloc(got_io, gcb, CB_IO, gcb->channel);
		return;
	}
	pm[r->unit].bound = 1;
	udi_channel_event_complete(r->channel, UDI_OK);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	region_t *r = gcb->context;

	r->path = path;
	udi_cb_alloc(got_io, gcb, CB_IO, gcb->channel);
}

static void
bind_ack(udi_x_blk_info_cb_t *cb, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;
	struct pm_unit *u = &pm[r->unit];

	if (status != UDI_OK) {
		udi_channel_event_complete(r->channel, status);
		return;
	}
	u->flags = cb->flags;
	u->block_size = cb->block_size;
	u->blocks = cb->blocks_hi ? 0xFFFFFFFFU : cb->blocks_lo;
	u->media_gen = cb->media_gen;
	u->max_transfer = cb->max_transfer;
	u->max_req = cb->max_req;
	udi_memcpy(u->ident, cb->ident, 32);
	udi_buf_path_alloc(got_path, UDI_GCB(cb));
}

static void
info_ack(udi_x_blk_info_cb_t *cb, udi_status_t status)
{
	(void)cb;
	(void)status;
}

static void
event_ind(udi_x_blk_event_cb_t *cb)
{
	mk_printf("FAIL: pmblk: an event, which this driver never sends\n");
	udi_x_blk_event_res(cb);
}

static void
unbind_ack(udi_x_blk_info_cb_t *cb)
{
	udi_devmgmt_ack(UDI_GCB(cb)->initiator_context, 0, UDI_OK);
}

static void
channel_event(udi_channel_event_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND || units == PM_UNITS) {
		udi_channel_event_complete(cb, cb->event != UDI_CHANNEL_BOUND ? UDI_OK :
					   UDI_STAT_CANNOT_BIND);
		return;
	}
	r->unit = units++;
	regions++;
	r->channel = cb;
	r->info = UDI_MCB(cb->params.parent_bound.bind_cb, udi_x_blk_info_cb_t);
	r->info->meta_version = UDI_X_BLK_VERSION;
	r->info->max_req = r->info->n_ind = 0;
	r->info->instance_flags = 0;
	udi_x_blk_bind_req(r->info);
}

/* ---- management ------------------------------------------------------------ */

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

	(void)parent;
	if (op != UDI_DMGMT_UNBIND || r->ncbs == 0) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	pm[r->unit].bound = 0;
	UDI_GCB(r->info)->initiator_context = cb;
	udi_x_blk_unbind_req(r->info);
}

/* The driver must have returned every request before unbind_ack. */
static void
cleanup(udi_mgmt_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;
	slot_t *s;
	int i;

	for (i = 0; i < r->ncbs; i++) {
		s = &slots[r->unit][i];
		if (s->cb != NULL)
			udi_cb_free(UDI_GCB(s->cb));
		else
			mk_printf("FAIL: pmblk: the driver kept request %d\n", i);
		s->cb = NULL;
	}
	if (r->path != UDI_NULL_BUF_PATH)
		udi_buf_path_free(r->path);
	if (r->info != NULL)
		udi_cb_free(UDI_GCB(r->info));
	/* After an unload the next disk is number 0 again. */
	if (r->channel != NULL && --regions == 0)
		units = 0;
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t mgmt = { usage, enumerate, management, cleanup };
static udi_x_blk_client_ops_t client = {
	channel_event, bind_ack, unbind_ack, info_ack, io_ack, event_ind
};
static udi_ubit8_t flags[6];
static udi_primary_init_t primary = {
	&mgmt, flags, 0, 0, sizeof(region_t), 0, 0
};
static udi_ops_init_t ops[] = {
	{OPS, META, UDI_X_BLK_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&client, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{CB_INFO, META, UDI_X_BLK_INFO_CB_NUM, 0, 0, NULL},
	{CB_IO, META, UDI_X_BLK_IO_CB_NUM, 0, 0, NULL},
	{0}
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
