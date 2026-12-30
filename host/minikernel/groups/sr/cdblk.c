/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The client behind cdblk.h. Kernel and regions share one thread. */
#define UDI_X_BLK_VERSION 0x091
#include <udi_env.h>
#include <udi_x_blk.h>
#include "mk.h"
#include "mk_udi.h"
#include "region_callback.h"
#include "cdblk.h"

#define META		1
#define OPS		1
#define CB_INFO		1
#define CB_IO		2

enum { FREE, SENT, DONE };

static struct slot {
	udi_x_blk_io_cb_t *cb;		/* NULL while the driver has it */
	int state;
	unsigned op, lba, count, gen;
	udi_ubit8_t *data;
	unsigned status, detail;
} slots[CD_SLOTS];

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_x_blk_info_cb_t *info;
	udi_buf_path_t path;
	udi_mgmt_cb_t *unbind;
	int ncbs, info_busy, stale;
} region_t;

struct cd_state cd;

/* ---- cdblk.h ------------------------------------------------------------- */

static void
send(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_x_blk_io_cb_t *cb = UDI_MCB(gcb, udi_x_blk_io_cb_t);
	struct slot *s = gcb->initiator_context;

	cb->op = (udi_ubit8_t)s->op;
	cb->flags = 0;
	cb->reserved = 0;
	cb->lba_lo = s->lba;
	cb->lba_hi = 0;
	cb->count = s->count;
	cb->media_gen = s->gen;
	cb->done = cb->detail = 0;
	cb->data_buf = buf;
	s->cb = NULL;
	udi_x_blk_io_req(cb);
}

static void
start(udi_cb_t *gcb)
{
	region_t *r = gcb->context;
	struct slot *s = gcb->initiator_context;

	if (s->op == UDI_X_BLK_OP_WRITE)
		UDI_BUF_ALLOC(send, gcb, s->data, s->count * cd.block_size, r->path);
	else
		send(gcb, NULL);
}

int
cd_start(int slot, unsigned op, unsigned lba, unsigned count, unsigned gen, void *buf)
{
	struct slot *s = &slots[slot];

	if (!cd.bound || s->state != FREE)
		return -1;
	s->state = SENT;
	s->op = op;
	s->lba = lba;
	s->count = count;
	s->gen = gen;
	s->data = buf;
	region_callback(UDI_GCB(s->cb), start);
	return 0;
}

int
cd_done(int slot, unsigned *status, unsigned *detail)
{
	struct slot *s = &slots[slot];

	if (s->state != DONE)
		return 0;
	s->state = FREE;
	*status = s->status;
	*detail = s->detail;
	return 1;
}

int
cd_busy(void)
{
	int i, n = 0;

	for (i = 0; i < CD_SLOTS; i++)
		n += slots[i].state == SENT;
	return n;
}

/* ---- udi_x_blk client ops ------------------------------------------------- */

static void
io_ack(udi_x_blk_io_cb_t *cb, udi_status_t status)
{
	struct slot *s = UDI_GCB(cb)->initiator_context;
	udi_buf_t *buf = cb->data_buf;
	udi_size_t size = buf != NULL ? buf->buf_size : 0;

	if (cb->op != s->op || cb->lba_lo != s->lba || cb->count != s->count ||
	    cb->media_gen != s->gen || (status == UDI_OK && cb->done != s->count))
		mk_printf("FAIL: cdblk: the driver changed the request\n");
	if (status == UDI_OK && s->op == UDI_X_BLK_OP_READ) {
		if (size == (udi_size_t)s->count * cd.block_size)
			udi_buf_read(buf, 0, size, s->data);
		else
			mk_printf("FAIL: cdblk: %lu bytes for %u blocks\n",
				  (unsigned long)size, s->count);
	}
	if (buf != NULL)
		udi_buf_free(buf);
	cb->data_buf = NULL;
	s->status = status;
	s->detail = cb->detail;
	s->cb = cb;
	s->state = DONE;
}

static void
save_info(const udi_x_blk_info_cb_t *cb)
{
	cd.flags = cb->flags;
	cd.block_size = cb->block_size;
	cd.blocks = cb->blocks_hi ? 0xFFFFFFFFU : cb->blocks_lo;
	cd.media_gen = cb->media_gen;
	cd.max_transfer = cb->max_transfer;
	cd.max_req = cb->max_req;
	udi_memcpy(cd.ident, cb->ident, 32);
	cd.ident[32] = 0;
}

static void
refresh(region_t *r)
{
	r->stale = 1;
	cd.fresh = 0;
	if (r->info_busy || r->unbind != NULL)
		return;
	r->stale = 0;
	r->info_busy = 1;
	udi_x_blk_info_req(r->info);
}

static void
info_ack(udi_x_blk_info_cb_t *cb, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;

	r->info_busy = 0;
	if (status == UDI_OK)
		save_info(cb);
	if (r->unbind != NULL) {
		r->info_busy = 1;
		udi_x_blk_unbind_req(cb);
	} else if (r->stale) {
		refresh(r);
	} else {
		cd.fresh = 1;
	}
}

static void
event_ind(udi_x_blk_event_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	if (cb->event == UDI_X_BLK_EV_GONE)
		cd.gone++;
	else
		cd.changed++;
	udi_x_blk_event_res(cb);
	refresh(r);
}

static void
got_io(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	region_t *r = gcb->context;
	struct slot *s = &slots[r->ncbs++];

	new_cb->context = r;
	new_cb->initiator_context = s;
	s->cb = UDI_MCB(new_cb, udi_x_blk_io_cb_t);
	s->cb->data_buf = NULL;
	s->state = FREE;
	if (r->ncbs < CD_SLOTS) {
		udi_cb_alloc(got_io, gcb, CB_IO, gcb->channel);
		return;
	}
	r->info_busy = 0;
	cd.bound = 1;
	cd.fresh = 1;
	if (r->stale)
		refresh(r);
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

	if (status != UDI_OK) {
		udi_channel_event_complete(r->channel, status);
		return;
	}
	save_info(cb);
	udi_buf_path_alloc(got_path, UDI_GCB(cb));
}

static void
unbind_ack(udi_x_blk_info_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	r->info_busy = 0;
	udi_devmgmt_ack(r->unbind, 0, UDI_OK);
}

static void
channel_event(udi_channel_event_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND || cd.bound) {
		udi_channel_event_complete(cb, cb->event != UDI_CHANNEL_BOUND ? UDI_OK :
					   UDI_STAT_CANNOT_BIND);
		return;
	}
	r->channel = cb;
	r->info = UDI_MCB(cb->params.parent_bound.bind_cb, udi_x_blk_info_cb_t);
	r->info->meta_version = UDI_X_BLK_VERSION;
	r->info->max_req = r->info->n_ind = 0;
	r->info->instance_flags = 0;
	r->info_busy = 1;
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
	cd.bound = 0;
	r->unbind = cb;
	if (!r->info_busy) {
		r->info_busy = 1;
		udi_x_blk_unbind_req(r->info);
	}
}

/* The driver must have returned every request before unbind_ack. */
static void
cleanup(udi_mgmt_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;
	int i;

	for (i = 0; i < r->ncbs; i++)
		if (slots[i].cb != NULL) {
			udi_cb_free(UDI_GCB(slots[i].cb));
			slots[i].cb = NULL;
		} else
			mk_printf("FAIL: cdblk: the driver kept request %d\n", i);
	if (r->path != UDI_NULL_BUF_PATH)
		udi_buf_path_free(r->path);
	if (r->info != NULL)
		udi_cb_free(UDI_GCB(r->info));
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
