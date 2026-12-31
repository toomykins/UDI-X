/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The udi_x_blk client of this group, see fdmap.h. The kernel and all regions
 * run on one thread. */
#define UDI_X_BLK_VERSION 0x091
#include <udi_env.h>
#include <udi_x_blk.h>
#include "mk.h"
#include "mk_udi.h"
#include "region_callback.h"
#include "fdmap.h"

#define CB_INFO		1
#define CB_IO		2

typedef struct {
	udi_x_blk_io_cb_t *cb;
	struct fd_io	io;
	int		busy;
	unsigned	status;
	mk_u32		blocks;
} slot_t;

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_x_blk_info_cb_t *info;
	udi_buf_path_t	path;
	udi_mgmt_cb_t	*unbind;
	int		bound, asking, unit;
	unsigned	ask_status, slots;
} region_t;

/* Outlives the region, so that the test sees what the unbind brought back. */
static struct {
	region_t	*r;
	struct fd_info	info;
	slot_t		slot[FD_SLOTS];
	unsigned	events;
} units[FD_UNITS];
static unsigned kept;

/* ---- for the test ---------------------------------------------------------- */

int
fd_info(int unit, struct fd_info *info)
{
	*info = units[unit].info;
	return units[unit].r != NULL;
}

static void
ask(udi_cb_t *gcb)
{
	udi_x_blk_info_req(UDI_MCB(gcb, udi_x_blk_info_cb_t));
}

unsigned
fd_ask(int unit, struct fd_info *info, unsigned long ms)
{
	region_t *r = units[unit].r;
	mk_u64 until = mk_ticks + ms;

	if (r == NULL || r->asking)
		return FD_NEVER;
	r->asking = 1;
	region_callback(UDI_GCB(r->info), ask);
	while (r->asking) {
		if (mk_ticks >= until)
			return FD_NEVER;
		if (!mk_udi_poll())
			mk_idle();
	}
	*info = units[unit].info;
	return r->ask_status;
}

unsigned
fd_events(int unit)
{
	return units[unit].events;
}

unsigned
fd_kept(void)
{
	return kept;
}

static slot_t *
slot_of(udi_cb_t *gcb)
{
	region_t *r = gcb->context;
	int i;

	for (i = 0; i < FD_SLOTS; i++)
		if (UDI_GCB(units[r->unit].slot[i].cb) == gcb)
			return &units[r->unit].slot[i];
	udi_assert(0);
	return NULL;
}

static void
send(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_x_blk_io_cb_t *cb = UDI_MCB(gcb, udi_x_blk_io_cb_t);
	const struct fd_io *io = &slot_of(gcb)->io;

	cb->op = (udi_ubit8_t)io->op;
	cb->flags = (udi_ubit8_t)io->flags;
	cb->reserved = 0;
	cb->lba_lo = io->lba;
	cb->lba_hi = io->lba_hi;
	cb->count = io->count;
	cb->media_gen = io->gen;
	cb->done = cb->detail = 0;
	cb->data_buf = buf;
	udi_x_blk_io_req(cb);
}

static void
issue(udi_cb_t *gcb)
{
	region_t *r = gcb->context;
	const struct fd_io *io = &slot_of(gcb)->io;

	if (io->bytes != 0)
		udi_buf_write(send, gcb, io->data, io->bytes, NULL, 0, 0, r->path);
	else
		send(gcb, NULL);
}

int
fd_start(int unit, int slot, const struct fd_io *io)
{
	slot_t *s = &units[unit].slot[slot];

	if (units[unit].r == NULL || s->busy)
		return 0;
	s->io = *io;
	s->busy = 1;
	region_callback(UDI_GCB(s->cb), issue);
	return 1;
}

int
fd_done(int unit, int slot, unsigned *status, mk_u32 *blocks)
{
	slot_t *s = &units[unit].slot[slot];

	if (s->busy)
		return 0;
	*status = s->status;
	if (blocks != NULL)
		*blocks = s->blocks;
	return 1;
}

unsigned
fd_io(int unit, const struct fd_io *io, unsigned long ms)
{
	mk_u64 until = mk_ticks + ms;
	unsigned status;

	if (!fd_start(unit, 0, io))
		return FD_NEVER;
	while (!fd_done(unit, 0, &status, NULL)) {
		if (mk_ticks >= until)
			return FD_NEVER;
		if (!mk_udi_poll())
			mk_idle();
	}
	return status;
}

/* ---- client operations ------------------------------------------------------- */

static void
io_ack(udi_x_blk_io_cb_t *cb, udi_status_t status)
{
	slot_t *s = slot_of(UDI_GCB(cb));

	s->status = status;
	s->blocks = cb->done;
	if (cb->data_buf != NULL) {
		/* Successful with other than the right amount is wrong as well. */
		if (status == UDI_OK && cb->op == UDI_X_BLK_OP_READ) {
			if (cb->data_buf->buf_size != s->io.count * 512UL)
				s->status = UDI_STAT_DATA_UNDERRUN;
			else
				udi_buf_read(cb->data_buf, 0, cb->data_buf->buf_size, s->io.data);
		}
		udi_buf_free(cb->data_buf);
		cb->data_buf = NULL;
	} else if (status == UDI_OK && cb->op == UDI_X_BLK_OP_READ) {
		s->status = UDI_STAT_DATA_UNDERRUN;
	}
	s->busy = 0;
}

static void
save(region_t *r)
{
	const udi_x_blk_info_cb_t *cb = r->info;
	struct fd_info *info = &units[r->unit].info;

	info->flags = cb->flags;
	info->block_size = cb->block_size;
	info->blocks = cb->blocks_hi != 0 ? 0xFFFFFFFFUL : cb->blocks_lo;
	info->gen = cb->media_gen;
	info->max_transfer = cb->max_transfer;
	info->opt_transfer = cb->opt_transfer;
	info->queue = cb->max_req;
}

static void
info_ack(udi_x_blk_info_cb_t *cb, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;

	save(r);
	r->ask_status = status;
	r->asking = 0;
	if (r->unbind != NULL)
		udi_x_blk_unbind_req(cb);
}

static void
event_ind(udi_x_blk_event_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	if (cb->event == UDI_X_BLK_EV_CHANGED)
		units[r->unit].events++;
	udi_x_blk_event_res(cb);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	region_t *r = gcb->context;
	udi_channel_event_cb_t *cb = r->channel;

	r->path = path;
	r->bound = 1;
	units[r->unit].r = r;
	r->channel = NULL;
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_io(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	region_t *r = gcb->context;

	new_cb->context = r;
	units[r->unit].slot[r->slots].cb = UDI_MCB(new_cb, udi_x_blk_io_cb_t);
	units[r->unit].slot[r->slots].cb->data_buf = NULL;
	if (++r->slots < FD_SLOTS)
		udi_cb_alloc(got_io, gcb, CB_IO, gcb->channel);
	else
		udi_buf_path_alloc(got_path, gcb);
}

static void
bind_ack(udi_x_blk_info_cb_t *cb, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;

	r->unit = cb->ident[18] - '0';		/* "Floppy disk drive 0" */
	if (status == UDI_OK && (r->unit < 0 || r->unit >= FD_UNITS))
		udi_assert(0);
	if (status != UDI_OK) {
		udi_channel_event_cb_t *channel = r->channel;

		r->channel = NULL;
		udi_channel_event_complete(channel, status);
		return;
	}
	save(r);
	udi_cb_alloc(got_io, UDI_GCB(cb), CB_IO, UDI_GCB(cb)->channel);
}

static void
unbind_ack(udi_x_blk_info_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = r->unbind;
	int i;

	for (i = 0; i < FD_SLOTS; i++) {
		if (units[r->unit].slot[i].busy)
			kept++;
		else
			udi_cb_free(UDI_GCB(units[r->unit].slot[i].cb));
	}
	r->bound = 0;
	r->unbind = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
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
	r->info = UDI_MCB(cb->params.parent_bound.bind_cb, udi_x_blk_info_cb_t);
	r->info->meta_version = UDI_X_BLK_VERSION;
	udi_x_blk_bind_req(r->info);
}

/* ---- management ----------------------------------------------------------------- */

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
	if (op != UDI_DMGMT_UNBIND || !r->bound || r->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	units[r->unit].r = NULL;
	r->unbind = cb;
	if (!r->asking)
		udi_x_blk_unbind_req(r->info);
}

static void
cleanup(udi_mgmt_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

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
static udi_primary_init_t primary = { &mgmt, flags, 0, 0, sizeof (region_t), 0, 0 };
static udi_ops_init_t ops[] = {
	{ 1, 1, UDI_X_BLK_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&client, flags },
	{ 0 }
};
static udi_cb_init_t cbs[] = {
	{ CB_INFO, 1, UDI_X_BLK_INFO_CB_NUM, 0, 0, NULL },
	{ CB_IO, 1, UDI_X_BLK_IO_CB_NUM, 0, 0, NULL },
	{ 0 }
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
