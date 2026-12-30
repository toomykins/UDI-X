/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The udi_x_blk client for whole disks and partitions, serving
 * mk_block.h. Every range check is left to the provider. */
#define UDI_X_BLK_VERSION 0x091
#include <udi_env.h>
#include <udi_x_blk.h>
#include "mk.h"
#include "mk_udi.h"
#include "region_callback.h"
#include "mk_block.h"

#define BLK_META	1
#define BLK_OPS		1
#define BLK_CB_INFO	1
#define BLK_CB_IO	2

#define MAX_UNITS	32
#define TIMEOUT		10000	/* ms, beyond the drivers' own retries */

/* mk_block.h fixes -3 only */
#define E_UNAVAILABLE	(-1)
#define E_BUSY		(-2)
#define E_RANGE		(-3)
#define E_MEDIA		(-4)
#define E_IO		(-5)
#define E_TIMEOUT	(-7)

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;	/* until the bind is settled */
	udi_x_blk_info_cb_t *info;	/* bind, info and unbind */
	udi_x_blk_io_cb_t *io;
	udi_buf_path_t path;
	udi_mgmt_cb_t *unbind;
	struct mk_block_info media;
	int bound, gone;
	int info_busy;			/* the info cb is not here */
	int stale;			/* media must be read again */
	int io_busy;			/* the io cb is queued or not here */
} blk_region_t;

/* The kernel and all regions run on the same thread. A unit number is never
 * used again: an unbound unit leaves a NULL. */
static blk_region_t *units[MAX_UNITS];
static unsigned nunits;

/* The one request. A late answer to an abandoned one finds another owner. */
static struct {
	blk_region_t *owner;
	unsigned op, lba, count;
	udi_size_t bytes;
	unsigned char *out;
	int result;
} req;

/* In the minikernel a write must never reach a disk. host/qtest gives QEMU
 * only images that belong to the test and defines BLKMAP_WRITES. */
#ifdef BLKMAP_WRITES
#define WRITES(r)	1
#else
#define WRITES(r)	((r)->media.ramdisk)
#endif

/* ---- mk_block.h ------------------------------------------------------- */

static blk_region_t *
available(unsigned unit)
{
	blk_region_t *r = unit < nunits ? units[unit] : NULL;

	if (r == NULL || r->gone || r->info_busy || r->stale ||
	    (r->media.flags & UDI_X_BLK_F_NO_MEDIUM))
		return NULL;
	return r;
}

static void
finish(blk_region_t *r, int result)
{
	r->io_busy = 0;
	if (req.owner == r) {
		req.owner = NULL;
		req.result = result;
	}
}

static void
write_ready(udi_cb_t *gcb, udi_buf_t *buf)
{
	blk_region_t *r = gcb->context;

	if (buf == NULL || req.owner != r || !r->bound || r->unbind != NULL ||
	    !WRITES(r) || r->io->media_gen != r->media.media_gen) {
		if (buf != NULL)
			udi_buf_free(buf);
		finish(r, E_IO);
		return;
	}
	r->io->data_buf = buf;
	udi_x_blk_io_req(r->io);
}

static void
issue(udi_cb_t *gcb)
{
	blk_region_t *r = gcb->context;
	udi_x_blk_io_cb_t *cb = UDI_MCB(gcb, udi_x_blk_io_cb_t);

	if (!r->bound || r->unbind != NULL || req.owner != r) {
		finish(r, E_UNAVAILABLE);
		return;
	}
	cb->op = req.op;
	cb->flags = 0;
	cb->reserved = 0;
	cb->lba_lo = req.lba;
	cb->lba_hi = 0;
	cb->count = req.count;
	cb->media_gen = r->media.media_gen;
	cb->done = cb->detail = 0;
	cb->data_buf = NULL;
	if (req.op == UDI_X_BLK_OP_WRITE)
		udi_buf_write(write_ready, gcb, req.out, req.bytes, NULL, 0, 0, r->path);
	else
		udi_x_blk_io_req(cb);
}

unsigned
mk_block_count(void)
{
	return nunits;
}

int
mk_block_info(unsigned unit, struct mk_block_info *info)
{
	blk_region_t *r = available(unit);

	if (r == NULL)
		return E_UNAVAILABLE;
	*info = r->media;
	return 0;
}

static int
transfer(unsigned unit, unsigned op, unsigned lba, unsigned count, unsigned char *buf)
{
	blk_region_t *r = available(unit);
	mk_u64 until = mk_ticks + TIMEOUT;

	if (r == NULL)
		return E_UNAVAILABLE;
	if (req.owner != NULL || r->io_busy)
		return E_BUSY;
	if (op != UDI_X_BLK_OP_READ && (!WRITES(r) || !mk_ramdisk_boot()))
		return E_UNAVAILABLE;
	if (!r->media.block_size || count > UDI_X_BLK_MAX_XFER_BYTES / r->media.block_size)
		return E_IO;
	req.op = op;
	req.owner = r;
	req.lba = lba;
	req.count = count;
	req.bytes = (udi_size_t)count * r->media.block_size;
	req.out = buf;
	r->io_busy = 1;
	region_callback(UDI_GCB(r->io), issue);
	/* r may go away while this waits */
	while (req.owner != NULL) {
		if (mk_ticks >= until) {
			req.owner = NULL;
			return E_TIMEOUT;
		}
		if (!mk_udi_poll())
			mk_idle();
	}
	return req.result;
}

int
mk_block_read(unsigned unit, unsigned lba, unsigned count, unsigned char *buf)
{
	return transfer(unit, UDI_X_BLK_OP_READ, lba, count, buf);
}

int
mk_ramdisk_op(unsigned unit, unsigned op, unsigned lba, unsigned count, unsigned char *buf)
{
	if (op < UDI_X_BLK_OP_WRITE || op > UDI_X_BLK_OP_WRITE_ZEROES ||
	    (op == UDI_X_BLK_OP_WRITE && buf == NULL))
		return E_IO;
	return transfer(unit, op, lba, count, buf);
}

/* ---- udi_x_blk client ops ---------------------------------------------- */

static void
io_ack(udi_x_blk_io_cb_t *cb, udi_status_t status)
{
	blk_region_t *r = UDI_GCB(cb)->context;
	udi_buf_t *buf = cb->data_buf;
	int result = E_IO;

	if (status == UDI_X_BLK_STAT_RANGE) {
		result = E_RANGE;
	} else if (status == UDI_X_BLK_STAT_NO_MEDIUM ||
		   status == UDI_X_BLK_STAT_MEDIA_CHANGED) {
		result = E_MEDIA;
	} else if (status == UDI_OK && req.owner == r && cb->count == req.count &&
		   cb->op == req.op && cb->done == req.count) {
		if (req.op == UDI_X_BLK_OP_READ || req.op == UDI_X_BLK_OP_WRITE) {
			if (buf != NULL && buf->buf_size == req.bytes) {
				if (req.op == UDI_X_BLK_OP_READ)
					udi_buf_read(buf, 0, req.bytes, req.out);
				result = (int)cb->count;
			}
		} else if (buf == NULL) {
			result = (int)cb->count;
		}
	}
	if (buf != NULL)
		udi_buf_free(buf);
	cb->data_buf = NULL;
	finish(r, result);
}

static void
save_info(blk_region_t *r)
{
	const udi_x_blk_info_cb_t *cb = r->info;

	r->media.ramdisk = udi_memcmp(cb->ident, "UDI RAMDISK ", 12) == 0;
	r->media.blocks_lo = cb->blocks_lo;
	r->media.blocks_hi = cb->blocks_hi;
	r->media.block_size = cb->block_size;
	r->media.max_transfer = cb->max_transfer;
	r->media.flags = cb->flags;
	r->media.media_gen = cb->media_gen;
	if (cb->flags & UDI_X_BLK_F_GONE)
		r->gone = 1;
}

static void
refresh(blk_region_t *r)
{
	r->stale = 1;
	if (r->info_busy || r->gone || !r->bound || r->unbind != NULL)
		return;			/* whoever returns the cb looks again */
	r->stale = 0;
	r->info_busy = 1;
	udi_x_blk_info_req(r->info);
}

static void
start_unbind(blk_region_t *r)
{
	r->info_busy = 1;
	udi_x_blk_unbind_req(r->info);
}

static void
info_ack(udi_x_blk_info_cb_t *cb, udi_status_t status)
{
	blk_region_t *r = UDI_GCB(cb)->context;

	r->info_busy = 0;
	if (r->unbind != NULL) {
		start_unbind(r);
		return;
	}
	if (status == UDI_OK)
		save_info(r);
	else
		r->gone = 1;
	if (r->stale)
		refresh(r);
}

static void
event_ind(udi_x_blk_event_cb_t *cb)
{
	blk_region_t *r = UDI_GCB(cb)->context;
	udi_ubit8_t event = cb->event;

	udi_x_blk_event_res(cb);	/* the provider's cb: straight back */
	if (event == UDI_X_BLK_EV_GONE)
		r->gone = 1;
	else
		refresh(r);
}

/* complete UDI_CHANNEL_BOUND */
static void
settle(blk_region_t *r, udi_status_t status)
{
	udi_channel_event_cb_t *cb = r->channel;

	r->channel = NULL;
	udi_channel_event_complete(cb, status);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	blk_region_t *r = gcb->context;

	r->path = path;
	r->info_busy = 0;
	if (nunits == MAX_UNITS) {
		udi_debug_printf("blkmap: more than %d units\n", MAX_UNITS);
		start_unbind(r);
		return;
	}
	units[nunits++] = r;
	if (r->stale)
		refresh(r);
	settle(r, UDI_OK);
}

static void
got_io(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	blk_region_t *r = gcb->context;

	new_cb->context = r;
	r->io = UDI_MCB(new_cb, udi_x_blk_io_cb_t);
	r->io->data_buf = NULL;
	if (WRITES(r))
		udi_buf_path_alloc(got_path, gcb);
	else
		got_path(gcb, UDI_NULL_BUF_PATH);
}

static void
bind_ack(udi_x_blk_info_cb_t *cb, udi_status_t status)
{
	blk_region_t *r = UDI_GCB(cb)->context;

	if (status != UDI_OK) {
		r->info_busy = 0;
		settle(r, status);
		return;
	}
	r->bound = 1;
	save_info(r);
	/* info_busy stays set: the allocation uses the info cb */
	udi_cb_alloc(got_io, UDI_GCB(cb), BLK_CB_IO, UDI_GCB(cb)->channel);
}

static void
unbind_ack(udi_x_blk_info_cb_t *cb)
{
	blk_region_t *r = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = r->unbind;

	r->info_busy = 0;
	r->bound = 0;
	if (m == NULL) {		/* no room in got_io */
		settle(r, UDI_STAT_CANNOT_BIND);
		return;
	}
	r->unbind = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
channel_event(udi_channel_event_cb_t *cb)
{
	blk_region_t *r = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		if (cb->event == UDI_CHANNEL_CLOSED)
			r->gone = 1;
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	r->channel = cb;
	r->info = UDI_MCB(cb->params.parent_bound.bind_cb, udi_x_blk_info_cb_t);
	r->info->meta_version = UDI_X_BLK_VERSION;
	r->info->max_req = 0;
	r->info->n_ind = 0;
	r->info->instance_flags = 0;
	r->info_busy = 1;
	udi_x_blk_bind_req(r->info);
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
forget(blk_region_t *r)
{
	unsigned i;

	for (i = 0; i < nunits; i++)
		if (units[i] == r)
			units[i] = NULL;
}

static void
management(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent)
{
	blk_region_t *r = UDI_GCB(cb)->context;

	(void)parent;
	if (op != UDI_DMGMT_UNBIND || !r->bound || r->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	forget(r);
	/* The provider returns a request in progress before unbind_ack. */
	r->unbind = cb;
	if (!r->info_busy)
		start_unbind(r);
}

static void
cleanup(udi_mgmt_cb_t *cb)
{
	blk_region_t *r = UDI_GCB(cb)->context;

	forget(r);
	if (r->path != UDI_NULL_BUF_PATH)
		udi_buf_path_free(r->path);
	if (r->io != NULL && !r->io_busy)
		udi_cb_free(UDI_GCB(r->io));
	if (r->info != NULL && !r->info_busy)
		udi_cb_free(UDI_GCB(r->info));
	finish(r, E_UNAVAILABLE);
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t mgmt = { usage, enumerate, management, cleanup };
static udi_x_blk_client_ops_t client = {
	channel_event, bind_ack, unbind_ack, info_ack, io_ack, event_ind
};
static udi_ubit8_t flags[6];
static udi_primary_init_t primary = {
	&mgmt, flags, 0, 0, sizeof(blk_region_t), 0, 0
};
static udi_ops_init_t ops[] = {
	{BLK_OPS, BLK_META, UDI_X_BLK_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&client, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{BLK_CB_INFO, BLK_META, UDI_X_BLK_INFO_CB_NUM, 0, 0, NULL},
	{BLK_CB_IO, BLK_META, UDI_X_BLK_IO_CB_NUM, 0, 0, NULL},
	{0}
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
