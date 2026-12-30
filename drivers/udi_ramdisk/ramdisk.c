/*
 * drivers/udi_ramdisk/ramdisk.c -- RAM disk, a udi_x_blk (draft 0.91)
 * provider with no hardware, for tests of the block layer.
 *
 * RD_UNITS units, each one enumerated child (blk_kind "disk").  Storage
 * is sparse: a two-level table of RD_CHUNK-byte chunks, allocated on the
 * first write; a chunk never written reads as zeros.  DISCARD and
 * WRITE_ZEROES zero their range and free the chunks they cover whole.
 * All five ops; no volatile cache (FLUSH and FUA are no-ops).  One
 * request at a time per unit, RD_QD queued.
 *
 * Unit geometry (compile time, -DRD_GEOM=...): by default units 0..2 are
 * 16384 x 512 bytes (8 MiB) and unit 3 is 2048 x 4096 (8 MiB).
 *
 * Every allocation is at most 2 KiB (UDI_MIN_ALLOC_LIMIT is 4000).
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#define UDI_VERSION 0x101
#define UDI_PHYSIO_VERSION 0x101
#ifndef UDI_X_BLK_VERSION
#define UDI_X_BLK_VERSION 0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_blk.h>

#define RD_BLK_META		1
#define RD_BUS_META		2

#define RD_OPS_BLK		1
#define RD_OPS_BUS		2

#define RD_CB_BUSBIND		1
#define RD_CB_EVENT		2

#define RD_UNITS		4
#ifndef RD_GEOM
#define RD_GEOM	{ { 512, 16384 }, { 512, 16384 }, { 512, 16384 }, \
		  { 4096, 2048 } }
#endif
#define RD_QD			8
#define RD_MAX_XFER		65536		/* bytes per READ/WRITE */
#define RD_CHUNK		2048		/* bytes */
#define RD_L2			256		/* chunks per table */
#define RD_L1			64		/* tables: 32 MiB per unit */

static const struct { udi_ubit32_t bsize, blocks; } rd_geom[RD_UNITS] =
	RD_GEOM;

static const udi_ubit8_t rd_zero[RD_CHUNK] = { 0 };

struct rd_rdata;

typedef struct {
	struct rd_rdata *rd;
	udi_ubit32_t	idx;
	udi_ubit32_t	bsize, blocks, bytes;
	udi_ubit8_t	**l1[RD_L1];	/* each: RD_L2 chunk pointers */
	/* the child channel */
	int		bound;
	udi_x_blk_info_cb_t *unbind_cb;	/* unbind waiting */
	udi_x_blk_event_cb_t *ev_cb;	/* home; NULL while out or none */
	int		ev_out;
	udi_x_blk_io_cb_t *q[RD_QD];
	int		qh, qn;
	/* the request in progress */
	udi_x_blk_io_cb_t *cur;
	udi_ubit32_t	start, pos, end;	/* bytes */
	udi_ubit32_t	seg;
	udi_buf_t	*nbuf;		/* READ: the buffer being built */
	int		in_step, again;
	udi_ubit32_t	media_gen;
} rd_unit_t;

/* child-bind channel context: starts like udi_child_chan_context_t */
typedef struct {
	struct rd_rdata *rd;
	udi_ubit32_t	child_ID;
} rd_chan_t;

typedef struct rd_rdata {
	udi_init_context_t init_context;
	udi_cb_t	*bound_cb;	/* parent channel event */
	udi_bus_bind_cb_t *bus_cb;
	udi_buf_path_t	path;
	int		have_path;
	rd_unit_t	*unit[RD_UNITS];
	int		enum_pos;
} rd_rdata_t;

static rd_unit_t *
unit_of(udi_cb_t *gcb)
{
	rd_chan_t *ch = gcb->context;

	return ch->child_ID < RD_UNITS ? ch->rd->unit[ch->child_ID] : NULL;
}

/* ---- info ---------------------------------------------------------------- */

static void
fill_info(rd_unit_t *u, udi_x_blk_info_cb_t *cb)
{
	char *p = (char *)cb->ident;

	cb->meta_version = UDI_X_BLK_VERSION;
	cb->max_req = RD_QD;
	cb->n_ind = 1;
	cb->instance_flags = 0;		/* never goes */
	cb->flags = UDI_X_BLK_F_DISCARD | UDI_X_BLK_F_WRITE_ZEROES;
	cb->block_size = u->bsize;
	cb->blocks_lo = u->blocks;
	cb->blocks_hi = 0;
	cb->media_gen = u->media_gen;
	cb->max_transfer = RD_MAX_XFER / u->bsize;
	cb->opt_transfer = 0;
	cb->max_discard = u->blocks;
	cb->discard_gran = 1;
	cb->align_offset = 0;
	cb->phys_shift = 0;
	cb->reserved = 0;
	udi_memset(cb->ident, 0, sizeof cb->ident);
	udi_strcpy(p, "UDI RAMDISK 0");
	p[12] = (char)('0' + u->idx);
}

/* ---- storage --------------------------------------------------------------- */

/* the chunk slot holding byte `pos', NULL if its table is missing */
static udi_ubit8_t **
slot_of(rd_unit_t *u, udi_ubit32_t pos)
{
	udi_ubit32_t c = pos / RD_CHUNK;
	udi_ubit8_t **t = u->l1[c / RD_L2];

	return t == NULL ? NULL : &t[c % RD_L2];
}

/* bytes from pos to the end of its chunk, capped at u->end */
static udi_ubit32_t
seg_len(rd_unit_t *u, udi_ubit32_t pos)
{
	udi_ubit32_t n = RD_CHUNK - pos % RD_CHUNK;

	return n < u->end - pos ? n : u->end - pos;
}

/* ---- requests ------------------------------------------------------------- */

static void rd_step(rd_unit_t *u);
static void rd_start(rd_unit_t *u);
static void rd_try_unbind(rd_unit_t *u);

static udi_status_t
rd_check(rd_unit_t *u, udi_x_blk_io_cb_t *io)
{
	udi_ubit32_t end_lo, end_hi;

	switch (io->op) {
	case UDI_X_BLK_OP_FLUSH:
		if (io->lba_lo || io->lba_hi || io->count || io->flags)
			return UDI_STAT_NOT_UNDERSTOOD;
		break;
	case UDI_X_BLK_OP_READ:
	case UDI_X_BLK_OP_DISCARD:
		if (io->flags)
			return UDI_STAT_NOT_UNDERSTOOD;
		break;
	case UDI_X_BLK_OP_WRITE:
	case UDI_X_BLK_OP_WRITE_ZEROES:
		if (io->flags & ~UDI_X_BLK_IO_FUA)
			return UDI_STAT_NOT_UNDERSTOOD;
		break;
	default:
		return UDI_STAT_NOT_SUPPORTED;
	}
	if (io->media_gen != 0 && io->media_gen != u->media_gen)
		return UDI_X_BLK_STAT_MEDIA_CHANGED;
	if (io->op == UDI_X_BLK_OP_FLUSH)
		return UDI_OK;
	if (io->count == 0)
		return UDI_X_BLK_STAT_RANGE;
	end_lo = io->lba_lo + io->count;
	end_hi = io->lba_hi + (end_lo < io->lba_lo);
	if (end_hi < io->lba_hi || end_hi != 0 || end_lo > u->blocks)
		return UDI_X_BLK_STAT_RANGE;
	if ((io->op == UDI_X_BLK_OP_READ || io->op == UDI_X_BLK_OP_WRITE) &&
	    io->count > RD_MAX_XFER / u->bsize)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (io->op == UDI_X_BLK_OP_WRITE &&
	    (io->data_buf == NULL ||
	     io->data_buf->buf_size != (udi_size_t)io->count * u->bsize))
		return UDI_STAT_NOT_UNDERSTOOD;
	return UDI_OK;
}

static void
rd_finish(rd_unit_t *u, udi_status_t status)
{
	udi_x_blk_io_cb_t *io = u->cur;

	u->cur = NULL;
	io->done = status == UDI_OK ? io->count : 0;
	io->detail = 0;
	udi_x_blk_io_ack(io, status);
	rd_start(u);
	rd_try_unbind(u);
}

static void
rd_read_got(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	rd_unit_t *u = unit_of(gcb);

	u->nbuf = new_buf;
	u->pos += u->seg;
	rd_step(u);
}

static void
rd_mem_got(udi_cb_t *gcb, void *mem)
{
	rd_unit_t *u = unit_of(gcb);
	udi_ubit32_t c = u->pos / RD_CHUNK;
	udi_ubit8_t **t = u->l1[c / RD_L2];

	if (t == NULL)
		u->l1[c / RD_L2] = mem;		/* a table (zeroed) */
	else
		t[c % RD_L2] = mem;		/* a chunk (zeroed) */
	rd_step(u);
}

/* one piece of work on u->cur; an async call re-enters through rd_step */
static void
rd_work(rd_unit_t *u)
{
	udi_x_blk_io_cb_t *io = u->cur;
	udi_ubit8_t **s;
	udi_ubit32_t n, off;

	if (io == NULL)
		return;
	switch (io->op) {
	case UDI_X_BLK_OP_READ:
		if (u->pos >= u->end) {
			io->data_buf = u->nbuf;
			u->nbuf = NULL;
			rd_finish(u, UDI_OK);
			return;
		}
		n = seg_len(u, u->pos);
		s = slot_of(u, u->pos);
		u->seg = n;
		udi_buf_write(rd_read_got, UDI_GCB(io),
			      s != NULL && *s != NULL ?
			      (const void *)(*s + u->pos % RD_CHUNK) :
			      (const void *)rd_zero, n, u->nbuf,
			      u->pos - u->start, 0, u->rd->path);
		return;
	case UDI_X_BLK_OP_WRITE:
		while (u->pos < u->end) {
			n = seg_len(u, u->pos);
			s = slot_of(u, u->pos);
			if (s == NULL) {
				udi_mem_alloc(rd_mem_got, UDI_GCB(io),
					      RD_L2 * sizeof (udi_ubit8_t *),
					      0);
				return;
			}
			if (*s == NULL) {
				udi_mem_alloc(rd_mem_got, UDI_GCB(io),
					      RD_CHUNK, 0);
				return;
			}
			udi_buf_read(io->data_buf, u->pos - u->start, n,
				     *s + u->pos % RD_CHUNK);
			u->pos += n;
		}
		rd_finish(u, UDI_OK);
		return;
	case UDI_X_BLK_OP_DISCARD:
	case UDI_X_BLK_OP_WRITE_ZEROES:
		while (u->pos < u->end) {
			n = seg_len(u, u->pos);
			off = u->pos % RD_CHUNK;
			s = slot_of(u, u->pos);
			if (s != NULL && *s != NULL) {
				if (off == 0 && n == RD_CHUNK) {
					udi_mem_free(*s);
					*s = NULL;
				} else
					udi_memset(*s + off, 0, n);
			}
			u->pos += n;
		}
		rd_finish(u, UDI_OK);
		return;
	default:			/* FLUSH: nothing is volatile */
		rd_finish(u, UDI_OK);
		return;
	}
}

/*
 * udi_buf_write and udi_mem_alloc may call back before they return: the
 * callback then only flags `again' and the loop here carries on.
 */
static void
rd_step(rd_unit_t *u)
{
	if (u->in_step) {
		u->again = 1;
		return;
	}
	u->in_step = 1;
	do {
		u->again = 0;
		rd_work(u);
	} while (u->again);
	u->in_step = 0;
}

static void
rd_start(rd_unit_t *u)
{
	udi_x_blk_io_cb_t *io;

	if (u->cur != NULL || u->qn == 0)
		return;
	io = u->q[u->qh];
	u->qh = (u->qh + 1) % RD_QD;
	u->qn--;
	u->cur = io;
	u->start = u->pos = io->lba_lo * u->bsize;
	u->end = u->start + io->count * u->bsize;
	u->nbuf = NULL;
	if (io->op == UDI_X_BLK_OP_READ && io->data_buf != NULL) {
		udi_buf_free(io->data_buf);
		io->data_buf = NULL;
	}
	rd_step(u);
}

/* ---- udi_x_blk provider ops ------------------------------------------------- */

static void
rd_blk_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
rd_ev_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_x_blk_info_cb_t *cb = UDI_MCB(gcb, udi_x_blk_info_cb_t);
	rd_unit_t *u = unit_of(gcb);

	new_cb->context = gcb->context;
	u->ev_cb = UDI_MCB(new_cb, udi_x_blk_event_cb_t);
	u->bound = 1;
	fill_info(u, cb);
	udi_x_blk_bind_ack(cb, UDI_OK);
}

static void
rd_bind_req(udi_x_blk_info_cb_t *cb)
{
	rd_unit_t *u = unit_of(UDI_GCB(cb));

	if (u == NULL || cb->meta_version != UDI_X_BLK_VERSION ||
	    u->bound) {
		cb->meta_version = UDI_X_BLK_VERSION;
		udi_x_blk_bind_ack(cb, u == NULL || u->bound ?
				   UDI_STAT_CANNOT_BIND :
				   UDI_STAT_ATTR_MISMATCH);
		return;
	}
	udi_cb_alloc(rd_ev_got, UDI_GCB(cb), RD_CB_EVENT,
		     UDI_GCB(cb)->channel);
}

static void
rd_try_unbind(rd_unit_t *u)
{
	udi_x_blk_info_cb_t *cb = u->unbind_cb;

	if (cb == NULL || u->cur != NULL || u->qn != 0 || u->ev_out)
		return;
	u->unbind_cb = NULL;
	if (u->ev_cb != NULL) {
		udi_cb_free(UDI_GCB(u->ev_cb));
		u->ev_cb = NULL;
	}
	u->bound = 0;
	udi_x_blk_unbind_ack(cb);
}

static void
rd_unbind_req(udi_x_blk_info_cb_t *cb)
{
	rd_unit_t *u = unit_of(UDI_GCB(cb));
	udi_x_blk_io_cb_t *io;

	u->unbind_cb = cb;
	/* queued requests end TERMINATED (META_CATALOGUE.md 1.5); the one
	   in progress finishes */
	while (u->qn > 0) {
		io = u->q[u->qh];
		u->qh = (u->qh + 1) % RD_QD;
		u->qn--;
		io->done = 0;
		io->detail = 0;
		udi_x_blk_io_ack(io, UDI_STAT_TERMINATED);
	}
	rd_try_unbind(u);
}

static void
rd_info_req(udi_x_blk_info_cb_t *cb)
{
	fill_info(unit_of(UDI_GCB(cb)), cb);
	udi_x_blk_info_ack(cb, UDI_OK);
}

static void
rd_io_req(udi_x_blk_io_cb_t *io)
{
	rd_unit_t *u = unit_of(UDI_GCB(io));
	udi_status_t st;

	if (u->unbind_cb != NULL)
		st = UDI_STAT_TERMINATED;
	else if (u->qn + (u->cur != NULL) >= RD_QD)
		st = UDI_STAT_BUSY;
	else
		st = rd_check(u, io);
	if (st != UDI_OK) {
		io->done = 0;
		io->detail = 0;
		udi_x_blk_io_ack(io, st);
		return;
	}
	u->q[(u->qh + u->qn) % RD_QD] = io;
	u->qn++;
	rd_start(u);
}

static void
rd_event_res(udi_x_blk_event_cb_t *cb)
{
	rd_unit_t *u = unit_of(UDI_GCB(cb));

	u->ev_out = 0;
	u->ev_cb = cb;
	rd_try_unbind(u);
}

/* ---- bridge parent, bring-up ------------------------------------------------ */

static void rd_alloc_step(rd_rdata_t *rd, udi_cb_t *gcb);

static void
rd_unit_got(udi_cb_t *gcb, void *mem)
{
	rd_rdata_t *rd = gcb->context;
	rd_unit_t *u = mem;
	int i;

	for (i = 0; rd->unit[i] != NULL; i++)
		;
	u->rd = rd;
	u->idx = (udi_ubit32_t)i;
	u->bsize = rd_geom[i].bsize;
	u->blocks = rd_geom[i].blocks;
	u->bytes = u->bsize * u->blocks;
	u->media_gen = 1;
	rd->unit[i] = u;
	rd_alloc_step(rd, gcb);
}

static void
rd_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	rd_rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = 1;
	rd_alloc_step(rd, gcb);
}

static void
rd_alloc_step(rd_rdata_t *rd, udi_cb_t *gcb)
{
	int i;

	for (i = 0; i < RD_UNITS; i++)
		if (rd->unit[i] == NULL) {
			udi_mem_alloc(rd_unit_got, gcb, sizeof (rd_unit_t), 0);
			return;
		}
	if (!rd->have_path) {
		udi_buf_path_alloc(rd_path_got, gcb);
		return;
	}
	udi_bus_bind_req(rd->bus_cb);
}

static void
rd_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rd_rdata_t *rd = UDI_GCB(cb)->context;
	int i;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	for (i = 0; i < RD_UNITS; i++)
		if (rd_geom[i].bsize < 512 || rd_geom[i].bsize > RD_MAX_XFER ||
		    (rd_geom[i].bsize & (rd_geom[i].bsize - 1)) != 0 ||
		    rd_geom[i].blocks == 0 || rd_geom[i].blocks >
		    (udi_ubit32_t)RD_L1 * RD_L2 * RD_CHUNK / rd_geom[i].bsize) {
			udi_debug_printf("udi_ramdisk: unit %d: bad geometry\n",
					 i);
			udi_channel_event_complete(cb, UDI_STAT_CANNOT_BIND);
			return;
		}
	rd->bound_cb = UDI_GCB(cb);
	rd->bus_cb = UDI_MCB(cb->params.parent_bound.bind_cb,
			     udi_bus_bind_cb_t);
	rd_alloc_step(rd, UDI_GCB(cb));
}

static void
rd_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		udi_ubit8_t endianness, udi_status_t status)
{
	rd_rdata_t *rd = UDI_GCB(cb)->context;
	udi_cb_t *ev = rd->bound_cb;

	(void)endianness;
	udi_dma_constraints_free(constraints);
	rd->bound_cb = NULL;
	if (status == UDI_OK)
		udi_debug_printf("udi_ramdisk: %d units\n", RD_UNITS);
	udi_channel_event_complete(UDI_MCB(ev, udi_channel_event_cb_t),
				   status);
}

static void
rd_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	udi_mgmt_cb_t *m = UDI_GCB(cb)->initiator_context;

	udi_cb_free(UDI_GCB(cb));
	udi_devmgmt_ack(m, 0, UDI_OK);
}

/* ---- management ------------------------------------------------------------ */

static void
attr_str(udi_instance_attr_list_t *a, const char *name, const char *v)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, v);
	a->attr_length = (udi_ubit8_t)(udi_strlen(v) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
rd_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
rd_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rd_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	char s[16];

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (rd->enum_pos >= RD_UNITS) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		attr_str(a++, "blk_kind", "disk");
		udi_strcpy(s, "UDI RAMDISK 0");
		s[12] = (char)('0' + rd->enum_pos);
		attr_str(a++, "identifier", s);
		s[0] = (char)('0' + rd->enum_pos);
		s[1] = 0;
		attr_str(a++, "address_locator", s);
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		cb->child_ID = (udi_ubit32_t)rd->enum_pos++;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, RD_OPS_BLK);
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:	/* NEW, DIRECTED: units never come and go */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

static void
rd_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rd_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op == UDI_DMGMT_UNBIND && rd->bus_cb != NULL) {
		UDI_GCB(rd->bus_cb)->initiator_context = cb;
		udi_bus_unbind_req(rd->bus_cb);
		rd->bus_cb = NULL;
		return;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
rd_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	rd_rdata_t *rd = UDI_GCB(cb)->context;
	int i, j, k;

	for (i = 0; i < RD_UNITS; i++) {
		rd_unit_t *u = rd->unit[i];

		if (u == NULL)
			continue;
		for (j = 0; j < RD_L1; j++) {
			if (u->l1[j] == NULL)
				continue;
			for (k = 0; k < RD_L2; k++)
				if (u->l1[j][k] != NULL)
					udi_mem_free(u->l1[j][k]);
			udi_mem_free(u->l1[j]);
		}
		udi_mem_free(u);
		rd->unit[i] = NULL;
	}
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ----------------------------------------------------------- */

static udi_mgmt_ops_t rd_mgmt_ops = {
	rd_usage_ind,
	rd_enumerate_req,
	rd_devmgmt_req,
	rd_final_cleanup_req
};

static udi_x_blk_provider_ops_t rd_blk_ops = {
	rd_blk_channel_event_ind,
	rd_bind_req,
	rd_unbind_req,
	rd_info_req,
	rd_io_req,
	rd_event_res
};

static udi_bus_device_ops_t rd_bus_ops = {
	rd_bus_channel_event_ind,
	rd_bus_bind_ack,
	rd_bus_unbind_ack,
	udi_intr_attach_ack_unused,
	udi_intr_detach_ack_unused
};

static const udi_ubit8_t rd_flags[6] = { 0 };

static udi_primary_init_t rd_primary_init = {
	&rd_mgmt_ops,
	rd_flags,
	0,			/* mgmt scratch */
	3,			/* enumeration attributes */
	sizeof (rd_rdata_t),
	0,
	0
};

static udi_ops_init_t rd_ops_init_list[] = {
	{ RD_OPS_BLK, RD_BLK_META, UDI_X_BLK_PROVIDER_OPS_NUM,
	  sizeof (rd_chan_t), (udi_ops_vector_t *)&rd_blk_ops, rd_flags },
	{ RD_OPS_BUS, RD_BUS_META, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&rd_bus_ops, rd_flags },
	{ 0 }
};

static udi_cb_init_t rd_cb_init_list[] = {
	{ RD_CB_BUSBIND, RD_BUS_META, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ RD_CB_EVENT, RD_BLK_META, UDI_X_BLK_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&rd_primary_init,
	NULL,
	rd_ops_init_list,
	rd_cb_init_list,
	NULL,
	NULL
};
