/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_nvdimm/nvdimm.c -- UDI driver for NVDIMMs in persistent memory
 * mode, a udi_x_blk provider. One region, strict C90.
 *
 * It binds to the NVDIMM root device of ACPI, ACPI0012. The host gives it
 * these register sets:
 *
 *   0       the NFIT, the table that describes the NVDIMMs (nfit.h)
 *   1 to 5  the memory of the table's persistent ranges, in table order
 *
 * The driver checks the table itself and offers a disk for each range that is
 * sound. A disk block is copied by PIO in chunks through `mem', memory that
 * the transaction list can address.
 *
 * There is no command, no interrupt and no DMA. Stores by PIO do not stay in
 * a processor cache, which UDI could not flush: a barrier and a sync are all
 * it takes to pass them on. Every write request ends with both, so the disk
 * has no volatile cache, FLUSH has nothing left to do and FUA costs nothing.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_X_BLK_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_blk.h>

#include "nfit.h"

#define META_BUS	1
#define META_BLK	2

#define OPS_BUS		1
#define OPS_BLK		2

#define CB_BUS_BIND	1

#define UNITS		NFIT_RANGES
#define BLOCK		512
#define QUEUE		8		/* requests per disk, with the current one */
#define MAX_XFER	65536		/* bytes of a READ or WRITE */
#define CHUNK		2048
#define MAX_TABLE	65536UL		/* an NFIT that is longer is refused */

/* The words in front of the data in both kinds of transaction memory */
#define M_COUNT		0		/* words or bytes to copy */
#define M_OFFSET	1		/* in the register set */
#define M_DATA		2
#define MEM_BYTES	(M_DATA * 4 + CHUNK)

#define NELEM(a)	(sizeof (a) / sizeof (a)[0])

typedef struct {
	const nfit_range_t *range;	/* NULL: no disk */
	udi_ubit32_t	blocks;
	udi_boolean_t	read_only;
	udi_pio_handle_t pio;
	udi_ubit32_t	*mem;

	udi_boolean_t	bound;
	udi_x_blk_info_cb_t *unbind;	/* waits for the current request */
	udi_x_blk_io_cb_t *q[QUEUE];	/* the first is the current one */
	udi_ubit8_t	n;
	udi_boolean_t	busy;		/* the first has been started */
	udi_ubit32_t	at, chunk, bytes;	/* of it */
	udi_boolean_t	synced;		/* its last transaction was the sync */
	udi_boolean_t	in_step, again;
} disk_t;

typedef struct {
	udi_init_context_t init;	/* first: the environment's */

	udi_bus_bind_cb_t *bus_cb;
	udi_channel_event_cb_t *bound_cb;
	udi_mgmt_cb_t	*unbind;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_boolean_t	running;

	udi_ubit8_t	attr[8];
	char		attr_name[16];
	udi_ubit32_t	table_room;	/* bytes of register set 0, 0: unknown */
	udi_ubit32_t	table_size;	/* 0: only its header is mapped */
	udi_pio_handle_t table_pio;
	udi_ubit32_t	*table_mem;
	nfit_t		nfit;

	int		probe;		/* the disk that is being set up */
	int		enum_next;
	disk_t		disk[UNITS];
} rdata_t;

typedef struct {
	rdata_t		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

/* ---- transaction lists -------------------------------------------------------------- */

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define SET(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LOAD(r, word)	SET(R3, (word) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R3, B4, (r) }

#define L_READ		1
#define L_WRITE		2
#define L_SYNC		3

/* The table may be at any address, so take it by bytes. */
static udi_pio_trans_t table_list[] = {
	SET(R0, 0), SET(R1, M_DATA * 4), LOAD(R2, M_COUNT),
	{ UDI_PIO_REP_IN_IND, B1, UDI_PIO_REP_ARGS(UDI_PIO_MEM, R1, 1, R0, 1, R2) },
	{ UDI_PIO_END_IMM, B2, 0 }
};

static udi_pio_trans_t disk_list[] = {
	{ UDI_PIO_LABEL, 0, L_READ },
	LOAD(R0, M_OFFSET), SET(R1, M_DATA * 4), LOAD(R2, M_COUNT),
	{ UDI_PIO_REP_IN_IND, B4, UDI_PIO_REP_ARGS(UDI_PIO_MEM, R1, 1, R0, 1, R2) },
	{ UDI_PIO_END_IMM, B2, 0 },
	{ UDI_PIO_LABEL, 0, L_WRITE },
	LOAD(R0, M_OFFSET), SET(R1, M_DATA * 4), LOAD(R2, M_COUNT),
	{ UDI_PIO_REP_OUT_IND, B4, UDI_PIO_REP_ARGS(UDI_PIO_MEM, R1, 1, R0, 1, R2) },
	{ UDI_PIO_END_IMM, B2, 0 },
	{ UDI_PIO_LABEL, 0, L_SYNC },
	{ UDI_PIO_BARRIER, 0, 0 },
	{ UDI_PIO_SYNC, B4, 0 },
	{ UDI_PIO_END_IMM, B2, 0 }
};

/* ---- requests ------------------------------------------------------------------------- */

static disk_t *
disk_of(udi_cb_t *gcb)
{
	chan_t *channel = gcb->context;

	return &channel->rdata->disk[channel->child_ID];
}

/* PIO moves words as numbers, and a disk block is a string of bytes. */
static void
swap_words(disk_t *d)
{
	udi_ubit32_t *w = d->mem + M_DATA, n = d->chunk / 4;
	const udi_ubit8_t *b;

	/* its own inverse, and nothing changes on a little-endian CPU */
	for (; n > 0; n--, w++) {
		b = (const udi_ubit8_t *)w;
		*w = (udi_ubit32_t)b[0] | (udi_ubit32_t)b[1] << 8 |
		     (udi_ubit32_t)b[2] << 16 | (udi_ubit32_t)b[3] << 24;
	}
}

static void
answer(udi_x_blk_io_cb_t *io, udi_ubit32_t done, udi_status_t st)
{
	io->done = done;
	io->detail = 0;
	udi_x_blk_io_ack(io, st);
}

static void
unbind_child(disk_t *d)
{
	udi_x_blk_info_cb_t *cb = d->unbind;

	if (cb == NULL || d->n != 0)
		return;
	d->unbind = NULL;
	udi_x_blk_unbind_ack(cb);
}

static void
finish(disk_t *d, udi_status_t st)
{
	udi_x_blk_io_cb_t *io = d->q[0];
	int i;

	d->n--;
	for (i = 0; i < d->n; i++)
		d->q[i] = d->q[i + 1];
	d->busy = FALSE;
	/* Without the sync nobody knows what has arrived of a WRITE. */
	answer(io, st == UDI_OK ? io->count :
	       io->op == UDI_X_BLK_OP_READ ? d->at / BLOCK : 0, st);
	unbind_child(d);
}

static void step(disk_t *d);

static void
chunk_stored(udi_cb_t *gcb, udi_buf_t *buf)
{
	disk_t *d = disk_of(gcb);

	d->q[0]->data_buf = buf;
	d->at += d->chunk;
	step(d);
}

static void
chunk_moved(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	chan_t *channel = gcb->context;
	disk_t *d = disk_of(gcb);
	udi_x_blk_io_cb_t *io = d->q[0];

	(void)buf;
	(void)result;
	if (st != UDI_OK) {
		/* such as memory with an error that the module cannot correct */
		finish(d, UDI_X_BLK_STAT_MEDIUM);
	} else if (d->synced) {
		finish(d, UDI_OK);
	} else if (io->op == UDI_X_BLK_OP_READ) {
		swap_words(d);
		udi_buf_write(chunk_stored, gcb, d->mem + M_DATA, d->chunk, io->data_buf,
			      d->at, 0, channel->rdata->path);
		return;
	} else {
		d->at += d->chunk;
	}
	step(d);
}

/* Start whatever the disk has to do next. */
static void
work(disk_t *d)
{
	udi_x_blk_io_cb_t *io;

	if (d->n == 0)
		return;
	io = d->q[0];
	if (!d->busy) {
		d->busy = TRUE;
		d->synced = FALSE;
		d->at = 0;
		d->bytes = io->count * BLOCK;
		if (io->op == UDI_X_BLK_OP_READ && io->data_buf != NULL) {
			udi_buf_free(io->data_buf);
			io->data_buf = NULL;
		}
	}
	if (d->at == d->bytes) {
		if (io->op == UDI_X_BLK_OP_READ) {
			finish(d, UDI_OK);
			d->again = TRUE;	/* the next request */
			return;
		}
		d->synced = TRUE;
		udi_pio_trans(chunk_moved, UDI_GCB(io), d->pio, L_SYNC, NULL, d->mem);
		return;
	}
	d->chunk = d->bytes - d->at < CHUNK ? d->bytes - d->at : CHUNK;
	d->mem[M_OFFSET] = io->lba_lo * BLOCK + d->at;
	d->mem[M_COUNT] = d->chunk / 4;
	if (io->op == UDI_X_BLK_OP_WRITE) {
		udi_buf_read(io->data_buf, d->at, d->chunk, d->mem + M_DATA);
		swap_words(d);
	}
	udi_pio_trans(chunk_moved, UDI_GCB(io), d->pio,
		      io->op == UDI_X_BLK_OP_WRITE ? L_WRITE : L_READ, NULL, d->mem);
}

/* The services may call back before they return. The callback then only asks
 * for another round, so that the stack does not grow with the request. */
static void
step(disk_t *d)
{
	d->again = TRUE;
	if (d->in_step)
		return;
	d->in_step = TRUE;
	while (d->again) {
		d->again = FALSE;
		work(d);
	}
	d->in_step = FALSE;
}

static udi_status_t
check(const disk_t *d, const udi_x_blk_io_cb_t *io)
{
	if (!d->bound)
		return UDI_STAT_TERMINATED;
	if (d->n == QUEUE)
		return UDI_STAT_BUSY;
	switch (io->op) {
	case UDI_X_BLK_OP_FLUSH:
		return io->flags || io->lba_lo || io->lba_hi || io->count ?
		       UDI_STAT_NOT_UNDERSTOOD : UDI_OK;
	case UDI_X_BLK_OP_READ:
		if (io->flags)
			return UDI_STAT_NOT_UNDERSTOOD;
		break;
	case UDI_X_BLK_OP_WRITE:
		if (io->flags & ~UDI_X_BLK_IO_FUA)
			return UDI_STAT_NOT_UNDERSTOOD;
		break;
	default:
		return UDI_STAT_NOT_SUPPORTED;
	}
	if (io->media_gen > 1)
		return UDI_X_BLK_STAT_MEDIA_CHANGED;
	if (io->lba_hi != 0 || io->count == 0 || io->lba_lo >= d->blocks ||
	    io->count > d->blocks - io->lba_lo)
		return UDI_X_BLK_STAT_RANGE;
	if (io->count > MAX_XFER / BLOCK)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (io->op == UDI_X_BLK_OP_READ)
		return UDI_OK;
	if (io->data_buf == NULL ||
	    io->data_buf->buf_size != (udi_size_t)io->count * BLOCK)
		return UDI_STAT_NOT_UNDERSTOOD;
	return d->read_only ? UDI_X_BLK_STAT_READ_ONLY : UDI_OK;
}

/* ---- udi_x_blk provider ------------------------------------------------------------------ */

static void
blk_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
put_hex(char *p, udi_ubit32_t v, int digits)
{
	while (digits-- > 0) {
		p[digits] = "0123456789ABCDEF"[v & 15];
		v >>= 4;
	}
}

/* "NVDIMM 8086-00123456": vendor and serial number of the first module, or
 * "NVDIMM range 0002" */
static void
identify(const disk_t *d, char *p)
{
	if (d->range->vendor != 0 || d->range->serial != 0) {
		udi_strcpy(p, "NVDIMM 0000-00000000");
		put_hex(p + 7, d->range->vendor, 4);
		put_hex(p + 12, d->range->serial, 8);
	} else {
		udi_strcpy(p, "NVDIMM range 0000");
		put_hex(p + 13, d->range->index, 4);
	}
}

static void
fill_info(const disk_t *d, udi_x_blk_info_cb_t *cb)
{
	cb->meta_version = UDI_X_BLK_VERSION;
	cb->max_req = QUEUE;
	cb->n_ind = 0;			/* the disks never change */
	cb->instance_flags = 0;
	cb->flags = UDI_X_BLK_F_FUA | (d->read_only ? UDI_X_BLK_F_READ_ONLY : 0);
	cb->block_size = BLOCK;
	cb->blocks_lo = d->blocks;
	cb->blocks_hi = 0;
	cb->media_gen = 1;
	cb->max_transfer = d->blocks < MAX_XFER / BLOCK ? d->blocks : MAX_XFER / BLOCK;
	cb->opt_transfer = 0;
	cb->max_discard = cb->discard_gran = 0;
	cb->align_offset = 0;
	cb->phys_shift = 0;
	cb->reserved = 0;
	udi_memset(cb->ident, 0, sizeof cb->ident);
	identify(d, (char *)cb->ident);
}

static void
blk_bind_req(udi_x_blk_info_cb_t *cb)
{
	chan_t *channel = UDI_GCB(cb)->context;
	disk_t *d = disk_of(UDI_GCB(cb));

	if (cb->meta_version != UDI_X_BLK_VERSION) {
		cb->meta_version = UDI_X_BLK_VERSION;
		udi_x_blk_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (!channel->rdata->running || d->range == NULL || d->bound) {
		udi_x_blk_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	d->bound = TRUE;
	fill_info(d, cb);
	udi_x_blk_bind_ack(cb, UDI_OK);
}

/* The current request ends in its own time: half of a write would be worse. */
static void
blk_unbind_req(udi_x_blk_info_cb_t *cb)
{
	disk_t *d = disk_of(UDI_GCB(cb));

	d->bound = FALSE;
	while (d->n > d->busy)
		answer(d->q[--d->n], 0, UDI_STAT_TERMINATED);
	d->unbind = cb;
	unbind_child(d);
}

static void
blk_info_req(udi_x_blk_info_cb_t *cb)
{
	fill_info(disk_of(UDI_GCB(cb)), cb);
	udi_x_blk_info_ack(cb, UDI_OK);
}

static void
blk_io_req(udi_x_blk_io_cb_t *io)
{
	disk_t *d = disk_of(UDI_GCB(io));
	udi_status_t st = check(d, io);

	if (st != UDI_OK) {
		answer(io, 0, st);
		return;
	}
	d->q[d->n++] = io;
	if (!d->busy)
		step(d);
}

/* There are no events. */
static void
blk_event_res(udi_x_blk_event_cb_t *cb)
{
	(void)cb;
}

/* ---- bind, in the order of the functions ---------------------------------------------------- */

/* After a failure the management agent unbinds, which frees everything. */
static void
bind_done(rdata_t *rd, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	rd->bound_cb = NULL;
	rd->running = st == UDI_OK;
	udi_channel_event_complete(cb, st);
}

static void
refuse(rdata_t *rd, const char *why)
{
	udi_debug_printf("nvdimm: %s\n", why);
	bind_done(rd, UDI_STAT_CANNOT_BIND);
}

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

/* plat_reg<n>_size or plat_reg<n>_base. Only a platform bus has them. */
static void
get_reg_attr(rdata_t *rd, udi_cb_t *gcb, int n, const char *what,
	     udi_instance_attr_get_call_t *callback)
{
	udi_strcpy(rd->attr_name, "plat_reg0_");
	rd->attr_name[8] = (char)('0' + n);
	udi_strcpy(rd->attr_name + 10, what);
	udi_instance_attr_get(callback, gcb, rd->attr_name, 0, rd->attr, sizeof rd->attr);
}

static void set_up_disks(rdata_t *rd, udi_cb_t *gcb);

static void
disk_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;
	disk_t *d = &rd->disk[rd->probe];
	const nfit_range_t *r = &rd->nfit.range[rd->probe];

	d->pio = h;
	d->range = r;
	d->blocks = r->size_lo / BLOCK;
	/* Without a module that vouches for the range nobody knows its state.
	 * After a failure there may be something to rescue. */
	d->read_only = r->modules == 0 ||
		       (r->state & (NFIT_SAVE_FAILED | NFIT_RESTORE_FAILED |
				    NFIT_FLUSH_FAILED | NFIT_NOT_ARMED)) != 0;
	udi_debug_printf("nvdimm: range %u: %08x bytes at %08x:%08x, state %x%s\n",
			 (unsigned)r->index, (unsigned)r->size_lo, (unsigned)r->base_hi,
			 (unsigned)r->base_lo, (unsigned)r->state,
			 d->read_only ? ", read-only" : "");
	rd->probe++;
	set_up_disks(rd, gcb);
}

static void
got_disk_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->disk[rd->probe].mem = mem;
	udi_pio_map(disk_mapped, gcb, (udi_ubit32_t)rd->probe + 1, 0,
		    rd->nfit.range[rd->probe].size_lo, disk_list, NELEM(disk_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
skip_disk(rdata_t *rd, udi_cb_t *gcb, const char *why)
{
	udi_debug_printf("nvdimm: range %u is not used: %s\n",
			 (unsigned)rd->nfit.range[rd->probe].index, why);
	rd->probe++;
	set_up_disks(rd, gcb);
}

/* Writing to another device's memory would be worse than not to start. */
static void
got_disk_base(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	const nfit_range_t *r = &rd->nfit.range[rd->probe];

	if (type == UDI_ATTR_ARRAY8 && length == 8 &&
	    (UDI_ATTR32_GET(rd->attr) != r->base_lo ||
	     UDI_ATTR32_GET(rd->attr + 4) != r->base_hi)) {
		skip_disk(rd, gcb, "its register set is somewhere else");
		return;
	}
	udi_mem_alloc(got_disk_mem, gcb, MEM_BYTES, UDI_MEM_MOVABLE);
}

static void
got_disk_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	if (type != UDI_ATTR_UBIT32 || length != 4) {
		/* The bus stated the size of the table, so it states them all. */
		if (rd->table_room != 0) {
			skip_disk(rd, gcb, "it has no register set");
			return;
		}
	} else if (UDI_ATTR32_GET(rd->attr) != rd->nfit.range[rd->probe].size_lo) {
		skip_disk(rd, gcb, "its register set has another size");
		return;
	}
	get_reg_attr(rd, gcb, rd->probe + 1, "base", got_disk_base);
}

static void
set_up_disks(rdata_t *rd, udi_cb_t *gcb)
{
	const char *why;
	int i;

	if (rd->probe < rd->nfit.n_ranges) {
		why = nfit_range_problem(&rd->nfit, rd->probe);
		if (why != NULL)
			skip_disk(rd, gcb, why);
		else
			get_reg_attr(rd, gcb, rd->probe + 1, "size", got_disk_size);
		return;
	}
	for (i = 0; i < UNITS && rd->disk[i].range == NULL; i++)
		;
	if (i == UNITS)
		refuse(rd, "no usable range");
	else
		bind_done(rd, UDI_OK);
}

static void
release_table(rdata_t *rd)
{
	udi_pio_unmap(rd->table_pio);
	rd->table_pio = UDI_NULL_PIO_HANDLE;
	udi_mem_free(rd->table_mem);
	rd->table_mem = NULL;
}

static void
use_table(rdata_t *rd, udi_cb_t *gcb)
{
	const char *why = nfit_parse((udi_ubit8_t *)(rd->table_mem + M_DATA),
				     rd->table_size, &rd->nfit);

	release_table(rd);
	if (why != NULL) {
		refuse(rd, why);
		return;
	}
	udi_debug_printf("nvdimm: %d persistent ranges, platform capabilities %x\n",
			 rd->nfit.n_ranges + rd->nfit.n_more, (unsigned)rd->nfit.caps);
	if (rd->nfit.n_more != 0)
		udi_debug_printf("nvdimm: only the first %d are used\n", UNITS);
	/* These are for platforms whose memory controller loses what it holds
	 * when the power fails. Their addresses are not among the register sets. */
	if (rd->nfit.have_hints && !(rd->nfit.caps & (NFIT_CAP_CPU_CACHE | NFIT_CAP_MEM_CTRL)))
		udi_debug_printf("nvdimm: the flush hints of the table are not used\n");
	set_up_disks(rd, gcb);
}

static void read_table(rdata_t *rd, udi_cb_t *gcb);

static void
table_read(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t size;

	(void)buf;
	(void)result;
	if (st != UDI_OK) {
		refuse(rd, "the NFIT cannot be read");
		return;
	}
	if (rd->table_size != 0) {
		use_table(rd, gcb);
		return;
	}
	size = nfit_length((udi_ubit8_t *)(rd->table_mem + M_DATA));
	release_table(rd);
	if (size < NFIT_HEADER || size > MAX_TABLE ||
	    (rd->table_room != 0 && size > rd->table_room) ||
	    size + M_DATA * 4 > rd->init.limits.max_legal_alloc) {
		refuse(rd, "no NFIT, or one of an impossible length");
		return;
	}
	rd->table_size = size;
	read_table(rd, gcb);
}

static void
table_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->table_pio = h;
	udi_pio_trans(table_read, gcb, h, 0, NULL, rd->table_mem);
}

static void
got_table_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t size = rd->table_size != 0 ? rd->table_size : NFIT_HEADER;

	rd->table_mem = mem;
	rd->table_mem[M_COUNT] = size;
	udi_pio_map(table_mapped, gcb, 0, 0, size, table_list, NELEM(table_list),
		    UDI_PIO_NEVERSWAP | UDI_PIO_STRICTORDER, 0, 0);
}

/* First the header, which has the length, and then everything. */
static void
read_table(rdata_t *rd, udi_cb_t *gcb)
{
	udi_mem_alloc(got_table_mem, gcb,
		      M_DATA * 4 + (rd->table_size != 0 ? rd->table_size : NFIT_HEADER),
		      UDI_MEM_MOVABLE);
}

static void
got_table_room(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	if (type == UDI_ATTR_UBIT32 && length == 4) {
		rd->table_room = UDI_ATTR32_GET(rd->attr);
		if (rd->table_room < NFIT_HEADER) {
			refuse(rd, "register set 0 is too small for an NFIT");
			return;
		}
	}
	read_table(rd, gcb);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	get_reg_attr(rd, gcb, 0, "size", got_table_room);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;		/* memory is bytes, see swap_words() */
	if (st != UDI_OK) {
		/* bus_cb stays NULL, so nothing else would free it */
		udi_cb_free(UDI_GCB(cb));
		bind_done(rd, st);
		return;
	}
	udi_dma_constraints_free(constraints);
	rd->bus_cb = cb;
	udi_buf_path_alloc(got_path, UDI_GCB(cb));
}

/* The children are gone, and with them all requests. */
static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;
	disk_t *d;

	release_table(rd);
	for (d = rd->disk; d < rd->disk + UNITS; d++) {
		udi_pio_unmap(d->pio);
		d->pio = UDI_NULL_PIO_HANDLE;
		udi_mem_free(d->mem);
		d->mem = NULL;
		d->range = NULL;
	}
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	rd->have_path = FALSE;
	udi_cb_free(UDI_GCB(cb));
	rd->unbind = NULL;
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- management ------------------------------------------------------------------------------ */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
set_string(udi_instance_attr_list_t *a, const char *name, const char *value)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, value);
	a->attr_length = (udi_ubit8_t)(udi_strlen(value) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	char text[UDI_X_BLK_IDENT_LEN];

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_next = 0;
		break;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the children never change */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	while (rd->enum_next < UNITS && rd->disk[rd->enum_next].range == NULL)
		rd->enum_next++;
	if (!rd->running || rd->enum_next == UNITS) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	set_string(a++, "blk_kind", "disk");
	identify(&rd->disk[rd->enum_next], text);
	set_string(a++, "identifier", text);
	text[0] = (char)('0' + rd->enum_next);
	text[1] = 0;
	set_string(a++, "address_locator", text);
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = (udi_ubit32_t)rd->enum_next++;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_BLK);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_bus_bind_cb_t *bus_cb = rd->bus_cb;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || bus_cb == NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->running = FALSE;
	rd->unbind = cb;
	rd->bus_cb = NULL;
	udi_bus_unbind_req(bus_cb);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack,
	udi_intr_attach_ack_unused, udi_intr_detach_ack_unused
};
static udi_x_blk_provider_ops_t blk_ops = {
	blk_channel_event_ind, blk_bind_req, blk_unbind_req, blk_info_req,
	blk_io_req, blk_event_res
};

static const udi_ubit8_t op_flags[6] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 3, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_BLK, META_BLK, UDI_X_BLK_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&blk_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
