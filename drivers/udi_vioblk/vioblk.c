/*
 * drivers/udi_vioblk/vioblk.c -- UDI driver for the virtio block device
 * (OASIS VIRTIO 1.2 §5.2) over virtio-PCI.  The transport, device
 * initialisation and virtqueues are the shared library in drivers/virtio
 * (virtio.h).  Strict ISO C90, one region.
 *
 * Until the planned udi_x_blk metalanguage exists the disk is presented
 * through standard udi_scsi: this driver is a SCSI host-adapter driver
 * (HD) with one child, LUN 0, a direct-access device, and
 * vioblk_scsi.c turns its CDBs into virtio-blk requests (the
 * translation is kept apart so it can go when udi_x_blk comes).  The
 * PD's requests run one at a time, in order.
 *
 * Features: VIRTIO_F_VERSION_1, VIRTIO_BLK_F_SEG_MAX, _BLK_SIZE (the
 * logical block size), _RO (writes refused: DATA PROTECT), _FLUSH
 * (SYNCHRONIZE CACHE becomes VIRTIO_BLK_T_FLUSH; without it there is no
 * volatile cache and the command is a no-op), VIRTIO_F_EVENT_IDX.
 * GET_ID gives the serial (VPD page 0x80, the enumeration identifier).
 * A configuration change re-reads the capacity: a new one is reported
 * once as UNIT ATTENTION 06/2A/09 (CAPACITY DATA HAS CHANGED).
 *
 * Data: requests are copied through DMA pages (one page for the request
 * header and status, VB_NDATA pages of data); a transfer larger than
 * those pages (or than the device's seg_max) is split into several
 * virtio requests.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_SCSI_VERSION	0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_scsi.h>

#include "../virtio/virtio.h"
#include "vioblk_scsi.h"

/* ---- indices (udiprops.txt) ------------------------------------------- */

#define VB_META_BUS	1
#define VB_META_SCSI	2

#define VB_OPS_DEV	1
#define VB_OPS_SCSI	2
#define VB_OPS_INTR	3

#define VB_CB_BUS_BIND		1
#define VB_CB_INTR_ATTACH	2
#define VB_CB_INTR_EVENT	3
#define VB_CB_INTR_DETACH	4
#define VB_CB_GCB		5

#define VB_N_ATTR		10

/* ---- the device (§5.2) -------------------------------------------------- */

#define VIRTIO_BLK_F_SIZE_MAX	1
#define VIRTIO_BLK_F_SEG_MAX	2
#define VIRTIO_BLK_F_RO		5
#define VIRTIO_BLK_F_BLK_SIZE	6
#define VIRTIO_BLK_F_FLUSH	9

#define VB_CFG_CAPACITY		0	/* le64, 512-byte sectors */
#define VB_CFG_SEG_MAX		12	/* le32 */
#define VB_CFG_BLK_SIZE		20	/* le32 */

#define VIRTIO_BLK_T_IN		0
#define VIRTIO_BLK_T_OUT	1
#define VIRTIO_BLK_T_FLUSH	4
#define VIRTIO_BLK_T_GET_ID	8
#define VIRTIO_BLK_S_OK		0
#define VIRTIO_BLK_S_IOERR	1
#define VIRTIO_BLK_S_UNSUPP	2
#define VIRTIO_BLK_ID_BYTES	20

#define VB_NDATA	16		/* data pages: 64 KiB per request */
#define VB_STATUS_OFF	64		/* in the control page */
#define VB_ID_OFF	128		/* GET_ID answer, control page */
#define VB_QLEN		8		/* PD requests waiting */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} vb_chan_t;

typedef struct {
	vio_dev_t	v;		/* first: the library's */

	vbx_dev_t	dev;
	udi_ubit8_t	cfg[8];
	udi_ubit32_t	seg_max;
	udi_ubit16_t	chunk_pages;	/* data pages per virtio request */
	vio_page_t	pg[1 + VB_NDATA];	/* control, then data */
	udi_boolean_t	have_pages;
	udi_buf_path_t	buf_path;
	udi_boolean_t	have_path;
	udi_ubit8_t	tag;		/* the one request's cookie */
	udi_boolean_t	id_done;	/* GET_ID answered (or failed) */
	udi_enumerate_cb_t *enum_wait;	/* START parked until then */
	udi_enumerate_cb_t *enum_new;	/* NEW: parked (no hot-plug) */
	udi_ubit8_t	enum_pos;

	/* the PD */
	udi_boolean_t	child_bound;
	udi_ubit16_t	max_sense;
	udi_scsi_bind_cb_t *unbind_wait;	/* waits for cur */
	udi_mgmt_cb_t	*devmgmt_wait;	/* UNBIND waits for the PD */
	udi_scsi_io_cb_t *q[VB_QLEN];
	udi_ubit8_t	q_head, q_n;

	/* the request in progress */
	udi_scsi_io_cb_t *cur;
	vbx_t		x;
	udi_ubit8_t	op;		/* VIRTIO_BLK_T_* in flight */
	udi_boolean_t	in_flight;	/* on the queue */
	udi_ubit32_t	done_bytes;	/* of x.bytes */
	udi_ubit32_t	chunk_bytes;	/* this virtio request's */
	udi_ubit16_t	copy_pg;	/* read copy-out position */
	udi_ubit8_t	sense[VBX_SENSE_LEN];
	udi_boolean_t	ua_pending;	/* capacity changed */
	udi_boolean_t	cap_reading;

	/* counters */
	udi_ubit32_t	n_read, n_write, n_flush, n_err, n_split;
} vb_rdata_t;

#define RD(v)	((vb_rdata_t *)(v))
#define CTL(rd)	((udi_ubit8_t *)(rd)->pg[0].va)

static void next_io(vb_rdata_t *rd);
static void io_finish(vb_rdata_t *rd);
static void chunk_start(vb_rdata_t *rd);
static void enum_answer(vb_rdata_t *rd, udi_enumerate_cb_t *cb);

/* ---- answers to the PD ----------------------------------------------------- */

static void
sense_written(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_scsi_io_cb_t *io = UDI_MCB(gcb, udi_scsi_io_cb_t);
	vb_rdata_t *rd = ((vb_chan_t *)gcb->context)->rdata;

	udi_scsi_io_nak(io, UDI_SCSI_STAT_NONZERO_STATUS_BYTE, 0x02, UDI_OK,
			buf);
	io_finish(rd);
}

/* CHECK CONDITION with autosense, for `cur`; io_finish follows */
static void
nak_sense(vb_rdata_t *rd, udi_scsi_io_cb_t *io, udi_ubit8_t key,
	  udi_ubit8_t asc, udi_ubit8_t ascq)
{
	udi_ubit16_t n = rd->max_sense;

	if (n == 0 || n > VBX_SENSE_LEN)
		n = VBX_SENSE_LEN;
	rd->n_err++;
	vbx_sense(rd->sense, key, asc, ascq);
	udi_buf_write(sense_written, UDI_GCB(io), rd->sense, n, NULL, 0, 0,
		      rd->buf_path);
}

static void
reply_written(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_scsi_io_cb_t *io = UDI_MCB(gcb, udi_scsi_io_cb_t);
	vb_rdata_t *rd = ((vb_chan_t *)gcb->context)->rdata;

	io->data_buf = buf;
	udi_scsi_io_ack(io);
	io_finish(rd);
}

/* `cur` answered: release a waiting unbind, start the next */
static void
io_finish(vb_rdata_t *rd)
{
	udi_scsi_bind_cb_t *u = rd->unbind_wait;

	rd->cur = NULL;
	if (u != NULL) {
		rd->unbind_wait = NULL;
		udi_scsi_unbind_ack(u);
	}
	if (rd->devmgmt_wait != NULL && !rd->child_bound) {
		udi_mgmt_cb_t *m = rd->devmgmt_wait;

		rd->devmgmt_wait = NULL;
		vio_teardown(&rd->v, m);
		return;
	}
	next_io(rd);
}

/* fail `cur` without sense (device gone, broken) */
static void
cur_fail(vb_rdata_t *rd, udi_status_t st)
{
	udi_scsi_io_cb_t *io = rd->cur;

	rd->in_flight = FALSE;
	rd->n_err++;
	udi_scsi_io_nak(io, st, 0, UDI_OK, NULL);
	io_finish(rd);
}

/* ---- virtio requests --------------------------------------------------------- */

/* queue one request: header (+ data pages) + status */
static void
submit(vb_rdata_t *rd, udi_ubit32_t type, udi_ubit32_t sec_lo,
       udi_ubit32_t sec_hi, udi_ubit32_t data_bytes, udi_boolean_t dev_writes,
       udi_ubit32_t data_bus_first)
{
	vio_seg_t seg[VB_NDATA + 2];
	udi_ubit8_t *c = CTL(rd);
	udi_ubit32_t left = data_bytes, n;
	int k = 0, p = 1;

	vio_put32(c, type);
	vio_put32(c + 4, 0);
	vio_put32(c + 8, sec_lo);
	vio_put32(c + 12, sec_hi);
	c[VB_STATUS_OFF] = 0xFF;	/* the device must overwrite it */
	seg[k].bus = rd->pg[0].bus;
	seg[k].len = 16;
	seg[k++].dev_writes = 0;
	if (data_bus_first != 0) {	/* GET_ID: inside the control page */
		seg[k].bus = data_bus_first;
		seg[k].len = data_bytes;
		seg[k++].dev_writes = 1;
		left = 0;
	}
	while (left > 0) {
		n = left > VIO_PAGE ? VIO_PAGE : left;
		seg[k].bus = rd->pg[p++].bus;
		seg[k].len = n;
		seg[k++].dev_writes = dev_writes;
		left -= n;
	}
	seg[k].bus = rd->pg[0].bus + VB_STATUS_OFF;
	seg[k].len = 1;
	seg[k++].dev_writes = 1;
	rd->op = (udi_ubit8_t)type;
	rd->in_flight = TRUE;
	if (!vio_vq_add(&rd->v.vq[0], seg, k, &rd->tag)) {
		udi_assert(0);		/* one request at a time: room */
	}
	vio_vq_publish(&rd->v, &rd->v.vq[0]);
}

static void
chunk_start(vb_rdata_t *rd)
{
	udi_scsi_io_cb_t *io = rd->cur;
	udi_ubit32_t left = rd->x.bytes - rd->done_bytes, n, k, b, spb, l, h;

	if (rd->v.gone || rd->v.broken) {	/* since the last chunk */
		cur_fail(rd, rd->v.gone ? UDI_SCSI_STAT_NOT_PRESENT :
			 UDI_STAT_HW_PROBLEM);
		return;
	}
	n = (udi_ubit32_t)rd->chunk_pages * VIO_PAGE;
	if (n > left)
		n = left;
	rd->chunk_bytes = n;
	if (n < left || rd->done_bytes > 0)
		rd->n_split++;
	/* the sector: (lba + done / block_size) * (block_size / 512) */
	b = rd->done_bytes / rd->dev.block_size;
	l = rd->x.lba_lo + b;
	h = rd->x.lba_hi + (l < b);
	spb = rd->dev.block_size / 512;
	for (k = 1; k < spb; k <<= 1) {	/* block sizes: powers of 2 */
		h = (h << 1) | (l >> 31);
		l <<= 1;
	}
	if (rd->x.kind == VBX_WRITE) {
		for (k = 0; k * VIO_PAGE < n; k++)
			udi_buf_read(io->data_buf, rd->done_bytes + k * VIO_PAGE,
				     n - k * VIO_PAGE > VIO_PAGE ? VIO_PAGE :
				     n - k * VIO_PAGE, rd->pg[1 + k].va);
		rd->n_write++;
		submit(rd, VIRTIO_BLK_T_OUT, l, h, n, FALSE, 0);
	} else {
		rd->n_read++;
		submit(rd, VIRTIO_BLK_T_IN, l, h, n, TRUE, 0);
	}
}

static void read_copied(udi_cb_t *gcb, udi_buf_t *buf);

/* read: copy page copy_pg of the chunk into the PD's buffer */
static void
read_copy(vb_rdata_t *rd)
{
	udi_scsi_io_cb_t *io = rd->cur;
	udi_ubit32_t off = (udi_ubit32_t)rd->copy_pg * VIO_PAGE, n;

	n = rd->chunk_bytes - off > VIO_PAGE ? VIO_PAGE : rd->chunk_bytes - off;
	/* may call back before it returns: nothing after this */
	udi_buf_write(read_copied, UDI_GCB(io), rd->pg[1 + rd->copy_pg].va, n,
		      io->data_buf, rd->done_bytes + off, n, rd->buf_path);
}

static void
trimmed(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_scsi_io_cb_t *io = UDI_MCB(gcb, udi_scsi_io_cb_t);
	vb_rdata_t *rd = ((vb_chan_t *)gcb->context)->rdata;

	io->data_buf = buf;
	udi_scsi_io_ack(io);
	io_finish(rd);
}

/* the whole transfer is done */
static void
rw_done(vb_rdata_t *rd)
{
	udi_scsi_io_cb_t *io = rd->cur;

	if (rd->x.kind == VBX_READ && io->data_buf != NULL &&
	    io->data_buf->buf_size > rd->x.bytes) {
		/* the buffer says how much came */
		udi_buf_write(trimmed, UDI_GCB(io), NULL, 0, io->data_buf,
			      rd->x.bytes, io->data_buf->buf_size - rd->x.bytes,
			      UDI_NULL_BUF_PATH);
		return;
	}
	udi_scsi_io_ack(io);
	io_finish(rd);
}

static void
read_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	vb_rdata_t *rd = ((vb_chan_t *)gcb->context)->rdata;
	udi_scsi_io_cb_t *io = rd->cur;

	io->data_buf = buf;
	if ((udi_ubit32_t)++rd->copy_pg * VIO_PAGE < rd->chunk_bytes) {
		read_copy(rd);
		return;
	}
	rd->done_bytes += rd->chunk_bytes;
	if (rd->done_bytes < rd->x.bytes)
		chunk_start(rd);
	else
		rw_done(rd);
}

/* GET_ID was answered, or never will be */
static void
id_over(vb_rdata_t *rd)
{
	udi_enumerate_cb_t *e = rd->enum_wait;

	rd->id_done = TRUE;
	rd->enum_wait = NULL;
	if (e != NULL)
		enum_answer(rd, e);
	next_io(rd);
}

/* the device finished the request in flight */
static void
request_done(vb_rdata_t *rd)
{
	udi_ubit8_t s = CTL(rd)[VB_STATUS_OFF];

	rd->in_flight = FALSE;
	if (rd->op == VIRTIO_BLK_T_GET_ID) {
		if (s == VIRTIO_BLK_S_OK) {
			udi_memcpy(rd->dev.serial, CTL(rd) + VB_ID_OFF,
				   VIRTIO_BLK_ID_BYTES);
			rd->dev.serial[VIRTIO_BLK_ID_BYTES] = 0;
		}
		udi_debug_printf("vioblk: serial \"%s\"%s\n", rd->dev.serial,
				 s == VIRTIO_BLK_S_OK ? "" : " (GET_ID failed)");
		id_over(rd);
		return;
	}
	if (rd->cur == NULL)
		return;
	if (s != VIRTIO_BLK_S_OK) {
		udi_debug_printf("vioblk: request type %d failed: status %d\n",
				 (int)rd->op, (int)s);
		if (s == VIRTIO_BLK_S_UNSUPP)
			nak_sense(rd, rd->cur, VBX_KEY_ILLEGAL_REQUEST, 0x20, 0);
		else if (rd->op == VIRTIO_BLK_T_OUT)
			nak_sense(rd, rd->cur, VBX_KEY_MEDIUM_ERROR, 0x0C, 0);
		else if (rd->op == VIRTIO_BLK_T_IN)
			nak_sense(rd, rd->cur, VBX_KEY_MEDIUM_ERROR, 0x11, 0);
		else
			nak_sense(rd, rd->cur, VBX_KEY_HARDWARE_ERROR, 0x44, 0);
		return;
	}
	switch (rd->op) {
	case VIRTIO_BLK_T_FLUSH:
		udi_scsi_io_ack(rd->cur);
		io_finish(rd);
		return;
	case VIRTIO_BLK_T_IN:
		rd->copy_pg = 0;
		read_copy(rd);
		return;
	default:			/* OUT */
		rd->done_bytes += rd->chunk_bytes;
		if (rd->done_bytes < rd->x.bytes)
			chunk_start(rd);
		else
			rw_done(rd);
		return;
	}
}

/* start the next PD request, if idle */
static void
next_io(vb_rdata_t *rd)
{
	udi_scsi_io_cb_t *io;
	vb_chan_t *ch;
	udi_ubit32_t len;

	while (rd->cur == NULL && !rd->in_flight && rd->q_n > 0 &&
	       rd->v.running && rd->id_done) {
		io = rd->q[rd->q_head];
		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % VB_QLEN);
		rd->q_n--;
		ch = UDI_GCB(io)->context;
		(void)ch;
		rd->cur = io;
		if (rd->v.gone) {
			cur_fail(rd, UDI_SCSI_STAT_NOT_PRESENT);
			continue;
		}
		if (rd->v.broken) {
			cur_fail(rd, UDI_STAT_HW_PROBLEM);
			continue;
		}
		if (rd->ua_pending && io->cdb_len > 0 &&
		    io->cdb_ptr[0] != 0x12 && io->cdb_ptr[0] != 0x03) {
			rd->ua_pending = FALSE;
			nak_sense(rd, io, VBX_KEY_UNIT_ATTENTION, 0x2A, 0x09);
			return;
		}
		len = io->data_buf != NULL ? (udi_ubit32_t)io->data_buf->buf_size
					   : 0;
		vbx_translate(&rd->dev, io->cdb_ptr, io->cdb_len, len, io->flags,
			      &rd->x);
		switch (rd->x.kind) {
		case VBX_REPLY:
			if (rd->x.data_len > 0 && io->data_buf != NULL &&
			    (io->flags & UDI_SCSI_DATA_IN)) {
				/* may call back at once: return after it */
				udi_buf_write(reply_written, UDI_GCB(io),
					      rd->x.data, rd->x.data_len,
					      io->data_buf, 0, len,
					      rd->buf_path);
				return;
			}
			udi_scsi_io_ack(io);
			io_finish(rd);
			return;
		case VBX_CHECK:
			nak_sense(rd, io, rd->x.key, rd->x.asc, rd->x.ascq);
			return;
		case VBX_FLUSH:
			rd->n_flush++;
			submit(rd, VIRTIO_BLK_T_FLUSH, 0, 0, 0, FALSE, 0);
			return;
		default:			/* READ, WRITE */
			rd->done_bytes = 0;
			chunk_start(rd);
			return;
		}
	}
}

/* ---- udi_scsi HD ops ------------------------------------------------------- */

static void
vb_scsi_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
vb_scsi_bind_req(udi_scsi_bind_cb_t *cb, udi_ubit16_t bind_flags,
		 udi_ubit16_t queue_depth, udi_ubit16_t max_sense_len,
		 udi_ubit16_t aen_buf_size)
{
	vb_chan_t *ch = UDI_GCB(cb)->context;
	vb_rdata_t *rd = ch->rdata;

	(void)bind_flags; (void)queue_depth; (void)aen_buf_size;
	if (ch->child_ID != 0 || !rd->v.running || rd->child_bound) {
		udi_scsi_bind_ack(cb, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	rd->max_sense = max_sense_len;
	udi_scsi_bind_ack(cb, 0, UDI_OK);
}

/* the PD's queued requests fail now; one in flight finishes first */
static void
vb_scsi_unbind_req(udi_scsi_bind_cb_t *cb)
{
	vb_chan_t *ch = UDI_GCB(cb)->context;
	vb_rdata_t *rd = ch->rdata;
	udi_mgmt_cb_t *m;

	udi_debug_printf("vioblk: SCSI unbind\n");
	while (rd->q_n > 0) {
		udi_scsi_io_cb_t *io = rd->q[rd->q_head];

		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % VB_QLEN);
		rd->q_n--;
		udi_scsi_io_nak(io, UDI_SCSI_STAT_NOT_PRESENT, 0, UDI_OK, NULL);
	}
	rd->child_bound = FALSE;
	if (rd->cur != NULL) {
		rd->unbind_wait = cb;
	} else
		udi_scsi_unbind_ack(cb);
	if ((m = rd->devmgmt_wait) != NULL && rd->cur == NULL) {
		rd->devmgmt_wait = NULL;
		vio_teardown(&rd->v, m);
	}
}

static void
vb_scsi_io_req(udi_scsi_io_cb_t *cb)
{
	vb_chan_t *ch = UDI_GCB(cb)->context;
	vb_rdata_t *rd = ch->rdata;

	if (rd->v.gone || !rd->child_bound) {
		udi_scsi_io_nak(cb, UDI_SCSI_STAT_NOT_PRESENT, 0, UDI_OK, NULL);
		return;
	}
	if (rd->q_n == VB_QLEN) {
		udi_scsi_io_nak(cb, UDI_STAT_RESOURCE_UNAVAIL, 0, UDI_OK, NULL);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % VB_QLEN] = cb;
	rd->q_n++;
	next_io(rd);
}

static void
vb_scsi_ctl_req(udi_scsi_ctl_cb_t *cb)
{
	vb_chan_t *ch = UDI_GCB(cb)->context;
	vb_rdata_t *rd = ch->rdata;

	/* nothing is queued at the device beyond the one request */
	udi_scsi_ctl_ack(cb, rd->v.gone ? UDI_SCSI_STAT_NOT_PRESENT : UDI_OK);
}

static void
vb_scsi_event_res(udi_scsi_event_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- the library's hooks ------------------------------------------------------ */

static void
capacity_got(vio_dev_t *v, udi_status_t st)
{
	vb_rdata_t *rd = RD(v);
	udi_ubit32_t lo, hi, spb = rd->dev.block_size / 512, k;

	rd->cap_reading = FALSE;
	if (st != UDI_OK)
		return;
	lo = vio_le32(rd->cfg);
	hi = vio_le32(rd->cfg + 4);
	for (k = 1; k < spb; k <<= 1) {		/* sectors to blocks */
		lo = (lo >> 1) | (hi << 31);
		hi >>= 1;
	}
	if (lo != rd->dev.blocks_lo || hi != rd->dev.blocks_hi) {
		udi_debug_printf("vioblk: capacity now %u:%u blocks (was "
				 "%u:%u)\n", (unsigned)hi, (unsigned)lo,
				 (unsigned)rd->dev.blocks_hi,
				 (unsigned)rd->dev.blocks_lo);
		rd->dev.blocks_lo = lo;
		rd->dev.blocks_hi = hi;
		rd->ua_pending = TRUE;
	}
}

static void
vb_config_changed(vio_dev_t *v)
{
	vb_rdata_t *rd = RD(v);

	if (v->gone || v->broken) {
		/* a request in flight will not complete */
		if (!rd->in_flight)
			return;
		if (rd->cur != NULL)
			cur_fail(rd, v->gone ? UDI_SCSI_STAT_NOT_PRESENT :
				 UDI_STAT_HW_PROBLEM);
		else {
			rd->in_flight = FALSE;
			id_over(rd);
		}
		return;
	}
	if (!rd->cap_reading)
		rd->cap_reading = vio_cfg_xfer(v, 0, NULL, 0, VB_CFG_CAPACITY,
					       8, rd->cfg, capacity_got);
}

static void
vb_queue_intr(vio_dev_t *v)
{
	/* also with nothing in flight: a used entry is then an error, which
	 * vio_vq_used notices */
	while (vio_vq_used(v, &v->vq[0], NULL) != NULL)
		request_done(RD(v));
	if (v->broken)
		vb_config_changed(v);
}

static void
vb_running(vio_dev_t *v)
{
	vb_rdata_t *rd = RD(v);

	/* the serial: GET_ID into the control page */
	submit(rd, VIRTIO_BLK_T_GET_ID, 0, 0, VIRTIO_BLK_ID_BYTES, TRUE,
	       rd->pg[0].bus + VB_ID_OFF);
}

/* start: pages, buffer path, capacity, block size, seg_max */
static void st_pages(vio_dev_t *v, udi_status_t st);
static void st_path(udi_cb_t *gcb, udi_buf_path_t path);
static void st_cap(vio_dev_t *v, udi_status_t st);
static void st_bsize(vio_dev_t *v, udi_status_t st);
static void st_segmax(vio_dev_t *v, udi_status_t st);

static void
vb_start(vio_dev_t *v)
{
	vb_rdata_t *rd = RD(v);

	rd->dev.block_size = 512;
	rd->dev.read_only = vio_has(v, VIRTIO_BLK_F_RO);
	rd->dev.flush = vio_has(v, VIRTIO_BLK_F_FLUSH);
	vio_pages_alloc(v, rd->pg, 1 + VB_NDATA, st_pages);
}

static void
st_pages(vio_dev_t *v, udi_status_t st)
{
	if (st != UDI_OK) {
		vio_start_done(v, st);
		return;
	}
	RD(v)->have_pages = TRUE;
	udi_buf_path_alloc(st_path, v->d_gcb);
}

static void
st_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	vb_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	rd->have_path = TRUE;
	(void)vio_cfg_xfer(&rd->v, 0, NULL, 0, VB_CFG_BLK_SIZE, 4, rd->cfg,
			   st_bsize);
}

static void
st_bsize(vio_dev_t *v, udi_status_t st)
{
	vb_rdata_t *rd = RD(v);
	udi_ubit32_t b = vio_le32(rd->cfg);

	if (st != UDI_OK) {
		vio_start_done(v, st);
		return;
	}
	if (vio_has(v, VIRTIO_BLK_F_BLK_SIZE)) {
		/* a power of two, 512 to one page */
		if (b < 512 || b > VIO_PAGE || (b & (b - 1)) != 0) {
			udi_debug_printf("vioblk: block size %u not supported\n",
					 (unsigned)b);
			vio_start_done(v, UDI_STAT_NOT_SUPPORTED);
			return;
		}
		rd->dev.block_size = b;
	}
	(void)vio_cfg_xfer(v, 0, NULL, 0, VB_CFG_SEG_MAX, 4, rd->cfg,
			   st_segmax);
}

static void
st_segmax(vio_dev_t *v, udi_status_t st)
{
	vb_rdata_t *rd = RD(v);
	udi_ubit32_t n = VB_NDATA;

	if (st != UDI_OK) {
		vio_start_done(v, st);
		return;
	}
	rd->seg_max = vio_has(v, VIRTIO_BLK_F_SEG_MAX) ? vio_le32(rd->cfg) : 0;
	if (rd->seg_max != 0 && rd->seg_max < n)
		n = rd->seg_max;
	if (n + 2 > v->vq[0].size)	/* header + data + status */
		n = v->vq[0].size - 2;
	if (n < 1) {
		vio_start_done(v, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	rd->chunk_pages = (udi_ubit16_t)n;
	(void)vio_cfg_xfer(v, 0, NULL, 0, VB_CFG_CAPACITY, 8, rd->cfg, st_cap);
}

static void
st_cap(vio_dev_t *v, udi_status_t st)
{
	vb_rdata_t *rd = RD(v);

	if (st != UDI_OK) {
		vio_start_done(v, st);
		return;
	}
	rd->dev.blocks_lo = 0;
	rd->dev.blocks_hi = 0;
	capacity_got(v, UDI_OK);	/* sets them (and ua_pending: clear) */
	rd->ua_pending = FALSE;
	udi_debug_printf("vioblk: %u:%u blocks of %u bytes%s%s, %u pages per "
			 "request\n", (unsigned)rd->dev.blocks_hi,
			 (unsigned)rd->dev.blocks_lo,
			 (unsigned)rd->dev.block_size,
			 rd->dev.read_only ? ", read-only" : "",
			 rd->dev.flush ? ", write cache (flush)" : "",
			 (unsigned)rd->chunk_pages);
	vio_start_done(v, UDI_OK);
}

static void
vb_release(vio_dev_t *v)
{
	vb_rdata_t *rd = RD(v);

	if (rd->have_pages)
		vio_pages_free(rd->pg, 1 + VB_NDATA);
	rd->have_pages = FALSE;
	if (rd->have_path)
		udi_buf_path_free(rd->buf_path);
	rd->have_path = FALSE;
	udi_debug_printf("vioblk: released (%u reads, %u writes, %u flushes, "
			 "%u errors, %u split)\n", (unsigned)rd->n_read,
			 (unsigned)rd->n_write, (unsigned)rd->n_flush,
			 (unsigned)rd->n_err, (unsigned)rd->n_split);
}

const vio_driver_t vio_driver = {
	VIRTIO_ID_BLOCK, "vioblk",
	(1UL << VIRTIO_BLK_F_SEG_MAX) | (1UL << VIRTIO_BLK_F_RO) |
	(1UL << VIRTIO_BLK_F_BLK_SIZE) | (1UL << VIRTIO_BLK_F_FLUSH) |
	(1UL << VIRTIO_F_EVENT_IDX), 0,
	1, { 32, 0, 0 },
	VB_OPS_INTR, VB_CB_INTR_ATTACH, VB_CB_INTR_EVENT, VB_CB_INTR_DETACH,
	VB_CB_GCB,
	vb_start, vb_running, vb_queue_intr, vb_config_changed, vb_release
};

/* ---- enumeration: LUN 0 --------------------------------------------------- */

static void
set_attr(udi_instance_attr_list_t *a, const char *name,
	 udi_instance_attr_type_t t, const void *val, udi_ubit8_t len)
{
	udi_strcpy(a->attr_name, name);
	udi_memcpy(a->attr_value, val, len);
	a->attr_length = len;
	a->attr_type = t;
}

static void
attr32(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t val)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, val);
	a->attr_length = sizeof (udi_ubit32_t);
	a->attr_type = UDI_ATTR_UBIT32;
}

static void
attr_str(udi_instance_attr_list_t *a, const char *name, const char *s)
{
	set_attr(a, name, UDI_ATTR_STRING, s, (udi_ubit8_t)(udi_strlen(s) + 1));
}

static void
enum_answer(vb_rdata_t *rd, udi_enumerate_cb_t *cb)
{
	udi_instance_attr_list_t *a = cb->attr_list;
	udi_ubit8_t lun[8];

	if (!rd->v.running || rd->v.gone) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	attr32(a++, "scsi_bus", 0);
	attr32(a++, "scsi_target", 0);
	udi_memset(lun, 0, sizeof lun);
	set_attr(a++, "scsi_lun", UDI_ATTR_ARRAY8, lun, 8);
	attr32(a++, "scsi_dev_type", 0);
	attr32(a++, "scsi_dev_pqual", 0);
	attr_str(a++, "scsi_vendor_id", "VIRTIO");
	attr_str(a++, "scsi_product_id", "VIRTIO BLOCK");
	attr_str(a++, "scsi_product_rev", "0001");
	attr_str(a++, "identifier", rd->dev.serial[0] ? rd->dev.serial :
		 "virtio-blk");
	attr_str(a++, "address_locator", "0");
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = 0;
	rd->enum_pos = 1;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, VB_OPS_SCSI);
}

static void
vb_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	vb_rdata_t *rd = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->id_done && rd->v.running) {
			rd->enum_wait = cb;	/* the serial first */
			return;
		}
		enum_answer(rd, cb);
		return;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:
		if (rd->enum_new != NULL) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
			return;
		}
		rd->enum_new = cb;	/* one disk: nothing new comes */
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

/* ---- management ------------------------------------------------------------- */

static void
vb_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
vb_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	vb_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->devmgmt_wait != NULL ||
	    rd->v.unbind_mgmt != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	udi_debug_printf("vioblk: unbind\n");
	if (rd->enum_new != NULL) {
		udi_enumerate_cb_t *e = rd->enum_new;

		rd->enum_new = NULL;
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	}
	if (rd->child_bound || rd->cur != NULL) {
		rd->devmgmt_wait = cb;	/* the PD's unbind first */
		return;
	}
	vio_teardown(&rd->v, cb);
}

static void
vb_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------- */

static udi_mgmt_ops_t vb_mgmt_ops = {
	vb_usage_ind,
	vb_enumerate_req,
	vb_devmgmt_req,
	vb_final_cleanup_req
};

static udi_scsi_hd_ops_t vb_scsi_ops = {
	vb_scsi_channel_event_ind,
	vb_scsi_bind_req,
	vb_scsi_unbind_req,
	vb_scsi_io_req,
	vb_scsi_ctl_req,
	vb_scsi_event_res
};

static const udi_ubit8_t vb_flags[8] = { 0 };

static udi_primary_init_t vb_primary_init = {
	&vb_mgmt_ops,
	vb_flags,
	0,			/* mgmt scratch */
	VB_N_ATTR,		/* enumeration attr list length */
	sizeof (vb_rdata_t),
	0,
	0
};

static udi_ops_init_t vb_ops_init_list[] = {
	{ VB_OPS_DEV, VB_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vio_bus_device_ops, vb_flags },
	{ VB_OPS_SCSI, VB_META_SCSI, UDI_SCSI_HD_OPS_NUM, sizeof (vb_chan_t),
	  (udi_ops_vector_t *)&vb_scsi_ops, vb_flags },
	{ VB_OPS_INTR, VB_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vio_intr_handler_ops, vb_flags },
	{ 0 }
};

static udi_cb_init_t vb_cb_init_list[] = {
	{ VB_CB_BUS_BIND, VB_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ VB_CB_INTR_ATTACH, VB_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0,
	  NULL },
	{ VB_CB_INTR_EVENT, VB_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ VB_CB_INTR_DETACH, VB_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,
	  NULL },
	{ 0 }
};

static udi_gcb_init_t vb_gcb_init_list[] = {
	{ VB_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&vb_primary_init,
	NULL,
	vb_ops_init_list,
	vb_cb_init_list,
	vb_gcb_init_list,
	NULL
};
