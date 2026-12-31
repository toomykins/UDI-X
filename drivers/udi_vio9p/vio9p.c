/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_vio9p/vio9p.c -- UDI driver for the virtio 9P transport, a
 * udi_gio provider (v9p_gio.h). The transport, the initialization and the
 * virtqueue are the library in drivers/virtio. See PROVENANCE.md. One region,
 * strict C90.
 *
 * The device has one queue. A request is a descriptor chain: the T-message in
 * device-readable buffers, then device-writable buffers for the R-message.
 * The driver copies both through the DMA pages of a slot.
 *
 *   - The reply area is always a whole V9P_MSIZE. The device treats a reply
 *     that does not fit as a driver error and stops for good, so the driver
 *     also refuses messages that ask for more.
 *   - The device cannot take a request back. After a timeout or an unbind the
 *     client gets its request back at once, but the slot and its pages stay
 *     with the device until it returns them or is reset.
 *   - One slot is for Tflush alone. Otherwise a client whose requests all
 *     hang could not cancel any of them.
 *   - A timer looks at the queue every second while requests are out. It
 *     finds replies whose interrupt was lost, and requests that are too old,
 *     in a slot or waiting for one.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>

#include "../virtio/virtio.h"
#include "v9p_gio.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2
#define OPS_INTR	3

#define CB_BUS_BIND	1
#define CB_INTR_ATTACH	2
#define CB_INTR_EVENT	3
#define CB_INTR_DETACH	4
#define CB_GCB		5

#define DEVICE_TYPE	9		/* 9P transport */
#define F_MOUNT_TAG	0		/* feature: the device has a tag */
#define CFG_TAG_LEN	0		/* le16 */
#define CFG_TAG		2
#define TAG_MAX		VIO_CFG_MAX	/* QEMU allows 31 */

/* 9P: every message starts with size[4] type[1] tag[2] */
#define P9_HDR		7
#define P9_RLERROR	7
#define P9_TREADDIR	40
#define P9_TVERSION	100		/* msize[4] version[s] */
#define P9_RERROR	107
#define P9_TFLUSH	108		/* oldtag[2] */
#define P9_TREAD	116		/* fid[4] offset[8] count[4] */
#define P9_TWRITE	118		/* fid[4] offset[8] count[4] data */
#define P9_COUNT_AT	19		/* of the three with a count */
#define P9_DATA_AT	23
#define P9_RDATA	11		/* Rread, Rreaddir: header, count[4] */

#define SIDE		(V9P_MSIZE / VIO_PAGE)	/* pages for one message */
#define NSLOTS		(V9P_ACTIVE + 1)
#define FLUSH_SLOT	V9P_ACTIVE
#define NPAGES		(NSLOTS * 2 * SIDE)

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

enum { FREE, SENT, COPYING };

typedef struct {
	int		state;
	udi_gio_xfer_cb_t *cb;		/* NULL: its client has left */
	vio_page_t	*out, *in;	/* SIDE pages each */
	udi_ubit8_t	type;
	udi_ubit16_t	tag;
	udi_ubit8_t	age;		/* seconds in the device */
	udi_ubit32_t	len, done;	/* of the reply, while COPYING */
} slot_t;

/* a request that waits for a slot */
typedef struct {
	udi_gio_xfer_cb_t *cb;
	udi_boolean_t	flush;		/* a Tflush */
	udi_ubit8_t	age;		/* seconds */
} wait_t;

typedef struct {
	vio_dev_t	v;		/* first: the library's */

	vio_page_t	page[NPAGES];
	udi_boolean_t	have_pages;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_ubit8_t	cfg[2];
	udi_ubit16_t	tag_len;
	udi_ubit8_t	tag[TAG_MAX];	/* the mount tag */

	slot_t		slot[NSLOTS];
	wait_t		q[V9P_QUEUE];	/* Tflush first, then the oldest */
	udi_ubit8_t	q_n;
	udi_ubit8_t	copying;	/* requests in udi_buf_write() */
	udi_boolean_t	timer_on;

	udi_boolean_t	child_bound;
	udi_gio_bind_cb_t *child_unbind;	/* waits for copying */
	udi_ubit32_t	n_rpc, n_failed, n_unseen;
} rdata_t;

#define RD(v)	((rdata_t *)(v))

static void next(rdata_t *rd);

/* ---- answers ------------------------------------------------------------------- */

static void
answer(rdata_t *rd, udi_gio_xfer_cb_t *cb, udi_status_t st)
{
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else {
		rd->n_failed++;
		udi_gio_xfer_nak(cb, st);
	}
}

static udi_gio_xfer_cb_t *
dequeue(rdata_t *rd, udi_ubit8_t i)
{
	udi_gio_xfer_cb_t *cb = rd->q[i].cb;

	rd->q_n--;
	for (; i < rd->q_n; i++)
		rd->q[i] = rd->q[i + 1];
	return cb;
}

/* There is room. A Tflush goes before the others: they may wait for the very
 * request that it cancels. */
static void
enqueue(rdata_t *rd, udi_gio_xfer_cb_t *cb, udi_boolean_t flush)
{
	udi_ubit8_t i = rd->q_n++;

	for (; flush && i > 0 && !rd->q[i - 1].flush; i--)
		rd->q[i] = rd->q[i - 1];
	rd->q[i].cb = cb;
	rd->q[i].flush = flush;
	rd->q[i].age = 0;
}

/* Return every request that is not being copied. The device keeps the slots. */
static void
fail_all(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb;
	int i;

	for (i = 0; i < NSLOTS; i++)
		if (rd->slot[i].state == SENT && rd->slot[i].cb != NULL) {
			cb = rd->slot[i].cb;
			rd->slot[i].cb = NULL;
			answer(rd, cb, st);
		}
	while (rd->q_n > 0)
		answer(rd, dequeue(rd, 0), st);
}

/* The status for a device that no longer works, or UDI_OK. */
static udi_status_t
dead(rdata_t *rd)
{
	return rd->v.gone ? UDI_STAT_NOT_RESPONDING :
	       rd->v.broken ? UDI_STAT_HW_PROBLEM : UDI_OK;
}

/* A udi_buf_write() is done and its request answered. */
static void
copy_ended(rdata_t *rd)
{
	udi_gio_bind_cb_t *u = rd->child_unbind;

	rd->copying--;
	if (u != NULL && rd->copying == 0) {
		rd->child_unbind = NULL;
		udi_gio_unbind_ack(u);
	}
}

/* ---- replies -------------------------------------------------------------------- */

static void copied(udi_cb_t *gcb, udi_buf_t *buf);

/* The next page of the reply. The last one also cuts the buffer to length. */
static void
copy(rdata_t *rd, slot_t *s)
{
	udi_buf_t *buf = s->cb->data_buf;
	udi_ubit32_t at = s->done, n = s->len - at;
	udi_size_t replaced;

	if (n > VIO_PAGE)
		n = VIO_PAGE;
	s->done += n;
	replaced = s->done == s->len ? buf->buf_size - at : n;
	/* may call back before it returns: nothing after this */
	udi_buf_write(copied, UDI_GCB(s->cb), s->in[at / VIO_PAGE].va, n, buf,
		      at, replaced, rd->path);
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);
	slot_t *s = rd->slot;

	while (s->state != COPYING || s->cb != cb)
		s++;
	cb->data_buf = buf;
	if (s->done < s->len) {
		copy(rd, s);
		return;
	}
	s->state = FREE;
	s->cb = NULL;
	answer(rd, cb, rd->child_unbind != NULL ? UDI_STAT_TERMINATED : UDI_OK);
	copy_ended(rd);
	next(rd);
}

/* The device has returned slot s and says that it wrote n bytes. */
static void
reply(rdata_t *rd, slot_t *s, udi_ubit32_t n)
{
	const udi_ubit8_t *h = s->in[0].va;
	udi_gio_xfer_cb_t *cb = s->cb;
	udi_status_t st = UDI_OK;
	int i;

	s->state = FREE;
	s->cb = NULL;
	if (cb == NULL) {
		udi_debug_printf("vio9p: late reply to tag %u dropped\n",
				 (unsigned)s->tag);
		return;
	}
	for (i = 0; i < SIDE; i++)
		udi_dma_mem_barrier(s->in[i].dmah);
	if (n == 0)
		st = UDI_STAT_ABORTED;		/* a Tflush took effect */
	else if (n < P9_HDR || n > V9P_MSIZE || vio_le32(h) != n ||
		 vio_le16(h + 5) != s->tag ||
		 (h[4] != s->type + 1 && h[4] != P9_RLERROR && h[4] != P9_RERROR)) {
		udi_debug_printf("vio9p: bad reply to type %d: %u bytes\n",
				 (int)s->type, (unsigned)n);
		st = UDI_STAT_HW_PROBLEM;
	} else if (n > cb->data_buf->buf_size)
		st = UDI_STAT_DATA_OVERRUN;
	if (st != UDI_OK) {
		answer(rd, cb, st);
		return;
	}
	s->state = COPYING;
	s->cb = cb;
	s->len = n;
	s->done = 0;
	rd->copying++;
	copy(rd, s);
}

/* Take what the device has returned. The number of replies. */
static int
reap(rdata_t *rd)
{
	udi_ubit32_t n = 0;
	slot_t *s;
	int k = 0;

	while ((s = vio_vq_used(&rd->v, &rd->v.vq[0], &n)) != NULL) {
		k++;
		reply(rd, s, n);
	}
	if (dead(rd) != UDI_OK)
		fail_all(rd, dead(rd));
	else
		next(rd);
	return k;
}

/* ---- the timer ------------------------------------------------------------------- */

static void tick(udi_cb_t *gcb);

/* Run the timer if a slot is in the device. */
static void
watch(rdata_t *rd)
{
	udi_time_t t;
	int i;

	if (rd->timer_on || !rd->v.running || dead(rd) != UDI_OK)
		return;
	for (i = 0; i < NSLOTS && rd->slot[i].state != SENT; i++)
		;
	if (i == NSLOTS)
		return;
	t.seconds = 1;
	t.nanoseconds = 0;
	rd->timer_on = TRUE;
	udi_timer_start(tick, rd->v.d_gcb, t);
}

static void
tick(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	udi_gio_xfer_cb_t *cb;
	slot_t *s;
	udi_ubit8_t i;
	int n;

	rd->timer_on = FALSE;
	n = reap(rd);
	if (n > 0) {
		rd->n_unseen += (udi_ubit32_t)n;
		udi_debug_printf("vio9p: %d replies without an interrupt\n", n);
	}
	for (s = rd->slot; s < rd->slot + NSLOTS; s++) {
		if (s->state != SENT || s->cb == NULL || ++s->age <= V9P_TIMEOUT)
			continue;
		udi_debug_printf("vio9p: type %d, tag %u timed out\n",
				 (int)s->type, (unsigned)s->tag);
		cb = s->cb;
		s->cb = NULL;
		answer(rd, cb, UDI_STAT_TIMEOUT);
	}
	/* The slots may never come back, so waiting has an end too. */
	for (i = 0; i < rd->q_n; ) {
		if (++rd->q[i].age <= V9P_TIMEOUT) {
			i++;
			continue;
		}
		udi_debug_printf("vio9p: a waiting request timed out\n");
		answer(rd, dequeue(rd, i), UDI_STAT_TIMEOUT);
	}
	watch(rd);
}

/* ---- requests ---------------------------------------------------------------------- */

/*
 * Check the message in cb and copy its start to h, P9_DATA_AT bytes. FALSE if
 * it is incomplete, or if the device would choke on it.
 */
static udi_boolean_t
parse(udi_gio_xfer_cb_t *cb, udi_ubit8_t *h, udi_ubit32_t *len)
{
	udi_size_t have = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_ubit32_t size, count, need;

	udi_memset(h, 0, P9_DATA_AT);
	if (have < P9_HDR)
		return FALSE;
	udi_buf_read(cb->data_buf, 0, have < P9_DATA_AT ? have : P9_DATA_AT, h);
	*len = size = vio_le32(h);
	if (size < P9_HDR || size > V9P_MSIZE || size > have)
		return FALSE;
	count = vio_le32(h + P9_COUNT_AT);
	switch (h[4]) {
	case P9_TVERSION:
		need = P9_HDR + 4;
		break;
	case P9_TFLUSH:
		need = P9_HDR + 2;
		break;
	case P9_TREAD:
	case P9_TREADDIR:
		if (count > V9P_MSIZE - P9_RDATA)
			return FALSE;
		need = P9_DATA_AT;
		break;
	case P9_TWRITE:
		if (count > V9P_MSIZE - P9_DATA_AT)
			return FALSE;
		need = P9_DATA_AT + count;
		break;
	default:
		need = P9_HDR;
		break;
	}
	return size >= need;
}

static slot_t *
free_slot(rdata_t *rd, udi_boolean_t flush)
{
	int i;

	for (i = 0; i < NSLOTS; i++)
		if (rd->slot[i].state == FREE && (i != FLUSH_SLOT || flush))
			return &rd->slot[i];
	return NULL;
}

static void
send(rdata_t *rd, slot_t *s, udi_gio_xfer_cb_t *cb, const udi_ubit8_t *h,
     udi_ubit32_t len)
{
	vio_seg_t seg[2 * SIDE];
	udi_ubit32_t at, n;
	udi_ubit8_t *msize;
	int k = 0, i;

	for (at = 0; at < len; at += n, k++) {
		n = len - at < VIO_PAGE ? len - at : VIO_PAGE;
		udi_buf_read(cb->data_buf, at, n, s->out[k].va);
		seg[k].bus = s->out[k].bus;
		seg[k].len = n;
		seg[k].dev_writes = 0;
	}
	if (h[4] == P9_TVERSION && vio_le32(h + P9_HDR) > V9P_MSIZE) {
		msize = (udi_ubit8_t *)s->out[0].va + P9_HDR;
		vio_put32(msize, V9P_MSIZE);
	}
	for (i = 0; i < k; i++)
		udi_dma_mem_barrier(s->out[i].dmah);
	for (i = 0; i < SIDE; i++, k++) {
		seg[k].bus = s->in[i].bus;
		seg[k].len = VIO_PAGE;
		seg[k].dev_writes = 1;
	}
	s->state = SENT;
	s->cb = cb;
	s->type = h[4];
	s->tag = vio_le16(h + 5);
	s->age = 0;
	rd->n_rpc++;
	/* The queue has room for every slot. */
	if (!vio_vq_add(&rd->v.vq[0], seg, k, s))
		udi_assert(0);
	vio_vq_publish(&rd->v, &rd->v.vq[0]);
	watch(rd);
}

/* Send what waits, in order, as far as there are slots. */
static void
next(rdata_t *rd)
{
	udi_ubit8_t h[P9_DATA_AT];
	udi_ubit32_t len = 0;
	slot_t *s;

	while (rd->q_n > 0 && rd->v.running && dead(rd) == UDI_OK) {
		(void)parse(rd->q[0].cb, h, &len);	/* passed before */
		s = free_slot(rd, rd->q[0].flush);
		if (s == NULL)
			return;
		send(rd, s, dequeue(rd, 0), h, len);
	}
}

static void
rpc(rdata_t *rd, udi_gio_xfer_cb_t *cb)
{
	udi_ubit8_t h[P9_DATA_AT], old[P9_DATA_AT];
	udi_ubit32_t len = 0, n = 0;
	udi_boolean_t flush;
	slot_t *s;
	udi_ubit8_t i;

	if (!parse(cb, h, &len)) {
		answer(rd, cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	flush = h[4] == P9_TFLUSH;
	/* The server does not know the requests that wait here. It would
	 * answer the Tflush, and get the request itself afterwards. */
	for (i = 0; flush && i < rd->q_n; i++) {
		(void)parse(rd->q[i].cb, old, &n);
		if (vio_le16(old + 5) == vio_le16(h + P9_HDR)) {
			answer(rd, dequeue(rd, i), UDI_STAT_ABORTED);
			break;
		}
	}
	s = flush || rd->q_n == 0 ? free_slot(rd, flush) : NULL;
	if (s != NULL)
		send(rd, s, cb, h, len);
	else if (rd->q_n < V9P_QUEUE)
		enqueue(rd, cb, flush);
	else
		answer(rd, cb, UDI_STAT_BUSY);
}

static void
tag_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);

	cb->data_buf = buf;
	answer(rd, cb, UDI_OK);
	copy_ended(rd);
}

static void
read_tag(rdata_t *rd, udi_gio_xfer_cb_t *cb)
{
	const udi_gio_rw_params_t *p = cb->tr_params;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;

	if (p->offset_hi != 0 || p->offset_lo > rd->tag_len ||
	    len > (udi_size_t)(rd->tag_len - p->offset_lo)) {
		answer(rd, cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (len == 0) {
		answer(rd, cb, UDI_OK);
		return;
	}
	rd->copying++;
	udi_buf_write(tag_copied, UDI_GCB(cb), rd->tag + p->offset_lo, len,
		      cb->data_buf, 0, len, rd->path);
}

/* ---- the library's hooks ------------------------------------------------------------- */

static void
queue_intr(vio_dev_t *v)
{
	(void)reap(RD(v));
}

static void
config_changed(vio_dev_t *v)
{
	/* The tag never changes. */
	if (dead(RD(v)) != UDI_OK)
		fail_all(RD(v), dead(RD(v)));
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	vio_start_done(&rd->v, UDI_OK);
}

static void
got_pages(vio_dev_t *v, udi_status_t st)
{
	rdata_t *rd = RD(v);
	int i;

	if (st != UDI_OK) {
		vio_start_done(v, st);
		return;
	}
	rd->have_pages = TRUE;
	for (i = 0; i < NSLOTS; i++) {
		rd->slot[i].out = &rd->page[i * 2 * SIDE];
		rd->slot[i].in = rd->slot[i].out + SIDE;
	}
	udi_buf_path_alloc(got_path, v->d_gcb);
}

static void
got_tag(vio_dev_t *v, udi_status_t st)
{
	if (st != UDI_OK) {
		vio_start_done(v, st);
		return;
	}
	vio_pages_alloc(v, RD(v)->page, NPAGES, got_pages);
}

/* Bytes of device configuration that are mapped. */
static udi_ubit32_t
cfg_size(vio_dev_t *v)
{
	if (v->devcfg == UDI_NULL_PIO_HANDLE)
		return 0;
	return v->transport == VIO_T_PCI ? v->cap[VIRTIO_PCI_CAP_DEVICE_CFG].len :
	       v->mmio_size - VIRTIO_MMIO_CONFIG;
}

static void
got_tag_len(vio_dev_t *v, udi_status_t st)
{
	rdata_t *rd = RD(v);
	udi_ubit16_t n = vio_le16(rd->cfg);

	if (st == UDI_OK && (n > TAG_MAX || (udi_ubit32_t)n + CFG_TAG > cfg_size(v))) {
		udi_debug_printf("vio9p: a mount tag of %u bytes\n", (unsigned)n);
		st = UDI_STAT_NOT_SUPPORTED;
	}
	if (st != UDI_OK) {
		vio_start_done(v, st);
		return;
	}
	rd->tag_len = n;
	if (n == 0)
		got_tag(v, UDI_OK);
	else if (!vio_cfg_xfer(v, 0, NULL, 0, CFG_TAG, n, rd->tag, got_tag))
		vio_start_done(v, UDI_STAT_HW_PROBLEM);
}

static void
start(vio_dev_t *v)
{
	rdata_t *rd = RD(v);

	if (v->vq[0].size < NSLOTS * 2 * SIDE) {
		udi_debug_printf("vio9p: a queue of %d entries is too short\n",
				 (int)v->vq[0].size);
		vio_start_done(v, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (!vio_has(v, F_MOUNT_TAG) || cfg_size(v) < CFG_TAG) {
		got_tag(v, UDI_OK);		/* an export without a name */
		return;
	}
	if (!vio_cfg_xfer(v, 0, NULL, 0, CFG_TAG_LEN, 2, rd->cfg, got_tag_len))
		vio_start_done(v, UDI_STAT_HW_PROBLEM);
}

/* The device has been reset, so it has no page any more. */
static void
release(vio_dev_t *v)
{
	rdata_t *rd = RD(v);

	if (rd->have_pages)
		vio_pages_free(rd->page, NPAGES);
	rd->have_pages = FALSE;
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	rd->have_path = FALSE;
	udi_debug_printf("vio9p: released after %u messages, %u failed, "
			 "%u without an interrupt\n", (unsigned)rd->n_rpc,
			 (unsigned)rd->n_failed, (unsigned)rd->n_unseen);
}

const vio_driver_t vio_driver = {
	DEVICE_TYPE, "vio9p",
	(1UL << F_MOUNT_TAG) | (1UL << VIRTIO_F_EVENT_IDX), 0,
	1, { 64, 0, 0 },
	OPS_INTR, CB_INTR_ATTACH, CB_INTR_EVENT, CB_INTR_DETACH, CB_GCB,
	start, NULL, queue_intr, config_changed, release
};

/* ---- udi_gio provider ----------------------------------------------------------------- */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	chan_t *ch = UDI_GCB(cb)->context;
	rdata_t *rd = ch->rdata;

	if (!rd->v.running || rd->child_bound || ch->child_ID != 0) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	udi_gio_bind_ack(cb, rd->tag_len, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->child_bound = FALSE;
	fail_all(rd, UDI_STAT_TERMINATED);
	if (rd->copying > 0)
		rd->child_unbind = cb;
	else
		udi_gio_unbind_ack(cb);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (!rd->child_bound || !rd->v.running)
		answer(rd, cb, UDI_STAT_INVALID_STATE);
	else if (cb->op == UDI_GIO_OP_READ)
		read_tag(rd, cb);
	else if (cb->op != V9P_OP_RPC)
		answer(rd, cb, UDI_STAT_NOT_SUPPORTED);
	else if (dead(rd) != UDI_OK)
		answer(rd, cb, dead(rd));
	else
		rpc(rd, cb);
}

/* ---- management -------------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->v.running || dead(rd) != UDI_OK)
			break;
		udi_strcpy(a[0].attr_name, "gio_type");
		udi_strcpy((char *)a[0].attr_value, "9p");
		a[0].attr_length = 3;
		a[0].attr_type = UDI_ATTR_STRING;
		udi_strcpy(a[1].attr_name, "address_locator");
		udi_strcpy((char *)a[1].attr_value, "0");
		a[1].attr_length = 2;
		a[1].attr_type = UDI_ATTR_STRING;
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
		return;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the one child never changes */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->v.unbind_mgmt != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The child has gone before, and its requests with it. */
	if (rd->timer_on)
		udi_timer_cancel(rd->v.d_gcb);
	rd->timer_on = FALSE;
	vio_teardown(&rd->v, cb);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_gio_provider_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req,
	udi_gio_event_res_unused
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vio_bus_device_ops, op_flags },
	{ OPS_GIO, META_GIO, UDI_GIO_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&gio_ops, op_flags },
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vio_intr_handler_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
