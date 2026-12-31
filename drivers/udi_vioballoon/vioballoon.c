/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_vioballoon/vioballoon.c -- UDI driver for the traditional
 * virtio memory balloon (VIRTIO 1.2 section 5.5), a udi_gio provider
 * (balloon_gio.h). The transport, the initialisation and the virtqueues are
 * the shared library in drivers/virtio. See PROVENANCE.md. One region, strict
 * C90.
 *
 * Who owns a page
 *   Each page in the balloon is a DMA page of its own, allocated from the
 *   environment and never handed to anyone else, so memory in use cannot get
 *   into the balloon. From the moment its number goes to the device until the
 *   device has acknowledged its return, the driver neither touches nor frees
 *   it. This holds with and without VIRTIO_BALLOON_F_MUST_TELL_HOST. If the
 *   device does not answer, the pages stay where they are until the device
 *   has been reset at unbind.
 *
 * The requests
 *   One runs at a time, in these phases:
 *	P_FRESH		read num_pages, so that the limit is current
 *	P_ALLOC		inflate only: up to VB_BATCH pages
 *	P_DEVICE	their numbers are in the inflate or deflate queue
 *	P_TELL		write `actual', once for the whole request
 *	P_COPY		the answer goes into the client's buffer
 *   P_ALLOC and P_DEVICE repeat until the request is satisfied. If the client
 *   leaves in between, the part that has begun is still finished.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>

#include "../virtio/virtio.h"
#include "balloon_gio.h"

#define VB_META_BUS	1
#define VB_META_GIO	2

#define VB_OPS_DEV	1
#define VB_OPS_GIO	2
#define VB_OPS_INTR	3

#define VB_CB_BUS_BIND		1
#define VB_CB_INTR_ATTACH	2
#define VB_CB_INTR_EVENT	3
#define VB_CB_INTR_DETACH	4
#define VB_CB_EVENT		5
#define VB_CB_GCB		6

/* section 5.5 */
#define VIRTIO_ID_BALLOON		5
#define VIRTIO_BALLOON_F_MUST_TELL_HOST	0
#define VIRTIO_BALLOON_F_STATS_VQ	1
#define VIRTIO_BALLOON_F_DEFLATE_ON_OOM	2
#define VB_CFG_NUM_PAGES		0	/* le32 */
#define VB_CFG_ACTUAL			4	/* le32 */
#define VB_CFG_SIZE			8	/* what every device has */
#define VB_PFN_SHIFT			12

#define VQ_INFLATE	0
#define VQ_DEFLATE	1
#define VQ_STATS	2

/* Pages per allocation of bookkeeping, and per request to the device. A
 * batch_t stays below the 4000 bytes that every environment can allocate. */
#define VB_BATCH	128
#define VB_UNKNOWN	0xFFFFFFFFUL	/* not a possible number of pages */

typedef struct batch {
	struct batch	*next;
	udi_ubit16_t	n;		/* pg[0..n-1] are in the balloon */
	vio_page_t	pg[VB_BATCH];
} batch_t;

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} vb_chan_t;

enum { P_IDLE, P_FRESH, P_ALLOC, P_DEVICE, P_TELL, P_COPY,
       P_LEAVE,			/* unbind: tell the device about it */
       P_CLOSED };		/* the library has the region now */

typedef struct {
	vio_dev_t	v;		/* first: the library's */

	vio_page_t	pg[2];
#define PG_PFN		0
#define PG_STATS	1
	udi_boolean_t	have_pages;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;

	batch_t		*top;		/* all but this one are full */
	udi_ubit32_t	actual;		/* pages in all batches */
	udi_ubit32_t	target;		/* num_pages as last read */

	/* the configuration structure */
	udi_ubit32_t	told;		/* `actual' as the device knows it */
	udi_ubit32_t	telling;
	udi_ubit8_t	cfg[4];
	udi_boolean_t	cfg_busy, cfg_again;

	/* the request that runs */
	int		phase;
	udi_gio_xfer_cb_t *cur;		/* NULL: nobody waits for it */
	udi_gio_op_t	op;
	udi_ubit32_t	want, done;	/* pages */
	udi_ubit16_t	flight;		/* pages being moved: behind top->n
					   or the last ones before it */
	udi_boolean_t	emptying;	/* it is the driver's own, for unbind */
	udi_boolean_t	timer_on;
	udi_boolean_t	stuck;		/* it timed out, still in the device */
	udi_ubit8_t	answer[BALLOON_STATE_SIZE];

	udi_gio_xfer_cb_t *q[BALLOON_QUEUE];
	udi_ubit8_t	q_head, q_n;

	udi_boolean_t	stats_held;	/* the device has the stats page */

	udi_boolean_t	child_bound;
	udi_gio_bind_cb_t *child_unbind;	/* waits for child_gone() */
	udi_gio_event_cb_t *ev;
	udi_boolean_t	ev_out;		/* the client has ev */
	udi_ubit8_t	ev_pending;

	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	n_in, n_out;	/* pages, for the last message */
} vb_rdata_t;

#define RD(v)	((vb_rdata_t *)(v))
#define CHAN_RD(gcb)	((vb_rdata_t *)((vb_chan_t *)(gcb)->context)->rdata)

static void proceed(vb_rdata_t *rd);
static void move(vb_rdata_t *rd);

static udi_boolean_t
usable(vb_rdata_t *rd)
{
	return rd->v.running && !rd->v.broken && !rd->v.gone && !rd->stuck;
}

static udi_status_t
why_not(vb_rdata_t *rd)
{
	return rd->v.gone ? UDI_STAT_NOT_RESPONDING : UDI_STAT_HW_PROBLEM;
}

/* ---- events for the client --------------------------------------------- */

static void
send_event(vb_rdata_t *rd)
{
	if (rd->ev == NULL || rd->ev_out || rd->ev_pending == 0 ||
	    rd->child_unbind != NULL)
		return;
	rd->ev->event_code = rd->ev_pending;
	rd->ev_pending = 0;
	rd->ev_out = TRUE;
	udi_gio_event_ind(rd->ev);
}

static void
event(vb_rdata_t *rd, udi_ubit8_t what)
{
	rd->ev_pending |= what;
	send_event(rd);
}

/* An unbinding client gets its answer once the driver holds none of its
 * control blocks and its own event block is back. */
static void
child_gone(vb_rdata_t *rd)
{
	udi_gio_bind_cb_t *cb = rd->child_unbind;

	if (cb == NULL || rd->phase == P_COPY || rd->ev_out)
		return;
	if (rd->ev != NULL)
		udi_cb_free(UDI_GCB(rd->ev));
	rd->ev = NULL;
	rd->child_unbind = NULL;
	rd->child_bound = FALSE;
	udi_gio_unbind_ack(cb);
}

/* ---- the configuration structure --------------------------------------- */

static void cfg_done(vio_dev_t *v, udi_status_t st);

/* Write `actual' if it is news to the device, and read num_pages. If the
 * library is busy, vb_config_changed() comes back here. */
static void
cfg_go(vb_rdata_t *rd)
{
	udi_ubit8_t w[4];

	if (!rd->cfg_again || rd->cfg_busy || rd->phase == P_CLOSED ||
	    !rd->v.running || rd->v.gone)
		return;
	rd->telling = rd->phase == P_LEAVE ? 0 : rd->actual;
	vio_put32(w, rd->telling);
	rd->cfg_again = FALSE;
	rd->cfg_busy = TRUE;
	/* may call back before it returns */
	if (!vio_cfg_xfer(&rd->v, VB_CFG_ACTUAL, w,
			  (udi_ubit8_t)(rd->telling != rd->told ? 4 : 0),
			  VB_CFG_NUM_PAGES, 4, rd->cfg, cfg_done)) {
		rd->cfg_busy = FALSE;
		rd->cfg_again = TRUE;
	}
}

/* proceed() is called when it is done. Nothing after this. */
static void
sync_cfg(vb_rdata_t *rd)
{
	rd->cfg_again = TRUE;
	if (rd->v.gone)
		proceed(rd);
	else
		cfg_go(rd);
}

static udi_boolean_t
cfg_settled(vb_rdata_t *rd)
{
	return !rd->cfg_busy && (!rd->cfg_again || rd->v.gone);
}

static void
cfg_done(vio_dev_t *v, udi_status_t st)
{
	vb_rdata_t *rd = RD(v);
	udi_ubit32_t target;

	rd->cfg_busy = FALSE;
	if (st != UDI_OK)
		v->broken = TRUE;
	else {
		rd->told = rd->telling;
		target = vio_le32(rd->cfg);
		if (target != rd->target) {
			rd->target = target;
			event(rd, BALLOON_EV_TARGET);
		}
	}
	cfg_go(rd);
	if (cfg_settled(rd))
		proceed(rd);
}

/* ---- requests: the end ------------------------------------------------- */

static void
flush(vb_rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb;

	while (rd->q_n > 0) {
		cb = rd->q[rd->q_head];
		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % BALLOON_QUEUE);
		rd->q_n--;
		udi_gio_xfer_nak(cb, st);
	}
}

static void
nak_cur(vb_rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->cur;

	rd->cur = NULL;
	if (cb != NULL)
		udi_gio_xfer_nak(cb, st);
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	vb_rdata_t *rd = CHAN_RD(gcb);
	udi_gio_xfer_cb_t *cb = rd->cur;

	cb->data_buf = buf;
	rd->cur = NULL;
	rd->phase = P_IDLE;
	if (rd->child_unbind != NULL) {
		udi_gio_xfer_nak(cb, UDI_STAT_TERMINATED);
		child_gone(rd);
	} else
		udi_gio_xfer_ack(cb);
	proceed(rd);
}

/* the request is over, one way or the other */
static void
finish(vb_rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t off = 0, len = 4, flags = 0;

	rd->emptying = FALSE;
	if (rd->cur == NULL || st != UDI_OK) {
		rd->phase = P_IDLE;
		nak_cur(rd, st);
		proceed(rd);
		return;
	}
	if (rd->op == UDI_GIO_OP_READ) {
		if (vio_has(&rd->v, VIRTIO_BALLOON_F_STATS_VQ))
			flags |= rd->stats_held ? BALLOON_F_STATS :
				 BALLOON_F_STATS | BALLOON_F_STATS_WANTED;
		if (vio_has(&rd->v, VIRTIO_BALLOON_F_DEFLATE_ON_OOM))
			flags |= BALLOON_F_BELOW_TARGET;
		vio_put32(rd->answer + BALLOON_STATE_TARGET, rd->target);
		vio_put32(rd->answer + BALLOON_STATE_ACTUAL, rd->actual);
		vio_put32(rd->answer + BALLOON_STATE_FLAGS, flags);
		off = ((udi_gio_rw_params_t *)rd->cur->tr_params)->offset_lo;
		len = (udi_ubit32_t)rd->cur->data_buf->buf_size;
	} else
		vio_put32(rd->answer, rd->done);
	rd->phase = P_COPY;
	/* may call back before it returns: nothing after this */
	udi_buf_write(copied, UDI_GCB(rd->cur), rd->answer + off, len,
		      rd->cur->data_buf, 0, len, rd->path);
}

/* ---- statistics -------------------------------------------------------- */

/* The device keeps the buffer until it wants new values. */
static void
stats_reap(vb_rdata_t *rd)
{
	if (!rd->stats_held || vio_vq_used(&rd->v, &rd->v.vq[VQ_STATS], NULL) == NULL)
		return;
	rd->stats_held = FALSE;
	event(rd, BALLOON_EV_STATS);
}

static udi_status_t
stats_send(vb_rdata_t *rd, udi_buf_t *buf)
{
	vio_seg_t seg;

	stats_reap(rd);
	if (rd->stats_held)
		return UDI_STAT_BUSY;
	seg.bus = rd->pg[PG_STATS].bus;
	seg.len = (udi_ubit32_t)buf->buf_size;
	seg.dev_writes = 0;
	udi_buf_read(buf, 0, buf->buf_size, rd->pg[PG_STATS].va);
	udi_dma_mem_barrier(rd->pg[PG_STATS].dmah);
	if (!vio_vq_add(&rd->v.vq[VQ_STATS], &seg, 1, rd))
		return UDI_STAT_HW_PROBLEM;
	rd->stats_held = TRUE;
	/* an event for the values that have just arrived would be wrong */
	rd->ev_pending &= (udi_ubit8_t)~BALLOON_EV_STATS;
	vio_vq_publish(&rd->v, &rd->v.vq[VQ_STATS]);
	return UDI_OK;
}

/* ---- moving pages ------------------------------------------------------ */

static void
stop_timer(vb_rdata_t *rd)
{
	if (rd->timer_on)
		udi_timer_cancel(rd->v.d_gcb);
	rd->timer_on = FALSE;
}

static void
drop_empty_batch(vb_rdata_t *rd)
{
	batch_t *b = rd->top;

	if (b == NULL || b->n > 0)
		return;
	rd->top = b->next;
	udi_mem_free(b);
}

/* The device has acknowledged the pages in flight. */
static void
commit(vb_rdata_t *rd)
{
	batch_t *b = rd->top;

	stop_timer(rd);
	if (rd->stuck)
		udi_debug_printf("vioballoon: the device has answered after all\n");
	rd->stuck = FALSE;
	if (rd->op == BALLOON_OP_INFLATE) {
		b->n = (udi_ubit16_t)(b->n + rd->flight);
		rd->actual += rd->flight;
		rd->n_in += rd->flight;
	} else {
		b->n = (udi_ubit16_t)(b->n - rd->flight);
		rd->actual -= rd->flight;
		rd->n_out += rd->flight;
		vio_pages_free(&b->pg[b->n], rd->flight);
		drop_empty_batch(rd);
	}
	rd->done += rd->flight;
	rd->flight = 0;
	move(rd);
}

/* Has it? It may have, without an interrupt. */
static udi_boolean_t
acknowledged(vb_rdata_t *rd)
{
	return rd->phase == P_DEVICE &&
	       vio_vq_used(&rd->v, &rd->v.vq[rd->op == BALLOON_OP_INFLATE ?
			   VQ_INFLATE : VQ_DEFLATE], NULL) != NULL;
}

/* The device is no use any more. Pages in flight stay in flight. */
static void
failed(vb_rdata_t *rd)
{
	if (rd->phase == P_DEVICE) {
		stop_timer(rd);
		finish(rd, why_not(rd));
	}
}

static void
expired(udi_cb_t *gcb)
{
	vb_rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	if (acknowledged(rd)) {
		udi_debug_printf("vioballoon: finished without an interrupt\n");
		commit(rd);
		return;
	}
	if (rd->v.broken) {
		failed(rd);
		return;
	}
	udi_debug_printf("vioballoon: no answer for %u pages\n",
			 (unsigned)rd->flight);
	rd->stuck = TRUE;
	nak_cur(rd, UDI_STAT_TIMEOUT);
	flush(rd, UDI_STAT_HW_PROBLEM);
	if (rd->unbind != NULL)
		finish(rd, UDI_STAT_TIMEOUT);
}

/* Queue the numbers of the pages in flight, pg[0..flight-1]. */
static void
send(vb_rdata_t *rd, const vio_page_t *pg)
{
	vio_vq_t *q = &rd->v.vq[rd->op == BALLOON_OP_INFLATE ? VQ_INFLATE :
				VQ_DEFLATE];
	vio_seg_t seg;
	udi_time_t t;
	udi_ubit16_t i;

	for (i = 0; i < rd->flight; i++)
		vio_put32((udi_ubit8_t *)rd->pg[PG_PFN].va + 4 * i,
			  pg[i].bus >> VB_PFN_SHIFT);
	udi_dma_mem_barrier(rd->pg[PG_PFN].dmah);
	seg.bus = rd->pg[PG_PFN].bus;
	seg.len = 4 * (udi_ubit32_t)rd->flight;
	seg.dev_writes = 0;
	if (!vio_vq_add(q, &seg, 1, rd))
		udi_assert(0);		/* the queue is empty */
	rd->phase = P_DEVICE;
	t.seconds = BALLOON_TIMEOUT;
	t.nanoseconds = 0;
	rd->timer_on = TRUE;
	udi_timer_start(expired, rd->v.d_gcb, t);
	vio_vq_publish(&rd->v, q);
}

static void
got_pages(vio_dev_t *v, udi_status_t st)
{
	vb_rdata_t *rd = RD(v);
	vio_page_t *pg = &rd->top->pg[rd->top->n];
	udi_ubit16_t i;

	if (st == UDI_OK) {
		/* The device takes whole pages: a block that begins inside a
		 * page would cost its neighbours their data. */
		for (i = 0; i < rd->flight && (pg[i].bus & (BALLOON_PAGE - 1)) == 0; i++)
			;
		if (i == rd->flight && usable(rd) && rd->cur != NULL) {
			send(rd, pg);
			return;
		}
		if (i < rd->flight)
			udi_debug_printf("vioballoon: page at %08x not aligned\n",
					 (unsigned)pg[i].bus);
		vio_pages_free(pg, rd->flight);
	}
	/* no pages, or nobody wants them any more: that was it */
	rd->flight = 0;
	drop_empty_batch(rd);
	rd->want = rd->done;
	move(rd);
}

static void
got_batch(udi_cb_t *gcb, void *mem)
{
	vb_rdata_t *rd = gcb->context;
	batch_t *b = mem;

	b->next = rd->top;
	b->n = 0;
	rd->top = b;
	vio_pages_alloc(&rd->v, b->pg, rd->flight, got_pages);
}

/* The next part of the request, or its end. */
static void
move(vb_rdata_t *rd)
{
	batch_t *b = rd->top;
	udi_ubit32_t n = rd->want - rd->done, limit;

	if (!usable(rd)) {
		finish(rd, why_not(rd));
		return;
	}
	if (rd->op == UDI_GIO_OP_READ) {
		stats_reap(rd);
		finish(rd, UDI_OK);
		return;
	}
	if (rd->op == BALLOON_OP_INFLATE)
		limit = rd->target > rd->actual ? rd->target - rd->actual : 0;
	else if (rd->emptying ||
		 vio_has(&rd->v, VIRTIO_BALLOON_F_DEFLATE_ON_OOM))
		limit = rd->actual;
	else
		limit = rd->actual > rd->target ? rd->actual - rd->target : 0;
	if (n > limit)
		n = limit;
	if (n == 0 || (rd->cur == NULL && !rd->emptying)) {
		if (rd->actual == rd->told) {
			finish(rd, UDI_OK);
			return;
		}
		rd->phase = P_TELL;
		sync_cfg(rd);
		return;
	}
	if (rd->op == BALLOON_OP_DEFLATE) {
		rd->flight = (udi_ubit16_t)(n < b->n ? n : b->n);
		send(rd, &b->pg[b->n - rd->flight]);
		return;
	}
	rd->phase = P_ALLOC;
	if (b == NULL || b->n == VB_BATCH) {
		rd->flight = (udi_ubit16_t)(n < VB_BATCH ? n : VB_BATCH);
		udi_mem_alloc(got_batch, rd->v.d_gcb, sizeof (batch_t),
			      UDI_MEM_NOZERO);
		return;
	}
	limit = (udi_ubit32_t)VB_BATCH - b->n;
	rd->flight = (udi_ubit16_t)(n < limit ? n : limit);
	vio_pages_alloc(&rd->v, &b->pg[b->n], rd->flight, got_pages);
}

/* ---- requests: the beginning ------------------------------------------- */

/* P_IDLE: start something */
static void
next(vb_rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb;
	udi_ubit8_t w[4];
	udi_status_t st;

	while (rd->unbind == NULL && rd->q_n > 0) {
		cb = rd->q[rd->q_head];
		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % BALLOON_QUEUE);
		rd->q_n--;
		if (!usable(rd)) {
			udi_gio_xfer_nak(cb, why_not(rd));
			continue;
		}
		if (cb->op == BALLOON_OP_STATS) {
			st = stats_send(rd, cb->data_buf);
			if (st == UDI_OK)
				udi_gio_xfer_ack(cb);
			else
				udi_gio_xfer_nak(cb, st);
			continue;
		}
		rd->cur = cb;
		rd->op = cb->op;
		rd->want = rd->done = 0;
		if (cb->op != UDI_GIO_OP_READ) {
			udi_buf_read(cb->data_buf, 0, 4, w);
			rd->want = vio_le32(w);
		}
		rd->phase = P_FRESH;
		sync_cfg(rd);
		return;
	}
	if (rd->unbind == NULL || rd->cfg_busy)
		return;
	if (usable(rd) && rd->actual > 0) {
		rd->emptying = TRUE;
		rd->op = BALLOON_OP_DEFLATE;
		rd->want = rd->actual;
		rd->done = 0;
		move(rd);
		return;
	}
	/* The reset that follows takes back whatever is left. QEMU does not
	 * clear its copy of `actual' then, so that comes first. */
	rd->phase = P_LEAVE;
	sync_cfg(rd);
}

/* Something that a phase may have waited for has ended. */
static void
proceed(vb_rdata_t *rd)
{
	switch (rd->phase) {
	case P_IDLE:
		next(rd);
		return;
	case P_FRESH:
		if (cfg_settled(rd))
			move(rd);
		return;
	case P_TELL:
		if (cfg_settled(rd))
			finish(rd, usable(rd) ? UDI_OK : why_not(rd));
		return;
	case P_LEAVE:
		if (cfg_settled(rd)) {
			rd->phase = P_CLOSED;
			vio_teardown(&rd->v, rd->unbind);
		}
		return;
	default:
		return;
	}
}

/* ---- the library's hooks ----------------------------------------------- */

static void
vb_queue_intr(vio_dev_t *v)
{
	vb_rdata_t *rd = RD(v);

	stats_reap(rd);
	if (acknowledged(rd))
		commit(rd);
	else if (v->broken)
		failed(rd);
}

/* Also called when the library has seen the device fail or disappear. */
static void
vb_config_changed(vio_dev_t *v)
{
	vb_rdata_t *rd = RD(v);

	if (v->gone || v->broken)
		failed(rd);
	rd->cfg_again = TRUE;
	cfg_go(rd);
	if (v->gone)
		proceed(rd);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	vb_rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	vio_start_done(&rd->v, UDI_OK);
}

static void
got_own_pages(vio_dev_t *v, udi_status_t st)
{
	if (st != UDI_OK) {
		vio_start_done(v, st);
		return;
	}
	RD(v)->have_pages = TRUE;
	udi_buf_path_alloc(got_path, v->d_gcb);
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
vb_start(vio_dev_t *v)
{
	if (cfg_size(v) < VB_CFG_SIZE) {
		udi_debug_printf("vioballoon: no device configuration\n");
		vio_start_done(v, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	RD(v)->told = VB_UNKNOWN;	/* perhaps an earlier driver's */
	vio_pages_alloc(v, RD(v)->pg, 2, got_own_pages);
}

static void
vb_running(vio_dev_t *v)
{
	sync_cfg(RD(v));
}

/* The device is reset and has forgotten the balloon. */
static void
vb_release(vio_dev_t *v)
{
	vb_rdata_t *rd = RD(v);
	udi_ubit32_t left = rd->actual;
	batch_t *b;

	stop_timer(rd);
	if (rd->op == BALLOON_OP_INFLATE && rd->flight > 0) {
		rd->top->n = (udi_ubit16_t)(rd->top->n + rd->flight);
		left += rd->flight;
	}
	rd->flight = 0;
	while ((b = rd->top) != NULL) {
		vio_pages_free(b->pg, b->n);
		b->n = 0;
		drop_empty_batch(rd);
	}
	rd->actual = 0;
	if (rd->have_pages)
		vio_pages_free(rd->pg, 2);
	rd->have_pages = FALSE;
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	rd->have_path = FALSE;
	udi_debug_printf("vioballoon: %u pages in, %u out, %u back by reset\n",
			 (unsigned)rd->n_in, (unsigned)rd->n_out, (unsigned)left);
}

const vio_driver_t vio_driver = {
	VIRTIO_ID_BALLOON, "vioballoon",
	(1UL << VIRTIO_BALLOON_F_MUST_TELL_HOST) |
	(1UL << VIRTIO_BALLOON_F_STATS_VQ) |
	(1UL << VIRTIO_BALLOON_F_DEFLATE_ON_OOM) |
	(1UL << VIRTIO_F_EVENT_IDX), 0,
	3, { 4, 4, 4 },			/* one request at a time in each */
	VB_OPS_INTR, VB_CB_INTR_ATTACH, VB_CB_INTR_EVENT, VB_CB_INTR_DETACH,
	VB_CB_GCB,
	vb_start, vb_running, vb_queue_intr, vb_config_changed, vb_release
};

/* ---- udi_gio provider -------------------------------------------------- */

static void
vb_gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	vb_rdata_t *rd = CHAN_RD(gcb);

	new_cb->context = gcb->context;
	rd->ev = UDI_MCB(new_cb, udi_gio_event_cb_t);
	rd->ev->event_params = NULL;
	rd->ev_pending = 0;
	udi_gio_bind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t), BALLOON_STATE_SIZE, 0,
			 UDI_OK);
}

static void
vb_gio_bind_req(udi_gio_bind_cb_t *cb)
{
	vb_rdata_t *rd = CHAN_RD(UDI_GCB(cb));

	if (!rd->v.running || rd->child_bound || rd->unbind != NULL) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	udi_cb_alloc(got_event_cb, UDI_GCB(cb), VB_CB_EVENT, UDI_GCB(cb)->channel);
}

static void
vb_gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	vb_rdata_t *rd = CHAN_RD(UDI_GCB(cb));

	rd->child_unbind = cb;
	flush(rd, UDI_STAT_TERMINATED);
	if (rd->phase != P_COPY)
		nak_cur(rd, UDI_STAT_TERMINATED);
	child_gone(rd);
}

static void
vb_gio_event_res(udi_gio_event_cb_t *cb)
{
	vb_rdata_t *rd = CHAN_RD(UDI_GCB(cb));

	rd->ev = cb;
	rd->ev_out = FALSE;
	child_gone(rd);
	send_event(rd);
}

static void
vb_gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	vb_rdata_t *rd = CHAN_RD(UDI_GCB(cb));
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_status_t st = UDI_OK;

	switch (cb->op) {
	case UDI_GIO_OP_READ:
		if (params->offset_hi != 0 ||
		    params->offset_lo > BALLOON_STATE_SIZE ||
		    len > BALLOON_STATE_SIZE - params->offset_lo)
			st = UDI_STAT_NOT_UNDERSTOOD;
		else if (len == 0) {
			udi_gio_xfer_ack(cb);
			return;
		}
		break;
	case BALLOON_OP_INFLATE:
	case BALLOON_OP_DEFLATE:
		if (len != 4)
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	case BALLOON_OP_STATS:
		if (!vio_has(&rd->v, VIRTIO_BALLOON_F_STATS_VQ))
			st = UDI_STAT_NOT_SUPPORTED;
		else if (len == 0 || len % BALLOON_STAT_SIZE != 0 ||
			 len > BALLOON_STATS_MAX * BALLOON_STAT_SIZE)
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
	}
	if (st == UDI_OK && (!rd->child_bound || rd->child_unbind != NULL))
		st = UDI_STAT_TERMINATED;
	if (st == UDI_OK && rd->stuck && acknowledged(rd))
		commit(rd);
	if (st == UDI_OK && !usable(rd))
		st = why_not(rd);
	if (st == UDI_OK && rd->q_n == BALLOON_QUEUE)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % BALLOON_QUEUE] = cb;
	rd->q_n++;
	proceed(rd);
}

/* ---- management -------------------------------------------------------- */

static void
vb_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
vb_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	vb_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->v.running || rd->v.gone)
			break;
		udi_strcpy(a[0].attr_name, "gio_type");
		udi_strcpy((char *)a[0].attr_value, "balloon");
		a[0].attr_length = 8;
		a[0].attr_type = UDI_ATTR_STRING;
		udi_strcpy(a[1].attr_name, "address_locator");
		udi_strcpy((char *)a[1].attr_value, "0");
		a[1].attr_length = 2;
		a[1].attr_type = UDI_ATTR_STRING;
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, VB_OPS_GIO);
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
vb_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	vb_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->unbind = cb;
	if (!rd->v.running) {		/* the bind failed */
		rd->phase = P_CLOSED;
		vio_teardown(&rd->v, cb);
	} else if (rd->stuck)
		finish(rd, UDI_STAT_TIMEOUT);
	else
		proceed(rd);
}

static void
vb_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------- */

static udi_mgmt_ops_t vb_mgmt_ops = {
	vb_usage_ind, vb_enumerate_req, vb_devmgmt_req, vb_final_cleanup_req
};

static udi_gio_provider_ops_t vb_gio_ops = {
	vb_gio_channel_event_ind, vb_gio_bind_req, vb_gio_unbind_req,
	vb_gio_xfer_req, vb_gio_event_res
};

static const udi_ubit8_t vb_flags[8] = { 0 };

static udi_primary_init_t vb_primary_init = {
	&vb_mgmt_ops, vb_flags, 0, 2, sizeof (vb_rdata_t), 0, 0
};

static udi_ops_init_t vb_ops_init_list[] = {
	{ VB_OPS_DEV, VB_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vio_bus_device_ops, vb_flags },
	{ VB_OPS_GIO, VB_META_GIO, UDI_GIO_PROVIDER_OPS_NUM,
	  sizeof (vb_chan_t), (udi_ops_vector_t *)&vb_gio_ops, vb_flags },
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
	{ VB_CB_EVENT, VB_META_GIO, UDI_GIO_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};

static udi_gcb_init_t vb_gcb_init_list[] = {
	{ VB_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&vb_primary_init, NULL, vb_ops_init_list, vb_cb_init_list,
	vb_gcb_init_list, NULL
};
