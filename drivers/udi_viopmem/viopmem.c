/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_viopmem/viopmem.c -- UDI driver for virtio persistent memory
 * (OASIS VIRTIO 1.2 section 5.19) over virtio-PCI, a udi_gio provider
 * (viopmem_gio.h). The transport, initialisation and the virtqueue are the
 * shared library in drivers/virtio. One region, strict C90.
 *
 * The device has two parts: a range of physical memory, whose address and
 * size are in the device configuration, and one queue that takes flush
 * requests. The range is not in a BAR. UDI drivers reach device memory only
 * through register sets, so this driver can copy data only if the host makes
 * the range one: VIOPMEM_WINDOW_REGSET is its number.
 *
 * A flush is one 32-bit request and one 32-bit answer in a DMA page. The
 * device gets one at a time: QEMU takes one request for each notification, so
 * that a second one whose notification was merged with the first would never
 * be answered. Flushes that arrive meanwhile wait and then share the next
 * request, which covers all the stores made before it.
 *
 * While the device has a request, a timer looks at the queue every second. It
 * finds a completion whose interrupt was lost, and gives up on the device
 * after FLUSH_SECONDS. The device may still write to the page then, so no
 * request follows before the reset at unbind.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>

#include "../virtio/virtio.h"
#include "viopmem_gio.h"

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

/* section 5.19: device type, configuration, request and answer */
#define VIRTIO_ID_PMEM	27
#define CFG_START	0	/* le64 */
#define CFG_SIZE	8	/* le64 */
#define CFG_LEN		16
#define REQ_FLUSH	0	/* le32 type */
#define RESP_OK		0	/* le32 ret, anything else: failed */

#define RESP		4	/* the answer's place, after the request */
#define NO_RESP		0xFFFFFFFFUL
#define FLUSH_SECONDS	30	/* the host may have much to write */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

typedef struct {
	udi_gio_xfer_cb_t *cb;		/* NULL: free */
	udi_boolean_t	sent;		/* the device's request covers it */
} flush_t;

typedef struct {
	vio_dev_t	v;		/* first: the library's */

	vio_page_t	page;
	udi_boolean_t	have_page;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_ubit8_t	geometry[CFG_LEN];	/* as in the configuration */

	flush_t		flush[VIOPMEM_FLUSHES];
	udi_boolean_t	in_device;	/* it has a request */
	udi_ubit8_t	age;		/* of that, in seconds */
	udi_boolean_t	failed;		/* no more flushes until a reset */
	udi_boolean_t	timer_on;

	udi_boolean_t	child_bound;
	udi_ubit8_t	n_copying;	/* requests in udi_buf_write() */
	udi_gio_bind_cb_t *child_unbind;	/* waits for copies */
	udi_mgmt_cb_t	*unbind;	/* waits for the device */
	udi_ubit32_t	n_requests, n_errors;

#ifdef VIOPMEM_WINDOW_REGSET
	udi_pio_handle_t window;
	udi_ubit32_t	*mem;		/* W_* and a chunk of data */
	udi_gio_xfer_cb_t *cur;		/* being copied */
	udi_ubit32_t	at, done, chunk;
	udi_gio_xfer_cb_t *q[VIOPMEM_QUEUE];
	udi_ubit8_t	q_head, q_n;
#endif
} rdata_t;

#define RD(v)	((rdata_t *)(v))

static void leave(rdata_t *rd);

/* ---- flushes ------------------------------------------------------------------- */

/* Answer the flushes that the device has just handled, or all of them. */
static void
answer_flushes(rdata_t *rd, udi_boolean_t all, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb;
	flush_t *f;

	for (f = rd->flush; f < rd->flush + VIOPMEM_FLUSHES; f++) {
		if ((cb = f->cb) == NULL || !(all || f->sent))
			continue;
		f->cb = NULL;
		if (st == UDI_OK)
			udi_gio_xfer_ack(cb);
		else
			udi_gio_xfer_nak(cb, st);
	}
}

static void
fail(rdata_t *rd, udi_status_t st)
{
	if (rd->failed)
		return;
	rd->failed = TRUE;
	udi_debug_printf("viopmem: the device failed %s\n",
			 rd->in_device ? "during a flush" : "while idle");
	if (rd->in_device)
		rd->n_errors++;
	answer_flushes(rd, TRUE, st);
}

static void
stop_timer(rdata_t *rd)
{
	if (rd->timer_on)
		udi_timer_cancel(rd->v.d_gcb);
	rd->timer_on = FALSE;
}

static void tick(udi_cb_t *gcb);

static void
start_timer(rdata_t *rd)
{
	udi_time_t t;

	t.seconds = 1;
	t.nanoseconds = 0;
	rd->timer_on = TRUE;
	udi_timer_start(tick, rd->v.d_gcb, t);
}

/* Give the device one request for all the flushes that wait. */
static void
send(rdata_t *rd)
{
	udi_ubit8_t *m = rd->page.va;
	vio_seg_t seg[2];
	int i, n = 0;

	if (rd->in_device || rd->failed)
		return;
	for (i = 0; i < VIOPMEM_FLUSHES; i++)
		if (rd->flush[i].cb != NULL) {
			rd->flush[i].sent = TRUE;
			n++;
		}
	if (n == 0)
		return;
	vio_put32(m, REQ_FLUSH);
	vio_put32(m + RESP, NO_RESP);
	udi_dma_mem_barrier(rd->page.dmah);
	seg[0].bus = rd->page.bus;
	seg[0].len = 4;
	seg[0].dev_writes = 0;
	seg[1].bus = rd->page.bus + RESP;
	seg[1].len = 4;
	seg[1].dev_writes = 1;
	if (!vio_vq_add(&rd->v.vq[0], seg, 2, m)) {
		/* the device's queue has a single entry */
		fail(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	rd->in_device = TRUE;
	rd->age = 0;
	rd->n_requests++;
	vio_vq_publish(&rd->v, &rd->v.vq[0]);
	if (!rd->timer_on)
		start_timer(rd);
}

/* Take what the device has finished and send what waits. TRUE if there was
 * something to take. */
static udi_boolean_t
harvest(rdata_t *rd)
{
	vio_dev_t *v = &rd->v;
	udi_ubit32_t len;
	udi_boolean_t took = FALSE, ok;

	if (rd->failed)
		return FALSE;
	if (vio_vq_used(v, &v->vq[0], &len) != NULL) {
		took = TRUE;
		udi_dma_mem_barrier(rd->page.dmah);
		ok = len >= 4 &&
		     vio_le32((udi_ubit8_t *)rd->page.va + RESP) == RESP_OK;
		rd->in_device = FALSE;
		if (!ok)
			rd->n_errors++;
		answer_flushes(rd, FALSE, ok ? UDI_OK : UDI_STAT_HW_PROBLEM);
	}
	if (v->gone || v->broken)
		fail(rd, v->gone ? UDI_STAT_NOT_RESPONDING : UDI_STAT_HW_PROBLEM);
	send(rd);
	if (!rd->in_device)
		stop_timer(rd);
	return took;
}

static void
tick(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	if (harvest(rd))
		udi_debug_printf("viopmem: a flush finished without an interrupt\n");
	else if (rd->in_device && ++rd->age > FLUSH_SECONDS)
		fail(rd, UDI_STAT_TIMEOUT);
	/* harvest() may have sent the next request already */
	if (rd->in_device && !rd->failed && !rd->timer_on)
		start_timer(rd);
	leave(rd);
}

static void
flush(rdata_t *rd, udi_gio_xfer_cb_t *cb)
{
	int i;

	if (rd->failed) {
		udi_gio_xfer_nak(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	for (i = 0; i < VIOPMEM_FLUSHES && rd->flush[i].cb != NULL; i++)
		;
	if (i == VIOPMEM_FLUSHES) {
		udi_gio_xfer_nak(cb, UDI_STAT_BUSY);
		return;
	}
	rd->flush[i].cb = cb;
	rd->flush[i].sent = FALSE;
	send(rd);
}

/* ---- the end of a client and of the driver --------------------------------------- */

/* Called whenever something ends that an unbind may wait for. */
static void
leave(rdata_t *rd)
{
	udi_gio_bind_cb_t *u = rd->child_unbind;
	udi_mgmt_cb_t *m = rd->unbind;

	if (rd->n_copying > 0)
		return;
	if (u != NULL) {
		rd->child_unbind = NULL;
		udi_gio_unbind_ack(u);
	}
	if (m == NULL || (rd->in_device && !rd->failed))
		return;
	stop_timer(rd);
	rd->unbind = NULL;
	vio_teardown(&rd->v, m);
}

/* A copy into or out of a client's buffer has ended. */
static void
copy_answer(rdata_t *rd, udi_gio_xfer_cb_t *cb, udi_status_t st)
{
	rd->n_copying--;
	if (rd->child_unbind != NULL)
		st = UDI_STAT_TERMINATED;
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
	leave(rd);
}

static void
geometry_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);

	cb->data_buf = buf;
	copy_answer(((chan_t *)gcb->context)->rdata, cb, UDI_OK);
}

/* ---- the memory as a register set --------------------------------------------------- */

#ifdef VIOPMEM_WINDOW_REGSET

/*
 * One chunk is bytes up to a word boundary, words, and bytes again. The
 * trans memory starts with three runs of {offset in the window, offset in
 * the trans memory, count}. The data follows, with the same alignment as in
 * the window.
 */
#define W_RUN(n)	(3 * (n))
#define W_DATA		12		/* words before the data */
#define CHUNK		2048
#define W_BYTES		(W_DATA * 4 + CHUNK + 4)

#define L_READ		1
#define L_WRITE		2

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R6	UDI_PIO_R6
#define LOAD(r, w)	{ UDI_PIO_LOAD_IMM + R6, B2, (w) * 4 }, \
			{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define RUN(op, size, n) \
	LOAD(R0, W_RUN(n)), LOAD(R1, W_RUN(n) + 1), LOAD(R2, W_RUN(n) + 2), \
	{ (op), (size), UDI_PIO_REP_ARGS(UDI_PIO_MEM, R1, 1, R0, 1, R2) }

static udi_pio_trans_t window_list[] = {
	{ UDI_PIO_LABEL, 0, L_READ },
	RUN(UDI_PIO_REP_IN_IND, B1, 0),
	RUN(UDI_PIO_REP_IN_IND, B4, 1),
	RUN(UDI_PIO_REP_IN_IND, B1, 2),
	{ UDI_PIO_END_IMM, B2, 0 },
	{ UDI_PIO_LABEL, 0, L_WRITE },
	RUN(UDI_PIO_REP_OUT_IND, B1, 0),
	RUN(UDI_PIO_REP_OUT_IND, B4, 1),
	RUN(UDI_PIO_REP_OUT_IND, B1, 2),
	{ UDI_PIO_BARRIER, 0, 0 },	/* before the flush that may follow */
	{ UDI_PIO_END_IMM, B2, 0 }
};

#define DATA(rd)	((udi_ubit8_t *)((rd)->mem + W_DATA))

static void copy_next(rdata_t *rd);
static void copy_chunk(rdata_t *rd);

static void
copy_end(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->cur;

	rd->cur = NULL;
	copy_answer(rd, cb, st);
	copy_next(rd);
}

static void
chunk_end(rdata_t *rd)
{
	rd->done += rd->chunk;
	if (rd->child_unbind != NULL || rd->done == rd->cur->data_buf->buf_size)
		copy_end(rd, UDI_OK);
	else
		copy_chunk(rd);
}

static void
chunk_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	rd->cur->data_buf = buf;
	chunk_end(rd);
}

/* PIO moves words as numbers, and the memory is a string of bytes. */
static void
words_from_bytes(rdata_t *rd)
{
	udi_ubit32_t *w = rd->mem + rd->mem[W_RUN(1) + 1] / 4;
	udi_ubit32_t n = rd->mem[W_RUN(1) + 2];

	for (; n > 0; n--, w++)
		*w = vio_le32(w);
}

static void
bytes_from_words(rdata_t *rd)
{
	udi_ubit32_t *w = rd->mem + rd->mem[W_RUN(1) + 1] / 4;
	udi_ubit32_t n = rd->mem[W_RUN(1) + 2];

	for (; n > 0; n--, w++)
		vio_put32(w, *w);
}

static void
chunk_moved(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	(void)buf;
	(void)result;
	if (st != UDI_OK) {
		copy_end(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (rd->cur->op == UDI_GIO_OP_WRITE) {
		chunk_end(rd);
		return;
	}
	bytes_from_words(rd);
	/* may call back before it returns: nothing after this */
	udi_buf_write(chunk_copied, gcb, DATA(rd) + ((rd->at + rd->done) & 3),
		      rd->chunk, rd->cur->data_buf, rd->done, rd->chunk, rd->path);
}

static void
copy_chunk(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->cur;
	udi_ubit32_t at = rd->at + rd->done, *w = rd->mem;
	udi_ubit32_t n = (udi_ubit32_t)cb->data_buf->buf_size - rd->done;
	udi_ubit32_t from = W_DATA * 4 + (at & 3), head;

	if (n > CHUNK)
		n = CHUNK;
	rd->chunk = n;
	head = (4 - (at & 3)) & 3;
	if (head > n)
		head = n;
	w[W_RUN(0)] = at;
	w[W_RUN(0) + 1] = from;
	w[W_RUN(0) + 2] = head;
	w[W_RUN(1)] = at + head;
	w[W_RUN(1) + 1] = from + head;
	w[W_RUN(1) + 2] = (n - head) / 4;
	n -= (n - head) % 4;			/* where the last run starts */
	w[W_RUN(2)] = at + n;
	w[W_RUN(2) + 1] = from + n;
	w[W_RUN(2) + 2] = rd->chunk - n;
	if (cb->op == UDI_GIO_OP_WRITE) {
		udi_buf_read(cb->data_buf, rd->done, rd->chunk, DATA(rd) + (at & 3));
		words_from_bytes(rd);
	}
	udi_pio_trans(chunk_moved, UDI_GCB(cb), rd->window,
		      cb->op == UDI_GIO_OP_WRITE ? L_WRITE : L_READ, NULL, rd->mem);
}

static void
copy_next(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb;

	if (rd->cur != NULL || rd->q_n == 0)
		return;
	cb = rd->q[rd->q_head];
	rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % VIOPMEM_QUEUE);
	rd->q_n--;
	rd->cur = cb;
	rd->at = ((udi_gio_rw_params_t *)cb->tr_params)->offset_lo;
	rd->done = 0;
	rd->n_copying++;
	copy_chunk(rd);
}

static void
copy_request(rdata_t *rd, udi_gio_xfer_cb_t *cb)
{
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t size = vio_le32(rd->geometry + CFG_SIZE);
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;

	if (params->offset_hi != 0 || params->offset_lo > size ||
	    len > size - params->offset_lo) {
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (len == 0) {
		udi_gio_xfer_ack(cb);
		return;
	}
	if (rd->q_n == VIOPMEM_QUEUE) {
		udi_gio_xfer_nak(cb, UDI_STAT_BUSY);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % VIOPMEM_QUEUE] = cb;
	rd->q_n++;
	copy_next(rd);
}

static void
window_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->window = h;
	vio_start_done(&rd->v, UDI_OK);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_pio_map(window_mapped, gcb, VIOPMEM_WINDOW_REGSET, 0,
		    vio_le32(rd->geometry + CFG_SIZE), window_list,
		    sizeof window_list / sizeof window_list[0],
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

#endif /* VIOPMEM_WINDOW_REGSET */

/* ---- the library's hooks, those of the bind in order -------------------------------- */

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
#ifdef VIOPMEM_WINDOW_REGSET
	if (vio_le32(rd->geometry + CFG_SIZE + 4) != 0) {
		/* PIO offsets have 32 bits */
		udi_debug_printf("viopmem: 4 GiB or more: not supported as a "
				 "register set\n");
		vio_start_done(&rd->v, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	udi_mem_alloc(got_mem, gcb, W_BYTES, UDI_MEM_MOVABLE);
#else
	vio_start_done(&rd->v, UDI_OK);
#endif
}

static void
got_size(vio_dev_t *v, udi_status_t st)
{
	rdata_t *rd = RD(v);
	udi_ubit32_t lo, hi, size_lo, size_hi, end_lo, end_hi;

	if (st != UDI_OK) {
		vio_start_done(v, st);
		return;
	}
	lo = vio_le32(rd->geometry + CFG_START);
	hi = vio_le32(rd->geometry + CFG_START + 4);
	size_lo = vio_le32(rd->geometry + CFG_SIZE);
	size_hi = vio_le32(rd->geometry + CFG_SIZE + 4);
	udi_debug_printf("viopmem: %08x:%08x bytes at %08x:%08x\n",
			 (unsigned)size_hi, (unsigned)size_lo, (unsigned)hi,
			 (unsigned)lo);
	/* the address of the last byte must not wrap around */
	end_lo = lo + (size_lo - 1);
	end_hi = hi + (size_hi - (size_lo == 0)) + (end_lo < lo);
	if ((size_lo | size_hi) == 0 || end_hi < hi || (end_hi == hi && end_lo < lo)) {
		udi_debug_printf("viopmem: impossible memory range\n");
		vio_start_done(v, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_buf_path_alloc(got_path, v->d_gcb);
}

static void
got_start(vio_dev_t *v, udi_status_t st)
{
	/* 64-bit fields take 32-bit accesses, which the library uses for
	 * reads of 8 bytes. */
	if (st == UDI_OK &&
	    !vio_cfg_xfer(v, 0, NULL, 0, CFG_SIZE, 8, RD(v)->geometry + CFG_SIZE,
			  got_size))
		st = UDI_STAT_HW_PROBLEM;
	if (st != UDI_OK)
		vio_start_done(v, st);
}

static void
got_page(vio_dev_t *v, udi_status_t st)
{
	const vio_cap_t *c = &v->cap[VIRTIO_PCI_CAP_DEVICE_CFG];

	RD(v)->have_page = st == UDI_OK;
	if (st == UDI_OK && (!c->found || c->len < CFG_LEN)) {
		udi_debug_printf("viopmem: no device configuration\n");
		st = UDI_STAT_CANNOT_BIND;
	}
	if (st == UDI_OK &&
	    !vio_cfg_xfer(v, 0, NULL, 0, CFG_START, 8, RD(v)->geometry + CFG_START,
			  got_start))
		st = UDI_STAT_HW_PROBLEM;
	if (st != UDI_OK)
		vio_start_done(v, st);
}

static void
start(vio_dev_t *v)
{
	vio_pages_alloc(v, &RD(v)->page, 1, got_page);
}

static void
queue_intr(vio_dev_t *v)
{
	(void)harvest(RD(v));
	leave(RD(v));
}

static void
config_changed(vio_dev_t *v)
{
	/* The range never changes. This is about the device's status. */
	if (v->gone || v->broken)
		fail(RD(v), v->gone ? UDI_STAT_NOT_RESPONDING : UDI_STAT_HW_PROBLEM);
	leave(RD(v));
}

/* The device has been reset. */
static void
release(vio_dev_t *v)
{
	rdata_t *rd = RD(v);

	if (rd->have_page)
		vio_pages_free(&rd->page, 1);
	rd->have_page = FALSE;
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	rd->have_path = FALSE;
#ifdef VIOPMEM_WINDOW_REGSET
	if (rd->window != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->window);
	rd->window = UDI_NULL_PIO_HANDLE;
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	rd->mem = NULL;
#endif
	udi_debug_printf("viopmem: released after %u requests, %u failed\n",
			 (unsigned)rd->n_requests, (unsigned)rd->n_errors);
}

/* VIRTIO_PMEM_F_SHMEM_REGION (bit 0) is not accepted. Then the range is in the
 * device configuration. */
const vio_driver_t vio_driver = {
	VIRTIO_ID_PMEM, "viopmem",
	(1UL << VIRTIO_F_EVENT_IDX), 0,
	1, { 2 },
	OPS_INTR, CB_INTR_ATTACH, CB_INTR_EVENT, CB_INTR_DETACH, CB_GCB,
	start, NULL, queue_intr, config_changed, release
};

/* ---- udi_gio provider ------------------------------------------------------------------ */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_ubit32_t size = 0;

	if (!rd->v.running || rd->child_bound || rd->unbind != NULL) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
#ifdef VIOPMEM_WINDOW_REGSET
	size = vio_le32(rd->geometry + CFG_SIZE);
#endif
	udi_gio_bind_ack(cb, size, 0, UDI_OK);
}

/* The client gets its requests back at once. The device keeps the one that it
 * has. */
static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
#ifdef VIOPMEM_WINDOW_REGSET
	udi_gio_xfer_cb_t *x;
#endif

	rd->child_bound = FALSE;
#ifdef VIOPMEM_WINDOW_REGSET
	while (rd->q_n > 0) {
		x = rd->q[rd->q_head];
		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % VIOPMEM_QUEUE);
		rd->q_n--;
		udi_gio_xfer_nak(x, UDI_STAT_TERMINATED);
	}
#endif
	answer_flushes(rd, TRUE, UDI_STAT_TERMINATED);
	rd->child_unbind = cb;
	leave(rd);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;

	if (!rd->child_bound) {
		udi_gio_xfer_nak(cb, UDI_STAT_TERMINATED);
		return;
	}
	switch (cb->op) {
	case VIOPMEM_OP_FLUSH:
		if (len != 0)
			break;
		flush(rd, cb);
		return;
	case VIOPMEM_OP_GEOMETRY:
		if (len != VIOPMEM_GEOMETRY_SIZE)
			break;
		rd->n_copying++;
		udi_buf_write(geometry_copied, UDI_GCB(cb), rd->geometry, len,
			      cb->data_buf, 0, len, rd->path);
		return;
#ifdef VIOPMEM_WINDOW_REGSET
	case UDI_GIO_OP_READ:
	case UDI_GIO_OP_WRITE:
		copy_request(rd, cb);
		return;
#endif
	default:
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	udi_gio_xfer_nak(cb, UDI_STAT_NOT_UNDERSTOOD);
}

/* ---- management ------------------------------------------------------------------------ */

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
		if (!rd->v.running || rd->v.gone)
			break;
		udi_strcpy(a[0].attr_name, "gio_type");
		udi_strcpy((char *)a[0].attr_value, "pmem");
		a[0].attr_length = 5;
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
	if (op != UDI_DMGMT_UNBIND || rd->unbind != NULL || rd->v.unbind_mgmt != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	if (rd->in_device)
		udi_debug_printf("viopmem: unbind with a request in the device\n");
	rd->unbind = cb;
	leave(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------------ */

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
