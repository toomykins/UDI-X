/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_vioiommu/vioiommu.c -- UDI driver for the virtio IOMMU (OASIS
 * VIRTIO 1.2 section 5.13, device type 23), a udi_gio provider
 * (viommu_gio.h). The transport, initialisation and the virtqueues are the
 * shared library in drivers/virtio. One region, strict C90.
 *
 * The device has a queue for requests and one on which it reports faults.
 * The driver checks a request, passes it on and returns the device's status.
 * What endpoints and domains there are is the client's business.
 *
 * Page 0 holds a slot for each request and the buffers for the faults, page
 * 1 the PROBE request with its longer answer. While requests run, a timer
 * looks at the queue every second. It finds completions whose interrupt was
 * lost, and gives up on the device after VIOMMU_SECONDS. The device may still
 * write to the slots then, so only the reset at unbind makes them free again.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>

#include "../virtio/virtio.h"
#include "viommu_gio.h"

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
#define CB_FAULT	6

/* ---- the device, section 5.13 -------------------------------------------------- */

#define VIRTIO_ID_IOMMU	23
#define Q_REQUEST	0
#define Q_FAULT		1

#define F_INPUT_RANGE	0
#define F_DOMAIN_RANGE	1
#define F_MAP_UNMAP	2
#define F_BYPASS	3
#define F_PROBE		4
#define F_MMIO		5
#define F_BYPASS_CONFIG	6

#define CFG_PAGE_SIZES	0	/* le64 */
#define CFG_INPUT	8	/* le64 start, le64 end */
#define CFG_DOMAINS	24	/* le32 start, le32 end */
#define CFG_PROBE_SIZE	32	/* le32 */
#define CFG_BYPASS	36	/* u8, and 3 reserved */
#define CFG_LEN		40

#define T_ATTACH	1	/* the first byte of a request */
#define T_DETACH	2
#define T_MAP		3
#define T_UNMAP		4
#define T_PROBE		5
#define ATTACH_LEN	20	/* device-readable bytes */
#define DETACH_LEN	20
#define MAP_LEN		36
#define UNMAP_LEN	28
#define PROBE_LEN	72
#define TAIL_LEN	4	/* device-writable: status, 3 reserved */

#define PROP_HEAD	4	/* le16 type, le16 length of the rest */
#define PROP_RESV_MEM	1
#define RESV_MEM_LEN	20	/* u8 subtype, 3 reserved, le64 start, le64 end */

#define FAULT_LEN	24	/* u8 reason, 3 reserved, le32 flags, le32 endpoint,
				 * le32 reserved, le64 address */
#define FAULT_FLAGS	(VIOMMU_FAULT_READ | VIOMMU_FAULT_WRITE | VIOMMU_FAULT_ADDRESS)

/* ---- the DMA pages ---------------------------------------------------------------- */

#define SLOT_SIZE	64
#define SLOT_TAIL	48
#define FAULT_BUFS	32
#define FAULT_AT	1024	/* in page 0, after the slots */
#define PROBE_AT	128	/* the answer, in page 1 */
#define PROBE_MAX	(VIO_PAGE - PROBE_AT - TAIL_LEN)
#define N_SLOTS		(VIOMMU_REQUESTS + 1)
#define PROBE_SLOT	VIOMMU_REQUESTS
#define NO_STATUS	0xFF

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

typedef struct {
	udi_boolean_t	busy;		/* the device has it */
	udi_ubit8_t	age;		/* seconds */
	udi_gio_xfer_cb_t *cb;		/* NULL: the client has left */
} slot_t;

typedef struct {
	udi_ubit32_t	hi, lo;
} u64_t;

typedef struct {
	vio_dev_t	v;		/* first: the library's */

	vio_page_t	page[2];
	udi_boolean_t	have_pages;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;

	udi_ubit8_t	config[CFG_LEN];
	udi_ubit8_t	cfg_next;	/* index in fields[] */
	udi_ubit8_t	geometry[VIOMMU_GEOMETRY_SIZE];
	udi_ubit32_t	can;		/* VIOMMU_CAN_* */
	udi_ubit32_t	probe_size;

	slot_t		slot[N_SLOTS];
	udi_ubit8_t	n_busy;
	udi_boolean_t	failed;		/* no more requests until a reset */
	udi_boolean_t	timer_on;

	/* PROBE's answer to the client */
	udi_ubit8_t	ranges[VIOMMU_PROBE_SIZE(VIOMMU_MAX_RANGES)];
	udi_boolean_t	ranges_busy;	/* until it is copied */

	/* BYPASS */
	udi_gio_xfer_cb_t *bypass_cb;
	udi_boolean_t	bypass_busy;
	udi_ubit8_t	bypass_want, bypass_got;

	/* faults, as VIOMMU_OP_FAULT returns them */
	udi_ubit8_t	fault[VIOMMU_FAULTS][VIOMMU_FAULT_SIZE];
	udi_ubit8_t	fault_head, fault_n;
	udi_ubit8_t	fault_out[VIOMMU_FAULT_SIZE];
	udi_boolean_t	fault_busy;	/* until fault_out is copied */
	udi_gio_event_cb_t *event_cb;	/* NULL: none, or the client has it */
	udi_boolean_t	event_out;
	udi_boolean_t	event_due;

	udi_boolean_t	child_bound;
	udi_ubit8_t	n_copying;	/* requests in udi_buf_write() */
	udi_gio_bind_cb_t *child_unbind;	/* waits for copies and the event */
	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	n_requests, n_refused, n_faults;
} rdata_t;

#define RD(v)	((rdata_t *)(v))

/* what UDI guarantees for the primary region's data */
typedef char rdata_fits[sizeof (rdata_t) <= UDI_MIN_ALLOC_LIMIT ? 1 : -1];

static void leave(rdata_t *rd);
static void copy_out(rdata_t *rd, udi_gio_xfer_cb_t *cb, void *src);

/* ---- 64-bit addresses in C90 --------------------------------------------------------- */

static u64_t
get64(const udi_ubit8_t *p)
{
	u64_t v;

	v.lo = vio_le32(p);
	v.hi = vio_le32(p + 4);
	return v;
}

static udi_boolean_t
below(u64_t a, u64_t b)
{
	return a.hi < b.hi || (a.hi == b.hi && a.lo < b.lo);
}

/* The bits of an address below the granule, the lowest page size. */
static u64_t
offset_mask(u64_t sizes)
{
	u64_t m;

	if (sizes.lo != 0) {
		m.lo = (sizes.lo & (~sizes.lo + 1)) - 1;
		m.hi = 0;
	} else {
		m.lo = 0xFFFFFFFFUL;
		m.hi = (sizes.hi & (~sizes.hi + 1)) - 1;
	}
	return m;
}

/* Whether the device can translate or forget this range. */
static udi_boolean_t
range_ok(const rdata_t *rd, u64_t start, u64_t end)
{
	u64_t m = offset_mask(get64(rd->geometry));

	return below(start, end) &&
	       !(start.lo & m.lo) && !(start.hi & m.hi) &&
	       (end.lo & m.lo) == m.lo && (end.hi & m.hi) == m.hi &&
	       !below(start, get64(rd->geometry + 8)) &&
	       !below(get64(rd->geometry + 16), end);
}

/* The physical range has the same length, and must not wrap around. */
static udi_boolean_t
physical_ok(const rdata_t *rd, u64_t start, u64_t end, u64_t phys)
{
	u64_t m = offset_mask(get64(rd->geometry)), room, size;

	size.lo = end.lo - start.lo;
	size.hi = end.hi - start.hi - (end.lo < start.lo);
	room.lo = ~phys.lo;
	room.hi = ~phys.hi;
	return !(phys.lo & m.lo) && !(phys.hi & m.hi) && !below(room, size);
}

/* ---- requests in the device ------------------------------------------------------------ */

static udi_ubit8_t *
slot_mem(rdata_t *rd, int i)
{
	return i == PROBE_SLOT ? (udi_ubit8_t *)rd->page[1].va :
	       (udi_ubit8_t *)rd->page[0].va + SLOT_SIZE * i;
}

/* The device-writable part and its length. The status is at its end. */
static udi_ubit32_t
slot_answer(const rdata_t *rd, int i, udi_ubit32_t *len)
{
	*len = TAIL_LEN + (i == PROBE_SLOT ? rd->probe_size : 0);
	return i == PROBE_SLOT ? PROBE_AT : SLOT_TAIL;
}

static udi_status_t
dead_status(const rdata_t *rd)
{
	return rd->v.gone ? UDI_STAT_NOT_RESPONDING : UDI_STAT_HW_PROBLEM;
}

/* PROBE: the list of properties becomes the client's list of ranges. Neither
 * the lengths in it nor its end can be trusted. */
static void
list_ranges(rdata_t *rd, udi_size_t room)
{
	const udi_ubit8_t *p = (udi_ubit8_t *)rd->page[1].va + PROBE_AT;
	udi_ubit32_t left = rd->probe_size, type, len, count = 0;
	udi_ubit8_t *out = rd->ranges + VIOMMU_PROBE_SIZE(0);

	udi_memset(rd->ranges, 0, sizeof rd->ranges);
	room -= VIOMMU_PROBE_SIZE(0);
	for (; left >= PROP_HEAD; p += len, left -= len) {
		type = vio_le16(p);
		len = (udi_ubit32_t)vio_le16(p + 2) + PROP_HEAD;
		/* the upper 4 bits are reserved: ignore the property if set */
		if (type == 0 || len > left)
			break;
		if (type != PROP_RESV_MEM || len < PROP_HEAD + RESV_MEM_LEN)
			continue;
		count++;
		if (room < VIOMMU_RANGE_SIZE)
			continue;
		/* an unknown subtype is to be treated as reserved */
		vio_put32(out, p[4] == VIOMMU_RANGE_MSI ? VIOMMU_RANGE_MSI :
			  VIOMMU_RANGE_RESERVED);
		udi_memcpy(out + 8, p + 8, 16);
		out += VIOMMU_RANGE_SIZE;
		room -= VIOMMU_RANGE_SIZE;
	}
	vio_put32(rd->ranges, count);
}

static void
slot_done(rdata_t *rd, int i, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->slot[i].cb;

	rd->slot[i].cb = NULL;
	if (st != UDI_OK)
		rd->n_refused++;
	if (cb == NULL)
		return;
	if (st != UDI_OK)
		udi_gio_xfer_nak(cb, st);
	else if (i == PROBE_SLOT) {
		list_ranges(rd, cb->data_buf->buf_size);
		rd->ranges_busy = TRUE;
		copy_out(rd, cb, rd->ranges);
	} else
		udi_gio_xfer_ack(cb);
}

/* The device is lost. Its slots stay busy, see above. */
static void
fail(rdata_t *rd, udi_status_t st)
{
	int i;

	if (rd->failed)
		return;
	rd->failed = TRUE;
	udi_debug_printf("vioiommu: the device failed with %u requests running\n",
			 (unsigned)rd->n_busy);
	for (i = 0; i < N_SLOTS; i++)
		if (rd->slot[i].busy)
			slot_done(rd, i, st);
}

static void
stop_timer(rdata_t *rd)
{
	if (rd->timer_on)
		udi_timer_cancel(rd->v.d_gcb);
	rd->timer_on = FALSE;
}

/* Take the requests that the device has finished, and return their number. */
static int
harvest(rdata_t *rd)
{
	vio_dev_t *v = &rd->v;
	udi_ubit32_t used, at, len;
	udi_ubit8_t code;
	udi_status_t st;
	slot_t *s;
	int i, n = 0;

	if (rd->failed)
		return 0;
	while ((s = vio_vq_used(v, &v->vq[Q_REQUEST], &used)) != NULL) {
		i = (int)(s - rd->slot);
		udi_dma_mem_barrier(rd->page[i == PROBE_SLOT].dmah);
		at = slot_answer(rd, i, &len);
		code = slot_mem(rd, i)[at + len - TAIL_LEN];
		if (used < len || code > VIOMMU_S_NOMEM)
			st = UDI_STAT_HW_PROBLEM;
		else
			st = code == 0 ? UDI_OK : VIOMMU_STAT(code);
		s->busy = FALSE;
		rd->n_busy--;
		n++;
		slot_done(rd, i, st);
	}
	if (v->gone || v->broken)
		fail(rd, dead_status(rd));
	if (rd->n_busy == 0)
		stop_timer(rd);
	return n;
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

static void
tick(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	int i, n;

	rd->timer_on = FALSE;
	n = harvest(rd);
	if (n > 0)
		udi_debug_printf("vioiommu: %d requests finished without an "
				 "interrupt\n", n);
	for (i = 0; i < N_SLOTS; i++)
		if (rd->slot[i].busy && ++rd->slot[i].age > VIOMMU_SECONDS)
			fail(rd, UDI_STAT_TIMEOUT);
	/* a client may have sent the next request already */
	if (rd->n_busy > 0 && !rd->failed && !rd->timer_on)
		start_timer(rd);
	leave(rd);
}

/* Slot i holds a request of len bytes. */
static void
send(rdata_t *rd, int i, udi_ubit32_t len, udi_gio_xfer_cb_t *cb)
{
	vio_page_t *page = &rd->page[i == PROBE_SLOT];
	slot_t *s = &rd->slot[i];
	vio_seg_t seg[2];
	udi_ubit32_t at;

	seg[0].bus = page->bus + (i == PROBE_SLOT ? 0 : SLOT_SIZE * (udi_ubit32_t)i);
	seg[0].len = len;
	seg[0].dev_writes = 0;
	at = slot_answer(rd, i, &seg[1].len);
	seg[1].bus = seg[0].bus + at;
	seg[1].dev_writes = 1;
	slot_mem(rd, i)[at + seg[1].len - TAIL_LEN] = NO_STATUS;
	udi_dma_mem_barrier(page->dmah);
	if (!vio_vq_add(&rd->v.vq[Q_REQUEST], seg, 2, s)) {
		/* a device whose queue is smaller than we asked for */
		udi_gio_xfer_nak(cb, UDI_STAT_BUSY);
		return;
	}
	s->busy = TRUE;
	s->age = 0;
	s->cb = cb;
	rd->n_busy++;
	rd->n_requests++;
	vio_vq_publish(&rd->v, &rd->v.vq[Q_REQUEST]);
	if (!rd->timer_on)
		start_timer(rd);
}

static void
probe(rdata_t *rd, udi_gio_xfer_cb_t *cb)
{
	udi_ubit8_t *m = rd->page[1].va;

	if (!(rd->can & VIOMMU_CAN_PROBE)) {
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (rd->failed) {
		udi_gio_xfer_nak(cb, dead_status(rd));
		return;
	}
	if (rd->slot[PROBE_SLOT].busy || rd->ranges_busy) {
		udi_gio_xfer_nak(cb, UDI_STAT_BUSY);
		return;
	}
	udi_memset(m, 0, PROBE_LEN);
	m[0] = T_PROBE;
	udi_buf_read(cb->data_buf, 0, 4, m + 4);
	send(rd, PROBE_SLOT, PROBE_LEN, cb);
}

/* ATTACH, DETACH, MAP or UNMAP with an argument of the right length. */
static void
request(rdata_t *rd, udi_gio_xfer_cb_t *cb)
{
	udi_ubit8_t arg[VIOMMU_MAP_SIZE], *m;
	udi_ubit32_t domain, flags = 0, known = 0, len;
	udi_status_t st = UDI_OK;
	int i;

	udi_memset(arg, 0, sizeof arg);
	udi_buf_read(cb->data_buf, 0, cb->data_buf->buf_size, arg);
	domain = vio_le32(arg);
	if (cb->op == VIOMMU_OP_ATTACH) {
		flags = vio_le32(arg + 8);
		known = rd->can & VIOMMU_CAN_BYPASS ? VIOMMU_ATTACH_BYPASS : 0;
	} else if (cb->op == VIOMMU_OP_MAP) {
		flags = vio_le32(arg + 4);
		known = VIOMMU_MAP_READ | VIOMMU_MAP_WRITE |
			(rd->can & VIOMMU_CAN_MMIO ? VIOMMU_MAP_MMIO : 0);
	}
	if (domain < vio_le32(rd->geometry + 24) ||
	    domain > vio_le32(rd->geometry + 28))
		st = UDI_STAT_NOT_UNDERSTOOD;
	if (cb->op == VIOMMU_OP_MAP || cb->op == VIOMMU_OP_UNMAP) {
		if (!range_ok(rd, get64(arg + 8), get64(arg + 16)))
			st = UDI_STAT_NOT_UNDERSTOOD;
		if (cb->op == VIOMMU_OP_MAP &&
		    !physical_ok(rd, get64(arg + 8), get64(arg + 16), get64(arg + 24)))
			st = UDI_STAT_NOT_UNDERSTOOD;
		if (!(rd->can & VIOMMU_CAN_MAP))
			st = UDI_STAT_NOT_SUPPORTED;
	}
	if (flags & ~known)
		st = UDI_STAT_NOT_SUPPORTED;
	if (st == UDI_OK && rd->failed)
		st = dead_status(rd);
	for (i = 0; i < VIOMMU_REQUESTS && rd->slot[i].busy; i++)
		;
	if (st == UDI_OK && i == VIOMMU_REQUESTS)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}

	m = slot_mem(rd, i);
	udi_memset(m, 0, SLOT_SIZE);
	udi_memcpy(m + 4, arg, 4);			/* domain */
	switch (cb->op) {
	case VIOMMU_OP_ATTACH:
		m[0] = T_ATTACH;
		udi_memcpy(m + 8, arg + 4, 8);		/* endpoint, flags */
		len = ATTACH_LEN;
		break;
	case VIOMMU_OP_DETACH:
		m[0] = T_DETACH;
		udi_memcpy(m + 8, arg + 4, 4);		/* endpoint */
		len = DETACH_LEN;
		break;
	case VIOMMU_OP_MAP:
		m[0] = T_MAP;
		udi_memcpy(m + 8, arg + 8, 24);		/* start, end, physical */
		udi_memcpy(m + 32, arg + 4, 4);		/* flags */
		len = MAP_LEN;
		break;
	default:
		m[0] = T_UNMAP;
		udi_memcpy(m + 8, arg + 8, 16);		/* start, end */
		len = UNMAP_LEN;
		break;
	}
	send(rd, i, len, cb);
}

/* ---- the bypass field of the configuration ------------------------------------------------ */

static void
bypass_done(vio_dev_t *v, udi_status_t st)
{
	rdata_t *rd = RD(v);
	udi_gio_xfer_cb_t *cb = rd->bypass_cb;

	rd->bypass_busy = FALSE;
	rd->bypass_cb = NULL;
	if (st == UDI_OK) {
		rd->geometry[36] = rd->bypass_got & 1;
		if (rd->geometry[36] != rd->bypass_want)
			st = UDI_STAT_HW_PROBLEM;
	}
	if (cb == NULL)
		return;
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
}

static void
set_bypass(rdata_t *rd, udi_gio_xfer_cb_t *cb)
{
	udi_ubit8_t w[4];
	udi_ubit32_t on;

	udi_buf_read(cb->data_buf, 0, 4, w);
	on = vio_le32(w);
	if (!(rd->can & VIOMMU_CAN_BYPASS))
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_SUPPORTED);
	else if (on > 1)
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_UNDERSTOOD);
	else if (rd->failed || rd->v.gone || rd->v.broken)
		udi_gio_xfer_nak(cb, dead_status(rd));
	else if (rd->bypass_busy || rd->v.e_busy)
		udi_gio_xfer_nak(cb, UDI_STAT_BUSY);
	else {
		rd->bypass_busy = TRUE;
		rd->bypass_cb = cb;
		rd->bypass_want = (udi_ubit8_t)on;
		/* write one byte, then read it back */
		(void)vio_cfg_xfer(&rd->v, CFG_BYPASS, &rd->bypass_want, 1,
				   CFG_BYPASS, 1, &rd->bypass_got, bypass_done);
	}
}

/* ---- faults --------------------------------------------------------------------------------- */

static void
tell(rdata_t *rd)
{
	udi_gio_event_cb_t *cb = rd->event_cb;

	if (!rd->event_due || cb == NULL || rd->child_unbind != NULL)
		return;
	rd->event_due = FALSE;
	rd->event_cb = NULL;
	rd->event_out = TRUE;
	cb->event_code = VIOMMU_EVENT_FAULT;
	udi_gio_event_ind(cb);
}

static void
give_fault_buffer(rdata_t *rd, udi_ubit8_t *b)
{
	vio_seg_t seg;

	seg.bus = rd->page[0].bus + (udi_ubit32_t)(b - (udi_ubit8_t *)rd->page[0].va);
	seg.len = FAULT_LEN;
	seg.dev_writes = 1;
	(void)vio_vq_add(&rd->v.vq[Q_FAULT], &seg, 1, b);
}

/* Keep the first faults and count the others: the first one says most about
 * what went wrong. */
static void
keep_fault(rdata_t *rd, const udi_ubit8_t *b)
{
	udi_ubit8_t *f;
	udi_ubit32_t flags = vio_le32(b + 4) & FAULT_FLAGS;

	rd->n_faults++;
	if (rd->fault_n == VIOMMU_FAULTS) {
		f = rd->fault[(rd->fault_head + VIOMMU_FAULTS - 1) % VIOMMU_FAULTS];
		vio_put32(f + 12, vio_le32(f + 12) + 1);
		return;
	}
	f = rd->fault[(rd->fault_head + rd->fault_n) % VIOMMU_FAULTS];
	rd->fault_n++;
	udi_memset(f, 0, VIOMMU_FAULT_SIZE);
	vio_put32(f, b[0] <= VIOMMU_FAULT_MAPPING ? b[0] : VIOMMU_FAULT_UNKNOWN);
	vio_put32(f + 4, flags);
	udi_memcpy(f + 8, b + 8, 4);
	if (flags & VIOMMU_FAULT_ADDRESS)
		udi_memcpy(f + 16, b + 16, 8);
	rd->event_due = TRUE;
}

/* The device gets its buffers back at the end, so this is at most a queue. */
static void
harvest_faults(rdata_t *rd)
{
	vio_vq_t *q = &rd->v.vq[Q_FAULT];
	udi_ubit32_t used;
	udi_ubit8_t *b;
	int n = 0;

	while ((b = vio_vq_used(&rd->v, q, &used)) != NULL) {
		udi_dma_mem_barrier(rd->page[0].dmah);
		/* a report with a reserved byte set must be ignored */
		if (used >= FAULT_LEN && b[1] == 0 && b[2] == 0 && b[3] == 0)
			keep_fault(rd, b);
		give_fault_buffer(rd, b);
		n++;
	}
	if (n > 0)
		vio_vq_publish(&rd->v, q);
	tell(rd);
}

static void
read_fault(rdata_t *rd, udi_gio_xfer_cb_t *cb)
{
	if (rd->fault_busy) {
		udi_gio_xfer_nak(cb, UDI_STAT_BUSY);
		return;
	}
	if (rd->fault_n == 0) {
		udi_memset(rd->fault_out, 0, sizeof rd->fault_out);
		vio_put32(rd->fault_out, VIOMMU_FAULT_NONE);
	} else {
		udi_memcpy(rd->fault_out, rd->fault[rd->fault_head],
			   VIOMMU_FAULT_SIZE);
		rd->fault_head = (udi_ubit8_t)((rd->fault_head + 1) % VIOMMU_FAULTS);
		rd->fault_n--;
	}
	rd->fault_busy = TRUE;
	copy_out(rd, cb, rd->fault_out);
}

/* ---- the end of a client and of the driver ------------------------------------------------ */

/* Called whenever something ends that an unbind may wait for. Requests that
 * the device still has are no reason to wait: teardown resets it before it
 * frees the pages. */
static void
leave(rdata_t *rd)
{
	udi_gio_bind_cb_t *u = rd->child_unbind;
	udi_mgmt_cb_t *m = rd->unbind;

	if (rd->n_copying > 0 || rd->event_out)
		return;
	if (u != NULL) {
		rd->child_unbind = NULL;
		if (rd->event_cb != NULL)
			udi_cb_free(UDI_GCB(rd->event_cb));
		rd->event_cb = NULL;
		udi_gio_unbind_ack(u);
	}
	if (m == NULL)
		return;
	rd->unbind = NULL;
	stop_timer(rd);
	if (rd->n_busy > 0)
		udi_debug_printf("vioiommu: unbind with %u requests in the device\n",
				 (unsigned)rd->n_busy);
	vio_teardown(&rd->v, m);
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);

	cb->data_buf = buf;
	if (cb->op == VIOMMU_OP_PROBE)
		rd->ranges_busy = FALSE;
	else if (cb->op == VIOMMU_OP_FAULT)
		rd->fault_busy = FALSE;
	rd->n_copying--;
	if (rd->child_unbind == NULL)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, UDI_STAT_TERMINATED);
	leave(rd);
}

/* Fill the client's buffer and answer. */
static void
copy_out(rdata_t *rd, udi_gio_xfer_cb_t *cb, void *src)
{
	udi_size_t len = cb->data_buf->buf_size;

	rd->n_copying++;
	/* may call back before it returns: nothing after this */
	udi_buf_write(copied, UDI_GCB(cb), src, len, cb->data_buf, 0, len, rd->path);
}

/* ---- the library's hooks, those of the bind in order ------------------------------------------ */

/* The configuration, field by field. All but the first need a feature. */
static const struct {
	udi_ubit8_t at, len, feature;
} fields[] = {
	{ CFG_PAGE_SIZES, 8, 0 },	/* always there */
	{ CFG_INPUT, 8, F_INPUT_RANGE },
	{ CFG_INPUT + 8, 8, F_INPUT_RANGE },
	{ CFG_DOMAINS, 8, F_DOMAIN_RANGE },
	{ CFG_PROBE_SIZE, 4, F_PROBE },
	{ CFG_BYPASS, 1, F_BYPASS_CONFIG }
};
#define N_FIELDS	((int)(sizeof fields / sizeof fields[0]))

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	vio_start_done(&rd->v, UDI_OK);
}

static udi_status_t
make_geometry(rdata_t *rd)
{
	vio_dev_t *v = &rd->v;
	udi_ubit8_t *g = rd->geometry;
	u64_t sizes;

	/* without a range everything is allowed */
	udi_memset(g + 16, 0xFF, 8);
	vio_put32(g + 28, 0xFFFFFFFFUL);
	udi_memcpy(g, rd->config + CFG_PAGE_SIZES, 8);
	if (vio_has(v, F_INPUT_RANGE))
		udi_memcpy(g + 8, rd->config + CFG_INPUT, 16);
	if (vio_has(v, F_DOMAIN_RANGE))
		udi_memcpy(g + 24, rd->config + CFG_DOMAINS, 8);
	if (vio_has(v, F_MAP_UNMAP))
		rd->can |= VIOMMU_CAN_MAP;
	if (vio_has(v, F_MMIO))
		rd->can |= VIOMMU_CAN_MMIO;
	/* The older feature is a bypass that is always on. */
	g[36] = vio_has(v, F_BYPASS);
	if (vio_has(v, F_BYPASS_CONFIG)) {
		rd->can |= VIOMMU_CAN_BYPASS;
		g[36] = rd->config[CFG_BYPASS] & 1;
	}
	if (vio_has(v, F_PROBE)) {
		rd->probe_size = vio_le32(rd->config + CFG_PROBE_SIZE);
		if (rd->probe_size <= PROBE_MAX)
			rd->can |= VIOMMU_CAN_PROBE;
		else
			udi_debug_printf("vioiommu: PROBE needs %u bytes: not "
					 "supported\n", (unsigned)rd->probe_size);
	}
	vio_put32(g + 32, rd->can);

	sizes = get64(g);
	udi_debug_printf("vioiommu: page sizes %08x:%08x, features %x, bypass %s\n",
			 (unsigned)sizes.hi, (unsigned)sizes.lo,
			 (unsigned)rd->can, g[36] ? "on" : "off");
	if ((sizes.hi | sizes.lo) == 0 || below(get64(g + 16), get64(g + 8)) ||
	    vio_le32(g + 28) < vio_le32(g + 24)) {
		udi_debug_printf("vioiommu: impossible configuration\n");
		return UDI_STAT_CANNOT_BIND;
	}
	return UDI_OK;
}

static void
read_config(vio_dev_t *v, udi_status_t st)
{
	rdata_t *rd = RD(v);
	int i;

	while (st == UDI_OK && rd->cfg_next < N_FIELDS) {
		i = rd->cfg_next++;
		if (i > 0 && !vio_has(v, fields[i].feature))
			continue;
		if (vio_cfg_xfer(v, 0, NULL, 0, fields[i].at, fields[i].len,
				 rd->config + fields[i].at, read_config))
			return;
		st = UDI_STAT_HW_PROBLEM;
	}
	if (st == UDI_OK)
		st = make_geometry(rd);
	if (st != UDI_OK)
		vio_start_done(v, st);
	else
		udi_buf_path_alloc(got_path, v->d_gcb);
}

static void
got_pages(vio_dev_t *v, udi_status_t st)
{
	RD(v)->have_pages = st == UDI_OK;
	read_config(v, st);
}

static void
start(vio_dev_t *v)
{
	const vio_cap_t *c = &v->cap[VIRTIO_PCI_CAP_DEVICE_CFG];
	udi_ubit32_t len;

	/* The specification has no legacy interface for this device. */
	if (vio_legacy(v)) {
		udi_debug_printf("vioiommu: legacy virtio-mmio is not supported\n");
		vio_start_done(v, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (v->transport == VIO_T_PCI)
		len = c->found ? c->len : 0;
	else
		len = v->mmio_size - VIRTIO_MMIO_CONFIG;
	if (len < CFG_LEN) {
		udi_debug_printf("vioiommu: %u bytes of device configuration\n",
				 (unsigned)len);
		vio_start_done(v, UDI_STAT_CANNOT_BIND);
		return;
	}
	vio_pages_alloc(v, RD(v)->page, 2, got_pages);
}

static void
running(vio_dev_t *v)
{
	rdata_t *rd = RD(v);
	udi_ubit8_t *b = (udi_ubit8_t *)rd->page[0].va + FAULT_AT;
	int i;

	/* fewer if the device has a shorter queue */
	for (i = 0; i < FAULT_BUFS && vio_vq_free(&v->vq[Q_FAULT]) > 0; i++)
		give_fault_buffer(rd, b + i * FAULT_LEN);
	vio_vq_publish(v, &v->vq[Q_FAULT]);
}

static void
queue_intr(vio_dev_t *v)
{
	rdata_t *rd = RD(v);

	/* The interrupt does not say which queue. Faults first: a client that
	 * gets the answer to an UNMAP then has those from before it. */
	harvest_faults(rd);
	(void)harvest(rd);
	leave(rd);
}

static void
config_changed(vio_dev_t *v)
{
	/* The device never changes its configuration. This is about its status. */
	if (v->gone || v->broken)
		fail(RD(v), dead_status(RD(v)));
	leave(RD(v));
}

/* The device has been reset. */
static void
release(vio_dev_t *v)
{
	rdata_t *rd = RD(v);

	if (rd->have_pages)
		vio_pages_free(rd->page, 2);
	rd->have_pages = FALSE;
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	rd->have_path = FALSE;
	udi_debug_printf("vioiommu: released after %u requests, %u failed, "
			 "%u faults\n", (unsigned)rd->n_requests,
			 (unsigned)rd->n_refused, (unsigned)rd->n_faults);
}

/* F_BYPASS is the older form of F_BYPASS_CONFIG. Without either, devices that
 * no client has attached yet would stop working when this driver is bound. */
const vio_driver_t vio_driver = {
	VIRTIO_ID_IOMMU, "vioiommu",
	(1UL << VIRTIO_F_EVENT_IDX) | (1UL << F_INPUT_RANGE) |
	(1UL << F_DOMAIN_RANGE) | (1UL << F_MAP_UNMAP) | (1UL << F_BYPASS) |
	(1UL << F_PROBE) | (1UL << F_MMIO) | (1UL << F_BYPASS_CONFIG), 0,
	2, { 32, FAULT_BUFS, 0 },
	OPS_INTR, CB_INTR_ATTACH, CB_INTR_EVENT, CB_INTR_DETACH, CB_GCB,
	start, running, queue_intr, config_changed, release
};

/* ---- udi_gio provider ------------------------------------------------------------------------ */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	new_cb->context = gcb->context;
	rd->event_cb = UDI_MCB(new_cb, udi_gio_event_cb_t);
	udi_gio_bind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t), 0, 0, UDI_OK);
	/* faults from the time without a client */
	rd->event_due = rd->fault_n > 0;
	tell(rd);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (!rd->v.running || rd->child_bound || rd->unbind != NULL) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	udi_cb_alloc(got_event_cb, UDI_GCB(cb), CB_FAULT, UDI_GCB(cb)->channel);
}

/* The client gets its requests back at once. The device keeps those that it
 * has, and their slots. */
static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_gio_xfer_cb_t *x;
	int i;

	rd->child_bound = FALSE;
	rd->child_unbind = cb;
	for (i = 0; i < N_SLOTS; i++)
		if ((x = rd->slot[i].cb) != NULL) {
			rd->slot[i].cb = NULL;
			udi_gio_xfer_nak(x, UDI_STAT_TERMINATED);
		}
	if ((x = rd->bypass_cb) != NULL) {
		rd->bypass_cb = NULL;
		udi_gio_xfer_nak(x, UDI_STAT_TERMINATED);
	}
	leave(rd);
}

static void
gio_event_res(udi_gio_event_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->event_out = FALSE;
	rd->event_cb = cb;
	tell(rd);
	leave(rd);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0, want;

	if (!rd->child_bound) {
		udi_gio_xfer_nak(cb, UDI_STAT_TERMINATED);
		return;
	}
	switch (cb->op) {
	case VIOMMU_OP_GEOMETRY: want = VIOMMU_GEOMETRY_SIZE; break;
	case VIOMMU_OP_ATTACH: want = VIOMMU_ATTACH_SIZE; break;
	case VIOMMU_OP_DETACH: want = VIOMMU_DETACH_SIZE; break;
	case VIOMMU_OP_MAP: want = VIOMMU_MAP_SIZE; break;
	case VIOMMU_OP_UNMAP: want = VIOMMU_UNMAP_SIZE; break;
	case VIOMMU_OP_BYPASS: want = VIOMMU_BYPASS_SIZE; break;
	case VIOMMU_OP_FAULT: want = VIOMMU_FAULT_SIZE; break;
	case VIOMMU_OP_PROBE:
		want = len < VIOMMU_PROBE_SIZE(0) || len > sizeof rd->ranges ||
		       (len - VIOMMU_PROBE_SIZE(0)) % VIOMMU_RANGE_SIZE != 0 ?
		       VIOMMU_PROBE_SIZE(0) : len;
		break;
	default:
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (len != want) {
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	switch (cb->op) {
	case VIOMMU_OP_GEOMETRY:
		copy_out(rd, cb, rd->geometry);
		return;
	case VIOMMU_OP_PROBE:
		probe(rd, cb);
		return;
	case VIOMMU_OP_BYPASS:
		set_bypass(rd, cb);
		return;
	case VIOMMU_OP_FAULT:
		harvest_faults(rd);	/* also without interrupts */
		read_fault(rd, cb);
		return;
	default:
		request(rd, cb);
		return;
	}
}

/* ---- management ------------------------------------------------------------------------------ */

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
		if (!rd->v.running)
			break;
		udi_strcpy(a[0].attr_name, "gio_type");
		udi_strcpy((char *)a[0].attr_value, "iommu");
		a[0].attr_length = 6;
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
	rd->unbind = cb;
	leave(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------------------ */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_gio_provider_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req,
	gio_event_res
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
	{ CB_FAULT, META_GIO, UDI_GIO_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
