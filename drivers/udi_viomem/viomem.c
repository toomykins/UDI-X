/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_viomem/viomem.c -- UDI driver for the virtio memory device
 * (VIRTIO 1.2 section 5.15), a udi_gio provider (viomem_gio.h). The transport,
 * the initialisation and the virtqueue are the shared library in
 * drivers/virtio. See PROVENANCE.md. One region, strict C90.
 *
 * The device plugs and unplugs blocks of a range of physical memory. The
 * driver passes the client's requests on and never touches the memory.
 *
 * One request runs at a time, in one of these phases:
 *	P_READ		the configuration is read, for the client's READ
 *	P_DEVICE	the device has it
 *	P_COPY		the answer goes into the client's buffer
 * If the client leaves during P_DEVICE, the request is finished without it.
 * While the device has a request, a timer looks at the queue every second. It
 * finds an answer whose interrupt was lost, and gives up after VIOMEM_TIMEOUT.
 * The device still owns the DMA page then, so nothing else is sent until it
 * answers or is reset at unbind.
 *
 * Strict C90 has no 64-bit integers. Block sizes are powers of two and the
 * driver refuses ranges with 2^32 blocks or more, so it counts in blocks.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>

#include "../virtio/virtio.h"
#include "viomem_gio.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2
#define OPS_INTR	3

#define CB_BUS_BIND	1
#define CB_INTR_ATTACH	2
#define CB_INTR_EVENT	3
#define CB_INTR_DETACH	4
#define CB_EVENT	5
#define CB_GCB		6

/* section 5.15 */
#define VIRTIO_ID_MEM	24
#define VIRTIO_MEM_F_ACPI_PXM			0
#define VIRTIO_MEM_F_UNPLUGGED_INACCESSIBLE	1

#define CFG_BLOCK	0	/* le64 */
#define CFG_NODE	8	/* le16 */
#define CFG_ADDR	16	/* le64, and so are the others */
#define CFG_RANGE	24
#define CFG_USABLE	32
#define CFG_PLUGGED	40
#define CFG_REQUESTED	48
#define CFG_LEN		56

#define REQ_TYPE	0	/* le16 */
#define  REQ_PLUG	0
#define  REQ_UNPLUG	1
#define  REQ_UNPLUG_ALL	2
#define  REQ_STATE	3
#define REQ_ADDR	8	/* le64 */
#define REQ_BLOCKS	16	/* le16 */
#define REQ_LEN		24

#define RESP_TYPE	0	/* le16 */
#define  RESP_ACK	0
#define  RESP_NACK	1
#define  RESP_BUSY	2
#define  RESP_ERROR	3
#define  RESP_NONE	0xFFFF	/* ours: the device has not written it */
#define RESP_STATE	8	/* le16, the values of VIOMEM_PLUGGED etc. */
#define RESP_LEN	10

#define PAGE_RESP	64	/* the answer's place in the DMA page */

/*
 * The order in which the configuration is read. The last three can change and
 * are read again later. Only this driver's requests change plugged_size, or
 * shrink usable_region_size. So with requested_size first, the values fit
 * together although each is read on its own.
 */
static const struct { udi_ubit8_t at, len; } fields[] = {
	{ CFG_BLOCK, 8 }, { CFG_NODE, 2 }, { CFG_ADDR, 8 }, { CFG_RANGE, 8 },
#define FIELD_VARIABLE	4
	{ CFG_REQUESTED, 8 }, { CFG_USABLE, 8 }, { CFG_PLUGGED, 8 }
#define FIELDS		7
};

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

enum { P_IDLE, P_READ, P_DEVICE, P_COPY,
       P_CLOSED };		/* the library has the region now */

typedef struct {
	vio_dev_t	v;		/* first: the library's */

	vio_page_t	page;
	udi_boolean_t	have_page;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;

	udi_ubit8_t	cfg[CFG_LEN];	/* as the device has it */
	udi_ubit8_t	field;		/* being read */
	udi_boolean_t	cfg_busy, cfg_again;
	udi_ubit8_t	shift;		/* log2 of the block size */
	udi_ubit32_t	range, usable, plugged, requested;	/* blocks */

	/* the request that runs */
	int		phase;
	udi_gio_xfer_cb_t *cur;		/* NULL: nobody waits for it */
	udi_gio_op_t	op;
	udi_ubit32_t	first, count;
	udi_boolean_t	timer_on;
	udi_ubit8_t	age;		/* seconds */
	udi_boolean_t	stuck;		/* it timed out, still in the device */
	udi_ubit8_t	answer[VIOMEM_STATE_SIZE];

	udi_gio_xfer_cb_t *q[VIOMEM_QUEUE];
	udi_ubit8_t	q_head, q_n;

	udi_boolean_t	child_bound;
	udi_gio_bind_cb_t *child_unbind;	/* waits for child_gone() */
	udi_gio_event_cb_t *ev;
	udi_boolean_t	ev_out;		/* the client has ev */
	udi_boolean_t	ev_pending;

	udi_boolean_t	unbinding;
	udi_ubit32_t	n_requests;	/* sent to the device */
} rdata_t;

#define RD(v)	((rdata_t *)(v))
#define CHAN_RD(gcb)	((rdata_t *)((chan_t *)(gcb)->context)->rdata)

static void proceed(rdata_t *rd);

static udi_boolean_t
usable(rdata_t *rd)
{
	return rd->v.running && !rd->v.broken && !rd->v.gone && !rd->stuck;
}

static udi_status_t
why_not(rdata_t *rd)
{
	return rd->v.gone ? UDI_STAT_NOT_RESPONDING : UDI_STAT_HW_PROBLEM;
}

/* ---- blocks and bytes -------------------------------------------------------- */

/* The 64-bit number of bytes at p in whole blocks. FALSE: 2^32 or more. */
static udi_boolean_t
to_blocks(rdata_t *rd, const udi_ubit8_t *p, udi_ubit32_t *blocks)
{
	udi_ubit32_t lo = vio_le32(p), hi = vio_le32(p + 4);
	int s = rd->shift;

	if (s >= 32) {
		*blocks = hi >> (s - 32);
		return TRUE;
	}
	if (hi >> s != 0)
		return FALSE;
	*blocks = s == 0 ? lo : (lo >> s) | (hi << (32 - s));
	return TRUE;
}

/* Never more than there are, whatever the device says. */
static udi_ubit32_t
field_blocks(rdata_t *rd, int at)
{
	udi_ubit32_t n;

	return to_blocks(rd, rd->cfg + at, &n) && n < rd->range ? n : rd->range;
}

/* The address of a block in the range. */
static void
put_address(rdata_t *rd, udi_ubit8_t *p, udi_ubit32_t block)
{
	udi_ubit32_t lo = 0, hi, sum;
	int s = rd->shift;

	if (s >= 32)
		hi = block << (s - 32);
	else {
		lo = block << s;
		hi = s == 0 ? 0 : block >> (32 - s);
	}
	sum = lo + vio_le32(rd->cfg + CFG_ADDR);
	vio_put32(p, sum);
	vio_put32(p + 4, hi + vio_le32(rd->cfg + CFG_ADDR + 4) + (sum < lo));
}

/* ---- events for the client ----------------------------------------------------- */

static void
send_event(rdata_t *rd)
{
	if (rd->ev == NULL || rd->ev_out || !rd->ev_pending ||
	    rd->child_unbind != NULL)
		return;
	rd->ev->event_code = VIOMEM_EV_REQUESTED;
	rd->ev_pending = FALSE;
	rd->ev_out = TRUE;
	udi_gio_event_ind(rd->ev);
}

/* An unbinding client gets its answer once the driver holds none of its
 * control blocks and its own event block is back. */
static void
child_gone(rdata_t *rd)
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

/* ---- the configuration ------------------------------------------------------------ */

static void cfg_got(vio_dev_t *v, udi_status_t st);

/* May call back before it returns. FALSE: the library is busy. */
static udi_boolean_t
cfg_field(rdata_t *rd)
{
	int at = fields[rd->field].at;

	return vio_cfg_xfer(&rd->v, 0, NULL, 0, (udi_ubit16_t)at,
			    fields[rd->field].len, rd->cfg + at, cfg_got);
}

/* Read what can change. If the library is busy, config_changed() comes back
 * here. */
static void
cfg_go(rdata_t *rd)
{
	if (!rd->cfg_again || rd->cfg_busy || rd->phase == P_CLOSED ||
	    !rd->v.running || rd->v.gone)
		return;
	rd->cfg_again = FALSE;
	rd->cfg_busy = TRUE;
	rd->field = FIELD_VARIABLE;
	if (!cfg_field(rd)) {
		rd->cfg_busy = FALSE;
		rd->cfg_again = TRUE;
	}
}

static udi_boolean_t
cfg_settled(rdata_t *rd)
{
	return !rd->cfg_busy && (!rd->cfg_again || rd->v.gone);
}

static void
cfg_use(rdata_t *rd)
{
	rd->requested = field_blocks(rd, CFG_REQUESTED);
	rd->usable = field_blocks(rd, CFG_USABLE);
	rd->plugged = field_blocks(rd, CFG_PLUGGED);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	vio_start_done(&rd->v, UDI_OK);
}

/* The whole configuration, for the first time. */
static void
cfg_first(rdata_t *rd)
{
	udi_ubit32_t lo = vio_le32(rd->cfg + CFG_BLOCK);
	udi_ubit32_t hi = vio_le32(rd->cfg + CFG_BLOCK + 4);
	udi_ubit32_t addr_lo = vio_le32(rd->cfg + CFG_ADDR);
	udi_ubit32_t addr_hi = vio_le32(rd->cfg + CFG_ADDR + 4);
	udi_ubit32_t len_lo = vio_le32(rd->cfg + CFG_RANGE);
	udi_ubit32_t len_hi = vio_le32(rd->cfg + CFG_RANGE + 4);
	udi_ubit32_t end_lo, end_hi;
	udi_status_t st = UDI_OK;
	int s = 0;

	while (s < 63 && ((s < 32 ? lo >> s : hi >> (s - 32)) & 1) == 0)
		s++;
	rd->shift = (udi_ubit8_t)s;
	/* the address of the last byte must not wrap around */
	end_lo = addr_lo + (len_lo - 1);
	end_hi = addr_hi + (len_hi - (len_lo == 0)) + (end_lo < addr_lo);
	if ((s < 32 ? hi != 0 || lo != 1UL << s :
	     lo != 0 || hi != 1UL << (s - 32)) ||
	    ((addr_lo | len_lo) & (lo - 1)) != 0 ||
	    (hi != 0 && ((addr_hi | len_hi) & (hi - 1)) != 0) ||
	    (len_lo | len_hi) == 0 || end_hi < addr_hi ||
	    (end_hi == addr_hi && end_lo < addr_lo)) {
		udi_debug_printf("viomem: impossible memory range\n");
		st = UDI_STAT_CANNOT_BIND;
	} else if (!to_blocks(rd, rd->cfg + CFG_RANGE, &rd->range)) {
		udi_debug_printf("viomem: too many blocks\n");
		st = UDI_STAT_NOT_SUPPORTED;
	}
	if (st != UDI_OK) {
		vio_start_done(&rd->v, st);
		return;
	}
	cfg_use(rd);
	udi_debug_printf("viomem: %u blocks of 2^%d bytes at %08x:%08x\n",
			 (unsigned)rd->range, s, (unsigned)addr_hi,
			 (unsigned)addr_lo);
	udi_debug_printf("viomem: %u blocks plugged, %u requested\n",
			 (unsigned)rd->plugged, (unsigned)rd->requested);
	udi_buf_path_alloc(got_path, rd->v.d_gcb);
}

static void
cfg_got(vio_dev_t *v, udi_status_t st)
{
	rdata_t *rd = RD(v);
	udi_ubit32_t before = rd->requested;

	if (rd->phase == P_CLOSED)
		return;
	if (st == UDI_OK && ++rd->field < FIELDS) {
		if (cfg_field(rd))
			return;
		st = UDI_STAT_HW_PROBLEM;	/* it has just become idle */
	}
	if (!v->running) {
		if (st == UDI_OK)
			cfg_first(rd);
		else
			vio_start_done(v, st);
		return;
	}
	rd->cfg_busy = FALSE;
	if (st != UDI_OK)
		v->broken = TRUE;
	else {
		cfg_use(rd);
		if (rd->requested != before) {
			rd->ev_pending = TRUE;
			send_event(rd);
		}
	}
	cfg_go(rd);
	if (cfg_settled(rd))
		proceed(rd);
}

/* ---- the end of a request ------------------------------------------------------------ */

static void
flush(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb;

	while (rd->q_n > 0) {
		cb = rd->q[rd->q_head];
		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % VIOMEM_QUEUE);
		rd->q_n--;
		udi_gio_xfer_nak(cb, st);
	}
}

static void
nak_cur(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->cur;

	rd->cur = NULL;
	if (cb != NULL)
		udi_gio_xfer_nak(cb, st);
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = CHAN_RD(gcb);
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

/* len bytes of answer[] from off on go to the client, if any. */
static void
finish(rdata_t *rd, udi_status_t st, udi_ubit32_t off, udi_ubit32_t len)
{
	udi_gio_xfer_cb_t *cb = rd->cur;

	if (st == UDI_OK && len > 0 && cb != NULL) {
		rd->phase = P_COPY;
		/* may call back before it returns: nothing after this */
		udi_buf_write(copied, UDI_GCB(cb), rd->answer + off, len,
			      cb->data_buf, 0, len, rd->path);
		return;
	}
	rd->phase = P_IDLE;
	rd->cur = NULL;
	if (cb != NULL && st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else if (cb != NULL)
		udi_gio_xfer_nak(cb, st);
	proceed(rd);
}

static void
answer_read(rdata_t *rd)
{
	udi_gio_rw_params_t *params;
	udi_ubit8_t *a = rd->answer;
	udi_ubit32_t flags = 0, node = 0;

	if (rd->cur == NULL || !usable(rd)) {
		finish(rd, why_not(rd), 0, 0);
		return;
	}
	if (vio_has(&rd->v, VIRTIO_MEM_F_ACPI_PXM)) {
		flags |= VIOMEM_F_NODE;
		node = vio_le16(rd->cfg + CFG_NODE);
	}
	if (vio_has(&rd->v, VIRTIO_MEM_F_UNPLUGGED_INACCESSIBLE))
		flags |= VIOMEM_F_INACCESSIBLE;
	udi_memcpy(a + VIOMEM_STATE_ADDR, rd->cfg + CFG_ADDR, 8);
	udi_memcpy(a + VIOMEM_STATE_BLOCK, rd->cfg + CFG_BLOCK, 8);
	vio_put32(a + VIOMEM_STATE_RANGE, rd->range);
	vio_put32(a + VIOMEM_STATE_USABLE, rd->usable);
	vio_put32(a + VIOMEM_STATE_PLUGGED, rd->plugged);
	vio_put32(a + VIOMEM_STATE_REQUESTED, rd->requested);
	vio_put32(a + VIOMEM_STATE_FLAGS, flags);
	vio_put32(a + VIOMEM_STATE_NODE, node);
	params = rd->cur->tr_params;
	finish(rd, UDI_OK, params->offset_lo,
	       (udi_ubit32_t)rd->cur->data_buf->buf_size);
}

/* ---- requests to the device -------------------------------------------------------------- */

static void
stop_timer(rdata_t *rd)
{
	if (rd->timer_on)
		udi_timer_cancel(rd->v.d_gcb);
	rd->timer_on = FALSE;
}

/* If the device has answered, finish the request. */
static udi_boolean_t
harvest(rdata_t *rd)
{
	udi_ubit8_t *resp = (udi_ubit8_t *)rd->page.va + PAGE_RESP;
	udi_ubit32_t len = 0;
	udi_ubit16_t type, state;
	udi_status_t st;

	if (rd->phase != P_DEVICE ||
	    vio_vq_used(&rd->v, &rd->v.vq[0], &len) == NULL)
		return FALSE;
	stop_timer(rd);
	if (rd->stuck)
		udi_debug_printf("viomem: the device has answered after all\n");
	rd->stuck = FALSE;
	udi_dma_mem_barrier(rd->page.dmah);
	type = len >= 2 ? vio_le16(resp + RESP_TYPE) : RESP_NONE;
	switch (type) {
	case RESP_ACK:
		st = UDI_OK;
		if (rd->op == VIOMEM_OP_PLUG)
			rd->plugged += rd->count;
		else if (rd->op == VIOMEM_OP_UNPLUG)
			rd->plugged -= rd->count;
		else if (rd->op == VIOMEM_OP_UNPLUG_ALL)
			rd->plugged = 0;
		else {
			state = len >= RESP_LEN ? vio_le16(resp + RESP_STATE) :
				RESP_NONE;
			if (state > VIOMEM_MIXED)
				st = UDI_STAT_HW_PROBLEM;
			vio_put32(rd->answer, state);
		}
		break;
	case RESP_NACK:
		st = UDI_STAT_RESOURCE_UNAVAIL;
		break;
	case RESP_BUSY:
		st = UDI_STAT_BUSY;
		break;
	case RESP_ERROR:
		st = UDI_STAT_INVALID_STATE;
		break;
	default:
		udi_debug_printf("viomem: answer %04x of %u bytes\n",
				 (unsigned)type, (unsigned)len);
		st = UDI_STAT_HW_PROBLEM;
	}
	finish(rd, st, 0, rd->op == VIOMEM_OP_QUERY ? 4 : 0);
	return TRUE;
}

/* Does the device still work? If not, it will not answer any more. */
static void
check_device(rdata_t *rd)
{
	if (rd->phase == P_DEVICE && (rd->v.gone || rd->v.broken)) {
		stop_timer(rd);
		finish(rd, why_not(rd), 0, 0);
	}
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

	rd->timer_on = FALSE;
	if (harvest(rd)) {
		udi_debug_printf("viomem: finished without an interrupt\n");
		return;
	}
	check_device(rd);
	if (rd->phase != P_DEVICE || rd->timer_on)
		return;
	if (++rd->age < VIOMEM_TIMEOUT) {
		start_timer(rd);
		return;
	}
	udi_debug_printf("viomem: no answer from the device\n");
	rd->stuck = TRUE;
	nak_cur(rd, UDI_STAT_TIMEOUT);
	flush(rd, UDI_STAT_HW_PROBLEM);
}

static void
send(rdata_t *rd)
{
	udi_ubit8_t *req = rd->page.va;
	udi_ubit16_t type;
	vio_seg_t seg[2];

	switch (rd->op) {
	case VIOMEM_OP_PLUG:
		type = REQ_PLUG;
		break;
	case VIOMEM_OP_UNPLUG:
		type = REQ_UNPLUG;
		break;
	case VIOMEM_OP_UNPLUG_ALL:
		type = REQ_UNPLUG_ALL;
		break;
	default:
		type = REQ_STATE;
	}
	udi_memset(req, 0, REQ_LEN);
	vio_put16(req + REQ_TYPE, type);
	if (type != REQ_UNPLUG_ALL) {
		put_address(rd, req + REQ_ADDR, rd->first);
		vio_put16(req + REQ_BLOCKS, (udi_ubit16_t)rd->count);
	}
	vio_put16(req + PAGE_RESP + RESP_TYPE, RESP_NONE);
	vio_put16(req + PAGE_RESP + RESP_STATE, RESP_NONE);
	udi_dma_mem_barrier(rd->page.dmah);
	seg[0].bus = rd->page.bus;
	seg[0].len = REQ_LEN;
	seg[0].dev_writes = 0;
	seg[1].bus = rd->page.bus + PAGE_RESP;
	seg[1].len = RESP_LEN;
	seg[1].dev_writes = 1;
	if (!vio_vq_add(&rd->v.vq[0], seg, 2, rd)) {
		/* a queue with a single entry */
		finish(rd, UDI_STAT_HW_PROBLEM, 0, 0);
		return;
	}
	rd->phase = P_DEVICE;
	rd->age = 0;
	rd->n_requests++;
	start_timer(rd);
	vio_vq_publish(&rd->v, &rd->v.vq[0]);
}

/* Start the next request, or continue one that waited for the configuration. */
static void
proceed(rdata_t *rd)
{
	udi_ubit8_t w[8];

	if (rd->phase == P_READ && cfg_settled(rd)) {
		answer_read(rd);
		return;
	}
	if (rd->phase != P_IDLE || rd->unbinding || rd->q_n == 0)
		return;
	if (!usable(rd)) {
		flush(rd, why_not(rd));
		return;
	}
	rd->cur = rd->q[rd->q_head];
	rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % VIOMEM_QUEUE);
	rd->q_n--;
	rd->op = rd->cur->op;
	if (rd->op == UDI_GIO_OP_READ) {
		rd->phase = P_READ;
		rd->cfg_again = TRUE;
		cfg_go(rd);
		return;
	}
	if (rd->op != VIOMEM_OP_UNPLUG_ALL) {
		udi_buf_read(rd->cur->data_buf, 0, 8, w);
		rd->first = vio_le32(w);
		rd->count = vio_le32(w + 4);
		if (rd->count == 0 || rd->count > VIOMEM_BLOCKS_MAX ||
		    rd->first >= rd->range || rd->count > rd->range - rd->first) {
			finish(rd, UDI_STAT_NOT_UNDERSTOOD, 0, 0);
			return;
		}
	}
	send(rd);
}

/* ---- the library's hooks -------------------------------------------------------------------- */

static void
got_page(vio_dev_t *v, udi_status_t st)
{
	const vio_cap_t *c = &v->cap[VIRTIO_PCI_CAP_DEVICE_CFG];

	RD(v)->have_page = st == UDI_OK;
	if (st == UDI_OK && (!c->found || c->len < CFG_LEN)) {
		udi_debug_printf("viomem: no device configuration\n");
		st = UDI_STAT_CANNOT_BIND;
	}
	if (st == UDI_OK && !cfg_field(RD(v)))
		st = UDI_STAT_HW_PROBLEM;
	if (st != UDI_OK)
		vio_start_done(v, st);
}

static void
start(vio_dev_t *v)
{
	vio_pages_alloc(v, &RD(v)->page, 1, got_page);
}

/* The library has ignored any change since the first look. */
static void
running(vio_dev_t *v)
{
	RD(v)->cfg_again = TRUE;
	cfg_go(RD(v));
}

static void
queue_intr(vio_dev_t *v)
{
	if (!harvest(RD(v)))
		check_device(RD(v));
}

/* Also called when the library has seen the device fail or disappear. */
static void
config_changed(vio_dev_t *v)
{
	rdata_t *rd = RD(v);

	check_device(rd);
	rd->cfg_again = TRUE;
	cfg_go(rd);
	if (v->gone)
		proceed(rd);
}

/* The device has been reset, which does not unplug anything. */
static void
release(vio_dev_t *v)
{
	rdata_t *rd = RD(v);

	stop_timer(rd);
	if (rd->have_page)
		vio_pages_free(&rd->page, 1);
	rd->have_page = FALSE;
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	rd->have_path = FALSE;
	udi_debug_printf("viomem: released after %u requests, %u blocks stay "
			 "plugged\n", (unsigned)rd->n_requests,
			 (unsigned)rd->plugged);
}

const vio_driver_t vio_driver = {
	VIRTIO_ID_MEM, "viomem",
	(1UL << VIRTIO_MEM_F_ACPI_PXM) |
	(1UL << VIRTIO_MEM_F_UNPLUGGED_INACCESSIBLE) |
	(1UL << VIRTIO_F_EVENT_IDX), 0,
	1, { 4, 0, 0 },			/* one request of two descriptors */
	OPS_INTR, CB_INTR_ATTACH, CB_INTR_EVENT, CB_INTR_DETACH, CB_GCB,
	start, running, queue_intr, config_changed, release
};

/* ---- udi_gio provider --------------------------------------------------------------------------- */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = CHAN_RD(gcb);

	new_cb->context = gcb->context;
	rd->ev = UDI_MCB(new_cb, udi_gio_event_cb_t);
	rd->ev->event_params = NULL;
	rd->ev_pending = FALSE;
	udi_gio_bind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t), VIOMEM_STATE_SIZE, 0,
			 UDI_OK);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = CHAN_RD(UDI_GCB(cb));

	if (!rd->v.running || rd->child_bound || rd->unbinding) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	udi_cb_alloc(got_event_cb, UDI_GCB(cb), CB_EVENT, UDI_GCB(cb)->channel);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = CHAN_RD(UDI_GCB(cb));

	rd->child_unbind = cb;
	flush(rd, UDI_STAT_TERMINATED);
	if (rd->phase != P_COPY)
		nak_cur(rd, UDI_STAT_TERMINATED);
	child_gone(rd);
}

static void
gio_event_res(udi_gio_event_cb_t *cb)
{
	rdata_t *rd = CHAN_RD(UDI_GCB(cb));

	rd->ev = cb;
	rd->ev_out = FALSE;
	child_gone(rd);
	send_event(rd);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = CHAN_RD(UDI_GCB(cb));
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_status_t st = UDI_OK;

	switch (cb->op) {
	case UDI_GIO_OP_READ:
		if (params->offset_hi != 0 ||
		    params->offset_lo > VIOMEM_STATE_SIZE ||
		    len > VIOMEM_STATE_SIZE - params->offset_lo)
			st = UDI_STAT_NOT_UNDERSTOOD;
		else if (len == 0) {
			udi_gio_xfer_ack(cb);
			return;
		}
		break;
	case VIOMEM_OP_PLUG:
	case VIOMEM_OP_UNPLUG:
	case VIOMEM_OP_QUERY:
		if (len != 8)
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	case VIOMEM_OP_UNPLUG_ALL:
		if (len != 0)
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
	}
	if (st == UDI_OK && (!rd->child_bound || rd->child_unbind != NULL))
		st = UDI_STAT_TERMINATED;
	if (st == UDI_OK && rd->stuck)
		(void)harvest(rd);
	if (st == UDI_OK && !usable(rd))
		st = why_not(rd);
	if (st == UDI_OK && rd->q_n == VIOMEM_QUEUE)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % VIOMEM_QUEUE] = cb;
	rd->q_n++;
	proceed(rd);
}

/* ---- management ------------------------------------------------------------------------------------- */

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
		udi_strcpy((char *)a[0].attr_value, "memory");
		a[0].attr_length = 7;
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

/* The children are gone. The reset also ends a request that the device still
 * has: nothing in the DMA page is used after it. */
static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->unbinding) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	if (rd->phase == P_DEVICE)
		udi_debug_printf("viomem: unbind with a request in the "
				 "device\n");
	rd->unbinding = TRUE;
	rd->phase = P_CLOSED;
	vio_teardown(&rd->v, cb);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ---------------------------------------------------------------------------------------- */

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
	{ CB_EVENT, META_GIO, UDI_GIO_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
