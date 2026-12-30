/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_vioserial/vioserial.c -- UDI driver for the virtio console
 * device (OASIS VIRTIO 1.2 section 5.3) over virtio-PCI, a udi_x_serial
 * provider of KIND_VIRTUAL.  The transport, initialisation and virtqueues
 * are the shared library in drivers/virtio.  Strict ISO C90, one region.
 *
 * One port: receiveq(port0) is queue 0, transmitq(port0) queue 1.
 * VIRTIO_CONSOLE_F_MULTIPORT, F_SIZE and F_EMERG_WRITE are not negotiated,
 * so there are no control queues and the device configuration is not read.
 *
 * The port is a byte stream without a line: caps and the baud range are 0,
 * and every request about line settings, modem lines, break or flow
 * characters is NOT_SUPPORTED.  FLUSH, DRAIN and info_req work.
 *
 * Transmit: a tx_req is copied to a slot of the transmit page and acked
 * when the device returns the slot.  Requests beyond VS_N_SLOT wait in
 * txq.  What the device holds cannot be taken back: FLUSH TX aborts only
 * what waits in txq, and an unbind answers a request in a slot TERMINATED
 * with its full count, leaving the slot to the device.
 *
 * Receive: the device gets buffers from the first client bind on.  One it
 * has filled is returned to it only once a client took all of its bytes,
 * so a slow client stops the sender and nothing is dropped.  Bytes nobody
 * took before an unbind go to the next client.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#ifndef UDI_X_SERIAL_VERSION
#define UDI_X_SERIAL_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_serial.h>

#include "../virtio/virtio.h"

#define VS_META_BUS	1
#define VS_META_SER	2

#define VS_OPS_DEV	1
#define VS_OPS_SER	2
#define VS_OPS_INTR	3

#define VS_CB_BUS_BIND		1
#define VS_CB_INTR_ATTACH	2
#define VS_CB_INTR_EVENT	3
#define VS_CB_INTR_DETACH	4
#define VS_CB_GCB		5
#define VS_CB_RX		6

#define VS_VQ_RX	0
#define VS_VQ_TX	1

#define VS_N_BUF	8	/* receive buffers, one page in all */
#define VS_BUF_SIZE	(VIO_PAGE / VS_N_BUF)
#define VS_N_SLOT	16	/* tx_reqs the device holds */
#define VS_TXQ		32	/* tx_reqs outstanding (max_req) */
#define VS_N_RX		4	/* rx cbs we own */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} vs_chan_t;

enum { B_IDLE, B_POSTED, B_FILLED };

typedef struct {
	udi_ubit8_t	state;
	udi_ubit16_t	len, off;	/* B_FILLED: bytes, and those taken */
} vs_buf_t;

typedef struct {
	udi_boolean_t	busy;		/* the device has it */
	udi_x_serial_data_cb_t *cb;	/* NULL: its client has gone */
} vs_slot_t;

enum { C_NONE, C_BINDING, C_BOUND, C_UNBINDING };

typedef struct {
	vio_dev_t	v;		/* first: the library's */

	vio_page_t	pg[2];		/* by queue */
	udi_cb_t	*timer_gcb;

	/* child */
	int		child;
	udi_channel_t	child_chan;
	udi_x_serial_bind_cb_t *child_unbind;
	udi_mgmt_cb_t	*devmgmt_wait;	/* waits for the child to go */
	udi_enumerate_cb_t *enum_new;
	udi_boolean_t	failed;		/* the device is gone or broken */

	/* receive */
	vs_buf_t	buf[VS_N_BUF];
	udi_ubit8_t	filled[VS_N_BUF];	/* buf[] indices, in order */
	udi_ubit8_t	f_head, f_n;
	udi_x_serial_data_cb_t *rx_free[VS_N_RX];
	int		n_rx, n_rx_free;
	udi_boolean_t	pend_gone;	/* RX_GONE still to be said */

	/* transmit */
	vs_slot_t	slot[VS_N_SLOT];
	int		n_busy;
	udi_x_serial_data_cb_t *txq[VS_TXQ];
	int		t_head, t_n;
	int		n_tx;		/* tx_reqs not acked */

	/* DRAIN requests, the first one's timeout running */
	udi_x_serial_ctrl_cb_t *drain[UDI_X_SERIAL_CTRL_MAX];
	int		d_head, d_n;
	udi_boolean_t	timing;

	udi_ubit32_t	st_rx, st_tx;	/* since the bind */
} vs_rdata_t;

#define RD(v)	((vs_rdata_t *)(v))
#define CHAN_RD(cb)	((vs_rdata_t *)((vs_chan_t *)UDI_GCB(cb)->context)->rdata)

static void child_unbind_try(vs_rdata_t *rd);

/* ---- transmit ------------------------------------------------------------ */

static void
tx_ack(vs_rdata_t *rd, udi_x_serial_data_cb_t *cb, udi_ubit8_t count,
       udi_status_t st)
{
	rd->n_tx--;
	cb->count = count;
	udi_x_serial_tx_ack(cb, st);
}

/* everything still in txq is answered: none of it was sent */
static void
txq_abort(vs_rdata_t *rd, udi_status_t st)
{
	udi_x_serial_data_cb_t *cb;

	while (rd->t_n > 0) {
		cb = rd->txq[rd->t_head];
		rd->t_head = (rd->t_head + 1) % VS_TXQ;
		rd->t_n--;
		tx_ack(rd, cb, 0, st);
	}
}

/* give the device what waits, as far as there are slots */
static void
tx_start(vs_rdata_t *rd)
{
	udi_x_serial_data_cb_t *cb;
	vio_seg_t seg;
	int i;

	if (rd->failed)
		return;
	for (i = 0; i < VS_N_SLOT && rd->t_n > 0; i++) {
		if (rd->slot[i].busy)
			continue;
		cb = rd->txq[rd->t_head];
		seg.bus = rd->pg[VS_VQ_TX].bus + (udi_ubit32_t)i * UDI_X_SERIAL_DATA_MAX;
		seg.len = cb->count;
		seg.dev_writes = 0;
		udi_memcpy((udi_ubit8_t *)rd->pg[VS_VQ_TX].va +
			   i * UDI_X_SERIAL_DATA_MAX, cb->data, cb->count);
		if (!vio_vq_add(&rd->v.vq[VS_VQ_TX], &seg, 1, &rd->slot[i]))
			break;		/* a queue shorter than VS_N_SLOT */
		rd->slot[i].busy = TRUE;
		rd->slot[i].cb = cb;
		rd->n_busy++;
		rd->t_head = (rd->t_head + 1) % VS_TXQ;
		rd->t_n--;
	}
	vio_vq_publish(&rd->v, &rd->v.vq[VS_VQ_TX]);
}

/* ---- DRAIN --------------------------------------------------------------- */

static void
ctrl_ack(udi_x_serial_ctrl_cb_t *cb, udi_status_t st)
{
	cb->modem = 0;			/* no modem lines */
	udi_x_serial_ctrl_ack(cb, st);
}

static void
timer_stop(vs_rdata_t *rd)
{
	if (rd->timing) {
		rd->timing = FALSE;
		udi_timer_cancel(rd->timer_gcb);
	}
}

static void drain_timeout(udi_cb_t *gcb);

/* the first DRAIN's timeout */
static void
drain_arm(vs_rdata_t *rd)
{
	udi_ubit32_t ms;
	udi_time_t t;

	if (rd->d_n == 0 || (ms = rd->drain[rd->d_head]->arg) == 0)
		return;
	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	rd->timing = TRUE;
	udi_timer_start(drain_timeout, rd->timer_gcb, t);
}

/* the first DRAIN is over */
static void
drain_done(vs_rdata_t *rd, udi_status_t st)
{
	udi_x_serial_ctrl_cb_t *cb = rd->drain[rd->d_head];

	timer_stop(rd);
	rd->d_head = (rd->d_head + 1) % UDI_X_SERIAL_CTRL_MAX;
	rd->d_n--;
	ctrl_ack(cb, st);
	drain_arm(rd);
}

static void
drain_timeout(udi_cb_t *gcb)
{
	vs_rdata_t *rd = gcb->context;

	rd->timing = FALSE;
	if (rd->d_n > 0)
		drain_done(rd, UDI_STAT_TIMEOUT);
}

static void
drain_all(vs_rdata_t *rd, udi_status_t st)
{
	while (rd->d_n > 0)
		drain_done(rd, st);
}

static void
drain_check(vs_rdata_t *rd)
{
	if (rd->t_n == 0 && rd->n_busy == 0)
		drain_all(rd, UDI_OK);
}

/* ---- receive ------------------------------------------------------------- */

static void
rx_post(vs_rdata_t *rd)
{
	vio_seg_t seg;
	int i;

	if (rd->failed)
		return;
	for (i = 0; i < VS_N_BUF; i++) {
		if (rd->buf[i].state != B_IDLE)
			continue;
		seg.bus = rd->pg[VS_VQ_RX].bus + (udi_ubit32_t)i * VS_BUF_SIZE;
		seg.len = VS_BUF_SIZE;
		seg.dev_writes = 1;
		if (!vio_vq_add(&rd->v.vq[VS_VQ_RX], &seg, 1, &rd->buf[i]))
			break;		/* a queue shorter than VS_N_BUF */
		rd->buf[i].state = B_POSTED;
	}
	vio_vq_publish(&rd->v, &rd->v.vq[VS_VQ_RX]);
}

/* the first filled buffer is used up */
static void
rx_pop(vs_rdata_t *rd)
{
	rd->buf[rd->filled[rd->f_head]].state = B_IDLE;
	rd->f_head = (udi_ubit8_t)((rd->f_head + 1) % VS_N_BUF);
	rd->f_n--;
}

/* hand received bytes to the client, and the buffers back to the device */
static void
rx_flush(vs_rdata_t *rd)
{
	udi_x_serial_data_cb_t *cb;
	vs_buf_t *b;
	unsigned n, k, i;

	while (rd->child == C_BOUND && rd->n_rx_free > 0) {
		cb = rd->rx_free[rd->n_rx_free - 1];
		for (n = 0; n < UDI_X_SERIAL_DATA_MAX && rd->f_n > 0; n += k) {
			i = rd->filled[rd->f_head];
			b = &rd->buf[i];
			k = (unsigned)(b->len - b->off);
			if (k > UDI_X_SERIAL_DATA_MAX - n)
				k = UDI_X_SERIAL_DATA_MAX - n;
			udi_memcpy(cb->data + n, (udi_ubit8_t *)rd->pg[VS_VQ_RX].va +
				   i * VS_BUF_SIZE + b->off, k);
			b->off = (udi_ubit16_t)(b->off + k);
			if (b->off == b->len)
				rx_pop(rd);
		}
		cb->flags = 0;
		if (n == 0) {
			if (!rd->pend_gone)
				break;
			rd->pend_gone = FALSE;
			cb->flags = UDI_X_SERIAL_RX_GONE;
		}
		rd->n_rx_free--;
		rd->st_rx += n;
		cb->count = (udi_ubit8_t)n;
		cb->modem = cb->modem_delta = 0;
		cb->reserved[0] = cb->reserved[1] = cb->reserved[2] = 0;
		cb->time.sec = cb->time.nsec = 0;	/* unknown */
		udi_x_serial_rx_ind(cb);
	}
	if (rd->child == C_BOUND)
		rx_post(rd);
}

/* ---- the library's hooks ------------------------------------------------- */

/* the device is gone, or broke the queue rules: nothing completes any more */
static void
dev_failed(vs_rdata_t *rd)
{
	udi_x_serial_data_cb_t *cb;
	int i;

	if (rd->failed)
		return;
	rd->failed = TRUE;
	udi_debug_printf("vioserial: device %s\n", rd->v.gone ? "gone" : "failed");
	for (i = 0; i < VS_N_SLOT; i++)
		if ((cb = rd->slot[i].cb) != NULL) {
			rd->slot[i].cb = NULL;
			tx_ack(rd, cb, 0, UDI_STAT_NOT_RESPONDING);
		}
	txq_abort(rd, UDI_STAT_NOT_RESPONDING);
	drain_all(rd, UDI_STAT_NOT_RESPONDING);
	rd->pend_gone = TRUE;
	rx_flush(rd);
}

static void
vs_queue_intr(vio_dev_t *v)
{
	vs_rdata_t *rd = RD(v);
	udi_x_serial_data_cb_t *cb;
	udi_ubit32_t n = 0;
	vs_slot_t *s;
	vs_buf_t *b;

	if (rd->failed)
		return;
	while ((b = vio_vq_used(v, &v->vq[VS_VQ_RX], &n)) != NULL) {
		if (n > VS_BUF_SIZE) {
			udi_debug_printf("vioserial: %u bytes in a buffer of %u\n",
					 (unsigned)n, (unsigned)VS_BUF_SIZE);
			v->broken = TRUE;
			break;
		}
		b->state = B_FILLED;
		b->len = (udi_ubit16_t)n;
		b->off = 0;
		rd->filled[(rd->f_head + rd->f_n) % VS_N_BUF] =
			(udi_ubit8_t)(b - rd->buf);
		rd->f_n++;
	}
	while ((s = vio_vq_used(v, &v->vq[VS_VQ_TX], NULL)) != NULL) {
		cb = s->cb;
		s->cb = NULL;
		s->busy = FALSE;
		rd->n_busy--;
		if (cb != NULL) {
			rd->st_tx += cb->count;
			tx_ack(rd, cb, cb->count, UDI_OK);
		}
	}
	if (v->broken) {		/* here or in vio_vq_used */
		dev_failed(rd);
		return;
	}
	rx_flush(rd);
	tx_start(rd);
	drain_check(rd);
}

static void
vs_config_changed(vio_dev_t *v)
{
	if (v->gone || v->broken)
		dev_failed(RD(v));
}

static void
vs_timer_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	vs_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->timer_gcb = new_cb;
	vio_start_done(&rd->v, UDI_OK);
}

static void
vs_pages_got(vio_dev_t *v, udi_status_t st)
{
	if (st != UDI_OK) {
		vio_start_done(v, st);
		return;
	}
	udi_cb_alloc(vs_timer_got, v->d_gcb, VS_CB_GCB, UDI_NULL_CHANNEL);
}

static void
vs_start(vio_dev_t *v)
{
	vio_pages_alloc(v, RD(v)->pg, 2, vs_pages_got);
}

static void
vs_release(vio_dev_t *v)
{
	vs_rdata_t *rd = RD(v);

	vio_pages_free(rd->pg, 2);
	if (rd->timer_gcb != NULL) {
		timer_stop(rd);
		udi_cb_free(rd->timer_gcb);
		rd->timer_gcb = NULL;
	}
}

const vio_driver_t vio_driver = {
	VIRTIO_ID_CONSOLE, "vioserial",
	(1UL << VIRTIO_F_EVENT_IDX), 0,
	2, { VS_N_BUF, VS_N_SLOT, 0 },
	VS_OPS_INTR, VS_CB_INTR_ATTACH, VS_CB_INTR_EVENT, VS_CB_INTR_DETACH,
	VS_CB_GCB,
	vs_start, NULL, vs_queue_intr, vs_config_changed, vs_release
};

/* ---- udi_x_serial provider ops ------------------------------------------- */

/* (udi_channel_op_abort is not acted on: the operation runs its course) */
static void
vs_ser_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
vs_rx_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	vs_rdata_t *rd = ((vs_chan_t *)gcb->context)->rdata;
	udi_x_serial_bind_cb_t *b = UDI_MCB(gcb, udi_x_serial_bind_cb_t);

	if (new_cb != NULL) {
		new_cb->context = gcb->context;
		rd->rx_free[rd->n_rx_free++] =
			UDI_MCB(new_cb, udi_x_serial_data_cb_t);
		rd->n_rx++;
	}
	if (rd->n_rx < VS_N_RX) {
		udi_cb_alloc(vs_rx_got, gcb, VS_CB_RX, rd->child_chan);
		return;
	}
	rd->st_rx = rd->st_tx = 0;
	rd->child = C_BOUND;
	b->meta_version = UDI_X_SERIAL_VERSION;
	b->max_req = VS_TXQ;
	b->n_ind = VS_N_RX;
	b->instance_flags = UDI_X_INST_REMOVABLE;
	b->kind = UDI_X_SERIAL_KIND_VIRTUAL;
	b->type = UDI_X_SERIAL_TYPE_OTHER;
	b->caps = 0;
	b->fifo_size = VS_N_SLOT * UDI_X_SERIAL_DATA_MAX;
	b->max_xfer = UDI_X_SERIAL_DATA_MAX;
	b->max_baud = b->min_baud = 0;		/* no line */
	udi_x_serial_bind_ack(b, UDI_OK);
	rx_flush(rd);
}

static void
vs_ser_bind_req(udi_x_serial_bind_cb_t *cb)
{
	vs_chan_t *ch = UDI_GCB(cb)->context;
	vs_rdata_t *rd = ch->rdata;

	if (cb->meta_version != UDI_X_SERIAL_VERSION) {
		cb->meta_version = UDI_X_SERIAL_VERSION;
		udi_x_serial_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (!rd->v.running || rd->failed || rd->child != C_NONE ||
	    rd->devmgmt_wait != NULL || rd->v.unbind_mgmt != NULL ||
	    ch->child_ID != 0) {
		udi_x_serial_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child = C_BINDING;
	rd->child_chan = UDI_GCB(cb)->channel;
	rd->n_rx = rd->n_rx_free = 0;
	vs_rx_got(UDI_GCB(cb), NULL);
}

/* unbinding ends once every rx cb is back */
static void
child_unbind_try(vs_rdata_t *rd)
{
	udi_x_serial_bind_cb_t *cb = rd->child_unbind;
	udi_mgmt_cb_t *m = rd->devmgmt_wait;

	if (rd->n_rx_free < rd->n_rx)
		return;
	while (rd->n_rx_free > 0)
		udi_cb_free(UDI_GCB(rd->rx_free[--rd->n_rx_free]));
	rd->n_rx = 0;
	rd->child_unbind = NULL;
	rd->child = C_NONE;
	udi_x_serial_unbind_ack(cb);
	if (m != NULL) {
		rd->devmgmt_wait = NULL;
		vio_teardown(&rd->v, m);
	}
}

static void
vs_ser_unbind_req(udi_x_serial_bind_cb_t *cb)
{
	vs_rdata_t *rd = CHAN_RD(cb);
	udi_x_serial_data_cb_t *d;
	int i;

	if (rd->child != C_BOUND) {
		udi_x_serial_unbind_ack(cb);
		return;
	}
	rd->child = C_UNBINDING;
	rd->child_unbind = cb;
	/* the device may keep its slots for as long as its reader stalls */
	for (i = 0; i < VS_N_SLOT; i++)
		if ((d = rd->slot[i].cb) != NULL) {
			rd->slot[i].cb = NULL;
			tx_ack(rd, d, d->count, UDI_STAT_TERMINATED);
		}
	txq_abort(rd, UDI_STAT_TERMINATED);
	drain_all(rd, UDI_STAT_TERMINATED);
	child_unbind_try(rd);
}

static void
vs_ser_ctrl_req(udi_x_serial_ctrl_cb_t *cb)
{
	vs_rdata_t *rd = CHAN_RD(cb);

	if (rd->child != C_BOUND) {
		ctrl_ack(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	if (rd->failed) {
		ctrl_ack(cb, UDI_STAT_NOT_RESPONDING);
		return;
	}
	switch (cb->op) {
	case UDI_X_SERIAL_CTRL_FLUSH:
		if (cb->arg & ~(udi_ubit32_t)(UDI_X_SERIAL_FLUSH_RX |
					      UDI_X_SERIAL_FLUSH_TX)) {
			ctrl_ack(cb, UDI_STAT_INVALID_STATE);
			return;
		}
		if (cb->arg & UDI_X_SERIAL_FLUSH_RX) {
			while (rd->f_n > 0)
				rx_pop(rd);
			rx_post(rd);
		}
		if (cb->arg & UDI_X_SERIAL_FLUSH_TX) {
			txq_abort(rd, UDI_STAT_ABORTED);
			drain_all(rd, UDI_STAT_ABORTED);
		}
		ctrl_ack(cb, UDI_OK);
		return;
	case UDI_X_SERIAL_CTRL_DRAIN:
		if (rd->d_n == UDI_X_SERIAL_CTRL_MAX) {
			ctrl_ack(cb, UDI_STAT_BUSY);
			return;
		}
		rd->drain[(rd->d_head + rd->d_n) % UDI_X_SERIAL_CTRL_MAX] = cb;
		if (rd->d_n++ == 0)
			drain_arm(rd);
		drain_check(rd);
		return;
	default:
		ctrl_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
}

static void
vs_ser_tx_req(udi_x_serial_data_cb_t *cb)
{
	vs_rdata_t *rd = CHAN_RD(cb);
	udi_status_t st = UDI_OK;

	if (rd->child != C_BOUND || cb->count > UDI_X_SERIAL_DATA_MAX)
		st = UDI_STAT_INVALID_STATE;
	else if (rd->failed)
		st = UDI_STAT_NOT_RESPONDING;
	else if (rd->n_tx == VS_TXQ)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK || cb->count == 0) {
		cb->count = 0;
		udi_x_serial_tx_ack(cb, st);
		return;
	}
	rd->n_tx++;
	rd->txq[(rd->t_head + rd->t_n) % VS_TXQ] = cb;
	rd->t_n++;
	tx_start(rd);
}

static void
vs_ser_rx_res(udi_x_serial_data_cb_t *cb)
{
	vs_rdata_t *rd = CHAN_RD(cb);

	rd->rx_free[rd->n_rx_free++] = cb;
	if (rd->child == C_UNBINDING)
		child_unbind_try(rd);
	else
		rx_flush(rd);
}

static void
vs_ser_info_req(udi_x_serial_info_cb_t *cb)
{
	vs_rdata_t *rd = CHAN_RD(cb);

	cb->rx_bytes = rd->st_rx;
	cb->tx_bytes = rd->st_tx;
	/* the port has no line errors, and nothing is ever dropped */
	cb->overruns = cb->sw_overruns = 0;
	cb->parity_errs = cb->framing_errs = cb->breaks = 0;
	cb->cts = cb->dsr = cb->rng = cb->dcd = 0;
	udi_x_serial_info_ack(cb, rd->child != C_BOUND ? UDI_STAT_INVALID_STATE :
			      rd->failed ? UDI_STAT_NOT_RESPONDING : UDI_OK);
}

/* ---- enumeration and management ------------------------------------------ */

static void
attrstr(udi_instance_attr_list_t *a, const char *name, const char *s)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, s);
	a->attr_length = (udi_ubit8_t)(udi_strlen(s) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
vs_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	vs_rdata_t *rd = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->v.running || rd->failed) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		attrstr(&cb->attr_list[0], "identifier", "virtio-console");
		attrstr(&cb->attr_list[1], "address_locator", "0");
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, VS_OPS_SER);
		return;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:
		if (rd->enum_new != NULL) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
			return;
		}
		rd->enum_new = cb;
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

static void
vs_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
vs_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	vs_rdata_t *rd = UDI_GCB(cb)->context;
	udi_enumerate_cb_t *e = rd->enum_new;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->devmgmt_wait != NULL ||
	    rd->v.unbind_mgmt != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	if (e != NULL) {
		rd->enum_new = NULL;
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	}
	if (rd->child != C_NONE) {
		rd->devmgmt_wait = cb;
		return;
	}
	vio_teardown(&rd->v, cb);
}

static void
vs_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables --------------------------------------------------------- */

static udi_mgmt_ops_t vs_mgmt_ops = {
	vs_usage_ind,
	vs_enumerate_req,
	vs_devmgmt_req,
	vs_final_cleanup_req
};

static udi_x_serial_provider_ops_t vs_ser_ops = {
	vs_ser_channel_event_ind,
	vs_ser_bind_req,
	vs_ser_unbind_req,
	vs_ser_ctrl_req,
	vs_ser_tx_req,
	vs_ser_rx_res,
	vs_ser_info_req
};

static const udi_ubit8_t vs_flags[8] = { 0 };

static udi_primary_init_t vs_primary_init = {
	&vs_mgmt_ops,
	vs_flags,
	0,
	2,			/* enumeration attr list length */
	sizeof (vs_rdata_t),
	0,
	0
};

static udi_ops_init_t vs_ops_init_list[] = {
	{ VS_OPS_DEV, VS_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vio_bus_device_ops, vs_flags },
	{ VS_OPS_SER, VS_META_SER, UDI_X_SERIAL_PROVIDER_OPS_NUM,
	  sizeof (vs_chan_t), (udi_ops_vector_t *)&vs_ser_ops, vs_flags },
	{ VS_OPS_INTR, VS_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vio_intr_handler_ops, vs_flags },
	{ 0, 0, 0, 0, NULL, NULL }
};

static udi_cb_init_t vs_cb_init_list[] = {
	{ VS_CB_BUS_BIND, VS_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ VS_CB_INTR_ATTACH, VS_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0,
	  NULL },
	{ VS_CB_INTR_EVENT, VS_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ VS_CB_INTR_DETACH, VS_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,
	  NULL },
	{ VS_CB_RX, VS_META_SER, UDI_X_SERIAL_DATA_CB_NUM, 0, 0, NULL },
	{ 0, 0, 0, 0, 0, NULL }
};

static udi_gcb_init_t vs_gcb_init_list[] = {
	{ VS_CB_GCB, 0 },
	{ 0, 0 }
};

udi_init_t udi_init_info = {
	&vs_primary_init,
	NULL,
	vs_ops_init_list,
	vs_cb_init_list,
	vs_gcb_init_list,
	NULL
};
