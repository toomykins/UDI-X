/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_vioserial/vioserial.c -- UDI driver for the virtio console
 * device (OASIS VIRTIO 1.2 section 5.3) over virtio-PCI, a udi_x_serial
 * provider of KIND_VIRTUAL with one child per port.  The transport,
 * initialisation and virtqueues are the shared library in drivers/virtio.
 * Strict ISO C90, one region.
 *
 * Ports.  With VIRTIO_CONSOLE_F_MULTIPORT the device announces its ports
 * in control messages, at the start and whenever one is plugged in, and
 * each has a receive and a transmit queue.  Ports 0 to VS_N_PORT - 1 are
 * served, any other is refused.  A port is brought up alone: memory,
 * PORT_READY, then the device's answers (console or not, name, open), and
 * only then is it enumerated.  An unplugged port is reported REMOVED, and
 * one plugged in with the same number waits until the old child has gone.
 * The memory of a port stays until the driver unbinds, as the device
 * keeps the buffers in its queues.  Without MULTIPORT there is port 0, a
 * console, and no control queue.  F_SIZE and F_EMERG_WRITE are not
 * negotiated and the device configuration is not read.
 *
 * The port is a byte stream without a line: the baud range is 0, and
 * requests about line settings, break or flow characters are
 * NOT_SUPPORTED.  FLUSH, DRAIN and info_req work.  A console port has no
 * modem lines either (caps 0).  Any other port has CAP_MODEM: DCD says
 * that the host has its end open, and DTR opens and closes ours
 * (PORT_OPEN).  RTS is only remembered.
 *
 * Transmit: a tx_req is copied to a slot of the transmit page and acked
 * when the device returns the slot.  Requests beyond VS_N_FLY wait in
 * txq, and all of them do while the host has its end closed, as the
 * device drops what it gets then.  What the device holds cannot be taken
 * back: FLUSH TX aborts only what waits in txq, and an unbind answers a
 * request in a slot TERMINATED with its full count, leaving the slot to
 * the device.  When the host closes its end, QEMU keeps the buffer it was
 * working on until the next reset.  Such a slot is lost, its request is
 * ABORTED, and VS_N_SLOT leaves room for some of them.
 *
 * Receive: the device gets buffers from the first client bind on.  One it
 * has filled is returned to it only once a client took all of its bytes,
 * so a slow client stops the sender and nothing is dropped.  Bytes nobody
 * took before an unbind go to the next client.  A DCD change is reported
 * after the bytes that came before it.  The device does not say how its
 * queues were ordered: if the host has already opened the port again when
 * the driver sees it closed, the new bytes at hand count as old ones.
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

/* features and control messages (5.3.3, 5.3.6.2) */
#define VS_F_MULTIPORT	1

#define VS_MSG_SIZE	8	/* le32 port, le16 event, le16 value */
#define VS_DEVICE_READY	0	/* ours */
#define VS_PORT_ADD	1
#define VS_PORT_REMOVE	2
#define VS_PORT_READY	3	/* ours */
#define VS_CONSOLE_PORT	4
#define VS_RESIZE	5
#define VS_PORT_OPEN	6	/* both ways */
#define VS_PORT_NAME	7	/* the name follows */

/* queues (5.3.2) */
#define VS_N_PORT	8	/* (VIO_MAX_VQ - 2) / 2 */
#define VS_VQ_RX(id)	((id) == 0 ? 0 : 2 * (id) + 2)
#define VS_VQ_TX(id)	(VS_VQ_RX(id) + 1)
#define VS_VQ_CRX	2
#define VS_VQ_CTX	3

#define VS_N_BUF	8	/* receive buffers, one page in all */
#define VS_BUF_SIZE	(VIO_PAGE / VS_N_BUF)
#define VS_N_SLOT	(VIO_PAGE / UDI_X_SERIAL_DATA_MAX)
#define VS_N_FLY	16	/* tx_reqs the device holds */
#define VS_TXQ		32	/* tx_reqs outstanding (max_req) */
#define VS_N_RX		4	/* rx cbs we own */

/* QEMU loses a message when there is no buffer for it.  The largest burst
 * is one ADD per port, 31 by default. */
#define VS_N_CBUF	32
#define VS_CBUF_SIZE	(VIO_PAGE / VS_N_CBUF)

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;	/* the port number */
} vs_chan_t;

enum { B_IDLE, B_POSTED, B_FILLED };

typedef struct {
	udi_ubit8_t	state;
	udi_ubit16_t	len, off;	/* B_FILLED: bytes, and those taken */
} vs_buf_t;

enum { S_FREE, S_BUSY, S_LOST };	/* the device has the last two */

typedef struct {
	udi_ubit8_t	state;
	udi_x_serial_data_cb_t *cb;	/* NULL: its client has gone */
} vs_slot_t;

enum { C_NONE, C_BINDING, C_BOUND, C_UNBINDING };

enum {
	P_IDLE,		/* no such port at present */
	P_STARTING,	/* PORT_READY not returned yet */
	P_LIVE,
	P_GONE		/* unplugged, the child not released yet */
};

typedef struct vs_rdata vs_rdata_t;

typedef struct {
	vs_rdata_t	*rd;
	udi_ubit8_t	id;
	udi_ubit8_t	state;
	udi_boolean_t	stale;		/* unplugged while P_STARTING */
	udi_boolean_t	reported, removed;	/* to the MA */
	vio_page_t	pg[2];		/* receive, transmit */
	udi_cb_t	*timer_gcb;

	/* what the device said */
	udi_boolean_t	console;
	udi_boolean_t	host_open;
	char		name[UDI_MAX_ATTR_SIZE];

	/* modem lines */
	udi_ubit8_t	mcr;		/* DTR and RTS */
	udi_boolean_t	open_sent;	/* the last PORT_OPEN */
	udi_boolean_t	m_due;		/* a DCD change to report, once the */
	udi_ubit8_t	m_after;	/* first m_after of filled[] are taken */

	/* child */
	int		child;
	udi_channel_t	child_chan;
	udi_x_serial_bind_cb_t *child_unbind;

	/* receive */
	vs_buf_t	buf[VS_N_BUF];
	udi_ubit8_t	filled[VS_N_BUF];	/* buf[] indices, in order */
	udi_ubit8_t	f_head, f_n;
	udi_x_serial_data_cb_t *rx_free[VS_N_RX];
	int		n_rx, n_rx_free;
	udi_boolean_t	pend_gone;	/* RX_GONE still to be said */

	/* transmit */
	vs_slot_t	slot[VS_N_SLOT];
	int		n_busy;		/* S_BUSY */
	udi_x_serial_data_cb_t *txq[VS_TXQ];
	int		t_head, t_n;
	int		n_tx;		/* tx_reqs not acked */

	/* DRAIN requests, the first one's timeout running */
	udi_x_serial_ctrl_cb_t *drain[UDI_X_SERIAL_CTRL_MAX];
	int		d_head, d_n;
	udi_boolean_t	timing;

	udi_ubit32_t	st_rx, st_tx, st_dcd;	/* since the bind */
} vs_port_t;

/* one allocation within UDI_MIN_ALLOC_LIMIT (4000) */
typedef char vs_port_fits[sizeof (vs_port_t) <= 4000 ? 1 : -1];

/* a message to the device */
typedef struct {
	udi_boolean_t	busy;
	vs_port_t	*ready;		/* PORT_READY for this port */
} vs_msg_t;

struct vs_rdata {
	vio_dev_t	v;		/* first: the library's */

	udi_boolean_t	multi;		/* MULTIPORT negotiated */
	udi_ubit8_t	n_port;		/* ports with queues */
	udi_ubit32_t	present;	/* ports the device has, by bit */
	vs_port_t	*port[VS_N_PORT];	/* kept once allocated */
	vs_port_t	*making;	/* the port being brought up */
	udi_boolean_t	allocating;	/* its memory is not here yet */
	udi_ubit8_t	make_id;

	vio_page_t	ctl[2];		/* receive, transmit */
	udi_ubit8_t	cbuf[VS_N_CBUF];	/* only their addresses: cookies */
	vs_msg_t	msg[VS_N_CBUF];

	udi_boolean_t	closing;	/* asked to unbind */
	udi_mgmt_cb_t	*devmgmt_wait;	/* waits for the children to go */
	udi_enumerate_cb_t *enum_new;
	udi_ubit8_t	enum_pos;
	udi_boolean_t	enum_scan;	/* START to DONE: every port */
	udi_boolean_t	failed;		/* the device is gone or broken */
};

#define RD(v)	((vs_rdata_t *)(v))
#define VQ(p, dir)	(&(p)->rd->v.vq[VS_VQ_##dir((p)->id)])
#define DEAD(p)	((p)->rd->failed || (p)->state != P_LIVE)

/* A channel exists only for a port that was enumerated, and those stay. */
static vs_port_t *
cb_port(udi_cb_t *gcb)
{
	vs_chan_t *ch = gcb->context;

	return RD(ch->rdata)->port[ch->child_ID];
}

static void child_unbind_try(vs_port_t *p);
static void rx_collect(vs_port_t *p);
static void rx_flush(vs_port_t *p);
static void ports_next(vs_rdata_t *rd);

/* ---- transmit ------------------------------------------------------------ */

static void
tx_ack(vs_port_t *p, udi_x_serial_data_cb_t *cb, udi_ubit8_t count,
       udi_status_t st)
{
	p->n_tx--;
	cb->count = count;
	udi_x_serial_tx_ack(cb, st);
}

/* everything still in txq is answered: none of it was sent */
static void
txq_abort(vs_port_t *p, udi_status_t st)
{
	udi_x_serial_data_cb_t *cb;

	while (p->t_n > 0) {
		cb = p->txq[p->t_head];
		p->t_head = (p->t_head + 1) % VS_TXQ;
		p->t_n--;
		tx_ack(p, cb, 0, st);
	}
}

/* give the device what waits, as far as it may have it */
static void
tx_start(vs_port_t *p)
{
	udi_x_serial_data_cb_t *cb;
	vio_seg_t seg;
	int i;

	if (DEAD(p) || !(p->console || p->host_open))
		return;
	for (i = 0; i < VS_N_SLOT && p->t_n > 0 && p->n_busy < VS_N_FLY; i++) {
		if (p->slot[i].state != S_FREE)
			continue;
		cb = p->txq[p->t_head];
		seg.bus = p->pg[1].bus + (udi_ubit32_t)i * UDI_X_SERIAL_DATA_MAX;
		seg.len = cb->count;
		seg.dev_writes = 0;
		udi_memcpy((udi_ubit8_t *)p->pg[1].va +
			   i * UDI_X_SERIAL_DATA_MAX, cb->data, cb->count);
		if (!vio_vq_add(VQ(p, TX), &seg, 1, &p->slot[i]))
			break;		/* a shorter queue */
		p->slot[i].state = S_BUSY;
		p->slot[i].cb = cb;
		p->n_busy++;
		p->t_head = (p->t_head + 1) % VS_TXQ;
		p->t_n--;
	}
	vio_vq_publish(&p->rd->v, VQ(p, TX));
}

/* what the device has sent */
static void
tx_collect(vs_port_t *p)
{
	udi_x_serial_data_cb_t *cb;
	vs_slot_t *s;

	while ((s = vio_vq_used(&p->rd->v, VQ(p, TX), NULL)) != NULL) {
		cb = s->cb;
		s->cb = NULL;
		if (s->state == S_BUSY)
			p->n_busy--;
		s->state = S_FREE;
		if (cb != NULL) {
			p->st_tx += cb->count;
			tx_ack(p, cb, cb->count, UDI_OK);
		}
	}
}

/* The host's end was closed or unplugged: the device has returned what it
 * dropped, and what it still has does not come back or not soon. */
static void
tx_lose(vs_port_t *p, udi_status_t st)
{
	udi_x_serial_data_cb_t *cb;
	int i, n = p->n_busy;

	for (i = 0; i < VS_N_SLOT; i++) {
		if (p->slot[i].state != S_BUSY)
			continue;
		p->slot[i].state = S_LOST;
		p->n_busy--;
		if ((cb = p->slot[i].cb) != NULL) {
			p->slot[i].cb = NULL;
			tx_ack(p, cb, 0, st);
		}
	}
	if (n != 0)
		udi_debug_printf("vioserial: port %d: the device kept %d "
				 "buffer(s)\n", (int)p->id, n);
}

/* ---- DRAIN --------------------------------------------------------------- */

static udi_ubit8_t
modem_now(vs_port_t *p)
{
	if (p->console)
		return 0;		/* no modem lines */
	return (udi_ubit8_t)(p->mcr | (p->host_open ? UDI_X_SERIAL_DCD : 0));
}

static void
ctrl_ack(vs_port_t *p, udi_x_serial_ctrl_cb_t *cb, udi_status_t st)
{
	cb->modem = modem_now(p);
	udi_x_serial_ctrl_ack(cb, st);
}

static void
timer_stop(vs_port_t *p)
{
	if (p->timing) {
		p->timing = FALSE;
		udi_timer_cancel(p->timer_gcb);
	}
}

static void drain_timeout(udi_cb_t *gcb);

/* the first DRAIN's timeout */
static void
drain_arm(vs_port_t *p)
{
	udi_ubit32_t ms;
	udi_time_t t;

	if (p->d_n == 0 || (ms = p->drain[p->d_head]->arg) == 0)
		return;
	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	p->timing = TRUE;
	udi_timer_start(drain_timeout, p->timer_gcb, t);
}

/* the first DRAIN is over */
static void
drain_done(vs_port_t *p, udi_status_t st)
{
	udi_x_serial_ctrl_cb_t *cb = p->drain[p->d_head];

	timer_stop(p);
	p->d_head = (p->d_head + 1) % UDI_X_SERIAL_CTRL_MAX;
	p->d_n--;
	ctrl_ack(p, cb, st);
	drain_arm(p);
}

static void
drain_timeout(udi_cb_t *gcb)
{
	vs_port_t *p = gcb->context;

	p->timing = FALSE;
	if (p->d_n > 0)
		drain_done(p, UDI_STAT_TIMEOUT);
}

static void
drain_all(vs_port_t *p, udi_status_t st)
{
	while (p->d_n > 0)
		drain_done(p, st);
}

static void
drain_check(vs_port_t *p)
{
	if (p->t_n == 0 && p->n_busy == 0)
		drain_all(p, UDI_OK);
}

/* ---- receive ------------------------------------------------------------- */

static void
rx_post(vs_port_t *p)
{
	vio_seg_t seg;
	int i;

	if (DEAD(p))
		return;
	for (i = 0; i < VS_N_BUF; i++) {
		if (p->buf[i].state != B_IDLE)
			continue;
		seg.bus = p->pg[0].bus + (udi_ubit32_t)i * VS_BUF_SIZE;
		seg.len = VS_BUF_SIZE;
		seg.dev_writes = 1;
		if (!vio_vq_add(VQ(p, RX), &seg, 1, &p->buf[i]))
			break;		/* a queue shorter than VS_N_BUF */
		p->buf[i].state = B_POSTED;
	}
	vio_vq_publish(&p->rd->v, VQ(p, RX));
}

/* what the device has received; for nobody if there is no such port */
static void
rx_collect(vs_port_t *p)
{
	vio_dev_t *v = &p->rd->v;
	udi_ubit32_t n = 0;
	vs_buf_t *b;

	while ((b = vio_vq_used(v, VQ(p, RX), &n)) != NULL) {
		if (n > VS_BUF_SIZE) {
			udi_debug_printf("vioserial: %u bytes in a buffer of %u\n",
					 (unsigned)n, (unsigned)VS_BUF_SIZE);
			v->broken = TRUE;
			return;
		}
		if (p->state != P_LIVE) {
			b->state = B_IDLE;
			continue;
		}
		b->state = B_FILLED;
		b->len = (udi_ubit16_t)n;
		b->off = 0;
		p->filled[(p->f_head + p->f_n) % VS_N_BUF] =
			(udi_ubit8_t)(b - p->buf);
		p->f_n++;
	}
}

/* the first filled buffer is used up */
static void
rx_pop(vs_port_t *p)
{
	p->buf[p->filled[p->f_head]].state = B_IDLE;
	p->f_head = (udi_ubit8_t)((p->f_head + 1) % VS_N_BUF);
	p->f_n--;
	if (p->m_after > 0)
		p->m_after--;
}

/* hand received bytes and DCD changes to the client, in order, and the
 * buffers back to the device */
static void
rx_flush(vs_port_t *p)
{
	udi_x_serial_data_cb_t *cb;
	vs_buf_t *b;
	unsigned n, k, i;

	while (p->child == C_BOUND && p->n_rx_free > 0) {
		cb = p->rx_free[p->n_rx_free - 1];
		for (n = 0; n < UDI_X_SERIAL_DATA_MAX && p->f_n > 0 &&
		     !(p->m_due && p->m_after == 0); n += k) {
			i = p->filled[p->f_head];
			b = &p->buf[i];
			k = (unsigned)(b->len - b->off);
			if (k > UDI_X_SERIAL_DATA_MAX - n)
				k = UDI_X_SERIAL_DATA_MAX - n;
			udi_memcpy(cb->data + n, (udi_ubit8_t *)p->pg[0].va +
				   i * VS_BUF_SIZE + b->off, k);
			b->off = (udi_ubit16_t)(b->off + k);
			if (b->off == b->len)
				rx_pop(p);
		}
		cb->flags = 0;
		cb->modem_delta = 0;
		if (p->m_due && p->m_after == 0) {
			p->m_due = FALSE;
			cb->flags = UDI_X_SERIAL_RX_MODEM;
			cb->modem_delta = UDI_X_SERIAL_DCD;
		} else if (n == 0) {
			if (!p->pend_gone)
				break;
			p->pend_gone = FALSE;
			cb->flags = UDI_X_SERIAL_RX_GONE;
		}
		p->n_rx_free--;
		p->st_rx += n;
		cb->count = (udi_ubit8_t)n;
		cb->modem = modem_now(p);
		cb->reserved[0] = cb->reserved[1] = cb->reserved[2] = 0;
		cb->time.sec = cb->time.nsec = 0;	/* unknown */
		udi_x_serial_rx_ind(cb);
	}
	if (p->child == C_BOUND)
		rx_post(p);
}

/* everything the client has with the device is answered, and it hears that
 * the port has gone */
static void
port_fail(vs_port_t *p)
{
	tx_lose(p, UDI_STAT_NOT_RESPONDING);
	txq_abort(p, UDI_STAT_NOT_RESPONDING);
	drain_all(p, UDI_STAT_NOT_RESPONDING);
	p->pend_gone = TRUE;
	rx_flush(p);
}

/* the host opened or closed its end */
static void
host_set(vs_port_t *p, udi_boolean_t open)
{
	if (p->host_open == open)
		return;
	if (!open) {
		/* the bytes sent before, and the buffers dropped now */
		rx_collect(p);
		tx_collect(p);
	}
	p->host_open = open;
	if (p->console)
		return;			/* no lines, and QEMU keeps it open */
	if (!open)
		tx_lose(p, UDI_STAT_ABORTED);
	p->st_dcd++;
	if (p->child == C_BOUND) {
		/* a pulse is reported where the old connection ended */
		if (!open)
			p->m_after = p->f_n;
		else if (!p->m_due)
			p->m_after = 0;
		p->m_due = TRUE;
	}
	rx_flush(p);
	tx_start(p);
	drain_check(p);
}

/* ---- control messages ---------------------------------------------------- */

static udi_boolean_t
ctl_post(vs_rdata_t *rd, int i)
{
	vio_seg_t seg;

	seg.bus = rd->ctl[0].bus + (udi_ubit32_t)i * VS_CBUF_SIZE;
	seg.len = VS_CBUF_SIZE;
	seg.dev_writes = 1;
	return vio_vq_add(&rd->v.vq[VS_VQ_CRX], &seg, 1, &rd->cbuf[i]);
}

/* FALSE: no room now */
static udi_boolean_t
ctl_send(vs_rdata_t *rd, udi_ubit32_t id, unsigned event, unsigned value,
	 vs_port_t *ready)
{
	vio_vq_t *q = &rd->v.vq[VS_VQ_CTX];
	udi_ubit8_t *m;
	vio_seg_t seg;
	int i;

	for (i = 0; i < VS_N_CBUF && rd->msg[i].busy; i++)
		;
	if (i == VS_N_CBUF)
		return FALSE;
	seg.bus = rd->ctl[1].bus + (udi_ubit32_t)i * VS_MSG_SIZE;
	seg.len = VS_MSG_SIZE;
	seg.dev_writes = 0;
	m = (udi_ubit8_t *)rd->ctl[1].va + i * VS_MSG_SIZE;
	vio_put32(m, id);
	vio_put16(m + 4, (udi_ubit16_t)event);
	vio_put16(m + 6, (udi_ubit16_t)value);
	if (!vio_vq_add(q, &seg, 1, &rd->msg[i]))
		return FALSE;
	rd->msg[i].busy = TRUE;
	rd->msg[i].ready = ready;
	vio_vq_publish(&rd->v, q);
	return TRUE;
}

/* tell the device which ports have a reader */
static void
ctl_pump(vs_rdata_t *rd)
{
	udi_boolean_t open;
	vs_port_t *p;
	int i;

	if (!rd->multi || !rd->v.running || rd->failed)
		return;
	for (i = 0; i < rd->n_port; i++) {
		if ((p = rd->port[i]) == NULL || p->state != P_LIVE)
			continue;
		open = (p->mcr & UDI_X_SERIAL_DTR) != 0;
		if (open == p->open_sent)
			continue;
		if (!ctl_send(rd, p->id, VS_PORT_OPEN, open, NULL))
			return;		/* when a message comes back */
		p->open_sent = open;
	}
}

/* PORT_NAME: text of n bytes, perhaps cut off, perhaps ended by a zero */
static void
set_name(vs_port_t *p, const udi_ubit8_t *text, udi_ubit32_t n)
{
	udi_ubit32_t i, max = sizeof p->name - 1;

	for (i = 0; i < n && i < max && text[i] != 0; i++)
		p->name[i] = (char)(text[i] < 0x20 || text[i] == 0x7F ? '?' :
				    text[i]);
	if (i < n && text[i] != 0)	/* cut: not inside a UTF-8 character */
		while (i > 0 && (text[i] & 0xC0) == 0x80)
			i--;
	p->name[i] = '\0';
}

static void
ctl_message(vs_rdata_t *rd, const udi_ubit8_t *m, udi_ubit32_t n)
{
	udi_ubit32_t id = vio_le32(m);
	udi_ubit16_t event = vio_le16(m + 4), value = vio_le16(m + 6);
	vs_port_t *p;

	if (id >= rd->n_port) {
		if (event == VS_PORT_ADD) {
			udi_debug_printf("vioserial: port %u refused, only %d "
					 "are served\n", (unsigned)id,
					 (int)rd->n_port);
			(void)ctl_send(rd, id, VS_PORT_READY, 0, NULL);
		}
		return;
	}
	p = rd->port[id];
	if (event == VS_PORT_ADD) {
		rd->present |= (udi_ubit32_t)1 << id;
		return;				/* ports_next goes on */
	}
	if (event == VS_PORT_REMOVE)
		rd->present &= ~((udi_ubit32_t)1 << id);
	if (p == NULL || (p->state != P_STARTING && p->state != P_LIVE))
		return;
	switch (event) {
	case VS_PORT_REMOVE:
		if (p->state == P_STARTING) {
			p->stale = TRUE;
			return;
		}
		rx_collect(p);			/* its last bytes */
		tx_collect(p);
		p->state = P_GONE;
		p->host_open = FALSE;
		port_fail(p);
		return;
	case VS_CONSOLE_PORT:
		p->console = value != 0;
		return;
	case VS_PORT_OPEN:
		host_set(p, value != 0);
		return;
	case VS_PORT_NAME:
		set_name(p, m + VS_MSG_SIZE, n - VS_MSG_SIZE);
		return;
	default:				/* RESIZE */
		return;
	}
}

static void
port_up(vs_rdata_t *rd, vs_port_t *p)
{
	rd->making = NULL;
	if (p->stale) {
		p->state = P_IDLE;
		return;
	}
	p->state = P_LIVE;
	udi_debug_printf("vioserial: port %d is a %s, host %s\n", (int)p->id,
			 p->console ? "console" : "serial port",
			 p->host_open ? "open" : "closed");
	if (p->name[0] != '\0')
		udi_debug_printf("vioserial: port %d is named %s\n",
				 (int)p->id, p->name);
}

static void
ctl_collect(vs_rdata_t *rd)
{
	vio_vq_t *q = &rd->v.vq[VS_VQ_CRX];
	vs_port_t *up = NULL;
	udi_ubit32_t n = 0;
	udi_ubit8_t *c;
	vs_msg_t *t;

	/* The device answers PORT_READY before it returns the message, so
	 * first see that it has, then take the answers. */
	while ((t = vio_vq_used(&rd->v, &rd->v.vq[VS_VQ_CTX], NULL)) != NULL) {
		t->busy = FALSE;
		if (t->ready != NULL)
			up = t->ready;
	}
	while ((c = vio_vq_used(&rd->v, q, &n)) != NULL) {
		/* For a name that did not fit QEMU says how long it was. */
		if (n > VS_CBUF_SIZE)
			n = VS_CBUF_SIZE;
		if (n >= VS_MSG_SIZE)
			ctl_message(rd, (udi_ubit8_t *)rd->ctl[0].va +
				    (c - rd->cbuf) * VS_CBUF_SIZE, n);
		(void)ctl_post(rd, (int)(c - rd->cbuf));
	}
	vio_vq_publish(&rd->v, q);
	if (up != NULL)
		port_up(rd, up);
}

/* ---- enumeration --------------------------------------------------------- */

static void
attrstr(udi_instance_attr_list_t *a, const char *name, const char *s)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, s);
	a->attr_length = (udi_ubit8_t)(udi_strlen(s) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
enum_port(vs_port_t *p, udi_enumerate_cb_t *cb)
{
	char id[4];

	p->reported = TRUE;
	udi_snprintf(id, sizeof id, "%u", (unsigned)p->id);
	attrstr(&cb->attr_list[0], "identifier", p->console ?
		"virtio-console" : "virtio-serial");
	attrstr(&cb->attr_list[1], "address_locator", id);
	cb->attr_valid_length = 2;
	if (p->name[0] != '\0') {
		attrstr(&cb->attr_list[2], "serial_name", p->name);
		cb->attr_valid_length = 3;
	}
	cb->child_ID = p->id;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, VS_OPS_SER);
}

/* answer the waiting ENUMERATE_NEW if a port came or went */
static void
enum_notify(vs_rdata_t *rd)
{
	udi_enumerate_cb_t *cb = rd->enum_new;
	vs_port_t *p;
	int i;

	if (cb == NULL || rd->failed)
		return;
	for (i = 0; i < rd->n_port; i++) {
		if ((p = rd->port[i]) == NULL)
			continue;
		if (p->state == P_GONE && !p->reported)
			p->state = P_IDLE;	/* nobody saw it */
		if (p->state == P_GONE && !p->removed) {
			rd->enum_new = NULL;
			p->removed = TRUE;
			cb->child_ID = p->id;
			cb->attr_valid_length = 0;
			udi_enumerate_ack(cb, UDI_ENUMERATE_REMOVED, 0);
			return;
		}
		if (p->state == P_LIVE && !p->reported) {
			rd->enum_new = NULL;
			enum_port(p, cb);
			return;
		}
	}
}

/* ---- the library's hooks ------------------------------------------------- */

/* the device is gone, or broke the queue rules: nothing completes any more */
static void
dev_failed(vs_rdata_t *rd)
{
	int i;

	if (rd->failed)
		return;
	rd->failed = TRUE;
	udi_debug_printf("vioserial: device %s\n", rd->v.gone ? "gone" : "failed");
	/* (the client of an unplugged port has heard it already) */
	for (i = 0; i < rd->n_port; i++)
		if (rd->port[i] != NULL && rd->port[i]->state == P_LIVE)
			port_fail(rd->port[i]);
}

static void
vs_queue_intr(vio_dev_t *v)
{
	vs_rdata_t *rd = RD(v);
	vs_port_t *p;
	int i;

	if (rd->failed)
		return;
	if (rd->multi)
		ctl_collect(rd);
	for (i = 0; i < rd->n_port; i++) {
		if ((p = rd->port[i]) == NULL)
			continue;
		rx_collect(p);
		tx_collect(p);
		if (v->broken)			/* here or in vio_vq_used */
			break;
		rx_flush(p);
		tx_start(p);
		drain_check(p);
	}
	if (v->broken) {
		dev_failed(rd);
		return;
	}
	ctl_pump(rd);
	enum_notify(rd);
	ports_next(rd);
}

static void
vs_config_changed(vio_dev_t *v)
{
	if (v->gone || v->broken)
		dev_failed(RD(v));
}

/* DRIVER_OK is set: ask for the ports */
static void
vs_running(vio_dev_t *v)
{
	vs_rdata_t *rd = RD(v);
	int i;

	if (!rd->multi || rd->closing)
		return;
	for (i = 0; i < VS_N_CBUF; i++)
		if (!ctl_post(rd, i))
			break;		/* a shorter queue */
	vio_vq_publish(v, &v->vq[VS_VQ_CRX]);
	(void)ctl_send(rd, 0xFFFFFFFFUL, VS_DEVICE_READY, 1, NULL);
}

/* ---- bringing a port up -------------------------------------------------- */

static void
teardown_try(vs_rdata_t *rd)
{
	udi_mgmt_cb_t *m = rd->devmgmt_wait;
	int i;

	if (m == NULL || rd->allocating)
		return;
	for (i = 0; i < rd->n_port; i++)
		if (rd->port[i] != NULL && rd->port[i]->child != C_NONE)
			return;
	rd->devmgmt_wait = NULL;
	vio_teardown(&rd->v, m);
}

/* a port without MULTIPORT is there already, any other says PORT_READY */
static void
port_start(vs_port_t *p)
{
	vs_rdata_t *rd = p->rd;

	p->stale = p->reported = p->removed = FALSE;
	p->open_sent = p->pend_gone = p->m_due = FALSE;
	p->mcr = 0;
	p->name[0] = '\0';
	while (p->f_n > 0)		/* the last port's bytes */
		rx_pop(p);
	if (!rd->multi) {
		p->console = p->host_open = TRUE;
		p->state = P_LIVE;
		return;
	}
	p->console = p->host_open = FALSE;
	/* (messages are few: with no room now, the next interrupt retries) */
	if (ctl_send(rd, p->id, VS_PORT_READY, 1, p)) {
		p->state = P_STARTING;
		rd->making = p;
	}
}

static void
port_made(vs_rdata_t *rd, udi_status_t st)
{
	vs_port_t *p = rd->port[rd->make_id];

	rd->allocating = FALSE;
	if (st != UDI_OK) {
		rd->port[rd->make_id] = NULL;
		udi_mem_free(p);
		if (rd->multi) {
			udi_debug_printf("vioserial: no memory for port %d\n",
					 (int)rd->make_id);
			rd->present &= ~((udi_ubit32_t)1 << rd->make_id);
			(void)ctl_send(rd, rd->make_id, VS_PORT_READY, 0, NULL);
		}
	}
	if (!rd->multi) {
		if (st == UDI_OK)
			port_start(p);
		vio_start_done(&rd->v, st);
		return;
	}
	teardown_try(rd);
	ports_next(rd);
}

static void
port_timer(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	vs_rdata_t *rd = gcb->context;
	vs_port_t *p = rd->port[rd->make_id];

	new_cb->context = p;
	p->timer_gcb = new_cb;
	port_made(rd, UDI_OK);
}

static void
port_pages(vio_dev_t *v, udi_status_t st)
{
	if (st != UDI_OK) {
		port_made(RD(v), st);
		return;
	}
	udi_cb_alloc(port_timer, v->d_gcb, VS_CB_GCB, UDI_NULL_CHANNEL);
}

static void
port_mem(udi_cb_t *gcb, void *mem)
{
	vs_rdata_t *rd = gcb->context;
	vs_port_t *p = mem;

	p->rd = rd;
	p->id = rd->make_id;
	rd->port[p->id] = p;
	vio_pages_alloc(&rd->v, p->pg, 2, port_pages);
}

static void
port_alloc(vs_rdata_t *rd, int id)
{
	rd->allocating = TRUE;
	rd->make_id = (udi_ubit8_t)id;
	udi_mem_alloc(port_mem, rd->v.d_gcb, sizeof (vs_port_t), 0);
}

/* bring up the next port that the device has and we do not */
static void
ports_next(vs_rdata_t *rd)
{
	vs_port_t *p;
	int i;

	for (i = 0; i < rd->n_port; i++) {
		if (!rd->multi || rd->making != NULL || rd->allocating ||
		    rd->failed || rd->closing)
			return;
		if (!(rd->present & ((udi_ubit32_t)1 << i)))
			continue;
		p = rd->port[i];
		if (p == NULL)
			port_alloc(rd, i);
		else if (p->state == P_IDLE)
			port_start(p);
	}
}

static void
vs_ctl_got(vio_dev_t *v, udi_status_t st)
{
	if (st != UDI_OK)
		vio_start_done(v, st);
	else if (RD(v)->multi)
		vio_start_done(v, UDI_OK);	/* the ports come later */
	else
		port_alloc(RD(v), 0);
}

static void
vs_start(vio_dev_t *v)
{
	vs_rdata_t *rd = RD(v);

	rd->multi = vio_has(v, VS_F_MULTIPORT) != 0;
	rd->n_port = 1;
	if (rd->multi) {
		if (v->nvq < 4) {
			udi_debug_printf("vioserial: no control queues\n");
			vio_start_done(v, UDI_STAT_NOT_SUPPORTED);
			return;
		}
		rd->n_port = (udi_ubit8_t)(v->nvq / 2 - 1);
	}
	vio_pages_alloc(v, rd->ctl, rd->multi ? 2 : 0, vs_ctl_got);
}

static void
vs_release(vio_dev_t *v)
{
	vs_rdata_t *rd = RD(v);
	vs_port_t *p;
	int i;

	vio_pages_free(rd->ctl, 2);
	for (i = 0; i < rd->n_port; i++) {
		if ((p = rd->port[i]) == NULL)
			continue;
		rd->port[i] = NULL;
		vio_pages_free(p->pg, 2);
		timer_stop(p);
		udi_cb_free(p->timer_gcb);
		udi_mem_free(p);
	}
}

#define VS_OPT(n)	((n) | VIO_VQ_OPTIONAL)

const vio_driver_t vio_driver = {
	VIRTIO_ID_CONSOLE, "vioserial",
	(1UL << VIRTIO_F_EVENT_IDX) | (1UL << VS_F_MULTIPORT), 0,
	VIO_MAX_VQ, {
		VS_N_BUF, VS_N_SLOT, VS_OPT(VS_N_CBUF), VS_OPT(VS_N_CBUF),
		VS_OPT(VS_N_BUF), VS_OPT(VS_N_SLOT),	/* port 1 */
		VS_OPT(VS_N_BUF), VS_OPT(VS_N_SLOT),
		VS_OPT(VS_N_BUF), VS_OPT(VS_N_SLOT),
		VS_OPT(VS_N_BUF), VS_OPT(VS_N_SLOT),
		VS_OPT(VS_N_BUF), VS_OPT(VS_N_SLOT),
		VS_OPT(VS_N_BUF), VS_OPT(VS_N_SLOT),
		VS_OPT(VS_N_BUF), VS_OPT(VS_N_SLOT)
	},
	VS_OPS_INTR, VS_CB_INTR_ATTACH, VS_CB_INTR_EVENT, VS_CB_INTR_DETACH,
	VS_CB_GCB,
	vs_start, vs_running, vs_queue_intr, vs_config_changed, vs_release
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
	vs_port_t *p = cb_port(gcb);
	udi_x_serial_bind_cb_t *b = UDI_MCB(gcb, udi_x_serial_bind_cb_t);

	if (new_cb != NULL) {
		new_cb->context = gcb->context;
		p->rx_free[p->n_rx_free++] =
			UDI_MCB(new_cb, udi_x_serial_data_cb_t);
		p->n_rx++;
	}
	if (p->n_rx < VS_N_RX) {
		udi_cb_alloc(vs_rx_got, gcb, VS_CB_RX, p->child_chan);
		return;
	}
	p->st_rx = p->st_tx = p->st_dcd = 0;
	p->m_due = FALSE;
	p->child = C_BOUND;
	b->meta_version = UDI_X_SERIAL_VERSION;
	b->max_req = VS_TXQ;
	b->n_ind = VS_N_RX;
	b->instance_flags = UDI_X_INST_REMOVABLE;
	b->kind = UDI_X_SERIAL_KIND_VIRTUAL;
	b->type = UDI_X_SERIAL_TYPE_OTHER;
	b->caps = p->console ? 0 : UDI_X_SERIAL_CAP_MODEM;
	b->fifo_size = VS_N_FLY * UDI_X_SERIAL_DATA_MAX;
	b->max_xfer = UDI_X_SERIAL_DATA_MAX;
	b->max_baud = b->min_baud = 0;		/* no line */
	p->mcr = UDI_X_SERIAL_DTR | UDI_X_SERIAL_RTS;
	udi_x_serial_bind_ack(b, UDI_OK);
	rx_flush(p);			/* posts the buffers */
	ctl_pump(p->rd);		/* then the port opens */
}

static void
vs_ser_bind_req(udi_x_serial_bind_cb_t *cb)
{
	vs_port_t *p = cb_port(UDI_GCB(cb));
	vs_rdata_t *rd = p->rd;

	if (cb->meta_version != UDI_X_SERIAL_VERSION) {
		cb->meta_version = UDI_X_SERIAL_VERSION;
		udi_x_serial_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (!rd->v.running || DEAD(p) || p->child != C_NONE || rd->closing) {
		udi_x_serial_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	p->child = C_BINDING;
	p->child_chan = UDI_GCB(cb)->channel;
	p->n_rx = p->n_rx_free = 0;
	vs_rx_got(UDI_GCB(cb), NULL);
}

/* unbinding ends once every rx cb is back */
static void
child_unbind_try(vs_port_t *p)
{
	udi_x_serial_bind_cb_t *cb = p->child_unbind;

	if (p->n_rx_free < p->n_rx)
		return;
	while (p->n_rx_free > 0)
		udi_cb_free(UDI_GCB(p->rx_free[--p->n_rx_free]));
	p->n_rx = 0;
	p->child_unbind = NULL;
	p->child = C_NONE;
	udi_x_serial_unbind_ack(cb);
	teardown_try(p->rd);
}

static void
vs_ser_unbind_req(udi_x_serial_bind_cb_t *cb)
{
	vs_port_t *p = cb_port(UDI_GCB(cb));
	udi_x_serial_data_cb_t *d;
	int i;

	if (p->child != C_BOUND) {
		udi_x_serial_unbind_ack(cb);
		return;
	}
	p->child = C_UNBINDING;
	p->child_unbind = cb;
	/* the device may keep its slots for as long as its reader stalls */
	for (i = 0; i < VS_N_SLOT; i++)
		if ((d = p->slot[i].cb) != NULL) {
			p->slot[i].cb = NULL;
			tx_ack(p, d, d->count, UDI_STAT_TERMINATED);
		}
	txq_abort(p, UDI_STAT_TERMINATED);
	drain_all(p, UDI_STAT_TERMINATED);
	p->mcr = 0;
	ctl_pump(p->rd);
	child_unbind_try(p);
}

static void
vs_ser_ctrl_req(udi_x_serial_ctrl_cb_t *cb)
{
	vs_port_t *p = cb_port(UDI_GCB(cb));
	unsigned mask;

	if (p->child != C_BOUND) {
		ctrl_ack(p, cb, UDI_STAT_INVALID_STATE);
		return;
	}
	if (DEAD(p)) {
		ctrl_ack(p, cb, UDI_STAT_NOT_RESPONDING);
		return;
	}
	switch (cb->op) {
	case UDI_X_SERIAL_CTRL_FLUSH:
		if (cb->arg & ~(udi_ubit32_t)(UDI_X_SERIAL_FLUSH_RX |
					      UDI_X_SERIAL_FLUSH_TX)) {
			ctrl_ack(p, cb, UDI_STAT_INVALID_STATE);
			return;
		}
		if (cb->arg & UDI_X_SERIAL_FLUSH_RX) {
			while (p->f_n > 0)
				rx_pop(p);
			rx_post(p);
		}
		if (cb->arg & UDI_X_SERIAL_FLUSH_TX) {
			txq_abort(p, UDI_STAT_ABORTED);
			drain_all(p, UDI_STAT_ABORTED);
		}
		ctrl_ack(p, cb, UDI_OK);
		return;
	case UDI_X_SERIAL_CTRL_DRAIN:
		if (p->d_n == UDI_X_SERIAL_CTRL_MAX) {
			ctrl_ack(p, cb, UDI_STAT_BUSY);
			return;
		}
		p->drain[(p->d_head + p->d_n) % UDI_X_SERIAL_CTRL_MAX] = cb;
		if (p->d_n++ == 0)
			drain_arm(p);
		drain_check(p);
		return;
	case UDI_X_SERIAL_CTRL_SET_MODEM:
	case UDI_X_SERIAL_CTRL_GET_MODEM:
		if (p->console) {
			ctrl_ack(p, cb, UDI_STAT_NOT_SUPPORTED);
			return;
		}
		if (cb->op == UDI_X_SERIAL_CTRL_SET_MODEM) {
			mask = cb->modem_mask &
			       (UDI_X_SERIAL_DTR | UDI_X_SERIAL_RTS);
			p->mcr = (udi_ubit8_t)((p->mcr & ~mask) |
					       (cb->modem & mask));
			ctl_pump(p->rd);
		}
		ctrl_ack(p, cb, UDI_OK);
		return;
	default:
		ctrl_ack(p, cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
}

static void
vs_ser_tx_req(udi_x_serial_data_cb_t *cb)
{
	vs_port_t *p = cb_port(UDI_GCB(cb));
	udi_status_t st = UDI_OK;

	if (p->child != C_BOUND || cb->count > UDI_X_SERIAL_DATA_MAX)
		st = UDI_STAT_INVALID_STATE;
	else if (DEAD(p))
		st = UDI_STAT_NOT_RESPONDING;
	else if (p->n_tx == VS_TXQ)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK || cb->count == 0) {
		cb->count = 0;
		udi_x_serial_tx_ack(cb, st);
		return;
	}
	p->n_tx++;
	p->txq[(p->t_head + p->t_n) % VS_TXQ] = cb;
	p->t_n++;
	tx_start(p);
}

static void
vs_ser_rx_res(udi_x_serial_data_cb_t *cb)
{
	vs_port_t *p = cb_port(UDI_GCB(cb));

	p->rx_free[p->n_rx_free++] = cb;
	if (p->child == C_UNBINDING)
		child_unbind_try(p);
	else
		rx_flush(p);
}

static void
vs_ser_info_req(udi_x_serial_info_cb_t *cb)
{
	vs_port_t *p = cb_port(UDI_GCB(cb));

	cb->rx_bytes = p->st_rx;
	cb->tx_bytes = p->st_tx;
	/* the port has no line errors, and nothing is ever dropped */
	cb->overruns = cb->sw_overruns = 0;
	cb->parity_errs = cb->framing_errs = cb->breaks = 0;
	cb->cts = cb->dsr = cb->rng = 0;
	cb->dcd = p->st_dcd;
	udi_x_serial_info_ack(cb, p->child != C_BOUND ? UDI_STAT_INVALID_STATE :
			      DEAD(p) ? UDI_STAT_NOT_RESPONDING : UDI_OK);
}

/* ---- enumeration and management ------------------------------------------ */

static void
vs_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	vs_rdata_t *rd = UDI_GCB(cb)->context;
	vs_port_t *p;
	int i;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		rd->enum_scan = TRUE;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		/* after a scan or an ENUMERATE_NEW: the ports not told yet */
		for (i = rd->enum_scan ? rd->enum_pos : 0; i < rd->n_port; i++) {
			p = rd->port[i];
			if (!rd->v.running || p == NULL || DEAD(p) ||
			    (p->reported && !rd->enum_scan))
				continue;
			rd->enum_pos = (udi_ubit8_t)(i + 1);
			enum_port(p, cb);
			return;
		}
		rd->enum_scan = FALSE;
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:
		if (rd->enum_new != NULL || rd->closing) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
			return;
		}
		rd->enum_new = cb;
		enum_notify(rd);
		ports_next(rd);
		return;
	case UDI_ENUMERATE_RELEASE:
		p = cb->child_ID < VS_N_PORT ? rd->port[cb->child_ID] : NULL;
		if (p != NULL && p->state == P_GONE) {
			p->state = P_IDLE;	/* the number is free again */
			ports_next(rd);
		}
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
	if (op != UDI_DMGMT_UNBIND || rd->closing) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->closing = TRUE;
	if (e != NULL) {
		rd->enum_new = NULL;
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	}
	rd->devmgmt_wait = cb;
	teardown_try(rd);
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
	3,			/* enumeration attr list length */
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
