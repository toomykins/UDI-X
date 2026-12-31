/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_xlnx_can/xlnx_can.c -- UDI driver for the CAN controller of Zynq
 * and Zynq UltraScale+ chips ("FIFO") and the CAN FD controller of Versal chips
 * ("FD"), a udi_gio provider with one child. The operations are in
 * ../common/can/can_gio.h. See PROVENANCE.md. One region, strict C90.
 *
 * One trans list runs at a time and pump() picks the next one. Interrupt
 * preprocessing disables the controller's interrupts. L_SERVICE then clears
 * the causes, collects the state and takes one received frame. It repeats while
 * there are frames and room for them, and L_ENABLE enables the interrupts
 * again. Without room the frames stay in the controller, which holds 64, and
 * the interrupt for them stays off.
 *
 * One frame at a time is given to the controller. The FD controller has 32
 * transmit buffers but sends them in the order of their identifiers, and a
 * frame in the other one's FIFO cannot be taken back. Nothing but success ends
 * a transmission, so a timer ends it after a second: the FD controller cancels
 * it, the other one has to be reset and started again.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/platform/plat_dev.h"
#include "../common/can/can_gio.h"
#include "xlnx_can.h"
#include "lists.h"

/* The indices before these are plat_dev.h's. */
#define META_GIO	2
#define OPS_GIO		3
#define CB_GCB		5

#define TX_QUEUE	8	/* WRITEs waiting behind the current one */
#define RX_QUEUE	16	/* READs waiting for a frame */
#define CTL_QUEUE	4	/* START, STOP and STATUS */
#define RING		32	/* received frames without a READ */

#define TICK_NS		10000000UL	/* 10 ms */
#define TX_TICKS	100	/* a frame may take a second */
#define ABORT_TICKS	20	/* and its end 200 ms */

/* ---- state --------------------------------------------------------------- */

/* the trans list that is running */
enum { IO_NONE, IO_PROBE, IO_START, IO_RESTART, IO_STOP, IO_HALT, IO_ENABLE,
       IO_SEND, IO_SERVICE };
/* the frame in c->tx */
enum { TX_WIRE,			/* the controller has it */
       TX_ABORT };		/* the controller is to give it up */
/* a STATUS request: needs fresh registers, waits for them, has them */
enum { FRESH_NO, FRESH_ASKED, FRESH_YES };

typedef struct {
	udi_ubit8_t	size;
	udi_ubit8_t	b[CAN_FD_FRAME_SIZE];
} record_t;

/* requests in order */
typedef struct {
	udi_gio_xfer_cb_t *cb[RX_QUEUE];
	udi_ubit8_t	head, n;
} queue_t;

typedef struct {
	plat_dev_t	dev;		/* first: see plat_dev.h */
	plat_dev_kind_t	kind;
	udi_boolean_t	has_fd;		/* the FD controller */
	udi_ubit32_t	rx_int;		/* its interrupt for received frames */

	udi_cb_t	*timer_gcb;
	record_t	*ring;		/* RING entries */
	udi_ubit8_t	ring_head, ring_n;

	int		io;
	udi_boolean_t	pumping, again;
	udi_boolean_t	timer_on;
	udi_boolean_t	running;	/* bound to the device */

	udi_boolean_t	on;		/* between START and STOP */
	udi_boolean_t	leaving;	/* STOP or unbind has begun */
	udi_boolean_t	bus_off;
	udi_boolean_t	halted;		/* ... and the controller is reset */
	udi_boolean_t	dead;		/* does not answer */
	udi_boolean_t	restart;	/* reset it to be rid of a frame */
	udi_boolean_t	fd, listen;
	udi_ubit32_t	filter_id, filter_mask;

	udi_boolean_t	service;	/* an interrupt was reported */
	udi_boolean_t	irq_off;	/* ... and waits for L_ENABLE */
	udi_boolean_t	rx_held;	/* enabled without that for frames */
	udi_boolean_t	rx_more;	/* frames left in the controller */
	udi_boolean_t	look;		/* run L_CANCEL */

	udi_boolean_t	child_bound;
	udi_gio_bind_cb_t *child_unbind;

	queue_t		txq, rxq, ctlq;
	udi_gio_xfer_cb_t *tx;
	int		tx_state;
	udi_ubit16_t	tx_ticks, abort_ticks;
	udi_boolean_t	delivering;
	udi_gio_xfer_cb_t *copying;	/* a READ in udi_buf_write() */
	int		fresh;
	udi_boolean_t	ctl_copying;	/* the STATUS at the head as well */

	udi_ubit32_t	sr, ecr;	/* as last read */
	udi_ubit32_t	count[CAN_STATUS_SIZE / 4];	/* as CAN_T_* */
	udi_ubit8_t	status[CAN_STATUS_SIZE];
	udi_ubit8_t	rec[CAN_FD_FRAME_SIZE];
} can_t;

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

static void pump(can_t *c);
static void deliver(can_t *c);

static can_t *
can_of(udi_cb_t *gcb)
{
	return ((chan_t *)gcb->context)->rdata;
}

#define MEM(c)	((udi_ubit32_t *)(c)->dev.mem)
#define COUNT(c, field)	((c)->count[(field) / 4]++)

static udi_ubit32_t
get32(const udi_ubit8_t *b)
{
	return (udi_ubit32_t)b[0] | (udi_ubit32_t)b[1] << 8 |
	       (udi_ubit32_t)b[2] << 16 | (udi_ubit32_t)b[3] << 24;
}

static void
put32(udi_ubit8_t *b, udi_ubit32_t v)
{
	b[0] = (udi_ubit8_t)(v & 0xFF);
	b[1] = (udi_ubit8_t)(v >> 8 & 0xFF);
	b[2] = (udi_ubit8_t)(v >> 16 & 0xFF);
	b[3] = (udi_ubit8_t)(v >> 24 & 0xFF);
}

/* ---- queues -------------------------------------------------------------- */

static udi_boolean_t
enqueue(queue_t *q, udi_ubit8_t limit, udi_gio_xfer_cb_t *cb)
{
	if (q->n >= limit)
		return FALSE;
	q->cb[(q->head + q->n) % RX_QUEUE] = cb;
	q->n++;
	return TRUE;
}

static udi_gio_xfer_cb_t *
head(const queue_t *q)
{
	return q->n != 0 ? q->cb[q->head] : NULL;
}

static udi_gio_xfer_cb_t *
dequeue(queue_t *q)
{
	udi_gio_xfer_cb_t *cb = head(q);

	if (cb != NULL) {
		q->head = (udi_ubit8_t)((q->head + 1) % RX_QUEUE);
		q->n--;
	}
	return cb;
}

static void
answer(udi_gio_xfer_cb_t *cb, udi_status_t st)
{
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
}

static void
flush(queue_t *q, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb;

	while ((cb = dequeue(q)) != NULL)
		udi_gio_xfer_nak(cb, st);
}

/* ---- frames -------------------------------------------------------------- */

static const udi_ubit8_t dlc_len[16] = {
	0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64
};

/* Is the record a frame that this controller can send now? */
static udi_status_t
check_record(const can_t *c, const udi_ubit8_t *b, udi_size_t size)
{
	udi_ubit32_t id = get32(b);
	udi_ubit32_t allowed = CAN_ID_REMOTE | CAN_ID_EXTENDED |
		(id & CAN_ID_EXTENDED ? CAN_ID_EXT_MASK : CAN_ID_STD_MASK);
	udi_ubit8_t len = b[CAN_F_LEN], flags = b[CAN_F_FLAGS];
	int i;

	if ((id & ~allowed) != 0 || b[CAN_F_RESERVED] != 0 ||
	    b[CAN_F_RESERVED + 1] != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (flags & CAN_FLAG_FD) {
		if (size != CAN_FD_FRAME_SIZE || (id & CAN_ID_REMOTE) ||
		    (flags & ~(CAN_FLAG_FD | CAN_FLAG_BRS)))
			return UDI_STAT_NOT_UNDERSTOOD;
		for (i = 0; i < 16 && dlc_len[i] != len; i++)
			;
		if (i == 16)
			return UDI_STAT_NOT_UNDERSTOOD;
		return c->fd ? UDI_OK : UDI_STAT_NOT_SUPPORTED;
	}
	return size == CAN_FRAME_SIZE && len <= CAN_MAX_LEN && flags == 0 ?
	       UDI_OK : UDI_STAT_NOT_UNDERSTOOD;
}

/* Lay out the frame of c->tx for L_SEND. */
static void
encode(can_t *c)
{
	udi_ubit32_t *w = &MEM(c)[M_TXFRAME];
	udi_ubit8_t *b = c->rec;
	udi_ubit32_t id, word;
	udi_ubit8_t len, dlc, i;

	udi_memset(b, 0, sizeof c->rec);
	udi_buf_read(c->tx->data_buf, 0, c->tx->data_buf->buf_size, b);
	id = get32(b);
	len = b[CAN_F_LEN];
	for (dlc = 0; dlc_len[dlc] != len; dlc++)
		;
	if (id & CAN_ID_REMOTE)
		len = 0;
	if (id & CAN_ID_EXTENDED) {
		word = (id >> 18 & CAN_ID_STD_MASK) << ID_STD_SHIFT |
		       ID_SRR | ID_IDE | (id & 0x3FFFFUL) << ID_EXT_SHIFT;
		if (id & CAN_ID_REMOTE)
			word |= ID_RTR;
	} else {
		word = (id & CAN_ID_STD_MASK) << ID_STD_SHIFT;
		if (id & CAN_ID_REMOTE)
			word |= ID_SRR;
	}
	w[0] = word;
	w[1] = (udi_ubit32_t)dlc << DLC_SHIFT;
	if (b[CAN_F_FLAGS] & CAN_FLAG_FD)
		w[1] |= DLC_FDF;
	if (b[CAN_F_FLAGS] & CAN_FLAG_BRS)
		w[1] |= DLC_BRS;
	w[2] = w[3] = 0;		/* the FIFO always gets four words */
	for (i = 0; i < len; i++) {
		if (i % 4 == 0)
			w[2 + i / 4] = 0;
		w[2 + i / 4] |= (udi_ubit32_t)b[CAN_F_DATA + i] << (24 - i % 4 * 8);
	}
	MEM(c)[M_TXN] = 2 + (udi_ubit32_t)(len + 3) / 4;
}

/* Put the frame that L_SERVICE has read into the ring, if it is wanted. */
static void
decode(can_t *c)
{
	const udi_ubit32_t *w = &MEM(c)[M_RXFRAME];
	record_t *r = &c->ring[(c->ring_head + c->ring_n) % RING];
	udi_boolean_t fd = c->has_fd && (w[1] & DLC_FDF);
	udi_ubit8_t len = dlc_len[w[1] >> DLC_SHIFT & 0xF], flags = 0, i;
	udi_ubit32_t id = w[0] >> ID_STD_SHIFT & CAN_ID_STD_MASK;

	if (w[0] & ID_IDE)
		id = id << 18 | (w[0] >> ID_EXT_SHIFT & 0x3FFFFUL) | CAN_ID_EXTENDED;
	if (fd) {
		if (!c->fd)
			return;
		flags = CAN_FLAG_FD;
		if (w[1] & DLC_BRS)
			flags |= CAN_FLAG_BRS;
		if (w[1] & DLC_ESI)
			flags |= CAN_FLAG_ESI;
	} else {
		if (len > CAN_MAX_LEN)
			len = CAN_MAX_LEN;
		if (w[0] & (w[0] & ID_IDE ? ID_RTR : ID_SRR))
			id |= CAN_ID_REMOTE;
	}
	if ((id ^ c->filter_id) & c->filter_mask)
		return;
	r->size = fd ? CAN_FD_FRAME_SIZE : CAN_FRAME_SIZE;
	udi_memset(r->b, 0, sizeof r->b);
	put32(r->b, id);
	r->b[CAN_F_LEN] = len;
	r->b[CAN_F_FLAGS] = flags;
	if (!(id & CAN_ID_REMOTE))
		for (i = 0; i < len; i++)
			r->b[CAN_F_DATA + i] = (udi_ubit8_t)
				(w[2 + i / 4] >> (24 - i % 4 * 8) & 0xFF);
	c->ring_n++;
	COUNT(c, CAN_T_RECEIVED);
}

/* ---- answering READ and STATUS ------------------------------------------- */

static void
delivered(udi_cb_t *gcb, udi_buf_t *buf)
{
	can_t *c = can_of(gcb);
	udi_gio_xfer_cb_t *cb = c->copying;

	c->copying = NULL;
	c->ring_head = (udi_ubit8_t)((c->ring_head + 1) % RING);
	c->ring_n--;
	cb->data_buf = buf;
	answer(cb, c->child_unbind == NULL ? UDI_OK : UDI_STAT_TERMINATED);
	deliver(c);
	pump(c);			/* there is room again */
}

/* Give the oldest frame to the oldest READ, one after the other. */
static void
deliver(can_t *c)
{
	const record_t *r;

	if (c->delivering)
		return;			/* the loop below goes on */
	c->delivering = TRUE;
	while (c->copying == NULL && c->ring_n != 0 && c->rxq.n != 0 &&
	       c->child_unbind == NULL) {
		c->copying = dequeue(&c->rxq);
		r = &c->ring[c->ring_head];
		udi_buf_write(delivered, UDI_GCB(c->copying), r->b, r->size,
			      c->copying->data_buf, 0,
			      c->copying->data_buf->buf_size, c->dev.path);
	}
	c->delivering = FALSE;
}

static void
status_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	can_t *c = can_of(gcb);
	udi_gio_xfer_cb_t *cb = dequeue(&c->ctlq);

	c->ctl_copying = FALSE;
	cb->data_buf = buf;
	answer(cb, c->child_unbind == NULL ? UDI_OK : UDI_STAT_TERMINATED);
	pump(c);
}

static void
answer_status(can_t *c)
{
	udi_gio_xfer_cb_t *cb = head(&c->ctlq);
	udi_ubit32_t errors = c->on && !c->dead ? c->ecr : 0;
	udi_ubit32_t state;
	udi_ubit8_t i;

	c->fresh = FRESH_NO;
	if (!c->on)
		state = CAN_STATE_STOPPED;
	else if (c->dead)
		state = CAN_STATE_FAULT;
	else if (c->bus_off)
		state = CAN_STATE_BUS_OFF;
	else if ((c->sr & SR_ESTAT) == SR_ESTAT || (c->sr & SR_ERRWRN))
		state = CAN_STATE_WARNING;
	else
		state = CAN_STATE_ACTIVE;
	c->count[CAN_T_STATE / 4] = state;
	c->count[CAN_T_RX_ERRORS / 4] = errors >> 8 & 0xFF;
	c->count[CAN_T_TX_ERRORS / 4] = errors & 0xFF;
	for (i = 0; i < CAN_STATUS_SIZE / 4; i++)
		put32(&c->status[i * 4], c->count[i]);
	c->ctl_copying = TRUE;
	/* may call back before it returns: nothing after this */
	udi_buf_write(status_copied, UDI_GCB(cb), c->status, CAN_STATUS_SIZE,
		      cb->data_buf, 0, cb->data_buf->buf_size, c->dev.path);
}

/* ---- the engine ---------------------------------------------------------- */

static void tick(udi_cb_t *gcb);

static void
start_timer(can_t *c)
{
	udi_time_t t;

	if (c->timer_on)
		return;
	t.seconds = 0;
	t.nanoseconds = TICK_NS;
	c->timer_on = TRUE;
	udi_timer_start(tick, c->timer_gcb, t);
}

static void
io(can_t *c, int what, udi_index_t label)
{
	c->io = what;
	/* may call back before it returns: nothing after this */
	plat_dev_io(&c->dev, label);
}

/* End the current transmission. */
static void
tx_done(can_t *c, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = c->tx;

	c->tx = NULL;
	c->look = FALSE;
	if (st == UDI_OK)
		COUNT(c, CAN_T_SENT);
	else if (st == UDI_STAT_TIMEOUT)
		COUNT(c, CAN_T_TIMEOUTS);
	answer(cb, st);
}

/* Nothing can be sent before STOP and START. */
static void
tx_fail(can_t *c)
{
	if (c->tx != NULL)
		tx_done(c, UDI_STAT_HW_PROBLEM);
	flush(&c->txq, UDI_STAT_HW_PROBLEM);
}

static void
died(can_t *c)
{
	udi_debug_printf("udi_xlnx_can: the controller does not answer\n");
	c->dead = TRUE;
	tx_fail(c);
}

static void
tick(udi_cb_t *gcb)
{
	can_t *c = gcb->context;

	c->timer_on = FALSE;
	if (c->tx == NULL)
		return;
	if (c->tx_state == TX_ABORT) {
		c->abort_ticks++;
		c->look = TRUE;
	} else if (++c->tx_ticks >= TX_TICKS)
		c->look = TRUE;
	start_timer(c);
	pump(c);
}

/* L_SERVICE or L_CANCEL has read whether the frame was sent. */
static void
tx_check(can_t *c)
{
	udi_boolean_t late = c->abort_ticks >= ABORT_TICKS;

	if (c->tx == NULL)
		return;
	if (MEM(c)[M_ISR] & INT_TXOK) {
		tx_done(c, UDI_OK);
		return;
	}
	if (c->tx_state != TX_ABORT)
		return;
	if (c->has_fd && MEM(c)[M_PENDING] == 0)
		tx_done(c, c->leaving ? UDI_STAT_TERMINATED : UDI_STAT_TIMEOUT);
	else if (c->leaving) {
		/* It may be on the wire. L_STOP cuts it off in the end. */
		if (late)
			tx_done(c, UDI_STAT_TERMINATED);
	} else if (!c->has_fd || late) {
		c->restart = TRUE;
		tx_done(c, UDI_STAT_TIMEOUT);
	}
}

static void
serviced(can_t *c)
{
	const udi_ubit32_t *mem = MEM(c);
	udi_ubit32_t isr = mem[M_ISR];

	if (isr == 0xFFFFFFFFUL) {
		died(c);
		return;
	}
	c->sr = mem[M_SR];
	c->ecr = mem[M_ECR];
	if (isr & INT_RXOFLW)
		COUNT(c, CAN_T_OVERRUNS);
	c->rx_more = mem[M_MORE] != 0;
	if (mem[M_TAKEN])
		decode(c);
	tx_check(c);
	if (!c->bus_off && ((isr & INT_BSOFF) || (c->sr & SR_ESTAT) == SR_BUS_OFF)) {
		udi_debug_printf("udi_xlnx_can: bus-off\n");
		c->bus_off = TRUE;
		tx_fail(c);
	}
	/* Last: this can call pump(), which overwrites the memory. */
	deliver(c);
}

/* The settings are in memory. */
static void
join(can_t *c, int what)
{
	c->service = c->irq_off = c->rx_held = c->rx_more = c->look = FALSE;
	c->restart = FALSE;
	c->fresh = FRESH_NO;
	MEM(c)[M_IER] = INT_TXOK | INT_RXOFLW | INT_BSOFF | c->rx_int;
	io(c, what, L_START);
}

static void
start(can_t *c)
{
	udi_gio_xfer_cb_t *cb = head(&c->ctlq);
	udi_ubit32_t *mem = MEM(c);
	udi_ubit8_t *b = c->rec;
	udi_ubit32_t rate, data_rate, mode;
	xcan_timing_t t, data;

	udi_buf_read(cb->data_buf, 0, CAN_START_SIZE, b);
	rate = get32(b + CAN_S_BITRATE);
	data_rate = get32(b + CAN_S_DATA_BITRATE);
	mode = get32(b + CAN_S_MODE);
	data.brpr = data.btr = 0;
	if (!xcan_timing(c->dev.clock, rate, c->has_fd ? XCAN_FD : XCAN_FIFO, &t) ||
	    (data_rate != 0 && (!c->has_fd || data_rate < rate ||
	     !xcan_timing(c->dev.clock, data_rate, XCAN_FD_DATA, &data))) ||
	    (mode & ~(udi_ubit32_t)CAN_MODE_LISTEN_ONLY)) {
		answer(dequeue(&c->ctlq), UDI_STAT_NOT_SUPPORTED);
		c->again = TRUE;
		return;
	}
	c->fd = data_rate != 0;
	c->listen = (mode & CAN_MODE_LISTEN_ONLY) != 0;
	c->filter_id = get32(b + CAN_S_FILTER_ID);
	c->filter_mask = get32(b + CAN_S_FILTER_MASK);
	c->ring_n = 0;
	c->bus_off = c->halted = c->dead = c->leaving = FALSE;
	c->sr = c->ecr = 0;
	mem[M_BRPR] = t.brpr;
	mem[M_BTR] = t.btr;
	mem[M_F_BRPR] = data.brpr;
	mem[M_F_BTR] = data.btr;
	mem[M_MODE] = c->listen ? MSR_SNOOP : 0;
	join(c, IO_START);
}

/* Off the bus: START and an unbind go ahead only here. */
static void
step_off(can_t *c)
{
	udi_gio_bind_cb_t *u = c->child_unbind;
	udi_gio_xfer_cb_t *cb;

	if (c->copying != NULL || c->ctl_copying)
		return;
	if (u != NULL) {
		c->child_unbind = NULL;
		c->ring_n = 0;
		flush(&c->rxq, UDI_STAT_TERMINATED);
		flush(&c->ctlq, UDI_STAT_TERMINATED);
		udi_gio_unbind_ack(u);
		return;
	}
	cb = head(&c->ctlq);
	if (cb == NULL)
		return;
	if (cb->op == CAN_OP_START) {
		start(c);
	} else if (cb->op == CAN_OP_STATUS) {
		answer_status(c);
	} else {
		udi_gio_xfer_ack(dequeue(&c->ctlq));
		c->again = TRUE;
	}
}

static void
service(can_t *c, udi_index_t label)
{
	c->service = FALSE;
	MEM(c)[M_ROOM] = c->ring_n < RING;
	io(c, IO_SERVICE, label);
}

/* On the bus: start the most urgent trans list, if there is one. */
static void
step_on(can_t *c)
{
	udi_gio_xfer_cb_t *cb = head(&c->ctlq);
	udi_boolean_t frames = c->rx_more && c->ring_n < RING;

	if (cb != NULL && cb->op == CAN_OP_START) {
		udi_gio_xfer_nak(dequeue(&c->ctlq), UDI_STAT_INVALID_STATE);
		c->again = TRUE;
		return;
	}
	if (!c->leaving && (c->child_unbind != NULL ||
			    (cb != NULL && cb->op == CAN_OP_STOP))) {
		c->leaving = TRUE;
		flush(&c->txq, UDI_STAT_TERMINATED);
		if (c->tx != NULL && c->tx_state == TX_WIRE)
			c->look = TRUE;
	}
	if (c->look) {
		c->look = FALSE;
		if (c->tx_state == TX_WIRE) {
			c->tx_state = TX_ABORT;
			c->abort_ticks = 0;
		}
		service(c, L_CANCEL);
		return;
	}
	if (c->leaving) {
		if (c->tx == NULL)
			io(c, IO_STOP, L_STOP);
		return;				/* or the timer goes on */
	}
	if (cb != NULL && !c->ctl_copying &&
	    (c->dead || c->bus_off || c->fresh == FRESH_YES)) {
		answer_status(c);
		return;
	}
	if (c->dead || c->halted)
		return;
	if (c->bus_off || c->restart) {
		/* A reset empties the controller, so take the frames first.
		 * After bus-off it would join the bus again by itself. */
		if (frames) {
			service(c, L_SERVICE);
			return;
		}
		if (c->rx_more)			/* they are lost */
			COUNT(c, CAN_T_OVERRUNS);
		c->rx_more = FALSE;
		if (c->bus_off)
			io(c, IO_HALT, L_STOP);
		else
			join(c, IO_RESTART);
		return;
	}
	/* Before L_SERVICE, so that heavy reception does not stop it. */
	if (c->tx == NULL && c->txq.n != 0) {
		c->tx = dequeue(&c->txq);
		c->tx_state = TX_WIRE;
		c->tx_ticks = 0;
		encode(c);
		start_timer(c);
		io(c, IO_SEND, L_SEND);
		return;
	}
	if (c->service || frames ||
	    (cb != NULL && c->fresh == FRESH_NO && !c->ctl_copying)) {
		if (cb != NULL && !c->ctl_copying)
			c->fresh = FRESH_ASKED;
		service(c, L_SERVICE);
		return;
	}
	if (c->irq_off || (c->rx_held && !c->rx_more)) {
		c->irq_off = FALSE;
		/* The interrupt for frames would come again at once. */
		c->rx_held = c->rx_more;
		MEM(c)[M_IER] = INT_TXOK | INT_RXOFLW | INT_BSOFF |
			(c->rx_held ? 0 : c->rx_int);
		io(c, IO_ENABLE, L_ENABLE);
	}
}

/* Do what is to be done next. Callbacks can be immediate, so this loops
 * instead of recursing. */
static void
pump(can_t *c)
{
	if (c->pumping) {
		c->again = TRUE;
		return;
	}
	c->pumping = TRUE;
	do {
		c->again = FALSE;
		if (c->io != IO_NONE)
			break;
		if (c->on)
			step_on(c);
		else
			step_off(c);
	} while (c->again);
	c->pumping = FALSE;
}

void
plat_dev_done(plat_dev_t *d, udi_status_t st, udi_ubit16_t result)
{
	can_t *c = (can_t *)d;
	int was = c->io;

	c->io = IO_NONE;
	if (st == UDI_OK && result != 0)
		st = UDI_STAT_HW_PROBLEM;
	switch (was) {
	case IO_PROBE:
		if (st != UDI_OK) {
			udi_debug_printf("udi_xlnx_can: no controller answers\n");
			plat_dev_bound(d, UDI_STAT_CANNOT_BIND);
			return;
		}
		c->running = TRUE;
		plat_dev_bound(d, UDI_OK);
		return;
	case IO_START:
		c->on = st == UDI_OK;
		answer(dequeue(&c->ctlq), st);
		break;
	case IO_STOP:
		c->on = c->leaving = FALSE;
		if (c->timer_on)
			udi_timer_cancel(c->timer_gcb);
		c->timer_on = FALSE;
		if (head(&c->ctlq) != NULL && head(&c->ctlq)->op == CAN_OP_STOP &&
		    c->child_unbind == NULL)
			udi_gio_xfer_ack(dequeue(&c->ctlq));
		break;
	case IO_HALT:
		c->halted = TRUE;
		break;
	case IO_SERVICE:
		if (c->fresh == FRESH_ASKED)
			c->fresh = FRESH_YES;
		if (st != UDI_OK)
			died(c);
		else
			serviced(c);
		break;
	default:				/* IO_RESTART, IO_SEND, IO_ENABLE */
		if (st != UDI_OK)
			died(c);
		break;
	}
	pump(c);
}

void
plat_dev_intr(plat_dev_t *d, udi_ubit16_t result)
{
	can_t *c = (can_t *)d;

	(void)result;
	c->service = c->irq_off = TRUE;
	if (c->on)
		pump(c);
}

/* ---- bind, in the order of the functions --------------------------------- */

const plat_dev_kind_t *
plat_dev_kind(plat_dev_t *d)
{
	can_t *c = (can_t *)d;

	if (d->clock == 0 || d->n_irq == 0) {
		udi_debug_printf("udi_xlnx_can: no %s is described\n",
				 d->clock == 0 ? "clock" : "interrupt");
		return NULL;
	}
	c->has_fd = udi_strcmp(d->compatible, "xlnx,canfd-2.0") == 0;
	c->rx_int = c->has_fd ? INT_RXOK : INT_RXNEMP;
	c->kind.regs = c->has_fd ? xcan_fd_list : xcan_fifo_list;
	c->kind.n_regs = c->has_fd ? xcan_fd_n : xcan_fifo_n;
	c->kind.size = c->has_fd ? D_SIZE : F_SIZE;
	c->kind.intr = xcan_intr_list;
	c->kind.n_intr = xcan_intr_n;
	c->kind.mem_size = M_WORDS * 4;
	return &c->kind;
}

static void
got_ring(udi_cb_t *gcb, void *mem)
{
	can_t *c = gcb->context;
	udi_ubit8_t *words = (udi_ubit8_t *)&MEM(c)[M_DLC_WORDS];
	udi_ubit8_t i;

	c->ring = mem;
	for (i = 0; i < 16; i++)
		words[i] = (udi_ubit8_t)((dlc_len[i] + 3) / 4);
	io(c, IO_PROBE, L_PROBE);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	can_t *c = gcb->context;

	new_cb->context = c;
	c->timer_gcb = new_cb;
	udi_mem_alloc(got_ring, gcb, RING * sizeof (record_t), 0);
}

void
plat_dev_ready(plat_dev_t *d)
{
	udi_cb_alloc(got_gcb, UDI_GCB(d->bus_cb), CB_GCB, UDI_NULL_CHANNEL);
}

/* ---- udi_gio provider ---------------------------------------------------- */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static udi_ubit32_t
record_size(const can_t *c)
{
	return c->has_fd ? CAN_FD_FRAME_SIZE : CAN_FRAME_SIZE;
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	can_t *c = can_of(UDI_GCB(cb));

	if (!c->running || c->child_bound || c->child_unbind != NULL) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	c->child_bound = TRUE;
	udi_gio_bind_ack(cb, record_size(c), 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	can_t *c = can_of(UDI_GCB(cb));

	c->child_bound = FALSE;
	c->child_unbind = cb;		/* step_off() answers it */
	pump(c);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	can_t *c = can_of(UDI_GCB(cb));
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_status_t st = UDI_OK;
	queue_t *q = &c->ctlq;
	udi_ubit8_t limit = CTL_QUEUE;

	switch (cb->op) {
	case UDI_GIO_OP_WRITE:
		q = &c->txq;
		limit = TX_QUEUE;
		if (len != CAN_FRAME_SIZE && len != CAN_FD_FRAME_SIZE) {
			st = UDI_STAT_NOT_UNDERSTOOD;
			break;
		}
		if (!c->on || c->leaving || c->listen) {
			st = UDI_STAT_INVALID_STATE;
			break;
		}
		udi_buf_read(cb->data_buf, 0, len, c->rec);
		st = check_record(c, c->rec, len);
		if (st == UDI_OK && (c->bus_off || c->dead))
			st = UDI_STAT_HW_PROBLEM;
		break;
	case UDI_GIO_OP_READ:
		q = &c->rxq;
		limit = RX_QUEUE;
		if (len < record_size(c))
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	case CAN_OP_START:
		if (len != CAN_START_SIZE)
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	case CAN_OP_STOP:
		if (len != 0)
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	case CAN_OP_STATUS:
		if (len != CAN_STATUS_SIZE)
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
	}
	if (st == UDI_OK && !c->child_bound)
		st = UDI_STAT_TERMINATED;
	if (st == UDI_OK && !enqueue(q, limit, cb))
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	if (q == &c->rxq)
		deliver(c);
	else
		pump(c);
}

/* ---- management ---------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	can_t *c = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!c->running) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		udi_strcpy(a->attr_name, "gio_type");
		udi_strcpy((char *)a->attr_value, CAN_GIO_TYPE);
		a->attr_length = sizeof CAN_GIO_TYPE;
		a->attr_type = UDI_ATTR_STRING;
		cb->attr_valid_length = 1;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
		return;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the child never changes */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	can_t *c = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The client has unbound before, so the controller is off the bus. */
	c->running = FALSE;
	if (c->timer_gcb != NULL)
		udi_cb_free(c->timer_gcb);
	c->timer_gcb = NULL;
	if (c->ring != NULL)
		udi_mem_free(c->ring);
	c->ring = NULL;
	plat_dev_release(&c->dev, cb);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables --------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_gio_provider_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req,
	udi_gio_event_res_unused
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 1, sizeof (can_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	PLAT_DEV_OPS(op_flags),
	{ OPS_GIO, META_GIO, UDI_GIO_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&gio_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	PLAT_DEV_CBS,
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
