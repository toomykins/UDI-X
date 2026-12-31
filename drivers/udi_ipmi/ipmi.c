/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_ipmi/ipmi.c -- UDI driver for the system interface of an IPMI
 * management controller (BMC), a udi_gio provider (ipmi_gio.h). This file has
 * the bindings, the queue and the engine that moves one message at a time. The
 * register protocols are in kcs.c and bt.c. See PROVENANCE.md. One region,
 * strict C90.
 *
 * The engine runs one trans list at a time and never waits in one. In between
 * it waits for an interrupt, or for a tick of the timer:
 *   - with interrupts the tick only checks that things move. If they do not, it
 *     peeks. Work that it finds may have its interrupt on the way, but if the
 *     next tick finds it too, the interrupt was lost. The rest of the message
 *     is then polled, and the interrupts are turned on again once, because a
 *     BMC that was reset has them off;
 *   - without interrupts it is the clock of the polling;
 *   - when nothing is to do it looks for SMS_ATN once a second, as the BMC may
 *     raise that without an interrupt.
 *
 * A message that times out or breaks the protocol is not repeated: the BMC may
 * have acted on it. The interface is brought back to idle first. If that takes
 * longer than a second, waiting requests fail and new ones are refused, while
 * the driver keeps trying.
 */
#include "ipmi.h"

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
#define CB_GIO_EVENT	6

/* An event must never find the last control block: the bridge drops it, and
 * with it a byte of a KCS response. */
#define EVENT_CBS	8

#define POLL_MS		5
#define LOST_MS		20		/* look for a lost interrupt */
#define IDLE_MS		1000
#define RECOVER_MS	1000
#define PROBE_MS	500		/* between attempts at bind */
#define PROBES		10

/* App requests, NetFn 06h */
#define NETFN_APP	(0x06 << 2)
#define GET_DEVICE_ID	0x01
#define SET_ENABLES	0x2E
#define GET_ENABLES	0x2F
#define  ENABLE_IRQS	0x03		/* receive queue, event buffer full */

/* ---- state ----------------------------------------------------------------------- */

typedef struct rdata rdata_t;
typedef void then_t(rdata_t *rd, udi_status_t st);

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

struct rdata {
	udi_init_context_t init_context;
	ipmi_state_t	s;

	/* resources */
	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;		/* NULL: not bound to the bus */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_ubit8_t	attr[4];

	/* the engine */
	udi_boolean_t	io_busy, looping;
	udi_index_t	io_label;
	udi_boolean_t	look;		/* run L_LOOK after s.want */
	udi_boolean_t	by_timer;	/* nothing but the timer asked for it */
	udi_boolean_t	peek;		/* run L_PEEK if there is nothing else */
	udi_boolean_t	overdue;	/* the last peek has found work */
	udi_boolean_t	moved;		/* since the last tick */
	udi_boolean_t	ticked;
	udi_ubit32_t	timer_ms;	/* 0: off */

	/* the message in s, or the recovery */
	then_t		*then;
	udi_timestamp_t	started;
	udi_ubit32_t	limit_ms;
	udi_ubit32_t	message_ms;	/* the message's own limit */
	udi_boolean_t	again;		/* recover, then send it */
	udi_ubit8_t	restarts;
	udi_boolean_t	late;		/* this look found what was missed */
	udi_boolean_t	lost;		/* the message missed an interrupt */
	udi_boolean_t	stuck;		/* recovery takes too long */

	/* interrupts at the BMC */
	udi_ubit8_t	probes;
	udi_boolean_t	probe_later;
	udi_boolean_t	have_enables, irq_ok;
	udi_ubit8_t	enables;	/* as found, for the unbind */
	udi_boolean_t	lost_any, rearmed;
	udi_ubit32_t	n_intr;

	/* the client */
	udi_boolean_t	running;
	udi_boolean_t	child_bound;
	udi_gio_xfer_cb_t *cur;
	udi_boolean_t	copying;	/* cur is in udi_buf_write() */
	udi_gio_xfer_cb_t *q[IPMI_QUEUE];
	udi_ubit8_t	q_head, q_n;
	udi_gio_event_cb_t *event_cb;	/* NULL: the client has it */
	udi_boolean_t	have_event_cb;
	udi_boolean_t	attention;	/* to be indicated */
	udi_gio_bind_cb_t *child_unbind;	/* waits for copying, event_cb */

	/* the unbind */
	udi_mgmt_cb_t	*unbind;
	udi_boolean_t	restored, quiet;
};

static void run(rdata_t *rd);
static void next(rdata_t *rd);
static void recover(rdata_t *rd);
static udi_boolean_t teardown(rdata_t *rd);
static void send_probe(rdata_t *rd);
static void no_bmc(rdata_t *rd);
static void bind_done(rdata_t *rd);

/* ---- time -------------------------------------------------------------------------- */

static udi_boolean_t
expired(rdata_t *rd)
{
	udi_time_t t = udi_time_since(rd->started);

	return t.seconds > rd->limit_ms / 1000 ||
	       (t.seconds == rd->limit_ms / 1000 &&
		t.nanoseconds / 1000000UL >= rd->limit_ms % 1000);
}

static void
tick(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_ms = 0;
	rd->ticked = TRUE;
	if (rd->probe_later) {
		rd->probe_later = FALSE;
		send_probe(rd);
		return;
	}
	if (rd->s.polled || rd->s.mode != IPMI_ACTIVE || rd->s.phase == IPMI_START) {
		if (!rd->look)
			rd->look = rd->by_timer = TRUE;
	} else if (rd->moved) {
		rd->overdue = FALSE;
	} else {
		rd->peek = TRUE;
	}
	rd->moved = FALSE;
	run(rd);
}

static void
stop_timer(rdata_t *rd)
{
	if (rd->timer_ms != 0)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_ms = 0;
}

/* Tick after ms, or earlier if that is already arranged. */
static void
need_tick(rdata_t *rd, udi_ubit32_t ms)
{
	udi_time_t t;

	if (rd->timer_ms != 0 && rd->timer_ms <= ms)
		return;
	stop_timer(rd);
	rd->timer_ms = ms;
	t.seconds = ms / 1000;
	t.nanoseconds = ms % 1000 * 1000000UL;
	udi_timer_start(tick, rd->timer_gcb, t);
}

/* ---- the engine ---------------------------------------------------------------------- */

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	ipmi_state_t *s = &rd->s;
	udi_index_t label = rd->io_label;
	udi_boolean_t gone;

	(void)buf;
	rd->io_busy = FALSE;
	if (rd->quiet) {
		run(rd);
		return;
	}
	gone = st != UDI_OK || (*s->proto->absent)(result);
	if (label == L_INIT && !rd->running && rd->probes == 0) {
		if (gone) {
			udi_debug_printf("udi_ipmi: %s: no device\n", s->proto->name);
			no_bmc(rd);
			return;
		}
		send_probe(rd);
		return;
	}
	if (label == L_PEEK) {
		if (gone || (*s->proto->waiting)(s, result))
			rd->overdue = FALSE;
		else if (!rd->overdue)
			rd->overdue = TRUE;
		else if (!rd->look)
			rd->look = rd->by_timer = TRUE;
		run(rd);
		return;
	}
	if (gone) {
		/* Every flag would be set. Leave it to the time limit. */
		if (label == L_LOOK)
			rd->by_timer = FALSE;
		run(rd);
		return;
	}
	/* If only the timer has made it look and there is work, an interrupt was
	 * lost. At IPMI_START nothing was going to interrupt. */
	rd->late = label == L_LOOK && rd->by_timer && !s->polled &&
		   s->mode == IPMI_ACTIVE && s->phase != IPMI_START;
	if (label == L_LOOK)
		rd->by_timer = FALSE;
	else if (label >= L_OWN && (s->polled || s->mode == IPMI_RECOVER))
		rd->look = TRUE;
	(*s->proto->done)(s, label, result);
	if (rd->late && s->want != 0)
		rd->lost = s->polled = TRUE;
	rd->late = FALSE;
	if (s->want != 0)
		rd->moved = TRUE;
	run(rd);
}

/* The message or the recovery has taken too long. */
static void
too_late(rdata_t *rd)
{
	ipmi_state_t *s = &rd->s;

	if (s->mode == IPMI_ACTIVE) {
		udi_debug_printf("udi_ipmi: %s: no response to %02x %02x\n",
				 s->proto->name, (unsigned)s->req[0],
				 (unsigned)s->req[1]);
		ipmi_fail(s, UDI_STAT_TIMEOUT);
		return;
	}
	if (rd->stuck)
		return;
	udi_debug_printf("udi_ipmi: %s: the interface does not recover\n",
			 s->proto->name);
	rd->stuck = TRUE;
	if (rd->again) {
		rd->again = FALSE;
		(*rd->then)(rd, UDI_STAT_HW_PROBLEM);
	}
	while (rd->q_n > 0) {
		udi_gio_xfer_cb_t *cb = rd->q[rd->q_head];

		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % IPMI_QUEUE);
		rd->q_n--;
		udi_gio_xfer_nak(cb, UDI_STAT_HW_PROBLEM);
	}
}

/*
 * Run lists until there is nothing to do but wait. Lists usually call back at
 * once, so this loop keeps a long message off the stack. Callers must return
 * right after it, because an unbind can end in here.
 */
static void
run(rdata_t *rd)
{
	ipmi_state_t *s = &rd->s;

	if (rd->looping)
		return;
	rd->looping = TRUE;
	for (;;) {
		while (!rd->io_busy && (s->want != 0 || rd->look || rd->peek)) {
			if (s->want != 0) {
				rd->io_label = s->want;
				s->want = 0;
			} else if (rd->look) {
				rd->io_label = L_LOOK;
				rd->look = FALSE;
			} else {
				rd->io_label = L_PEEK;
			}
			rd->peek = FALSE;
			rd->io_busy = TRUE;
			udi_pio_trans(io_done, rd->io_gcb, rd->regs, rd->io_label,
				      NULL, s->mem);
		}
		if (rd->io_busy || !rd->ticked)
			break;
		rd->ticked = FALSE;
		if (s->mode == IPMI_IDLE || !expired(rd))
			break;
		too_late(rd);
	}
	rd->looping = FALSE;
	if (rd->io_busy)
		return;
	if (rd->unbind != NULL && !rd->copying && teardown(rd))
		return;
	if (rd->quiet)
		return;
	if (s->mode == IPMI_ACTIVE)
		need_tick(rd, s->polled ? POLL_MS : LOST_MS);
	else if (s->mode == IPMI_RECOVER)
		need_tick(rd, LOST_MS);
	else if (rd->probe_later)
		need_tick(rd, PROBE_MS);
	else if (rd->child_bound)
		need_tick(rd, IDLE_MS);
}

/* Send s.req and call then when it has ended, with the response in s.rsp. */
static void
submit(rdata_t *rd, then_t *then, udi_ubit32_t limit_ms)
{
	ipmi_state_t *s = &rd->s;

	udi_assert(s->mode == IPMI_IDLE);
	s->mode = IPMI_ACTIVE;
	s->phase = IPMI_START;
	s->polled = !rd->irq_ok;
	rd->then = then;
	rd->limit_ms = rd->message_ms = limit_ms;
	rd->started = udi_time_current();
	rd->restarts = 0;
	rd->late = rd->lost = FALSE;
	rd->moved = TRUE;
	rd->look = TRUE;
	rd->by_timer = FALSE;
	run(rd);
}

/* One of the driver's own App requests, with data if it is not negative. */
static void
command(rdata_t *rd, unsigned cmd, int data, then_t *then)
{
	ipmi_state_t *s = &rd->s;

	s->req[0] = NETFN_APP;
	s->req[1] = (udi_ubit8_t)cmd;
	s->req[2] = (udi_ubit8_t)data;
	s->req_len = (udi_ubit16_t)(data < 0 ? 2 : 3);
	submit(rd, then, IPMI_DEFAULT_MS);
}

/* 1 if the BMC accepted the driver's own request and sent len data bytes. */
static udi_boolean_t
accepted(rdata_t *rd, udi_status_t st, unsigned len)
{
	return st == UDI_OK && rd->s.rsp[2] == 0 && rd->s.rsp_len >= 3 + len;
}

void
ipmi_finish(ipmi_state_t *s)
{
	rdata_t *rd = s->engine;
	udi_status_t st = UDI_OK;

	s->mode = IPMI_IDLE;
	if (rd->lost || rd->late)
		rd->lost_any = TRUE;
	else if (!s->polled)
		rd->lost_any = rd->rearmed = FALSE;
	if (s->rsp_len > sizeof s->rsp) {
		st = UDI_STAT_DATA_OVERRUN;
	} else if (s->rsp_len < 3 || s->rsp[0] != (s->req[0] | 4) ||
		   s->rsp[1] != s->req[1]) {
		udi_debug_printf("udi_ipmi: %s: %d bytes that do not answer %02x %02x\n",
				 s->proto->name, (int)s->rsp_len,
				 (unsigned)s->req[0], (unsigned)s->req[1]);
		st = UDI_STAT_HW_PROBLEM;
	}
	(*rd->then)(rd, st);
}

static void
recover(rdata_t *rd)
{
	ipmi_state_t *s = &rd->s;

	s->mode = IPMI_RECOVER;
	(*s->proto->recover)(s);
	rd->started = udi_time_current();
	rd->limit_ms = RECOVER_MS;
	rd->look = TRUE;
}

void
ipmi_fail(ipmi_state_t *s, udi_status_t st)
{
	rdata_t *rd = s->engine;

	recover(rd);
	(*rd->then)(rd, st);
}

void
ipmi_restart(ipmi_state_t *s)
{
	rdata_t *rd = s->engine;

	if (rd->restarts++ == 2) {
		ipmi_fail(s, UDI_STAT_HW_PROBLEM);
		return;
	}
	udi_debug_printf("udi_ipmi: %s: the interface was not idle\n", s->proto->name);
	rd->again = TRUE;
	recover(rd);
}

void
ipmi_recovered(ipmi_state_t *s)
{
	rdata_t *rd = s->engine;

	udi_debug_printf("udi_ipmi: %s: recovered\n", s->proto->name);
	rd->stuck = FALSE;
	s->mode = IPMI_IDLE;
	if (rd->again) {
		rd->again = FALSE;
		s->mode = IPMI_ACTIVE;
		s->phase = IPMI_START;
		rd->started = udi_time_current();
		rd->limit_ms = rd->message_ms;
		rd->look = TRUE;
		return;
	}
	next(rd);
}

/* ---- attention ------------------------------------------------------------------------- */

static void
indicate(rdata_t *rd)
{
	udi_gio_event_cb_t *cb = rd->event_cb;

	if (!rd->attention || !rd->child_bound || cb == NULL)
		return;
	rd->attention = FALSE;
	rd->event_cb = NULL;
	cb->event_code = IPMI_EVENT_ATTENTION;
	udi_gio_event_ind(cb);
}

void
ipmi_attention(ipmi_state_t *s)
{
	rdata_t *rd = s->engine;

	rd->attention = TRUE;
	indicate(rd);
}

/* ---- requests ---------------------------------------------------------------------------- */

static void
answer(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->cur;

	rd->cur = NULL;
	if (cb == NULL)
		return;
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
}

/* The client has unbound: acknowledge once nothing of its is in use. */
static void
child_leaves(rdata_t *rd)
{
	udi_gio_bind_cb_t *cb = rd->child_unbind;

	if (cb == NULL || rd->copying)
		return;
	if (rd->have_event_cb) {
		if (rd->event_cb == NULL)
			return;
		udi_cb_free(UDI_GCB(rd->event_cb));
		rd->event_cb = NULL;
		rd->have_event_cb = FALSE;
	}
	rd->child_unbind = NULL;
	udi_gio_unbind_ack(cb);
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	rd->copying = FALSE;
	rd->cur->data_buf = buf;
	answer(rd, rd->child_unbind == NULL ? UDI_OK : UDI_STAT_TERMINATED);
	child_leaves(rd);
	next(rd);
	run(rd);
}

/* The current request has ended, or that of a client that has gone. */
static void
request_done(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->cur;

	if (cb != NULL && st == UDI_OK && rd->s.rsp_len > cb->data_buf->buf_size)
		st = UDI_STAT_DATA_OVERRUN;
	if (cb != NULL && st == UDI_OK) {
		rd->copying = TRUE;
		udi_buf_write(copied, UDI_GCB(cb), rd->s.rsp, rd->s.rsp_len,
			      cb->data_buf, 0, cb->data_buf->buf_size, rd->path);
		return;
	}
	answer(rd, st);
	next(rd);
}

static void
enables_set(rdata_t *rd, udi_status_t st)
{
	rd->irq_ok = accepted(rd, st, 0);
	if (!rd->irq_ok)
		udi_debug_printf("udi_ipmi: %s: the BMC refuses interrupts\n",
				 rd->s.proto->name);
	if (rd->running)
		next(rd);
	else
		bind_done(rd);
}

static void
enables_got(rdata_t *rd, udi_status_t st)
{
	if (!accepted(rd, st, 1)) {
		enables_set(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (!rd->have_enables)
		rd->enables = rd->s.rsp[3];
	rd->have_enables = TRUE;
	command(rd, SET_ENABLES, rd->s.rsp[3] | ENABLE_IRQS, enables_set);
}

/* Start the next message if the interface is idle. */
static void
next(rdata_t *rd)
{
	ipmi_state_t *s = &rd->s;
	udi_gio_xfer_cb_t *cb;
	ipmi_gio_params_t *params;
	udi_ubit32_t ms;

	if (rd->unbind != NULL || !rd->running || s->mode != IPMI_IDLE || rd->copying)
		return;
	if (rd->lost_any && !rd->rearmed) {
		udi_debug_printf("udi_ipmi: %s: interrupt lost, turning them on again\n",
				 s->proto->name);
		rd->lost_any = FALSE;
		rd->rearmed = TRUE;
		rd->irq_ok = FALSE;		/* until enables_set() */
		s->want = L_ARM;
		command(rd, GET_ENABLES, -1, enables_got);
		return;
	}
	if (rd->q_n == 0)
		return;
	cb = rd->cur = rd->q[rd->q_head];
	rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % IPMI_QUEUE);
	rd->q_n--;
	params = cb->tr_params;
	s->req_len = (udi_ubit16_t)params->request_length;
	udi_buf_read(cb->data_buf, 0, s->req_len, s->req);
	ms = params->timeout_ms;
	submit(rd, request_done, ms == 0 ? IPMI_DEFAULT_MS :
	       ms > IPMI_MAX_MS ? IPMI_MAX_MS : ms);
}

/* ---- interrupts ------------------------------------------------------------------------------ */

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t status = cb->intr_result;

	(void)flags;
	rd->n_intr++;
	udi_intr_event_rdy(cb);
	if (rd->quiet || (*rd->s.proto->absent)(status))
		return;
	(*rd->s.proto->event)(&rd->s, status);
	rd->look = TRUE;
	rd->by_timer = FALSE;
	run(rd);
}

/* ---- bind, in the order of the functions -------------------------------------------------------- */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_ipmi: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
got_interface(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	udi_channel_event_cb_t *cb = UDI_MCB(gcb, udi_channel_event_cb_t);
	rdata_t *rd = gcb->context;
	udi_ubit32_t v = 0;

	if (type == UDI_ATTR_UBIT32 && len == 4)
		v = UDI_ATTR32_GET(rd->attr);
	if (v != 1 && v != 2) {
		udi_cb_free(cb->params.parent_bound.bind_cb);
		bind_fail(rd, "neither KCS nor BT", UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->s.proto = v == 1 ? &ipmi_kcs : &ipmi_bt;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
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
	rd->s.engine = rd;
	rd->regs = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	rd->intr_channel = UDI_NULL_CHANNEL;
	udi_instance_attr_get(got_interface, UDI_GCB(cb), "pci_prog_if", 0, rd->attr,
			      sizeof rd->attr);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	rd->s.want = L_INIT;
	run(rd);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_pio_map(regs_mapped, gcb, UDI_PCI_BAR_0, 0, rd->s.proto->reg_size,
		    rd->s.proto->list, rd->s.proto->list_len,
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->s.mem = mem;
	udi_buf_path_alloc(got_path, gcb);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->io_gcb == NULL) {
		rd->io_gcb = new_cb;
		udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	rd->timer_gcb = new_cb;
	udi_mem_alloc(got_mem, gcb, M_WORDS * 4, UDI_MEM_MOVABLE);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	udi_dma_constraints_free(constraints);		/* no DMA */
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));	/* the unbind will not see it */
		bind_fail(rd, "no bus", st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h);

static void
no_bmc(rdata_t *rd)
{
	bind_fail(rd, "no BMC", UDI_STAT_CANNOT_BIND);
}

static void
got_device_id(rdata_t *rd, udi_status_t st)
{
	const udi_ubit8_t *b = rd->s.rsp;

	if (rd->unbind != NULL)
		return;
	/* ID, revision, firmware (2), IPMI version, support, maker (3),
	 * product (2) */
	if (accepted(rd, st, 11)) {
		udi_debug_printf("udi_ipmi: %s: device %02x, IPMI %d.%d, maker %06x, "
				 "product %04x\n", rd->s.proto->name, (unsigned)b[3],
				 (int)(b[7] & 0xF), (int)(b[7] >> 4),
				 (unsigned)(b[9] | (udi_ubit32_t)b[10] << 8 |
					    (udi_ubit32_t)b[11] << 16),
				 (unsigned)(b[12] | b[13] << 8));
		udi_pio_map(intr_mapped, rd->bus_gcb, UDI_PCI_BAR_0, 0,
			    rd->s.proto->reg_size, rd->s.proto->intr_list,
			    rd->s.proto->intr_list_len,
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
	} else if (st != UDI_OK || rd->probes == PROBES) {
		/* Without a response, more attempts would take minutes. */
		no_bmc(rd);
	} else {
		/* a BMC that is starting up says so in the completion code */
		udi_debug_printf("udi_ipmi: %s: the BMC is not ready, code %02x\n",
				 rd->s.proto->name, (unsigned)b[2]);
		stop_timer(rd);
		rd->probe_later = TRUE;
	}
}

static void
send_probe(rdata_t *rd)
{
	rd->probes++;
	command(rd, GET_DEVICE_ID, -1, got_device_id);
}

static void
bind_done(rdata_t *rd)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	udi_debug_printf("udi_ipmi: %s: ready, %s\n", rd->s.proto->name,
			 rd->irq_ok ? "with interrupts" : "polling");
	rd->running = TRUE;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_event_cbs < EVENT_CBS) {
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, rd->intr_channel);
		return;
	}
	rd->s.want = L_ARM;
	command(rd, GET_ENABLES, -1, enables_got);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		/* the handle stays ours, bus_unbind_ack() frees it */
		udi_debug_printf("udi_ipmi: %s: no interrupt line\n", rd->s.proto->name);
		bind_done(rd);
		return;
	}
	rd->intr_regs = UDI_NULL_PIO_HANDLE;
	rd->intr_attached = TRUE;
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT, rd->intr_channel);
}

static void
got_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = EVENT_CBS;
	a->preprocessing_handle = rd->intr_regs;
	udi_intr_attach_req(a);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->intr_channel = channel;
	udi_cb_alloc(got_attach, gcb, CB_INTR_ATTACH, rd->bus_gcb->channel);
}

static void
intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->intr_regs = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, rd);
}

/* ---- unbind ---------------------------------------------------------------------------------------- */

static void
got_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
leave_bus(rdata_t *rd)
{
	udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	leave_bus(rd);
}

static void
restored(rdata_t *rd, udi_status_t st)
{
	if (!accepted(rd, st, 0))
		udi_debug_printf("udi_ipmi: %s: BMC enables not restored\n",
				 rd->s.proto->name);
}

/*
 * From run(), with nothing in progress in the driver: let the BMC finish for a
 * second and recover for another, restore its enables, silence the device,
 * leave. TRUE if run() has nothing left to do.
 */
static udi_boolean_t
teardown(rdata_t *rd)
{
	if (rd->quiet) {
		if (rd->intr_attached)
			udi_cb_alloc(got_detach, rd->io_gcb, CB_INTR_DETACH,
				     rd->bus_gcb->channel);
		else
			leave_bus(rd);
		return TRUE;
	}
	if (rd->s.mode != IPMI_IDLE && !rd->stuck) {
		if (rd->limit_ms > RECOVER_MS) {
			rd->started = udi_time_current();
			rd->limit_ms = RECOVER_MS;
		}
		return FALSE;
	}
	if (rd->have_enables && !rd->restored && rd->s.mode == IPMI_IDLE) {
		rd->restored = TRUE;
		rd->irq_ok = FALSE;		/* poll, this turns them off */
		command(rd, SET_ENABLES, rd->enables, restored);
		return TRUE;
	}
	stop_timer(rd);
	rd->quiet = TRUE;
	rd->look = FALSE;
	rd->s.want = L_QUIET;
	run(rd);
	return TRUE;
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	/* The environment closes only bind channels by itself. */
	if (rd->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_channel);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->intr_regs);
	if (rd->s.mem != NULL)
		udi_mem_free(rd->s.mem);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_ipmi: %s: unbound after %u interrupts\n",
			 rd->s.proto->name, (unsigned)rd->n_intr);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- udi_gio provider --------------------------------------------------------------------------------- */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_gio_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	new_cb->context = gcb->context;
	rd->event_cb = UDI_MCB(new_cb, udi_gio_event_cb_t);
	rd->event_cb->event_params = NULL;
	rd->have_event_cb = TRUE;
	rd->child_bound = TRUE;
	udi_gio_bind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t), 0, 0, UDI_OK);
	indicate(rd);
	run(rd);			/* for the idle tick */
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (!rd->running || rd->child_bound || rd->have_event_cb || rd->unbind != NULL) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_cb_alloc(got_gio_event_cb, UDI_GCB(cb), CB_GIO_EVENT, UDI_GCB(cb)->channel);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_gio_xfer_cb_t *x;

	rd->child_bound = FALSE;
	rd->child_unbind = cb;
	while (rd->q_n > 0) {
		x = rd->q[rd->q_head];
		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % IPMI_QUEUE);
		rd->q_n--;
		udi_gio_xfer_nak(x, UDI_STAT_TERMINATED);
	}
	/* The BMC goes on with what it has. Its response is dropped. */
	if (!rd->copying)
		answer(rd, UDI_STAT_TERMINATED);
	child_leaves(rd);
}

static void
gio_event_res(udi_gio_event_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->event_cb = cb;
	indicate(rd);
	child_leaves(rd);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	ipmi_gio_params_t *params = cb->tr_params;
	udi_size_t size = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_status_t st = UDI_OK;
	udi_ubit8_t netfn;

	if (cb->op != IPMI_OP_COMMAND)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (params->request_length < 2 || params->request_length > IPMI_MAX_REQUEST ||
		 params->request_length > size)
		st = UDI_STAT_NOT_UNDERSTOOD;
	else {
		udi_buf_read(cb->data_buf, 0, 1, &netfn);
		if (netfn & 4)
			st = UDI_STAT_NOT_UNDERSTOOD;
		else if (!rd->child_bound)
			st = UDI_STAT_TERMINATED;
		else if (rd->stuck)
			st = UDI_STAT_HW_PROBLEM;
		else if (rd->q_n == IPMI_QUEUE)
			st = UDI_STAT_BUSY;
	}
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % IPMI_QUEUE] = cb;
	rd->q_n++;
	next(rd);
}

/* ---- management --------------------------------------------------------------------------------------- */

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
		if (!rd->running)
			break;
		udi_strcpy(a[0].attr_name, "gio_type");
		udi_strcpy((char *)a[0].attr_value, "ipmi");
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
	if (op != UDI_DMGMT_UNBIND || rd->bus_gcb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->unbind = cb;
	run(rd);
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
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};
static udi_intr_handler_ops_t intr_ops = {
	intr_channel_event_ind, intr_event_ind
};
static udi_gio_provider_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req, gio_event_res
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_GIO, META_GIO, UDI_GIO_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&gio_ops, op_flags },
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ CB_GIO_EVENT, META_GIO, UDI_GIO_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
