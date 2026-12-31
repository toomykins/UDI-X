/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_uccid/uccid.c -- UDI driver for USB smart card readers of the
 * CCID class, a udi_gio provider (uccid_gio.h). Its parent is udi_usbd through
 * udi_usbdi. Strict ISO C90, one region, one slot, one client.
 *
 * A command is one message on the bulk OUT endpoint. The reader answers with
 * one on bulk IN that has the same sequence number, and may ask for more time
 * before that. The interrupt endpoint reports cards that come and go.
 *
 * Bulk IN always has a transfer of one packet, and the messages are put
 * together here. A longer transfer would not end after a message of whole
 * packets: the empty packet that should follow is missing in QEMU, or comes
 * only when the reader is asked again.
 *
 * The slot takes one command at a time (cmd). What happens to it does not
 * depend on who waits for the answer (owner). If nobody does any more, after a
 * timeout or an unbind, the driver asks the reader to abort the command. If the
 * reader refuses, as QEMU's does, the command is given up. The sequence number
 * keeps its late answer from the next one.
 */

#define UDI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#ifndef UDI_USBDI_VERSION
#define UDI_USBDI_VERSION	0x091
#endif
#include <udi.h>
#include <udi_usbdi.h>

#include "uccid_gio.h"

#define META_DI		1
#define META_GIO	2

#define OPS_DI		1
#define OPS_GIO		2

#define CB_BIND		1
#define CB_INTFC	2
#define CB_XFER		3
#define CB_PIPE		4
#define CB_GIO_EVENT	5
#define CB_GCB		6

#define PACKET		64	/* full speed bulk */
#define HEADER		10	/* of every message */
#define OUT_MS		1000	/* to take a message off our hands */
#define ABORT_MS	1000	/* the control request */
#define PROBE_MS	1500
#define PROBE_TRIES	3
#define ANSWER_MS	5000	/* commands without a time of their own */
#define GRACE_MS	500	/* for the answer after the card has gone */
#define LEAVE_MS	1000	/* for the last answers at unbind */
#define MAX_ERRORS	5	/* in a row on one endpoint */

/* the class descriptor */
#define CLASS_DESC	0x21
#define CLASS_DESC_LEN	54
#define FEATURE_ATR	0x00000002UL	/* takes the parameters from the ATR */
#define FEATURE_VOLTS	0x00000008UL	/* finds the voltage, */
#define FEATURE_CLOCK	0x00000010UL	/* the clock */
#define FEATURE_BAUD	0x00000020UL	/* and the bit rate */
#define FEATURES	(FEATURE_ATR | FEATURE_VOLTS | FEATURE_CLOCK | FEATURE_BAUD)
#define LEVEL_MASK	0x00070000UL
#define LEVEL_TPDU	0x00010000UL

#define REQ_ABORT	1	/* class request */

/* messages to the reader */
#define PC_POWER_ON	0x62
#define PC_POWER_OFF	0x63
#define PC_SLOT_STATUS	0x65
#define PC_PARAMETERS	0x6C
#define PC_XFR_BLOCK	0x6F
#define PC_ABORT	0x72
/* and from it */
#define RDR_DATA	0x80
#define RDR_SLOT_STATUS	0x81
#define RDR_PARAMETERS	0x82
#define RDR_SLOT_CHANGE	0x50	/* interrupt endpoint */
#define RDR_HW_ERROR	0x51

/* bStatus */
#define ICC(s)		((s) & 3)
#define ICC_ACTIVE	0
#define ICC_ABSENT	2
#define COMMAND(s)	((s) >> 6)
#define COMMAND_FAILED	1
#define COMMAND_EXTEND	2
/* bError. 1 to 127 name the byte of the message that was wrong. */
#define ERR_UNSUPPORTED	0
#define ERR_MUTE	0xFE

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

/* the client */
enum { K_NONE, K_BINDING, K_BOUND, K_LEAVING };
/* the slot's command: its message is made, sent, waits for the answer */
enum { C_IDLE, C_BUILD, C_SEND, C_WAIT };
/* who gets the answer */
enum { W_NOBODY, W_PROBE, W_CLIENT, W_OFF };
/* what about aborting a command that nobody waits for */
enum { A_NONE, A_WANTED, A_ASKING };

#define PIPE_ABORT_OUT	0x01	/* carried out in this order */
#define PIPE_CLEAR_OUT	0x02
#define PIPE_ABORT_IN	0x04
#define PIPE_CLEAR_IN	0x08
#define PIPE_ABORT_INT	0x10
#define PIPE_CLEAR_INT	0x20
#define PIPE_ABORTS	(PIPE_ABORT_OUT | PIPE_ABORT_IN | PIPE_ABORT_INT)

typedef struct {
	udi_init_context_t init_context;

	/* parent */
	udi_cb_t	*bound_cb;	/* UDI_CHANNEL_BOUND, not completed */
	udi_channel_t	di_chan;
	udi_usbdi_bind_cb_t *bind_cb;
	udi_usbdi_intfc_cb_t *intfc_cb;
	udi_usbdi_pipe_cb_t *pipe_cb;
	udi_usbdi_xfer_cb_t *ctl_x, *out_x, *in_x, *int_x;
	udi_cb_t	*timer_gcb, *leave_gcb;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_boolean_t	di_bound, opened, closing;
	udi_boolean_t	running;	/* bind done */
	udi_boolean_t	dead;		/* unplugged, or nothing works */
	udi_ubit8_t	intfc;
	udi_ubit8_t	ep_out, ep_in, ep_int, int_len;
	udi_ubit8_t	info[UCCID_INFO_SIZE];
	udi_mgmt_cb_t	*unbind_mgmt;
	udi_boolean_t	leave_timing, given_up, stopping;
	udi_enumerate_cb_t *enum_new;

	/* endpoints */
	unsigned	pipe_want, pipe_now;	/* PIPE_* */
	udi_boolean_t	in_busy, int_busy;
	udi_boolean_t	out_fix, in_fix, int_fix;	/* halted */
	int		out_errors, in_errors, int_errors;

	/* the slot */
	int		cmd;		/* C_* */
	int		owner;		/* W_* */
	int		abort;		/* A_* */
	udi_ubit8_t	type, seq;	/* of cmd */
	udi_boolean_t	held;		/* answered before it was sent, says USB */
	udi_boolean_t	late;		/* answered during A_ASKING */
	udi_boolean_t	lost;		/* its answer will hardly come now */
	udi_boolean_t	owed;		/* an answer to a command given up, */
	udi_ubit8_t	owed_seq;	/* the last such one */
	udi_boolean_t	timing, grace;	/* timer_gcb runs; for GRACE_MS */
	int		tries;		/* W_PROBE */
	udi_boolean_t	present;	/* a card */
	udi_boolean_t	noticed;	/* the same, by the last report */
	udi_boolean_t	active;		/* powered on by this client */
	udi_boolean_t	touched;	/* powered on and not off again */
	udi_boolean_t	want_off;	/* power off for a client that left */
	udi_ubit32_t	changes;
	udi_ubit8_t	last_error;
	udi_ubit8_t	out_data[HEADER + UCCID_MAX_TPDU];
	unsigned	out_len;

	/* the message that is coming in */
	udi_ubit8_t	msg[HEADER + UCCID_MAX_TPDU];
	udi_ubit32_t	got, need;	/* bytes; msg has no more than fit */
	udi_ubit32_t	size;		/* what a complete one had */
	udi_ubit32_t	n_stale;	/* dropped messages */

	/* client */
	int		child;		/* K_* */
	udi_gio_bind_cb_t *child_unbind;
	udi_gio_event_cb_t *event_cb;	/* NULL: the client has it */
	udi_boolean_t	news;		/* UCCID_EVENT_SLOT is due */
	udi_gio_xfer_cb_t *q[UCCID_QUEUE];
	unsigned	q_head, q_n;
	udi_gio_xfer_cb_t *cur;
	udi_boolean_t	copying;	/* the answer into cur */
	udi_ubit8_t	status[UCCID_STATUS_SIZE];
} rdata_t;

#define CHAN_RD(cb)	((rdata_t *)((chan_t *)UDI_GCB(cb)->context)->rdata)

static void run(rdata_t *rd);
static void probe(rdata_t *rd);
static void bind_end(rdata_t *rd, const char *why);

static udi_ubit32_t
get32(const udi_ubit8_t *p)
{
	return p[0] | (udi_ubit32_t)p[1] << 8 | (udi_ubit32_t)p[2] << 16 |
	       (udi_ubit32_t)p[3] << 24;
}

static void
put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

static void
start_timer(udi_timer_expired_call_t *call, udi_cb_t *gcb, udi_ubit32_t ms)
{
	udi_time_t t;

	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	udi_timer_start(call, gcb, t);
}

static void
stop_timer(rdata_t *rd)
{
	if (rd->timing)
		udi_timer_cancel(rd->timer_gcb);
	rd->timing = rd->grace = FALSE;
}

/* ---- answers to the client ----------------------------------------------- */

static void
answer(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->cur;

	rd->cur = NULL;
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	rd->copying = FALSE;
	rd->cur->data_buf = buf;
	answer(rd, rd->child == K_BOUND ? UDI_OK : UDI_STAT_TERMINATED);
	run(rd);
}

/* cur is answered with len bytes, which stay in place until copied(). */
static void
reply(rdata_t *rd, udi_ubit8_t *data, unsigned len)
{
	udi_gio_xfer_cb_t *cb = rd->cur;

	if (cb->data_buf == NULL || cb->data_buf->buf_size < len) {
		answer(rd, UDI_STAT_DATA_OVERRUN);
		return;
	}
	rd->copying = TRUE;
	udi_buf_write(copied, UDI_GCB(cb), data, len, cb->data_buf, 0,
		      cb->data_buf->buf_size, rd->path);
}

static void
indicate(rdata_t *rd)
{
	udi_gio_event_cb_t *cb = rd->event_cb;

	if (!rd->news || rd->child != K_BOUND || cb == NULL)
		return;
	rd->news = FALSE;
	rd->event_cb = NULL;
	cb->event_code = UCCID_EVENT_SLOT;
	udi_gio_event_ind(cb);
}

/* ---- the slot's command -------------------------------------------------- */

static void
out_built(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;
	udi_usbdi_xfer_cb_t *x = rd->out_x;

	if (rd->dead || rd->stopping) {
		udi_buf_free(buf);
		rd->cmd = C_IDLE;
		run(rd);
		return;
	}
	rd->cmd = C_SEND;
	x->ep_addr = rd->ep_out;
	x->flags = 0;
	x->result = UDI_USB_OK;
	udi_memset(x->setup, 0, sizeof x->setup);
	x->data_buf = buf;
	x->length = rd->out_len;
	x->actual = 0;
	x->timeout_ms = OUT_MS;
	udi_usbdi_xfer_req(x);
}

/* Send a message with len bytes behind the header, which are in place. */
static void
issue(rdata_t *rd, int owner, udi_ubit8_t type, unsigned len)
{
	udi_ubit8_t *m = rd->out_data;

	rd->cmd = C_BUILD;
	rd->owner = owner;
	rd->abort = A_NONE;
	rd->held = rd->late = rd->lost = FALSE;
	rd->type = type;
	rd->seq++;
	m[0] = type;
	put32(m + 1, len);
	m[5] = 0;			/* slot */
	m[6] = rd->seq;
	m[7] = m[8] = m[9] = 0;		/* the reader's own choice, if any */
	rd->out_len = HEADER + len;
	udi_buf_write(out_built, UDI_GCB(rd->out_x), m, rd->out_len, NULL, 0, 0,
		      rd->path);
}

/* The slot is free. st is for whoever waits. A client's answer is in msg. */
static void
cmd_end(rdata_t *rd, udi_status_t st, udi_ubit8_t *data, unsigned len)
{
	int owner = rd->owner;

	stop_timer(rd);
	rd->cmd = C_IDLE;
	rd->owner = W_NOBODY;
	rd->abort = A_NONE;
	rd->held = rd->late = rd->lost = FALSE;
	switch (owner) {
	case W_PROBE:
		bind_end(rd, st == UDI_OK ? NULL : "the reader does not answer");
		break;
	case W_CLIENT:
		if (st == UDI_OK && len > 0)
			reply(rd, data, len);
		else
			answer(rd, st);
		break;
	default:
		break;
	}
}

/* Nobody waits any more. cmd goes on. */
static void
cmd_leave(rdata_t *rd)
{
	rd->owner = W_NOBODY;
	if (!rd->grace)
		stop_timer(rd);
	if (rd->abort == A_NONE)
		rd->abort = A_WANTED;
}

static void
timer_expired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	udi_status_t st = rd->grace ? UDI_STAT_ABORTED : UDI_STAT_TIMEOUT;
	int owner = rd->owner;

	rd->timing = FALSE;
	if (rd->grace || rd->type == PC_ABORT)
		rd->lost = TRUE;
	rd->grace = FALSE;
	if (owner == W_PROBE && rd->cmd == C_WAIT && ++rd->tries < PROBE_TRIES) {
		probe(rd);
		return;
	}
	cmd_leave(rd);
	if (owner == W_PROBE)
		bind_end(rd, "the reader does not answer");
	else if (owner == W_CLIENT)
		answer(rd, st);
	run(rd);
}

static void
limit(rdata_t *rd, udi_ubit32_t ms)
{
	stop_timer(rd);
	rd->timing = TRUE;
	start_timer(timer_expired, rd->timer_gcb, ms);
}

static void
probe(rdata_t *rd)
{
	limit(rd, PROBE_MS);
	issue(rd, W_PROBE, PC_SLOT_STATUS, 0);
}

/*
 * The card has gone, or been replaced. A reader answers the running command
 * with an error then. QEMU's may drop it instead.
 */
static void
card_changed(rdata_t *rd, udi_boolean_t present)
{
	rd->present = present;
	rd->active = rd->owed = FALSE;
	if (rd->cmd == C_IDLE || rd->owner == W_PROBE || rd->grace ||
	    /* the report of the insertion that led to it */
	    (present && rd->type == PC_POWER_ON))
		return;
	limit(rd, GRACE_MS);
	rd->grace = TRUE;
}

static udi_status_t
error_status(const rdata_t *rd, udi_ubit8_t error)
{
	if (error == ERR_MUTE)
		return UDI_STAT_TIMEOUT;
	/* No reader lacks XfrBlock: QEMU means that the card failed. */
	if (error == ERR_UNSUPPORTED && rd->type != PC_XFR_BLOCK)
		return UDI_STAT_NOT_SUPPORTED;
	return error >= 1 && error <= 127 ? UDI_STAT_NOT_UNDERSTOOD :
					    UDI_STAT_HW_PROBLEM;
}

/* The complete message in msg is the answer to cmd. */
static void
cmd_answered(rdata_t *rd)
{
	udi_ubit8_t *m = rd->msg, icc = (udi_ubit8_t)ICC(m[7]);
	udi_ubit32_t len = rd->need - HEADER;
	udi_ubit8_t want = RDR_SLOT_STATUS;
	udi_status_t st = UDI_OK;

	if (rd->abort == A_ASKING) {	/* ctl_done() goes on */
		rd->late = TRUE;
		return;
	}
	if (rd->type == PC_ABORT && m[0] != RDR_SLOT_STATUS)
		return;			/* from the command that it aborts */

	if (icc == ICC_ABSENT)
		rd->present = FALSE;
	else if (icc < ICC_ABSENT)
		rd->present = TRUE;
	if (icc != ICC_ACTIVE)
		rd->active = FALSE;

	if (rd->type == PC_POWER_ON || rd->type == PC_XFR_BLOCK)
		want = RDR_DATA;
	else if (rd->type == PC_PARAMETERS)
		want = RDR_PARAMETERS;

	if (COMMAND(m[7]) == COMMAND_FAILED) {
		rd->last_error = m[8];
		st = error_status(rd, m[8]);
	} else if (m[0] != want || rd->size < rd->need)
		st = UDI_STAT_HW_PROBLEM;
	if (rd->type == PC_POWER_ON && icc == ICC_ABSENT)
		st = UDI_STAT_INVALID_STATE;
	else if (want != RDR_SLOT_STATUS && icc != ICC_ACTIVE && st == UDI_OK)
		st = rd->type == PC_POWER_ON ? UDI_STAT_HW_PROBLEM :
					       UDI_STAT_ABORTED;
	else if (rd->type == PC_XFR_BLOCK && icc == ICC_ABSENT)
		st = UDI_STAT_ABORTED;
	if (rd->type == PC_POWER_OFF && st == UDI_OK)
		rd->touched = rd->active = FALSE;
	if (st != UDI_OK || want == RDR_SLOT_STATUS) {
		cmd_end(rd, st, NULL, 0);
		return;
	}

	if (rd->type == PC_PARAMETERS) {
		/* QEMU leaves dwLength 0, so count what has come. */
		len = m[9] == 0 ? 5 : m[9] == 1 ? 7 : 0;
		if (len == 0)
			st = UDI_STAT_NOT_SUPPORTED;
		else if (rd->size < HEADER + len)
			st = UDI_STAT_HW_PROBLEM;
		cmd_end(rd, st, m + 9, (unsigned)len + 1);
		return;
	}
	if (len > UCCID_MAX_TPDU)
		st = UDI_STAT_DATA_OVERRUN;
	else if (len < 2 || (rd->type == PC_POWER_ON && len > UCCID_MAX_ATR))
		st = UDI_STAT_HW_PROBLEM;	/* no ATR, no SW1 and SW2 */
	else if (rd->type == PC_POWER_ON)
		rd->active = TRUE;
	cmd_end(rd, st, m + HEADER, (unsigned)len);
}

/* ---- the client's requests ----------------------------------------------- */

static void
request(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->cur;
	uccid_gio_params_t *params;
	udi_ubit32_t ms;

	switch (cb->op) {
	case UCCID_OP_INFO:
		reply(rd, rd->info, UCCID_INFO_SIZE);
		return;
	case UCCID_OP_STATUS:
		put32(rd->status, rd->active ? UCCID_ACTIVE :
		      rd->present ? UCCID_PRESENT : UCCID_ABSENT);
		put32(rd->status + 4, rd->changes);
		put32(rd->status + 8, rd->last_error);
		reply(rd, rd->status, UCCID_STATUS_SIZE);
		return;
	default:
		break;
	}
	switch (cb->op) {
	case UCCID_OP_POWER_ON:
		rd->active = FALSE;
		rd->touched = TRUE;
		limit(rd, ANSWER_MS);
		issue(rd, W_CLIENT, PC_POWER_ON, 0);
		return;
	case UCCID_OP_POWER_OFF:
		limit(rd, ANSWER_MS);
		issue(rd, W_CLIENT, PC_POWER_OFF, 0);
		return;
	default:
		break;
	}
	if (!rd->active) {
		answer(rd, UDI_STAT_INVALID_STATE);
		return;
	}
	if (cb->op == UCCID_OP_PARAMETERS) {
		limit(rd, ANSWER_MS);
		issue(rd, W_CLIENT, PC_PARAMETERS, 0);
		return;
	}
	params = cb->tr_params;
	ms = params->timeout_ms;
	if (ms == 0)
		ms = UCCID_DEFAULT_MS;
	limit(rd, ms < UCCID_MAX_MS ? ms : UCCID_MAX_MS);
	udi_buf_read(cb->data_buf, 0, params->request_length,
		     rd->out_data + HEADER);
	issue(rd, W_CLIENT, PC_XFR_BLOCK, (unsigned)params->request_length);
}

static void
next(rdata_t *rd)
{
	while (rd->child == K_BOUND && rd->cur == NULL && rd->q_n > 0 &&
	       rd->cmd == C_IDLE && !rd->out_fix) {
		rd->cur = rd->q[rd->q_head];
		rd->q_head = (rd->q_head + 1) % UCCID_QUEUE;
		rd->q_n--;
		request(rd);
	}
}

static void
queue_cancel(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb;

	while (rd->q_n > 0) {
		cb = rd->q[rd->q_head];
		rd->q_head = (rd->q_head + 1) % UCCID_QUEUE;
		rd->q_n--;
		udi_gio_xfer_nak(cb, st);
	}
	if (rd->cur != NULL && !rd->copying) {
		cmd_leave(rd);
		answer(rd, st);
	}
}

/* ---- the endpoints ------------------------------------------------------- */

static void
in_post(udi_usbdi_xfer_cb_t *x, udi_ubit8_t ep, udi_ubit8_t len)
{
	x->ep_addr = ep;
	x->flags = UDI_USBDI_XFER_IN | UDI_USBDI_XFER_SHORT_OK;
	x->result = UDI_USB_OK;
	udi_memset(x->setup, 0, sizeof x->setup);
	x->data_buf = NULL;
	x->length = len;
	x->actual = 0;
	x->timeout_ms = 0;
	udi_usbdi_xfer_req(x);
}

static void
listen(rdata_t *rd)
{
	if (!rd->opened || rd->dead || rd->stopping)
		return;
	if (!rd->int_busy && !rd->int_fix) {
		rd->int_busy = TRUE;
		in_post(rd->int_x, rd->ep_int, rd->int_len);
	}
	/* msg must keep its contents while it is held or copied */
	if (!rd->in_busy && !rd->in_fix && !rd->held && !rd->copying) {
		rd->in_busy = TRUE;
		in_post(rd->in_x, rd->ep_in, PACKET);
	}
}

/* Abort and clear requests, one at a time. */
static void
pipe_kick(rdata_t *rd)
{
	unsigned op;

	if (rd->pipe_now != 0 || rd->pipe_want == 0)
		return;
	op = rd->pipe_want & (0U - rd->pipe_want);	/* the lowest */
	rd->pipe_want &= ~op;
	rd->pipe_now = op;
	rd->pipe_cb->op = op & PIPE_ABORTS ? UDI_USBDI_PIPE_ABORT :
					     UDI_USBDI_PIPE_CLEAR_HALT;
	rd->pipe_cb->ep_addr =
		op & (PIPE_ABORT_OUT | PIPE_CLEAR_OUT) ? rd->ep_out :
		op & (PIPE_ABORT_IN | PIPE_CLEAR_IN) ? rd->ep_in : rd->ep_int;
	rd->pipe_cb->result = UDI_USB_OK;
	udi_usbdi_pipe_req(rd->pipe_cb);
}

/* The reader has gone, or as good as gone. */
static void
dev_dead(rdata_t *rd, const char *why)
{
	if (rd->dead)
		return;
	rd->dead = TRUE;
	udi_debug_printf("uccid: %s\n", why);
	rd->present = rd->active = rd->touched = rd->want_off = FALSE;
	rd->news = TRUE;
	if (rd->owner == W_PROBE)
		bind_end(rd, "the reader has gone");
	queue_cancel(rd, UDI_STAT_NOT_RESPONDING);
	stop_timer(rd);
	rd->owner = W_NOBODY;
	rd->abort = rd->abort == A_ASKING ? A_ASKING : A_NONE;
	rd->lost = TRUE;		/* settle() ends cmd */
}

/* A transfer failed: clear the halt, but not for ever. */
static udi_boolean_t
pipe_error(rdata_t *rd, int *errors, unsigned want, udi_ubit8_t result)
{
	if (rd->dead || rd->stopping)
		return FALSE;
	if (result == UDI_USB_NO_DEVICE) {
		dev_dead(rd, "the reader has gone");
		return FALSE;
	}
	udi_debug_printf("uccid: %s transfer failed (usb result %d)\n",
			 want == PIPE_CLEAR_OUT ? "bulk out" :
			 want == PIPE_CLEAR_IN ? "bulk in" : "interrupt",
			 (int)result);
	if (++*errors > MAX_ERRORS) {
		dev_dead(rd, "too many errors, giving up");
		return FALSE;
	}
	rd->pipe_want |= want;
	return TRUE;
}

static void
out_done(rdata_t *rd, udi_usbdi_xfer_cb_t *x)
{
	udi_ubit8_t result = x->result;

	if (x->data_buf != NULL)
		udi_buf_free(x->data_buf);
	x->data_buf = NULL;
	if (rd->dead || rd->stopping) {
		rd->cmd = C_IDLE;
		return;
	}
	rd->cmd = C_WAIT;
	if (result == UDI_USB_OK && x->actual < rd->out_len)
		result = UDI_USB_ERROR;
	if (result == UDI_USB_OK) {
		rd->out_errors = 0;
		if (rd->held) {
			rd->held = FALSE;
			cmd_answered(rd);
		}
		return;
	}
	rd->held = FALSE;
	rd->out_fix = pipe_error(rd, &rd->out_errors, PIPE_CLEAR_OUT, result);
	/* A reader without the second half of an abort refuses all commands. */
	if (rd->type == PC_ABORT)
		rd->abort = A_WANTED;
	else if (!rd->dead)
		cmd_end(rd, UDI_STAT_HW_PROBLEM, NULL, 0);
}

/* The message in msg is over: complete, or cut off by a short packet. */
static void
message(rdata_t *rd)
{
	const udi_ubit8_t *m = rd->msg;

	if ((rd->cmd != C_SEND && rd->cmd != C_WAIT) || m[5] != 0 ||
	    m[6] != rd->seq) {
		if (rd->owed && m[6] == rd->owed_seq &&
		    COMMAND(m[7]) != COMMAND_EXTEND)
			rd->owed = FALSE;
		rd->n_stale++;
		return;
	}
	if (COMMAND(m[7]) == COMMAND_EXTEND)
		return;			/* the client's timeout decides */
	if (rd->cmd == C_SEND)
		rd->held = TRUE;	/* USB reports the two in any order */
	else
		cmd_answered(rd);
}

static void
packet(rdata_t *rd, const udi_ubit8_t *p, unsigned n)
{
	udi_ubit32_t len;

	if (rd->got == 0) {
		if (n < HEADER) {	/* empty: the end of the last message */
			if (n > 0)
				rd->n_stale++;
			return;
		}
		len = get32(p + 1);
		if (len > 0x10000UL)	/* longer than any: it ends short */
			len = 0x10000UL;
		rd->need = HEADER + len;
	}
	if (rd->got < sizeof rd->msg)
		udi_memcpy(rd->msg + rd->got, p, n < sizeof rd->msg - rd->got ?
			   n : sizeof rd->msg - rd->got);
	rd->got += n;
	if (rd->got < rd->need && n == PACKET)
		return;
	rd->size = rd->got;
	rd->got = 0;
	message(rd);
}

static void
in_done(rdata_t *rd, udi_usbdi_xfer_cb_t *x)
{
	udi_ubit8_t p[PACKET];
	udi_size_t n = 0;

	rd->in_busy = FALSE;
	if (x->data_buf != NULL) {
		n = x->actual;
		if (n > sizeof p)
			n = sizeof p;
		if (n > x->data_buf->buf_size)
			n = x->data_buf->buf_size;
		udi_buf_read(x->data_buf, 0, n, p);
		udi_buf_free(x->data_buf);
		x->data_buf = NULL;
	}
	if (x->result == UDI_USB_OK) {
		rd->in_errors = 0;
		if (!rd->dead && !rd->stopping)
			packet(rd, p, (unsigned)n);
		return;
	}
	rd->got = 0;			/* cmd times out */
	rd->in_fix = pipe_error(rd, &rd->in_errors, PIPE_CLEAR_IN, x->result);
}

static void
int_done(rdata_t *rd, udi_usbdi_xfer_cb_t *x)
{
	udi_ubit8_t p[4];
	udi_size_t n = 0;
	udi_boolean_t present;

	rd->int_busy = FALSE;
	if (x->data_buf != NULL) {
		n = x->actual;
		if (n > sizeof p)
			n = sizeof p;
		if (n > x->data_buf->buf_size)
			n = x->data_buf->buf_size;
		udi_buf_read(x->data_buf, 0, n, p);
		udi_buf_free(x->data_buf);
		x->data_buf = NULL;
	}
	if (x->result != UDI_USB_OK) {
		rd->int_fix = pipe_error(rd, &rd->int_errors, PIPE_CLEAR_INT,
					 x->result);
		return;
	}
	rd->int_errors = 0;
	if (rd->dead || rd->stopping)
		return;
	if (n == 4 && p[0] == RDR_HW_ERROR) {
		udi_debug_printf("uccid: the reader reports hardware error "
				 "%d\n", (int)p[3]);
		return;
	}
	if (n < 2 || p[0] != RDR_SLOT_CHANGE)
		return;
	present = (p[1] & 1) != 0;	/* bit 1: it has changed */
	if (!(p[1] & 2) && present == rd->noticed)
		return;
	rd->noticed = present;
	rd->changes++;
	rd->news = TRUE;
	card_changed(rd, present);
}

/* ---- aborting ------------------------------------------------------------ */

/* The first half, a request on the default pipe. The second is a command. */
static void
abort_ask(rdata_t *rd)
{
	udi_usbdi_xfer_cb_t *x = rd->ctl_x;

	rd->abort = A_ASKING;
	x->ep_addr = 0;
	x->flags = UDI_USBDI_XFER_SETUP;
	x->result = UDI_USB_OK;
	udi_memset(x->setup, 0, sizeof x->setup);
	x->setup[0] = 0x21;		/* class, interface */
	x->setup[1] = REQ_ABORT;
	x->setup[3] = (udi_ubit8_t)(rd->seq + 1);	/* issue() counts it up */
	x->setup[4] = rd->intfc;
	x->data_buf = NULL;
	x->length = 0;
	x->actual = 0;
	x->timeout_ms = ABORT_MS;
	udi_usbdi_xfer_req(x);
}

static void
ctl_done(rdata_t *rd, const udi_usbdi_xfer_cb_t *x)
{
	rd->abort = A_NONE;
	if (x->result == UDI_USB_NO_DEVICE)
		dev_dead(rd, "the reader has gone");
	if (rd->dead || rd->stopping)
		rd->cmd = C_IDLE;
	else if (x->result == UDI_USB_OK) {
		limit(rd, ANSWER_MS);
		issue(rd, W_NOBODY, PC_ABORT, 0);
	} else {
		udi_debug_printf("uccid: the reader did not abort a command\n");
		rd->owed = !rd->late && !rd->lost;
		rd->owed_seq = rd->seq;
		cmd_end(rd, UDI_OK, NULL, 0);
	}
}

/* A command that nobody waits for: abort it, or see that it is over. */
static void
settle(rdata_t *rd)
{
	if (rd->cmd != C_WAIT || rd->owner != W_NOBODY || rd->abort == A_ASKING)
		return;
	/* The reader takes no other command before this one is answered or
	 * aborted, also if the card has gone. */
	if (rd->dead || (rd->lost && rd->type == PC_ABORT))
		cmd_end(rd, UDI_OK, NULL, 0);
	else if (rd->abort == A_WANTED && !rd->out_fix)
		abort_ask(rd);
}

/* ---- leaving ------------------------------------------------------------- */

/* The client has unbound: acknowledge once nothing of its is in use. */
static void
child_left(rdata_t *rd)
{
	udi_gio_bind_cb_t *cb = rd->child_unbind;

	if (rd->child != K_LEAVING || rd->copying || rd->event_cb == NULL)
		return;
	udi_cb_free(UDI_GCB(rd->event_cb));
	rd->event_cb = NULL;
	rd->child_unbind = NULL;
	rd->child = K_NONE;
	udi_gio_unbind_ack(cb);
}

static void
leave_expired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->leave_timing = FALSE;
	rd->given_up = TRUE;
	run(rd);
}

static void
leave(rdata_t *rd)
{
	udi_mgmt_cb_t *m = rd->unbind_mgmt;

	if (m == NULL || rd->child != K_NONE || rd->closing)
		return;
	/* The next driver starts with the same numbers and should not get an
	 * answer that was meant for this one. */
	if (!rd->dead && !rd->given_up &&
	    (rd->cmd != C_IDLE || rd->want_off || rd->owed)) {
		if (!rd->leave_timing) {
			rd->leave_timing = TRUE;
			start_timer(leave_expired, rd->leave_gcb, LEAVE_MS);
		}
		return;
	}
	rd->running = FALSE;
	if (!rd->stopping) {
		rd->stopping = TRUE;
		if (rd->leave_timing)
			udi_timer_cancel(rd->leave_gcb);
		rd->leave_timing = FALSE;
		stop_timer(rd);
		if (rd->cmd == C_SEND)
			rd->pipe_want |= PIPE_ABORT_OUT;
		else if (rd->cmd == C_WAIT && rd->abort != A_ASKING)
			rd->cmd = C_IDLE;
		if (rd->in_busy)
			rd->pipe_want |= PIPE_ABORT_IN;
		if (rd->int_busy)
			rd->pipe_want |= PIPE_ABORT_INT;
		pipe_kick(rd);
	}
	if (rd->cmd != C_IDLE || rd->in_busy || rd->int_busy ||
	    rd->pipe_now != 0 || rd->pipe_want != 0)
		return;
	if (rd->opened) {
		rd->closing = TRUE;
		rd->intfc_cb->op = UDI_USBDI_INTFC_CLOSE;
		rd->intfc_cb->result = UDI_USB_OK;
		udi_usbdi_intfc_req(rd->intfc_cb);
		return;
	}
	if (rd->di_bound) {
		rd->closing = TRUE;
		udi_usbdi_unbind_req(rd->bind_cb);
		return;
	}
	if (rd->int_x != NULL)
		udi_cb_free(UDI_GCB(rd->int_x));
	if (rd->in_x != NULL)
		udi_cb_free(UDI_GCB(rd->in_x));
	if (rd->out_x != NULL)
		udi_cb_free(UDI_GCB(rd->out_x));
	if (rd->ctl_x != NULL)
		udi_cb_free(UDI_GCB(rd->ctl_x));
	if (rd->pipe_cb != NULL)
		udi_cb_free(UDI_GCB(rd->pipe_cb));
	if (rd->intfc_cb != NULL)
		udi_cb_free(UDI_GCB(rd->intfc_cb));
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	if (rd->leave_gcb != NULL)
		udi_cb_free(rd->leave_gcb);
	if (rd->bind_cb != NULL)
		udi_cb_free(UDI_GCB(rd->bind_cb));
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	udi_debug_printf("uccid: released (%u stray messages)\n",
			 (unsigned)rd->n_stale);
	rd->unbind_mgmt = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
}

/* Something has changed: start whatever can start now. */
static void
run(rdata_t *rd)
{
	settle(rd);
	if (rd->want_off && rd->cmd == C_IDLE && !rd->out_fix && !rd->dead &&
	    !rd->stopping) {
		rd->want_off = FALSE;
		limit(rd, ANSWER_MS);
		issue(rd, W_OFF, PC_POWER_OFF, 0);
	}
	next(rd);
	listen(rd);
	pipe_kick(rd);
	indicate(rd);
	child_left(rd);
	leave(rd);
}

/* ---- udi_gio provider ops ------------------------------------------------ */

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
	rd->event_cb->event_params = NULL;
	rd->child = K_BOUND;
	udi_gio_bind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t), 0, 0, UDI_OK);
	run(rd);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = CHAN_RD(cb);

	if (!rd->running || rd->dead || rd->child != K_NONE ||
	    rd->unbind_mgmt != NULL) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child = K_BINDING;
	rd->news = FALSE;
	udi_cb_alloc(got_event_cb, UDI_GCB(cb), CB_GIO_EVENT,
		     UDI_GCB(cb)->channel);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = CHAN_RD(cb);

	if (rd->child != K_BOUND) {
		udi_gio_unbind_ack(cb);
		return;
	}
	rd->child = K_LEAVING;
	rd->child_unbind = cb;
	queue_cancel(rd, UDI_STAT_TERMINATED);
	/* The next client gets nothing that this one unlocked. */
	rd->want_off = rd->touched;
	rd->active = FALSE;
	run(rd);
}

static void
gio_event_res(udi_gio_event_cb_t *cb)
{
	rdata_t *rd = CHAN_RD(cb);

	rd->event_cb = cb;
	run(rd);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = CHAN_RD(cb);
	uccid_gio_params_t *params = cb->tr_params;
	udi_size_t size = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_status_t st = UDI_OK;

	switch (cb->op) {
	case UCCID_OP_EXCHANGE:
		if (params->request_length < 4 || params->request_length > size ||
		    params->request_length > UCCID_MAX_TPDU)
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	case UCCID_OP_POWER_OFF:
		if (size != 0)
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	case UCCID_OP_INFO:
	case UCCID_OP_STATUS:
	case UCCID_OP_POWER_ON:
	case UCCID_OP_PARAMETERS:
		if (size == 0)
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
		break;
	}
	if (st == UDI_OK) {
		if (rd->child != K_BOUND)
			st = UDI_STAT_TERMINATED;
		else if (rd->dead)
			st = UDI_STAT_NOT_RESPONDING;
		else if (rd->q_n == UCCID_QUEUE)
			st = UDI_STAT_BUSY;
	}
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % UCCID_QUEUE] = cb;
	rd->q_n++;
	run(rd);
}

/* ---- udi_usbdi client ops ------------------------------------------------ */

static void
bind_end(rdata_t *rd, const char *why)
{
	udi_channel_event_cb_t *cb = UDI_MCB(rd->bound_cb, udi_channel_event_cb_t);

	rd->bound_cb = NULL;
	if (why == NULL) {
		rd->running = TRUE;
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("uccid: bind failed: %s\n", why);
	udi_channel_event_complete(cb, UDI_STAT_CANNOT_BIND);
}

static void
di_xfer_ack(udi_usbdi_xfer_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)st;			/* cb->result has the USB detail */
	if (cb == rd->ctl_x)
		ctl_done(rd, cb);
	else if (cb == rd->out_x)
		out_done(rd, cb);
	else if (cb == rd->in_x)
		in_done(rd, cb);
	else
		int_done(rd, cb);
	run(rd);
}

static void
di_pipe_ack(udi_usbdi_pipe_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	unsigned op = rd->pipe_now;

	(void)st;
	rd->pipe_now = 0;
	if (cb->result == UDI_USB_NO_DEVICE)
		dev_dead(rd, "the reader has gone");
	/* If clearing failed, the next transfer will and is counted. */
	if (op == PIPE_CLEAR_OUT)
		rd->out_fix = FALSE;
	else if (op == PIPE_CLEAR_IN)
		rd->in_fix = FALSE;
	else if (op == PIPE_CLEAR_INT)
		rd->int_fix = FALSE;
	run(rd);
}

static void
di_event_ind(udi_usbdi_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event == UDI_USBDI_EV_DETACHED)
		dev_dead(rd, "the reader has gone");
	udi_usbdi_event_res(cb);
	run(rd);
}

/* The class descriptor. NULL, or what is wrong with the reader. */
static const char *
class_desc(rdata_t *rd, const udi_ubit8_t *d)
{
	udi_ubit32_t features = get32(d + 40);
	udi_ubit8_t *w = rd->info;

	put32(w, UCCID_GIO_VERSION);
	put32(w + 4, d[2] | (udi_ubit32_t)d[3] << 8);
	put32(w + 8, d[5]);
	put32(w + 12, get32(d + 6));
	put32(w + 16, get32(d + 10));
	put32(w + 20, get32(d + 14));
	put32(w + 24, get32(d + 19));
	put32(w + 28, get32(d + 23));
	put32(w + 32, features);
	if ((features & LEVEL_MASK) != LEVEL_TPDU)
		return "the reader does not exchange TPDUs";
	if ((features & FEATURES) != FEATURES)
		return "the reader leaves voltage, clock or bit rate to the host";
	if (get32(d + 44) < HEADER + UCCID_MAX_TPDU)
		return "the reader's messages are too short";
	return NULL;
}

/* Alternate setting 0 of the interface. NULL, or what is wrong. */
static const char *
parse(rdata_t *rd, udi_buf_t *buf)
{
	udi_ubit8_t d[256];
	udi_size_t n = buf != NULL ? buf->buf_size : 0, at;
	udi_boolean_t ours = FALSE;
	const char *why = "no class descriptor";
	const udi_ubit8_t *p;
	unsigned size;

	if (n > sizeof d)
		n = sizeof d;
	if (n < 18)
		return "no descriptors";
	udi_buf_read(buf, 0, n, d);
	for (at = 18; at + 2 <= n && d[at] >= 2 && at + d[at] <= n; at += d[at]) {
		p = d + at;
		if (p[1] == 4 && p[0] >= 9)		/* INTERFACE */
			ours = p[2] == rd->intfc && p[3] == 0;
		if (!ours)
			continue;
		if (p[1] == CLASS_DESC && p[0] >= CLASS_DESC_LEN)
			why = class_desc(rd, p);
		if (p[1] != 5 || p[0] < 7)		/* ENDPOINT */
			continue;
		size = p[4] | (p[5] & 7U) << 8;
		if ((p[3] & 3) == UDI_USB_EP_INTR && (p[2] & 0x80) &&
		    size >= 2 && size <= PACKET) {
			rd->ep_int = p[2];
			rd->int_len = (udi_ubit8_t)size;
		} else if ((p[3] & 3) == UDI_USB_EP_BULK && size == PACKET) {
			if (p[2] & 0x80)
				rd->ep_in = p[2];
			else
				rd->ep_out = p[2];
		}
	}
	if (why == NULL && (rd->ep_in == 0 || rd->ep_out == 0 || rd->ep_int == 0))
		why = "endpoints are missing or odd";
	return why;
}

static void
di_bind_ack(udi_usbdi_bind_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	const char *why = "no USB device";

	if (st == UDI_OK) {
		rd->di_bound = TRUE;
		rd->intfc = cb->intfc_num;
		why = parse(rd, cb->desc_buf);
		if (why == NULL && cb->max_xfer < HEADER + UCCID_MAX_TPDU)
			why = "the bus driver's transfers are too short";
	}
	if (cb->desc_buf != NULL)
		udi_buf_free(cb->desc_buf);
	cb->desc_buf = NULL;
	if (why != NULL) {
		bind_end(rd, why);
		return;
	}
	rd->intfc_cb->op = UDI_USBDI_INTFC_OPEN;
	rd->intfc_cb->alt_setting = 0;
	rd->intfc_cb->result = UDI_USB_OK;
	rd->intfc_cb->flags = 0;
	udi_usbdi_intfc_req(rd->intfc_cb);
}

static void
di_unbind_ack(udi_usbdi_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	rd->di_bound = rd->closing = FALSE;
	leave(rd);
}

static void
di_intfc_ack(udi_usbdi_intfc_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->closing) {
		rd->opened = rd->closing = FALSE;
		leave(rd);
		return;
	}
	if (st != UDI_OK) {
		bind_end(rd, "no pipes");
		return;
	}
	rd->opened = TRUE;
	probe(rd);
	run(rd);
}

/* the bind's allocations, one after the other */
static void
path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	rd->bind_cb->meta_version = UDI_USBDI_VERSION;
	udi_usbdi_bind_req(rd->bind_cb);
}

static void
cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_channel_t chan = rd->di_chan;

	if (new_cb != NULL) {
		new_cb->context = rd;
		if (rd->intfc_cb == NULL)
			rd->intfc_cb = UDI_MCB(new_cb, udi_usbdi_intfc_cb_t);
		else if (rd->pipe_cb == NULL)
			rd->pipe_cb = UDI_MCB(new_cb, udi_usbdi_pipe_cb_t);
		else if (rd->timer_gcb == NULL)
			rd->timer_gcb = new_cb;
		else if (rd->leave_gcb == NULL)
			rd->leave_gcb = new_cb;
		else if (rd->ctl_x == NULL)
			rd->ctl_x = UDI_MCB(new_cb, udi_usbdi_xfer_cb_t);
		else if (rd->out_x == NULL)
			rd->out_x = UDI_MCB(new_cb, udi_usbdi_xfer_cb_t);
		else if (rd->in_x == NULL)
			rd->in_x = UDI_MCB(new_cb, udi_usbdi_xfer_cb_t);
		else
			rd->int_x = UDI_MCB(new_cb, udi_usbdi_xfer_cb_t);
	}
	if (rd->intfc_cb == NULL)
		udi_cb_alloc(cb_got, gcb, CB_INTFC, chan);
	else if (rd->pipe_cb == NULL)
		udi_cb_alloc(cb_got, gcb, CB_PIPE, chan);
	else if (rd->leave_gcb == NULL)
		udi_cb_alloc(cb_got, gcb, CB_GCB, UDI_NULL_CHANNEL);
	else if (rd->int_x == NULL)
		udi_cb_alloc(cb_got, gcb, CB_XFER, chan);
	else
		udi_buf_path_alloc(path_got, gcb);
}

static void
di_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = UDI_GCB(cb);
	rd->di_chan = UDI_GCB(cb)->channel;
	rd->bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb,
			      udi_usbdi_bind_cb_t);
	cb_got(UDI_GCB(cb), NULL);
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
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->running || rd->dead) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		attrstr(&cb->attr_list[0], "gio_type", "ccid");
		attrstr(&cb->attr_list[1], "address_locator", "0");
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
		return;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:		/* there is never a second child */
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
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_enumerate_cb_t *e = rd->enum_new;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->unbind_mgmt != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	if (e != NULL) {
		rd->enum_new = NULL;
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	}
	rd->unbind_mgmt = cb;
	run(rd);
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
static udi_usbdi_client_ops_t di_ops = {
	di_channel_event_ind, di_bind_ack, di_unbind_ack, di_intfc_ack,
	di_xfer_ack, di_pipe_ack, di_event_ind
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
	{ OPS_DI, META_DI, UDI_USBDI_CLIENT_OPS_NUM, 0,
	  (udi_ops_vector_t *)&di_ops, op_flags },
	{ OPS_GIO, META_GIO, UDI_GIO_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&gio_ops, op_flags },
	{ 0, 0, 0, 0, NULL, NULL }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BIND, META_DI, UDI_USBDI_BIND_CB_NUM, 0, 0, NULL },
	{ CB_INTFC, META_DI, UDI_USBDI_INTFC_CB_NUM, 0, 0, NULL },
	{ CB_XFER, META_DI, UDI_USBDI_XFER_CB_NUM, 0, 0, NULL },
	{ CB_PIPE, META_DI, UDI_USBDI_PIPE_CB_NUM, 0, 0, NULL },
	{ CB_GIO_EVENT, META_GIO, UDI_GIO_EVENT_CB_NUM, 0, 0, NULL },
	{ 0, 0, 0, 0, 0, NULL }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0, 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
