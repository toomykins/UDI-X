/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * See uart_core.h.
 *
 * One trans runs at a time, on io_gcb. The preprocessing of an interrupt
 * masks its cause and passes the event on. The service trans then empties the
 * receive FIFO, fills the transmit FIFO and unmasks what is wanted: the
 * receive interrupt while the ring has room, the transmit interrupt only
 * after there was something to send. While a client is bound a tick of
 * UC_TICK_MS runs the same service, for lost interrupts, for DRAIN, and for a
 * platform without the interrupts.
 *
 * When the ring is full the driver leaves bytes in the FIFO, and the hardware
 * drops what arrives after that.
 *
 * The driver takes the line for idle when the FIFO has been empty for as long
 * as a character takes.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#ifndef UDI_X_SERIAL_VERSION
#define UDI_X_SERIAL_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_serial.h>
#include "uart_core.h"

#define UC_META_BUS	1
#define UC_META_SER	2

#define UC_OPS_BUS	1
#define UC_OPS_SER	2
#define UC_OPS_INTR	3

#define UC_CB_BUS_BIND		1
#define UC_CB_INTR_ATTACH	2
#define UC_CB_INTR_EVENT	3
#define UC_CB_INTR_DETACH	4
#define UC_CB_GCB		5
#define UC_CB_RX		6

#define UC_N_EVENT	4	/* interrupt event cbs, for each interrupt */
#define UC_N_IRQ	2
#define UC_N_RX		4	/* rx cbs we own */
#define UC_TXQ		32	/* tx_reqs outstanding (max_req) */
#define UC_RING		1024	/* receive buffer */
#define UC_TICK_MS	20
#define UC_LINE_WAIT	25	/* ticks that SET_LINE waits for the FIFO */
#define UC_CHAR_BITS	13	/* a character with parity and two stop bits, and one more */

/* ---- state --------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} uc_chan_t;

enum { C_NONE, C_BINDING, C_BOUND, C_UNBINDING };

/* the control request in cur; K_LAST: it is over when the trans is */
enum { K_NONE, K_SETTLE, K_LAST, K_DRAIN, K_BREAK_DRAIN, K_BREAK };

typedef struct {
	udi_init_context_t init_context;

	/* parent */
	udi_cb_t	*bind_event;
	udi_bus_bind_cb_t *bus_cb;
	udi_pio_handle_t pio, isr[UC_N_IRQ];
	udi_ubit8_t	*mem;
	udi_cb_t	*io_gcb, *tick_gcb;
	udi_channel_t	intr_chan[UC_N_IRQ];
	udi_boolean_t	attached[UC_N_IRQ], detaching;
	int		step, irq;
	udi_ubit32_t	clk;
	udi_ubit8_t	attr[64];
	udi_boolean_t	running;
	udi_mgmt_cb_t	*unbind_mgmt;
	udi_enumerate_cb_t *enum_new;

	/* the engine */
	int		label;		/* the trans that runs, 0 if none */
	udi_boolean_t	due;		/* a service is wanted */
	udi_boolean_t	gone;
	udi_ubit8_t	clear, clearing; /* UDI_X_SERIAL_FLUSH_*: wanted, and
					    being done */
	udi_boolean_t	ticking;
	udi_ubit32_t	ticks;

	/* the line */
	udi_ubit32_t	regs[UART_REGS];
	udi_ubit8_t	flow, xon, xoff;
	unsigned	high, low;	/* ring levels for XOFF and XON */
	udi_boolean_t	throttled;	/* we sent XOFF */
	udi_boolean_t	held;		/* the far end did */

	/* child */
	int		child;
	udi_channel_t	child_chan;
	udi_x_serial_bind_cb_t *child_cb;	/* bind or unbind request */
	udi_boolean_t	closed;		/* C_UNBINDING: the UART is off */

	/* receive */
	udi_ubit8_t	ring[UC_RING];
	unsigned	r_head, r_len;
	udi_ubit16_t	rx_flags;	/* for the next rx_ind */
	udi_boolean_t	pend_gone;
	udi_x_serial_data_cb_t *rx_free[UC_N_RX];
	int		n_rx, n_rx_free;

	/* transmit */
	udi_x_serial_data_cb_t *txq[UC_TXQ];
	int		t_head, t_n;
	unsigned	t_off;		/* bytes sent of the first one */
	int		t_flush;	/* the first so many are to be aborted */
	udi_ubit8_t	flow_char;	/* XON or XOFF to send, 0 if none */
	udi_boolean_t	batch_flow;	/* the batch begins with it */
	udi_boolean_t	tx_wait;	/* for the interrupt after a batch */
	udi_boolean_t	tx_empty;	/* the FIFO is, since empty_at */
	udi_timestamp_t	empty_at, sent_at;	/* sent_at: bytes went in */
	udi_boolean_t	tx_idle;	/* the last byte has left the wire */
	udi_ubit32_t	char_us;	/* what a character takes at most */
	udi_ubit32_t	baud;		/* until the first SET_LINE */

	/* control */
	udi_x_serial_ctrl_cb_t *ctrlq[UDI_X_SERIAL_CTRL_MAX];
	int		c_head, c_n;
	udi_x_serial_ctrl_cb_t *cur;
	int		k;
	udi_ubit32_t	k_ticks;	/* when it began to wait */
	udi_x_serial_ctrl_cb_t *flushq[UDI_X_SERIAL_CTRL_MAX];
	int		f_n, f_run;	/* f_run: the service will do them */

	/* since the client's bind */
	udi_ubit32_t	st_rx, st_tx, st_err[4];	/* as uart_hw.error */
	udi_ubit32_t	err_seen;	/* UART_M_ERRORS, the last time */
} uc_rdata_t;

#define CHAN_RD(cb)	((uc_rdata_t *)((uc_chan_t *)UDI_GCB(cb)->context)->rdata)

static void kick(uc_rdata_t *rd);
static void ctrl_step(uc_rdata_t *rd);
static void bind_probed(uc_rdata_t *rd);
static udi_ubit32_t first_line(udi_ubit32_t clk, udi_ubit32_t *regs);
static void child_bind_done(uc_rdata_t *rd);
static void child_close(uc_rdata_t *rd);
static void teardown_try(uc_rdata_t *rd);

static udi_ubit32_t
get(uc_rdata_t *rd, unsigned off)
{
	return *(udi_ubit32_t *)(void *)(rd->mem + off);
}

static void
put(uc_rdata_t *rd, unsigned off, udi_ubit32_t v)
{
	*(udi_ubit32_t *)(void *)(rd->mem + off) = v;
}

/* ---- transmit ------------------------------------------------------------ */

static void
tx_ack_first(uc_rdata_t *rd, udi_status_t st)
{
	udi_x_serial_data_cb_t *cb = rd->txq[rd->t_head];

	cb->count = (udi_ubit8_t)rd->t_off;
	rd->t_off = 0;
	rd->t_head = (rd->t_head + 1) % UC_TXQ;
	rd->t_n--;
	if (rd->t_flush > 0)
		rd->t_flush--;
	udi_x_serial_tx_ack(cb, st);
}

/* may the client's data go out? */
static udi_boolean_t
tx_open(uc_rdata_t *rd)
{
	return rd->child == C_BOUND && !rd->held && rd->t_flush == 0 &&
		(rd->k == K_NONE || rd->k == K_DRAIN || rd->k == K_BREAK_DRAIN);
}

static udi_boolean_t
flow_char_open(uc_rdata_t *rd)
{
	return rd->child == C_BOUND && rd->flow_char != 0 &&
		(rd->k == K_NONE || rd->k == K_DRAIN || rd->k == K_BREAK_DRAIN);
}

/* copy what goes out next, and say how much */
static unsigned
tx_batch(uc_rdata_t *rd)
{
	udi_ubit8_t *to = rd->mem + UART_M_TX;
	unsigned n = 0, off = rd->t_off, k;
	int i;

	rd->batch_flow = flow_char_open(rd);
	if (rd->batch_flow)
		to[n++] = rd->flow_char;
	if (!tx_open(rd))
		return n;
	for (i = 0; i < rd->t_n && n < UART_TXMAX; i++, off = 0) {
		udi_x_serial_data_cb_t *cb = rd->txq[(rd->t_head + i) % UC_TXQ];

		k = cb->count - off;
		if (k > UART_TXMAX - n)
			k = UART_TXMAX - n;
		udi_memcpy(to + n, cb->data + off, k);
		n += k;
	}
	return n;
}

/* the FIFO took the first n bytes of the batch */
static void
tx_sent(uc_rdata_t *rd, unsigned n)
{
	unsigned left;

	if (rd->batch_flow && n > 0) {
		/* XON may have become due while the XOFF was on its way */
		if (rd->flow_char == rd->mem[UART_M_TX])
			rd->flow_char = 0;
		n--;
	}
	rd->st_tx += n;
	while (n > 0) {
		left = rd->txq[rd->t_head]->count - rd->t_off;
		if (n < left) {
			rd->t_off += n;
			return;
		}
		n -= left;
		rd->t_off += left;
		tx_ack_first(rd, UDI_OK);
	}
}

/* ---- receive ------------------------------------------------------------- */

/* tell the far end when the ring fills up and when there is room again */
static void
throttle(uc_rdata_t *rd)
{
	if (!(rd->flow & UDI_X_SERIAL_FLOW_XON_IN))
		return;
	if (!rd->throttled && rd->r_len >= rd->high) {
		rd->throttled = TRUE;
		rd->flow_char = rd->xoff;
	} else if (rd->throttled && rd->r_len <= rd->low) {
		rd->throttled = FALSE;
		rd->flow_char = rd->xon;
	}
}

static void
rx_deliver(uc_rdata_t *rd)
{
	udi_x_serial_data_cb_t *cb;
	unsigned n;

	while (rd->child == C_BOUND && rd->n_rx_free > 0 &&
	       (rd->r_len > 0 || rd->rx_flags != 0 || rd->pend_gone)) {
		cb = rd->rx_free[--rd->n_rx_free];
		for (n = 0; n < UDI_X_SERIAL_DATA_MAX && rd->r_len > 0; n++) {
			cb->data[n] = rd->ring[rd->r_head];
			rd->r_head = (rd->r_head + 1) % UC_RING;
			rd->r_len--;
		}
		cb->count = (udi_ubit8_t)n;
		cb->flags = rd->rx_flags;
		rd->rx_flags = 0;
		if (n == 0 && cb->flags == 0) {
			rd->pend_gone = FALSE;
			cb->flags |= UDI_X_SERIAL_RX_GONE;
		}
		cb->modem = 0;
		cb->modem_delta = 0;
		cb->reserved[0] = cb->reserved[1] = cb->reserved[2] = 0;
		cb->time.sec = cb->time.nsec = 0;	/* unknown */
		udi_x_serial_rx_ind(cb);
	}
	throttle(rd);
}

static void
rx_store(uc_rdata_t *rd, unsigned n)
{
	unsigned i;
	udi_ubit8_t c;

	for (i = 0; i < n; i++) {
		c = rd->mem[UART_M_RX + i];
		if ((rd->flow & UDI_X_SERIAL_FLOW_XON_OUT) &&
		    (c == rd->xon || c == rd->xoff)) {
			rd->held = c == rd->xoff;
			continue;
		}
		rd->ring[(rd->r_head + rd->r_len) % UC_RING] = c;
		rd->r_len++;
		rd->st_rx++;
	}
}

/* The hardware does not say which byte an error belongs to. */
static void
rx_errors(uc_rdata_t *rd, udi_ubit32_t now)
{
	static const udi_ubit16_t flag[4] = {
		UDI_X_SERIAL_RX_OVERRUN, UDI_X_SERIAL_RX_PARITY,
		UDI_X_SERIAL_RX_FRAMING, UDI_X_SERIAL_RX_BREAK
	};
	udi_ubit32_t fresh = uart_hw.errors_stay ? now & ~rd->err_seen : now;
	int i;

	rd->err_seen = now;
	for (i = 0; i < 4; i++) {
		if (fresh & uart_hw.error[i]) {
			rd->st_err[i]++;
			rd->rx_flags |= flag[i] | UDI_X_SERIAL_RX_ERR_IMPRECISE;
		}
	}
}

/* ---- the engine ---------------------------------------------------------- */

static void trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		       udi_ubit16_t result);

static void
run(uc_rdata_t *rd, udi_index_t label)
{
	rd->label = label;
	udi_pio_trans(trans_done, rd->io_gcb, rd->pio, label, NULL, rd->mem);
}

static udi_ubit32_t
rx_interrupt(uc_rdata_t *rd)
{
	return rd->attached[0] && rd->child == C_BOUND && rd->r_len < UC_RING ?
		uart_hw.rx_ie : 0;
}

static void
have_rate(uc_rdata_t *rd, udi_ubit32_t baud)
{
	rd->char_us = UC_CHAR_BITS * 1000000UL / baud + 1000;
}

/* program the line as rd has it */
static void
run_line(uc_rdata_t *rd, unsigned clear)
{
	int i;

	for (i = 0; i < UART_REGS; i++)
		put(rd, UART_M_LINE(i), rd->regs[i]);
	put(rd, UART_M_CLEAR, clear);
	put(rd, UART_M_IE, rx_interrupt(rd));
	run(rd, UART_L_LINE);
}

static void
run_service(uc_rdata_t *rd)
{
	unsigned n, room;

	rd->due = FALSE;
	rd->clearing = rd->clear;
	rd->clear = 0;
	rd->f_run = rd->f_n;
	n = tx_batch(rd);
	room = rd->child == C_BOUND ? UC_RING - rd->r_len : 0;
	put(rd, UART_M_CLEAR, rd->clearing & UDI_X_SERIAL_FLUSH_RX ?
	    uart_hw.rx_fifo : 0);
	put(rd, UART_M_TXRESET, rd->clearing & UDI_X_SERIAL_FLUSH_TX ? 1 : 0);
	put(rd, UART_M_RXROOM, room > UART_RXMAX ? UART_RXMAX : room);
	put(rd, UART_M_TXN, n);
	put(rd, UART_M_GONE, 0);
	/* without a handler the line has to stay low */
	put(rd, UART_M_IE, rx_interrupt(rd) |
	    (rd->attached[uart_hw.tx_irq] && n > 0 ? uart_hw.tx_ie : 0));
	rd->tx_wait = n > 0;
	run(rd, UART_L_SERVICE);
}

static void
ctrl_ack(udi_x_serial_ctrl_cb_t *cb, udi_status_t st)
{
	cb->modem = 0;
	udi_x_serial_ctrl_ack(cb, st);
}

/* the request in cur is over */
static void
cur_done(uc_rdata_t *rd, udi_status_t st)
{
	udi_x_serial_ctrl_cb_t *cb = rd->cur;

	rd->cur = NULL;
	rd->k = K_NONE;
	if (cb != NULL)
		ctrl_ack(cb, st);
}

/* answer everything that the client waits for */
static void
abort_all(uc_rdata_t *rd, udi_status_t st)
{
	udi_x_serial_ctrl_cb_t *cb;

	while (rd->t_n > 0)
		tx_ack_first(rd, st);
	cur_done(rd, st);
	while (rd->c_n > 0) {
		cb = rd->ctrlq[rd->c_head];
		rd->c_head = (rd->c_head + 1) % UDI_X_SERIAL_CTRL_MAX;
		rd->c_n--;
		ctrl_ack(cb, st);
	}
	while (rd->f_n > 0)
		ctrl_ack(rd->flushq[--rd->f_n], st);
	rd->f_run = 0;
	rd->clear = 0;
	rd->flow_char = 0;
}

static void
tick_stop(uc_rdata_t *rd)
{
	if (rd->ticking) {
		rd->ticking = FALSE;
		udi_timer_cancel(rd->tick_gcb);
	}
}

static void
gone(uc_rdata_t *rd)
{
	udi_debug_printf("%s: the UART has gone away\n", uart_hw.name);
	rd->gone = TRUE;
	tick_stop(rd);
	abort_all(rd, UDI_STAT_NOT_RESPONDING);
	if (rd->child == C_BINDING) {
		child_bind_done(rd);
		return;
	}
	rd->pend_gone = TRUE;
	rx_deliver(rd);
}

/* the FLUSH requests that the service carried out */
static void
flush_done(uc_rdata_t *rd)
{
	udi_x_serial_ctrl_cb_t *cb;
	int i;

	if (rd->clearing & UDI_X_SERIAL_FLUSH_RX) {
		rd->r_head = rd->r_len = 0;
		rd->rx_flags = 0;
	}
	if (rd->clearing & UDI_X_SERIAL_FLUSH_TX) {
		while (rd->t_flush > 0)
			tx_ack_first(rd, UDI_STAT_ABORTED);
	}
	rd->clearing = 0;
	while (rd->f_run > 0) {
		cb = rd->flushq[0];
		rd->f_run--;
		rd->f_n--;
		for (i = 0; i < rd->f_n; i++)
			rd->flushq[i] = rd->flushq[i + 1];
		ctrl_ack(cb, UDI_OK);
	}
}

static udi_boolean_t
passed(udi_timestamp_t since, udi_ubit32_t us)
{
	udi_time_t t = udi_time_since(since);

	return t.seconds > us / 1000000UL ||
		(t.seconds == us / 1000000UL && t.nanoseconds / 1000 >= us % 1000000UL);
}

/* has the last byte left the wire? */
static void
idle_check(uc_rdata_t *rd)
{
	udi_ubit32_t status = get(rd, UART_M_STATUS);

	if (get(rd, UART_M_TXDONE) != 0) {
		rd->tx_empty = rd->tx_idle = FALSE;
		rd->sent_at = udi_time_current();
	} else if ((status & uart_hw.tx_empty) != uart_hw.tx_empty) {
		rd->tx_empty = FALSE;
		rd->tx_idle = uart_hw.tx_full != 0 && !(status & uart_hw.tx_full) &&
			passed(rd->sent_at, uart_hw.fifo * rd->char_us);
	} else if (!rd->tx_empty) {
		rd->tx_empty = TRUE;
		rd->empty_at = udi_time_current();
	} else {
		rd->tx_idle = passed(rd->empty_at, rd->char_us);
	}
}

static void
service_done(uc_rdata_t *rd)
{
	if (get(rd, UART_M_GONE) != 0) {
		gone(rd);
		return;
	}
	idle_check(rd);
	tx_sent(rd, (unsigned)get(rd, UART_M_TXDONE));
	flush_done(rd);
	rx_errors(rd, get(rd, UART_M_ERRORS));
	/* Some hardware does not interrupt again for what is left. */
	if (get(rd, UART_M_RXN) != 0 && get(rd, UART_M_RXN) == get(rd, UART_M_RXROOM))
		rd->due = TRUE;
	rx_store(rd, (unsigned)get(rd, UART_M_RXN));
	rx_deliver(rd);
}

static void
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	uc_rdata_t *rd = gcb->context;
	int label = rd->label;

	(void)buf;
	(void)result;
	rd->label = 0;
	/* What an incomplete list left in the memory is not to be trusted. */
	if (st != UDI_OK)
		put(rd, UART_M_GONE, 1);
	if (label == UART_L_PROBE) {
		bind_probed(rd);
		return;
	}
	if (st != UDI_OK)
		gone(rd);
	else if (label == UART_L_SERVICE)
		service_done(rd);
	else if (rd->k == K_LAST && rd->child == C_BINDING)
		child_bind_done(rd);
	else if (rd->k == K_LAST)
		cur_done(rd, UDI_OK);
	kick(rd);
}

/* start the next trans, if one is wanted and none runs */
static void
kick(uc_rdata_t *rd)
{
	if (rd->label != 0 || !rd->running)
		return;
	if (rd->child == C_UNBINDING) {
		child_close(rd);
		return;
	}
	if (rd->child == C_NONE) {
		teardown_try(rd);
		return;
	}
	if (rd->gone)
		return;
	ctrl_step(rd);
	if (rd->label != 0 || rd->gone)
		return;
	/*
	 * New data starts a service unless a batch went out and its interrupt
	 * is still to come.  So a full FIFO is not asked again and again.
	 */
	if (rd->due || (!rd->tx_wait && (flow_char_open(rd) ||
					 (rd->t_n > 0 && tx_open(rd)))))
		run_service(rd);
}

static void
tick(void *context, udi_ubit32_t nmissed)
{
	uc_rdata_t *rd = context;

	rd->ticks += 1 + nmissed;
	rd->due = TRUE;
	rd->tx_wait = FALSE;
	kick(rd);
}

/* ---- control ------------------------------------------------------------- */

/* take SET_LINE's values over, all or none */
static udi_status_t
line_set(uc_rdata_t *rd, udi_x_serial_ctrl_cb_t *cb)
{
	unsigned high = cb->xoff_limit != 0 ? cb->xoff_limit : UC_RING * 3 / 4;
	unsigned low = cb->xon_limit != 0 ? cb->xon_limit : UC_RING / 4;
	udi_ubit32_t regs[UART_REGS], rate;
	uart_line_t line;

	line.baud = cb->baud;
	line.data_bits = cb->data_bits;
	line.parity = cb->parity;
	line.stop_bits = cb->stop_bits;
	if (cb->data_bits == 9 ||
	    (cb->flow & ~(unsigned)UDI_X_SERIAL_FLOW_XON_XOFF))
		return UDI_STAT_NOT_SUPPORTED;
	if (high > UC_RING ||
	    (cb->xoff_limit != 0 && cb->xon_limit != 0 && low >= high))
		return UDI_STAT_INVALID_STATE;
	rate = uart_hw.line(rd->clk, &line, regs);
	if (rate == 0)
		return UDI_STAT_INVALID_STATE;
	if (low >= high)		/* one of them is the default */
		low = high / 2;
	udi_memcpy(rd->regs, regs, sizeof (regs));
	cb->baud = rate;
	/* do not leave the far end stopped by a character of the old mode */
	if (rd->throttled && !(cb->flow & UDI_X_SERIAL_FLOW_XON_IN)) {
		rd->throttled = FALSE;
		rd->flow_char = rd->xon;
	}
	if (!(cb->flow & UDI_X_SERIAL_FLOW_XON_OUT))
		rd->held = FALSE;
	rd->flow = cb->flow;
	rd->xon = cb->xon_char != 0 ? cb->xon_char : 0x11;
	rd->xoff = cb->xoff_char != 0 ? cb->xoff_char : 0x13;
	rd->high = high;
	rd->low = low;
	return UDI_OK;
}

/* at least so long has passed since the current request began to wait */
static udi_boolean_t
waited(uc_rdata_t *rd, udi_ubit32_t ms)
{
	return rd->ticks - rd->k_ticks > ms / UC_TICK_MS + (ms % UC_TICK_MS != 0);
}

/* move the current request along, or start the next one.  No trans runs. */
static void
ctrl_step(uc_rdata_t *rd)
{
	udi_x_serial_ctrl_cb_t *cb;
	udi_status_t st;
	udi_ubit32_t ms;

	for (;;) {
		cb = rd->cur;
		switch (rd->k) {
		case K_NONE:
			if (rd->c_n == 0)
				return;
			cb = rd->cur = rd->ctrlq[rd->c_head];
			rd->c_head = (rd->c_head + 1) % UDI_X_SERIAL_CTRL_MAX;
			rd->c_n--;
			rd->k_ticks = rd->ticks;
			/* idle has to be seen after what went before */
			rd->tx_empty = rd->tx_idle = FALSE;
			rd->due = TRUE;
			if (cb->op == UDI_X_SERIAL_CTRL_SET_LINE) {
				st = line_set(rd, cb);
				if (st != UDI_OK) {
					cur_done(rd, st);
					continue;
				}
				rd->k = K_SETTLE;
			} else {
				rd->k = cb->op == UDI_X_SERIAL_CTRL_BREAK ?
					K_BREAK_DRAIN : K_DRAIN;
			}
			return;
		case K_SETTLE:
			/* let what is in the FIFO go out at the old rate */
			if (!rd->tx_idle && !waited(rd, UC_LINE_WAIT * UC_TICK_MS))
				return;
			rd->k = K_LAST;
			have_rate(rd, rd->child == C_BINDING ? rd->baud : cb->baud);
			run_line(rd, rd->child == C_BINDING ? uart_hw.rx_fifo : 0);
			return;
		case K_DRAIN:
		case K_BREAK_DRAIN:
			if (rd->t_n > 0 || rd->flow_char != 0 || !rd->tx_idle) {
				ms = rd->k == K_DRAIN ? cb->arg :
					UDI_X_SERIAL_BREAK_DRAIN_MS;
				if (ms == 0 || !waited(rd, ms))
					return;
				cur_done(rd, UDI_STAT_TIMEOUT);
				continue;
			}
			if (rd->k == K_DRAIN) {
				cur_done(rd, UDI_OK);
				continue;
			}
			rd->k = K_BREAK;
			rd->k_ticks = rd->ticks;
			put(rd, UART_M_BREAK, 1);
			run(rd, UART_L_BREAK);
			return;
		case K_BREAK:
			if (!waited(rd, cb->arg))
				return;
			rd->k = K_LAST;
			put(rd, UART_M_BREAK, 0);
			run(rd, UART_L_BREAK);
			return;
		default:
			return;
		}
	}
}

/* ---- interrupts ---------------------------------------------------------- */

static void
uc_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	uc_rdata_t *rd = UDI_GCB(cb)->context;

	(void)flags;
	udi_intr_event_rdy(cb);		/* masked until the service */
	rd->due = TRUE;
	rd->tx_wait = FALSE;
	kick(rd);
}

static void
uc_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- udi_x_serial provider ops ------------------------------------------- */

/* (udi_channel_op_abort is not acted on: the operation runs its course) */
static void
uc_ser_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
rx_cbs_free(uc_rdata_t *rd)
{
	while (rd->n_rx_free > 0)
		udi_cb_free(UDI_GCB(rd->rx_free[--rd->n_rx_free]));
	rd->n_rx = 0;
}

/* the line is set up, or the UART went away meanwhile */
static void
child_bind_done(uc_rdata_t *rd)
{
	udi_x_serial_bind_cb_t *cb = rd->child_cb;

	rd->child_cb = NULL;
	rd->k = K_NONE;
	if (rd->gone) {
		rx_cbs_free(rd);
		rd->child = C_NONE;
		udi_x_serial_bind_ack(cb, UDI_STAT_NOT_RESPONDING);
		return;
	}
	rd->child = C_BOUND;
	rd->due = TRUE;			/* it unmasks the interrupt */
	cb->meta_version = UDI_X_SERIAL_VERSION;
	cb->max_req = UC_TXQ;
	cb->n_ind = UC_N_RX;
	cb->instance_flags = 0;
	cb->kind = UDI_X_SERIAL_KIND_UART;
	cb->type = UDI_X_SERIAL_TYPE_OTHER;
	cb->caps = uart_hw.caps | UDI_X_SERIAL_CAP_XON_XOFF;
	cb->fifo_size = uart_hw.fifo;
	cb->max_xfer = UDI_X_SERIAL_DATA_MAX;
	uart_hw.rates(rd->clk, &cb->min_baud, &cb->max_baud);
	udi_x_serial_bind_ack(cb, UDI_OK);
}

static void
uc_rx_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	uc_rdata_t *rd = ((uc_chan_t *)gcb->context)->rdata;
	udi_time_t t;
	int i;

	if (new_cb != NULL) {
		new_cb->context = gcb->context;
		rd->rx_free[rd->n_rx_free++] =
			UDI_MCB(new_cb, udi_x_serial_data_cb_t);
		rd->n_rx++;
	}
	if (rd->n_rx < UC_N_RX) {
		udi_cb_alloc(uc_rx_got, gcb, UC_CB_RX, rd->child_chan);
		return;
	}
	/* the initial line, 8N1, once the FIFO is empty: the last client may
	   just have gone */
	rd->baud = first_line(rd->clk, rd->regs);
	if (rd->char_us == 0)
		have_rate(rd, rd->baud);
	rd->flow = 0;
	rd->xon = rd->xoff = 0;
	rd->throttled = rd->held = FALSE;
	rd->r_head = rd->r_len = 0;
	rd->rx_flags = 0;
	rd->st_rx = rd->st_tx = rd->err_seen = 0;
	for (i = 0; i < 4; i++)
		rd->st_err[i] = 0;
	rd->sent_at = udi_time_current();
	rd->tx_empty = rd->tx_idle = rd->tx_wait = FALSE;
	rd->k = K_SETTLE;
	rd->k_ticks = rd->ticks;
	rd->due = TRUE;
	rd->ticking = TRUE;
	t.seconds = 0;
	t.nanoseconds = UC_TICK_MS * 1000000UL;
	udi_timer_start_repeating(tick, rd->tick_gcb, t);
	kick(rd);
}

static void
uc_ser_bind_req(udi_x_serial_bind_cb_t *cb)
{
	uc_chan_t *ch = UDI_GCB(cb)->context;
	uc_rdata_t *rd = ch->rdata;

	if (cb->meta_version != UDI_X_SERIAL_VERSION) {
		cb->meta_version = UDI_X_SERIAL_VERSION;
		udi_x_serial_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (!rd->running || rd->gone || rd->child != C_NONE ||
	    rd->unbind_mgmt != NULL || ch->child_ID != 0) {
		udi_x_serial_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child = C_BINDING;
	rd->child_cb = cb;
	rd->child_chan = UDI_GCB(cb)->channel;
	rd->n_rx = rd->n_rx_free = 0;
	uc_rx_got(UDI_GCB(cb), NULL);
}

/*
 * The client leaves and no trans runs.  Answer its requests and stop the
 * receiver.  The transmitter stays on for the few bytes in its FIFO, which
 * the client was told are sent.  The unbind ends once every rx cb is back.
 */
static void
child_close(uc_rdata_t *rd)
{
	udi_x_serial_bind_cb_t *cb = rd->child_cb;

	if (!rd->closed) {
		rd->closed = TRUE;
		tick_stop(rd);
		abort_all(rd, UDI_STAT_TERMINATED);
		if (!rd->gone) {
			run(rd, UART_L_CLOSE);
			return;		/* trans_done comes back here */
		}
	}
	if (rd->n_rx_free < rd->n_rx)
		return;
	rx_cbs_free(rd);
	rd->child_cb = NULL;
	rd->child = C_NONE;
	rd->pend_gone = FALSE;
	udi_x_serial_unbind_ack(cb);
	teardown_try(rd);
}

static void
uc_ser_unbind_req(udi_x_serial_bind_cb_t *cb)
{
	uc_rdata_t *rd = CHAN_RD(cb);

	if (rd->child != C_BOUND) {
		udi_x_serial_unbind_ack(cb);
		return;
	}
	rd->child = C_UNBINDING;
	rd->child_cb = cb;
	rd->closed = FALSE;
	kick(rd);
}

static void
flush_req(uc_rdata_t *rd, udi_x_serial_ctrl_cb_t *cb)
{
	rd->clear |= (udi_ubit8_t)cb->arg;
	if (cb->arg & UDI_X_SERIAL_FLUSH_TX) {
		/* t_flush: not what the client asks for later */
		rd->t_flush = rd->t_n;
		if (rd->k == K_DRAIN || rd->k == K_BREAK_DRAIN)
			cur_done(rd, UDI_STAT_ABORTED);
	}
	rd->flushq[rd->f_n++] = cb;
	rd->due = TRUE;
	kick(rd);
}

static void
uc_ser_ctrl_req(udi_x_serial_ctrl_cb_t *cb)
{
	uc_rdata_t *rd = CHAN_RD(cb);
	udi_status_t st = UDI_OK;

	switch (cb->op) {
	case UDI_X_SERIAL_CTRL_SET_LINE:
	case UDI_X_SERIAL_CTRL_DRAIN:
		break;
	case UDI_X_SERIAL_CTRL_FLUSH:
		if (cb->arg & ~(udi_ubit32_t)(UDI_X_SERIAL_FLUSH_RX |
					      UDI_X_SERIAL_FLUSH_TX))
			st = UDI_STAT_INVALID_STATE;
		break;
	case UDI_X_SERIAL_CTRL_BREAK:
		if (!(uart_hw.caps & UDI_X_SERIAL_CAP_BREAK))
			st = UDI_STAT_NOT_SUPPORTED;
		else if (cb->arg == 0 || cb->arg > 10000)
			st = UDI_STAT_INVALID_STATE;
		break;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
		break;
	}
	if (rd->child != C_BOUND)
		st = UDI_STAT_INVALID_STATE;
	else if (rd->gone)
		st = UDI_STAT_NOT_RESPONDING;
	else if (st == UDI_OK && rd->c_n + rd->f_n + (rd->cur != NULL) >=
		 UDI_X_SERIAL_CTRL_MAX)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		ctrl_ack(cb, st);
		return;
	}
	if (cb->op == UDI_X_SERIAL_CTRL_FLUSH) {
		flush_req(rd, cb);
		return;
	}
	rd->ctrlq[(rd->c_head + rd->c_n) % UDI_X_SERIAL_CTRL_MAX] = cb;
	rd->c_n++;
	kick(rd);
}

static void
uc_ser_tx_req(udi_x_serial_data_cb_t *cb)
{
	uc_rdata_t *rd = CHAN_RD(cb);
	udi_status_t st = UDI_OK;

	if (rd->child != C_BOUND || cb->count > UDI_X_SERIAL_DATA_MAX)
		st = UDI_STAT_INVALID_STATE;
	else if (rd->gone)
		st = UDI_STAT_NOT_RESPONDING;
	else if (rd->t_n == UC_TXQ)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK || cb->count == 0) {
		cb->count = 0;
		udi_x_serial_tx_ack(cb, st);
		return;
	}
	rd->txq[(rd->t_head + rd->t_n) % UC_TXQ] = cb;
	rd->t_n++;
	kick(rd);
}

static void
uc_ser_rx_res(udi_x_serial_data_cb_t *cb)
{
	uc_rdata_t *rd = CHAN_RD(cb);
	udi_boolean_t full = rd->r_len == UC_RING;

	rd->rx_free[rd->n_rx_free++] = cb;
	rx_deliver(rd);
	if (full && rd->r_len < UC_RING)
		rd->due = TRUE;		/* the FIFO may hold bytes */
	kick(rd);
}

static void
uc_ser_info_req(udi_x_serial_info_cb_t *cb)
{
	uc_rdata_t *rd = CHAN_RD(cb);

	cb->rx_bytes = rd->st_rx;
	cb->tx_bytes = rd->st_tx;
	cb->overruns = rd->st_err[0];
	cb->sw_overruns = 0;		/* the ring never overflows */
	cb->parity_errs = rd->st_err[1];
	cb->framing_errs = rd->st_err[2];
	cb->breaks = rd->st_err[3];
	cb->cts = cb->dsr = cb->rng = cb->dcd = 0;
	udi_x_serial_info_ack(cb, rd->child != C_BOUND ? UDI_STAT_INVALID_STATE :
			      rd->gone ? UDI_STAT_NOT_RESPONDING : UDI_OK);
}

/* ---- parent bind --------------------------------------------------------- */

/* give back everything but the bus bind cb */
static void
release(uc_rdata_t *rd)
{
	int i;

	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->tick_gcb != NULL)
		udi_cb_free(rd->tick_gcb);
	rd->io_gcb = rd->tick_gcb = NULL;
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	rd->mem = NULL;
	if (rd->pio != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->pio);
	rd->pio = UDI_NULL_PIO_HANDLE;
	for (i = 0; i < UC_N_IRQ; i++) {
		if (rd->isr[i] != UDI_NULL_PIO_HANDLE)
			udi_pio_unmap(rd->isr[i]);
		rd->isr[i] = UDI_NULL_PIO_HANDLE;
	}
}

static void
bind_end(uc_rdata_t *rd, udi_status_t st)
{
	udi_cb_t *event = rd->bind_event;

	if (st != UDI_OK)
		release(rd);
	rd->bind_event = NULL;
	udi_channel_event_complete(UDI_MCB(event, udi_channel_event_cb_t), st);
}

static void bind_chan_got(udi_cb_t *gcb, udi_channel_t ch);

static void
next_irq(uc_rdata_t *rd)
{
	if (++rd->irq < uart_hw.n_irq) {
		udi_channel_spawn(bind_chan_got, rd->bind_event,
				  rd->bind_event->channel, uart_hw.irq[rd->irq].index,
				  UC_OPS_INTR, rd);
		return;
	}
	rd->running = TRUE;
	bind_end(rd, UDI_OK);
}

static void
bind_event_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	uc_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->step < UC_N_EVENT)
		udi_cb_alloc(bind_event_got, gcb, UC_CB_INTR_EVENT,
			     rd->intr_chan[rd->irq]);
	else
		next_irq(rd);
}

static void
uc_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	uc_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_debug_printf("%s: no interrupt %u (status %u), polling every %u ms\n",
				 uart_hw.name, (unsigned)uart_hw.irq[rd->irq].index,
				 (unsigned)st, UC_TICK_MS);
		udi_channel_close(rd->intr_chan[rd->irq]);
		rd->intr_chan[rd->irq] = UDI_NULL_CHANNEL;
		next_irq(rd);
		return;
	}
	rd->attached[rd->irq] = TRUE;
	/* the bridge unmaps it at detach */
	rd->isr[rd->irq] = UDI_NULL_PIO_HANDLE;
	rd->step = 0;
	udi_cb_alloc(bind_event_got, rd->bind_event, UC_CB_INTR_EVENT,
		     rd->intr_chan[rd->irq]);
}

static void
bind_attach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	uc_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = uart_hw.irq[rd->irq].index;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr[rd->irq];
	udi_intr_attach_req(a);
}

static void
bind_chan_got(udi_cb_t *gcb, udi_channel_t ch)
{
	uc_rdata_t *rd = gcb->context;

	rd->intr_chan[rd->irq] = ch;
	udi_cb_alloc(bind_attach_got, gcb, UC_CB_INTR_ATTACH,
		     UDI_GCB(rd->bus_cb)->channel);
}

/* the line until SET_LINE, and its rate, 0 if the clock is good for nothing */
static udi_ubit32_t
first_line(udi_ubit32_t clk, udi_ubit32_t *regs)
{
	uart_line_t line;
	udi_ubit32_t rate;

	line.data_bits = 8;
	line.parity = UDI_X_SERIAL_PARITY_NONE;
	line.stop_bits = UDI_X_SERIAL_STOP_1;
	line.baud = 9600;
	rate = uart_hw.line(clk, &line, regs);
	if (rate == 0) {		/* out of reach with a fast clock */
		line.baud = 115200UL;
		rate = uart_hw.line(clk, &line, regs);
	}
	return rate;
}

static void
bind_probed(uc_rdata_t *rd)
{
	if (get(rd, UART_M_GONE) != 0) {
		udi_debug_printf("%s: no such UART here\n", uart_hw.name);
		bind_end(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (first_line(rd->clk, rd->regs) == 0) {
		udi_debug_printf("%s: no usable rate from a clock of %u Hz\n",
				 uart_hw.name, (unsigned)rd->clk);
		bind_end(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->irq = -1;
	next_irq(rd);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	uc_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->io_gcb == NULL) {
		rd->io_gcb = new_cb;
		udi_cb_alloc(bind_gcb_got, gcb, UC_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	rd->tick_gcb = new_cb;
	put(rd, UART_M_GONE, 0);
	run(rd, UART_L_PROBE);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	uc_rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_cb_alloc(bind_gcb_got, gcb, UC_CB_GCB, UDI_NULL_CHANNEL);
}

static void next_isr(uc_rdata_t *rd, udi_cb_t *gcb);

static void
bind_isr_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	uc_rdata_t *rd = gcb->context;

	if (h == UDI_NULL_PIO_HANDLE) {
		bind_end(rd, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->isr[rd->irq] = h;
	next_isr(rd, gcb);
}

static void
next_isr(uc_rdata_t *rd, udi_cb_t *gcb)
{
	if (++rd->irq < uart_hw.n_irq)
		udi_pio_map(bind_isr_got, gcb, 0, 0, uart_hw.regs_len,
			    uart_hw.irq[rd->irq].list,
			    uart_hw.irq[rd->irq].list_len, UDI_PIO_LITTLE_ENDIAN |
			    UDI_PIO_STRICTORDER, 0, 0);
	else
		udi_mem_alloc(bind_mem_got, gcb, UART_M_SIZE, UDI_MEM_MOVABLE);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	uc_rdata_t *rd = gcb->context;

	if (h == UDI_NULL_PIO_HANDLE) {
		bind_end(rd, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->pio = h;
	rd->irq = -1;
	next_isr(rd, gcb);
}

static const char *const attr_names[] = {
	"plat_reg0_size", "plat_clock_frequency"
};

static void
bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	uc_rdata_t *rd = gcb->context;
	udi_ubit32_t v = type == UDI_ATTR_UBIT32 && len == 4 ?
		UDI_ATTR32_GET(rd->attr) : 0;

	switch (rd->step++) {
	case 0:
		if (v < uart_hw.regs_len) {
			udi_debug_printf("%s: only %u bytes of registers\n", uart_hw.name,
					 (unsigned)v);
			bind_end(rd, UDI_STAT_CANNOT_BIND);
			return;
		}
		break;
	default:
		rd->clk = v;
		udi_pio_map(bind_pio_got, gcb, 0, 0, uart_hw.regs_len,
			    uart_hw.list, uart_hw.list_len,
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
		return;
	}
	udi_instance_attr_get(bind_attr_got, gcb, attr_names[rd->step], 0,
			      rd->attr, sizeof (rd->attr));
}

static void
uc_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		udi_ubit8_t endianness, udi_status_t st)
{
	uc_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	udi_dma_constraints_free(constraints);
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		rd->bus_cb = NULL;
		bind_end(rd, st);
		return;
	}
	rd->step = 0;
	udi_instance_attr_get(bind_attr_got, UDI_GCB(cb), attr_names[0], 0,
			      rd->attr, sizeof (rd->attr));
}

static void
uc_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	uc_rdata_t *rd = UDI_GCB(cb)->context;
	int i;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bind_event = UDI_GCB(cb);
	rd->pio = UDI_NULL_PIO_HANDLE;
	for (i = 0; i < UC_N_IRQ; i++) {
		rd->isr[i] = UDI_NULL_PIO_HANDLE;
		rd->intr_chan[i] = UDI_NULL_CHANNEL;
	}
	rd->bus_cb = UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t);
	udi_bus_bind_req(rd->bus_cb);
}

/* ---- teardown ------------------------------------------------------------ */

static void
uc_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	uc_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	udi_channel_close(rd->intr_chan[rd->irq]);
	rd->intr_chan[rd->irq] = UDI_NULL_CHANNEL;
	rd->attached[rd->irq] = rd->detaching = FALSE;
	teardown_try(rd);
}

static void
detach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	uc_rdata_t *rd = gcb->context;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = rd;
	d->interrupt_idx = uart_hw.irq[rd->irq].index;
	udi_intr_detach_req(d);
}

/*
 * UDI_DMGMT_UNBIND, once the client has gone: its unbind left the UART
 * masked.  The transmitter stays on, as the FIFO may still be sending.
 */
static void
teardown_try(uc_rdata_t *rd)
{
	if (rd->unbind_mgmt == NULL || rd->child != C_NONE || rd->label != 0 ||
	    rd->detaching)
		return;
	for (rd->irq = 0; rd->irq < UC_N_IRQ; rd->irq++) {
		if (!rd->attached[rd->irq])
			continue;
		rd->detaching = TRUE;
		udi_cb_alloc(detach_got, rd->tick_gcb, UC_CB_INTR_DETACH,
			     UDI_GCB(rd->bus_cb)->channel);
		return;
	}
	rd->running = FALSE;
	release(rd);
	udi_bus_unbind_req(rd->bus_cb);
	rd->bus_cb = NULL;
}

static void
uc_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	uc_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind_mgmt;

	rd->unbind_mgmt = NULL;
	udi_cb_free(UDI_GCB(cb));
	udi_devmgmt_ack(m, 0, UDI_OK);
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
uc_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	uc_rdata_t *rd = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->running || rd->gone) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		attrstr(&cb->attr_list[0], "identifier", uart_hw.identifier);
		attrstr(&cb->attr_list[1], "address_locator", "0");
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, UC_OPS_SER);
		return;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:
		if (rd->enum_new != NULL) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
			return;
		}
		rd->enum_new = cb;	/* no child ever appears later */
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
uc_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
uc_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	uc_rdata_t *rd = UDI_GCB(cb)->context;
	udi_enumerate_cb_t *e = rd->enum_new;

	(void)parent_id;
	/* (a bind that failed left the driver bound to the bus) */
	if (op != UDI_DMGMT_UNBIND || rd->unbind_mgmt != NULL ||
	    rd->bus_cb == NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	if (e != NULL) {
		rd->enum_new = NULL;
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	}
	rd->unbind_mgmt = cb;
	teardown_try(rd);
}

static void
uc_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables --------------------------------------------------------- */

static udi_mgmt_ops_t uc_mgmt_ops = {
	uc_usage_ind,
	uc_enumerate_req,
	uc_devmgmt_req,
	uc_final_cleanup_req
};

static udi_bus_device_ops_t uc_bus_ops = {
	uc_bus_channel_event_ind,
	uc_bus_bind_ack,
	uc_bus_unbind_ack,
	uc_intr_attach_ack,
	uc_intr_detach_ack
};

static udi_intr_handler_ops_t uc_intr_ops = {
	uc_intr_channel_event_ind,
	uc_intr_event_ind
};

static udi_x_serial_provider_ops_t uc_ser_ops = {
	uc_ser_channel_event_ind,
	uc_ser_bind_req,
	uc_ser_unbind_req,
	uc_ser_ctrl_req,
	uc_ser_tx_req,
	uc_ser_rx_res,
	uc_ser_info_req
};

static const udi_ubit8_t uc_flags[8] = { 0 };

static udi_primary_init_t uc_primary_init = {
	&uc_mgmt_ops,
	uc_flags,
	0,
	2,			/* enumeration attr list length */
	sizeof (uc_rdata_t),
	0,
	0
};

static udi_ops_init_t uc_ops_init_list[] = {
	{ UC_OPS_BUS, UC_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&uc_bus_ops, uc_flags },
	{ UC_OPS_SER, UC_META_SER, UDI_X_SERIAL_PROVIDER_OPS_NUM,
	  sizeof (uc_chan_t), (udi_ops_vector_t *)&uc_ser_ops, uc_flags },
	{ UC_OPS_INTR, UC_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&uc_intr_ops, uc_flags },
	{ 0, 0, 0, 0, NULL, NULL }
};

static udi_cb_init_t uc_cb_init_list[] = {
	{ UC_CB_BUS_BIND, UC_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ UC_CB_INTR_ATTACH, UC_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0,
	  NULL },
	{ UC_CB_INTR_EVENT, UC_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ UC_CB_INTR_DETACH, UC_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,
	  NULL },
	{ UC_CB_RX, UC_META_SER, UDI_X_SERIAL_DATA_CB_NUM, 0, 0, NULL },
	{ 0, 0, 0, 0, 0, NULL }
};

static udi_gcb_init_t uc_gcb_init_list[] = {
	{ UC_CB_GCB, 0 },
	{ 0, 0 }
};

udi_init_t udi_init_info = {
	&uc_primary_init,
	NULL,
	uc_ops_init_list,
	uc_cb_init_list,
	uc_gcb_init_list,
	NULL
};
