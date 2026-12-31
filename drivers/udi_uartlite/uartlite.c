/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_uartlite/uartlite.c -- UDI driver for Xilinx' UART Lite, a
 * udi_x_serial provider on the platform bus.  Strict ISO C90, one region.
 *
 * The core has two FIFOs of 16 bytes and four registers.  Its rate and
 * format are chosen when the FPGA is built and cannot be read back, so they
 * come from attributes, and SET_LINE accepts nothing else.
 *
 * The interrupt is a pulse when the receive FIFO stops being empty and when
 * the transmit FIFO becomes empty.  Turning it off for a while would lose
 * one, so it stays on while a client is bound, and the service trans reads
 * until the receive FIFO is empty.  If the ring has no room for that, the
 * driver comes back when it has.  While a client is bound a tick of
 * UL_TICK_MS runs the same service, for lost interrupts, for DRAIN, and for a
 * platform without the interrupt.
 *
 * A read of STATUS clears the three error bits.  Both trans lists therefore
 * hand on every value they read.  What character an error belongs to is not
 * known.
 *
 * TX_EMPTY tells nothing about the shift register.  The driver takes the
 * line for idle when the FIFO has been empty for as long as a character
 * takes.
 *
 * One trans runs at a time, on io_gcb.  The device is gone when the reserved
 * bits of STATUS are not zero.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#ifndef UDI_X_SERIAL_VERSION
#define UDI_X_SERIAL_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_serial.h>

#define UL_META_BUS	1
#define UL_META_SER	2

#define UL_OPS_BUS	1
#define UL_OPS_SER	2
#define UL_OPS_INTR	3

#define UL_CB_BUS_BIND		1
#define UL_CB_INTR_ATTACH	2
#define UL_CB_INTR_EVENT	3
#define UL_CB_INTR_DETACH	4
#define UL_CB_GCB		5
#define UL_CB_RX		6

#define UL_N_EVENT	4	/* interrupt event cbs */
#define UL_N_RX		4	/* rx cbs we own */
#define UL_TXQ		32	/* tx_reqs outstanding (max_req) */
#define UL_RING		1024	/* receive buffer */
#define UL_RXMAX	64	/* bytes taken per service */
#define UL_TXMAX	32	/* bytes offered per service */
#define UL_TICK_MS	20

/* ---- the hardware -------------------------------------------------------- */

#define UL_FIFO		16

#define R_RX		0x00	/* the read takes the byte out */
#define R_TX		0x04
#define R_STATUS	0x08	/* read only */
#define R_CTRL		0x0C	/* write only */
#define REGS_LEN	0x10

#define ST_RX_VALID	0x01
#define ST_TX_EMPTY	0x04
#define ST_TX_FULL	0x08
#define ST_IE		0x10
#define ST_OVERRUN	0x20
#define ST_FRAME	0x40
#define ST_PARITY	0x80
#define ST_ERRORS	(ST_OVERRUN | ST_FRAME | ST_PARITY)

#define CTRL_RST_TX	0x01	/* empties the FIFO */
#define CTRL_RST_RX	0x02
#define CTRL_IE		0x10

/* trans memory: 32-bit words in native order, then bytes */
#define M_CTRL		0	/* written first, if not 0 */
#define M_TXN		4	/* bytes at M_TX */
#define M_RXROOM	8	/* bytes wanted at M_RX */
#define M_TXDONE	12	/* results from here on */
#define M_RXN		16
#define M_STATUS	20	/* at the end */
#define M_SEEN		24	/* all values of STATUS, ORed */
#define M_TX		28
#define M_RX		(M_TX + UL_TXMAX)
#define M_SIZE		(M_RX + UL_RXMAX)

/* ---- PIO ----------------------------------------------------------------- */

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define R7	UDI_PIO_R7
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define OR(r, rs)	{ UDI_PIO_OR + (r), B4, (rs) }
#define INC(r)		{ UDI_PIO_ADD_IMM + (r), B4, 1 }
#define DEC(r)		{ UDI_PIO_ADD_IMM + (r), B4, 0xFFFF }
#define END		{ UDI_PIO_END_IMM, B2, 0 }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* r = word at off, word at off = r, both through R6 */
#define LDM(r, off)	IMM(R6, off), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STM(r, off)	IMM(R6, off), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
#define WRM(reg, off)	LDM(R3, off), OUT(R3, reg)

#define L_SERVICE	1
#define L_CTRL		2
#define L_PROBE		3

static udi_pio_trans_t ul_list[] = {
	/*
	 * Write CTRL, take up to M_RXROOM bytes, send up to M_TXN.  At a
	 * STATUS with a reserved bit set, which M_SEEN then shows, touch
	 * nothing.
	 */
	LABEL(L_SERVICE),
	IMM(R4, 0), STM(R4, M_RXN), STM(R4, M_TXDONE),
	IN(R7, R_STATUS), STM(R7, M_STATUS),
	MOV(R1, R7), { UDI_PIO_SHIFT_RIGHT + R1, B4, 8 }, SKIPZ(R1), BR(14),
	LDM(R3, M_CTRL), SKIPZ(R3), OUT(R3, R_CTRL),
	LDM(R5, M_RXROOM),
	IMM(R0, M_RX),
	LABEL(10),
	SKIPNZ(R5), BR(11),
	IN(R1, R_STATUS), OR(R7, R1), ANDI(R1, ST_RX_VALID), SKIPNZ(R1), BR(11),
	IN(R3, R_RX),
	{ UDI_PIO_STORE + UDI_PIO_MEM + R0, B1, R3 },
	INC(R0), INC(R4), DEC(R5),
	BR(10),
	LABEL(11),
	STM(R4, M_RXN),
	IMM(R4, 0),
	LDM(R5, M_TXN),
	IMM(R0, M_TX),
	LABEL(12),
	SKIPNZ(R5), BR(13),
	IN(R1, R_STATUS), OR(R7, R1), ANDI(R1, ST_TX_FULL), SKIPZ(R1), BR(13),
	IMM(R3, 0),
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R0, B1, R3 },
	OUT(R3, R_TX),
	INC(R0), INC(R4), DEC(R5),
	BR(12),
	LABEL(13),
	STM(R4, M_TXDONE),
	IN(R1, R_STATUS), OR(R7, R1), STM(R1, M_STATUS),
	LABEL(14),
	STM(R7, M_SEEN),
	END,

	/* the client comes or leaves.  What is in the transmit FIFO goes out. */
	LABEL(L_CTRL),
	WRM(R_CTRL, M_CTRL),
	END,

	/*
	 * Is it there?  Firmware may be using it for its messages, so only
	 * look.  An error that this read clears is not one of ours.
	 */
	LABEL(L_PROBE),
	IN(R1, R_STATUS), STM(R1, M_STATUS),
	END
};

/* Interrupt preprocessing.  The result is STATUS, for its error bits. */
static udi_pio_trans_t isr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	END,
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_STATUS),
	MOV(R1, R0), ANDI(R1, ST_IE), SKIPNZ(R1), BR(9),
	MOV(R1, R0), ANDI(R1, ST_RX_VALID | ST_TX_EMPTY), SKIPNZ(R1), BR(9),
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	/* (errors that were seen are still handed on, if the trans is) */
	IMM(R2, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R2 },
	{ UDI_PIO_END, B2, R0 }
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state --------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} ul_chan_t;

enum { C_NONE, C_BINDING, C_BOUND, C_UNBINDING };

/* what runs in cur; K_LAST: the bind, which is over when the trans is */
enum { K_NONE, K_LAST, K_DRAIN };

typedef struct {
	udi_init_context_t init_context;

	/* parent */
	udi_cb_t	*bind_event;
	udi_bus_bind_cb_t *bus_cb;
	udi_pio_handle_t pio, isr;
	udi_ubit8_t	*mem;
	udi_cb_t	*io_gcb, *tick_gcb;
	udi_channel_t	intr_chan;
	udi_boolean_t	attached, detaching;
	int		step;
	udi_ubit8_t	attr[64];
	udi_ubit8_t	order;		/* for udi_pio_map */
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
	udi_ubit32_t	baud, data_bits, parity;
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
	udi_ubit8_t	ring[UL_RING];
	unsigned	r_head, r_len;
	udi_ubit16_t	rx_flags;	/* for the next rx_ind */
	udi_boolean_t	pend_gone;
	udi_x_serial_data_cb_t *rx_free[UL_N_RX];
	int		n_rx, n_rx_free;

	/* transmit */
	udi_x_serial_data_cb_t *txq[UL_TXQ];
	int		t_head, t_n;
	unsigned	t_off;		/* bytes sent of the first one */
	int		t_flush;	/* the first so many are to be aborted */
	udi_ubit8_t	flow_char;	/* XON or XOFF to send, 0 if none */
	udi_boolean_t	batch_flow;	/* the batch begins with it */
	udi_boolean_t	tx_wait;	/* for the interrupt after a batch */
	udi_boolean_t	tx_empty;	/* the FIFO is, since empty_at */
	udi_timestamp_t	empty_at;
	udi_boolean_t	tx_idle;	/* the last byte has left the wire */
	udi_ubit32_t	char_us;	/* what a character takes at most */

	/* control */
	udi_x_serial_ctrl_cb_t *ctrlq[UDI_X_SERIAL_CTRL_MAX];
	int		c_head, c_n;
	udi_x_serial_ctrl_cb_t *cur;
	int		k;
	udi_ubit32_t	k_ticks;	/* when it began to wait */
	udi_x_serial_ctrl_cb_t *flushq[UDI_X_SERIAL_CTRL_MAX];
	int		f_n, f_run;	/* f_run: the service will do them */

	/* since the client's bind */
	udi_ubit32_t	st_rx, st_tx, st_overrun, st_frame, st_parity;
} ul_rdata_t;

#define CHAN_RD(cb)	((ul_rdata_t *)((ul_chan_t *)UDI_GCB(cb)->context)->rdata)

static void kick(ul_rdata_t *rd);
static void ctrl_step(ul_rdata_t *rd);
static void bind_probed(ul_rdata_t *rd);
static void child_bind_done(ul_rdata_t *rd);
static void child_close(ul_rdata_t *rd);
static void teardown_try(ul_rdata_t *rd);

static udi_ubit32_t
get(ul_rdata_t *rd, unsigned off)
{
	return *(udi_ubit32_t *)(void *)(rd->mem + off);
}

static void
put(ul_rdata_t *rd, unsigned off, udi_ubit32_t v)
{
	*(udi_ubit32_t *)(void *)(rd->mem + off) = v;
}

/* ---- transmit ------------------------------------------------------------ */

static void
tx_ack_first(ul_rdata_t *rd, udi_status_t st)
{
	udi_x_serial_data_cb_t *cb = rd->txq[rd->t_head];

	cb->count = (udi_ubit8_t)rd->t_off;
	rd->t_off = 0;
	rd->t_head = (rd->t_head + 1) % UL_TXQ;
	rd->t_n--;
	if (rd->t_flush > 0)
		rd->t_flush--;
	udi_x_serial_tx_ack(cb, st);
}

/* may the client's data go out? */
static udi_boolean_t
tx_open(ul_rdata_t *rd)
{
	return rd->child == C_BOUND && !rd->held && rd->t_flush == 0;
}

static udi_boolean_t
flow_char_open(ul_rdata_t *rd)
{
	return rd->child == C_BOUND && rd->flow_char != 0;
}

/* copy what goes out next, and say how much */
static unsigned
tx_batch(ul_rdata_t *rd)
{
	udi_ubit8_t *to = rd->mem + M_TX;
	unsigned n = 0, off = rd->t_off, k;
	int i;

	rd->batch_flow = flow_char_open(rd);
	if (rd->batch_flow)
		to[n++] = rd->flow_char;
	if (!tx_open(rd))
		return n;
	for (i = 0; i < rd->t_n && n < UL_TXMAX; i++, off = 0) {
		udi_x_serial_data_cb_t *cb = rd->txq[(rd->t_head + i) % UL_TXQ];

		k = cb->count - off;
		if (k > UL_TXMAX - n)
			k = UL_TXMAX - n;
		udi_memcpy(to + n, cb->data + off, k);
		n += k;
	}
	return n;
}

/* the FIFO took the first n bytes of the batch */
static void
tx_sent(ul_rdata_t *rd, unsigned n)
{
	unsigned left;

	if (rd->batch_flow && n > 0) {
		/* XON may have become due while the XOFF was on its way */
		if (rd->flow_char == rd->mem[M_TX])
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
throttle(ul_rdata_t *rd)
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
rx_deliver(ul_rdata_t *rd)
{
	udi_x_serial_data_cb_t *cb;
	unsigned n;

	while (rd->child == C_BOUND && rd->n_rx_free > 0 &&
	       (rd->r_len > 0 || rd->pend_gone)) {
		cb = rd->rx_free[--rd->n_rx_free];
		for (n = 0; n < UDI_X_SERIAL_DATA_MAX && rd->r_len > 0; n++) {
			cb->data[n] = rd->ring[rd->r_head];
			rd->r_head = (rd->r_head + 1) % UL_RING;
			rd->r_len--;
		}
		cb->count = (udi_ubit8_t)n;
		cb->flags = rd->rx_flags;
		rd->rx_flags = 0;
		if (n == 0) {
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
rx_store(ul_rdata_t *rd, unsigned n)
{
	unsigned i;
	udi_ubit8_t c;

	for (i = 0; i < n; i++) {
		c = rd->mem[M_RX + i];
		if ((rd->flow & UDI_X_SERIAL_FLOW_XON_OUT) &&
		    (c == rd->xon || c == rd->xoff)) {
			rd->held = c == rd->xoff;
			continue;
		}
		rd->ring[(rd->r_head + rd->r_len) % UL_RING] = c;
		rd->r_len++;
		rd->st_rx++;
	}
}

/* the error bits of a value of STATUS.  They go with the next bytes. */
static void
rx_errors(ul_rdata_t *rd, udi_ubit32_t status)
{
	if (!(status & ST_ERRORS) || rd->child != C_BOUND)
		return;
	rd->rx_flags |= UDI_X_SERIAL_RX_ERR_IMPRECISE;
	if (status & ST_OVERRUN) {
		rd->rx_flags |= UDI_X_SERIAL_RX_OVERRUN;
		rd->st_overrun++;
	}
	if (status & ST_FRAME) {
		rd->rx_flags |= UDI_X_SERIAL_RX_FRAMING;
		rd->st_frame++;
	}
	if (status & ST_PARITY) {
		rd->rx_flags |= UDI_X_SERIAL_RX_PARITY;
		rd->st_parity++;
	}
}

/* ---- the engine ---------------------------------------------------------- */

static void trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		       udi_ubit16_t result);

static void
run(ul_rdata_t *rd, udi_index_t label)
{
	rd->label = label;
	udi_pio_trans(trans_done, rd->io_gcb, rd->pio, label, NULL, rd->mem);
}

static udi_ubit32_t
interrupt_bit(ul_rdata_t *rd)
{
	return rd->attached ? CTRL_IE : 0;
}

static void
run_service(ul_rdata_t *rd)
{
	unsigned n, room;

	rd->due = FALSE;
	rd->clearing = rd->clear;
	rd->clear = 0;
	rd->f_run = rd->f_n;
	n = tx_batch(rd);
	room = rd->child == C_BOUND ? UL_RING - rd->r_len : 0;
	put(rd, M_CTRL, rd->clearing == 0 ? 0 : interrupt_bit(rd) |
	    (rd->clearing & UDI_X_SERIAL_FLUSH_RX ? CTRL_RST_RX : 0) |
	    (rd->clearing & UDI_X_SERIAL_FLUSH_TX ? CTRL_RST_TX : 0));
	put(rd, M_RXROOM, room > UL_RXMAX ? UL_RXMAX : room);
	put(rd, M_TXN, n);
	rd->tx_wait = n > 0;
	run(rd, L_SERVICE);
}

static void
ctrl_ack(udi_x_serial_ctrl_cb_t *cb, udi_status_t st)
{
	cb->modem = 0;
	udi_x_serial_ctrl_ack(cb, st);
}

/* the request in cur is over */
static void
cur_done(ul_rdata_t *rd, udi_status_t st)
{
	udi_x_serial_ctrl_cb_t *cb = rd->cur;

	rd->cur = NULL;
	rd->k = K_NONE;
	if (cb != NULL)
		ctrl_ack(cb, st);
}

/* answer everything that the client waits for */
static void
abort_all(ul_rdata_t *rd, udi_status_t st)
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
tick_stop(ul_rdata_t *rd)
{
	if (rd->ticking) {
		rd->ticking = FALSE;
		udi_timer_cancel(rd->tick_gcb);
	}
}

static void
gone(ul_rdata_t *rd)
{
	udi_debug_printf("uartlite: the UART has gone away\n");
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
flush_done(ul_rdata_t *rd)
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

/* has the last byte left the wire?  See the top of the file. */
static void
idle_check(ul_rdata_t *rd)
{
	udi_time_t t;

	if (get(rd, M_TXDONE) != 0 || !(get(rd, M_STATUS) & ST_TX_EMPTY)) {
		rd->tx_empty = rd->tx_idle = FALSE;
	} else if (!rd->tx_empty) {
		rd->tx_empty = TRUE;
		rd->empty_at = udi_time_current();
	} else {
		t = udi_time_since(rd->empty_at);
		rd->tx_idle = t.seconds > 0 ||
			t.nanoseconds / 1000 >= rd->char_us;
	}
}

static void
service_done(ul_rdata_t *rd)
{
	unsigned n = (unsigned)get(rd, M_RXN);

	if (get(rd, M_SEEN) & ~0xFFUL) {
		gone(rd);
		return;
	}
	idle_check(rd);
	tx_sent(rd, (unsigned)get(rd, M_TXDONE));
	flush_done(rd);
	/* It stopped for want of room, not at an empty FIFO, which would
	   announce the next byte. */
	if (n > 0 && n == get(rd, M_RXROOM))
		rd->due = TRUE;
	rx_errors(rd, get(rd, M_SEEN));
	rx_store(rd, n);
	rx_deliver(rd);
}

static void
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	ul_rdata_t *rd = gcb->context;
	int label = rd->label;

	(void)buf;
	(void)st;
	(void)result;
	rd->label = 0;
	if (label == L_PROBE) {
		bind_probed(rd);
		return;
	}
	if (label == L_SERVICE)
		service_done(rd);
	else if (rd->k == K_LAST)
		child_bind_done(rd);
	kick(rd);
}

/* start the next trans, if one is wanted and none runs */
static void
kick(ul_rdata_t *rd)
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
	 * With a full ring no service can empty the receive FIFO.
	 */
	if (rd->due || (!rd->tx_wait && (flow_char_open(rd) ||
					 (rd->t_n > 0 && tx_open(rd)))))
		run_service(rd);
}

static void
tick(void *context, udi_ubit32_t nmissed)
{
	ul_rdata_t *rd = context;

	rd->ticks += 1 + nmissed;
	rd->due = TRUE;
	rd->tx_wait = FALSE;
	kick(rd);
}

/* ---- control ------------------------------------------------------------- */

/* take SET_LINE's values over, all or none */
static udi_status_t
line_set(ul_rdata_t *rd, udi_x_serial_ctrl_cb_t *cb)
{
	unsigned high = cb->xoff_limit != 0 ? cb->xoff_limit : UL_RING * 3 / 4;
	unsigned low = cb->xon_limit != 0 ? cb->xon_limit : UL_RING / 4;
	udi_ubit32_t off = cb->baud > rd->baud ? cb->baud - rd->baud :
		rd->baud - cb->baud;

	if (cb->data_bits == 9 ||
	    (cb->flow & ~(unsigned)UDI_X_SERIAL_FLOW_XON_XOFF))
		return UDI_STAT_NOT_SUPPORTED;
	/* the core has one format.  A rate 1/32 off still works. */
	if (cb->data_bits != rd->data_bits || cb->parity != rd->parity ||
	    cb->stop_bits != UDI_X_SERIAL_STOP_1 || high > UL_RING ||
	    (cb->xoff_limit != 0 && cb->xon_limit != 0 && low >= high) ||
	    off > rd->baud / 32)
		return UDI_STAT_INVALID_STATE;
	if (low >= high)		/* one of them is the default */
		low = high / 2;
	cb->baud = rd->baud;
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
waited(ul_rdata_t *rd, udi_ubit32_t ms)
{
	return rd->ticks - rd->k_ticks > ms / UL_TICK_MS + (ms % UL_TICK_MS != 0);
}

/* move the current request along, or start the next one.  No trans runs. */
static void
ctrl_step(ul_rdata_t *rd)
{
	udi_x_serial_ctrl_cb_t *cb;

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
				cur_done(rd, line_set(rd, cb));
				continue;
			}
			rd->k = K_DRAIN;
			return;
		case K_DRAIN:
			if (rd->t_n > 0 || rd->flow_char != 0 || !rd->tx_idle) {
				if (cb->arg == 0 || !waited(rd, cb->arg))
					return;
				cur_done(rd, UDI_STAT_TIMEOUT);
				continue;
			}
			cur_done(rd, UDI_OK);
			continue;
		default:
			return;
		}
	}
}

/* ---- interrupts ---------------------------------------------------------- */

static void
ul_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	ul_rdata_t *rd = UDI_GCB(cb)->context;

	(void)flags;
	/* (the bridge may use the cb again at once) */
	rx_errors(rd, cb->intr_result);
	udi_intr_event_rdy(cb);
	rd->due = TRUE;
	rd->tx_wait = FALSE;
	kick(rd);
}

static void
ul_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- udi_x_serial provider ops ------------------------------------------- */

/* (udi_channel_op_abort is not acted on: the operation runs its course) */
static void
ul_ser_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
rx_cbs_free(ul_rdata_t *rd)
{
	while (rd->n_rx_free > 0)
		udi_cb_free(UDI_GCB(rd->rx_free[--rd->n_rx_free]));
	rd->n_rx = 0;
}

/* the receiver is empty and the interrupt on */
static void
child_bind_done(ul_rdata_t *rd)
{
	udi_x_serial_bind_cb_t *cb = rd->child_cb;

	rd->child_cb = NULL;
	rd->k = K_NONE;
	rd->child = C_BOUND;
	rd->due = TRUE;
	cb->meta_version = UDI_X_SERIAL_VERSION;
	cb->max_req = UL_TXQ;
	cb->n_ind = UL_N_RX;
	cb->instance_flags = 0;
	cb->kind = UDI_X_SERIAL_KIND_UART;
	cb->type = UDI_X_SERIAL_TYPE_OTHER;
	cb->caps = UDI_X_SERIAL_CAP_XON_XOFF;
	cb->fifo_size = UL_FIFO;
	cb->max_xfer = UDI_X_SERIAL_DATA_MAX;
	cb->max_baud = cb->min_baud = rd->baud;
	udi_x_serial_bind_ack(cb, UDI_OK);
}

static void
ul_rx_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ul_rdata_t *rd = ((ul_chan_t *)gcb->context)->rdata;
	udi_time_t t;

	if (new_cb != NULL) {
		new_cb->context = gcb->context;
		rd->rx_free[rd->n_rx_free++] =
			UDI_MCB(new_cb, udi_x_serial_data_cb_t);
		rd->n_rx++;
	}
	if (rd->n_rx < UL_N_RX) {
		udi_cb_alloc(ul_rx_got, gcb, UL_CB_RX, rd->child_chan);
		return;
	}
	rd->flow = 0;
	rd->xon = rd->xoff = 0;
	rd->throttled = rd->held = FALSE;
	rd->r_head = rd->r_len = 0;
	rd->rx_flags = 0;
	rd->st_rx = rd->st_tx = 0;
	rd->st_overrun = rd->st_frame = rd->st_parity = 0;
	rd->tx_empty = rd->tx_idle = rd->tx_wait = FALSE;
	rd->ticking = TRUE;
	t.seconds = 0;
	t.nanoseconds = UL_TICK_MS * 1000000UL;
	udi_timer_start_repeating(tick, rd->tick_gcb, t);
	/* the rest of what the last client did not read is not for this one */
	rd->k = K_LAST;
	put(rd, M_CTRL, CTRL_RST_RX | interrupt_bit(rd));
	run(rd, L_CTRL);
}

static void
ul_ser_bind_req(udi_x_serial_bind_cb_t *cb)
{
	ul_chan_t *ch = UDI_GCB(cb)->context;
	ul_rdata_t *rd = ch->rdata;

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
	ul_rx_got(UDI_GCB(cb), NULL);
}

/*
 * The client leaves and no trans runs.  Answer its requests and turn the
 * interrupt off.  The few bytes in the transmit FIFO, which the client was
 * told are sent, go out.  The unbind ends once every rx cb is back.
 */
static void
child_close(ul_rdata_t *rd)
{
	udi_x_serial_bind_cb_t *cb = rd->child_cb;

	if (!rd->closed) {
		rd->closed = TRUE;
		tick_stop(rd);
		abort_all(rd, UDI_STAT_TERMINATED);
		if (!rd->gone) {
			put(rd, M_CTRL, 0);
			run(rd, L_CTRL);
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
ul_ser_unbind_req(udi_x_serial_bind_cb_t *cb)
{
	ul_rdata_t *rd = CHAN_RD(cb);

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
flush_req(ul_rdata_t *rd, udi_x_serial_ctrl_cb_t *cb)
{
	rd->clear |= (udi_ubit8_t)cb->arg;
	if (cb->arg & UDI_X_SERIAL_FLUSH_TX) {
		/* not what the client asks for later */
		rd->t_flush = rd->t_n;
		if (rd->k == K_DRAIN)
			cur_done(rd, UDI_STAT_ABORTED);
	}
	rd->flushq[rd->f_n++] = cb;
	rd->due = TRUE;
	kick(rd);
}

static void
ul_ser_ctrl_req(udi_x_serial_ctrl_cb_t *cb)
{
	ul_rdata_t *rd = CHAN_RD(cb);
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
ul_ser_tx_req(udi_x_serial_data_cb_t *cb)
{
	ul_rdata_t *rd = CHAN_RD(cb);
	udi_status_t st = UDI_OK;

	if (rd->child != C_BOUND || cb->count > UDI_X_SERIAL_DATA_MAX)
		st = UDI_STAT_INVALID_STATE;
	else if (rd->gone)
		st = UDI_STAT_NOT_RESPONDING;
	else if (rd->t_n == UL_TXQ)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK || cb->count == 0) {
		cb->count = 0;
		udi_x_serial_tx_ack(cb, st);
		return;
	}
	rd->txq[(rd->t_head + rd->t_n) % UL_TXQ] = cb;
	rd->t_n++;
	kick(rd);
}

static void
ul_ser_rx_res(udi_x_serial_data_cb_t *cb)
{
	ul_rdata_t *rd = CHAN_RD(cb);
	udi_boolean_t full = rd->r_len == UL_RING;

	rd->rx_free[rd->n_rx_free++] = cb;
	rx_deliver(rd);
	if (full && rd->r_len < UL_RING)
		rd->due = TRUE;		/* the FIFO may hold bytes */
	kick(rd);
}

static void
ul_ser_info_req(udi_x_serial_info_cb_t *cb)
{
	ul_rdata_t *rd = CHAN_RD(cb);

	cb->rx_bytes = rd->st_rx;
	cb->tx_bytes = rd->st_tx;
	/* the ring never overflows.  A break is a framing error. */
	cb->overruns = rd->st_overrun;
	cb->parity_errs = rd->st_parity;
	cb->framing_errs = rd->st_frame;
	cb->sw_overruns = cb->breaks = 0;
	cb->cts = cb->dsr = cb->rng = cb->dcd = 0;
	udi_x_serial_info_ack(cb, rd->child != C_BOUND ? UDI_STAT_INVALID_STATE :
			      rd->gone ? UDI_STAT_NOT_RESPONDING : UDI_OK);
}

/* ---- parent bind --------------------------------------------------------- */

/* give back everything but the bus bind cb */
static void
release(ul_rdata_t *rd)
{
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
	if (rd->isr != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->isr);
	rd->pio = rd->isr = UDI_NULL_PIO_HANDLE;
}

static void
bind_end(ul_rdata_t *rd, udi_status_t st)
{
	udi_cb_t *event = rd->bind_event;

	if (st != UDI_OK)
		release(rd);
	rd->bind_event = NULL;
	udi_channel_event_complete(UDI_MCB(event, udi_channel_event_cb_t), st);
}

static void
bind_event_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ul_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->step < UL_N_EVENT) {
		udi_cb_alloc(bind_event_got, gcb, UL_CB_INTR_EVENT, rd->intr_chan);
		return;
	}
	rd->running = TRUE;
	bind_end(rd, UDI_OK);
}

static void
ul_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	ul_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_debug_printf("uartlite: no interrupt (status %u), polling every %u ms\n",
				 (unsigned)st, UL_TICK_MS);
		udi_channel_close(rd->intr_chan);
		rd->intr_chan = UDI_NULL_CHANNEL;
		rd->running = TRUE;
		bind_end(rd, UDI_OK);
		return;
	}
	rd->attached = TRUE;
	rd->isr = UDI_NULL_PIO_HANDLE;	/* the bridge unmaps it at detach */
	rd->step = 0;
	udi_cb_alloc(bind_event_got, rd->bind_event, UL_CB_INTR_EVENT,
		     rd->intr_chan);
}

static void
bind_attach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ul_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
bind_chan_got(udi_cb_t *gcb, udi_channel_t ch)
{
	ul_rdata_t *rd = gcb->context;

	rd->intr_chan = ch;
	udi_cb_alloc(bind_attach_got, gcb, UL_CB_INTR_ATTACH,
		     UDI_GCB(rd->bus_cb)->channel);
}

static void
bind_probed(ul_rdata_t *rd)
{
	udi_ubit32_t st = get(rd, M_STATUS);

	/* there is no ID.  A FIFO cannot be full and empty. */
	if ((st & ~0xFFUL) || (st & (ST_TX_EMPTY | ST_TX_FULL)) ==
	    (ST_TX_EMPTY | ST_TX_FULL)) {
		udi_debug_printf("uartlite: no UART Lite: status 0x%x\n",
				 (unsigned)st);
		bind_end(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_channel_spawn(bind_chan_got, rd->bind_event,
			  rd->bind_event->channel, 0, UL_OPS_INTR, rd);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ul_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->io_gcb == NULL) {
		rd->io_gcb = new_cb;
		udi_cb_alloc(bind_gcb_got, gcb, UL_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	rd->tick_gcb = new_cb;
	run(rd, L_PROBE);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	ul_rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_cb_alloc(bind_gcb_got, gcb, UL_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_isr_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	ul_rdata_t *rd = gcb->context;

	rd->isr = h;
	udi_mem_alloc(bind_mem_got, gcb, M_SIZE, UDI_MEM_MOVABLE);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	ul_rdata_t *rd = gcb->context;

	rd->pio = h;
	udi_pio_map(bind_isr_got, gcb, 0, 0, REGS_LEN, isr_list, NELEM(isr_list),
		    (udi_ubit16_t)(rd->order | UDI_PIO_STRICTORDER), 0, 0);
}

/* Optional ones have a default.  The rate has to be known. */
static const struct {
	const char	*name;
	udi_ubit32_t	low, high, normal;
} attrs[] = {
	{ "plat_reg0_size", REGS_LEN, 0xFFFFFFFFUL, 0 },
	{ "uartlite_baud", 1, 10000000UL, 0 },
	{ "uartlite_data_bits", 5, 8, 8 },
	{ "uartlite_parity", UDI_X_SERIAL_PARITY_NONE,
	  UDI_X_SERIAL_PARITY_EVEN, UDI_X_SERIAL_PARITY_NONE },
	{ "plat_big_endian", 0, 1, 0 }
};

static void
bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	ul_rdata_t *rd = gcb->context;
	udi_ubit32_t v = attrs[rd->step].normal;

	if (type == UDI_ATTR_UBIT32 && len == 4)
		v = UDI_ATTR32_GET(rd->attr);
	else if (type == UDI_ATTR_BOOLEAN && len == 1)
		v = rd->attr[0];
	if (v < attrs[rd->step].low || v > attrs[rd->step].high) {
		udi_debug_printf("uartlite: cannot use %s = %u\n",
				 attrs[rd->step].name, (unsigned)v);
		bind_end(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	switch (rd->step) {
	case 1:
		rd->baud = v;
		break;
	case 2:
		rd->data_bits = v;
		break;
	case 3:
		rd->parity = v;
		break;
	case 4:
		rd->order = v ? UDI_PIO_BIG_ENDIAN : UDI_PIO_LITTLE_ENDIAN;
		/* start, data, parity, stop, and one more */
		rd->char_us = (rd->data_bits + 4) * 1000000UL / rd->baud + 1;
		udi_pio_map(bind_pio_got, gcb, 0, 0, REGS_LEN, ul_list,
			    NELEM(ul_list),
			    (udi_ubit16_t)(rd->order | UDI_PIO_STRICTORDER), 0,
			    0);
		return;
	default:
		break;
	}
	rd->step++;
	udi_instance_attr_get(bind_attr_got, gcb, attrs[rd->step].name, 0,
			      rd->attr, sizeof (rd->attr));
}

static void
ul_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		udi_ubit8_t endianness, udi_status_t st)
{
	ul_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	udi_dma_constraints_free(constraints);
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		rd->bus_cb = NULL;
		bind_end(rd, st);
		return;
	}
	rd->step = 0;
	udi_instance_attr_get(bind_attr_got, UDI_GCB(cb), attrs[0].name, 0,
			      rd->attr, sizeof (rd->attr));
}

static void
ul_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	ul_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bind_event = UDI_GCB(cb);
	rd->pio = rd->isr = UDI_NULL_PIO_HANDLE;
	rd->intr_chan = UDI_NULL_CHANNEL;
	rd->bus_cb = UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t);
	udi_bus_bind_req(rd->bus_cb);
}

/* ---- teardown ------------------------------------------------------------ */

static void
ul_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	ul_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	udi_channel_close(rd->intr_chan);
	rd->intr_chan = UDI_NULL_CHANNEL;
	rd->attached = rd->detaching = FALSE;
	teardown_try(rd);
}

static void
detach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ul_rdata_t *rd = gcb->context;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = rd;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

/*
 * UDI_DMGMT_UNBIND, once the client has gone: its unbind turned the interrupt
 * off.
 */
static void
teardown_try(ul_rdata_t *rd)
{
	if (rd->unbind_mgmt == NULL || rd->child != C_NONE || rd->label != 0 ||
	    rd->detaching)
		return;
	if (rd->attached) {
		rd->detaching = TRUE;
		udi_cb_alloc(detach_got, rd->tick_gcb, UL_CB_INTR_DETACH,
			     UDI_GCB(rd->bus_cb)->channel);
		return;
	}
	rd->running = FALSE;
	release(rd);
	udi_bus_unbind_req(rd->bus_cb);
	rd->bus_cb = NULL;
}

static void
ul_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	ul_rdata_t *rd = UDI_GCB(cb)->context;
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
ul_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	ul_rdata_t *rd = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->running || rd->gone) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		attrstr(&cb->attr_list[0], "identifier", "uartlite");
		attrstr(&cb->attr_list[1], "address_locator", "0");
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, UL_OPS_SER);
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
ul_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
ul_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	ul_rdata_t *rd = UDI_GCB(cb)->context;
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
ul_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables --------------------------------------------------------- */

static udi_mgmt_ops_t ul_mgmt_ops = {
	ul_usage_ind,
	ul_enumerate_req,
	ul_devmgmt_req,
	ul_final_cleanup_req
};

static udi_bus_device_ops_t ul_bus_ops = {
	ul_bus_channel_event_ind,
	ul_bus_bind_ack,
	ul_bus_unbind_ack,
	ul_intr_attach_ack,
	ul_intr_detach_ack
};

static udi_intr_handler_ops_t ul_intr_ops = {
	ul_intr_channel_event_ind,
	ul_intr_event_ind
};

static udi_x_serial_provider_ops_t ul_ser_ops = {
	ul_ser_channel_event_ind,
	ul_ser_bind_req,
	ul_ser_unbind_req,
	ul_ser_ctrl_req,
	ul_ser_tx_req,
	ul_ser_rx_res,
	ul_ser_info_req
};

static const udi_ubit8_t ul_flags[8] = { 0 };

static udi_primary_init_t ul_primary_init = {
	&ul_mgmt_ops,
	ul_flags,
	0,
	2,			/* enumeration attr list length */
	sizeof (ul_rdata_t),
	0,
	0
};

static udi_ops_init_t ul_ops_init_list[] = {
	{ UL_OPS_BUS, UL_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&ul_bus_ops, ul_flags },
	{ UL_OPS_SER, UL_META_SER, UDI_X_SERIAL_PROVIDER_OPS_NUM,
	  sizeof (ul_chan_t), (udi_ops_vector_t *)&ul_ser_ops, ul_flags },
	{ UL_OPS_INTR, UL_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&ul_intr_ops, ul_flags },
	{ 0, 0, 0, 0, NULL, NULL }
};

static udi_cb_init_t ul_cb_init_list[] = {
	{ UL_CB_BUS_BIND, UL_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ UL_CB_INTR_ATTACH, UL_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0,
	  NULL },
	{ UL_CB_INTR_EVENT, UL_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ UL_CB_INTR_DETACH, UL_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,
	  NULL },
	{ UL_CB_RX, UL_META_SER, UDI_X_SERIAL_DATA_CB_NUM, 0, 0, NULL },
	{ 0, 0, 0, 0, 0, NULL }
};

static udi_gcb_init_t ul_gcb_init_list[] = {
	{ UL_CB_GCB, 0 },
	{ 0, 0 }
};

udi_init_t udi_init_info = {
	&ul_primary_init,
	NULL,
	ul_ops_init_list,
	ul_cb_init_list,
	ul_gcb_init_list,
	NULL
};
