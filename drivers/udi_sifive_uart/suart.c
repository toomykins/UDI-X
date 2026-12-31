/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_sifive_uart/suart.c -- UDI driver for the UART of SiFive's
 * FE310, FU540 and FU740, a udi_x_serial provider on the platform bus.
 * Strict ISO C90, one region.
 *
 * The UART has two FIFOs of 8 bytes, a divisor of 16 bits and very little
 * else: 8 data bits, no parity, one or two stop bits, no modem lines, no
 * break, and no report of any receive error.  A read of RXDATA takes a byte
 * out, so the only way to learn whether there is one without that is the
 * watermark bit in IP.  The input clock is the platform's
 * plat_clock_frequency.
 *
 * One trans runs at a time, on io_gcb.  The interrupt's preprocessing masks
 * the UART (IE = 0) and passes the event on.  The service trans then empties
 * the receive FIFO, fills the transmit FIFO and unmasks what is wanted: the
 * receive interrupt while the ring has room, the transmit interrupt, which
 * the hardware asserts for as long as its FIFO is empty, only after there was
 * something to send.  While a client is bound a tick of SU_TICK_MS runs the
 * same service, for lost interrupts, for DRAIN, and for a platform without
 * the interrupt.
 *
 * When the ring is full the driver leaves bytes in the FIFO.  What arrives
 * after that the hardware drops, and it does not say so.
 *
 * Nothing tells either when the last byte has left the shift register.  The
 * driver takes the line for idle when the FIFO has been empty for as long as
 * a character takes.
 *
 * The device is gone when TXDATA, whose bits 30 to 0 are always zero, reads
 * as all ones.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#ifndef UDI_X_SERIAL_VERSION
#define UDI_X_SERIAL_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_serial.h>

#define SU_META_BUS	1
#define SU_META_SER	2

#define SU_OPS_BUS	1
#define SU_OPS_SER	2
#define SU_OPS_INTR	3

#define SU_CB_BUS_BIND		1
#define SU_CB_INTR_ATTACH	2
#define SU_CB_INTR_EVENT	3
#define SU_CB_INTR_DETACH	4
#define SU_CB_GCB		5
#define SU_CB_RX		6

#define SU_N_EVENT	4	/* interrupt event cbs */
#define SU_N_RX		4	/* rx cbs we own */
#define SU_TXQ		32	/* tx_reqs outstanding (max_req) */
#define SU_RING		1024	/* receive buffer */
#define SU_RXMAX	64	/* bytes taken per service */
#define SU_TXMAX	32	/* bytes offered per service */
#define SU_TICK_MS	20
#define SU_LINE_WAIT	25	/* ticks that SET_LINE waits for the FIFO */
#define SU_CHAR_BITS	12	/* a character with two stop bits, and one more */

/* ---- the hardware -------------------------------------------------------- */

#define SU_FIFO		8

#define R_TXDATA	0x00
#define R_RXDATA	0x04	/* the read takes the byte out */
#define R_TXCTRL	0x08
#define R_RXCTRL	0x0C
#define R_IE		0x10
#define R_IP		0x14
#define R_DIV		0x18
#define REGS_LEN	0x1C

#define DATA_FLAG	0x80000000UL	/* TXDATA: full, RXDATA: empty */

/* the watermark is in bits 18:16 of both */
#define TXCTRL_EN	0x01
#define TXCTRL_STOP2	0x02
#define TXCTRL_EMPTY	0x10000UL	/* IP_TX: less than one byte waits */
#define TXCTRL_BITS	0x70003UL
#define RXCTRL_EN	0x01		/* and IP_RX: more than none */
#define RXCTRL_BITS	0x70001UL

#define IE_TX		0x01
#define IE_RX		0x02
#define IE_BITS		0x03

/* the receiver samples each bit 16 times */
#define DIV_MIN		16

/* trans memory: 32-bit words in native order, then bytes */
#define M_IE		0
#define M_TXCTRL	4
#define M_DIV		8
#define M_CLEAR		12	/* bytes to throw away first */
#define M_TXN		16	/* bytes at M_TX */
#define M_RXROOM	20	/* bytes wanted at M_RX */
#define M_TXDONE	24	/* results from here on */
#define M_RXN		28
#define M_IP		32	/* at the end */
#define M_GONE		36
#define M_ID		40	/* PROBE: bits that no UART has set */
#define M_TX		44
#define M_RX		(M_TX + SU_TXMAX)
#define M_SIZE		(M_RX + SU_RXMAX)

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
#define L_LINE		2
#define L_PROBE		3
#define L_CLOSE		4

static udi_pio_trans_t su_list[] = {
	/*
	 * Throw away up to M_CLEAR bytes, take up to M_RXROOM, send up to
	 * M_TXN, set IE.
	 */
	LABEL(L_SERVICE),
	IN(R1, R_TXDATA),
	INC(R1), SKIPNZ(R1), BR(19),		/* all ones */
	IMM(R7, 1), { UDI_PIO_SHIFT_LEFT + R7, B4, 31 },
	LDM(R5, M_CLEAR),
	LABEL(14),
	SKIPNZ(R5), BR(15),
	IN(R3, R_RXDATA),
	{ UDI_PIO_AND + R3, B4, R7 }, SKIPZ(R3), BR(15),
	DEC(R5),
	BR(14),
	LABEL(15),
	IMM(R4, 0),
	LDM(R5, M_RXROOM),
	IMM(R0, M_RX),
	LABEL(10),
	SKIPNZ(R5), BR(11),
	IN(R3, R_RXDATA),
	MOV(R1, R3), { UDI_PIO_AND + R1, B4, R7 }, SKIPZ(R1), BR(11),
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
	IN(R1, R_TXDATA),
	{ UDI_PIO_AND + R1, B4, R7 }, SKIPZ(R1), BR(13),
	IMM(R3, 0),
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R0, B1, R3 },
	OUT(R3, R_TXDATA),
	INC(R0), INC(R4), DEC(R5),
	BR(12),
	LABEL(13),
	STM(R4, M_TXDONE),
	IN(R1, R_IP), STM(R1, M_IP),
	WRM(R_IE, M_IE),
	END,
	LABEL(19),
	IMM(R2, 1), STM(R2, M_GONE),
	END,

	/*
	 * Program the line.  With M_CLEAR the receiver was off, and what is
	 * in its FIFO is not for this client.
	 */
	LABEL(L_LINE),
	WRM(R_DIV, M_DIV),
	WRM(R_TXCTRL, M_TXCTRL),
	IMM(R7, 1), { UDI_PIO_SHIFT_LEFT + R7, B4, 31 },
	LDM(R5, M_CLEAR),
	LABEL(16),
	SKIPNZ(R5), BR(17),
	IN(R3, R_RXDATA),
	{ UDI_PIO_AND + R3, B4, R7 }, SKIPZ(R3), BR(17),
	DEC(R5),
	BR(16),
	LABEL(17),
	IMM(R3, RXCTRL_EN), OUT(R3, R_RXCTRL),
	WRM(R_IE, M_IE),
	END,

	/*
	 * The client leaves.  The FIFO may still be sending, so neither stop
	 * the transmitter nor touch its rate.
	 */
	LABEL(L_CLOSE),
	IMM(R3, 0), OUT(R3, R_IE), OUT(R3, R_RXCTRL),
	END,

	/*
	 * Is it there?  The block has no ID, but its reserved bits read as
	 * zeros.  Firmware may be using it for its messages, so do no more
	 * than mask the interrupts and set the watermark.
	 */
	LABEL(L_PROBE),
	IN(R1, R_TXDATA), { UDI_PIO_SHIFT_LEFT + R1, B4, 1 }, MOV(R4, R1),
	IN(R1, R_IE), ANDI(R1, 0xFFFF & ~IE_BITS), OR(R4, R1),
	IN(R1, R_IP), ANDI(R1, 0xFFFF & ~IE_BITS), OR(R4, R1),
	IN(R1, R_DIV), { UDI_PIO_SHIFT_RIGHT + R1, B4, 16 }, OR(R4, R1),
	IN(R1, R_TXCTRL), { UDI_PIO_SHIFT_RIGHT + R1, B4, 19 }, OR(R4, R1),
	IN(R1, R_RXCTRL), { UDI_PIO_SHIFT_RIGHT + R1, B4, 19 }, OR(R4, R1),
	STM(R4, M_ID),
	SKIPZ(R4), END,
	IMM(R3, 0), OUT(R3, R_IE),
	/* the watermark is 0 after a reset, and IP_TX then never set */
	IN(R1, R_TXCTRL), ANDI(R1, TXCTRL_EN | TXCTRL_STOP2),
	IMM(R3, 1), { UDI_PIO_SHIFT_LEFT + R3, B4, 16 }, OR(R1, R3),
	OUT(R1, R_TXCTRL),
	END
};

/* interrupt preprocessing */
static udi_pio_trans_t isr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	END,
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_IP), IN(R1, R_IE),
	{ UDI_PIO_AND + R0, B4, R1 }, SKIPNZ(R0), BR(9),
	IMM(R0, 0), OUT(R0, R_IE),
	END,
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	END
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state --------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} su_chan_t;

enum { C_NONE, C_BINDING, C_BOUND, C_UNBINDING };

/* the control request in cur; K_LAST: it is over when the trans is */
enum { K_NONE, K_SETTLE, K_LAST, K_DRAIN };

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
	udi_ubit32_t	txctrl, div;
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
	udi_ubit8_t	ring[SU_RING];
	unsigned	r_head, r_len;
	udi_ubit16_t	rx_flags;	/* for the next rx_ind */
	udi_boolean_t	pend_gone;
	udi_x_serial_data_cb_t *rx_free[SU_N_RX];
	int		n_rx, n_rx_free;

	/* transmit */
	udi_x_serial_data_cb_t *txq[SU_TXQ];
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
	udi_ubit32_t	st_rx, st_tx;
} su_rdata_t;

#define CHAN_RD(cb)	((su_rdata_t *)((su_chan_t *)UDI_GCB(cb)->context)->rdata)

static void kick(su_rdata_t *rd);
static void ctrl_step(su_rdata_t *rd);
static void bind_probed(su_rdata_t *rd);
static udi_ubit32_t first_baud(udi_ubit32_t clk);
static void child_bind_done(su_rdata_t *rd);
static void child_close(su_rdata_t *rd);
static void teardown_try(su_rdata_t *rd);

static udi_ubit32_t
get(su_rdata_t *rd, unsigned off)
{
	return *(udi_ubit32_t *)(void *)(rd->mem + off);
}

static void
put(su_rdata_t *rd, unsigned off, udi_ubit32_t v)
{
	*(udi_ubit32_t *)(void *)(rd->mem + off) = v;
}

/* ---- transmit ------------------------------------------------------------ */

static void
tx_ack_first(su_rdata_t *rd, udi_status_t st)
{
	udi_x_serial_data_cb_t *cb = rd->txq[rd->t_head];

	cb->count = (udi_ubit8_t)rd->t_off;
	rd->t_off = 0;
	rd->t_head = (rd->t_head + 1) % SU_TXQ;
	rd->t_n--;
	if (rd->t_flush > 0)
		rd->t_flush--;
	udi_x_serial_tx_ack(cb, st);
}

/* may the client's data go out? */
static udi_boolean_t
tx_open(su_rdata_t *rd)
{
	return rd->child == C_BOUND && !rd->held && rd->t_flush == 0 &&
		(rd->k == K_NONE || rd->k == K_DRAIN);
}

static udi_boolean_t
flow_char_open(su_rdata_t *rd)
{
	return rd->child == C_BOUND && rd->flow_char != 0 &&
		(rd->k == K_NONE || rd->k == K_DRAIN);
}

/* copy what goes out next, and say how much */
static unsigned
tx_batch(su_rdata_t *rd)
{
	udi_ubit8_t *to = rd->mem + M_TX;
	unsigned n = 0, off = rd->t_off, k;
	int i;

	rd->batch_flow = flow_char_open(rd);
	if (rd->batch_flow)
		to[n++] = rd->flow_char;
	if (!tx_open(rd))
		return n;
	for (i = 0; i < rd->t_n && n < SU_TXMAX; i++, off = 0) {
		udi_x_serial_data_cb_t *cb = rd->txq[(rd->t_head + i) % SU_TXQ];

		k = cb->count - off;
		if (k > SU_TXMAX - n)
			k = SU_TXMAX - n;
		udi_memcpy(to + n, cb->data + off, k);
		n += k;
	}
	return n;
}

/* the FIFO took the first n bytes of the batch */
static void
tx_sent(su_rdata_t *rd, unsigned n)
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
throttle(su_rdata_t *rd)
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
rx_deliver(su_rdata_t *rd)
{
	udi_x_serial_data_cb_t *cb;
	unsigned n;

	while (rd->child == C_BOUND && rd->n_rx_free > 0 &&
	       (rd->r_len > 0 || rd->pend_gone)) {
		cb = rd->rx_free[--rd->n_rx_free];
		for (n = 0; n < UDI_X_SERIAL_DATA_MAX && rd->r_len > 0; n++) {
			cb->data[n] = rd->ring[rd->r_head];
			rd->r_head = (rd->r_head + 1) % SU_RING;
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
rx_store(su_rdata_t *rd, unsigned n)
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
		rd->ring[(rd->r_head + rd->r_len) % SU_RING] = c;
		rd->r_len++;
		rd->st_rx++;
	}
}

/* ---- the engine ---------------------------------------------------------- */

static void trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		       udi_ubit16_t result);

static void
run(su_rdata_t *rd, udi_index_t label)
{
	rd->label = label;
	udi_pio_trans(trans_done, rd->io_gcb, rd->pio, label, NULL, rd->mem);
}

static udi_ubit32_t
rx_interrupt(su_rdata_t *rd)
{
	return rd->attached && rd->child == C_BOUND && rd->r_len < SU_RING ?
		IE_RX : 0;
}

/* program the line as rd has it */
static void
run_line(su_rdata_t *rd, unsigned clear)
{
	/* 12 bits last 12 * (div + 1) / clk seconds, a second at most */
	rd->char_us = SU_CHAR_BITS * (rd->div + 1) / (rd->clk / 1000 + 1) * 1000 +
		1000;
	put(rd, M_TXCTRL, rd->txctrl);
	put(rd, M_DIV, rd->div);
	put(rd, M_CLEAR, clear);
	put(rd, M_IE, rx_interrupt(rd));
	run(rd, L_LINE);
}

static void
run_service(su_rdata_t *rd)
{
	unsigned n, room;

	rd->due = FALSE;
	rd->clearing = rd->clear;
	rd->clear = 0;
	rd->f_run = rd->f_n;
	n = tx_batch(rd);
	room = rd->child == C_BOUND ? SU_RING - rd->r_len : 0;
	put(rd, M_CLEAR, rd->clearing & UDI_X_SERIAL_FLUSH_RX ? SU_FIFO : 0);
	put(rd, M_RXROOM, room > SU_RXMAX ? SU_RXMAX : room);
	put(rd, M_TXN, n);
	put(rd, M_GONE, 0);
	/* without a handler the line has to stay low */
	put(rd, M_IE, rx_interrupt(rd) | (rd->attached && n > 0 ? IE_TX : 0));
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
cur_done(su_rdata_t *rd, udi_status_t st)
{
	udi_x_serial_ctrl_cb_t *cb = rd->cur;

	rd->cur = NULL;
	rd->k = K_NONE;
	if (cb != NULL)
		ctrl_ack(cb, st);
}

/* answer everything that the client waits for */
static void
abort_all(su_rdata_t *rd, udi_status_t st)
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
tick_stop(su_rdata_t *rd)
{
	if (rd->ticking) {
		rd->ticking = FALSE;
		udi_timer_cancel(rd->tick_gcb);
	}
}

static void
gone(su_rdata_t *rd)
{
	udi_debug_printf("sfuart: the UART has gone away\n");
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
flush_done(su_rdata_t *rd)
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
idle_check(su_rdata_t *rd)
{
	udi_time_t t;

	if (get(rd, M_TXDONE) != 0 || !(get(rd, M_IP) & IE_TX)) {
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
service_done(su_rdata_t *rd)
{
	if (get(rd, M_GONE) != 0) {
		gone(rd);
		return;
	}
	idle_check(rd);
	tx_sent(rd, (unsigned)get(rd, M_TXDONE));
	flush_done(rd);
	rx_store(rd, (unsigned)get(rd, M_RXN));
	rx_deliver(rd);
}

static void
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	su_rdata_t *rd = gcb->context;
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
	else if (rd->k == K_LAST && rd->child == C_BINDING)
		child_bind_done(rd);
	else if (rd->k == K_LAST)
		cur_done(rd, UDI_OK);
	kick(rd);
}

/* start the next trans, if one is wanted and none runs */
static void
kick(su_rdata_t *rd)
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
	su_rdata_t *rd = context;

	rd->ticks += 1 + nmissed;
	rd->due = TRUE;
	rd->tx_wait = FALSE;
	kick(rd);
}

/* ---- control ------------------------------------------------------------- */

/*
 * The register's value for a rate, which is the divisor less one, or FALSE.
 * With a divisor of 16 or more the rate is never more than 1/32 off.
 */
static udi_boolean_t
baud_find(udi_ubit32_t clk, udi_ubit32_t baud, udi_ubit32_t *reg,
	  udi_ubit32_t *rate)
{
	udi_ubit32_t d;

	if (baud == 0 || baud > clk / DIV_MIN)
		return FALSE;
	d = clk / baud;
	if (clk % baud >= baud - clk % baud)
		d++;
	if (d > 0x10000UL)
		return FALSE;
	*reg = d - 1;
	*rate = clk / d;
	return TRUE;
}

/* take SET_LINE's values over, all or none */
static udi_status_t
line_set(su_rdata_t *rd, udi_x_serial_ctrl_cb_t *cb)
{
	unsigned high = cb->xoff_limit != 0 ? cb->xoff_limit : SU_RING * 3 / 4;
	unsigned low = cb->xon_limit != 0 ? cb->xon_limit : SU_RING / 4;
	udi_ubit32_t reg, rate;

	if (cb->data_bits == 9 ||
	    (cb->flow & ~(unsigned)UDI_X_SERIAL_FLOW_XON_XOFF))
		return UDI_STAT_NOT_SUPPORTED;
	if (cb->data_bits != 8 || cb->parity != UDI_X_SERIAL_PARITY_NONE ||
	    (cb->stop_bits != UDI_X_SERIAL_STOP_1 &&
	     cb->stop_bits != UDI_X_SERIAL_STOP_2) || high > SU_RING ||
	    (cb->xoff_limit != 0 && cb->xon_limit != 0 && low >= high) ||
	    !baud_find(rd->clk, cb->baud, &reg, &rate))
		return UDI_STAT_INVALID_STATE;
	if (low >= high)		/* one of them is the default */
		low = high / 2;
	rd->div = reg;
	cb->baud = rate;
	rd->txctrl = TXCTRL_EN | TXCTRL_EMPTY |
		(cb->stop_bits == UDI_X_SERIAL_STOP_2 ? TXCTRL_STOP2 : 0);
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
waited(su_rdata_t *rd, udi_ubit32_t ms)
{
	return rd->ticks - rd->k_ticks > ms / SU_TICK_MS + (ms % SU_TICK_MS != 0);
}

/* move the current request along, or start the next one.  No trans runs. */
static void
ctrl_step(su_rdata_t *rd)
{
	udi_x_serial_ctrl_cb_t *cb;
	udi_status_t st;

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
				rd->k = K_DRAIN;
			}
			return;
		case K_SETTLE:
			/* let what is in the FIFO go out at the old rate */
			if (!rd->tx_idle && !waited(rd, SU_LINE_WAIT * SU_TICK_MS))
				return;
			rd->k = K_LAST;
			run_line(rd, rd->child == C_BINDING ? SU_FIFO : 0);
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
su_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	su_rdata_t *rd = UDI_GCB(cb)->context;

	(void)flags;
	udi_intr_event_rdy(cb);		/* IE is 0 until the service */
	rd->due = TRUE;
	rd->tx_wait = FALSE;
	kick(rd);
}

static void
su_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- udi_x_serial provider ops ------------------------------------------- */

/* (udi_channel_op_abort is not acted on: the operation runs its course) */
static void
su_ser_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
rx_cbs_free(su_rdata_t *rd)
{
	while (rd->n_rx_free > 0)
		udi_cb_free(UDI_GCB(rd->rx_free[--rd->n_rx_free]));
	rd->n_rx = 0;
}

/* the line is set up, or the UART went away meanwhile */
static void
child_bind_done(su_rdata_t *rd)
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
	cb->max_req = SU_TXQ;
	cb->n_ind = SU_N_RX;
	cb->instance_flags = 0;
	cb->kind = UDI_X_SERIAL_KIND_UART;
	cb->type = UDI_X_SERIAL_TYPE_OTHER;
	cb->caps = UDI_X_SERIAL_CAP_XON_XOFF;
	cb->fifo_size = SU_FIFO;
	cb->max_xfer = UDI_X_SERIAL_DATA_MAX;
	cb->max_baud = rd->clk / DIV_MIN;
	cb->min_baud = rd->clk / 0x10000UL + 1;
	udi_x_serial_bind_ack(cb, UDI_OK);
}

static void
su_rx_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	su_rdata_t *rd = ((su_chan_t *)gcb->context)->rdata;
	udi_ubit32_t rate;
	udi_time_t t;

	if (new_cb != NULL) {
		new_cb->context = gcb->context;
		rd->rx_free[rd->n_rx_free++] =
			UDI_MCB(new_cb, udi_x_serial_data_cb_t);
		rd->n_rx++;
	}
	if (rd->n_rx < SU_N_RX) {
		udi_cb_alloc(su_rx_got, gcb, SU_CB_RX, rd->child_chan);
		return;
	}
	/* the initial line, 8N1, once the FIFO is empty: the last client may
	   just have gone */
	(void)baud_find(rd->clk, first_baud(rd->clk), &rd->div, &rate);
	rd->txctrl = TXCTRL_EN | TXCTRL_EMPTY;
	rd->flow = 0;
	rd->xon = rd->xoff = 0;
	rd->throttled = rd->held = FALSE;
	rd->r_head = rd->r_len = 0;
	rd->rx_flags = 0;
	rd->st_rx = rd->st_tx = 0;
	rd->tx_empty = rd->tx_idle = rd->tx_wait = FALSE;
	rd->k = K_SETTLE;
	rd->k_ticks = rd->ticks;
	rd->due = TRUE;
	rd->ticking = TRUE;
	t.seconds = 0;
	t.nanoseconds = SU_TICK_MS * 1000000UL;
	udi_timer_start_repeating(tick, rd->tick_gcb, t);
	kick(rd);
}

static void
su_ser_bind_req(udi_x_serial_bind_cb_t *cb)
{
	su_chan_t *ch = UDI_GCB(cb)->context;
	su_rdata_t *rd = ch->rdata;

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
	su_rx_got(UDI_GCB(cb), NULL);
}

/*
 * The client leaves and no trans runs.  Answer its requests and stop the
 * receiver.  The transmitter stays on for the few bytes in its FIFO, which
 * the client was told are sent.  The unbind ends once every rx cb is back.
 */
static void
child_close(su_rdata_t *rd)
{
	udi_x_serial_bind_cb_t *cb = rd->child_cb;

	if (!rd->closed) {
		rd->closed = TRUE;
		tick_stop(rd);
		abort_all(rd, UDI_STAT_TERMINATED);
		if (!rd->gone) {
			run(rd, L_CLOSE);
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
su_ser_unbind_req(udi_x_serial_bind_cb_t *cb)
{
	su_rdata_t *rd = CHAN_RD(cb);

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
flush_req(su_rdata_t *rd, udi_x_serial_ctrl_cb_t *cb)
{
	rd->clear |= (udi_ubit8_t)cb->arg;
	if (cb->arg & UDI_X_SERIAL_FLUSH_TX) {
		/* The transmit FIFO cannot be cleared: up to 8 bytes, which
		   were acknowledged, still go out.
		   t_flush: not what the client asks for later */
		rd->t_flush = rd->t_n;
		if (rd->k == K_DRAIN)
			cur_done(rd, UDI_STAT_ABORTED);
	}
	rd->flushq[rd->f_n++] = cb;
	rd->due = TRUE;
	kick(rd);
}

static void
su_ser_ctrl_req(udi_x_serial_ctrl_cb_t *cb)
{
	su_rdata_t *rd = CHAN_RD(cb);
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
su_ser_tx_req(udi_x_serial_data_cb_t *cb)
{
	su_rdata_t *rd = CHAN_RD(cb);
	udi_status_t st = UDI_OK;

	if (rd->child != C_BOUND || cb->count > UDI_X_SERIAL_DATA_MAX)
		st = UDI_STAT_INVALID_STATE;
	else if (rd->gone)
		st = UDI_STAT_NOT_RESPONDING;
	else if (rd->t_n == SU_TXQ)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK || cb->count == 0) {
		cb->count = 0;
		udi_x_serial_tx_ack(cb, st);
		return;
	}
	rd->txq[(rd->t_head + rd->t_n) % SU_TXQ] = cb;
	rd->t_n++;
	kick(rd);
}

static void
su_ser_rx_res(udi_x_serial_data_cb_t *cb)
{
	su_rdata_t *rd = CHAN_RD(cb);
	udi_boolean_t full = rd->r_len == SU_RING;

	rd->rx_free[rd->n_rx_free++] = cb;
	rx_deliver(rd);
	if (full && rd->r_len < SU_RING)
		rd->due = TRUE;		/* the FIFO may hold bytes */
	kick(rd);
}

static void
su_ser_info_req(udi_x_serial_info_cb_t *cb)
{
	su_rdata_t *rd = CHAN_RD(cb);

	cb->rx_bytes = rd->st_rx;
	cb->tx_bytes = rd->st_tx;
	/* the ring never overflows, and the UART reports no errors */
	cb->overruns = cb->sw_overruns = 0;
	cb->parity_errs = cb->framing_errs = cb->breaks = 0;
	cb->cts = cb->dsr = cb->rng = cb->dcd = 0;
	udi_x_serial_info_ack(cb, rd->child != C_BOUND ? UDI_STAT_INVALID_STATE :
			      rd->gone ? UDI_STAT_NOT_RESPONDING : UDI_OK);
}

/* ---- parent bind --------------------------------------------------------- */

/* give back everything but the bus bind cb */
static void
release(su_rdata_t *rd)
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
bind_end(su_rdata_t *rd, udi_status_t st)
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
	su_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->step < SU_N_EVENT) {
		udi_cb_alloc(bind_event_got, gcb, SU_CB_INTR_EVENT, rd->intr_chan);
		return;
	}
	rd->running = TRUE;
	bind_end(rd, UDI_OK);
}

static void
su_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	su_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_debug_printf("sfuart: no interrupt (status %u), polling every %u ms\n",
				 (unsigned)st, SU_TICK_MS);
		udi_channel_close(rd->intr_chan);
		rd->intr_chan = UDI_NULL_CHANNEL;
		rd->running = TRUE;
		bind_end(rd, UDI_OK);
		return;
	}
	rd->attached = TRUE;
	rd->isr = UDI_NULL_PIO_HANDLE;	/* the bridge unmaps it at detach */
	rd->step = 0;
	udi_cb_alloc(bind_event_got, rd->bind_event, SU_CB_INTR_EVENT,
		     rd->intr_chan);
}

static void
bind_attach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	su_rdata_t *rd = gcb->context;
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
	su_rdata_t *rd = gcb->context;

	rd->intr_chan = ch;
	udi_cb_alloc(bind_attach_got, gcb, SU_CB_INTR_ATTACH,
		     UDI_GCB(rd->bus_cb)->channel);
}

/* the rate until SET_LINE, 0 if the clock is good for nothing */
static udi_ubit32_t
first_baud(udi_ubit32_t clk)
{
	udi_ubit32_t reg, rate;

	/* the FU540's 500 MHz go down to 7630 baud only, so 9600 may be out
	   of reach on a faster part */
	if (baud_find(clk, 9600, &reg, &rate))
		return 9600;
	return baud_find(clk, 115200UL, &reg, &rate) ? 115200UL : 0;
}

static void
bind_probed(su_rdata_t *rd)
{
	udi_ubit32_t id = get(rd, M_ID);

	if (id != 0) {
		udi_debug_printf("sfuart: no SiFive UART: reserved bits read 0x%x\n",
				 (unsigned)id);
		bind_end(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (first_baud(rd->clk) == 0) {
		udi_debug_printf("sfuart: no usable rate from a clock of %u Hz\n",
				 (unsigned)rd->clk);
		bind_end(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_channel_spawn(bind_chan_got, rd->bind_event,
			  rd->bind_event->channel, 0, SU_OPS_INTR, rd);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	su_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->io_gcb == NULL) {
		rd->io_gcb = new_cb;
		udi_cb_alloc(bind_gcb_got, gcb, SU_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	rd->tick_gcb = new_cb;
	run(rd, L_PROBE);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	su_rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_cb_alloc(bind_gcb_got, gcb, SU_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_isr_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	su_rdata_t *rd = gcb->context;

	rd->isr = h;
	udi_mem_alloc(bind_mem_got, gcb, M_SIZE, UDI_MEM_MOVABLE);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	su_rdata_t *rd = gcb->context;

	rd->pio = h;
	udi_pio_map(bind_isr_got, gcb, 0, 0, REGS_LEN, isr_list, NELEM(isr_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static const char *const attr_names[] = {
	"plat_reg0_size", "plat_clock_frequency"
};

static void
bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	su_rdata_t *rd = gcb->context;
	udi_ubit32_t v = type == UDI_ATTR_UBIT32 && len == 4 ?
		UDI_ATTR32_GET(rd->attr) : 0;

	switch (rd->step++) {
	case 0:
		if (v < REGS_LEN) {
			udi_debug_printf("sfuart: only %u bytes of registers\n",
					 (unsigned)v);
			bind_end(rd, UDI_STAT_CANNOT_BIND);
			return;
		}
		break;
	default:
		rd->clk = v;
		udi_pio_map(bind_pio_got, gcb, 0, 0, REGS_LEN, su_list,
			    NELEM(su_list), UDI_PIO_LITTLE_ENDIAN |
			    UDI_PIO_STRICTORDER, 0, 0);
		return;
	}
	udi_instance_attr_get(bind_attr_got, gcb, attr_names[rd->step], 0,
			      rd->attr, sizeof (rd->attr));
}

static void
su_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		udi_ubit8_t endianness, udi_status_t st)
{
	su_rdata_t *rd = UDI_GCB(cb)->context;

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
su_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	su_rdata_t *rd = UDI_GCB(cb)->context;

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
su_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	su_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	udi_channel_close(rd->intr_chan);
	rd->intr_chan = UDI_NULL_CHANNEL;
	rd->attached = rd->detaching = FALSE;
	teardown_try(rd);
}

static void
detach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	su_rdata_t *rd = gcb->context;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = rd;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

/*
 * UDI_DMGMT_UNBIND, once the client has gone: its unbind left the UART
 * masked.  The transmitter stays on, as the FIFO may still be sending.
 */
static void
teardown_try(su_rdata_t *rd)
{
	if (rd->unbind_mgmt == NULL || rd->child != C_NONE || rd->label != 0 ||
	    rd->detaching)
		return;
	if (rd->attached) {
		rd->detaching = TRUE;
		udi_cb_alloc(detach_got, rd->tick_gcb, SU_CB_INTR_DETACH,
			     UDI_GCB(rd->bus_cb)->channel);
		return;
	}
	rd->running = FALSE;
	release(rd);
	udi_bus_unbind_req(rd->bus_cb);
	rd->bus_cb = NULL;
}

static void
su_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	su_rdata_t *rd = UDI_GCB(cb)->context;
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
su_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	su_rdata_t *rd = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->running || rd->gone) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		attrstr(&cb->attr_list[0], "identifier", "sifive-uart");
		attrstr(&cb->attr_list[1], "address_locator", "0");
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, SU_OPS_SER);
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
su_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
su_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	su_rdata_t *rd = UDI_GCB(cb)->context;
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
su_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables --------------------------------------------------------- */

static udi_mgmt_ops_t su_mgmt_ops = {
	su_usage_ind,
	su_enumerate_req,
	su_devmgmt_req,
	su_final_cleanup_req
};

static udi_bus_device_ops_t su_bus_ops = {
	su_bus_channel_event_ind,
	su_bus_bind_ack,
	su_bus_unbind_ack,
	su_intr_attach_ack,
	su_intr_detach_ack
};

static udi_intr_handler_ops_t su_intr_ops = {
	su_intr_channel_event_ind,
	su_intr_event_ind
};

static udi_x_serial_provider_ops_t su_ser_ops = {
	su_ser_channel_event_ind,
	su_ser_bind_req,
	su_ser_unbind_req,
	su_ser_ctrl_req,
	su_ser_tx_req,
	su_ser_rx_res,
	su_ser_info_req
};

static const udi_ubit8_t su_flags[8] = { 0 };

static udi_primary_init_t su_primary_init = {
	&su_mgmt_ops,
	su_flags,
	0,
	2,			/* enumeration attr list length */
	sizeof (su_rdata_t),
	0,
	0
};

static udi_ops_init_t su_ops_init_list[] = {
	{ SU_OPS_BUS, SU_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&su_bus_ops, su_flags },
	{ SU_OPS_SER, SU_META_SER, UDI_X_SERIAL_PROVIDER_OPS_NUM,
	  sizeof (su_chan_t), (udi_ops_vector_t *)&su_ser_ops, su_flags },
	{ SU_OPS_INTR, SU_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&su_intr_ops, su_flags },
	{ 0, 0, 0, 0, NULL, NULL }
};

static udi_cb_init_t su_cb_init_list[] = {
	{ SU_CB_BUS_BIND, SU_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ SU_CB_INTR_ATTACH, SU_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0,
	  NULL },
	{ SU_CB_INTR_EVENT, SU_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ SU_CB_INTR_DETACH, SU_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,
	  NULL },
	{ SU_CB_RX, SU_META_SER, UDI_X_SERIAL_DATA_CB_NUM, 0, 0, NULL },
	{ 0, 0, 0, 0, 0, NULL }
};

static udi_gcb_init_t su_gcb_init_list[] = {
	{ SU_CB_GCB, 0 },
	{ 0, 0 }
};

udi_init_t udi_init_info = {
	&su_primary_init,
	NULL,
	su_ops_init_list,
	su_cb_init_list,
	su_gcb_init_list,
	NULL
};
