/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_cmsdk_uart/cmsdk_uart.c -- UDI driver for the APB UART of Arm's
 * Cortex-M System Design Kit (CMSDK), a udi_x_serial provider on the platform
 * bus. See PROVENANCE.md. Strict ISO C90, one region.
 * The queues, the engine and the unbind come from this project's
 * drivers/udi_sifive_uart.
 *
 * The UART holds one character for each direction. It has 8 data bits, no
 * parity, one stop bit, no modem lines and no break. The rate is that of
 * plat_clock_frequency divided by BAUDDIV.
 *
 * One trans runs at a time, on io_gcb. The interrupts are events: INTSTATUS
 * latches that a character came in or that the transmit register became empty,
 * and the preprocessing clears it before the region hears of it. The service
 * trans then looks at STATE, so an event that comes meanwhile raises the line
 * again and none is lost. While a client is bound a tick of TICK_MS runs the
 * same service, for DRAIN, and for a platform without the interrupts.
 *
 * Boards wire up the interrupts in two ways, and the number of interrupts of
 * the device says which one it is: a single combined one, or one for the
 * receiver and one for the transmitter. The binding of "arm,mps2-uart" begins
 * with the receiver's, the device trees with "arm,cmsdk-uart" with the
 * transmitter's. A third one, for overruns, is not needed: a character that is
 * lost comes with one that was received.
 *
 * When the ring is full the driver leaves a character in the UART. If another
 * one comes, the hardware counts it as an overrun.
 *
 * Nothing tells when the last bit has left the shift register. The driver takes
 * the line for idle when the transmit register has been empty for as long as a
 * character takes.
 *
 * The device is gone when STATE, whose bits 31 to 4 are always zero, reads as
 * all ones.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#ifndef UDI_X_SERIAL_VERSION
#define UDI_X_SERIAL_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_serial.h>

#define META_BUS	1
#define META_SER	2

#define OPS_BUS	1
#define OPS_SER	2
#define OPS_INTR	3

#define CB_BUS_BIND		1
#define CB_INTR_ATTACH	2
#define CB_INTR_EVENT	3
#define CB_INTR_DETACH	4
#define CB_GCB		5
#define CB_RX		6

#define LINES		2	/* interrupts at most */
#define N_EVENT	4	/* interrupt event cbs for each */
#define N_RX		4	/* rx cbs we own */
#define TXQ		32	/* tx_reqs outstanding (max_req) */
#define RING		1024	/* receive buffer */
#define RXMAX	64	/* bytes taken per service */
#define TXMAX	32	/* bytes offered per service */
#define TICK_MS	20
#define LINE_WAIT	500	/* ms that SET_LINE waits for the last two bytes,
				   besides what they take */
#define CHAR_BITS	12	/* a character, and two more to be sure */

/* ---- the hardware -------------------------------------------------------- */

#define R_DATA		0x00	/* the read takes the character out */
#define R_STATE		0x04
#define  STATE_TXFULL	0x01
#define  STATE_RXFULL	0x02
#define  STATE_RXOVER	0x08	/* write 1 to clear */
#define R_CTRL		0x08
#define  CTRL_TX	0x01
#define  CTRL_RX	0x02
#define  CTRL_TXINT	0x04
#define  CTRL_RXINT	0x08
#define R_INTSTATUS	0x0C	/* write 1 to clear */
#define  INT_TX		0x01
#define  INT_RX		0x02
#define  INT_ALL	0x0F
#define R_BAUDDIV	0x10	/* 20 bits */
#define R_PID0		0xFE0	/* one byte in each word */
#define R_CID0		0xFF0
#define REGS_LEN	0x1000

#define DIV_MIN		16		/* the least that BAUDDIV may be */
#define DIV_MAX		0xFFFFFUL

/* trans memory: 32-bit words in native order, then bytes */
#define M_CTRL		0
#define M_DIV		4
#define M_CLEAR		8	/* throw away what was received */
#define M_TXN		12	/* bytes at M_TX */
#define M_RXROOM	16	/* bytes wanted at M_RX */
#define M_TXDONE	20	/* results from here on */
#define M_RXN		24
#define M_STATE		28	/* at the end */
#define M_OVER		32	/* not 0: characters were lost */
#define M_GONE		36
#define M_ID		40	/* PROBE: not 0: another device */
#define M_TX		44
#define M_RX		(M_TX + TXMAX)
#define M_SIZE		(M_RX + RXMAX)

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
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define OR(r, rs)	{ UDI_PIO_OR + (r), B4, (rs) }
#define XOR(r, rs)	{ UDI_PIO_XOR + (r), B4, (rs) }
#define INC(r)		{ UDI_PIO_ADD_IMM + (r), B4, 1 }
#define DEC(r)		{ UDI_PIO_ADD_IMM + (r), B4, 0xFFFF }
#define END		{ UDI_PIO_END_IMM, B2, 0 }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* r = word at off, word at off = r, both through R6 */
#define LDM(r, off)	IMM(R6, off), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STM(r, off)	IMM(R6, off), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
#define WRM(reg, off)	LDM(R3, off), OUT(R3, reg)
#define WRI(reg, v)	IMM(R3, v), OUT(R3, reg)
/* go to the label unless the bit in STATE is as wanted */
#define UNLESS_SET(bit, n)	IN(R1, R_STATE), ANDI(R1, bit), SKIPNZ(R1), BR(n)
#define UNLESS_CLEAR(bit, n)	IN(R1, R_STATE), ANDI(R1, bit), SKIPZ(R1), BR(n)
/* R4 collects the bits in which an ID register is not as it should be */
#define ID_IS(reg, mask, v) \
	IN(R1, reg), ANDI(R1, mask), IMM(R2, v), XOR(R1, R2), OR(R4, R1)

#define L_SERVICE	1
#define L_LINE		2
#define L_PROBE		3
#define L_CLOSE		4

static udi_pio_trans_t reg_list[] = {
	/* Take up to M_RXROOM bytes, or throw away one, and send up to M_TXN. */
	LABEL(L_SERVICE),
	IN(R1, R_STATE),
	INC(R1), SKIPNZ(R1), BR(19),		/* all ones */
	LDM(R1, M_CLEAR), SKIPNZ(R1), BR(14),
	UNLESS_SET(STATE_RXFULL, 14),
	IN(R3, R_DATA),
	LABEL(14),
	IMM(R4, 0),
	LDM(R5, M_RXROOM),
	IMM(R0, M_RX),
	LABEL(10),
	SKIPNZ(R5), BR(11),
	UNLESS_SET(STATE_RXFULL, 11),
	IN(R3, R_DATA),
	{ UDI_PIO_STORE + UDI_PIO_MEM + R0, B1, R3 },
	INC(R0), INC(R4), DEC(R5),
	BR(10),
	LABEL(11),
	STM(R4, M_RXN),
	IN(R1, R_STATE), ANDI(R1, STATE_RXOVER), STM(R1, M_OVER),
	SKIPZ(R1), OUT(R1, R_STATE),
	IMM(R4, 0),
	LDM(R5, M_TXN),
	IMM(R0, M_TX),
	LABEL(12),
	SKIPNZ(R5), BR(13),
	UNLESS_CLEAR(STATE_TXFULL, 13),
	IMM(R3, 0),
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R0, B1, R3 },
	OUT(R3, R_DATA),
	INC(R0), INC(R4), DEC(R5),
	BR(12),
	LABEL(13),
	STM(R4, M_TXDONE),
	IN(R1, R_STATE), STM(R1, M_STATE),
	END,
	LABEL(19),
	IMM(R2, 1), STM(R2, M_GONE),
	END,

	/*
	 * Program the line. With M_CLEAR the receiver was off, and what it
	 * holds is not for this client. The transmitter must not run with a
	 * divisor below 16.
	 */
	LABEL(L_LINE),
	WRM(R_BAUDDIV, M_DIV),
	LDM(R1, M_CLEAR), SKIPNZ(R1), BR(16),
	UNLESS_SET(STATE_RXFULL, 15),
	IN(R3, R_DATA),
	LABEL(15),
	WRI(R_STATE, STATE_RXOVER),
	LABEL(16),
	WRM(R_CTRL, M_CTRL),
	END,

	/*
	 * The client leaves. The last character may still be on its way, so
	 * neither stop the transmitter nor touch its rate.
	 */
	LABEL(L_CLOSE),
	IN(R1, R_CTRL), ANDI(R1, CTRL_TX), OUT(R1, R_CTRL),
	WRI(R_INTSTATUS, INT_ALL),
	END,

	/*
	 * Is it there? Part 0x821 by Arm (JEP106 code 0x3B), any revision.
	 * Firmware may be using it for its messages, so do no more than mask
	 * the interrupts.
	 */
	LABEL(L_PROBE),
	IMM(R4, 0),
	ID_IS(R_PID0, 0xFF, 0x21), ID_IS(R_PID0 + 4, 0xFF, 0xB8),
	ID_IS(R_PID0 + 8, 0x0F, 0x0B),
	ID_IS(R_CID0, 0xFF, 0x0D), ID_IS(R_CID0 + 4, 0xFF, 0xF0),
	ID_IS(R_CID0 + 8, 0xFF, 0x05), ID_IS(R_CID0 + 12, 0xFF, 0xB1),
	STM(R4, M_ID),
	SKIPZ(R4), END,
	IN(R1, R_CTRL), ANDI(R1, CTRL_TX | CTRL_RX), OUT(R1, R_CTRL),
	WRI(R_INTSTATUS, INT_ALL),
	END
};

/*
 * Interrupt preprocessing, a list for each kind of line. INTSTATUS says that
 * the interrupt is ours. All ones say that nobody is there.
 */
#define INTR_LIST(bits) { \
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, \
	END, \
	LABEL(1), LABEL(2), LABEL(3), \
	IN(R0, R_INTSTATUS), \
	MOV(R1, R0), INC(R1), SKIPNZ(R1), BR(9), \
	ANDI(R0, bits), SKIPNZ(R0), BR(9), \
	OUT(R0, R_INTSTATUS), \
	END, \
	LABEL(9), \
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, \
	END \
}
static udi_pio_trans_t both_list[] = INTR_LIST(INT_RX | INT_TX);
static udi_pio_trans_t rx_list[] = INTR_LIST(INT_RX);
static udi_pio_trans_t tx_list[] = INTR_LIST(INT_TX);

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state --------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

enum { C_NONE, C_BINDING, C_BOUND, C_UNBINDING };

/* the control request in cur; K_LAST: it is over when the trans is */
enum { K_NONE, K_SETTLE, K_LAST, K_DRAIN };

typedef struct {
	udi_init_context_t init_context;

	/* parent */
	udi_cb_t	*bind_event;
	udi_bus_bind_cb_t *bus_cb;
	udi_pio_handle_t pio, isr;	/* isr: of the line being attached */
	udi_ubit8_t	*mem;
	udi_cb_t	*io_gcb, *tick_gcb;
	udi_channel_t	intr_chan[LINES];
	int		lines;		/* interrupts to attach */
	udi_boolean_t	combined;	/* it has a single one */
	udi_boolean_t	tx_first;	/* or two, in this order */
	int		attached;	/* and those that work */
	udi_boolean_t	detaching;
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
	udi_ubit32_t	div;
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
	udi_ubit8_t	ring[RING];
	unsigned	r_head, r_len;
	udi_ubit16_t	rx_flags;	/* for the next rx_ind */
	udi_boolean_t	pend_gone;
	udi_x_serial_data_cb_t *rx_free[N_RX];
	int		n_rx, n_rx_free;

	/* transmit */
	udi_x_serial_data_cb_t *txq[TXQ];
	int		t_head, t_n;
	unsigned	t_off;		/* bytes sent of the first one */
	int		t_flush;	/* the first so many are to be aborted */
	udi_ubit8_t	flow_char;	/* XON or XOFF to send, 0 if none */
	udi_boolean_t	batch_flow;	/* the batch begins with it */
	udi_boolean_t	tx_wait;	/* for the interrupt after a batch */
	udi_boolean_t	tx_empty;	/* TXFULL is off, since empty_at */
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
	udi_ubit32_t	st_rx, st_tx, st_over;
} rdata_t;

#define CHAN_RD(cb)	((rdata_t *)((chan_t *)UDI_GCB(cb)->context)->rdata)

static void kick(rdata_t *rd);
static void ctrl_step(rdata_t *rd);
static void bind_probed(rdata_t *rd);
static udi_ubit32_t first_baud(udi_ubit32_t clk);
static void child_bind_done(rdata_t *rd);
static void child_close(rdata_t *rd);
static void teardown_try(rdata_t *rd);

static udi_ubit32_t
get(rdata_t *rd, unsigned off)
{
	return *(udi_ubit32_t *)(void *)(rd->mem + off);
}

static void
put(rdata_t *rd, unsigned off, udi_ubit32_t v)
{
	*(udi_ubit32_t *)(void *)(rd->mem + off) = v;
}

/* ---- transmit ------------------------------------------------------------ */

static void
tx_ack_first(rdata_t *rd, udi_status_t st)
{
	udi_x_serial_data_cb_t *cb = rd->txq[rd->t_head];

	cb->count = (udi_ubit8_t)rd->t_off;
	rd->t_off = 0;
	rd->t_head = (rd->t_head + 1) % TXQ;
	rd->t_n--;
	if (rd->t_flush > 0)
		rd->t_flush--;
	udi_x_serial_tx_ack(cb, st);
}

/* may the client's data go out? */
static udi_boolean_t
tx_open(rdata_t *rd)
{
	return rd->child == C_BOUND && !rd->held && rd->t_flush == 0 &&
		(rd->k == K_NONE || rd->k == K_DRAIN);
}

static udi_boolean_t
flow_char_open(rdata_t *rd)
{
	return rd->child == C_BOUND && rd->flow_char != 0 &&
		(rd->k == K_NONE || rd->k == K_DRAIN);
}

/* copy what goes out next, and say how much */
static unsigned
tx_batch(rdata_t *rd)
{
	udi_ubit8_t *to = rd->mem + M_TX;
	unsigned n = 0, off = rd->t_off, k;
	int i;

	rd->batch_flow = flow_char_open(rd);
	if (rd->batch_flow)
		to[n++] = rd->flow_char;
	if (!tx_open(rd))
		return n;
	for (i = 0; i < rd->t_n && n < TXMAX; i++, off = 0) {
		udi_x_serial_data_cb_t *cb = rd->txq[(rd->t_head + i) % TXQ];

		k = cb->count - off;
		if (k > TXMAX - n)
			k = TXMAX - n;
		udi_memcpy(to + n, cb->data + off, k);
		n += k;
	}
	return n;
}

/* the UART took the first n bytes of the batch */
static void
tx_sent(rdata_t *rd, unsigned n)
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
throttle(rdata_t *rd)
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
rx_deliver(rdata_t *rd)
{
	udi_x_serial_data_cb_t *cb;
	unsigned n;

	while (rd->child == C_BOUND && rd->n_rx_free > 0 &&
	       (rd->r_len > 0 || rd->pend_gone)) {
		cb = rd->rx_free[--rd->n_rx_free];
		for (n = 0; n < UDI_X_SERIAL_DATA_MAX && rd->r_len > 0; n++) {
			cb->data[n] = rd->ring[rd->r_head];
			rd->r_head = (rd->r_head + 1) % RING;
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
rx_store(rdata_t *rd, unsigned n)
{
	unsigned i;
	udi_ubit8_t c;

	if (get(rd, M_OVER) != 0) {
		rd->st_over++;
		rd->rx_flags |= UDI_X_SERIAL_RX_OVERRUN |
			UDI_X_SERIAL_RX_ERR_IMPRECISE;
	}
	for (i = 0; i < n; i++) {
		c = rd->mem[M_RX + i];
		if ((rd->flow & UDI_X_SERIAL_FLOW_XON_OUT) &&
		    (c == rd->xon || c == rd->xoff)) {
			rd->held = c == rd->xoff;
			continue;
		}
		rd->ring[(rd->r_head + rd->r_len) % RING] = c;
		rd->r_len++;
		rd->st_rx++;
	}
}

/* ---- the engine ---------------------------------------------------------- */

static void trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		       udi_ubit16_t result);

static void
run(rdata_t *rd, udi_index_t label)
{
	rd->label = label;
	udi_pio_trans(trans_done, rd->io_gcb, rd->pio, label, NULL, rd->mem);
}

/* program the line as rd has it */
static void
run_line(rdata_t *rd, unsigned clear)
{
	int rx = rd->tx_first, tx = !rd->combined && !rx;	/* their interrupts */

	/* 12 bits last 12 * div / clk seconds, 82 at most */
	rd->char_us = CHAR_BITS * rd->div / (rd->clk / 1000 + 1) * 1000 + 1000;
	/* without a handler the line has to stay low */
	put(rd, M_CTRL, CTRL_TX | CTRL_RX |
	    (rd->attached > rx ? CTRL_RXINT : 0) |
	    (rd->attached > tx ? CTRL_TXINT : 0));
	put(rd, M_DIV, rd->div);
	put(rd, M_CLEAR, clear);
	run(rd, L_LINE);
}

static void
run_service(rdata_t *rd)
{
	unsigned n, room;

	rd->due = FALSE;
	rd->clearing = rd->clear;
	rd->clear = 0;
	rd->f_run = rd->f_n;
	n = tx_batch(rd);
	room = rd->child == C_BOUND ? RING - rd->r_len : 0;
	put(rd, M_CLEAR, (rd->clearing & UDI_X_SERIAL_FLUSH_RX) != 0);
	put(rd, M_RXROOM, room > RXMAX ? RXMAX : room);
	put(rd, M_TXN, n);
	put(rd, M_GONE, 0);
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
cur_done(rdata_t *rd, udi_status_t st)
{
	udi_x_serial_ctrl_cb_t *cb = rd->cur;

	rd->cur = NULL;
	rd->k = K_NONE;
	if (cb != NULL)
		ctrl_ack(cb, st);
}

/* answer everything that the client waits for */
static void
abort_all(rdata_t *rd, udi_status_t st)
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
tick_stop(rdata_t *rd)
{
	if (rd->ticking) {
		rd->ticking = FALSE;
		udi_timer_cancel(rd->tick_gcb);
	}
}

static void
gone(rdata_t *rd)
{
	udi_debug_printf("cmsdk_uart: the UART has gone away\n");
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
flush_done(rdata_t *rd)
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
idle_check(rdata_t *rd)
{
	udi_time_t t;

	if (get(rd, M_TXDONE) != 0 || (get(rd, M_STATE) & STATE_TXFULL)) {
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
service_done(rdata_t *rd)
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
	rdata_t *rd = gcb->context;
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
kick(rdata_t *rd)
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
	 * is still to come.  So a busy UART is not asked again and again.
	 */
	if (rd->due || (!rd->tx_wait && (flow_char_open(rd) ||
					 (rd->t_n > 0 && tx_open(rd)))))
		run_service(rd);
}

static void
tick(void *context, udi_ubit32_t nmissed)
{
	rdata_t *rd = context;

	rd->ticks += 1 + nmissed;
	rd->due = TRUE;
	rd->tx_wait = FALSE;
	kick(rd);
}

/* ---- control ------------------------------------------------------------- */

/*
 * The divisor for a rate, or FALSE. As it is 16 or more, the rate is never
 * more than 1/32 off.
 */
static udi_boolean_t
baud_find(udi_ubit32_t clk, udi_ubit32_t baud, udi_ubit32_t *div,
	  udi_ubit32_t *rate)
{
	udi_ubit32_t d;

	if (baud == 0 || baud > clk / DIV_MIN)
		return FALSE;
	d = clk / baud;
	if (clk % baud >= baud - clk % baud)
		d++;
	if (d > DIV_MAX)
		return FALSE;
	*div = d;
	*rate = clk / d;
	return TRUE;
}

/* take SET_LINE's values over, all or none */
static udi_status_t
line_set(rdata_t *rd, udi_x_serial_ctrl_cb_t *cb)
{
	unsigned high = cb->xoff_limit != 0 ? cb->xoff_limit : RING * 3 / 4;
	unsigned low = cb->xon_limit != 0 ? cb->xon_limit : RING / 4;
	udi_ubit32_t div, rate;

	if (cb->data_bits == 9 ||
	    (cb->flow & ~(unsigned)UDI_X_SERIAL_FLOW_XON_XOFF))
		return UDI_STAT_NOT_SUPPORTED;
	if (cb->data_bits != 8 || cb->parity != UDI_X_SERIAL_PARITY_NONE ||
	    cb->stop_bits != UDI_X_SERIAL_STOP_1 || high > RING ||
	    (cb->xoff_limit != 0 && cb->xon_limit != 0 && low >= high) ||
	    !baud_find(rd->clk, cb->baud, &div, &rate))
		return UDI_STAT_INVALID_STATE;
	if (low >= high)		/* one of them is the default */
		low = high / 2;
	rd->div = div;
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
waited(rdata_t *rd, udi_ubit32_t ms)
{
	return rd->ticks - rd->k_ticks > ms / TICK_MS + (ms % TICK_MS != 0);
}

/* move the current request along, or start the next one.  No trans runs. */
static void
ctrl_step(rdata_t *rd)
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
			/* let the last bytes go out at the old rate */
			if (!rd->tx_idle && !waited(rd, LINE_WAIT +
						    2 * rd->char_us / 1000))
				return;
			rd->k = K_LAST;
			run_line(rd, rd->child == C_BINDING);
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
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)flags;
	udi_intr_event_rdy(cb);
	rd->due = TRUE;
	rd->tx_wait = FALSE;
	kick(rd);
}

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- udi_x_serial provider ops ------------------------------------------- */

/* (udi_channel_op_abort is not acted on: the operation runs its course) */
static void
ser_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
rx_cbs_free(rdata_t *rd)
{
	while (rd->n_rx_free > 0)
		udi_cb_free(UDI_GCB(rd->rx_free[--rd->n_rx_free]));
	rd->n_rx = 0;
}

/* the line is set up, or the UART went away meanwhile */
static void
child_bind_done(rdata_t *rd)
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
	rd->due = TRUE;
	cb->meta_version = UDI_X_SERIAL_VERSION;
	cb->max_req = TXQ;
	cb->n_ind = N_RX;
	cb->instance_flags = 0;
	cb->kind = UDI_X_SERIAL_KIND_UART;
	cb->type = UDI_X_SERIAL_TYPE_OTHER;
	cb->caps = UDI_X_SERIAL_CAP_XON_XOFF;
	cb->fifo_size = 1;
	cb->max_xfer = UDI_X_SERIAL_DATA_MAX;
	cb->max_baud = rd->clk / DIV_MIN;
	cb->min_baud = rd->clk / DIV_MAX + 1;
	udi_x_serial_bind_ack(cb, UDI_OK);
}

static void
rx_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	udi_ubit32_t rate;
	udi_time_t t;

	if (new_cb != NULL) {
		new_cb->context = gcb->context;
		rd->rx_free[rd->n_rx_free++] =
			UDI_MCB(new_cb, udi_x_serial_data_cb_t);
		rd->n_rx++;
	}
	if (rd->n_rx < N_RX) {
		udi_cb_alloc(rx_got, gcb, CB_RX, rd->child_chan);
		return;
	}
	/* the initial line, once the transmitter is idle: the last client may
	   just have gone */
	(void)baud_find(rd->clk, first_baud(rd->clk), &rd->div, &rate);
	rd->flow = 0;
	rd->xon = rd->xoff = 0;
	rd->throttled = rd->held = FALSE;
	rd->r_head = rd->r_len = 0;
	rd->rx_flags = 0;
	rd->st_rx = rd->st_tx = rd->st_over = 0;
	rd->tx_empty = rd->tx_idle = rd->tx_wait = FALSE;
	rd->k = K_SETTLE;
	rd->k_ticks = rd->ticks;
	rd->due = TRUE;
	rd->ticking = TRUE;
	t.seconds = 0;
	t.nanoseconds = TICK_MS * 1000000UL;
	udi_timer_start_repeating(tick, rd->tick_gcb, t);
	kick(rd);
}

static void
ser_bind_req(udi_x_serial_bind_cb_t *cb)
{
	chan_t *ch = UDI_GCB(cb)->context;
	rdata_t *rd = ch->rdata;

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
	rx_got(UDI_GCB(cb), NULL);
}

/*
 * The client leaves and no trans runs.  Answer its requests and stop the
 * receiver.  The transmitter stays on for the last bytes, which the client
 * was told are sent.  The unbind ends once every rx cb is back.
 */
static void
child_close(rdata_t *rd)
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
ser_unbind_req(udi_x_serial_bind_cb_t *cb)
{
	rdata_t *rd = CHAN_RD(cb);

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
flush_req(rdata_t *rd, udi_x_serial_ctrl_cb_t *cb)
{
	rd->clear |= (udi_ubit8_t)cb->arg;
	if (cb->arg & UDI_X_SERIAL_FLUSH_TX) {
		/* What the UART has, one byte and the one on the wire, still
		   goes out.  It was acknowledged.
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
ser_ctrl_req(udi_x_serial_ctrl_cb_t *cb)
{
	rdata_t *rd = CHAN_RD(cb);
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
ser_tx_req(udi_x_serial_data_cb_t *cb)
{
	rdata_t *rd = CHAN_RD(cb);
	udi_status_t st = UDI_OK;

	if (rd->child != C_BOUND || cb->count > UDI_X_SERIAL_DATA_MAX)
		st = UDI_STAT_INVALID_STATE;
	else if (rd->gone)
		st = UDI_STAT_NOT_RESPONDING;
	else if (rd->t_n == TXQ)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK || cb->count == 0) {
		cb->count = 0;
		udi_x_serial_tx_ack(cb, st);
		return;
	}
	rd->txq[(rd->t_head + rd->t_n) % TXQ] = cb;
	rd->t_n++;
	kick(rd);
}

static void
ser_rx_res(udi_x_serial_data_cb_t *cb)
{
	rdata_t *rd = CHAN_RD(cb);
	udi_boolean_t full = rd->r_len == RING;

	rd->rx_free[rd->n_rx_free++] = cb;
	rx_deliver(rd);
	if (full && rd->r_len < RING)
		rd->due = TRUE;		/* the UART may hold a byte */
	kick(rd);
}

static void
ser_info_req(udi_x_serial_info_cb_t *cb)
{
	rdata_t *rd = CHAN_RD(cb);

	cb->rx_bytes = rd->st_rx;
	cb->tx_bytes = rd->st_tx;
	/* the ring never overflows, and the UART reports no other errors */
	cb->overruns = rd->st_over;
	cb->sw_overruns = 0;
	cb->parity_errs = cb->framing_errs = cb->breaks = 0;
	cb->cts = cb->dsr = cb->rng = cb->dcd = 0;
	udi_x_serial_info_ack(cb, rd->child != C_BOUND ? UDI_STAT_INVALID_STATE :
			      rd->gone ? UDI_STAT_NOT_RESPONDING : UDI_OK);
}

/* ---- parent bind --------------------------------------------------------- */

/* give back everything but the bus bind cb */
static void
release(rdata_t *rd)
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
bind_end(rdata_t *rd, udi_status_t st)
{
	udi_cb_t *event = rd->bind_event;

	if (st != UDI_OK)
		release(rd);
	rd->bind_event = NULL;
	udi_channel_event_complete(UDI_MCB(event, udi_channel_event_cb_t), st);
}

/* ---- the interrupts, one after the other ---- */

static void line_next(rdata_t *rd);

static void
bind_event_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->step < N_EVENT) {
		udi_cb_alloc(bind_event_got, gcb, CB_INTR_EVENT,
			     rd->intr_chan[rd->attached]);
		return;
	}
	rd->attached++;
	line_next(rd);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_debug_printf("cmsdk_uart: no interrupt %d (status %u), polling every %u ms\n",
				 rd->attached, (unsigned)st, TICK_MS);
		udi_channel_close(rd->intr_chan[rd->attached]);
		rd->intr_chan[rd->attached] = UDI_NULL_CHANNEL;
		if (rd->isr != UDI_NULL_PIO_HANDLE)
			udi_pio_unmap(rd->isr);
		rd->isr = UDI_NULL_PIO_HANDLE;
		rd->lines = rd->attached;	/* do without the rest */
		line_next(rd);
		return;
	}
	rd->isr = UDI_NULL_PIO_HANDLE;	/* the bridge unmaps it at detach */
	rd->step = 0;
	udi_cb_alloc(bind_event_got, rd->bind_event, CB_INTR_EVENT,
		     rd->intr_chan[rd->attached]);
}

static void
bind_attach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = (udi_index_t)rd->attached;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
bind_isr_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->isr = h;
	udi_cb_alloc(bind_attach_got, gcb, CB_INTR_ATTACH,
		     UDI_GCB(rd->bus_cb)->channel);
}

static void
bind_chan_got(udi_cb_t *gcb, udi_channel_t ch)
{
	rdata_t *rd = gcb->context;
	udi_pio_trans_t *list = rd->combined ? both_list :
		(rd->attached == 0) != rd->tx_first ? rx_list : tx_list;

	rd->intr_chan[rd->attached] = ch;
	udi_pio_map(bind_isr_got, gcb, 0, 0, REGS_LEN, list, NELEM(both_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
line_next(rdata_t *rd)
{
	if (rd->attached < rd->lines) {
		udi_channel_spawn(bind_chan_got, rd->bind_event,
				  rd->bind_event->channel,
				  (udi_index_t)rd->attached, OPS_INTR, rd);
		return;
	}
	rd->running = TRUE;
	bind_end(rd, UDI_OK);
}

/* the rate until SET_LINE, 0 if the clock is good for nothing */
static udi_ubit32_t
first_baud(udi_ubit32_t clk)
{
	udi_ubit32_t div, rate;

	return baud_find(clk, 115200UL, &div, &rate) ? 115200UL :
		baud_find(clk, 9600, &div, &rate) ? 9600 : 0;
}

static void
bind_probed(rdata_t *rd)
{
	if (get(rd, M_ID) != 0) {
		udi_debug_printf("cmsdk_uart: the ID registers name another device\n");
		bind_end(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (first_baud(rd->clk) == 0) {
		udi_debug_printf("cmsdk_uart: no usable rate from a clock of %u Hz\n",
				 (unsigned)rd->clk);
		bind_end(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (rd->lines == 0)
		udi_debug_printf("cmsdk_uart: no interrupt, polling every %u ms\n",
				 TICK_MS);
	line_next(rd);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->io_gcb == NULL) {
		rd->io_gcb = new_cb;
		udi_cb_alloc(bind_gcb_got, gcb, CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	rd->tick_gcb = new_cb;
	run(rd, L_PROBE);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_cb_alloc(bind_gcb_got, gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->pio = h;
	udi_mem_alloc(bind_mem_got, gcb, M_SIZE, UDI_MEM_MOVABLE);
}

static const char *const attr_names[] = {
	"plat_reg0_size", "plat_nirq", "compatible", "plat_clock_frequency"
};

static void
bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t v = type == UDI_ATTR_UBIT32 && len == 4 ?
		UDI_ATTR32_GET(rd->attr) : 0;

	switch (rd->step++) {
	case 0:
		if (v < REGS_LEN) {
			udi_debug_printf("cmsdk_uart: only %u bytes of registers\n",
					 (unsigned)v);
			bind_end(rd, UDI_STAT_CANNOT_BIND);
			return;
		}
		break;
	case 1:
		rd->lines = v > LINES ? LINES : (int)v;
		rd->combined = v == 1;
		break;
	case 2:
		rd->tx_first = !rd->combined && type == UDI_ATTR_STRING &&
			udi_strcmp((char *)rd->attr, "arm,cmsdk-uart") == 0;
		break;
	default:
		rd->clk = v;
		udi_pio_map(bind_pio_got, gcb, 0, 0, REGS_LEN, reg_list,
			    NELEM(reg_list), UDI_PIO_LITTLE_ENDIAN |
			    UDI_PIO_STRICTORDER, 0, 0);
		return;
	}
	udi_instance_attr_get(bind_attr_got, gcb, attr_names[rd->step], 0,
			      rd->attr, sizeof (rd->attr));
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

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
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bind_event = UDI_GCB(cb);
	rd->pio = rd->isr = UDI_NULL_PIO_HANDLE;
	rd->intr_chan[0] = rd->intr_chan[1] = UDI_NULL_CHANNEL;
	rd->bus_cb = UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t);
	udi_bus_bind_req(rd->bus_cb);
}

/* ---- teardown ------------------------------------------------------------ */

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->attached--;
	udi_channel_close(rd->intr_chan[rd->attached]);
	rd->intr_chan[rd->attached] = UDI_NULL_CHANNEL;
	rd->detaching = FALSE;
	teardown_try(rd);
}

static void
detach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = rd;
	d->interrupt_idx = (udi_index_t)(rd->attached - 1);
	udi_intr_detach_req(d);
}

/*
 * UDI_DMGMT_UNBIND, once the client has gone: its unbind left the UART
 * masked.  The transmitter stays on, as it may still be sending.
 */
static void
teardown_try(rdata_t *rd)
{
	if (rd->unbind_mgmt == NULL || rd->child != C_NONE || rd->label != 0 ||
	    rd->detaching)
		return;
	if (rd->attached) {
		rd->detaching = TRUE;
		udi_cb_alloc(detach_got, rd->tick_gcb, CB_INTR_DETACH,
			     UDI_GCB(rd->bus_cb)->channel);
		return;
	}
	rd->running = FALSE;
	release(rd);
	udi_bus_unbind_req(rd->bus_cb);
	rd->bus_cb = NULL;
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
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
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->running || rd->gone) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		attrstr(&cb->attr_list[0], "identifier", "cmsdk-uart");
		attrstr(&cb->attr_list[1], "address_locator", "0");
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_SER);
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
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables --------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind,
	enumerate_req,
	devmgmt_req,
	final_cleanup_req
};

static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind,
	bus_bind_ack,
	bus_unbind_ack,
	intr_attach_ack,
	intr_detach_ack
};

static udi_intr_handler_ops_t intr_ops = {
	intr_channel_event_ind,
	intr_event_ind
};

static udi_x_serial_provider_ops_t ser_ops = {
	ser_channel_event_ind,
	ser_bind_req,
	ser_unbind_req,
	ser_ctrl_req,
	ser_tx_req,
	ser_rx_res,
	ser_info_req
};

static const udi_ubit8_t flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops,
	flags,
	0,
	2,			/* enumeration attr list length */
	sizeof (rdata_t),
	0,
	0
};

static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, flags },
	{ OPS_SER, META_SER, UDI_X_SERIAL_PROVIDER_OPS_NUM,
	  sizeof (chan_t), (udi_ops_vector_t *)&ser_ops, flags },
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, flags },
	{ 0, 0, 0, 0, NULL, NULL }
};

static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0,
	  NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,
	  NULL },
	{ CB_RX, META_SER, UDI_X_SERIAL_DATA_CB_NUM, 0, 0, NULL },
	{ 0, 0, 0, 0, 0, NULL }
};

static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0, 0 }
};

udi_init_t udi_init_info = {
	&primary_init,
	NULL,
	ops_init_list,
	cb_init_list,
	gcb_init_list,
	NULL
};
