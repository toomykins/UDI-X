/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_bcm2835_aux/aux.c -- UDI driver for the mini UART ("UART1") in
 * the auxiliary block of the BCM2835 family, a udi_x_serial provider on the
 * platform bus.  Strict ISO C90, one region.
 *
 * The registers look like a 16550's, one per 32-bit word, but the UART does
 * less: 7 or 8 data bits, one stop bit, no parity, no modem inputs, and no
 * report of framing errors or breaks.  Its baud rate comes from VideoCore's
 * core clock, which the platform names in plat_clock_frequency.
 *
 * One trans runs at a time, on io_gcb.  The interrupt's preprocessing masks
 * the UART (IER = 0) and passes the event on.  The service trans then empties
 * the receive FIFO, fills the transmit FIFO and unmasks what is wanted: the
 * receive interrupt while the ring has room, the transmit interrupt, which
 * the hardware asserts for as long as its FIFO is empty, only after there was
 * something to send.  While a client is bound a tick of AU_TICK_MS runs the
 * same service, for lost interrupts, for DRAIN, and for a platform without
 * the interrupt.
 *
 * When the ring is full the driver leaves bytes in the FIFO, so only the
 * hardware ever loses any, and says so in its overrun bit.
 *
 * The device is gone when its line status reads as all ones.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#ifndef UDI_X_SERIAL_VERSION
#define UDI_X_SERIAL_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_serial.h>

#define AU_META_BUS	1
#define AU_META_SER	2

#define AU_OPS_BUS	1
#define AU_OPS_SER	2
#define AU_OPS_INTR	3

#define AU_CB_BUS_BIND		1
#define AU_CB_INTR_ATTACH	2
#define AU_CB_INTR_EVENT	3
#define AU_CB_INTR_DETACH	4
#define AU_CB_GCB		5
#define AU_CB_RX		6

#define AU_N_EVENT	4	/* interrupt event cbs */
#define AU_N_RX		4	/* rx cbs we own */
#define AU_TXQ		32	/* tx_reqs outstanding (max_req) */
#define AU_RING		1024	/* receive buffer */
#define AU_RXMAX	64	/* bytes taken per service */
#define AU_TXMAX	32	/* bytes offered per service */
#define AU_TICK_MS	20
#define AU_LINE_WAIT	25	/* ticks that SET_LINE waits for the FIFO */
#define AU_BAUD_ERR	33	/* the rate may be off by 1/33 */

/* ---- the hardware -------------------------------------------------------- */

#define AU_FIFO		8

/* register set 1, the block's own registers */
#define R_ENABLES	0x04
#define AUX_REGS_LEN	0x08
#define ENABLE_UART	0x01	/* bits 1 and 2 belong to SPI1 and SPI2 */

/* register set 0 */
#define R_IO		0x00
#define R_IER		0x04
#define R_IIR		0x08	/* write: clear the FIFOs */
#define R_LCR		0x0C
#define R_MCR		0x10
#define R_LSR		0x14
#define R_CNTL		0x20
#define R_BAUD		0x28
#define REGS_LEN	0x2C

/*
 * The datasheet has the two enable bits the wrong way round and calls bits
 * 3:2 reserved.  Without those there are no receive interrupts.
 */
#define IER_RX		0x0D
#define IER_TX		0x02

#define IIR_NONE	0x01	/* nothing is pending */
#define IIR_FIFOS	0xC0	/* always read as ones, 0x38 as zeros */
#define IIR_ID		0x06	/* means nothing while IIR_NONE is set */
#define IIR_CLEAR_RX	0x02
#define IIR_CLEAR_TX	0x04

#define LCR_7BIT	0x00
#define LCR_8BIT	0x03	/* the datasheet says 1, which stays at 7 bits */
#define LCR_BREAK	0x40
#define LCR_NO_DLAB	0x7F

#define MCR_RTS		0x02	/* pulls the RTS pin low: asserted */

#define LSR_DATA	0x01
#define LSR_OVERRUN	0x02	/* cleared by the read */
#define LSR_ROOM	0x20
#define LSR_IDLE	0x40

#define CNTL_RX		0x01
#define CNTL_TX		0x02

/* trans memory: 32-bit words in native order, then bytes */
#define M_IER		0
#define M_LCR		4
#define M_BAUD		8
#define M_CLEAR		12	/* IIR_CLEAR_* */
#define M_TXN		16	/* bytes at M_TX */
#define M_RXROOM	20	/* bytes wanted at M_RX */
#define M_TXDONE	24	/* results from here on */
#define M_RXN		28
#define M_LSR		32	/* at the end */
#define M_LSR_ANY	36	/* every bit seen */
#define M_IIR		40
#define M_GONE		44
#define M_TX		48
#define M_RX		(M_TX + AU_TXMAX)
#define M_SIZE		(M_RX + AU_RXMAX)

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
#define L_LCR		3
#define L_PROBE		4
#define L_CLOSE		5

static udi_pio_trans_t au_list[] = {
	/*
	 * Clear the FIFOs that M_CLEAR names, take up to M_RXROOM bytes, send
	 * up to M_TXN, set IER.  A read of LSR clears the overrun bit, so
	 * R7 collects what every read saw.
	 */
	LABEL(L_SERVICE),
	LDM(R3, M_CLEAR), SKIPZ(R3), OUT(R3, R_IIR),
	IMM(R7, 0),
	IMM(R4, 0),
	LDM(R5, M_RXROOM),
	IMM(R0, M_RX),
	LABEL(10),
	IN(R1, R_LSR),
	MOV(R2, R1), INC(R2), SKIPNZ(R2), BR(19),	/* all ones */
	OR(R7, R1),
	SKIPNZ(R5), BR(11),
	ANDI(R1, LSR_DATA), SKIPNZ(R1), BR(11),
	IN(R3, R_IO),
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
	IN(R1, R_LSR),
	OR(R7, R1),
	ANDI(R1, LSR_ROOM), SKIPNZ(R1), BR(13),
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R0, B1, R3 },
	OUT(R3, R_IO),
	INC(R0), INC(R4), DEC(R5),
	BR(12),
	LABEL(13),
	STM(R4, M_TXDONE),
	IN(R1, R_LSR), STM(R1, M_LSR),
	OR(R7, R1), STM(R7, M_LSR_ANY),
	WRM(R_IER, M_IER),
	END,
	LABEL(19),
	IMM(R2, 1), STM(R2, M_GONE),
	END,

	/* program the line, with both directions stopped */
	LABEL(L_LINE),
	IMM(R3, 0), OUT(R3, R_CNTL),
	WRM(R_LCR, M_LCR),
	WRM(R_BAUD, M_BAUD),
	LDM(R3, M_CLEAR), SKIPZ(R3), OUT(R3, R_IIR),
	IMM(R3, MCR_RTS), OUT(R3, R_MCR),
	IMM(R3, CNTL_RX | CNTL_TX), OUT(R3, R_CNTL),
	WRM(R_IER, M_IER),
	END,

	/* a break begins or ends */
	LABEL(L_LCR),
	WRM(R_LCR, M_LCR),
	END,

	/*
	 * The client leaves.  The FIFO may still be sending, so neither stop
	 * the transmitter nor touch its rate.
	 */
	LABEL(L_CLOSE),
	IMM(R3, 0), OUT(R3, R_IER),
	IMM(R3, CNTL_TX), OUT(R3, R_CNTL),
	IMM(R3, IIR_CLEAR_RX), OUT(R3, R_IIR),
	WRM(R_LCR, M_LCR),
	IMM(R3, 0), OUT(R3, R_MCR),
	END,

	/*
	 * Is it there?  Firmware or a boot loader may be using it for its
	 * messages, so do no more than mask the interrupts.
	 */
	LABEL(L_PROBE),
	IN(R1, R_LCR), ANDI(R1, LCR_NO_DLAB), OUT(R1, R_LCR),
	IMM(R3, 0), OUT(R3, R_IER),
	IN(R1, R_IIR), STM(R1, M_IIR),
	IN(R1, R_LSR), STM(R1, M_LSR),
	END
};

/* interrupt preprocessing: the SPI masters share the line */
static udi_pio_trans_t isr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	END,
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_IIR),
	ANDI(R0, IIR_NONE), SKIPZ(R0), BR(9),
	IMM(R0, 0), OUT(R0, R_IER),
	END,
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	END
};

/* switch the UART on, and leave the bits of the SPI masters alone */
static udi_pio_trans_t enable_list[] = {
	IN(R1, R_ENABLES),
	IMM(R2, ENABLE_UART),
	OR(R1, R2),
	OUT(R1, R_ENABLES),
	END
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state --------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} au_chan_t;

enum { C_NONE, C_BINDING, C_BOUND, C_UNBINDING };

/* the control request in cur; K_LAST: it is over when the trans is */
enum { K_NONE, K_SETTLE, K_LAST, K_DRAIN, K_BREAK_DRAIN, K_BREAK, K_BREAK_OFF };

typedef struct {
	udi_init_context_t init_context;

	/* parent */
	udi_cb_t	*bind_event;
	udi_bus_bind_cb_t *bus_cb;
	udi_pio_handle_t pio, isr, enable;
	udi_ubit8_t	*mem;
	udi_cb_t	*io_gcb, *tick_gcb, *brk_gcb;
	udi_channel_t	intr_chan;
	udi_boolean_t	attached, detaching;
	int		step;
	udi_ubit32_t	clk, nreg;
	udi_ubit8_t	attr[64];
	udi_boolean_t	running;
	udi_mgmt_cb_t	*unbind_mgmt;
	udi_enumerate_cb_t *enum_new;

	/* the engine */
	int		label;		/* the trans that runs, 0 if none */
	udi_boolean_t	due;		/* a service is wanted */
	udi_boolean_t	gone;
	udi_ubit8_t	clear, clearing; /* FIFOs to clear, and being cleared */
	udi_boolean_t	ticking;
	udi_ubit32_t	ticks;

	/* the line */
	udi_ubit32_t	lcr, baud_reg;
	udi_ubit8_t	mask;		/* of the data bits */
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
	udi_ubit8_t	ring[AU_RING];
	unsigned	r_head, r_len;
	udi_ubit16_t	rx_flags;	/* for the next rx_ind */
	udi_boolean_t	pend_gone;
	udi_x_serial_data_cb_t *rx_free[AU_N_RX];
	int		n_rx, n_rx_free;

	/* transmit */
	udi_x_serial_data_cb_t *txq[AU_TXQ];
	int		t_head, t_n;
	unsigned	t_off;		/* bytes sent of the first one */
	int		t_flush;	/* the first so many are to be aborted */
	udi_ubit8_t	flow_char;	/* XON or XOFF to send, 0 if none */
	udi_boolean_t	batch_flow;	/* the batch begins with it */
	udi_boolean_t	tx_wait;	/* for the interrupt after a batch */
	udi_boolean_t	tx_idle;	/* the last byte has left the wire */

	/* control */
	udi_x_serial_ctrl_cb_t *ctrlq[UDI_X_SERIAL_CTRL_MAX];
	int		c_head, c_n;
	udi_x_serial_ctrl_cb_t *cur;
	int		k;
	udi_ubit32_t	k_ticks;	/* when it began to wait */
	udi_boolean_t	brk_timing;
	udi_x_serial_ctrl_cb_t *flushq[UDI_X_SERIAL_CTRL_MAX];
	int		f_n, f_run;	/* f_run: the service will do them */

	/* since the client's bind */
	udi_ubit32_t	st_rx, st_tx, st_overrun;
} au_rdata_t;

#define CHAN_RD(cb)	((au_rdata_t *)((au_chan_t *)UDI_GCB(cb)->context)->rdata)

static void kick(au_rdata_t *rd);
static void ctrl_step(au_rdata_t *rd);
static void bind_probed(au_rdata_t *rd);
static void child_bind_done(au_rdata_t *rd);
static void child_close(au_rdata_t *rd);
static void teardown_try(au_rdata_t *rd);

static udi_ubit32_t
get(au_rdata_t *rd, unsigned off)
{
	return *(udi_ubit32_t *)(void *)(rd->mem + off);
}

static void
put(au_rdata_t *rd, unsigned off, udi_ubit32_t v)
{
	*(udi_ubit32_t *)(void *)(rd->mem + off) = v;
}

/* ---- transmit ------------------------------------------------------------ */

static void
tx_ack_first(au_rdata_t *rd, udi_status_t st)
{
	udi_x_serial_data_cb_t *cb = rd->txq[rd->t_head];

	cb->count = (udi_ubit8_t)rd->t_off;
	rd->t_off = 0;
	rd->t_head = (rd->t_head + 1) % AU_TXQ;
	rd->t_n--;
	if (rd->t_flush > 0)
		rd->t_flush--;
	udi_x_serial_tx_ack(cb, st);
}

/* may the client's data go out? */
static udi_boolean_t
tx_open(au_rdata_t *rd)
{
	return rd->child == C_BOUND && !rd->held && rd->t_flush == 0 &&
		(rd->k == K_NONE || rd->k == K_DRAIN || rd->k == K_BREAK_DRAIN);
}

static udi_boolean_t
flow_char_open(au_rdata_t *rd)
{
	return rd->child == C_BOUND && rd->flow_char != 0 &&
		(rd->k == K_NONE || rd->k == K_DRAIN || rd->k == K_BREAK_DRAIN);
}

/* copy what goes out next, and say how much */
static unsigned
tx_batch(au_rdata_t *rd)
{
	udi_ubit8_t *to = rd->mem + M_TX;
	unsigned n = 0, off = rd->t_off, k;
	int i;

	rd->batch_flow = flow_char_open(rd);
	if (rd->batch_flow)
		to[n++] = rd->flow_char;
	if (!tx_open(rd))
		return n;
	for (i = 0; i < rd->t_n && n < AU_TXMAX; i++, off = 0) {
		udi_x_serial_data_cb_t *cb = rd->txq[(rd->t_head + i) % AU_TXQ];

		k = cb->count - off;
		if (k > AU_TXMAX - n)
			k = AU_TXMAX - n;
		udi_memcpy(to + n, cb->data + off, k);
		n += k;
	}
	return n;
}

/* the FIFO took the first n bytes of the batch */
static void
tx_sent(au_rdata_t *rd, unsigned n)
{
	unsigned left;

	if (rd->batch_flow && n > 0) {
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
throttle(au_rdata_t *rd)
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
rx_deliver(au_rdata_t *rd)
{
	udi_x_serial_data_cb_t *cb;
	unsigned n;

	while (rd->child == C_BOUND && rd->n_rx_free > 0 &&
	       (rd->r_len > 0 || rd->pend_gone)) {
		cb = rd->rx_free[--rd->n_rx_free];
		for (n = 0; n < UDI_X_SERIAL_DATA_MAX && rd->r_len > 0; n++) {
			cb->data[n] = rd->ring[rd->r_head];
			rd->r_head = (rd->r_head + 1) % AU_RING;
			rd->r_len--;
		}
		cb->count = (udi_ubit8_t)n;
		cb->flags = rd->rx_flags;
		rd->rx_flags = 0;
		if (n == 0) {
			rd->pend_gone = FALSE;
			cb->flags |= UDI_X_SERIAL_RX_GONE;
		}
		cb->modem = UDI_X_SERIAL_RTS;
		cb->modem_delta = 0;
		cb->reserved[0] = cb->reserved[1] = cb->reserved[2] = 0;
		cb->time.sec = cb->time.nsec = 0;	/* unknown */
		udi_x_serial_rx_ind(cb);
	}
	throttle(rd);
}

static void
rx_store(au_rdata_t *rd, unsigned n)
{
	unsigned i;
	udi_ubit8_t c;

	for (i = 0; i < n; i++) {
		c = rd->mem[M_RX + i] & rd->mask;
		if ((rd->flow & UDI_X_SERIAL_FLOW_XON_OUT) &&
		    (c == rd->xon || c == rd->xoff)) {
			rd->held = c == rd->xoff;
			continue;
		}
		rd->ring[(rd->r_head + rd->r_len) % AU_RING] = c;
		rd->r_len++;
		rd->st_rx++;
	}
}

/* ---- the engine ---------------------------------------------------------- */

static void trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		       udi_ubit16_t result);

static void
run(au_rdata_t *rd, udi_index_t label)
{
	rd->label = label;
	udi_pio_trans(trans_done, rd->io_gcb, rd->pio, label, NULL, rd->mem);
}

static udi_ubit32_t
rx_interrupt(au_rdata_t *rd)
{
	return rd->attached && rd->child == C_BOUND && rd->r_len < AU_RING ?
		IER_RX : 0;
}

/* program the line as rd has it */
static void
run_line(au_rdata_t *rd, udi_ubit32_t clear)
{
	put(rd, M_LCR, rd->lcr);
	put(rd, M_BAUD, rd->baud_reg);
	put(rd, M_CLEAR, clear);
	put(rd, M_IER, rx_interrupt(rd));
	run(rd, L_LINE);
}

static void
run_service(au_rdata_t *rd)
{
	unsigned n, room;

	rd->due = FALSE;
	rd->clearing = rd->clear;
	rd->clear = 0;
	rd->f_run = rd->f_n;
	n = tx_batch(rd);
	room = rd->child == C_BOUND ? AU_RING - rd->r_len : 0;
	put(rd, M_CLEAR, rd->clearing);
	put(rd, M_RXROOM, room > AU_RXMAX ? AU_RXMAX : room);
	put(rd, M_TXN, n);
	put(rd, M_GONE, 0);
	/* without a handler the line, which others share, has to stay low */
	put(rd, M_IER, rx_interrupt(rd) | (rd->attached && n > 0 ? IER_TX : 0));
	rd->tx_wait = n > 0;
	run(rd, L_SERVICE);
}

static void
ctrl_ack(udi_x_serial_ctrl_cb_t *cb, udi_status_t st)
{
	cb->modem = UDI_X_SERIAL_RTS;
	udi_x_serial_ctrl_ack(cb, st);
}

/* the request in cur is over */
static void
cur_done(au_rdata_t *rd, udi_status_t st)
{
	udi_x_serial_ctrl_cb_t *cb = rd->cur;

	rd->cur = NULL;
	rd->k = K_NONE;
	if (cb != NULL)
		ctrl_ack(cb, st);
}

/* answer everything that the client waits for */
static void
abort_all(au_rdata_t *rd, udi_status_t st)
{
	udi_x_serial_ctrl_cb_t *cb;

	if (rd->brk_timing) {
		rd->brk_timing = FALSE;
		udi_timer_cancel(rd->brk_gcb);
	}
	rd->lcr &= ~(udi_ubit32_t)LCR_BREAK;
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
tick_stop(au_rdata_t *rd)
{
	if (rd->ticking) {
		rd->ticking = FALSE;
		udi_timer_cancel(rd->tick_gcb);
	}
}

static void
gone(au_rdata_t *rd)
{
	udi_debug_printf("bcmaux: the UART has gone away\n");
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
flush_done(au_rdata_t *rd)
{
	udi_x_serial_ctrl_cb_t *cb;
	int i;

	if (rd->clearing & IIR_CLEAR_RX) {
		rd->r_head = rd->r_len = 0;
		rd->rx_flags = 0;
	}
	if (rd->clearing & IIR_CLEAR_TX) {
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

static void
service_done(au_rdata_t *rd)
{
	if (get(rd, M_GONE) != 0) {
		gone(rd);
		return;
	}
	rd->tx_idle = (get(rd, M_LSR) & LSR_IDLE) != 0;
	tx_sent(rd, (unsigned)get(rd, M_TXDONE));
	flush_done(rd);
	if (get(rd, M_LSR_ANY) & LSR_OVERRUN) {
		rd->st_overrun++;
		rd->rx_flags |= UDI_X_SERIAL_RX_OVERRUN |
			UDI_X_SERIAL_RX_ERR_IMPRECISE;
	}
	rx_store(rd, (unsigned)get(rd, M_RXN));
	rx_deliver(rd);
}

static void
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	au_rdata_t *rd = gcb->context;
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
kick(au_rdata_t *rd)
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
	au_rdata_t *rd = context;

	rd->ticks += 1 + nmissed;
	rd->due = TRUE;
	rd->tx_wait = FALSE;
	kick(rd);
}

/* ---- control ------------------------------------------------------------- */

/* the divisor for a rate, less one as the register has it, or FALSE */
static udi_boolean_t
baud_find(udi_ubit32_t clk, udi_ubit32_t baud, udi_ubit32_t *reg,
	  udi_ubit32_t *rate)
{
	udi_ubit32_t d, got, diff;

	if (baud == 0 || baud > clk / 8)
		return FALSE;
	d = (clk / 8 + baud / 2) / baud;
	if (d > 0x10000UL)
		return FALSE;
	got = (clk / 8 + d / 2) / d;
	diff = got > baud ? got - baud : baud - got;
	if (diff > baud / AU_BAUD_ERR)
		return FALSE;
	*reg = d - 1;
	*rate = got;
	return TRUE;
}

/* take SET_LINE's values over, all or none */
static udi_status_t
line_set(au_rdata_t *rd, udi_x_serial_ctrl_cb_t *cb)
{
	unsigned high = cb->xoff_limit != 0 ? cb->xoff_limit : AU_RING * 3 / 4;
	unsigned low = cb->xon_limit != 0 ? cb->xon_limit : AU_RING / 4;
	udi_ubit32_t reg, rate;

	if (cb->data_bits == 9 ||
	    (cb->flow & ~(unsigned)UDI_X_SERIAL_FLOW_XON_XOFF))
		return UDI_STAT_NOT_SUPPORTED;
	if (cb->data_bits < 7 || cb->data_bits > 9 ||
	    cb->parity != UDI_X_SERIAL_PARITY_NONE ||
	    cb->stop_bits != UDI_X_SERIAL_STOP_1 || high > AU_RING ||
	    (cb->xoff_limit != 0 && cb->xon_limit != 0 && low >= high) ||
	    !baud_find(rd->clk, cb->baud, &reg, &rate))
		return UDI_STAT_INVALID_STATE;
	if (low >= high)		/* one of them is the default */
		low = high / 2;
	rd->baud_reg = reg;
	cb->baud = rate;
	rd->lcr = cb->data_bits == 8 ? LCR_8BIT : LCR_7BIT;
	rd->mask = cb->data_bits == 8 ? 0xFF : 0x7F;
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

static void
brk_over(udi_cb_t *gcb)
{
	au_rdata_t *rd = gcb->context;

	rd->brk_timing = FALSE;
	rd->k = K_BREAK_OFF;
	kick(rd);
}

/* at least so long has passed since the current request began to wait */
static udi_boolean_t
waited(au_rdata_t *rd, udi_ubit32_t ms)
{
	return rd->ticks - rd->k_ticks > ms / AU_TICK_MS + (ms % AU_TICK_MS != 0);
}

/* move the current request along, or start the next one.  No trans runs. */
static void
ctrl_step(au_rdata_t *rd)
{
	udi_x_serial_ctrl_cb_t *cb;
	udi_status_t st;
	udi_time_t t;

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
			rd->tx_idle = FALSE;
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
			if (!rd->tx_idle && !waited(rd, AU_LINE_WAIT * AU_TICK_MS))
				return;
			rd->k = K_LAST;
			run_line(rd, rd->child == C_BINDING ? IIR_CLEAR_RX : 0);
			return;
		case K_DRAIN:
		case K_BREAK_DRAIN:
			if (rd->t_n > 0 || rd->flow_char != 0 || !rd->tx_idle) {
				udi_ubit32_t ms = rd->k == K_DRAIN ? cb->arg :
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
			rd->lcr |= LCR_BREAK;
			t.seconds = cb->arg / 1000;
			t.nanoseconds = (cb->arg % 1000) * 1000000UL;
			rd->brk_timing = TRUE;
			udi_timer_start(brk_over, rd->brk_gcb, t);
			put(rd, M_LCR, rd->lcr);
			run(rd, L_LCR);
			return;
		case K_BREAK_OFF:
			rd->k = K_LAST;
			rd->lcr &= ~(udi_ubit32_t)LCR_BREAK;
			put(rd, M_LCR, rd->lcr);
			run(rd, L_LCR);
			return;
		default:
			return;
		}
	}
}

/* ---- interrupts ---------------------------------------------------------- */

static void
au_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	au_rdata_t *rd = UDI_GCB(cb)->context;

	(void)flags;
	udi_intr_event_rdy(cb);		/* IER is 0 until the service */
	rd->due = TRUE;
	rd->tx_wait = FALSE;
	kick(rd);
}

static void
au_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- udi_x_serial provider ops ------------------------------------------- */

/* (udi_channel_op_abort is not acted on: the operation runs its course) */
static void
au_ser_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
rx_cbs_free(au_rdata_t *rd)
{
	while (rd->n_rx_free > 0)
		udi_cb_free(UDI_GCB(rd->rx_free[--rd->n_rx_free]));
	rd->n_rx = 0;
}

/* the line is set up, or the UART went away meanwhile */
static void
child_bind_done(au_rdata_t *rd)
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
	cb->max_req = AU_TXQ;
	cb->n_ind = AU_N_RX;
	cb->instance_flags = 0;
	cb->kind = UDI_X_SERIAL_KIND_UART;
	cb->type = UDI_X_SERIAL_TYPE_OTHER;
	cb->caps = UDI_X_SERIAL_CAP_XON_XOFF | UDI_X_SERIAL_CAP_BREAK;
	cb->fifo_size = AU_FIFO;
	cb->max_xfer = UDI_X_SERIAL_DATA_MAX;
	cb->max_baud = rd->clk / 8;
	cb->min_baud = (rd->clk / 8 + 0xFFFFUL) / 0x10000UL;
	udi_x_serial_bind_ack(cb, UDI_OK);
}

static void
au_rx_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	au_rdata_t *rd = ((au_chan_t *)gcb->context)->rdata;
	udi_ubit32_t rate;
	udi_time_t t;

	if (new_cb != NULL) {
		new_cb->context = gcb->context;
		rd->rx_free[rd->n_rx_free++] =
			UDI_MCB(new_cb, udi_x_serial_data_cb_t);
		rd->n_rx++;
	}
	if (rd->n_rx < AU_N_RX) {
		udi_cb_alloc(au_rx_got, gcb, AU_CB_RX, rd->child_chan);
		return;
	}
	/* 9600 8N1, once the FIFO is empty: the last client may just have gone */
	(void)baud_find(rd->clk, 9600, &rd->baud_reg, &rate);
	rd->lcr = LCR_8BIT;
	rd->mask = 0xFF;
	rd->flow = 0;
	rd->xon = rd->xoff = 0;
	rd->throttled = rd->held = FALSE;
	rd->r_head = rd->r_len = 0;
	rd->rx_flags = 0;
	rd->st_rx = rd->st_tx = rd->st_overrun = 0;
	rd->tx_idle = rd->tx_wait = FALSE;
	rd->k = K_SETTLE;
	rd->k_ticks = rd->ticks;
	rd->due = TRUE;
	rd->ticking = TRUE;
	t.seconds = 0;
	t.nanoseconds = AU_TICK_MS * 1000000UL;
	udi_timer_start_repeating(tick, rd->tick_gcb, t);
	kick(rd);
}

static void
au_ser_bind_req(udi_x_serial_bind_cb_t *cb)
{
	au_chan_t *ch = UDI_GCB(cb)->context;
	au_rdata_t *rd = ch->rdata;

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
	au_rx_got(UDI_GCB(cb), NULL);
}

/*
 * The client leaves and no trans runs.  Answer its requests and stop the
 * receiver.  The transmitter stays on for the few bytes in its FIFO, which
 * the client was told are sent.  The unbind ends once every rx cb is back.
 */
static void
child_close(au_rdata_t *rd)
{
	udi_x_serial_bind_cb_t *cb = rd->child_cb;

	if (!rd->closed) {
		rd->closed = TRUE;
		tick_stop(rd);
		abort_all(rd, UDI_STAT_TERMINATED);
		if (!rd->gone) {
			/* the line's format, not one that SET_LINE still
			   wants to change to, and no break */
			put(rd, M_LCR, get(rd, M_LCR) & ~(udi_ubit32_t)LCR_BREAK);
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
au_ser_unbind_req(udi_x_serial_bind_cb_t *cb)
{
	au_rdata_t *rd = CHAN_RD(cb);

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
flush_req(au_rdata_t *rd, udi_x_serial_ctrl_cb_t *cb)
{
	if (cb->arg & UDI_X_SERIAL_FLUSH_RX)
		rd->clear |= IIR_CLEAR_RX;
	if (cb->arg & UDI_X_SERIAL_FLUSH_TX) {
		rd->clear |= IIR_CLEAR_TX;
		/* not what the client asks for later */
		rd->t_flush = rd->t_n;
		if (rd->k == K_DRAIN || rd->k == K_BREAK_DRAIN)
			cur_done(rd, UDI_STAT_ABORTED);
	}
	rd->flushq[rd->f_n++] = cb;
	rd->due = TRUE;
	kick(rd);
}

static void
au_ser_ctrl_req(udi_x_serial_ctrl_cb_t *cb)
{
	au_rdata_t *rd = CHAN_RD(cb);
	udi_status_t st = UDI_OK;

	switch (cb->op) {
	case UDI_X_SERIAL_CTRL_SET_LINE:
	case UDI_X_SERIAL_CTRL_DRAIN:
		break;
	case UDI_X_SERIAL_CTRL_BREAK:
		if (cb->arg < 1 || cb->arg > 10000)
			st = UDI_STAT_INVALID_STATE;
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
au_ser_tx_req(udi_x_serial_data_cb_t *cb)
{
	au_rdata_t *rd = CHAN_RD(cb);
	udi_status_t st = UDI_OK;

	if (rd->child != C_BOUND || cb->count > UDI_X_SERIAL_DATA_MAX)
		st = UDI_STAT_INVALID_STATE;
	else if (rd->gone)
		st = UDI_STAT_NOT_RESPONDING;
	else if (rd->t_n == AU_TXQ)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK || cb->count == 0) {
		cb->count = 0;
		udi_x_serial_tx_ack(cb, st);
		return;
	}
	rd->txq[(rd->t_head + rd->t_n) % AU_TXQ] = cb;
	rd->t_n++;
	kick(rd);
}

static void
au_ser_rx_res(udi_x_serial_data_cb_t *cb)
{
	au_rdata_t *rd = CHAN_RD(cb);
	udi_boolean_t full = rd->r_len == AU_RING;

	rd->rx_free[rd->n_rx_free++] = cb;
	rx_deliver(rd);
	if (full && rd->r_len < AU_RING)
		rd->due = TRUE;		/* the FIFO may hold bytes */
	kick(rd);
}

static void
au_ser_info_req(udi_x_serial_info_cb_t *cb)
{
	au_rdata_t *rd = CHAN_RD(cb);

	cb->rx_bytes = rd->st_rx;
	cb->tx_bytes = rd->st_tx;
	cb->overruns = rd->st_overrun;
	/* the ring never overflows, and the UART reports nothing else */
	cb->sw_overruns = 0;
	cb->parity_errs = cb->framing_errs = cb->breaks = 0;
	cb->cts = cb->dsr = cb->rng = cb->dcd = 0;
	udi_x_serial_info_ack(cb, rd->child != C_BOUND ? UDI_STAT_INVALID_STATE :
			      rd->gone ? UDI_STAT_NOT_RESPONDING : UDI_OK);
}

/* ---- parent bind --------------------------------------------------------- */

/* give back everything but the bus bind cb */
static void
release(au_rdata_t *rd)
{
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->tick_gcb != NULL)
		udi_cb_free(rd->tick_gcb);
	if (rd->brk_gcb != NULL)
		udi_cb_free(rd->brk_gcb);
	rd->io_gcb = rd->tick_gcb = rd->brk_gcb = NULL;
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	rd->mem = NULL;
	if (rd->pio != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->pio);
	if (rd->isr != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->isr);
	if (rd->enable != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->enable);
	rd->pio = rd->isr = rd->enable = UDI_NULL_PIO_HANDLE;
}

static void
bind_end(au_rdata_t *rd, udi_status_t st)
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
	au_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->step < AU_N_EVENT) {
		udi_cb_alloc(bind_event_got, gcb, AU_CB_INTR_EVENT, rd->intr_chan);
		return;
	}
	rd->running = TRUE;
	bind_end(rd, UDI_OK);
}

static void
au_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	au_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_debug_printf("bcmaux: no interrupt (status %u), polling every %u ms\n",
				 (unsigned)st, AU_TICK_MS);
		udi_channel_close(rd->intr_chan);
		rd->intr_chan = UDI_NULL_CHANNEL;
		rd->running = TRUE;
		bind_end(rd, UDI_OK);
		return;
	}
	rd->attached = TRUE;
	rd->isr = UDI_NULL_PIO_HANDLE;	/* the bridge unmaps it at detach */
	rd->step = 0;
	udi_cb_alloc(bind_event_got, rd->bind_event, AU_CB_INTR_EVENT,
		     rd->intr_chan);
}

static void
bind_attach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	au_rdata_t *rd = gcb->context;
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
	au_rdata_t *rd = gcb->context;

	rd->intr_chan = ch;
	udi_cb_alloc(bind_attach_got, gcb, AU_CB_INTR_ATTACH,
		     UDI_GCB(rd->bus_cb)->channel);
}

static void
bind_probed(au_rdata_t *rd)
{
	udi_ubit32_t iir = get(rd, M_IIR), lsr = get(rd, M_LSR), reg, rate;

	/* every interrupt is masked, so none can be pending */
	if ((iir & (0xFF & ~IIR_ID)) != (IIR_FIFOS | IIR_NONE) || lsr == 0xFFFFFFFFUL) {
		udi_debug_printf("bcmaux: no mini UART: IIR 0x%x, LSR 0x%x\n",
				 (unsigned)iir, (unsigned)lsr);
		bind_end(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (!baud_find(rd->clk, 9600, &reg, &rate)) {
		udi_debug_printf("bcmaux: no 9600 baud from a clock of %u Hz\n",
				 (unsigned)rd->clk);
		bind_end(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_channel_spawn(bind_chan_got, rd->bind_event,
			  rd->bind_event->channel, 0, AU_OPS_INTR, rd);
}

static void
bind_enable_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		 udi_ubit16_t result)
{
	au_rdata_t *rd = gcb->context;

	(void)buf;
	(void)st;
	(void)result;
	udi_pio_unmap(rd->enable);
	rd->enable = UDI_NULL_PIO_HANDLE;
	run(rd, L_PROBE);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	au_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->io_gcb == NULL) {
		rd->io_gcb = new_cb;
	} else if (rd->tick_gcb == NULL) {
		rd->tick_gcb = new_cb;
	} else {
		rd->brk_gcb = new_cb;
		if (rd->enable == UDI_NULL_PIO_HANDLE)
			run(rd, L_PROBE);
		else
			udi_pio_trans(bind_enable_done, rd->io_gcb, rd->enable,
				      0, NULL, NULL);
		return;
	}
	udi_cb_alloc(bind_gcb_got, gcb, AU_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	au_rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_cb_alloc(bind_gcb_got, gcb, AU_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_enable_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	au_rdata_t *rd = gcb->context;

	rd->enable = h;
	udi_mem_alloc(bind_mem_got, gcb, M_SIZE, UDI_MEM_MOVABLE);
}

static void
bind_isr_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	au_rdata_t *rd = gcb->context;

	rd->isr = h;
	if (rd->nreg < 2) {		/* the platform enabled the UART */
		bind_enable_got(gcb, UDI_NULL_PIO_HANDLE);
		return;
	}
	udi_pio_map(bind_enable_got, gcb, 1, 0, AUX_REGS_LEN, enable_list,
		    NELEM(enable_list), UDI_PIO_LITTLE_ENDIAN |
		    UDI_PIO_STRICTORDER, 0, 0);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	au_rdata_t *rd = gcb->context;

	rd->pio = h;
	udi_pio_map(bind_isr_got, gcb, 0, 0, REGS_LEN, isr_list, NELEM(isr_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static const char *const attr_names[] = {
	"plat_nreg", "plat_reg0_size", "plat_clock_frequency"
};

static void
bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	au_rdata_t *rd = gcb->context;
	udi_ubit32_t v = type == UDI_ATTR_UBIT32 && len == 4 ?
		UDI_ATTR32_GET(rd->attr) : 0;

	switch (rd->step++) {
	case 0:
		rd->nreg = v;
		break;
	case 1:
		if (v < REGS_LEN) {
			udi_debug_printf("bcmaux: only %u bytes of registers\n",
					 (unsigned)v);
			bind_end(rd, UDI_STAT_CANNOT_BIND);
			return;
		}
		break;
	default:
		rd->clk = v;
		udi_pio_map(bind_pio_got, gcb, 0, 0, REGS_LEN, au_list,
			    NELEM(au_list), UDI_PIO_LITTLE_ENDIAN |
			    UDI_PIO_STRICTORDER, 0, 0);
		return;
	}
	udi_instance_attr_get(bind_attr_got, gcb, attr_names[rd->step], 0,
			      rd->attr, sizeof (rd->attr));
}

static void
au_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		udi_ubit8_t endianness, udi_status_t st)
{
	au_rdata_t *rd = UDI_GCB(cb)->context;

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
au_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	au_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bind_event = UDI_GCB(cb);
	rd->pio = rd->isr = rd->enable = UDI_NULL_PIO_HANDLE;
	rd->intr_chan = UDI_NULL_CHANNEL;
	rd->bus_cb = UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t);
	udi_bus_bind_req(rd->bus_cb);
}

/* ---- teardown ------------------------------------------------------------ */

static void
au_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	au_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	udi_channel_close(rd->intr_chan);
	rd->intr_chan = UDI_NULL_CHANNEL;
	rd->attached = rd->detaching = FALSE;
	teardown_try(rd);
}

static void
detach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	au_rdata_t *rd = gcb->context;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = rd;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

/*
 * UDI_DMGMT_UNBIND, once the client has gone: its unbind left the UART
 * masked.  AUX_ENABLES stays as it is, as the FIFO may still be sending.
 */
static void
teardown_try(au_rdata_t *rd)
{
	if (rd->unbind_mgmt == NULL || rd->child != C_NONE || rd->label != 0 ||
	    rd->detaching)
		return;
	if (rd->attached) {
		rd->detaching = TRUE;
		udi_cb_alloc(detach_got, rd->tick_gcb, AU_CB_INTR_DETACH,
			     UDI_GCB(rd->bus_cb)->channel);
		return;
	}
	rd->running = FALSE;
	release(rd);
	udi_bus_unbind_req(rd->bus_cb);
	rd->bus_cb = NULL;
}

static void
au_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	au_rdata_t *rd = UDI_GCB(cb)->context;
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
au_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	au_rdata_t *rd = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->running || rd->gone) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		attrstr(&cb->attr_list[0], "identifier", "bcm2835-aux-uart");
		attrstr(&cb->attr_list[1], "address_locator", "0");
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, AU_OPS_SER);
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
au_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
au_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	au_rdata_t *rd = UDI_GCB(cb)->context;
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
au_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables --------------------------------------------------------- */

static udi_mgmt_ops_t au_mgmt_ops = {
	au_usage_ind,
	au_enumerate_req,
	au_devmgmt_req,
	au_final_cleanup_req
};

static udi_bus_device_ops_t au_bus_ops = {
	au_bus_channel_event_ind,
	au_bus_bind_ack,
	au_bus_unbind_ack,
	au_intr_attach_ack,
	au_intr_detach_ack
};

static udi_intr_handler_ops_t au_intr_ops = {
	au_intr_channel_event_ind,
	au_intr_event_ind
};

static udi_x_serial_provider_ops_t au_ser_ops = {
	au_ser_channel_event_ind,
	au_ser_bind_req,
	au_ser_unbind_req,
	au_ser_ctrl_req,
	au_ser_tx_req,
	au_ser_rx_res,
	au_ser_info_req
};

static const udi_ubit8_t au_flags[8] = { 0 };

static udi_primary_init_t au_primary_init = {
	&au_mgmt_ops,
	au_flags,
	0,
	2,			/* enumeration attr list length */
	sizeof (au_rdata_t),
	0,
	0
};

static udi_ops_init_t au_ops_init_list[] = {
	{ AU_OPS_BUS, AU_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&au_bus_ops, au_flags },
	{ AU_OPS_SER, AU_META_SER, UDI_X_SERIAL_PROVIDER_OPS_NUM,
	  sizeof (au_chan_t), (udi_ops_vector_t *)&au_ser_ops, au_flags },
	{ AU_OPS_INTR, AU_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&au_intr_ops, au_flags },
	{ 0, 0, 0, 0, NULL, NULL }
};

static udi_cb_init_t au_cb_init_list[] = {
	{ AU_CB_BUS_BIND, AU_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ AU_CB_INTR_ATTACH, AU_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0,
	  NULL },
	{ AU_CB_INTR_EVENT, AU_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ AU_CB_INTR_DETACH, AU_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,
	  NULL },
	{ AU_CB_RX, AU_META_SER, UDI_X_SERIAL_DATA_CB_NUM, 0, 0, NULL },
	{ 0, 0, 0, 0, 0, NULL }
};

static udi_gcb_init_t au_gcb_init_list[] = {
	{ AU_CB_GCB, 0 },
	{ 0, 0 }
};

udi_init_t udi_init_info = {
	&au_primary_init,
	NULL,
	au_ops_init_list,
	au_cb_init_list,
	au_gcb_init_list,
	NULL
};
