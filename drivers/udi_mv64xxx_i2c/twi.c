/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_mv64xxx_i2c/twi.c -- UDI driver for the I2C controller (TWI) of
 * Allwinner's SoCs, a relative of the one in Marvell's MV64xxx bridges. A
 * udi_gio provider with the shared I2C operation (common/i2c/i2c_gio.h). See
 * PROVENANCE.md. One region, strict C90.
 *
 * The controller works byte by byte. After each START, address or data byte
 * it sets INT_FLAG, holds the bus and says in the status register what has
 * happened. The driver loads the next byte or command and clears the flag,
 * which lets the bus go on. The interrupt line is INT_FLAG and INT_EN. So the
 * interrupt preprocessing takes the status and clears INT_EN, and the region
 * makes the next step and sets INT_EN again.
 *
 * The A10 generation clears INT_FLAG when a 0 is written to it, the A31
 * generation when a 1 is written. A flag written with the wrong value is left
 * as it is.
 *
 * A transfer that has started is never cut short except by the timeout: a
 * slave could be left with half a command. At unbind the client gets its
 * requests back at once and the driver waits for the wire.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_PLATFORM_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_platform.h>
#include "../common/i2c/i2c_gio.h"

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

/* registers, 32 bits wide with 8 in use */
#define R_ADDR		0x00	/* as a slave, 0: none */
#define R_XADDR		0x04
#define R_DATA		0x08
#define R_CNTR		0x0C
#define  CNTR_ACK	0x04	/* acknowledge the next byte */
#define  CNTR_FLAG	0x08
#define  CNTR_STOP	0x10	/* clears itself */
#define  CNTR_START	0x20	/* clears itself */
#define  CNTR_BUS_EN	0x40
#define  CNTR_INT_EN	0x80
#define R_STAT		0x10
#define  STAT_BUS_ERROR	0x00
#define  STAT_START	0x08
#define  STAT_RESTART	0x10
#define  STAT_WR_ACK	0x18	/* address and write bit */
#define  STAT_WR_NACK	0x20
#define  STAT_TX_ACK	0x28
#define  STAT_TX_NACK	0x30
#define  STAT_LOST	0x38	/* arbitration */
#define  STAT_RD_ACK	0x40	/* address and read bit */
#define  STAT_RD_NACK	0x48
#define  STAT_RX_ACK	0x50	/* a byte was received, and acknowledged */
#define  STAT_RX_NACK	0x58
#define  STAT_IDLE	0xF8
#define R_CCR		0x14	/* M in bits 6:3, N in 2:0 */
#define R_SRST		0x18
#define R_EFR		0x1C
#define R_LCR		0x20
#define  LCR_STATE	0x30	/* SCL and SDA as they are, read only */
#define  LCR_RELEASED	0x0A	/* the driver does not control them by hand */
#define REG_SIZE	0x24

/*
 * A transfer without an interrupt for one to two of these periods is given
 * up. A byte takes 0.1 ms, and an SMBus slave may stretch the clock for 25 ms
 * in all.
 */
#define PERIOD_MS	50
#define SETTLE_MS	1
#define STOP_POLLS	50	/* one in a ms, while a slave holds the clock */

#define BUS_HZ		100000UL	/* standard mode, unless told otherwise */
#define BUS_HZ_MAX	400000UL	/* fast mode, the most the chips can do */
#define CLOCK_HZ	24000000UL	/* the oscillator, the usual APB clock */

#define XFER_MAX	1024
#define EVENT_CBS	2

/* ---- PIO ------------------------------------------------------------------- */

/* words of the trans memory */
#define M_CNTR		0	/* in and out */
#define M_DATA		1	/* in and out */
#define M_SEND		2	/* load M_DATA first */
#define M_CCR		3	/* in and out */
#define M_STAT		4
#define M_LCR		5	/* and the next two */
#define M_WORDS		8

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define SET(reg, v)	IMM(R1, v), OUT(R1, reg)
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
/* device register <- word, word <- device register, through R1 */
#define PUT(reg, w)	LOAD(R1, w), OUT(R1, reg)
#define GET(w, reg)	IN(R1, reg), ANDI(R1, 0xFF), STORE(w, R1)
/* do something every so many us, n times at most, until a bit is clear */
#define UNTIL_CLEAR(reg, bit, us, n, label) \
	IMM(R2, n), IMM(R3, 1), \
	LABEL(label), \
	IN(R1, reg), ANDI(R1, bit), SKIPNZ(R1), BR((label) + 1), \
	DELAY(us), { UDI_PIO_SUB + R2, B4, R3 }, SKIPZ(R2), BR(label), \
	LABEL((label) + 1)

#define L_RESET		1
#define L_PROBE		2
#define L_GO		3	/* the next step on the bus */
#define L_RECEIVE	4	/* take the byte that has come */
#define L_STOP		5	/* end the transfer */
#define L_OFF		6
#define L_STOPPED	7	/* has it ended? */

static udi_pio_trans_t reg_list[] = {
	LABEL(L_RESET),
	PUT(R_CNTR, M_CNTR),
	SET(R_SRST, 1),
	/* The bit clears itself when the reset is done. In QEMU the software
	 * has to do it. */
	UNTIL_CLEAR(R_SRST, 1, 1, 10, 10),
	SET(R_SRST, 0),
	PUT(R_CCR, M_CCR),
	SET(R_ADDR, 0), SET(R_XADDR, 0), SET(R_EFR, 0),
	SET(R_CNTR, CNTR_BUS_EN),
	ENDI(0),

	LABEL(L_PROBE),
	GET(M_CCR, R_CCR), GET(M_CNTR, R_CNTR), GET(M_STAT, R_STAT),
	/* see bind_step() */
	GET(M_LCR, R_LCR),
	SET(R_LCR, LCR_RELEASED), GET(M_LCR + 1, R_LCR),
	SET(R_LCR, LCR_RELEASED | LCR_STATE), GET(M_LCR + 2, R_LCR),
	ENDI(0),

	LABEL(L_GO),
	LOAD(R0, M_SEND), SKIPNZ(R0), BR(12),
	PUT(R_DATA, M_DATA),
	LABEL(12),
	PUT(R_CNTR, M_CNTR),
	ENDI(0),

	LABEL(L_RECEIVE),
	GET(M_DATA, R_DATA),
	ENDI(0),

	LABEL(L_STOP),
	PUT(R_CNTR, M_CNTR),
	/* A STOP takes a bit time, unless a slave stretches the clock. */
	UNTIL_CLEAR(R_CNTR, CNTR_STOP, 5, 20, 14),
	LABEL(L_STOPPED),
	GET(M_CNTR, R_CNTR),
	ENDI(0),

	LABEL(L_OFF),
	SET(R_CNTR, 0),
	ENDI(0)
};

/*
 * Interrupt preprocessing. It passes the status on and clears INT_EN. There
 * are two lists, which write 0 or 1 to INT_FLAG at the same time.
 */
#define INTR_LIST(flag) { \
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */ \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 }, \
	ENDI(0), \
	LABEL(1), LABEL(2), LABEL(3), \
	IN(R0, R_CNTR), IMM(R1, CNTR_FLAG | CNTR_INT_EN), \
	{ UDI_PIO_AND + R0, B4, R1 }, { UDI_PIO_XOR + R0, B4, R1 }, \
	SKIPZ(R0), BR(9),				/* not both */ \
	IN(R2, R_STAT), ANDI(R2, 0xFF), \
	IN(R0, R_CNTR), ANDI(R0, CNTR_BUS_EN | CNTR_ACK), \
	IMM(R1, flag), { UDI_PIO_OR + R0, B4, R1 }, \
	OUT(R0, R_CNTR), \
	IN(R0, R_CNTR),		/* the line is low before this returns */ \
	{ UDI_PIO_END, B2, R2 }, \
	LABEL(9), \
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 }, \
	ENDI(0) \
}
static udi_pio_trans_t intr_list_0[] = INTR_LIST(0);
static udi_pio_trans_t intr_list_1[] = INTR_LIST(CNTR_FLAG);

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

typedef struct {
	udi_ubit32_t	w[M_WORDS];
	udi_ubit8_t	bytes[XFER_MAX];	/* to send, then those received */
} mem_t;

/* the trans list that is running */
enum { IO_NONE, IO_BIND_RESET, IO_PROBE, IO_GO, IO_RECEIVE, IO_STOP, IO_LET_GO,
       IO_RESET, IO_OFF };
/* what the controller is doing */
enum { HW_IDLE, HW_RUN, HW_STOP, HW_SETTLE };
/* what the next interrupt should report */
enum { P_NOTHING, P_START, P_RESTART, P_ADDR_WR, P_TX, P_ADDR_RD, P_RX };

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	mem_t		*mem;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_boolean_t	running;

	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	udi_ubit8_t	attr_i;
	udi_ubit8_t	clear;		/* write this to clear INT_FLAG */
	udi_boolean_t	model;		/* QEMU: INT_EN does not stop the line */
	udi_ubit8_t	ccr;

	int		io, hw, phase;
	udi_boolean_t	timer_on;
	udi_boolean_t	have_event;	/* stat is waiting for step() */
	udi_ubit8_t	stat;
	udi_boolean_t	progress;	/* in this period */
	udi_boolean_t	expired;
	udi_ubit8_t	polls;		/* for the end of a STOP */

	udi_boolean_t	child_bound;
	udi_gio_xfer_cb_t *cur;
	udi_ubit8_t	addr;		/* on the bus, without the read bit */
	udi_boolean_t	counted;
	udi_ubit32_t	n_out, n_in;	/* n_in: what is known of it so far */
	udi_ubit32_t	pos;		/* bytes sent or received */
	udi_boolean_t	acked;		/* the byte on its way in */
	udi_status_t	result;
	udi_boolean_t	copying;	/* cur is in udi_buf_write() */
	udi_gio_xfer_cb_t *q[I2C_GIO_QUEUE];
	udi_ubit8_t	q_head, q_n;

	udi_gio_bind_cb_t *child_unbind;	/* waits for copying */
	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	n_intr;
} rdata_t;

static void next(rdata_t *rd);
static void teardown(rdata_t *rd);
static void bind_step(rdata_t *rd, int was, udi_status_t st);

/* ---- requests ------------------------------------------------------------------ */

/* Answer the current request, if its client still waits for it. */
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

static udi_gio_xfer_cb_t *
dequeue(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->q[rd->q_head];

	rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % I2C_GIO_QUEUE);
	rd->q_n--;
	return cb;
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	udi_gio_bind_cb_t *u = rd->child_unbind;

	rd->copying = FALSE;
	rd->cur->data_buf = buf;
	answer(rd, u == NULL ? UDI_OK : UDI_STAT_TERMINATED);
	if (u != NULL) {
		rd->child_unbind = NULL;
		udi_gio_unbind_ack(u);
	}
	next(rd);
}

/* ---- the engine ------------------------------------------------------------------ */

static void io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		    udi_ubit16_t result);

static void
io(rdata_t *rd, int what, udi_index_t label)
{
	udi_assert(rd->io == IO_NONE);
	rd->io = what;
	udi_pio_trans(io_done, rd->io_gcb, rd->regs, label, NULL, rd->mem);
}

static void expired(udi_cb_t *gcb);

static void
start_timer(rdata_t *rd, udi_ubit32_t ms)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = ms * 1000000UL;
	rd->timer_on = TRUE;
	udi_timer_start(expired, rd->timer_gcb, t);
}

static void
stop_timer(rdata_t *rd)
{
	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = FALSE;
}

/* Let the bus go on, with bits for the control register, and expect an
 * interrupt at the end of this phase. */
static void
go(rdata_t *rd, int phase, udi_ubit32_t bits)
{
	rd->phase = phase;
	rd->mem->w[M_SEND] = 0;
	rd->mem->w[M_CNTR] = CNTR_INT_EN | CNTR_BUS_EN | bits | rd->clear;
	io(rd, IO_GO, L_GO);
}

/* The same with a byte to send. */
static void
send(rdata_t *rd, int phase, udi_ubit32_t byte)
{
	rd->phase = phase;
	rd->mem->w[M_SEND] = 1;
	rd->mem->w[M_DATA] = byte;
	rd->mem->w[M_CNTR] = CNTR_INT_EN | CNTR_BUS_EN | rd->clear;
	io(rd, IO_GO, L_GO);
}

/* The last thing on the bus: STOP, or nothing if another master has it. */
static void
finish(rdata_t *rd, udi_status_t st)
{
	stop_timer(rd);
	rd->phase = P_NOTHING;
	rd->result = st;
	rd->mem->w[M_SEND] = 0;
	rd->mem->w[M_CNTR] = CNTR_BUS_EN | rd->clear;
	if (st == UDI_STAT_ABORTED) {
		io(rd, IO_LET_GO, L_GO);
		return;
	}
	rd->mem->w[M_CNTR] |= CNTR_STOP;
	rd->polls = 0;
	io(rd, IO_STOP, L_STOP);
}

static void
reset_chip(rdata_t *rd, int what)
{
	/* Everything off. A pending flag goes too: see bind_step(). */
	rd->mem->w[M_CNTR] = rd->clear;
	rd->mem->w[M_CCR] = rd->ccr;
	io(rd, what, L_RESET);
}

static void
reset(rdata_t *rd, udi_status_t st)
{
	stop_timer(rd);
	rd->phase = P_NOTHING;
	rd->result = st;
	reset_chip(rd, IO_RESET);
}

static void
time_out(rdata_t *rd)
{
	udi_debug_printf("udi_mv64xxx_i2c: transfer with %02x timed out in phase %d\n",
			 (unsigned)(rd->addr >> 1), rd->phase);
	reset(rd, UDI_STAT_TIMEOUT);
}

/* Start the next request if the controller and the driver are free. */
static void
next(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb;
	udi_gio_rw_params_t *params;

	if (rd->unbind != NULL) {
		teardown(rd);
		return;
	}
	if (!rd->running || rd->io != IO_NONE || rd->hw != HW_IDLE ||
	    rd->copying || rd->cur != NULL || rd->q_n == 0)
		return;
	rd->cur = cb = dequeue(rd);
	params = cb->tr_params;
	rd->addr = (udi_ubit8_t)((params->offset_lo & I2C_GIO_ADDR) << 1);
	rd->counted = (params->offset_lo & I2C_GIO_COUNTED) != 0;
	rd->n_out = params->offset_hi;
	rd->n_in = cb->data_buf == NULL ? 0 :
		   (udi_ubit32_t)cb->data_buf->buf_size - rd->n_out;
	if (rd->n_out != 0)
		udi_buf_read(cb->data_buf, 0, rd->n_out, rd->mem->bytes);
	rd->pos = 0;
	rd->result = UDI_OK;
	rd->have_event = rd->progress = rd->expired = FALSE;
	rd->hw = HW_RUN;
	start_timer(rd, PERIOD_MS);
	go(rd, P_START, CNTR_START);
}

/* The controller is ready for the next transfer. */
static void
transfer_over(rdata_t *rd)
{
	rd->hw = HW_IDLE;
	if (rd->cur == NULL || rd->result != UDI_OK || rd->n_in == 0) {
		answer(rd, rd->result);
		next(rd);
		return;
	}
	rd->copying = TRUE;
	/* A counted read shortens the buffer. This may call back before it
	 * returns: nothing after it. */
	udi_buf_write(copied, UDI_GCB(rd->cur), rd->mem->bytes, rd->n_in,
		      rd->cur->data_buf, rd->n_out,
		      rd->cur->data_buf->buf_size - rd->n_out, rd->path);
}

/* Take the next byte in, and acknowledge it if more are to come: the slave
 * lets go of the bus only after a byte without acknowledge. */
static void
receive(rdata_t *rd)
{
	rd->acked = rd->n_in - rd->pos > 1;
	go(rd, P_RX, rd->acked ? CNTR_ACK : 0);
}

static void
received(rdata_t *rd)
{
	udi_ubit32_t byte = rd->mem->w[M_DATA];

	rd->mem->bytes[rd->pos++] = (udi_ubit8_t)byte;
	if (rd->counted && rd->pos == 1) {
		rd->n_in = 1 + byte;
		if (byte == 0 || byte > I2C_GIO_BLOCK_MAX) {
			/* The count is acknowledged, so one more has to come. */
			rd->result = UDI_STAT_DATA_ERROR;
			rd->n_in = 2;
		}
	}
	if (rd->pos == rd->n_in)
		finish(rd, rd->result);
	else
		receive(rd);
}

/* One phase has ended. */
static void
step(rdata_t *rd)
{
	int phase = rd->phase;
	udi_ubit8_t stat = rd->stat;

	if (rd->expired)		/* just in time, but the timer is off */
		start_timer(rd, PERIOD_MS);
	rd->have_event = rd->expired = FALSE;
	rd->progress = TRUE;
	if (stat == STAT_LOST) {
		finish(rd, UDI_STAT_ABORTED);
	} else if ((phase == P_START && (stat == STAT_START || stat == STAT_RESTART)) ||
		   (phase == P_RESTART && stat == STAT_RESTART)) {
		if (phase == P_RESTART || (rd->n_out == 0 && rd->n_in != 0)) {
			rd->pos = 0;
			send(rd, P_ADDR_RD, rd->addr | 1UL);
		} else
			send(rd, P_ADDR_WR, rd->addr);
	} else if ((phase == P_ADDR_WR && stat == STAT_WR_ACK) ||
		   (phase == P_TX && stat == STAT_TX_ACK)) {
		if (rd->pos < rd->n_out) {
			rd->pos++;
			send(rd, P_TX, rd->mem->bytes[rd->pos - 1]);
		} else if (rd->n_in != 0)
			go(rd, P_RESTART, CNTR_START);
		else
			finish(rd, UDI_OK);
	} else if (phase == P_ADDR_RD && stat == STAT_RD_ACK) {
		receive(rd);
	} else if (phase == P_RX && stat == (rd->acked ? STAT_RX_ACK : STAT_RX_NACK)) {
		io(rd, IO_RECEIVE, L_RECEIVE);
	} else if ((phase == P_ADDR_WR && stat == STAT_WR_NACK) ||
		   (phase == P_TX && stat == STAT_TX_NACK) ||
		   /* QEMU says "write" here for either */
		   (phase == P_ADDR_RD && (stat == STAT_RD_NACK || stat == STAT_WR_NACK))) {
		finish(rd, UDI_STAT_NOT_RESPONDING);
	} else {
		udi_debug_printf("udi_mv64xxx_i2c: status %02x in phase %d with %02x\n",
				 (unsigned)stat, phase, (unsigned)(rd->addr >> 1));
		reset(rd, UDI_STAT_HW_PROBLEM);
	}
}

static void
expired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	if (rd->hw == HW_SETTLE) {
		transfer_over(rd);
		return;
	}
	if (rd->hw == HW_STOP) {
		io(rd, IO_STOP, L_STOPPED);
		return;
	}
	if (rd->progress) {
		rd->progress = FALSE;
		start_timer(rd, PERIOD_MS);
		return;
	}
	rd->expired = TRUE;
	if (rd->io == IO_NONE)
		time_out(rd);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	int was = rd->io;

	(void)buf;
	(void)result;
	rd->io = IO_NONE;
	if (st != UDI_OK && (was == IO_GO || was == IO_RECEIVE || was == IO_STOP)) {
		reset(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	switch (was) {
	case IO_GO:
		if (rd->have_event)		/* it was that quick */
			step(rd);
		else if (rd->expired)
			time_out(rd);
		return;
	case IO_RECEIVE:
		received(rd);
		return;
	case IO_STOP:
		if (rd->mem->w[M_CNTR] & CNTR_STOP) {
			/* A slave may still work on the last byte. */
			if (rd->polls < STOP_POLLS) {
				rd->polls++;
				rd->hw = HW_STOP;
				start_timer(rd, 1);
				return;
			}
			udi_debug_printf("udi_mv64xxx_i2c: STOP does not end\n");
			reset(rd, rd->result == UDI_OK ? UDI_STAT_TIMEOUT : rd->result);
			return;
		}
		transfer_over(rd);
		return;
	case IO_LET_GO:
		transfer_over(rd);
		return;
	case IO_RESET:
		/* An interrupt may still be on the way. It must not count for
		 * the next transfer. */
		rd->hw = HW_SETTLE;
		start_timer(rd, SETTLE_MS);
		return;
	case IO_OFF:
		udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
		return;
	default:
		bind_step(rd, was, st);
		return;
	}
}

/* ---- interrupts ---------------------------------------------------------------------- */

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit8_t stat = (udi_ubit8_t)cb->intr_result;

	(void)flags;
	udi_intr_event_rdy(cb);
	rd->n_intr++;
	if (rd->hw != HW_RUN || rd->phase == P_NOTHING)		/* too late */
		return;
	rd->stat = stat;
	rd->have_event = TRUE;
	if (rd->io == IO_NONE)
		step(rd);
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_mv64xxx_i2c: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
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
	rd->regs = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	rd->intr_channel = UDI_NULL_CHANNEL;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

/*
 * The best divider for a bus clock, as M and N. The bus runs at
 * hz / (10 * (M + 1) * 2^N), here at most at bus_hz.
 */
static udi_ubit8_t
divider(udi_ubit32_t hz, udi_ubit32_t bus_hz)
{
	udi_ubit32_t want = hz / (bus_hz * 10) + (hz % (bus_hz * 10) != 0);
	udi_ubit32_t best = 0, d;
	udi_ubit8_t n, m, ccr = 0x7F;

	for (n = 0; n < 8; n++)
		for (m = 0; m < 16; m++) {
			d = (udi_ubit32_t)(m + 1) << n;
			if (d >= want && (best == 0 || d < best)) {
				best = d;
				ccr = (udi_ubit8_t)(m << 3 | n);
			}
		}
	return ccr;
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->regs = h;
	reset_chip(rd, IO_BIND_RESET);
}

static void
got_clock(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t hz = CLOCK_HZ, bus_hz = BUS_HZ, value;

	(void)length;
	value = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(rd->attr) : 0;
	/*
	 * In the device tree node of an I2C controller `clock-frequency' is the
	 * speed of the bus, and the platform bus passes it on in the place of
	 * the input clock. The two differ by a factor of 10 at least.
	 */
	if (value > 1000000UL)
		hz = value;
	else if (value != 0)
		bus_hz = value < BUS_HZ_MAX ? value : BUS_HZ_MAX;
	rd->ccr = divider(hz, bus_hz);
	udi_pio_map(regs_mapped, gcb, 0, 0, REG_SIZE, reg_list, NELEM(reg_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static const char *const compatible_names[UDI_X_PLAT_MAX_COMPATIBLE] = {
	"compatible", "compatible1", "compatible2", "compatible3", "compatible4",
	"compatible5", "compatible6", "compatible7"
};

static void
got_compatible(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	const char *name = (const char *)rd->attr;

	if (type != UDI_ATTR_STRING || length == 0)
		rd->attr[0] = 0;
	rd->attr[sizeof rd->attr - 1] = 0;
	if (udi_strcmp(name, "allwinner,sun6i-a31-i2c") == 0)
		rd->clear = CNTR_FLAG;
	else if (udi_strcmp(name, "allwinner,sun4i-a10-i2c") == 0)
		rd->clear = 0;
	else if (++rd->attr_i < UDI_X_PLAT_MAX_COMPATIBLE) {
		udi_instance_attr_get(got_compatible, gcb, compatible_names[rd->attr_i],
				      0, rd->attr, sizeof rd->attr);
		return;
	} else {
		bind_fail(rd, "unknown generation", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_instance_attr_get(got_clock, gcb, UDI_X_PLAT_A_CLOCK_FREQUENCY, 0,
			      rd->attr, sizeof rd->attr);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_instance_attr_get(got_compatible, gcb, compatible_names[0], 0, rd->attr,
			      sizeof rd->attr);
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
	udi_mem_alloc(got_mem, gcb, sizeof (mem_t), UDI_MEM_MOVABLE);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_fail(rd, "no bus", st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;
	udi_channel_event_cb_t *cb = rd->bound_cb;

	rd->path = path;
	rd->have_path = TRUE;
	udi_debug_printf("udi_mv64xxx_i2c: %s generation%s, divider %02x\n",
			 rd->clear ? "A31" : "A10", rd->model ? " in QEMU" : "",
			 (unsigned)rd->ccr);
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
	udi_buf_path_alloc(got_path, gcb);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (st != UDI_OK) {
		rd->intr_regs = cb->preprocessing_handle;	/* still ours */
		udi_cb_free(UDI_GCB(cb));
		bind_fail(rd, "no interrupt", st);
		return;
	}
	udi_cb_free(UDI_GCB(cb));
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
	rd->intr_regs = UDI_NULL_PIO_HANDLE;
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

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->intr_regs = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, rd);
}

/* A trans list of the bind has ended. */
static void
bind_step(rdata_t *rd, int was, udi_status_t st)
{
	udi_ubit32_t *w = rd->mem->w;
	udi_boolean_t one;

	if (st != UDI_OK) {
		bind_fail(rd, "access failed", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (was == IO_BIND_RESET) {
		io(rd, IO_PROBE, L_PROBE);
		return;
	}
	if (w[M_CCR] != rd->ccr || w[M_CNTR] != CNTR_BUS_EN || w[M_STAT] != STAT_IDLE) {
		/* A controller without its clock ignores what is written. */
		udi_debug_printf("udi_mv64xxx_i2c: clock %02x, control %02x, status %02x\n",
				 (unsigned)w[M_CCR], (unsigned)w[M_CNTR],
				 (unsigned)w[M_STAT]);
		bind_fail(rd, "no working controller", UDI_STAT_CANNOT_BIND);
		return;
	}
	/*
	 * QEMU's model takes its interrupt line down only when INT_FLAG is
	 * cleared, and not for a cleared INT_EN as the chips do. There, the
	 * preprocessing has to clear INT_FLAG too. In the model that has no
	 * other effect, while on a chip it would send the bus on with a wrong
	 * byte. So this must not be guessed. L_PROBE has written to the two bits
	 * that show the state of the wires: they are read only on a chip, but
	 * in the model they are memory.
	 */
	rd->model = (w[M_LCR] & LCR_STATE) == LCR_STATE &&
		    (w[M_LCR + 1] & LCR_STATE) == 0 &&
		    (w[M_LCR + 2] & LCR_STATE) == LCR_STATE;
	one = (rd->clear != 0) == rd->model;
	udi_pio_map(intr_mapped, rd->bus_gcb, 0, 0, REG_SIZE,
		    one ? intr_list_1 : intr_list_0,
		    NELEM(intr_list_0), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

/* ---- unbind ---------------------------------------------------------------------------------- */

static void
got_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	teardown(rd);
}

/* Called whenever something ends while an unbind waits. */
static void
teardown(rdata_t *rd)
{
	/* A transfer always ends: the timeout sees to that. */
	if (rd->io != IO_NONE || rd->copying || rd->hw != HW_IDLE)
		return;
	rd->running = FALSE;
	if (rd->intr_attached) {
		udi_cb_alloc(got_detach, rd->io_gcb, CB_INTR_DETACH,
			     rd->bus_gcb->channel);
		return;
	}
	if (!UDI_HANDLE_IS_NULL(rd->regs, udi_pio_handle_t)) {
		io(rd, IO_OFF, L_OFF);
		return;
	}
	udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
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
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_mv64xxx_i2c: unbound after %u interrupts\n",
			 (unsigned)rd->n_intr);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- udi_gio provider -------------------------------------------------------------------------- */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (!rd->running || rd->child_bound || rd->unbind != NULL) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	udi_gio_bind_ack(cb, XFER_MAX, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->child_bound = FALSE;
	while (rd->q_n > 0)
		udi_gio_xfer_nak(dequeue(rd), UDI_STAT_TERMINATED);
	if (rd->copying) {
		rd->child_unbind = cb;		/* copied() ends both */
		return;
	}
	answer(rd, UDI_STAT_TERMINATED);
	udi_gio_unbind_ack(cb);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_status_t st = UDI_OK;

	if (cb->op != I2C_GIO_OP_XFER)
		st = UDI_STAT_NOT_SUPPORTED;
	else if ((params->offset_lo & ~(I2C_GIO_ADDR | I2C_GIO_COUNTED)) != 0 ||
		 len > XFER_MAX || params->offset_hi > len ||
		 ((params->offset_lo & I2C_GIO_COUNTED) &&
		  len - params->offset_hi != 1 + I2C_GIO_BLOCK_MAX))
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (!rd->child_bound)
		st = UDI_STAT_TERMINATED;
	else if (rd->q_n == I2C_GIO_QUEUE)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % I2C_GIO_QUEUE] = cb;
	rd->q_n++;
	next(rd);
}

/* ---- management -------------------------------------------------------------------------------- */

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
		udi_strcpy((char *)a[0].attr_value, I2C_GIO_TYPE);
		a[0].attr_length = sizeof I2C_GIO_TYPE;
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
	teardown(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------------------- */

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
	gio_channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req,
	udi_gio_event_res_unused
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
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
