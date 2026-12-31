/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_imx_i2c/i2c.c -- UDI driver for Freescale's I2C controller in
 * i.MX chips (i.MX21 to i.MX8M) and in PowerPC chips (MPC83xx, MPC85xx, QorIQ).
 * A udi_gio provider with the shared I2C operation (common/i2c/i2c_gio.h). See
 * PROVENANCE.md. One region, strict C90.
 *
 * The controller works byte by byte. MSTA makes a START when it is set and a
 * STOP when it is cleared. A write to the data register sends a byte, the
 * address too. A read returns the byte that has come and starts the next one,
 * so the first read of a transfer returns nothing useful, and MSTA has to be
 * cleared before the last one. After each byte the controller sets IIF and
 * keeps the clock low until the data register is used again. Therefore the
 * interrupt preprocessing just clears IIF, and the region makes the next step.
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

/*
 * Registers, 8 bits in use. The PowerPC chips have them as bytes. Those of the
 * i.MX are 16 bits wide and take byte accesses too. The names are those of the
 * i.MX manuals.
 */
#define R_IADR		0x00	/* as a slave */
#define R_IFDR		0x04	/* clock divider */
#define R_I2CR		0x08
#define  CR_RSTA	0x04	/* repeated START, clears itself */
#define  CR_TXAK	0x08	/* do not acknowledge the next byte */
#define  CR_MTX		0x10	/* transmit */
#define  CR_MSTA	0x20
#define  CR_IIEN	0x40
#define  CR_IEN		0x80
#define R_I2SR		0x0C
#define  SR_RXAK	0x01	/* 1: the last byte was not acknowledged */
#define  SR_IIF		0x02
#define  SR_IAL		0x10	/* arbitration lost */
#define  SR_IBB		0x20	/* the bus is busy */
#define  SR_ICF		0x80	/* no byte is on its way */
#define R_I2DR		0x10
#define REG_SIZE	0x14

#define CR_ON		(CR_IEN | CR_IIEN | CR_MSTA)

/*
 * While a transfer runs the driver looks at it every TICK_MS. After GIVE_UP
 * such periods without an interrupt it ends the transfer. A byte takes 0.1 ms,
 * and an SMBus slave may stretch the clock for 25 ms in all.
 */
#define TICK_MS		5
#define GIVE_UP		10
#define SETTLE_MS	1
#define BUS_POLLS	50	/* one in a ms, for a bus that has to get free */

#define BUS_HZ		100000UL	/* standard mode, unless told otherwise */
/* Fast mode. On i.MX6 and later the clock is low for too short a time at
 * 400 kHz (erratum ERR007805), which 384 kHz avoids. */
#define IMX_BUS_HZ_MAX	384000UL
#define MPC_BUS_HZ_MAX	400000UL
/* Input clocks to assume if nothing is known: the highest that is usual, as a
 * lower one only makes the bus slower. */
#define IMX_CLOCK_HZ	66500000UL
#define MPC_CLOCK_HZ	333333333UL

/*
 * The controller answers as a slave when it is not the master, and would then
 * hold the clock for ever. It must not call its own address either. 0, the
 * value after a reset, is the general call. This one is reserved.
 */
#define OWN_ADDR	0x7F

#define XFER_MAX	1024
#define EVENT_CBS	2

/* ---- PIO ------------------------------------------------------------------- */

/* words of the trans memory */
#define M_CNTR		0	/* in, and out of L_LOOK */
#define M_DATA		1	/* in and out */
#define M_COUNT		2	/* L_RECEIVE: this byte is a count */
#define M_LAST		3	/* L_STOP: take the last byte */
#define M_DIV		4	/* in and out */
#define M_STAT		5	/* out */
#define M_WORDS		6

#define B1	UDI_PIO_1BYTE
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
#define SKIPNNEG(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NNEG }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B1, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B1, (reg) }
#define SET(reg, v)	IMM(R1, v), OUT(R1, reg)
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
/* device register <- word, word <- device register, through R1 */
#define PUT(reg, w)	LOAD(R1, w), OUT(R1, reg)
#define GET(w, reg)	IN(R1, reg), ANDI(R1, 0xFF), STORE(w, R1)
/* The flags are cleared by writing 0, and the other bits are read only. QEMU's
 * MPC model takes those as well, so write them as they are. */
#define CLEAR_FLAGS	IN(R1, R_I2SR), ANDI(R1, 0xFF & ~(SR_IIF | SR_IAL)), \
			OUT(R1, R_I2SR)
/* Look at the status every 5 us, 20 times at most, until one of these bits is
 * set (NZ) or all are clear (Z). */
#define AWAIT(bits, cond, label) \
	IMM(R2, 20), IMM(R3, 1), \
	LABEL(label), \
	IN(R1, R_I2SR), ANDI(R1, bits), \
	{ UDI_PIO_CSKIP + R1, B4, (cond) == UDI_PIO_NZ ? UDI_PIO_Z : UDI_PIO_NZ }, \
	BR((label) + 1), \
	DELAY(5), { UDI_PIO_SUB + R2, B4, R3 }, SKIPZ(R2), BR(label), \
	LABEL((label) + 1)

/* No more than these seven can be entry points. */
#define L_RESET		1
#define L_LOOK		2
#define L_START		3	/* START and the address */
#define L_SEND		4
#define L_RECEIVE	5	/* take the last byte, start the next */
#define L_STOP		6	/* end the transfer */
#define L_OFF		7	/* leave the bus, and stay on or not */

/* results of L_START */
#define START_OK	0
#define START_BUSY	1	/* the bus was not free, nothing was done */
#define START_LOST	2	/* another master was faster */
#define START_NONE	3	/* no START */

static udi_pio_trans_t reg_list[] = {
	LABEL(L_RESET),
	/* In QEMU a pending interrupt goes away only while the controller is on. */
	SET(R_I2CR, CR_IEN), CLEAR_FLAGS,
	SET(R_I2CR, 0),
	PUT(R_IFDR, M_DIV),
	SET(R_IADR, OWN_ADDR << 1),
	SET(R_I2CR, CR_IEN),
	DELAY(50),
	ENDI(0),

	LABEL(L_LOOK),
	GET(M_DIV, R_IFDR), GET(M_CNTR, R_I2CR), GET(M_STAT, R_I2SR),
	ENDI(0),

	LABEL(L_START),
	GET(M_STAT, R_I2SR),
	ANDI(R1, SR_IBB), SKIPZ(R1), ENDI(START_BUSY),
	CLEAR_FLAGS,
	SET(R_I2CR, CR_IEN | CR_MSTA | CR_MTX),
	AWAIT(SR_IBB | SR_IAL, UDI_PIO_NZ, 20),
	GET(M_STAT, R_I2SR),
	ANDI(R1, SR_IAL), SKIPZ(R1), ENDI(START_LOST),
	LOAD(R1, M_STAT), ANDI(R1, SR_IBB), SKIPNZ(R1), ENDI(START_NONE),
	SET(R_I2CR, CR_ON | CR_MTX),
	PUT(R_I2DR, M_DATA),
	ENDI(START_OK),

	LABEL(L_SEND),
	LOAD(R1, M_CNTR), SKIPNZ(R1), BR(22),
	OUT(R1, R_I2CR),
	LABEL(22),
	PUT(R_I2DR, M_DATA),
	ENDI(0),

	LABEL(L_RECEIVE),
	PUT(R_I2CR, M_CNTR),
	IN(R0, R_I2DR), ANDI(R0, 0xFF),
	/*
	 * The byte after a count is on its way as soon as the count is read.
	 * If it is the last one, or the count is wrong, there are eight clocks
	 * left to say that it shall not be acknowledged.
	 */
	LOAD(R1, M_COUNT), SKIPNZ(R1), BR(24),
	IMM(R1, I2C_GIO_BLOCK_MAX), { UDI_PIO_SUB + R1, B4, R0 },
	SKIPNNEG(R1), BR(23),
	IMM(R1, 1), { UDI_PIO_SUB + R1, B4, R0 },
	SKIPNNEG(R1), BR(24),
	LABEL(23),
	SET(R_I2CR, CR_ON | CR_TXAK),
	LABEL(24),
	STORE(M_DATA, R0),
	ENDI(0),

	LABEL(L_STOP),
	SET(R_I2CR, CR_IEN),
	/* A STOP takes a bit time, unless a slave stretches the clock. */
	AWAIT(SR_IBB, UDI_PIO_Z, 25),
	LOAD(R0, M_LAST), SKIPNZ(R0), BR(27),
	GET(M_DATA, R_I2DR),
	LABEL(27),
	GET(M_STAT, R_I2SR),
	ENDI(0),

	LABEL(L_OFF),
	SET(R_I2CR, CR_IEN), CLEAR_FLAGS,
	PUT(R_I2CR, M_CNTR),
	ENDI(0)
};

/* Interrupt preprocessing. It passes the status on and clears the flags. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_I2CR), ANDI(R0, CR_IIEN), SKIPNZ(R0), BR(9),
	IN(R2, R_I2SR), ANDI(R2, 0xFF),
	IMM(R0, 0xFF), { UDI_PIO_AND + R0, B4, R2 }, ANDI(R0, SR_IIF),
	SKIPNZ(R0), BR(9),
	IMM(R0, 0xFF & ~(SR_IIF | SR_IAL)), { UDI_PIO_AND + R0, B4, R2 },
	OUT(R0, R_I2SR),
	IN(R0, R_I2SR),		/* the line is low before this returns */
	{ UDI_PIO_END, B2, R2 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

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
enum { IO_NONE, IO_BIND_RESET, IO_PROBE, IO_START, IO_SEND, IO_FIRST, IO_BYTE,
       IO_STOP, IO_LET_GO, IO_LOOK, IO_RESET, IO_OFF };
/* what the controller is doing */
enum { HW_IDLE, HW_WAIT, HW_RUN, HW_STOP, HW_SETTLE };
/* which byte the next interrupt ends */
enum { P_NOTHING, P_ADDR_WR, P_TX, P_ADDR_RD, P_RX };
/* the two families, and what is not to be touched */
enum { IS_UNKNOWN, IS_IMX, IS_MPC, IS_OTHER };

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
	udi_ubit8_t	family;
	udi_ubit8_t	div;		/* for the clock divider register */

	int		io, hw, phase;
	udi_boolean_t	timer_on;
	udi_boolean_t	have_event;	/* stat is waiting for step() */
	udi_ubit8_t	stat;
	udi_boolean_t	progress;	/* in this period */
	udi_ubit8_t	ticks;		/* periods without any */
	udi_ubit8_t	polls;		/* for a free bus */

	udi_boolean_t	child_bound;
	udi_gio_xfer_cb_t *cur;
	udi_ubit8_t	addr;		/* on the bus, without the read bit */
	udi_boolean_t	counted;
	udi_ubit32_t	n_out, n_in;	/* n_in: what is known of it so far */
	udi_ubit32_t	pos;		/* bytes sent or received */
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

/* Send a byte, after a repeated START or not, and expect an interrupt. */
static void
send(rdata_t *rd, int phase, udi_ubit32_t byte)
{
	rd->phase = phase;
	rd->mem->w[M_DATA] = byte;
	rd->mem->w[M_CNTR] = phase == P_ADDR_RD ? CR_ON | CR_MTX | CR_RSTA : 0;
	io(rd, IO_SEND, L_SEND);
}

/*
 * Take the byte that has come and start the next one, which is acknowledged
 * if more are to follow: the slave lets go of the bus only after a byte
 * without acknowledge. Right after the address there is nothing to take.
 */
static void
receive(rdata_t *rd, udi_ubit32_t left)
{
	udi_boolean_t first = rd->phase == P_ADDR_RD;

	rd->phase = P_RX;
	rd->mem->w[M_CNTR] = left == 1 ? CR_ON | CR_TXAK : CR_ON;
	rd->mem->w[M_COUNT] = rd->counted && !first && rd->pos == 0;
	io(rd, first ? IO_FIRST : IO_BYTE, L_RECEIVE);
}

/* The last thing on the bus: STOP, or nothing if another master has it. */
static void
finish(rdata_t *rd, udi_status_t st)
{
	stop_timer(rd);
	rd->mem->w[M_LAST] = rd->phase == P_RX;
	rd->result = st;
	rd->hw = HW_STOP;
	rd->polls = 0;
	if (st == UDI_STAT_ABORTED) {
		rd->phase = P_NOTHING;
		rd->mem->w[M_CNTR] = CR_IEN;
		io(rd, IO_LET_GO, L_OFF);
	} else
		io(rd, IO_STOP, L_STOP);
}

static void
reset_chip(rdata_t *rd, int what)
{
	rd->mem->w[M_DIV] = rd->div;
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
time_out(rdata_t *rd, const char *why)
{
	udi_debug_printf("udi_imx_i2c: transfer with %02x timed out: %s\n",
			 (unsigned)(rd->addr >> 1), why);
	reset(rd, UDI_STAT_TIMEOUT);
}

static void
start(rdata_t *rd)
{
	udi_boolean_t reads = rd->n_out == 0 && rd->n_in != 0;

	rd->hw = HW_RUN;
	rd->phase = reads ? P_ADDR_RD : P_ADDR_WR;
	rd->mem->w[M_DATA] = rd->addr | (reads ? 1UL : 0UL);
	io(rd, IO_START, L_START);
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
	rd->have_event = rd->progress = FALSE;
	rd->ticks = rd->polls = 0;
	start(rd);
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

/* A byte has been taken from the controller. */
static void
received(rdata_t *rd)
{
	udi_ubit32_t byte = rd->mem->w[M_DATA];

	rd->mem->bytes[rd->pos++] = (udi_ubit8_t)byte;
	if (rd->counted && rd->pos == 1) {
		rd->n_in = 1 + byte;
		if (byte == 0 || byte > I2C_GIO_BLOCK_MAX) {
			/* L_RECEIVE has started the next byte. Let it end. */
			rd->result = UDI_STAT_DATA_ERROR;
			rd->n_in = 2;
		}
	}
}

/* A byte has gone over the bus, in one direction or the other. */
static void
step(rdata_t *rd)
{
	udi_ubit8_t stat = rd->stat;
	udi_boolean_t last = rd->phase == P_RX && rd->n_in - rd->pos == 1;

	rd->have_event = FALSE;
	rd->progress = TRUE;
	if (stat & SR_IAL) {
		finish(rd, UDI_STAT_ABORTED);
	} else if (!(stat & SR_IBB) && !last) {
		/* The bus is ours until the STOP. The PowerPC chips make that
		 * by themselves after a byte that is not acknowledged. */
		udi_debug_printf("udi_imx_i2c: status %02x in phase %d with %02x\n",
				 (unsigned)stat, rd->phase, (unsigned)(rd->addr >> 1));
		reset(rd, UDI_STAT_HW_PROBLEM);
	} else if (rd->phase == P_RX) {
		if (last)
			finish(rd, rd->result);
		else
			receive(rd, rd->n_in - rd->pos - 1);
	} else if (stat & SR_RXAK) {
		finish(rd, UDI_STAT_NOT_RESPONDING);
	} else if (rd->phase == P_ADDR_RD) {
		receive(rd, rd->n_in);
	} else if (rd->pos < rd->n_out) {
		rd->pos++;
		send(rd, P_TX, rd->mem->bytes[rd->pos - 1]);
	} else if (rd->n_in != 0) {
		rd->pos = 0;
		send(rd, P_ADDR_RD, rd->addr | 1UL);
	} else
		finish(rd, UDI_OK);
}

/* L_LOOK, as there was no interrupt for a while. */
static void
looked(rdata_t *rd)
{
	udi_ubit32_t stat = rd->mem->w[M_STAT];

	/*
	 * QEMU raises no interrupt for a byte that nobody acknowledges. A chip
	 * does, and there this can only be true if that interrupt got lost: no
	 * byte is on its way, and the last one was not acknowledged.
	 */
	if (rd->phase != P_RX && (rd->mem->w[M_CNTR] & CR_MSTA) &&
	    (stat & (SR_ICF | SR_RXAK | SR_IIF | SR_IAL)) == (SR_ICF | SR_RXAK))
		finish(rd, UDI_STAT_NOT_RESPONDING);
	else if (rd->ticks >= GIVE_UP)
		time_out(rd, "no progress");
}

static void
expired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	switch (rd->hw) {
	case HW_WAIT:
		if (rd->cur == NULL)		/* its client is gone */
			transfer_over(rd);
		else
			start(rd);
		return;
	case HW_STOP:
		io(rd, IO_STOP, L_LOOK);
		return;
	case HW_SETTLE:
		transfer_over(rd);
		return;
	default:
		break;
	}
	start_timer(rd, TICK_MS);
	if (rd->progress) {
		rd->progress = FALSE;
		rd->ticks = 0;
	} else if (rd->io == IO_NONE) {
		rd->ticks++;
		io(rd, IO_LOOK, L_LOOK);
	}
}

/* L_START has ended without an address on the bus. */
static void
no_start(rdata_t *rd, udi_ubit16_t why)
{
	if (why == START_LOST)
		finish(rd, UDI_STAT_ABORTED);
	else if (why == START_BUSY && rd->polls < BUS_POLLS) {
		rd->polls++;
		rd->hw = HW_WAIT;
		start_timer(rd, 1);
	} else
		time_out(rd, why == START_BUSY ? "the bus is not free" : "no START");
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	int was = rd->io;

	(void)buf;
	rd->io = IO_NONE;
	if (st != UDI_OK && was >= IO_START && was <= IO_LOOK) {
		reset(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	switch (was) {
	case IO_START:
		if (result != START_OK) {
			no_start(rd, result);
			return;
		}
		start_timer(rd, TICK_MS);
		break;
	case IO_BYTE:
		received(rd);
		break;
	case IO_SEND:
	case IO_FIRST:
		break;
	case IO_LOOK:
		if (!rd->have_event)
			looked(rd);
		break;
	case IO_STOP:
		if (rd->phase == P_RX)
			received(rd);
		rd->phase = P_NOTHING;
		if (rd->mem->w[M_STAT] & SR_IBB) {
			/* A slave may still work on the last byte. */
			if (rd->polls < BUS_POLLS) {
				rd->polls++;
				start_timer(rd, 1);
				return;
			}
			udi_debug_printf("udi_imx_i2c: STOP does not end\n");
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
	if (rd->have_event && rd->io == IO_NONE)	/* it was that quick */
		step(rd);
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
	udi_debug_printf("udi_imx_i2c: bind failed: %s\n", why);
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

/* What the i.MX divide the clock by, for each value of IFDR. */
static const udi_ubit16_t imx_dividers[64] = {
	30, 32, 36, 42, 48, 52, 60, 72, 80, 88, 104, 128, 144, 160, 192, 240,
	288, 320, 384, 480, 576, 640, 768, 960, 1152, 1280, 1536, 1920, 2304,
	2560, 3072, 3840,
	22, 24, 26, 28, 32, 36, 40, 44, 48, 56, 64, 72, 80, 96, 112, 128, 160,
	192, 224, 256, 320, 384, 448, 512, 640, 768, 896, 1024, 1280, 1536, 1792,
	2048
};
/*
 * The PowerPC chips divide it by a factor, from bits 5, 1 and 0, times
 * 16 << bits 4:2. The filter for the wires can add to the factor. It has a
 * register of its own, DFSRR, that not all chips have, and is left alone: the
 * bus may be a little slower than it could be, but not faster.
 */
static const udi_ubit8_t mpc_factors[8] = { 18, 20, 24, 30, 10, 12, 14, 16 };

/* The value of IFDR for a bus clock of at most bus_hz, or the slowest. */
static udi_ubit8_t
divider(udi_ubit8_t family, udi_ubit32_t hz, udi_ubit32_t bus_hz)
{
	udi_ubit32_t want = hz / bus_hz + (hz % bus_hz != 0);
	udi_ubit32_t best = 0, d;
	udi_ubit8_t i, value = 0x1F;		/* the largest in both */

	for (i = 0; i < 64; i++) {
		d = family == IS_IMX ? imx_dividers[i] :
		    (udi_ubit32_t)mpc_factors[(i >> 3 & 4) | (i & 3)] << (4 + (i >> 2 & 7));
		if (d >= want && (best == 0 || d < best)) {
			best = d;
			value = i;
		}
	}
	return value;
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
	udi_boolean_t imx = rd->family == IS_IMX;
	udi_ubit32_t hz = imx ? IMX_CLOCK_HZ : MPC_CLOCK_HZ;
	udi_ubit32_t max = imx ? IMX_BUS_HZ_MAX : MPC_BUS_HZ_MAX;
	udi_ubit32_t bus_hz = BUS_HZ, value;

	(void)length;
	value = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(rd->attr) : 0;
	/*
	 * In the device tree node of an I2C controller `clock-frequency' is the
	 * speed of the bus, and the platform bus passes it on in the place of
	 * the input clock. The input clock is much faster than any bus.
	 */
	if (value > 1000000UL)
		hz = value;
	else if (value != 0)
		bus_hz = value < max ? value : max;
	rd->div = divider(rd->family, hz, bus_hz);
	/* Single bytes have no byte order, which would differ otherwise. */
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
	/* The MPC5200 and MPC5121 call themselves "fsl-i2c" as well, but have
	 * another clock divider, and the latter an interrupt switch elsewhere. */
	if (udi_strncmp(name, "fsl,mpc5", 8) == 0)
		rd->family = IS_OTHER;
	else if (rd->family == IS_UNKNOWN && udi_strcmp(name, "fsl,imx21-i2c") == 0)
		rd->family = IS_IMX;
	else if (rd->family == IS_UNKNOWN && udi_strcmp(name, "fsl-i2c") == 0)
		rd->family = IS_MPC;
	if (++rd->attr_i < UDI_X_PLAT_MAX_COMPATIBLE) {
		udi_instance_attr_get(got_compatible, gcb, compatible_names[rd->attr_i],
				      0, rd->attr, sizeof rd->attr);
		return;
	}
	if (rd->family != IS_IMX && rd->family != IS_MPC) {
		bind_fail(rd, "not one of the known chips", UDI_STAT_CANNOT_BIND);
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
	udi_debug_printf("udi_imx_i2c: %s, divider %02x\n",
			 rd->family == IS_IMX ? "i.MX" : "MPC", (unsigned)rd->div);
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

	if (st != UDI_OK) {
		bind_fail(rd, "access failed", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (was == IO_BIND_RESET) {
		io(rd, IO_PROBE, L_LOOK);
		return;
	}
	if (w[M_DIV] != rd->div || w[M_CNTR] != CR_IEN || (w[M_STAT] & SR_IIF)) {
		/* A controller without its clock ignores what is written. */
		udi_debug_printf("udi_imx_i2c: divider %02x, control %02x, status %02x\n",
				 (unsigned)w[M_DIV], (unsigned)w[M_CNTR],
				 (unsigned)w[M_STAT]);
		bind_fail(rd, "no working controller", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_pio_map(intr_mapped, rd->bus_gcb, 0, 0, REG_SIZE, intr_list,
		    NELEM(intr_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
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
		rd->mem->w[M_CNTR] = 0;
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
	udi_debug_printf("udi_imx_i2c: unbound after %u interrupts\n",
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
	else if ((params->offset_lo & I2C_GIO_ADDR) == OWN_ADDR)
		st = UDI_STAT_NOT_SUPPORTED;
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
