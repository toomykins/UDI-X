/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_aspeed_i2c/aspeed_i2c.c -- UDI driver for one bus of the I2C
 * controllers in ASPEED's management controllers. A udi_gio provider with the
 * shared I2C operation (common/i2c/i2c_gio.h). See PROVENANCE.md. One region,
 * strict C90.
 *
 * All chips have the "old" registers. There the driver gives one command for
 * each step on the bus: START with the address, a byte out, a byte in, STOP.
 * Each ends with an interrupt that says how it went.
 *
 * The AST2600 and the AST1030 can switch the whole controller to "new"
 * registers. There the driver uses packets: one command and one interrupt
 * for START, address, up to 32 bytes in the bus's buffer, and STOP. The
 * switch concerns all buses, so the driver does not touch it but works in the
 * mode that it finds.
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

/* register sets */
#define SET_BUS		0
#define SET_POOL	1	/* the bus's buffer */
#define SET_GLOBAL	2

/* registers of a bus, all 32 bits wide. The first two are the same in both
 * modes. */
#define R_FUN		0x00
#define  FUN_MASTER	0x00000001UL
#define  FUN_RELEASE	0x00020000UL	/* new: let go of a stuck bus */
#define R_TIMING	0x04
#define R_O_TIMING2	0x08		/* the chip's own timeout, 0: none */
#define R_O_INTR	0x0C
#define R_O_STAT	0x10
#define R_O_CMD		0x14
#define R_O_BYTE	0x20		/* 7:0 to send, 15:8 received */
#define R_N_BYTE	0x08		/* the same, and STATE */
#define R_N_POOL	0x0C		/* sizes in the buffer */
#define R_N_INTR	0x10
#define R_N_STAT	0x14
#define R_N_CMD		0x18
#define REG_SIZE	0x24

/* interrupt status, and enable */
#define ST_ACK		0x0001		/* the slave took address or byte */
#define ST_NAK		0x0002
#define ST_RX		0x0004
#define ST_LOST		0x0008		/* arbitration */
#define ST_STOP		0x0010
#define ST_ABNORMAL	0x0020		/* START or STOP out of place */
#define ST_SCL_LOW	0x0040		/* held for too long */
#define ST_SDA_LOW	0x4000
#define ST_WANTED	0x407F
#define ST_PACKET	0x00010000UL	/* new: a packet has ended */

/* What the interrupt preprocessing passes on: ST_ bits 0 to 6, */
#define EV_SDA_LOW	0x0080
#define EV_BYTE(ev)	((ev) >> 8)	/* old: the byte received */
#define EV_ERROR	0x0200		/* new: the packet failed */
#define EV_TIMEOUT	0x0400

/* commands */
#define CMD_START	0x00000001UL
#define CMD_TX		0x00000002UL
#define CMD_RX		0x00000008UL
#define CMD_LAST	0x00000010UL	/* do not acknowledge it */
#define CMD_STOP	0x00000020UL
#define CMD_TX_POOL	0x00000040UL
#define CMD_RX_POOL	0x00000080UL
#define CMD_PACKET	0x00010000UL
#define CMD_ADDR(a)	((udi_ubit32_t)(a) << 24)

/* The state machine is in bits 22:19 of the old command register and of the
 * new byte register. All states of a master on the bus have the top bit. */
#define STATE_HI	0x0040		/* bit 22, after a shift by 16 */

/* global registers */
#define G_CTRL		0x0C
#define  G_NEW_CLOCK	0x02
#define  G_NEW_REGS	0x04
#define G_DIVIDER	0x10		/* four base clocks, new clocks only */
#define G_SIZE		0x14

#define POOL_SIZE	32

/*
 * A transfer without an interrupt for one to two periods is given up. A period
 * is this, for an SMBus slave may stretch the clock for 25 ms in all, plus the
 * time for the longest packet, 3 ms at 100 kHz.
 */
#define PERIOD_MS	50
#define PACKET_BITS	300
#define SETTLE_MS	1

#define BUS_HZ		100000UL	/* standard mode, unless told otherwise */
#define BUS_HZ_MAX	400000UL	/* fast mode */
#define BUS_HZ_MIN	500UL		/* the least in a device tree */
#define APB_HZ		50000000UL	/* about the most an AST2400 or 2500 has */
#define APB_HZ_2600	100000000UL
#define APB_HZ_MAX	500000000UL

#define XFER_MAX	1024
#define EVENT_CBS	2

/* ---- PIO ------------------------------------------------------------------- */

/* words of the trans memory */
#define M_FUN		0	/* in */
#define M_TIMING	1	/* in */
#define M_KEEP		2	/* in: bits of the timing register to keep */
#define M_INTR		3	/* in */
#define M_CMD		4	/* in */
#define M_DATA		5	/* in: byte register, new: buffer sizes */
#define M_OUT		6	/* out, up to three */
#define M_COUNT		9	/* in: words of the buffer to copy, 1 to 8 */
#define M_POOL		10	/* the buffer, POOL_SIZE / 4 words */
#define M_WORDS		18

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define AND(r, s)	{ UDI_PIO_AND + (r), B4, (s) }
#define OR(r, s)	{ UDI_PIO_OR + (r), B4, (s) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define MOVE(r, s)	IMM(r, 0), OR(r, s)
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
#define GET(w, reg)	IN(R1, reg), STORE(w, R1)

#define L_RESET		1
#define L_PROBE		2
#define L_SEND		3	/* a command that needs M_DATA */
#define L_GO		4	/* a command */
#define L_COUNT		5	/* new: how much was received */
#define L_OFF		6

/*
 * Off, and on again with nothing pending. If the controller is in the middle
 * of a transfer it gets the chance to end it properly first. A STOP takes
 * 10 us. If a slave holds the clock it does not get through.
 */
#define RESET(intr, stat, cmd, state) \
	LABEL(L_RESET), \
	SET(intr, 0), \
	IN(R1, stat), OUT(R1, stat), \
	IN(R1, R_FUN), ANDI(R1, 1), SKIPNZ(R1), BR(12), \
	IN(R1, state), SHR(R1, 16), ANDI(R1, STATE_HI), SKIPNZ(R1), BR(12), \
	SET(cmd, CMD_STOP), \
	IMM(R2, 20), IMM(R3, 1), \
	LABEL(11), \
	IN(R1, state), SHR(R1, 16), ANDI(R1, STATE_HI), SKIPNZ(R1), BR(12), \
	DELAY(5), { UDI_PIO_SUB + R2, B4, R3 }, SKIPZ(R2), BR(11), \
	LABEL(12), \
	SET(R_FUN, 0), \
	IN(R1, stat), OUT(R1, stat), IN(R1, stat), \
	IN(R0, R_TIMING), LOAD(R1, M_KEEP), AND(R0, R1), LOAD(R1, M_TIMING), \
	OR(R0, R1), OUT(R0, R_TIMING)

/* Then: function, interrupts */
#define ENABLE(intr) \
	PUT(R_FUN, M_FUN), PUT(intr, M_INTR), \
	ENDI(0)

#define OFF(intr, stat) \
	LABEL(L_OFF), \
	SET(intr, 0), SET(R_FUN, 0), \
	IN(R1, stat), OUT(R1, stat), IN(R1, stat), \
	ENDI(0)

static udi_pio_trans_t old_list[] = {
	RESET(R_O_INTR, R_O_STAT, R_O_CMD, R_O_CMD),
	SET(R_O_TIMING2, 0),
	ENABLE(R_O_INTR),

	LABEL(L_PROBE),
	GET(M_OUT, R_FUN), GET(M_OUT + 1, R_TIMING),
	/* The old register has nothing in bits 7:5. In the new mode the byte
	 * to send is here, and stays. */
	SET(R_O_TIMING2, 0xE0), GET(M_OUT + 2, R_O_TIMING2), SET(R_O_TIMING2, 0),
	ENDI(0),

	LABEL(L_SEND),
	PUT(R_O_BYTE, M_DATA),
	LABEL(L_GO),
	PUT(R_O_CMD, M_CMD),
	ENDI(0),

	OFF(R_O_INTR, R_O_STAT)
};

static udi_pio_trans_t new_list[] = {
	RESET(R_N_INTR, R_N_STAT, R_N_CMD, R_N_BYTE),
	ENABLE(R_N_INTR),

	LABEL(L_PROBE),
	GET(M_OUT, R_FUN), GET(M_OUT + 1, R_TIMING),
	ENDI(0),

	LABEL(L_SEND),
	PUT(R_N_POOL, M_DATA),
	PUT(R_N_CMD, M_CMD),
	ENDI(0),

	LABEL(L_COUNT),
	GET(M_OUT, R_N_POOL),
	ENDI(0),

	OFF(R_N_INTR, R_N_STAT)
};

/* The first M_COUNT words of the buffer. */
#define L_FILL		1
#define L_DRAIN		2
/* the next word, or on to the end */
#define OR_ELSE(end) \
	IMM(R3, 1), { UDI_PIO_SUB + R0, B4, R3 }, SKIPNZ(R0), BR(end)
#define FILL(n)		PUT((n) * 4, M_POOL + (n))
#define DRAIN(n)	GET(M_POOL + (n), (n) * 4)
static udi_pio_trans_t pool_list[] = {
	LABEL(L_FILL),
	LOAD(R0, M_COUNT),
	FILL(0), OR_ELSE(10), FILL(1), OR_ELSE(10),
	FILL(2), OR_ELSE(10), FILL(3), OR_ELSE(10),
	FILL(4), OR_ELSE(10), FILL(5), OR_ELSE(10),
	FILL(6), OR_ELSE(10), FILL(7),
	LABEL(10),
	/* It must have arrived before the command does. */
	IN(R1, 0),
	ENDI(0),
	LABEL(L_DRAIN),
	LOAD(R0, M_COUNT),
	DRAIN(0), OR_ELSE(11), DRAIN(1), OR_ELSE(11),
	DRAIN(2), OR_ELSE(11), DRAIN(3), OR_ELSE(11),
	DRAIN(4), OR_ELSE(11), DRAIN(5), OR_ELSE(11),
	DRAIN(6), OR_ELSE(11), DRAIN(7),
	LABEL(11),
	ENDI(0)
};

/* The register with the base clocks exists only in the new mode. */
static udi_pio_trans_t global_list[] = {
	LABEL(1),
	GET(M_OUT, G_CTRL),
	ANDI(R1, G_NEW_REGS), SKIPNZ(R1), BR(2),
	GET(M_OUT + 1, G_DIVIDER),
	LABEL(2),
	ENDI(0)
};

/*
 * Interrupt preprocessing. It takes the status, clears it and passes on the
 * EV_ bits. The buses of an AST2400 or AST2500 share one interrupt.
 */
#define INTR_ARM \
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 }, \
	ENDI(0), \
	LABEL(1), LABEL(2), LABEL(3)
#define INTR_REFUSE \
	LABEL(9), \
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 }, \
	ENDI(0)

static udi_pio_trans_t old_intr_list[] = {
	INTR_ARM,
	IN(R0, R_O_STAT), ANDI(R0, 0x7FFF), SKIPNZ(R0), BR(9),
	/* Clearing ST_RX makes room for another byte, so take this one first. */
	IN(R2, R_O_BYTE),
	OUT(R0, R_O_STAT), IN(R1, R_O_STAT),
	MOVE(R1, R0), ANDI(R1, ST_SDA_LOW), SHR(R1, 7),
	ANDI(R0, 0x7F), ANDI(R2, 0xFF00), OR(R2, R0), OR(R2, R1),
	{ UDI_PIO_END, B2, R2 },
	INTR_REFUSE
};
static udi_pio_trans_t new_intr_list[] = {
	INTR_ARM,
	IN(R0, R_N_STAT), MOVE(R1, R0), SHR(R1, 16), ANDI(R1, 7),
	MOVE(R2, R1), ANDI(R2, 1), SKIPNZ(R2), BR(9),	/* no packet has ended */
	OUT(R0, R_N_STAT), IN(R2, R_N_STAT),
	SHL(R1, 8),
	MOVE(R2, R0), ANDI(R2, ST_SDA_LOW), SHR(R2, 7),
	ANDI(R0, 0x7F), OR(R0, R1), OR(R0, R2),
	{ UDI_PIO_END, B2, R0 },
	INTR_REFUSE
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
enum { IO_NONE, IO_GLOBAL, IO_BIND_RESET, IO_PROBE, IO_FILL, IO_GO, IO_COUNT,
       IO_DRAIN, IO_RESET, IO_OFF };
/* what the controller is doing */
enum { HW_IDLE, HW_RUN, HW_SETTLE };
/* what the next interrupt should report */
enum { P_NOTHING, P_ADDR_WR, P_TX, P_ADDR_RD, P_RX, P_STOP, P_PACKET };

enum { AST2400, AST2500, AST2600 };

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t regs, pool, global;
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
	udi_ubit8_t	chip;
	udi_boolean_t	packets;	/* the new registers */
	udi_ubit32_t	apb_hz, bus_hz;
	udi_ubit32_t	timing;
	udi_ubit32_t	period_ms;

	int		io, hw, phase;
	udi_boolean_t	timer_on;
	udi_boolean_t	have_event;	/* ev is waiting for step() */
	udi_ubit16_t	ev;
	udi_boolean_t	progress;	/* in this period */
	udi_boolean_t	expired;

	udi_boolean_t	child_bound;
	udi_gio_xfer_cb_t *cur;
	udi_ubit8_t	addr;		/* 7 bits */
	udi_boolean_t	counted;
	udi_boolean_t	reading;	/* new: after the bytes to write */
	udi_ubit32_t	n_out, n_in;	/* n_in: what is known of it so far */
	udi_ubit32_t	pos;		/* bytes sent or received */
	udi_ubit32_t	chunk;		/* new: bytes in this packet */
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

/* ---- the engine, common part ------------------------------------------------------ */

static void io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		    udi_ubit16_t result);

static void
io_on(rdata_t *rd, int what, udi_pio_handle_t h, udi_index_t label)
{
	udi_assert(rd->io == IO_NONE);
	rd->io = what;
	udi_pio_trans(io_done, rd->io_gcb, h, label, NULL, rd->mem);
}

static void
io(rdata_t *rd, int what, udi_index_t label)
{
	io_on(rd, what, rd->regs, label);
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

static void
reset_chip(rdata_t *rd, int what)
{
	udi_ubit32_t *w = rd->mem->w;

	w[M_FUN] = rd->packets ? FUN_MASTER | FUN_RELEASE : FUN_MASTER;
	w[M_TIMING] = rd->timing;
	/* The old register also has times around START and STOP. They stay as
	 * they are after a reset or as the firmware has set them. */
	w[M_KEEP] = rd->packets ? 0 : 0xFFF00000UL;
	w[M_INTR] = rd->packets ? ST_PACKET : ST_WANTED;
	io(rd, what, L_RESET);
}

/* Give up the current transfer. The first error is the one reported. */
static void
reset(rdata_t *rd, udi_status_t st)
{
	stop_timer(rd);
	rd->phase = P_NOTHING;
	if (rd->result == UDI_OK)
		rd->result = st;
	reset_chip(rd, IO_RESET);
}

static void
time_out(rdata_t *rd)
{
	udi_debug_printf("udi_aspeed_i2c: transfer with %02x timed out in phase %d\n",
			 (unsigned)rd->addr, rd->phase);
	reset(rd, UDI_STAT_TIMEOUT);
}

/* The controller is ready for the next transfer. */
static void
transfer_over(rdata_t *rd)
{
	stop_timer(rd);
	rd->phase = P_NOTHING;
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

/* The slave's count in a counted read. It may be wrong. Then one more byte is
 * read, as only the last byte can tell the slave to let go of the bus. */
static void
take_count(rdata_t *rd, udi_ubit8_t n)
{
	rd->n_in = 1 + (udi_ubit32_t)n;
	if (n == 0 || n > I2C_GIO_BLOCK_MAX) {
		rd->result = UDI_STAT_DATA_ERROR;
		rd->n_in = 2;
	}
}

/* ---- old registers: a command for each step ------------------------------------------ */

static void
command(rdata_t *rd, int phase, udi_ubit32_t cmd)
{
	rd->phase = phase;
	rd->mem->w[M_CMD] = cmd;
	io(rd, IO_GO, L_GO);
}

static void
send(rdata_t *rd, int phase, udi_ubit32_t cmd, udi_ubit32_t byte)
{
	rd->phase = phase;
	rd->mem->w[M_CMD] = cmd | CMD_TX;
	rd->mem->w[M_DATA] = byte;
	io(rd, IO_GO, L_SEND);
}

static void
address(rdata_t *rd, udi_boolean_t reading)
{
	rd->pos = 0;
	send(rd, reading ? P_ADDR_RD : P_ADDR_WR, CMD_START,
	     (udi_ubit32_t)rd->addr << 1 | (reading ? 1 : 0));
}

static void
receive(rdata_t *rd)
{
	command(rd, P_RX, rd->n_in - rd->pos > 1 ? CMD_RX : CMD_RX | CMD_LAST);
}

static void
stop(rdata_t *rd, udi_status_t st)
{
	if (rd->result == UDI_OK)
		rd->result = st;
	command(rd, P_STOP, CMD_STOP);
}

/* A step has ended without an error of the bus. */
static void
old_step(rdata_t *rd, udi_ubit16_t ev)
{
	udi_ubit8_t byte;

	switch (rd->phase) {
	case P_ADDR_WR:
	case P_TX:
		if (ev & ST_NAK) {
			stop(rd, UDI_STAT_NOT_RESPONDING);
			return;
		}
		if (!(ev & ST_ACK))
			break;
		if (rd->pos < rd->n_out) {
			rd->pos++;
			send(rd, P_TX, 0, rd->mem->bytes[rd->pos - 1]);
		} else if (rd->n_in != 0)
			address(rd, TRUE);
		else
			stop(rd, UDI_OK);
		return;
	case P_ADDR_RD:
		if (ev & ST_NAK)
			stop(rd, UDI_STAT_NOT_RESPONDING);
		else if (ev & ST_ACK)
			receive(rd);
		else
			break;
		return;
	case P_RX:
		if (!(ev & ST_RX))
			break;
		byte = (udi_ubit8_t)EV_BYTE(ev);
		rd->mem->bytes[rd->pos] = byte;
		if (rd->counted && rd->pos == 0)
			take_count(rd, byte);
		if (++rd->pos == rd->n_in)
			stop(rd, UDI_OK);
		else
			receive(rd);
		return;
	default:
		if (!(ev & ST_STOP))
			break;
		transfer_over(rd);
		return;
	}
	udi_debug_printf("udi_aspeed_i2c: event %04x in phase %d with %02x\n",
			 (unsigned)ev, rd->phase, (unsigned)rd->addr);
	reset(rd, UDI_STAT_HW_PROBLEM);
}

/* ---- new registers: packets ----------------------------------------------------------- */

static void
packet(rdata_t *rd)
{
	udi_ubit32_t cmd = CMD_PACKET | CMD_ADDR(rd->addr);
	udi_ubit32_t left = (rd->reading ? rd->n_in : rd->n_out) - rd->pos;
	udi_ubit32_t i, n = left < POOL_SIZE ? left : POOL_SIZE;
	udi_ubit32_t *w = rd->mem->w;
	udi_ubit8_t *p = rd->mem->bytes + rd->pos;

	if (rd->pos == 0)
		cmd |= CMD_START;
	w[M_DATA] = 0;
	if (rd->reading) {
		if (rd->counted && rd->pos == 0)
			n = 1;			/* the count */
		cmd |= CMD_RX | CMD_RX_POOL;
		if (n == left)
			cmd |= CMD_LAST | CMD_STOP;
		w[M_DATA] = (n - 1) << 16;
	} else {
		if (n != 0) {
			cmd |= CMD_TX | CMD_TX_POOL;
			w[M_DATA] = (n - 1) << 8;
		}
		if (n == left && rd->n_in == 0)
			cmd |= CMD_STOP;
	}
	w[M_CMD] = cmd;
	rd->chunk = n;
	rd->phase = P_PACKET;
	if (rd->reading || n == 0) {
		io(rd, IO_GO, L_SEND);
		return;
	}
	/* pos is a multiple of POOL_SIZE, so this stays inside bytes[]. */
	for (i = 0; i < (n + 3) / 4; i++, p += 4)
		w[M_POOL + i] = p[0] | (udi_ubit32_t)p[1] << 8 |
				(udi_ubit32_t)p[2] << 16 | (udi_ubit32_t)p[3] << 24;
	w[M_COUNT] = i;
	io_on(rd, IO_FILL, rd->pool, L_FILL);
}

static void
packet_step(rdata_t *rd, udi_ubit16_t ev)
{
	udi_ubit32_t cmd = rd->mem->w[M_CMD];
	udi_ubit16_t want;

	if (ev & ST_NAK) {
		/* The chips add a STOP by themselves. QEMU, and the first
		 * AST2600s, do not always. */
		if (ev & ST_STOP) {
			if (rd->result == UDI_OK)
				rd->result = UDI_STAT_NOT_RESPONDING;
			transfer_over(rd);
		} else
			reset(rd, UDI_STAT_NOT_RESPONDING);
		return;
	}
	want = (udi_ubit16_t)((cmd & CMD_RX ? ST_RX : cmd & CMD_TX ? ST_ACK : 0) |
			      (cmd & CMD_STOP ? ST_STOP : 0));
	if ((ev & EV_ERROR) || (ev & want) != want) {
		udi_debug_printf("udi_aspeed_i2c: event %04x after command %08x\n",
				 (unsigned)ev, (unsigned)cmd);
		reset(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (rd->reading) {
		io(rd, IO_COUNT, L_COUNT);
		return;
	}
	rd->pos += rd->chunk;
	if (rd->pos == rd->n_out) {
		if (rd->n_in == 0) {
			transfer_over(rd);
			return;
		}
		rd->reading = TRUE;
		rd->pos = 0;
	}
	packet(rd);
}

static void
packet_counted(rdata_t *rd)
{
	udi_ubit32_t n = rd->mem->w[M_OUT] >> 24 & 0x3F;

	if (n != rd->chunk) {
		udi_debug_printf("udi_aspeed_i2c: %u bytes instead of %u\n", (unsigned)n,
				 (unsigned)rd->chunk);
		reset(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	rd->mem->w[M_COUNT] = (n + 3) / 4;
	io_on(rd, IO_DRAIN, rd->pool, L_DRAIN);
}

static void
packet_received(rdata_t *rd)
{
	udi_ubit32_t i;

	for (i = 0; i < rd->chunk; i++)
		rd->mem->bytes[rd->pos + i] =
			(udi_ubit8_t)(rd->mem->w[M_POOL + i / 4] >> 8 * (i % 4));
	if (rd->counted && rd->pos == 0)
		take_count(rd, rd->mem->bytes[0]);
	rd->pos += rd->chunk;
	if (rd->pos == rd->n_in)
		transfer_over(rd);
	else
		packet(rd);
}

/* ---- the engine again -------------------------------------------------------------------- */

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
	rd->addr = (udi_ubit8_t)(params->offset_lo & I2C_GIO_ADDR);
	rd->counted = (params->offset_lo & I2C_GIO_COUNTED) != 0;
	rd->n_out = params->offset_hi;
	rd->n_in = cb->data_buf == NULL ? 0 :
		   (udi_ubit32_t)cb->data_buf->buf_size - rd->n_out;
	if (rd->n_out != 0)
		udi_buf_read(cb->data_buf, 0, rd->n_out, rd->mem->bytes);
	rd->pos = 0;
	rd->result = UDI_OK;
	rd->have_event = rd->progress = rd->expired = FALSE;
	rd->reading = rd->n_out == 0 && rd->n_in != 0;
	rd->hw = HW_RUN;
	start_timer(rd, rd->period_ms);
	if (rd->packets)
		packet(rd);
	else
		address(rd, rd->reading);
}

/* The controller has reported the end of a step or packet. */
static void
step(rdata_t *rd)
{
	udi_ubit16_t ev = rd->ev;

	if (rd->expired)		/* just in time, but the timer is off */
		start_timer(rd, rd->period_ms);
	rd->have_event = rd->expired = FALSE;
	rd->progress = TRUE;
	if (ev & ST_LOST)
		reset(rd, UDI_STAT_ABORTED);
	else if ((ev & (ST_SCL_LOW | EV_SDA_LOW)) ||
		 (rd->packets && (ev & EV_TIMEOUT)))
		reset(rd, UDI_STAT_TIMEOUT);
	else if (ev & ST_ABNORMAL)
		reset(rd, UDI_STAT_HW_PROBLEM);
	else if (rd->packets)
		packet_step(rd, ev);
	else
		old_step(rd, ev);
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
	if (rd->progress) {
		rd->progress = FALSE;
		start_timer(rd, rd->period_ms);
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
	if (st != UDI_OK && was >= IO_FILL && was <= IO_DRAIN) {
		reset(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	switch (was) {
	case IO_FILL:
		io(rd, IO_GO, L_SEND);
		return;
	case IO_GO:
		if (rd->have_event)		/* it was that quick */
			step(rd);
		else if (rd->expired)
			time_out(rd);
		return;
	case IO_COUNT:
		packet_counted(rd);
		return;
	case IO_DRAIN:
		packet_received(rd);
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
	udi_ubit16_t ev = cb->intr_result;

	(void)flags;
	udi_intr_event_rdy(cb);
	rd->n_intr++;
	if (rd->hw != HW_RUN || rd->phase == P_NOTHING)		/* too late */
		return;
	/* The old handler also clears bits that say nothing about a transfer. */
	if (!rd->packets && (ev & 0xFF) == 0)
		return;
	rd->ev = ev;
	rd->have_event = TRUE;
	if (rd->io == IO_NONE)
		step(rd);
}

/* ---- timing ----------------------------------------------------------------------------- */

static udi_ubit32_t
div_up(udi_ubit32_t a, udi_ubit32_t b)
{
	return a / b + (a % b != 0);
}

/*
 * The old timing: SCL is high for h and low for l units of 2^e APB clocks. The
 * register has h - 1 in bits 19:16, l - 1 in 15:12 and e in 3:0. An AST2400
 * has only three bits for each of the first two. The bus never runs faster
 * than asked for.
 */
static udi_ubit32_t
old_timing(udi_ubit32_t apb_hz, udi_ubit32_t bus_hz, udi_ubit32_t max)
{
	udi_ubit32_t n = div_up(apb_hz, bus_hz), e = 0, l;

	while (n > 2 * max && e < 15) {
		n = (n + 1) / 2;
		e++;
	}
	if (n > 2 * max)
		n = 2 * max;
	if (n < 2)
		n = 2;
	l = (n * 9 + 15) / 16;		/* a slave needs more time when it is low */
	if (l > max)
		l = max;
	if (l == n)
		l = n - 1;
	return (n - l - 1) << 16 | (l - 1) << 12 | e;
}

/*
 * The new timing: the unit is one of 16 base clocks. 0 is the APB clock. 1 to 4
 * are APB * 2 / (d + 2), with d from the global divider register. Each further
 * one is half of the one before. Bits 23:20 are the shortest time for SCL high,
 * for when a slave stretches the clock.
 */
static udi_ubit32_t
new_timing(udi_ubit32_t apb_hz, udi_ubit32_t bus_hz, udi_ubit32_t dividers)
{
	udi_ubit32_t i, hz = apb_hz, n, h, l;

	for (i = 0;; ) {
		n = div_up(hz, bus_hz);
		if (n <= 32 || i == 15)
			break;
		i++;
		hz = i <= 4 ? apb_hz * 2 / ((dividers >> 8 * (i - 1) & 0xFF) + 2) : hz / 2;
	}
	if (n > 32)
		n = 32;
	if (n < 4)
		n = 4;
	l = n * 9 / 16;
	if (l > 16)			/* the field has four bits */
		l = 16;
	h = n - l;
	return (h - 2) << 20 | (h - 1) << 16 | (l - 1) << 12 | i;
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_aspeed_i2c: bind failed: %s\n", why);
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
	rd->regs = rd->pool = rd->global = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	rd->intr_channel = UDI_NULL_CHANNEL;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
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
map_regs(rdata_t *rd)
{
	if (rd->packets)
		udi_pio_map(regs_mapped, rd->bus_gcb, SET_BUS, 0, REG_SIZE, new_list,
			    NELEM(new_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER,
			    0, 0);
	else
		udi_pio_map(regs_mapped, rd->bus_gcb, SET_BUS, 0, REG_SIZE, old_list,
			    NELEM(old_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER,
			    0, 0);
}

static void
pool_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no buffer", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->pool = h;
	map_regs(rd);
}

static void
global_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no global registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->global = h;
	io_on(rd, IO_GLOBAL, rd->global, 1);
}

static void
got_nreg(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	rd->timing = old_timing(rd->apb_hz, rd->bus_hz, rd->chip == AST2400 ? 8 : 16);
	if (rd->chip == AST2600 && type == UDI_ATTR_UBIT32 &&
	    UDI_ATTR32_GET(rd->attr) > SET_GLOBAL)
		udi_pio_map(global_mapped, gcb, SET_GLOBAL, 0, G_SIZE, global_list,
			    NELEM(global_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER,
			    0, 0);
	else
		map_regs(rd);
}

static void
got_clock(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t value;

	(void)length;
	value = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(rd->attr) : 0;
	rd->apb_hz = rd->chip == AST2600 ? APB_HZ_2600 : APB_HZ;
	rd->bus_hz = BUS_HZ;
	/*
	 * In the device tree node of an I2C controller `clock-frequency' is the
	 * speed of the bus, and the platform bus passes it on in the place of
	 * the input clock. The two differ by a factor of 10 at least.
	 */
	if (value > 1000000UL)
		rd->apb_hz = value < APB_HZ_MAX ? value : APB_HZ_MAX;
	else if (value != 0)
		rd->bus_hz = value > BUS_HZ_MAX ? BUS_HZ_MAX :
			     value < BUS_HZ_MIN ? BUS_HZ_MIN : value;
	rd->period_ms = PERIOD_MS + PACKET_BITS * 1000UL / rd->bus_hz;
	udi_instance_attr_get(got_nreg, gcb, UDI_X_PLAT_A_NREG, 0, rd->attr,
			      sizeof rd->attr);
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
	if (udi_strcmp(name, "aspeed,ast2400-i2c-bus") == 0)
		rd->chip = AST2400;
	else if (udi_strcmp(name, "aspeed,ast2500-i2c-bus") == 0)
		rd->chip = AST2500;
	else if (udi_strcmp(name, "aspeed,ast2600-i2c-bus") == 0)
		rd->chip = AST2600;
	else if (++rd->attr_i < UDI_X_PLAT_MAX_COMPATIBLE) {
		udi_instance_attr_get(got_compatible, gcb, compatible_names[rd->attr_i],
				      0, rd->attr, sizeof rd->attr);
		return;
	} else {
		bind_fail(rd, "unknown chip", UDI_STAT_CANNOT_BIND);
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
	static const char *const chips[] = { "AST2400", "AST2500", "AST2600" };
	rdata_t *rd = gcb->context;
	udi_channel_event_cb_t *cb = rd->bound_cb;

	rd->path = path;
	rd->have_path = TRUE;
	udi_debug_printf("udi_aspeed_i2c: %s, %s registers, timing %08x\n",
			 chips[rd->chip], rd->packets ? "new" : "old",
			 (unsigned)rd->timing);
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

/* The global registers have been read. */
static void
got_global(rdata_t *rd)
{
	udi_ubit32_t ctrl = rd->mem->w[M_OUT];

	if (!(ctrl & G_NEW_REGS) != !(ctrl & G_NEW_CLOCK)) {
		/* Nobody describes the timing register for this case. */
		bind_fail(rd, "only one of new registers and new clocks",
			  UDI_STAT_CANNOT_BIND);
		return;
	}
	if (!(ctrl & G_NEW_REGS)) {
		map_regs(rd);
		return;
	}
	rd->packets = TRUE;
	rd->timing = new_timing(rd->apb_hz, rd->bus_hz, rd->mem->w[M_OUT + 1]);
	udi_pio_map(pool_mapped, rd->bus_gcb, SET_POOL, 0, POOL_SIZE, pool_list,
		    NELEM(pool_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

/* A trans list of the bind has ended. */
static void
bind_step(rdata_t *rd, int was, udi_status_t st)
{
	udi_ubit32_t *w = rd->mem->w;
	udi_ubit32_t mask = rd->packets ? 0x00FFF00FUL : 0x000FF00FUL;

	if (st != UDI_OK) {
		bind_fail(rd, "access failed", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (was == IO_GLOBAL) {
		got_global(rd);
		return;
	}
	if (was == IO_BIND_RESET) {
		io(rd, IO_PROBE, L_PROBE);
		return;
	}
	if (rd->chip == AST2600 && !rd->packets && (w[M_OUT + 2] & 0xE0) == 0xE0) {
		bind_fail(rd, "the new register mode is on, and no global registers are described",
			  UDI_STAT_CANNOT_BIND);
		return;
	}
	if (!(w[M_OUT] & FUN_MASTER) || (w[M_OUT + 1] & mask) != rd->timing) {
		/* A controller in reset ignores what is written. */
		udi_debug_printf("udi_aspeed_i2c: function %08x, timing %08x\n",
				 (unsigned)w[M_OUT], (unsigned)w[M_OUT + 1]);
		bind_fail(rd, "no working controller", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (rd->packets)
		udi_pio_map(intr_mapped, rd->bus_gcb, SET_BUS, 0, REG_SIZE, new_intr_list,
			    NELEM(new_intr_list),
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
	else
		udi_pio_map(intr_mapped, rd->bus_gcb, SET_BUS, 0, REG_SIZE, old_intr_list,
			    NELEM(old_intr_list),
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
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
	udi_pio_unmap(rd->pool);
	udi_pio_unmap(rd->global);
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
	udi_debug_printf("udi_aspeed_i2c: unbound after %u interrupts\n",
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
