/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_xilinx_spi/xilspi.c -- UDI driver for Xilinx' XPS SPI and AXI
 * Quad SPI, a udi_gio provider with the operations in common/spi/spi_gio.h. See
 * PROVENANCE.md. One region, strict C90.
 *
 * The core is two FIFOs of 16 or 256 bytes, or registers for one byte, with a
 * shift register between them. The driver fills the transmit FIFO while the core is
 * inhibited, lets it run, and is interrupted when the FIFO is empty. The last
 * byte is then still on the wire, so the service waits a little for it. A timer
 * looks after transfers whose interrupt is missing, and after all of them if the
 * platform has none.
 *
 * The chip selects are a register, so they stay as they are between bursts.
 *
 * The clock is made from the bus clock with a divisor that is fixed when the FPGA is
 * built. Nothing in the core tells it.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/spi/spi_gio.h"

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

/* Registers, 32 bits wide */
#define R_DGIER		0x1C
#define  GIE_BIT	31
#define R_IPISR		0x20		/* events. A write of 1 toggles a bit */
#define R_IPIER		0x28
#define  INT_MODF	0x01		/* another master selected us */
#define  INT_TX_EMPTY	0x04
#define R_SRR		0x40
#define  SRR_RESET	0x0A
#define R_SPICR		0x60
#define  CR_SPE		0x002
#define  CR_MASTER	0x004
#define  CR_CPOL	0x008
#define  CR_CPHA	0x010
#define  CR_TX_RST	0x020
#define  CR_RX_RST	0x040
#define  CR_MANUAL	0x080		/* chip selects follow R_SPISSR */
#define  CR_INHIBIT	0x100
#define R_SPISR		0x64
#define  SR_RX_EMPTY	0x01
#define  SR_TX_EMPTY	0x04
#define  SR_TX_FULL	0x08
#define  SR_BITS	11
#define R_DTR		0x68
#define R_DRR		0x6C		/* the read takes it out */
#define R_SPISSR	0x70		/* low bit: selected */
#define REG_SIZE	0x74

#define FIFO_MAX	256
#define LAST_BYTE_US	20	/* longest wait for it in the service */

#define MAX_CS		8	/* our limit, not that of the core */
#define XFER_MAX	65535UL	/* bytes */
#define CHUNK		512	/* bytes */
#define EVENT_CBS	2
#define STRIKES		6	/* looks without progress until we give up */
#define COMPAT_SIZE	64

/* ---- PIO ------------------------------------------------------------------- */

/* words of the trans memory, then CHUNK bytes of data */
#define M_SR		0	/* out: SPISR at the end */
#define M_TXP		1	/* offset in this memory of the next byte to send */
#define M_TXN		2	/* bytes to send */
#define M_RXP		3
#define M_RXN		4	/* bytes to receive */
#define M_SETUP		5	/* 0: START leaves the core as it is */
#define M_CR		6	/* SPICR, inhibited */
#define M_SSR		7
#define M_FIFO		8	/* INIT finds it out: bytes in a FIFO */
#define M_GIE		9	/* DGIER while waiting for an interrupt */
#define M_EVENTS	10	/* out: IPISR */
#define M_WORDS		11
#define DATA_AT		(M_WORDS * 4)
#define MEM_SIZE	(DATA_AT + CHUNK)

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
#define MINUS(n)	((udi_ubit16_t)(0x10000L - (n)))
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
#define PUT(reg, w)	LOAD(R0, w), OUT(R0, reg)
#define STATUS		IN(R0, R_SPISR), STORE(M_SR, R0)

#define L_START		1
#define L_SERVICE	2	/* empty the receive FIFO, and start a burst */
#define L_DESELECT	3
#define L_RESET		4	/* which also ends a transfer and deselects */
#define L_ID		5
#define L_INIT		6
#define L_REARM		7	/* after a reset */

static udi_pio_trans_t reg_list[] = {
	/* The clock gets its idle level before a chip is selected. */
	LABEL(L_START),
	LOAD(R1, M_SETUP), SKIPNZ(R1), BR(10),
	LOAD(R0, M_CR), { UDI_PIO_OR_IMM + R0, B4, CR_TX_RST | CR_RX_RST },
	OUT(R0, R_SPICR),
	PUT(R_SPICR, M_CR),
	PUT(R_SPISSR, M_SSR),
	LABEL(10),
	STATUS,
	ENDI(0),

	LABEL(L_SERVICE),
	IN(R0, R_IPISR), STORE(M_EVENTS, R0), OUT(R0, R_IPISR),
	LOAD(R2, M_RXP), LOAD(R3, M_RXN), LOAD(R4, M_TXP), LOAD(R5, M_TXN),
	MOV(R7, R3), { UDI_PIO_SUB + R7, B4, R5 },	/* under way */
	IMM(R1, LAST_BYTE_US),
	LABEL(20),
	SKIPNZ(R7), BR(21),
	IN(R0, R_SPISR), ANDI(R0, SR_RX_EMPTY), SKIPNZ(R0), BR(23),
	/* wait here for the last byte only */
	MOV(R0, R7), ADDI(R0, MINUS(1)), SKIPZ(R0), BR(22),
	SKIPNZ(R1), BR(22),
	DELAY(1), ADDI(R1, MINUS(1)),
	BR(20),
	LABEL(23),
	IN(R0, R_DRR), { UDI_PIO_STORE + UDI_PIO_MEM + R2, B1, R0 },
	ADDI(R2, 1), ADDI(R3, MINUS(1)), ADDI(R7, MINUS(1)),
	BR(20),

	LABEL(21),
	PUT(R_SPICR, M_CR),
	LOAD(R1, M_FIFO),
	LABEL(24),
	SKIPNZ(R5), BR(25),
	SKIPNZ(R1), BR(25),
	IN(R0, R_SPISR), ANDI(R0, SR_TX_FULL), SKIPZ(R0), BR(25),
	IMM(R0, 0), { UDI_PIO_LOAD + UDI_PIO_MEM + R4, B1, R0 }, OUT(R0, R_DTR),
	ADDI(R4, 1), ADDI(R5, MINUS(1)), ADDI(R7, 1), ADDI(R1, MINUS(1)),
	BR(24),
	LABEL(25),
	SKIPNZ(R7), BR(22),
	/* only what happens from here on counts */
	IN(R0, R_IPISR), OUT(R0, R_IPISR),
	LOAD(R0, M_CR), ANDI(R0, 0xFFFF & ~CR_INHIBIT), OUT(R0, R_SPICR),

	LABEL(22),
	STORE(M_RXP, R2), STORE(M_RXN, R3), STORE(M_TXP, R4), STORE(M_TXN, R5),
	STATUS,					/* last: is all this real? */
	SKIPNZ(R7), ENDI(0),
	PUT(R_DGIER, M_GIE),
	ENDI(0),

	LABEL(L_DESELECT),
	IMM(R0, 0), OUT(R0, R_DGIER),
	PUT(R_SPICR, M_CR),
	IMM(R0, 0), ADDI(R0, MINUS(1)), OUT(R0, R_SPISSR),
	ENDI(0),

	LABEL(L_RESET),
	IMM(R0, SRR_RESET), OUT(R0, R_SRR),
	ENDI(0),

	/* Look, but do not touch. */
	LABEL(L_ID),
	IN(R0, R_SPICR), STORE(M_CR, R0),
	STATUS,
	ENDI(0),

	/* A write to a full transmit FIFO would be lost. */
	LABEL(L_INIT),
	IMM(R0, SRR_RESET), OUT(R0, R_SRR), DELAY(1),
	IN(R0, R_SPICR), STORE(M_CR, R0),
	IN(R0, R_SPISSR), STORE(M_SSR, R0),
	STATUS,
	IMM(R1, 0),
	LABEL(30),
	IN(R0, R_SPISR), ANDI(R0, SR_TX_FULL), SKIPZ(R0), BR(31),
	MOV(R0, R1), ADDI(R0, MINUS(FIFO_MAX)), SKIPNZ(R0), BR(31),
	OUT(R1, R_DTR), ADDI(R1, 1),
	BR(30),
	LABEL(31),
	IN(R0, R_SPISR), ANDI(R0, SR_TX_FULL),
	SKIPNZ(R0), IMM(R1, 0),			/* it never fills up */
	STORE(M_FIFO, R1),
	IMM(R0, SRR_RESET), OUT(R0, R_SRR),
	LABEL(L_REARM),
	DELAY(1),
	IMM(R0, INT_TX_EMPTY), OUT(R0, R_IPIER),
	ENDI(0)
};

/* Interrupt preprocessing: no more until the next L_SERVICE. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	/* the other bits of DGIER are zero */
	IN(R0, R_DGIER), MOV(R1, R0), SHR(R1, GIE_BIT), SKIPNZ(R1), BR(9),
	SHL(R0, 1), SKIPZ(R0), BR(9),
	IN(R0, R_IPISR), IN(R1, R_IPIER), { UDI_PIO_AND + R0, B4, R1 },
	SKIPNZ(R0), BR(9),
	IMM(R0, 0), OUT(R0, R_DGIER),
	ENDI(0),
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;	/* the chip select */
} chan_t;

/* the trans list that is running */
enum { IO_NONE, IO_ID, IO_INIT, IO_START, IO_SERVICE, IO_ABORT, IO_DESELECT,
       IO_STOP };
/* what the controller is doing */
enum { HW_IDLE, HW_RUN, HW_CLEANUP };
/* the attributes read at bind */
enum { A_SIZE, A_ORDER, A_BITS, A_HZ, A_NUM_CS, A_COMPATIBLE, A_MAX_HZ };

typedef struct {
	udi_ubit32_t	max_hz;		/* 0: unknown */
	char		compatible[COMPAT_SIZE];
	udi_ubit8_t	compat_len;	/* 0: unknown */
	udi_boolean_t	bound;
	udi_gio_xfer_cb_t *q[SPI_GIO_QUEUE];
	udi_ubit8_t	q_head, q_n;
} cs_t;

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;	/* until the interrupt is attached */
	udi_ubit32_t	*mem;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_boolean_t	running;
	udi_boolean_t	changed;	/* it needs a reset at the end */

	int		attr;		/* A_xxx */
	udi_ubit32_t	attr_cs;
	udi_ubit32_t	attr_value[COMPAT_SIZE / 4];
	char		attr_name[32];

	udi_ubit16_t	order;		/* for udi_pio_map */
	udi_ubit32_t	hz;		/* the only clock */
	udi_ubit32_t	n_cs;
	cs_t		cs[MAX_CS];

	int		io, hw;
	udi_boolean_t	timer_on;
	udi_boolean_t	event, expired;	/* reasons to look at the FIFOs */
	udi_boolean_t	by_timer;	/* the reason for this look */
	udi_ubit32_t	strikes;
	udi_ubit32_t	rx_left;	/* M_RXN the last time */

	udi_gio_xfer_cb_t *cur;
	udi_ubit32_t	cur_cs;		/* also the last one served */
	udi_boolean_t	cancel;		/* cur is gone, stop its transfer */
	udi_boolean_t	copying;	/* cur is in udi_buf_write() */
	udi_boolean_t	keep;
	udi_boolean_t	held;		/* cur_cs has the bus */
	udi_ubit32_t	held_lo, held_hz;	/* with these settings */
	udi_status_t	result;
	udi_ubit32_t	len, done, part;	/* bytes, part: this chunk */
	udi_ubit8_t	limits[SPI_LIMITS_SIZE];

	udi_gio_bind_cb_t *child_unbind;	/* waits for copying */
	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	n_intr;
} rdata_t;

#define DATA(rd)	((udi_ubit8_t *)(void *)((rd)->mem + M_WORDS))

static void next(rdata_t *rd);
static void teardown(rdata_t *rd);
static void bind_step(rdata_t *rd, int was, udi_status_t st);
static void io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		    udi_ubit16_t result);

/* ---- settings ------------------------------------------------------------------ */

/* Microseconds that n bytes need, rounded up. */
static udi_ubit32_t
wire_us(rdata_t *rd, udi_ubit32_t n)
{
	/* (n is no more than a FIFO) */
	return n * 8 * 1000UL / (rd->hz / 1000) + 1;
}

static void
put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

/* The answer to SPI_GIO_OP_LIMITS, in rd->limits. */
static void
limits(rdata_t *rd, udi_ubit32_t n)
{
	cs_t *cs = &rd->cs[n];
	udi_ubit32_t max = rd->hz;

	/* a slower device cannot be served: below the lowest */
	if (cs->max_hz != 0 && cs->max_hz < max)
		max = cs->max_hz;
	put32(rd->limits + SPI_LIM_FLAGS, SPI_GIO_CPHA | SPI_GIO_CPOL |
	      SPI_GIO_HOLD | SPI_GIO_NO_CS);
	put32(rd->limits + SPI_LIM_LENGTH, XFER_MAX);
	put32(rd->limits + SPI_LIM_MIN_HZ, rd->hz);
	put32(rd->limits + SPI_LIM_MAX_HZ, max);
	put32(rd->limits + SPI_LIM_WORDS, 0x80008080UL);	/* 8, 16, 32 */
	put32(rd->limits + SPI_LIM_CS, n);
}

/* Check a transfer and turn it into register values. */
static udi_status_t
prepare(rdata_t *rd)
{
	cs_t *cs = &rd->cs[rd->cur_cs];
	udi_gio_xfer_cb_t *cb = rd->cur;
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t lo, hz, bits;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;

	if (params == NULL)
		return UDI_STAT_NOT_UNDERSTOOD;
	lo = params->offset_lo;
	hz = params->offset_hi;
	bits = SPI_GIO_WORD_OF(lo);
	if (bits == 0)
		bits = 8;
	if ((lo & ~SPI_GIO_KNOWN) != 0 || bits > 32 || len > XFER_MAX ||
	    ((lo & SPI_GIO_HOLD) && (lo & (SPI_GIO_NO_CS | SPI_GIO_LOOP))))
		return UDI_STAT_NOT_UNDERSTOOD;
	/* The core has a loop bit, but whether it was built with it nobody can
	 * tell, and QEMU's model lacks it. */
	if ((bits != 8 && bits != 16 && bits != 32) || (lo & SPI_GIO_LOOP))
		return UDI_STAT_NOT_SUPPORTED;
	/* The high byte comes first in data_buf and on the wire, and there is no
	 * gap between bytes that a device could see. */
	if (len % (bits / 8) != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (rd->held && ((lo ^ rd->held_lo) & ~SPI_GIO_HOLD || hz != rd->held_hz))
		return UDI_STAT_NOT_UNDERSTOOD;
	if (cs->max_hz != 0 && (hz == 0 || hz > cs->max_hz))
		hz = cs->max_hz;
	if (hz < rd->hz)
		return UDI_STAT_NOT_UNDERSTOOD;

	rd->len = (udi_ubit32_t)len;
	rd->done = 0;
	rd->keep = (lo & SPI_GIO_HOLD) != 0;
	rd->mem[M_SETUP] = !rd->held;
	rd->mem[M_CR] = CR_SPE | CR_MASTER | CR_MANUAL | CR_INHIBIT |
		(lo & SPI_GIO_CPOL ? CR_CPOL : 0) | (lo & SPI_GIO_CPHA ? CR_CPHA : 0);
	rd->mem[M_SSR] = lo & SPI_GIO_NO_CS ? 0xFFFFFFFFUL : 0xFFFFFFFFUL ^ 1UL << rd->cur_cs;
	rd->mem[M_RXN] = rd->mem[M_TXN] = 0;
	rd->held_lo = lo;
	rd->held_hz = params->offset_hi;
	return UDI_OK;
}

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
dequeue(cs_t *cs)
{
	udi_gio_xfer_cb_t *cb = cs->q[cs->q_head];

	cs->q_head = (udi_ubit8_t)((cs->q_head + 1) % SPI_GIO_QUEUE);
	cs->q_n--;
	return cb;
}

static void
io(rdata_t *rd, int what, udi_index_t label)
{
	udi_assert(rd->io == IO_NONE);
	rd->io = what;
	udi_pio_trans(io_done, rd->io_gcb, rd->regs, label, NULL, rd->mem);
}

/* ---- the timer ----------------------------------------------------------------- */

static void fail(rdata_t *rd, udi_status_t st);
static void service(rdata_t *rd);

static void
expired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	rd->expired = TRUE;
	if (rd->io == IO_NONE)
		service(rd);
}

static void
stop_timer(rdata_t *rd)
{
	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = FALSE;
}

static void
start_timer(rdata_t *rd, udi_ubit32_t us)
{
	udi_time_t t;

	stop_timer(rd);
	t.seconds = us / 1000000UL;
	t.nanoseconds = us % 1000000UL * 1000;
	rd->timer_on = TRUE;
	udi_timer_start(expired, rd->timer_gcb, t);
}

/* Look again when an interrupt should long have come, or without one when the
 * burst should be over. */
static void
watch(rdata_t *rd)
{
	udi_ubit32_t us = wire_us(rd, rd->mem[M_RXN] - rd->mem[M_TXN]);

	if (!rd->timer_on)
		start_timer(rd, rd->intr_attached ? 2 * us + 1000 : us + 20);
}

/* ---- a transfer ----------------------------------------------------------------- */

/* The bus is free, or held. */
static void
finish(rdata_t *rd)
{
	rd->hw = HW_IDLE;
	rd->cancel = FALSE;
	answer(rd, rd->result);
	next(rd);
}

static void
end_transfer(rdata_t *rd)
{
	stop_timer(rd);
	rd->result = UDI_OK;
	rd->held = rd->keep;
	if (!rd->keep)
		io(rd, IO_DESELECT, L_DESELECT);
	else
		finish(rd);
}

static void
service(rdata_t *rd)
{
	rd->by_timer = rd->expired;
	rd->event = rd->expired = FALSE;
	io(rd, IO_SERVICE, L_SERVICE);
}

static void
next_chunk(rdata_t *rd)
{
	udi_ubit32_t n = rd->len - rd->done;

	if (n == 0) {
		end_transfer(rd);
		return;
	}
	if (n > CHUNK)
		n = CHUNK;
	rd->part = n;
	udi_buf_read(rd->cur->data_buf, rd->done, n, DATA(rd));
	/* What arrives goes where it was sent from: it cannot overtake. */
	rd->mem[M_TXP] = rd->mem[M_RXP] = DATA_AT;
	rd->mem[M_TXN] = rd->mem[M_RXN] = n;
	rd->rx_left = n;
	rd->strikes = 0;
	rd->expired = FALSE;
	service(rd);
}

/* The client of cur_cs is gone, and with it its transfer and its hold. */
static void
drop(rdata_t *rd)
{
	answer(rd, UDI_STAT_TERMINATED);
	if (rd->hw == HW_RUN) {
		rd->cancel = TRUE;			/* see io_done() */
		if (rd->io == IO_NONE)
			fail(rd, UDI_STAT_TERMINATED);
	} else if (rd->hw == HW_IDLE && rd->held) {
		rd->hw = HW_RUN;
		rd->keep = FALSE;
		end_transfer(rd);
	}
}

/* A part of the data, or the limits, is in the client's buffer. */
static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	udi_gio_bind_cb_t *u = rd->child_unbind;

	rd->copying = FALSE;
	rd->cur->data_buf = buf;
	if (u != NULL) {
		rd->child_unbind = NULL;
		drop(rd);
		udi_gio_unbind_ack(u);
		next(rd);
		return;
	}
	if (rd->hw == HW_IDLE) {		/* limits */
		answer(rd, UDI_OK);
		next(rd);
		return;
	}
	rd->done += rd->part;
	next_chunk(rd);
}

static void
copy(rdata_t *rd, const udi_ubit8_t *from, udi_ubit32_t n)
{
	rd->copying = TRUE;
	/* This may call back before it returns: nothing after it. */
	udi_buf_write(copied, UDI_GCB(rd->cur), from, n, rd->cur->data_buf,
		      rd->done, n, rd->path);
}

/* L_SERVICE has run. */
static void
serviced(rdata_t *rd)
{
	udi_ubit32_t left = rd->mem[M_RXN];

	if (rd->mem[M_SR] >> SR_BITS != 0) {
		udi_debug_printf("xilspi: the registers are gone\n");
		fail(rd, UDI_STAT_NOT_RESPONDING);
		return;
	}
	if (rd->mem[M_EVENTS] & INT_MODF) {
		udi_debug_printf("xilspi: another master is on the bus\n");
		fail(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (left == 0) {
		stop_timer(rd);
		copy(rd, DATA(rd), rd->part);
		return;
	}
	if (left != rd->rx_left) {
		rd->rx_left = left;
		rd->strikes = 0;
	} else if (rd->by_timer) {
		if (++rd->strikes >= STRIKES) {
			udi_debug_printf("xilspi: stuck with %u bytes to come\n",
					 (unsigned)left);
			fail(rd, UDI_STAT_TIMEOUT);
			return;
		}
	}
	if (rd->event || rd->expired)
		service(rd);
	else
		watch(rd);
}

/* Give up a transfer. The reset stops it, empties the FIFOs and deselects. */
static void
fail(rdata_t *rd, udi_status_t st)
{
	stop_timer(rd);
	rd->result = st;
	rd->hw = HW_CLEANUP;
	rd->held = FALSE;
	io(rd, IO_ABORT, L_RESET);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	int was = rd->io;

	(void)buf;
	(void)result;
	rd->io = IO_NONE;
	if (rd->hw == HW_RUN && (st != UDI_OK || rd->cancel)) {
		fail(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	switch (was) {
	case IO_START:
		if ((rd->mem[M_SR] & (SR_RX_EMPTY | SR_TX_EMPTY)) !=
		    (SR_RX_EMPTY | SR_TX_EMPTY) || rd->mem[M_SR] >> SR_BITS) {
			udi_debug_printf("xilspi: not idle, status %x\n",
					 (unsigned)rd->mem[M_SR]);
			fail(rd, rd->mem[M_SR] >> SR_BITS ? UDI_STAT_NOT_RESPONDING :
							    UDI_STAT_HW_PROBLEM);
		} else {
			next_chunk(rd);
		}
		return;
	case IO_SERVICE:
		serviced(rd);
		return;
	case IO_ABORT:
		io(rd, IO_DESELECT, L_REARM);
		return;
	case IO_DESELECT:
		finish(rd);
		return;
	default:
		bind_step(rd, was, st);
		return;
	}
}

/* Start the next request if the controller and the driver are free. */
static void
next(rdata_t *rd)
{
	udi_ubit32_t i, n;
	udi_status_t st;

	if (rd->unbind != NULL) {
		teardown(rd);
		return;
	}
	while (rd->running && rd->io == IO_NONE && rd->hw == HW_IDLE &&
	       !rd->copying && rd->cur == NULL) {
		/* whoever holds the bus, or the others in turn */
		for (i = rd->held ? 0 : 1; i <= rd->n_cs; i++) {
			n = (rd->cur_cs + i) % rd->n_cs;
			if (rd->cs[n].q_n > 0 || rd->held)
				break;
		}
		if (i > rd->n_cs || rd->cs[n].q_n == 0)
			return;
		rd->cur_cs = n;
		rd->cur = dequeue(&rd->cs[n]);
		if (rd->cur->op == SPI_GIO_OP_LIMITS) {
			if (rd->cur->data_buf == NULL ||
			    rd->cur->data_buf->buf_size != SPI_LIMITS_SIZE) {
				answer(rd, UDI_STAT_NOT_UNDERSTOOD);
				continue;
			}
			limits(rd, n);
			rd->done = 0;
			copy(rd, rd->limits, SPI_LIMITS_SIZE);
			return;
		}
		st = rd->cur->op == SPI_GIO_OP_XFER ? prepare(rd) :
						      UDI_STAT_NOT_SUPPORTED;
		if (st != UDI_OK) {
			answer(rd, st);
			continue;
		}
		rd->hw = HW_RUN;
		io(rd, IO_START, L_START);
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

	(void)flags;
	rd->n_intr++;
	udi_intr_event_rdy(cb);
	/* It may be late: then everything is done already, or a new chunk
	 * gets an extra look. */
	if (rd->hw != HW_RUN || rd->io == IO_START || rd->io == IO_DESELECT ||
	    rd->copying)
		return;
	rd->event = TRUE;
	if (rd->io == IO_NONE)
		service(rd);
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("xilspi: bind failed: %s\n", why);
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
	io(rd, IO_ID, L_ID);
}

static void got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len);

static void
get_attr(rdata_t *rd)
{
	static const char *const names[] = {
		"plat_reg0_size", "plat_big_endian", "xilinx_spi_bits", "xilinx_spi_hz",
		"spi_num_cs", "spi_cs%u_compatible", "spi_cs%u_max_hz"
	};

	udi_snprintf(rd->attr_name, sizeof rd->attr_name, names[rd->attr],
		     (unsigned)rd->attr_cs);
	udi_instance_attr_get(got_attr, rd->bus_gcb, rd->attr_name, 0,
			      rd->attr_value, sizeof rd->attr_value);
}

static void
got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;
	cs_t *cs = &rd->cs[rd->attr_cs];
	udi_boolean_t number = type == UDI_ATTR_UBIT32 && len == 4;
	udi_ubit32_t value = number ?
		UDI_ATTR32_GET((udi_ubit8_t *)rd->attr_value) : 0;

	switch (rd->attr) {
	case A_SIZE:
		if (number && value < REG_SIZE) {
			bind_fail(rd, "too few registers", UDI_STAT_CANNOT_BIND);
			return;
		}
		break;
	case A_ORDER:
		rd->order = UDI_PIO_STRICTORDER |
			(type == UDI_ATTR_BOOLEAN && len == 1 &&
			 *(udi_ubit8_t *)rd->attr_value ? UDI_PIO_BIG_ENDIAN :
			 UDI_PIO_LITTLE_ENDIAN);
		break;
	case A_BITS:
		if (number && value != 8) {
			bind_fail(rd, "built for other words than bytes",
				  UDI_STAT_CANNOT_BIND);
			return;
		}
		break;
	case A_HZ:
		if (value < 10000 || value > 500000000UL) {
			bind_fail(rd, "SPI clock unknown", UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->hz = value;
		break;
	case A_NUM_CS:
		rd->n_cs = number ? value : 1;
		if (rd->n_cs == 0 || rd->n_cs > MAX_CS) {
			bind_fail(rd, "0 or too many chip selects", UDI_STAT_CANNOT_BIND);
			return;
		}
		break;
	case A_COMPATIBLE:
		if (type == UDI_ATTR_STRING && len > 1 && len <= COMPAT_SIZE) {
			udi_memcpy(cs->compatible, rd->attr_value, len);
			cs->compatible[len - 1] = '\0';
			cs->compat_len = (udi_ubit8_t)len;
		}
		break;
	default:
		cs->max_hz = value;
		rd->attr_cs++;
		rd->attr = A_NUM_CS;		/* round again */
		break;
	}
	if (rd->attr_cs < rd->n_cs || rd->attr <= A_HZ) {
		rd->attr++;
		get_attr(rd);
		return;
	}
	udi_pio_map(regs_mapped, rd->bus_gcb, 0, 0, REG_SIZE, reg_list,
		    NELEM(reg_list), rd->order, 0, 0);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	rd->attr = A_SIZE;
	get_attr(rd);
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
	udi_mem_alloc(got_mem, gcb, MEM_SIZE, UDI_MEM_MOVABLE);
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
bind_done(rdata_t *rd)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	udi_debug_printf("xilspi: %u chip selects, %u Hz, FIFOs of %u\n",
			 (unsigned)rd->n_cs, (unsigned)rd->hz,
			 (unsigned)rd->mem[M_FIFO]);
	rd->running = TRUE;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	bind_done(rd);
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

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_debug_printf("xilspi: no interrupt (status %u), polling\n",
				 (unsigned)st);
		udi_channel_close(rd->intr_channel);
		udi_buf_path_alloc(got_path, rd->bus_gcb);
		return;
	}
	rd->intr_attached = TRUE;
	rd->mem[M_GIE] = 1UL << GIE_BIT;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;	/* the bridge's from now on */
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

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->intr_regs = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, rd);
}

/* A trans list of the bind or the unbind has ended. */
static void
bind_step(rdata_t *rd, int was, udi_status_t st)
{
	if (rd->unbind != NULL) {
		rd->running = rd->changed = FALSE;
		teardown(rd);
		return;
	}
	if (st != UDI_OK) {
		bind_fail(rd, "access failed", UDI_STAT_CANNOT_BIND);
		return;
	}
	switch (was) {
	case IO_ID:
		/* reserved bits, and a FIFO that is both full and empty */
		if (rd->mem[M_SR] >> SR_BITS != 0 || rd->mem[M_CR] >> 10 != 0 ||
		    (rd->mem[M_SR] & (SR_TX_EMPTY | SR_TX_FULL)) ==
		    (SR_TX_EMPTY | SR_TX_FULL)) {
			bind_fail(rd, "not a Xilinx SPI core", UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->changed = TRUE;
		io(rd, IO_INIT, L_INIT);
		return;
	default:				/* IO_INIT */
		/* (bit 5 is on in a core that is no slave) */
		if ((rd->mem[M_SR] & 0x1F) != (SR_RX_EMPTY | SR_TX_EMPTY) ||
		    (rd->mem[M_CR] & (CR_INHIBIT | CR_SPE)) != CR_INHIBIT ||
		    rd->mem[M_FIFO] == 0) {
			bind_fail(rd, "not a Xilinx SPI core", UDI_STAT_CANNOT_BIND);
			return;
		}
		if (!(rd->mem[M_SSR] >> (rd->n_cs - 1) & 1)) {
			bind_fail(rd, "no such chip select", UDI_STAT_CANNOT_BIND);
			return;
		}
		udi_pio_map(intr_mapped, rd->bus_gcb, 0, 0, REG_SIZE, intr_list,
			    NELEM(intr_list), rd->order, 0, 0);
		return;
	}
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
	udi_channel_close(rd->intr_channel);
	teardown(rd);
}

/* Called whenever something ends while an unbind waits. */
static void
teardown(rdata_t *rd)
{
	/* A transfer always ends: the timer sees to that. */
	if (rd->io != IO_NONE || rd->copying || rd->hw != HW_IDLE)
		return;
	if (rd->changed) {
		io(rd, IO_STOP, L_RESET);
		return;
	}
	if (rd->intr_attached) {
		udi_cb_alloc(got_detach, rd->io_gcb, CB_INTR_DETACH,
			     rd->bus_gcb->channel);
		return;
	}
	udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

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
	udi_debug_printf("xilspi: unbound after %u interrupts\n",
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
	chan_t *chan = UDI_GCB(cb)->context;
	rdata_t *rd = chan->rdata;

	if (!rd->running || rd->unbind != NULL || chan->child_ID >= rd->n_cs ||
	    rd->cs[chan->child_ID].bound) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->cs[chan->child_ID].bound = TRUE;
	udi_gio_bind_ack(cb, XFER_MAX, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	chan_t *chan = UDI_GCB(cb)->context;
	rdata_t *rd = chan->rdata;
	cs_t *cs = &rd->cs[chan->child_ID];

	cs->bound = FALSE;
	while (cs->q_n > 0)
		udi_gio_xfer_nak(dequeue(cs), UDI_STAT_TERMINATED);
	if (rd->cur_cs == chan->child_ID) {
		if (rd->copying) {
			rd->child_unbind = cb;		/* copied() goes on */
			return;
		}
		drop(rd);
	}
	udi_gio_unbind_ack(cb);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	chan_t *chan = UDI_GCB(cb)->context;
	rdata_t *rd = chan->rdata;
	cs_t *cs = &rd->cs[chan->child_ID];

	if (!cs->bound || cs->q_n == SPI_GIO_QUEUE) {
		udi_gio_xfer_nak(cb, cs->bound ? UDI_STAT_BUSY : UDI_STAT_TERMINATED);
		return;
	}
	cs->q[(cs->q_head + cs->q_n) % SPI_GIO_QUEUE] = cb;
	cs->q_n++;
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
string_attr(udi_instance_attr_list_t *a, const char *name, const char *value)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, value);
	a->attr_length = udi_strlen(value) + 1;
	a->attr_type = UDI_ATTR_STRING;
}

#define N_ATTRS	4

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	char number[12];
	udi_ubit32_t n = 0;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		break;
	case UDI_ENUMERATE_NEXT:
		n = cb->child_ID + 1;
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the children never change */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	if (!rd->running || n >= rd->n_cs) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	udi_snprintf(number, sizeof number, "%u", (unsigned)n);
	string_attr(&a[0], "gio_type", SPI_GIO_TYPE);
	string_attr(&a[1], "address_locator", number);
	udi_strcpy(a[2].attr_name, "spi_cs");
	UDI_ATTR32_SET(a[2].attr_value, n);
	a[2].attr_length = 4;
	a[2].attr_type = UDI_ATTR_UBIT32;
	cb->attr_valid_length = 3;
	if (rd->cs[n].compat_len != 0) {
		string_attr(&a[3], "compatible", rd->cs[n].compatible);
		cb->attr_valid_length = 4;
	}
	cb->child_ID = n;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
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
	&mgmt_ops, op_flags, 0, N_ATTRS, sizeof (rdata_t), 0, 0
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
