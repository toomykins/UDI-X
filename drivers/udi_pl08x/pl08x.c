/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_pl08x/pl08x.c -- UDI driver for Arm's PrimeCell DMA controllers
 * PL080 (8 channels) and PL081 (2 channels), for copies in memory. A udi_gio
 * provider, see pl08x_gio.h and PROVENANCE.md. One region, strict C90.
 *
 * A request takes a channel and keeps it to its end. It is cut into parts. A
 * part is a chain of up to ITEMS items, each of bytes, halfwords or words, and
 * one interrupt. The items lie in the channel's page of DMA memory. What
 * comes from or goes to a client's buffer passes through the rest of that page.
 *
 * All register access is serialized: pump() looks for the next thing to do and
 * everything that ends calls it. While a channel works a timer looks four times
 * a second. It finds parts whose interrupt was lost and ends those that make no
 * progress. A channel is stopped before its request is answered. One that does
 * not stop is left alone, with its page, until it has.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "pl08x_gio.h"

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

#define MAX_CHANNELS	8

/* Registers */
#define R_INT_TC	0x004
#define R_TC_CLEAR	0x008
#define R_INT_ERR	0x00C
#define R_ERR_CLEAR	0x010
#define R_RAW_TC	0x014
#define R_RAW_ERR	0x018
#define R_ENABLED	0x01C
#define R_CONFIG	0x030
#define  CONFIG_ON	0x0001		/* and both buses little-endian */
#define  CONFIG_BITS	0x0007		/* the others are undefined */
#define R_CHANNEL(n)	(0x100 + 0x20 * (udi_ubit32_t)(n))
#define  CH_CONTROL	0x0C		/* after source, destination and link */
#define   CTL_IRQ	0x80000000UL	/* at the end of this item */
#define   CTL_PRIV	0x10000000UL	/* privileged accesses */
#define   CTL_INCR	0x0C000000UL	/* both addresses */
#define   CTL_MEM_AHB2	0x03000000UL	/* both through bus master 2 */
#define   CTL_WIDTH(n)	((udi_ubit32_t)(n) << 21 | (udi_ubit32_t)(n) << 18)
/* Bursts of 4, the depth of a channel's FIFO in words */
#define   CTL_BURST	0x00009000UL
#define   UNITS_MAX	4092		/* of 4095: whole bursts */
#define  CH_CONFIG	0x10
#define   CH_GO		0xC001		/* memory to memory, both interrupts */
#define R_ID0		0xFE0
#define R_CELL0		0xFF0
#define REGS_SIZE	0x1000

#define ID_MASK		0x000FFFFFUL	/* the rest is the revision */
#define ID_PL080	0x00041080UL
#define ID_PL081	0x00041081UL
#define CELL_ID		0xB105F00DUL

#define PAGE_SIZE	4096
#define ITEMS		16
#define ITEM_SIZE	16
#define DATA_AT		(ITEMS * ITEM_SIZE)
/* 4 less, as the data starts at the same place in a word as in the window */
#define DATA_MAX	(PAGE_SIZE - DATA_AT - 4)

/* An event that finds no control block is lost, with the reasons in it. Each
 * channel can have one event on the way to the driver, and one on the way back. */
#define EVENT_CBS	(2 * MAX_CHANNELS)
#define EVENTS_MIN	2		/* the bridge starts with these */
#define TICK_NS		250000000UL
/* Ticks without the end of any part, and ticks for one part. Channels have
 * fixed priorities, so one may have to wait long for the others. */
#define QUIET_TICKS	5
#define PART_TICKS	40
#define DRAIN_TICKS	12		/* for a channel that does not stop */
#define MAX_LOOKS	8
/* Ticks until a channel that is off without a reason has failed. The handler
 * of the interrupt may have taken the reason, and its event is on the way. */
#define OFF_TICKS	2

/* ---- PIO ------------------------------------------------------------------- */

/* words of the trans memory */
#define M_BIT		0	/* in: the channel */
#define M_BASE		1
#define M_FIRST		2	/* in: 4 words, the first item */
#define M_CONFIG	6	/* out */
#define M_ENABLED	7
#define M_TC		8
#define M_ERR		9
#define M_ID		10
#define M_CELL		11
#define M_WORDS		12

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define AND(rd, rs)	{ UDI_PIO_AND + (rd), B4, (rs) }
#define OR(rd, rs)	{ UDI_PIO_OR + (rd), B4, (rs) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* to the register whose offset is in at */
#define OUT_AT(r, at)	{ UDI_PIO_OUT_IND + (r), B4, (at) }
/* register <- word, word <- register */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
/* The next word of the first item goes to the next register. */
#define PUT(n)		LOAD(R3, M_FIRST + (n)), OUT_AT(R3, R1), ADDI(R1, 4)
/* four ID registers of 8 bits as one number */
#define ID_BYTE(reg)	SHL(R0, 8), IN(R1, reg), ANDI(R1, 0xFF), OR(R0, R1)
#define ID_WORD(reg)	IMM(R0, 0), ID_BYTE((reg) + 12), ID_BYTE((reg) + 8), \
			ID_BYTE((reg) + 4), ID_BYTE(reg)

#define L_PROBE		1
#define L_ON		2
#define L_START		3	/* 1: the channel is not free */
#define L_CHECK		4
#define L_STOP		5	/* 1: it still runs */
#define L_OFF		6

static udi_pio_trans_t reg_list[] = {
	LABEL(L_PROBE),
	ID_WORD(R_ID0), STORE(M_ID, R0),
	ID_WORD(R_CELL0), STORE(M_CELL, R0),
	IN(R0, R_ENABLED), STORE(M_ENABLED, R0),
	ENDI(0),

	LABEL(L_ON),
	IMM(R0, 0xFF), OUT(R0, R_TC_CLEAR), OUT(R0, R_ERR_CLEAR),
	IMM(R0, CONFIG_ON), OUT(R0, R_CONFIG),
	ENDI(0),

	LABEL(L_START),
	LOAD(R2, M_BIT),
	IN(R0, R_ENABLED), AND(R0, R2), SKIPZ(R0), ENDI(1),
	OUT(R2, R_TC_CLEAR), OUT(R2, R_ERR_CLEAR),
	IMM(R5, CONFIG_ON), OUT(R5, R_CONFIG),
	LOAD(R1, M_BASE), PUT(0), PUT(1), PUT(2), PUT(3),
	IMM(R0, CH_GO), OUT_AT(R0, R1),
	/* The same value once more. Hardware does not care, but QEMU 8.2 only
	 * updates its interrupt lines on writes to registers below 0x100, and
	 * the write above did the whole transfer. */
	OUT(R5, R_CONFIG),
	ENDI(0),

	LABEL(L_CHECK),
	IN(R0, R_CONFIG), STORE(M_CONFIG, R0),
	/* First this: a channel that has ended has its reason in the others, or
	 * in an event on its way. */
	IN(R0, R_ENABLED), STORE(M_ENABLED, R0),
	IN(R0, R_RAW_TC), ANDI(R0, 0xFF), OUT(R0, R_TC_CLEAR), STORE(M_TC, R0),
	IN(R0, R_RAW_ERR), ANDI(R0, 0xFF), OUT(R0, R_ERR_CLEAR), STORE(M_ERR, R0),
	ENDI(0),

	LABEL(L_STOP),
	LOAD(R2, M_BIT),
	LOAD(R1, M_BASE), ADDI(R1, CH_CONFIG), IMM(R0, 0), OUT_AT(R0, R1),
	IMM(R5, 10),				/* it may be in a burst */
	LABEL(20),
	IN(R0, R_ENABLED), AND(R0, R2), SKIPNZ(R0), BR(21),
	{ UDI_PIO_DELAY, 0, 1 },
	ADDI(R5, 0xFFFF),			/* minus 1 */
	SKIPZ(R5), BR(20),
	ENDI(1),
	LABEL(21),
	OUT(R2, R_TC_CLEAR), OUT(R2, R_ERR_CLEAR),
	ENDI(0),

	LABEL(L_OFF),
	IMM(R0, 0), OUT(R0, R_CONFIG),
	IMM(R0, 0xFF), OUT(R0, R_TC_CLEAR), OUT(R0, R_ERR_CLEAR),
	ENDI(0)
};

/* Interrupt preprocessing. It takes the reasons away and returns them: ends of
 * parts in bits 0 to 7, errors in bits 8 to 15. A controller that is gone reads
 * as ones and is not in the configuration that this driver gave it. */
#define INTR_LIST(channels) {						\
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */	\
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },		\
	ENDI(0),							\
	LABEL(1), LABEL(2), LABEL(3),					\
	IN(R0, R_CONFIG), ANDI(R0, CONFIG_BITS), ADDI(R0, 0xFFFF),	\
	SKIPZ(R0), BR(9),						\
	IN(R2, R_INT_TC), ANDI(R2, channels), OUT(R2, R_TC_CLEAR),	\
	IN(R3, R_INT_ERR), ANDI(R3, channels), OUT(R3, R_ERR_CLEAR),	\
	SHL(R3, 8), OR(R2, R3),						\
	SKIPNZ(R2), BR(9),						\
	{ UDI_PIO_END, B2, R2 },					\
	LABEL(9),							\
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),			\
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },		\
	ENDI(0)								\
}
static udi_pio_trans_t intr_list_pl080[] = INTR_LIST(0xFF);
static udi_pio_trans_t intr_list_pl081[] = INTR_LIST(0x03);

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

enum channel_state {
	FREE,
	OUTWARD,		/* in udi_dma_sync() before the start */
	READY,			/* waits for its registers */
	RUNNING,
	INWARD,			/* in udi_dma_sync() after the end */
	FILLING,		/* the request is in udi_buf_write() */
	STUCK			/* does not stop. It has no request */
};

typedef struct {
	struct rdata	*rd;
	udi_ubit32_t	number;
	udi_cb_t	*gcb;		/* for udi_dma_sync() */
	udi_dma_handle_t dmah;
	udi_ubit8_t	*page;
	udi_ubit32_t	page_bus;

	enum channel_state state;
	udi_boolean_t	stop;		/* RUNNING or STUCK: stop it next */
	udi_gio_xfer_cb_t *req;
	udi_status_t	end;		/* not UDI_OK: answer with this, soon */
	udi_ubit32_t	from, to, len, done;	/* offsets in the window */
	udi_ubit32_t	part, data;	/* its size, and where it is in the page */
	udi_ubit32_t	first[4];	/* its first item */
	udi_ubit8_t	quiet, age;	/* ticks */
	udi_ubit8_t	looks;		/* that found it between done and disabled */
	udi_ubit8_t	off;		/* ticks that found it off without a reason */
} channel_t;

/* the trans list that is running */
enum { IO_NONE, IO_PROBE, IO_ON, IO_START, IO_CHECK, IO_STOP, IO_OFF };

/* the attributes read at bind */
enum { A_SIZE, A_NIRQ, A_WINDOW, A_WINDOW_SIZE, A_AHB2, A_COUNT };

typedef struct rdata {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_ubit32_t	*mem;
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_boolean_t	on;		/* the controller is ours */

	int		attr;		/* A_xxx */
	udi_ubit8_t	attr_value[8];
	udi_ubit32_t	window, window_size;
	udi_ubit32_t	control;	/* what all items have */
	udi_ubit32_t	n_channels;
	udi_ubit32_t	step;		/* the channel to allocate */
	channel_t	channel[MAX_CHANNELS];

	int		io;
	channel_t	*io_channel;	/* IO_START, IO_STOP */
	udi_boolean_t	pumping, again;
	udi_boolean_t	look;		/* L_CHECK is due */
	udi_boolean_t	timer_on, ticked;
	udi_ubit32_t	tc, err;	/* reasons not dealt with yet */

	udi_boolean_t	running;	/* bound, takes requests */
	udi_boolean_t	child_bound;
	udi_gio_xfer_cb_t *q[PL08X_GIO_QUEUE];
	udi_ubit8_t	q_head, q_n;
	udi_gio_bind_cb_t *child_unbind;

	udi_mgmt_cb_t	*unbind;
	udi_ubit8_t	drained;
	udi_ubit32_t	n_intr;
} rdata_t;

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} child_t;

static void pump(rdata_t *rd);
static void bind_next(rdata_t *rd);
static void bind_fail(rdata_t *rd, const char *why, udi_status_t st);
static void probed(rdata_t *rd, udi_status_t st);
static void teardown(rdata_t *rd);
static void switched_off(rdata_t *rd);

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

/* ---- a request in its channel ---------------------------------------------------- */

/* The channel is idle. Answer its request, if there still is one. */
static void
finish(channel_t *c, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = c->req;

	c->state = FREE;
	c->stop = FALSE;
	c->req = NULL;
	if (cb == NULL)
		return;
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
}

/* Describe a copy of n bytes, or of as many as fit in the items. A chain is read
 * through bus master 1. If only master 2 reaches the memory, there is none: each
 * part has a single item, which goes to the registers. (Bit 0 of the link would
 * select master 2, but QEMU takes it for a part of the address.) */
static udi_ubit32_t
make_items(channel_t *c, udi_ubit32_t from, udi_ubit32_t to, udi_ubit32_t n)
{
	udi_ubit32_t item[4], left = n, units, bytes, i, k;
	udi_ubit32_t size = (from ^ to) & 1 ? 0 : (from ^ to) & 2 ? 1 : 2;
	udi_ubit32_t mask = (1UL << size) - 1, width;
	udi_ubit32_t items = c->rd->control & CTL_MEM_AHB2 ? 1 : ITEMS;

	for (i = 0; left != 0 && i < items; i++) {
		if ((to & mask) != 0 || left <= mask) {
			/* single bytes up to the next unit, or the last ones */
			width = 0;
			units = mask + 1 - (to & mask);
			if (units > left)
				units = left;
		} else {
			width = size;
			units = left >> size;
			if (units > UNITS_MAX)
				units = UNITS_MAX;
		}
		bytes = units << width;
		left -= bytes;
		item[0] = from;
		item[1] = to;
		item[2] = 0;
		item[3] = c->rd->control | CTL_WIDTH(width) | units;
		if (left != 0 && i + 1 < items)
			item[2] = c->page_bus + (i + 1) * ITEM_SIZE;
		else
			item[3] |= CTL_IRQ;
		for (k = 0; k < 4; k++)
			if (i == 0)
				c->first[k] = item[k];
			else
				put32(c->page + i * ITEM_SIZE + k * 4, item[k]);
		from += bytes;
		to += bytes;
	}
	return n - left;
}

static void
synced_outward(udi_cb_t *gcb)
{
	channel_t *c = gcb->context;

	c->state = READY;
	if (c->end != UDI_OK)		/* ended early meanwhile */
		finish(c, c->end);
	pump(c->rd);
}

/* Prepare the next part of the request. */
static void
prepare(channel_t *c)
{
	udi_ubit32_t from = c->rd->window + c->from + c->done;
	udi_ubit32_t to = c->rd->window + c->to + c->done;
	udi_ubit32_t n = c->len - c->done, sync = DATA_AT;

	if (c->req->op != PL08X_GIO_OP_COPY) {
		if (n > DATA_MAX)
			n = DATA_MAX;
		c->data = DATA_AT + (to & 3);
		if (c->req->op == UDI_GIO_OP_WRITE) {
			udi_buf_read(c->req->data_buf, c->done, n, c->page + c->data);
			from = c->page_bus + c->data;
			sync = c->data + n;
		} else
			to = c->page_bus + c->data;
	}
	c->part = make_items(c, from, to, n);
	c->state = OUTWARD;
	udi_dma_sync(synced_outward, c->gcb, c->dmah, 0, sync, UDI_DMA_OUT);
}

/* A part is complete, with its data where it belongs. */
static void
advance(channel_t *c)
{
	c->done += c->part;
	if (c->end != UDI_OK)
		finish(c, c->end);
	else if (c->done < c->len)
		prepare(c);
	else
		finish(c, UDI_OK);
}

static void
filled(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((child_t *)gcb->context)->rdata;
	channel_t *c = rd->channel;

	while (c->req == NULL || UDI_GCB(c->req) != gcb)
		c++;
	c->req->data_buf = buf;
	advance(c);
	pump(rd);
}

static void
synced_inward(udi_cb_t *gcb)
{
	channel_t *c = gcb->context;

	c->state = FILLING;
	udi_buf_write(filled, UDI_GCB(c->req), c->page + c->data, c->part,
		      c->req->data_buf, c->done, c->part, c->rd->path);
}

/* The channel has done a part without an error. */
static void
part_done(channel_t *c)
{
	if (c->req->op != UDI_GIO_OP_READ) {
		advance(c);
		return;
	}
	c->state = INWARD;
	udi_dma_sync(synced_inward, c->gcb, c->dmah, c->data, c->part, UDI_DMA_IN);
}

/* End a request early, as soon as nothing uses its memory. */
static void
end_early(channel_t *c, udi_status_t st)
{
	if (c->req == NULL)
		return;
	if (c->end == UDI_OK)
		c->end = st;
	if (c->state == READY)
		finish(c, c->end);
	else if (c->state == RUNNING)
		c->stop = TRUE;
	/* The others are in a service call and look at end after it. */
}

static udi_gio_xfer_cb_t *
dequeue(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->q[rd->q_head];

	rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % PL08X_GIO_QUEUE);
	rd->q_n--;
	return cb;
}

/* Give waiting requests to free channels. The last channels have the lowest
 * priority, and those of the PL080 leave the bus to others now and then: Arm
 * recommends them for copies in memory. */
static void
feed(rdata_t *rd)
{
	udi_ubit8_t words[PL08X_GIO_COPY_SIZE];
	udi_ubit32_t i;
	channel_t *c;

	for (i = rd->n_channels; i-- > 0 && rd->q_n > 0; ) {
		c = &rd->channel[i];
		if (c->state != FREE)
			continue;
		c->req = dequeue(rd);
		c->end = UDI_OK;
		c->done = 0;
		if (c->req->op == PL08X_GIO_OP_COPY) {
			udi_buf_read(c->req->data_buf, 0, sizeof words, words);
			c->from = get32(words);
			c->to = get32(words + 4);
			c->len = get32(words + 8);
		} else {
			c->from = c->to = ((udi_gio_rw_params_t *)
					   c->req->tr_params)->offset_lo;
			c->len = (udi_ubit32_t)c->req->data_buf->buf_size;
		}
		prepare(c);
	}
}

/* ---- the registers --------------------------------------------------------------- */

static void
tick(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t i;

	rd->timer_on = FALSE;
	rd->look = rd->ticked = TRUE;
	for (i = 0; i < rd->n_channels; i++)
		if (rd->channel[i].state == STUCK)
			rd->channel[i].stop = TRUE;
	if (rd->unbind != NULL)
		rd->drained++;
	pump(rd);
}

/* L_CHECK has read what the controller did. */
static void
checked(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t enabled = rd->mem[M_ENABLED], bit, i;
	udi_boolean_t ticked = rd->ticked, progress = FALSE;
	channel_t *c;

	rd->ticked = FALSE;
	if (st != UDI_OK || (rd->mem[M_CONFIG] & CONFIG_BITS) != CONFIG_ON) {
		udi_debug_printf("pl08x: gone or reset, configuration %x\n",
				 (unsigned)rd->mem[M_CONFIG]);
		for (i = 0; i < rd->n_channels; i++)
			if (rd->channel[i].state == RUNNING)
				end_early(&rd->channel[i], UDI_STAT_NOT_RESPONDING);
		return;
	}
	rd->tc |= rd->mem[M_TC];
	rd->err |= rd->mem[M_ERR];
	for (i = 0; i < rd->n_channels; i++) {
		c = &rd->channel[i];
		bit = 1UL << i;
		if (c->state != RUNNING || c->stop)
			continue;
		if (rd->err & bit) {
			udi_debug_printf("pl08x: channel %u: bus error\n", (unsigned)i);
			end_early(c, UDI_STAT_HW_PROBLEM);
		} else if (enabled & bit) {
			/* It may have ended since ENABLED was read, and its
			 * interrupt has just been cleared. */
			if ((rd->tc & bit) && c->looks < MAX_LOOKS) {
				c->looks++;
				rd->look = TRUE;
			}
			if (ticked) {
				c->quiet++;
				c->age++;
			}
		} else if (rd->tc & bit) {
			progress = TRUE;
			part_done(c);
		} else if (ticked && ++c->off >= OFF_TICKS) {
			udi_debug_printf("pl08x: channel %u stopped early\n",
					 (unsigned)i);
			end_early(c, UDI_STAT_HW_PROBLEM);
		}
	}
	for (i = 0; i < rd->n_channels; i++) {
		c = &rd->channel[i];
		if (progress)
			c->quiet = 0;
		if (c->state == RUNNING && !c->stop &&
		    (c->quiet >= QUIET_TICKS || c->age >= PART_TICKS)) {
			udi_debug_printf("pl08x: channel %u timed out\n", (unsigned)i);
			end_early(c, UDI_STAT_TIMEOUT);
		}
	}
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	channel_t *c = rd->io_channel;
	int was = rd->io;
	udi_boolean_t pumping;

	(void)buf;
	rd->io = IO_NONE;
	switch (was) {
	case IO_PROBE:
		probed(rd, st);
		return;
	case IO_ON:
		bind_next(rd);
		return;
	case IO_OFF:
		switched_off(rd);
		return;
	case IO_START:
		if (st != UDI_OK || result != 0)
			end_early(c, UDI_STAT_HW_PROBLEM);
		break;
	case IO_CHECK:
		/* What it starts may call back at once. No other list may run,
		 * and change what it looks at, before it has seen all channels. */
		pumping = rd->pumping;
		rd->pumping = TRUE;
		checked(rd, st);
		rd->pumping = pumping;
		break;
	default:				/* IO_STOP */
		st = st != UDI_OK || result != 0 ? UDI_STAT_HW_PROBLEM : UDI_OK;
		if (st == UDI_OK && c->state == STUCK)
			udi_debug_printf("pl08x: channel %u has stopped after all\n",
					 (unsigned)c->number);
		else if (st != UDI_OK && c->state != STUCK)
			udi_debug_printf("pl08x: channel %u does not stop\n",
					 (unsigned)c->number);
		finish(c, c->end);
		if (st != UDI_OK)
			c->state = STUCK;
		break;
	}
	pump(rd);
}

static void
io(rdata_t *rd, int what, udi_index_t label, channel_t *c)
{
	udi_assert(rd->io == IO_NONE);
	rd->io = what;
	rd->io_channel = c;
	if (c != NULL) {
		rd->mem[M_BIT] = 1UL << c->number;
		rd->mem[M_BASE] = R_CHANNEL(c->number);
	}
	udi_pio_trans(io_done, rd->io_gcb, rd->regs, label, NULL, rd->mem);
}

/* Start what the registers are needed for next. */
static void
next_io(rdata_t *rd)
{
	channel_t *c, *ready = NULL;
	udi_ubit32_t i, k;

	for (i = 0; i < rd->n_channels; i++) {
		c = &rd->channel[i];
		if (c->stop) {
			c->stop = FALSE;
			io(rd, IO_STOP, L_STOP, c);
			return;
		}
		if (c->state == READY)
			ready = c;
	}
	if (rd->look) {
		rd->look = FALSE;
		io(rd, IO_CHECK, L_CHECK, NULL);
	} else if (ready != NULL) {
		for (k = 0; k < 4; k++)
			rd->mem[M_FIRST + k] = ready->first[k];
		ready->state = RUNNING;
		ready->quiet = ready->age = ready->looks = ready->off = 0;
		/* L_START clears the same in the registers. */
		rd->tc &= ~(1UL << ready->number);
		rd->err &= ~(1UL << ready->number);
		io(rd, IO_START, L_START, ready);
	}
}

/* Service calls may call back at once. So whoever comes here while it already
 * runs only asks for another round. */
static void
pump(rdata_t *rd)
{
	udi_gio_bind_cb_t *child = rd->child_unbind;
	udi_boolean_t requests = FALSE, active = FALSE;
	udi_time_t t;
	udi_ubit32_t i;

	rd->again = TRUE;
	if (rd->pumping || !rd->running)
		return;
	rd->pumping = TRUE;
	while (rd->again) {
		rd->again = FALSE;
		feed(rd);
		if (rd->io == IO_NONE)
			next_io(rd);
	}
	rd->pumping = FALSE;

	for (i = 0; i < rd->n_channels; i++) {
		if (rd->channel[i].req != NULL)
			requests = TRUE;
		if (rd->channel[i].state == RUNNING || rd->channel[i].state == STUCK)
			active = TRUE;
	}
	if (active && !rd->timer_on) {
		t.seconds = 0;
		t.nanoseconds = TICK_NS;
		rd->timer_on = TRUE;
		udi_timer_start(tick, rd->timer_gcb, t);
	}
	if (child != NULL && !requests) {
		rd->child_unbind = NULL;
		udi_gio_unbind_ack(child);
	}
	if (rd->unbind != NULL && rd->io == IO_NONE &&
	    (!active || rd->drained >= DRAIN_TICKS))
		teardown(rd);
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
	rd->tc |= cb->intr_result & 0xFF;
	rd->err |= cb->intr_result >> 8;
	rd->look = TRUE;
	udi_intr_event_rdy(cb);
	pump(rd);
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("pl08x: bind failed: %s\n", why);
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

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->regs = h;
	io(rd, IO_PROBE, L_PROBE, NULL);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_pio_map(regs_mapped, gcb, 0, 0, REGS_SIZE, reg_list, NELEM(reg_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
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
	udi_mem_alloc(got_mem, gcb, M_WORDS * 4, UDI_MEM_MOVABLE);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
got_constraints(udi_cb_t *gcb, udi_dma_constraints_t constraints, udi_status_t st)
{
	rdata_t *rd = gcb->context;

	if (st != UDI_OK) {
		bind_fail(rd, "DMA constraints refused", st);
		return;
	}
	rd->constraints = constraints;
	udi_buf_path_alloc(got_path, gcb);
}

static void got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len);

static void
get_attr(rdata_t *rd)
{
	static const char *const names[] = {
		"plat_reg0_size", "plat_nirq", "plat_reg1_base", "plat_reg1_size",
		"pl08x_mem_ahb2"
	};

	udi_instance_attr_get(got_attr, rd->bus_gcb, names[rd->attr], 0,
			      rd->attr_value, sizeof rd->attr_value);
}

static void
got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 4 },	/* of the items */
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED }
	};
	rdata_t *rd = gcb->context;
	const udi_ubit8_t *v = rd->attr_value;
	udi_ubit32_t value = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(v) : 0;
	const char *why = NULL;

	switch (rd->attr) {
	case A_SIZE:
		if (value != 0 && value < REGS_SIZE)
			why = "too few registers";
		break;
	case A_NIRQ:
		if (value == 0)
			why = "no interrupt";
		break;
	case A_WINDOW:
		if (type != UDI_ATTR_ARRAY8 || len != 8)
			why = "no window of memory";
		else if (UDI_ATTR32_GET(v + 4) != 0)
			why = "the window is beyond 4 GiB";
		else
			rd->window = UDI_ATTR32_GET(v);
		break;
	case A_WINDOW_SIZE:
		if (value == 0)
			why = "no window of memory";
		else if (value - 1 > 0xFFFFFFFFUL - rd->window)
			why = "the window is beyond 4 GiB";
		rd->window_size = value;
		break;
	default:
		rd->control = CTL_PRIV | CTL_INCR | CTL_BURST;
		if (type == UDI_ATTR_BOOLEAN && len >= 1 && v[0] != 0)
			rd->control |= CTL_MEM_AHB2;
		break;
	}
	if (why != NULL)
		bind_fail(rd, why, UDI_STAT_CANNOT_BIND);
	else if (++rd->attr < A_COUNT)
		get_attr(rd);
	else
		udi_dma_constraints_attr_set(got_constraints, gcb, rd->constraints,
					     attrs, NELEM(attrs), 0);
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
	rd->attr = A_SIZE;
	get_attr(rd);
}

/* ... after L_PROBE, each channel ... */

static void
got_page(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	 udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;
	channel_t *c = &rd->channel[rd->step];

	(void)gap;
	(void)must_swap;			/* only bytes go in the page */
	if (mem == NULL) {
		bind_fail(rd, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	c->page = mem;
	c->dmah = h;
	if (!single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < PAGE_SIZE ||
	    (sg->scgth_elements.el32p[0].block_busaddr & 15) != 0) {
		bind_fail(rd, "DMA memory in pieces", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	c->page_bus = sg->scgth_elements.el32p[0].block_busaddr;
	rd->step++;
	bind_next(rd);
}

static void
got_channel_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	channel_t *c = &rd->channel[rd->step];

	new_cb->context = c;
	c->rd = rd;
	c->number = rd->step;
	c->gcb = new_cb;
	udi_dma_mem_alloc(got_page, gcb, rd->constraints, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_NEVERSWAP, 1, PAGE_SIZE, 0);
}

static void
probed(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t id = rd->mem[M_ID] & ID_MASK;

	if (st != UDI_OK || rd->mem[M_CELL] != CELL_ID ||
	    (id != ID_PL080 && id != ID_PL081)) {
		bind_fail(rd, "no PL080 or PL081", UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->n_channels = id == ID_PL080 ? 8 : 2;
	if (id == ID_PL081)
		rd->control &= ~CTL_MEM_AHB2;	/* it has one bus master */
	if (rd->mem[M_ENABLED] & ((1UL << rd->n_channels) - 1)) {
		rd->n_channels = 0;
		bind_fail(rd, "somebody else uses it", UDI_STAT_CANNOT_BIND);
		return;
	}
	bind_next(rd);
}

/* ... and the interrupt */

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_channel_event_cb_t *cb = rd->bound_cb;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_event_cbs < EVENT_CBS) {
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, rd->intr_channel);
		return;
	}
	rd->running = TRUE;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (st != UDI_OK)
		rd->intr_regs = cb->preprocessing_handle;	/* still ours */
	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		bind_fail(rd, "interrupt refused", st);
		return;
	}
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
	a->min_event_pend = EVENTS_MIN;
	a->preprocessing_handle = rd->intr_regs;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_intr_attach_req(a);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->intr_channel = channel;
	udi_cb_alloc(got_attach, gcb, CB_INTR_ATTACH, gcb->channel);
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

/* A channel, or the controller, is ready: go on with the next. */
static void
bind_next(rdata_t *rd)
{
	if (rd->step < rd->n_channels)
		udi_cb_alloc(got_channel_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
	else if (!rd->on) {
		rd->on = TRUE;
		io(rd, IO_ON, L_ON, NULL);
	} else if (rd->n_channels == 8)
		udi_pio_map(intr_mapped, rd->bus_gcb, 0, 0, REGS_SIZE,
			    intr_list_pl080, NELEM(intr_list_pl080),
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
	else
		udi_pio_map(intr_mapped, rd->bus_gcb, 0, 0, REGS_SIZE,
			    intr_list_pl081, NELEM(intr_list_pl081),
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

/* ---- unbind ---------------------------------------------------------------------------------- */

static void
got_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = rd;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
switched_off(rdata_t *rd)
{
	if (rd->intr_attached)
		udi_cb_alloc(got_detach, rd->bus_gcb, CB_INTR_DETACH,
			     rd->bus_gcb->channel);
	else
		udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

/* No channel works, or one is given up. */
static void
teardown(rdata_t *rd)
{
	rd->running = FALSE;
	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = FALSE;
	if (rd->on)
		io(rd, IO_OFF, L_OFF, NULL);
	else
		switched_off(rd);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;
	udi_ubit32_t i;
	channel_t *c;

	/* The environment closes only bind channels by itself. */
	if (rd->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_channel);
	for (i = 0; i < MAX_CHANNELS; i++) {
		c = &rd->channel[i];
		if (c->state == STUCK)		/* it may still write there */
			udi_debug_printf("pl08x: channel %u never stopped, page lost\n",
					 (unsigned)i);
		else if (c->page != NULL)
			udi_dma_free(c->dmah);
		if (c->gcb != NULL)
			udi_cb_free(c->gcb);
	}
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->intr_regs);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("pl08x: unbound after %u interrupts\n", (unsigned)rd->n_intr);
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
	rdata_t *rd = ((child_t *)UDI_GCB(cb)->context)->rdata;

	if (!rd->running || rd->unbind != NULL || rd->child_bound) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	udi_gio_bind_ack(cb, rd->window_size, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((child_t *)UDI_GCB(cb)->context)->rdata;
	udi_ubit32_t i;

	rd->child_bound = FALSE;
	rd->child_unbind = cb;
	while (rd->q_n > 0)
		udi_gio_xfer_nak(dequeue(rd), UDI_STAT_TERMINATED);
	for (i = 0; i < rd->n_channels; i++)
		end_early(&rd->channel[i], UDI_STAT_TERMINATED);
	pump(rd);
}

static udi_boolean_t
inside(rdata_t *rd, udi_ubit32_t at, udi_size_t len)
{
	return at <= rd->window_size && len <= rd->window_size - at;
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((child_t *)UDI_GCB(cb)->context)->rdata;
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_ubit8_t words[PL08X_GIO_COPY_SIZE];
	udi_ubit32_t from, to;
	udi_status_t st = UDI_OK;

	if (!rd->child_bound)
		st = UDI_STAT_TERMINATED;
	else if (cb->op == PL08X_GIO_OP_COPY) {
		if (len != sizeof words)
			st = UDI_STAT_NOT_UNDERSTOOD;
		else {
			udi_buf_read(cb->data_buf, 0, sizeof words, words);
			from = get32(words);
			to = get32(words + 4);
			len = get32(words + 8);
			if (!inside(rd, from, len) || !inside(rd, to, len) ||
			    (len != 0 && (from < to ? to - from : from - to) < len))
				st = UDI_STAT_NOT_UNDERSTOOD;
		}
	} else if (cb->op != UDI_GIO_OP_READ && cb->op != UDI_GIO_OP_WRITE)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (params->offset_hi != 0 || !inside(rd, params->offset_lo, len))
		st = UDI_STAT_NOT_UNDERSTOOD;
	if (st == UDI_OK && len == 0) {
		udi_gio_xfer_ack(cb);
		return;
	}
	if (st == UDI_OK && rd->q_n == PL08X_GIO_QUEUE)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % PL08X_GIO_QUEUE] = cb;
	rd->q_n++;
	pump(rd);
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
		break;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the child never changes */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	if (!rd->running) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	udi_strcpy(a[0].attr_name, "gio_type");
	udi_strcpy((char *)a[0].attr_value, PL08X_GIO_TYPE);
	a[0].attr_length = sizeof PL08X_GIO_TYPE;
	a[0].attr_type = UDI_ATTR_STRING;
	cb->attr_valid_length = 1;
	cb->child_ID = 0;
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
	if (rd->running)
		pump(rd);
	else
		teardown(rd);			/* the bind failed */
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
	&mgmt_ops, op_flags, 0, 1, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_GIO, META_GIO, UDI_GIO_PROVIDER_OPS_NUM, sizeof (child_t),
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
