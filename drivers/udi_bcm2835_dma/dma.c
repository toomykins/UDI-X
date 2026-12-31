/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_bcm2835_dma/dma.c -- UDI driver for the DMA controller of the
 * BCM2835, BCM2836 and BCM2837. A udi_gio provider: each channel reads and
 * writes a window of bus addresses that the platform names. See PROVENANCE.md
 * and dma_gio.h. One region, strict C90.
 *
 * The firmware on the graphics processor uses some of the channels, so the
 * platform says which ones the driver may have. It never touches the others,
 * nor the registers that all channels share.
 *
 * Each channel works alone and has a page of DMA memory, with a control block
 * in its last bytes. A transfer goes through that page and never through a
 * client's buffer. Each also has a one second timer:
 *   - finished, but no interrupt came: complete it;
 *   - still busy: reset the channel and fail the request. If the channel does
 *     not even stop then, it is not used any more, and its page is not freed
 *     unless a last reset at unbind stops it.
 * The same reset ends a transfer when its client leaves.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_X_PLATFORM_VERSION	0x091
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_platform.h>
#include "dma_gio.h"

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

#define CHANNELS	4		/* that the driver uses at most */
/* Of the hardware. Channels 11 to 14 share one interrupt and 15 is elsewhere. */
#define HW_CHANNELS	11

/* Registers of a channel. The channels are 0x100 apart. */
#define R_CS		0x00
#define  CS_ACTIVE	0x0001		/* may stay 1 in a channel that is idle */
#define  CS_END		0x0002		/* 1 clears it */
#define  CS_INT		0x0004		/* 1 clears it */
#define  CS_WAITING	0x0040		/* for the end of writes */
#define  CS_ERROR	0x0100
#define  CS_WAIT	(1UL << 28)	/* for these before the end */
#define  CS_PRIORITY	(8UL << 16)	/* in the middle */
#define  CS_PANIC	(8UL << 20)
#define  CS_RESET	(1UL << 31)
#define  CS_ABSENT	0xFFFFFFFFUL	/* where nothing answers */
#define R_BLOCK		0x04		/* bus address of the control block, 0: none is left */
#define R_LENGTH	0x14		/* bytes still to do */
#define R_DEBUG		0x20
#define  DEBUG_ERRORS	0x0007		/* 1 clears them */
#define CHANNEL_STEP	0x100UL
#define CHANNEL_SIZE	0x24

/* A control block: 8 words, 32-byte aligned */
#define BLOCK_SIZE	32
#define  TI_INTERRUPT	0x0001UL
#define  TI_WAIT	0x0008UL	/* for the answer to each write */
#define  TI_DST_INC	0x0010UL
#define  TI_SRC_INC	0x0100UL

#define PAGE_SIZE	4096
#define PART		4032		/* bytes in one transfer, 63 * 64 */
#define EVENT_CBS	2
#define RESET_TRIES	100		/* 1 us apart */

/* ---- PIO ------------------------------------------------------------------- */

/* words of the trans memory */
#define M_BLOCK		0	/* in, and out of L_CHECK */
#define M_START		1	/* in: how to start */
#define M_CS		2	/* out */
#define M_DEBUG		3
#define M_LENGTH	4
#define M_WORDS		5

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define IMM32(r, v)	{ UDI_PIO_LOAD_IMM + (r), B4, (v) & 0xFFFF }, \
			{ UDI_PIO_LOAD_IMM + (r), B4, (v) >> 16 & 0xFFFF }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }	/* clears bits 16 to 31 */
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* register <- word, word <- register */
#define PUT(reg, w)	IMM(R6, (w) * 4), \
			{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, R1 }, OUT(R1, reg)
#define GET(w, reg)	IN(R1, reg), IMM(R6, (w) * 4), \
			{ UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, R1 }

#define L_CHECK		1
#define L_START		2
#define L_RESET		3	/* 1: it is still active */

static udi_pio_trans_t reg_list[] = {
	LABEL(L_CHECK),
	GET(M_LENGTH, R_LENGTH),
	GET(M_DEBUG, R_DEBUG),
	GET(M_CS, R_CS),
	GET(M_BLOCK, R_BLOCK),
	ENDI(0),

	/* Errors and the last end are cleared first. */
	LABEL(L_START),
	IMM(R0, DEBUG_ERRORS), OUT(R0, R_DEBUG),
	IMM(R0, CS_END | CS_INT), OUT(R0, R_CS),
	PUT(R_BLOCK, M_BLOCK),
	PUT(R_CS, M_START),
	ENDI(0),

	/* Pause it and let its last writes end, so that none comes after the
	 * reset. The reset does not lower the interrupt in QEMU 8.2. */
	LABEL(L_RESET),
	IMM(R0, CS_INT | CS_END), OUT(R0, R_CS),
	IMM(R2, RESET_TRIES),
	LABEL(10),
	IN(R0, R_CS), ANDI(R0, CS_WAITING), SKIPNZ(R0), BR(11),
	DELAY(1), ADDI(R2, 0xFFFF), SKIPZ(R2), BR(10),
	LABEL(11),
	IMM32(R0, CS_RESET), OUT(R0, R_CS),
	IN(R0, R_CS), ANDI(R0, CS_ACTIVE), SKIPZ(R0), ENDI(1),
	IMM(R0, CS_INT | CS_END), OUT(R0, R_CS),
	ENDI(0)
};

/* Interrupt preprocessing: clear the reason. ACTIVE is written as 1, because 0
 * would pause a transfer that has been started in the meantime. An idle channel
 * stays idle, but hardware may then say that it is active. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_CS),
	MOV(R1, R0), ADDI(R1, 1), SKIPNZ(R1), BR(9),	/* absent */
	MOV(R1, R0), ANDI(R1, CS_INT), SKIPNZ(R1), BR(9),
	/* Keep the priorities and the like. */
	{ UDI_PIO_SHIFT_RIGHT + R0, B4, 16 }, { UDI_PIO_SHIFT_LEFT + R0, B4, 16 },
	{ UDI_PIO_OR_IMM + R0, B4, CS_INT | CS_ACTIVE }, OUT(R0, R_CS),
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
	udi_ubit32_t	child_ID;	/* an index of dma[] */
} chan_t;

struct rdata;

/* the trans list that is running */
enum { IO_NONE, IO_PROBE, IO_SETUP, IO_START, IO_CHECK, IO_RESET, IO_LAST };

typedef struct {
	struct rdata	*rd;
	udi_ubit32_t	number;		/* of the hardware */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_pio_handle_t regs;
	udi_ubit32_t	*mem;
	udi_dma_handle_t dmah;
	udi_ubit8_t	*page;
	udi_ubit32_t	page_bus;

	udi_channel_t	channel;	/* of its interrupt */
	udi_boolean_t	attached;
	udi_ubit8_t	n_event_cbs;

	int		io;
	udi_boolean_t	busy;		/* a transfer is in the channel */
	udi_boolean_t	timer_on;
	udi_boolean_t	event, expired;	/* reasons to look at it */
	udi_boolean_t	reset_due;
	udi_status_t	reset_status;	/* for the request */
	udi_boolean_t	dead;		/* it does not stop */
	udi_boolean_t	retried;	/* not even at unbind */

	udi_boolean_t	child_bound;
	udi_gio_xfer_cb_t *cur;
	udi_ubit32_t	at, len, done, part;
	udi_boolean_t	copying;	/* cur is in udi_buf_write() */
	udi_gio_xfer_cb_t *q[DMA_GIO_QUEUE];
	udi_ubit8_t	q_head, q_n;
	udi_gio_bind_cb_t *child_unbind;	/* waits for the end of cur */
} dma_t;

/* the attributes read at bind */
enum { A_SIZE, A_NIRQ, A_CHANNELS, A_WINDOW, A_WINDOW_SIZE, A_COUNT };

typedef struct rdata {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_boolean_t	running;

	int		attr;		/* A_xxx */
	udi_ubit8_t	attr_value[4];
	udi_ubit32_t	size, n_irq;
	udi_ubit32_t	window;		/* bus address */
	udi_ubit32_t	window_size;

	udi_ubit32_t	step;		/* the channel that is bound */
	udi_ubit32_t	n;		/* channels in use */
	dma_t		dma[CHANNELS];

	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	n_intr;
} rdata_t;

static void next(dma_t *d);
static void teardown(rdata_t *rd);
static void bind_channel(rdata_t *rd);
static void bind_fail(rdata_t *rd, const char *why, udi_status_t st);

/* ---- requests ------------------------------------------------------------------ */

static udi_gio_xfer_cb_t *
dequeue(dma_t *d)
{
	udi_gio_xfer_cb_t *cb = d->q[d->q_head];

	d->q_head = (udi_ubit8_t)((d->q_head + 1) % DMA_GIO_QUEUE);
	d->q_n--;
	return cb;
}

static void
flush(dma_t *d, udi_status_t st)
{
	while (d->q_n > 0)
		udi_gio_xfer_nak(dequeue(d), st);
}

/* Answer the current request, and the unbind that waits for it. */
static void
answer(dma_t *d, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = d->cur;
	udi_gio_bind_cb_t *u = d->child_unbind;

	d->cur = NULL;
	d->child_unbind = NULL;
	if (cb != NULL) {
		if (u != NULL)
			st = UDI_STAT_TERMINATED;
		if (st == UDI_OK)
			udi_gio_xfer_ack(cb);
		else
			udi_gio_xfer_nak(cb, st);
	}
	if (u != NULL)
		udi_gio_unbind_ack(u);
}

static void io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		    udi_ubit16_t result);

static void
io(dma_t *d, int what, udi_index_t label)
{
	udi_assert(d->io == IO_NONE);
	d->io = what;
	udi_pio_trans(io_done, d->io_gcb, d->regs, label, NULL, d->mem);
}

static void
put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

/* Start the next part of the current request. */
static void
start(dma_t *d)
{
	udi_ubit32_t bus = d->rd->window + d->at + d->done, n = d->len - d->done;
	udi_ubit8_t *block = d->page + PART;
	udi_boolean_t write = d->cur->op == UDI_GIO_OP_WRITE;

	if (n > PART)
		n = PART;
	d->part = n;
	if (write)
		udi_buf_read(d->cur->data_buf, d->done, n, d->page);
	put32(block, TI_INTERRUPT | TI_WAIT | TI_DST_INC | TI_SRC_INC);
	put32(block + 4, write ? d->page_bus : bus);
	put32(block + 8, write ? bus : d->page_bus);
	put32(block + 12, n);
	udi_memset(block + 16, 0, BLOCK_SIZE - 16);	/* no next block */
	d->mem[M_BLOCK] = d->page_bus + PART;
	d->mem[M_START] = CS_ACTIVE | CS_WAIT | CS_PRIORITY | CS_PANIC;
	udi_dma_mem_barrier(d->dmah);
	d->event = d->expired = FALSE;
	d->busy = TRUE;
	io(d, IO_START, L_START);
}

/* Start the next request if the channel is free. */
static void
next(dma_t *d)
{
	const rdata_t *rd = d->rd;

	if (!rd->running || d->io != IO_NONE || d->busy || d->cur != NULL ||
	    d->q_n == 0)
		return;
	d->cur = dequeue(d);
	d->at = ((udi_gio_rw_params_t *)d->cur->tr_params)->offset_lo;
	d->len = (udi_ubit32_t)d->cur->data_buf->buf_size;
	d->done = 0;
	start(d);
}

/* A part of the current request is done. */
static void
advance(dma_t *d)
{
	d->done += d->part;
	if (d->done < d->len && d->child_unbind == NULL) {
		start(d);
		return;
	}
	answer(d, UDI_OK);
	next(d);
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	chan_t *chan = gcb->context;
	dma_t *d = &((rdata_t *)chan->rdata)->dma[chan->child_ID];

	d->copying = FALSE;
	d->cur->data_buf = buf;
	advance(d);
}

/* ---- the channel ------------------------------------------------------------------ */

static void
stop_timer(dma_t *d)
{
	if (d->timer_on)
		udi_timer_cancel(d->timer_gcb);
	d->timer_on = FALSE;
}

/* Stop the transfer, and then answer its request. */
static void
reset(dma_t *d, udi_status_t st)
{
	d->reset_status = st;
	d->reset_due = TRUE;
	if (d->io != IO_NONE)
		return;				/* io_done() goes on */
	stop_timer(d);
	d->reset_due = FALSE;
	io(d, IO_RESET, L_RESET);
}

static void
check(dma_t *d)
{
	d->event = FALSE;
	io(d, IO_CHECK, L_CHECK);
}

static void
expired(udi_cb_t *gcb)
{
	dma_t *d = gcb->context;

	d->timer_on = FALSE;
	d->expired = TRUE;
	if (d->io == IO_NONE)
		check(d);
}

static void
start_timer(dma_t *d)
{
	udi_time_t t;

	t.seconds = 1;
	t.nanoseconds = 0;
	d->timer_on = TRUE;
	udi_timer_start(expired, d->timer_gcb, t);
}

/* L_CHECK has found a transfer in the channel, of this driver or of somebody
 * else. ACTIVE alone does not say so: see intr_list. */
static udi_boolean_t
in_use(const dma_t *d)
{
	return (d->mem[M_CS] & CS_ACTIVE) != 0 && d->mem[M_BLOCK] != 0;
}

/* L_CHECK has read the state of a transfer. */
static void
checked(dma_t *d, udi_status_t st)
{
	udi_ubit32_t cs = d->mem[M_CS];
	udi_boolean_t late = d->expired, gone;

	d->expired = FALSE;
	gone = st != UDI_OK || cs == CS_ABSENT;
	if (!gone && (cs & CS_ERROR)) {
		udi_debug_printf("bcm2835_dma: channel %u: error, debug %x\n",
				 (unsigned)d->number, (unsigned)d->mem[M_DEBUG]);
		reset(d, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (gone || !(cs & CS_END) || in_use(d)) {
		if (!late)
			return;		/* a stale interrupt: the timer runs on */
		udi_debug_printf("bcm2835_dma: channel %u timed out, status %x\n",
				 (unsigned)d->number, (unsigned)cs);
		reset(d, gone ? UDI_STAT_NOT_RESPONDING : UDI_STAT_TIMEOUT);
		return;
	}
	stop_timer(d);
	if (d->mem[M_LENGTH] != 0) {
		udi_debug_printf("bcm2835_dma: channel %u: %u bytes left\n",
				 (unsigned)d->number, (unsigned)d->mem[M_LENGTH]);
		reset(d, UDI_STAT_HW_PROBLEM);
		return;
	}
	d->busy = FALSE;
	if (d->cur->op == UDI_GIO_OP_WRITE) {
		advance(d);
		return;
	}
	udi_dma_mem_barrier(d->dmah);
	d->copying = TRUE;
	/* may call back before it returns: nothing after this */
	udi_buf_write(copied, UDI_GCB(d->cur), d->page, d->part, d->cur->data_buf,
		      d->done, d->part, d->rd->path);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	dma_t *d = gcb->context;
	rdata_t *rd = d->rd;
	int was = d->io;

	(void)buf;
	d->io = IO_NONE;
	switch (was) {
	case IO_PROBE:
		/* Nothing there, or a transfer of somebody else */
		if (st != UDI_OK || d->mem[M_CS] == CS_ABSENT || in_use(d)) {
			bind_fail(rd, "no DMA channel, or in use", UDI_STAT_CANNOT_BIND);
			return;
		}
		io(d, IO_SETUP, L_RESET);
		return;
	case IO_SETUP:
		if (st != UDI_OK || result != 0) {
			bind_fail(rd, "no reset", UDI_STAT_CANNOT_BIND);
			return;
		}
		bind_channel(rd);
		return;
	case IO_RESET:
		if (st != UDI_OK || result != 0) {
			udi_debug_printf("bcm2835_dma: channel %u does not stop\n",
					 (unsigned)d->number);
			d->dead = TRUE;
		} else
			d->busy = FALSE;
		answer(d, d->reset_status);
		if (d->dead)
			flush(d, UDI_STAT_HW_PROBLEM);
		next(d);
		return;
	case IO_LAST:
		if (st == UDI_OK && result == 0)
			d->dead = d->busy = FALSE;
		teardown(rd);
		return;
	case IO_START:
		if (d->reset_due || st != UDI_OK) {
			reset(d, st != UDI_OK ? UDI_STAT_HW_PROBLEM : d->reset_status);
			return;
		}
		start_timer(d);
		if (d->event)			/* it was that quick */
			check(d);
		return;
	default:				/* IO_CHECK */
		if (d->reset_due) {
			reset(d, d->reset_status);
			return;
		}
		checked(d, st);
		/* another interrupt or the timer may have come meanwhile */
		if (d->busy && !d->dead && d->io == IO_NONE &&
		    (d->event || d->expired))
			check(d);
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
	dma_t *d = UDI_GCB(cb)->context;

	(void)flags;
	d->rd->n_intr++;
	udi_intr_event_rdy(cb);
	if (!d->busy || d->dead)
		return;
	d->event = TRUE;
	if (d->io == IO_NONE)
		check(d);
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("bcm2835_dma: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit32_t i;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;
	for (i = 0; i < CHANNELS; i++) {
		rd->dma[i].rd = rd;
		rd->dma[i].regs = UDI_NULL_PIO_HANDLE;
		rd->dma[i].channel = UDI_NULL_CHANNEL;
	}
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len);

static void
get_attr(rdata_t *rd)
{
	static const char *const names[] = {
		"plat_reg0_size", UDI_X_PLAT_A_NIRQ, "bcm2835_dma_channels",
		"bcm2835_dma_window", "bcm2835_dma_window_size"
	};

	udi_instance_attr_get(got_attr, rd->bus_gcb, names[rd->attr], 0,
			      rd->attr_value, sizeof rd->attr_value);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	rd->step = 0;
	bind_channel(rd);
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

/* All attributes are there: choose the first channels that can be used. */
static void
choose(rdata_t *rd, udi_ubit32_t mask)
{
	udi_ubit32_t i;

	for (i = 0; i < HW_CHANNELS && i < rd->n_irq && rd->n < CHANNELS; i++)
		if ((mask >> i & 1) &&
		    i * CHANNEL_STEP + CHANNEL_SIZE <= rd->size)
			rd->dma[rd->n++].number = i;
}

static void
got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 6 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED }
	};
	rdata_t *rd = gcb->context;
	udi_boolean_t there = type == UDI_ATTR_UBIT32;
	udi_ubit32_t value = there ? UDI_ATTR32_GET(rd->attr_value) : 0;

	(void)len;
	switch (rd->attr) {
	case A_SIZE:
		rd->size = there ? value : HW_CHANNELS * CHANNEL_STEP;
		break;
	case A_NIRQ:
		rd->n_irq = value;
		break;
	case A_CHANNELS:
		choose(rd, value);
		if (rd->n == 0) {
			bind_fail(rd, "no channel to use", UDI_STAT_CANNOT_BIND);
			return;
		}
		break;
	case A_WINDOW:
		rd->window = value;
		break;
	default:
		rd->window_size = value & ~3UL;
		if (rd->window_size == 0 || (rd->window & 3) != 0 ||
		    rd->window + (rd->window_size - 1) < rd->window) {
			bind_fail(rd, "no window", UDI_STAT_CANNOT_BIND);
			return;
		}
		break;
	}
	if (++rd->attr < A_COUNT)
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

/* ... each channel ... */

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->dma[rd->step].regs = h;
	io(&rd->dma[rd->step], IO_PROBE, L_CHECK);
}

static void
got_page(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	 udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;
	dma_t *d = &rd->dma[rd->step];

	(void)gap;
	(void)must_swap;			/* only bytes go in the page */
	if (mem == NULL) {
		bind_fail(rd, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	d->page = mem;
	d->dmah = h;
	if (!single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < PAGE_SIZE ||
	    (sg->scgth_elements.el32p[0].block_busaddr & 63) != 0) {
		bind_fail(rd, "DMA memory in pieces", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	d->page_bus = sg->scgth_elements.el32p[0].block_busaddr;
	udi_pio_map(regs_mapped, gcb, 0, d->number * CHANNEL_STEP, CHANNEL_SIZE,
		    reg_list, NELEM(reg_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->dma[rd->step].mem = mem;
	udi_dma_mem_alloc(got_page, gcb, rd->constraints, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, PAGE_SIZE, 0);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	dma_t *d = &rd->dma[rd->step];

	new_cb->context = d;
	if (d->io_gcb == NULL) {
		d->io_gcb = new_cb;
		udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	d->timer_gcb = new_cb;
	udi_mem_alloc(got_mem, gcb, M_WORDS * 4, UDI_MEM_MOVABLE);
}

/* ... and its interrupt */

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	dma_t *d = &rd->dma[rd->step];

	new_cb->context = d;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++d->n_event_cbs < EVENT_CBS) {
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, d->channel);
		return;
	}
	rd->step++;
	bind_channel(rd);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (st != UDI_OK)
		rd->intr_regs = cb->preprocessing_handle;	/* still ours */
	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		bind_fail(rd, "no interrupt", st);
		return;
	}
	rd->dma[rd->step].attached = TRUE;
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT, rd->dma[rd->step].channel);
}

static void
got_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = (udi_index_t)rd->dma[rd->step].number;
	a->min_event_pend = EVENT_CBS;
	a->preprocessing_handle = rd->intr_regs;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_intr_attach_req(a);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->dma[rd->step].channel = channel;
	udi_cb_alloc(got_attach, gcb, CB_INTR_ATTACH, rd->bus_gcb->channel);
}

static void
intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;
	dma_t *d = &rd->dma[rd->step];

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->intr_regs = h;
	/* The bridge spawns its end with the number of the interrupt. */
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, (udi_index_t)d->number,
			  OPS_INTR, d);
}

/* The next thing to do for channel rd->step. */
static void
bind_channel(rdata_t *rd)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	if (rd->step == rd->n) {
		rd->running = TRUE;
		rd->bound_cb = NULL;
		udi_channel_event_complete(cb, UDI_OK);
	} else if (rd->dma[rd->step].io_gcb == NULL)
		udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
	else
		udi_pio_map(intr_mapped, rd->bus_gcb, 0,
			    rd->dma[rd->step].number * CHANNEL_STEP, CHANNEL_SIZE,
			    intr_list, NELEM(intr_list),
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

/* ---- unbind ---------------------------------------------------------------------------------- */

static void
got_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_detach_cb_t *detach = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = rd;
	detach->interrupt_idx = (udi_index_t)rd->dma[rd->step].number;
	udi_intr_detach_req(detach);
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	dma_t *d = &rd->dma[rd->step];

	udi_cb_free(UDI_GCB(cb));
	d->attached = FALSE;
	teardown(rd);
}

/* No client is left, and each has waited for the end of its transfer. */
static void
teardown(rdata_t *rd)
{
	udi_ubit32_t i;

	rd->running = FALSE;
	for (i = 0; i < rd->n; i++)
		if (rd->dma[i].dead && !rd->dma[i].retried) {
			rd->dma[i].retried = TRUE;
			io(&rd->dma[i], IO_LAST, L_RESET);
			return;
		}
	for (rd->step = 0; rd->step < rd->n; rd->step++)
		if (rd->dma[rd->step].attached) {
			udi_cb_alloc(got_detach, rd->bus_gcb, CB_INTR_DETACH,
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
	udi_ubit32_t i;
	dma_t *d;

	for (i = 0; i < CHANNELS; i++) {
		d = &rd->dma[i];
		if (d->channel != UDI_NULL_CHANNEL)
			udi_channel_close(d->channel);
		if (d->dead)		/* the channel may still write to it */
			udi_debug_printf("bcm2835_dma: channel %u never stopped, page lost\n",
					 (unsigned)d->number);
		else if (d->page != NULL)
			udi_dma_free(d->dmah);
		udi_pio_unmap(d->regs);
		if (d->mem != NULL)
			udi_mem_free(d->mem);
		if (d->io_gcb != NULL)
			udi_cb_free(d->io_gcb);
		if (d->timer_gcb != NULL)
			udi_cb_free(d->timer_gcb);
	}
	udi_pio_unmap(rd->intr_regs);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("bcm2835_dma: unbound after %u interrupts\n",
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

	if (!rd->running || rd->unbind != NULL || chan->child_ID >= rd->n ||
	    rd->dma[chan->child_ID].child_bound) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->dma[chan->child_ID].child_bound = TRUE;
	udi_gio_bind_ack(cb, rd->window_size, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	chan_t *chan = UDI_GCB(cb)->context;
	dma_t *d = &((rdata_t *)chan->rdata)->dma[chan->child_ID];

	d->child_bound = FALSE;
	flush(d, UDI_STAT_TERMINATED);
	if (d->cur == NULL) {
		udi_gio_unbind_ack(cb);
		return;
	}
	d->child_unbind = cb;			/* answer() ends both */
	if (!d->copying && d->io != IO_RESET)
		reset(d, UDI_STAT_TERMINATED);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	chan_t *chan = UDI_GCB(cb)->context;
	rdata_t *rd = chan->rdata;
	dma_t *d = &rd->dma[chan->child_ID];
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_status_t st = UDI_OK;

	if (!d->child_bound)
		st = UDI_STAT_TERMINATED;
	else if (cb->op != UDI_GIO_OP_READ && cb->op != UDI_GIO_OP_WRITE)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (params->offset_hi != 0 || params->offset_lo > rd->window_size ||
		 len > rd->window_size - params->offset_lo ||
		 ((params->offset_lo | len) & 3) != 0)
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (d->dead)
		st = UDI_STAT_HW_PROBLEM;
	else if (d->q_n == DMA_GIO_QUEUE)
		st = UDI_STAT_BUSY;
	else if (len == 0) {
		udi_gio_xfer_ack(cb);
		return;
	}
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	d->q[(d->q_head + d->q_n) % DMA_GIO_QUEUE] = cb;
	d->q_n++;
	next(d);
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
	if (!rd->running || n >= rd->n) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	udi_strcpy(a[0].attr_name, "gio_type");
	udi_strcpy((char *)a[0].attr_value, DMA_GIO_TYPE);
	a[0].attr_length = sizeof DMA_GIO_TYPE;
	a[0].attr_type = UDI_ATTR_STRING;
	udi_strcpy(a[1].attr_name, "address_locator");
	a[1].attr_length = (udi_ubit8_t)(udi_snprintf((char *)a[1].attr_value,
				sizeof a[1].attr_value, "%u",
				(unsigned)rd->dma[n].number) + 1);
	a[1].attr_type = UDI_ATTR_STRING;
	cb->attr_valid_length = 2;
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
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 8, 0, NULL },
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
