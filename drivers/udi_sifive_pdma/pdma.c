/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_sifive_pdma/pdma.c -- UDI driver for the platform DMA engine of
 * SiFive's FU540 and FU740 and Microchip's PolarFire SoC. A udi_gio provider:
 * each channel reads and writes a window of memory that the platform names.
 * See PROVENANCE.md and pdma_gio.h. One region, strict C90.
 *
 * Each channel works alone and has a page of DMA memory. A transfer goes
 * through that page and never through a client's buffer, because the engine
 * has no way to cancel one. So a client gets its requests back at once when it
 * leaves, and neither the page is freed nor another transfer started while the
 * channel is busy.
 *
 * A channel has two interrupts, for the end and for an error. Each transfer
 * also has a one second timer:
 *   - finished, but no interrupt came: complete it;
 *   - still busy: fail the requests, refuse new ones and keep looking until
 *     the channel has finished.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "pdma_gio.h"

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

#define CHANNELS	4
#define LINES		(2 * CHANNELS)	/* interrupts: end 2n, error 2n + 1 */

/* Registers of a channel. The channels are 0x1000 apart. */
#define R_CONTROL	0x000
#define  CTL_CLAIM	0x0001		/* setting it clears the next four */
#define  CTL_RUN	0x0002		/* 0 again at the end */
/* The manual (v1.0) has these two at bits 26 and 27. Linux, which runs on the
 * hardware, and QEMU have them here. */
#define  CTL_DONE_IE	0x4000
#define  CTL_ERROR_IE	0x8000
#define  CTL_DONE_BIT	30		/* and the error at bit 31 */
#define R_CONFIG	0x004
#define  CONFIG_SIZE(n)	((udi_ubit32_t)(n) << 28 | (udi_ubit32_t)(n) << 24)
#define  SIZE_MAX	6		/* accesses of 64 bytes */
#define R_BYTES		0x008		/* these three have 64 bits */
#define R_DST		0x010
#define R_SRC		0x018
#define R_LEFT		0x108		/* bytes still to do */
#define CHANNEL_STEP	0x1000UL
#define CHANNEL_SIZE	0x120

#define PAGE_SIZE	4096
#define EVENT_CBS	2
#define MAX_DRAIN	3	/* timeouts to sit out at unbind */

/* ---- PIO ------------------------------------------------------------------- */

/* words of the trans memory */
#define M_CONFIG	0	/* in */
#define M_BYTES		1
#define M_DST		2	/* low, high */
#define M_SRC		4
#define M_CONTROL	6	/* out */
#define M_LEFT		7
#define M_WORDS		8

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* register <- word, word <- register */
#define PUT(reg, w)	IMM(R6, (w) * 4), \
			{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, R1 }, OUT(R1, reg)
#define GET(w, reg)	IN(R1, reg), IMM(R6, (w) * 4), \
			{ UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, R1 }
/* First everything but CLAIM, which can only be cleared while RUN is 0. */
#define RELEASE		IMM(R0, CTL_CLAIM), OUT(R0, R_CONTROL), \
			IMM(R0, 0), OUT(R0, R_CONTROL)

#define L_CHECK		1
#define L_START		2	/* 1: it does not take that many bytes */
#define L_RELEASE	3

static udi_pio_trans_t reg_list[] = {
	LABEL(L_CHECK),
	GET(M_LEFT, R_LEFT),
	GET(M_CONTROL, R_CONTROL),
	ENDI(0),

	LABEL(L_START),
	RELEASE,
	IMM(R0, CTL_CLAIM), OUT(R0, R_CONTROL),
	PUT(R_CONFIG, M_CONFIG),
	PUT(R_BYTES, M_BYTES), IMM(R0, 0), OUT(R0, R_BYTES + 4),
	PUT(R_DST, M_DST), PUT(R_DST + 4, M_DST + 1),
	PUT(R_SRC, M_SRC), PUT(R_SRC + 4, M_SRC + 1),
	IN(R0, R_BYTES), IMM(R6, M_BYTES * 4),
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, R1 },
	{ UDI_PIO_XOR + R0, B4, R1 }, SKIPZ(R0), ENDI(1),
	IMM(R0, CTL_CLAIM | CTL_RUN | CTL_DONE_IE | CTL_ERROR_IE),
	OUT(R0, R_CONTROL),
	ENDI(0),

	LABEL(L_RELEASE),
	RELEASE,
	ENDI(0)
};

/* Interrupt preprocessing: is one of the two reasons there and enabled? Then
 * disable both and leave the reasons for L_CHECK. RUN has to go as well: written
 * as 1 after an error it would start the transfer again. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_CONTROL),
	MOV(R1, R0), SHR(R1, 2), ANDI(R1, 0x0FFF),	/* always 0 */
	SKIPZ(R1), BR(9),
	MOV(R1, R0), SHR(R1, CTL_DONE_BIT),
	MOV(R2, R0), SHR(R2, 14), { UDI_PIO_AND + R1, B4, R2 },
	SKIPNZ(R1), BR(9),
	MOV(R2, R0), ANDI(R2, CTL_DONE_IE | CTL_ERROR_IE | CTL_RUN),
	{ UDI_PIO_XOR + R0, B4, R2 }, OUT(R0, R_CONTROL),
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
	udi_ubit32_t	child_ID;	/* the channel */
} chan_t;

struct rdata;

/* the trans list that is running */
enum { IO_NONE, IO_PROBE, IO_RELEASE, IO_START, IO_CHECK };

typedef struct {
	struct rdata	*rd;
	udi_ubit32_t	number;
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_pio_handle_t regs;
	udi_ubit32_t	*mem;
	udi_dma_handle_t dmah;
	udi_ubit8_t	*page;
	udi_ubit32_t	page_bus;

	int		io;
	udi_boolean_t	busy;		/* a transfer is in the channel */
	udi_boolean_t	timer_on;
	udi_boolean_t	event, expired;	/* reasons to look at it */
	udi_boolean_t	stuck;		/* a request timed out in it */
	udi_ubit8_t	drained;

	udi_boolean_t	child_bound;
	udi_gio_xfer_cb_t *cur;
	udi_ubit32_t	at, len, done, part;
	udi_boolean_t	copying;	/* cur is in udi_buf_write() */
	udi_gio_xfer_cb_t *q[PDMA_GIO_QUEUE];
	udi_ubit8_t	q_head, q_n;
	udi_gio_bind_cb_t *child_unbind;	/* waits for copying */
} dma_t;

typedef struct {
	struct rdata	*rd;		/* the handler's context */
	udi_ubit32_t	number;
	udi_channel_t	channel;
	udi_boolean_t	attached;
	udi_ubit8_t	n_event_cbs;
} line_t;

/* the attributes read at bind */
enum { A_SIZE, A_NIRQ, A_WINDOW, A_WINDOW_SIZE, A_COUNT };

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
	udi_ubit8_t	attr_value[8];
	udi_ubit32_t	window[2];	/* bus address: low, high */
	udi_ubit32_t	window_size;

	udi_ubit32_t	step;		/* the channel, then the line */
	dma_t		dma[CHANNELS];
	line_t		line[LINES];

	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	n_intr;
} rdata_t;

static void next(dma_t *d);
static void teardown(rdata_t *rd);
static void bind_channel(rdata_t *rd);
static void bind_fail(rdata_t *rd, const char *why, udi_status_t st);

/* ---- requests ------------------------------------------------------------------ */

/* Answer the current request, if its client still waits for it. */
static void
answer(dma_t *d, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = d->cur;

	d->cur = NULL;
	if (cb == NULL)
		return;
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
}

static udi_gio_xfer_cb_t *
dequeue(dma_t *d)
{
	udi_gio_xfer_cb_t *cb = d->q[d->q_head];

	d->q_head = (udi_ubit8_t)((d->q_head + 1) % PDMA_GIO_QUEUE);
	d->q_n--;
	return cb;
}

static void
flush(dma_t *d, udi_status_t st)
{
	while (d->q_n > 0)
		udi_gio_xfer_nak(dequeue(d), st);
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

/* Start the next part of the current request. */
static void
start(dma_t *d)
{
	rdata_t *rd = d->rd;
	udi_ubit32_t at = d->at + d->done, n = d->len - d->done, low, size, bits;
	udi_ubit32_t *to, *from;

	/* The size of the accesses is also the alignment of addresses and
	 * length. So first go to a multiple of 64, and leave the rest of the
	 * last 64 bytes for the end. */
	low = rd->window[0] + at;
	if ((low & 63) != 0 && n > 64 - (low & 63))
		n = 64 - (low & 63);
	else if (n > PAGE_SIZE)
		n = PAGE_SIZE;
	else if (n > 64)
		n &= ~63UL;
	d->part = n;
	bits = low | n;
	for (size = 0; size < SIZE_MAX && !(bits >> size & 1); size++)
		;
	if (d->cur->op == UDI_GIO_OP_WRITE) {
		udi_buf_read(d->cur->data_buf, d->done, n, d->page);
		to = d->mem + M_DST;
		from = d->mem + M_SRC;
	} else {
		to = d->mem + M_SRC;
		from = d->mem + M_DST;
	}
	to[0] = low;
	to[1] = rd->window[1] + (low < at);
	from[0] = d->page_bus;
	from[1] = 0;
	d->mem[M_BYTES] = n;
	d->mem[M_CONFIG] = CONFIG_SIZE(size);
	udi_dma_mem_barrier(d->dmah);
	d->event = d->expired = FALSE;
	d->busy = TRUE;
	io(d, IO_START, L_START);
}

/* Start the next request if the channel is free. */
static void
next(dma_t *d)
{
	rdata_t *rd = d->rd;

	if (rd->unbind != NULL) {
		teardown(rd);
		return;
	}
	if (!rd->running || d->io != IO_NONE || d->busy || d->copying ||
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
	if (d->done < d->len && d->rd->unbind == NULL) {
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
	udi_gio_bind_cb_t *u = d->child_unbind;

	d->copying = FALSE;
	d->cur->data_buf = buf;
	if (u == NULL) {
		advance(d);
		return;
	}
	answer(d, UDI_STAT_TERMINATED);
	d->child_unbind = NULL;
	udi_gio_unbind_ack(u);
	next(d);
}

/* ---- the channel ------------------------------------------------------------------ */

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

static void
stop_timer(dma_t *d)
{
	if (d->timer_on)
		udi_timer_cancel(d->timer_gcb);
	d->timer_on = FALSE;
}

/* L_CHECK has read the state of a transfer. */
static void
checked(dma_t *d, udi_status_t st)
{
	udi_ubit32_t control = d->mem[M_CONTROL];
	udi_boolean_t late = d->expired, gone;

	d->expired = FALSE;
	gone = st != UDI_OK || (control >> 2 & 0x0FFF) != 0;
	if (gone || control >> CTL_DONE_BIT == 0) {
		if (!late)
			return;		/* a stale interrupt: the timer runs on */
		if (!d->stuck)
			udi_debug_printf("sfpdma: channel %u timed out, control %x\n",
					 (unsigned)d->number, (unsigned)control);
		d->stuck = TRUE;
		answer(d, gone ? UDI_STAT_NOT_RESPONDING : UDI_STAT_TIMEOUT);
		flush(d, UDI_STAT_HW_PROBLEM);
		start_timer(d);
		if (d->rd->unbind != NULL) {
			d->drained++;
			teardown(d->rd);
		}
		return;
	}
	stop_timer(d);
	d->busy = FALSE;
	if (d->stuck)
		udi_debug_printf("sfpdma: channel %u has finished after all\n",
				 (unsigned)d->number);
	d->stuck = FALSE;
	if (d->cur == NULL) {
		next(d);
		return;
	}
	if ((control >> CTL_DONE_BIT & 2) || d->mem[M_LEFT] != 0) {
		udi_debug_printf("sfpdma: channel %u: error, %u bytes left\n",
				 (unsigned)d->number, (unsigned)d->mem[M_LEFT]);
		answer(d, UDI_STAT_HW_PROBLEM);
		next(d);
		return;
	}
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
		/* Reserved bits, or a transfer of somebody else */
		if (st != UDI_OK || (d->mem[M_CONTROL] >> 2 & 0x0FFF) != 0 ||
		    (d->mem[M_CONTROL] & CTL_RUN)) {
			bind_fail(rd, "no DMA engine, or in use", UDI_STAT_CANNOT_BIND);
			return;
		}
		io(d, IO_RELEASE, L_RELEASE);
		return;
	case IO_RELEASE:
		if (rd->unbind != NULL) {
			teardown(rd);
			return;
		}
		rd->step++;
		bind_channel(rd);
		return;
	case IO_START:
		if (st != UDI_OK || result != 0) {
			d->busy = FALSE;
			answer(d, UDI_STAT_HW_PROBLEM);
			next(d);
			return;
		}
		start_timer(d);
		if (d->event)			/* it was that quick */
			check(d);
		else
			next(d);		/* for an unbind that waits */
		return;
	default:				/* IO_CHECK */
		if (d->busy)
			checked(d, st);
		else
			next(d);
		/* another interrupt or the timer may have come meanwhile */
		if (d->busy && d->io == IO_NONE && rd->running &&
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
	line_t *line = UDI_GCB(cb)->context;
	dma_t *d = &line->rd->dma[line->number / 2];

	(void)flags;
	line->rd->n_intr++;
	udi_intr_event_rdy(cb);
	if (!d->busy)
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
	udi_debug_printf("sfpdma: bind failed: %s\n", why);
	rd->step = CHANNELS;		/* no channel to release, see teardown() */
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
		rd->dma[i].number = i;
		rd->dma[i].regs = UDI_NULL_PIO_HANDLE;
	}
	for (i = 0; i < LINES; i++) {
		rd->line[i].rd = rd;
		rd->line[i].number = i;
		rd->line[i].channel = UDI_NULL_CHANNEL;
	}
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len);

static void
get_attr(rdata_t *rd)
{
	static const char *const names[] = {
		"plat_reg0_size", "plat_nirq", "plat_reg1_base", "plat_reg1_size"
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
	const udi_ubit8_t *v = rd->attr_value;
	udi_ubit32_t value = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(v) : 0;

	switch (rd->attr) {
	case A_SIZE:
		if (value != 0 && value < (CHANNELS - 1) * CHANNEL_STEP + CHANNEL_SIZE) {
			bind_fail(rd, "too few registers", UDI_STAT_CANNOT_BIND);
			return;
		}
		break;
	case A_NIRQ:
		if (value < LINES) {
			bind_fail(rd, "too few interrupts", UDI_STAT_CANNOT_BIND);
			return;
		}
		break;
	case A_WINDOW:
		if (type != UDI_ATTR_ARRAY8 || len != 8) {
			bind_fail(rd, "no window of memory", UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->window[0] = UDI_ATTR32_GET(v);
		rd->window[1] = UDI_ATTR32_GET(v + 4);
		break;
	default:
		if (value == 0) {
			bind_fail(rd, "no window of memory", UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->window_size = value;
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
	udi_pio_map(regs_mapped, gcb, 0, rd->step * CHANNEL_STEP, CHANNEL_SIZE,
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

/* ... and each interrupt ... */

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	line_t *line = &rd->line[rd->step - CHANNELS];

	new_cb->context = line;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++line->n_event_cbs < EVENT_CBS) {
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, line->channel);
		return;
	}
	rd->step++;
	bind_channel(rd);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	line_t *line = &rd->line[rd->step - CHANNELS];

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_channel_close(line->channel);
		line->channel = UDI_NULL_CHANNEL;
		bind_fail(rd, "no interrupt", st);
		return;
	}
	line->attached = TRUE;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;	/* the bridge's from now on */
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT, line->channel);
}

static void
got_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = (udi_index_t)(rd->step - CHANNELS);
	a->min_event_pend = EVENT_CBS;
	a->preprocessing_handle = rd->intr_regs;
	udi_intr_attach_req(a);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->line[rd->step - CHANNELS].channel = channel;
	udi_cb_alloc(got_attach, gcb, CB_INTR_ATTACH, rd->bus_gcb->channel);
}

static void
intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t n = rd->step - CHANNELS;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->intr_regs = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, (udi_index_t)n,
			  OPS_INTR, &rd->line[n]);
}

/* What step is next: first all channels, then all interrupts. */
static void
bind_channel(rdata_t *rd)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	if (rd->step < CHANNELS)
		udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
	else if (rd->step < CHANNELS + LINES)
		udi_pio_map(intr_mapped, rd->bus_gcb, 0,
			    (rd->step - CHANNELS) / 2 * CHANNEL_STEP, CHANNEL_SIZE,
			    intr_list, NELEM(intr_list),
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
	else {
		rd->running = TRUE;
		rd->bound_cb = NULL;
		udi_channel_event_complete(cb, UDI_OK);
	}
}

/* ---- unbind ---------------------------------------------------------------------------------- */

static void
got_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = ((dma_t *)gcb->context)->rd;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = rd;
	d->interrupt_idx = (udi_index_t)(rd->step - CHANNELS);
	udi_intr_detach_req(d);
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	line_t *line;

	udi_cb_free(UDI_GCB(cb));
	line = &rd->line[rd->step - CHANNELS];
	line->attached = FALSE;
	udi_channel_close(line->channel);
	line->channel = UDI_NULL_CHANNEL;
	teardown(rd);
}

/* Called whenever something ends while an unbind waits. */
static void
teardown(rdata_t *rd)
{
	udi_ubit32_t i;
	dma_t *d;

	for (i = 0; i < CHANNELS; i++) {
		d = &rd->dma[i];
		if (d->io != IO_NONE || d->copying ||
		    (d->busy && d->drained < MAX_DRAIN))
			return;
	}
	for (i = 0; i < CHANNELS; i++)
		stop_timer(&rd->dma[i]);
	if (rd->running) {
		rd->running = FALSE;
		rd->step = 0;
	}
	/* step counts the channels to release, then the lines to detach. */
	while (rd->step < CHANNELS) {
		d = &rd->dma[rd->step++];
		if (d->busy)
			continue;
		io(d, IO_RELEASE, L_RELEASE);
		return;
	}
	for (i = 0; i < LINES; i++)
		if (rd->line[i].attached) {
			rd->step = i + CHANNELS;
			udi_cb_alloc(got_detach, rd->dma[0].io_gcb, CB_INTR_DETACH,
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
		if (d->busy)		/* the engine may still write to it */
			udi_debug_printf("sfpdma: channel %u never ended, page lost\n",
					 (unsigned)i);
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
	udi_debug_printf("sfpdma: unbound after %u interrupts\n",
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

	if (!rd->running || rd->unbind != NULL || chan->child_ID >= CHANNELS ||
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
	if (d->copying) {
		d->child_unbind = cb;		/* copied() ends both */
		return;
	}
	answer(d, UDI_STAT_TERMINATED);
	udi_gio_unbind_ack(cb);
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
		 len > rd->window_size - params->offset_lo)
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (d->stuck)
		st = UDI_STAT_HW_PROBLEM;
	else if (d->q_n == PDMA_GIO_QUEUE)
		st = UDI_STAT_BUSY;
	else if (len == 0) {
		udi_gio_xfer_ack(cb);
		return;
	}
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	d->q[(d->q_head + d->q_n) % PDMA_GIO_QUEUE] = cb;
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
	if (!rd->running || n >= CHANNELS) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	udi_strcpy(a[0].attr_name, "gio_type");
	udi_strcpy((char *)a[0].attr_value, PDMA_GIO_TYPE);
	a[0].attr_length = sizeof PDMA_GIO_TYPE;
	a[0].attr_type = UDI_ATTR_STRING;
	udi_strcpy(a[1].attr_name, "address_locator");
	a[1].attr_value[0] = (udi_ubit8_t)('0' + n);
	a[1].attr_value[1] = 0;
	a[1].attr_length = 2;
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
