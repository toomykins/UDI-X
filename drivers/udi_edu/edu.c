/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_edu/edu.c -- UDI driver for QEMU's "edu" teaching device, a
 * udi_gio provider (edu_gio.h). Written from the register description in
 * QEMU's docs/specs/edu.rst. See PROVENANCE.md. One region, strict C90.
 *
 * The device does one factorial or one DMA transfer at a time and raises an
 * interrupt at the end. It has no reset and no way to cancel a transfer. So
 * the driver never starts a second operation, nor frees the DMA page, while
 * the device is busy. Every operation has a one second timer:
 *   - finished, but no interrupt came: complete it and say so;
 *   - still busy: fail the request, refuse new ones and keep looking until
 *     the device has finished.
 * A client that leaves gets its requests back at once. The device finishes
 * the one it has started and the driver drops the result.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include "edu_gio.h"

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

/* registers in BAR 0 */
#define R_ID		0x00	/* 0xRRrr00ed: version RR.rr */
#define R_LIVE		0x04	/* reads back inverted */
#define R_FACT		0x08
#define R_STATUS	0x20
#define  ST_BUSY	0x01
#define  ST_FACT_IRQ	0x80
#define R_ISR		0x24
#define  ISR_FACT	0x001
#define  ISR_DMA	0x100
#define R_ACK		0x64
#define R_SRC		0x80	/* these four are 8 bytes apart */
#define R_DST		0x88
#define R_COUNT		0x90
#define R_CMD		0x98
#define  CMD_RUN	0x1
#define  CMD_TO_RAM	0x2
#define  CMD_IRQ	0x4
#define REG_SIZE	0x100

#define DEV_MEM		0x40000UL	/* the buffer, in device addresses */
#define LIVE_TEST	0x5AC3A53CUL

#define EVENT_CBS	2
#define MAX_DRAIN	3	/* timeouts to sit out at unbind */

/* ---- PIO ------------------------------------------------------------------- */

/* words of the trans memory */
#define M_ARG		0	/* in: operand, or DMA source */
#define M_DST		1
#define M_COUNT		2
#define M_CMD		3	/* in, and out from L_CHECK */
#define M_STATUS	4	/* out */
#define M_ANSWER	5	/* out */
#define M_WORDS		6

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* register <- word, word <- register */
#define PUT(reg, w)	IMM(R6, (w) * 4), \
			{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, R1 }, OUT(R1, reg)
#define GET(w, reg)	IN(R1, reg), IMM(R6, (w) * 4), \
			{ UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, R1 }

#define L_PROBE		1	/* quiet the device, read ID and liveness */
#define L_INVERT	2
#define L_FACT		3
#define L_DMA		4
#define L_CHECK		5
#define L_QUIET		6

static udi_pio_trans_t reg_list[] = {
	LABEL(L_PROBE),
	GET(M_STATUS, R_ID),
	LABEL(L_INVERT),
	PUT(R_LIVE, M_ARG),
	GET(M_ANSWER, R_LIVE),
	ENDI(0),
	LABEL(L_FACT),
	IMM(R0, ST_FACT_IRQ), OUT(R0, R_STATUS),
	PUT(R_FACT, M_ARG),
	ENDI(0),
	LABEL(L_DMA),
	PUT(R_SRC, M_ARG),
	PUT(R_DST, M_DST),
	PUT(R_COUNT, M_COUNT),
	PUT(R_CMD, M_CMD),
	ENDI(0),
	LABEL(L_CHECK),
	/* The status first: once it is idle the factorial is valid. */
	GET(M_STATUS, R_STATUS),
	GET(M_ANSWER, R_FACT),
	GET(M_CMD, R_CMD),
	ENDI(0),
	LABEL(L_QUIET),
	IMM(R0, 0), OUT(R0, R_STATUS),
	IN(R0, R_ISR), OUT(R0, R_ACK),
	ENDI(0)
};

/* Interrupt preprocessing: acknowledge what is pending. None: not ours. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_ISR),
	SKIPNZ(R0), BR(9),
	OUT(R0, R_ACK),
	{ UDI_PIO_END, B2, R0 },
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

/* the trans list that is running */
enum { IO_NONE, IO_PROBE, IO_INVERT, IO_START, IO_CHECK, IO_QUIET };
/* what the device is doing */
enum { HW_IDLE, HW_FACT, HW_DMA };

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_ubit32_t	*mem;
	udi_dma_handle_t page_dmah;
	void		*page;
	udi_ubit32_t	page_bus;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_boolean_t	running;

	int		io, hw;
	udi_boolean_t	timer_on;
	udi_boolean_t	event, expired;	/* reasons to look at the device */
	udi_boolean_t	interrupted;	/* during this operation */
	udi_boolean_t	stuck;		/* a request timed out in the device */
	udi_ubit8_t	drained;

	udi_boolean_t	child_bound;
	udi_gio_xfer_cb_t *cur;
	udi_ubit32_t	cur_len;
	udi_boolean_t	copying;	/* cur is in udi_buf_write() */
	udi_ubit8_t	word[4];
	udi_gio_xfer_cb_t *q[EDU_QUEUE];
	udi_ubit8_t	q_head, q_n;

	udi_gio_bind_cb_t *child_unbind;	/* waits for copying */
	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	n_intr;
} rdata_t;

static void next(rdata_t *rd);
static void teardown(rdata_t *rd);
static void bind_page(rdata_t *rd);

/* ---- requests ------------------------------------------------------------------ */

static udi_ubit32_t
le32(const udi_ubit8_t *b)
{
	return (udi_ubit32_t)b[0] | (udi_ubit32_t)b[1] << 8 |
	       (udi_ubit32_t)b[2] << 16 | (udi_ubit32_t)b[3] << 24;
}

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

static void
flush(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb;

	while (rd->q_n > 0) {
		cb = rd->q[rd->q_head];
		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % EDU_QUEUE);
		rd->q_n--;
		udi_gio_xfer_nak(cb, st);
	}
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

static void
copy(rdata_t *rd, void *src, udi_ubit32_t len)
{
	rd->copying = TRUE;
	/* may call back before it returns: nothing after this */
	udi_buf_write(copied, UDI_GCB(rd->cur), src, len, rd->cur->data_buf, 0,
		      len, rd->path);
}

static void
copy_word(rdata_t *rd, udi_ubit32_t v)
{
	int i;

	if (rd->cur == NULL) {
		next(rd);
		return;
	}
	for (i = 0; i < 4; i++, v >>= 8)
		rd->word[i] = (udi_ubit8_t)(v & 0xFF);
	copy(rd, rd->word, 4);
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

static void
check(rdata_t *rd)
{
	rd->event = FALSE;
	io(rd, IO_CHECK, L_CHECK);
}

static void
expired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	rd->expired = TRUE;
	if (rd->io == IO_NONE)
		check(rd);
}

static void
start_timer(rdata_t *rd)
{
	udi_time_t t;

	t.seconds = 1;
	t.nanoseconds = 0;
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

/* Start the next request if the device and the driver are free. */
static void
next(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb;
	udi_gio_rw_params_t *params;
	udi_ubit32_t at;

	if (rd->unbind != NULL) {
		teardown(rd);
		return;
	}
	if (!rd->running || rd->io != IO_NONE || rd->hw != HW_IDLE ||
	    rd->copying || rd->q_n == 0)
		return;
	cb = rd->cur = rd->q[rd->q_head];
	rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % EDU_QUEUE);
	rd->q_n--;
	rd->event = rd->expired = rd->interrupted = FALSE;
	rd->cur_len = (udi_ubit32_t)cb->data_buf->buf_size;

	switch (cb->op) {
	case EDU_OP_INVERT:
	case EDU_OP_FACTORIAL:
		udi_buf_read(cb->data_buf, 0, 4, rd->word);
		rd->mem[M_ARG] = le32(rd->word);
		if (cb->op == EDU_OP_INVERT) {
			io(rd, IO_INVERT, L_INVERT);
			return;
		}
		rd->hw = HW_FACT;
		io(rd, IO_START, L_FACT);
		return;
	default:				/* READ or WRITE */
		params = cb->tr_params;
		at = (udi_ubit32_t)DEV_MEM + params->offset_lo;
		rd->mem[M_COUNT] = rd->cur_len;
		if (cb->op == UDI_GIO_OP_WRITE) {
			udi_buf_read(cb->data_buf, 0, rd->cur_len, rd->page);
			rd->mem[M_ARG] = rd->page_bus;
			rd->mem[M_DST] = at;
			rd->mem[M_CMD] = CMD_RUN | CMD_IRQ;
		} else {
			rd->mem[M_ARG] = at;
			rd->mem[M_DST] = rd->page_bus;
			rd->mem[M_CMD] = CMD_RUN | CMD_IRQ | CMD_TO_RAM;
		}
		udi_dma_mem_barrier(rd->page_dmah);
		rd->hw = HW_DMA;
		io(rd, IO_START, L_DMA);
		return;
	}
}

/* L_CHECK has read the state of a factorial or a transfer. */
static void
checked(rdata_t *rd)
{
	int was = rd->hw;
	udi_boolean_t late = rd->expired;

	rd->expired = FALSE;
	if (was == HW_FACT ? rd->mem[M_STATUS] & ST_BUSY : rd->mem[M_CMD] & CMD_RUN) {
		if (!late)
			return;		/* a stale interrupt: the timer runs on */
		if (!rd->stuck)
			udi_debug_printf("udi_edu: %s timed out\n",
					 was == HW_FACT ? "factorial" : "DMA");
		rd->stuck = TRUE;
		answer(rd, UDI_STAT_TIMEOUT);
		flush(rd, UDI_STAT_HW_PROBLEM);
		start_timer(rd);
		if (rd->unbind != NULL) {
			rd->drained++;
			teardown(rd);
		}
		return;
	}
	stop_timer(rd);
	rd->hw = HW_IDLE;
	if (rd->stuck)
		udi_debug_printf("udi_edu: the device has finished after all\n");
	else if (!rd->interrupted)
		udi_debug_printf("udi_edu: finished without an interrupt\n");
	rd->stuck = FALSE;
	if (was == HW_FACT) {
		copy_word(rd, rd->mem[M_ANSWER]);
		return;
	}
	if (rd->cur != NULL && rd->cur->op == UDI_GIO_OP_READ) {
		udi_dma_mem_barrier(rd->page_dmah);
		copy(rd, rd->page, rd->cur_len);
		return;
	}
	answer(rd, UDI_OK);
	next(rd);
}

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_edu: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t id;
	int was = rd->io;

	(void)buf;
	(void)result;
	rd->io = IO_NONE;
	switch (was) {
	case IO_PROBE:
		id = rd->mem[M_STATUS];
		if (st != UDI_OK || (id & 0xFF00FFFFUL) != 0x010000EDUL ||
		    rd->mem[M_ANSWER] != (~LIVE_TEST & 0xFFFFFFFFUL)) {
			udi_debug_printf("udi_edu: ID %08x, liveness %08x\n",
					 (unsigned)id, (unsigned)rd->mem[M_ANSWER]);
			bind_fail(rd, "not a version 1 edu device",
				  UDI_STAT_CANNOT_BIND);
			return;
		}
		udi_debug_printf("udi_edu: version %d.%d\n", (int)(id >> 24),
				 (int)((id >> 16) & 0xFF));
		bind_page(rd);
		return;
	case IO_INVERT:
		if (st != UDI_OK) {
			answer(rd, UDI_STAT_HW_PROBLEM);
			next(rd);
			return;
		}
		copy_word(rd, rd->mem[M_ANSWER]);
		return;
	case IO_START:
		start_timer(rd);
		if (rd->event)		/* it was that quick */
			check(rd);
		else
			next(rd);	/* for an unbind that waits */
		return;
	case IO_CHECK:
		checked(rd);
		/* another interrupt or the timer may have come meanwhile */
		if (rd->hw != HW_IDLE && rd->io == IO_NONE && rd->running &&
		    (rd->event || rd->expired))
			check(rd);
		return;
	default:				/* IO_QUIET */
		teardown(rd);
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
	udi_ubit16_t isr = cb->intr_result;

	(void)flags;
	rd->n_intr++;
	udi_intr_event_rdy(cb);
	if (!(rd->hw == HW_FACT && (isr & ISR_FACT)) &&
	    !(rd->hw == HW_DMA && (isr & ISR_DMA)))
		return;
	rd->event = rd->interrupted = TRUE;
	if (rd->io == IO_NONE)
		check(rd);
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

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

	rd->regs = h;
	rd->mem[M_ARG] = LIVE_TEST;
	io(rd, IO_PROBE, L_PROBE);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_pio_map(regs_mapped, gcb, UDI_PCI_BAR_0, 0, REG_SIZE, reg_list,
		    NELEM(reg_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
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
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		bind_fail(rd, "no bus", st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h);

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_pio_map(intr_mapped, gcb, UDI_PCI_BAR_0, 0, REG_SIZE, intr_list,
		    NELEM(intr_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_page(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	 udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;

	(void)gap;
	(void)must_swap;			/* only bytes go in the page */
	if (mem == NULL) {
		bind_fail(rd, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->page = mem;
	rd->page_dmah = h;
	if (!single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < EDU_MEM_SIZE) {
		bind_fail(rd, "DMA memory in pieces", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->page_bus = sg->scgth_elements.el32p[0].block_busaddr;
	udi_buf_path_alloc(got_path, gcb);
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
	udi_dma_mem_alloc(got_page, gcb, constraints, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, EDU_MEM_SIZE, 0);
}

static void
bind_page(rdata_t *rd)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED }
	};

	udi_dma_constraints_attr_set(got_constraints, rd->bus_gcb, rd->constraints,
				     attrs, NELEM(attrs), 0);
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

	rd->intr_regs = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, rd);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_channel_event_cb_t *cb;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_event_cbs < EVENT_CBS) {
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, rd->intr_channel);
		return;
	}
	rd->running = TRUE;
	cb = rd->bound_cb;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		bind_fail(rd, "no interrupt", st);
		return;
	}
	rd->intr_attached = TRUE;
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT, rd->intr_channel);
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
leave_bus(rdata_t *rd)
{
	udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	leave_bus(rd);
}

/* Called whenever something ends while an unbind waits: once more after the
 * device is quiet, with running FALSE. */
static void
teardown(rdata_t *rd)
{
	if (rd->io != IO_NONE || rd->copying)
		return;
	if (rd->running) {
		if (rd->hw != HW_IDLE && rd->drained < MAX_DRAIN)
			return;
		stop_timer(rd);
		rd->running = FALSE;
		io(rd, IO_QUIET, L_QUIET);
		return;
	}
	if (rd->intr_attached)
		udi_cb_alloc(got_detach, rd->io_gcb, CB_INTR_DETACH,
			     rd->bus_gcb->channel);
	else
		leave_bus(rd);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	if (rd->page != NULL) {
		if (rd->hw == HW_DMA)	/* the device may still write to it */
			udi_debug_printf("udi_edu: DMA never ended, page lost\n");
		else
			udi_dma_free(rd->page_dmah);
	}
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
	udi_debug_printf("udi_edu: unbound after %u interrupts\n",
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
	udi_gio_bind_ack(cb, EDU_MEM_SIZE, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->child_bound = FALSE;
	flush(rd, UDI_STAT_TERMINATED);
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

	switch (cb->op) {
	case UDI_GIO_OP_READ:
	case UDI_GIO_OP_WRITE:
		/* the device does not check what it is given */
		if (params->offset_hi != 0 || params->offset_lo > EDU_MEM_SIZE ||
		    len > EDU_MEM_SIZE - params->offset_lo)
			st = UDI_STAT_NOT_UNDERSTOOD;
		else if (len == 0) {
			udi_gio_xfer_ack(cb);
			return;
		}
		break;
	case EDU_OP_FACTORIAL:
	case EDU_OP_INVERT:
		if (len != 4)
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
	}
	if (st == UDI_OK && !rd->child_bound)
		st = UDI_STAT_TERMINATED;
	if (st == UDI_OK && rd->stuck)
		st = UDI_STAT_HW_PROBLEM;
	if (st == UDI_OK && rd->q_n == EDU_QUEUE)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % EDU_QUEUE] = cb;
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
		udi_strcpy((char *)a[0].attr_value, "edu");
		a[0].attr_length = 4;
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
