/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_parport/parport.c -- UDI driver for the PC parallel port with a
 * printer, a udi_gio provider (parport_gio.h). It uses the three registers of
 * the standard port and the compatibility mode of IEEE 1284. See
 * PROVENANCE.md. One region, strict C90.
 *
 * A burst sends up to 16 bytes, each after the printer has shown itself
 * ready. Then the driver waits for the interrupt that the printer's nAck
 * causes and sends the next one. The port has no bit that tells whether an
 * interrupt was its own. So its interrupt is only enabled while the driver
 * waits, and the handler, which claims it only then, disables it again.
 *
 * A timer looks after ports whose interrupt gets lost. If that happens
 * repeatedly, or the port has no interrupt, the timer alone drives it.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include "parport_gio.h"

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

#define REG_SET		0	/* the same number on both buses */
#define R_DATA		0
#define R_STATUS	1
#define  ST_NBUSY	0x80
#define  ST_PAPER_OUT	0x20
#define  ST_SELECT	0x10
#define  ST_NFAULT	0x08
#define  ST_LINES	(ST_NBUSY | ST_PAPER_OUT | ST_SELECT | ST_NFAULT)
#define  ST_READY	(ST_NBUSY | ST_SELECT | ST_NFAULT)
#define R_CONTROL	2
#define  CT_STROBE	0x01
#define  CT_NINIT	0x04
#define  CT_SELECT	0x08
#define  CT_INTR	0x10
#define  CT_IDLE	(CT_NINIT | CT_SELECT)	/* data lines driven */
#define REG_SIZE	3

#define BURST		16	/* 50 to 200 us */
#define POLLS		8	/* status reads, 1 us apart, for one byte */
#define INIT_US		50	/* shortest nInit pulse in IEEE 1284 */

#define EVENT_CBS	2
#define TICK_INTR_MS	100	/* the timer behind an interrupt */
#define TICK_POLL_MS	1	/* the timer without one */
#define MAX_MISSED	4	/* interrupts, before the timer takes over */
#define FAULT_SECONDS	1
#define BUSY_SECONDS	30

/* ---- PIO ------------------------------------------------------------------- */

/* The memory: three words, then the bytes of the burst. */
#define M_COUNT		0	/* in: bytes; out: those not sent */
#define M_INTR		4	/* in: CT_INTR, or 0 for a port without */
#define M_STATUS	8	/* out: the status register */
#define M_DATA		12
#define M_SIZE		(M_DATA + BURST)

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
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B1, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B1, UDI_PIO_Z }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B1, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B1, (reg) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define AND(r, v)	{ UDI_PIO_AND_IMM + (r), B1, (v) }
#define OR(r, v)	{ UDI_PIO_OR_IMM + (r), B1, (v) }
#define ORR(r, s)	{ UDI_PIO_OR + (r), B1, (s) }
#define XOR(r, s)	{ UDI_PIO_XOR + (r), B1, (s) }
#define ADD(r, v)	{ UDI_PIO_ADD_IMM + (r), B2, (v) }
#define COPY(to, from)	{ UDI_PIO_LOAD + UDI_PIO_DIRECT + (from), B1, (to) }
/* register <- word, word <- register */
#define GET(r, at)	IMM(R6, at), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define PUT(at, r)	IMM(R6, at), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }

#define L_PROBE		1
#define L_SEND		2
#define L_STATUS	3
#define L_RESET		4
#define L_QUIET		5
#define L_BYTE		10
#define L_POLL		11
#define L_READY		12
#define L_ARMED		13
#define L_LAST		14
#define L_STROBE	15

/* results of L_SEND */
#define SENT_ALL	0	/* no bytes were left, and the printer is ready */
#define SENT_BURST	1	/* the interrupt will tell when it is */
#define SENT_BLOCKED	2	/* it is not, for some time */
#define SENT_RETRY	3	/* it has just become ready */

static udi_pio_trans_t reg_list[] = {
	/* Is there a port? The data register reads back what drives the lines. */
	LABEL(L_PROBE),
	IMM(R0, CT_IDLE), OUT(R0, R_CONTROL),
	IMM(R0, 0x55), OUT(R0, R_DATA), IN(R1, R_DATA), XOR(R1, R0),
	SKIPZ(R1), ENDI(1),
	IMM(R0, 0xAA), OUT(R0, R_DATA), IN(R1, R_DATA), XOR(R1, R0),
	SKIPZ(R1), ENDI(1),
	IN(R1, R_CONTROL), AND(R1, 0x0F), IMM(R0, CT_IDLE), XOR(R1, R0),
	SKIPZ(R1), ENDI(1),
	ENDI(0),

	/* R2 points to the next byte, R3 counts them, R5 is CT_INTR or 0. */
	LABEL(L_SEND),
	GET(R3, M_COUNT),
	GET(R5, M_INTR),
	IMM(R2, M_DATA),
	LABEL(L_BYTE),
	IMM(R4, POLLS),
	LABEL(L_POLL),
	IN(R0, R_STATUS),
	COPY(R1, R0), AND(R1, ST_LINES), IMM(R7, ST_READY), XOR(R1, R7),
	SKIPNZ(R1), BR(L_READY),
	DELAY(1),
	ADD(R4, 0xFFFF), SKIPZ(R4), BR(L_POLL),
	/* Not ready. Enable the interrupt, unless it still is, and look once
	 * more: nAck may have come in between. The other lines stay. */
	PUT(M_COUNT, R3),
	PUT(M_STATUS, R0),
	IN(R1, R_CONTROL), AND(R1, CT_INTR), XOR(R1, R5),
	SKIPNZ(R1), BR(L_ARMED),
	IN(R1, R_CONTROL), ORR(R1, R5), OUT(R1, R_CONTROL),
	IN(R0, R_STATUS), AND(R0, ST_LINES), IMM(R7, ST_READY), XOR(R0, R7),
	SKIPNZ(R0), ENDI(SENT_RETRY),
	LABEL(L_ARMED),
	ENDI(SENT_BLOCKED),

	LABEL(L_READY),
	SKIPNZ(R3), BR(L_LAST),
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R2, B1, R1 }, OUT(R1, R_DATA),
	DELAY(1),
	IMM(R1, CT_IDLE),
	/* The interrupt is for the last byte. nAck may come right after the
	 * strobe, so it is enabled before. */
	ADD(R3, 0xFFFF), SKIPNZ(R3), ORR(R1, R5),
	OR(R1, CT_STROBE), OUT(R1, R_CONTROL),
	DELAY(1),
	AND(R1, 0xFF & ~CT_STROBE), OUT(R1, R_CONTROL),
	DELAY(1),
	ADD(R2, 1),
	SKIPZ(R3), BR(L_BYTE),
	PUT(M_COUNT, R3),
	ENDI(SENT_BURST),

	/* The interrupt did not come if it is still enabled. */
	LABEL(L_LAST),
	PUT(M_COUNT, R3),
	IN(R1, R_CONTROL), AND(R1, CT_INTR),
	SKIPNZ(R1), ENDI(SENT_ALL),
	IMM(R0, CT_IDLE), OUT(R0, R_CONTROL), IN(R0, R_STATUS),
	ENDI(SENT_ALL),

	LABEL(L_STATUS),
	IN(R0, R_STATUS), PUT(M_STATUS, R0),
	ENDI(0),

	LABEL(L_RESET),
	IMM(R0, CT_SELECT), OUT(R0, R_CONTROL),
	DELAY(INIT_US),
	IMM(R0, CT_IDLE), OUT(R0, R_CONTROL),
	ENDI(0),

	/* QEMU raises its interrupt when this disables it. The read of the
	 * status, harmless elsewhere, takes that back. */
	LABEL(L_QUIET),
	IMM(R0, CT_IDLE), OUT(R0, R_CONTROL), IN(R0, R_STATUS),
	ENDI(0)
};

/* Interrupt preprocessing. Not enabled: not ours. Disabling it makes sure that
 * another device's interrupt on this line is claimed once at most. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_CONTROL),
	COPY(R1, R0), AND(R1, CT_INTR),
	SKIPNZ(R1), BR(9),
	AND(R0, 0xFF & ~CT_INTR), OUT(R0, R_CONTROL),
	IN(R0, R_STATUS),			/* QEMU's acknowledgement */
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
enum { IO_NONE, IO_PROBE, IO_SEND, IO_STATUS, IO_RESET, IO_QUIET };

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_ubit8_t	*mem;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_boolean_t	running;

	int		io;
	udi_boolean_t	armed;		/* the port's interrupt may be enabled */
	udi_boolean_t	timer_on;
	udi_boolean_t	go;		/* time to try another burst */
	udi_boolean_t	late;		/* because of the timer */
	udi_ubit8_t	missed;		/* interrupts in a row */
	udi_timestamp_t	progress;	/* when the printer took a byte */

	udi_boolean_t	child_bound;
	udi_gio_xfer_cb_t *cur;		/* the write in progress */
	udi_size_t	cur_at;		/* bytes of it that are sent */
	udi_ubit32_t	burst;		/* bytes given to L_SEND */
	udi_gio_xfer_cb_t *q[PARPORT_QUEUE];
	udi_ubit8_t	q_head, q_n;
	udi_gio_xfer_cb_t *status_cb, *reset_cb;
	udi_boolean_t	copying;	/* status_cb is in udi_buf_write() */
	udi_ubit8_t	answer[PARPORT_STATUS_SIZE];
	udi_ubit32_t	total;

	udi_gio_bind_cb_t *child_unbind;	/* waits for copying */
	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	n_intr;
} rdata_t;

static void next(rdata_t *rd);
static void teardown(rdata_t *rd);
static void map_intr(rdata_t *rd);

#define WORD(rd, at)	(*(udi_ubit32_t *)(void *)((rd)->mem + (at)))

/* ---- requests ------------------------------------------------------------------ */

/* End the write in progress and, if it failed, those behind it. */
static void
end_writes(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->cur;
	int n = rd->q_n;		/* not what a client sends in reply */

	rd->cur = NULL;
	if (st == UDI_OK) {
		udi_gio_xfer_ack(cb);
		return;
	}
	if (cb != NULL)
		udi_gio_xfer_nak(cb, st);
	while (n-- > 0 && rd->q_n > 0) {
		cb = rd->q[rd->q_head];
		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % PARPORT_QUEUE);
		rd->q_n--;
		udi_gio_xfer_nak(cb, st);
	}
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	udi_gio_xfer_cb_t *cb = rd->status_cb;
	udi_gio_bind_cb_t *u = rd->child_unbind;

	rd->copying = FALSE;
	rd->status_cb = NULL;
	cb->data_buf = buf;
	if (u == NULL) {
		udi_gio_xfer_ack(cb);
	} else {
		rd->child_unbind = NULL;
		udi_gio_xfer_nak(cb, UDI_STAT_TERMINATED);
		udi_gio_unbind_ack(u);
	}
	next(rd);
}

static void
put32(udi_ubit8_t *b, udi_ubit32_t v)
{
	int i;

	for (i = 0; i < 4; i++, v >>= 8)
		b[i] = (udi_ubit8_t)(v & 0xFF);
}

static void
answer_status(rdata_t *rd)
{
	udi_ubit32_t reg = WORD(rd, M_STATUS), st = 0;

	if (rd->status_cb == NULL) {		/* unbound meanwhile */
		next(rd);
		return;
	}
	if (!(reg & ST_NBUSY))
		st |= PARPORT_ST_BUSY;
	if (reg & ST_PAPER_OUT)
		st |= PARPORT_ST_PAPER_OUT;
	if (!(reg & ST_SELECT))
		st |= PARPORT_ST_OFFLINE;
	if (!(reg & ST_NFAULT))
		st |= PARPORT_ST_FAULT;
	put32(rd->answer, st);
	put32(rd->answer + 4, rd->total);
	rd->copying = TRUE;
	/* may call back before it returns: nothing after this */
	udi_buf_write(copied, UDI_GCB(rd->status_cb), rd->answer,
		      PARPORT_STATUS_SIZE, rd->status_cb->data_buf, 0,
		      PARPORT_STATUS_SIZE, rd->path);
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

static udi_boolean_t
use_intr(rdata_t *rd)
{
	return rd->intr_attached && rd->missed < MAX_MISSED;
}

static void
expired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	rd->go = rd->late = TRUE;
	next(rd);
}

static void
start_timer(rdata_t *rd)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = (use_intr(rd) ? TICK_INTR_MS : TICK_POLL_MS) * 1000000UL;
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

/* Do what is most urgent, if the registers are free. */
static void
next(rdata_t *rd)
{
	udi_size_t left;

	if (rd->io != IO_NONE || rd->copying || rd->bus_gcb == NULL)
		return;
	if (rd->cur == NULL) {
		stop_timer(rd);
		rd->go = FALSE;
		if (rd->armed) {
			rd->armed = FALSE;
			io(rd, IO_QUIET, L_QUIET);
			return;
		}
	}
	if (rd->unbind != NULL) {
		teardown(rd);
		return;
	}
	if (!rd->running)
		return;
	if (rd->reset_cb != NULL) {
		io(rd, IO_RESET, L_RESET);
		return;
	}
	if (rd->status_cb != NULL) {
		io(rd, IO_STATUS, L_STATUS);
		return;
	}
	if (rd->cur == NULL) {
		if (rd->q_n == 0)
			return;
		rd->cur = rd->q[rd->q_head];
		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % PARPORT_QUEUE);
		rd->q_n--;
		rd->cur_at = 0;
		rd->progress = udi_time_current();
		rd->go = TRUE;
		rd->late = FALSE;
	}
	if (!rd->go) {
		if (!rd->timer_on)
			start_timer(rd);
		return;
	}
	stop_timer(rd);
	rd->go = FALSE;
	left = rd->cur->data_buf->buf_size - rd->cur_at;
	rd->burst = left < BURST ? (udi_ubit32_t)left : BURST;
	if (rd->burst != 0)
		udi_buf_read(rd->cur->data_buf, rd->cur_at, rd->burst,
			     rd->mem + M_DATA);
	WORD(rd, M_COUNT) = rd->burst;
	WORD(rd, M_INTR) = use_intr(rd) ? CT_INTR : 0;
	rd->armed = rd->intr_attached;
	io(rd, IO_SEND, L_SEND);
}

/* L_SEND has ended. */
static void
sent(rdata_t *rd, udi_ubit16_t result)
{
	udi_ubit32_t n = rd->burst - WORD(rd, M_COUNT);
	udi_ubit32_t reg = WORD(rd, M_STATUS), waited;
	udi_boolean_t late = rd->late;

	rd->total += n;
	rd->late = FALSE;
	if (rd->cur == NULL)
		return;				/* its client has left */
	rd->cur_at += n;
	if (late && rd->intr_attached && rd->missed < MAX_MISSED &&
	    (n != 0 || result == SENT_ALL) && ++rd->missed == MAX_MISSED)
		udi_debug_printf("udi_parport: no interrupts, using the timer\n");
	if (result == SENT_ALL) {
		rd->armed = FALSE;
		end_writes(rd, UDI_OK);
		return;
	}
	if (n != 0) {
		rd->progress = udi_time_current();
		return;
	}
	if (result == SENT_RETRY) {
		rd->go = TRUE;
		return;
	}
	waited = udi_time_since(rd->progress).seconds;
	if (waited >= BUSY_SECONDS) {
		udi_debug_printf("udi_parport: the printer stays busy\n");
		end_writes(rd, UDI_STAT_TIMEOUT);
	} else if (waited >= FAULT_SECONDS &&
		   ((reg ^ ST_READY) & (ST_LINES & ~ST_NBUSY)) != 0) {
		udi_debug_printf("udi_parport: printer out of paper, off line or in "
				 "error, status %02x\n", (unsigned)reg);
		end_writes(rd, UDI_STAT_HW_PROBLEM);
	}
}

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_parport: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_gio_xfer_cb_t *cb;
	int was = rd->io;

	(void)buf;
	rd->io = IO_NONE;
	switch (was) {
	case IO_PROBE:
		if (st != UDI_OK || result != 0)
			bind_fail(rd, "no port at this address", UDI_STAT_CANNOT_BIND);
		else
			map_intr(rd);
		return;
	case IO_SEND:
		if (st == UDI_OK)
			sent(rd, result);
		else
			end_writes(rd, UDI_STAT_HW_PROBLEM);
		break;
	case IO_STATUS:
		if (st == UDI_OK) {
			answer_status(rd);
			return;
		}
		cb = rd->status_cb;
		rd->status_cb = NULL;
		if (cb != NULL)
			udi_gio_xfer_nak(cb, UDI_STAT_HW_PROBLEM);
		break;
	case IO_RESET:
		cb = rd->reset_cb;
		rd->reset_cb = NULL;
		if (cb != NULL && st == UDI_OK)
			udi_gio_xfer_ack(cb);
		else if (cb != NULL)
			udi_gio_xfer_nak(cb, UDI_STAT_HW_PROBLEM);
		break;
	default:				/* IO_QUIET */
		break;
	}
	next(rd);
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
	if (rd->cur == NULL)
		return;
	rd->missed = 0;
	rd->late = FALSE;
	rd->go = TRUE;
	next(rd);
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

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->regs = h;
	io(rd, IO_PROBE, L_PROBE);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_pio_map(regs_mapped, gcb, REG_SET, 0, REG_SIZE, reg_list, NELEM(reg_list),
		    UDI_PIO_NEVERSWAP | UDI_PIO_STRICTORDER, 0, 0);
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
	udi_mem_alloc(got_mem, gcb, M_SIZE, UDI_MEM_MOVABLE);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));	/* an unbind will not see it */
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
	udi_debug_printf("udi_parport: parallel port, %s\n",
			 rd->intr_attached ? "interrupts" : "polled");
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

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		/* Many a port has none. The handle and the channel remain
		 * the driver's until the unbind. */
		udi_buf_path_alloc(got_path, rd->bus_gcb);
		return;
	}
	rd->intr_attached = TRUE;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;	/* the bridge's now */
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

static void
map_intr(rdata_t *rd)
{
	udi_pio_map(intr_mapped, rd->bus_gcb, REG_SET, 0, REG_SIZE, intr_list,
		    NELEM(intr_list), UDI_PIO_NEVERSWAP | UDI_PIO_STRICTORDER, 0, 0);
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

/* From next(), when the port is quiet, and after the detach. */
static void
teardown(rdata_t *rd)
{
	rd->running = FALSE;
	if (rd->intr_attached)
		udi_cb_alloc(got_detach, rd->io_gcb, CB_INTR_DETACH,
			     rd->bus_gcb->channel);
	else
		udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	/* The environment closes only bind channels by itself. */
	if (!UDI_HANDLE_IS_NULL(rd->intr_channel, udi_channel_t))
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
	udi_debug_printf("udi_parport: unbound after %u bytes, %u interrupts\n",
			 (unsigned)rd->total, (unsigned)rd->n_intr);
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
	udi_gio_bind_ack(cb, 0, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_gio_xfer_cb_t *x;

	rd->child_bound = FALSE;
	end_writes(rd, UDI_STAT_TERMINATED);
	x = rd->reset_cb;
	rd->reset_cb = NULL;
	if (x != NULL)
		udi_gio_xfer_nak(x, UDI_STAT_TERMINATED);
	if (rd->copying) {
		rd->child_unbind = cb;		/* copied() ends both */
		return;
	}
	x = rd->status_cb;
	rd->status_cb = NULL;
	if (x != NULL)
		udi_gio_xfer_nak(x, UDI_STAT_TERMINATED);
	udi_gio_unbind_ack(cb);
	next(rd);				/* disable the interrupt */
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_status_t st = UDI_OK;

	switch (cb->op) {
	case UDI_GIO_OP_WRITE:
		if (rd->q_n == PARPORT_QUEUE)
			st = UDI_STAT_BUSY;
		break;
	case PARPORT_OP_STATUS:
		if (len != PARPORT_STATUS_SIZE)
			st = UDI_STAT_NOT_UNDERSTOOD;
		else if (rd->status_cb != NULL)
			st = UDI_STAT_BUSY;
		break;
	case PARPORT_OP_RESET:
		if (len != 0)
			st = UDI_STAT_NOT_UNDERSTOOD;
		else if (rd->reset_cb != NULL)
			st = UDI_STAT_BUSY;
		break;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
	}
	if (st == UDI_OK && !rd->child_bound)
		st = UDI_STAT_TERMINATED;
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	if (cb->op == PARPORT_OP_STATUS) {
		rd->status_cb = cb;
	} else if (cb->op == PARPORT_OP_RESET) {
		rd->reset_cb = cb;
		end_writes(rd, UDI_STAT_ABORTED);
	} else if (len == 0) {
		udi_gio_xfer_ack(cb);
		return;
	} else {
		rd->q[(rd->q_head + rd->q_n) % PARPORT_QUEUE] = cb;
		rd->q_n++;
	}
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
		udi_strcpy((char *)a[0].attr_value, PARPORT_GIO_TYPE);
		a[0].attr_length = sizeof PARPORT_GIO_TYPE;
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
	next(rd);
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
