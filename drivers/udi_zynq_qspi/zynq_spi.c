/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_zynq_qspi/zynq_spi.c -- SPI and flash controllers of AMD's
 * (Xilinx's) Zynq-7000, ZynqMP and Versal: the udi_gio provider.
 *
 * Each chip select is a udi_gio child with a queue. One request runs at a
 * time. While one child holds its chip select, the others wait. See
 * zynq_spi.h for what the controllers' own files do.
 *
 * A request ends in one of two ways. zq_finish() leaves the controller as it
 * is. zq_fail() resets it first, because of an error, or because the client or
 * the whole driver is being unbound. The timer runs whenever we wait for the
 * controller, so one of them always comes.
 */
#include "zynq_spi.h"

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

#define EVENT_CBS	2
#define DMA_SPARE	8		/* bytes after the buffer */

/* the attributes read at bind */
enum { A_KIND, A_CLOCK, A_WINDOW_SIZE, A_WINDOW, A_MUX_SIZE, A_NUM_CS,
       A_COMPATIBLE, A_MAX_HZ };

static const struct {
	const char	*compatible;
	const kind_t	*kind;
} kinds[] = {
	{ "xlnx,zynq-spi-r1p6", &zq_spi },
	{ "cdns,spi-r1p6", &zq_spi },
	{ "xlnx,zynq-qspi-1.0", &zq_qspi },
	{ "xlnx,zynqmp-qspi-1.0", &zq_gqspi },
	{ "xlnx,versal-ospi-1.0", &zq_ospi }
};

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;	/* the chip select */
} chan_t;

static void next(rdata_t *rd);
static void teardown(rdata_t *rd);
static void bind_fail(rdata_t *rd, const char *why, udi_status_t st);

/* ---- trans lists ------------------------------------------------------------------ */

#define ADD(rd, rs)	{ UDI_PIO_ADD + (rd), B4, (rs) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define R7		UDI_PIO_R7

/* Do what the script in the trans memory says. The result is 1 if the
 * controller did not play along. */
static udi_pio_trans_t script_list[] = {
	LOAD(R5, M_COUNT),
	IMM(R2, M_SCRIPT * 4),
	LABEL(1),
	SKIPNZ(R5), ENDI(0),
	LDM(R2, R0), ADDI(R2, 4),
	MOV(R4, R0), ANDI(R4, 0xFFFF),		/* the register */
	SHR(R0, 16),				/* what to do */
	LDM(R2, R3),				/* the value */
	IMM(R1, M_DATA * 4),
	SKIPNZ(R0), BR(10),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(11),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(12),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(13),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(14),
	BR(16),
	LABEL(10),				/* DO_WRITE */
	{ UDI_PIO_OUT_IND + R3, B4, R4 },
	BR(9),
	LABEL(11),				/* DO_READ */
	{ UDI_PIO_IN_IND + R3, B4, R4 }, STM(R2, R3),
	BR(9),
	LABEL(12),				/* DO_FIFO_OUT */
	REP(UDI_PIO_REP_OUT_IND, R4, 0),
	BR(9),
	LABEL(13),				/* DO_FIFO_IN */
	REP(UDI_PIO_REP_IN_IND, R4, 0),
	BR(9),
	LABEL(14),				/* DO_DRAIN */
	SKIPNZ(R3), BR(9),
	IN(R0, 0x04), ANDI(R0, 0x10), SKIPNZ(R0), BR(9),
	IN(R0, 0x20), ADDI(R3, MINUS(1)),
	BR(14),
	LABEL(16),				/* DO_BANK */
	IMM(R7, 0x10), SHL(R7, 16),		/* one more in the address */
	LOAD(R0, M_OFFSET),			/* the register's first value */
	LABEL(17),
	SKIPNZ(R3), BR(9),
	{ UDI_PIO_OUT_IND + R0, B4, R4 },
	IMM(R6, 100), STM(R1, R6),		/* tries, kept in M_DATA */
	LABEL(18),
	{ UDI_PIO_IN_IND + R6, B4, R4 },
	ANDI(R6, 2), SKIPNZ(R6), BR(19),
	{ UDI_PIO_DELAY, B2, 1 },
	LDM(R1, R6), ADDI(R6, MINUS(1)), STM(R1, R6),
	SKIPNZ(R6), ENDI(1),
	BR(18),
	LABEL(19),
	{ UDI_PIO_IN_IND + R6, B4, R4 },
	SHR(R6, 8), ANDI(R6, 0xFF), STM(R1, R6),
	ADDI(R1, 4), ADDI(R3, MINUS(1)), ADD(R0, R7),
	BR(17),
	LABEL(9),
	ADDI(R2, 4), ADDI(R5, MINUS(1)),
	BR(1)
};

#define L_IN	1
#define L_OUT	2
#define L_FIFO	3

static udi_pio_trans_t window_list[] = {
	LABEL(L_IN),
	LOAD(R2, M_OFFSET), IMM(R1, M_DATA * 4), LOAD(R3, M_WORDS),
	REP(UDI_PIO_REP_IN_IND, R2, 1),
	ENDI(0),
	LABEL(L_OUT),
	LOAD(R2, M_OFFSET), IMM(R1, M_DATA * 4), LOAD(R3, M_WORDS),
	REP(UDI_PIO_REP_OUT_IND, R2, 0),
	ENDI(0),
	LABEL(L_FIFO),
	LOAD(R2, M_OFFSET), IMM(R1, M_DATA * 4), LOAD(R3, M_WORDS),
	REP(UDI_PIO_REP_IN_IND, R2, 0),
	ENDI(0)
};

/* What comes after a trans list, a sync, a copy or a wait. A request whose
 * client has gone is stopped here. A DMA engine cannot be stopped: it would
 * keep its address and count, and put the next data there. So wait for it. */
static void
go_on(rdata_t *rd, step_t *then)
{
	if (rd->active && rd->cancel && !rd->stopping && !rd->dma_runs)
		zq_fail(rd, UDI_STAT_TERMINATED, NULL);
	else
		then(rd);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	rd->busy = FALSE;
	if (st != UDI_OK || result != 0) {
		udi_debug_printf("zynqspi: register access failed\n");
		if (rd->bound_cb != NULL) {
			bind_fail(rd, "access failed", UDI_STAT_CANNOT_BIND);
			return;
		}
		if (rd->active && !rd->stopping) {
			zq_fail(rd, UDI_STAT_HW_PROBLEM, "access failed");
			return;
		}
	}
	go_on(rd, rd->then);
}

static void
io(rdata_t *rd, udi_pio_handle_t h, udi_index_t label, step_t *then)
{
	udi_assert(!rd->busy);
	rd->busy = TRUE;
	rd->then = then;
	udi_pio_trans(io_done, rd->io_gcb, h, label, NULL, rd->mem);
}

void
zq_script(rdata_t *rd)
{
	rd->mem[M_COUNT] = 0;
}

void
zq_do(rdata_t *rd, udi_ubit32_t what, udi_ubit32_t value)
{
	udi_ubit32_t n = rd->mem[M_COUNT]++;

	udi_assert(n < SCRIPT_MAX);
	rd->mem[M_SCRIPT + 2 * n] = what;
	rd->mem[M_SCRIPT + 2 * n + 1] = value;
}

void
zq_run(rdata_t *rd, step_t *then)
{
	io(rd, rd->regs, 0, then);
}

void
zq_run_mux(rdata_t *rd, step_t *then)
{
	io(rd, rd->mux, 0, then);
}

void
zq_window_in(rdata_t *rd, step_t *then)
{
	io(rd, rd->window, L_IN, then);
}

void
zq_window_out(rdata_t *rd, step_t *then)
{
	io(rd, rd->window, L_OUT, then);
}

void
zq_window_fifo(rdata_t *rd, step_t *then)
{
	io(rd, rd->window, L_FIFO, then);
}

/* ---- waiting ---------------------------------------------------------------------- */

static void
expired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	step_t *look = rd->look;

	rd->timer_on = FALSE;
	rd->look = NULL;
	go_on(rd, look);
}

static void
start_timer(rdata_t *rd, udi_ubit32_t us, step_t *look)
{
	udi_time_t t;

	t.seconds = us / 1000000UL;
	t.nanoseconds = us % 1000000UL * 1000;
	rd->look = look;
	rd->timer_on = TRUE;
	udi_timer_start(expired, rd->timer_gcb, t);
}

static void
stop_timer(rdata_t *rd)
{
	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = FALSE;
	rd->look = NULL;
}

void
zq_delay(rdata_t *rd, udi_ubit32_t us, step_t *then)
{
	rd->delaying = TRUE;
	start_timer(rd, us, then);
}

/* The interrupt ends this. The timer is for the case that it gets lost. */
void
zq_wait(rdata_t *rd, udi_ubit32_t bytes, step_t *look)
{
	rd->delaying = FALSE;
	rd->strikes = 0;
	rd->wait_us = bytes * 8 * 1000 / (rd->hz / 1000 + 1) + 1;
	rd->waits_for = look;
	if (rd->event) {
		/* It may be a late one, of something that the timer found. Then
		 * look() finds nothing and waits again. */
		rd->event = FALSE;
		go_on(rd, look);
		return;
	}
	rd->event_bits = 0;
	start_timer(rd, rd->wait_us * 2 + 1000, look);
}

/* An interrupt is off once it has come, so from here on only the timer looks. */
void
zq_look_again(rdata_t *rd)
{
	if (++rd->strikes >= STRIKES)
		zq_fail(rd, UDI_STAT_TIMEOUT, "a transfer did not end");
	else
		start_timer(rd, rd->wait_us / 2 + 500, rd->waits_for);
}

/* ---- data --------------------------------------------------------------------------- */

void
zq_fetch(rdata_t *rd, udi_ubit32_t n)
{
	udi_ubit8_t *b = rd->bytes;
	udi_ubit32_t i;

	udi_assert(n <= sizeof rd->bytes);
	rd->part = n;
	if (rd->send && n != 0)
		udi_buf_read(rd->cur->data_buf, rd->done, n, b);
	else
		udi_memset(b, 0xFF, n);
	for (i = n; i % 4 != 0; i++)
		b[i] = 0xFF;
	for (i = 0; i < (n + 3) / 4; i++, b += 4)
		rd->mem[M_DATA + i] = b[0] | (udi_ubit32_t)b[1] << 8 |
			(udi_ubit32_t)b[2] << 16 | (udi_ubit32_t)b[3] << 24;
}

/* The client of the request that was being copied has gone. */
static void
unbind_copied(rdata_t *rd)
{
	udi_gio_bind_cb_t *u = rd->child_unbind;
	udi_gio_xfer_cb_t *cb = rd->cur;

	rd->child_unbind = NULL;
	rd->cur = NULL;
	udi_gio_xfer_nak(cb, UDI_STAT_TERMINATED);
	udi_gio_unbind_ack(u);
	/* Its hold ends too, also if this was only the limits. */
	if (rd->active || rd->held) {
		rd->active = rd->cancel = TRUE;
		zq_fail(rd, UDI_STAT_TERMINATED, NULL);
	} else
		next(rd);
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	rd->copying = FALSE;
	rd->cur->data_buf = buf;
	if (rd->child_unbind != NULL) {
		unbind_copied(rd);
		return;
	}
	if (!rd->active) {			/* limits */
		udi_gio_xfer_cb_t *cb = rd->cur;

		rd->cur = NULL;
		udi_gio_xfer_ack(cb);
		next(rd);
		return;
	}
	rd->done += rd->part;
	go_on(rd, rd->after_copy);
}

static void
copy(rdata_t *rd, udi_ubit8_t *from, udi_ubit32_t n)
{
	rd->copying = TRUE;
	/* This may call back before it returns: nothing after it. */
	udi_buf_write(copied, UDI_GCB(rd->cur), from, n, rd->cur->data_buf,
		      rd->done, n, rd->path);
}

void
zq_store(rdata_t *rd, udi_ubit8_t *from, udi_ubit32_t n, step_t *then)
{
	rd->part = n;
	if (!rd->receive || n == 0) {
		rd->done += n;
		then(rd);
		return;
	}
	rd->after_copy = then;
	copy(rd, from, n);
}

static void
synced(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->busy = FALSE;
	go_on(rd, rd->then);
}

void
zq_sync(rdata_t *rd, step_t *then)
{
	rd->busy = TRUE;
	rd->then = then;
	rd->n_dma++;
	udi_dma_sync(synced, rd->io_gcb, rd->dma_handle, 0, 0, UDI_DMA_IN);
}

/* ---- the end of a request ------------------------------------------------------------- */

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

void
zq_finish(rdata_t *rd)
{
	rd->held = rd->keep;
	rd->active = FALSE;
	answer(rd, rd->result);
	next(rd);
}

static void
stopped(rdata_t *rd)
{
	rd->stopping = rd->cancel = FALSE;
	rd->event = FALSE;
	rd->keep = FALSE;
	zq_finish(rd);
}

void
zq_fail(rdata_t *rd, udi_status_t st, const char *why)
{
	if (why != NULL)
		udi_debug_printf("zynqspi: chip select %u: %s\n",
				 (unsigned)rd->cur_cs, why);
	stop_timer(rd);
	rd->dma_runs = FALSE;
	rd->result = st;
	rd->stopping = TRUE;
	rd->final = FALSE;
	rd->after_reset = stopped;
	rd->kind->reset(rd);
}

/* ---- requests --------------------------------------------------------------------------- */

static udi_ubit32_t
fastest(rdata_t *rd, udi_ubit32_t n)
{
	udi_ubit32_t hz = rd->kind->max_hz;

	if (rd->cs[n].max_hz != 0 && rd->cs[n].max_hz < hz)
		hz = rd->cs[n].max_hz;
	return hz;
}

/*
 * The smallest divisor for a clock not above hz. Less than 1 Hz does not
 * count, or the limits that we report would be refused. Returns FALSE if even
 * the slowest clock is faster.
 */
static udi_boolean_t
divide(rdata_t *rd, udi_ubit32_t hz)
{
	udi_ubit32_t least = hz < rd->clock ? rd->clock / (hz + 1) + 1 : 1, div;

	if (hz == 0)
		return FALSE;
	div = rd->kind->min_div;
	if (rd->kind->flags & K_LINEAR_DIV) {
		if (least > div)
			div = (least + 1) & ~1UL;
	} else
		while (div < least)
			div *= 2;
	if (div > rd->kind->max_div)
		return FALSE;
	rd->div = div;
	rd->hz = rd->clock / div;
	return TRUE;
}

static void
put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

/* The answer to SPI_GIO_OP_LIMITS, in rd->bytes. This does not disturb a
 * hold: hz and div belong to a request that has begun. */
static void
limits(rdata_t *rd, udi_ubit32_t n)
{
	udi_ubit32_t flags = rd->kind->can, max = fastest(rd, n);
	udi_ubit32_t least = rd->clock / rd->kind->min_div;

	if ((rd->kind->flags & K_FLASH_OPS) &&
	    (rd->has_window || !(rd->kind->flags & K_WINDOW)))
		flags |= SPI_LIM_F_FLASH;
	put32(rd->bytes + SPI_LIM_FLAGS, flags);
	put32(rd->bytes + SPI_LIM_LENGTH, XFER_MAX);
	put32(rd->bytes + SPI_LIM_MIN_HZ, rd->clock / rd->kind->max_div);
	put32(rd->bytes + SPI_LIM_MAX_HZ, max < least ? max : least);
	put32(rd->bytes + SPI_LIM_WORDS, 0x80);		/* 8 */
	put32(rd->bytes + SPI_LIM_CS, n);
}

/* Check XFER, SEND or RECEIVE. */
static udi_status_t
prepare(rdata_t *rd, udi_gio_rw_params_t *params, udi_size_t len)
{
	udi_ubit32_t lo = params->offset_lo, hz = params->offset_hi;
	udi_ubit32_t bits = SPI_GIO_WORD_OF(lo), max = fastest(rd, rd->cur_cs);

	if ((lo & ~SPI_GIO_KNOWN) != 0 || bits > 32 ||
	    ((lo & SPI_GIO_HOLD) && (lo & (SPI_GIO_NO_CS | SPI_GIO_LOOP))))
		return UDI_STAT_NOT_UNDERSTOOD;
	if ((bits != 0 && bits != 8) || (lo & 0xFF & ~rd->kind->can) ||
	    (rd->op == SPI_GIO_OP_XFER && len != 0 && (rd->kind->can & SPI_LIM_F_HALF)))
		return UDI_STAT_NOT_SUPPORTED;
	if (rd->held) {
		if (((lo ^ rd->held_lo) & ~SPI_GIO_HOLD) != 0 || hz != rd->held_hz)
			return UDI_STAT_NOT_UNDERSTOOD;
	} else if (!divide(rd, hz == 0 || hz > max ? max : hz))
		return UDI_STAT_NOT_UNDERSTOOD;
	rd->mode = lo & (SPI_GIO_CPHA | SPI_GIO_CPOL);
	rd->no_cs = (lo & SPI_GIO_NO_CS) != 0;
	rd->keep = (lo & SPI_GIO_HOLD) != 0;
	rd->send = rd->op != SPI_GIO_OP_RECEIVE;
	rd->receive = rd->op != SPI_GIO_OP_SEND;
	return UDI_OK;
}

static udi_status_t
prepare_flash(rdata_t *rd, udi_gio_rw_params_t *params, udi_size_t len)
{
	udi_ubit32_t how = params->offset_hi, at = params->offset_lo;
	udi_ubit32_t end = how & SPI_FLASH_ADDR4 ? ALL_ONES : 0xFFFFFFUL;
	udi_ubit32_t hz = SPI_FLASH_KHZ(how) * 1000, max = fastest(rd, rd->cur_cs);

	/* 20 bits of kHz do not overflow */
	if (rd->held || SPI_FLASH_COMMAND(how) == 0 || at > end ||
	    (len != 0 && (udi_ubit32_t)len - 1 > end - at) ||
	    !divide(rd, hz == 0 || hz > max ? max : hz))
		return UDI_STAT_NOT_UNDERSTOOD;
	rd->mode = 0;
	rd->no_cs = rd->keep = rd->send = FALSE;
	rd->receive = TRUE;
	rd->flash_at = at;
	rd->flash_how = how;
	return UDI_OK;
}

static udi_gio_xfer_cb_t *
dequeue(cs_t *cs)
{
	udi_gio_xfer_cb_t *cb = cs->q[cs->q_head];

	cs->q_head = (udi_ubit8_t)((cs->q_head + 1) % SPI_GIO_QUEUE);
	cs->q_n--;
	return cb;
}

/* Start the next request if the controller and the driver are free. */
static void
next(rdata_t *rd)
{
	udi_ubit32_t i, n;
	udi_gio_rw_params_t *params;
	udi_size_t len;
	udi_status_t st;

	if (rd->unbind != NULL) {
		teardown(rd);
		return;
	}
	while (rd->running && !rd->busy && !rd->active && !rd->copying &&
	       rd->cur == NULL) {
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
		rd->op = rd->cur->op;
		rd->done = 0;
		params = rd->cur->tr_params;
		len = rd->cur->data_buf != NULL ? rd->cur->data_buf->buf_size : 0;
		if (rd->op == SPI_GIO_OP_LIMITS) {
			if (len != SPI_LIMITS_SIZE) {
				answer(rd, UDI_STAT_NOT_UNDERSTOOD);
				continue;
			}
			limits(rd, n);
			copy(rd, rd->bytes, SPI_LIMITS_SIZE);
			return;
		}
		if (rd->op != SPI_GIO_OP_XFER &&
		    (!(rd->kind->flags & K_FLASH_OPS) ||
		     (rd->op != SPI_GIO_OP_SEND && rd->op != SPI_GIO_OP_RECEIVE &&
		      rd->op != SPI_GIO_OP_READ_FLASH)))
			st = UDI_STAT_NOT_SUPPORTED;
		else if (params == NULL || len > XFER_MAX)
			st = UDI_STAT_NOT_UNDERSTOOD;
		else if (rd->op == SPI_GIO_OP_READ_FLASH)
			st = prepare_flash(rd, params, len);
		else
			st = prepare(rd, params, len);
		rd->len = (udi_ubit32_t)len;
		rd->was_held = rd->held;
		if (st == UDI_OK && rd->kind->check != NULL)
			st = rd->kind->check(rd);
		if (st != UDI_OK || (rd->op == SPI_GIO_OP_READ_FLASH && len == 0)) {
			answer(rd, st);
			continue;
		}
		if (rd->op != SPI_GIO_OP_READ_FLASH) {
			rd->held_lo = params->offset_lo;
			rd->held_hz = params->offset_hi;
		}
		rd->result = UDI_OK;
		rd->active = TRUE;
		rd->kind->start(rd);
		return;
	}
}

/* The client of cur_cs is gone, and with it its request and its hold. */
static void
drop(rdata_t *rd)
{
	answer(rd, UDI_STAT_TERMINATED);
	if (!rd->active && !rd->held)
		return;
	rd->active = rd->cancel = TRUE;
	/* What runs now sees it when it is done. */
	if (!rd->busy && !rd->stopping && !rd->dma_runs)
		zq_fail(rd, UDI_STAT_TERMINATED, NULL);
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
	step_t *look = rd->look;

	(void)flags;
	rd->event_bits = cb->intr_result;
	rd->event = TRUE;
	rd->n_intr++;
	udi_intr_event_rdy(cb);
	if (rd->timer_on && !rd->delaying) {
		stop_timer(rd);
		rd->event = FALSE;
		go_on(rd, look);
	}
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("zynqspi: bind failed: %s\n", why);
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
	rd->regs = rd->window = rd->mux = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb);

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

static void got_mem(udi_cb_t *gcb, void *mem);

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

static void got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len);

static void
get_attr(rdata_t *rd)
{
	static const char *const names[] = {
		"compatible%u", "plat_clock_frequency", "plat_reg1_size",
		"plat_reg1_base", "plat_reg2_size", "spi_num_cs",
		"spi_cs%u_compatible", "spi_cs%u_max_hz"
	};

	/* the first compatible string has no number */
	udi_snprintf(rd->attr_name, sizeof rd->attr_name,
		     rd->attr == A_KIND && rd->attr_n == 0 ? "compatible" : names[rd->attr],
		     (unsigned)rd->attr_n);
	udi_instance_attr_get(got_attr, rd->bus_gcb, rd->attr_name, 0,
			      rd->attr_value, sizeof rd->attr_value);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	rd->attr = A_KIND;
	get_attr(rd);
}

static void regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h);

static void
got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;
	cs_t *cs = &rd->cs[rd->attr_n % MAX_CS];
	udi_boolean_t number = type == UDI_ATTR_UBIT32 && len == 4;
	udi_ubit8_t *b = (udi_ubit8_t *)rd->attr_value;
	udi_ubit32_t value = number ? UDI_ATTR32_GET(b) : 0, i;

	switch (rd->attr) {
	case A_KIND:
		if (type == UDI_ATTR_STRING && len > 1 && len <= COMPAT_SIZE) {
			b[len - 1] = '\0';
			for (i = 0; i < NELEM(kinds); i++)
				if (udi_strcmp((char *)b, kinds[i].compatible) == 0)
					rd->kind = kinds[i].kind;
		}
		if (rd->kind == NULL && ++rd->attr_n < 8) {
			get_attr(rd);
			return;
		}
		if (rd->kind == NULL) {
			bind_fail(rd, "unknown kind", UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->attr_n = 0;
		break;
	case A_CLOCK:
		/* The lower bound keeps the slowest SPI clock above 1 kHz. */
		if (value < 1000000UL) {
			bind_fail(rd, "clock frequency unknown", UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->clock = value;
		break;
	case A_WINDOW_SIZE:
		rd->window_size = value;
		break;
	case A_WINDOW:
		/* 64 bits, the lowest byte first */
		if (type == UDI_ATTR_ARRAY8 && len == 8 &&
		    (b[4] | b[5] | b[6] | b[7]) == 0)
			rd->trigger = UDI_ATTR32_GET(b);
		rd->has_window = (rd->kind->flags & K_WINDOW) && rd->trigger != 0 &&
				 rd->window_size >= rd->kind->min_window;
		if ((rd->kind->flags & (K_WINDOW | K_NO_WINDOW)) == K_WINDOW &&
		    !rd->has_window) {
			bind_fail(rd, "no window", UDI_STAT_CANNOT_BIND);
			return;
		}
		break;
	case A_MUX_SIZE:
		rd->has_mux = (rd->kind->flags & K_MUX) && value >= 4;
		break;
	case A_NUM_CS:
		rd->n_cs = number ? value : 1;
		if (rd->n_cs == 0 || rd->n_cs > rd->kind->max_cs) {
			bind_fail(rd, "0 or too many chip selects", UDI_STAT_CANNOT_BIND);
			return;
		}
		break;
	case A_COMPATIBLE:
		if (type == UDI_ATTR_STRING && len > 1 && len <= COMPAT_SIZE) {
			udi_memcpy(cs->compatible, b, len);
			cs->compatible[len - 1] = '\0';
			cs->compat_len = (udi_ubit8_t)len;
		}
		break;
	default:
		cs->max_hz = value;
		rd->attr = A_NUM_CS;		/* round again */
		rd->attr_n++;
		break;
	}
	if (rd->attr_n < rd->n_cs || rd->attr < A_NUM_CS) {
		rd->attr++;
		get_attr(rd);
		return;
	}
	udi_pio_map(regs_mapped, rd->bus_gcb, 0, 0, rd->kind->reg_size,
		    script_list, NELEM(script_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void identified(rdata_t *rd);

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t i;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->regs = h;
	zq_script(rd);
	READ(rd, rd->kind->id_reg);
	for (i = 0; i < rd->kind->n_saved; i++)
		READ(rd, rd->kind->saved[i]);
	zq_run(rd, identified);
}

static void window_mapped(udi_cb_t *gcb, udi_pio_handle_t h);
static void map_mux(rdata_t *rd);

static void
identified(rdata_t *rd)
{
	udi_ubit32_t id = GOT(rd, 0), i;

	if (id == ALL_ONES || (id & rd->kind->id_mask) != rd->kind->id) {
		bind_fail(rd, "another controller, or none", UDI_STAT_CANNOT_BIND);
		return;
	}
	for (i = 0; i < rd->kind->n_saved; i++)
		rd->saved[i] = GOT(rd, 1 + i);
	if (!rd->has_window) {
		map_mux(rd);
		return;
	}
	udi_pio_map(window_mapped, rd->bus_gcb, 1, 0, rd->kind->min_window,
		    window_list, NELEM(window_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
window_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "window not mapped", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->window = h;
	map_mux(rd);
}

static void mux_mapped(udi_cb_t *gcb, udi_pio_handle_t h);
static void set_up_dma(rdata_t *rd);

static void
map_mux(rdata_t *rd)
{
	if (!rd->has_mux) {
		set_up_dma(rd);
		return;
	}
	udi_pio_map(mux_mapped, rd->bus_gcb, 2, 0, 4, script_list,
		    NELEM(script_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER,
		    0, 0);
}

static void got_mux(rdata_t *rd);

static void
mux_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "multiplexer not mapped", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->mux = h;
	zq_script(rd);
	READ(rd, 0);
	zq_run_mux(rd, got_mux);
}

static void
got_mux(rdata_t *rd)
{
	rd->saved_mux = GOT(rd, 0);
	set_up_dma(rd);
}

static void got_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st);
static void silence(rdata_t *rd);

static void
set_up_dma(rdata_t *rd)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 2 },
		{ UDI_DMA_ELEMENT_LENGTH_BITS, 15 }
	};

	if (!(rd->kind->flags & K_DMA)) {
		silence(rd);
		return;
	}
	rd->have_constraints = FALSE;		/* attr_set consumes them */
	udi_dma_constraints_attr_set(got_constraints, rd->bus_gcb, rd->constraints,
				     attrs, NELEM(attrs), 0);
}

static void got_dma_mem(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
			udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap);

static void
got_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st)
{
	rdata_t *rd = gcb->context;

	rd->constraints = c;
	rd->have_constraints = TRUE;
	if (st != UDI_OK) {
		bind_fail(rd, "DMA constraints", st);
		return;
	}
	udi_dma_mem_alloc(got_dma_mem, gcb, c, UDI_DMA_IN | UDI_DMA_NEVERSWAP,
			  1, DMA_SIZE + DMA_SPARE, 0);
}

static void
got_dma_mem(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	    udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;

	(void)gap;
	(void)single;
	(void)must_swap;
	rd->dma_handle = h;
	rd->have_dma = TRUE;
	if (mem == NULL || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < DMA_SIZE + DMA_SPARE ||
	    sg->scgth_elements.el32p[0].block_busaddr % 4 != 0) {
		bind_fail(rd, "DMA memory unusable", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->dma_mem = mem;
	rd->dma_address = sg->scgth_elements.el32p[0].block_busaddr;
	silence(rd);
}

static void silenced(rdata_t *rd);

/* Whatever firmware left the controller doing, end it before the interrupt can
 * come. */
static void
silence(rdata_t *rd)
{
	rd->touched = TRUE;
	rd->after_reset = silenced;
	rd->kind->reset(rd);
}

static void intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h);

static void
silenced(rdata_t *rd)
{
	udi_pio_map(intr_mapped, rd->bus_gcb, 0, 0, rd->kind->reg_size,
		    rd->kind->intr_list, rd->kind->intr_size,
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void got_intr_channel(udi_cb_t *gcb, udi_channel_t channel);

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

static void got_attach(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->intr_channel = channel;
	udi_cb_alloc(got_attach, gcb, CB_INTR_ATTACH, rd->bus_gcb->channel);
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

static void got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_channel_close(rd->intr_channel);
		bind_fail(rd, "no interrupt", st);
		return;
	}
	rd->intr_attached = TRUE;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;	/* the bridge's from now on */
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT, rd->intr_channel);
}

static void got_path(udi_cb_t *gcb, udi_buf_path_t path);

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
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;
	udi_channel_event_cb_t *cb = rd->bound_cb;

	rd->path = path;
	rd->have_path = TRUE;
	udi_debug_printf("zynqspi: %s, %u chip selects, clock %u Hz\n",
			 rd->kind->compatible, (unsigned)rd->n_cs, (unsigned)rd->clock);
	rd->running = TRUE;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, UDI_OK);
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

static void
mux_restored(rdata_t *rd)
{
	rd->has_mux = FALSE;
	teardown(rd);
}

/* Called whenever something ends while an unbind waits. */
static void
teardown(rdata_t *rd)
{
	/* A request always ends: the timer sees to that. */
	if (rd->busy || rd->copying || rd->active || rd->timer_on)
		return;
	rd->running = FALSE;
	if (rd->touched) {
		rd->touched = FALSE;
		rd->final = TRUE;
		rd->after_reset = teardown;
		rd->kind->reset(rd);
		return;
	}
	if (rd->has_mux && !UDI_HANDLE_IS_NULL(rd->mux, udi_pio_handle_t)) {
		zq_script(rd);
		WRITE(rd, 0, rd->saved_mux);
		zq_run_mux(rd, mux_restored);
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
	udi_pio_unmap(rd->window);
	udi_pio_unmap(rd->mux);
	udi_pio_unmap(rd->intr_regs);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->have_dma)
		udi_dma_free(rd->dma_handle);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("zynqspi: unbound after %u DMA transfers and %u interrupts\n",
			 (unsigned)rd->n_dma, (unsigned)rd->n_intr);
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
