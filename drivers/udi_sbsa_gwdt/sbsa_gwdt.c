/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_sbsa_gwdt/sbsa_gwdt.c -- UDI driver for the Generic Watchdog of
 * Arm's Server Base System Architecture, a udi_x_wdt provider. See
 * PROVENANCE.md. One region, strict C90.
 *
 * The watchdog compares the system counter with a value that a refresh sets to
 * the counter plus an offset. The first time the counter gets there, the
 * watchdog raises signal WS0, an interrupt, and waits for the offset again. Then
 * it raises WS1, which resets the system. So the offset is half the timeout.
 *
 * WS0 is not used. udi_x_wdt has no warning, and only a refresh takes the
 * signal away: a handler would have to do what the client has failed to do.
 *
 * Writing any of the registers is a refresh too, and takes effect at once.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#ifndef UDI_X_WDT_VERSION
#define UDI_X_WDT_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_wdt.h>

#define META_BUS	1
#define META_WDT	2

#define OPS_BUS		1
#define OPS_WDT		2

#define CB_BUS_BIND	1
#define CB_GCB		2

/* Register sets, in the order of the device tree binding. All registers have
 * 32 bits. */
#define REGSET_CONTROL	0
#define REGSET_REFRESH	1

/* control frame */
#define R_WCS		0x000	/* control and status */
#define  WCS_EN		0x01UL
#define  WCS_WS1	0x04UL	/* expired; survives the reset it causes */
#define R_WOR		0x008	/* offset, bits 31 to 0 */
#define R_WORU		0x00C	/* bits 47 to 32, from revision 1 on */
#define R_IIDR		0xFCC	/* identification */
#define  IIDR_REVISION	0xF0000UL
#define CONTROL_SIZE	0xFD0
/* refresh frame */
#define R_WRR		0x000	/* any write */
#define REFRESH_SIZE	0x004

/* The system counter's rate. With less than 2 kHz a millisecond would not be a
 * step, and the arithmetic below takes 31 bits. */
#define MIN_HZ		2000UL
#define MAX_HZ		0x7FFFFFFFUL

#define MIN_MS		1UL
#define DEFAULT_MS	60000UL	/* START without a timeout when none is set */

#define MAX_REQ		8

/* ---- PIO -------------------------------------------------------------------- */

/* words of the trans memory */
#define M_IIDR		0	/* out */
#define M_WCS		1	/* out: read back */
#define M_LOW		2	/* out: read back */
#define M_HIGH		3	/* out: read back */
#define M_WLOW		4	/* in */
#define M_WHIGH		5	/* in */
#define M_WIDE		6	/* in: not 0 if there is R_WORU */
#define M_WORDS		7

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
/* skip the next instruction if the watchdog has no R_WORU */
#define IF_WIDE		{ UDI_PIO_CSKIP + R2, B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }

#define L_STATE		1	/* only read */
#define L_BIND		2	/* only the identification */
#define L_START		3	/* the offset, enable, count from the start */
#define L_SET		4	/* the offset, stopped */
#define L_STOP		5
#define L_PING		6	/* in the refresh frame, then L_STATE */

static udi_pio_trans_t control_list[] = {
	LABEL(L_BIND),
	IN(R1, R_IIDR), STORE(M_IIDR, R1),
	ENDI(0),

	LABEL(L_START),
	LOAD(R2, M_WIDE),
	/* It may be counting, and each write starts a count with what the two
	 * halves then hold. The largest upper half keeps that a long one. */
	IMM(R1, 0xFFFF), IF_WIDE, OUT(R1, R_WORU),
	LOAD(R1, M_WLOW), OUT(R1, R_WOR),
	LOAD(R1, M_WHIGH), IF_WIDE, OUT(R1, R_WORU),
	IMM(R1, WCS_EN), OUT(R1, R_WCS),
	BR(L_STATE),

	LABEL(L_SET),
	LOAD(R2, M_WIDE),
	/* It can be enabled and expired: then an offset would start it. */
	IMM(R1, 0), OUT(R1, R_WCS),
	LOAD(R1, M_WLOW), OUT(R1, R_WOR),
	LOAD(R1, M_WHIGH), IF_WIDE, OUT(R1, R_WORU),
	BR(L_STATE),

	LABEL(L_STOP),
	IMM(R1, 0), OUT(R1, R_WCS),
	LABEL(L_STATE),
	LOAD(R2, M_WIDE),
	IN(R1, R_WCS), STORE(M_WCS, R1),
	IN(R1, R_WOR), STORE(M_LOW, R1),
	IMM(R1, 0), IF_WIDE, IN(R1, R_WORU),
	STORE(M_HIGH, R1),
	ENDI(0)
};

static udi_pio_trans_t refresh_list[] = {
	IMM(R1, 0), OUT(R1, R_WRR),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state -------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

/* 64 bits, which C90 does not have */
typedef struct {
	udi_ubit32_t	high, low;
} wide_t;

/* who waits for the trans list that runs */
enum { W_NONE, W_BIND, W_REQUEST, W_POWER };

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb;
	udi_pio_handle_t control, refresh;
	udi_ubit32_t	*mem;
	udi_boolean_t	running;	/* the driver, not the timer */

	udi_index_t	attr;		/* the attribute being read */
	udi_ubit8_t	attr_value[4];
	udi_ubit32_t	hz;		/* of the system counter */
	udi_ubit32_t	max_ms;
	udi_ubit8_t	boot_status;

	/* the hardware, as last read */
	udi_ubit32_t	wcs;
	wide_t		offset;
	udi_boolean_t	known;		/* somebody has set that offset */

	int		work;		/* W_* */
	udi_index_t	label;		/* L_*, of that work */

	/* the child */
	udi_boolean_t	child_bound;
	udi_x_wdt_bind_cb_t *child_unbind;
	udi_x_wdt_ctrl_cb_t *cur;
	udi_x_wdt_ctrl_cb_t *q[MAX_REQ];
	udi_ubit8_t	q_head, q_n;

	/* power */
	udi_mgmt_cb_t	*power;		/* SUSPEND or RESUME, until it is done */
	udi_ubit8_t	power_op;
	udi_boolean_t	suspended;	/* requests wait */
	udi_boolean_t	saved_counting;
	wide_t		saved_offset;

	udi_mgmt_cb_t	*unbind;
} rdata_t;

static void next(rdata_t *rd);

/* ---- time to counter ticks and back ------------------------------------------------- */

static wide_t
multiply(udi_ubit32_t a, udi_ubit32_t b)
{
	udi_ubit32_t low = (a & 0xFFFF) * (b & 0xFFFF);
	udi_ubit32_t mid = (a >> 16) * (b & 0xFFFF) + (low >> 16);
	udi_ubit32_t mid2 = (a & 0xFFFF) * (b >> 16) + (mid & 0xFFFF);
	wide_t w;

	w.low = mid2 << 16 | (low & 0xFFFF);
	w.high = (a >> 16) * (b >> 16) + (mid >> 16) + (mid2 >> 16);
	return w;
}

static wide_t
add(wide_t w, udi_ubit32_t n)
{
	w.low += n;
	if (w.low < n)
		w.high++;
	return w;
}

/* Rounds down. by has at most 31 bits. */
static wide_t
divide(wide_t w, udi_ubit32_t by)
{
	udi_ubit32_t rest = 0;
	int i;

	for (i = 0; i < 64; i++) {
		rest = rest << 1 | w.high >> 31;
		w.high = w.high << 1 | w.low >> 31;
		w.low <<= 1;
		if (rest >= by) {
			rest -= by;
			w.low |= 1;
		}
	}
	return w;
}

/* The offset for half of this timeout, rounded up. */
static wide_t
offset_of(const rdata_t *rd, udi_ubit32_t ms)
{
	return divide(add(multiply(ms, rd->hz), 1999), 2000);
}

/* The timeout of an offset of up to 48 bits. offset_of(ms) gives ms again. An
 * offset of 0 gives 0, which means "not known". */
static udi_ubit32_t
ms_of(const rdata_t *rd, wide_t offset)
{
	wide_t ms = multiply(offset.low, 2000);

	if (offset.high == 0 && offset.low == 0)
		return 0;
	ms.high += offset.high * 2000;
	ms = divide(ms, rd->hz);
	if (ms.high != 0)
		return 0xFFFFFFFFUL;
	return ms.low != 0 ? ms.low : 1;
}

/* ---- the hardware's state --------------------------------------------------------- */

/* After WS1 it is still enabled, but nothing more will happen. */
static udi_boolean_t
counting(const rdata_t *rd)
{
	return (rd->wcs & (WCS_EN | WCS_WS1)) == WCS_EN;
}

/* 0: not known. A power-on clears the enable bit but not the offset, so what a
 * watchdog that is off holds at bind can be anything. */
static udi_ubit32_t
timeout(const rdata_t *rd)
{
	return rd->known ? ms_of(rd, rd->offset) : 0;
}

static void
fill_ack(const rdata_t *rd, udi_x_wdt_ctrl_cb_t *cb)
{
	cb->flags = counting(rd) ? UDI_X_WDT_F_RUNNING : 0;
	cb->boot_status = rd->boot_status;
	cb->reserved = 0;
	cb->timeout_ms = timeout(rd);
	cb->time_left_ms = 0;
}

/* ---- the engine ------------------------------------------------------------------ */

static void trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result);

static void
bind_failed(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_sbsa_gwdt: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

/* The identification has been read, or the state after it. */
static void
bind_step(rdata_t *rd, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;
	udi_ubit32_t iidr = rd->mem[M_IIDR];
	wide_t most;

	if (st != UDI_OK || iidr == 0xFFFFFFFFUL) {
		bind_failed(rd, "no watchdog answers", UDI_STAT_NOT_RESPONDING);
		return;
	}
	if (rd->label == L_BIND) {
		rd->mem[M_WIDE] = iidr & IIDR_REVISION;
		most.high = rd->mem[M_WIDE] != 0 ? 0xFFFF : 0;
		most.low = 0xFFFFFFFFUL;
		rd->max_ms = ms_of(rd, most);
		rd->work = W_BIND;
		rd->label = L_STATE;
		udi_pio_trans(trans_done, rd->io_gcb, rd->control, L_STATE, NULL, rd->mem);
		return;
	}
	rd->boot_status = rd->wcs & WCS_WS1 ? UDI_X_WDT_BOOT_WATCHDOG :
		UDI_X_WDT_BOOT_UNKNOWN;
	rd->running = TRUE;
	udi_debug_printf("udi_sbsa_gwdt: %s, id 0x%x, counter at %u Hz\n",
			 counting(rd) ? "left running" :
			 rd->wcs & WCS_WS1 ? "expired" : "stopped",
			 (unsigned)iidr, (unsigned)rd->hz);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, UDI_OK);
}

static void
power_done(rdata_t *rd, udi_status_t st)
{
	udi_mgmt_cb_t *cb = rd->power;

	rd->power = NULL;
	/* A driver that failed to resume still answers requests. */
	rd->suspended = rd->power_op == UDI_DMGMT_SUSPEND && st == UDI_OK;
	udi_devmgmt_ack(cb, 0, st);
}

/* Do the registers hold what the list has written? */
static udi_boolean_t
took(const rdata_t *rd)
{
	udi_boolean_t same = rd->offset.low == rd->mem[M_WLOW] &&
		rd->offset.high == rd->mem[M_WHIGH];

	switch (rd->label) {
	case L_START:
		return same && (rd->wcs & WCS_EN) != 0;
	case L_SET:
		return same && !(rd->wcs & WCS_EN);
	case L_STOP:
		return !(rd->wcs & WCS_EN);
	default:
		return TRUE;
	}
}

static void
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_x_wdt_ctrl_cb_t *cb = rd->cur;
	int work = rd->work;

	(void)buf;
	(void)result;
	rd->work = W_NONE;
	/* Bits 3 to 31 are zeros, unless nothing answers. */
	if (st == UDI_OK && rd->label != L_BIND && rd->mem[M_WCS] == 0xFFFFFFFFUL)
		st = UDI_STAT_NOT_RESPONDING;
	if (st == UDI_OK && rd->label != L_BIND) {
		rd->wcs = rd->mem[M_WCS];
		rd->offset.low = rd->mem[M_LOW];
		rd->offset.high = rd->mem[M_HIGH] & 0xFFFF;
	}
	if (st != UDI_OK || !took(rd)) {
		st = UDI_STAT_HW_PROBLEM;
		udi_debug_printf("udi_sbsa_gwdt: operation %u failed, status 0x%x, offset 0x%x%08x\n",
				 (unsigned)rd->label, (unsigned)rd->mem[M_WCS], (unsigned)rd->offset.high,
				 (unsigned)rd->offset.low);
	}
	/* RESUME writes back what was there, known or not. */
	if ((rd->wcs & WCS_EN) || (st == UDI_OK && work == W_REQUEST && rd->label == L_SET))
		rd->known = TRUE;
	switch (work) {
	case W_BIND:
		bind_step(rd, st);
		return;
	case W_POWER:
		power_done(rd, st);
		break;
	default:
		rd->cur = NULL;
		fill_ack(rd, cb);
		udi_x_wdt_ctrl_ack(cb, st);
		break;
	}
	next(rd);
}

static void
refreshed(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	if (st != UDI_OK) {
		trans_done(gcb, buf, st, result);
		return;
	}
	udi_pio_trans(trans_done, gcb, rd->control, L_STATE, NULL, rd->mem);
}

/* offset: for the labels that write it */
static void
begin(rdata_t *rd, int work, udi_index_t label, wide_t offset)
{
	rd->work = work;
	rd->label = label;
	rd->mem[M_WLOW] = offset.low;
	rd->mem[M_WHIGH] = offset.high;
	/* may call back before it returns: nothing after this */
	if (label == L_PING)
		udi_pio_trans(refreshed, rd->io_gcb, rd->refresh, 0, NULL, NULL);
	else
		udi_pio_trans(trans_done, rd->io_gcb, rd->control, label, NULL, rd->mem);
}

static void
request(rdata_t *rd, const udi_x_wdt_ctrl_cb_t *cb)
{
	udi_ubit32_t ms = cb->timeout_ms;
	wide_t offset = rd->offset;

	switch (cb->op) {
	case UDI_X_WDT_START:
		if (ms == 0 && timeout(rd) == 0)
			ms = rd->max_ms < DEFAULT_MS ? rd->max_ms : DEFAULT_MS;
		if (ms != 0)
			offset = offset_of(rd, ms);
		begin(rd, W_REQUEST, L_START, offset);
		return;
	case UDI_X_WDT_SET_TIMEOUT:
		begin(rd, W_REQUEST, counting(rd) ? L_START : L_SET, offset_of(rd, ms));
		return;
	case UDI_X_WDT_RESET_NOW:
		begin(rd, W_REQUEST, L_START, offset_of(rd, MIN_MS));
		return;
	case UDI_X_WDT_STOP:
		begin(rd, W_REQUEST, L_STOP, offset);
		return;
	case UDI_X_WDT_PING:
		begin(rd, W_REQUEST, L_PING, offset);
		return;
	default:				/* GET_STATUS */
		begin(rd, W_REQUEST, L_STATE, offset);
		return;
	}
}

/*
 * The watchdog must not expire while nobody can refresh it, so SUSPEND stops
 * it. RESUME writes the offset again, as it may be lost, and starts a full
 * count if it was counting.
 */
static void
power(rdata_t *rd)
{
	if (rd->power_op == UDI_DMGMT_SUSPEND) {
		rd->saved_counting = counting(rd);
		rd->saved_offset = rd->offset;
		begin(rd, W_POWER, L_STOP, rd->offset);
	} else {
		begin(rd, W_POWER, rd->saved_counting ? L_START : L_SET, rd->saved_offset);
	}
}

/* The engine is free: what now? */
static void
next(rdata_t *rd)
{
	udi_x_wdt_bind_cb_t *u = rd->child_unbind;

	if (rd->work != W_NONE)
		return;
	if (u != NULL) {
		rd->child_unbind = NULL;
		udi_x_wdt_unbind_ack(u);
	}
	if (rd->power != NULL) {
		power(rd);
		return;
	}
	if (rd->unbind != NULL) {
		rd->running = FALSE;
		udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
		return;
	}
	if (rd->q_n == 0 || rd->suspended)
		return;
	rd->cur = rd->q[rd->q_head];
	rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % MAX_REQ);
	rd->q_n--;
	request(rd, rd->cur);
}

/* ---- udi_x_wdt provider ------------------------------------------------------------ */

static void
wdt_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
wdt_bind_req(udi_x_wdt_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (cb->meta_version != UDI_X_WDT_VERSION) {
		cb->meta_version = UDI_X_WDT_VERSION;
		udi_x_wdt_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (!rd->running || rd->child_bound || rd->unbind != NULL) {
		udi_x_wdt_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	cb->max_req = MAX_REQ;
	cb->n_ind = 0;
	cb->instance_flags = 0;
	cb->caps = UDI_X_WDT_CAP_STOP | UDI_X_WDT_CAP_RESET_NOW |
		UDI_X_WDT_CAP_SET_TIMEOUT;
	if (rd->boot_status != UDI_X_WDT_BOOT_UNKNOWN)
		cb->caps |= UDI_X_WDT_CAP_BOOT_STATUS;
	cb->flags = counting(rd) ? UDI_X_WDT_F_RUNNING : 0;
	cb->boot_status = rd->boot_status;
	cb->min_timeout_ms = MIN_MS;
	cb->max_timeout_ms = rd->max_ms;
	cb->step_ms = 1;
	cb->timeout_ms = timeout(rd);
	udi_x_wdt_bind_ack(cb, UDI_OK);
}

/* The watchdog stays as it is: a client that wants it stopped says so first
 * (udi_x_wdt.h). */
static void
wdt_unbind_req(udi_x_wdt_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_x_wdt_ctrl_cb_t *q;

	rd->child_bound = FALSE;
	while (rd->q_n > 0) {
		q = rd->q[rd->q_head];
		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % MAX_REQ);
		rd->q_n--;
		fill_ack(rd, q);
		udi_x_wdt_ctrl_ack(q, UDI_STAT_TERMINATED);
	}
	rd->child_unbind = cb;		/* after the request that is running */
	next(rd);
}

static void
wdt_ctrl_req(udi_x_wdt_ctrl_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_status_t st = UDI_OK;

	switch (cb->op) {
	case UDI_X_WDT_SET_TIMEOUT:
		if (cb->timeout_ms == 0)
			st = UDI_STAT_NOT_UNDERSTOOD;
		/* FALLTHROUGH */
	case UDI_X_WDT_START:
		if (cb->timeout_ms > rd->max_ms)
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	case UDI_X_WDT_STOP:
	case UDI_X_WDT_PING:
	case UDI_X_WDT_GET_STATUS:
	case UDI_X_WDT_RESET_NOW:
		break;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
	}
	if (!rd->child_bound)
		st = UDI_STAT_INVALID_STATE;
	if (st == UDI_OK && rd->q_n == MAX_REQ)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		fill_ack(rd, cb);
		udi_x_wdt_ctrl_ack(cb, st);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % MAX_REQ] = cb;
	rd->q_n++;
	next(rd);
}

/* ---- bind, in the order of the functions --------------------------------------------- */

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->control = rd->refresh = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	wide_t none = { 0, 0 };

	new_cb->context = rd;
	rd->io_gcb = new_cb;
	begin(rd, W_BIND, L_BIND, none);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
refresh_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->refresh = h;
	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_failed(rd, "the refresh frame cannot be mapped", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	udi_mem_alloc(got_mem, gcb, M_WORDS * 4, UDI_MEM_MOVABLE);
}

static void
control_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->control = h;
	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_failed(rd, "the control frame cannot be mapped", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	udi_pio_map(refresh_mapped, gcb, REGSET_REFRESH, 0, REFRESH_SIZE, refresh_list,
		    NELEM(refresh_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static const char *const attr_names[] = {
	"plat_clock_frequency", "plat_reg0_size", "plat_reg1_size"
};

static void
got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t v = type == UDI_ATTR_UBIT32 && len == 4 ?
		UDI_ATTR32_GET(rd->attr_value) : 0;

	switch (rd->attr) {
	case 0:
		/* Without the rate no timeout would be right. */
		if (v < MIN_HZ || v > MAX_HZ) {
			udi_debug_printf("udi_sbsa_gwdt: %u Hz\n", (unsigned)v);
			bind_failed(rd, "the platform does not give the system counter's rate",
				    UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->hz = v;
		break;
	default:
		if (v < (rd->attr == 1 ? CONTROL_SIZE : REFRESH_SIZE)) {
			bind_failed(rd, "a control and a refresh frame are needed",
				    UDI_STAT_CANNOT_BIND);
			return;
		}
	}
	if (++rd->attr < NELEM(attr_names)) {
		udi_instance_attr_get(got_attr, gcb, attr_names[rd->attr], 0,
				      rd->attr_value, sizeof (rd->attr_value));
		return;
	}
	udi_pio_map(control_mapped, gcb, REGSET_CONTROL, 0, CONTROL_SIZE, control_list,
		    NELEM(control_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_channel_event_cb_t *bound_cb = rd->bound_cb;

	(void)endianness;
	udi_dma_constraints_free(constraints);		/* no DMA */
	if (st != UDI_OK) {
		udi_debug_printf("udi_sbsa_gwdt: no bus\n");
		udi_cb_free(UDI_GCB(cb));	/* the unbind will not see it */
		rd->bound_cb = NULL;
		udi_channel_event_complete(bound_cb, st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	rd->attr = 0;
	udi_instance_attr_get(got_attr, rd->bus_gcb, attr_names[0], 0,
			      rd->attr_value, sizeof (rd->attr_value));
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	udi_pio_unmap(rd->control);
	udi_pio_unmap(rd->refresh);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_sbsa_gwdt: unbound, %s\n",
			 counting(rd) ? "left running" : "stopped");
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* The driver never attaches an interrupt. */
static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- management -------------------------------------------------------------------------- */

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
		udi_strcpy(a[0].attr_name, "identifier");
		udi_strcpy((char *)a[0].attr_value, "sbsa-gwdt");
		a[0].attr_length = 10;
		a[0].attr_type = UDI_ATTR_STRING;
		udi_strcpy(a[1].attr_name, "address_locator");
		udi_strcpy((char *)a[1].attr_value, "0");
		a[1].attr_length = 2;
		a[1].attr_type = UDI_ATTR_STRING;
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_WDT);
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
	if (op == UDI_DMGMT_UNBIND && rd->bus_gcb != NULL && rd->unbind == NULL) {
		rd->unbind = cb;
		next(rd);
		return;
	}
	if ((op == UDI_DMGMT_SUSPEND || op == UDI_DMGMT_RESUME) && rd->running &&
	    rd->power == NULL && rd->unbind == NULL &&
	    (op == UDI_DMGMT_SUSPEND) != rd->suspended) {
		rd->power = cb;
		rd->power_op = op;
		next(rd);
		return;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};
static udi_x_wdt_provider_ops_t wdt_ops = {
	wdt_channel_event_ind, wdt_bind_req, wdt_unbind_req, wdt_ctrl_req
};

static const udi_ubit8_t op_flags[5] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_WDT, META_WDT, UDI_X_WDT_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&wdt_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
