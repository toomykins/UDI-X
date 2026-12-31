/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_cmsdk_wdt/cmsdk_wdt.c -- UDI driver for the APB watchdog of Arm's
 * Cortex-M System Design Kit and for the one in Luminary's (now TI's) Stellaris
 * microcontrollers: a udi_x_wdt provider (meta/wdt/udi_x_wdt.h, 0x091 draft).
 * See PROVENANCE.md. One region, strict C90.
 *
 * A 32-bit counter runs down twice. At the first zero the watchdog raises its
 * interrupt, and at the second, unless that was cleared, it resets the
 * system. So the timeout is two runs of the counter. The driver does not use the
 * interrupt: to clear it would be a ping, and to leave it would keep the line
 * busy. The Stellaris watchdog cannot be stopped once it runs.
 *
 * Every request is one PIO transaction, with its parameters in the scratch
 * space of its own control block. The registers are locked but for the moment
 * of a write.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_X_WDT_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_wdt.h>

#define META_BUS	1
#define META_WDT	2

#define OPS_BUS		1
#define OPS_WDT		2

#define CB_BUS_BIND	1
#define CB_CTRL		2
#define CB_GCB		3

#define CLOCK_MIN	2000UL		/* steps of 1 ms */
#define CLOCK_MAX	1000000000UL
#define MIN_MS		10UL
#define DEFAULT_MS	60000UL		/* START before anybody set a time */
#define MAX_REQ		8		/* at once */

/* Registers, 32 bits wide */
#define LOAD_REG	0x000		/* a write also loads the counter */
#define VALUE		0x004
#define CTL		0x008
#define  CTL_INTEN	0x1UL		/* counts, and interrupts at the first zero */
#define  CTL_RESEN	0x2UL		/* resets at the second */
#define  CTL_ON		(CTL_INTEN | CTL_RESEN)
#define INTCLR		0x00C		/* any write also loads the counter */
#define RIS		0x010
#define LOCK		0xC00
#define  LOCK_KEY	0x1ACCE551UL	/* anything else locks */
#define PERIPH_ID0	0xFE0		/* one byte in each word */
#define  ID_CMSDK	0x000BB824UL	/* without the revision */
#define  ID_CMSDK_MASK	0x000FFFFFUL
#define  ID_STELLARIS	0x01181805UL
#define CELL_ID0	0xFF0
#define  ID_CELL	0xB105F00DUL
#define REG_SIZE	0x1000

/* ---- PIO ------------------------------------------------------------------- */

/* Words of the scratch space */
#define S_CTL		0	/* in: to write and to compare */
#define S_LOAD		1
#define S_KEY		2
#define S_CTL_NOW	3	/* out */
#define S_LOAD_NOW	4
#define S_VALUE		5
#define S_RIS		6
#define S_ID		3	/* out, of L_IDENT */
#define S_CELL		4
#define S_WORDS		7

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define OR(r, s)	{ UDI_PIO_OR + (r), B4, (s) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R6, B4, (r) }
#define SAVE(w, reg)	IN(R0, reg), STORE(w, R0)
/* Four ID registers as one word */
#define SAVE_ID(w, reg) \
	IN(R1, (reg) + 12), ANDI(R1, 0xFF), \
	SHL(R1, 8), IN(R2, (reg) + 8), ANDI(R2, 0xFF), OR(R1, R2), \
	SHL(R1, 8), IN(R2, (reg) + 4), ANDI(R2, 0xFF), OR(R1, R2), \
	SHL(R1, 8), IN(R2, reg), ANDI(R2, 0xFF), OR(R1, R2), \
	STORE(w, R1)
#define UNLOCK		LOAD(R0, S_KEY), OUT(R0, LOCK)
#define CLEAR		IMM(R0, 1), OUT(R0, INTCLR)
#define RELOCK		IMM(R0, 0), OUT(R0, LOCK)
/* In the second run VALUE has to come after RIS, in the first before it. */
#define RESULTS \
	SAVE(S_CTL_NOW, CTL), SAVE(S_LOAD_NOW, LOAD_REG), \
	IN(R1, VALUE), IN(R2, RIS), SKIPZ(R2), IN(R1, VALUE), \
	STORE(S_VALUE, R1), STORE(S_RIS, R2), \
	ENDI(0)

#define L_READ		1
#define L_SET		2	/* the time, and CTL */
#define L_CTL		3
#define L_PING		4
#define L_IDENT		5

static udi_pio_trans_t reg_list[] = {
	LABEL(L_IDENT),
	SAVE_ID(S_ID, PERIPH_ID0), SAVE_ID(S_CELL, CELL_ID0),
	ENDI(0),

	/* The counter gets its new value before anything else, so that a running
	 * watchdog does not fire in between. */
	LABEL(L_SET),
	UNLOCK,
	LOAD(R1, S_LOAD), OUT(R1, LOAD_REG),
	LOAD(R1, S_CTL), OUT(R1, CTL),
	CLEAR, RELOCK, RESULTS,

	LABEL(L_CTL),
	UNLOCK,
	LOAD(R1, S_CTL), OUT(R1, CTL),
	CLEAR, RELOCK, RESULTS,

	LABEL(L_PING),
	UNLOCK, CLEAR, RELOCK, RESULTS,

	LABEL(L_READ),
	RESULTS
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_bus_bind_cb_t *bus_cb;		/* NULL: not bound */
	udi_pio_handle_t regs;
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	udi_ubit32_t	clock;
	udi_boolean_t	sticky;			/* cannot be stopped */
	udi_boolean_t	running;

	/* What the registers get, or have. Nobody else writes them. */
	udi_boolean_t	on;
	udi_ubit32_t	load;			/* 0: nobody has set a time */

	udi_cb_t	*pm_gcb;
	udi_mgmt_cb_t	*pm;			/* a suspend or resume */
	udi_ubit8_t	pm_op;
	udi_boolean_t	suspended;		/* requests wait in q */
	udi_x_wdt_ctrl_cb_t *q[MAX_REQ];
	udi_ubit8_t	q_n;

	udi_boolean_t	child_bound;
	udi_ubit32_t	busy;			/* requests not answered */
	udi_x_wdt_bind_cb_t *child_unbind;	/* waits for them */
	udi_mgmt_cb_t	*unbind;
} rdata_t;

/* ---- requests ------------------------------------------------------------------ */

static udi_ubit32_t scale(udi_ubit32_t a, udi_ubit32_t b, udi_ubit32_t c);

/* Two runs of the counter */
static udi_ubit32_t
timeout_ms(rdata_t *rd)
{
	return scale(rd->load, 2000, rd->clock);
}

static udi_ubit32_t
max_ms(rdata_t *rd)
{
	return scale(0xFFFFFFFFUL, 2000, rd->clock);
}

/* The last thing done with a request. Nothing may follow it. */
static void
answer(udi_x_wdt_ctrl_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_x_wdt_bind_cb_t *u = rd->child_unbind;

	if (rd->on)
		cb->flags |= UDI_X_WDT_F_RUNNING;
	cb->boot_status = UDI_X_WDT_BOOT_UNKNOWN;
	cb->reserved = 0;
	cb->timeout_ms = timeout_ms(rd);
	udi_x_wdt_ctrl_ack(cb, st);
	if (--rd->busy == 0 && u != NULL) {
		rd->child_unbind = NULL;
		udi_x_wdt_unbind_ack(u);
	}
}

/* a * b / c, rounded down. All ones if that is too large. c is at most
 * 10^9, so that nothing here overflows. */
static udi_ubit32_t
scale(udi_ubit32_t a, udi_ubit32_t b, udi_ubit32_t c)
{
	udi_ubit32_t whole = b / c, q = 0, r = 0, bit;

	b %= c;
	for (bit = 0x80000000UL; bit != 0; bit >>= 1) {
		r = 2 * r + (a & bit ? b : 0);
		q = 2 * q + r / c;
		r %= c;
	}
	if (whole != 0 && (a > 0xFFFFFFFFUL / whole ||
			   a * whole > 0xFFFFFFFFUL - q))
		return 0xFFFFFFFFUL;
	return a * whole + q;
}

/* Set the shortest time that is not below this. */
static void
set_timeout(rdata_t *rd, udi_ubit32_t ms)
{
	if (ms < MIN_MS)
		ms = MIN_MS;
	rd->load = scale(ms, rd->clock, 2000);
	if (timeout_ms(rd) < ms)
		rd->load++;
}

/* The words that every transaction needs. */
static void
fill(rdata_t *rd, udi_ubit32_t *s)
{
	s[S_CTL] = rd->on ? CTL_ON : 0;
	s[S_LOAD] = rd->load;
	s[S_KEY] = LOCK_KEY;
}

/* The registers have what they should. As long as nobody has set a time they
 * can have anything, and the watchdog is off or somebody's plain timer. All
 * ones are an absent device. */
static udi_boolean_t
right(rdata_t *rd, const udi_ubit32_t *s)
{
	if (rd->load == 0)
		return (s[S_CTL_NOW] & ~CTL_ON) == 0;
	return s[S_CTL_NOW] == s[S_CTL] && s[S_LOAD_NOW] == s[S_LOAD];
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	udi_x_wdt_ctrl_cb_t *cb = UDI_MCB(gcb, udi_x_wdt_ctrl_cb_t);
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	udi_ubit32_t *s = gcb->scratch;

	(void)buf;
	(void)result;
	if (st != UDI_OK || !right(rd, s)) {
		udi_debug_printf("cmsdk_wdt: op %u: control %x, load %x\n",
				 (unsigned)cb->op, (unsigned)s[S_CTL_NOW],
				 (unsigned)s[S_LOAD_NOW]);
		answer(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (s[S_CTL] != 0) {
		cb->flags = UDI_X_WDT_F_TIME_LEFT;
		cb->time_left_ms = scale(s[S_VALUE], 1000, rd->clock) +
			(s[S_RIS] == 0 ? scale(s[S_LOAD], 1000, rd->clock) : 0);
	}
	answer(cb, UDI_OK);
}

static void
start(rdata_t *rd, udi_x_wdt_ctrl_cb_t *cb)
{
	udi_index_t label = L_SET;

	switch (cb->op) {
	case UDI_X_WDT_SET_TIMEOUT:
		set_timeout(rd, cb->timeout_ms);
		break;
	case UDI_X_WDT_RESET_NOW:
		set_timeout(rd, MIN_MS);
		rd->on = TRUE;
		break;
	case UDI_X_WDT_START:
		if (cb->timeout_ms != 0)
			set_timeout(rd, cb->timeout_ms);
		else if (rd->load == 0)
			set_timeout(rd, DEFAULT_MS < max_ms(rd) ? DEFAULT_MS : max_ms(rd));
		rd->on = TRUE;
		break;
	case UDI_X_WDT_STOP:
		rd->on = FALSE;
		label = L_CTL;
		break;
	case UDI_X_WDT_PING:
		label = L_PING;
		break;
	default:				/* GET_STATUS */
		label = L_READ;
		break;
	}
	cb->time_left_ms = 0;
	fill(rd, UDI_GCB(cb)->scratch);
	udi_pio_trans(io_done, UDI_GCB(cb), rd->regs, label, NULL, NULL);
}

/* ---- power -------------------------------------------------------------------------- */

static void
pm_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_mgmt_cb_t *cb = rd->pm;
	udi_ubit8_t i, n = rd->q_n;

	(void)buf;
	(void)result;
	if (st == UDI_OK && !right(rd, gcb->scratch))
		st = UDI_STAT_HW_PROBLEM;
	rd->pm = NULL;
	if (rd->pm_op == UDI_DMGMT_RESUME || st != UDI_OK) {
		rd->suspended = FALSE;
		rd->q_n = 0;
		for (i = 0; i < n; i++)
			start(rd, rd->q[i]);
	}
	udi_devmgmt_ack(cb, 0, st);
}

/* While the system sleeps nobody can feed the watchdog, so it has to stop.
 * on remembers whether it ran. After a resume the time is set again, in case
 * the registers have lost it. */
static void
pm_start(rdata_t *rd, udi_mgmt_cb_t *cb, udi_ubit8_t op)
{
	udi_ubit32_t *s = rd->pm_gcb->scratch;
	udi_index_t label = L_READ;

	rd->pm = cb;
	rd->pm_op = op;
	rd->suspended = TRUE;			/* until a resume, or a failure */
	fill(rd, s);
	if (op == UDI_DMGMT_SUSPEND) {
		s[S_CTL] = 0;
		if (rd->on)
			label = L_CTL;
	} else if (rd->load != 0)
		label = L_SET;
	udi_pio_trans(pm_done, rd->pm_gcb, rd->regs, label, NULL, NULL);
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
	cb->caps = UDI_X_WDT_CAP_TIME_LEFT | UDI_X_WDT_CAP_RESET_NOW |
		UDI_X_WDT_CAP_SET_TIMEOUT;
	if (!rd->sticky)
		cb->caps |= UDI_X_WDT_CAP_STOP;
	cb->flags = rd->on ? UDI_X_WDT_F_RUNNING : 0;
	cb->boot_status = UDI_X_WDT_BOOT_UNKNOWN;
	cb->min_timeout_ms = MIN_MS;
	cb->max_timeout_ms = max_ms(rd);
	cb->step_ms = 1;
	cb->timeout_ms = timeout_ms(rd);
	udi_x_wdt_bind_ack(cb, UDI_OK);
}

/* The watchdog goes on. That is a rule of udi_x_wdt.h. */
static void
wdt_unbind_req(udi_x_wdt_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->child_bound = FALSE;
	while (rd->q_n > 0)
		answer(rd->q[--rd->q_n], UDI_STAT_TERMINATED);
	/* A transaction takes microseconds. It is not cut short. */
	if (rd->busy != 0)
		rd->child_unbind = cb;
	else
		udi_x_wdt_unbind_ack(cb);
}

static void
wdt_ctrl_req(udi_x_wdt_ctrl_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_status_t st = UDI_OK;

	cb->flags = 0;
	rd->busy++;				/* answer() takes it off */
	if (!rd->child_bound)
		st = UDI_STAT_INVALID_STATE;
	else if (cb->op > UDI_X_WDT_RESET_NOW ||
		 (cb->op == UDI_X_WDT_STOP && rd->sticky))
		st = UDI_STAT_NOT_SUPPORTED;
	else if ((cb->op == UDI_X_WDT_SET_TIMEOUT && cb->timeout_ms == 0) ||
		 ((cb->op == UDI_X_WDT_SET_TIMEOUT || cb->op == UDI_X_WDT_START) &&
		  cb->timeout_ms > max_ms(rd)))
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (rd->busy > MAX_REQ)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		cb->time_left_ms = 0;
		answer(cb, st);
	} else if (rd->suspended)
		rd->q[rd->q_n++] = cb;
	else
		start(rd, cb);
}

/* ---- bind, in the order of the functions ------------------------------------------- */

static void
bind_done(rdata_t *rd, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	if (st != UDI_OK)
		udi_debug_printf("cmsdk_wdt: bind failed: %s\n", problem);
	rd->running = st == UDI_OK;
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
	rd->regs = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
probed(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t *s = gcb->scratch, ctl = s[S_CTL_NOW];

	(void)buf;
	(void)result;
	if (st != UDI_OK || (ctl & ~CTL_ON) != 0) {
		bind_done(rd, "no watchdog", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (rd->sticky && ctl == CTL_INTEN) {
		bind_done(rd, "it runs as a plain timer until the next reset",
			  UDI_STAT_CANNOT_BIND);
		return;
	}
	/* Firmware may have started it. If it is off, or used as a plain timer,
	 * its time means nothing. */
	if (ctl == CTL_ON && s[S_LOAD_NOW] != 0) {
		rd->on = TRUE;
		rd->load = s[S_LOAD_NOW];
	}
	bind_done(rd, NULL, UDI_OK);
}

static void
identified(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t *s = gcb->scratch;

	(void)buf;
	(void)result;
	rd->sticky = s[S_ID] == ID_STELLARIS;
	if (st != UDI_OK || s[S_CELL] != ID_CELL ||
	    (!rd->sticky && (s[S_ID] & ID_CMSDK_MASK) != ID_CMSDK)) {
		bind_done(rd, "the ID registers name another device",
			  UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_pio_trans(probed, gcb, rd->regs, L_READ, NULL, NULL);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_done(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->regs = h;
	udi_pio_trans(identified, gcb, h, L_IDENT, NULL, NULL);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->pm_gcb = new_cb;
	udi_pio_map(regs_mapped, gcb, 0, 0, REG_SIZE, reg_list, NELEM(reg_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_clock(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	rd->clock = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(rd->attr) : 0;
	if (rd->clock < CLOCK_MIN || rd->clock > CLOCK_MAX) {
		bind_done(rd, "no usable plat_clock_frequency", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
got_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	if (type == UDI_ATTR_UBIT32 && UDI_ATTR32_GET(rd->attr) < REG_SIZE) {
		bind_done(rd, "too few registers", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_instance_attr_get(got_clock, gcb, "plat_clock_frequency", 0, rd->attr,
			      sizeof rd->attr);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_done(rd, "no bus", st);
		return;
	}
	udi_dma_constraints_free(constraints);	/* no DMA */
	rd->bus_cb = cb;
	udi_instance_attr_get(got_size, UDI_GCB(cb), "plat_reg0_size", 0, rd->attr,
			      sizeof rd->attr);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	udi_pio_unmap(rd->regs);
	if (rd->pm_gcb != NULL)
		udi_cb_free(rd->pm_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_cb = NULL;
	rd->unbind = NULL;
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* The driver attaches no interrupt, so neither of these is called. */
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

/* ---- management ----------------------------------------------------------------------- */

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
		udi_strcpy((char *)a[0].attr_value, "cmsdk-wdt");
		a[0].attr_length = sizeof "cmsdk-wdt";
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
	if ((op == UDI_DMGMT_SUSPEND || op == UDI_DMGMT_RESUME) && rd->running &&
	    rd->pm == NULL && (op == UDI_DMGMT_SUSPEND) != rd->suspended) {
		if (rd->sticky && rd->on && op == UDI_DMGMT_SUSPEND) {
			udi_devmgmt_ack(cb, 0, UDI_STAT_NOT_SUPPORTED);
			return;
		}
		pm_start(rd, cb, op);
		return;
	}
	if (op != UDI_DMGMT_UNBIND || rd->bus_cb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The child was unbound before, so nothing uses the registers. */
	rd->unbind = cb;
	rd->running = FALSE;
	udi_bus_unbind_req(rd->bus_cb);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ---------------------------------------------------------------------- */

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

static const udi_ubit8_t op_flags[8] = { 0 };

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
/* The second entry gives the clients' requests their scratch space. */
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, S_WORDS * 4, 0, NULL },
	{ CB_CTRL, META_WDT, UDI_X_WDT_CTRL_CB_NUM, S_WORDS * 4, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, S_WORDS * 4 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
