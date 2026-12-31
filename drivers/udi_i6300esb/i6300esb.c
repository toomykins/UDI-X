/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_i6300esb/i6300esb.c -- UDI driver for the watchdog timer in the
 * Intel 6300ESB I/O controller hub (PCI 8086:25ab), a udi_x_wdt provider.
 * Written from chapter 16 of Intel's datasheet 300641-004. See PROVENANCE.md.
 * One region, strict C90.
 *
 * The timer counts down twice, from preload value 1 and then from preload
 * value 2. After the second time it drives WDT_TOUT#, which the board turns
 * into a reset. The driver gives each stage half of the timeout and leaves the
 * interrupt at the end of the first stage off, as udi_x_wdt has no warning.
 *
 * A tick is 2^15 PCI clocks of 30 ns, 0.98304 ms. The counter also counts its
 * zero, so the datasheet wants one less than the period in the preload
 * registers. The driver does not subtract it: a reset 2 ms late is harmless,
 * one that comes before the promised timeout is not.
 *
 * The enable bit is in PCI configuration space, the rest in BAR 0. A request
 * is therefore a short list of steps (plans[]) with one trans list each, and
 * ends by reading the enable bit back.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#ifndef UDI_X_WDT_VERSION
#define UDI_X_WDT_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_wdt.h>

#define META_BUS	1
#define META_WDT	2

#define OPS_BUS		1
#define OPS_WDT		2

#define CB_BUS_BIND	1
#define CB_GCB		2

/* configuration space, mapped from 0x60 */
#define CFG_BASE	0x60
#define CFG_SIZE	0x0C
#define C_CONFIG	0x00	/* 16 bits */
#define  CONFIG_NO_OUTPUT 0x20	/* WDT_TOUT# stays off */
#define  CONFIG_1MHZ	0x04	/* ticks of 2^5 clocks instead of 2^15 */
#define  CONFIG_INT	0x03	/* 0 IRQ, 2 SMI, 3 none */
#define C_LOCK		0x08	/* 8 bits */
#define  LOCK_FREE_RUN	0x04	/* restarts by itself, stage 2 only */
#define  LOCK_ENABLE	0x02
#define  LOCK_LOCK	0x01	/* this register is read-only until reset */

/* BAR 0. A write to these needs the unlocking sequence first, each time. */
#define R_TIMER1	0x00	/* 32 bits, 20 used */
#define R_TIMER2	0x04
#define R_RELOAD	0x0C	/* 16 bits */
#define  RELOAD_TIMEOUT	0x200	/* it expired; survives the reset; W1C */
#define  RELOAD_RELOAD	0x100
#define  UNLOCK1	0x80
#define  UNLOCK2	0x86
#define REG_SIZE	0x10

#define STAGE_MAX	0xFFFFFUL
#define TICKS_MAX	(2 * STAGE_MAX)
#define TICKS_MIN	2UL		/* one in each stage */
#define MIN_MS		1UL
#define MAX_MS		2061582UL	/* TICKS_MAX * 0.98304 ms */
#define RESET_NOW_MS	4UL		/* TICKS_MIN and the two zeros */

#define MAX_REQ		8

/* ---- PIO -------------------------------------------------------------------- */

/* words of the trans memory */
#define M_CONFIG	0	/* out */
#define M_LOCK		1	/* out */
#define M_WLOCK		2	/* in: for the lock register */
#define M_TIMER1	3	/* in, and out: read back */
#define M_TIMER2	4
#define M_RELOAD	5	/* out */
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
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B2, UDI_PIO_NZ }
#define IN(r, sz, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), sz, (reg) }
#define OUT(r, sz, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), sz, (reg) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* register <- word, word <- register */
#define PUT(reg, sz, w)	IMM(R6, (w) * 4), \
			{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, R1 }, OUT(R1, sz, reg)
#define GET(w, sz, reg)	IN(R1, sz, reg), IMM(R6, (w) * 4), \
			{ UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, R1 }

#define L_STATE		1	/* read both registers */
#define L_CONFIG	2	/* output on, slow ticks, no interrupt */
#define L_LOCK		3	/* write M_WLOCK, then L_STATE */
#define L_REENABLE	4	/* the same with a disabled timer in between */

static udi_pio_trans_t cfg_list[] = {
	LABEL(L_CONFIG),
	IN(R0, B2, C_CONFIG),
	{ UDI_PIO_AND_IMM + R0, B2,
	  0xFFFF & ~(CONFIG_NO_OUTPUT | CONFIG_1MHZ | CONFIG_INT) },
	{ UDI_PIO_OR_IMM + R0, B2, CONFIG_INT },
	OUT(R0, B2, C_CONFIG),
	ENDI(0),
	LABEL(L_REENABLE),
	IMM(R0, 0), OUT(R0, B1, C_LOCK),
	LABEL(L_LOCK),
	PUT(C_LOCK, B1, M_WLOCK),
	LABEL(L_STATE),
	GET(M_CONFIG, B2, C_CONFIG),
	GET(M_LOCK, B1, C_LOCK),
	ENDI(0)
};

#define L_PROBE		1	/* read all, clear WDT_TIMEOUT if set */
#define L_TIMERS	2	/* new preload values, clear WDT_TIMEOUT, L_RELOAD */
#define L_RELOAD	3	/* count again from preload value 1 */
#define L_EXPIRED	4	/* read WDT_TIMEOUT */

#define UNLOCK		IMM(R0, UNLOCK1), OUT(R0, B2, R_RELOAD), \
			IMM(R0, UNLOCK2), OUT(R0, B2, R_RELOAD)

static udi_pio_trans_t reg_list[] = {
	LABEL(L_TIMERS),
	UNLOCK, PUT(R_TIMER1, B4, M_TIMER1),
	UNLOCK, PUT(R_TIMER2, B4, M_TIMER2),
	UNLOCK, IMM(R1, RELOAD_TIMEOUT), OUT(R1, B2, R_RELOAD),
	LABEL(L_RELOAD),
	UNLOCK, IMM(R1, RELOAD_RELOAD), OUT(R1, B2, R_RELOAD),
	BR(9),
	LABEL(L_PROBE),
	GET(M_RELOAD, B2, R_RELOAD),		/* leaves it in R1 */
	{ UDI_PIO_AND_IMM + R1, B2, RELOAD_TIMEOUT },
	SKIPNZ(R1), BR(9),
	UNLOCK, OUT(R1, B2, R_RELOAD),		/* does not reload */
	LABEL(9),
	GET(M_TIMER1, B4, R_TIMER1),
	GET(M_TIMER2, B4, R_TIMER2),
	ENDI(0),
	LABEL(L_EXPIRED),
	GET(M_RELOAD, B2, R_RELOAD),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* What each kind of work does, step by step. */
enum { S_END, S_STATE, S_CONFIG, S_LOCK, S_PROBE, S_TIMERS, S_RELOAD, S_EXPIRED };
enum { W_NONE, W_BIND, W_START, W_SET, W_STOP, W_PING, W_STATUS };
static const udi_ubit8_t plans[][5] = {
	{ S_END },
	{ S_STATE, S_PROBE, S_END },		/* W_BIND */
	{ S_CONFIG, S_TIMERS, S_LOCK, S_EXPIRED, S_END },	/* W_START */
	{ S_CONFIG, S_TIMERS, S_STATE, S_END },	/* W_SET, while stopped */
	/* The datasheet warns about an expiry close to the disabling. */
	{ S_RELOAD, S_LOCK, S_END },		/* W_STOP */
	{ S_RELOAD, S_STATE, S_END },		/* W_PING */
	{ S_STATE, S_END }			/* W_STATUS */
};

/* ---- state -------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb;
	udi_pio_handle_t cfg, regs;
	udi_ubit32_t	*mem;
	udi_boolean_t	running;	/* the driver, not the timer */

	/* the hardware, as last read or written */
	udi_ubit32_t	config, lock;
	udi_ubit32_t	ticks;		/* both stages; 0: not known */
	udi_ubit8_t	boot_status;

	/* the engine */
	int		work;		/* W_* */
	int		pos;		/* in plans[work] */
	udi_ubit32_t	set[2];		/* preload values written by S_TIMERS */
	udi_status_t	status;

	/* the child */
	udi_boolean_t	child_bound;
	udi_x_wdt_bind_cb_t *child_unbind;
	udi_x_wdt_ctrl_cb_t *cur;
	udi_x_wdt_ctrl_cb_t *q[MAX_REQ];
	udi_ubit8_t	q_head, q_n;

	/* power */
	udi_mgmt_cb_t	*power;		/* SUSPEND or RESUME, until it is done */
	udi_ubit8_t	power_op;
	udi_boolean_t	powering;	/* the engine works on it */
	udi_boolean_t	suspended;	/* requests wait */
	udi_boolean_t	rearm;		/* was counting at SUSPEND */

	udi_mgmt_cb_t	*unbind;
} rdata_t;

static void next(rdata_t *rd);
static void step(rdata_t *rd);
static void work_done(rdata_t *rd);

/* ---- timeouts -------------------------------------------------------------------- */

/* One tick is 3072/3125 ms. Neither direction overflows 32 bits. */
static udi_ubit32_t
ms_to_ticks(udi_ubit32_t ms)		/* rounds up; 1 <= ms <= MAX_MS */
{
	return ms / 3072 * 3125 + (ms % 3072 * 3125 + 3071) / 3072;
}

static udi_ubit32_t
ticks_to_ms(udi_ubit32_t ticks)		/* rounds down */
{
	return ticks / 3125 * 3072 + ticks % 3125 * 3072 / 3125;
}

/* ---- the engine ------------------------------------------------------------------ */

static void
step_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t read1, read2;

	(void)buf;
	(void)result;
	if (st != UDI_OK) {
		rd->status = UDI_STAT_HW_PROBLEM;
		work_done(rd);			/* without the other steps */
		return;
	}
	switch (plans[rd->work][rd->pos++]) {
	case S_STATE:
	case S_LOCK:
		rd->config = rd->mem[M_CONFIG];
		rd->lock = rd->mem[M_LOCK];
		break;
	case S_PROBE:
		read1 = rd->mem[M_TIMER1] & STAGE_MAX;
		read2 = rd->mem[M_TIMER2] & STAGE_MAX;
		/* only comparable with our ticks if somebody set those */
		if (read1 != 0 && read2 != 0 && !(rd->config & CONFIG_1MHZ) &&
		    !(rd->lock & LOCK_FREE_RUN))
			rd->ticks = read1 + read2;
		break;
	case S_TIMERS:
		rd->ticks = rd->set[0] + rd->set[1];
		read1 = rd->mem[M_TIMER1] & STAGE_MAX;
		read2 = rd->mem[M_TIMER2] & STAGE_MAX;
		/* QEMU's registers read as zero, which the driver never writes. */
		if ((read1 != 0 || read2 != 0) &&
		    (read1 != rd->set[0] || read2 != rd->set[1])) {
			udi_debug_printf("udi_i6300esb: preload values %x %x, not %x %x\n",
					 (unsigned)read1, (unsigned)read2,
					 (unsigned)rd->set[0], (unsigned)rd->set[1]);
			rd->ticks = read1 + read2;
			rd->status = UDI_STAT_HW_PROBLEM;
		}
		break;
	default:
		break;
	}
	step(rd);
}

static void
step(rdata_t *rd)
{
	udi_pio_handle_t h = rd->cfg;
	udi_index_t label;

	switch (plans[rd->work][rd->pos]) {
	case S_STATE:
		label = L_STATE;
		break;
	case S_CONFIG:
		label = L_CONFIG;
		break;
	case S_LOCK:
		/* Only an enabled timer counts from the start in another mode. */
		label = (rd->lock & LOCK_FREE_RUN) && rd->mem[M_WLOCK] != 0 ?
			L_REENABLE : L_LOCK;
		break;
	case S_PROBE:
		h = rd->regs;
		label = L_PROBE;
		break;
	case S_TIMERS:
		h = rd->regs;
		label = L_TIMERS;
		rd->mem[M_TIMER1] = rd->set[0];
		rd->mem[M_TIMER2] = rd->set[1];
		break;
	case S_RELOAD:
		h = rd->regs;
		label = L_RELOAD;
		break;
	case S_EXPIRED:
		h = rd->regs;
		label = L_EXPIRED;
		break;
	default:
		work_done(rd);
		return;
	}
	/* may call back before it returns: nothing after this */
	udi_pio_trans(step_done, rd->io_gcb, h, label, NULL, rd->mem);
}

/* ticks: for W_START and W_SET, 0 for the timeout in effect */
static void
begin(rdata_t *rd, int work, udi_ubit32_t ticks)
{
	if (ticks == 0)
		ticks = rd->ticks != 0 ? rd->ticks : TICKS_MAX;
	rd->set[0] = ticks - ticks / 2;
	rd->set[1] = ticks / 2;
	rd->mem[M_WLOCK] = work == W_START ? LOCK_ENABLE : 0;
	rd->status = UDI_OK;
	rd->work = work;
	rd->pos = 0;
	step(rd);
}

/* After W_START: does the timer count as it should? A short one may already
 * have expired, which in QEMU without a reset also clears the enable bit. */
static udi_boolean_t
started(rdata_t *rd)
{
	if (rd->config & (CONFIG_NO_OUTPUT | CONFIG_1MHZ))
		return FALSE;
	if (!(rd->lock & LOCK_ENABLE))
		return (rd->mem[M_RELOAD] & RELOAD_TIMEOUT) != 0;
	return !(rd->lock & LOCK_FREE_RUN);
}

static void
fill_ack(rdata_t *rd, udi_x_wdt_ctrl_cb_t *cb)
{
	cb->flags = (rd->lock & LOCK_ENABLE) ? UDI_X_WDT_F_RUNNING : 0;
	cb->boot_status = rd->boot_status;
	cb->reserved = 0;
	cb->timeout_ms = ticks_to_ms(rd->ticks);
	cb->time_left_ms = 0;
}

static void
request(rdata_t *rd, udi_x_wdt_ctrl_cb_t *cb)
{
	udi_ubit32_t ticks = cb->timeout_ms != 0 ? ms_to_ticks(cb->timeout_ms) : 0;

	switch (cb->op) {
	case UDI_X_WDT_START:
		begin(rd, W_START, ticks);
		return;
	case UDI_X_WDT_RESET_NOW:
		begin(rd, W_START, TICKS_MIN);
		return;
	case UDI_X_WDT_SET_TIMEOUT:
		/* A running timer may have been started by firmware, in a mode
		 * that the new values are not meant for. */
		begin(rd, (rd->lock & LOCK_ENABLE) ? W_START : W_SET, ticks);
		return;
	case UDI_X_WDT_STOP:
		begin(rd, W_STOP, 0);
		return;
	case UDI_X_WDT_PING:
		begin(rd, W_PING, 0);
		return;
	default:				/* GET_STATUS */
		begin(rd, W_STATUS, 0);
		return;
	}
}

/*
 * The timer must not expire while nobody can reload it, so SUSPEND stops it.
 * RESUME writes everything again, as the registers may have lost their
 * contents, and starts a fresh count.
 */
static void
power(rdata_t *rd)
{
	rd->powering = TRUE;
	if (rd->power_op == UDI_DMGMT_SUSPEND) {
		rd->rearm = (rd->lock & LOCK_ENABLE) != 0;
		begin(rd, rd->rearm ? W_STOP : W_STATUS, 0);
	} else {
		begin(rd, rd->rearm ? W_START : W_STATUS, 0);
	}
}

static void
power_done(rdata_t *rd)
{
	udi_mgmt_cb_t *cb = rd->power;

	rd->powering = FALSE;
	rd->power = NULL;
	if (rd->power_op == UDI_DMGMT_RESUME)
		rd->suspended = FALSE;
	else if (rd->status == UDI_OK)
		rd->suspended = TRUE;
	else if (rd->lock & LOCK_LOCK)
		rd->status = UDI_STAT_NOT_SUPPORTED;	/* it cannot be stopped */
	udi_devmgmt_ack(cb, 0, rd->status);
}

static void
bind_done(rdata_t *rd)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	rd->bound_cb = NULL;
	if (rd->status == UDI_OK && (rd->config == 0xFFFF || rd->lock == 0xFF))
		rd->status = UDI_STAT_NOT_RESPONDING;
	if (rd->status != UDI_OK) {
		/* The management agent unbinds next, which releases everything. */
		udi_debug_printf("udi_i6300esb: no timer: config %x lock %x\n",
				 (unsigned)rd->config, (unsigned)rd->lock);
		udi_channel_event_complete(cb, rd->status);
		return;
	}
	rd->boot_status = (rd->mem[M_RELOAD] & RELOAD_TIMEOUT) ?
		UDI_X_WDT_BOOT_WATCHDOG : UDI_X_WDT_BOOT_UNKNOWN;
	rd->running = TRUE;
	udi_debug_printf("udi_i6300esb: %s%s%s\n",
			 (rd->lock & LOCK_ENABLE) ? "left running" : "stopped",
			 (rd->lock & LOCK_LOCK) ? ", locked" : "",
			 rd->boot_status == UDI_X_WDT_BOOT_WATCHDOG ?
			 ", caused the last reset" : "");
	udi_channel_event_complete(cb, UDI_OK);
}

/* All steps are done, or one failed. */
static void
work_done(rdata_t *rd)
{
	udi_x_wdt_ctrl_cb_t *cb = rd->cur;
	int work = rd->work;

	rd->work = W_NONE;
	/* Did the lock register take the new value? */
	if (rd->status == UDI_OK && ((work == W_START && !started(rd)) ||
				     (work == W_STOP && (rd->lock & LOCK_ENABLE))))
		rd->status = UDI_STAT_HW_PROBLEM;
	if (work == W_BIND) {
		bind_done(rd);
		return;
	}
	if (rd->status != UDI_OK)
		udi_debug_printf("udi_i6300esb: %s failed: config %x lock %x\n",
				 rd->powering ? "suspend or resume" : "request",
				 (unsigned)rd->config, (unsigned)rd->lock);
	if (rd->powering) {
		power_done(rd);
	} else {
		rd->cur = NULL;
		fill_ack(rd, cb);
		if (cb->op == UDI_X_WDT_RESET_NOW && rd->status == UDI_OK)
			cb->timeout_ms = RESET_NOW_MS;
		udi_x_wdt_ctrl_ack(cb, rd->status);
	}
	next(rd);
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
	cb->caps = UDI_X_WDT_CAP_SET_TIMEOUT | UDI_X_WDT_CAP_RESET_NOW;
	if (!(rd->lock & LOCK_LOCK))
		cb->caps |= UDI_X_WDT_CAP_STOP;
	/* A clear bit says little: the last driver has cleared it as well. */
	if (rd->boot_status != UDI_X_WDT_BOOT_UNKNOWN)
		cb->caps |= UDI_X_WDT_CAP_BOOT_STATUS;
	cb->flags = (rd->lock & LOCK_ENABLE) ? UDI_X_WDT_F_RUNNING : 0;
	cb->boot_status = rd->boot_status;
	cb->min_timeout_ms = MIN_MS;
	cb->max_timeout_ms = MAX_MS;
	cb->step_ms = 1;		/* a tick is a little less */
	cb->timeout_ms = ticks_to_ms(rd->ticks);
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
		if (cb->timeout_ms > MAX_MS)
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	case UDI_X_WDT_STOP:
		if (rd->lock & LOCK_LOCK)
			st = UDI_STAT_NOT_SUPPORTED;
		cb->timeout_ms = 0;		/* not an argument of these */
		break;
	case UDI_X_WDT_PING:
	case UDI_X_WDT_GET_STATUS:
	case UDI_X_WDT_RESET_NOW:
		cb->timeout_ms = 0;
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
	rd->cfg = rd->regs = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	begin(rd, W_BIND, 0);
}

static void
cfg_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->cfg = h;
	udi_pio_map(regs_mapped, gcb, UDI_PCI_BAR_0, 0, REG_SIZE, reg_list,
		    NELEM(reg_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_pio_map(cfg_mapped, gcb, UDI_PCI_CONFIG_SPACE, CFG_BASE, CFG_SIZE,
		    cfg_list, NELEM(cfg_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->io_gcb = new_cb;
	udi_mem_alloc(got_mem, gcb, M_WORDS * 4, UDI_MEM_MOVABLE);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_channel_event_cb_t *bound_cb = rd->bound_cb;

	(void)endianness;
	if (st != UDI_OK) {
		udi_debug_printf("udi_i6300esb: no bus\n");
		rd->bound_cb = NULL;
		udi_channel_event_complete(bound_cb, st);
		return;
	}
	udi_dma_constraints_free(constraints);		/* no DMA */
	rd->bus_gcb = UDI_GCB(cb);
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	udi_pio_unmap(rd->cfg);
	udi_pio_unmap(rd->regs);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_i6300esb: unbound, %s\n",
			 (rd->lock & LOCK_ENABLE) ? "left running" : "stopped");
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
		udi_strcpy((char *)a[0].attr_value, "i6300esb");
		a[0].attr_length = 9;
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
