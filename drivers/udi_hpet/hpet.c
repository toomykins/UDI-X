/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_hpet/hpet.c -- UDI driver for the High Precision Event Timer of
 * a PC, a udi_gio provider with the operations of timer_gio.h and hpet_gio.h.
 * The hardware is that of the IA-PC HPET Specification 1.0a. See PROVENANCE.md.
 * One region, strict C90.
 *
 * All timers compare their own value with one counter that nobody stops. They
 * run in 32-bit mode, as a comparator of 64 bits cannot be written at once.
 * Many chips have timers of only 32 bits, which have no bit for that mode.
 * The counter has to arrive at the value: one that is set too late is missed
 * for a whole turn of the counter. So a start looks at the counter afterwards.
 * If it was late, it makes the first value 2, 4, 8 and so on periods after the
 * start. A one-shot can then be reported late, but never gets lost.
 *
 * An interrupt only makes the driver look. What has expired follows from the
 * counter alone. This leaves out the additional interrupt that a one-shot timer
 * may give when the counter wraps, and puts in those that came together.
 *
 * The interrupts are level-triggered, because only then do the timers have
 * status bits. The host's line may still be edge-triggered. After an interrupt
 * the driver therefore clears the status until it stays clear, so that the line
 * has been low before the next one. Many short periods can keep it up for long.
 * Then the driver looks again a little later, as no further edge will come.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include "../common/timer/timer_gio.h"
#include "hpet_gio.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2
#define OPS_INTR	3

#define CB_BUS_BIND	1
#define CB_INTR_ATTACH	2
#define CB_INTR_EVENT	3
#define CB_INTR_DETACH	4
#define CB_GIO_EVENT	5
#define CB_GCB		6

/* registers. Those of 64 bits are used in halves. */
#define R_CAP		0x000
#define  CAP_REVISION	0x000000FFUL
#define  CAP_TIMERS(v)	(((v) >> 8 & 0x1F) + 1)
#define  CAP_64BIT	0x00002000UL
#define R_PERIOD	0x004		/* femtoseconds in a tick */
#define  PERIOD_MAX	100000000UL	/* 10 MHz is the slowest allowed */
#define  PERIOD_MIN	1000000UL	/* 1 GHz, a limit of this driver */
#define R_CONFIG	0x010
#define  CONFIG_ENABLE	0x1
#define  CONFIG_LEGACY	0x2		/* timers 0 and 1 replace the PC's own */
#define R_STATUS	0x020		/* a bit for each timer, 1 clears it */
#define R_COUNT		0x0F0
#define R_COUNT_HI	0x0F4
#define TIMER(n)	(0x100UL + 0x20UL * (n))
/* from TIMER(n) */
#define T_CONFIG	0x00
#define  T_LEVEL	0x0002
#define  T_INTR		0x0004
#define  T_PERIODIC	0x0008
#define  T_CAN_REPEAT	0x0010UL
#define  T_64BIT	0x0020UL
#define  T_SETVAL	0x0040		/* the next value is not the period */
#define  T_32BIT	0x0100		/* always 0 in a timer without T_64BIT */
#define  T_ROUTE(line)	((udi_ubit32_t)(line) << 9)
#define  T_WRITABLE	0x7F4E		/* all of these and MSI. Keep the others */
#define T_ROUTES	0x04		/* a bit for each line it can use */
#define T_COMPARE	0x08
#define REG_SIZE	0x400

/* Those that fit into the registers. The specification allows 32. */
#define MAX_TIMERS	24

#define TICKS_MAX	0x7FFFFFFFUL	/* half a turn, to tell early from late */
#define SHORTEST_NS	10000UL
#define NS_PER_S	1000000000UL
#define FS_PER_NS	1000000UL
#define S_MAX		1000UL		/* more than TICKS_MAX * PERIOD_MAX */

#define COUNT_TEST_US	100
/* Ticks that must be left when a comparator was set. Some chips need a while
 * to take the value, and Linux leaves them as much. */
#define MARGIN		128
#define SERVICE_TRIES	8
#define LOOK_AGAIN_NS	1000000UL	/* after so many */

#define QUEUE		12
#define EVENT_CBS	2

/* ---- PIO ------------------------------------------------------------------- */

/* words of the trans memory */
enum {
	W_TIMER, W_BIT,			/* in: its registers and status bit */
	W_CONFIG, W_TICKS,		/* in, for L_START */
	W_START,			/* out: the counter at the start */
	W_NOW, W_NOW_HI,		/* out: the counter */
	W_STATUS, W_CAP, W_PERIOD, W_GENERAL, W_TCAP, W_ROUTES,	/* out */
	N_WORDS
};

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
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPNEG(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NEG }
#define SKIPNNEG(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NNEG }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define OR(r, s)	{ UDI_PIO_OR + (r), B4, (s) }
#define XOR(r, s)	{ UDI_PIO_XOR + (r), B4, (s) }
#define ADD(r, s)	{ UDI_PIO_ADD + (r), B4, (s) }
#define SUB(r, s)	{ UDI_PIO_SUB + (r), B4, (s) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }	/* clears bits 16 to 31 */
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define ORI(r, v)	{ UDI_PIO_OR_IMM + (r), B4, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* The same with the register's offset in a CPU register */
#define INX(r, at)	{ UDI_PIO_IN_IND + (r), B4, (at) }
#define OUTX(r, at)	{ UDI_PIO_OUT_IND + (r), B4, (at) }
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }

#define L_PROBE		1
#define L_ENABLE	2	/* and see whether it counts */
#define L_DISABLE	3
#define L_START		4
#define L_STOP		5
#define L_COUNT		6
#define L_SERVICE	7	/* clear the status, then read the counter */

/* results of L_START */
#define NO_ROUTE	1
#define TOO_LATE	2

/*
 * R2 has the timer's offset. Leaves its configuration in R1. The interrupt goes
 * off first, while the timer still has its line: QEMU 8.2 otherwise lowers
 * the new line and leaves the old one up. Then the timer becomes edge-triggered,
 * so that its status bit cannot come back.
 */
#define CLEAR_BITS(mask) \
	MOV(R3, R1), ANDI(R3, mask), XOR(R1, R3), OUTX(R1, R2), \
	LOAD(R0, W_BIT), OUT(R0, R_STATUS)
#define HALT \
	INX(R1, R2), CLEAR_BITS(T_INTR), CLEAR_BITS(T_WRITABLE)

static udi_pio_trans_t reg_list[] = {
	LABEL(L_PROBE),
	IN(R0, R_CAP), STORE(W_CAP, R0),
	IN(R0, R_PERIOD), STORE(W_PERIOD, R0),
	IN(R0, R_CONFIG), STORE(W_GENERAL, R0),
	ENDI(0),

	LABEL(L_ENABLE),
	IN(R0, R_CONFIG), ORI(R0, CONFIG_ENABLE), OUT(R0, R_CONFIG),
	IN(R0, R_COUNT), STORE(W_START, R0),
	DELAY(COUNT_TEST_US),
	IN(R0, R_COUNT), STORE(W_NOW, R0),
	ENDI(0),

	LABEL(L_DISABLE),
	IN(R0, R_CONFIG), ORI(R0, CONFIG_ENABLE), IMM(R1, CONFIG_ENABLE), XOR(R0, R1),
	OUT(R0, R_CONFIG),
	ENDI(0),

	LABEL(L_START),
	LOAD(R2, W_TIMER), HALT,
	/* Everything but the value, and see whether it takes the line */
	LOAD(R3, W_CONFIG), OR(R1, R3), OUTX(R1, R2),
	INX(R0, R2), XOR(R0, R1), ANDI(R0, T_WRITABLE & ~T_SETVAL),
	SKIPZ(R0), BR(12),
	LOAD(R3, W_TICKS), MOV(R5, R3), MOV(R7, R2), ADDI(R7, T_COMPARE),
	IN(R4, R_COUNT), STORE(W_START, R4),
	LABEL(9),
	MOV(R0, R4), ADD(R0, R5), OUTX(R0, R7),
	MOV(R0, R1), ANDI(R0, T_PERIODIC), SKIPNZ(R0), BR(10),
	/* A periodic timer takes the first value as it is, because of T_SETVAL,
	 * and the second as the period. Some chips need time in between. */
	DELAY(1), OUTX(R3, R7),
	LABEL(10),
	IN(R0, R_COUNT), SUB(R0, R4), ADDI(R0, MARGIN), SUB(R0, R5),
	SKIPNEG(R0), BR(11),
	ENDI(0),
	LABEL(11),
	SHL(R5, 1), SKIPNNEG(R5), BR(13),
	OUTX(R1, R2),			/* T_SETVAL again */
	BR(9),
	LABEL(12), HALT, ENDI(NO_ROUTE),
	LABEL(13), HALT, ENDI(TOO_LATE),

	LABEL(L_STOP),
	LOAD(R2, W_TIMER), INX(R0, R2), STORE(W_TCAP, R0),
	HALT,
	IN(R0, R_COUNT), STORE(W_NOW, R0),
	ADDI(R2, T_ROUTES), INX(R0, R2), STORE(W_ROUTES, R0),
	ENDI(0),

	/* If the high half changed, the low one is read again and fits. */
	LABEL(L_COUNT),
	IN(R1, R_COUNT_HI), IN(R0, R_COUNT), IN(R3, R_COUNT_HI),
	XOR(R1, R3), SKIPZ(R1), IN(R0, R_COUNT),
	STORE(W_NOW, R0), STORE(W_NOW_HI, R3),
	ENDI(0),

	LABEL(L_SERVICE),
	IN(R0, R_STATUS), OUT(R0, R_STATUS), IN(R1, R_COUNT),
	STORE(W_STATUS, R0), STORE(W_NOW, R1),
	ENDI(0)
};

/* Interrupt preprocessing: clear what is pending. None: not ours. An absent
 * device reads as all ones, and there is no timer 31. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_STATUS),
	SKIPNZ(R0), BR(9),
	SKIPNNEG(R0), BR(9),
	OUT(R0, R_STATUS),
	ENDI(1),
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
enum {
	IO_NONE, IO_PROBE, IO_SURVEY, IO_ENABLE,	/* bind */
	IO_REQUEST, IO_SERVICE, IO_SPENT,
	IO_QUIET, IO_DISABLE				/* unbind */
};

typedef struct {
	udi_boolean_t	usable;		/* it can interrupt */
	udi_boolean_t	can_repeat;
	udi_boolean_t	is_64bit;
	udi_ubit32_t	mode;
	udi_ubit32_t	ticks;		/* the period, 0: none yet */
	udi_ubit32_t	base;		/* the counter at the last expiry */
	udi_ubit32_t	expired;
	udi_boolean_t	spent;		/* has run once, is to be stopped */
	udi_boolean_t	event_due;
} unit_t;

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb;
	udi_cb_t	*timer_gcb;
	udi_boolean_t	waiting;	/* to look again */
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_ubit32_t	*mem;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_ubit32_t	line;
	udi_boolean_t	running;	/* bound and usable */
	udi_boolean_t	started;	/* the driver has enabled the counter */

	udi_ubit32_t	period;		/* femtoseconds */
	udi_ubit32_t	width;		/* of the counter, bits */
	udi_ubit32_t	shortest;	/* ticks */
	udi_ubit32_t	n;		/* timers */
	unit_t		unit[MAX_TIMERS];

	int		io;
	udi_ubit32_t	io_unit;
	udi_boolean_t	service_due;
	udi_boolean_t	serviced;	/* a request may go first */
	udi_ubit8_t	services;	/* since the last interrupt */

	udi_boolean_t	child_bound;
	udi_gio_xfer_cb_t *cur;
	udi_boolean_t	copying;	/* cur is in udi_buf_write() */
	udi_ubit8_t	bytes[TIMER_GIO_READ_SIZE];
	udi_gio_xfer_cb_t *q[QUEUE];
	udi_ubit8_t	q_head, q_n;

	udi_gio_event_cb_t *event_cb;	/* NULL: the client has it */
	udi_ubit32_t	event_unit;	/* where to look for the next event */

	udi_gio_bind_cb_t *child_unbind;
	udi_ubit32_t	quieted;	/* timers stopped for it */
	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	n_intr;
} rdata_t;

static void next(rdata_t *rd);

/* ---- times ----------------------------------------------------------------------- */

/* UDI has no 64-bit type. */
typedef struct {
	udi_ubit32_t	hi, lo;
} wide_t;

static wide_t
multiply(udi_ubit32_t a, udi_ubit32_t b)
{
	udi_ubit32_t al = a & 0xFFFF, ah = a >> 16, bl = b & 0xFFFF, bh = b >> 16;
	udi_ubit32_t mid = ah * bl + (al * bl >> 16);
	udi_ubit32_t mid2 = al * bh + (mid & 0xFFFF);
	wide_t w;

	w.hi = ah * bh + (mid >> 16) + (mid2 >> 16);
	w.lo = mid2 << 16 | (al * bl & 0xFFFF);
	return w;
}

static void
add(wide_t *w, udi_ubit32_t n)
{
	w->lo += n;
	if (w->lo < n)
		w->hi++;
}

/* Divides *w and returns the remainder. */
static udi_ubit32_t
divide(wide_t *w, udi_ubit32_t by)
{
	udi_ubit32_t rest = 0, top;
	udi_ubit8_t i;

	for (i = 0; i < 64; i++) {
		top = rest >> 31;
		rest = rest << 1 | w->hi >> 31;
		w->hi = w->hi << 1 | w->lo >> 31;
		w->lo <<= 1;
		if (top || rest >= by) {
			rest -= by;
			w->lo |= 1;
		}
	}
	return rest;
}

static void
put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

static udi_ubit32_t
get32(const udi_ubit8_t *p)
{
	return (udi_ubit32_t)p[0] | (udi_ubit32_t)p[1] << 8 |
	       (udi_ubit32_t)p[2] << 16 | (udi_ubit32_t)p[3] << 24;
}

/* Seconds and nanoseconds of so many ticks */
static void
put_time(rdata_t *rd, udi_ubit8_t *p, udi_ubit32_t ticks)
{
	wide_t t = multiply(ticks, rd->period);
	udi_ubit32_t ns;

	add(&t, FS_PER_NS / 2);
	(void)divide(&t, FS_PER_NS);
	ns = divide(&t, NS_PER_S);
	put32(p, t.lo);
	put32(p + 4, ns);
}

/* The nearest number of ticks, or 0 if there are too many. No sum or product
 * here exceeds 64 bits. */
static udi_ubit32_t
to_ticks(rdata_t *rd, udi_ubit32_t s, udi_ubit32_t ns)
{
	wide_t t, fs;

	if (s > S_MAX)
		return 0;
	t = multiply(s, NS_PER_S);
	add(&t, ns);
	fs = multiply(t.lo, FS_PER_NS);
	fs.hi += t.hi * FS_PER_NS;
	add(&fs, rd->period / 2);
	(void)divide(&fs, rd->period);
	return fs.hi != 0 || fs.lo > TICKS_MAX ? 0 : fs.lo;
}

/* ---- events and expiries ----------------------------------------------------------- */

static void
send_event(rdata_t *rd)
{
	udi_gio_event_cb_t *cb = rd->event_cb;
	udi_ubit32_t i, k;

	if (cb == NULL || !rd->child_bound)
		return;
	for (i = 0; i < rd->n; i++) {
		k = rd->event_unit;
		rd->event_unit = (k + 1) % rd->n;
		if (rd->unit[k].event_due) {
			rd->unit[k].event_due = FALSE;
			rd->event_cb = NULL;
			cb->event_code = (udi_ubit8_t)k;
			udi_gio_event_ind(cb);
			return;
		}
	}
}

static void
gio_event_res(udi_gio_event_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->event_cb = cb;
	send_event(rd);
	next(rd);
}

/* The counter was at now. */
static void
advance(rdata_t *rd, udi_ubit32_t now)
{
	udi_ubit32_t i, n;
	unit_t *u;

	for (i = 0; i < rd->n; i++) {
		u = &rd->unit[i];
		if (u->mode == TIMER_GIO_STOPPED || now - u->base < u->ticks)
			continue;
		if (u->mode == TIMER_GIO_ONCE) {
			u->expired = 1;
			u->mode = TIMER_GIO_STOPPED;
			u->spent = TRUE;
		} else {
			n = (now - u->base) / u->ticks;
			u->expired += n;
			u->base += n * u->ticks;
		}
		u->event_due = TRUE;
	}
	send_event(rd);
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
timer_io(rdata_t *rd, int what, udi_index_t label, udi_ubit32_t unit)
{
	rd->io_unit = unit;
	rd->mem[W_TIMER] = TIMER(unit);
	rd->mem[W_BIT] = 1UL << unit;
	io(rd, what, label);
}

/* ---- requests ------------------------------------------------------------------------ */

static void
answer(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->cur;

	rd->cur = NULL;
	if (!rd->child_bound)
		st = UDI_STAT_TERMINATED;
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	rd->copying = FALSE;
	rd->cur->data_buf = buf;
	answer(rd, UDI_OK);
	next(rd);
}

/* rd->bytes has the answer, as long as the buffer. */
static void
reply(rdata_t *rd)
{
	udi_buf_t *buf = rd->cur->data_buf;

	rd->copying = TRUE;
	/* may call back before it returns: nothing after this */
	udi_buf_write(copied, UDI_GCB(rd->cur), rd->bytes, buf->buf_size, buf, 0,
		      buf->buf_size, UDI_NULL_BUF_PATH);
}

/* Check the next request and start it. TRUE: it was answered at once. */
static udi_boolean_t
serve(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->cur;
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t n = params->offset_lo, mode = params->offset_hi, ns, ticks;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0, need = 0;
	udi_boolean_t ok = n < rd->n && mode == 0;

	switch (cb->op) {
	case TIMER_GIO_OP_LIMITS:
		need = TIMER_GIO_LIMITS_SIZE;
		break;
	case TIMER_GIO_OP_START:
		need = TIMER_GIO_START_SIZE;
		ok = n < rd->n && (mode == TIMER_GIO_ONCE || mode == TIMER_GIO_REPEAT);
		break;
	case TIMER_GIO_OP_STOP:
		break;
	case TIMER_GIO_OP_READ:
		need = TIMER_GIO_READ_SIZE;
		break;
	case HPET_GIO_OP_COUNTER:
		need = HPET_GIO_COUNTER_SIZE;
		ok = n == 0 && mode == 0;
		break;
	default:
		answer(rd, UDI_STAT_NOT_SUPPORTED);
		return TRUE;
	}
	if (!ok || len != need) {
		answer(rd, UDI_STAT_NOT_UNDERSTOOD);
		return TRUE;
	}

	switch (cb->op) {
	case TIMER_GIO_OP_LIMITS:
		if (!rd->unit[n].usable) {
			answer(rd, UDI_STAT_NOT_SUPPORTED);
			return TRUE;
		}
		put_time(rd, rd->bytes, rd->shortest);
		put_time(rd, rd->bytes + 8, TICKS_MAX);
		reply(rd);
		return FALSE;
	case TIMER_GIO_OP_START:
		udi_buf_read(cb->data_buf, 0, need, rd->bytes);
		ns = get32(rd->bytes + 4);
		ticks = ns < NS_PER_S ? to_ticks(rd, get32(rd->bytes), ns) : 0;
		if (ticks < rd->shortest) {
			answer(rd, UDI_STAT_NOT_UNDERSTOOD);
			return TRUE;
		}
		if (!rd->unit[n].usable ||
		    (mode == TIMER_GIO_REPEAT && !rd->unit[n].can_repeat)) {
			answer(rd, UDI_STAT_NOT_SUPPORTED);
			return TRUE;
		}
		rd->unit[n].mode = TIMER_GIO_STOPPED;	/* until it has started */
		rd->unit[n].spent = FALSE;
		rd->mem[W_TICKS] = ticks;
		rd->mem[W_CONFIG] = T_LEVEL | T_INTR | T_ROUTE(rd->line) |
			(rd->unit[n].is_64bit ? T_32BIT : 0) |
			(mode == TIMER_GIO_REPEAT ? T_PERIODIC | T_SETVAL : 0);
		timer_io(rd, IO_REQUEST, L_START, n);
		return FALSE;
	case TIMER_GIO_OP_STOP:
		timer_io(rd, IO_REQUEST, L_STOP, n);
		return FALSE;
	default:				/* READ, COUNTER */
		io(rd, IO_REQUEST, L_COUNT);
		return FALSE;
	}
}

/* The registers have done their part of the current request. */
static void
served(rdata_t *rd, udi_status_t st, udi_ubit16_t result)
{
	const udi_gio_rw_params_t *params = rd->cur->tr_params;
	unit_t *u = &rd->unit[params->offset_lo];	/* 0 for COUNTER */
	udi_ubit32_t now = rd->mem[W_NOW];

	if (rd->cur->op == TIMER_GIO_OP_START) {
		u->expired = 0;
		u->event_due = FALSE;
		u->ticks = 0;
		if (st == UDI_OK && result == 0) {
			u->mode = params->offset_hi;
			u->ticks = rd->mem[W_TICKS];
			u->base = rd->mem[W_START];
			/* Its interrupt may have come before this. */
			rd->service_due = TRUE;
		} else
			udi_debug_printf("udi_hpet: timer %u did not start: %s\n",
					 (unsigned)params->offset_lo,
					 result == NO_ROUTE ? "it does not take the line" :
					 result == TOO_LATE ? "too slow" : "PIO");
	}
	if (st != UDI_OK || result != 0) {
		answer(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	switch (rd->cur->op) {
	case TIMER_GIO_OP_READ:
		advance(rd, now);
		put32(rd->bytes, u->mode);
		put32(rd->bytes + 4, u->expired);
		put_time(rd, rd->bytes + 8,
			 u->mode == TIMER_GIO_STOPPED ? 0 : now - u->base);
		put_time(rd, rd->bytes + 16, u->ticks);
		reply(rd);
		return;
	case HPET_GIO_OP_COUNTER:
		put32(rd->bytes, now);
		put32(rd->bytes + 4, rd->width == 64 ? rd->mem[W_NOW_HI] : 0);
		put32(rd->bytes + 8, rd->period);
		put32(rd->bytes + 12, rd->width);
		reply(rd);
		return;
	case TIMER_GIO_OP_STOP:
		advance(rd, now);		/* up to the stop */
		u->mode = TIMER_GIO_STOPPED;
		u->spent = FALSE;
		break;
	default:
		break;
	}
	answer(rd, UDI_OK);
}

static void
look_again(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->waiting = FALSE;
	rd->service_due = TRUE;
	rd->services = 0;
	next(rd);
}

/* After a look at the status: have all timers let go of the line? A bit that
 * nothing clears must not keep the driver busy for ever. */
static void
line_checked(rdata_t *rd)
{
	udi_time_t t;

	if ((rd->mem[W_STATUS] & ((1UL << rd->n) - 1)) == 0)
		return;
	if (rd->services < SERVICE_TRIES) {
		rd->service_due = TRUE;
	} else if (!rd->waiting && rd->child_bound) {
		rd->waiting = TRUE;
		t.seconds = 0;
		t.nanoseconds = LOOK_AGAIN_NS;
		udi_timer_start(look_again, rd->timer_gcb, t);
	}
}

static void bind_done(rdata_t *rd, const char *problem, udi_status_t st);
static void probed(rdata_t *rd);
static void surveyed(rdata_t *rd);
static void enabled(rdata_t *rd);
static void leave_bus(rdata_t *rd);

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	int was = rd->io;

	(void)buf;
	rd->io = IO_NONE;
	switch (was) {
	case IO_PROBE:
	case IO_SURVEY:
	case IO_ENABLE:
		if (st != UDI_OK)
			bind_done(rd, "PIO", UDI_STAT_HW_PROBLEM);
		else if (was == IO_PROBE)
			probed(rd);
		else if (was == IO_SURVEY)
			surveyed(rd);
		else
			enabled(rd);
		return;
	case IO_DISABLE:
		rd->started = FALSE;
		leave_bus(rd);
		return;
	case IO_REQUEST:
		served(rd, st, result);
		break;
	case IO_SERVICE:
		if (st != UDI_OK)
			break;
		line_checked(rd);
		advance(rd, rd->mem[W_NOW]);
		break;
	default:			/* IO_SPENT, IO_QUIET */
		break;
	}
	next(rd);
}

static void teardown(rdata_t *rd);

/* Look for work whenever something has ended. */
static void
next(rdata_t *rd)
{
	udi_gio_bind_cb_t *leaving;
	udi_ubit32_t i;

	if (!rd->running)
		return;
	if (rd->unbind != NULL && rd->io == IO_NONE) {	/* no client is left */
		rd->running = FALSE;
		teardown(rd);
		return;
	}
	while (rd->io == IO_NONE && rd->cur == NULL) {
		if (rd->service_due && !(rd->serviced && rd->q_n > 0)) {
			rd->service_due = FALSE;
			rd->serviced = TRUE;
			rd->services++;
			io(rd, IO_SERVICE, L_SERVICE);
			return;
		}
		for (i = 0; i < rd->n && !rd->unit[i].spent; i++)
			;
		if (i < rd->n) {
			rd->unit[i].spent = FALSE;
			timer_io(rd, IO_SPENT, L_STOP, i);
			return;
		}
		if (rd->q_n > 0) {
			rd->serviced = FALSE;
			rd->cur = rd->q[rd->q_head];
			rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % QUEUE);
			rd->q_n--;
			if (!serve(rd))
				return;
			continue;
		}
		leaving = rd->child_unbind;
		if (leaving == NULL)
			return;
		if (rd->quieted < rd->n) {
			timer_io(rd, IO_QUIET, L_STOP, rd->quieted++);
			return;
		}
		if (rd->event_cb == NULL)
			return;			/* gio_event_res() goes on */
		udi_cb_free(UDI_GCB(rd->event_cb));
		rd->event_cb = NULL;
		rd->child_unbind = NULL;
		udi_gio_unbind_ack(leaving);
		return;
	}
}

/* ---- interrupts ------------------------------------------------------------------------ */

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
	rd->service_due = TRUE;
	rd->services = 0;
	next(rd);
}

/* ---- udi_gio provider ------------------------------------------------------------------- */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_gio_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	new_cb->context = gcb->context;
	rd->event_cb = UDI_MCB(new_cb, udi_gio_event_cb_t);
	udi_gio_bind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t), rd->n, 0, UDI_OK);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_ubit32_t i;
	unit_t *u;

	if (!rd->running || rd->child_bound || rd->child_unbind != NULL ||
	    rd->unbind != NULL) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	/* The bind or the last client's unbind has stopped the timers. */
	for (i = 0; i < rd->n; i++) {
		u = &rd->unit[i];
		u->mode = TIMER_GIO_STOPPED;
		u->ticks = u->expired = 0;
		u->spent = u->event_due = FALSE;
	}
	rd->child_bound = TRUE;
	udi_cb_alloc(got_gio_event_cb, UDI_GCB(cb), CB_GIO_EVENT, UDI_GCB(cb)->channel);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_gio_xfer_cb_t *q;
	udi_ubit32_t i;

	rd->child_bound = FALSE;
	while (rd->q_n > 0) {
		q = rd->q[rd->q_head];
		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % QUEUE);
		rd->q_n--;
		udi_gio_xfer_nak(q, UDI_STAT_TERMINATED);
	}
	for (i = 0; i < rd->n; i++)
		rd->unit[i].mode = TIMER_GIO_STOPPED;
	rd->quieted = 0;
	rd->child_unbind = cb;
	next(rd);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (!rd->child_bound || rd->q_n == QUEUE) {
		udi_gio_xfer_nak(cb, rd->child_bound ? UDI_STAT_BUSY :
				 UDI_STAT_TERMINATED);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % QUEUE] = cb;
	rd->q_n++;
	next(rd);
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

static void
bind_done(rdata_t *rd, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	if (st != UDI_OK)
		udi_debug_printf("udi_hpet: bind failed: %s\n", problem);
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
	rd->regs = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	rd->intr_channel = UDI_NULL_CHANNEL;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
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
got_timer_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->timer_gcb = new_cb;
	udi_mem_alloc(got_mem, gcb, N_WORDS * 4, UDI_MEM_MOVABLE);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->io_gcb = new_cb;
	udi_cb_alloc(got_timer_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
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
	rd->bus_gcb = UDI_GCB(cb);
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void got_line(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length);

static void
probed(rdata_t *rd)
{
	udi_ubit32_t cap = rd->mem[W_CAP];

	rd->period = rd->mem[W_PERIOD];
	/* Where nothing answers, all bits are the same. */
	if ((cap & CAP_REVISION) == 0 || cap >> 16 == 0 || cap >> 16 == 0xFFFF ||
	    rd->period < PERIOD_MIN || rd->period > PERIOD_MAX) {
		bind_done(rd, "no such timer", UDI_STAT_CANNOT_BIND);
		return;
	}
	/* Then timer 0 is the clock of the system. Do not touch it. */
	if (rd->mem[W_GENERAL] & CONFIG_LEGACY) {
		bind_done(rd, "in use as the system's clock", UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->started = !(rd->mem[W_GENERAL] & CONFIG_ENABLE);
	rd->width = cap & CAP_64BIT ? 64 : 32;
	rd->n = CAP_TIMERS(cap);
	if (rd->n > MAX_TIMERS)
		rd->n = MAX_TIMERS;
	rd->shortest = to_ticks(rd, 0, SHORTEST_NS);
	udi_instance_attr_get(got_line, rd->bus_gcb, "%isa_irq0", 0, &rd->line,
			      sizeof rd->line);
}

static void
got_line(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	if (type != UDI_ATTR_UBIT32 || length != sizeof rd->line || rd->line > 31)
		rd->line = 0;
	/* Firmware may have left a timer running. */
	timer_io(rd, IO_SURVEY, L_STOP, 0);
}

/* Timer io_unit was stopped, and what it can do is known. */
static void
surveyed(rdata_t *rd)
{
	unit_t *u = &rd->unit[rd->io_unit];

	u->usable = rd->line != 0 && (rd->mem[W_ROUTES] >> rd->line & 1) != 0;
	u->can_repeat = (rd->mem[W_TCAP] & T_CAN_REPEAT) != 0;
	u->is_64bit = (rd->mem[W_TCAP] & T_64BIT) != 0;
	if (rd->io_unit + 1 < rd->n)
		timer_io(rd, IO_SURVEY, L_STOP, rd->io_unit + 1);
	else
		io(rd, IO_ENABLE, L_ENABLE);
}

static void intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h);

static void
enabled(rdata_t *rd)
{
	udi_ubit32_t i, usable = 0;

	if (rd->mem[W_NOW] == rd->mem[W_START]) {
		bind_done(rd, "the counter does not count", UDI_STAT_CANNOT_BIND);
		return;
	}
	for (i = 0; i < rd->n; i++)
		usable += rd->unit[i].usable != FALSE;
	udi_debug_printf("udi_hpet: %u timers, %u on interrupt %u, %u-bit counter, %u fs\n",
			 (unsigned)rd->n, (unsigned)usable, (unsigned)rd->line,
			 (unsigned)rd->width, (unsigned)rd->period);
	if (usable == 0) {			/* it still tells the time */
		bind_done(rd, NULL, UDI_OK);
		return;
	}
	udi_pio_map(intr_mapped, rd->bus_gcb, UDI_PCI_BAR_0, 0, REG_SIZE, intr_list,
		    NELEM(intr_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_attach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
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
	udi_cb_alloc(got_attach_cb, gcb, CB_INTR_ATTACH, rd->bus_gcb->channel);
}

static void
intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->intr_regs = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, rd);
}

static void
got_intr_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_event_cbs < EVENT_CBS)
		udi_cb_alloc(got_intr_event_cb, gcb, CB_INTR_EVENT, rd->intr_channel);
	else
		bind_done(rd, NULL, UDI_OK);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (st != UDI_OK)
		rd->intr_regs = cb->preprocessing_handle;	/* still ours */
	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		bind_done(rd, "no interrupt", st);
		return;
	}
	rd->intr_attached = TRUE;
	udi_cb_alloc(got_intr_event_cb, rd->bus_gcb, CB_INTR_EVENT, rd->intr_channel);
}

/* ---- unbind ---------------------------------------------------------------------------- */

static void
got_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
leave_bus(rdata_t *rd)
{
	if (rd->intr_attached)
		udi_cb_alloc(got_detach_cb, rd->bus_gcb, CB_INTR_DETACH,
			     rd->bus_gcb->channel);
	else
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

/* The timers are stopped. The counter goes back to how it was found. */
static void
teardown(rdata_t *rd)
{
	if (rd->waiting)
		udi_timer_cancel(rd->timer_gcb);
	rd->waiting = FALSE;
	if (rd->started)
		io(rd, IO_DISABLE, L_DISABLE);
	else
		leave_bus(rd);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	/* The environment closes only bind channels by itself. */
	if (rd->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_channel);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->intr_regs);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_hpet: unbound after %u interrupts\n", (unsigned)rd->n_intr);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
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
		udi_strcpy(a[0].attr_name, "gio_type");
		udi_strcpy((char *)a[0].attr_value, TIMER_GIO_TYPE);
		a[0].attr_length = sizeof TIMER_GIO_TYPE;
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
	if (rd->running)
		next(rd);
	else
		teardown(rd);		/* after a failed bind */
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
static udi_intr_handler_ops_t intr_ops = {
	intr_channel_event_ind, intr_event_ind
};
static udi_gio_provider_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req,
	gio_event_res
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
	{ CB_GIO_EVENT, META_GIO, UDI_GIO_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
