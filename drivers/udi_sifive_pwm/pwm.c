/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_sifive_pwm/pwm.c -- UDI driver for the pulse width modulator of
 * SiFive's FE310, FU540 and FU740. A udi_gio provider with the operations in
 * common/pwm/pwm_gio.h. See PROVENANCE.md. One region, strict C90.
 *
 * One counter runs from 0 to comparator 0 and starts again. Output N is high
 * from the moment that the counter reaches comparator N until the end. So the
 * high part comes last. The interrupts are the comparators' outputs too, with
 * no way to mask them in the device. The driver does not attach them, as
 * nothing needs one interrupt per period.
 *
 * Every request is one PIO transaction, with its parameters in the scratch
 * space of its own control block. Only a wave that runs once stays with the
 * driver, until a timer finds that the counter has stopped.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/pwm/pwm_gio.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2

#define CB_BUS_BIND	1
#define CB_GIO_XFER	2
#define CB_GCB		3

#define OUTPUTS		PWM_GIO_OUTPUTS
#define CLOCK_MIN	1000UL
#define CLOCK_MAX	1000000000UL	/* scale() cannot do more */
#define NS		1000000000UL
#define ONCE_TRIES	8

/* Registers, 32 bits wide */
#define CFG		0x00
#define  CFG_SCALE	0x0000000FUL	/* the counter is divided by 2^n */
#define  CFG_ZEROCMP	0x00000200UL	/* start again after comparator 0 */
#define  CFG_DEGLITCH	0x00000400UL	/* no second edge within a period */
#define  CFG_ALWAYS	0x00001000UL
#define  CFG_ONCE	0x00002000UL	/* 0 again after one period */
#define  CFG_SHAPES	0x0F0F0100UL	/* centered, ganged, sticky */
#define  CFG_RESERVED	0x00F0C8F0UL
#define COUNT		0x08		/* 31 bits */
#define CMP(n)		(0x20 + 4 * (n))	/* 16 bits */
#define REG_SIZE	0x30

/* One more is needed for an output that stays low. */
#define CMP_MAX		0xFFFEUL

/* ---- PIO ------------------------------------------------------------------- */

/* Words of the scratch space */
#define S_CMP0		0	/* then comparators 1 to 3 */
#define S_CFG		4
#define S_COUNT		5
#define S_REG		0	/* for L_DUTY: a comparator, */
#define S_VALUE		1	/* what it becomes */
#define S_WORDS		6

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* the same with the register's offset in a CPU register */
#define OUT_AT(r, at)	{ UDI_PIO_OUT_IND + (r), B4, (at) }
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R6, B4, (r) }
#define SAVE(w, reg)	IN(R0, reg), STORE(w, R0)
#define PUT(reg, w)	LOAD(R0, w), OUT(R0, reg)
/* Stop and rewind the counter. ALWAYS and ONCE are among the bits that go. */
#define REWIND \
	IN(R0, CFG), ANDI(R0, CFG_SCALE | CFG_ZEROCMP | CFG_DEGLITCH), \
	OUT(R0, CFG), IMM(R0, 0), OUT(R0, COUNT)

#define L_READ		1
#define L_RUN		2
#define L_DUTY		3
#define L_STOP		4

static udi_pio_trans_t reg_list[] = {
	LABEL(L_READ),
	SAVE(S_CFG, CFG), SAVE(S_COUNT, COUNT),
	SAVE(S_CMP0, CMP(0)), SAVE(S_CMP0 + 1, CMP(1)),
	SAVE(S_CMP0 + 2, CMP(2)), SAVE(S_CMP0 + 3, CMP(3)),
	ENDI(0),

	/* 1: the comparators have fewer than 16 bits, as some of the FE310's */
	LABEL(L_RUN),
	REWIND,
	IMM(R1, 0xFFFF), OUT(R1, CMP(0)), IN(R0, CMP(0)),
	{ UDI_PIO_XOR + R0, B4, R1 }, SKIPZ(R0), ENDI(1),
	PUT(CMP(0), S_CMP0), PUT(CMP(1), S_CMP0 + 1),
	PUT(CMP(2), S_CMP0 + 2), PUT(CMP(3), S_CMP0 + 3),
	PUT(CFG, S_CFG),
	ENDI(0),

	LABEL(L_DUTY),
	LOAD(R1, S_REG), LOAD(R0, S_VALUE), OUT_AT(R0, R1),
	ENDI(0),

	/* All low. */
	LABEL(L_STOP),
	REWIND,
	IMM(R0, 0xFFFF), OUT(R0, CMP(0)), OUT(R0, CMP(1)), OUT(R0, CMP(2)),
	OUT(R0, CMP(3)),
	IMM(R0, 0), OUT(R0, CFG),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

/* What the wave that runs once waits for */
enum { ONCE_NONE, ONCE_START, ONCE_TIMER, ONCE_CHECK, ONCE_END };

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_bus_bind_cb_t *bus_cb;		/* NULL: not bound */
	udi_pio_handle_t regs;
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	udi_ubit32_t	clock;
	udi_boolean_t	running;

	/* The wave that this driver started, if it runs on: */
	udi_boolean_t	repeating;
	udi_ubit32_t	cmp0, shift;		/* the period */
	udi_ubit32_t	ticks;			/* the same in clocks */

	udi_cb_t	*once_gcb;
	int		once_state;
	udi_gio_xfer_cb_t *once;		/* its request */
	udi_status_t	once_abort;		/* UDI_OK: none */
	udi_status_t	once_result;
	udi_ubit32_t	once_tries;

	udi_boolean_t	child_bound;
	udi_ubit32_t	busy;			/* requests in the environment */
	udi_gio_bind_cb_t *child_unbind;	/* waits for them */
	udi_mgmt_cb_t	*unbind;
} rdata_t;

/* ---- requests ------------------------------------------------------------------ */

/* The last thing done with a request. Nothing may follow it. */
static void
answer(udi_gio_xfer_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_gio_bind_cb_t *u = rd->child_unbind;

	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
	if (--rd->busy == 0 && u != NULL) {
		rd->child_unbind = NULL;
		udi_gio_unbind_ack(u);
	}
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);

	cb->data_buf = buf;
	answer(cb, UDI_OK);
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

static void
put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

static udi_ubit32_t
le32(const udi_ubit8_t *p)
{
	return (udi_ubit32_t)p[0] | (udi_ubit32_t)p[1] << 8 |
	       (udi_ubit32_t)p[2] << 16 | (udi_ubit32_t)p[3] << 24;
}

/* The answer to PWM_GIO_OP_STATE, from the registers. */
static void
state(rdata_t *rd, const udi_ubit32_t *s, udi_ubit8_t *bytes)
{
	udi_ubit32_t cfg = s[S_CFG], shift = cfg & CFG_SCALE, i, high, period;

	udi_memset(bytes, 0, PWM_STATE_SIZE);
	put32(bytes + PWM_STATE_CLOCK, rd->clock);
	if (!(cfg & (CFG_ALWAYS | CFG_ONCE)))
		return;				/* PWM_GIO_STOPPED */
	if ((cfg & CFG_SHAPES) || !(cfg & CFG_ZEROCMP)) {
		put32(bytes + PWM_STATE_MODE, PWM_GIO_FOREIGN);
		return;
	}
	put32(bytes + PWM_STATE_MODE, cfg & CFG_ALWAYS ? PWM_GIO_REPEAT : PWM_GIO_ONCE);
	period = (s[S_CMP0] << shift) + 1;
	put32(bytes + PWM_STATE_PERIOD, scale(period, NS, rd->clock));
	for (i = 1; i <= OUTPUTS; i++) {
		high = s[S_CMP0 + i] == 0 ? period : s[S_CMP0 + i] > s[S_CMP0] ? 0 :
			((s[S_CMP0] - s[S_CMP0 + i]) << shift) + 1;
		put32(bytes + PWM_STATE_HIGH(i), scale(high, NS, rd->clock));
	}
}

/* The value of a comparator for an output that is high for so long. */
static udi_ubit32_t
compare(rdata_t *rd, udi_ubit32_t ns)
{
	udi_ubit32_t ticks = scale(ns, rd->clock, NS), n;

	if (ticks == 0)
		return rd->cmp0 + 1;	/* never reached: always low */
	if (ticks >= rd->ticks)
		return 0;
	/* It is high from here to cmp0, whose last step has one clock. */
	ticks--;
	n = (ticks >> rd->shift) + (rd->shift != 0 ? ticks >> (rd->shift - 1) & 1 : 0);
	return n >= rd->cmp0 ? 0 : rd->cmp0 - n;
}

/* ---- the wave that runs once --------------------------------------------------- */

static void once_io(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result);

/* Make the outputs low and answer. */
static void
once_end(rdata_t *rd, udi_status_t st)
{
	rd->once_result = st;
	rd->once_state = ONCE_END;
	udi_pio_trans(once_io, rd->once_gcb, rd->regs, L_STOP, NULL, NULL);
}

static void
once_expired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->once_state = ONCE_CHECK;
	udi_pio_trans(once_io, gcb, rd->regs, L_READ, NULL, NULL);
}

static void
once_wait(rdata_t *rd, udi_ubit32_t ns)
{
	udi_time_t t;

	if (rd->once_abort != UDI_OK) {
		once_end(rd, rd->once_abort);
		return;
	}
	t.seconds = ns / NS;
	t.nanoseconds = ns % NS;
	rd->once_state = ONCE_TIMER;
	udi_timer_start(once_expired, rd->once_gcb, t);
}

static void
once_io(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	const udi_ubit32_t *s = gcb->scratch;
	udi_gio_xfer_cb_t *cb = rd->once;

	(void)buf;
	(void)result;
	if (rd->once_state == ONCE_END) {
		rd->once_state = ONCE_NONE;
		rd->once = NULL;
		answer(cb, st != UDI_OK ? UDI_STAT_HW_PROBLEM : rd->once_result);
	} else if (st != UDI_OK || (s[S_CFG] & CFG_RESERVED))
		once_end(rd, UDI_STAT_HW_PROBLEM);
	else if (!(s[S_CFG] & CFG_ONCE))
		once_end(rd, UDI_OK);
	else if (++rd->once_tries >= ONCE_TRIES)
		once_end(rd, UDI_STAT_TIMEOUT);
	else
		once_wait(rd, scale(rd->ticks, NS, rd->clock) / 4 + 1000);
}

/* End it early, or as soon as what is going on has ended. */
static void
once_stop(rdata_t *rd, udi_status_t why)
{
	if (rd->once == NULL || rd->once_state == ONCE_END)
		return;
	rd->once_abort = why;
	if (rd->once_state == ONCE_TIMER) {
		udi_timer_cancel(rd->once_gcb);
		once_end(rd, why);
	}
}

/* ---- all requests ---------------------------------------------------------------- */

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	udi_ubit8_t bytes[PWM_STATE_SIZE];

	(void)buf;
	if (st == UDI_OK && result != 0) {
		rd->repeating = FALSE;
		st = UDI_STAT_HW_PROBLEM;
	}
	if (cb == rd->once) {
		if (st != UDI_OK)
			once_end(rd, UDI_STAT_HW_PROBLEM);
		else
			once_wait(rd, scale(rd->ticks, NS, rd->clock) + 1);
		return;
	}
	if (st != UDI_OK || (cb->op == PWM_GIO_OP_STATE &&
	    (((udi_ubit32_t *)gcb->scratch)[S_CFG] & CFG_RESERVED))) {
		answer(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (cb->op == PWM_GIO_OP_STATE) {
		state(rd, gcb->scratch, bytes);
		udi_buf_write(copied, gcb, bytes, PWM_STATE_SIZE, cb->data_buf, 0,
			      PWM_STATE_SIZE, UDI_NULL_BUF_PATH);
		return;
	}
	answer(cb, UDI_OK);
}

/* Turn a request for a wave into register values. */
static udi_status_t
prepare_run(rdata_t *rd, udi_gio_xfer_cb_t *cb, udi_boolean_t once)
{
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t *s = UDI_GCB(cb)->scratch, ticks, shift, cmp0, ns, i;
	udi_ubit32_t old_cmp0 = rd->cmp0, old_shift = rd->shift, old_ticks = rd->ticks;
	udi_ubit8_t bytes[4 * OUTPUTS];

	/* The counter goes from 0 to cmp0 << shift. */
	ticks = scale(params->offset_lo, rd->clock, NS);
	if (ticks < 3)
		return UDI_STAT_NOT_UNDERSTOOD;
	for (shift = 0; shift < CFG_SCALE && (ticks - 1) >> shift > CMP_MAX; shift++)
		;
	cmp0 = (ticks - 1) >> shift;
	if (cmp0 > CMP_MAX)
		return UDI_STAT_NOT_UNDERSTOOD;
	udi_buf_read(cb->data_buf, 0, sizeof bytes, bytes);
	rd->cmp0 = cmp0;
	rd->shift = shift;
	rd->ticks = (cmp0 << shift) + 1;
	s[S_CMP0] = cmp0;
	s[S_CFG] = shift | CFG_ZEROCMP | CFG_DEGLITCH | (once ? CFG_ONCE : CFG_ALWAYS);
	for (i = 1; i <= OUTPUTS; i++) {
		ns = le32(bytes + 4 * (i - 1));
		s[S_CMP0 + i] = compare(rd, ns);
		/* Nothing would end a high level after the only period. */
		if (ns > params->offset_lo || (once && s[S_CMP0 + i] == 0)) {
			rd->cmp0 = old_cmp0;
			rd->shift = old_shift;
			rd->ticks = old_ticks;
			return UDI_STAT_NOT_UNDERSTOOD;
		}
	}
	rd->repeating = !once;
	if (once) {
		rd->once = cb;
		rd->once_state = ONCE_START;
		rd->once_abort = UDI_OK;
		rd->once_tries = 0;
	}
	return UDI_OK;
}

/* Turn a request into a trans list and its scratch words. */
static udi_status_t
prepare(rdata_t *rd, udi_gio_xfer_cb_t *cb, udi_index_t *label)
{
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t *s = UDI_GCB(cb)->scratch;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_ubit32_t lo = params->offset_lo, hi = params->offset_hi;

	switch (cb->op) {
	case PWM_GIO_OP_STATE:
		*label = L_READ;
		return lo != 0 || hi != 0 || len != PWM_STATE_SIZE ?
			UDI_STAT_NOT_UNDERSTOOD : UDI_OK;
	case PWM_GIO_OP_STOP:
		if (lo != 0 || hi != 0 || len != 0)
			return UDI_STAT_NOT_UNDERSTOOD;
		*label = L_STOP;
		rd->repeating = FALSE;
		once_stop(rd, UDI_STAT_ABORTED);
		return UDI_OK;
	case PWM_GIO_OP_RUN:
		if ((hi != PWM_GIO_REPEAT && hi != PWM_GIO_ONCE) || len != 4 * OUTPUTS)
			return UDI_STAT_NOT_UNDERSTOOD;
		if (rd->once != NULL)
			return UDI_STAT_BUSY;
		*label = L_RUN;
		return prepare_run(rd, cb, hi == PWM_GIO_ONCE);
	case PWM_GIO_OP_HIGH:
		if (lo == 0 || lo > OUTPUTS || len != 0 || !rd->repeating ||
		    hi > scale(rd->ticks, NS, rd->clock))
			return UDI_STAT_NOT_UNDERSTOOD;
		*label = L_DUTY;
		s[S_REG] = CMP(lo);
		s[S_VALUE] = compare(rd, hi);
		return UDI_OK;
	default:
		return UDI_STAT_NOT_SUPPORTED;
	}
}

/* ---- udi_gio provider ------------------------------------------------------------ */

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
	rd->repeating = FALSE;		/* a wave there may be is not this client's */
	udi_gio_bind_ack(cb, OUTPUTS, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->child_bound = FALSE;
	if (rd->busy == 0) {
		udi_gio_unbind_ack(cb);
		return;
	}
	/* A transaction takes microseconds and is not cut short. */
	rd->child_unbind = cb;
	once_stop(rd, UDI_STAT_TERMINATED);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_index_t label = 0;
	udi_status_t st = rd->child_bound ? prepare(rd, cb, &label) : UDI_STAT_TERMINATED;

	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	rd->busy++;
	udi_pio_trans(io_done, UDI_GCB(cb), rd->regs, label, NULL, NULL);
}

/* ---- bind, in the order of the functions ------------------------------------------- */

static void
bind_done(rdata_t *rd, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	if (st != UDI_OK)
		udi_debug_printf("sfpwm: bind failed: %s\n", problem);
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
	udi_ubit32_t *s = gcb->scratch;

	(void)buf;
	(void)result;
	/* An absent block reads as all ones. */
	if (st != UDI_OK || (s[S_CFG] & CFG_RESERVED) || (s[S_COUNT] >> 31) ||
	    ((s[S_CMP0] | s[S_CMP0 + 1] | s[S_CMP0 + 2] | s[S_CMP0 + 3]) >> 16))
		bind_done(rd, "no PWM", UDI_STAT_CANNOT_BIND);
	else
		bind_done(rd, NULL, UDI_OK);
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
	udi_pio_trans(probed, gcb, h, L_READ, NULL, NULL);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->once_gcb = new_cb;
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
		bind_done(rd, "clock frequency unknown", UDI_STAT_CANNOT_BIND);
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
	if (rd->once_gcb != NULL)
		udi_cb_free(rd->once_gcb);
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
		udi_strcpy(a[0].attr_name, "gio_type");
		udi_strcpy((char *)a[0].attr_value, PWM_GIO_TYPE);
		a[0].attr_length = sizeof PWM_GIO_TYPE;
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
	{ 0 }
};
/* The second entry gives the clients' requests their scratch space. */
static udi_layout_t rw_params_layout[] = {
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T, UDI_DL_END
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, S_WORDS * 4, 0, NULL },
	{ CB_GIO_XFER, META_GIO, UDI_GIO_XFER_CB_NUM, S_WORDS * 4,
	  sizeof (udi_gio_rw_params_t), rw_params_layout },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, S_WORDS * 4 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
