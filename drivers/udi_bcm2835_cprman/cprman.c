/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_bcm2835_cprman/cprman.c -- UDI driver for the clock manager of
 * the BCM2835, BCM2836 and BCM2837, a provider of the udi_x_clk draft. See
 * PROVENANCE.md. One region, strict C90.
 *
 * Five PLLs have output channels with a divider each, and about thirty clock
 * generators divide an output or the oscillator. The firmware on the graphics
 * processor sets the PLLs up and changes some of them as it likes. So this
 * driver reports PLLs and channels, and controls only the generators of the
 * peripherals. For them it uses the oscillator and PLLD, which stay as they are.
 *
 * One request runs at a time: read the registers, decide, change one generator
 * in steps, read again and answer. A generator may only be changed while it
 * stands still, and it stops at the end of a cycle. The driver waits for that.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_X_PLATFORM_VERSION	0x091
#define UDI_X_CLK_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_platform.h>
#include <udi_x_clk.h>
#include "cprman_clocks.h"

#define META_BUS	1
#define META_CLK	2

#define OPS_BUS		1
#define OPS_CLK		2

#define CB_BUS_BIND	1
#define CB_GCB		2

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* registers, 32 bits. A write needs the password in its top byte, which reads
 * as 0. */
#define PASSWORD	0x5A000000UL
#define R_LOCK		0x114		/* a bit for each PLL that is stable */
#define  LOCK_ALL	0x1F00UL
#define REG_SIZE	0x1660

/* the control register of a generator */
#define CTL_SOURCE	0x000FUL
#define  SOURCE_OSC	1
#define  SOURCE_PLL	4		/* and the next five */
#define  SOURCE_PLLD	6
#define CTL_ENABLE	0x0010UL
#define CTL_GATE	0x0040UL
#define CTL_BUSY	0x0080UL
#define CTL_FRACTION	0x0200UL	/* use the fraction. 2 bits with F_MASH */
#define CTL_FRACTIONS	0x0600UL
#define CTL_READ_ONLY	0x0180UL
/* the divider: 12 bits, then a fraction of 12 bits */
#define DIV_ONE		0x1000UL
#define DIV_MASK	0xFFFFFFUL
/* a channel of a PLL */
#define CHANNEL_OFF	0x100UL
#define CHANNEL_DIV	0x0FFUL		/* 0 is 256 */
/* the control and fraction registers of a PLL */
#define PLL_NDIV	0x3FFUL
#define PLL_PDIV(v)	((v) >> 12 & 7)
#define PLL_FRACTION	0xFFFFFUL	/* 20 bits */

#define OSC_DEFAULT	19200000UL
#define OSC_MIN		1000000UL
#define OSC_MAX		100000000UL

#define SLOTS		4		/* consumers */
#define MAX_REQ		4		/* requests of each */
#define QUEUE		(SLOTS * (MAX_REQ + 3))
#define STOP_TRIES	20		/* 1 ms apart. The slowest clock is 4.7 kHz */

/* ---- PIO ------------------------------------------------------------------- */

/* The snapshot: first the registers of the PLLs, then those of one generator,
 * then the control register of PERI_IMAGE and the generator VPU. */
enum { P_CM, P_CTRL, P_ANA1, P_FRAC, P_WORDS };
#define S_LOCK		(N_PLLS * P_WORDS)
#define S_CHANNEL	(S_LOCK + 1)
#define N_CHANNELS	16
#define S_CTL		(S_CHANNEL + N_CHANNELS)
#define S_DIV		(S_CTL + 1)
#define S_IMAGE		(S_CTL + 2)
#define S_VPU_CTL	(S_CTL + 3)
#define S_VPU_DIV	(S_CTL + 4)
#define S_WORDS		(S_CTL + 5)

/* words of the trans memory */
#define M_REG		0		/* in: the control register */
#define M_CTL		1		/* in: what to write there, all complete */
#define M_DIV		2
#define M_THEN		3		/* and at the end */
#define M_SNAP		4		/* out */
#define M_LIST		(M_SNAP + S_WORDS)	/* in: the registers to read */
#define M_WORDS		(M_LIST + S_WORDS)

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }	/* clears bits 16 to 31 */
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define INX(r, at)	{ UDI_PIO_IN_IND + (r), B4, (at) }
#define OUTX(r, at)	{ UDI_PIO_OUT_IND + (r), B4, (at) }
#define FETCH(r, at)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (at), B4, (r) }
#define KEEP(at, r)	{ UDI_PIO_STORE + UDI_PIO_MEM + (at), B4, (r) }
#define LOAD(r, w)	IMM(R6, (w) * 4), FETCH(r, R6)

#define L_SNAP		1
#define L_CONTROL	2	/* write the control register */
#define L_STOPPED	3	/* 1: it still runs */
#define L_CHANGE	4	/* control, divider, control */

static udi_pio_trans_t reg_list[] = {
	LABEL(L_SNAP),
	IMM(R2, M_LIST * 4), IMM(R3, M_SNAP * 4), IMM(R5, S_WORDS),
	LABEL(10),
	FETCH(R1, R2), INX(R0, R1), KEEP(R3, R0),
	ADDI(R2, 4), ADDI(R3, 4), ADDI(R5, 0xFFFF),
	SKIPZ(R5), BR(10),
	ENDI(0),

	LABEL(L_CONTROL),
	LOAD(R1, M_REG), LOAD(R0, M_CTL), OUTX(R0, R1),
	ENDI(0),

	LABEL(L_STOPPED),
	LOAD(R1, M_REG), IMM(R5, 10),
	LABEL(11),
	INX(R0, R1), ANDI(R0, CTL_BUSY), SKIPNZ(R0), ENDI(0),
	DELAY(1), ADDI(R5, 0xFFFF), SKIPZ(R5), BR(11),
	ENDI(1),

	LABEL(L_CHANGE),
	LOAD(R1, M_REG), LOAD(R0, M_CTL), OUTX(R0, R1),
	ADDI(R1, 4), LOAD(R0, M_DIV), OUTX(R0, R1),
	ADDI(R1, 0xFFFC), LOAD(R0, M_THEN), OUTX(R0, R1),
	ENDI(0)
};

/* ---- state ------------------------------------------------------------------- */

/* queued work */
enum { Q_ATTACH, Q_DETACH, Q_REQUEST, Q_CLOSED, Q_RELEASE };

typedef struct {
	udi_cb_t	*cb;
	udi_ubit8_t	kind;
	udi_ubit8_t	slot;
} work_t;

/* one consumer */
typedef struct {
	udi_boolean_t	attached;
	udi_ubit8_t	count;
	udi_ubit8_t	held;			/* a bit for each entry */
	udi_ubit8_t	requests;		/* in the queue */
	udi_ubit8_t	index[UDI_X_RES_MAX_SPEC];	/* the consumer's */
	udi_ubit8_t	clock[UDI_X_RES_MAX_SPEC];	/* ours */
} slot_t;

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;	/* the slot */
} chan_t;

/* what the running trans list or timer is for */
enum {
	E_IDLE, E_PROBE,
	E_LOOK,			/* before the request is decided */
	E_STOP, E_STOPPED, E_PAUSE,	/* stop the generator, wait for that */
	E_CHANGE,
	E_RESULT		/* read what the answer says */
};

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_bus_bind_cb_t *bus_cb;	/* NULL: not bound */
	udi_cb_t	*gcb;		/* for lists and the timer */
	udi_pio_handle_t regs;
	udi_ubit32_t	*mem;
	udi_ubit32_t	*snap;		/* a part of mem */
	udi_ubit8_t	attr[4];
	udi_boolean_t	running;
	udi_ubit8_t	enum_next;
	udi_ubit32_t	osc;

	int		state;
	work_t		work;		/* what is being done */
	udi_status_t	status;		/* its answer */
	udi_ubit8_t	entry;		/* of the slot: the clock */
	udi_boolean_t	have_rate;	/* answer rate instead of the clock's */
	udi_ubit32_t	rate;
	udi_boolean_t	change;		/* new_ctl and new_div after the stop */
	udi_ubit32_t	new_ctl, new_div;
	udi_ubit32_t	old_ctl;
	udi_ubit8_t	tries;

	work_t		q[QUEUE];
	udi_ubit8_t	q_head, q_n;
	slot_t		slot[SLOTS];
	udi_ubit8_t	holds[NELEM(clocks)];

	udi_mgmt_cb_t	*unbind;
} rdata_t;

static void next(rdata_t *rd);

/* ---- rates ----------------------------------------------------------------------- */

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

/* a * b / c, rounded down, or up. The most that fits if that is too much. */
static udi_ubit32_t
scale(udi_ubit32_t a, udi_ubit32_t b, udi_ubit32_t c, udi_boolean_t up)
{
	wide_t w = multiply(a, b);
	udi_ubit32_t rest = 0, top;
	udi_ubit8_t i;

	for (i = 0; i < 64; i++) {
		top = rest >> 31;
		rest = rest << 1 | w.hi >> 31;
		w.hi = w.hi << 1 | w.lo >> 31;
		w.lo <<= 1;
		if (top || rest >= c) {
			rest -= c;
			w.lo |= 1;
		}
	}
	if (up && rest != 0 && ++w.lo == 0)
		w.hi++;
	return w.hi != 0 ? 0xFFFFFFFFUL : w.lo;
}

/* The snapshot's word for a channel: they are in the order of the clocks. */
static udi_ubit32_t
channel_word(const rdata_t *rd, udi_ubit32_t clock)
{
	udi_ubit32_t i, n = S_CHANNEL;

	for (i = 0; i < clock; i++)
		n += clocks[i].kind == K_CHANNEL;
	return rd->snap[n];
}

static udi_boolean_t
locked(const rdata_t *rd, udi_ubit32_t pll)
{
	return (rd->snap[S_LOCK] >> plls[pll].lock & 1) != 0;
}

/* The oscillator * (n + fraction) / p */
static udi_ubit32_t
pll_rate(const rdata_t *rd, udi_ubit32_t pll)
{
	const udi_ubit32_t *s = rd->snap + pll * P_WORDS;
	udi_ubit32_t n, p = PLL_PDIV(s[P_CTRL]);

	if (!locked(rd, pll) || p == 0)
		return 0;
	n = (s[P_CTRL] & PLL_NDIV) << 20 | (s[P_FRAC] & PLL_FRACTION);
	if (s[P_ANA1] & plls[pll].prediv)
		n <<= 1;
	return scale(rd->osc, n, p << 20, FALSE);
}

static udi_boolean_t
channel_on(const rdata_t *rd, udi_ubit32_t clock)
{
	const clock_t *c = &clocks[clock];

	return locked(rd, c->a) && !(channel_word(rd, clock) & CHANNEL_OFF) &&
		!(rd->snap[c->a * P_WORDS + P_CM] & c->b);
}

static udi_ubit32_t
channel_rate(const rdata_t *rd, udi_ubit32_t clock)
{
	const clock_t *c = &clocks[clock];
	udi_ubit32_t div = channel_word(rd, clock) & CHANNEL_DIV;

	if (!channel_on(rd, clock))
		return 0;
	if (div == 0)
		div = CHANNEL_DIV + 1;
	return pll_rate(rd, c->a) / (c->flags & F_TENTH ? div * 10 : div);
}

/* The rate of a source of a generator. 0: off, or not known */
static udi_ubit32_t
source_rate(const rdata_t *rd, const clock_t *c, udi_ubit32_t source)
{
	const udi_ubit8_t *list = c->kind == K_CORE ? core_sources : per_sources;

	if (source == SOURCE_OSC)
		return rd->osc;
	if (c->kind == K_OSC || source < SOURCE_PLL || source >= SOURCE_PLL + SOURCES ||
	    list[source - SOURCE_PLL] == NO_SOURCE)
		return 0;
	return channel_rate(rd, list[source - SOURCE_PLL]);
}

/* The bits of the divider that a generator has */
static udi_ubit32_t
divider_mask(const clock_t *c)
{
	return ((1UL << (c->a + c->b)) - 1) << (12 - c->b);
}

static udi_ubit32_t
generator_rate(const rdata_t *rd, const clock_t *c, udi_ubit32_t ctl, udi_ubit32_t div)
{
	div &= divider_mask(c);
	return div == 0 ? 0 : scale(source_rate(rd, c, ctl & CTL_SOURCE), DIV_ONE, div,
				    FALSE);
}

static udi_ubit32_t
clock_rate(const rdata_t *rd, udi_ubit32_t clock)
{
	const clock_t *c = &clocks[clock];

	switch (c->kind) {
	case K_PLL:
		return pll_rate(rd, c->a);
	case K_CHANNEL:
		return channel_rate(rd, clock);
	case K_IMAGE:
		return generator_rate(rd, &clocks[C_VPU], rd->snap[S_VPU_CTL],
				      rd->snap[S_VPU_DIV]);
	default:
		return generator_rate(rd, c, rd->snap[S_CTL], rd->snap[S_DIV]);
	}
}

static udi_boolean_t
clock_on(const rdata_t *rd, udi_ubit32_t clock)
{
	const clock_t *c = &clocks[clock];

	switch (c->kind) {
	case K_PLL:
	case K_CHANNEL:
		return clock_rate(rd, clock) != 0;
	case K_IMAGE:
		return (rd->snap[S_IMAGE] & CTL_GATE) != 0;
	default:
		/* VPU clocks the registers that say so. */
		return clock == C_VPU || (rd->snap[S_CTL] & (CTL_ENABLE | CTL_BUSY)) != 0;
	}
}

/* Find the highest rate up to want. 0: there is none. A whole divider may
 * exceed it by less than 1 Hz: a fraction makes the clock's cycles uneven. */
static udi_ubit32_t
choose(rdata_t *rd, const clock_t *c, udi_ubit32_t want)
{
	static const udi_ubit8_t sources[] = { SOURCE_OSC, SOURCE_PLLD };
	udi_ubit32_t mask = divider_mask(c), step = 1UL << (12 - c->b);
	udi_ubit32_t i, from, div, whole, rate, best = 0;

	for (i = 0; i < NELEM(sources) && want != 0; i++) {
		from = source_rate(rd, c, sources[i]);
		if (from == 0)
			continue;
		div = scale(from, DIV_ONE, want, TRUE);
		if (div < DIV_ONE)
			div = DIV_ONE;
		if (div > DIV_MASK)
			continue;
		whole = div & ~(DIV_ONE - 1);
		if (scale(from, DIV_ONE, whole, FALSE) <= want)
			div = whole;
		div = (div + step - 1) & ~(step - 1);
		if ((c->flags & F_MASH) && (div & (DIV_ONE - 1)) != 0 && div < 2 * DIV_ONE)
			div = 2 * DIV_ONE;
		if (div > mask)
			continue;
		rate = scale(from, DIV_ONE, div, FALSE);
		if (rate > best) {
			best = rate;
			rd->new_div = div;
			rd->new_ctl = sources[i] |
				((div & (DIV_ONE - 1)) != 0 ? CTL_FRACTION : 0);
		}
	}
	return best;
}

/* ---- the engine ------------------------------------------------------------------ */

static void io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		    udi_ubit16_t result);

static void
io(rdata_t *rd, int state, udi_index_t label)
{
	rd->state = state;
	udi_pio_trans(io_done, rd->gcb, rd->regs, label, NULL, rd->mem);
}

static udi_ubit32_t
current(const rdata_t *rd)
{
	return rd->slot[rd->work.slot].clock[rd->entry];
}

/* Read the registers of the PLLs and of the current entry. */
static void
look(rdata_t *rd, int state)
{
	const clock_t *c = &clocks[current(rd)];
	udi_ubit32_t reg = c->kind >= K_OSC ? c->reg : clocks[C_VPU].reg;

	rd->mem[M_LIST + S_CTL] = reg;
	rd->mem[M_LIST + S_DIV] = reg + 4;
	rd->mem[M_REG] = reg;
	io(rd, state, L_SNAP);
}

/* Write the control register: the fields as they are, with other enable bits. */
static void
control(rdata_t *rd, int state, udi_ubit32_t ctl)
{
	rd->mem[M_CTL] = PASSWORD | (ctl & ~CTL_READ_ONLY);
	io(rd, state, L_CONTROL);
}

static void
stop(rdata_t *rd)
{
	rd->old_ctl = rd->snap[S_CTL];
	rd->tries = 0;
	control(rd, E_STOP, rd->old_ctl & ~CTL_ENABLE);
}

/* The next hold to drop: its entry. FALSE: none is left. */
static udi_boolean_t
held(rdata_t *rd)
{
	slot_t *s = &rd->slot[rd->work.slot];

	for (rd->entry = 0; rd->entry < s->count; rd->entry++)
		if (s->held >> rd->entry & 1)
			return TRUE;
	rd->entry = 0;
	return FALSE;
}

/* Drop the hold of the current entry. TRUE: it was the last on this clock. */
static udi_boolean_t
drop(rdata_t *rd)
{
	rd->slot[rd->work.slot].held &= (udi_ubit8_t)~(1U << rd->entry);
	return --rd->holds[current(rd)] == 0;
}

static udi_status_t
attach(rdata_t *rd, const udi_x_clk_attach_cb_t *cb)
{
	slot_t *s = &rd->slot[rd->work.slot];
	udi_ubit8_t i, k;

	if (s->attached)
		return UDI_STAT_INVALID_STATE;
	if (cb->count > UDI_X_RES_MAX_SPEC)
		return UDI_STAT_NOT_UNDERSTOOD;
	for (i = 0; i < cb->count; i++) {
		if (cb->spec[i].ncells != 1 || cb->spec[i].index == 0xFF ||
		    cb->spec[i].cell[0] >= NELEM(clocks))
			return UDI_STAT_NOT_UNDERSTOOD;
		for (k = 0; k < i; k++)
			if (cb->spec[k].index == cb->spec[i].index)
				return UDI_STAT_NOT_UNDERSTOOD;
	}
	for (i = 0; i < cb->count; i++) {
		s->index[i] = cb->spec[i].index;
		s->clock[i] = (udi_ubit8_t)cb->spec[i].cell[0];
	}
	s->count = cb->count;
	s->held = 0;
	s->attached = TRUE;
	return UDI_OK;
}

/* Answer the current work and take the next. */
static void
answer(rdata_t *rd, udi_status_t st)
{
	work_t w = rd->work;
	slot_t *s = &rd->slot[w.slot];
	udi_x_clk_attach_cb_t *a;
	udi_x_clk_req_cb_t *r;

	rd->state = E_IDLE;
	switch (w.kind) {
	case Q_ATTACH:
		a = UDI_MCB(w.cb, udi_x_clk_attach_cb_t);
		a->max_req = MAX_REQ;
		a->n_ind = 0;
		a->instance_flags = 0;
		udi_x_clk_attach_ack(a, st);
		break;
	case Q_REQUEST:
		r = UDI_MCB(w.cb, udi_x_clk_req_cb_t);
		s->requests--;
		if (st == UDI_OK) {
			r->state = clock_on(rd, current(rd));
			r->rate = rd->have_rate ? rd->rate : clock_rate(rd, current(rd));
		}
		udi_x_clk_ack(r, st);
		break;
	case Q_DETACH:
		s->attached = FALSE;
		s->count = 0;
		udi_x_clk_detach_ack(UDI_MCB(w.cb, udi_x_clk_attach_cb_t));
		break;
	case Q_CLOSED:
		s->attached = FALSE;
		s->count = 0;
		udi_channel_event_complete(UDI_MCB(w.cb, udi_channel_event_cb_t), UDI_OK);
		break;
	default:
		s->attached = FALSE;
		s->count = 0;
		udi_enumerate_ack(UDI_MCB(w.cb, udi_enumerate_cb_t),
				  UDI_ENUMERATE_RELEASED, 0);
		break;
	}
	next(rd);
}

/* Drop all holds of the slot, one after the other. */
static void
release(rdata_t *rd)
{
	while (held(rd))
		if (drop(rd)) {
			look(rd, E_LOOK);
			return;
		}
	answer(rd, UDI_OK);
}

/* The registers are read: what does the request want? */
static void
decide(rdata_t *rd)
{
	const udi_x_clk_req_cb_t *cb = UDI_MCB(rd->work.cb, udi_x_clk_req_cb_t);
	slot_t *s = &rd->slot[rd->work.slot];
	udi_ubit32_t clock = current(rd);
	const clock_t *c = &clocks[clock];
	udi_boolean_t mine = s->held >> rd->entry & 1;
	udi_boolean_t ours = c->kind >= K_OSC && !(c->flags & F_FIXED);
	udi_ubit32_t ctl = rd->snap[S_CTL];

	switch (cb->op) {
	case UDI_X_CLK_OP_GET_RATE:
		answer(rd, UDI_OK);
		return;
	case UDI_X_CLK_OP_ENABLE:
		if (!ours) {
			/* The firmware's clocks run, or there is no help. */
			answer(rd, clock_on(rd, clock) ? UDI_OK : UDI_STAT_NOT_SUPPORTED);
			return;
		}
		if (!mine) {
			s->held |= (udi_ubit8_t)(1U << rd->entry);
			rd->holds[clock]++;
		}
		if (ctl & CTL_ENABLE)
			answer(rd, UDI_OK);
		else
			control(rd, E_CHANGE, ctl | CTL_ENABLE | CTL_GATE);
		return;
	case UDI_X_CLK_OP_DISABLE:
		if (mine && drop(rd))
			stop(rd);
		else
			answer(rd, UDI_OK);
		return;
	default:				/* SET_RATE, ROUND_RATE */
		break;
	}
	if (!ours) {
		answer(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (cb->op == UDI_X_CLK_OP_SET_RATE && rd->holds[clock] > (mine ? 1 : 0)) {
		answer(rd, UDI_STAT_INVALID_STATE);
		return;
	}
	rd->rate = choose(rd, c, cb->rate);
	if (rd->rate == 0) {
		answer(rd, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	if (cb->op == UDI_X_CLK_OP_ROUND_RATE) {
		rd->have_rate = TRUE;
		answer(rd, UDI_OK);
		return;
	}
	rd->change = TRUE;
	stop(rd);
}

static void
timer(udi_cb_t *gcb)
{
	io(gcb->context, E_STOPPED, L_STOPPED);
}

static void bind_done(rdata_t *rd, const char *problem, udi_status_t st);

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t lock = rd->snap[S_LOCK], ctl;
	udi_time_t t;

	(void)buf;
	switch (rd->state) {
	case E_PROBE:
		/* The top byte reads as 0, and without a PLL nothing would run. */
		rd->state = E_IDLE;
		if (st != UDI_OK || lock >> 24 != 0 || (lock & LOCK_ALL) == 0)
			bind_done(rd, "no clock manager", UDI_STAT_CANNOT_BIND);
		else
			bind_done(rd, NULL, UDI_OK);
		return;
	case E_LOOK:
		if (st != UDI_OK || lock >> 24 != 0) {
			/* Gone. Holds that are dropped then have no effect. */
			rd->status = UDI_STAT_HW_PROBLEM;
			if (rd->work.kind == Q_REQUEST)
				answer(rd, UDI_STAT_HW_PROBLEM);
			else
				release(rd);
		} else if (rd->work.kind == Q_REQUEST)
			decide(rd);
		else
			stop(rd);
		return;
	case E_STOP:
		io(rd, E_STOPPED, L_STOPPED);
		return;
	case E_STOPPED:
		if (result != 0 && ++rd->tries < STOP_TRIES) {
			rd->state = E_PAUSE;
			t.seconds = 0;
			t.nanoseconds = 1000000;
			udi_timer_start(timer, rd->gcb, t);
			return;
		}
		if (result != 0) {
			udi_debug_printf("bcm2835_cprman: clock %u does not stop\n",
					 (unsigned)current(rd));
			rd->status = UDI_STAT_HW_PROBLEM;
			if (rd->change) {	/* leave it as it was */
				rd->change = FALSE;
				control(rd, E_CHANGE, rd->old_ctl);
				return;
			}
		}
		if (rd->change) {
			ctl = (rd->old_ctl & ~(CTL_SOURCE | CTL_FRACTIONS | CTL_ENABLE |
					       CTL_READ_ONLY)) | rd->new_ctl;
			rd->mem[M_CTL] = PASSWORD | ctl;
			rd->mem[M_DIV] = PASSWORD | rd->new_div;
			rd->mem[M_THEN] = PASSWORD | ctl | (rd->old_ctl & CTL_ENABLE);
			io(rd, E_CHANGE, L_CHANGE);
			return;
		}
		if (rd->work.kind != Q_REQUEST) {
			release(rd);
			return;
		}
		/* FALLTHROUGH */
	case E_CHANGE:
		look(rd, E_RESULT);
		return;
	default:				/* E_RESULT */
		if (st != UDI_OK || lock >> 24 != 0)
			rd->status = UDI_STAT_HW_PROBLEM;
		answer(rd, rd->status);
		return;
	}
}

/* The entry of the slot that a consumer's index means. FALSE: there is none. */
static udi_boolean_t
find(rdata_t *rd, udi_ubit8_t index)
{
	const slot_t *s = &rd->slot[rd->work.slot];

	for (rd->entry = 0; s->attached && rd->entry < s->count; rd->entry++)
		if (s->index[rd->entry] == index)
			return TRUE;
	rd->entry = 0;
	return FALSE;
}

/* What can be said about a request without the registers */
static udi_status_t
examine(rdata_t *rd, const udi_x_clk_req_cb_t *cb)
{
	if (cb->op < UDI_X_CLK_OP_ENABLE || cb->op > UDI_X_CLK_OP_SET_PHASE ||
	    cb->flags != 0)
		return UDI_STAT_NOT_SUPPORTED;
	if (!find(rd, cb->index))
		return UDI_STAT_NOT_UNDERSTOOD;
	if (cb->op == UDI_X_CLK_OP_GET_PHASE || cb->op == UDI_X_CLK_OP_SET_PHASE ||
	    clocks[current(rd)].kind == K_NONE)
		return UDI_STAT_NOT_SUPPORTED;
	return UDI_OK;
}

static void leave_bus(rdata_t *rd);

/* Start the next work if none is being done. */
static void
next(rdata_t *rd)
{
	udi_status_t st;

	if (rd->state != E_IDLE)
		return;
	if (rd->q_n == 0) {
		if (rd->unbind != NULL)
			leave_bus(rd);
		return;
	}
	rd->work = rd->q[rd->q_head];
	rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % QUEUE);
	rd->q_n--;
	rd->status = UDI_OK;
	rd->entry = 0;
	rd->have_rate = rd->change = FALSE;
	rd->state = E_LOOK;			/* answer() may call back */
	switch (rd->work.kind) {
	case Q_ATTACH:
		answer(rd, attach(rd, UDI_MCB(rd->work.cb, udi_x_clk_attach_cb_t)));
		return;
	case Q_REQUEST:
		st = examine(rd, UDI_MCB(rd->work.cb, udi_x_clk_req_cb_t));
		if (st != UDI_OK)
			answer(rd, st);
		else
			look(rd, E_LOOK);
		return;
	default:
		release(rd);
		return;
	}
}

/* There is room for all requests that are allowed, and for one attach or
 * detach, one closed channel and one release of each slot. */
static void
enqueue(rdata_t *rd, udi_cb_t *cb, udi_ubit8_t kind, udi_ubit32_t slot)
{
	work_t *w = &rd->q[(rd->q_head + rd->q_n) % QUEUE];

	udi_assert(rd->q_n < QUEUE);
	w->cb = cb;
	w->kind = kind;
	w->slot = (udi_ubit8_t)slot;
	rd->q_n++;
	next(rd);
}

/* ---- udi_x_clk provider -------------------------------------------------------------- */

static void
clk_channel_event_ind(udi_channel_event_cb_t *cb)
{
	chan_t *chan = UDI_GCB(cb)->context;

	if (cb->event == UDI_CHANNEL_CLOSED)
		enqueue(chan->rdata, UDI_GCB(cb), Q_CLOSED, chan->child_ID);
	else
		udi_channel_event_complete(cb, UDI_OK);
}

static void
clk_attach_req(udi_x_clk_attach_cb_t *cb)
{
	chan_t *chan = UDI_GCB(cb)->context;

	if (cb->meta_version != UDI_X_CLK_VERSION) {
		cb->meta_version = UDI_X_CLK_VERSION;
		cb->max_req = cb->n_ind = 0;
		cb->instance_flags = 0;
		udi_x_clk_attach_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	enqueue(chan->rdata, UDI_GCB(cb), Q_ATTACH, chan->child_ID);
}

static void
clk_detach_req(udi_x_clk_attach_cb_t *cb)
{
	chan_t *chan = UDI_GCB(cb)->context;

	enqueue(chan->rdata, UDI_GCB(cb), Q_DETACH, chan->child_ID);
}

static void
clk_req(udi_x_clk_req_cb_t *cb)
{
	chan_t *chan = UDI_GCB(cb)->context;
	rdata_t *rd = chan->rdata;

	if (rd->slot[chan->child_ID].requests == MAX_REQ) {
		udi_x_clk_ack(cb, UDI_STAT_BUSY);
		return;
	}
	rd->slot[chan->child_ID].requests++;
	enqueue(rd, UDI_GCB(cb), Q_REQUEST, chan->child_ID);
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

static void
bind_done(rdata_t *rd, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	if (st != UDI_OK)
		udi_debug_printf("bcm2835_cprman: bind failed: %s\n", problem);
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
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_done(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->regs = h;
	io(rd, E_PROBE, L_SNAP);
}

/* The registers to read at each look. look() puts in those of the generator. */
static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t *list, i;

	rd->mem = mem;
	rd->snap = rd->mem + M_SNAP;
	list = rd->mem + M_LIST;
	for (i = 0; i < N_PLLS; i++) {
		*list++ = plls[i].cm;
		*list++ = plls[i].ctrl;
		*list++ = plls[i].ana1;
		*list++ = plls[i].frac;
	}
	*list++ = R_LOCK;
	for (i = 0; i < NELEM(clocks); i++)
		if (clocks[i].kind == K_CHANNEL)
			*list++ = clocks[i].reg;
	udi_assert(list == rd->mem + M_LIST + S_CTL);
	list[0] = list[3] = clocks[C_VPU].reg;
	list[1] = list[4] = clocks[C_VPU].reg + 4UL;
	for (i = 0; clocks[i].kind != K_IMAGE; i++)
		;
	list[2] = clocks[i].reg;
	udi_pio_map(regs_mapped, gcb, 0, 0, REG_SIZE, reg_list, NELEM(reg_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->gcb = new_cb;
	udi_mem_alloc(got_mem, gcb, M_WORDS * 4, UDI_MEM_MOVABLE);
}

static void
got_clock(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	rd->osc = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(rd->attr) : OSC_DEFAULT;
	if (rd->osc < OSC_MIN || rd->osc > OSC_MAX)
		bind_done(rd, "no such oscillator", UDI_STAT_CANNOT_BIND);
	else
		udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
got_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	if (type == UDI_ATTR_UBIT32 && UDI_ATTR32_GET(rd->attr) < REG_SIZE)
		bind_done(rd, "too few registers", UDI_STAT_CANNOT_BIND);
	else
		udi_instance_attr_get(got_clock, gcb, UDI_X_PLAT_A_CLOCK_FREQUENCY, 0,
				      rd->attr, sizeof rd->attr);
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

/* The driver has no interrupt. */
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

/* ---- unbind ---------------------------------------------------------------------------- */

static void
leave_bus(rdata_t *rd)
{
	rd->running = FALSE;
	udi_bus_unbind_req(rd->bus_cb);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	udi_pio_unmap(rd->regs);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->gcb != NULL)
		udi_cb_free(rd->gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_cb = NULL;
	rd->unbind = NULL;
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
string(udi_instance_attr_list_t *a, const char *name, const char *value)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, value);
	a->attr_length = (udi_ubit8_t)(udi_strlen(value) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

/* A child for each slot, as the service binding of udi_x_clk wants it */
static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	char locator[2];

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_next = 0;
		break;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		/* The consumer is gone. Drop what it held. */
		if (cb->child_ID < SLOTS && rd->running)
			enqueue(rd, UDI_GCB(cb), Q_RELEASE, cb->child_ID);
		else
			udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the children never change */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	if (!rd->running || rd->enum_next == SLOTS) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	locator[0] = (char)('0' + rd->enum_next);
	locator[1] = '\0';
	string(&a[0], "identifier", "x_clk_slot");
	string(&a[1], "address_locator", locator);
	udi_strcpy(a[2].attr_name, "x_res_slot");
	UDI_ATTR32_SET(a[2].attr_value, rd->enum_next);
	a[2].attr_length = 4;
	a[2].attr_type = UDI_ATTR_UBIT32;
	cb->attr_valid_length = 3;
	cb->child_ID = rd->enum_next++;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_CLK);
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
	rd->unbind = cb;
	next(rd);				/* once the queue is empty */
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
static udi_x_clk_provider_ops_t clk_ops = {
	clk_channel_event_ind, clk_attach_req, clk_detach_req, clk_req
};
static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 3, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_CLK, META_CLK, UDI_X_CLK_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&clk_ops, op_flags },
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
