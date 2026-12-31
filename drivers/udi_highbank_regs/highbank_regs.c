/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * UDI driver for the system registers of the Calxeda ECX-1000 ("Highbank") and
 * ECX-2000 ("Midway"): a udi_x_clk provider for the clocks in
 * highbank_clocks.h, with four consumer slots, and a udi_gio provider
 * (syscon_power_gio.h) for power-off and reset. See PROVENANCE.md.
 *
 * Clocks
 *   Calls run one at a time, the others wait in a queue. Each reads all clock
 *   registers, decides, writes one register up to six times, reads again
 *   and answers with what it has read. Who holds which clock is only kept in the
 *   slots. Nothing is written unless a consumer asks for it.
 *
 * Power
 *   A request writes one word to the power register. Then the CPUs have to go
 *   to sleep, which is up to the host. If the machine still runs after a second
 *   the driver takes the word back.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_CLK_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_clk.h>
#include "../udi_syscon_power/syscon_power_gio.h"
#include "highbank_clocks.h"

/* ---- indices, as in udiprops.txt ----------------------------------------- */

#define META_BUS	1
#define META_CLK	2
#define META_GIO	3

#define OPS_BUS		1
#define OPS_CLK		2
#define OPS_GIO		3

#define CB_BUS_BIND	1
#define CB_GIO_XFER	2
#define CB_PLAIN	3

/* ---- registers ----------------------------------------------------------- */

#define R_A9PLL		0x100
#define R_A9DIV		0x104
#define  A9DIV_PERIPH_8		0x1UL		/* by 8, else by 4 */
#define  A9DIV_BUS(v)		(((v) >> 1 & 3) + 2)
#define R_DDRPLL	0x108
#define R_EMMCPLL	0x10c
#define R_EMMCDIV	0x114
#define  EMMCDIV		0x1fUL		/* by twice (this + 1) */
#define R_POWER		0xf00
#define  POWER_HARD_RESET	2UL
#define  POWER_OFF		3UL
#define  POWER_NOTHING		0xffffffffUL
#define REGS_SIZE	0x1000

/* A PLL makes reference * (F + 1) and divides it by 2 to the power Q. */
#define PLL_LOCKED	0x30000000UL	/* both bits, read only */
#define PLL_F_SHIFT	20
#define PLL_F		0x0ff00000UL
#define PLL_Q_SHIFT	16
#define PLL_Q		0x00070000UL
#define PLL_RESET	0x00000004UL
#define PLL_BYPASS	0x00000002UL	/* the output is the reference */
#define PLL_ENABLE	0x00000001UL	/* the output is on */
#define PLL_MIN		2133000000UL	/* Hz, before the division */
#define PLL_MAX_OUT	2133000000UL	/* after it */
#define PLL_MAX_Q	6

#define REFERENCE	33333000UL	/* unless the platform knows better */
#define LOCK_MS		10

#define NREGS		5
enum { S_A9PLL, S_A9DIV, S_DDRPLL, S_EMMCPLL, S_EMMCDIV };	/* in rd->reg */

/* ---- transaction lists --------------------------------------------------- */

#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define L_READ	0	/* the clock registers -> scratch, five words */
#define L_WRITE	1	/* scratch: offset, value */

#define SCRATCH_AT(n)	{ UDI_PIO_LOAD_IMM + R2, UDI_PIO_2BYTE, 4 * (n) }
#define KEEP(n, reg) \
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B4, (reg) }, SCRATCH_AT(n), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R2, B4, R0 }
#define FETCH(r, n) \
	SCRATCH_AT(n), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R2, B4, (r) }
#define END	{ UDI_PIO_END_IMM, UDI_PIO_2BYTE, 0 }

static udi_pio_trans_t reg_list[] = {
	KEEP(S_A9PLL, R_A9PLL), KEEP(S_A9DIV, R_A9DIV), KEEP(S_DDRPLL, R_DDRPLL),
	KEEP(S_EMMCPLL, R_EMMCPLL), KEEP(S_EMMCDIV, R_EMMCDIV), END,
	{ UDI_PIO_LABEL, 0, L_WRITE },
	FETCH(R0, 0), FETCH(R1, 1), { UDI_PIO_OUT_IND + R1, B4, R0 }, END
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- the region ---------------------------------------------------------- */

#define NSLOTS		4	/* clock consumers, children 0 to 3 */
#define CHILD_POWER	NSLOTS
#define MAX_REQ		4	/* of one consumer at a time */
#define MAX_CALLS	4	/* attach and detach */
/* also a closed channel and a release */
#define NJOBS		(NSLOTS * (MAX_REQ + MAX_CALLS + 2))

typedef enum { ATTACH, DETACH, REQUEST, CLOSED, RELEASED } job_kind_t;

typedef struct {
	udi_cb_t	*cb;
	job_kind_t	kind;
	udi_index_t	slot;
} job_t;

typedef struct {
	udi_boolean_t	attached;
	udi_ubit8_t	count, requests, calls;
	struct {
		udi_ubit8_t	index;		/* the consumer's */
		udi_ubit8_t	clock;		/* HB_CLK_* */
		udi_boolean_t	held;
	} grant[UDI_X_RES_MAX_SPEC];
} slot_t;

typedef struct {
	udi_init_context_t init;	/* the environment fills it in */
	udi_channel_event_cb_t *bound_cb;	/* while binding */
	udi_bus_bind_cb_t *bus_cb;	/* NULL: not bound */
	udi_mgmt_cb_t	*unbind;
	udi_pio_handle_t regs;
	udi_cb_t	*gcb;		/* for the clocks */
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	udi_boolean_t	running;	/* bound, and not being unbound */
	udi_index_t	child;		/* the next to enumerate */
	udi_ubit32_t	reference;

	/* the clocks: the first of the jobs is being worked on */
	job_t		job[NJOBS];
	udi_index_t	njobs;
	udi_boolean_t	busy;
	slot_t		slot[NSLOTS];
	udi_ubit32_t	reg[NREGS];	/* as last read */
	udi_status_t	status;		/* the answer, with these */
	udi_index_t	entry;		/* of the slot's grants */
	udi_ubit32_t	rounded;	/* what ROUND_RATE has found */
	udi_ubit32_t	target;		/* the register to write */
	udi_ubit32_t	word[6];	/* one after the other */
	udi_index_t	nwords, next;
	udi_index_t	lock_before;	/* this word the PLL must have locked */
	udi_index_t	lock_ms;

	/* the power register */
	udi_boolean_t	power_bound;
	udi_gio_xfer_cb_t *xfer;	/* the request */
	udi_boolean_t	waiting;	/* its timer runs */
	udi_status_t	xfer_status;
	udi_gio_bind_cb_t *power_unbind;	/* waits for its end */
} rdata_t;

typedef struct {
	udi_child_chan_context_t c;
} chan_t;

#define RDATA(gcb)	((rdata_t *)((chan_t *)(gcb)->context)->c.rdata)
#define SLOT(gcb)	((udi_index_t)((chan_t *)(gcb)->context)->c.child_ID)

/* ---- rates --------------------------------------------------------------- */

static udi_ubit32_t
pll_rate(rdata_t *rd, udi_ubit32_t v)
{
	udi_ubit32_t f = ((v & PLL_F) >> PLL_F_SHIFT) + 1;
	udi_ubit32_t q = (v & PLL_Q) >> PLL_Q_SHIFT, ref = rd->reference;

	if (v & PLL_BYPASS)
		return ref;
	if (ref >> q > 0xffffffffUL / f - f)
		return 0;		/* more than 32 bits */
	return (ref >> q) * f + ((ref & ((1UL << q) - 1)) * f >> q);
}

static udi_ubit32_t
rate_of(rdata_t *rd, udi_ubit8_t clock)
{
	udi_ubit32_t div = rd->reg[S_A9DIV];

	switch (clock) {
	case HB_CLK_DDRPLL:
		return pll_rate(rd, rd->reg[S_DDRPLL]);
	case HB_CLK_A9PLL:
		return pll_rate(rd, rd->reg[S_A9PLL]);
	case HB_CLK_A9PERIPH:
		return pll_rate(rd, rd->reg[S_A9PLL]) / (div & A9DIV_PERIPH_8 ? 8 : 4);
	case HB_CLK_A9BUS:
		return pll_rate(rd, rd->reg[S_A9PLL]) / A9DIV_BUS(div);
	case HB_CLK_EMMCPLL:
		return pll_rate(rd, rd->reg[S_EMMCPLL]);
	default:
		return pll_rate(rd, rd->reg[S_EMMCPLL]) /
			(2 * ((rd->reg[S_EMMCDIV] & EMMCDIV) + 1));
	}
}

/* The F and Q bits for the highest rate up to the wanted one, or 0. Rates are
 * reported without their fraction and compared so, here and below: who asks
 * for a rate that was reported gets it. */
static udi_ubit32_t
pll_bits(rdata_t *rd, udi_ubit32_t rate)
{
	udi_ubit32_t ref = rd->reference, f, rest, q;

	if (rate > PLL_MAX_OUT)
		rate = PLL_MAX_OUT;
	f = rate / ref;
	rest = rate % ref;
	for (q = 1; q <= PLL_MAX_Q; q++) {
		/* f and rest of (rate + 1) * 2 to the power q, minus 1 */
		rest = 2 * rest + 1;
		f = 2 * f + rest / ref;
		rest %= ref;
		if (f > 256)
			return 0;
		if (f > (PLL_MIN - 1) / ref)
			return (f - 1) << PLL_F_SHIFT | q << PLL_Q_SHIFT;
	}
	return 0;
}

/* The divider field for the SD/MMC clock, or more than EMMCDIV. */
static udi_ubit32_t
emmc_divider(udi_ubit32_t source, udi_ubit32_t rate)
{
	if (source == 0 || rate == 0)
		return EMMCDIV + 1;
	if (rate >= source / 2)
		return 0;
	return source / (2 * (rate + 1));
}

/* ---- what a call does ---------------------------------------------------- */

static udi_boolean_t
from_emmcpll(udi_ubit8_t clock)
{
	return clock == HB_CLK_EMMCPLL || clock == HB_CLK_EMMC;
}

/* Whether a slot other than this one (NSLOTS: any) holds the clock, or one
 * that is made from it. */
static udi_boolean_t
is_held(rdata_t *rd, udi_ubit8_t clock, udi_index_t except)
{
	udi_index_t i, k;

	for (i = 0; i < NSLOTS; i++)
		for (k = 0; k < rd->slot[i].count; k++)
			if (i != except && rd->slot[i].grant[k].held &&
			    (rd->slot[i].grant[k].clock == clock ||
			     (clock == HB_CLK_EMMCPLL &&
			      rd->slot[i].grant[k].clock == HB_CLK_EMMC)))
				return TRUE;
	return FALSE;
}

static void
add_word(rdata_t *rd, udi_ubit32_t v)
{
	rd->word[rd->nwords++] = v;
}

/* The next word waits for the lock. */
static void
add_lock(rdata_t *rd)
{
	rd->lock_before = rd->nwords;
}

static void
plan_pll_on(rdata_t *rd)
{
	udi_ubit32_t v = rd->reg[S_EMMCPLL] & ~PLL_LOCKED;

	rd->target = R_EMMCPLL;
	if ((v & (PLL_RESET | PLL_ENABLE)) == PLL_ENABLE)
		return;
	if (v & PLL_RESET) {
		v &= ~PLL_RESET;
		add_word(rd, v);
	}
	add_lock(rd);		/* also without a reset: the last try may have failed */
	add_word(rd, v | PLL_ENABLE);
}

/* After a hold was dropped. */
static void
plan_pll_off(rdata_t *rd)
{
	udi_ubit32_t v = rd->reg[S_EMMCPLL] & ~(PLL_LOCKED | PLL_ENABLE);

	if (is_held(rd, HB_CLK_EMMCPLL, NSLOTS))
		return;
	rd->target = R_EMMCPLL;
	add_word(rd, v);
	add_word(rd, v | PLL_RESET);
}

static void
plan_pll_rate(rdata_t *rd, udi_ubit32_t bits)
{
	udi_ubit32_t old = rd->reg[S_EMMCPLL] & ~PLL_LOCKED;
	udi_ubit32_t v = (old & ~(PLL_F | PLL_Q | PLL_BYPASS)) | bits;

	rd->target = R_EMMCPLL;
	if (v == old)
		return;
	if (old & PLL_RESET) {		/* off: plan_pll_on() does the rest */
		add_word(rd, v);
		return;
	}
	/* The output is the reference until all is over. A PLL that has not
	 * locked, perhaps at the last try, starts again. */
	add_word(rd, old | PLL_BYPASS);
	if ((v & PLL_F) != (old & PLL_F) ||
	    (rd->reg[S_EMMCPLL] & PLL_LOCKED) != PLL_LOCKED) {
		add_word(rd, old | PLL_BYPASS | PLL_RESET);
		add_word(rd, v | PLL_BYPASS | PLL_RESET);
		add_word(rd, v | PLL_BYPASS);
		add_lock(rd);
	} else {
		add_word(rd, v | PLL_BYPASS);
	}
	add_word(rd, v);
}

static udi_status_t
plan_rate(rdata_t *rd, udi_x_clk_req_cb_t *cb, udi_index_t slot, udi_ubit8_t clock)
{
	udi_ubit32_t v, source;
	udi_boolean_t set = cb->op == UDI_X_CLK_OP_SET_RATE;

	if (!from_emmcpll(clock))
		return UDI_STAT_NOT_SUPPORTED;
	if (set && is_held(rd, clock, slot))
		return UDI_STAT_INVALID_STATE;
	if (clock == HB_CLK_EMMCPLL) {
		v = pll_bits(rd, cb->rate);
		if (v == 0)
			return UDI_STAT_RESOURCE_UNAVAIL;
		if (set)
			plan_pll_rate(rd, v);
		else
			rd->rounded = pll_rate(rd, v);
		return UDI_OK;
	}
	source = pll_rate(rd, rd->reg[S_EMMCPLL]);
	v = emmc_divider(source, cb->rate);
	if (v > EMMCDIV)
		return UDI_STAT_RESOURCE_UNAVAIL;
	if (!set) {
		rd->rounded = source / (2 * (v + 1));
	} else if (v != (rd->reg[S_EMMCDIV] & EMMCDIV)) {
		rd->target = R_EMMCDIV;
		add_word(rd, (rd->reg[S_EMMCDIV] & ~EMMCDIV) | v);
	}
	return UDI_OK;
}

static udi_status_t
plan_request(rdata_t *rd, udi_x_clk_req_cb_t *cb, udi_index_t slot)
{
	slot_t *s = &rd->slot[slot];
	udi_ubit8_t clock;

	if (cb->flags != 0)		/* reserved */
		return UDI_STAT_NOT_SUPPORTED;
	switch (cb->op) {
	case UDI_X_CLK_OP_ENABLE:
	case UDI_X_CLK_OP_DISABLE:
	case UDI_X_CLK_OP_GET_RATE:
	case UDI_X_CLK_OP_SET_RATE:
	case UDI_X_CLK_OP_ROUND_RATE:
		break;
	default:		/* also phases, which no clock here has */
		return UDI_STAT_NOT_SUPPORTED;
	}
	for (rd->entry = 0; rd->entry < s->count; rd->entry++)
		if (s->grant[rd->entry].index == cb->index)
			break;
	if (rd->entry == s->count)
		return UDI_STAT_NOT_UNDERSTOOD;
	clock = s->grant[rd->entry].clock;
	switch (cb->op) {
	case UDI_X_CLK_OP_ENABLE:	/* answer() takes the hold */
		if (from_emmcpll(clock))
			plan_pll_on(rd);
		return UDI_OK;
	case UDI_X_CLK_OP_DISABLE:
		if (s->grant[rd->entry].held) {
			s->grant[rd->entry].held = FALSE;
			if (from_emmcpll(clock))
				plan_pll_off(rd);
		}
		return UDI_OK;
	case UDI_X_CLK_OP_GET_RATE:
		return UDI_OK;
	default:
		return plan_rate(rd, cb, slot, clock);
	}
}

static udi_status_t
do_attach(slot_t *s, const udi_x_clk_attach_cb_t *cb)
{
	udi_index_t i, k;

	if (s->attached)
		return UDI_STAT_INVALID_STATE;
	if (cb->count > UDI_X_RES_MAX_SPEC)
		return UDI_STAT_NOT_UNDERSTOOD;
	for (i = 0; i < cb->count; i++) {
		if (cb->spec[i].ncells != 1 || cb->spec[i].cell[0] >= HB_NCLKS ||
		    cb->spec[i].index == 255)
			return UDI_STAT_NOT_UNDERSTOOD;
		for (k = 0; k < i; k++)
			if (cb->spec[k].index == cb->spec[i].index)
				return UDI_STAT_NOT_UNDERSTOOD;
	}
	for (i = 0; i < cb->count; i++) {
		s->grant[i].index = cb->spec[i].index;
		s->grant[i].clock = (udi_ubit8_t)cb->spec[i].cell[0];
		s->grant[i].held = FALSE;
	}
	s->count = cb->count;
	s->attached = TRUE;
	return UDI_OK;
}

static void
plan_release(rdata_t *rd, slot_t *s)
{
	udi_boolean_t held = FALSE;
	udi_index_t i;

	for (i = 0; i < s->count; i++)
		held = held || (s->grant[i].held && from_emmcpll(s->grant[i].clock));
	s->count = 0;
	s->attached = FALSE;
	if (held)
		plan_pll_off(rd);
}

static void
plan(rdata_t *rd)
{
	const job_t *j = &rd->job[0];

	rd->status = UDI_OK;
	rd->rounded = 0;
	rd->nwords = rd->next = 0;
	rd->lock_before = NELEM(rd->word);
	rd->lock_ms = 0;
	if (j->kind == REQUEST)
		rd->status = plan_request(rd, UDI_MCB(j->cb, udi_x_clk_req_cb_t), j->slot);
	else if (j->kind == ATTACH)
		rd->status = do_attach(&rd->slot[j->slot],
				       UDI_MCB(j->cb, udi_x_clk_attach_cb_t));
	else
		plan_release(rd, &rd->slot[j->slot]);
}

/* ---- the queue ----------------------------------------------------------- */

static void work(rdata_t *rd);
static void leave_bus(rdata_t *rd);

static void
answer_request(rdata_t *rd, udi_x_clk_req_cb_t *cb, slot_t *s)
{
	udi_ubit32_t pll = rd->reg[S_EMMCPLL];
	udi_ubit8_t clock;

	s->requests--;
	if (rd->status == UDI_OK) {
		clock = s->grant[rd->entry].clock;
		if (cb->op == UDI_X_CLK_OP_ENABLE)
			s->grant[rd->entry].held = TRUE;
		cb->rate = cb->op == UDI_X_CLK_OP_ROUND_RATE ? rd->rounded :
			rate_of(rd, clock);
		cb->state = !from_emmcpll(clock) ||
			(pll & (PLL_RESET | PLL_ENABLE)) == PLL_ENABLE;
	}
	udi_x_clk_ack(cb, rd->status);
}

/* The first job is done. Its answer may bring a new one. */
static void
answer(rdata_t *rd)
{
	job_t j = rd->job[0];
	udi_x_clk_attach_cb_t *a;
	udi_index_t i;

	rd->njobs--;
	for (i = 0; i < rd->njobs; i++)
		rd->job[i] = rd->job[i + 1];
	switch (j.kind) {
	case ATTACH:
		rd->slot[j.slot].calls--;
		a = UDI_MCB(j.cb, udi_x_clk_attach_cb_t);
		a->max_req = MAX_REQ;
		a->n_ind = 0;
		a->instance_flags = 0;
		udi_x_clk_attach_ack(a, rd->status);
		break;
	case DETACH:
		rd->slot[j.slot].calls--;
		udi_x_clk_detach_ack(UDI_MCB(j.cb, udi_x_clk_attach_cb_t));
		break;
	case REQUEST:
		answer_request(rd, UDI_MCB(j.cb, udi_x_clk_req_cb_t), &rd->slot[j.slot]);
		break;
	case CLOSED:
		udi_channel_event_complete(UDI_MCB(j.cb, udi_channel_event_cb_t), UDI_OK);
		break;
	default:
		udi_enumerate_ack(UDI_MCB(j.cb, udi_enumerate_cb_t),
				  UDI_ENUMERATE_RELEASED, 0);
		break;
	}
	rd->busy = FALSE;
	work(rd);
}

static void
keep_registers(rdata_t *rd, const udi_ubit32_t *s)
{
	udi_index_t i;

	for (i = 0; i < NREGS; i++)
		rd->reg[i] = s[i];
}

static void
read_last(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	(void)result;
	if (st != UDI_OK)
		rd->status = UDI_STAT_HW_PROBLEM;
	else
		keep_registers(rd, gcb->scratch);
	answer(rd);
}

static void write_next(udi_cb_t *gcb);

static void
lock_read(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	const udi_ubit32_t *s = gcb->scratch;
	udi_time_t t;

	(void)buf;
	(void)result;
	if (st == UDI_OK && (s[S_EMMCPLL] & PLL_LOCKED) == PLL_LOCKED) {
		rd->lock_before = NELEM(rd->word);
	} else if (st != UDI_OK || rd->lock_ms++ == LOCK_MS) {
		/* The words that would use the PLL are not written. */
		udi_debug_printf("highbank_regs: the PLL does not lock\n");
		rd->status = UDI_STAT_HW_PROBLEM;
		rd->nwords = rd->next;
	} else {
		t.seconds = 0;
		t.nanoseconds = 1000000UL;
		udi_timer_start(write_next, gcb, t);
		return;
	}
	write_next(gcb);
}

static void
written(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	(void)result;
	if (st != UDI_OK) {
		rd->status = UDI_STAT_HW_PROBLEM;
		rd->nwords = rd->next;
	}
	write_next(gcb);
}

static void
write_next(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t *s = gcb->scratch;

	if (rd->next == rd->nwords) {
		udi_pio_trans(read_last, gcb, rd->regs, L_READ, NULL, NULL);
	} else if (rd->next == rd->lock_before) {
		udi_pio_trans(lock_read, gcb, rd->regs, L_READ, NULL, NULL);
	} else {
		s[0] = rd->target;
		s[1] = rd->word[rd->next++];
		udi_pio_trans(written, gcb, rd->regs, L_WRITE, NULL, NULL);
	}
}

static void
read_first(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	(void)result;
	if (st == UDI_OK)
		keep_registers(rd, gcb->scratch);
	plan(rd);
	if (st != UDI_OK) {		/* do not write what is only guessed */
		rd->status = UDI_STAT_HW_PROBLEM;
		rd->nwords = 0;
	}
	if (rd->nwords == 0)
		answer(rd);
	else
		write_next(gcb);
}

static void
work(rdata_t *rd)
{
	if (rd->busy)
		return;
	if (rd->njobs != 0) {
		rd->busy = TRUE;
		udi_pio_trans(read_first, rd->gcb, rd->regs, L_READ, NULL, NULL);
	} else if (rd->unbind != NULL) {
		leave_bus(rd);
	}
}

static void
add_job(rdata_t *rd, udi_cb_t *cb, job_kind_t kind, udi_index_t slot)
{
	job_t *j = &rd->job[rd->njobs];

	/* clk_*_req() limit their kinds. There is one of each other kind. */
	udi_assert(rd->njobs < NJOBS);
	j->cb = cb;
	j->kind = kind;
	j->slot = slot;
	rd->njobs++;
	work(rd);
}

/* ---- udi_x_clk provider -------------------------------------------------- */

static void
clk_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_cb_t *gcb = UDI_GCB(cb);

	if (cb->event == UDI_CHANNEL_CLOSED)
		add_job(RDATA(gcb), gcb, CLOSED, SLOT(gcb));
	else
		udi_channel_event_complete(cb, UDI_OK);
}

static void
clk_attach_req(udi_x_clk_attach_cb_t *cb)
{
	udi_cb_t *gcb = UDI_GCB(cb);

	if (cb->meta_version != UDI_X_CLK_VERSION) {
		cb->meta_version = UDI_X_CLK_VERSION;
		cb->max_req = cb->n_ind = 0;
		cb->instance_flags = 0;
		udi_x_clk_attach_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (RDATA(gcb)->slot[SLOT(gcb)].calls == MAX_CALLS) {
		udi_x_clk_attach_ack(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	RDATA(gcb)->slot[SLOT(gcb)].calls++;
	add_job(RDATA(gcb), gcb, ATTACH, SLOT(gcb));
}

static void
clk_detach_req(udi_x_clk_attach_cb_t *cb)
{
	udi_cb_t *gcb = UDI_GCB(cb);

	/* Nobody needs that many. The last of the others decides. */
	if (RDATA(gcb)->slot[SLOT(gcb)].calls == MAX_CALLS) {
		udi_x_clk_detach_ack(cb);
		return;
	}
	RDATA(gcb)->slot[SLOT(gcb)].calls++;
	add_job(RDATA(gcb), gcb, DETACH, SLOT(gcb));
}

static void
clk_req(udi_x_clk_req_cb_t *cb)
{
	udi_cb_t *gcb = UDI_GCB(cb);
	slot_t *s = &RDATA(gcb)->slot[SLOT(gcb)];

	if (s->requests == MAX_REQ) {
		udi_x_clk_ack(cb, UDI_STAT_BUSY);
		return;
	}
	s->requests++;
	add_job(RDATA(gcb), gcb, REQUEST, SLOT(gcb));
}

/* ---- udi_gio provider: power --------------------------------------------- */

static void
power_write(udi_cb_t *gcb, udi_ubit32_t v, udi_pio_trans_call_t *done)
{
	udi_ubit32_t *s = gcb->scratch;

	s[0] = R_POWER;
	s[1] = v;
	udi_pio_trans(done, gcb, RDATA(gcb)->regs, L_WRITE, NULL, NULL);
}

static void
power_over(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->xfer;
	udi_gio_bind_cb_t *u = rd->power_unbind;

	rd->xfer = NULL;
	rd->power_unbind = NULL;
	udi_gio_xfer_nak(cb, u != NULL ? UDI_STAT_TERMINATED : rd->xfer_status);
	if (u != NULL)
		udi_gio_unbind_ack(u);
}

static void
power_withdrawn(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = RDATA(gcb);

	(void)buf;
	(void)result;
	rd->xfer_status = st == UDI_OK ? UDI_STAT_NOT_RESPONDING : UDI_STAT_HW_PROBLEM;
	power_over(rd);
}

static void
power_withdraw(udi_cb_t *gcb)
{
	RDATA(gcb)->waiting = FALSE;
	power_write(gcb, POWER_NOTHING, power_withdrawn);
}

static void
power_written(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = RDATA(gcb);
	udi_time_t t;

	(void)buf;
	(void)result;
	if (st != UDI_OK) {
		rd->xfer_status = UDI_STAT_HW_PROBLEM;
		power_over(rd);
	} else if (rd->power_unbind != NULL) {
		power_withdraw(gcb);
	} else {
		t.seconds = 1;
		t.nanoseconds = 0;
		rd->waiting = TRUE;
		udi_timer_start(power_withdraw, gcb, t);
	}
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	udi_cb_t *gcb = UDI_GCB(cb);
	rdata_t *rd = RDATA(gcb);
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_status_t st = UDI_OK;

	if (!rd->power_bound || rd->power_unbind != NULL)
		st = UDI_STAT_TERMINATED;
	else if (cb->op != POWER_GIO_OP_OFF && cb->op != POWER_GIO_OP_RESET)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (params->offset_hi != 0 || params->offset_lo != 0 ||
		 (cb->data_buf != NULL && cb->data_buf->buf_size != 0))
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (rd->xfer != NULL)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	rd->xfer = cb;
	power_write(gcb, cb->op == POWER_GIO_OP_OFF ? POWER_OFF : POWER_HARD_RESET,
		    power_written);
}

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = RDATA(UDI_GCB(cb));

	if (!rd->running || rd->power_bound) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->power_bound = TRUE;
	udi_gio_bind_ack(cb, 0, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = RDATA(UDI_GCB(cb));

	rd->power_bound = FALSE;
	if (rd->xfer == NULL) {
		udi_gio_unbind_ack(cb);
		return;
	}
	rd->power_unbind = cb;		/* power_over() answers both */
	if (rd->waiting) {
		udi_timer_cancel(UDI_GCB(rd->xfer));
		power_withdraw(UDI_GCB(rd->xfer));
	}
}

/* ---- bind ---------------------------------------------------------------- */

/* After a failure the management agent unbinds, which frees the rest. */
static void
bind_done(rdata_t *rd, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	if (st != UDI_OK)
		udi_debug_printf("highbank_regs: bind failed: %s\n", problem);
	rd->running = st == UDI_OK;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
probed(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	(void)result;
	keep_registers(rd, gcb->scratch);
	/* The CPU runs, so its PLL has been set. */
	if (st != UDI_OK || rd->reg[S_A9PLL] == 0 || rd->reg[S_A9PLL] == 0xffffffffUL) {
		bind_done(rd, "no clock registers", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_debug_printf("highbank_regs: CPU %u Hz, memory %u Hz, SD/MMC %u Hz\n",
			 (unsigned)rate_of(rd, HB_CLK_A9PLL),
			 (unsigned)rate_of(rd, HB_CLK_DDRPLL),
			 (unsigned)rate_of(rd, HB_CLK_EMMC));
	bind_done(rd, NULL, UDI_OK);
}

static void
got_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	udi_pio_trans(probed, rd->gcb, h, L_READ, NULL, NULL);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->gcb = new_cb;
	udi_pio_map(got_regs, gcb, 0, 0, REGS_SIZE, reg_list, NELEM(reg_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_reference(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	rd->reference = REFERENCE;
	if (type == UDI_ATTR_UBIT32 && length == 4)
		rd->reference = UDI_ATTR32_GET(rd->attr);
	if (rd->reference < 10000000UL || rd->reference > 100000000UL) {
		bind_done(rd, "the reference clock cannot be right", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_cb_alloc(got_gcb, gcb, CB_PLAIN, UDI_NULL_CHANNEL);
}

static void
got_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	if (type != UDI_ATTR_UBIT32 || length != 4 ||
	    UDI_ATTR32_GET(rd->attr) < REGS_SIZE) {
		bind_done(rd, "too few registers", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_instance_attr_get(got_reference, gcb, "plat_clock_frequency", 0, rd->attr,
			      sizeof (rd->attr));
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
			      sizeof (rd->attr));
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
leave_bus(rdata_t *rd)
{
	udi_bus_unbind_req(rd->bus_cb);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	udi_pio_unmap(rd->regs);	/* may be the null handle */
	if (rd->gcb != NULL)
		udi_cb_free(rd->gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->gcb = NULL;
	rd->bus_cb = NULL;
	rd->unbind = NULL;
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* The driver attaches no interrupt, so neither of these is called. */
static void
bus_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));
}

static void
bus_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- management ---------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
set_string(udi_instance_attr_list_t *a, const char *name, const char *value)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, value);
	a->attr_length = (udi_ubit8_t)(udi_strlen(value) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

#define NATTRS	3

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	char locator[2];

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->child = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (!rd->running || rd->child > CHILD_POWER) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			break;
		}
		locator[0] = (char)('0' + rd->child);
		locator[1] = 0;
		set_string(a, "address_locator", locator);
		cb->child_ID = rd->child++;
		if (cb->child_ID == CHILD_POWER) {
			set_string(a + 1, "gio_type", POWER_GIO_TYPE);
			cb->attr_valid_length = 2;
			udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
			break;
		}
		set_string(a + 1, "identifier", "x_clk_slot");
		udi_strcpy(a[2].attr_name, "x_res_slot");
		UDI_ATTR32_SET(a[2].attr_value, cb->child_ID);
		a[2].attr_length = 4;
		a[2].attr_type = UDI_ATTR_UBIT32;
		cb->attr_valid_length = NATTRS;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_CLK);
		break;
	case UDI_ENUMERATE_RELEASE:
		/* A consumer that is gone holds nothing. */
		if (cb->child_ID < NSLOTS)
			add_job(rd, UDI_GCB(cb), RELEASED, (udi_index_t)cb->child_ID);
		else
			udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		break;
	default:			/* the children never change */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		break;
	}
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent;
	if (op != UDI_DMGMT_UNBIND || rd->bus_cb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The children were unbound before. What they left is done first. */
	rd->running = FALSE;
	rd->unbind = cb;
	work(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- tables -------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, bus_intr_attach_ack,
	bus_intr_detach_ack
};
static udi_x_clk_provider_ops_t clk_ops = {
	clk_channel_event_ind, clk_attach_req, clk_detach_req, clk_req
};
static udi_gio_provider_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req,
	udi_gio_event_res_unused
};

static const udi_ubit8_t no_flags[8] = { 0 };

static udi_primary_init_t primary = {
	&mgmt_ops, no_flags, 0, NATTRS, sizeof (rdata_t), 0, 0
};

static udi_ops_init_t ops_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, no_flags },
	{ OPS_CLK, META_CLK, UDI_X_CLK_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&clk_ops, no_flags },
	{ OPS_GIO, META_GIO, UDI_GIO_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&gio_ops, no_flags },
	{ 0, 0, 0, 0, NULL, NULL }
};

/* The second entry gives the clients' requests their scratch space. */
static udi_layout_t rw_params_layout[] = {
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T, UDI_DL_END
};
static udi_cb_init_t cb_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_GIO_XFER, META_GIO, UDI_GIO_XFER_CB_NUM, 8,
	  sizeof (udi_gio_rw_params_t), rw_params_layout },
	{ 0, 0, 0, 0, 0, NULL }
};

static udi_gcb_init_t gcb_list[] = { { CB_PLAIN, 4 * NREGS }, { 0, 0 } };

udi_init_t udi_init_info = {
	&primary, NULL, ops_list, cb_list, gcb_list, NULL
};
