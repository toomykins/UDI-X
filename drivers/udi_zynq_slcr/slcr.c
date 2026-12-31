/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_zynq_slcr/slcr.c -- UDI driver for the system level control
 * registers (SLCR) of the Zynq-7000: a provider of udi_x_clk and udi_x_reset
 * (0x091 drafts), and a udi_gio child that resets the chip. See PROVENANCE.md.
 * One region, strict C90.
 *
 * Clocks and resets have SLOTS children each, one for each consumer. All calls
 * go through one queue. A call reads the registers, plans its changes, makes
 * them one after the other, reads the registers again and answers from that.
 *
 * The registers ignore writes until they are unlocked. The driver does that for
 * each change and locks them again if they were.
 *
 * What the CPU, the memory and the interconnect run on is only reported: every
 * other driver was told its clock's rate at bind.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_CLK_VERSION	0x091
#define UDI_X_RESET_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_clk.h>
#include <udi_x_reset.h>
#include "../common/gio/gio_children.h"
#include "../udi_syscon_power/syscon_power_gio.h"
#include "slcr_clocks.h"

#define META_BUS	1
#define META_CLK	2
#define META_RESET	3
#define META_GIO	4

#define OPS_BUS		1
#define OPS_CLK		2
#define OPS_RESET	3
#define OPS_GIO		4

#define CB_BUS_BIND	1
#define CB_IO		2
#define CB_TIMER	3

#define SLOTS		4		/* consumers of each service */
#define MAX_REQ		4		/* requests of each at once */
/* The children: the reset of the chip, then the slots of clocks and resets. */
#define CHILD_SLOTS	1
#define CHILDREN	(CHILD_SLOTS + 2 * SLOTS)
/* In the queue there can also be an attach or detach, a closed channel and a
 * release of each, and one reset of the chip. */
#define QUEUE		(2 * SLOTS * (MAX_REQ + 3) + 1)
#define MAX_WRITES	UDI_X_RES_MAX_SPEC	/* a detach lets go of so many */

/* The range of PS_CLK. See PROVENANCE.md. */
#define PS_CLK_MIN	30000000UL
#define PS_CLK_MAX	60000000UL

#define R_LOCK		0x004
#define  KEY_LOCK	0x767B
#define R_UNLOCK	0x008
#define  KEY_UNLOCK	0xDF0D
#define R_LOCKSTA	0x00C
#define R_PSS_RST	0x200		/* bit 0: reset the chip */
#define R_REBOOT_STATUS	0x258
#define REG_SIZE	0x308

/* fields of a PLL */
#define PLL_RESET	0x01UL
#define PLL_PWRDWN	0x02UL
#define PLL_BYPASS	0x10UL
#define PLL_FDIV(v)	((v) >> 12 & 0x7F)

/* and of a clock */
#define CLK_SOURCE(v)	((v) >> 4 & 3)
#define CLK_EXTERNAL	0x40UL
#define DIV_MAX		63
#define DIV0_SHIFT	8
#define DIV1_SHIFT	20
#define THR_CNT		0xFFFFUL	/* the field that stops an FCLK */

/* ---- PIO ------------------------------------------------------------------- */

/* Words of the scratch space */
#define S_REG		0	/* in: a register, */
#define S_KEEP		1	/* its bits that stay, */
#define S_SET		2	/* and those to set */
#define S_NOW		3	/* out: what it reads as then */
#define S_CTL_AT	4	/* in: two registers for S_CTL and S_GATE */
#define S_GATE_AT	5
#define S_CTL		6	/* out, like all that follow */
#define S_GATE		7
#define S_PLLS		8	/* three */
#define S_ARM_CLK	11
#define S_DDR_CLK	12
#define S_621		13
#define S_SWDT		14
#define S_CAN_MIOCLK	15
#define S_LOCKSTA	16
#define S_WORDS		17

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R4	UDI_PIO_R4
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* the same with the register's offset in a CPU register */
#define IN_AT(r, at)	{ UDI_PIO_IN_IND + (r), B4, (at) }
#define OUT_AT(r, at)	{ UDI_PIO_OUT_IND + (r), B4, (at) }
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R6, B4, (r) }
#define SAVE(w, reg)	IN(R0, reg), STORE(w, R0)

#define L_READ		1
#define L_CHANGE	2

static udi_pio_trans_t reg_list[] = {
	LABEL(L_READ),
	LOAD(R1, S_CTL_AT), IN_AT(R0, R1), STORE(S_CTL, R0),
	LOAD(R1, S_GATE_AT), IN_AT(R0, R1), STORE(S_GATE, R0),
	SAVE(S_PLLS, R_ARM_PLL), SAVE(S_PLLS + 1, R_DDR_PLL), SAVE(S_PLLS + 2, R_IO_PLL),
	SAVE(S_ARM_CLK, R_ARM_CLK), SAVE(S_DDR_CLK, R_DDR_CLK), SAVE(S_621, R_621),
	SAVE(S_SWDT, R_SWDT_SEL), SAVE(S_CAN_MIOCLK, R_CAN_MIOCLK),
	SAVE(S_LOCKSTA, R_LOCKSTA),
	ENDI(0),

	LABEL(L_CHANGE),
	IN(R4, R_LOCKSTA),
	IMM(R0, KEY_UNLOCK), OUT(R0, R_UNLOCK),
	LOAD(R1, S_REG), IN_AT(R0, R1),
	LOAD(R2, S_KEEP), { UDI_PIO_AND + R0, B4, R2 },
	LOAD(R2, S_SET), { UDI_PIO_OR + R0, B4, R2 },
	OUT_AT(R0, R1),
	IN_AT(R0, R1), STORE(S_NOW, R0),
	IMM(R0, KEY_LOCK),
	SKIPZ(R4), OUT(R0, R_LOCK),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;	/* CHILD_SLOTS and up */
} chan_t;

/* One consumer */
typedef struct {
	udi_boolean_t	attached;
	udi_ubit8_t	count;			/* of its grant's entries */
	udi_ubit8_t	index[UDI_X_RES_MAX_SPEC];
	udi_ubit16_t	number[UDI_X_RES_MAX_SPEC];	/* the SLCR's */
	udi_ubit8_t	held;			/* bit n: entry n */
	udi_ubit8_t	out;			/* requests not answered */
} slot_t;

typedef struct {
	udi_cb_t	*cb;
	udi_ubit8_t	what;
#define ATTACH		0
#define DETACH		1
#define REQUEST		2
#define CLOSED		3			/* the channel */
#define RELEASE		4			/* the child */
#define POWER		5			/* reset the chip */
	udi_ubit8_t	slot;			/* resets come after clocks */
} call_t;

typedef struct {
	udi_ubit16_t	reg;
	udi_ubit32_t	keep, set;
	udi_boolean_t	blind;			/* what it reads as says nothing */
} write_t;

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_bus_bind_cb_t *bus_cb;		/* NULL: not bound */
	udi_pio_handle_t regs;
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	udi_ubit32_t	ps_clk;			/* Hz */
	udi_boolean_t	running;
	udi_ubit8_t	next_child;		/* of the enumeration */
	udi_mgmt_cb_t	*unbind;

	slot_t		slot[2 * SLOTS];

	gio_children_t	g;			/* the reset of the chip */
	gio_child_t	power;
	udi_cb_t	*timer;

	call_t		q[QUEUE];
	udi_ubit8_t	q_first, q_n;

	/* The call in work */
	udi_boolean_t	busy;
	call_t		call;
	udi_status_t	status;
	udi_ubit8_t	entry;			/* of the consumer's grant */
	udi_boolean_t	taken;			/* by this request */
	udi_ubit32_t	round;			/* the answer to ROUND_RATE */
	write_t		w[MAX_WRITES];
	udi_ubit8_t	w_n, w_next;
	udi_cb_t	*io;			/* its scratch: S_xxx */
} rdata_t;

static void next_call(rdata_t *rd);
static void next_write(rdata_t *rd);

static udi_ubit32_t *
words(rdata_t *rd)
{
	return rd->io->scratch;
}

/* ---- rates --------------------------------------------------------------------- */

static udi_ubit32_t
pll_rate(rdata_t *rd, udi_ubit32_t n)
{
	udi_ubit32_t v = words(rd)[S_PLLS + n], times = PLL_FDIV(v);

	if (v & PLL_BYPASS)
		return rd->ps_clk;
	if ((v & (PLL_RESET | PLL_PWRDWN)) || times > 0xFFFFFFFFUL / rd->ps_clk)
		return 0;
	return times * rd->ps_clk;
}

/* 0 passes the clock on, like 1. */
static udi_ubit32_t
divider(udi_ubit32_t v, udi_ubit32_t shift)
{
	v = v >> shift & DIV_MAX;
	return v == 0 ? 1 : v;
}

/* What the CPU's clocks are made from */
static udi_ubit32_t
cpu_rate(rdata_t *rd)
{
	static const udi_ubit8_t pll[4] = { 0, 0, 1, 2 };
	udi_ubit32_t v = words(rd)[S_ARM_CLK];

	return pll_rate(rd, pll[CLK_SOURCE(v)]) / divider(v, DIV0_SHIFT);
}

/* The four of them have a ratio of 6:3:2:1 or 4:2:2:1. */
static udi_ubit32_t
cpu_clock(rdata_t *rd, udi_ubit32_t n)
{
	static const udi_ubit8_t by[2][4] = { { 1, 2, 2, 4 }, { 1, 2, 3, 6 } };

	return cpu_rate(rd) / by[words(rd)[S_621] & 1][n];
}

/* The source of a device's clock */
static udi_ubit32_t
source_rate(rdata_t *rd)
{
	static const udi_ubit8_t pll[4] = { 2, 2, 0, 1 };

	return pll_rate(rd, pll[CLK_SOURCE(words(rd)[S_CTL])]);
}

/* Whether the clock comes from a pin or the programmable logic */
static udi_boolean_t
is_external(rdata_t *rd, const clk_t *c)
{
	const udi_ubit32_t *s = words(rd);

	switch (c->flags & (F_EXTERNAL | F_CAN)) {
	case F_EXTERNAL:
		return (s[S_CTL] & CLK_EXTERNAL) != 0;
	case F_CAN:
		return (s[S_CAN_MIOCLK] >> (c->gate == 0 ? 6 : 22) & 1) != 0;
	default:
		return c->kind == K_WATCHDOG && (s[S_SWDT] & 1) != 0;
	}
}

/* Hz, or 0 if it is not known. S_CTL is the clock's own register. */
static udi_ubit32_t
rate(rdata_t *rd, const clk_t *c)
{
	udi_ubit32_t v = words(rd)[S_CTL];

	if (is_external(rd, c))
		return 0;
	switch (c->kind) {
	case K_PLL:
		return pll_rate(rd, c->arg);
	case K_CPU:
		return cpu_clock(rd, c->arg);
	case K_DDR:
		return pll_rate(rd, 1) / divider(v, c->arg);
	case K_DCI:
		return pll_rate(rd, 1) / (divider(v, DIV0_SHIFT) * divider(v, DIV1_SHIFT));
	case K_WATCHDOG:
		return cpu_clock(rd, 3);
	case K_ONE:
		return source_rate(rd) / divider(v, DIV0_SHIFT);
	case K_TWO:
		return source_rate(rd) / (divider(v, DIV0_SHIFT) * divider(v, DIV1_SHIFT));
	default:
		return cpu_clock(rd, c->arg == 2 ? 2 : 3);
	}
}

static udi_boolean_t
is_on(rdata_t *rd, const clk_t *c)
{
	const udi_ubit32_t *s = words(rd);

	switch (c->kind) {
	case K_PLL:
		/* A bypassed PLL passes PS_CLK on, also while it is off itself. */
		return (s[S_PLLS + c->arg] & PLL_BYPASS) != 0 ||
			(s[S_PLLS + c->arg] & (PLL_RESET | PLL_PWRDWN)) == 0;
	case K_WATCHDOG:
		return TRUE;
	default:
		if (c->flags & F_INVERTED)
			return (s[S_GATE] & THR_CNT) == 0;
		return (s[c->gate_reg != 0 ? S_GATE : S_CTL] >> c->gate & 1) != 0;
	}
}

/* The dividers for the highest rate that is not above hz, as they are in the
 * register, and that rate. 0 if there is none. */
static udi_ubit32_t
dividers_for(rdata_t *rd, const clk_t *c, udi_ubit32_t hz, udi_ubit32_t *setting)
{
	udi_ubit32_t from = source_rate(rd), by, d0, d1, best = 0;

	if (hz == 0 || from == 0)
		return 0;
	/* Rates are reported without their fraction. So a clock below hz + 1 is
	 * not above hz, or asking for a reported rate would give the next lower. */
	by = hz >= from ? 1 : from / (hz + 1) + 1;
	for (d1 = 1; d1 <= (c->kind == K_TWO ? DIV_MAX : 1); d1++) {
		if (by > d1 * DIV_MAX)
			continue;
		d0 = (by + d1 - 1) / d1;
		if (best == 0 || d0 * d1 < best) {
			best = d0 * d1;
			*setting = d0 << DIV0_SHIFT |
				(c->kind == K_TWO ? d1 << DIV1_SHIFT : 0);
		}
	}
	return best == 0 ? 0 : from / best;
}

/* ---- what a call changes --------------------------------------------------------- */

static void
add_write(rdata_t *rd, udi_ubit32_t offset, udi_ubit32_t mask, udi_ubit32_t set)
{
	write_t *w = &rd->w[rd->w_n++];

	udi_assert(rd->w_n <= MAX_WRITES);
	w->reg = (udi_ubit16_t)offset;
	w->keep = ~mask;
	w->set = set;
	w->blind = FALSE;
}

static void
gate(rdata_t *rd, const clk_t *c, udi_boolean_t on)
{
	if (c->flags & F_INVERTED)
		add_write(rd, c->gate_reg, THR_CNT, on ? 0 : 1);
	else
		add_write(rd, c->gate_reg, 1UL << c->gate, (on ? 1UL : 0UL) << c->gate);
}

/* Whether a slot other than this one holds the clock or the reset line. With
 * shares it may also be another clock with the same dividers. */
static udi_boolean_t
is_held(rdata_t *rd, udi_ubit8_t slot, udi_ubit8_t entry, udi_boolean_t shares)
{
	udi_ubit8_t i = slot < SLOTS ? 0 : SLOTS, end = (udi_ubit8_t)(i + SLOTS), k;
	udi_ubit16_t n = rd->slot[slot].number[entry], other;

	for (; i < end; i++)
		for (k = 0; k < rd->slot[i].count; k++) {
			other = rd->slot[i].number[k];
			if (!(rd->slot[i].held >> k & 1) ||
			    (i == slot && (k == entry || shares)))
				continue;
			if (other == n ||
			    (shares && clocks[other].kind >= K_ONE &&
			     clocks[other].kind != K_BUS && clocks[other].ctl == clocks[n].ctl))
				return TRUE;
		}
	return FALSE;
}

static void
drive_reset(rdata_t *rd, udi_ubit32_t n, udi_boolean_t asserted)
{
	add_write(rd, R_RESETS + n / 32 * 4, 1UL << n % 32,
		  (asserted ? 1UL : 0UL) << n % 32);
}

/* The consumer of a slot lets go of an entry, and if it was the last one the
 * clock stops or the line goes into reset. */
static void
let_go(rdata_t *rd, udi_ubit8_t slot, udi_ubit8_t entry)
{
	slot_t *s = &rd->slot[slot];

	if (!(s->held >> entry & 1))
		return;
	s->held &= (udi_ubit8_t)~(1U << entry);
	if (is_held(rd, slot, entry, FALSE))
		return;
	if (slot >= SLOTS)
		drive_reset(rd, s->number[entry], TRUE);
	else
		gate(rd, &clocks[s->number[entry]], FALSE);
}

static udi_boolean_t
is_number(udi_ubit8_t slot, udi_ubit32_t n)
{
	if (slot < SLOTS)
		return n < SLCR_CLOCKS;
	return n < RESET_BANKS * 32 && n % 32 < 8 && (resets[n / 32].lines >> n % 32 & 1);
}

static udi_status_t
attach(rdata_t *rd, udi_ubit8_t slot, udi_ubit8_t count, const udi_x_res_spec_t *spec)
{
	slot_t *s = &rd->slot[slot];
	udi_ubit8_t i, k;

	if (s->attached)
		return UDI_STAT_INVALID_STATE;
	if (count > UDI_X_RES_MAX_SPEC)
		return UDI_STAT_NOT_UNDERSTOOD;
	for (i = 0; i < count; i++) {
		if (spec[i].ncells != 1 || spec[i].index == 0xFF ||
		    !is_number(slot, spec[i].cell[0]))
			return UDI_STAT_NOT_UNDERSTOOD;
		for (k = 0; k < i; k++)
			if (spec[k].index == spec[i].index)
				return UDI_STAT_NOT_UNDERSTOOD;
		s->index[i] = spec[i].index;
		s->number[i] = (udi_ubit16_t)spec[i].cell[0];
	}
	s->count = count;
	s->held = 0;
	s->attached = TRUE;
	return UDI_OK;
}

/* Find the entry of a request. */
static udi_boolean_t
find_entry(rdata_t *rd, udi_ubit8_t index)
{
	slot_t *s = &rd->slot[rd->call.slot];

	for (rd->entry = 0; rd->entry < s->count; rd->entry++)
		if (s->index[rd->entry] == index)
			return TRUE;
	rd->entry = 0;
	return FALSE;
}

static udi_status_t
plan_clk(rdata_t *rd, udi_x_clk_req_cb_t *cb)
{
	slot_t *s = &rd->slot[rd->call.slot];
	const clk_t *c = &clocks[s->number[rd->entry]];
	udi_ubit32_t setting = 0, mask = DIV_MAX << DIV0_SHIFT;

	switch (cb->op) {
	case UDI_X_CLK_OP_GET_RATE:
		return UDI_OK;
	case UDI_X_CLK_OP_ENABLE:
		if (c->gate_reg == 0)		/* it runs, or nobody can help */
			return is_on(rd, c) ? UDI_OK : UDI_STAT_NOT_SUPPORTED;
		if (!(s->held >> rd->entry & 1)) {
			s->held |= (udi_ubit8_t)(1U << rd->entry);
			rd->taken = TRUE;
		}
		if (!is_on(rd, c))
			gate(rd, c, TRUE);
		return UDI_OK;
	case UDI_X_CLK_OP_DISABLE:
		let_go(rd, rd->call.slot, rd->entry);
		return UDI_OK;
	default:
		break;
	}
	if ((c->kind != K_ONE && c->kind != K_TWO) || is_external(rd, c))
		return UDI_STAT_NOT_SUPPORTED;
	if (cb->op == UDI_X_CLK_OP_SET_RATE && is_held(rd, rd->call.slot, rd->entry, TRUE))
		return UDI_STAT_INVALID_STATE;
	rd->round = dividers_for(rd, c, cb->rate, &setting);
	if (rd->round == 0)
		return UDI_STAT_RESOURCE_UNAVAIL;
	if (cb->op == UDI_X_CLK_OP_ROUND_RATE)
		return UDI_OK;
	rd->round = 0;
	if (c->kind == K_TWO)
		mask |= (udi_ubit32_t)DIV_MAX << DIV1_SHIFT;
	if ((words(rd)[S_CTL] & mask) != setting)
		add_write(rd, c->ctl, mask, setting);
	return UDI_OK;
}

static udi_status_t
plan_reset(rdata_t *rd, udi_x_reset_req_cb_t *cb)
{
	slot_t *s = &rd->slot[rd->call.slot];
	udi_ubit16_t n = s->number[rd->entry];

	if (cb->op == UDI_X_RESET_OP_STATUS)
		return UDI_OK;
	if (resets[n / 32].fixed)
		return UDI_STAT_NOT_SUPPORTED;
	if (cb->op == UDI_X_RESET_OP_ASSERT) {
		let_go(rd, rd->call.slot, rd->entry);
		return UDI_OK;
	}
	if (!(s->held >> rd->entry & 1)) {
		s->held |= (udi_ubit8_t)(1U << rd->entry);
		rd->taken = TRUE;
	}
	if (words(rd)[S_CTL] >> n % 32 & 1)
		drive_reset(rd, n, FALSE);
	return UDI_OK;
}

/* The boot ROM and its loader look at the reboot status. With bits 24 to 27 as a
 * bitstream left them, some versions do not load the next one. */
static void
plan_power(rdata_t *rd)
{
	add_write(rd, R_REBOOT_STATUS, 0x0F000000UL, 0);
	add_write(rd, R_PSS_RST, 1, 1);
	rd->w[rd->w_n - 1].blind = TRUE;
}

/* ---- the call in work -------------------------------------------------------------- */

/* The chip still runs. */
static void
power_waited(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	gio_children_done(&rd->g, UDI_STAT_NOT_RESPONDING);
}

static void
answer_clk(rdata_t *rd, udi_x_clk_req_cb_t *cb, const clk_t *c)
{
	if (rd->status == UDI_OK) {
		cb->state = is_on(rd, c);
		cb->rate = rd->round != 0 ? rd->round : rate(rd, c);
	}
	udi_x_clk_ack(cb, rd->status);
}

static void
answer_reset(rdata_t *rd, udi_x_reset_req_cb_t *cb, udi_ubit16_t n)
{
	if (rd->status == UDI_OK)
		cb->state = words(rd)[S_CTL] >> n % 32 & 1;
	udi_x_reset_ack(cb, rd->status);
}

/* The registers were read for the last time. */
static void
answer(rdata_t *rd)
{
	udi_cb_t *gcb = rd->call.cb;
	slot_t *s = &rd->slot[rd->call.slot];
	udi_boolean_t is_clk = rd->call.slot < SLOTS;
	udi_x_clk_attach_cb_t *ca;
	udi_x_reset_attach_cb_t *ra;
	udi_time_t second;

	switch (rd->call.what) {
	case ATTACH:
		if (is_clk) {
			ca = UDI_MCB(gcb, udi_x_clk_attach_cb_t);
			ca->max_req = MAX_REQ;
			ca->n_ind = 0;
			ca->instance_flags = 0;
			udi_x_clk_attach_ack(ca, rd->status);
		} else {
			ra = UDI_MCB(gcb, udi_x_reset_attach_cb_t);
			ra->max_req = MAX_REQ;
			ra->n_ind = 0;
			ra->instance_flags = 0;
			udi_x_reset_attach_ack(ra, rd->status);
		}
		break;
	case DETACH:
		if (is_clk)
			udi_x_clk_detach_ack(UDI_MCB(gcb, udi_x_clk_attach_cb_t));
		else
			udi_x_reset_detach_ack(UDI_MCB(gcb, udi_x_reset_attach_cb_t));
		break;
	case CLOSED:
		udi_channel_event_complete(UDI_MCB(gcb, udi_channel_event_cb_t), UDI_OK);
		break;
	case RELEASE:
		udi_enumerate_ack(UDI_MCB(gcb, udi_enumerate_cb_t),
				  UDI_ENUMERATE_RELEASED, 0);
		break;
	case POWER:
		if (rd->status != UDI_OK) {
			gio_children_done(&rd->g, rd->status);
			break;
		}
		second.seconds = 1;
		second.nanoseconds = 0;
		udi_timer_start(power_waited, rd->timer, second);
		break;
	default:
		s->out--;
		if (is_clk)
			answer_clk(rd, UDI_MCB(gcb, udi_x_clk_req_cb_t),
				   &clocks[s->number[rd->entry]]);
		else
			answer_reset(rd, UDI_MCB(gcb, udi_x_reset_req_cb_t),
				     s->number[rd->entry]);
		break;
	}
	rd->busy = FALSE;
	next_call(rd);
}

static void
read_again(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	(void)result;
	if (st != UDI_OK && rd->status == UDI_OK)
		rd->status = UDI_STAT_HW_PROBLEM;
	answer(rd);
}

/* A register does not take its value. What a request has taken it gives back, and
 * a consumer that leaves has its other holds dropped all the same. */
static void
give_up(rdata_t *rd)
{
	udi_debug_printf("zynq_slcr: register %x is %x\n",
			 (unsigned)rd->w[rd->w_next].reg, (unsigned)words(rd)[S_NOW]);
	if (rd->status != UDI_OK || rd->call.what == DETACH || rd->call.what == CLOSED ||
	    rd->call.what == RELEASE) {
		rd->w_next++;
	} else {
		rd->status = UDI_STAT_HW_PROBLEM;
		rd->w_n = rd->w_next = 0;
		if (rd->taken)
			let_go(rd, rd->call.slot, rd->entry);
		rd->taken = FALSE;
	}
	next_write(rd);
}

static void
changed(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	const write_t *w = &rd->w[rd->w_next];

	(void)buf;
	(void)result;
	if (st != UDI_OK || (!w->blind && (words(rd)[S_NOW] & ~w->keep) != w->set)) {
		give_up(rd);
		return;
	}
	rd->w_next++;
	next_write(rd);
}

static void
next_write(rdata_t *rd)
{
	const write_t *w = &rd->w[rd->w_next];
	udi_ubit32_t *s = words(rd);

	if (rd->w_next == rd->w_n) {
		udi_pio_trans(read_again, rd->io, rd->regs, L_READ, NULL, NULL);
		return;
	}
	s[S_REG] = w->reg;
	s[S_KEEP] = w->keep;
	s[S_SET] = w->set;
	udi_pio_trans(changed, rd->io, rd->regs, L_CHANGE, NULL, NULL);
}

static void
plan(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_cb_t *cb = rd->call.cb;
	udi_ubit8_t slot = rd->call.slot, i;
	slot_t *s = &rd->slot[slot];

	(void)buf;
	(void)result;
	switch (rd->call.what) {
	case ATTACH:
		rd->status = slot < SLOTS ?
			attach(rd, slot, UDI_MCB(cb, udi_x_clk_attach_cb_t)->count,
			       UDI_MCB(cb, udi_x_clk_attach_cb_t)->spec) :
			attach(rd, slot, UDI_MCB(cb, udi_x_reset_attach_cb_t)->count,
			       UDI_MCB(cb, udi_x_reset_attach_cb_t)->spec);
		break;
	case REQUEST:
		if (rd->status != UDI_OK)
			break;
		if (st != UDI_OK)
			rd->status = UDI_STAT_HW_PROBLEM;
		else if (slot < SLOTS)
			rd->status = plan_clk(rd, UDI_MCB(cb, udi_x_clk_req_cb_t));
		else
			rd->status = plan_reset(rd, UDI_MCB(cb, udi_x_reset_req_cb_t));
		break;
	case POWER:
		plan_power(rd);
		break;
	default:
		for (i = 0; i < s->count; i++)
			let_go(rd, slot, i);
		s->count = 0;
		s->attached = FALSE;
		break;
	}
	if (rd->w_n == 0)
		answer(rd);			/* the registers were just read */
	else
		next_write(rd);
}

/* What can be said about a request without the hardware. This finds its entry. */
static udi_status_t
check(rdata_t *rd)
{
	udi_x_clk_req_cb_t *c;
	udi_x_reset_req_cb_t *r;
	udi_ubit8_t index;

	if (rd->call.slot < SLOTS) {
		c = UDI_MCB(rd->call.cb, udi_x_clk_req_cb_t);
		if (c->op < UDI_X_CLK_OP_ENABLE || c->op > UDI_X_CLK_OP_ROUND_RATE ||
		    c->flags != 0)
			return UDI_STAT_NOT_SUPPORTED;	/* there are no phases */
		index = c->index;
	} else {
		r = UDI_MCB(rd->call.cb, udi_x_reset_req_cb_t);
		if (r->op != UDI_X_RESET_OP_ASSERT && r->op != UDI_X_RESET_OP_DEASSERT &&
		    r->op != UDI_X_RESET_OP_STATUS)
			return UDI_STAT_NOT_SUPPORTED;
		index = r->index;
	}
	return find_entry(rd, index) ? UDI_OK : UDI_STAT_NOT_UNDERSTOOD;
}

static void
next_call(rdata_t *rd)
{
	udi_ubit32_t *s = words(rd);
	udi_ubit16_t n;

	if (rd->busy)
		return;
	if (rd->q_n == 0) {
		if (rd->unbind != NULL)
			udi_bus_unbind_req(rd->bus_cb);
		return;
	}
	rd->busy = TRUE;
	rd->call = rd->q[rd->q_first];
	rd->q_first = (udi_ubit8_t)((rd->q_first + 1) % QUEUE);
	rd->q_n--;
	rd->entry = rd->w_n = rd->w_next = 0;
	rd->taken = FALSE;
	rd->round = 0;
	rd->status = rd->call.what == REQUEST ? check(rd) : UDI_OK;
	s[S_CTL_AT] = s[S_GATE_AT] = R_ARM_PLL;
	if (rd->call.what == REQUEST && rd->status == UDI_OK) {
		n = rd->slot[rd->call.slot].number[rd->entry];
		if (rd->call.slot >= SLOTS)
			s[S_CTL_AT] = R_RESETS + n / 32 * 4;
		else {
			s[S_CTL_AT] = clocks[n].ctl;
			if (clocks[n].gate_reg != 0)
				s[S_GATE_AT] = clocks[n].gate_reg;
		}
	}
	udi_pio_trans(plan, rd->io, rd->regs, L_READ, NULL, NULL);
}

static void
enqueue(rdata_t *rd, udi_cb_t *cb, udi_ubit8_t what, udi_ubit32_t slot)
{
	call_t *c = &rd->q[(rd->q_first + rd->q_n) % QUEUE];

	/* Requests are counted, and of the others each slot has one at a time. */
	udi_assert(rd->q_n < QUEUE);
	c->cb = cb;
	c->what = what;
	c->slot = (udi_ubit8_t)slot;
	rd->q_n++;
	next_call(rd);
}

/* ---- udi_gio provider: the reset of the chip ------------------------------------------- */

gio_children_t *
gio_children_of(void *rdata)
{
	return &((rdata_t *)rdata)->g;
}

void
gio_children_start(void *rdata)
{
	rdata_t *rd = rdata;
	udi_gio_xfer_cb_t *cb = rd->g.req;
	const udi_gio_rw_params_t *params = cb->tr_params;

	if (cb->op != POWER_GIO_OP_RESET)
		gio_children_done(&rd->g, UDI_STAT_NOT_SUPPORTED);
	else if (params->offset_lo != 0 || params->offset_hi != 0 ||
		 (cb->data_buf != NULL && cb->data_buf->buf_size != 0))
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
	else
		enqueue(rd, NULL, POWER, 0);
}

/* ---- udi_x_clk and udi_x_reset providers --------------------------------------------- */

#define SLOT(ch)	((udi_ubit8_t)((ch)->child_ID - CHILD_SLOTS))

static void
child_channel_event_ind(udi_channel_event_cb_t *cb)
{
	chan_t *ch = UDI_GCB(cb)->context;

	if (cb->event == UDI_CHANNEL_CLOSED)
		enqueue(ch->rdata, UDI_GCB(cb), CLOSED, SLOT(ch));
	else
		udi_channel_event_complete(cb, UDI_OK);
}

static void
clk_attach_req(udi_x_clk_attach_cb_t *cb)
{
	chan_t *ch = UDI_GCB(cb)->context;

	if (cb->meta_version != UDI_X_CLK_VERSION) {
		cb->meta_version = UDI_X_CLK_VERSION;
		udi_x_clk_attach_ack(cb, UDI_STAT_ATTR_MISMATCH);
	} else
		enqueue(ch->rdata, UDI_GCB(cb), ATTACH, SLOT(ch));
}

static void
clk_detach_req(udi_x_clk_attach_cb_t *cb)
{
	chan_t *ch = UDI_GCB(cb)->context;

	enqueue(ch->rdata, UDI_GCB(cb), DETACH, SLOT(ch));
}

static void
clk_req(udi_x_clk_req_cb_t *cb)
{
	chan_t *ch = UDI_GCB(cb)->context;
	rdata_t *rd = ch->rdata;

	if (rd->slot[SLOT(ch)].out == MAX_REQ) {
		udi_x_clk_ack(cb, UDI_STAT_BUSY);
		return;
	}
	rd->slot[SLOT(ch)].out++;
	enqueue(rd, UDI_GCB(cb), REQUEST, SLOT(ch));
}

static void
reset_attach_req(udi_x_reset_attach_cb_t *cb)
{
	chan_t *ch = UDI_GCB(cb)->context;

	if (cb->meta_version != UDI_X_RESET_VERSION) {
		cb->meta_version = UDI_X_RESET_VERSION;
		udi_x_reset_attach_ack(cb, UDI_STAT_ATTR_MISMATCH);
	} else
		enqueue(ch->rdata, UDI_GCB(cb), ATTACH, SLOT(ch));
}

static void
reset_detach_req(udi_x_reset_attach_cb_t *cb)
{
	chan_t *ch = UDI_GCB(cb)->context;

	enqueue(ch->rdata, UDI_GCB(cb), DETACH, SLOT(ch));
}

static void
reset_req(udi_x_reset_req_cb_t *cb)
{
	chan_t *ch = UDI_GCB(cb)->context;
	rdata_t *rd = ch->rdata;

	if (rd->slot[SLOT(ch)].out == MAX_REQ) {
		udi_x_reset_ack(cb, UDI_STAT_BUSY);
		return;
	}
	rd->slot[SLOT(ch)].out++;
	enqueue(rd, UDI_GCB(cb), REQUEST, SLOT(ch));
}

/* ---- bind, in the order of the functions ------------------------------------------- */

static void
bind_done(rdata_t *rd, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	if (st != UDI_OK)
		udi_debug_printf("zynq_slcr: bind failed: %s\n", problem);
	rd->running = rd->g.open = st == UDI_OK;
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
	rd->g.child = &rd->power;
	rd->g.n = 1;
	rd->g.only = GIO_CHILDREN_ANY;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
probed(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	(void)result;
	/* It has one bit. An absent block reads as all ones, or zeroes, but the
	 * CPU has a clock. */
	if (st != UDI_OK || words(rd)[S_LOCKSTA] > 1 || cpu_rate(rd) == 0) {
		bind_done(rd, "no such registers", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_debug_printf("zynq_slcr: CPU %u Hz, bus %u Hz\n", (unsigned)cpu_rate(rd),
			 (unsigned)cpu_clock(rd, 3));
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
	words(rd)[S_CTL_AT] = words(rd)[S_GATE_AT] = R_ARM_PLL;
	udi_pio_trans(probed, rd->io, h, L_READ, NULL, NULL);
}

static void
got_timer(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->timer = new_cb;
	udi_pio_map(regs_mapped, gcb, 0, 0, REG_SIZE, reg_list, NELEM(reg_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_io(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->io = new_cb;
	udi_cb_alloc(got_timer, gcb, CB_TIMER, UDI_NULL_CHANNEL);
}

static void
got_clock(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	rd->ps_clk = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(rd->attr) : 0;
	if (rd->ps_clk < PS_CLK_MIN || rd->ps_clk > PS_CLK_MAX) {
		bind_done(rd, "no or an impossible clock frequency", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_cb_alloc(got_io, gcb, CB_IO, UDI_NULL_CHANNEL);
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
	if (rd->io != NULL)
		udi_cb_free(rd->io);
	if (rd->timer != NULL)
		udi_cb_free(rd->timer);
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
enumerate_child(rdata_t *rd, udi_enumerate_cb_t *cb)
{
	udi_instance_attr_list_t *a = cb->attr_list;
	udi_ubit8_t n = rd->next_child++;
	udi_boolean_t is_clk = n < CHILD_SLOTS + SLOTS;
	char number[2];

	cb->child_ID = n;
	number[0] = '0';
	number[1] = 0;
	if (n < CHILD_SLOTS) {
		a = gio_children_string(a, "gio_type", POWER_GIO_TYPE);
		a = gio_children_string(a, "address_locator", number);
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
		return;
	}
	n = (udi_ubit8_t)((n - CHILD_SLOTS) % SLOTS);
	number[0] = (char)('0' + n);
	a = gio_children_string(a, "identifier", is_clk ? "x_clk_slot" : "x_reset_slot");
	a = gio_children_string(a, "address_locator", number);
	a = gio_children_ubit32(a, "x_res_slot", n);
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, is_clk ? OPS_CLK : OPS_RESET);
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->next_child = 0;
		break;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		/* The consumer is gone, and so is what it held. */
		if (cb->child_ID >= CHILD_SLOTS && cb->child_ID < CHILDREN)
			enqueue(rd, UDI_GCB(cb), RELEASE, cb->child_ID - CHILD_SLOTS);
		else
			udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the children never change */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	if (!rd->running || rd->next_child == CHILDREN)
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
	else
		enumerate_child(rd, cb);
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
	/* The children were unbound before. Their last calls may still run. */
	rd->unbind = cb;
	rd->running = rd->g.open = FALSE;
	if (rd->io == NULL)
		udi_bus_unbind_req(rd->bus_cb);
	else
		next_call(rd);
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
	child_channel_event_ind, clk_attach_req, clk_detach_req, clk_req
};
static udi_x_reset_provider_ops_t reset_ops = {
	child_channel_event_ind, reset_attach_req, reset_detach_req, reset_req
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
	{ OPS_RESET, META_RESET, UDI_X_RESET_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&reset_ops, op_flags },
	GIO_CHILDREN_OPS(OPS_GIO, META_GIO, op_flags),
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_IO, S_WORDS * 4 }, { CB_TIMER, 0 }, { 0, 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
