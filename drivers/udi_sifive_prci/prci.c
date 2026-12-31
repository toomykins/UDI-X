/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_sifive_prci/prci.c -- UDI driver for the clocks and resets
 * (PRCI) of SiFive's FU540 and FE310: a provider of udi_x_clk and
 * udi_x_reset (0x091 drafts). See PROVENANCE.md. One region, strict C90.
 *
 * Each service has SLOTS children, one for each consumer. All calls go through
 * one queue. A call reads the registers, plans up to MAX_WRITES changes, makes
 * them one after the other, reads the registers again and answers from that.
 *
 * What the CPU and the memory run on is only reported: every other driver was
 * told its clock's rate at bind, and the memory is in use.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_X_CLK_VERSION	0x091
#define UDI_X_RESET_VERSION	0x091
#define UDI_X_PLATFORM_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_platform.h>
#include <udi_x_clk.h>
#include <udi_x_reset.h>

#define META_BUS	1
#define META_CLK	2
#define META_RESET	3

#define OPS_BUS		1
#define OPS_CLK		2
#define OPS_RESET	3

#define CB_BUS_BIND	1
#define CB_IO		2

#define SLOTS		4		/* consumers of each service */
#define MAX_REQ		4		/* requests of each at once */
/* and in the queue also an attach or detach, a closed channel, a release */
#define QUEUE		(2 * SLOTS * (MAX_REQ + 3))
#define MAX_WRITES	4

#define XTAL_MIN	1000000UL
#define XTAL_MAX	100000000UL

/* ---- the FU540 ------------------------------------------------------------- */

/* Clocks and resets by the numbers of the device tree binding */
#define U_CORE		0		/* what the CPU gets, from COREPLL or not */
#define U_DDR		1
#define U_GEM		2		/* Gigabit Ethernet */
#define U_TL		3		/* tlclk, for all devices */
#define U_RESETS	6
#define U_RESET_GEM	5		/* 0 to 3 are the memory's */

#define U_COREPLL	0x04
#define U_DDRPLL	0x0C
#define U_DDRPLL1	0x10
#define U_GEMPLL	0x1C
/* The output's enable is bit 24 in the manual and bit 31 in Linux. The other
 * bit is reserved, so the driver writes both and takes either for "on". */
#define U_GEMPLL1	0x20
#define  U_CKE		0x81000000UL
#define U_CORESEL	0x24		/* bit 0: the crystal, not COREPLL */
#define U_RESET		0x28		/* 1: not in reset */
#define U_MUX		0x2C		/* bit 1: tlclk is not divided by 2 */

/* A PLL's first register */
#define PLL_R(v)	((v) & 0x3F)
#define PLL_F(v)	((v) >> 6 & 0x1FF)
#define PLL_Q(v)	((v) >> 15 & 7)
#define PLL_RANGE_S	18
#define PLL_BYPASS	0x01000000UL
#define PLL_FSE		0x02000000UL	/* feedback inside, always */
#define PLL_LOCK	0x80000000UL
#define PLL_SETTINGS	0x03FFFFFFUL
#define PLL_REF_MIN	7000000UL
#define PLL_VCO_MIN	2400000UL	/* kHz */
#define PLL_VCO_MAX	4800000UL

/* ---- the FE310 ------------------------------------------------------------- */

/* There is no binding, so these numbers are the driver's own. */
#define E_HF		0		/* for the CPU and all devices */
#define E_XOSC		1		/* the crystal */
#define E_ROSC		2		/* the ring oscillator */
#define E_PLL		3

#define E_ROSCCFG	0x00		/* bits 5:0: divider */
#define E_XOSCCFG	0x04
#define  OSC_EN		0x40000000UL
#define  OSC_READY	0x80000000UL
#define E_PLLCFG	0x08
#define  E_SEL_PLL	0x00010000UL	/* hfclk is the PLL */
#define  E_REF_XOSC	0x00020000UL
#define  E_BYPASS	0x00040000UL
#define E_OUTDIV	0x0C
#define  E_DIV_BY_1	0x00000100UL

/* ---- PIO ------------------------------------------------------------------- */

/* Words of the scratch space */
#define S_REG		0	/* in: a register, */
#define S_KEEP		1	/* its bits that stay, */
#define S_SET		2	/* and those to set */
#define S_NOW		3	/* out: what it reads as then */
#define S_REGS		4	/* out: all registers, by offset */
#define REGS		12
#define S_WORDS		(S_REGS + REGS)

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
/* the same with the register's offset in a CPU register */
#define IN_AT(r, at)	{ UDI_PIO_IN_IND + (r), B4, (at) }
#define OUT_AT(r, at)	{ UDI_PIO_OUT_IND + (r), B4, (at) }
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R6, B4, (r) }
#define SAVE(reg)	IN(R0, reg), STORE(S_REGS + (reg) / 4, R0)

#define L_READ_U	1
#define L_READ_E	2
#define L_CHANGE	3
#define L_SETTLE	4

static udi_pio_trans_t reg_list[] = {
	LABEL(L_READ_U),
	SAVE(0), SAVE(U_COREPLL), SAVE(U_DDRPLL), SAVE(U_DDRPLL1), SAVE(U_GEMPLL),
	SAVE(U_GEMPLL1), SAVE(U_CORESEL), SAVE(U_RESET), SAVE(U_MUX),
	ENDI(0),

	LABEL(L_READ_E),
	SAVE(E_ROSCCFG), SAVE(E_XOSCCFG), SAVE(E_PLLCFG), SAVE(E_OUTDIV),
	ENDI(0),

	LABEL(L_CHANGE),
	LOAD(R1, S_REG), IN_AT(R0, R1),
	LOAD(R2, S_KEEP), { UDI_PIO_AND + R0, B4, R2 },
	LOAD(R2, S_SET), { UDI_PIO_OR + R0, B4, R2 },
	OUT_AT(R0, R1),
	IN_AT(R0, R1), STORE(S_NOW, R0),
	ENDI(0),

	/* The PLLs lock within 70 (FU540) or 100 us, and until then the bit may
	 * still be that of the old setting. */
	LABEL(L_SETTLE),
	DELAY(100),
	LOAD(R1, S_REG), IN_AT(R0, R1), STORE(S_NOW, R0),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	udi_ubit8_t	policy;
#define REPORTED	0		/* consumers cannot switch it */
#define ALWAYS_ON	1
#define GATED		2
	udi_ubit8_t	reg;
	udi_ubit32_t	enable;		/* one of these bits: it is on */
	udi_ubit32_t	ready;		/* comes some time after that */
} clk_t;

typedef struct {
	udi_ubit16_t	reg_size;
	udi_ubit8_t	read;		/* the label */
	udi_ubit8_t	children;	/* the FE310 has no resets */
	clk_t		clk[4];
} soc_t;

static const soc_t fu540 = {
	0x30, L_READ_U, 2 * SLOTS, {
		{ ALWAYS_ON, 0, 0, 0 },
		{ REPORTED, U_DDRPLL1, U_CKE, 0 },
		{ GATED, U_GEMPLL1, U_CKE, 0 },
		{ ALWAYS_ON, 0, 0, 0 }
	}
};
static const soc_t fe310 = {
	0x10, L_READ_E, SLOTS, {
		{ ALWAYS_ON, 0, 0, 0 },
		{ GATED, E_XOSCCFG, OSC_EN, OSC_READY },
		{ GATED, E_ROSCCFG, OSC_EN, OSC_READY },
		{ REPORTED, E_PLLCFG, PLL_LOCK | E_BYPASS, 0 }
	}
};

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;	/* the slot; resets come after clocks */
} chan_t;

/* One consumer */
typedef struct {
	udi_boolean_t	attached;
	udi_ubit8_t	count;			/* of its grant's entries */
	udi_ubit8_t	index[UDI_X_RES_MAX_SPEC];
	udi_ubit8_t	number[UDI_X_RES_MAX_SPEC];	/* the PRCI's */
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
	udi_ubit8_t	slot;
} call_t;

typedef struct {
	udi_ubit8_t	reg;
	udi_ubit32_t	keep, set;
	udi_ubit32_t	ready;			/* wait for this bit, if any */
} write_t;

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_bus_bind_cb_t *bus_cb;		/* NULL: not bound */
	udi_pio_handle_t regs;
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	const soc_t	*soc;
	udi_ubit32_t	xtal, ring;		/* Hz. ring 0: unknown */
	udi_boolean_t	running;
	udi_ubit8_t	next_child;		/* of the enumeration */
	udi_mgmt_cb_t	*unbind;

	slot_t		slot[2 * SLOTS];
	udi_ubit8_t	clk_holds[4], reset_holds;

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
	udi_ubit8_t	tries;
	udi_cb_t	*io;			/* its scratch: S_xxx */
} rdata_t;

static void next_call(rdata_t *rd);
static void next_write(rdata_t *rd);

static udi_ubit32_t
reg(rdata_t *rd, udi_ubit32_t offset)
{
	return ((udi_ubit32_t *)rd->io->scratch)[S_REGS + offset / 4];
}

/* ---- rates --------------------------------------------------------------------- */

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

/* The output of one of the FU540's PLLs */
static udi_ubit32_t
u_pll(rdata_t *rd, udi_ubit32_t v)
{
	if (v & PLL_BYPASS)
		return rd->xtal;
	return scale(rd->xtal, 2 * (PLL_F(v) + 1), (PLL_R(v) + 1) << PLL_Q(v));
}

static udi_ubit32_t
u_rate(rdata_t *rd, udi_ubit8_t n)
{
	udi_ubit32_t core = reg(rd, U_CORESEL) & 1 ? rd->xtal : u_pll(rd, reg(rd, U_COREPLL));

	switch (n) {
	case U_CORE:
		return core;
	case U_DDR:
		return u_pll(rd, reg(rd, U_DDRPLL));
	case U_GEM:
		return u_pll(rd, reg(rd, U_GEMPLL));
	default:
		return reg(rd, U_MUX) & 2 ? core : core / 2;
	}
}

static udi_ubit32_t
e_rate(rdata_t *rd, udi_ubit8_t n)
{
	udi_ubit32_t pll = reg(rd, E_PLLCFG), div = reg(rd, E_OUTDIV), hz, q;

	switch (n) {
	case E_XOSC:
		return rd->xtal;
	case E_ROSC:
		return rd->ring / ((reg(rd, E_ROSCCFG) & 0x3F) + 1);
	case E_HF:
		if (!(pll & E_SEL_PLL))
			return e_rate(rd, E_ROSC);
		break;
	default:
		break;
	}
	hz = e_rate(rd, pll & E_REF_XOSC ? E_XOSC : E_ROSC);
	if (!(pll & E_BYPASS)) {
		q = pll >> 10 & 3;
		if (q == 0)
			return 0;		/* there is no such divider */
		hz = scale(hz, 2 * ((pll >> 4 & 0x3F) + 1), ((pll & 7) + 1) << q);
	}
	return div & E_DIV_BY_1 ? hz : hz / (2 * ((div & 0x3F) + 1));
}

static udi_ubit32_t
rate(rdata_t *rd, udi_ubit8_t n)
{
	return rd->soc == &fu540 ? u_rate(rd, n) : e_rate(rd, n);
}

static udi_boolean_t
is_on(rdata_t *rd, udi_ubit8_t n)
{
	const clk_t *c = &rd->soc->clk[n];
	udi_ubit32_t v = reg(rd, c->reg);

	return c->policy == ALWAYS_ON ||
		((v & c->enable) != 0 && (v & c->ready) == c->ready);
}

/* The FE310's CPU runs on this oscillator. */
static udi_boolean_t
in_use(rdata_t *rd, udi_ubit8_t n)
{
	udi_ubit32_t both = E_SEL_PLL | E_REF_XOSC;

	return rd->soc == &fe310 &&
		n == ((reg(rd, E_PLLCFG) & both) == both ? E_XOSC : E_ROSC);
}

/* The setting of a PLL with the highest rate that is not above hz, and that
 * rate. 0 if there is none. */
static udi_ubit32_t
u_pll_for(rdata_t *rd, udi_ubit32_t hz, udi_ubit32_t *setting)
{
	/* The filter for each frequency behind the first divider, in MHz */
	static const udi_ubit8_t range[] = { 11, 18, 30, 50, 80, 130 };
	udi_ubit32_t r, q, n, most, got, best = 0, ref, filter;

	/* For the manual's 33.33 MHz it allows r up to 2, though 3 gives 8 MHz. */
	for (r = 0; r < 3 && (ref = rd->xtal / (r + 1)) >= PLL_REF_MIN; r++)
		for (q = 1; q <= 6; q++) {
			n = scale(hz, (r + 1) << q, 2 * rd->xtal);
			/* The rate itself is rounded down as well. */
			if (scale(rd->xtal, 2 * (n + 1), (r + 1) << q) <= hz)
				n++;
			most = scale(PLL_VCO_MAX * 10, (r + 1) * 100, 2 * rd->xtal);
			if (most > 512)
				most = 512;
			if (n > most)
				n = most;
			if (scale(rd->xtal, 2 * n, (r + 1) * 1000) < PLL_VCO_MIN)
				continue;
			got = scale(rd->xtal, 2 * n, (r + 1) << q);
			if (got <= best)
				continue;
			for (filter = 0; filter < sizeof range &&
			     ref >= range[filter] * 1000000UL; filter++)
				;
			best = got;
			*setting = r | (n - 1) << 6 | q << 15 |
				(filter + 1) << PLL_RANGE_S | PLL_FSE;
		}
	return best;
}

/* ---- what a call changes --------------------------------------------------------- */

static void
add_write(rdata_t *rd, udi_ubit8_t offset, udi_ubit32_t mask, udi_ubit32_t set,
	  udi_ubit32_t ready)
{
	write_t *w = &rd->w[rd->w_n++];

	/* One request has 3 at most, and a detach one for each thing that can be
	 * held: a clock or two, or a reset line. */
	udi_assert(rd->w_n <= MAX_WRITES);
	w->reg = offset;
	w->keep = ~mask;
	w->set = set;
	w->ready = ready;
}

/* The consumer of a slot lets go of an entry, and if it was the last one the
 * clock stops or the line goes into reset. */
static void
let_go(rdata_t *rd, udi_ubit8_t slot, udi_ubit8_t entry)
{
	slot_t *s = &rd->slot[slot];
	udi_ubit8_t n = s->number[entry];
	const clk_t *c = &rd->soc->clk[n & 3];

	if (!(s->held & 1U << entry))
		return;
	s->held &= (udi_ubit8_t)~(1U << entry);
	if (slot >= SLOTS) {
		if (--rd->reset_holds == 0)
			add_write(rd, U_RESET, 1UL << n, 0, 0);
	} else if (--rd->clk_holds[n] == 0 && !in_use(rd, n))
		add_write(rd, c->reg, c->enable, 0, 0);
}

static udi_status_t
attach(rdata_t *rd, udi_ubit8_t slot, udi_ubit8_t count, const udi_x_res_spec_t *spec)
{
	slot_t *s = &rd->slot[slot];
	udi_ubit8_t i, k;
	udi_ubit32_t n;

	if (s->attached)
		return UDI_STAT_INVALID_STATE;
	if (count > UDI_X_RES_MAX_SPEC)
		return UDI_STAT_NOT_UNDERSTOOD;
	for (i = 0; i < count; i++) {
		n = spec[i].cell[0];
		if (spec[i].ncells != 1 || spec[i].index == 0xFF ||
		    n >= (slot < SLOTS ? NELEM(rd->soc->clk) : U_RESETS) ||
		    (slot >= SLOTS && n == 4))
			return UDI_STAT_NOT_UNDERSTOOD;
		for (k = 0; k < i; k++)
			if (spec[k].index == spec[i].index)
				return UDI_STAT_NOT_UNDERSTOOD;
		s->index[i] = spec[i].index;
		s->number[i] = (udi_ubit8_t)n;
	}
	s->count = count;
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
	return FALSE;
}

static udi_status_t
plan_clk(rdata_t *rd, udi_x_clk_req_cb_t *cb)
{
	slot_t *s = &rd->slot[rd->call.slot];
	udi_ubit32_t setting = 0, now = reg(rd, U_GEMPLL);
	udi_ubit8_t n, mine;
	udi_boolean_t on;
	const clk_t *c;

	if (cb->op < UDI_X_CLK_OP_ENABLE || cb->op > UDI_X_CLK_OP_ROUND_RATE ||
	    cb->flags != 0)
		return UDI_STAT_NOT_SUPPORTED;	/* there are no phases */
	if (!find_entry(rd, cb->index))
		return UDI_STAT_NOT_UNDERSTOOD;
	n = s->number[rd->entry];
	c = &rd->soc->clk[n];
	mine = s->held >> rd->entry & 1;
	switch (cb->op) {
	case UDI_X_CLK_OP_GET_RATE:
		return UDI_OK;
	case UDI_X_CLK_OP_ENABLE:
	case UDI_X_CLK_OP_DISABLE:
		if (c->policy != GATED)
			return c->policy == ALWAYS_ON ? UDI_OK : UDI_STAT_NOT_SUPPORTED;
		if (cb->op == UDI_X_CLK_OP_DISABLE)
			let_go(rd, rd->call.slot, rd->entry);
		else {
			/* The output of a PLL that looks for its rate is no clock. */
			if (rd->soc == &fu540 && !(now & (PLL_LOCK | PLL_BYPASS)))
				return UDI_STAT_HW_PROBLEM;
			if (!mine) {
				s->held |= (udi_ubit8_t)(1U << rd->entry);
				rd->taken = TRUE;
				rd->clk_holds[n]++;
			}
			/* After a SET_RATE that failed it can be off and held. */
			if ((rd->clk_holds[n] == 1 && !mine) || !is_on(rd, n))
				add_write(rd, c->reg, c->enable, c->enable, c->ready);
		}
		return UDI_OK;
	default:
		break;
	}
	if (rd->soc != &fu540 || n != U_GEM)
		return UDI_STAT_NOT_SUPPORTED;
	if (cb->op == UDI_X_CLK_OP_SET_RATE && rd->clk_holds[n] > mine)
		return UDI_STAT_INVALID_STATE;
	rd->round = u_pll_for(rd, cb->rate, &setting);
	if (rd->round == 0)
		return UDI_STAT_RESOURCE_UNAVAIL;
	if (cb->op == UDI_X_CLK_OP_ROUND_RATE)
		return UDI_OK;
	rd->round = 0;
	/* No output while the PLL looks for its new rate. One that failed to find
	 * it left the clock off, also if this consumer holds it. */
	on = is_on(rd, n);
	if ((now & PLL_SETTINGS) != setting || !(now & PLL_LOCK)) {
		if (on)
			add_write(rd, c->reg, c->enable, 0, 0);
		add_write(rd, U_GEMPLL, PLL_SETTINGS, setting, PLL_LOCK);
		on = on || mine;
	} else
		on = mine && !on;
	if (on)
		add_write(rd, c->reg, c->enable, c->enable, 0);
	return UDI_OK;
}

static udi_status_t
plan_reset(rdata_t *rd, udi_x_reset_req_cb_t *cb)
{
	slot_t *s = &rd->slot[rd->call.slot];

	if (cb->op != UDI_X_RESET_OP_ASSERT && cb->op != UDI_X_RESET_OP_DEASSERT &&
	    cb->op != UDI_X_RESET_OP_STATUS)
		return UDI_STAT_NOT_SUPPORTED;
	if (!find_entry(rd, cb->index))
		return UDI_STAT_NOT_UNDERSTOOD;
	if (cb->op == UDI_X_RESET_OP_STATUS)
		return UDI_OK;
	if (s->number[rd->entry] != U_RESET_GEM)
		return UDI_STAT_NOT_SUPPORTED;	/* the memory's */
	if (cb->op == UDI_X_RESET_OP_ASSERT)
		let_go(rd, rd->call.slot, rd->entry);
	else if (!(s->held & 1U << rd->entry)) {
		s->held |= (udi_ubit8_t)(1U << rd->entry);
		rd->taken = TRUE;
		if (rd->reset_holds++ == 0)
			add_write(rd, U_RESET, 1UL << U_RESET_GEM, 1UL << U_RESET_GEM, 0);
	}
	return UDI_OK;
}

/* ---- the call in work -------------------------------------------------------------- */

/* The registers were read for the last time. */
static void
answer(rdata_t *rd)
{
	udi_cb_t *gcb = rd->call.cb;
	slot_t *s = &rd->slot[rd->call.slot];
	udi_boolean_t is_clk = rd->call.slot < SLOTS;
	udi_x_clk_attach_cb_t *ca;
	udi_x_reset_attach_cb_t *ra;
	udi_x_clk_req_cb_t *cr;
	udi_x_reset_req_cb_t *rr;
	udi_ubit8_t n = s->number[rd->entry & 7];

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
	default:
		s->out--;
		if (is_clk) {
			cr = UDI_MCB(gcb, udi_x_clk_req_cb_t);
			if (rd->status == UDI_OK) {
				cr->state = is_on(rd, n);
				cr->rate = rd->round != 0 ? rd->round : rate(rd, n);
			}
			udi_x_clk_ack(cr, rd->status);
		} else {
			rr = UDI_MCB(gcb, udi_x_reset_req_cb_t);
			if (rd->status == UDI_OK)
				rr->state = !(reg(rd, U_RESET) >> n & 1);
			udi_x_reset_ack(rr, rd->status);
		}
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

/* The rest is not done. What a request has taken it gives back. */
static void
give_up(rdata_t *rd)
{
	udi_debug_printf("sfprci: register %x is %x\n",
			 (unsigned)rd->w[rd->w_next].reg,
			 (unsigned)((udi_ubit32_t *)rd->io->scratch)[S_NOW]);
	rd->status = UDI_STAT_HW_PROBLEM;
	rd->w_n = rd->w_next = 0;
	if (rd->taken) {
		rd->taken = FALSE;
		let_go(rd, rd->call.slot, rd->entry);
	}
	next_write(rd);
}

static void settled(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result);

static void
look_again(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	udi_pio_trans(settled, gcb, rd->regs, L_SETTLE, NULL, NULL);
}

static void
settled(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_time_t t;

	(void)buf;
	(void)result;
	if (st == UDI_OK &&
	    (((udi_ubit32_t *)gcb->scratch)[S_NOW] & rd->w[rd->w_next].ready) != 0) {
		rd->w_next++;
		next_write(rd);
	} else if (st != UDI_OK || ++rd->tries > 10)
		give_up(rd);
	else {
		/* A crystal can take milliseconds to start. */
		t.seconds = 0;
		t.nanoseconds = 1000000;
		udi_timer_start(look_again, gcb, t);
	}
}

static void
changed(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	const write_t *w = &rd->w[rd->w_next];
	udi_ubit32_t now = ((udi_ubit32_t *)gcb->scratch)[S_NOW] & ~w->keep;

	(void)buf;
	(void)result;
	/* One of the two enable bits of a PLL may read as 0. */
	if (st != UDI_OK || (now != w->set && !(w->set == U_CKE && now != 0)))
		give_up(rd);
	else if (w->ready != 0) {
		rd->tries = 0;
		look_again(gcb);
	} else {
		rd->w_next++;
		next_write(rd);
	}
}

static void
next_write(rdata_t *rd)
{
	const write_t *w = &rd->w[rd->w_next];
	udi_ubit32_t *s = rd->io->scratch;

	if (rd->w_next == rd->w_n) {
		udi_pio_trans(read_again, rd->io, rd->regs, rd->soc->read, NULL, NULL);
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
	rd->status = UDI_OK;
	switch (rd->call.what) {
	case ATTACH:
		rd->status = slot < SLOTS ?
			attach(rd, slot, UDI_MCB(cb, udi_x_clk_attach_cb_t)->count,
			       UDI_MCB(cb, udi_x_clk_attach_cb_t)->spec) :
			attach(rd, slot, UDI_MCB(cb, udi_x_reset_attach_cb_t)->count,
			       UDI_MCB(cb, udi_x_reset_attach_cb_t)->spec);
		break;
	case REQUEST:
		if (st != UDI_OK)
			rd->status = UDI_STAT_HW_PROBLEM;
		else if (slot < SLOTS)
			rd->status = plan_clk(rd, UDI_MCB(cb, udi_x_clk_req_cb_t));
		else
			rd->status = plan_reset(rd, UDI_MCB(cb, udi_x_reset_req_cb_t));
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

static void
next_call(rdata_t *rd)
{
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
	udi_pio_trans(plan, rd->io, rd->regs, rd->soc->read, NULL, NULL);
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

/* ---- udi_x_clk and udi_x_reset providers --------------------------------------------- */

static void
child_channel_event_ind(udi_channel_event_cb_t *cb)
{
	chan_t *ch = UDI_GCB(cb)->context;

	if (cb->event == UDI_CHANNEL_CLOSED)
		enqueue(ch->rdata, UDI_GCB(cb), CLOSED, ch->child_ID);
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
		enqueue(ch->rdata, UDI_GCB(cb), ATTACH, ch->child_ID);
}

static void
clk_detach_req(udi_x_clk_attach_cb_t *cb)
{
	chan_t *ch = UDI_GCB(cb)->context;

	enqueue(ch->rdata, UDI_GCB(cb), DETACH, ch->child_ID);
}

static void
clk_req(udi_x_clk_req_cb_t *cb)
{
	chan_t *ch = UDI_GCB(cb)->context;
	rdata_t *rd = ch->rdata;

	if (rd->slot[ch->child_ID].out == MAX_REQ) {
		udi_x_clk_ack(cb, UDI_STAT_BUSY);
		return;
	}
	rd->slot[ch->child_ID].out++;
	enqueue(rd, UDI_GCB(cb), REQUEST, ch->child_ID);
}

static void
reset_attach_req(udi_x_reset_attach_cb_t *cb)
{
	chan_t *ch = UDI_GCB(cb)->context;

	if (cb->meta_version != UDI_X_RESET_VERSION) {
		cb->meta_version = UDI_X_RESET_VERSION;
		udi_x_reset_attach_ack(cb, UDI_STAT_ATTR_MISMATCH);
	} else
		enqueue(ch->rdata, UDI_GCB(cb), ATTACH, ch->child_ID);
}

static void
reset_detach_req(udi_x_reset_attach_cb_t *cb)
{
	chan_t *ch = UDI_GCB(cb)->context;

	enqueue(ch->rdata, UDI_GCB(cb), DETACH, ch->child_ID);
}

static void
reset_req(udi_x_reset_req_cb_t *cb)
{
	chan_t *ch = UDI_GCB(cb)->context;
	rdata_t *rd = ch->rdata;

	if (rd->slot[ch->child_ID].out == MAX_REQ) {
		udi_x_reset_ack(cb, UDI_STAT_BUSY);
		return;
	}
	rd->slot[ch->child_ID].out++;
	enqueue(rd, UDI_GCB(cb), REQUEST, ch->child_ID);
}

/* ---- bind, in the order of the functions ------------------------------------------- */

static void
bind_done(rdata_t *rd, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	if (st != UDI_OK)
		udi_debug_printf("sfprci: bind failed: %s\n", problem);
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

	(void)buf;
	(void)result;
	/* An absent block reads as all ones, and the first register of both has
	 * reserved bits. */
	if (st != UDI_OK || reg(rd, 0) == 0xFFFFFFFFUL)
		bind_done(rd, "no clock controller", UDI_STAT_CANNOT_BIND);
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
	udi_pio_trans(probed, rd->io, h, rd->soc->read, NULL, NULL);
}

static void
got_io(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->io = new_cb;
	udi_pio_map(regs_mapped, gcb, 0, 0, rd->soc->reg_size, reg_list, NELEM(reg_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_ring(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	rd->ring = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(rd->attr) : 0;
	udi_cb_alloc(got_io, gcb, CB_IO, UDI_NULL_CHANNEL);
}

static void
got_xtal(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	rd->xtal = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(rd->attr) : 0;
	if (rd->xtal < XTAL_MIN || rd->xtal > XTAL_MAX) {
		bind_done(rd, "no or an impossible clock frequency", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_instance_attr_get(got_ring, gcb, "prci_hfrosc_hz", 0, rd->attr,
			      sizeof rd->attr);
}

static void
got_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	if (type == UDI_ATTR_UBIT32 && UDI_ATTR32_GET(rd->attr) < rd->soc->reg_size) {
		bind_done(rd, "too few registers", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_instance_attr_get(got_xtal, gcb, "plat_clock_frequency", 0, rd->attr,
			      sizeof rd->attr);
}

static void
got_name(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	rd->soc = type == UDI_ATTR_STRING &&
		udi_strcmp((const char *)rd->attr, "sifive,fe310-g000-prci") == 0 ?
		&fe310 : &fu540;
	udi_instance_attr_get(got_size, gcb, "plat_reg0_size", 0, rd->attr,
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
	udi_instance_attr_get(got_name, UDI_GCB(cb), "compatible", 0, rd->attr,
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
	udi_ubit8_t n;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->next_child = 0;
		break;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		/* The consumer is gone, and so is what it held. */
		if (cb->child_ID < 2 * SLOTS)
			enqueue(rd, UDI_GCB(cb), RELEASE, cb->child_ID);
		else
			udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the children never change */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	if (!rd->running || rd->next_child == rd->soc->children) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	n = rd->next_child++;
	udi_strcpy(a[0].attr_name, "identifier");
	udi_strcpy((char *)a[0].attr_value, n < SLOTS ? "x_clk_slot" : "x_reset_slot");
	a[0].attr_length = (udi_ubit8_t)(udi_strlen((char *)a[0].attr_value) + 1);
	a[0].attr_type = UDI_ATTR_STRING;
	udi_strcpy(a[1].attr_name, "address_locator");
	a[1].attr_value[0] = (udi_ubit8_t)('0' + n % SLOTS);
	a[1].attr_value[1] = 0;
	a[1].attr_length = 2;
	a[1].attr_type = UDI_ATTR_STRING;
	udi_strcpy(a[2].attr_name, "x_res_slot");
	UDI_ATTR32_SET(a[2].attr_value, n % SLOTS);
	a[2].attr_length = 4;
	a[2].attr_type = UDI_ATTR_UBIT32;
	cb->attr_valid_length = 3;
	cb->child_ID = n;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, n < SLOTS ? OPS_CLK : OPS_RESET);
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
	rd->running = FALSE;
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
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_IO, 0, 0, S_WORDS * 4, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
