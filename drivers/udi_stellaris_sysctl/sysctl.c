/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_stellaris_sysctl/sysctl.c -- UDI driver for the System Control
 * block of the Stellaris LM3S microcontrollers: a provider of udi_x_clk and
 * udi_x_reset (0x091 drafts) for the clock gates, the software resets and the
 * rate of the system clock. See PROVENANCE.md. One region, strict C90.
 *
 * Each service has SLOTS children, one for each consumer. All calls go through
 * one queue. A call reads the registers, plans its changes, makes them one after
 * the other, reads the registers again and answers from that.
 *
 * The system clock is only reported: every other driver was told its rate at bind.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_X_CLK_VERSION	0x091
#define UDI_X_RESET_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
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
#define MAX_WRITES	UDI_X_RES_MAX_SPEC	/* a detach that lets go of all */

/* ---- the hardware ----------------------------------------------------------- */

/* A gate has the number of its bit, counted from bit 0 of RCGC0, and so has the
 * reset of the same unit in SRCR. Then comes the system clock. */
#define UNITS		96
#define N_ADC		16
#define N_PWM		20
#define N_HIB		6
#define N_EPHY		(64 + 30)
#define N_SYSCLK	UNITS

#define R_DID0		0x000
#define  DID0_FIXED	0x80000000UL	/* reserved */
#define R_DC1		0x010		/* the units that there are, */
#define  DC1_MINSYSDIV	12		/* and the least divisor, less 1 */
#define R_DC2		0x014
#define R_DC4		0x01C
#define R_SRCR0		0x040		/* 1: in reset */
#define R_RCC		0x060
#define  RCC_SYSDIV	23
#define  RCC_USESYSDIV	0x00400000UL
#define  RCC_USEPWMDIV	0x00100000UL
#define  RCC_PWMDIV	17
#define  RCC_BYPASS	0x00000800UL	/* no PLL */
#define  RCC_XTAL	6
#define  RCC_OSCSRC	4
#define R_RCC2		0x070		/* the same fields, but larger */
#define  RCC2_USE	0x80000000UL
#define R_RCGC0		0x100		/* 1: the clock runs */
#define REG_SIZE	0x10C

/* Bits of the three registers that are units in some part of the family. DC1 has
 * other things in the bits between. */
static const udi_ubit32_t units[3] = { 0x00110048UL, 0x070F5337UL, 0x500000FFUL };

#define PLL_HZ		200000000UL	/* 400 MHz, which are always halved */
#define IOSC_HZ		12000000UL	/* plus or minus 30% */

/* ---- PIO ------------------------------------------------------------------- */

/* Words of the scratch space */
#define S_REG		0	/* in: a register, */
#define S_KEEP		1	/* its bits that stay, */
#define S_SET		2	/* and those to set */
#define S_NOW		3	/* out: what it reads as then */
#define S_RCC		4	/* out: registers */
#define S_RCC2		5
#define S_RCGC		6
#define S_SRCR		9
#define S_DID0		12	/* out, PROBE */
#define S_DC		13
#define S_WORDS		16

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
/* the same with the register's offset in a CPU register */
#define IN_AT(r, at)	{ UDI_PIO_IN_IND + (r), B4, (at) }
#define OUT_AT(r, at)	{ UDI_PIO_OUT_IND + (r), B4, (at) }
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R6, B4, (r) }
#define SAVE(w, reg)	IN(R0, reg), STORE(w, R0)

#define L_READ		1
#define L_CHANGE	2
#define L_PROBE		3

static udi_pio_trans_t reg_list[] = {
	/* After a change these accesses are also the 3 clocks that a unit needs
	 * before its registers may be used. */
	LABEL(L_READ),
	SAVE(S_RCC, R_RCC), SAVE(S_RCC2, R_RCC2),
	SAVE(S_RCGC, R_RCGC0), SAVE(S_RCGC + 1, R_RCGC0 + 4), SAVE(S_RCGC + 2, R_RCGC0 + 8),
	SAVE(S_SRCR, R_SRCR0), SAVE(S_SRCR + 1, R_SRCR0 + 4), SAVE(S_SRCR + 2, R_SRCR0 + 8),
	ENDI(0),

	LABEL(L_CHANGE),
	LOAD(R1, S_REG), IN_AT(R0, R1),
	LOAD(R2, S_KEEP), { UDI_PIO_AND + R0, B4, R2 },
	LOAD(R2, S_SET), { UDI_PIO_OR + R0, B4, R2 },
	OUT_AT(R0, R1),
	IN_AT(R0, R1), STORE(S_NOW, R0),
	ENDI(0),

	LABEL(L_PROBE),
	SAVE(S_DID0, R_DID0), SAVE(S_DC, R_DC1), SAVE(S_DC + 1, R_DC2), SAVE(S_DC + 2, R_DC4),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;	/* the slot; resets come after clocks */
} chan_t;

/* One consumer */
typedef struct {
	udi_boolean_t	attached;
	udi_ubit8_t	count;			/* of its grant's entries */
	udi_ubit8_t	index[UDI_X_RES_MAX_SPEC];
	udi_ubit8_t	number[UDI_X_RES_MAX_SPEC];	/* the driver's */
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
	udi_ubit32_t	reg, keep, set;
} write_t;

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_bus_bind_cb_t *bus_cb;		/* NULL: not bound */
	udi_pio_handle_t regs;
	udi_ubit8_t	attr[4];
	udi_ubit32_t	present[3];		/* the units of this part */
	udi_ubit32_t	least;			/* DC1_MINSYSDIV */
	udi_boolean_t	running;
	udi_ubit8_t	next_child;		/* of the enumeration */
	udi_mgmt_cb_t	*unbind;

	slot_t		slot[2 * SLOTS];
	udi_ubit8_t	holds[2][UNITS];	/* of clocks, and of resets */

	call_t		q[QUEUE];
	udi_ubit8_t	q_first, q_n;

	/* The call in work */
	udi_boolean_t	busy;
	call_t		call;
	udi_status_t	status;
	udi_ubit8_t	entry;			/* of the consumer's grant */
	udi_boolean_t	taken;			/* by this request */
	write_t		w[MAX_WRITES];
	udi_ubit8_t	w_n, w_next;
	udi_cb_t	*io;			/* its scratch: S_xxx */
} rdata_t;

static void next_call(rdata_t *rd);
static void next_write(rdata_t *rd);

static udi_ubit32_t
word(rdata_t *rd, udi_ubit32_t w)
{
	return ((udi_ubit32_t *)rd->io->scratch)[w];
}

/* ---- rates --------------------------------------------------------------------- */

static udi_ubit32_t
sysclk(rdata_t *rd)
{
	/* The crystals that RCC can name, in Hz */
	static const udi_ubit32_t xtal[16] = {
		1000000, 1843200, 2000000, 2457600, 3579545, 3686400, 4000000, 4096000,
		4915200, 5000000, 5120000, 6000000, 6144000, 7372800, 8000000, 8192000
	};
	udi_ubit32_t rcc = word(rd, S_RCC), rcc2 = word(rd, S_RCC2), div, hz;
	udi_boolean_t use2 = (rcc2 & RCC2_USE) != 0;

	div = use2 ? rcc2 >> RCC_SYSDIV & 0x3F : rcc >> RCC_SYSDIV & 0xF;
	if (!((use2 ? rcc2 : rcc) & RCC_BYPASS)) {
		if (!use2 && div < rd->least)
			div = rd->least;
		return PLL_HZ / (div + 1);
	}
	switch (use2 ? rcc2 >> RCC_OSCSRC & 7 : rcc >> RCC_OSCSRC & 3) {
	case 0:
		hz = xtal[rcc >> RCC_XTAL & 0xF];
		break;
	case 1:
		hz = IOSC_HZ;
		break;
	case 2:
		hz = IOSC_HZ / 4;
		break;
	case 3:
		hz = 30000;
		break;
	case 7:
		hz = 32768;
		break;
	default:
		return 0;
	}
	return rcc & RCC_USESYSDIV ? hz / (div + 1) : hz;
}

/* 0: not known. These units have a clock of their own as well. */
static udi_ubit32_t
rate(rdata_t *rd, udi_ubit8_t n)
{
	udi_ubit32_t rcc = word(rd, S_RCC), shift;

	switch (n) {
	case N_ADC:
	case N_HIB:
	case N_EPHY:
		return 0;
	case N_PWM:
		if (!(rcc & RCC_USEPWMDIV))
			break;
		shift = (rcc >> RCC_PWMDIV & 7) + 1;
		return sysclk(rd) >> (shift > 6 ? 6 : shift);
	default:
		break;
	}
	return sysclk(rd);
}

/* The bit of a clock (0) or a reset (1) */
static udi_boolean_t
bit_of(rdata_t *rd, udi_ubit8_t is_reset, udi_ubit8_t n)
{
	if (n >= UNITS)
		return !is_reset;		/* the system clock runs */
	return word(rd, (is_reset ? S_SRCR : S_RCGC) + n / 32U) >> n % 32 & 1;
}

/* ---- what a call changes --------------------------------------------------------- */

static void
add_write(rdata_t *rd, udi_ubit8_t is_reset, udi_ubit8_t n, udi_boolean_t set)
{
	write_t *w = &rd->w[rd->w_n++];
	udi_ubit32_t bit = 1UL << n % 32;

	udi_assert(rd->w_n <= MAX_WRITES);
	w->reg = (is_reset ? R_SRCR0 : R_RCGC0) + n / 32U * 4;
	w->keep = ~bit;
	w->set = set ? bit : 0;
}

/* The consumer of a slot lets go of an entry, and if it was the last one the
 * clock stops or the unit goes into reset. */
static void
let_go(rdata_t *rd, udi_ubit8_t slot, udi_ubit8_t entry)
{
	slot_t *s = &rd->slot[slot];
	udi_ubit8_t n = s->number[entry], is_reset = slot >= SLOTS;

	if (!(s->held & 1U << entry))
		return;
	s->held &= (udi_ubit8_t)~(1U << entry);
	if (--rd->holds[is_reset][n] == 0)
		add_write(rd, is_reset, n, is_reset);
}

static void
hold(rdata_t *rd, udi_ubit8_t slot, udi_ubit8_t entry)
{
	slot_t *s = &rd->slot[slot];
	udi_ubit8_t n = s->number[entry], is_reset = slot >= SLOTS;

	if (!(s->held & 1U << entry)) {
		s->held |= (udi_ubit8_t)(1U << entry);
		rd->taken = TRUE;
		rd->holds[is_reset][n]++;
	}
	if (bit_of(rd, is_reset, n) == is_reset)
		add_write(rd, is_reset, n, !is_reset);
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
		if (spec[i].ncells != 1 || spec[i].index == 0xFF || n > N_SYSCLK ||
		    (n == N_SYSCLK ? slot >= SLOTS : !(rd->present[n / 32] >> n % 32 & 1)))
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
	if (cb->flags != 0 || (cb->op != UDI_X_CLK_OP_ENABLE &&
	    cb->op != UDI_X_CLK_OP_DISABLE && cb->op != UDI_X_CLK_OP_GET_RATE))
		return UDI_STAT_NOT_SUPPORTED;
	if (!find_entry(rd, cb->index))
		return UDI_STAT_NOT_UNDERSTOOD;
	if (rd->slot[rd->call.slot].number[rd->entry] == N_SYSCLK)
		return UDI_OK;			/* it always runs */
	if (cb->op == UDI_X_CLK_OP_ENABLE)
		hold(rd, rd->call.slot, rd->entry);
	else if (cb->op == UDI_X_CLK_OP_DISABLE)
		let_go(rd, rd->call.slot, rd->entry);
	return UDI_OK;
}

static udi_status_t
plan_reset(rdata_t *rd, udi_x_reset_req_cb_t *cb)
{
	if (cb->op != UDI_X_RESET_OP_ASSERT && cb->op != UDI_X_RESET_OP_DEASSERT &&
	    cb->op != UDI_X_RESET_OP_STATUS)
		return UDI_STAT_NOT_SUPPORTED;
	if (!find_entry(rd, cb->index))
		return UDI_STAT_NOT_UNDERSTOOD;
	if (cb->op == UDI_X_RESET_OP_DEASSERT)
		hold(rd, rd->call.slot, rd->entry);
	else if (cb->op == UDI_X_RESET_OP_ASSERT)
		let_go(rd, rd->call.slot, rd->entry);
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
				cr->state = bit_of(rd, 0, n);
				cr->rate = rate(rd, n);
			}
			udi_x_clk_ack(cr, rd->status);
		} else {
			rr = UDI_MCB(gcb, udi_x_reset_req_cb_t);
			if (rd->status == UDI_OK)
				rr->state = bit_of(rd, 1, n);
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

/* A register did not take a change. A request gives back what it has taken. The
 * others go on: each of their changes is for another unit. */
static void
give_up(rdata_t *rd)
{
	udi_debug_printf("lm3s_sysctl: register %x is %x\n",
			 (unsigned)rd->w[rd->w_next].reg, (unsigned)word(rd, S_NOW));
	rd->status = UDI_STAT_HW_PROBLEM;
	rd->w_next++;
	if (rd->taken) {
		rd->taken = FALSE;
		let_go(rd, rd->call.slot, rd->entry);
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
	if (st != UDI_OK || (word(rd, S_NOW) & ~w->keep) != w->set) {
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
	udi_ubit32_t *s = rd->io->scratch;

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
		if (st != UDI_OK || word(rd, S_RCC) == 0xFFFFFFFFUL)
			rd->status = UDI_STAT_HW_PROBLEM;	/* it is gone */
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
		udi_debug_printf("lm3s_sysctl: bind failed: %s\n", problem);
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
	udi_ubit32_t any = 0;
	unsigned int i;

	(void)buf;
	(void)result;
	/* An absent block reads as all ones. */
	if (st != UDI_OK || (word(rd, S_DID0) & DID0_FIXED)) {
		bind_done(rd, "no system control", UDI_STAT_CANNOT_BIND);
		return;
	}
	for (i = 0; i < 3; i++)
		any |= rd->present[i] = word(rd, S_DC + i) & units[i];
	rd->least = word(rd, S_DC) >> DC1_MINSYSDIV & 0xF;
	if (any == 0)
		bind_done(rd, "a part without units", UDI_STAT_CANNOT_BIND);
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
	udi_pio_trans(probed, rd->io, h, L_PROBE, NULL, NULL);
}

static void
got_io(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->io = new_cb;
	udi_pio_map(regs_mapped, gcb, 0, 0, REG_SIZE, reg_list, NELEM(reg_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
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
	udi_cb_alloc(got_io, gcb, CB_IO, UDI_NULL_CHANNEL);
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
	if (!rd->running || rd->next_child == 2 * SLOTS) {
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
