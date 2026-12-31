/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_aspeed_gpio/aspeed_gpio.c -- UDI driver for the parallel GPIO
 * controllers of ASPEED's AST2400, AST2500, AST2600 and AST1030. A udi_gio
 * provider with the shared GPIO operations (common/gpio/gpio_gio.h) and events
 * for edges (aspeed_gpio_gio.h). See PROVENANCE.md. One region, strict C90.
 *
 * Every request is one PIO transaction, with its parameters in the scratch
 * space of its own control block. The environment runs the transactions of a
 * serialization domain one after the other, so a read-modify-write cannot be
 * interrupted and the driver needs no queue.
 *
 * The interrupt preprocessing uses another handle in the same domain, as both
 * write the enable registers. It masks all pins, clears their interrupts, and
 * leaves these and the levels in the event buffer. So a few quick edges cannot
 * use up the control blocks of the bridge, which then would drop what it cannot
 * pass on. The region unmasks the pins (L_COLLECT) and compares their levels
 * with those: it is not known whether the controller notes an edge of a masked
 * pin, and QEMU's does not. SET_EDGES may come between the two and unmask its
 * pin early. That can cause another interrupt before the region has served the
 * first, and report an edge twice.
 *
 * The pins belong to the board: neither bind nor unbind changes any.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_PLATFORM_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_platform.h>
#include "../common/gpio/gpio_gio.h"
#include "aspeed_gpio_gio.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2
#define OPS_INTR	3

#define CB_BUS_BIND	1
#define CB_GIO_XFER	2
#define CB_GIO_EVENT	3
#define CB_INTR_ATTACH	4
#define CB_INTR_EVENT	5
#define CB_INTR_DETACH	6
#define CB_GIO_BIND	7

#define BANKS		8		/* of 32 pins each, at most */
#define INTR_CBS	4		/* one is in use, or two if an edge follows at once, */
					/* and more if SET_EDGES come in between */

/* Registers of 32 bits with a bit per pin. Each bank has two blocks: */
#define DATA		0x00		/* read: the pins, write: the latch for outputs */
#define DIR		0x04		/* 1: output */

#define ENABLE		0x00		/* 1: interrupt enabled */
#define TYPE0		0x04		/* 1: rising edge, 0: falling edge */
#define TYPE1		0x08		/* 1: levels, not edges */
#define TYPE2		0x0C		/* 1: both edges, whatever the others say */
#define STATUS		0x10		/* write 1 to clear */
/* and one that reads the latch: */
#define LATCH(bank)	(0xC0 + 4 * (bank))

/* Where the blocks are. */
#define EACH_BANK_OF_2(M)	M(0, 0x000, 0x008) M(1, 0x020, 0x028)
#define EACH_BANK_OF_6(M)	EACH_BANK_OF_2(M) M(2, 0x070, 0x098) M(3, 0x078, 0x0E8) \
				M(4, 0x080, 0x118) M(5, 0x088, 0x148)
#define EACH_BANK_OF_7(M)	EACH_BANK_OF_6(M) M(6, 0x1E0, 0x178)
#define EACH_BANK_OF_8(M)	EACH_BANK_OF_7(M) M(7, 0x1E8, 0x1A8)
#define REG_SIZE	0x1F0

typedef struct {
	udi_ubit16_t	data;
	udi_ubit16_t	intr;
} bank_t;
#define BANK_ENTRY(n, data, intr)	{ data, intr },
static const bank_t bank_regs[BANKS] = { EACH_BANK_OF_8(BANK_ENTRY) };

/* ---- the chips ------------------------------------------------------------------ */

typedef struct {
	const char	*name;		/* in the device tree */
	udi_ubit8_t	pins;		/* the last one is pins - 1 */
	udi_boolean_t	by_pins;	/* the name does not tell which controller it is */
	udi_ubit8_t	banks;
	udi_ubit32_t	in[BANKS];	/* pins that can be inputs, */
	udi_ubit32_t	out[BANKS];	/* and outputs */
} chip_t;

#define ALL	0xFFFFFFFFUL
static const chip_t chips[] = {
	/* W and X are only inputs, Z, AA and AB only outputs. */
	{ "aspeed,ast2400-gpio", 220, FALSE, 7,
	  { ALL, ALL, ALL, ALL, ALL, ALL, 0x0000000FUL },
	  { ALL, ALL, ALL, ALL, ALL, 0x0000FFFFUL, 0x0FFFFF0FUL } },
	/* W and X again */
	{ "aspeed,ast2500-gpio", 232, FALSE, 8,
	  { ALL, ALL, ALL, ALL, ALL, ALL, 0x0FFFFFFFUL, 0x000000FFUL },
	  { ALL, ALL, ALL, ALL, ALL, 0x0000FFFFUL, 0x0FFFFFFFUL, 0x000000FFUL } },
	/* T and U are only inputs. */
	{ "aspeed,ast2600-gpio", 208, TRUE, 7,
	  { ALL, ALL, ALL, ALL, ALL, ALL, 0x0000FFFFUL },
	  { ALL, ALL, ALL, ALL, 0x00FFFFFFUL, 0xFFFFFF00UL, 0x0000FFFFUL } },
	/* 1.8 V */
	{ "aspeed,ast2600-gpio", 36, TRUE, 2,
	  { ALL, 0x0000000FUL }, { ALL, 0x0000000FUL } },
	/* T and U again. M, Q, R and S have gaps. */
	{ "aspeed,ast1030-gpio", 168, FALSE, 6,
	  { ALL, ALL, ALL, 0xFFFFFF3FUL, 0xFF060C1FUL, 0x000000FFUL },
	  { ALL, ALL, ALL, 0xFFFFFF3FUL, 0x00060C1FUL, 0 } }
};

/* ---- PIO ------------------------------------------------------------------- */

/* Words of the scratch space, for each transaction. */
#define S_REG		0	/* L_READ: a register, then what was read */
#define S_BLOCK		0	/* L_WRITE, L_OUTPUT, L_INPUT: the bank's first block. */
				/* L_EDGES: its second */
#define S_KEEP		1	/* the other pins */
#define S_BIT		2	/* these */
#define S_LATCH		3	/* L_WRITE, L_OUTPUT: the latch's register */
#define S_LEVELS	4	/* and the new levels */
#define S_RISING	3	/* L_EDGES: the pin's bit or 0 for TYPE0, */
#define S_BOTH		4	/* TYPE2 */
#define S_ENABLE	5	/* and ENABLE */
#define S_BANKS		0	/* L_QUIET, L_COLLECT: a bit for each bank that is meant */
#define S_LEVEL(bank)	(1 + (bank))		/* L_COLLECT: pins to unmask, then the levels */
#define S_AGAIN(bank)	(1 + BANKS + (bank))	/* and pins with another interrupt */
#define S_WORDS		(1 + 2 * BANKS)
/* Words of the event buffer. */
#define E_STATUS(bank)	(bank)			/* pins with an interrupt */
#define E_LEVEL(bank)	(BANKS + (bank))	/* the levels after that */
#define E_WORDS		(2 * BANKS)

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
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define AND(r, by)	{ UDI_PIO_AND + (r), B4, (by) }
#define OR(r, by)	{ UDI_PIO_OR + (r), B4, (by) }
#define XOR(r, by)	{ UDI_PIO_XOR + (r), B4, (by) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define ALL_ONES(r)	IMM(r, 0), ADDI(r, 0xFFFF)		/* -1 */
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* the same with the register's offset in a CPU register */
#define IN_AT(r, at)	{ UDI_PIO_IN_IND + (r), B4, (at) }
#define OUT_AT(r, at)	{ UDI_PIO_OUT_IND + (r), B4, (at) }
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R6, B4, (r) }
#define NOTE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_BUF + R6, B4, (r) }
/* Of the bits of the register at R0, keep those in R2 and set those in word w. */
#define CHANGE(w)	IN_AT(R1, R0), AND(R1, R2), LOAD(R3, w), OR(R1, R3), OUT_AT(R1, R0)
/* The answer is 1 if the bits in R4 of the register at a are not as in word w.
 * The controller ignores writes to pins that are not the CPU's. */
#define VERIFY(a, w)	IN_AT(R1, a), LOAD(R3, w), XOR(R1, R3), AND(R1, R4), \
			SKIPZ(R1), ENDI(1)
/* Go on at the label unless R0 has the bank's bit. */
#define IF_BANK(n, label)	IMM(R1, 1 << (n)), AND(R1, R0), SKIPNZ(R1), BR(label)

#define L_READ		1
#define L_WRITE		2
#define L_OUTPUT	3
#define L_INPUT		4
#define L_EDGES		5
#define L_QUIET		6
#define L_COLLECT	7		/* the last one that UDI allows */

#define QUIET(n, data, intr) \
	IF_BANK(n, 20 + (n)), OUT(R2, (intr) + ENABLE), OUT(R3, (intr) + STATUS), LABEL(20 + (n)),

#define COLLECT(n, data, intr) \
	IF_BANK(n, 30 + (n)), LOAD(R2, S_LEVEL(n)), OUT(R2, (intr) + ENABLE), \
	IN(R2, (data) + DATA), STORE(S_LEVEL(n), R2), \
	IN(R2, (intr) + STATUS), STORE(S_AGAIN(n), R2), \
	LABEL(30 + (n)),

static udi_pio_trans_t reg_list[] = {
	LABEL(L_READ),
	LOAD(R0, S_REG), IN_AT(R1, R0), STORE(S_REG, R1),
	ENDI(0),

	/* DATA would give the levels of the inputs, so what is kept comes from the
	 * latch. */
	LABEL(L_WRITE),
	LOAD(R2, S_KEEP), LOAD(R4, S_BIT), LOAD(R5, S_LATCH), LOAD(R0, S_BLOCK),
	IN_AT(R1, R5), AND(R1, R2), LOAD(R3, S_LEVELS), OR(R1, R3), OUT_AT(R1, R0),
	VERIFY(R5, S_LEVELS),
	ENDI(0),

	/* The latch comes first, so that the pin starts with its level. QEMU's
	 * model passes the latch on only if it is written while the pin is an
	 * output. For that it is written again, which changes nothing on a chip. */
	LABEL(L_OUTPUT),
	LOAD(R2, S_KEEP), LOAD(R4, S_BIT), LOAD(R5, S_LATCH), LOAD(R0, S_BLOCK),
	IN_AT(R7, R5), AND(R7, R2), LOAD(R3, S_LEVELS), OR(R7, R3), OUT_AT(R7, R0),
	ADDI(R0, DIR), CHANGE(S_BIT), VERIFY(R0, S_BIT),
	LOAD(R0, S_BLOCK), OUT_AT(R7, R0), VERIFY(R5, S_LEVELS),
	ENDI(0),

	LABEL(L_INPUT),
	LOAD(R2, S_KEEP), LOAD(R4, S_BIT), LOAD(R0, S_BLOCK), ADDI(R0, DIR),
	IN_AT(R1, R0), AND(R1, R2), OUT_AT(R1, R0),
	IN_AT(R1, R0), AND(R1, R4), SKIPZ(R1), ENDI(1),
	ENDI(0),

	/* Masked while its kind changes, and whatever that change caused is
	 * cleared. */
	LABEL(L_EDGES),
	LOAD(R2, S_KEEP), LOAD(R4, S_BIT), LOAD(R0, S_BLOCK),
	IN_AT(R1, R0), AND(R1, R2), OUT_AT(R1, R0),
	ADDI(R0, TYPE0 - ENABLE), CHANGE(S_RISING),
	ADDI(R0, TYPE1 - TYPE0), IN_AT(R1, R0), AND(R1, R2), OUT_AT(R1, R0),
	ADDI(R0, TYPE2 - TYPE1), CHANGE(S_BOTH),
	ADDI(R0, STATUS - TYPE2), OUT_AT(R4, R0),
	LOAD(R0, S_BLOCK), CHANGE(S_ENABLE), VERIFY(R0, S_ENABLE),
	ENDI(0),

	LABEL(L_QUIET),
	LOAD(R0, S_BANKS), IMM(R2, 0), ALL_ONES(R3),
	EACH_BANK_OF_8(QUIET)
	ENDI(0),

	/* First unmask, then read the level: an edge between the two is seen twice
	 * and not missed. If its interrupt is there, the edge is left to that. */
	LABEL(L_COLLECT),
	LOAD(R0, S_BANKS),
	EACH_BANK_OF_8(COLLECT)
	ENDI(0)
};

/* Interrupt preprocessing. Registers of banks that a chip does not have are not
 * touched, so there is a list for each number of banks. */
#define FIND(n, data, intr) \
	IN(R0, (intr) + STATUS), IN(R1, (intr) + ENABLE), AND(R0, R1), \
	SKIPZ(R0), BR(10),
#define MASK(n, data, intr) \
	OUT(R7, (intr) + ENABLE),
#define TAKE(n, data, intr) \
	IN(R0, (intr) + STATUS), NOTE(E_STATUS(n), R0), OUT(R0, (intr) + STATUS), \
	IN(R0, (data) + DATA), NOTE(E_LEVEL(n), R0),
#define DROP(n, data, intr) \
	IN(R0, (intr) + STATUS), OUT(R0, (intr) + STATUS),
/* Label 3 is for an interrupt without a control block and a buffer. The events
 * before it are not served yet then, and their L_COLLECT unmasks the pins and
 * finds those that have another level. */
#define INTR_LIST(name, EACH_BANK) \
static udi_pio_trans_t name[] = { \
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),			/* 0: arming */ \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 }, \
	ENDI(0), \
	LABEL(3), IMM(R5, 0), BR(9), \
	LABEL(1), LABEL(2), IMM(R5, 1), \
	LABEL(9), IMM(R7, 0), \
	EACH_BANK(FIND) \
	IMM(R0, UDI_INTR_UNCLAIMED), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R7, UDI_PIO_1BYTE, R0 }, \
	ENDI(0), \
	LABEL(10), \
	EACH_BANK(MASK) \
	SKIPNZ(R5), BR(11), \
	EACH_BANK(TAKE) \
	ENDI(0), \
	LABEL(11), \
	EACH_BANK(DROP) \
	ENDI(0) \
}
INTR_LIST(intr_list_2, EACH_BANK_OF_2);
INTR_LIST(intr_list_6, EACH_BANK_OF_6);
INTR_LIST(intr_list_7, EACH_BANK_OF_7);
INTR_LIST(intr_list_8, EACH_BANK_OF_8);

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
	const chip_t	*chip;
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;		/* until the bridge takes it over */
	udi_channel_t	intr_channel;
	udi_buf_path_t	path;			/* for the event buffers */
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_intr_cbs;
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	udi_ubit8_t	n_name;			/* the "compatible" being looked at */
	udi_boolean_t	running;

	udi_boolean_t	child_bound;
	udi_ubit32_t	busy;			/* requests in the environment */
	udi_gio_bind_cb_t *child_unbind;	/* waits for them and the event */
	udi_gio_event_cb_t *event_cb;		/* NULL: the client has it */
	udi_ubit32_t	rising[BANKS];		/* pins whose edges the client wants */
	udi_ubit32_t	falling[BANKS];
	udi_ubit32_t	edges[BANKS];		/* pins with one to report */
	udi_ubit8_t	last;			/* pin of the last event */
	udi_ubit32_t	n_intr;
	udi_mgmt_cb_t	*unbind;
} rdata_t;

static udi_ubit32_t
all_banks(const rdata_t *rd)
{
	return (1UL << rd->chip->banks) - 1;
}

static void
stop_watching(rdata_t *rd)
{
	udi_ubit8_t i;

	for (i = 0; i < BANKS; i++)
		rd->rising[i] = rd->falling[i] = rd->edges[i] = 0;
}

/* ---- the client's unbind --------------------------------------------------------- */

static void
quiet(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	(void)buf;
	(void)st;
	(void)result;
	udi_gio_unbind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t));
}

static void
finish_unbind(rdata_t *rd)
{
	udi_gio_bind_cb_t *cb = rd->child_unbind;

	if (cb == NULL || rd->busy != 0 || rd->event_cb == NULL)
		return;
	rd->child_unbind = NULL;
	udi_cb_free(UDI_GCB(rd->event_cb));
	rd->event_cb = NULL;
	((udi_ubit32_t *)UDI_GCB(cb)->scratch)[S_BANKS] = all_banks(rd);
	udi_pio_trans(quiet, UDI_GCB(cb), rd->regs, L_QUIET, NULL, NULL);
}

/* ---- events ------------------------------------------------------------------------ */

static void
send_event(rdata_t *rd)
{
	udi_gio_event_cb_t *cb = rd->event_cb;
	udi_ubit32_t i, pin;

	if (cb == NULL)
		return;
	/* In turn, so that a busy pin does not hide the others. */
	for (i = 1; i <= rd->chip->pins; i++) {
		pin = (rd->last + i) % rd->chip->pins;
		if (rd->edges[pin / 32] >> pin % 32 & 1) {
			rd->edges[pin / 32] &= ~(1UL << pin % 32);
			rd->last = (udi_ubit8_t)pin;
			rd->event_cb = NULL;
			cb->event_code = (udi_ubit8_t)pin;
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
	finish_unbind(rd);
}

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
collected(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_intr_event_cb_t *cb = UDI_MCB(gcb, udi_intr_event_cb_t);
	const udi_ubit32_t *s = gcb->scratch;
	udi_ubit32_t noted[E_WORDS], edges, level, moved;
	udi_ubit8_t i;

	(void)buf;
	(void)result;
	udi_buf_read(cb->event_buf, 0, sizeof noted, noted);
	for (i = 0; i < rd->chip->banks; i++) {
		edges = noted[E_STATUS(i)] & (rd->rising[i] | rd->falling[i]);
		/* After a failed access the pins stay masked. SET_EDGES fails then
		 * too, or makes them work again. */
		if (st == UDI_OK && s[S_BANKS] >> i & 1) {
			level = s[S_LEVEL(i)];
			moved = (level ^ noted[E_LEVEL(i)]) & ~s[S_AGAIN(i)];
			edges |= moved & level & rd->rising[i];
			edges |= moved & ~level & rd->falling[i];
		}
		rd->edges[i] |= edges;
	}
	send_event(rd);
	udi_intr_event_rdy(cb);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit32_t *s = UDI_GCB(cb)->scratch;
	udi_ubit8_t i;

	(void)flags;
	rd->n_intr++;
	s[S_BANKS] = 0;
	for (i = 0; i < rd->chip->banks; i++) {
		s[S_LEVEL(i)] = rd->rising[i] | rd->falling[i];
		if (s[S_LEVEL(i)] != 0)
			s[S_BANKS] |= 1UL << i;
	}
	/* Without a client the mask stays. With one, its unbind waits for this
	 * transaction, because its own comes after it. */
	if (s[S_BANKS] == 0)
		udi_intr_event_rdy(cb);
	else
		udi_pio_trans(collected, UDI_GCB(cb), rd->regs, L_COLLECT, NULL, NULL);
}

/* ---- requests ------------------------------------------------------------------ */

/* The last thing done with a request. Nothing may follow it. */
static void
answer(udi_gio_xfer_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
	rd->busy--;
	finish_unbind(rd);
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);

	cb->data_buf = buf;
	answer(cb, UDI_OK);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t n = params->offset_lo, value = *(udi_ubit32_t *)gcb->scratch;
	udi_ubit8_t *bytes = gcb->scratch, i;

	(void)buf;
	if (st != UDI_OK || result != 0) {
		if (cb->op == ASPEED_GPIO_GIO_OP_SET_EDGES) {
			rd->rising[n / 32] &= ~(1UL << n % 32);
			rd->falling[n / 32] &= ~(1UL << n % 32);
		}
		answer(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	switch (cb->op) {
	case GPIO_GIO_OP_LEVELS:
		value &= rd->chip->in[n] | rd->chip->out[n];
		break;
	case GPIO_GIO_OP_FUNCTION:
		/* DIR need not say so for a pin that has no choice. */
		if (!(rd->chip->out[n / 32] >> n % 32 & 1))
			value = GPIO_GIO_INPUT;
		else if (!(rd->chip->in[n / 32] >> n % 32 & 1) || (value >> n % 32 & 1))
			value = GPIO_GIO_OUTPUT;
		else
			value = GPIO_GIO_INPUT;
		break;
	default:
		answer(cb, UDI_OK);
		return;
	}
	for (i = 0; i < 4; i++)
		bytes[i] = (udi_ubit8_t)(value >> 8 * i);
	udi_buf_write(copied, gcb, bytes, 4, cb->data_buf, 0, 4, UDI_NULL_BUF_PATH);
}

static udi_ubit32_t
le32(const udi_ubit8_t *p)
{
	return (udi_ubit32_t)p[0] | (udi_ubit32_t)p[1] << 8 |
	       (udi_ubit32_t)p[2] << 16 | (udi_ubit32_t)p[3] << 24;
}

/* Turn a request into a trans list and its scratch words. */
static udi_status_t
prepare(rdata_t *rd, udi_gio_xfer_cb_t *cb, udi_index_t *label)
{
	const chip_t *chip = rd->chip;
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t *s = UDI_GCB(cb)->scratch;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_ubit32_t n = params->offset_lo, arg = params->offset_hi, bank, bit;
	udi_ubit8_t bytes[8];

	switch (cb->op) {
	case GPIO_GIO_OP_LEVELS:
		if (n >= chip->banks || arg != 0 || len != 4)
			return UDI_STAT_NOT_UNDERSTOOD;
		s[S_REG] = (udi_ubit32_t)bank_regs[n].data + DATA;
		*label = L_READ;
		return UDI_OK;
	case GPIO_GIO_OP_WRITE:
		if (n >= chip->banks || arg != 0 || len != 8)
			return UDI_STAT_NOT_UNDERSTOOD;
		udi_buf_read(cb->data_buf, 0, 8, bytes);
		if ((le32(bytes) & ~(chip->in[n] | chip->out[n])) != 0)
			return UDI_STAT_NOT_UNDERSTOOD;
		s[S_BLOCK] = bank_regs[n].data;
		s[S_LATCH] = LATCH(n);
		s[S_BIT] = le32(bytes) & chip->out[n];
		s[S_KEEP] = ~s[S_BIT];
		s[S_LEVELS] = s[S_BIT] & le32(bytes + 4);
		*label = L_WRITE;
		return UDI_OK;
	case GPIO_GIO_OP_FUNCTION:
	case GPIO_GIO_OP_SET_FUNCTION:
	case ASPEED_GPIO_GIO_OP_SET_EDGES:
		break;
	default:
		return UDI_STAT_NOT_SUPPORTED;
	}

	/* The operations on one pin. */
	if (n >= chip->pins)
		return UDI_STAT_NOT_UNDERSTOOD;
	bank = n / 32;
	bit = 1UL << n % 32;
	if (((chip->in[bank] | chip->out[bank]) & bit) == 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (cb->op == GPIO_GIO_OP_FUNCTION) {
		if (arg != 0 || len != 4)
			return UDI_STAT_NOT_UNDERSTOOD;
		s[S_REG] = (udi_ubit32_t)bank_regs[bank].data + DIR;
		*label = L_READ;
		return UDI_OK;
	}
	if (len != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	s[S_BIT] = bit;
	s[S_KEEP] = ~bit;
	if (cb->op == GPIO_GIO_OP_SET_FUNCTION) {
		s[S_BLOCK] = bank_regs[bank].data;
		s[S_LATCH] = LATCH(bank);
		s[S_LEVELS] = arg & GPIO_GIO_HIGH ? bit : 0;
		*label = arg == GPIO_GIO_INPUT ? L_INPUT : L_OUTPUT;
		if (arg == GPIO_GIO_INPUT)
			return chip->in[bank] & bit ? UDI_OK : UDI_STAT_NOT_UNDERSTOOD;
		if ((arg & ~(udi_ubit32_t)GPIO_GIO_HIGH) != GPIO_GIO_OUTPUT)
			return UDI_STAT_NOT_UNDERSTOOD;
		return chip->out[bank] & bit ? UDI_OK : UDI_STAT_NOT_UNDERSTOOD;
	}
	if (!rd->intr_attached)
		return UDI_STAT_NOT_SUPPORTED;
	if ((arg & ~(udi_ubit32_t)(ASPEED_GPIO_GIO_RISING | ASPEED_GPIO_GIO_FALLING)) != 0 ||
	    (chip->in[bank] & bit) == 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	s[S_BLOCK] = bank_regs[bank].intr;
	s[S_RISING] = arg & ASPEED_GPIO_GIO_RISING ? bit : 0;
	s[S_BOTH] = arg == (ASPEED_GPIO_GIO_RISING | ASPEED_GPIO_GIO_FALLING) ? bit : 0;
	s[S_ENABLE] = arg != 0 ? bit : 0;
	/* Before the registers change, so that no new edge is missed. */
	rd->edges[bank] &= ~bit;
	rd->rising[bank] = (rd->rising[bank] & ~bit) | s[S_RISING];
	rd->falling[bank] = (rd->falling[bank] & ~bit) |
			    (arg & ASPEED_GPIO_GIO_FALLING ? bit : 0);
	*label = L_EDGES;
	return UDI_OK;
}

/* ---- udi_gio provider ------------------------------------------------------------ */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	new_cb->context = gcb->context;
	rd->event_cb = UDI_MCB(new_cb, udi_gio_event_cb_t);
	udi_gio_bind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t), rd->chip->pins, 0, UDI_OK);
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
	udi_cb_alloc(got_event_cb, UDI_GCB(cb), CB_GIO_EVENT, UDI_GCB(cb)->channel);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->child_bound = FALSE;
	stop_watching(rd);
	rd->child_unbind = cb;
	finish_unbind(rd);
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
		udi_debug_printf("udi_aspeed_gpio: bind failed: %s\n", problem);
	else
		udi_debug_printf("udi_aspeed_gpio: %s with %u pins, %s\n",
				 rd->chip->name, (unsigned)rd->chip->pins,
				 rd->intr_attached ? "with interrupt" : "no interrupt");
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
	rd->path = UDI_NULL_BUF_PATH;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void got_intr_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
got_event_buf(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;
	udi_intr_event_cb_t *cb = UDI_MCB(gcb, udi_intr_event_cb_t);

	cb->event_buf = buf;
	udi_intr_event_rdy(cb);
	if (++rd->n_intr_cbs < INTR_CBS)
		udi_cb_alloc(got_intr_cb, UDI_GCB(rd->bus_cb), CB_INTR_EVENT, rd->intr_channel);
	else
		bind_done(rd, NULL, UDI_OK);
}

static void
got_intr_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	static const udi_ubit32_t nothing[E_WORDS] = { 0 };

	/* The bridge frees the buffer with the control block. */
	new_cb->context = gcb->context;
	UDI_BUF_ALLOC(got_event_buf, new_cb, nothing, sizeof nothing,
		      ((rdata_t *)gcb->context)->path);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	udi_cb_alloc(got_intr_cb, gcb, CB_INTR_EVENT, rd->intr_channel);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (st != UDI_OK) {
		rd->intr_regs = cb->preprocessing_handle;	/* still ours */
		udi_cb_free(UDI_GCB(cb));
		bind_done(rd, "no interrupt", st);
		return;
	}
	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = TRUE;
	udi_buf_path_alloc(got_path, UDI_GCB(rd->bus_cb));
}

static void
got_attach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	/* Not INTR_CBS: the bridge may lose the control block with which it runs
	 * out of them, and would then wait for that one forever. */
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->intr_regs;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_intr_attach_req(a);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->intr_channel = channel;
	udi_cb_alloc(got_attach_cb, gcb, CB_INTR_ATTACH, gcb->channel);
}

static void
intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_done(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->intr_regs = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, rd);
}

static void
got_nirq(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	udi_pio_trans_t *list;
	udi_ubit16_t n;

	(void)length;
	if (type != UDI_ATTR_UBIT32 || UDI_ATTR32_GET(rd->attr) == 0) {
		bind_done(rd, NULL, UDI_OK);		/* pins without edges */
		return;
	}
	switch (rd->chip->banks) {
	case 2:
		list = intr_list_2;
		n = NELEM(intr_list_2);
		break;
	case 6:
		list = intr_list_6;
		n = NELEM(intr_list_6);
		break;
	case 7:
		list = intr_list_7;
		n = NELEM(intr_list_7);
		break;
	default:
		list = intr_list_8;
		n = NELEM(intr_list_8);
	}
	/* in the domain of reg_list, see above */
	udi_pio_map(intr_mapped, gcb, 0, 0, REG_SIZE, list, n,
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
bind_quiet(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	(void)result;
	if (st != UDI_OK) {
		bind_done(rd, "access failed", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_instance_attr_get(got_nirq, gcb, UDI_X_PLAT_A_NIRQ, 0, rd->attr, sizeof rd->attr);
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
	((udi_ubit32_t *)gcb->scratch)[S_BANKS] = all_banks(rd);
	udi_pio_trans(bind_quiet, gcb, h, L_QUIET, NULL, NULL);
}

/* The controller has no register that identifies it. */
static void
got_pins(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	const char *name = rd->chip->name;
	udi_ubit32_t pins = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(rd->attr) : 0;
	udi_ubit8_t i;

	(void)length;
	if (type == UDI_ATTR_UBIT32 || rd->chip->by_pins) {
		for (i = 0; i < NELEM(chips); i++)
			if (chips[i].pins == pins && udi_strcmp(chips[i].name, name) == 0)
				break;
		if (i == NELEM(chips)) {
			bind_done(rd, "no such number of pins", UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->chip = &chips[i];
	}
	udi_pio_map(regs_mapped, gcb, 0, 0, REG_SIZE, reg_list, NELEM(reg_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

/* The names of the device, the most specific first. */
static void
got_name(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	char name[sizeof "compatible1"];
	udi_ubit8_t i;

	(void)length;
	for (i = 0; type == UDI_ATTR_STRING && i < NELEM(chips); i++)
		if (udi_strcmp((char *)rd->attr, chips[i].name) == 0) {
			rd->chip = &chips[i];
			udi_instance_attr_get(got_pins, gcb, "gpio_ngpios", 0, rd->attr,
					      sizeof rd->attr);
			return;
		}
	if (++rd->n_name == UDI_X_PLAT_MAX_COMPATIBLE) {
		bind_done(rd, "unknown chip", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_snprintf(name, sizeof name, UDI_X_PLAT_A_COMPATIBLE_N, (unsigned)rd->n_name);
	udi_instance_attr_get(got_name, gcb, name, 0, rd->attr, sizeof rd->attr);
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
	rd->n_name = 0;
	udi_instance_attr_get(got_name, gcb, UDI_X_PLAT_A_COMPATIBLE, 0, rd->attr,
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

/* ---- unbind ---------------------------------------------------------------------------- */

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	/* The environment closes only bind channels by itself. */
	if (rd->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_channel);
	if (rd->path != UDI_NULL_BUF_PATH)
		udi_buf_path_free(rd->path);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->intr_regs);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_cb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_aspeed_gpio: unbound after %u interrupts\n", (unsigned)rd->n_intr);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	udi_bus_unbind_req(rd->bus_cb);
}

static void
got_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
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
		udi_strcpy((char *)a[0].attr_value, GPIO_GIO_TYPE);
		a[0].attr_length = sizeof GPIO_GIO_TYPE;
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
	/* The child was unbound before, which has masked all interrupts. */
	rd->unbind = cb;
	rd->running = FALSE;
	if (rd->intr_attached)
		udi_cb_alloc(got_detach_cb, UDI_GCB(rd->bus_cb), CB_INTR_DETACH,
			     UDI_GCB(rd->bus_cb)->channel);
	else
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
/* The entries for the clients' control blocks give these their scratch space. */
static udi_layout_t rw_params_layout[] = {
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T, UDI_DL_END
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, S_WORDS * 4, 0, NULL },
	{ CB_GIO_XFER, META_GIO, UDI_GIO_XFER_CB_NUM, S_WORDS * 4,
	  sizeof (udi_gio_rw_params_t), rw_params_layout },
	{ CB_GIO_BIND, META_GIO, UDI_GIO_BIND_CB_NUM, 4, 0, NULL },
	{ CB_GIO_EVENT, META_GIO, UDI_GIO_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, S_WORDS * 4, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
