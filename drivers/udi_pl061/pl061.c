/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_pl061/pl061.c -- UDI driver for the eight pins of the ARM
 * PrimeCell PL061 and of its variant in the Stellaris microcontrollers. A
 * udi_gio provider with the shared GPIO operations (common/gpio/gpio_gio.h)
 * and events for edges (pl061_gio.h). See PROVENANCE.md. One region, strict
 * C90.
 *
 * Every request is one PIO transaction, with its parameters in the scratch
 * space of its own control block. The environment runs the transactions of a
 * handle one after the other, so a read-modify-write cannot be interrupted and
 * the driver needs no queue. The interrupt preprocessing uses another handle.
 * It masks all pins, and the region unmasks them when it has the edges. If a
 * request that changes the mask overlaps with it, the pins are unmasked a
 * little early, which does no harm. The pins belong to the board: neither bind
 * nor unbind changes any.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_PLATFORM_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_platform.h>
#include "../common/gpio/gpio_gio.h"
#include "pl061_gio.h"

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

#define PINS		8
#define INTR_CBS	4		/* one is in use, or two if an edge follows at once */

/* Registers: 32 bits apart, a bit per pin. */
#define GPIODATA	0x000		/* address bits 9 to 2 select the pins */
#define  DATA_OF(pins)	((pins) << 2)
#define GPIODIR		0x400		/* 1: output */
#define GPIOIS		0x404		/* 0: edges */
#define GPIOIBE		0x408		/* 1: both edges */
#define GPIOIEV		0x40C		/* 1: rising edges */
#define GPIOIE		0x410		/* 1: interrupt enabled */
#define GPIOMIS		0x418
#define GPIOIC		0x41C
#define GPIOAFSEL	0x420		/* 1: alternate function */
/* Stellaris only */
#define GPIOPUR		0x510
#define GPIOPDR		0x514
#define GPIODEN		0x51C		/* 1: digital */
/* both */
#define GPIOID		0xFE0		/* 8 registers with a byte each */
#define REG_SIZE	0x1000

/* Peripheral ID 0 to 3, then PrimeCell ID 0 to 3. */
static const udi_ubit8_t arm_id[8] = { 0x61, 0x10, 0x04, 0x00, 0x0D, 0xF0, 0x05, 0xB1 };
static const udi_ubit8_t stellaris_id[8] = { 0x61, 0x00, 0x18, 0x01, 0x0D, 0xF0, 0x05, 0xB1 };
#define ID_REVISION	2		/* the byte with ARM's revision, bits 7 to 4 */

/* ---- PIO ------------------------------------------------------------------- */

/* Words of the scratch space, for the transactions that need them. A pair is
 * the bits to keep and the bits to set. */
#define S_REG		0	/* L_READ, L_WRITE: a register's offset, */
#define S_VALUE		1	/* and what was read or is to be written */
#define S_ALT		1	/* L_READ: GPIOAFSEL as well */
#define S_BIT		0	/* L_FUNCTION and so on: the pin */
#define S_KEEP		1	/* all other pins */
#define S_DATA		2	/* L_FUNCTION: where to write the first level, */
#define S_LEVEL		3	/* and that level */
#define S_DIR		4	/* a pair */
#define S_AFSEL		6	/* the pin's bit or 0 */
#define S_DEN		7	/* the same. 0: there is no such register */
#define S_BOTH		2	/* L_EDGES: the pin's bit or 0 for each */
#define S_RISING	3
#define S_ENABLE	4
#define S_FIRST		2	/* L_PULL: the resistor to take away, */
#define S_SECOND	3	/* and the other one */
#define S_PULL		4	/* that one's bit or 0 */
#define S_WORDS		8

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
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define AND(r, by)	{ UDI_PIO_AND + (r), B4, (by) }
#define OR(r, by)	{ UDI_PIO_OR + (r), B4, (by) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* the same with the register's offset in a CPU register */
#define IN_AT(r, at)	{ UDI_PIO_IN_IND + (r), B4, (at) }
#define OUT_AT(r, at)	{ UDI_PIO_OUT_IND + (r), B4, (at) }
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R6, B4, (r) }
/* Of the bits of a register, keep those in R2 and set those in word w. */
#define CHANGE(reg, w)	IN(R1, reg), AND(R1, R2), LOAD(R3, w), OR(R1, R3), OUT(R1, reg)

#define L_READ		1
#define L_WRITE		2
#define L_FUNCTION	3
#define L_PULL		4
#define L_EDGES		5
#define L_IDENTIFY	6
#define L_QUIET		7

static udi_pio_trans_t reg_list[] = {
	LABEL(L_READ),
	LOAD(R0, S_REG), IN_AT(R1, R0), IN(R2, GPIOAFSEL),
	STORE(S_REG, R1), STORE(S_ALT, R2),
	ENDI(0),

	LABEL(L_WRITE),
	LOAD(R0, S_REG), LOAD(R1, S_VALUE), OUT_AT(R1, R0),
	ENDI(0),

	/* Only an output takes a level, so the direction comes first. The
	 * alternate function goes last. So only a pin that was an input can show
	 * another level in between. */
	LABEL(L_FUNCTION),
	LOAD(R2, S_KEEP),
	LOAD(R0, S_DEN), SKIPNZ(R0), BR(10),
	IN(R1, GPIODEN), OR(R1, R0), OUT(R1, GPIODEN),
	LABEL(10),
	IN(R1, GPIODIR), LOAD(R3, S_DIR), AND(R1, R3), LOAD(R3, S_DIR + 1), OR(R1, R3),
	OUT(R1, GPIODIR), LOAD(R4, S_DATA), LOAD(R5, S_LEVEL), OUT_AT(R5, R4),
	CHANGE(GPIOAFSEL, S_AFSEL),
	/* Compare: a locked pin ignores the write. */
	IN(R1, GPIOAFSEL), LOAD(R2, S_BIT), AND(R1, R2), { UDI_PIO_XOR + R1, B4, R3 },
	SKIPZ(R1), ENDI(1),
	ENDI(0),

	/* Never both resistors, not even for a moment. */
	LABEL(L_PULL),
	LOAD(R2, S_KEEP), LOAD(R0, S_FIRST), IN_AT(R1, R0), AND(R1, R2), OUT_AT(R1, R0),
	LOAD(R0, S_SECOND), IN_AT(R1, R0), AND(R1, R2), LOAD(R3, S_PULL), OR(R1, R3),
	OUT_AT(R1, R0),
	ENDI(0),

	/* The manual wants the interrupt masked while its kind changes, and
	 * whatever that change caused cleared. */
	LABEL(L_EDGES),
	LOAD(R2, S_KEEP), LOAD(R0, S_BIT),
	IN(R1, GPIOIE), AND(R1, R2), OUT(R1, GPIOIE),
	IN(R1, GPIOIS), AND(R1, R2), OUT(R1, GPIOIS),
	CHANGE(GPIOIBE, S_BOTH),
	CHANGE(GPIOIEV, S_RISING),
	OUT(R0, GPIOIC),
	CHANGE(GPIOIE, S_ENABLE),
	ENDI(0),

	LABEL(L_IDENTIFY),
	IN(R0, GPIOID + 0x00), STORE(0, R0), IN(R0, GPIOID + 0x04), STORE(1, R0),
	IN(R0, GPIOID + 0x08), STORE(2, R0), IN(R0, GPIOID + 0x0C), STORE(3, R0),
	IN(R0, GPIOID + 0x10), STORE(4, R0), IN(R0, GPIOID + 0x14), STORE(5, R0),
	IN(R0, GPIOID + 0x18), STORE(6, R0), IN(R0, GPIOID + 0x1C), STORE(7, R0),
	ENDI(0),

	LABEL(L_QUIET),
	IMM(R0, 0), OUT(R0, GPIOIE), IMM(R0, 0xFF), OUT(R0, GPIOIC),
	ENDI(0)
};

/* Interrupt preprocessing: clear the edges, pass them on as the result, and
 * mask all pins. The controller keeps later edges until the region has dealt
 * with these. Without the mask, a few quick ones could use up the control blocks
 * of the bridge, which then drops what it cannot pass on. An absent block
 * reads as all ones. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),			/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, GPIOMIS),
	SKIPNZ(R0), BR(9),
	{ UDI_PIO_STORE + UDI_PIO_DIRECT + R1, B4, R0 },
	{ UDI_PIO_SHIFT_RIGHT + R1, B4, PINS },
	SKIPZ(R1), BR(9),
	OUT(R0, GPIOIC), IMM(R1, 0), OUT(R1, GPIOIE),
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 },
	ENDI(0)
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
	udi_pio_handle_t intr_regs;		/* until the bridge takes it over */
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_intr_cbs;
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	udi_boolean_t	stellaris;
	udi_boolean_t	running;

	udi_boolean_t	child_bound;
	udi_ubit32_t	busy;			/* requests in the environment */
	udi_gio_bind_cb_t *child_unbind;	/* waits for them and the event */
	udi_gio_event_cb_t *event_cb;		/* NULL: the client has it */
	udi_ubit8_t	watched;		/* pins whose edges the client wants */
	udi_ubit8_t	edges;			/* those with one to report */
	udi_ubit8_t	last;			/* pin of the last event */
	udi_ubit32_t	n_intr;
	udi_mgmt_cb_t	*unbind;
} rdata_t;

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
	udi_pio_trans(quiet, UDI_GCB(cb), rd->regs, L_QUIET, NULL, NULL);
}

/* ---- events ------------------------------------------------------------------------ */

static void
send_event(rdata_t *rd)
{
	udi_gio_event_cb_t *cb = rd->event_cb;
	udi_ubit8_t i, pin;

	if (cb == NULL)
		return;
	/* In turn, so that a busy pin does not hide the others. */
	for (i = 1; i <= PINS; i++) {
		pin = (udi_ubit8_t)((rd->last + i) % PINS);
		if (rd->edges >> pin & 1) {
			rd->edges &= (udi_ubit8_t)~(1U << pin);
			rd->last = pin;
			rd->event_cb = NULL;
			cb->event_code = pin;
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
unmasked(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	(void)buf;
	(void)st;
	(void)result;
	udi_intr_event_rdy(UDI_MCB(gcb, udi_intr_event_cb_t));
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit32_t *s = UDI_GCB(cb)->scratch;

	(void)flags;
	rd->n_intr++;
	rd->edges |= (udi_ubit8_t)cb->intr_result & rd->watched;
	send_event(rd);
	/* Without a client the mask stays. With one, its unbind waits for this
	 * transaction, because its own comes after it. */
	if (rd->watched == 0) {
		udi_intr_event_rdy(cb);
		return;
	}
	s[S_REG] = GPIOIE;
	s[S_VALUE] = rd->watched;
	udi_pio_trans(unmasked, UDI_GCB(cb), rd->regs, L_WRITE, NULL, NULL);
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
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t *s = gcb->scratch;
	udi_ubit8_t *bytes = gcb->scratch, value;

	(void)buf;
	if (st != UDI_OK || result != 0) {
		answer(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	switch (cb->op) {
	case GPIO_GIO_OP_LEVELS:
		value = (udi_ubit8_t)s[S_REG];
		break;
	case GPIO_GIO_OP_FUNCTION:
		value = GPIO_GIO_INPUT;
		if (s[S_ALT] >> params->offset_lo & 1)
			value = GPIO_GIO_ALT(0);
		else if (s[S_REG] >> params->offset_lo & 1)
			value = GPIO_GIO_OUTPUT;
		break;
	default:
		answer(cb, UDI_OK);
		return;
	}
	bytes[0] = value;
	bytes[1] = bytes[2] = bytes[3] = 0;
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
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t *s = UDI_GCB(cb)->scratch;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_ubit32_t n = params->offset_lo, arg = params->offset_hi, bit;
	udi_boolean_t high;
	udi_ubit8_t bytes[8];

	switch (cb->op) {
	case GPIO_GIO_OP_LEVELS:
		if (n != 0 || arg != 0 || len != 4)
			return UDI_STAT_NOT_UNDERSTOOD;
		s[S_REG] = DATA_OF(0xFF);
		*label = L_READ;
		return UDI_OK;
	case GPIO_GIO_OP_WRITE:
		if (n != 0 || arg != 0 || len != 8)
			return UDI_STAT_NOT_UNDERSTOOD;
		udi_buf_read(cb->data_buf, 0, 8, bytes);
		if (le32(bytes) >> PINS != 0)
			return UDI_STAT_NOT_UNDERSTOOD;
		s[S_REG] = DATA_OF(le32(bytes));
		s[S_VALUE] = le32(bytes + 4) & 0xFF;
		*label = L_WRITE;
		return UDI_OK;
	case GPIO_GIO_OP_FUNCTION:
		if (n >= PINS || arg != 0 || len != 4)
			return UDI_STAT_NOT_UNDERSTOOD;
		s[S_REG] = GPIODIR;
		*label = L_READ;
		return UDI_OK;
	case GPIO_GIO_OP_SET_FUNCTION:
	case GPIO_GIO_OP_SET_PULL:
	case PL061_GIO_OP_SET_EDGES:
		break;
	default:
		return UDI_STAT_NOT_SUPPORTED;
	}

	/* The operations that change one pin. */
	if (n >= PINS || len != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	bit = 1UL << n;
	s[S_BIT] = bit;
	s[S_KEEP] = 0xFF & ~bit;
	switch (cb->op) {
	case GPIO_GIO_OP_SET_FUNCTION:
		high = arg == (GPIO_GIO_OUTPUT | GPIO_GIO_HIGH);
		if (high)
			arg = GPIO_GIO_OUTPUT;
		if (arg > GPIO_GIO_ALT(0))
			return UDI_STAT_NOT_UNDERSTOOD;
		/* Address 0 selects no pin, so nothing is written. */
		s[S_DATA] = arg == GPIO_GIO_OUTPUT ? DATA_OF(bit) : DATA_OF(0);
		s[S_LEVEL] = high ? bit : 0;
		s[S_DIR] = arg == GPIO_GIO_ALT(0) ? 0xFF : 0xFF & ~bit;
		s[S_DIR + 1] = arg == GPIO_GIO_OUTPUT ? bit : 0;
		s[S_AFSEL] = arg == GPIO_GIO_ALT(0) ? bit : 0;
		s[S_DEN] = rd->stellaris ? bit : 0;
		*label = L_FUNCTION;
		return UDI_OK;
	case GPIO_GIO_OP_SET_PULL:
		if (!rd->stellaris)
			return UDI_STAT_NOT_SUPPORTED;
		if (arg > GPIO_GIO_PULL_DOWN)
			return UDI_STAT_NOT_UNDERSTOOD;
		s[S_FIRST] = arg == GPIO_GIO_PULL_UP ? GPIOPDR : GPIOPUR;
		s[S_SECOND] = arg == GPIO_GIO_PULL_UP ? GPIOPUR : GPIOPDR;
		s[S_PULL] = arg == GPIO_GIO_PULL_NONE ? 0 : bit;
		*label = L_PULL;
		return UDI_OK;
	default:
		if (!rd->intr_attached)
			return UDI_STAT_NOT_SUPPORTED;
		if ((arg & ~(udi_ubit32_t)(PL061_GIO_RISING | PL061_GIO_FALLING)) != 0)
			return UDI_STAT_NOT_UNDERSTOOD;
		s[S_BOTH] = arg == (PL061_GIO_RISING | PL061_GIO_FALLING) ? bit : 0;
		s[S_RISING] = arg == PL061_GIO_RISING ? bit : 0;
		s[S_ENABLE] = arg != 0 ? bit : 0;
		/* Before the registers change, so that no new edge is missed. */
		rd->edges &= (udi_ubit8_t)~bit;
		rd->watched = (udi_ubit8_t)((rd->watched & ~bit) | s[S_ENABLE]);
		*label = L_EDGES;
		return UDI_OK;
	}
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
	udi_gio_bind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t), PINS, 0, UDI_OK);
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
	rd->watched = rd->edges = 0;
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
		udi_debug_printf("udi_pl061: bind failed: %s\n", problem);
	else
		udi_debug_printf("udi_pl061: %s, %s\n",
				 rd->stellaris ? "Stellaris" : "PrimeCell",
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
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
got_intr_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_intr_cbs < INTR_CBS)
		udi_cb_alloc(got_intr_cb, gcb, CB_INTR_EVENT, rd->intr_channel);
	else
		bind_done(rd, NULL, UDI_OK);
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
	udi_cb_alloc(got_intr_cb, UDI_GCB(rd->bus_cb), CB_INTR_EVENT, rd->intr_channel);
}

static void
got_attach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = INTR_CBS;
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

	(void)length;
	if (type != UDI_ATTR_UBIT32 || UDI_ATTR32_GET(rd->attr) == 0) {
		bind_done(rd, NULL, UDI_OK);		/* pins without edges */
		return;
	}
	udi_pio_map(intr_mapped, gcb, 0, 0, REG_SIZE, intr_list, NELEM(intr_list),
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
identified(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	const udi_ubit32_t *id = gcb->scratch;
	udi_boolean_t arm = TRUE, stellaris = TRUE;
	udi_ubit8_t i, v;

	(void)buf;
	(void)result;
	for (i = 0; i < 8; i++) {
		v = (udi_ubit8_t)id[i];		/* the other bits are undefined */
		stellaris &= v == stellaris_id[i];
		if (i == ID_REVISION)
			v &= 0x0F;
		arm &= v == arm_id[i];
	}
	if (st != UDI_OK || (!arm && !stellaris)) {
		bind_done(rd, "no PL061", UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->stellaris = stellaris;
	udi_pio_trans(bind_quiet, gcb, rd->regs, L_QUIET, NULL, NULL);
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
	udi_pio_trans(identified, gcb, h, L_IDENTIFY, NULL, NULL);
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
	udi_pio_map(regs_mapped, gcb, 0, 0, REG_SIZE, reg_list, NELEM(reg_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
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
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->intr_regs);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_cb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_pl061: unbound after %u interrupts\n", (unsigned)rd->n_intr);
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
/* The second entry gives the clients' requests their scratch space. */
static udi_layout_t rw_params_layout[] = {
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T, UDI_DL_END
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, S_WORDS * 4, 0, NULL },
	{ CB_GIO_XFER, META_GIO, UDI_GIO_XFER_CB_NUM, S_WORDS * 4,
	  sizeof (udi_gio_rw_params_t), rw_params_layout },
	{ CB_GIO_EVENT, META_GIO, UDI_GIO_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 2 * 4, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
