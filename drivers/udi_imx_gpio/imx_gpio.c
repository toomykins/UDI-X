/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_imx_gpio/imx_gpio.c -- UDI driver for the 32 pins of a GPIO
 * controller of the i.MX family, from the i.MX31 on. A udi_gio provider with
 * the shared GPIO operations (common/gpio/gpio_gio.h) and events for edges
 * (imx_gpio_gio.h). See PROVENANCE.md. One region, strict C90.
 *
 * Every request is one PIO transaction, with its parameters in the scratch
 * space of its own control block. The environment runs the transactions of a
 * handle one after the other, so a read-modify-write cannot be interrupted and
 * the driver needs no queue.
 *
 * The interrupt preprocessing uses other handles. All it does is to mask every
 * pin. The transaction that takes the edges over (L_COLLECT) unmasks them. The
 * controller keeps the edges until then, so none is lost, even if the bridge
 * had no control block left for an interrupt: those in use still collect. If a
 * request that changes the mask overlaps with this, a pin is unmasked a little
 * early, which only causes one more interrupt.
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
#include "imx_gpio_gio.h"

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

#define PINS		32
#define LINES		2		/* some chips have one for pins 0 to 15 and one for the rest */
#define INTR_CBS	3		/* for each line */

/* Registers, 32 bits wide, with a bit per pin unless noted. */
#define DR		0x00		/* the level of outputs. Reads the pins of inputs */
#define GDIR		0x04		/* 1: output */
#define ICR1		0x0C		/* 2 bits for each of pins 0 to 15 */
#define ICR2		0x10		/* the same for 16 to 31 */
#define  ICR_LOW	0
#define  ICR_HIGH	1
#define  ICR_RISING	2
#define  ICR_FALLING	3
#define IMR		0x14		/* 1: interrupt enabled */
#define ISR		0x18		/* write 1 to clear */
#define EDGE_SEL	0x1C		/* 1: both edges, whatever ICR says. Not on the i.MX31 */
#define REG_SIZE	0x20

/* ---- PIO ------------------------------------------------------------------- */

/* Words of the scratch space, for each transaction. */
#define S_REG		0	/* L_READ: a register, then what was read */
#define S_KEEP		0	/* L_WRITE, L_OUTPUT, L_INPUT: the other pins */
#define S_LEVELS	1	/* and the new levels of these */
#define S_OUTPUT	2	/* L_OUTPUT: the pin's bit */
#define S_BIT		1	/* L_EDGES: S_KEEP and the pin's bit */
#define S_ICR		2	/* ICR1 or ICR2 */
#define S_ICR_KEEP	3	/* the other pins' bits there */
#define S_ICR_SET	4	/* and the pin's, */
#define S_ICR_IF_LOW	5	/* with these if the pin is low now */
#define S_HAS_SEL	6	/* 0: there is no EDGE_SEL */
#define S_SEL		7	/* the pin's bit or 0 for EDGE_SEL */
#define S_ENABLE	8	/* and for IMR */
#define S_WATCHED	0	/* L_COLLECT: pins with edges, then those that had one */
#define S_FLIP		1	/* those that alternate between two levels */
#define S_SPREAD	2	/* 4 masks */
#define S_WORDS		9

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
#define XOR(r, by)	{ UDI_PIO_XOR + (r), B4, (by) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define MOVE(to, from)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (to), B4, (from) }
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
/* One step to move the bits 0 to 15 of R0 to the even ones: HIGH and LOW are the
 * codes of ICR that differ in the lower bit. */
#define SPREAD(n, w)	MOVE(R1, R0), SHL(R1, n), OR(R0, R1), LOAD(R2, w), AND(R0, R2)
#define FLIP(icr)	SPREAD(8, S_SPREAD), SPREAD(4, S_SPREAD + 1), \
			SPREAD(2, S_SPREAD + 2), SPREAD(1, S_SPREAD + 3), \
			IN(R1, icr), XOR(R1, R0), OUT(R1, icr)

#define L_READ		1
#define L_WRITE		2
#define L_OUTPUT	3
#define L_INPUT		4
#define L_EDGES		5
#define L_COLLECT	6
#define L_QUIET		7

static udi_pio_trans_t reg_list[] = {
	LABEL(L_READ),
	LOAD(R0, S_REG), IN_AT(R1, R0), STORE(S_REG, R1),
	ENDI(0),

	/* DR reads the pins of the inputs, so this gives their latches the levels
	 * of the moment. L_OUTPUT sets the latch before it is used. */
	LABEL(L_WRITE),
	LOAD(R2, S_KEEP), CHANGE(DR, S_LEVELS),
	ENDI(0),

	LABEL(L_OUTPUT),
	LOAD(R2, S_KEEP), CHANGE(DR, S_LEVELS), CHANGE(GDIR, S_OUTPUT),
	ENDI(0),

	LABEL(L_INPUT),
	LOAD(R2, S_KEEP), IN(R1, GDIR), AND(R1, R2), OUT(R1, GDIR),
	ENDI(0),

	/* Masked while its kind changes, and whatever that change caused is
	 * cleared. */
	LABEL(L_EDGES),
	LOAD(R2, S_KEEP), LOAD(R0, S_BIT),
	IN(R1, IMR), AND(R1, R2), OUT(R1, IMR),
	LOAD(R4, S_ICR), IN_AT(R1, R4), LOAD(R3, S_ICR_KEEP), AND(R1, R3),
	LOAD(R3, S_ICR_SET), OR(R1, R3), LOAD(R3, S_ICR_IF_LOW),
	IN(R5, DR), AND(R5, R0), SKIPNZ(R5), OR(R1, R3),
	OUT_AT(R1, R4),
	LOAD(R3, S_HAS_SEL), SKIPNZ(R3), BR(10),
	CHANGE(EDGE_SEL, S_SEL),
	LABEL(10),
	OUT(R0, ISR),
	CHANGE(IMR, S_ENABLE),
	ENDI(0),

	/* A pin that waits for a level is made to wait for the other one before its
	 * interrupt is cleared. If that level is there already, the interrupt comes
	 * again, so both edges are seen. */
	LABEL(L_COLLECT),
	LOAD(R3, S_WATCHED), IN(R4, ISR), AND(R4, R3), STORE(S_WATCHED, R4),
	LOAD(R5, S_FLIP), AND(R5, R4), SKIPNZ(R5), BR(11),
	MOVE(R0, R5), SHL(R0, 16), SHR(R0, 16), FLIP(ICR1),
	MOVE(R0, R5), SHR(R0, 16), FLIP(ICR2),
	LABEL(11),
	OUT(R4, ISR), OUT(R3, IMR),
	ENDI(0),

	LABEL(L_QUIET),
	IMM(R0, 0), OUT(R0, IMR),
	IMM(R0, 0xFFFF), MOVE(R1, R0), SHL(R1, 16), OR(R0, R1), OUT(R0, ISR),
	ENDI(0)
};

/* Interrupt preprocessing, the same for both lines: which pins belong to which
 * does not matter if either masks them all. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),			/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, IMR), IN(R1, ISR), AND(R0, R1),
	SKIPNZ(R0), BR(9),
	IMM(R0, 0), OUT(R0, IMR),
	ENDI(0),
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
	udi_channel_t	intr_channel[LINES];
	udi_ubit8_t	n_lines;		/* the device has */
	udi_ubit8_t	n_attached;
	udi_ubit8_t	n_intr_cbs;		/* of the line being attached */
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	udi_ubit8_t	n_name;			/* the "compatible" being looked at */
	udi_boolean_t	has_edge_sel;
	udi_boolean_t	running;

	udi_boolean_t	child_bound;
	udi_ubit32_t	busy;			/* requests in the environment */
	udi_gio_bind_cb_t *child_unbind;	/* waits for them and the event */
	udi_gio_event_cb_t *event_cb;		/* NULL: the client has it */
	udi_ubit32_t	watched;		/* pins whose edges the client wants */
	udi_ubit32_t	flip;			/* of these, both without EDGE_SEL */
	udi_ubit32_t	edges;			/* pins with one to report */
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
			rd->edges &= ~(1UL << pin);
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
collected(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	const udi_ubit32_t *s = gcb->scratch;

	(void)buf;
	(void)result;
	/* After a failed access the pins stay masked, as nothing else ends the
	 * interrupt. SET_EDGES fails then too, or makes them work again. */
	if (st == UDI_OK) {
		rd->edges |= s[S_WATCHED] & rd->watched;
		send_event(rd);
	}
	udi_intr_event_rdy(UDI_MCB(gcb, udi_intr_event_cb_t));
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	static const udi_ubit32_t spread[4] = {
		0x00FF00FFUL, 0x0F0F0F0FUL, 0x33333333UL, 0x55555555UL
	};
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit32_t *s = UDI_GCB(cb)->scratch;
	udi_ubit8_t i;

	(void)flags;
	rd->n_intr++;
	/* Without a client the mask stays. With one, its unbind waits for this
	 * transaction, because its own comes after it. */
	if (rd->watched == 0) {
		udi_intr_event_rdy(cb);
		return;
	}
	s[S_WATCHED] = rd->watched;
	s[S_FLIP] = rd->flip;
	for (i = 0; i < 4; i++)
		s[S_SPREAD + i] = spread[i];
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
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit8_t *bytes = gcb->scratch, i;
	udi_ubit32_t value = *(udi_ubit32_t *)gcb->scratch;

	(void)buf;
	(void)result;
	if (st != UDI_OK) {
		answer(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	switch (cb->op) {
	case GPIO_GIO_OP_LEVELS:
		break;
	case GPIO_GIO_OP_FUNCTION:
		value = value >> params->offset_lo & 1 ? GPIO_GIO_OUTPUT : GPIO_GIO_INPUT;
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

static void
prepare_edges(rdata_t *rd, udi_ubit32_t *s, udi_ubit32_t pin, udi_ubit32_t arg)
{
	udi_ubit32_t bit = 1UL << pin;
	udi_ubit8_t shift = (udi_ubit8_t)(pin % 16 * 2);
	udi_boolean_t both = arg == (IMX_GPIO_GIO_RISING | IMX_GPIO_GIO_FALLING);
	udi_boolean_t flip = both && !rd->has_edge_sel;
	/* A pin nobody watches waits for an edge too, as a level would be
	 * noted in ISR all the time. */
	udi_ubit32_t icr = flip ? ICR_LOW :
			   arg == IMX_GPIO_GIO_FALLING ? ICR_FALLING : ICR_RISING;

	s[S_BIT] = bit;
	s[S_ICR] = pin < 16 ? ICR1 : ICR2;
	s[S_ICR_KEEP] = ~(3UL << shift);
	s[S_ICR_SET] = icr << shift;
	s[S_ICR_IF_LOW] = flip ? (udi_ubit32_t)ICR_HIGH << shift : 0;
	s[S_HAS_SEL] = rd->has_edge_sel;
	s[S_SEL] = both ? bit : 0;
	s[S_ENABLE] = arg != 0 ? bit : 0;
	/* Before the registers change, so that no new edge is missed. */
	rd->edges &= ~bit;
	rd->watched = (rd->watched & ~bit) | s[S_ENABLE];
	rd->flip = (rd->flip & ~bit) | (flip ? bit : 0);
}

/* Turn a request into a trans list and its scratch words. */
static udi_status_t
prepare(rdata_t *rd, udi_gio_xfer_cb_t *cb, udi_index_t *label)
{
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t *s = UDI_GCB(cb)->scratch;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_ubit32_t n = params->offset_lo, arg = params->offset_hi, bit;
	udi_ubit8_t bytes[8];

	switch (cb->op) {
	case GPIO_GIO_OP_LEVELS:
		if (n != 0 || arg != 0 || len != 4)
			return UDI_STAT_NOT_UNDERSTOOD;
		s[S_REG] = DR;
		*label = L_READ;
		return UDI_OK;
	case GPIO_GIO_OP_WRITE:
		if (n != 0 || arg != 0 || len != 8)
			return UDI_STAT_NOT_UNDERSTOOD;
		udi_buf_read(cb->data_buf, 0, 8, bytes);
		s[S_KEEP] = ~le32(bytes);
		s[S_LEVELS] = le32(bytes) & le32(bytes + 4);
		*label = L_WRITE;
		return UDI_OK;
	case GPIO_GIO_OP_FUNCTION:
		if (n >= PINS || arg != 0 || len != 4)
			return UDI_STAT_NOT_UNDERSTOOD;
		s[S_REG] = GDIR;
		*label = L_READ;
		return UDI_OK;
	case GPIO_GIO_OP_SET_FUNCTION:
	case IMX_GPIO_GIO_OP_SET_EDGES:
		break;
	default:
		return UDI_STAT_NOT_SUPPORTED;
	}

	/* The operations that change one pin. */
	if (n >= PINS || len != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	bit = 1UL << n;
	s[S_KEEP] = ~bit;
	if (cb->op == GPIO_GIO_OP_SET_FUNCTION) {
		switch (arg) {
		case GPIO_GIO_INPUT:
			*label = L_INPUT;
			return UDI_OK;
		case GPIO_GIO_OUTPUT:
		case GPIO_GIO_OUTPUT | GPIO_GIO_HIGH:
			s[S_LEVELS] = arg == GPIO_GIO_OUTPUT ? 0 : bit;
			s[S_OUTPUT] = bit;
			*label = L_OUTPUT;
			return UDI_OK;
		default:
			return UDI_STAT_NOT_UNDERSTOOD;
		}
	}
	if (rd->n_lines == 0)
		return UDI_STAT_NOT_SUPPORTED;
	if ((arg & ~(udi_ubit32_t)(IMX_GPIO_GIO_RISING | IMX_GPIO_GIO_FALLING)) != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	prepare_edges(rd, s, n, arg);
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
	rd->watched = rd->flip = rd->edges = 0;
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
		udi_debug_printf("udi_imx_gpio: bind failed: %s\n", problem);
	else
		udi_debug_printf("udi_imx_gpio: %s, interrupts: %u\n",
				 rd->has_edge_sel ? "with EDGE_SEL" : "i.MX31",
				 (unsigned)rd->n_lines);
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
	rd->intr_channel[0] = rd->intr_channel[1] = UDI_NULL_CHANNEL;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void attach_line(rdata_t *rd);

static void
got_intr_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_intr_cbs < INTR_CBS)
		udi_cb_alloc(got_intr_cb, gcb, CB_INTR_EVENT,
			     rd->intr_channel[rd->n_attached - 1]);
	else
		attach_line(rd);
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
	rd->n_intr_cbs = 0;
	udi_cb_alloc(got_intr_cb, UDI_GCB(rd->bus_cb), CB_INTR_EVENT,
		     rd->intr_channel[rd->n_attached++]);
}

static void
got_attach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = rd->n_attached;
	a->min_event_pend = INTR_CBS;
	a->preprocessing_handle = rd->intr_regs;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_intr_attach_req(a);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->intr_channel[rd->n_attached] = channel;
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
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, rd->n_attached, OPS_INTR, rd);
}

/* Attach the next interrupt, if there is one. */
static void
attach_line(rdata_t *rd)
{
	if (rd->n_attached == rd->n_lines) {
		bind_done(rd, NULL, UDI_OK);
		return;
	}
	udi_pio_map(intr_mapped, UDI_GCB(rd->bus_cb), 0, 0, REG_SIZE, intr_list,
		    NELEM(intr_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_nirq(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t n = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(rd->attr) : 0;

	(void)length;
	rd->n_lines = (udi_ubit8_t)(n < LINES ? n : LINES);	/* 0: pins without edges */
	attach_line(rd);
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
	udi_pio_trans(bind_quiet, gcb, h, L_QUIET, NULL, NULL);
}

/* The names of the device, the most specific first. The i.MX35 may call itself
 * compatible with the i.MX31, not the reverse. */
static void
got_name(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	char name[sizeof "compatible1"];

	(void)length;
	rd->has_edge_sel = type == UDI_ATTR_STRING &&
			   udi_strcmp((char *)rd->attr, "fsl,imx35-gpio") == 0;
	if (rd->has_edge_sel || ++rd->n_name == UDI_X_PLAT_MAX_COMPATIBLE) {
		udi_pio_map(regs_mapped, gcb, 0, 0, REG_SIZE, reg_list, NELEM(reg_list),
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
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
	udi_ubit8_t i;

	/* The environment closes only bind channels by itself. */
	for (i = 0; i < LINES; i++)
		if (rd->intr_channel[i] != UDI_NULL_CHANNEL)
			udi_channel_close(rd->intr_channel[i]);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->intr_regs);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_cb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_imx_gpio: unbound after %u interrupts\n", (unsigned)rd->n_intr);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

static void
got_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = rd;
	d->interrupt_idx = (udi_ubit8_t)(rd->n_attached - 1);
	udi_intr_detach_req(d);
}

static void
detach_line(rdata_t *rd)
{
	if (rd->n_attached > 0)
		udi_cb_alloc(got_detach_cb, UDI_GCB(rd->bus_cb), CB_INTR_DETACH,
			     UDI_GCB(rd->bus_cb)->channel);
	else
		udi_bus_unbind_req(rd->bus_cb);
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->n_attached--;
	detach_line(rd);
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
	detach_line(rd);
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
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, S_WORDS * 4, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
