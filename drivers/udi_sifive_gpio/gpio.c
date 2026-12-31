/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_sifive_gpio/gpio.c -- UDI driver for the GPIO controller of
 * SiFive's FE310, FU540 and FU740. A udi_gio provider with the shared GPIO
 * operations (common/gpio/gpio_gio.h). See PROVENANCE.md. One region, strict
 * C90.
 *
 * Every register has one bit per pin. The registers have no set and clear
 * forms, so each change is a read-modify-write. Every request is one PIO
 * transaction, with its parameters in the scratch space of its own control
 * block. The environment runs the transactions of a handle one after the
 * other, so a read-modify-write cannot be interrupted and the driver needs no
 * queue. The pins belong to the board: neither bind nor unbind changes any.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_PLATFORM_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_platform.h>
#include "../common/gpio/gpio_gio.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2

#define CB_BUS_BIND	1
#define CB_GIO_XFER	2

/* The device tree binding's default for "ngpios", and the most there are. */
#define PINS		16
#define PINS_MAX	32

/* Registers, 32 bits wide, one bit per pin. */
#define INPUT_VAL	0x00		/* 0 while INPUT_EN is */
#define INPUT_EN	0x04
#define OUTPUT_EN	0x08
#define OUTPUT_VAL	0x0C
#define PUE		0x10		/* pull-up. There is no pull-down */
#define IOF_EN		0x38		/* the pin belongs to another device */
#define IOF_SEL		0x3C		/* to which of two */
#define OUT_XOR		0x40		/* inverts OUTPUT_VAL */
#define REG_SIZE	0x44

/* ---- PIO ------------------------------------------------------------------- */

/* Words of the scratch space for L_CHANGE, */
#define S_MASK		0	/* outputs to change first */
#define S_LEVELS	1	/* what they become */
#define S_COUNT		2	/* then up to 3 steps: */
#define S_STEPS		3
#define  STEP_REG	0	/* a register */
#define  STEP_BITS	1	/* these bits of it */
#define  STEP_VALUE	2	/* get this value */
#define  STEP_WORDS	3
#define S_WORDS		(S_STEPS + 3 * STEP_WORDS)
/* and L_READ */
#define S_IOF		0	/* the controller has IOF_EN and IOF_SEL */
#define S_IN		1
#define S_IN_EN		2
#define S_OUT_EN	3
#define S_OUT		4
#define S_XOR		5
#define S_IOF_EN	6
#define S_IOF_SEL	7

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
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* the same with the register's offset in a CPU register */
#define IN_AT(r, at)	{ UDI_PIO_IN_IND + (r), B4, (at) }
#define OUT_AT(r, at)	{ UDI_PIO_OUT_IND + (r), B4, (at) }
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R6, B4, (r) }
/* CPU register <- the word that R5 points to, and on to the next */
#define NEXT(r)		{ UDI_PIO_LOAD + UDI_PIO_SCRATCH + R5, B4, (r) }, ADDI(R5, 4)
/* a = b ^ ((b ^ a) & mask): b with the bits of mask from a */
#define MERGE(a, b, mask) \
	{ UDI_PIO_XOR + (a), B4, (b) }, { UDI_PIO_AND + (a), B4, (mask) }, \
	{ UDI_PIO_XOR + (a), B4, (b) }

#define L_READ		1
#define L_CHANGE	2

static udi_pio_trans_t reg_list[] = {
	LABEL(L_READ),
	IN(R1, INPUT_VAL), STORE(S_IN, R1),
	IN(R1, INPUT_EN), STORE(S_IN_EN, R1),
	IN(R1, OUTPUT_EN), STORE(S_OUT_EN, R1),
	IN(R1, OUTPUT_VAL), STORE(S_OUT, R1),
	IN(R1, OUT_XOR), STORE(S_XOR, R1),
	IMM(R1, 0), STORE(S_IOF_EN, R1), STORE(S_IOF_SEL, R1),
	LOAD(R0, S_IOF), SKIPNZ(R0), BR(10),
	IN(R1, IOF_EN), STORE(S_IOF_EN, R1),
	IN(R1, IOF_SEL), STORE(S_IOF_SEL, R1),
	LABEL(10),
	ENDI(0),

	LABEL(L_CHANGE),
	LOAD(R2, S_MASK), SKIPNZ(R2), BR(11),
	LOAD(R1, S_LEVELS), IN(R0, OUT_XOR), { UDI_PIO_XOR + R1, B4, R0 },
	IN(R0, OUTPUT_VAL), MERGE(R1, R0, R2), OUT(R1, OUTPUT_VAL),
	LABEL(11),
	LOAD(R4, S_COUNT),
	IMM(R5, S_STEPS * 4),
	LABEL(12),
	SKIPNZ(R4), BR(13),
	NEXT(R3), NEXT(R2), NEXT(R1),
	IN_AT(R0, R3), MERGE(R1, R0, R2), OUT_AT(R1, R3),
	ADDI(R4, 0xFFFF),
	BR(12),
	LABEL(13),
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
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	udi_ubit32_t	pins;
	udi_ubit32_t	iof;			/* pins have other functions */
	udi_boolean_t	running;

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

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);
	udi_ubit32_t *s = gcb->scratch, value, bit;
	udi_ubit8_t *bytes = gcb->scratch;

	(void)buf;
	(void)result;
	if (st != UDI_OK) {
		answer(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	switch (cb->op) {
	case GPIO_GIO_OP_LEVELS:
		/* An output that firmware set up may not be an input as well. */
		value = s[S_IN] | (s[S_OUT_EN] & ~s[S_IN_EN] & ~s[S_IOF_EN] &
				   (s[S_OUT] ^ s[S_XOR]));
		break;
	case GPIO_GIO_OP_FUNCTION:
		bit = 1UL << ((udi_gio_rw_params_t *)cb->tr_params)->offset_lo;
		value = s[S_IOF_EN] & bit ? GPIO_GIO_ALT((s[S_IOF_SEL] & bit) != 0) :
			s[S_OUT_EN] & bit ? GPIO_GIO_OUTPUT : GPIO_GIO_INPUT;
		break;
	default:
		answer(cb, UDI_OK);
		return;
	}
	bytes[0] = (udi_ubit8_t)value;
	bytes[1] = (udi_ubit8_t)(value >> 8);
	bytes[2] = (udi_ubit8_t)(value >> 16);
	bytes[3] = (udi_ubit8_t)(value >> 24);
	udi_buf_write(copied, gcb, bytes, 4, cb->data_buf, 0, 4, UDI_NULL_BUF_PATH);
}

static udi_ubit32_t
le32(const udi_ubit8_t *p)
{
	return (udi_ubit32_t)p[0] | (udi_ubit32_t)p[1] << 8 |
	       (udi_ubit32_t)p[2] << 16 | (udi_ubit32_t)p[3] << 24;
}

/* Add a step to L_CHANGE. */
static void
step(udi_ubit32_t *s, udi_ubit32_t reg, udi_ubit32_t bit, udi_boolean_t on)
{
	udi_ubit32_t *to = s + S_STEPS + s[S_COUNT]++ * STEP_WORDS;

	to[STEP_REG] = reg;
	to[STEP_BITS] = bit;
	to[STEP_VALUE] = on ? bit : 0;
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
		s[S_IOF] = rd->iof;
		*label = L_READ;
		return UDI_OK;
	case GPIO_GIO_OP_FUNCTION:
		if (n >= rd->pins || arg != 0 || len != 4)
			return UDI_STAT_NOT_UNDERSTOOD;
		s[S_IOF] = rd->iof;
		*label = L_READ;
		return UDI_OK;
	default:
		break;
	}
	*label = L_CHANGE;
	s[S_MASK] = s[S_COUNT] = 0;
	if (cb->op == GPIO_GIO_OP_WRITE) {
		if (n != 0 || arg != 0 || len != 8)
			return UDI_STAT_NOT_UNDERSTOOD;
		udi_buf_read(cb->data_buf, 0, 8, bytes);
		s[S_MASK] = le32(bytes);
		s[S_LEVELS] = le32(bytes + 4);
		return rd->pins < 32 && s[S_MASK] >> rd->pins != 0 ?
			UDI_STAT_NOT_UNDERSTOOD : UDI_OK;
	}
	if (cb->op != GPIO_GIO_OP_SET_FUNCTION && cb->op != GPIO_GIO_OP_SET_PULL)
		return UDI_STAT_NOT_SUPPORTED;
	if (n >= rd->pins || len != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	bit = 1UL << n;
	if (cb->op == GPIO_GIO_OP_SET_PULL) {
		if (arg != GPIO_GIO_PULL_NONE && arg != GPIO_GIO_PULL_UP)
			return UDI_STAT_NOT_UNDERSTOOD;
		step(s, PUE, bit, arg == GPIO_GIO_PULL_UP);
		return UDI_OK;
	}
	switch (arg) {
	case GPIO_GIO_OUTPUT:
	case GPIO_GIO_OUTPUT | GPIO_GIO_HIGH:
		/* The level comes first. The input shows what is on the pin. */
		s[S_MASK] = bit;
		s[S_LEVELS] = arg & GPIO_GIO_HIGH ? bit : 0;
		step(s, INPUT_EN, bit, TRUE);
		step(s, OUTPUT_EN, bit, TRUE);
		break;
	case GPIO_GIO_INPUT:
		step(s, INPUT_EN, bit, TRUE);
		step(s, OUTPUT_EN, bit, FALSE);
		break;
	case GPIO_GIO_ALT(0):
	case GPIO_GIO_ALT(1):
		if (!rd->iof)
			return UDI_STAT_NOT_UNDERSTOOD;
		step(s, IOF_SEL, bit, arg == GPIO_GIO_ALT(1));
		step(s, IOF_EN, bit, TRUE);
		return UDI_OK;
	default:
		return UDI_STAT_NOT_UNDERSTOOD;
	}
	if (rd->iof)
		step(s, IOF_EN, bit, FALSE);
	return UDI_OK;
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
	udi_gio_bind_ack(cb, rd->pins, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->child_bound = FALSE;
	/* A transaction takes microseconds. It is not cut short. */
	if (rd->busy != 0)
		rd->child_unbind = cb;
	else
		udi_gio_unbind_ack(cb);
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
		udi_debug_printf("udi_sifive_gpio: bind failed: %s\n", problem);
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
	/* An absent block reads as all ones, and pins that do not exist as 0. */
	if (st != UDI_OK || (s[S_IN] & s[S_IN_EN] & s[S_OUT_EN] & s[S_OUT] &
			     s[S_XOR]) == 0xFFFFFFFFUL ||
	    (rd->pins < 32 && (s[S_IN] | s[S_IN_EN] | s[S_OUT_EN]) >> rd->pins != 0))
		bind_done(rd, "no GPIO controller", UDI_STAT_CANNOT_BIND);
	else
		bind_done(rd, NULL, UDI_OK);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t *s = gcb->scratch;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_done(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->regs = h;
	s[S_IOF] = rd->iof;
	udi_pio_trans(probed, gcb, h, L_READ, NULL, NULL);
}

static void
got_pins(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	rd->pins = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(rd->attr) : PINS;
	if (rd->pins == 0 || rd->pins > PINS_MAX) {
		bind_done(rd, "impossible number of pins", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_pio_map(regs_mapped, gcb, 0, 0, REG_SIZE, reg_list, NELEM(reg_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_name(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	const char *name = (const char *)rd->attr;

	(void)length;
	/* These two have no IOF registers. Their pins have one function. */
	rd->iof = type != UDI_ATTR_STRING ||
		(udi_strcmp(name, "sifive,fu540-c000-gpio") != 0 &&
		 udi_strcmp(name, "sifive,fu740-c000-gpio") != 0);
	udi_instance_attr_get(got_pins, gcb, "plat_ngpios", 0, rd->attr,
			      sizeof rd->attr);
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
	udi_instance_attr_get(got_name, gcb, "compatible", 0, rd->attr,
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

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
