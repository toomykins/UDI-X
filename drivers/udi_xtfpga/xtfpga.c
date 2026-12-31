/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_xtfpga/xtfpga.c -- UDI driver for the board registers in the
 * FPGA of the LX60, LX200, ML605 and KC705 with an Xtensa processor. See
 * PROVENANCE.md. One region, strict C90.
 *
 * An instance is one of two things, by the node it is bound to:
 *   the LEDs and switches  a udi_gio provider with the shared GPIO operations
 *                          (common/gpio/gpio_gio.h). Pins 0 to 7 are the LEDs,
 *                          always outputs, 8 to 15 the switches, always inputs.
 *   the clock              a udi_x_clk provider for one clock that nothing can
 *                          change, with a slot per consumer. Its register is
 *                          read once.
 *
 * A request for pins is one PIO transaction, with its parameters in the scratch
 * space of its own control block. The environment runs the transactions of a
 * handle one after the other, so the driver needs no queue. Neither bind nor
 * unbind changes an LED.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_CLK_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_clk.h>
#include "../common/gpio/gpio_gio.h"

#define META_BUS	1
#define META_GIO	2
#define META_CLK	3

#define OPS_BUS		1
#define OPS_GIO		2
#define OPS_CLK		3

#define CB_BUS_BIND	1
#define CB_GIO_XFER	2

#define LEDS		8
#define PINS		16
#define SLOTS		4	/* consumers of the clock */

/* Registers, 32 bits wide in the processor's byte order */
#define R_DATE		0x00	/* of the FPGA's design */
#define R_LEDS		0x08
#define R_SWITCHES	0x0C
#define REG_SIZE	0x10	/* the next one resets the board */
/* The node of the clock has only the register with the frequency. */
#define R_HZ		0x00
#define CLOCK_SIZE	0x04

/* ---- PIO ------------------------------------------------------------------- */

/* Words of the scratch space */
#define S_KEEP		0	/* the LEDs that stay. Or a register read */
#define S_VALUE		1	/* the others. Or the switches */
#define S_WORDS		2

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R6, B4, (r) }

#define L_FIRST		0	/* the register at 0 */
#define L_LEVELS	1
#define L_WRITE		2

static udi_pio_trans_t board_list[] = {
	IN(R0, R_DATE), STORE(S_KEEP, R0),
	ENDI(0),

	LABEL(L_LEVELS),
	IN(R0, R_LEDS), STORE(S_KEEP, R0),
	IN(R0, R_SWITCHES), STORE(S_VALUE, R0),
	ENDI(0),

	LABEL(L_WRITE),
	IN(R0, R_LEDS),
	LOAD(R1, S_KEEP), { UDI_PIO_AND + R0, B4, R1 },
	LOAD(R1, S_VALUE), { UDI_PIO_OR + R0, B4, R1 },
	OUT(R0, R_LEDS),
	ENDI(0)
};

static udi_pio_trans_t clock_list[] = {
	IN(R0, R_HZ), STORE(S_KEEP, R0),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;	/* of a consumer: the slot */
} chan_t;

/* What a consumer calls the clock. */
typedef struct {
	udi_boolean_t	attached;
	udi_ubit8_t	count;
	udi_ubit8_t	index[UDI_X_RES_MAX_SPEC];
} slot_t;

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_bus_bind_cb_t *bus_cb;		/* NULL: not bound */
	udi_pio_handle_t regs;
	udi_ubit8_t	attr[64];
	udi_boolean_t	is_clock, running;
	udi_ubit16_t	order;
	udi_mgmt_cb_t	*unbind;

	/* LEDs and switches */
	udi_boolean_t	child_bound;
	udi_ubit32_t	busy;			/* requests in the environment */
	udi_gio_bind_cb_t *child_unbind;	/* waits for them */

	/* the clock */
	udi_ubit32_t	hz;
	udi_ubit8_t	next;			/* slot to enumerate */
	slot_t		slot[SLOTS];
} rdata_t;

/* ---- requests for pins ----------------------------------------------------------- */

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

/* Return a word that fits in 16 bits. */
static void
answer_word(udi_gio_xfer_cb_t *cb, udi_ubit32_t value)
{
	udi_ubit8_t *bytes = UDI_GCB(cb)->scratch;

	bytes[0] = (udi_ubit8_t)value;
	bytes[1] = (udi_ubit8_t)(value >> 8);
	bytes[2] = bytes[3] = 0;
	udi_buf_write(copied, UDI_GCB(cb), bytes, 4, cb->data_buf, 0, 4,
		      UDI_NULL_BUF_PATH);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);
	udi_ubit32_t *s = gcb->scratch;

	(void)buf;
	(void)result;
	if (st != UDI_OK)
		answer(cb, UDI_STAT_HW_PROBLEM);
	else if (cb->op == GPIO_GIO_OP_LEVELS)
		answer_word(cb, (s[S_KEEP] & 0xFF) | (s[S_VALUE] & 0xFF) << LEDS);
	else
		answer(cb, UDI_OK);
}

/* Set the LEDs in mask as in levels. */
static void
write_leds(udi_gio_xfer_cb_t *cb, udi_ubit32_t mask, udi_ubit32_t levels)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_ubit32_t *s = UDI_GCB(cb)->scratch;

	s[S_KEEP] = ~mask;
	s[S_VALUE] = mask & levels;
	udi_pio_trans(io_done, UDI_GCB(cb), rd->regs, L_WRITE, NULL, NULL);
}

static udi_ubit32_t
le32(const udi_ubit8_t *p)
{
	return (udi_ubit32_t)p[0] | (udi_ubit32_t)p[1] << 8 |
	       (udi_ubit32_t)p[2] << 16 | (udi_ubit32_t)p[3] << 24;
}

/* Start or answer a request that rd->busy already counts. */
static void
serve(rdata_t *rd, udi_gio_xfer_cb_t *cb)
{
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_ubit32_t n = params->offset_lo, arg = params->offset_hi;
	udi_ubit8_t bytes[8];

	switch (cb->op) {
	case GPIO_GIO_OP_LEVELS:
		if (n != 0 || arg != 0 || len != 4)
			break;
		udi_pio_trans(io_done, UDI_GCB(cb), rd->regs, L_LEVELS, NULL,
			      NULL);
		return;
	case GPIO_GIO_OP_WRITE:
		if (n != 0 || arg != 0 || len != 8)
			break;
		udi_buf_read(cb->data_buf, 0, 8, bytes);
		if (le32(bytes) >> PINS != 0)
			break;
		/* A write to a switch does nothing. */
		write_leds(cb, le32(bytes) & 0xFF, le32(bytes + 4));
		return;
	case GPIO_GIO_OP_FUNCTION:
		if (n >= PINS || arg != 0 || len != 4)
			break;
		answer_word(cb, n < LEDS ? GPIO_GIO_OUTPUT : GPIO_GIO_INPUT);
		return;
	case GPIO_GIO_OP_SET_FUNCTION:
		/* Each pin has only the function that it has already. */
		if (len != 0)
			break;
		if (n < LEDS && (arg & ~(udi_ubit32_t)GPIO_GIO_HIGH) ==
		    GPIO_GIO_OUTPUT) {
			write_leds(cb, 1UL << n,
				   arg & GPIO_GIO_HIGH ? 1UL << n : 0);
			return;
		}
		if (n >= LEDS && n < PINS && arg == GPIO_GIO_INPUT) {
			answer(cb, UDI_OK);
			return;
		}
		break;
	default:			/* SET_PULL too */
		answer(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	answer(cb, UDI_STAT_NOT_UNDERSTOOD);
}

static void
child_event_ind(udi_channel_event_cb_t *cb)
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
	udi_gio_bind_ack(cb, PINS, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->child_bound = FALSE;
	if (rd->busy != 0)
		rd->child_unbind = cb;
	else
		udi_gio_unbind_ack(cb);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (!rd->child_bound) {
		udi_gio_xfer_nak(cb, UDI_STAT_TERMINATED);
		return;
	}
	rd->busy++;
	serve(rd, cb);
}

/* ---- consumers of the clock ------------------------------------------------------ */

static slot_t *
slot_of(udi_cb_t *gcb)
{
	chan_t *c = gcb->context;

	return &((rdata_t *)c->rdata)->slot[c->child_ID % SLOTS];
}

static void
clk_event_ind(udi_channel_event_cb_t *cb)
{
	if (cb->event == UDI_CHANNEL_CLOSED)
		slot_of(UDI_GCB(cb))->attached = FALSE;
	udi_channel_event_complete(cb, UDI_OK);
}

/* The specifier of the only clock has no cells. */
static udi_status_t
attach(slot_t *s, const udi_x_clk_attach_cb_t *cb)
{
	unsigned int i, k;

	if (s->attached)
		return UDI_STAT_INVALID_STATE;
	if (cb->count > UDI_X_RES_MAX_SPEC)
		return UDI_STAT_NOT_UNDERSTOOD;
	for (i = 0; i < cb->count; i++) {
		if (cb->spec[i].ncells != 0 || cb->spec[i].index == 0xFF)
			return UDI_STAT_NOT_UNDERSTOOD;
		for (k = 0; k < i; k++)
			if (cb->spec[k].index == cb->spec[i].index)
				return UDI_STAT_NOT_UNDERSTOOD;
		s->index[i] = cb->spec[i].index;
	}
	s->count = cb->count;
	s->attached = TRUE;
	return UDI_OK;
}

static void
clk_attach_req(udi_x_clk_attach_cb_t *cb)
{
	udi_status_t st = cb->meta_version == UDI_X_CLK_VERSION ?
		attach(slot_of(UDI_GCB(cb)), cb) : UDI_STAT_ATTR_MISMATCH;

	cb->meta_version = UDI_X_CLK_VERSION;
	cb->max_req = 0;		/* answers at once: no limit */
	cb->n_ind = 0;
	cb->instance_flags = 0;
	udi_x_clk_attach_ack(cb, st);
}

static void
clk_detach_req(udi_x_clk_attach_cb_t *cb)
{
	slot_of(UDI_GCB(cb))->attached = FALSE;
	udi_x_clk_detach_ack(cb);
}

static void
clk_req(udi_x_clk_req_cb_t *cb)
{
	slot_t *s = slot_of(UDI_GCB(cb));
	unsigned int i;

	if (cb->flags != 0 || (cb->op != UDI_X_CLK_OP_ENABLE &&
	    cb->op != UDI_X_CLK_OP_DISABLE && cb->op != UDI_X_CLK_OP_GET_RATE)) {
		udi_x_clk_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	for (i = 0; s->attached && i < s->count; i++)
		if (s->index[i] == cb->index) {
			cb->state = 1;		/* it always runs */
			cb->rate = ((rdata_t *)((chan_t *)
				UDI_GCB(cb)->context)->rdata)->hz;
			udi_x_clk_ack(cb, UDI_OK);
			return;
		}
	udi_x_clk_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
}

/* ---- bind, in the order of the functions ------------------------------------------- */

static void
bind_done(rdata_t *rd, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	if (st != UDI_OK)
		udi_debug_printf("udi_xtfpga: bind failed: %s\n", problem);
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
	udi_ubit32_t value = ((udi_ubit32_t *)gcb->scratch)[S_KEEP];

	(void)buf;
	(void)result;
	/* These boards read as zeroes where nothing is. */
	if (st != UDI_OK || value == 0 || value == 0xFFFFFFFFUL) {
		bind_done(rd, "no such registers", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (rd->is_clock) {
		rd->hz = value;
		udi_debug_printf("udi_xtfpga: a clock of %u Hz\n",
				 (unsigned)value);
	} else {
		udi_debug_printf("udi_xtfpga: LEDs and switches, design of "
				 "%08x\n", (unsigned)value);
	}
	bind_done(rd, NULL, UDI_OK);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	udi_pio_trans(probed, gcb, h, L_FIRST, NULL, NULL);
}

static void
got_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t need = rd->is_clock ? CLOCK_SIZE : REG_SIZE;

	if (type != UDI_ATTR_UBIT32 || len != 4 ||
	    UDI_ATTR32_GET(rd->attr) < need) {
		bind_done(rd, "too few registers", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (rd->is_clock)
		udi_pio_map(regs_mapped, gcb, 0, 0, need, clock_list,
			    NELEM(clock_list), rd->order, 0, 0);
	else
		udi_pio_map(regs_mapped, gcb, 0, 0, need, board_list,
			    NELEM(board_list), rd->order, 0, 0);
}

static void
got_big(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;

	rd->order = UDI_PIO_STRICTORDER;
	rd->order |= type == UDI_ATTR_BOOLEAN && len == 1 && rd->attr[0] ?
		UDI_PIO_BIG_ENDIAN : UDI_PIO_LITTLE_ENDIAN;
	udi_instance_attr_get(got_size, gcb, "plat_reg0_size", 0, rd->attr,
			      sizeof rd->attr);
}

static void
got_compatible(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;

	rd->is_clock = type == UDI_ATTR_STRING && len != 0 &&
		udi_strcmp((char *)rd->attr, "cdns,xtfpga-clock") == 0;
	udi_instance_attr_get(got_big, gcb, "plat_big_endian", 0, rd->attr,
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
	udi_instance_attr_get(got_compatible, UDI_GCB(cb), "compatible", 0,
			      rd->attr, sizeof rd->attr);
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
string_attr(udi_instance_attr_list_t *a, const char *name, const char *v)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, v);
	a->attr_length = (udi_ubit8_t)(udi_strlen(v) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	char locator[2];

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->next = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (!rd->running || rd->next >= (rd->is_clock ? SLOTS : 1)) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		locator[0] = (char)('0' + rd->next);
		locator[1] = '\0';
		string_attr(&a[0], "address_locator", locator);
		cb->child_ID = rd->next;
		if (rd->is_clock) {
			string_attr(&a[1], "identifier", "x_clk_slot");
			udi_strcpy(a[2].attr_name, "x_res_slot");
			UDI_ATTR32_SET(a[2].attr_value, rd->next);
			a[2].attr_length = 4;
			a[2].attr_type = UDI_ATTR_UBIT32;
			cb->attr_valid_length = 3;
		} else {
			string_attr(&a[1], "gio_type", GPIO_GIO_TYPE);
			cb->attr_valid_length = 2;
		}
		rd->next++;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK,
				  rd->is_clock ? OPS_CLK : OPS_GIO);
		return;
	case UDI_ENUMERATE_RELEASE:
		if (rd->is_clock && cb->child_ID < SLOTS)
			rd->slot[cb->child_ID].attached = FALSE;
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the children never change */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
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
	/* The children were unbound before, so nothing uses the registers. */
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
	child_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req,
	udi_gio_event_res_unused
};
static udi_x_clk_provider_ops_t clk_ops = {
	clk_event_ind, clk_attach_req, clk_detach_req, clk_req
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 3, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_GIO, META_GIO, UDI_GIO_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&gio_ops, op_flags },
	{ OPS_CLK, META_CLK, UDI_X_CLK_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&clk_ops, op_flags },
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
