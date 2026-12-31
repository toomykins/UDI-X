/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_nrf51_gpio/gpio.c -- UDI driver for the GPIO port of Nordic's
 * nRF51. A udi_gio provider with the shared GPIO operations
 * (common/gpio/gpio_gio.h). See PROVENANCE.md. One region, strict C90.
 *
 * Levels have set and clear registers, and each pin has a configuration
 * register of its own, which is read, changed and written. Every request is one
 * PIO transaction, with its parameters in the scratch space of its own control
 * block. The environment runs the transactions of a handle one after the
 * other, so the driver needs no queue. The pins belong to the board: neither
 * bind nor unbind changes any.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/gpio/gpio_gio.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2

#define CB_BUS_BIND	1
#define CB_GIO_XFER	2

#define PINS		32		/* without plat_ngpios. Also the most */

/* Registers, 32 bits wide. All but CNF have one bit per pin. */
#define OUT_LEVELS	0x504
#define OUTSET		0x508		/* a 1 sets the bit in OUT_LEVELS */
#define OUTCLR		0x50C
#define IN_LEVELS	0x510		/* 0 where the input is disconnected */
#define DIR		0x514
#define CNF(pin)	(0x700 + 4 * (pin))
#define  CNF_OUTPUT	0x00000001UL
#define  CNF_NO_INPUT	0x00000002UL	/* the input is disconnected */
#define  CNF_PULL	0x0000000CUL
#define   PULL_DOWN	0x00000004UL
#define   PULL_UP	0x0000000CUL
#define  CNF_NONE	0xF8F0		/* reserved, 0. Those from 18 on too */
#define REG_SIZE	0x780

/* ---- PIO ------------------------------------------------------------------- */

/* Words of the scratch space for L_CHANGE and L_FUNCTION, */
#define S_CNF		0	/* the pin's configuration register, or its value */
#define S_LOW		1	/* outputs that go low, */
#define S_HIGH		2	/* and high */
#define S_CHANGE	3	/* bits to change in the configuration, */
#define S_TO		4	/* and their new value */
/* and L_LEVELS */
#define S_IN		0
#define S_OUT		1
#define S_DIR		2
#define S_NO_INPUT	3	/* pins whose input is disconnected */
#define S_WORDS		5

#define GONE		1	/* result: nothing answers */

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define AND(r, s)	{ UDI_PIO_AND + (r), B4, (s) }
#define OR(r, s)	{ UDI_PIO_OR + (r), B4, (s) }
#define XOR(r, s)	{ UDI_PIO_XOR + (r), B4, (s) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* the same with the register's offset in a CPU register */
#define IN_AT(r, at)	{ UDI_PIO_IN_IND + (r), B4, (at) }
#define OUT_AT(r, at)	{ UDI_PIO_OUT_IND + (r), B4, (at) }
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R6, B4, (r) }
/* The configuration at R3 into R0. An absent block reads as all ones. */
#define CONFIG		IN_AT(R0, R3), MOV(R1, R0), ANDI(R1, CNF_NONE), \
			SKIPZ(R1), ENDI(GONE)

#define L_LEVELS	1
#define L_FUNCTION	2
#define L_CHANGE	3

static udi_pio_trans_t reg_list[] = {
	LABEL(L_LEVELS),
	IN(R1, IN_LEVELS), STORE(S_IN, R1),
	IN(R1, OUT_LEVELS), STORE(S_OUT, R1),
	IN(R1, DIR), STORE(S_DIR, R1),
	IMM(R2, 0), IMM(R3, CNF(0)), IMM(R5, 1),
	LABEL(10),				/* R5: the pin's bit */
	CONFIG,
	ANDI(R0, CNF_NO_INPUT), SKIPZ(R0), OR(R2, R5),
	ADDI(R3, 4), SHL(R5, 1), SKIPZ(R5), BR(10),
	STORE(S_NO_INPUT, R2),
	ENDI(0),

	LABEL(L_FUNCTION),
	LOAD(R3, S_CNF), CONFIG, STORE(S_CNF, R0),
	ENDI(0),

	/* The level is there before a pin becomes an output. */
	LABEL(L_CHANGE),
	LOAD(R3, S_CNF), CONFIG,
	LOAD(R1, S_LOW), OUT(R1, OUTCLR),
	LOAD(R1, S_HIGH), OUT(R1, OUTSET),
	LOAD(R2, S_CHANGE), SKIPNZ(R2), ENDI(0),
	LOAD(R1, S_TO),
	/* R0 with the bits of R2 from R1 */
	XOR(R1, R0), AND(R1, R2), XOR(R0, R1), OUT_AT(R0, R3),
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
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	udi_ubit32_t *s = gcb->scratch, value;
	udi_ubit8_t *bytes = gcb->scratch;

	(void)buf;
	if (st != UDI_OK || result != 0) {
		answer(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	switch (cb->op) {
	case GPIO_GIO_OP_LEVELS:
		/* An output that firmware set up may not be an input as well. */
		value = (s[S_IN] & ~s[S_NO_INPUT]) |
			(s[S_OUT] & s[S_DIR] & s[S_NO_INPUT]);
		if (rd->pins < 32)
			value &= (1UL << rd->pins) - 1;
		break;
	case GPIO_GIO_OP_FUNCTION:
		value = s[S_CNF] & CNF_OUTPUT ? GPIO_GIO_OUTPUT : GPIO_GIO_INPUT;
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

/* Turn a request into a trans list and its scratch words. */
static udi_status_t
prepare(rdata_t *rd, udi_gio_xfer_cb_t *cb, udi_index_t *label)
{
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t *s = UDI_GCB(cb)->scratch;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0, need = 0;
	udi_ubit32_t n = params->offset_lo, arg = params->offset_hi, most = 0;
	udi_ubit8_t bytes[8];

	switch (cb->op) {
	case GPIO_GIO_OP_LEVELS:
		*label = L_LEVELS;
		need = 4;
		break;
	case GPIO_GIO_OP_WRITE:
		*label = L_CHANGE;
		need = 8;
		break;
	case GPIO_GIO_OP_FUNCTION:
		*label = L_FUNCTION;
		need = 4;
		most = rd->pins - 1;
		break;
	case GPIO_GIO_OP_SET_FUNCTION:
	case GPIO_GIO_OP_SET_PULL:
		*label = L_CHANGE;
		most = rd->pins - 1;
		break;
	default:
		return UDI_STAT_NOT_SUPPORTED;
	}
	if (n > most || len != need || (need != 0 && arg != 0))
		return UDI_STAT_NOT_UNDERSTOOD;
	s[S_CNF] = CNF(n);			/* of pin 0 for a WRITE */
	s[S_LOW] = s[S_HIGH] = s[S_CHANGE] = s[S_TO] = 0;
	if (cb->op == GPIO_GIO_OP_WRITE) {
		udi_buf_read(cb->data_buf, 0, 8, bytes);
		s[S_LOW] = le32(bytes) & ~le32(bytes + 4);
		s[S_HIGH] = le32(bytes) & le32(bytes + 4);
		return rd->pins < 32 && le32(bytes) >> rd->pins != 0 ?
			UDI_STAT_NOT_UNDERSTOOD : UDI_OK;
	}
	if (cb->op == GPIO_GIO_OP_SET_PULL) {
		s[S_CHANGE] = CNF_PULL;
		s[S_TO] = arg == GPIO_GIO_PULL_UP ? PULL_UP :
			arg == GPIO_GIO_PULL_DOWN ? PULL_DOWN : 0;
		return arg == GPIO_GIO_PULL_UP || arg == GPIO_GIO_PULL_DOWN ||
			arg == GPIO_GIO_PULL_NONE ? UDI_OK : UDI_STAT_NOT_UNDERSTOOD;
	}
	if (cb->op == GPIO_GIO_OP_SET_FUNCTION) {
		/* The input is connected in any case. It shows what is on the pin. */
		s[S_CHANGE] = CNF_OUTPUT | CNF_NO_INPUT;
		switch (arg) {
		case GPIO_GIO_INPUT:
			break;
		case GPIO_GIO_OUTPUT:
			s[S_LOW] = 1UL << n;
			s[S_TO] = CNF_OUTPUT;
			break;
		case GPIO_GIO_OUTPUT | GPIO_GIO_HIGH:
			s[S_HIGH] = 1UL << n;
			s[S_TO] = CNF_OUTPUT;
			break;
		default:
			return UDI_STAT_NOT_UNDERSTOOD;
		}
	}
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
		udi_debug_printf("udi_nrf51_gpio: bind failed: %s\n", problem);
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
	(void)buf;
	if (st != UDI_OK || result != 0)
		bind_done(gcb->context, "no GPIO port", UDI_STAT_CANNOT_BIND);
	else
		bind_done(gcb->context, NULL, UDI_OK);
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
	udi_pio_trans(probed, gcb, h, L_LEVELS, NULL, NULL);
}

static void
got_pins(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	rd->pins = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(rd->attr) : PINS;
	if (rd->pins == 0 || rd->pins > PINS) {
		bind_done(rd, "impossible number of pins", UDI_STAT_CANNOT_BIND);
		return;
	}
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
	udi_instance_attr_get(got_pins, gcb, "plat_ngpios", 0, rd->attr,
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
