/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_bcm2835_gpio/gpio.c -- UDI driver for the 54 pins of the
 * BCM2835, BCM2836 and BCM2837 (Raspberry Pi 1 to 3 and Zero). A udi_gio
 * provider with the shared GPIO operations (common/gpio/gpio_gio.h). See
 * PROVENANCE.md. One region, strict C90.
 *
 * Every request is one PIO transaction, with its parameters in the scratch
 * space of its own control block. The environment runs the transactions of a
 * handle one after the other, so a read-modify-write cannot be interrupted and
 * the driver needs no queue. The pins belong to the board: neither bind nor
 * unbind changes any.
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

#define PINS		54
#define BANKS		2

/* Registers, 32 bits wide. Those with a bit per pin come in pairs. */
#define GPFSEL0		0x00		/* 3 bits per pin, 10 pins in each of 6 */
#define  FSEL_RESERVED	0xC0000000UL
#define GPSET0		0x1C
#define GPCLR0		0x28
#define GPLEV0		0x34
#define GPPUD		0x94
#define  PUD_OFF	0
#define  PUD_DOWN	1
#define  PUD_UP		2
#define GPPUDCLK0	0x98
#define REG_SIZE	0xA0

/* ---- PIO ------------------------------------------------------------------- */

/* Words of the scratch space. Registers are given by their offsets. */
#define S_REG		0	/* a register to read, or to change */
#define S_KEEP		1	/* its bits that stay */
#define S_VALUE		2	/* the others. Or what was read */
#define S_FIRST		3	/* another one to write before, 0: none */
#define S_FIRST_BITS	4
#define S_WORDS		5

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* the same with the register's offset in a CPU register */
#define IN_AT(r, at)	{ UDI_PIO_IN_IND + (r), B4, (at) }
#define OUT_AT(r, at)	{ UDI_PIO_OUT_IND + (r), B4, (at) }
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R6, B4, (r) }

/*
 * The pull control has to be stable for 150 cycles before and during the
 * clock pulse that stores it in the pin. The manual does not say of which
 * clock. This is enough even for the 19.2 MHz of the oscillator, the slowest
 * one, and the core usually has 250 MHz or more.
 */
#define PULL_US		10

#define L_READ		1
#define L_WRITE		2
#define L_FUNCTION	3
#define L_PULL		4

static udi_pio_trans_t reg_list[] = {
	LABEL(L_READ),
	LOAD(R0, S_REG), IN_AT(R1, R0), STORE(S_VALUE, R1),
	ENDI(0),

	/* the pins that go low, then those that go high */
	LABEL(L_WRITE),
	LOAD(R0, S_FIRST), LOAD(R1, S_FIRST_BITS), OUT_AT(R1, R0),
	LOAD(R0, S_REG), LOAD(R1, S_VALUE), OUT_AT(R1, R0),
	ENDI(0),

	LABEL(L_FUNCTION),
	/* An output's first level is stored before the pin becomes one. */
	LOAD(R0, S_FIRST), SKIPNZ(R0), BR(10),
	LOAD(R1, S_FIRST_BITS), OUT_AT(R1, R0),
	LABEL(10),
	LOAD(R0, S_REG), IN_AT(R1, R0),
	LOAD(R2, S_KEEP), { UDI_PIO_AND + R2, B4, R1 },	/* the pin as input */
	LOAD(R3, S_VALUE), { UDI_PIO_OR + R3, B4, R2 },
	{ UDI_PIO_XOR + R1, B4, R3 },
	/* An output that stays one must not float in between. */
	SKIPNZ(R1), BR(11),
	/* Between any other two functions the pin is an input for a moment, so
	 * that it never has a third one. */
	OUT_AT(R2, R0), OUT_AT(R3, R0),
	LABEL(11),
	ENDI(0),

	LABEL(L_PULL),
	LOAD(R0, S_REG), LOAD(R1, S_KEEP), LOAD(R2, S_VALUE), IMM(R3, 0),
	OUT(R2, GPPUD), DELAY(PULL_US),
	OUT_AT(R1, R0), DELAY(PULL_US),
	OUT(R3, GPPUD), OUT_AT(R3, R0),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* GPFSEL's codes by function: input, output, ALT0 to ALT5. */
static const udi_ubit8_t fsel_code[8] = { 0, 1, 4, 5, 6, 7, 3, 2 };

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
	udi_ubit32_t *s = gcb->scratch, value, code;
	udi_ubit8_t *bytes = gcb->scratch;

	(void)buf;
	(void)result;
	if (st != UDI_OK) {
		answer(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	value = s[S_VALUE];
	switch (cb->op) {
	case GPIO_GIO_OP_LEVELS:
		value &= s[S_KEEP];
		break;
	case GPIO_GIO_OP_FUNCTION:
		code = value >> s[S_KEEP] & 7;
		for (value = 0; fsel_code[value] != code; value++)
			;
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
prepare(udi_gio_xfer_cb_t *cb, udi_index_t *label)
{
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t *s = UDI_GCB(cb)->scratch;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_ubit32_t n = params->offset_lo, arg = params->offset_hi;
	udi_ubit32_t exist, shift, bank = n / 32;
	udi_ubit8_t bytes[8];

	switch (cb->op) {
	case GPIO_GIO_OP_LEVELS:
	case GPIO_GIO_OP_WRITE:
		if (n >= BANKS || arg != 0 || len != (cb->op == GPIO_GIO_OP_WRITE ? 8 : 4))
			return UDI_STAT_NOT_UNDERSTOOD;
		exist = n == 0 ? 0xFFFFFFFFUL : (1UL << (PINS - 32)) - 1;
		if (cb->op == GPIO_GIO_OP_LEVELS) {
			s[S_REG] = GPLEV0 + 4 * n;
			s[S_KEEP] = exist;
			*label = L_READ;
			return UDI_OK;
		}
		udi_buf_read(cb->data_buf, 0, 8, bytes);
		if ((le32(bytes) & ~exist) != 0)
			return UDI_STAT_NOT_UNDERSTOOD;
		s[S_FIRST] = GPCLR0 + 4 * n;
		s[S_FIRST_BITS] = le32(bytes) & ~le32(bytes + 4);
		s[S_REG] = GPSET0 + 4 * n;
		s[S_VALUE] = le32(bytes) & le32(bytes + 4);
		*label = L_WRITE;
		return UDI_OK;
	case GPIO_GIO_OP_FUNCTION:
	case GPIO_GIO_OP_SET_FUNCTION:
		s[S_REG] = GPFSEL0 + n / 10 * 4;
		shift = n % 10 * 3;
		if (cb->op == GPIO_GIO_OP_FUNCTION) {
			if (n >= PINS || arg != 0 || len != 4)
				return UDI_STAT_NOT_UNDERSTOOD;
			s[S_KEEP] = shift;
			*label = L_READ;
			return UDI_OK;
		}
		s[S_FIRST] = 0;
		if ((arg & ~(udi_ubit32_t)GPIO_GIO_HIGH) == GPIO_GIO_OUTPUT) {
			s[S_FIRST] = (arg & GPIO_GIO_HIGH ? GPSET0 : GPCLR0) + 4 * bank;
			s[S_FIRST_BITS] = 1UL << n % 32;
			arg = GPIO_GIO_OUTPUT;
		}
		if (n >= PINS || arg >= sizeof fsel_code || len != 0)
			return UDI_STAT_NOT_UNDERSTOOD;
		s[S_KEEP] = ~(7UL << shift);
		s[S_VALUE] = (udi_ubit32_t)fsel_code[arg] << shift;
		*label = L_FUNCTION;
		return UDI_OK;
	case GPIO_GIO_OP_SET_PULL:
		if (n >= PINS || arg > GPIO_GIO_PULL_DOWN || len != 0)
			return UDI_STAT_NOT_UNDERSTOOD;
		s[S_REG] = GPPUDCLK0 + 4 * bank;
		s[S_KEEP] = 1UL << n % 32;
		s[S_VALUE] = arg == GPIO_GIO_PULL_UP ? PUD_UP :
			     arg == GPIO_GIO_PULL_DOWN ? PUD_DOWN : PUD_OFF;
		*label = L_PULL;
		return UDI_OK;
	default:
		return UDI_STAT_NOT_SUPPORTED;
	}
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
	udi_gio_bind_ack(cb, PINS, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->child_bound = FALSE;
	/* A transaction takes 20 us at most. It is not cut short. */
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
	udi_status_t st = rd->child_bound ? prepare(cb, &label) : UDI_STAT_TERMINATED;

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
		udi_debug_printf("udi_bcm2835_gpio: bind failed: %s\n", problem);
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
	/* An absent block reads as all ones, and here two bits are always 0. */
	if (st != UDI_OK || (s[S_VALUE] & FSEL_RESERVED) != 0)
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
	s[S_REG] = GPFSEL0;
	udi_pio_trans(probed, gcb, h, L_READ, NULL, NULL);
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
