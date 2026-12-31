/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_pca95xx/pca95xx.c -- the I/O expander MAX7310 and the LED driver
 * PCA9552 as GPIO controllers. See PROVENANCE.md. One region, strict C90.
 *
 * A request is one or more register writes, which are planned first and then
 * sent one after the other. What the driver knows of the registers changes
 * when all of them have succeeded. Each write replaces a whole register, and
 * after a failure the next request writes all of them, which repairs what
 * the failed one has left.
 */

#define UDI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include "../common/i2c/i2c_client.h"
#include "../common/gio/gio_children.h"
#include "../common/gpio/gpio_gio.h"
#include "pca9552_gio.h"

#define OPS_PINS	2
#define ATTRS		2

/* MAX7310. It takes one data byte in a write. */
#define MAX_INPUT	0
#define MAX_OUTPUT	1
#define MAX_POLARITY	2	/* 1: the input register shows it inverted */
#define MAX_CONFIG	3	/* 1: input */

/* PCA9552 */
#define PCA_INPUT0	0
#define PCA_PSC0	2	/* prescaler and PWM of blinker 0, then of 1 */
#define PCA_LS0		6	/* two bits for each pin, in four registers */
#define PCA_NEXT	0x10	/* go on with the next register after a byte */
#define LS_LOW		0	/* the LED is lit */
#define LS_OFF		1	/* open, a resistor makes it high */
#define LS_BLINK(n)	(2 + (n))

#define PLAN		3
#define WRITE_MAX	5

/* What a chip is told, or was. */
typedef struct {
	udi_ubit32_t	level;		/* of outputs */
	udi_ubit32_t	output;		/* a bit for each pin */
	udi_ubit32_t	blink[2];	/* PCA9552: pins with a blinker */
} pins_t;

enum { BIND_OUTPUT, BIND_CONFIG, BIND_POLARITY, BIND_CHECK, BIND_LS,
       WRITING, READING };

typedef struct {
	i2c_client_t	c;		/* first: i2c_client.h */
	gio_children_t	g;
	gio_child_t	child[1];
	udi_boolean_t	is_pca;
	udi_boolean_t	enumerated;
	int		state;
	pins_t		now, new;
	udi_boolean_t	unsure;		/* a write failed: the pins may not be as in now */

	struct {
		udi_ubit8_t	n;
		udi_ubit8_t	byte[WRITE_MAX];
	} plan[PLAN];
	udi_ubit32_t	n_plan, at;

	udi_ubit32_t	levels;		/* read so far */
	udi_ubit8_t	bytes[WRITE_MAX];
	udi_ubit8_t	reply[4];
} rdata_t;

static void
read_register(rdata_t *rd, int state, udi_ubit8_t reg, udi_ubit32_t n)
{
	rd->state = state;
	rd->bytes[0] = reg;
	i2c_client_start(&rd->c, rd->c.address, 1, n);
}

/* ---- bind ------------------------------------------------------------------------- */

void
i2c_client_ready(i2c_client_t *c)
{
	rdata_t *rd = (rdata_t *)c;

	c->bytes = rd->bytes;
	rd->is_pca = udi_strcmp(c->compatible, "nxp,pca9552") == 0;
	if (rd->is_pca)
		read_register(rd, BIND_LS, PCA_LS0 | PCA_NEXT, 4);
	else
		read_register(rd, BIND_OUTPUT, MAX_OUTPUT, 1);
}

static void
refuse(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_debug_printf("udi_pca95xx: %s at 0x%02x %s, status %u\n",
			 rd->c.compatible, (unsigned)rd->c.address, why, (unsigned)st);
	i2c_client_bound(&rd->c, UDI_STAT_CANNOT_BIND);
}

static void
found(rdata_t *rd)
{
	rd->g.child = rd->child;
	rd->g.n = 1;
	rd->g.size_lo = rd->is_pca ? 16 : 8;
	rd->g.only = GIO_CHILDREN_ANY;
	rd->g.open = TRUE;
	i2c_client_bound(&rd->c, UDI_OK);
}

/* Neither chip has an ID. The pins stay as they are. */
static void
bind_step(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t pin, bit;

	if (st != UDI_OK) {
		refuse(rd, "does not answer", st);
		return;
	}
	switch (rd->state) {
	case BIND_OUTPUT:
		rd->now.level = rd->bytes[1];
		read_register(rd, BIND_CONFIG, MAX_CONFIG, 1);
		return;
	case BIND_CONFIG:
		rd->now.output = ~(udi_ubit32_t)rd->bytes[1] & 0xFF;
		/* After a reset half of the inputs are inverted. */
		rd->state = BIND_POLARITY;
		rd->bytes[0] = MAX_POLARITY;
		rd->bytes[1] = 0;
		i2c_client_start(&rd->c, rd->c.address, 2, 0);
		return;
	case BIND_POLARITY:
		read_register(rd, BIND_CHECK, MAX_POLARITY, 1);
		return;
	case BIND_CHECK:
		if (rd->bytes[1] != 0) {
			refuse(rd, "does not keep a register", st);
			return;
		}
		break;
	default:
		/* An open pin can be an input or a high output. It is the same
		 * for the chip. */
		for (pin = 0; pin < 16; pin++) {
			bit = 1UL << pin;
			switch (rd->bytes[1 + pin / 4] >> pin % 4 * 2 & 3) {
			case LS_LOW:
				rd->now.output |= bit;
				break;
			case LS_OFF:
				break;
			case LS_BLINK(0):
				rd->now.blink[0] |= bit;
				break;
			default:
				rd->now.blink[1] |= bit;
			}
		}
	}
	found(rd);
}

/* ---- plans ------------------------------------------------------------------------- */

static udi_ubit8_t *
plan(rdata_t *rd, udi_ubit8_t reg, udi_ubit8_t n_data)
{
	udi_ubit8_t *byte = rd->plan[rd->n_plan].byte;

	rd->plan[rd->n_plan++].n = (udi_ubit8_t)(1 + n_data);
	byte[0] = reg;
	return byte + 1;
}

/* All LED selectors of a PCA9552. */
static void
plan_selectors(rdata_t *rd, const pins_t *p)
{
	udi_ubit8_t *ls = plan(rd, PCA_LS0 | PCA_NEXT, 4);
	udi_ubit32_t pin, bit;
	unsigned value;

	udi_memset(ls, 0, 4);
	for (pin = 0; pin < 16; pin++) {
		bit = 1UL << pin;
		if (p->blink[0] & bit)
			value = LS_BLINK(0);
		else if (p->blink[1] & bit)
			value = LS_BLINK(1);
		else if (p->output & ~p->level & bit)
			value = LS_LOW;
		else
			value = LS_OFF;
		ls[pin / 4] = (udi_ubit8_t)(ls[pin / 4] | value << pin % 4 * 2);
	}
}

/* Levels and directions of a MAX7310. The level is there before the pin
 * becomes an output. QEMU's model only stores levels of outputs, so it needs
 * them afterwards. For the chip that is no change. */
static void
plan_all(rdata_t *rd)
{
	*plan(rd, MAX_OUTPUT, 1) = (udi_ubit8_t)rd->new.level;
	*plan(rd, MAX_CONFIG, 1) = (udi_ubit8_t)~rd->new.output;
	*plan(rd, MAX_OUTPUT, 1) = (udi_ubit8_t)rd->new.level;
}

static void
plan_levels(rdata_t *rd)
{
	pins_t low = rd->new;

	if (!rd->is_pca) {
		if (rd->unsure)
			plan_all(rd);
		else
			*plan(rd, MAX_OUTPUT, 1) = (udi_ubit8_t)rd->new.level;
		return;
	}
	/* The four registers take effect one after the other. */
	low.level &= rd->now.level;
	if (low.level != rd->new.level)
		plan_selectors(rd, &low);
	plan_selectors(rd, &rd->new);
}

static udi_status_t
plan_function(rdata_t *rd, udi_ubit32_t pin, udi_ubit32_t function)
{
	udi_ubit32_t bit = 1UL << pin;
	pins_t *p = &rd->new;

	p->output &= ~bit;
	p->blink[0] &= ~bit;
	p->blink[1] &= ~bit;
	switch (function) {
	case GPIO_GIO_INPUT:
		break;
	case GPIO_GIO_OUTPUT:
		p->output |= bit;
		p->level &= ~bit;
		break;
	case GPIO_GIO_OUTPUT | GPIO_GIO_HIGH:
		p->output |= bit;
		p->level |= bit;
		break;
	case GPIO_GIO_ALT(0):
	case GPIO_GIO_ALT(1):
		if (!rd->is_pca)
			return UDI_STAT_NOT_UNDERSTOOD;
		p->blink[function - GPIO_GIO_ALT(0)] |= bit;
		break;
	default:
		return UDI_STAT_NOT_UNDERSTOOD;
	}
	if (rd->is_pca) {
		plan_selectors(rd, p);
		return UDI_OK;
	}
	if ((p->output & bit) || rd->unsure)
		plan_all(rd);
	else
		*plan(rd, MAX_CONFIG, 1) = (udi_ubit8_t)~p->output;
	return UDI_OK;
}

/* ---- requests ----------------------------------------------------------------------- */

gio_children_t *
gio_children_of(void *rdata)
{
	return &((rdata_t *)rdata)->g;
}

static void
reply_word(rdata_t *rd, udi_ubit32_t word)
{
	rd->reply[0] = (udi_ubit8_t)word;
	rd->reply[1] = (udi_ubit8_t)(word >> 8);
	rd->reply[2] = (udi_ubit8_t)(word >> 16);
	rd->reply[3] = (udi_ubit8_t)(word >> 24);
	gio_children_reply(&rd->g, rd->reply, 4, rd->c.path);
}

static void
next_write(rdata_t *rd)
{
	if (rd->at == rd->n_plan) {
		rd->now = rd->new;
		rd->unsure = FALSE;
		gio_children_done(&rd->g, UDI_OK);
		return;
	}
	rd->state = WRITING;
	udi_memcpy(rd->bytes, rd->plan[rd->at].byte, WRITE_MAX);
	i2c_client_start(&rd->c, rd->c.address, rd->plan[rd->at++].n, 0);
}

static udi_ubit32_t
function_of(const rdata_t *rd, udi_ubit32_t pin)
{
	udi_ubit32_t bit = 1UL << pin;

	if (rd->now.blink[0] & bit)
		return GPIO_GIO_ALT(0);
	if (rd->now.blink[1] & bit)
		return GPIO_GIO_ALT(1);
	return rd->now.output & bit ? GPIO_GIO_OUTPUT : GPIO_GIO_INPUT;
}

void
gio_children_start(void *rdata)
{
	rdata_t *rd = rdata;
	udi_gio_xfer_cb_t *cb = rd->g.req;
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t lo = params->offset_lo, hi = params->offset_hi, mask, levels;
	udi_ubit32_t pins = rd->g.size_lo;
	udi_size_t size = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_status_t st = UDI_STAT_NOT_UNDERSTOOD;
	udi_ubit8_t word[8], *blinker;

	rd->new = rd->now;
	rd->n_plan = rd->at = 0;
	switch (cb->op) {
	case GPIO_GIO_OP_LEVELS:
		if (lo != 0 || hi != 0 || size != 4)
			break;
		rd->levels = 0;
		read_register(rd, READING, rd->is_pca ? PCA_INPUT0 : MAX_INPUT, 1);
		return;
	case GPIO_GIO_OP_FUNCTION:
		if (lo >= pins || hi != 0 || size != 4)
			break;
		reply_word(rd, function_of(rd, lo));
		return;
	case GPIO_GIO_OP_WRITE:
		if (lo != 0 || hi != 0 || size != 8)
			break;
		udi_buf_read(cb->data_buf, 0, 8, word);
		mask = word[0] | (udi_ubit32_t)word[1] << 8;
		levels = word[4] | (udi_ubit32_t)word[5] << 8;
		if (word[2] != 0 || word[3] != 0 || mask >> pins != 0)
			break;		/* no such pin */
		rd->new.level = (rd->now.level & ~mask) | (levels & mask);
		plan_levels(rd);
		st = UDI_OK;
		break;
	case GPIO_GIO_OP_SET_FUNCTION:
		if (lo < pins && size == 0)
			st = plan_function(rd, lo, hi);
		break;
	case PCA9552_GIO_OP_BLINKER:
		if (!rd->is_pca) {
			st = UDI_STAT_NOT_SUPPORTED;
			break;
		}
		if (lo > 1 || hi > 0xFFFF || size != 0)
			break;
		blinker = plan(rd, (udi_ubit8_t)((PCA_PSC0 + 2 * lo) | PCA_NEXT), 2);
		blinker[0] = (udi_ubit8_t)(hi >> 8);
		blinker[1] = (udi_ubit8_t)hi;
		st = UDI_OK;
		break;
	default:			/* also GPIO_GIO_OP_SET_PULL */
		st = UDI_STAT_NOT_SUPPORTED;
	}
	if (st == UDI_OK)
		next_write(rd);
	else
		gio_children_done(&rd->g, st);
}

void
i2c_client_done(i2c_client_t *c, udi_status_t st)
{
	rdata_t *rd = (rdata_t *)c;

	if (!rd->g.open) {
		bind_step(rd, st);
		return;
	}
	if (st != UDI_OK) {
		if (rd->state == WRITING)
			rd->unsure = TRUE;
		gio_children_done(&rd->g, st == UDI_STAT_TERMINATED ?
				  st : UDI_STAT_HW_PROBLEM);
		return;
	}
	if (rd->state == WRITING) {
		next_write(rd);
		return;
	}
	if (rd->bytes[0] == PCA_INPUT0 && rd->is_pca) {
		rd->levels = rd->bytes[1];
		read_register(rd, READING, PCA_INPUT0 + 1, 1);
		return;
	}
	reply_word(rd, rd->levels | (udi_ubit32_t)rd->bytes[1] <<
			(rd->is_pca ? 8 : 0));
}

/* ---- management -------------------------------------------------------------------- */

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
		rd->enumerated = FALSE;
		break;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the child never changes */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	if (!rd->g.open || rd->enumerated) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	rd->enumerated = TRUE;
	a = gio_children_string(a, "gio_type", GPIO_GIO_TYPE);
	a = gio_children_string(a, "address_locator", "0");
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = 0;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_PINS);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The child is gone by now, and so are its requests. */
	rd->g.open = FALSE;
	i2c_client_release(&rd->c, cb);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static const udi_ubit8_t op_flags[8] = { 0 };
static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, ATTRS, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	I2C_CLIENT_OPS(op_flags),
	GIO_CHILDREN_OPS(OPS_PINS, I2C_META, op_flags),
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	I2C_CLIENT_CBS,
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
