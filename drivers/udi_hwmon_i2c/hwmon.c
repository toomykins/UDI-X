/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_hwmon_i2c/hwmon.c -- sensors on an I2C bus: the UDI side. See
 * hwmon.h and PROVENANCE.md. One region, strict C90.
 */

#include "hwmon.h"

#define OPS_SENSOR	2
#define ATTRS		2

static const hwmon_chip_t chips[] = {
	{ "ti,tmp105", &hwmon_tmp105, 1, 0 },
	{ "ti,tmp421", &hwmon_tmp421, 2, 0x21 },
	{ "ti,tmp422", &hwmon_tmp421, 3, 0x22 },
	{ "ti,tmp423", &hwmon_tmp421, 4, 0x23 },
	{ "microchip,emc1413", &hwmon_emc141x, 3, 0x21 },
	{ "microchip,emc1414", &hwmon_emc141x, 4, 0x25 },
	{ "infineon,dps310", &hwmon_dps310, 2, 0 },
	{ "st,lsm303dlhc-magn", &hwmon_lsm303, 3, 0 }
};
#define N_CHIPS		(sizeof chips / sizeof chips[0])

/* ---- numbers ----------------------------------------------------------------------- */

udi_sbit32_t
hwmon_ratio(udi_sbit32_t n, udi_sbit32_t mul, udi_sbit32_t div)
{
	udi_sbit32_t product = n * mul;

	/* C90 leaves the rounding of negative quotients open. */
	return product < 0 ? -((-product + div / 2) / div) :
			     (product + div / 2) / div;
}

udi_sbit32_t
hwmon_signed(udi_ubit32_t word, unsigned bits)
{
	udi_ubit32_t sign = 1UL << (bits - 1), rest = sign - 1;

	return word & sign ? -(udi_sbit32_t)(~word & rest) - 1 :
			     (udi_sbit32_t)(word & rest);
}

/* ---- transfers ---------------------------------------------------------------------- */

void
hwmon_get(hwmon_t *h, unsigned reg, udi_ubit32_t n, hwmon_step_t *next)
{
	h->bytes[0] = (udi_ubit8_t)reg;
	h->next = next;
	i2c_client_start(&h->c, h->c.address, 1, n);
}

void
hwmon_put(hwmon_t *h, unsigned reg, udi_ubit32_t n, hwmon_step_t *next)
{
	h->bytes[0] = (udi_ubit8_t)reg;
	h->next = next;
	i2c_client_start(&h->c, h->c.address, 1 + n, 0);
}

void
hwmon_put_byte(hwmon_t *h, unsigned reg, unsigned value, hwmon_step_t *next)
{
	h->data[0] = (udi_ubit8_t)value;
	hwmon_put(h, reg, 1, next);
}

void
hwmon_wait(hwmon_t *h, udi_ubit32_t ms, hwmon_step_t *next)
{
	h->next = next;
	i2c_client_wait(&h->c, ms);
}

void
hwmon_restore(hwmon_t *h, unsigned reg, unsigned value)
{
	h->restore[h->n_restore].reg = (udi_ubit8_t)reg;
	h->restore[h->n_restore++].value = (udi_ubit8_t)value;
}

/* ---- the ends of a chain ------------------------------------------------------------- */

void
hwmon_found(hwmon_t *h)
{
	h->g.child = h->child;
	h->g.n = 1;
	h->g.size_lo = h->chip->channels;
	h->g.only = GIO_CHILDREN_ANY;
	h->g.open = TRUE;
	i2c_client_bound(&h->c, UDI_OK);
}

void
hwmon_refuse(hwmon_t *h, const char *why)
{
	udi_debug_printf("udi_hwmon_i2c: %s at 0x%02x: %s\n", h->c.compatible,
			 (unsigned)h->c.address, why);
	i2c_client_bound(&h->c, UDI_STAT_CANNOT_BIND);
}

void
hwmon_done(hwmon_t *h, udi_status_t st)
{
	gio_children_done(&h->g, st);
}

static void
reply(hwmon_t *h, udi_ubit32_t first, udi_ubit32_t second, udi_size_t size)
{
	unsigned i;

	for (i = 0; i < 4; i++) {
		h->reply[i] = (udi_ubit8_t)(first >> 8 * i);
		h->reply[4 + i] = (udi_ubit8_t)(second >> 8 * i);
	}
	gio_children_reply(&h->g, h->reply, size, h->c.path);
}

void
hwmon_value(hwmon_t *h, udi_sbit32_t value, udi_ubit32_t flags)
{
	reply(h, flags != 0 ? 0 : (udi_ubit32_t)value, flags, 8);
}

void
hwmon_limit(hwmon_t *h, udi_sbit32_t value)
{
	reply(h, (udi_ubit32_t)value, 0, 4);
}

/* ---- bind and unbind -------------------------------------------------------------------- */

void
i2c_client_ready(i2c_client_t *c)
{
	hwmon_t *h = (hwmon_t *)c;
	unsigned i;

	c->bytes = h->bytes;
	h->data = h->bytes + 1;
	for (i = 0; i < N_CHIPS; i++)
		if (udi_strcmp(chips[i].compatible, c->compatible) == 0) {
			h->chip = &chips[i];
			h->chip->family->bind(h);
			return;
		}
	hwmon_refuse(h, "not known");
}

/* Put back one register after the other, then go. */
static void
leave(hwmon_t *h)
{
	udi_mgmt_cb_t *cb = h->unbind;

	if (h->n_restore == 0) {
		h->unbind = NULL;
		i2c_client_release(&h->c, cb);
		return;
	}
	h->n_restore--;
	hwmon_put_byte(h, h->restore[h->n_restore].reg,
		       h->restore[h->n_restore].value, leave);
}

void
i2c_client_done(i2c_client_t *c, udi_status_t st)
{
	hwmon_t *h = (hwmon_t *)c;

	if (st == UDI_OK || h->unbind != NULL)
		h->next(h);
	else if (!h->g.open)
		hwmon_refuse(h, "no answer");
	else
		hwmon_done(h, st == UDI_STAT_TERMINATED ? st : UDI_STAT_HW_PROBLEM);
}

/* ---- requests ------------------------------------------------------------------------------ */

gio_children_t *
gio_children_of(void *rdata)
{
	return &((hwmon_t *)rdata)->g;
}

void
gio_children_start(void *rdata)
{
	hwmon_t *h = rdata;
	const hwmon_family_t *family = h->chip->family;
	udi_gio_xfer_cb_t *cb = h->g.req;
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t want, size = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_ubit32_t which = params->offset_hi, kind;
	udi_ubit8_t word[4];

	switch (cb->op) {
	case HWMON_GIO_OP_CHANNEL:
	case HWMON_GIO_OP_LIMIT:
	case HWMON_GIO_OP_SET_LIMIT:
		want = 4;
		break;
	case HWMON_GIO_OP_READ:
		want = 8;
		break;
	default:
		hwmon_done(h, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	h->channel = params->offset_lo;
	if (h->channel >= h->chip->channels || size != want) {
		hwmon_done(h, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	kind = family->kind(h);
	if (cb->op == HWMON_GIO_OP_LIMIT || cb->op == HWMON_GIO_OP_SET_LIMIT) {
		if ((which != HWMON_LIMIT_LOW && which != HWMON_LIMIT_HIGH) ||
		    (kind & which) == 0) {
			hwmon_done(h, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		h->high = which == HWMON_LIMIT_HIGH;
		if (cb->op == HWMON_GIO_OP_LIMIT) {
			family->limit(h);
			return;
		}
		udi_buf_read(cb->data_buf, 0, 4, word);
		h->value = hwmon_signed(word[0] | (udi_ubit32_t)word[1] << 8 |
					(udi_ubit32_t)word[2] << 16 |
					(udi_ubit32_t)word[3] << 24, 32);
		family->set_limit(h);
		return;
	}
	if (which != 0)
		hwmon_done(h, UDI_STAT_NOT_UNDERSTOOD);
	else if (cb->op == HWMON_GIO_OP_CHANNEL)
		reply(h, kind, 0, 4);
	else
		family->read(h);
}

/* ---- management ----------------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	hwmon_t *h = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		h->enumerated = FALSE;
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
	if (!h->g.open || h->enumerated) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	h->enumerated = TRUE;
	a = gio_children_string(a, "gio_type", HWMON_GIO_TYPE);
	a = gio_children_string(a, "address_locator", "0");
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = 0;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_SENSOR);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	hwmon_t *h = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The child is gone by now, and so are its requests. */
	h->g.open = FALSE;
	h->unbind = cb;
	leave(h);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ---------------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static const udi_ubit8_t op_flags[8] = { 0 };
static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, ATTRS, sizeof (hwmon_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	I2C_CLIENT_OPS(op_flags),
	GIO_CHILDREN_OPS(OPS_SENSOR, I2C_META, op_flags),
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	I2C_CLIENT_CBS,
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
