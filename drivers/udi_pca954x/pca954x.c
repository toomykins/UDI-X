/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_pca954x/pca954x.c -- I2C bus multiplexers. See PROVENANCE.md.
 * One region, strict C90.
 *
 * The chip has one register, with a bit for each channel. What is written to
 * it is in force from the STOP on: the slaves behind the channel are then on
 * the bus above, as if there were no multiplexer. So for each request the
 * driver connects the channel, passes the request on and disconnects it. The
 * bus is held meanwhile, for otherwise another slave with the same address
 * could be on it, behind a second multiplexer.
 */

#define UDI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include "../common/i2c/i2c_client.h"
#include "../common/gio/gio_children.h"

#define OPS_CHANNEL	2
#define CHANNELS_MAX	8
#define ATTRS		3
#define OFF_TRIES	3

enum { BIND_OFF, BIND_CHECK, SELECT, REQUEST, OFF };

typedef struct {
	i2c_client_t	c;		/* first: i2c_client.h */
	gio_children_t	g;
	gio_child_t	child[CHANNELS_MAX];
	udi_ubit32_t	enum_pos;
	int		state;
	udi_status_t	result;		/* of the request */
	udi_ubit8_t	tries;
	udi_ubit8_t	bytes[1];
} rdata_t;

/* Write the register. */
static void
channels(rdata_t *rd, int state, udi_ubit8_t mask, udi_ubit32_t flags)
{
	rd->state = state;
	rd->bytes[0] = mask;
	i2c_client_start(&rd->c, rd->c.address | flags, 1, 0);
}

/* ---- bind ------------------------------------------------------------------------- */

void
i2c_client_ready(i2c_client_t *c)
{
	rdata_t *rd = (rdata_t *)c;

	c->bytes = rd->bytes;
	/* Firmware may have left a channel connected. */
	channels(rd, BIND_OFF, 0, 0);
}

static void
checked(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK || rd->bytes[0] != 0) {
		udi_debug_printf("udi_pca954x: no %s at 0x%02x, status %u, register %02x\n",
				 rd->c.compatible, (unsigned)rd->c.address,
				 (unsigned)st, (unsigned)rd->bytes[0]);
		i2c_client_bound(&rd->c, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->g.child = rd->child;
	rd->g.n = udi_strcmp(rd->c.compatible, "nxp,pca9546") == 0 ? 4 : 8;
	rd->g.size_lo = rd->c.max;
	rd->g.only = GIO_CHILDREN_ANY;
	rd->g.open = TRUE;
	i2c_client_bound(&rd->c, UDI_OK);
}

/* ---- transfers -------------------------------------------------------------------- */

gio_children_t *
gio_children_of(void *rdata)
{
	return &((rdata_t *)rdata)->g;
}

void
gio_children_start(void *rdata)
{
	rdata_t *rd = rdata;
	udi_gio_xfer_cb_t *cb = rd->g.req;
	udi_ubit32_t lo;

	if (cb->op != I2C_GIO_OP_XFER) {
		gio_children_done(&rd->g, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	/* The multiplexer itself answers to its address on every channel. */
	lo = ((udi_gio_rw_params_t *)cb->tr_params)->offset_lo;
	if ((lo & ~(I2C_GIO_ADDR | I2C_GIO_COUNTED)) != 0 ||
	    (lo & I2C_GIO_ADDR) == rd->c.address) {
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	rd->tries = 0;
	channels(rd, SELECT, (udi_ubit8_t)(1U << rd->g.from), I2C_SLAVE_HOLD);
}

void
i2c_client_done(i2c_client_t *c, udi_status_t st)
{
	rdata_t *rd = (rdata_t *)c;
	udi_gio_xfer_cb_t *cb = rd->g.req;
	udi_gio_rw_params_t *params;
	udi_buf_t *buf;

	switch (rd->state) {
	case BIND_OFF:
		if (st != UDI_OK) {
			checked(rd, st);
			return;
		}
		rd->state = BIND_CHECK;
		i2c_client_start(c, c->address, 0, 1);
		return;
	case BIND_CHECK:
		checked(rd, st);
		return;
	case SELECT:
		if (st != UDI_OK) {
			/* For the client, no answer from the multiplexer is
			 * not the same as none from its slave. */
			rd->result = st == UDI_STAT_NOT_RESPONDING ?
				     UDI_STAT_HW_PROBLEM : st;
			break;
		}
		params = cb->tr_params;
		buf = cb->data_buf;
		cb->data_buf = NULL;
		rd->state = REQUEST;
		i2c_client_forward(c, params->offset_lo | I2C_SLAVE_HOLD,
				   params->offset_hi, buf);
		return;
	case REQUEST:
		cb->data_buf = c->buf;
		c->buf = NULL;
		rd->result = st;
		break;
	default:
		if (st == UDI_OK) {
			gio_children_done(&rd->g, rd->result);
			return;
		}
		if (++rd->tries == OFF_TRIES) {
			/* The next request writes the register again. */
			udi_debug_printf("udi_pca954x: channel %u stays connected, status %u\n",
					 (unsigned)rd->g.from, (unsigned)st);
			gio_children_done(&rd->g, rd->result);
			return;
		}
	}
	/* This ends the hold when it succeeds, or at the last try. As long as
	 * the channel is connected nobody else should use the bus. */
	channels(rd, OFF, 0, rd->tries + 1 < OFF_TRIES ? I2C_SLAVE_HOLD_FAILED : 0);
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
	char locator[4];

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		break;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the children never change */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	if (!rd->g.open || rd->enum_pos == rd->g.n) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	a = gio_children_string(a, "gio_type", I2C_GIO_TYPE);
	a = gio_children_ubit32(a, "i2c_channel", rd->enum_pos);
	udi_snprintf(locator, sizeof locator, "%u", (unsigned)rd->enum_pos);
	a = gio_children_string(a, "address_locator", locator);
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = rd->enum_pos++;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_CHANNEL);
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
	/* The children are gone by now, and so are their requests. No channel
	 * is connected between requests. */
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
	GIO_CHILDREN_OPS(OPS_CHANNEL, I2C_META, op_flags),
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	I2C_CLIENT_CBS,
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
