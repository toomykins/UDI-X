/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_i2cbus/i2cbus.c -- the slaves on an I2C bus, between the driver
 * of the controller (common/i2c/i2c_gio.h) and those of the chips
 * (common/i2c/i2c_slave.h). See PROVENANCE.md. One region, strict C90.
 *
 * It has one transfer on the way to the controller at a time, which is all a
 * bus can do, and keeps the others in a queue for each child. The buffer of a
 * request travels down and up again, and is never copied.
 */

#define UDI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include "../common/i2c/i2c_client.h"
#include "../common/gio/gio_children.h"

#define OPS_SLAVE	2
#define HOLDS		(I2C_SLAVE_HOLD | I2C_SLAVE_HOLD_FAILED)
#define ATTRS		(5 + I2C_SLAVE_MAX)	/* of a child, at most */

/* An entry of the description, "<compatible>@<place>" and options. The place
 * is that from this bus on. */
typedef struct {
	char		text[UDI_MAX_ATTR_SIZE];
	udi_ubit8_t	at;		/* index of the '@' */
	udi_ubit8_t	rest;		/* of the '.' after the address, or 0 */
	udi_ubit8_t	address;	/* the first in the place */
	udi_boolean_t	usable;		/* it is on this bus and well-formed */
	udi_boolean_t	read_only;
} entry_t;

typedef struct {
	i2c_client_t	c;		/* first: i2c_client.h */
	gio_children_t	g;
	gio_child_t	child[I2C_SLAVE_MAX];	/* one for each entry */
	entry_t		entry[I2C_SLAVE_MAX];
	udi_ubit32_t	n;
	udi_ubit32_t	enum_pos;
	udi_ubit8_t	attr[4];	/* a ubit32 as attributes have it */
	udi_ubit32_t	channel;	/* of a multiplexer */
	udi_boolean_t	is_channel;
	char		name[UDI_MAX_ATTR_NAMELEN];
} rdata_t;

/* ---- the description ------------------------------------------------------------ */

/* A hexadecimal number of one or two digits at text[*pos], which moves on. */
static udi_boolean_t
number(const char *text, udi_ubit32_t *pos, udi_ubit32_t *value)
{
	udi_ubit32_t i, digit;
	char ch;

	*value = 0;
	for (i = 0; i < 3; i++) {
		ch = text[*pos];
		if (ch >= '0' && ch <= '9')
			digit = (udi_ubit32_t)(ch - '0');
		else if (ch >= 'a' && ch <= 'f')
			digit = (udi_ubit32_t)(ch - 'a') + 10;
		else
			break;
		*value = *value << 4 | digit;
		++*pos;
	}
	return i == 1 || i == 2;
}

static void
drop(char *text, udi_ubit32_t from, udi_ubit32_t to)
{
	while ((text[from] = text[to]) != '\0') {
		from++;
		to++;
	}
}

/* Take an entry apart. FALSE: it makes no sense. */
static udi_boolean_t
parse(rdata_t *rd, entry_t *e)
{
	udi_ubit32_t pos = 0, value;

	e->usable = e->read_only = FALSE;
	e->rest = 0;
	while (e->text[pos] != '@' && e->text[pos] != '\0')
		pos++;
	if (pos == 0 || e->text[pos] == '\0')
		return FALSE;
	e->at = (udi_ubit8_t)pos++;
	if (rd->is_channel) {
		if (!number(e->text, &pos, &value) || e->text[pos] != '.')
			return FALSE;
		if (value != rd->channel)
			return TRUE;		/* for another channel */
		drop(e->text, (udi_ubit32_t)e->at + 1, pos + 1);
		pos = (udi_ubit32_t)e->at + 1;
	}
	/* Below 8 and above 0x77 are the reserved addresses. */
	if (!number(e->text, &pos, &value) || value < 0x08 || value > 0x77)
		return FALSE;
	e->address = (udi_ubit8_t)value;
	if (e->text[pos] == '.')
		e->rest = (udi_ubit8_t)pos;
	else if (udi_strcmp(e->text + pos, ",ro") == 0)
		e->read_only = TRUE;
	else if (e->text[pos] != '\0')
		return FALSE;
	e->usable = TRUE;
	return TRUE;
}

/* The slave with this address: an index, or rd->n. */
static udi_ubit32_t
slave_at(const rdata_t *rd, udi_ubit32_t address)
{
	udi_ubit32_t i;

	for (i = 0; i < rd->n; i++)
		if (rd->entry[i].usable && rd->entry[i].rest == 0 &&
		    rd->entry[i].address == address)
			break;
	return i;
}

static void
check_entries(rdata_t *rd)
{
	udi_ubit32_t i, k;
	entry_t *e;

	for (i = 0; i < rd->n; i++) {
		e = &rd->entry[i];
		k = slave_at(rd, e->address);
		if (!e->usable || k == i)
			continue;
		if (e->rest == 0)
			udi_debug_printf("udi_i2cbus: %s ignored, the address is taken\n",
					 e->text);
		else if (k == rd->n)
			udi_debug_printf("udi_i2cbus: %s ignored, no multiplexer there\n",
					 e->text);
		else
			continue;
		e->usable = FALSE;
	}
}

/* ---- bind ------------------------------------------------------------------------ */

static void got_entry(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length);

static void
described(rdata_t *rd)
{
	udi_ubit32_t i;

	check_entries(rd);
	for (i = 0; i < rd->n && !rd->entry[i].usable; i++)
		;
	if (i == rd->n) {
		/* Without children the driver would only be in the way of
		 * another client. */
		udi_debug_printf("udi_i2cbus: no slaves are described\n");
		i2c_client_bound(&rd->c, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->g.child = rd->child;
	rd->g.n = rd->n;
	rd->g.size_lo = rd->c.max;
	rd->g.only = GIO_CHILDREN_ANY;
	rd->g.open = TRUE;
	i2c_client_bound(&rd->c, UDI_OK);
}

static void
next_entry(rdata_t *rd)
{
	if (rd->n == I2C_SLAVE_MAX) {
		described(rd);
		return;
	}
	udi_snprintf(rd->name, sizeof rd->name, "^i2c_slave%u", (unsigned)rd->n);
	udi_instance_attr_get(got_entry, UDI_GCB(rd->c.bind), rd->name, 0,
			      rd->entry[rd->n].text, sizeof rd->entry[0].text);
}

static void
got_entry(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	entry_t *e = &rd->entry[rd->n];

	if (type != UDI_ATTR_STRING || length == 0) {
		described(rd);
		return;
	}
	e->text[sizeof e->text - 1] = '\0';
	if (!parse(rd, e))
		udi_debug_printf("udi_i2cbus: %s ignored, not understood\n", e->text);
	rd->n++;
	next_entry(rd);
}

static void
got_channel(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	rd->is_channel = type == UDI_ATTR_UBIT32;
	if (rd->is_channel)
		rd->channel = UDI_ATTR32_GET(rd->attr);
	next_entry(rd);
}

void
i2c_client_ready(i2c_client_t *c)
{
	rdata_t *rd = (rdata_t *)c;

	udi_instance_attr_get(got_channel, UDI_GCB(c->bind), "i2c_channel", 0,
			      rd->attr, sizeof rd->attr);
}

/* ---- transfers ------------------------------------------------------------------- */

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
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t owner;
	udi_buf_t *buf;

	if (cb->op != I2C_GIO_OP_XFER) {
		gio_children_done(&rd->g, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	/* The controller's driver checks the rest. */
	owner = slave_at(rd, params->offset_lo & I2C_GIO_ADDR);
	if (owner != rd->n && owner != rd->g.from &&
	    rd->g.only == GIO_CHILDREN_ANY) {
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	/* I2C_SLAVE_HOLD_FAILED holds until i2c_client_done() knows better. */
	rd->g.only = params->offset_lo & HOLDS ? rd->g.from : GIO_CHILDREN_ANY;
	buf = cb->data_buf;
	cb->data_buf = NULL;
	i2c_client_forward(&rd->c, params->offset_lo & ~HOLDS,
			   params->offset_hi, buf);
}

void
i2c_client_done(i2c_client_t *c, udi_status_t st)
{
	rdata_t *rd = (rdata_t *)c;
	udi_gio_rw_params_t *params = rd->g.req->tr_params;

	if (st == UDI_OK && !(params->offset_lo & I2C_SLAVE_HOLD))
		rd->g.only = GIO_CHILDREN_ANY;
	rd->g.req->data_buf = c->buf;
	c->buf = NULL;
	gio_children_done(&rd->g, st);
}

/* ---- management -------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

/* Give a multiplexer the entries behind it, without their first part. */
static udi_instance_attr_list_t *
add_behind(rdata_t *rd, udi_instance_attr_list_t *a, const entry_t *mux)
{
	char text[UDI_MAX_ATTR_SIZE];
	udi_ubit32_t i, n = 0;
	const entry_t *e;

	for (i = 0; i < rd->n; i++) {
		e = &rd->entry[i];
		if (!e->usable || e->rest == 0 || e->address != mux->address)
			continue;
		udi_strcpy(text, e->text);
		drop(text, (udi_ubit32_t)e->at + 1, (udi_ubit32_t)e->rest + 1);
		udi_snprintf(rd->name, sizeof rd->name, "^i2c_slave%u", (unsigned)n++);
		a = gio_children_string(a, rd->name, text);
	}
	return a;
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	char text[UDI_MAX_ATTR_SIZE];
	const entry_t *e;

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
	while (rd->enum_pos < rd->n && (!rd->entry[rd->enum_pos].usable ||
					rd->entry[rd->enum_pos].rest != 0))
		rd->enum_pos++;
	if (!rd->g.open || rd->enum_pos == rd->n) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	e = &rd->entry[rd->enum_pos];
	a = gio_children_string(a, "gio_type", I2C_SLAVE_TYPE);
	udi_strcpy(text, e->text);
	text[e->at] = '\0';
	a = gio_children_string(a, "compatible", text);
	udi_snprintf(text, sizeof text, "%02x", (unsigned)e->address);
	a = gio_children_string(a, "address_locator", text);
	a = gio_children_ubit32(a, "i2c_address", e->address);
	if (e->read_only)
		a = gio_children_true(a, "read_only");
	a = add_behind(rd, a, e);
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = rd->enum_pos++;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_SLAVE);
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
	/* The children are gone by now, and so are their requests. */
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
	GIO_CHILDREN_OPS(OPS_SLAVE, I2C_META, op_flags),
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	I2C_CLIENT_CBS,
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
