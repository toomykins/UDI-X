/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_pmbus/pmbus.c -- power supplies, regulators and monitors with
 * PMBus, on an I2C bus: the UDI side, and the commands that all chips share. See
 * pmbus.h and PROVENANCE.md. One region, strict C90.
 */

#include "pmbus.h"

#define OPS_SENSOR	2
#define ATTRS		2
#define PAUSE_MS	1	/* 0.25 ms is enough, but this is the least there is */
#define SHUNT_DEFAULT	1000	/* microohms */
#define SHUNT_MAX	100000UL

/* ---- transfers ---------------------------------------------------------------------- */

static void
transfer(pmbus_t *h, unsigned command, udi_ubit32_t n_out, udi_ubit32_t n_in,
	 pmbus_step_t *next)
{
	h->bytes[0] = (udi_ubit8_t)command;
	h->next = next;
	h->n_out = 1 + n_out;
	h->n_in = n_in;
	h->address = h->c.address;
	/* Before and not after, as nobody waits for the last pause then. */
	h->pausing = h->chip->pause;
	if (h->pausing)
		i2c_client_wait(&h->c, PAUSE_MS);
	else
		i2c_client_start(&h->c, h->address, h->n_out, h->n_in);
}

void
pmbus_get(pmbus_t *h, unsigned command, udi_ubit32_t n, pmbus_step_t *next)
{
	transfer(h, command, 0, n, next);
}

void
pmbus_get_block(pmbus_t *h, unsigned command, pmbus_step_t *next)
{
	/* No chip with such a command needs a pause. */
	udi_assert(!h->chip->pause);
	h->bytes[0] = (udi_ubit8_t)command;
	h->next = next;
	i2c_client_start(&h->c, h->c.address | I2C_GIO_COUNTED, 1, PMBUS_DATA);
}

void
pmbus_put(pmbus_t *h, unsigned command, udi_ubit32_t n, pmbus_step_t *next)
{
	transfer(h, command, n, 0, next);
}

void
pmbus_put_value(pmbus_t *h, unsigned command, udi_ubit32_t n, unsigned value,
		pmbus_step_t *next)
{
	h->data[0] = (udi_ubit8_t)value;
	h->data[1] = (udi_ubit8_t)(value >> 8);
	pmbus_put(h, command, n, next);
}

/* The page is sent each time. The chip forgets it in a reset, and with a wrong
 * one the driver would show or set another supply's values. */
void
pmbus_page(pmbus_t *h, unsigned page, pmbus_step_t *next)
{
	if (h->chip->pages > 1)
		pmbus_put_value(h, PMBUS_PAGE, 1, page, next);
	else
		next(h);
}

void
pmbus_wait(pmbus_t *h, udi_ubit32_t ms, pmbus_step_t *next)
{
	h->next = next;
	i2c_client_wait(&h->c, ms);
}

udi_ubit16_t
pmbus_word(const pmbus_t *h)
{
	return (udi_ubit16_t)(h->data[0] | (unsigned)h->data[1] << 8);
}

void
pmbus_restore(pmbus_t *h, unsigned page, unsigned command, unsigned n,
	      unsigned value)
{
	udi_assert(h->n_restore < sizeof h->restore / sizeof h->restore[0]);
	h->restore[h->n_restore].page = (udi_ubit8_t)page;
	h->restore[h->n_restore].command = (udi_ubit8_t)command;
	h->restore[h->n_restore].n = (udi_ubit8_t)n;
	h->restore[h->n_restore++].value = (udi_ubit16_t)value;
}

/* ---- bind and unbind -------------------------------------------------------------------- */

void
pmbus_add(pmbus_t *h, unsigned page, const pmbus_sensor_t *sensor)
{
	udi_assert(h->channels < PMBUS_CHANNELS);
	h->channel[h->channels].page = (udi_ubit8_t)page;
	h->channel[h->channels++].sensor = sensor;
}

void
pmbus_found(pmbus_t *h)
{
	h->g.child = h->child;
	h->g.n = 1;
	h->g.size_lo = h->channels;
	h->g.only = GIO_CHILDREN_ANY;
	h->g.open = TRUE;
	i2c_client_bound(&h->c, UDI_OK);
}

void
pmbus_refuse(pmbus_t *h, const char *why)
{
	udi_debug_printf("udi_pmbus: %s at 0x%02x: %s\n", h->c.compatible,
			 (unsigned)h->c.address, why);
	i2c_client_bound(&h->c, UDI_STAT_CANNOT_BIND);
}

static void
got_shunt(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	pmbus_t *h = gcb->context;

	h->shunt = type == UDI_ATTR_UBIT32 && length == sizeof h->attr ?
		   UDI_ATTR32_GET(h->attr) : SHUNT_DEFAULT;
	if (h->shunt == 0 || h->shunt > SHUNT_MAX) {
		pmbus_refuse(h, "the shunt cannot be right");
		return;
	}
	h->chip->bind(h);
}

void
i2c_client_ready(i2c_client_t *c)
{
	pmbus_t *h = (pmbus_t *)c;
	const pmbus_chip_t *chip;

	c->bytes = h->bytes;
	h->data = h->bytes + 1;
	for (chip = pmbus_chips; chip->compatible != NULL; chip++)
		if (udi_strcmp(chip->compatible, c->compatible) == 0)
			break;
	if (chip->compatible == NULL || c->address == I2C_CLIENT_NO_ADDRESS ||
	    c->max < sizeof h->bytes) {
		pmbus_refuse(h, "not known, or not on this bus");
		return;
	}
	h->chip = chip;
	udi_instance_attr_get(got_shunt, UDI_GCB(c->bind), "%shunt_micro_ohms", 0,
			      h->attr, sizeof h->attr);
}

static void
leave_paged(pmbus_t *h);

/* Put back one register after the other, then go. */
static void
leave(pmbus_t *h)
{
	udi_mgmt_cb_t *cb = h->unbind;

	if (h->n_restore == 0) {
		h->unbind = NULL;
		i2c_client_release(&h->c, cb);
		return;
	}
	h->n_restore--;
	h->status = UDI_OK;
	pmbus_page(h, h->restore[h->n_restore].page, leave_paged);
}

static void
leave_paged(pmbus_t *h)
{
	/* Not on another page */
	if (h->status != UDI_OK)
		leave(h);
	else
		pmbus_put_value(h, h->restore[h->n_restore].command,
				h->restore[h->n_restore].n,
				h->restore[h->n_restore].value, leave);
}

static void
done(pmbus_t *h, udi_status_t st)
{
	gio_children_done(&h->g, st);
}

void
i2c_client_done(i2c_client_t *c, udi_status_t st)
{
	pmbus_t *h = (pmbus_t *)c;

	if (h->pausing) {
		h->pausing = FALSE;
		i2c_client_start(c, h->address, h->n_out, h->n_in);
		return;
	}
	h->status = st;
	if (st == UDI_OK || h->unbind != NULL)
		h->next(h);
	else if (!h->g.open)
		pmbus_refuse(h, "no answer");
	else
		done(h, st == UDI_STAT_TERMINATED ? st : UDI_STAT_HW_PROBLEM);
}

/* ---- requests: answers --------------------------------------------------------------------- */

static void
reply(pmbus_t *h, udi_ubit32_t first, udi_ubit32_t second, udi_size_t size)
{
	unsigned i;

	for (i = 0; i < 4; i++) {
		h->reply[i] = (udi_ubit8_t)(first >> 8 * i);
		h->reply[4 + i] = (udi_ubit8_t)(second >> 8 * i);
	}
	gio_children_reply(&h->g, h->reply, size, h->c.path);
}

static udi_ubit32_t
word(const udi_ubit8_t *b)
{
	return b[0] | (udi_ubit32_t)b[1] << 8 | (udi_ubit32_t)b[2] << 16 |
	       (udi_ubit32_t)b[3] << 24;
}

static udi_sbit32_t
to_signed(udi_ubit32_t w)
{
	return w & 0x80000000UL ? -(udi_sbit32_t)(~w) - 1 : (udi_sbit32_t)w;
}

/* ---- measurements and limits ----------------------------------------------------------------- */

static void
got_value(pmbus_t *h)
{
	const pmbus_format_t *f = &h->sensor->format[h->variant];
	unsigned raw = pmbus_word(h);
	udi_ubit32_t flags = 0;

	h->value = pmbus_decode(h, raw);
	if (h->command != h->sensor->command) {	/* a limit */
		reply(h, (udi_ubit32_t)h->value, 0, 4);
		return;
	}
	if (f->broken != 0 && raw == f->broken)
		flags = HWMON_FAULT;
	else if (h->value == 0x7FFFFFFFL ||
		 (h->sensor->quantity == HWMON_TEMPERATURE && h->value < -273150L))
		flags = HWMON_RANGE;
	reply(h, flags != 0 ? 0 : (udi_ubit32_t)h->value, flags, 8);
}

/* Write protection is no error on the bus, so look. */
static void
set_checked(pmbus_t *h)
{
	done(h, pmbus_word(h) == h->raw ? UDI_OK : UDI_STAT_HW_PROBLEM);
}

static void
set_written(pmbus_t *h)
{
	pmbus_get(h, h->command, 2, set_checked);
}

static void
scaled(pmbus_t *h)
{
	const pmbus_format_t *f = &h->sensor->format[h->variant];
	udi_sbit32_t raw, lowest = f->lowest;

	if (!h->setting) {
		pmbus_get(h, h->command, 2, got_value);
		return;
	}
	if (f->is_signed && f->lowest >= 0x8000)
		lowest -= 0x10000L;
	raw = pmbus_encode(h, h->value);
	if (raw < lowest || raw > (udi_sbit32_t)f->highest) {
		done(h, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	h->raw = (udi_ubit16_t)((udi_ubit32_t)raw & 0xFFFF);
	pmbus_put_value(h, h->command, 2, h->raw, set_written);
}

static void
got_vout_mode(pmbus_t *h)
{
	unsigned mode = h->data[0];

	if ((mode & VOUT_MODE_FORMAT) != 0) {
		done(h, UDI_STAT_HW_PROBLEM);
		return;
	}
	h->exponent = (udi_sbit32_t)(mode & VOUT_MODE_EXPONENT);
	if (h->exponent >= 16)
		h->exponent -= 32;
	scaled(h);
}

/* Read or set h->command. */
static void
paged(pmbus_t *h)
{
	if (h->sensor->format[h->variant].m == 0)
		pmbus_get(h, PMBUS_VOUT_MODE, 1, got_vout_mode);
	else
		scaled(h);
}

/* ---- status ------------------------------------------------------------------------------------ */

static void
got_status(pmbus_t *h)
{
	reply(h, pmbus_word(h), 0, 4);
}

static void
status_paged(pmbus_t *h)
{
	pmbus_get(h, PMBUS_STATUS_WORD, 2, got_status);
}

static void
changed(pmbus_t *h)
{
	done(h, UDI_OK);
}

static void
clear_paged(pmbus_t *h)
{
	pmbus_put(h, PMBUS_CLEAR_FAULTS, 0, changed);
}

/* ---- fans ---------------------------------------------------------------------------------------- */

#define COMMAND_AUTO	0x8000		/* and above */
#define DUTY_MAX	10000		/* above is the same */

static void
fan_config_checked(pmbus_t *h)
{
	done(h, ((h->data[0] ^ h->config) & (FAN_CONFIG_ENABLED | FAN_CONFIG_SPEED)) == 0 ?
		UDI_OK : UDI_STAT_HW_PROBLEM);
}

static void
fan_checked(pmbus_t *h)
{
	if (pmbus_word(h) != h->raw)
		done(h, UDI_STAT_HW_PROBLEM);
	else
		pmbus_get(h, PMBUS_FAN_CONFIG_1_2, 1, fan_config_checked);
}

static void
fan_commanded(pmbus_t *h)
{
	pmbus_get(h, PMBUS_FAN_COMMAND_1, 2, fan_checked);
}

static void
fan_configured(pmbus_t *h)
{
	pmbus_put_value(h, PMBUS_FAN_COMMAND_1, 2, h->raw, fan_commanded);
}

static void
got_fan_command(pmbus_t *h)
{
	unsigned command = pmbus_word(h), config = h->config;
	udi_ubit32_t mode = PMBUS_FAN_DUTY;

	if (!h->setting) {
		if (command >= COMMAND_AUTO) {
			mode = PMBUS_FAN_AUTO;
			command = 0;
		} else if (config & FAN_CONFIG_SPEED)
			mode = PMBUS_FAN_SPEED;
		else if (command > DUTY_MAX)
			command = DUTY_MAX;
		reply(h, mode, command, 8);
		return;
	}
	if ((h->fans_saved & 1U << h->page) == 0) {
		h->fans_saved = (udi_ubit8_t)(h->fans_saved | 1U << h->page);
		if (config & FAN_CONFIG_SPEED)
			h->fans_speed = (udi_ubit8_t)(h->fans_speed | 1U << h->page);
		pmbus_restore(h, h->page, PMBUS_FAN_COMMAND_1, 2, command);
		pmbus_restore(h, h->page, PMBUS_FAN_CONFIG_1_2, 1, config);
	}
	h->raw = h->mode == PMBUS_FAN_AUTO ? 0xFFFF : (udi_ubit16_t)h->value;
	config &= ~(unsigned)FAN_CONFIG_SPEED;
	/* In automatic mode this bit says what the firmware's table of
	 * temperatures has, duties or speeds. So it must be the firmware's. */
	if (h->mode == PMBUS_FAN_SPEED ||
	    (h->mode == PMBUS_FAN_AUTO && (h->fans_speed & 1U << h->page) != 0))
		config |= FAN_CONFIG_SPEED;
	h->config = (udi_ubit16_t)config;
	pmbus_put_value(h, PMBUS_FAN_CONFIG_1_2, 1, config, fan_configured);
}

static void
got_fan_config(pmbus_t *h)
{
	h->config = h->data[0];
	pmbus_get(h, PMBUS_FAN_COMMAND_1, 2, got_fan_command);
}

static void
fan_paged(pmbus_t *h)
{
	pmbus_get(h, PMBUS_FAN_CONFIG_1_2, 1, got_fan_config);
}

/* ---- requests ------------------------------------------------------------------------------------- */

gio_children_t *
gio_children_of(void *rdata)
{
	return &((pmbus_t *)rdata)->g;
}

/* What a request for a channel does, or an error. */
static udi_status_t
channel_request(pmbus_t *h, udi_ubit8_t op, udi_ubit32_t which,
		const udi_ubit8_t *in)
{
	const pmbus_sensor_t *s = h->sensor;
	udi_ubit32_t kind = s->quantity;

	if (s->low != 0)
		kind |= HWMON_LIMIT_LOW;
	if (s->high != 0)
		kind |= HWMON_LIMIT_HIGH;
	if (op == HWMON_GIO_OP_LIMIT || op == HWMON_GIO_OP_SET_LIMIT) {
		if ((which != HWMON_LIMIT_LOW && which != HWMON_LIMIT_HIGH) ||
		    (kind & which) == 0)
			return UDI_STAT_NOT_UNDERSTOOD;
		h->command = which == HWMON_LIMIT_LOW ? s->low : s->high;
		h->value = to_signed(word(in));
		pmbus_page(h, h->page, paged);
		return UDI_OK;
	}
	if (which != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	switch (op) {
	case HWMON_GIO_OP_CHANNEL:
		reply(h, kind, 0, 4);
		return UDI_OK;
	case PMBUS_GIO_OP_PLACE:
		reply(h, h->page | (udi_ubit32_t)s->command << 8, 0, 4);
		return UDI_OK;
	case HWMON_GIO_OP_READ:
		h->command = s->command;
		pmbus_page(h, h->page, paged);
		return UDI_OK;
	default:			/* a fan */
		if (s->quantity != HWMON_FAN)
			return UDI_STAT_NOT_UNDERSTOOD;
		if (h->setting) {
			h->mode = word(in);
			if (h->mode > PMBUS_FAN_SPEED ||
			    word(in + 4) > (h->mode == PMBUS_FAN_SPEED ? 0x7FFFUL :
					    h->mode == PMBUS_FAN_DUTY ? DUTY_MAX : 0))
				return UDI_STAT_NOT_UNDERSTOOD;
			h->value = (udi_sbit32_t)word(in + 4);
		}
		pmbus_page(h, h->page, fan_paged);
		return UDI_OK;
	}
}

void
gio_children_start(void *rdata)
{
	pmbus_t *h = rdata;
	udi_gio_xfer_cb_t *cb = h->g.req;
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t want, size = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_boolean_t about_page = FALSE;
	udi_ubit8_t in[8];
	udi_status_t st;

	h->setting = FALSE;
	switch (cb->op) {
	case HWMON_GIO_OP_CHANNEL:
	case HWMON_GIO_OP_LIMIT:
	case PMBUS_GIO_OP_PLACE:
		want = 4;
		break;
	case HWMON_GIO_OP_SET_LIMIT:
		want = 4;
		h->setting = TRUE;
		break;
	case HWMON_GIO_OP_READ:
	case PMBUS_GIO_OP_FAN:
		want = 8;
		break;
	case PMBUS_GIO_OP_SET_FAN:
		want = 8;
		h->setting = TRUE;
		break;
	case PMBUS_GIO_OP_STATUS:
		want = 4;
		about_page = TRUE;
		break;
	case PMBUS_GIO_OP_CLEAR:
		want = 0;
		h->setting = about_page = TRUE;
		break;
	default:
		done(h, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (h->setting && h->c.read_only) {
		done(h, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (size != want || params->offset_lo >= (about_page ? h->chip->pages :
							       h->channels)) {
		done(h, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (about_page) {
		if (params->offset_hi != 0)
			done(h, UDI_STAT_NOT_UNDERSTOOD);
		else
			pmbus_page(h, params->offset_lo,
				   h->setting ? clear_paged : status_paged);
		return;
	}
	udi_memset(in, 0, sizeof in);
	if (h->setting)
		udi_buf_read(cb->data_buf, 0, size, in);
	h->page = h->channel[params->offset_lo].page;
	h->sensor = h->channel[params->offset_lo].sensor;
	st = channel_request(h, cb->op, params->offset_hi, in);
	if (st != UDI_OK)
		done(h, st);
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
	pmbus_t *h = UDI_GCB(cb)->context;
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
	pmbus_t *h = UDI_GCB(cb)->context;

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
	&mgmt_ops, op_flags, 0, ATTRS, sizeof (pmbus_t), 0, 0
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
