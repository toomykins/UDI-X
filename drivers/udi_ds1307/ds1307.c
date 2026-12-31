/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_ds1307/ds1307.c -- UDI driver for the real-time clocks DS1307,
 * DS1338 and M41T80 on an I2C bus, a udi_x_rtc provider. See PROVENANCE.md.
 * One region, strict C90.
 *
 * The chips keep seconds to years in seven registers, in BCD. A chip holds
 * them still while they are read or written in one transfer, so there is no
 * torn time. A write is read back: it may have been lost, or hit a clock
 * that does not take it.
 */

#define UDI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_RTC_VERSION	0x091
#include <udi.h>
#include <udi_x_rtc.h>
#include "../common/i2c/i2c_client.h"

#define META_RTC	2
#define OPS_PROVIDER	(I2C_OPS + 1)

/* The time registers, counted from the chip's first */
#define T_SEC		0
#define  SEC_STOPPED	0x80	/* the oscillator is halted */
#define T_MIN		1
#define T_HOUR		2
#define  HOUR_12	0x40	/* DS13xx: 12-hour format */
#define  HOUR_PM	0x20
#define T_WDAY		3	/* 1 to 7 */
#define T_DAY		4
#define T_MONTH		5
#define T_YEAR		6
#define T_CONTROL	7	/* DS13xx */
#define  CONTROL_OSF	0x20	/* DS1338: the oscillator has stopped */
#define N_TIME		7

#define YEAR		2000	/* of register value 00 */
#define TRIES		3
#define QUEUE		8

typedef struct {
	const char	*compatible;
	udi_ubit8_t	first;		/* register of the seconds */
	udi_boolean_t	hour_12;	/* knows the 12-hour format */
	udi_boolean_t	osf;		/* has CONTROL_OSF */
} chip_t;

static const chip_t chips[] = {
	{ "dallas,ds1307", 0, TRUE, FALSE },
	{ "dallas,ds1338", 0, TRUE, TRUE },
	{ "st,m41t80", 1, FALSE, FALSE }
};
#define N_CHIPS		(sizeof chips / sizeof chips[0])

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

/* what the I2C transfer is for */
enum { S_IDLE, S_PROBE, S_READ, S_CONTROL, S_WRITE, S_CHECK };

typedef struct {
	i2c_client_t	i2c;		/* first */

	const chip_t	*chip;
	udi_boolean_t	running;
	int		state;
	udi_ubit8_t	tries;
	udi_ubit8_t	control;	/* DS1338: to be written */
	/* a register number, and the registers from there on */
	udi_ubit8_t	bytes[1 + N_TIME + 1];

	udi_boolean_t	child_bound;
	udi_x_rtc_bind_cb_t *child_unbind;
	udi_x_rtc_time_cb_t *cur;
	udi_x_rtc_time_cb_t *q[QUEUE];
	udi_ubit8_t	q_head, q_n;
} rdata_t;

static void next(rdata_t *rd);

/* ---- calendar ------------------------------------------------------------------ */

static const udi_ubit16_t days_before[13] = {
	0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334, 365
};

/* Days since 2000-01-01, a Saturday. Each fourth year up to 2099 is a leap
 * year. month may be 13. */
static udi_ubit32_t
day_number(udi_ubit32_t year, udi_ubit32_t month, udi_ubit32_t day)
{
	udi_ubit32_t y = year - YEAR;

	return y * 365 + (y + 3) / 4 + days_before[month - 1] +
	       (month > 2 && y % 4 == 0) + day - 1;
}

static udi_boolean_t
valid(const udi_x_rtc_time_t *t)
{
	return t->year >= YEAR && t->year <= YEAR + 99 && t->month >= 1 &&
	       t->month <= 12 && t->day >= 1 &&
	       day_number(t->year, t->month, t->day) <
		       day_number(t->year, t->month + 1UL, 1) &&
	       t->hour <= 23 && t->min <= 59 && t->sec <= 59;
}

static udi_ubit32_t
seconds(const udi_x_rtc_time_t *t)
{
	return day_number(t->year, t->month, t->day) * 86400UL +
	       t->hour * 3600UL + t->min * 60UL + t->sec;
}

static udi_ubit8_t
weekday(const udi_x_rtc_time_t *t)
{
	return (udi_ubit8_t)((day_number(t->year, t->month, t->day) + 6) % 7);
}

static udi_ubit8_t
bcd(udi_ubit32_t v)
{
	return (udi_ubit8_t)(v / 10 << 4 | v % 10);
}

/* 0xFF if it is none */
static udi_ubit8_t
binary(udi_ubit8_t v)
{
	return (v & 0x0F) > 9 || v > 0x99 ? 0xFF :
	       (udi_ubit8_t)((v >> 4) * 10 + (v & 0x0F));
}

/* The time from the registers. FALSE if it means nothing. */
static udi_boolean_t
decode(const chip_t *chip, const udi_ubit8_t *r, udi_x_rtc_time_t *t)
{
	udi_ubit8_t hour = r[T_HOUR], year = binary(r[T_YEAR]);
	udi_boolean_t ok = TRUE;

	t->sec = binary(r[T_SEC] & ~SEC_STOPPED & 0xFF);
	t->min = binary(r[T_MIN]);
	if (chip->hour_12 && (hour & HOUR_12)) {
		t->hour = binary(hour & 0x1F);
		ok = t->hour >= 1 && t->hour <= 12;
		t->hour = (udi_ubit8_t)(t->hour % 12 + (hour & HOUR_PM ? 12 : 0));
	} else
		/* The upper bits are the M41T80's century. */
		t->hour = binary(hour & 0x3F);
	t->day = binary(r[T_DAY]);
	t->month = binary(r[T_MONTH] & 0x1F);
	t->year = (udi_ubit16_t)(YEAR + (year == 0xFF ? 0 : year));
	t->msec = 0;
	t->wday = 0;
	ok = ok && year != 0xFF && valid(t);
	/* The chip only counts to 7. Its idea of the weekday is not checked. */
	if (ok)
		t->wday = weekday(t);
	return ok && !(r[T_SEC] & SEC_STOPPED) &&
	       !(chip->osf && (r[T_CONTROL] & CONTROL_OSF));
}

/* ---- transfers --------------------------------------------------------------------- */

static void
start(rdata_t *rd, int state)
{
	const chip_t *chip = rd->chip;
	udi_ubit8_t *r = rd->bytes + 1;
	const udi_x_rtc_time_t *t;

	rd->state = state;
	rd->bytes[0] = chip->first;
	switch (state) {
	case S_CONTROL:
		rd->bytes[0] = T_CONTROL;
		i2c_client_start(&rd->i2c, rd->i2c.address, 1, 1);
		return;
	case S_WRITE:
		t = &rd->cur->time;
		r[T_SEC] = bcd(t->sec);		/* this starts the oscillator too */
		r[T_MIN] = bcd(t->min);
		r[T_HOUR] = bcd(t->hour);
		r[T_WDAY] = (udi_ubit8_t)(weekday(t) + 1);
		r[T_DAY] = bcd(t->day);
		r[T_MONTH] = bcd(t->month);
		r[T_YEAR] = bcd((udi_ubit32_t)(t->year - YEAR));
		r[T_CONTROL] = rd->control;
		i2c_client_start(&rd->i2c, rd->i2c.address, 1 + N_TIME + (chip->osf != 0), 0);
		return;
	default:
		i2c_client_start(&rd->i2c, rd->i2c.address, 1, N_TIME + (chip->osf != 0));
		return;
	}
}

static void
answer(rdata_t *rd, udi_status_t st)
{
	udi_x_rtc_time_cb_t *cb = rd->cur;
	udi_x_rtc_bind_cb_t *unbind = rd->child_unbind;

	rd->cur = NULL;
	rd->state = S_IDLE;
	udi_x_rtc_time_ack(cb, st);
	if (unbind != NULL) {
		rd->child_unbind = NULL;
		udi_x_rtc_unbind_ack(unbind);
	}
	next(rd);
}

/* Begin with the current request, or do so again. */
static void
begin(rdata_t *rd)
{
	if (rd->cur->op == UDI_X_RTC_GET_TIME)
		start(rd, S_READ);
	else
		start(rd, rd->chip->osf ? S_CONTROL : S_WRITE);
}

static void
next(rdata_t *rd)
{
	if (!rd->running || rd->cur != NULL || rd->q_n == 0)
		return;
	rd->cur = rd->q[rd->q_head];
	rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % QUEUE);
	rd->q_n--;
	rd->tries = 0;
	begin(rd);
}

static void
probed(rdata_t *rd, udi_status_t st)
{
	udi_x_rtc_time_t t;
	udi_boolean_t ok = FALSE;

	rd->state = S_IDLE;
	if (st == UDI_OK)
		ok = decode(rd->chip, rd->bytes + 1, &t);
	udi_debug_printf("udi_ds1307: %s at 0x%x %s\n", rd->chip->compatible,
			 (unsigned)rd->i2c.address, st != UDI_OK ? "does not answer" :
			 ok ? "keeps the time" : "has to be set");
	rd->running = st == UDI_OK;
	i2c_client_bound(&rd->i2c, st == UDI_OK ? UDI_OK : UDI_STAT_CANNOT_BIND);
}

void
i2c_client_done(i2c_client_t *c, udi_status_t st)
{
	rdata_t *rd = (rdata_t *)c;
	udi_x_rtc_time_cb_t *cb = rd->cur;
	udi_ubit8_t *r = rd->bytes + 1;
	udi_x_rtc_time_t t;

	if (rd->state == S_PROBE) {
		probed(rd, st);
		return;
	}
	if (rd->child_unbind != NULL) {
		answer(rd, UDI_STAT_TERMINATED);
		return;
	}
	if (st == UDI_OK) {
		switch (rd->state) {
		case S_READ:
			cb->flags = decode(rd->chip, r, &cb->time) ? 0 :
				    UDI_X_RTC_F_INVALID;
			answer(rd, UDI_OK);
			return;
		case S_CONTROL:
			rd->control = r[0] & ~CONTROL_OSF & 0xFF;
			start(rd, S_WRITE);
			return;
		case S_WRITE:
			start(rd, S_CHECK);
			return;
		default:
			/* It has had time to go on a little. */
			if (decode(rd->chip, r, &t) &&
			    seconds(&t) - seconds(&cb->time) <= 2) {
				answer(rd, UDI_OK);
				return;
			}
			break;
		}
	}
	if (++rd->tries < TRIES) {
		begin(rd);
		return;
	}
	udi_debug_printf("udi_ds1307: giving up in state %d, status %u\n", rd->state,
			 (unsigned)st);
	answer(rd, UDI_STAT_HW_PROBLEM);
}

void
i2c_client_ready(i2c_client_t *c)
{
	rdata_t *rd = (rdata_t *)c;
	const chip_t *chip = chips;

	while (chip < chips + N_CHIPS && udi_strcmp(chip->compatible, c->compatible) != 0)
		chip++;
	if (chip == chips + N_CHIPS || c->address > I2C_GIO_ADDR ||
	    c->max < sizeof rd->bytes) {
		i2c_client_bound(c, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->chip = chip;
	c->bytes = rd->bytes;
	start(rd, S_PROBE);
}

/* ---- udi_x_rtc provider --------------------------------------------------------------- */

static void
rtc_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
rtc_bind_req(udi_x_rtc_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (cb->meta_version != UDI_X_RTC_VERSION_CURRENT) {
		cb->meta_version = UDI_X_RTC_VERSION_CURRENT;
		udi_x_rtc_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (!rd->running || rd->child_bound) {
		udi_x_rtc_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	cb->max_req = QUEUE;
	cb->n_ind = 0;			/* no alarm, no events */
	cb->instance_flags = 0;
	cb->caps = 0;
	cb->alarm_res = 0;
	cb->min_year = YEAR;
	cb->max_year = YEAR + 99;
	cb->resolution_ms = 1000;
	cb->alarm_max_ahead = 0;
	cb->set_phase_ns = 0;		/* a write starts a whole second */
	udi_x_rtc_bind_ack(cb, UDI_OK);
}

static void
rtc_unbind_req(udi_x_rtc_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_x_rtc_time_cb_t *x;

	rd->child_bound = FALSE;
	while (rd->q_n > 0) {
		x = rd->q[rd->q_head];
		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % QUEUE);
		rd->q_n--;
		udi_x_rtc_time_ack(x, UDI_STAT_TERMINATED);
	}
	if (rd->cur != NULL)
		rd->child_unbind = cb;	/* after the transfer on the bus */
	else
		udi_x_rtc_unbind_ack(cb);
}

static void
rtc_time_req(udi_x_rtc_time_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_status_t st = UDI_OK;

	cb->flags = 0;
	cb->reserved = 0;
	cb->tz_min = UDI_X_RTC_TZ_NONE;
	cb->sampled.sec = cb->sampled.nsec = 0;
	if (cb->op != UDI_X_RTC_GET_TIME && cb->op != UDI_X_RTC_SET_TIME)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (cb->op == UDI_X_RTC_SET_TIME &&
		 (!valid(&cb->time) ||
		  (cb->time.wday > 6 && cb->time.wday != UDI_X_RTC_ANY)))
		st = UDI_STAT_INVALID_STATE;
	else if (!rd->child_bound)
		st = UDI_STAT_TERMINATED;
	else if (rd->q_n == QUEUE)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_x_rtc_time_ack(cb, st);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % QUEUE] = cb;
	rd->q_n++;
	next(rd);
}

static void
rtc_event_res(udi_x_rtc_event_cb_t *cb)
{
	(void)cb;			/* none is ever sent */
}

/* ---- management --------------------------------------------------------------------------- */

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
		udi_strcpy(a[0].attr_name, "identifier");
		udi_strcpy((char *)a[0].attr_value, rd->chip->compatible);
		a[0].attr_length = (udi_ubit8_t)(udi_strlen(rd->chip->compatible) + 1);
		a[0].attr_type = UDI_ATTR_STRING;
		udi_strcpy(a[1].attr_name, "address_locator");
		udi_strcpy((char *)a[1].attr_value, "0");
		a[1].attr_length = 2;
		a[1].attr_type = UDI_ATTR_STRING;
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_PROVIDER);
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
	if (op != UDI_DMGMT_UNBIND) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The child has gone, and each of its requests has been answered. */
	rd->running = FALSE;
	i2c_client_release(&rd->i2c, cb);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables --------------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_x_rtc_provider_ops_t rtc_ops = {
	rtc_channel_event_ind, rtc_bind_req, rtc_unbind_req, rtc_time_req,
	rtc_event_res
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	I2C_CLIENT_OPS(op_flags),
	{ OPS_PROVIDER, META_RTC, UDI_X_RTC_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&rtc_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	I2C_CLIENT_CBS,
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
