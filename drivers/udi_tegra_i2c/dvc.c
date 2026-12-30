/* SPDX-License-Identifier: BSD-2-Clause */
/* Paz00 DVC I2C bus, read-only TPS6586x RTC and ADT7461. */
#define UDI_GIO_VERSION 0x101
#define UDI_VERSION 0x101
#define UDI_PHYSIO_VERSION 0x101
#define UDI_X_RTC_VERSION 0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_rtc.h>
#include "packet.h"

struct rtc {
	udi_init_context_t init;
	udi_channel_event_cb_t *event;
	udi_bus_bind_cb_t *bus;
	udi_mgmt_cb_t *unbinding;
	struct ti_bus i2c;
	udi_cb_t *work;
	udi_gio_xfer_cb_t *temp;
	udi_gio_bind_cb_t *temp_closing;
	udi_boolean_t temp_bound, rail_bound;
#define ALARM_BUSY(r) 0
	udi_gio_xfer_cb_t *rail_req;
	udi_gio_bind_cb_t *rail_closing;
	udi_ubit8_t raw[15], rails[56];
	unsigned enumerated;
	unsigned stage, tries;
	udi_ubit8_t values[20], sample[36];
	udi_x_rtc_time_cb_t *pending;
	udi_x_rtc_bind_cb_t *closing;
	udi_boolean_t bound;
	udi_ubit8_t attr[8];
	unsigned index;
};
static const char *const attrs[] = {
	"plat_reg0_base", "plat_reg0_size", "plat_clock_frequency"
};
#include "../udi_tegra_rtc/calendar.h"

static void channel(udi_channel_event_cb_t *ev)
{
	udi_channel_event_complete(ev, UDI_OK);
}

static void bind_clock(udi_x_rtc_bind_cb_t *cb)
{
	struct rtc *r = UDI_GCB(cb)->context;
	if (cb->meta_version != UDI_X_RTC_VERSION) {
		cb->meta_version = UDI_X_RTC_VERSION;
		udi_x_rtc_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (r->bound || r->unbinding || r->i2c.fault) {
		udi_x_rtc_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	r->bound = TRUE;
	cb->max_req = 1;
	cb->n_ind = cb->instance_flags = 0;
	cb->caps = UDI_X_RTC_CAP_CENTURY;
	cb->min_year = 2009;
	cb->max_year = 2043;
	cb->resolution_ms = 1;
	cb->alarm_res = cb->alarm_max_ahead = cb->set_phase_ns = 0;
	udi_x_rtc_bind_ack(cb, UDI_OK);
}

static void unbind_clock(udi_x_rtc_bind_cb_t *cb)
{
	struct rtc *r = UDI_GCB(cb)->context;
	if (r->pending) {
		r->closing = cb;
		return;
	}
	r->bound = FALSE;
	r->closing = NULL;
	udi_x_rtc_unbind_ack(cb);
}

static void clock_done(struct ti_bus *b, udi_status_t st)
{
	struct rtc *r = b->owner;
	udi_x_rtc_time_cb_t *req = r->pending;
	udi_ubit8_t *v = b->data;
	if (st == UDI_OK && !r->stage) {
		if ((v[0] & 0x28) != 0x20)
			st = UDI_STAT_INVALID_STATE;
		else {
			r->stage = 1;
			st = ti_read(b, 0x34, 0xc5, 6, clock_done);
			if (st == UDI_OK)
				return;
		}
	} else if (st == UDI_OK) {
		/* Skip the dummy byte. 40 big-endian bits, 1024 ticks/s.
		 * Paz00 Linux configures a 2009 epoch for this counter. */
		udi_ubit32_t sec = ((udi_ubit32_t)v[1] << 22) |
			((udi_ubit32_t)v[2] << 14) | ((udi_ubit32_t)v[3] << 6) | (v[4] >> 2);
		unsigned ticks = (v[4] & 3) * 256 + v[5];
		calendar(&req->time, sec + 1230768000UL, ticks * 1000 / 1024);
	}
	r->pending = NULL;
	udi_x_rtc_time_ack(req, st);
	if (r->closing)
		unbind_clock(r->closing);
}

static void time_req(udi_x_rtc_time_cb_t *cb)
{
	struct rtc *r = UDI_GCB(cb)->context;
	cb->flags = cb->reserved = 0;
	cb->tz_min = UDI_X_RTC_TZ_NONE;
	cb->sampled.sec = cb->sampled.nsec = 0;
	if (!r->bound || r->closing)
		udi_x_rtc_time_ack(cb, UDI_STAT_INVALID_STATE);
	else if (cb->op != UDI_X_RTC_GET_TIME)
		udi_x_rtc_time_ack(cb, UDI_STAT_NOT_SUPPORTED);
	else if (r->pending || r->temp || r->rail_req || ALARM_BUSY(r))
		udi_x_rtc_time_ack(cb, UDI_STAT_BUSY);
	else {
		udi_status_t st;
		r->pending = cb;
		r->stage = 0;
		st = ti_read(&r->i2c, 0x34, 0xc0, 1, clock_done);
		if (st != UDI_OK)
			clock_done(&r->i2c, st);
	}
}

static void returned(udi_x_rtc_event_cb_t *cb) { udi_cb_free(UDI_GCB(cb)); }
static udi_x_rtc_provider_ops_t provider = {
	channel, bind_clock, unbind_clock, time_req, returned
};

#include "rails.h"

static void bind_temp(udi_gio_bind_cb_t *cb)
{
	struct rtc *r = UDI_GCB(cb)->context;
	if (r->temp_bound || r->unbinding || r->i2c.fault)
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
	else {
		r->temp_bound = TRUE;
		udi_gio_bind_ack(cb, sizeof r->sample, 0, UDI_OK);
	}
}

static void unbind_temp(udi_gio_bind_cb_t *cb)
{
	struct rtc *r = UDI_GCB(cb)->context;
	if (r->temp) {
		r->temp_closing = cb;
		return;
	}
	r->temp_bound = FALSE;
	r->temp_closing = NULL;
	udi_gio_unbind_ack(cb);
}

static void temp_finish(struct rtc *r, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = r->temp;
	r->temp = NULL;
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
	if (r->temp_closing)
		unbind_temp(r->temp_closing);
}

static void copied(udi_cb_t *cb, udi_buf_t *buf)
{
	UDI_MCB(cb, udi_gio_xfer_cb_t)->data_buf = buf;
	temp_finish(cb->context, UDI_OK);
}

static int degrees(unsigned v, unsigned extended)
{
	return (int)v - (extended ? 64 : v & 128 ? 256 : 0);
}

static const unsigned char regs[] = {
	0xfe, 0xff, 3, 0, 1, 0x10, 1, 2, 3,
	6, 5, 0x20, 8, 0x14, 7, 0x13, 0x19, 0x21, 4, 3
};
static void temp_done(struct ti_bus *b, udi_status_t st)
{
	struct rtc *r = b->owner;
	udi_ubit8_t *v = r->values;
	unsigned len = r->temp->data_buf->buf_size;
	unsigned ext;
	if (st != UDI_OK) {
		temp_finish(r, st);
		return;
	}
	v[r->stage++] = b->data[0];
	if ((r->stage == 1 && v[0] != 0x41) || (r->stage == 2 && v[1] != 0x51) ||
	    (r->stage == 3 && (v[2] & 0x40))) {
		temp_finish(r, UDI_STAT_INVALID_STATE);
		return;
	}
	if (r->stage == 7 && v[4] != v[6]) {
		if (++r->tries == 3) {
			temp_finish(r, UDI_STAT_HW_PROBLEM);
			return;
		}
		r->stage = 4;
	}
	if (r->stage < (len == 8 ? 9 : sizeof regs)) {
		st = ti_read(b, 0x4c, regs[r->stage], 1, temp_done);
		if (st != UDI_OK)
			temp_finish(r, st);
		return;
	}
	if ((v[7] & 4) || v[2] != v[8] || (len == 36 && v[19] != v[2])) {
		temp_finish(r, UDI_STAT_HW_PROBLEM);
		return;
	}
	UDI_ATTR32_SET(r->sample, degrees(v[3], v[2] & 4) * 1000);
	UDI_ATTR32_SET(r->sample + 4, degrees(v[4], v[2] & 4) * 1000 + (v[5] >> 6) * 250);
	if (len == 36) {
		ext = v[2] & 4;
		UDI_ATTR32_SET(r->sample + 8, degrees(v[9], ext) * 1000);
		UDI_ATTR32_SET(r->sample + 12, degrees(v[10], ext) * 1000);
		UDI_ATTR32_SET(r->sample + 16, degrees(v[11], ext) * 1000);
		UDI_ATTR32_SET(r->sample + 20, degrees(v[12], ext) * 1000 + (v[13] >> 6) * 250);
		UDI_ATTR32_SET(r->sample + 24, degrees(v[14], ext) * 1000 + (v[15] >> 6) * 250);
		UDI_ATTR32_SET(r->sample + 28, degrees(v[16], ext) * 1000);
		r->sample[32] = v[17];
		r->sample[33] = v[7];
		r->sample[34] = v[2];
		r->sample[35] = v[18];
	}
	udi_buf_write(copied, UDI_GCB(r->temp), r->sample, len,
	              r->temp->data_buf, 0, len, UDI_NULL_BUF_PATH);
}

static void read_temp(udi_gio_xfer_cb_t *cb)
{
	struct rtc *r = UDI_GCB(cb)->context;
	udi_gio_rw_params_t *rw = cb->tr_params;
	if (cb->op != UDI_GIO_OP_READ)
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_SUPPORTED);
	else if (!r->temp_bound || r->temp_closing)
		udi_gio_xfer_nak(cb, UDI_STAT_INVALID_STATE);
	else if (r->temp || r->pending || r->rail_req || ALARM_BUSY(r))
		udi_gio_xfer_nak(cb, UDI_STAT_BUSY);
	else if (!rw || rw->offset_lo || rw->offset_hi || !cb->data_buf ||
	         (cb->data_buf->buf_size != 8 && cb->data_buf->buf_size != 36))
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_UNDERSTOOD);
	else {
		udi_status_t st;
		r->temp = cb;
		r->stage = r->tries = 0;
		st = ti_read(&r->i2c, 0x4c, regs[0], 1, temp_done);
		if (st != UDI_OK)
			temp_finish(r, st);
	}
}

static udi_gio_provider_ops_t temperature = {
	channel, bind_temp, unbind_temp, read_temp, udi_gio_event_res_unused
};

static void finish(struct rtc *r, udi_status_t st)
{
	udi_channel_event_cb_t *ev = r->event;
	r->event = NULL;
	udi_channel_event_complete(ev, st);
}

static void identified(struct ti_bus *b, udi_status_t st)
{
	struct rtc *r = b->owner;
	if (st == UDI_OK && b->data[0] != 5)
		st = UDI_STAT_CANNOT_BIND;
	if (st != UDI_OK) {
		ti_close(b);
		udi_cb_free(r->work);
		r->work = NULL;
	}
	finish(r, st);
}

static void opened(struct ti_bus *b, udi_status_t st)
{
	if (st == UDI_OK)
		st = ti_read(b, 0x34, 0xcd, 1, identified);
	if (st != UDI_OK)
		identified(b, st);
}

static void allocated(udi_cb_t *cb, udi_cb_t *work)
{
	struct rtc *r = cb->context;
	r->work = work;
	ti_open(&r->i2c, work, 3, r, opened);
}

static void got_attr(udi_cb_t *cb, udi_instance_attr_type_t type, udi_size_t len)
{
	struct rtc *r = cb->context;
	if ((!r->index ? type != UDI_ATTR_ARRAY8 || len != 8 ||
	     UDI_ATTR32_GET(r->attr + 4) || UDI_ATTR32_GET(r->attr) != 0x7000d000UL :
	     type != UDI_ATTR_UBIT32 || len != 4 ||
	     (r->index == 1 ? UDI_ATTR32_GET(r->attr) != 512u :
	      (UDI_ATTR32_GET(r->attr) != 400000u &&
	       UDI_ATTR32_GET(r->attr) != 397059u)))) {
		finish(r, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (++r->index < 3)
		udi_instance_attr_get(got_attr, cb, attrs[r->index], 0, r->attr, 8);
	else
		udi_cb_alloc(allocated, cb, 2, cb->channel);
}

static void bus_event(udi_channel_event_cb_t *ev)
{
	struct rtc *r = UDI_GCB(ev)->context;
	if (ev->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(ev, UDI_OK);
		return;
	}
	r->event = ev;
	r->bus = UDI_MCB(ev->params.parent_bound.bind_cb, udi_bus_bind_cb_t);
	udi_bus_bind_req(r->bus);
}

static void bound(udi_bus_bind_cb_t *b, udi_dma_constraints_t limits,
                  udi_ubit8_t endian, udi_status_t st)
{
	struct rtc *r = UDI_GCB(b)->context;
	(void)endian;
	udi_dma_constraints_free(limits);
	if (st != UDI_OK) {
		finish(r, st);
		return;
	}
	r->index = 0;
	udi_instance_attr_get(got_attr, UDI_GCB(b), attrs[0], 0,
	                      r->attr, sizeof r->attr);
}

static void unbound(udi_bus_bind_cb_t *b)
{
	struct rtc *r = UDI_GCB(b)->context;
	udi_mgmt_cb_t *m = r->unbinding;
	r->bus = NULL;
	r->unbinding = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
}

static void usage(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void enumerate(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	struct rtc *r = UDI_GCB(cb)->context;
	if ((level == UDI_ENUMERATE_START || level == UDI_ENUMERATE_START_RESCAN)
	    && r->work) {
		r->enumerated = FALSE;
		cb->child_ID = 0;
		cb->attr_valid_length = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, 2);
	} else if (level == UDI_ENUMERATE_NEXT && !r->enumerated && r->work) {
		udi_instance_attr_list_t *a = cb->attr_list;
		r->enumerated = 1;
		udi_strcpy(a->attr_name, "gio_type");
		udi_strcpy((char *)a->attr_value, "adt7461");
		a->attr_length = sizeof "adt7461";
		a->attr_type = UDI_ATTR_STRING;
		cb->child_ID = 1;
		cb->attr_valid_length = 1;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, 3);
	} else if (level == UDI_ENUMERATE_NEXT && r->enumerated == 1 && r->work) {
		udi_instance_attr_list_t *a = cb->attr_list;
		r->enumerated = 2;
		udi_strcpy(a->attr_name, "gio_type");
		udi_strcpy((char *)a->attr_value, "tps6586x-rails");
		a->attr_length = sizeof "tps6586x-rails";
		a->attr_type = UDI_ATTR_STRING;
		cb->child_ID = 2;
		cb->attr_valid_length = 1;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, 4);
	} else
		udi_enumerate_ack(cb, level == UDI_ENUMERATE_RELEASE ?
		                  UDI_ENUMERATE_RELEASED : level == UDI_ENUMERATE_NEXT ?
		                  UDI_ENUMERATE_DONE : UDI_ENUMERATE_FAILED, 0);
}

static void manage(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent)
{
	struct rtc *r = UDI_GCB(cb)->context;
	(void)parent;
	if (op == UDI_DMGMT_UNBIND && r->bus) {
		if (r->unbinding || r->bound || r->pending || r->temp_bound || r->temp || r->rail_bound || r->rail_req ||
		    ALARM_BUSY(r)) {
			udi_devmgmt_ack(cb, 0, UDI_STAT_BUSY);
			return;
		}
		ti_close(&r->i2c);
		if (r->work)
			udi_cb_free(r->work);
		r->work = NULL;
		r->unbinding = cb;
		udi_bus_unbind_req(r->bus);
		return;
	}
	udi_devmgmt_ack(cb, 0, op == UDI_DMGMT_SUSPEND ?
	                UDI_STAT_NOT_SUPPORTED : UDI_OK);
}

static void cleanup(udi_mgmt_cb_t *cb) { udi_final_cleanup_ack(cb); }
static udi_mgmt_ops_t mgmt = {usage, enumerate, manage, cleanup};
static void attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));
}
static void detach_ack(udi_intr_detach_cb_t *cb) { udi_cb_free(UDI_GCB(cb)); }
static udi_bus_device_ops_t bus = {bus_event, bound, unbound, attach_ack, detach_ack};
static udi_ubit8_t flags[10];
static udi_primary_init_t primary = {&mgmt, flags, 0, 1, sizeof(struct rtc), 0, 0};
static udi_ops_init_t ops[] = {
	{1, 1, UDI_BUS_DEVICE_OPS_NUM, 0, (udi_ops_vector_t *)&bus, flags},
	{2, 2, UDI_X_RTC_PROVIDER_OPS_NUM, 0, (udi_ops_vector_t *)&provider, flags},
	{3, 3, UDI_GIO_PROVIDER_OPS_NUM, 0, (udi_ops_vector_t *)&temperature, flags},
	{4, 3, UDI_GIO_PROVIDER_OPS_NUM, 0, (udi_ops_vector_t *)&supplies, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{1, 1, UDI_BUS_BIND_CB_NUM, 0, 0, NULL},
	{2, 0, 0, TI_SCRATCH, 0, NULL}, {0}
};
udi_init_t udi_init_info = {&primary, NULL, ops, cbs, NULL, NULL};
