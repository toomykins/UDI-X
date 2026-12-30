/* SPDX-License-Identifier: BSD-2-Clause */
/* Tegra20 internal RTC. No access to alarm state, interrupt mask or PMIC. */
#define UDI_VERSION 0x101
#define UDI_PHYSIO_VERSION 0x101
#define UDI_X_RTC_VERSION 0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_rtc.h>

#include "calendar.h"

struct rtc {
	udi_init_context_t init;
	udi_channel_event_cb_t *event;
	udi_bus_bind_cb_t *bus;
	udi_mgmt_cb_t *unbinding;
	udi_pio_handle_t map;
	udi_x_rtc_time_cb_t *pending;
	udi_x_rtc_bind_cb_t *closing;
	udi_boolean_t bound;
	udi_ubit8_t attr[8];
	unsigned index;
	udi_ubit32_t target;
};
static const char *const attrs[] = {"plat_reg0_base", "plat_reg0_size"};

/* Reading milliseconds latches shadow seconds. Keep both reads in a
 * single strict-order transaction, with exclusive ownership of the latch. */
static udi_pio_trans_t read_clock[] = {
	{UDI_PIO_IN + UDI_PIO_R0, UDI_PIO_4BYTE, 0x10},
	{UDI_PIO_IN + UDI_PIO_R1, UDI_PIO_4BYTE, 0x0c},
	{UDI_PIO_LOAD_IMM + UDI_PIO_R2, UDI_PIO_2BYTE, 0},
	{UDI_PIO_STORE + UDI_PIO_SCRATCH + UDI_PIO_R2, UDI_PIO_4BYTE, UDI_PIO_R0},
	{UDI_PIO_LOAD_IMM + UDI_PIO_R2, UDI_PIO_2BYTE, 4},
	{UDI_PIO_STORE + UDI_PIO_SCRATCH + UDI_PIO_R2, UDI_PIO_4BYTE, UDI_PIO_R1},
	{UDI_PIO_END_IMM, UDI_PIO_2BYTE, 0},
};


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
	if (r->bound || r->unbinding || r->map == UDI_NULL_PIO_HANDLE) {
		udi_x_rtc_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	r->bound = TRUE;
	cb->max_req = 1;
	cb->n_ind = cb->instance_flags = 0;
	cb->caps = UDI_X_RTC_CAP_CENTURY;
	cb->min_year = 1970;
	cb->max_year = 2106;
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

static void sampled(udi_cb_t *cb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	struct rtc *r = cb->context;
	udi_x_rtc_time_cb_t *req = r->pending;
	udi_ubit8_t *s = cb->scratch;
	(void)buf;
	(void)result;
	if (st == UDI_OK) {
		udi_ubit32_t ms = UDI_ATTR32_GET(s);
		if (ms >= 1000)
			st = UDI_STAT_HW_PROBLEM;
		else
			calendar(&req->time, UDI_ATTR32_GET(s + 4), ms);
		if (st == UDI_OK)
			udi_x_mono_now(&req->sampled);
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
	else if (r->pending)
		udi_x_rtc_time_ack(cb, UDI_STAT_BUSY);
	else if (cb->op != UDI_X_RTC_GET_TIME)
		udi_x_rtc_time_ack(cb, UDI_STAT_NOT_SUPPORTED);
	else {
		r->pending = cb;
		udi_pio_trans(sampled, UDI_GCB(r->bus), r->map, 0, NULL, NULL);
	}
}

static void returned(udi_x_rtc_event_cb_t *cb) { udi_cb_free(UDI_GCB(cb)); }
static udi_x_rtc_provider_ops_t provider = {
	channel, bind_clock, unbind_clock, time_req, returned
};

static void finish(struct rtc *r, udi_status_t st)
{
	udi_channel_event_cb_t *ev = r->event;
	r->event = NULL;
	udi_channel_event_complete(ev, st);
}

static void mapped(udi_cb_t *cb, udi_pio_handle_t map)
{
	struct rtc *r = cb->context;
	r->map = map;
	finish(r, map == UDI_NULL_PIO_HANDLE ? UDI_STAT_CANNOT_BIND : UDI_OK);
}

static void got_attr(udi_cb_t *cb, udi_instance_attr_type_t type, udi_size_t len)
{
	struct rtc *r = cb->context;
	if (!r->index) {
		if (type != UDI_ATTR_ARRAY8 || len != 8 || UDI_ATTR32_GET(r->attr + 4)
		    || UDI_ATTR32_GET(r->attr) != 0x7000e000UL) {
			finish(r, UDI_STAT_CANNOT_BIND);
			return;
		}
		udi_instance_attr_get(got_attr, cb, attrs[++r->index], 0, r->attr, 8);
	} else if (type != UDI_ATTR_UBIT32 || len != 4 || UDI_ATTR32_GET(r->attr) != 256)
		finish(r, UDI_STAT_CANNOT_BIND);
	else
		udi_pio_map(mapped, cb, 0, 0, 256, read_clock,
		            sizeof read_clock / sizeof read_clock[0],
		            UDI_PIO_STRICTORDER | UDI_PIO_LITTLE_ENDIAN, 0, 0);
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
	    && r->map != UDI_NULL_PIO_HANDLE) {
		cb->child_ID = 0;
		cb->attr_valid_length = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, 2);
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
		if (r->unbinding || r->bound || r->pending) {
			udi_devmgmt_ack(cb, 0, UDI_STAT_BUSY);
			return;
		}
		udi_pio_unmap(r->map);
		r->map = UDI_NULL_PIO_HANDLE;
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
static udi_primary_init_t primary = {&mgmt, flags, 0, 0, sizeof(struct rtc), 0, 0};
static udi_ops_init_t ops[] = {
	{1, 1, UDI_BUS_DEVICE_OPS_NUM, 0, (udi_ops_vector_t *)&bus, flags},
	{2, 2, UDI_X_RTC_PROVIDER_OPS_NUM, 0, (udi_ops_vector_t *)&provider, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{1, 1, UDI_BUS_BIND_CB_NUM, 8, 0, NULL},
	{0}
};
udi_init_t udi_init_info = {&primary, NULL, ops, cbs, NULL, NULL};
