/* SPDX-License-Identifier: BSD-3-Clause */
#include "display.h"

/* One child. Register set 1 must be an exclusive grant of just the
 * inherited frame. A raw SoC DT node without a grant cannot bind. */
#define GRANT PAZ_BYTES
struct dc {
	struct paz_display d;
	udi_channel_event_cb_t *event;
	udi_bus_bind_cb_t *bus;
	udi_mgmt_cb_t *unbinding;
	udi_ubit8_t attr[8];
	unsigned index;
};
static const char *const attrs[] = {
	"plat_reg0_base", "plat_reg0_size", "plat_reg1_base", "plat_reg1_size"
};

static void finish(struct paz_display *d, udi_status_t st)
{
	struct dc *dc = (struct dc *)d;
	udi_channel_event_cb_t *ev = dc->event;
	dc->event = NULL;
	udi_channel_event_complete(ev, st);
}


static void got_attr(udi_cb_t *cb, udi_instance_attr_type_t type, udi_size_t len)
{
	struct dc *dc = cb->context;
	udi_ubit32_t v = UDI_ATTR32_GET(dc->attr);
	if ((dc->index % 2 == 0 ?
	     type != UDI_ATTR_ARRAY8 || len != 8 || UDI_ATTR32_GET(dc->attr + 4) :
	     type != UDI_ATTR_UBIT32 || len != 4) ||
	    (dc->index == 0 && v != 0x54200000UL) ||
	    (dc->index == 1 && v != 0x40000UL) ||
	    (dc->index == 3 && v != GRANT)) {
		finish(&dc->d, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (dc->index == 2)
		dc->d.fb.bus = v;
	if (++dc->index < 4) {
		udi_instance_attr_get(got_attr, cb, attrs[dc->index], 0,
		                      dc->attr, sizeof dc->attr);
		return;
	}
	if (dc->d.fb.bus > 0x20000000UL - GRANT) {
		finish(&dc->d, UDI_STAT_CANNOT_BIND);
		return;
	}
	dc->d.fb.length = v;
	dc->d.client_map = TRUE;
	dc->d.attached = finish;
	paz_attach(&dc->d, cb);
}

static void bus_event(udi_channel_event_cb_t *ev)
{
	struct dc *dc = UDI_GCB(ev)->context;
	if (ev->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(ev, UDI_OK);
		return;
	}
	dc->event = ev;
	dc->bus = UDI_MCB(ev->params.parent_bound.bind_cb, udi_bus_bind_cb_t);
	udi_bus_bind_req(dc->bus);
}

static void bound(udi_bus_bind_cb_t *b, udi_dma_constraints_t limits,
                  udi_ubit8_t endian, udi_status_t st)
{
	struct dc *dc = UDI_GCB(b)->context;
	(void)endian;
	udi_dma_constraints_free(limits);
	if (st != UDI_OK) {
		finish(&dc->d, st);
		return;
	}
	dc->index = 0;
	udi_instance_attr_get(got_attr, UDI_GCB(b), attrs[0], 0,
	                      dc->attr, sizeof dc->attr);
}

static void unbound(udi_bus_bind_cb_t *b)
{
	struct dc *dc = UDI_GCB(b)->context;
	udi_mgmt_cb_t *m = dc->unbinding;
	dc->bus = NULL;
	dc->unbinding = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
}

static void usage(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void enumerate(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	struct dc *dc = UDI_GCB(cb)->context;
	if ((level == UDI_ENUMERATE_START || level == UDI_ENUMERATE_START_RESCAN)
	    && dc->d.valid) {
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
	struct dc *dc = UDI_GCB(cb)->context;
	(void)parent;
	if (op == UDI_DMGMT_UNBIND && dc->bus) {
		if (dc->unbinding || dc->d.bound || dc->d.attaching) {
			udi_devmgmt_ack(cb, 0, UDI_STAT_BUSY);
			return;
		}
		paz_invalidate(&dc->d);
		dc->unbinding = cb;
		udi_bus_unbind_req(dc->bus);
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
static udi_primary_init_t primary = {&mgmt, flags, 0, 0, sizeof(struct dc), 0, 0};
static udi_ops_init_t ops[] = {
	{1, 1, UDI_BUS_DEVICE_OPS_NUM, 0, (udi_ops_vector_t *)&bus, flags},
	{2, 2, UDI_X_DISPLAY_PROVIDER_OPS_NUM, 0, (udi_ops_vector_t *)&paz_display_ops, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{1, 1, UDI_BUS_BIND_CB_NUM, PAZ_SCRATCH, 0, NULL}, {0}
};
udi_init_t udi_init_info = {&primary, NULL, ops, cbs, NULL, NULL};
