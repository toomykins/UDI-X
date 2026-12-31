/* SPDX-License-Identifier: BSD-3-Clause */
/* Paz00 normal I2C controllers. One bus and one GIO child per instance. */
#define UDI_GIO_VERSION 0x101
#include "packet.h"

struct port {
	udi_init_context_t init;
	udi_channel_event_cb_t *event;
	udi_bus_bind_cb_t *bus;
	udi_mgmt_cb_t *unbinding;
	struct ti_bus i2c;
	udi_cb_t *work;
	udi_gio_xfer_cb_t *request;
	udi_gio_bind_cb_t *closing;
	udi_boolean_t bound;
	unsigned id, edid, size, pos, index, verify;
	udi_ubit8_t attr[8], sample[256];
};
static const char *const attrs[] = {
	"plat_reg0_base", "plat_reg0_size", "plat_clock_frequency"
};
static const udi_ubit8_t codec_regs[] = {
	0x7c, 0x7e, 0x02, 0x04, 0x34, 0x3a, 0x3c, 0x3e
};

static void channel(udi_channel_event_cb_t *ev)
{
	udi_channel_event_complete(ev, UDI_OK);
}

static void bind_client(udi_gio_bind_cb_t *cb)
{
	struct port *r = UDI_GCB(cb)->context;
	if (r->bound || r->unbinding || r->i2c.fault)
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
	else {
		r->bound = TRUE;
		udi_gio_bind_ack(cb, r->edid ? 256 : r->size, 0, UDI_OK);
	}
}

static void unbind_client(udi_gio_bind_cb_t *cb)
{
	struct port *r = UDI_GCB(cb)->context;
	if (r->request) {
		r->closing = cb;
		return;
	}
	r->bound = FALSE;
	r->closing = NULL;
	udi_gio_unbind_ack(cb);
}

static void complete_read(struct port *r, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = r->request;
	r->request = NULL;
	if (!cb) {
		unbind_client(r->closing);
		return;
	}
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
	if (r->closing)
		unbind_client(r->closing);
}

static void copied(udi_cb_t *cb, udi_buf_t *buf)
{
	UDI_MCB(cb, udi_gio_xfer_cb_t)->data_buf = buf;
	complete_read(cb->context, UDI_OK);
}

static void finish(struct port *r, udi_status_t st)
{
	udi_channel_event_cb_t *ev = r->event;
	r->event = NULL;
	if (st != UDI_OK && r->work) {
		ti_close(&r->i2c);
		udi_cb_free(r->work);
		r->work = NULL;
	}
	udi_channel_event_complete(ev, st);
}

static udi_boolean_t valid_edid(const udi_ubit8_t *v)
{
	unsigned i, sum = 0;
	for (i = 0; i < 128; i++) {
		if (i < 8 && v[i] != ((i == 0 || i == 7) ? 0 : 255))
			return FALSE;
		sum += v[i];
	}
	return !(sum & 255) && v[18] == 1;
}

static udi_boolean_t valid_extension(const udi_ubit8_t *v)
{
	unsigned i, sum = 0;
	if (!v[0] || v[0] == 255)
		return FALSE;
	for (i = 0; i < 128; ++i)
		sum += v[i];
	return !(sum & 255);
}

static void next(struct port *r);


static void received(struct ti_bus *b, udi_status_t st)
{
	struct port *r = b->owner;
	if (st == UDI_OK) {
		if (r->verify && udi_memcmp(r->sample + r->pos, b->data, b->count)) {
			complete_read(r, UDI_STAT_HW_PROBLEM);
			return;
		}
		udi_memcpy(r->sample + r->pos, b->data, b->count);
		r->pos += b->count;
		if (!r->edid && r->pos == 4 &&
		    (r->sample[0] != 0x10 || r->sample[1] != 0xec || r->sample[2] != 0x5c))
			st = UDI_STAT_HW_PROBLEM;
		else if (r->event && r->pos == 4) {
			finish(r, UDI_OK);
			return;
		} else if (r->edid && r->pos == 128 && (!valid_edid(r->sample) ||
		           (r->size == 256 && !r->sample[126]))) {
			st = UDI_STAT_HW_PROBLEM;
		} else if (r->pos < r->size) {
			next(r);
			return;
		} else if (r->edid && r->size == 256 && !valid_extension(r->sample + 128))
			st = UDI_STAT_HW_PROBLEM;
		else if (r->edid && !r->verify) {
			r->verify = 1;
			r->pos = 0;
			next(r);
			return;
		}
	}
	if (r->event)
		finish(r, st);
	else if (st != UDI_OK)
		complete_read(r, st);
	else
		udi_buf_write(copied, UDI_GCB(r->request), r->sample, r->size,
		              r->request->data_buf, 0, r->size, UDI_NULL_BUF_PATH);
}

static void next(struct port *r)
{
	udi_status_t st;
	if (r->edid)
		st = ti_read(&r->i2c, 0x50, r->pos, 8, received);
	else
		st = ti_read(&r->i2c, 0x1e, codec_regs[r->pos / 2], 2, received);
	if (st != UDI_OK)
		received(&r->i2c, st);
}

static void read_client(udi_gio_xfer_cb_t *cb)
{
	struct port *r = UDI_GCB(cb)->context;
	udi_gio_rw_params_t *rw = cb->tr_params;
	if (cb->op != UDI_GIO_OP_READ)
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_SUPPORTED);
	else if (!r->bound || r->closing)
		udi_gio_xfer_nak(cb, UDI_STAT_INVALID_STATE);
	else if (r->request)
		udi_gio_xfer_nak(cb, UDI_STAT_BUSY);
	else if (!rw || rw->offset_lo || rw->offset_hi || !cb->data_buf ||
	         (r->edid ? cb->data_buf->buf_size != 128 && cb->data_buf->buf_size != 256
	                : cb->data_buf->buf_size != r->size))
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_UNDERSTOOD);
	else {
		if (r->edid)
			r->size = cb->data_buf->buf_size;
		r->verify = 0;
		r->request = cb;
		r->pos = 0;
		next(r);
	}
}

static udi_gio_provider_ops_t provider = {
	channel, bind_client, unbind_client, read_client, udi_gio_event_res_unused
};

static void opened(struct ti_bus *b, udi_status_t st)
{
	struct port *r = b->owner;
	r->pos = 0;
	if (st != UDI_OK || r->edid)
		finish(r, st);
	else
		next(r);
}

static void allocated(udi_cb_t *cb, udi_cb_t *work)
{
	struct port *r = cb->context;
	r->work = work;
	ti_open(&r->i2c, work, r->id, r, opened);
}

static void got_attr(udi_cb_t *cb, udi_instance_attr_type_t type, udi_size_t len)
{
	struct port *r = cb->context;
	udi_ubit32_t v = UDI_ATTR32_GET(r->attr);
	if (!r->index) {
		if (type != UDI_ATTR_ARRAY8 || len != 8 || UDI_ATTR32_GET(r->attr + 4) ||
		    (v != 0x7000c000UL && v != 0x7000c400UL)) {
			finish(r, UDI_STAT_CANNOT_BIND);
			return;
		}
		r->id = v == 0x7000c400UL;
		r->edid = r->id;
		r->size = r->edid ? 128 : 2 * sizeof codec_regs;
	} else if (type != UDI_ATTR_UBIT32 || len != 4 ||
	           (r->index == 1 ? v != 256u : r->id ? v != 100000u :
	            (v != 400000u && v != 397059u))) {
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
	struct port *r = UDI_GCB(ev)->context;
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
	struct port *r = UDI_GCB(b)->context;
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
	struct port *r = UDI_GCB(b)->context;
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
	struct port *r = UDI_GCB(cb)->context;
	if ((level == UDI_ENUMERATE_START || level == UDI_ENUMERATE_START_RESCAN)
	    && r->work) {
		udi_instance_attr_list_t *a = cb->attr_list;
		const char *kind = r->edid ? "edid" : "alc5632";
		udi_strcpy(a->attr_name, "gio_type");
		udi_strcpy((char *)a->attr_value, kind);
		a->attr_length = r->edid ? sizeof "edid" : sizeof "alc5632";
		a->attr_type = UDI_ATTR_STRING;
		cb->child_ID = 0;
		cb->attr_valid_length = 1;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, 2);
	} else
		udi_enumerate_ack(cb, level == UDI_ENUMERATE_RELEASE ?
		                  UDI_ENUMERATE_RELEASED : level == UDI_ENUMERATE_NEXT ?
		                  UDI_ENUMERATE_DONE : UDI_ENUMERATE_FAILED, 0);
}

static void manage(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent)
{
	struct port *r = UDI_GCB(cb)->context;
	(void)parent;
	if (op == UDI_DMGMT_UNBIND && r->bus) {
		if (r->unbinding || r->bound || r->request) {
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
static udi_primary_init_t primary = {&mgmt, flags, 0, 1, sizeof(struct port), 0, 0};
static udi_ops_init_t ops[] = {
	{1, 1, UDI_BUS_DEVICE_OPS_NUM, 0, (udi_ops_vector_t *)&bus, flags},
	{2, 2, UDI_GIO_PROVIDER_OPS_NUM, 0, (udi_ops_vector_t *)&provider, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{1, 1, UDI_BUS_BIND_CB_NUM, 0, 0, NULL},
	{2, 0, 0, TI_SCRATCH, 0, NULL}, {0}
};
udi_init_t udi_init_info = {&primary, NULL, ops, cbs, NULL, NULL};
