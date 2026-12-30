/* SPDX-License-Identifier: BSD-2-Clause */
/* Paz00 PWM0. Only adjust duty on an exclusively inherited active panel. */
#define UDI_VERSION 0x101
#define UDI_PHYSIO_VERSION 0x101
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include <udi_physio.h>

struct pwm {
	udi_init_context_t init;
	udi_channel_event_cb_t *event;
	udi_bus_bind_cb_t *bus;
	udi_mgmt_cb_t *unbinding;
	udi_pio_handle_t map;
	udi_gio_xfer_cb_t *req;
	udi_gio_bind_cb_t *closing;
	udi_ubit8_t attr[8], level;
	udi_ubit32_t saved, target;
	udi_status_t error;
	unsigned index, bound, dirty;
};
static const char *const attrs[] = {"plat_reg0_base", "plat_reg0_size"};
enum { WRITE = 1, READ };
static udi_pio_trans_t ops_pio[] = {
	{UDI_PIO_LABEL, 0, WRITE},
	{UDI_PIO_LOAD_IMM + UDI_PIO_R0, UDI_PIO_2BYTE, 0},
	{UDI_PIO_LOAD + UDI_PIO_SCRATCH + UDI_PIO_R0, UDI_PIO_4BYTE, UDI_PIO_R1},
	{UDI_PIO_OUT + UDI_PIO_R1, UDI_PIO_4BYTE, 0},
	{UDI_PIO_LABEL, 0, READ},
	{UDI_PIO_IN + UDI_PIO_R1, UDI_PIO_4BYTE, 0},
	{UDI_PIO_LOAD_IMM + UDI_PIO_R0, UDI_PIO_2BYTE, 0},
	{UDI_PIO_STORE + UDI_PIO_SCRATCH + UDI_PIO_R0, UDI_PIO_4BYTE, UDI_PIO_R1},
	{UDI_PIO_END_IMM, UDI_PIO_2BYTE, 0}
};

static unsigned ticks(unsigned level)
{
	unsigned v = level == 16 ? 255 : level * 16;
	return (v * 256 + 127) / 255;
}

static void channel(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void bind_pwm(udi_gio_bind_cb_t *cb)
{
	struct pwm *r = UDI_GCB(cb)->context;
	if (r->map == UDI_NULL_PIO_HANDLE || r->bound || r->unbinding)
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
	else {
		r->bound = 1;
		udi_gio_bind_ack(cb, 1, 0, UDI_OK);
	}
}

static void unbind_pwm(udi_gio_bind_cb_t *cb)
{
	struct pwm *r = UDI_GCB(cb)->context;
	if (r->req) {
		r->closing = cb;
		return;
	}
	r->closing = NULL;
	r->bound = 0;
	udi_gio_unbind_ack(cb);
}

static void answer(struct pwm *r, udi_status_t st)
{
	udi_gio_xfer_cb_t *req = r->req;
	r->req = NULL;
	if (st == UDI_OK)
		udi_gio_xfer_ack(req);
	else
		udi_gio_xfer_nak(req, st);
	if (r->closing)
		unbind_pwm(r->closing);
}

static void copied(udi_cb_t *cb, udi_buf_t *buf)
{
	UDI_MCB(cb, udi_gio_xfer_cb_t)->data_buf = buf;
	answer(cb->context, UDI_OK);
}

static void finish(struct pwm *r, udi_status_t st)
{
	udi_channel_event_cb_t *ev = r->event;
	r->event = NULL;
	if (st != UDI_OK && r->map != UDI_NULL_PIO_HANDLE) {
		udi_pio_unmap(r->map);
		r->map = UDI_NULL_PIO_HANDLE;
	}
	udi_channel_event_complete(ev, st);
}

static void release(struct pwm *r)
{
	udi_pio_unmap(r->map);
	r->map = UDI_NULL_PIO_HANDLE;
	udi_bus_unbind_req(r->bus);
}

static void complete(udi_cb_t *cb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	struct pwm *r = cb->context;
	udi_ubit8_t *s = cb->scratch;
	udi_ubit32_t v = UDI_ATTR32_GET(s);
	unsigned duty = (v >> 16) & 511;
	(void)buf;
	(void)result;
	if (r->event) {
		if (st != UDI_OK || (v & 0xfe00e000UL) != 0x80000000UL || duty > 256) {
			finish(r, UDI_STAT_CANNOT_BIND);
			return;
		}
		r->saved = v;
		for (r->level = 0; r->level < 16; ++r->level)
			if (2 * duty < ticks(r->level) + ticks(r->level + 1))
				break;
		finish(r, UDI_OK);
		return;
	}
	if (st == UDI_OK && v != r->target)
		st = UDI_STAT_HW_PROBLEM;
	if (r->unbinding) {
		r->error = st;
		release(r);
		return;
	}
	if (st == UDI_OK) {
		r->dirty = v != r->saved;
		udi_buf_read(r->req->data_buf, 0, 1, &r->level);
	} else
		r->error = st;
	answer(r, st);
}

static void write_pwm(struct pwm *r, udi_ubit32_t target)
{
	udi_cb_t *cb = UDI_GCB(r->bus);
	udi_ubit8_t *s = cb->scratch;
	r->target = target;
	r->dirty = 1;
	UDI_ATTR32_SET(s, target);
	udi_pio_trans(complete, cb, r->map, WRITE, NULL, NULL);
}

static void transfer(udi_gio_xfer_cb_t *cb)
{
	struct pwm *r = UDI_GCB(cb)->context;
	udi_gio_rw_params_t *rw = cb->tr_params;
	udi_ubit8_t level;
	if (cb->op != UDI_GIO_OP_READ && cb->op != UDI_GIO_OP_WRITE)
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_SUPPORTED);
	else if (!r->bound || r->closing || r->error)
		udi_gio_xfer_nak(cb, UDI_STAT_INVALID_STATE);
	else if (r->req)
		udi_gio_xfer_nak(cb, UDI_STAT_BUSY);
	else if (!rw || rw->offset_lo || rw->offset_hi || !cb->data_buf ||
	         cb->data_buf->buf_size != 1)
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_UNDERSTOOD);
	else if (cb->op == UDI_GIO_OP_READ) {
		r->req = cb;
		udi_buf_write(copied, UDI_GCB(cb), &r->level, 1,
		              cb->data_buf, 0, 1, UDI_NULL_BUF_PATH);
	} else {
		udi_buf_read(cb->data_buf, 0, 1, &level);
		if (level > 16) {
			udi_gio_xfer_nak(cb, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		r->req = cb;
		write_pwm(r, (r->saved & 0x80001fffUL) | ((udi_ubit32_t)ticks(level) << 16));
	}
}

static udi_gio_provider_ops_t provider = {
	channel, bind_pwm, unbind_pwm, transfer, udi_gio_event_res_unused
};

static void mapped(udi_cb_t *cb, udi_pio_handle_t map)
{
	struct pwm *r = cb->context;
	r->map = map;
	if (map == UDI_NULL_PIO_HANDLE)
		finish(r, UDI_STAT_CANNOT_BIND);
	else
		udi_pio_trans(complete, cb, map, READ, NULL, NULL);
}
static void got_attr(udi_cb_t *cb, udi_instance_attr_type_t type, udi_size_t len)
{
	struct pwm *r = cb->context;
	if (!r->index) {
		if (type != UDI_ATTR_ARRAY8 || len != 8 || UDI_ATTR32_GET(r->attr + 4)
		    || UDI_ATTR32_GET(r->attr) != 0x7000a000UL) {
			finish(r, UDI_STAT_CANNOT_BIND);
			return;
		}
		udi_instance_attr_get(got_attr, cb, attrs[++r->index], 0, r->attr, 8);
	} else if (type != UDI_ATTR_UBIT32 || len != 4 || UDI_ATTR32_GET(r->attr) != 256)
		finish(r, UDI_STAT_CANNOT_BIND);
	else
		udi_pio_map(mapped, cb, 0, 0, 256, ops_pio,
		            sizeof ops_pio / sizeof ops_pio[0],
		            UDI_PIO_STRICTORDER | UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void bus_event(udi_channel_event_cb_t *ev)
{
	struct pwm *r = UDI_GCB(ev)->context;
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
	struct pwm *r = UDI_GCB(b)->context;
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
	struct pwm *r = UDI_GCB(b)->context;
	udi_mgmt_cb_t *m = r->unbinding;
	r->bus = NULL;
	r->unbinding = NULL;
	udi_devmgmt_ack(m, 0, r->error);
}

static void usage(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void enumerate(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	struct pwm *r = UDI_GCB(cb)->context;
	if ((level == UDI_ENUMERATE_START || level == UDI_ENUMERATE_START_RESCAN)
	    && r->map != UDI_NULL_PIO_HANDLE) {
		udi_instance_attr_list_t *a = cb->attr_list;
		udi_strcpy(a->attr_name, "gio_type");
		udi_strcpy((char *)a->attr_value, "pwm-backlight");
		a->attr_length = sizeof "pwm-backlight";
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
	struct pwm *r = UDI_GCB(cb)->context;
	(void)parent;
	if (op == UDI_DMGMT_UNBIND && r->bus) {
		if (r->unbinding || r->bound || r->req) {
			udi_devmgmt_ack(cb, 0, UDI_STAT_BUSY);
			return;
		}
		r->unbinding = cb;
		if (r->dirty)
			write_pwm(r, r->saved);
		else
			release(r);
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
static udi_primary_init_t primary = {&mgmt, flags, 0, 1, sizeof(struct pwm), 0, 0};
static udi_ops_init_t ops[] = {
	{1, 1, UDI_BUS_DEVICE_OPS_NUM, 0, (udi_ops_vector_t *)&bus, flags},
	{2, 2, UDI_GIO_PROVIDER_OPS_NUM, 0, (udi_ops_vector_t *)&provider, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{1, 1, UDI_BUS_BIND_CB_NUM, 8, 0, NULL}, {0}
};
udi_init_t udi_init_info = {&primary, NULL, ops, cbs, NULL, NULL};
