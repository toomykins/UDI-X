/* SPDX-License-Identifier: BSD-3-Clause */
/* Paz00 persistent RAM. Read-only, no erase or ECC repair. */
#define UDI_VERSION 0x101
#define UDI_PHYSIO_VERSION 0x101
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include <udi_physio.h>

struct logdev {
	udi_init_context_t init;
	udi_channel_event_cb_t *event;
	udi_bus_bind_cb_t *bus;
	udi_mgmt_cb_t *unbinding;
	udi_pio_handle_t map;
	udi_gio_xfer_cb_t *req;
	udi_gio_bind_cb_t *closing;
	udi_ubit8_t attr[8];
	unsigned index, bound, zone, span, offset, length, first, phase;
	/* UDI_PIO_MEM operands followed by the private bounce buffer. */
	udi_ubit8_t *mem;
};
#define TOTAL 0x100000UL
#define BASE 0x0f000000UL
#define CONSOLE 0x78000UL
#define LAST 0xf8000UL
#define SMALL 0x8000UL
#define HEADER 12
static const char *const attrs[] = {"plat_reg0_base", "plat_reg0_size"};
#define LOAD(r, pos) \
	{UDI_PIO_LOAD_IMM + UDI_PIO_R7, UDI_PIO_2BYTE, pos}, \
	{UDI_PIO_LOAD + UDI_PIO_MEM + UDI_PIO_R7, UDI_PIO_4BYTE, r}
static udi_pio_trans_t ops_pio[] = {
	LOAD(UDI_PIO_R0, 0), LOAD(UDI_PIO_R1, 4), LOAD(UDI_PIO_R2, 8),
	{UDI_PIO_REP_IN_IND, UDI_PIO_1BYTE,
	 UDI_PIO_REP_ARGS(UDI_PIO_MEM, UDI_PIO_R1, 1, UDI_PIO_R0, 1, UDI_PIO_R2)},
	{UDI_PIO_END_IMM, UDI_PIO_2BYTE, 0}
};

static void channel(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void bind_logdev(udi_gio_bind_cb_t *cb)
{
	struct logdev *r = UDI_GCB(cb)->context;
	if (r->map == UDI_NULL_PIO_HANDLE || r->bound || r->unbinding)
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
	else {
		r->bound = 1;
		udi_gio_bind_ack(cb, TOTAL, 0, UDI_OK);
	}
}

static void unbind_logdev(udi_gio_bind_cb_t *cb)
{
	struct logdev *r = UDI_GCB(cb)->context;
	if (r->req) {
		r->closing = cb;
		return;
	}
	r->closing = NULL;
	r->bound = 0;
	udi_gio_unbind_ack(cb);
}

static void answer(struct logdev *r, udi_status_t st)
{
	udi_gio_xfer_cb_t *req = r->req;
	r->req = NULL;
	if (st == UDI_OK)
		udi_gio_xfer_ack(req);
	else
		udi_gio_xfer_nak(req, st);
	if (r->closing)
		unbind_logdev(r->closing);
}

static void copied(udi_cb_t *cb, udi_buf_t *buf)
{
	UDI_MCB(cb, udi_gio_xfer_cb_t)->data_buf = buf;
	answer(cb->context, UDI_OK);
}

static void finish(struct logdev *r, udi_status_t st)
{
	udi_channel_event_cb_t *ev = r->event;
	r->event = NULL;
	if (st != UDI_OK && r->map != UDI_NULL_PIO_HANDLE) {
		udi_pio_unmap(r->map);
		r->map = UDI_NULL_PIO_HANDLE;
	}
	udi_channel_event_complete(ev, st);
}

static void release(struct logdev *r)
{
	if (r->mem)
		udi_mem_free(r->mem);
	r->mem = NULL;
	udi_pio_unmap(r->map);
	r->map = UDI_NULL_PIO_HANDLE;
	udi_bus_unbind_req(r->bus);
}

static void fetch(struct logdev *, unsigned, unsigned, unsigned);

static void complete(udi_cb_t *cb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	struct logdev *r = cb->context;
	udi_ubit8_t *p = r->mem + 12;
	unsigned available, blocks, capacity, start, size, pos;
	(void)buf;
	(void)result;
	if (st != UDI_OK) {
		answer(r, st);
		return;
	}
	if (!r->phase) {
		/* Linux reserves 16 parity bytes per 128 bytes and for
		 * the header. Check bounds before any payload access. */
		available = r->span - HEADER;
		blocks = (available - 16 + 143) / 144;
		capacity = available - 16 * (blocks + 1);
		start = UDI_ATTR32_GET(p + 4);
		size = UDI_ATTR32_GET(p + 8);
		if (UDI_ATTR32_GET(p) != 0x43474244UL || start > size ||
		    size > capacity || (size < capacity && start != size) ||
		    (size == capacity && start >= size)) {
			answer(r, UDI_STAT_HW_PROBLEM);
			return;
		}
		if (r->offset) {
			pos = r->offset - HEADER;
			if (pos > size || r->length > size - pos) {
				answer(r, UDI_STAT_NOT_UNDERSTOOD);
				return;
			}
			pos += start;
			if (pos >= size)
				pos -= size;
			r->first = size - pos;
			if (r->first > r->length)
				r->first = r->length;
			r->phase = 1;
			fetch(r, HEADER + pos, 0, r->first);
			return;
		}
	} else if (r->phase == 1 && r->length > r->first) {
		r->phase = 2;
		fetch(r, HEADER, r->first, r->length - r->first);
		return;
	}
	udi_buf_write(copied, cb, p, r->length, r->req->data_buf, 0,
	              r->length, UDI_NULL_BUF_PATH);
}

static void fetch(struct logdev *r, unsigned src, unsigned dst, unsigned count)
{
	UDI_ATTR32_SET(r->mem, r->zone + src);
	UDI_ATTR32_SET(r->mem + 4, 12 + dst);
	UDI_ATTR32_SET(r->mem + 8, count);
	udi_pio_trans(complete, UDI_GCB(r->req), r->map, 0, NULL, r->mem);
}

static void transfer(udi_gio_xfer_cb_t *cb)
{
	struct logdev *r = UDI_GCB(cb)->context;
	udi_gio_rw_params_t *rw = cb->tr_params;
	unsigned off, n;
	if (cb->op != UDI_GIO_OP_READ)
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_SUPPORTED);
	else if (!r->bound || r->closing)
		udi_gio_xfer_nak(cb, UDI_STAT_INVALID_STATE);
	else if (r->req)
		udi_gio_xfer_nak(cb, UDI_STAT_BUSY);
	else if (!rw || rw->offset_hi || rw->offset_lo >= TOTAL || !cb->data_buf)
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_UNDERSTOOD);
	else {
		off = rw->offset_lo;
		n = cb->data_buf->buf_size;
		if (off >= CONSOLE && off < LAST) {
			r->zone = CONSOLE;
			r->span = LAST - CONSOLE;
		} else {
			r->zone = off & ~(SMALL - 1);
			r->span = SMALL;
		}
		r->offset = off - r->zone;
		if (!n || n > 4096 || n > r->span - r->offset ||
		    (r->offset < HEADER && (r->offset || n != HEADER))) {
			udi_gio_xfer_nak(cb, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		r->req = cb;
		r->length = n;
		r->phase = 0;
		fetch(r, 0, 0, HEADER);
	}
}

static udi_gio_provider_ops_t provider = {
	channel, bind_logdev, unbind_logdev, transfer, udi_gio_event_res_unused
};

static void allocated(udi_cb_t *cb, void *mem)
{
	struct logdev *r = cb->context;
	r->mem = mem;
	finish(r, mem ? UDI_OK : UDI_STAT_RESOURCE_UNAVAIL);
}

static void mapped(udi_cb_t *cb, udi_pio_handle_t map)
{
	struct logdev *r = cb->context;
	r->map = map;
	if (map == UDI_NULL_PIO_HANDLE)
		finish(r, UDI_STAT_CANNOT_BIND);
	else
		udi_mem_alloc(allocated, cb, 12 + 4096, 0);
}

static void got_attr(udi_cb_t *cb, udi_instance_attr_type_t type, udi_size_t len)
{
	struct logdev *r = cb->context;
	if (!r->index) {
		if (type != UDI_ATTR_ARRAY8 || len != 8 || UDI_ATTR32_GET(r->attr + 4)
		    || UDI_ATTR32_GET(r->attr) != BASE) {
			finish(r, UDI_STAT_CANNOT_BIND);
			return;
		}
		udi_instance_attr_get(got_attr, cb, attrs[++r->index], 0, r->attr, 8);
	} else if (type != UDI_ATTR_UBIT32 || len != 4 || UDI_ATTR32_GET(r->attr) != TOTAL)
		finish(r, UDI_STAT_CANNOT_BIND);
	else
		udi_pio_map(mapped, cb, 0, 0, TOTAL, ops_pio,
		            sizeof ops_pio / sizeof ops_pio[0],
		            UDI_PIO_STRICTORDER | UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void bus_event(udi_channel_event_cb_t *ev)
{
	struct logdev *r = UDI_GCB(ev)->context;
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
	struct logdev *r = UDI_GCB(b)->context;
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
	struct logdev *r = UDI_GCB(b)->context;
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
	struct logdev *r = UDI_GCB(cb)->context;
	if ((level == UDI_ENUMERATE_START || level == UDI_ENUMERATE_START_RESCAN)
	    && r->map != UDI_NULL_PIO_HANDLE) {
		udi_instance_attr_list_t *a = cb->attr_list;
		udi_strcpy(a->attr_name, "gio_type");
		udi_strcpy((char *)a->attr_value, "ramoops");
		a->attr_length = sizeof "ramoops";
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
	struct logdev *r = UDI_GCB(cb)->context;
	(void)parent;
	if (op == UDI_DMGMT_UNBIND && r->bus) {
		if (r->unbinding || r->bound || r->req) {
			udi_devmgmt_ack(cb, 0, UDI_STAT_BUSY);
			return;
		}
		r->unbinding = cb;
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
static udi_primary_init_t primary = {&mgmt, flags, 0, 1, sizeof(struct logdev), 0, 0};
static udi_ops_init_t ops[] = {
	{1, 1, UDI_BUS_DEVICE_OPS_NUM, 0, (udi_ops_vector_t *)&bus, flags},
	{2, 2, UDI_GIO_PROVIDER_OPS_NUM, 0, (udi_ops_vector_t *)&provider, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{1, 1, UDI_BUS_BIND_CB_NUM, 8, 0, NULL}, {0}
};
udi_init_t udi_init_info = {&primary, NULL, ops, cbs, NULL, NULL};
