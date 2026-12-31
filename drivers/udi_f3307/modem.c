/* SPDX-License-Identifier: BSD-3-Clause */
/* Ericsson F3307 USB command channels. No modem policy or unsolicited TX. */
#define UDI_VERSION 0x101
#define UDI_USBDI_VERSION 0x091
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include <udi_usbdi.h>

#define LIMIT 512
#define RECORD (LIMIT + 4)
#define DATA 8
enum { CLAIM, OPEN, LIVE, CLOSE, FAILED };
enum { SEND, RECV, NOTICE, RESPONSE, SIGNALS };
struct modem {
	udi_init_context_t init;
	udi_channel_event_cb_t *event;
	udi_mgmt_cb_t *unbinding;
	udi_usbdi_bind_cb_t *bus;
	udi_usbdi_intfc_cb_t *iface;
	udi_usbdi_xfer_cb_t *x;
	udi_gio_xfer_cb_t *req;
	udi_gio_bind_cb_t *closing;
	unsigned state, ctl, data, wdm, notify, in, out, mps, limit;
	unsigned gone, bound, attached, op;
	udi_ubit8_t record[RECORD];
};

static unsigned le(const udi_ubit8_t *p)
{
	return p[0] + 256u * p[1];
}

/* Scan the active configuration. Only the exact control/data pairs
 * recorded for this modem may be claimed. In particular never take
 * interface 7, which belongs to the Ethernet function. */
static int describe(struct modem *r, udi_buf_t *buf)
{
	udi_ubit8_t b[27];
	unsigned off, end, len, role = 0, ctrl = 0, data = 0, pair = 0;
	if (!buf || buf->buf_size < 27)
		return 0;
	udi_buf_read(buf, 0, 27, b);
	if (b[0] != 18 || b[1] != 1 || le(b+8) != 0x0bdb ||
	    le(b+10) != 0x190a || b[18] != 9 || b[19] != 2)
		return 0;
	end = 18 + le(b+20);
	if (end != buf->buf_size)
		return 0;
	r->wdm = r->ctl == 5 || r->ctl == 8;
	if (!r->wdm && r->ctl != 1 && r->ctl != 3 && r->ctl != 9)
		return 0;
	r->data = r->wdm ? 0 : r->ctl + 1;
	r->limit = r->wdm ? 256 : LIMIT;
	for (off = 27; off < end; off += len) {
		if (end - off < 2)
			return 0;
		udi_buf_read(buf, off, 2, b);
		len = b[0];
		if (len < 2 || len > end - off)
			return 0;
		udi_buf_read(buf, off, len > sizeof b ? sizeof b : len, b);
		if (b[1] == 4) {
			if (len < 9)
				return 0;
			role = 0;
			if (b[3] != 0)
				continue;
			if (b[2] == r->ctl) {
				if (++ctrl != 1 || b[5] != 2 || b[6] != (r->wdm ? 9 : 2))
					return 0;
				role = 1;
			} else if (!r->wdm && b[2] == r->data) {
				if (++data != 1 || b[5] != 10)
					return 0;
				role = 2;
			}
		} else if (role == 1 && b[1] == 0x24) {
			if (len < 3)
				return 0;
			if (!r->wdm && b[2] == 6) {
				if (len != 5 || b[3] != r->ctl || b[4] != r->data || ++pair != 1)
					return 0;
			} else if (r->wdm && b[2] == 0x14) {
				if (len < 7 || le(b+5) < 256 || le(b+5) > LIMIT)
					return 0;
				r->limit = le(b+5);
			}
		} else if (role && b[1] == 5) {
			unsigned ep;
			if (len < 7)
				return 0;
			ep = b[2];
			if (!(ep & 15) || (ep & 0x70))
				return 0;
			if (role == 1) {
				if (r->notify || !(ep & 128) || (b[3] & 3) != 3 ||
				    le(b+4) < 8 || le(b+4) > LIMIT)
					return 0;
				r->notify = ep;
				r->mps = le(b+4);
			} else {
				if ((b[3] & 3) != 2 || le(b+4) != LIMIT)
					return 0;
				if (ep & 128) {
					if (r->in)
						return 0;
					r->in = ep;
				} else {
					if (r->out)
						return 0;
					r->out = ep;
				}
			}
		}
	}
	return ctrl && r->notify && (r->wdm ||
	       (pair && data && r->in && r->out && r->in != r->notify));
}

static void dispose(struct modem *);

static void finish(struct modem *r, udi_status_t st)
{
	udi_channel_event_cb_t *ev = r->event;
	r->event = NULL;
	r->state = st == UDI_OK ? LIVE : FAILED;
	udi_channel_event_complete(ev, st);
}

static void interface_req(struct modem *r, unsigned state)
{
	udi_usbdi_intfc_cb_t *i = r->iface;
	r->state = state;
	i->op = state == CLAIM ? UDI_USBDI_INTFC_CLAIM :
	        state == OPEN ? UDI_USBDI_INTFC_OPEN : UDI_USBDI_INTFC_CLOSE;
	i->intfc_num = r->wdm ? r->ctl : r->data;
	i->flags = r->wdm ? 0 : UDI_USBDI_INTFC_F_OTHER;
	i->alt_setting = i->bandwidth = i->reserved2 = i->result = 0;
	udi_usbdi_intfc_req(i);
}

static void interface_ack(udi_usbdi_intfc_cb_t *i, udi_status_t st)
{
	struct modem *r = UDI_GCB(i)->context;
	if (r->state == CLOSE || st != UDI_OK || i->result || r->gone)
		udi_usbdi_unbind_req(r->bus);
	else if (r->state == CLAIM)
		interface_req(r, OPEN);
	else
		finish(r, UDI_OK);
}

static void bound(udi_usbdi_bind_cb_t *b, udi_status_t st)
{
	struct modem *r = UDI_GCB(b)->context;
	int ok;
	r->ctl = b->intfc_num;
	r->attached = st == UDI_OK;
	ok = r->attached && !b->alt_setting && b->speed == UDI_USB_SPEED_HIGH &&
	     b->max_xfer >= LIMIT && describe(r, b->desc_buf) &&
	     (!r->wdm || b->max_ctrl >= r->limit);
	if (b->desc_buf)
		udi_buf_free(b->desc_buf);
	b->desc_buf = NULL;
	if (ok)
		interface_req(r, r->wdm ? OPEN : CLAIM);
	else if (r->attached)
		udi_usbdi_unbind_req(b);
	else
		dispose(r);
}

static void allocated(udi_cb_t *cb, udi_cb_t *work)
{
	struct modem *r = cb->context;
	if (!r->iface) {
		r->iface = UDI_MCB(work, udi_usbdi_intfc_cb_t);
		udi_cb_alloc(allocated, cb, 3, cb->channel);
	} else {
		r->x = UDI_MCB(work, udi_usbdi_xfer_cb_t);
		r->bus->meta_version = UDI_USBDI_VERSION;
		udi_usbdi_bind_req(r->bus);
	}
}

static void bus_event(udi_channel_event_cb_t *ev)
{
	struct modem *r = UDI_GCB(ev)->context;
	if (ev->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(ev, UDI_OK);
		return;
	}
	r->event = ev;
	r->bus = UDI_MCB(ev->params.parent_bound.bind_cb, udi_usbdi_bind_cb_t);
	udi_cb_alloc(allocated, UDI_GCB(ev), 2, UDI_GCB(ev)->channel);
}

static void detached(udi_usbdi_event_cb_t *cb)
{
	struct modem *r = UDI_GCB(cb)->context;
	if (cb->event == UDI_USBDI_EV_DETACHED)
		r->gone = 1;
	udi_usbdi_event_res(cb);
}

static void unbind_client(udi_gio_bind_cb_t *cb)
{
	struct modem *r = UDI_GCB(cb)->context;
	if (r->req) {
		r->closing = cb;
		return;
	}
	r->bound = 0;
	r->closing = NULL;
	udi_gio_unbind_ack(cb);
}

static void answer(struct modem *r, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = r->req;
	r->req = NULL;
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
	answer(cb->context, UDI_OK);
}

static void submit(struct modem *r, unsigned op, unsigned n, unsigned value)
{
	udi_usbdi_xfer_cb_t *x = r->x;
	int in = op == RECV || op == NOTICE || op == RESPONSE;
	r->op = op;
	x->flags = in ? UDI_USBDI_XFER_IN | UDI_USBDI_XFER_SHORT_OK : 0;
	x->ep_addr = op == NOTICE ? r->notify : op == RECV ? r->in :
	             op == SEND && !r->wdm ? r->out : 0;
	x->data_buf = op == SEND ? r->req->data_buf : NULL;
	if (op == SEND)
		r->req->data_buf = NULL;
	x->pkt_buf = NULL;
	x->n_pkts = x->frame = x->actual = x->result = 0;
	x->length = n;
	x->timeout_ms = 1000;
	udi_memset(x->setup, 0, sizeof x->setup);
	if (!x->ep_addr) {
		x->flags |= UDI_USBDI_XFER_SETUP;
		x->setup[0] = in ? 0xa1 : 0x21;
		x->setup[1] = op == SIGNALS ? 0x22 : op == RESPONSE ? 1 : 0;
		x->setup[2] = value;
		x->setup[4] = r->ctl;
		x->setup[6] = n & 255;
		x->setup[7] = n >> 8;
	}
	udi_usbdi_xfer_req(x);
}

static void completed(udi_usbdi_xfer_cb_t *x, udi_status_t st)
{
	struct modem *r = UDI_GCB(x)->context;
	unsigned n = x->actual;
	udi_buf_t *buf = x->data_buf;
	x->data_buf = NULL;
	if (x->result || n > x->length || r->gone)
		st = UDI_STAT_HW_PROBLEM;
	if (r->op == SEND) {
		r->req->data_buf = buf;
		answer(r, n == x->length ? st : UDI_STAT_HW_PROBLEM);
		return;
	}
	if (st == UDI_OK && n) {
		if (!buf || n > buf->buf_size)
			st = UDI_STAT_HW_PROBLEM;
		else
			udi_buf_read(buf, 0, n, r->record + 4);
	}
	if (buf)
		udi_buf_free(buf);
	if (st != UDI_OK || r->op == SIGNALS) {
		answer(r, st);
		return;
	}
	if (r->op == NOTICE) {
		udi_ubit8_t *v = r->record + 4;
		if (n != 8 || v[0] != 0xa1 || v[1] != 1 || le(v+2) ||
		    le(v+4) != r->ctl || le(v+6)) {
			answer(r, UDI_STAT_HW_PROBLEM);
			return;
		}
		submit(r, RESPONSE, r->limit, 0);
		return;
	}
	UDI_ATTR32_SET(r->record, n);
	udi_memset(r->record + 4 + n, 0, LIMIT - n);
	udi_buf_write(copied, UDI_GCB(r->req), r->record, RECORD,
	              r->req->data_buf, 0, RECORD, UDI_NULL_BUF_PATH);
}

static void transfer(udi_gio_xfer_cb_t *cb)
{
	struct modem *r = UDI_GCB(cb)->context;
	udi_gio_rw_params_t *rw = cb->tr_params;
	unsigned n = cb->data_buf ? cb->data_buf->buf_size : 0;
	udi_ubit8_t v;
	if (r->gone || r->state != LIVE || !r->bound || r->closing)
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_RESPONDING);
	else if (r->req)
		udi_gio_xfer_nak(cb, UDI_STAT_BUSY);
	else if (!rw || rw->offset_hi || !n)
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_UNDERSTOOD);
	else {
		r->req = cb;
		if (!rw->offset_lo && cb->op == UDI_GIO_OP_READ && n == 4) {
			r->record[0] = r->ctl;
			r->record[1] = r->wdm ? 9 : 2;
			r->record[2] = r->limit & 255;
			r->record[3] = r->limit >> 8;
			udi_buf_write(copied, UDI_GCB(cb), r->record, 4,
			              cb->data_buf, 0, 4, UDI_NULL_BUF_PATH);
		} else if (rw->offset_lo == DATA && cb->op == UDI_GIO_OP_READ && n == RECORD)
			submit(r, r->wdm ? NOTICE : RECV, r->wdm ? r->mps : LIMIT, 0);
		else if (rw->offset_lo == DATA && cb->op == UDI_GIO_OP_WRITE && n <= r->limit)
			submit(r, SEND, n, 0);
		else if (!r->wdm && rw->offset_lo == 4 && cb->op == UDI_GIO_OP_WRITE && n == 1) {
			udi_buf_read(cb->data_buf, 0, 1, &v);
			if (v < 4)
				submit(r, SIGNALS, 0, v);
			else
				answer(r, UDI_STAT_NOT_UNDERSTOOD);
		} else
			answer(r, UDI_STAT_NOT_UNDERSTOOD);
	}
}

static void channel(udi_channel_event_cb_t *ev)
{
	udi_channel_event_complete(ev, UDI_OK);
}

static void bind_client(udi_gio_bind_cb_t *cb)
{
	struct modem *r = UDI_GCB(cb)->context;
	if (r->gone || r->state != LIVE || r->bound)
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
	else {
		r->bound = 1;
		udi_gio_bind_ack(cb, DATA + RECORD, 0, UDI_OK);
	}
}

static void dispose(struct modem *r)
{
	if (r->iface)
		udi_cb_free(UDI_GCB(r->iface));
	if (r->x)
		udi_cb_free(UDI_GCB(r->x));
	r->iface = NULL;
	r->x = NULL;
	if (r->event)
		finish(r, UDI_STAT_CANNOT_BIND);
	else
		udi_devmgmt_ack(r->unbinding, 0, UDI_OK);
}

static void unbound(udi_usbdi_bind_cb_t *cb)
{
	struct modem *r = UDI_GCB(cb)->context;
	r->attached = 0;
	dispose(r);
}

static void manage(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent)
{
	struct modem *r = UDI_GCB(cb)->context;
	(void)parent;
	if (op != UDI_DMGMT_UNBIND) {
		udi_devmgmt_ack(cb, 0, op == UDI_DMGMT_SUSPEND ? UDI_STAT_NOT_SUPPORTED : UDI_OK);
		return;
	}
	if (r->req || r->bound || r->unbinding || r->event) {
		udi_devmgmt_ack(cb, 0, UDI_STAT_BUSY);
		return;
	}
	r->unbinding = cb;
	if (r->attached)
		interface_req(r, CLOSE);
	else
		dispose(r);
}

static void usage(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void enumerate(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	struct modem *r = UDI_GCB(cb)->context;
	if ((level == UDI_ENUMERATE_START || level == UDI_ENUMERATE_START_RESCAN)
	    && r->state == LIVE && !r->gone) {
		udi_instance_attr_list_t *a = cb->attr_list;
		udi_strcpy(a->attr_name, "gio_type");
		udi_strcpy((char *)a->attr_value, r->wdm ? "cdc-wdm" : "cdc-acm");
		a->attr_length = sizeof "cdc-wdm";
		a->attr_type = UDI_ATTR_STRING;
		cb->child_ID = 0;
		cb->attr_valid_length = 1;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, 2);
	} else
		udi_enumerate_ack(cb, level == UDI_ENUMERATE_RELEASE ?
		                  UDI_ENUMERATE_RELEASED : level == UDI_ENUMERATE_NEXT ?
		                  UDI_ENUMERATE_DONE : UDI_ENUMERATE_FAILED, 0);
}

static void cleanup(udi_mgmt_cb_t *cb) { udi_final_cleanup_ack(cb); }
static void pipe_ack(udi_usbdi_pipe_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));
}
static udi_mgmt_ops_t mgmt = {usage, enumerate, manage, cleanup};
static udi_usbdi_client_ops_t client = {
	bus_event, bound, unbound, interface_ack, completed, pipe_ack, detached
};
static udi_gio_provider_ops_t provider = {
	channel, bind_client, unbind_client, transfer, udi_gio_event_res_unused
};
static udi_ubit8_t flags[10];
static udi_primary_init_t primary = {&mgmt, flags, 0, 1, sizeof(struct modem), 0, 0};
static udi_ops_init_t ops[] = {
	{1, 1, UDI_USBDI_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&client, flags},
	{2, 2, UDI_GIO_PROVIDER_OPS_NUM, 0, (udi_ops_vector_t *)&provider, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{1, 1, UDI_USBDI_BIND_CB_NUM, 0, 0, NULL},
	{2, 1, UDI_USBDI_INTFC_CB_NUM, 0, 0, NULL},
	{3, 1, UDI_USBDI_XFER_CB_NUM, 0, 0, NULL}, {0}
};
udi_init_t udi_init_info = {&primary, NULL, ops, cbs, NULL, NULL};
