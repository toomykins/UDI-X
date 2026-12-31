/*
 * drivers/udi_viorng/viorng.c -- UDI driver for the virtio entropy device
 * (OASIS VIRTIO 1.2 §5.4) over virtio-PCI, a udi_gio provider: a GIO
 * READ of n bytes returns n bytes of entropy from the device; the offset
 * means nothing (the device is unsized: bind_ack reports size 0); WRITE
 * and the other operations are refused.  GIO is UDI 1.01's own generic
 * byte-transfer metalanguage, so any OS's GIO client (via GIO READ) can read it with no new
 * metalanguage.  The transport, initialisation and the virtqueue are the
 * shared library in drivers/virtio.  Strict ISO C90, one region.
 *
 * One request queue (requestq); one device-writable buffer of up to a
 * page in flight; the device may fill fewer bytes than asked (§5.4.6),
 * so a transfer takes as many requests as it needs.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>

#include "../virtio/virtio.h"

#define VR_META_BUS	1
#define VR_META_GIO	2

#define VR_OPS_DEV	1
#define VR_OPS_GIO	2
#define VR_OPS_INTR	3

#define VR_CB_BUS_BIND		1
#define VR_CB_INTR_ATTACH	2
#define VR_CB_INTR_EVENT	3
#define VR_CB_INTR_DETACH	4
#define VR_CB_GCB		5

#define VR_QLEN		4	/* GIO requests waiting */
#define VR_EMPTY_MAX	64	/* empty answers in a row: give up */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} vr_chan_t;

typedef struct {
	vio_dev_t	v;		/* first: the library's */

	vio_page_t	pg;
	udi_boolean_t	have_page;
	udi_buf_path_t	buf_path;
	udi_boolean_t	have_path;
	udi_ubit8_t	tag;

	udi_boolean_t	child_bound;
	udi_gio_bind_cb_t *unbind_wait;	/* waits for cur */
	udi_mgmt_cb_t	*devmgmt_wait;
	udi_enumerate_cb_t *enum_new;

	udi_gio_xfer_cb_t *q[VR_QLEN];
	udi_ubit8_t	q_head, q_n;
	udi_gio_xfer_cb_t *cur;
	udi_ubit32_t	done, len;	/* bytes of cur */
	udi_ubit32_t	got;		/* this request's answer */
	udi_boolean_t	in_flight;
	udi_ubit8_t	empty;

	udi_ubit32_t	n_bytes, n_req, n_err;
} vr_rdata_t;

#define RD(v)	((vr_rdata_t *)(v))

static void next_xfer(vr_rdata_t *rd);
static void request(vr_rdata_t *rd);

static void
cur_done(vr_rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->cur;
	udi_gio_bind_cb_t *u = rd->unbind_wait;
	udi_mgmt_cb_t *m;

	rd->cur = NULL;
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else {
		rd->n_err++;
		udi_gio_xfer_nak(cb, st);
	}
	if (u != NULL) {
		rd->unbind_wait = NULL;
		udi_gio_unbind_ack(u);
		if ((m = rd->devmgmt_wait) != NULL) {
			rd->devmgmt_wait = NULL;
			vio_teardown(&rd->v, m);
		}
		return;
	}
	next_xfer(rd);
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	vr_rdata_t *rd = ((vr_chan_t *)gcb->context)->rdata;

	rd->cur->data_buf = buf;
	rd->done += rd->got;
	rd->n_bytes += rd->got;
	if (rd->done >= rd->len)
		cur_done(rd, UDI_OK);
	else if (rd->unbind_wait != NULL)	/* a dry source may never */
		cur_done(rd, UDI_STAT_TERMINATED);	/* give the rest */
	else
		request(rd);
}

/* one request for the rest of cur (a page at most) */
static void
request(vr_rdata_t *rd)
{
	vio_seg_t seg;
	udi_ubit32_t n = rd->len - rd->done;

	if (rd->v.gone || rd->v.broken) {
		cur_done(rd, rd->v.gone ? UDI_STAT_NOT_RESPONDING :
			 UDI_STAT_HW_PROBLEM);
		return;
	}
	if (n > VIO_PAGE)
		n = VIO_PAGE;
	seg.bus = rd->pg.bus;
	seg.len = n;
	seg.dev_writes = 1;
	rd->in_flight = TRUE;
	rd->n_req++;
	if (!vio_vq_add(&rd->v.vq[0], &seg, 1, &rd->tag))
		udi_assert(0);
	vio_vq_publish(&rd->v, &rd->v.vq[0]);
}

static void
next_xfer(vr_rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb;

	if (rd->cur != NULL || rd->in_flight || rd->q_n == 0 ||
	    !rd->v.running)
		return;
	cb = rd->q[rd->q_head];
	rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % VR_QLEN);
	rd->q_n--;
	rd->cur = cb;
	rd->done = 0;
	rd->empty = 0;
	rd->len = cb->data_buf != NULL ? (udi_ubit32_t)cb->data_buf->buf_size
				       : 0;
	if (rd->len == 0) {
		cur_done(rd, UDI_OK);
		return;
	}
	request(rd);
}

/* ---- the library's hooks ------------------------------------------------------ */

/* the device answered the request with n bytes */
static void
answered(vr_rdata_t *rd, udi_ubit32_t n)
{
	udi_ubit32_t want;

	rd->in_flight = FALSE;
	if (rd->cur == NULL) {		/* its client unbound meanwhile */
		next_xfer(rd);
		return;
	}
	want = rd->len - rd->done;
	if (want > VIO_PAGE)
		want = VIO_PAGE;
	if (n > want)
		n = want;	/* (a device that says more than it may) */
	if (n == 0) {
		if (++rd->empty >= VR_EMPTY_MAX)
			cur_done(rd, UDI_STAT_HW_PROBLEM);
		else
			request(rd);
		return;
	}
	rd->empty = 0;
	rd->got = n;
	/* may call back before it returns: nothing after this */
	udi_buf_write(copied, UDI_GCB(rd->cur), rd->pg.va, n,
		      rd->cur->data_buf, rd->done, n, rd->buf_path);
}

static void
vr_config_changed(vio_dev_t *v)
{
	vr_rdata_t *rd = RD(v);
	udi_boolean_t lost = rd->in_flight;

	if (!v->gone && !v->broken)
		return;
	rd->in_flight = FALSE;
	if (lost && rd->cur != NULL)
		cur_done(rd, v->gone ? UDI_STAT_NOT_RESPONDING :
			 UDI_STAT_HW_PROBLEM);
	else
		next_xfer(rd);		/* fails what waits */
}

static void
vr_queue_intr(vio_dev_t *v)
{
	udi_ubit32_t n = 0;

	/* also with nothing in flight: a used entry is then an error, which
	 * vio_vq_used notices */
	while (vio_vq_used(v, &v->vq[0], &n) != NULL)
		answered(RD(v), n);
	if (v->broken)
		vr_config_changed(v);
}

static void
vr_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	vr_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	rd->have_path = TRUE;
	vio_start_done(&rd->v, UDI_OK);
}

static void
vr_page_got(vio_dev_t *v, udi_status_t st)
{
	if (st != UDI_OK) {
		vio_start_done(v, st);
		return;
	}
	RD(v)->have_page = TRUE;
	udi_buf_path_alloc(vr_path_got, v->d_gcb);
}

static void
vr_start(vio_dev_t *v)
{
	vio_pages_alloc(v, &RD(v)->pg, 1, vr_page_got);
}

static void
vr_release(vio_dev_t *v)
{
	vr_rdata_t *rd = RD(v);

	if (rd->have_page)
		vio_pages_free(&rd->pg, 1);
	rd->have_page = FALSE;
	if (rd->have_path)
		udi_buf_path_free(rd->buf_path);
	rd->have_path = FALSE;
	udi_debug_printf("viorng: released (%u bytes in %u requests, %u "
			 "errors)\n", (unsigned)rd->n_bytes,
			 (unsigned)rd->n_req, (unsigned)rd->n_err);
}

const vio_driver_t vio_driver = {
	VIRTIO_ID_RNG, "viorng",
	(1UL << VIRTIO_F_EVENT_IDX), 0,
	1, { 8, 0, 0 },
	VR_OPS_INTR, VR_CB_INTR_ATTACH, VR_CB_INTR_EVENT, VR_CB_INTR_DETACH,
	VR_CB_GCB,
	vr_start, NULL, vr_queue_intr, vr_config_changed, vr_release
};

/* ---- udi_gio provider ops ------------------------------------------------------ */

static void
vr_gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
vr_gio_bind_req(udi_gio_bind_cb_t *cb)
{
	vr_chan_t *ch = UDI_GCB(cb)->context;
	vr_rdata_t *rd = ch->rdata;

	if (!rd->v.running || rd->child_bound || ch->child_ID != 0) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	udi_gio_bind_ack(cb, 0, 0, UDI_OK);	/* unsized */
}

static void
vr_gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	vr_chan_t *ch = UDI_GCB(cb)->context;
	vr_rdata_t *rd = ch->rdata;
	udi_gio_xfer_cb_t *x;

	/* A dry source keeps a request for as long as it likes, so do not
	 * wait for it.  The page stays the device's until it answers
	 * (vr_queue_intr drops that) or is reset. */
	if (rd->in_flight && (x = rd->cur) != NULL) {
		rd->cur = NULL;
		udi_gio_xfer_nak(x, UDI_STAT_TERMINATED);
	}
	while (rd->q_n > 0) {
		x = rd->q[rd->q_head];
		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % VR_QLEN);
		rd->q_n--;
		udi_gio_xfer_nak(x, UDI_STAT_TERMINATED);
	}
	rd->child_bound = FALSE;
	if (rd->cur != NULL) {		/* being copied: nearly done */
		rd->unbind_wait = cb;
		return;
	}
	udi_gio_unbind_ack(cb);
}

static void
vr_gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	vr_chan_t *ch = UDI_GCB(cb)->context;
	vr_rdata_t *rd = ch->rdata;

	if (cb->op != UDI_GIO_OP_READ) {
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (rd->v.gone || !rd->child_bound) {
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_RESPONDING);
		return;
	}
	if (rd->q_n == VR_QLEN) {
		udi_gio_xfer_nak(cb, UDI_STAT_BUSY);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % VR_QLEN] = cb;
	rd->q_n++;
	next_xfer(rd);
}

/* ---- enumeration and management ---------------------------------------------- */

static void
vr_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	vr_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->v.running || rd->v.gone) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		udi_strcpy(a->attr_name, "gio_type");
		udi_strcpy((char *)a->attr_value, "entropy");
		a->attr_length = 8;
		a->attr_type = UDI_ATTR_STRING;
		a++;
		udi_strcpy(a->attr_name, "address_locator");
		udi_strcpy((char *)a->attr_value, "0");
		a->attr_length = 2;
		a->attr_type = UDI_ATTR_STRING;
		a++;
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, VR_OPS_GIO);
		return;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:
		if (rd->enum_new != NULL) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
			return;
		}
		rd->enum_new = cb;
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

static void
vr_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
vr_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	vr_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->devmgmt_wait != NULL ||
	    rd->v.unbind_mgmt != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	udi_debug_printf("viorng: unbind\n");
	if (rd->enum_new != NULL) {
		udi_enumerate_cb_t *e = rd->enum_new;

		rd->enum_new = NULL;
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	}
	if (rd->cur != NULL) {
		rd->devmgmt_wait = cb;
		return;
	}
	vio_teardown(&rd->v, cb);
}

static void
vr_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------- */

static udi_mgmt_ops_t vr_mgmt_ops = {
	vr_usage_ind,
	vr_enumerate_req,
	vr_devmgmt_req,
	vr_final_cleanup_req
};

static udi_gio_provider_ops_t vr_gio_ops = {
	vr_gio_channel_event_ind,
	vr_gio_bind_req,
	vr_gio_unbind_req,
	vr_gio_xfer_req,
	udi_gio_event_res_unused
};

static const udi_ubit8_t vr_flags[8] = { 0 };

static udi_primary_init_t vr_primary_init = {
	&vr_mgmt_ops,
	vr_flags,
	0,
	2,			/* enumeration attr list length */
	sizeof (vr_rdata_t),
	0,
	0
};

static udi_ops_init_t vr_ops_init_list[] = {
	{ VR_OPS_DEV, VR_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vio_bus_device_ops, vr_flags },
	{ VR_OPS_GIO, VR_META_GIO, UDI_GIO_PROVIDER_OPS_NUM,
	  sizeof (vr_chan_t), (udi_ops_vector_t *)&vr_gio_ops, vr_flags },
	{ VR_OPS_INTR, VR_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vio_intr_handler_ops, vr_flags },
	{ 0 }
};

static udi_cb_init_t vr_cb_init_list[] = {
	{ VR_CB_BUS_BIND, VR_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ VR_CB_INTR_ATTACH, VR_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0,
	  NULL },
	{ VR_CB_INTR_EVENT, VR_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ VR_CB_INTR_DETACH, VR_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,
	  NULL },
	{ 0 }
};

static udi_gcb_init_t vr_gcb_init_list[] = {
	{ VR_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&vr_primary_init,
	NULL,
	vr_ops_init_list,
	vr_cb_init_list,
	vr_gcb_init_list,
	NULL
};
