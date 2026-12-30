/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Raw udi_scsi client, serving xscsi.h. The kernel and all regions run on one
 * thread. */
#define UDI_SCSI_VERSION 0x101
#include <udi_env.h>
#include <udi_scsi.h>
#include "../../mapper/region_callback.h"
#include "xscsi.h"

#define XS_META		1
#define XS_OPS		1
#define XS_CB_BIND	1
#define XS_CB_IO	2
#define XS_CB_CTL	3

typedef struct xs_region xs_region_t;

typedef struct {
	udi_scsi_io_cb_t *cb;		/* NULL while the driver has it */
	int busy, done, dir;
	void *buf;
	unsigned long len;
	struct xs_result result;
} xs_req_t;

struct xs_region {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_scsi_bind_cb_t *bind;
	udi_scsi_ctl_cb_t *ctl;
	udi_buf_path_t path;
	udi_boolean_t have_path;
	udi_mgmt_cb_t *unbind;
	int unit, ncb, ctl_status;
	xs_req_t *req;			/* [XS_TAGS] */
	char name[48];
};

static xs_region_t *units[XS_UNITS];
static unsigned answers;

/* ---- xscsi.h ------------------------------------------------------------ */

int
xs_units(void)
{
	int i, n = 0;

	for (i = 0; i < XS_UNITS; i++)
		n += units[i] != NULL;
	return n;
}

int
xs_find(const char *name)
{
	int i;

	for (i = 0; i < XS_UNITS; i++)
		if (units[i] != NULL && udi_strcmp(units[i]->name, name) == 0)
			return i;
	return -1;
}

static void
issue(udi_cb_t *gcb, udi_buf_t *buf)
{
	xs_req_t *q = gcb->initiator_context;
	udi_scsi_io_cb_t *cb = q->cb;

	cb->data_buf = buf;
	q->cb = NULL;
	udi_scsi_io_req(cb);
}

static void
start(udi_cb_t *gcb)
{
	xs_region_t *r = gcb->context;
	xs_req_t *q = gcb->initiator_context;

	if (q->len == 0)
		issue(gcb, NULL);
	else				/* for data-in: the caller's filler */
		UDI_BUF_ALLOC(issue, gcb, q->buf, q->len, r->path);
}

int
xs_start(int unit, int tag, const unsigned char *cdb, unsigned cdb_len, int dir,
	 void *buf, unsigned long len, unsigned timeout)
{
	xs_region_t *r = unit >= 0 && unit < XS_UNITS ? units[unit] : NULL;
	xs_req_t *q;

	if (r == NULL || tag < 0 || tag >= XS_TAGS || r->req[tag].busy ||
	    cdb_len > 16)
		return -1;
	q = &r->req[tag];
	q->busy = 1;
	q->done = 0;
	q->dir = dir;
	q->buf = buf;
	q->len = len;
	udi_memcpy(q->cb->cdb_ptr, cdb, cdb_len);
	q->cb->cdb_len = (udi_ubit8_t)cdb_len;
	q->cb->flags = (udi_ubit16_t)(dir == 1 ? UDI_SCSI_DATA_IN :
				      dir == 2 ? UDI_SCSI_DATA_OUT : 0);
	q->cb->attribute = UDI_SCSI_SIMPLE_TASK;
	q->cb->timeout = timeout;
	region_callback(UDI_GCB(q->cb), start);
	return 0;
}

int
xs_done(int unit, int tag, struct xs_result *r)
{
	xs_req_t *q;

	/* A unit that is gone has answered everything: see unbind_ack(). */
	if (unit < 0 || unit >= XS_UNITS || units[unit] == NULL)
		return 0;
	q = &units[unit]->req[tag];
	if (!q->busy || !q->done)
		return 0;
	*r = q->result;
	q->busy = 0;
	return 1;
}

int
xs_pending(int unit)
{
	int i, n = 0;

	if (unit < 0 || unit >= XS_UNITS || units[unit] == NULL)
		return 0;
	for (i = 0; i < XS_TAGS; i++)
		n += units[unit]->req[i].busy && units[unit]->req[i].cb == NULL;
	return n;
}

static void
send_ctl(udi_cb_t *gcb)
{
	xs_region_t *r = gcb->context;
	udi_scsi_ctl_cb_t *cb = r->ctl;

	r->ctl = NULL;
	udi_scsi_ctl_req(cb);
}

int
xs_ctl(int unit, int func)
{
	xs_region_t *r = unit >= 0 && unit < XS_UNITS ? units[unit] : NULL;

	if (r == NULL || r->ctl == NULL || r->ctl_status == -1)
		return -1;
	r->ctl_status = -1;
	r->ctl->ctrl_func = (udi_ubit8_t)func;
	r->ctl->queue_depth = 0;
	region_callback(UDI_GCB(r->ctl), send_ctl);
	return 0;
}

int
xs_ctl_done(int unit)
{
	return units[unit] == NULL ? -1 : units[unit]->ctl_status;
}

/* ---- answers -------------------------------------------------------------- */

static xs_req_t *
answer(udi_scsi_io_cb_t *cb)
{
	xs_req_t *q = UDI_GCB(cb)->initiator_context;
	udi_buf_t *buf = cb->data_buf;

	udi_memset(&q->result, 0, sizeof q->result);
	if (buf != NULL) {
		q->result.actual = buf->buf_size;
		if (q->dir == 1)
			udi_buf_read(buf, 0, buf->buf_size < q->len ?
				     buf->buf_size : q->len, q->buf);
		udi_buf_free(buf);
		cb->data_buf = NULL;
	}
	q->result.order = ++answers;
	q->cb = cb;
	q->done = 1;
	return q;
}

static void
io_ack(udi_scsi_io_cb_t *cb)
{
	(void)answer(cb);
}

static void
io_nak(udi_scsi_io_cb_t *cb, udi_status_t status, udi_ubit8_t scsi_status,
       udi_ubit8_t sense_status, udi_buf_t *sense)
{
	xs_req_t *q = answer(cb);
	udi_size_t n;

	(void)sense_status;
	q->result.status = status;
	q->result.scsi_status = scsi_status;
	if (sense != NULL) {
		n = sense->buf_size;
		q->result.sense_len = (unsigned)n;
		udi_buf_read(sense, 0, n < XS_SENSE ? n : XS_SENSE,
			     q->result.sense);
		udi_buf_free(sense);
	}
}

static void
ctl_ack(udi_scsi_ctl_cb_t *cb, udi_status_t status)
{
	xs_region_t *r = UDI_GCB(cb)->context;

	r->ctl = cb;
	r->ctl_status = (int)status;
}

/* ---- bind ------------------------------------------------------------------ */

static void
channel_event(udi_channel_event_cb_t *cb)
{
	xs_region_t *r = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	r->channel = cb;
	r->unit = -1;
	r->bind = UDI_MCB(cb->params.parent_bound.bind_cb, udi_scsi_bind_cb_t);
	r->bind->events = 0;
	udi_scsi_bind_req(r->bind, 0, XS_TAGS, XS_SENSE, 0);
}

static void
got_name(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	xs_region_t *r = gcb->context;
	int i;

	if (type != UDI_ATTR_STRING || len > sizeof r->name)
		r->name[0] = 0;
	for (i = 0; i < XS_UNITS && units[i] != NULL; i++)
		;
	if (i < XS_UNITS) {
		r->unit = i;
		units[i] = r;
		udi_debug_printf("xscsi: unit %d: %s\n", i, r->name);
	}
	udi_channel_event_complete(r->channel, i < XS_UNITS ? UDI_OK :
				   UDI_STAT_CANNOT_BIND);
}

static void
got_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	xs_region_t *r = gcb->context;

	new_cb->context = r;
	if (r->ncb < XS_TAGS) {
		new_cb->initiator_context = &r->req[r->ncb];
		r->req[r->ncb++].cb = UDI_MCB(new_cb, udi_scsi_io_cb_t);
	} else {
		r->ctl = UDI_MCB(new_cb, udi_scsi_ctl_cb_t);
		udi_instance_attr_get(got_name, gcb, "identifier", 0, r->name,
				      sizeof r->name);
		return;
	}
	udi_cb_alloc(got_cb, gcb, r->ncb < XS_TAGS ? XS_CB_IO : XS_CB_CTL,
		     gcb->channel);
}

static void
got_req(udi_cb_t *gcb, void *mem)
{
	((xs_region_t *)gcb->context)->req = mem;
	udi_cb_alloc(got_cb, gcb, XS_CB_IO, gcb->channel);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	xs_region_t *r = gcb->context;

	r->path = path;
	r->have_path = TRUE;
	udi_mem_alloc(got_req, gcb, XS_TAGS * sizeof (xs_req_t), 0);
}

static void
bind_ack(udi_scsi_bind_cb_t *cb, udi_ubit32_t increase, udi_status_t status)
{
	xs_region_t *r = UDI_GCB(cb)->context;

	(void)increase;
	if (status != UDI_OK) {
		udi_channel_event_complete(r->channel, status);
		return;
	}
	udi_buf_path_alloc(got_path, UDI_GCB(cb));
}

static void
unbind_ack(udi_scsi_bind_cb_t *cb)
{
	xs_region_t *r = UDI_GCB(cb)->context;
	int i, terminated = 0, other = 0, lost = 0;

	for (i = 0; i < XS_TAGS; i++) {
		if (r->req[i].cb == NULL)
			lost++;
		else if (r->req[i].busy &&
			 r->req[i].result.status == UDI_STAT_TERMINATED)
			terminated++;
		else if (r->req[i].busy)
			other++;
	}
	udi_debug_printf("xscsi: %s unbound: %d terminated, %d answered, "
			 "%d lost\n", r->name, terminated, other, lost);
	udi_devmgmt_ack(r->unbind, 0, UDI_OK);
}

/* ---- management ------------------------------------------------------------- */

static void
usage(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
enumerate(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_enumerate_ack(cb, UDI_ENUMERATE_LEAF, 0);
}

static void
management(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent)
{
	xs_region_t *r = UDI_GCB(cb)->context;

	(void)parent;
	if (op == UDI_DMGMT_UNBIND && r->unit >= 0) {
		units[r->unit] = NULL;
		r->unit = -1;
		r->unbind = cb;
		udi_scsi_unbind_req(r->bind);	/* requests or not */
		return;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
cleanup(udi_mgmt_cb_t *cb)
{
	xs_region_t *r = UDI_GCB(cb)->context;
	int i;

	for (i = 0; r->req != NULL && i < XS_TAGS; i++)
		if (r->req[i].cb != NULL)
			udi_cb_free(UDI_GCB(r->req[i].cb));
	if (r->req != NULL)
		udi_mem_free(r->req);
	if (r->ctl != NULL)
		udi_cb_free(UDI_GCB(r->ctl));
	if (r->have_path)
		udi_buf_path_free(r->path);
	if (r->bind != NULL)
		udi_cb_free(UDI_GCB(r->bind));
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t mgmt = { usage, enumerate, management, cleanup };
static udi_scsi_pd_ops_t client = {
	channel_event, bind_ack, unbind_ack, io_ack, io_nak, ctl_ack,
	udi_scsi_event_ind_unused
};
static udi_ubit8_t flags[8];
static udi_primary_init_t primary = {
	&mgmt, flags, 0, 0, sizeof (xs_region_t), 0, 0
};
static udi_ops_init_t ops[] = {
	{ XS_OPS, XS_META, UDI_SCSI_PD_OPS_NUM, 0, (udi_ops_vector_t *)&client,
	  flags },
	{ 0, 0, 0, 0, NULL, NULL }
};
static udi_cb_init_t cbs[] = {
	{ XS_CB_BIND, XS_META, UDI_SCSI_BIND_CB_NUM, 0, 0, NULL },
	{ XS_CB_IO, XS_META, UDI_SCSI_IO_CB_NUM, 0, 16, NULL },
	{ XS_CB_CTL, XS_META, UDI_SCSI_CTL_CB_NUM, 0, 0, NULL },
	{ 0, 0, 0, 0, 0, NULL }
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
