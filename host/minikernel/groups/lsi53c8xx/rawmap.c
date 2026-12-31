/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* See rawmap.h. The kernel and all regions run on one thread, so the test and
 * this region share the table directly. */
#define UDI_SCSI_VERSION 0x101
#include <udi_env.h>
#include <udi_scsi.h>
#include "mk.h"
#include "mk_udi.h"
#include "region_callback.h"
#include "rawmap.h"

#define META	1
#define OPS	1
#define CB_BIND	1
#define CB_IO	2
#define CB_CTL	3
#define SENSE	14		/* less than the usual 18; ASC and ASCQ are the last */

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_scsi_bind_cb_t *bind;
	udi_buf_path_t path;
	udi_mgmt_cb_t *unbind;
	int ncbs;
} region_t;

raw_cmd_t raw_cmd[RAW_SLOTS];
static udi_scsi_io_cb_t *io[RAW_SLOTS];		/* NULL while the driver has it */
static udi_scsi_ctl_cb_t *ctl;
static int bound, ctl_status;
static unsigned order;

int raw_bound(void) { return bound; }
int raw_ctl_done(void) { return ctl_status; }

static void
issue(udi_cb_t *gcb, udi_buf_t *buf)
{
	raw_cmd_t *c = gcb->initiator_context;
	udi_scsi_io_cb_t *cb = UDI_MCB(gcb, udi_scsi_io_cb_t);

	cb->data_buf = buf;
	cb->timeout = c->timeout;
	cb->flags = c->len == 0 ? 0 : c->out ? UDI_SCSI_DATA_OUT : UDI_SCSI_DATA_IN;
	cb->attribute = UDI_SCSI_SIMPLE_TASK;
	cb->cdb_len = (udi_ubit8_t)c->cdb_len;
	udi_memcpy(cb->cdb_ptr, c->cdb, sizeof c->cdb);
	io[c - raw_cmd] = NULL;
	udi_scsi_io_req(cb);
}

static void
start(udi_cb_t *gcb)
{
	raw_cmd_t *c = gcb->initiator_context;

	if (c->len == 0)
		issue(gcb, NULL);
	else
		UDI_BUF_ALLOC(issue, gcb, c->data, c->len,
			      ((region_t *)gcb->context)->path);
}

int
raw_send(int i)
{
	raw_cmd_t *c = &raw_cmd[i];

	if (!bound || c->busy || io[i] == NULL)
		return -1;
	c->busy = 1;
	c->done = 0;
	c->status = c->scsi_status = c->sense_status = c->sense = c->actual = 0;
	region_callback(UDI_GCB(io[i]), start);
	return 0;
}

static void
send_ctl(udi_cb_t *gcb)
{
	udi_scsi_ctl_cb_t *cb = ctl;

	(void)gcb;
	ctl = NULL;
	udi_scsi_ctl_req(cb);
}

int
raw_ctl(unsigned func)
{
	if (!bound || ctl == NULL)
		return -1;
	ctl_status = -1;
	ctl->ctrl_func = (udi_ubit8_t)func;
	ctl->queue_depth = 0;
	region_callback(UDI_GCB(ctl), send_ctl);
	return 0;
}

/* ---- udi_scsi PD ops --------------------------------------------------- */

static void
answer(udi_scsi_io_cb_t *cb, udi_status_t st)
{
	raw_cmd_t *c = UDI_GCB(cb)->initiator_context;
	udi_size_t n = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;

	if (st == UDI_OK) {
		c->actual = (unsigned)n;
		if (!c->out && n != 0)
			udi_buf_read(cb->data_buf, 0, n < c->len ? n : c->len, c->data);
	}
	if (cb->data_buf != NULL)
		udi_buf_free(cb->data_buf);
	cb->data_buf = NULL;
	c->status = st;
	io[c - raw_cmd] = cb;
	c->order = ++order;
	c->busy = 0;
	c->done = 1;
}

static void io_ack(udi_scsi_io_cb_t *cb) { answer(cb, UDI_OK); }

static void
io_nak(udi_scsi_io_cb_t *cb, udi_status_t st, udi_ubit8_t scsi_status,
       udi_ubit8_t sense_status, udi_buf_t *sense)
{
	raw_cmd_t *c = UDI_GCB(cb)->initiator_context;
	udi_ubit8_t s[14];

	c->scsi_status = scsi_status;
	c->sense_status = sense_status;
	if (sense != NULL) {
		if (sense->buf_size > SENSE)
			mk_printf("FAIL: lsiraw: %u bytes of sense data, more than allowed\n",
				  (unsigned)sense->buf_size);
		if (sense->buf_size >= sizeof s) {
			udi_buf_read(sense, 0, sizeof s, s);
			c->sense = (unsigned)(s[2] & 15) << 16 | (unsigned)s[12] << 8 | s[13];
		}
		udi_buf_free(sense);
	}
	answer(cb, st);
}

static void
ctl_ack(udi_scsi_ctl_cb_t *cb, udi_status_t st)
{
	ctl = cb;
	ctl_status = (int)st;
}

static void event_ind(udi_scsi_event_cb_t *cb) { udi_scsi_event_res(cb); }

static void
channel_event(udi_channel_event_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	r->channel = cb;
	r->path = UDI_NULL_BUF_PATH;
	r->bind = UDI_MCB(cb->params.parent_bound.bind_cb, udi_scsi_bind_cb_t);
	udi_scsi_bind_req(r->bind, 0, RAW_SLOTS, SENSE, 0);
}

static void
got_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	region_t *r = gcb->context;
	int i = r->ncbs++;

	new_cb->context = r;
	if (i < RAW_SLOTS) {
		new_cb->initiator_context = &raw_cmd[i];
		io[i] = UDI_MCB(new_cb, udi_scsi_io_cb_t);
		io[i]->data_buf = NULL;
		udi_cb_alloc(got_cb, gcb, i + 1 < RAW_SLOTS ? CB_IO : CB_CTL, gcb->channel);
		return;
	}
	ctl = UDI_MCB(new_cb, udi_scsi_ctl_cb_t);
	bound = 1;
	udi_channel_event_complete(r->channel, UDI_OK);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	region_t *r = gcb->context;

	r->path = path;
	udi_cb_alloc(got_cb, gcb, CB_IO, gcb->channel);
}

static void
bind_ack(udi_scsi_bind_cb_t *cb, udi_ubit32_t more, udi_status_t st)
{
	region_t *r = UDI_GCB(cb)->context;

	(void)more;
	if (st != UDI_OK) {
		udi_channel_event_complete(r->channel, st);
		return;
	}
	udi_buf_path_alloc(got_path, UDI_GCB(cb));
}

static void
unbind_ack(udi_scsi_bind_cb_t *cb)
{
	udi_devmgmt_ack(((region_t *)UDI_GCB(cb)->context)->unbind, 0, UDI_OK);
}

/* ---- management -------------------------------------------------------- */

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
	region_t *r = UDI_GCB(cb)->context;

	(void)parent;
	if (op == UDI_DMGMT_UNBIND && bound) {
		bound = 0;
		r->unbind = cb;
		udi_scsi_unbind_req(r->bind);
		return;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

/* The driver must have returned every request before unbind_ack. */
static void
cleanup(udi_mgmt_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;
	int i, kept = 0;

	for (i = 0; i < RAW_SLOTS && i < r->ncbs; i++) {
		if (io[i] == NULL)
			kept++;
		else
			udi_cb_free(UDI_GCB(io[i]));
		io[i] = NULL;
	}
	if (kept != 0)
		mk_printf("FAIL: lsiraw: the driver kept %d requests at unbind\n", kept);
	if (ctl != NULL)
		udi_cb_free(UDI_GCB(ctl));
	ctl = NULL;
	if (r->path != UDI_NULL_BUF_PATH)
		udi_buf_path_free(r->path);
	if (r->bind != NULL)
		udi_cb_free(UDI_GCB(r->bind));
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t mgmt = { usage, enumerate, management, cleanup };
static udi_scsi_pd_ops_t pd = {
	channel_event, bind_ack, unbind_ack, io_ack, io_nak, ctl_ack, event_ind
};
static udi_ubit8_t flags[8];
static udi_primary_init_t primary = { &mgmt, flags, 0, 0, sizeof(region_t), 0, 0 };
static udi_ops_init_t ops[] = {
	{OPS, META, UDI_SCSI_PD_OPS_NUM, 0, (udi_ops_vector_t *)&pd, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{CB_BIND, META, UDI_SCSI_BIND_CB_NUM, 0, 0, NULL},
	{CB_IO, META, UDI_SCSI_IO_CB_NUM, 0, 16, NULL},
	{CB_CTL, META, UDI_SCSI_CTL_CB_NUM, 0, 0, NULL},
	{0}
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
