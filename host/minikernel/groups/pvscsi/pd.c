/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The client behind pd.h. The kernel and every region run on one thread, so
 * the test and the region share the slots directly. */
#define UDI_SCSI_VERSION 0x101
#include <udi_env.h>
#include <udi_scsi.h>
#include "mk.h"
#include "region_callback.h"
#include "pd.h"

#define META_SCSI	1
#define OPS_SCSI	1
#define CB_BIND		1
#define CB_IO		2
#define CB_CTL		3

enum { FREE, SENT, DONE };

typedef struct {
	udi_scsi_io_cb_t *cb;
	int		state;
	int		sent;		/* the driver has the cb */
	udi_ubit8_t	cdb[16];
	udi_ubit8_t	cdb_len;
	udi_ubit16_t	dir;
	udi_ubit32_t	ms;
	udi_ubit8_t	*data;
	unsigned long	len;
	pd_result_t	result;
} slot_t;

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_scsi_bind_cb_t *bind;
	udi_channel_t	hd;		/* our end of the channel */
	udi_buf_path_t	path;
	udi_mgmt_cb_t	*unbind;
	int		ncbs;
} region_t;

/* These outlive the region. */
static slot_t slots[PD_SLOTS];
static udi_scsi_ctl_cb_t *ctl_cb, *call_cb;
static int bound, ctl_state;
static unsigned ctl_func, ctl_status;
static int abort_mask;

/* ---- pd.h --------------------------------------------------------------------- */

int pd_bound(void) { return bound; }

static void
issue(udi_cb_t *gcb, udi_buf_t *buf)
{
	slot_t *s = gcb->initiator_context;
	udi_scsi_io_cb_t *cb = UDI_MCB(gcb, udi_scsi_io_cb_t);

	cb->data_buf = buf;
	cb->timeout = s->ms;
	cb->flags = s->dir;
	cb->attribute = UDI_SCSI_SIMPLE_TASK;
	cb->cdb_len = s->cdb_len;
	udi_memcpy(cb->cdb_ptr, s->cdb, sizeof s->cdb);
	s->cb = cb;
	s->sent = 1;
	udi_scsi_io_req(cb);
}

static void
start(udi_cb_t *gcb)
{
	region_t *r = gcb->context;
	slot_t *s = gcb->initiator_context;

	if (s->len == 0)
		issue(gcb, NULL);
	else
		UDI_BUF_ALLOC(issue, gcb, s->data, s->len, r->path);
}

int
pd_start(int slot, const mk_u8 *cdb, unsigned cdb_len, unsigned dir, void *buf,
	 unsigned long len, unsigned ms)
{
	slot_t *s = &slots[slot];

	if (!bound || s->state != FREE || cdb_len > sizeof s->cdb)
		return -1;
	udi_memset(s->cdb, 0, sizeof s->cdb);
	udi_memcpy(s->cdb, cdb, cdb_len);
	s->cdb_len = (udi_ubit8_t)cdb_len;
	s->dir = (udi_ubit16_t)dir;
	s->data = buf;
	s->len = len;
	s->ms = ms;
	s->state = SENT;
	region_callback(UDI_GCB(s->cb), start);
	return 0;
}

int
pd_done(int slot, pd_result_t *result)
{
	slot_t *s = &slots[slot];

	if (s->state != DONE)
		return 0;
	s->state = FREE;
	*result = s->result;
	return 1;
}

static void
do_aborts(udi_cb_t *gcb)
{
	region_t *r = gcb->context;
	int i, mask = abort_mask;

	abort_mask = 0;
	for (i = 0; i < PD_SLOTS; i++)
		if ((mask & 1 << i) && slots[i].sent)
			udi_channel_op_abort(r->hd, UDI_GCB(slots[i].cb));
}

void
pd_abort(int slot)
{
	int queued = abort_mask != 0;

	if (!bound)
		return;
	abort_mask |= 1 << slot;
	if (!queued)
		region_callback(UDI_GCB(call_cb), do_aborts);
}

static void
do_ctl(udi_cb_t *gcb)
{
	udi_scsi_ctl_cb_t *cb = UDI_MCB(gcb, udi_scsi_ctl_cb_t);

	cb->ctrl_func = (udi_ubit8_t)ctl_func;
	cb->queue_depth = 1;
	udi_scsi_ctl_req(cb);
}

int
pd_ctl(unsigned func)
{
	if (!bound || ctl_state != FREE)
		return -1;
	ctl_state = SENT;
	ctl_func = func;
	region_callback(UDI_GCB(ctl_cb), do_ctl);
	return 0;
}

int
pd_ctl_done(unsigned *status)
{
	if (ctl_state != DONE)
		return 0;
	ctl_state = FREE;
	*status = ctl_status;
	return 1;
}

/* ---- udi_scsi peripheral driver ops ------------------------------------------------ */

static slot_t *
answered(udi_scsi_io_cb_t *cb, udi_status_t status)
{
	slot_t *s = UDI_GCB(cb)->initiator_context;
	udi_buf_t *buf = cb->data_buf;

	udi_memset(&s->result, 0, sizeof s->result);
	s->result.status = status;
	if (buf != NULL) {
		if (status == UDI_OK && (s->dir & UDI_SCSI_DATA_IN)) {
			s->result.actual = buf->buf_size;
			udi_buf_read(buf, 0, buf->buf_size < s->len ? buf->buf_size :
				     s->len, s->data);
		}
		udi_buf_free(buf);
		cb->data_buf = NULL;
	}
	s->cb = cb;
	s->sent = 0;
	s->state = DONE;
	return s;
}

static void io_ack(udi_scsi_io_cb_t *cb) { (void)answered(cb, UDI_OK); }

static void
io_nak(udi_scsi_io_cb_t *cb, udi_status_t status, udi_ubit8_t scsi_status,
       udi_ubit8_t sense_status, udi_buf_t *sense)
{
	slot_t *s = answered(cb, status);
	udi_ubit8_t b[18];

	s->result.scsi_status = scsi_status;
	if (sense == NULL)
		return;
	s->result.sense_len = (unsigned)sense->buf_size;
	if (sense_status == UDI_OK && sense->buf_size >= sizeof b) {
		udi_buf_read(sense, 0, sizeof b, b);
		if ((b[0] & 0x7E) == 0x70)
			s->result.sense = (unsigned)(b[2] & 15) << 16 |
					  (unsigned)b[12] << 8 | b[13];
	}
	udi_buf_free(sense);
}

static void
ctl_ack(udi_scsi_ctl_cb_t *cb, udi_status_t status)
{
	ctl_cb = cb;
	ctl_status = status;
	ctl_state = DONE;
}

static void event_ind(udi_scsi_event_cb_t *cb) { udi_scsi_event_res(cb); }

static void
got_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	region_t *r = gcb->context;
	int n = r->ncbs++;

	new_cb->context = r;
	if (n < PD_SLOTS) {
		udi_memset(&slots[n], 0, sizeof slots[n]);
		slots[n].cb = UDI_MCB(new_cb, udi_scsi_io_cb_t);
		slots[n].cb->data_buf = NULL;
		new_cb->initiator_context = &slots[n];
	} else if (n == PD_SLOTS)
		ctl_cb = UDI_MCB(new_cb, udi_scsi_ctl_cb_t);
	else {
		call_cb = UDI_MCB(new_cb, udi_scsi_ctl_cb_t);
		udi_scsi_bind_req(r->bind, 0, PD_SLOTS, PD_MAX_SENSE, 0);
		return;
	}
	udi_cb_alloc(got_cb, gcb, r->ncbs < PD_SLOTS ? CB_IO : CB_CTL, r->hd);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	region_t *r = gcb->context;

	r->path = path;
	udi_cb_alloc(got_cb, gcb, CB_IO, r->hd);
}

static void
channel_event(udi_channel_event_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	r->channel = cb;
	r->bind = UDI_MCB(cb->params.parent_bound.bind_cb, udi_scsi_bind_cb_t);
	r->hd = UDI_GCB(r->bind)->channel;
	udi_buf_path_alloc(got_path, UDI_GCB(cb));
}

static void
bind_ack(udi_scsi_bind_cb_t *cb, udi_ubit32_t more_time, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;

	(void)more_time;
	r->bind = cb;
	bound = status == UDI_OK;
	udi_channel_event_complete(r->channel, status);
}

static void
unbind_ack(udi_scsi_bind_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	r->bind = cb;
	udi_devmgmt_ack(r->unbind, 0, UDI_OK);
}

/* ---- management ----------------------------------------------------------------------- */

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
	int i, kept = ctl_state == SENT;

	for (i = 0; i < PD_SLOTS; i++)
		if (slots[i].sent)
			kept++;
		else
			udi_cb_free(UDI_GCB(slots[i].cb));
	if (ctl_state != SENT)
		udi_cb_free(UDI_GCB(ctl_cb));
	udi_cb_free(UDI_GCB(call_cb));
	udi_cb_free(UDI_GCB(r->bind));
	udi_buf_path_free(r->path);
	if (kept != 0)
		mk_printf("FAIL: pvscsi_pd: the driver kept %d requests at unbind\n",
			  kept);
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t mgmt = { usage, enumerate, management, cleanup };
static udi_scsi_pd_ops_t pd_ops = {
	channel_event, bind_ack, unbind_ack, io_ack, io_nak, ctl_ack, event_ind
};
static udi_ubit8_t flags[8];
static udi_primary_init_t primary = {
	&mgmt, flags, 0, 0, sizeof (region_t), 0, 0
};
static udi_ops_init_t ops[] = {
	{ OPS_SCSI, META_SCSI, UDI_SCSI_PD_OPS_NUM, 0,
	  (udi_ops_vector_t *)&pd_ops, flags },
	{ 0 }
};
static udi_cb_init_t cbs[] = {
	{ CB_BIND, META_SCSI, UDI_SCSI_BIND_CB_NUM, 0, 0, NULL },
	{ CB_IO, META_SCSI, UDI_SCSI_IO_CB_NUM, 0, 16, NULL },
	{ CB_CTL, META_SCSI, UDI_SCSI_CTL_CB_NUM, 0, 0, NULL },
	{ 0 }
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
