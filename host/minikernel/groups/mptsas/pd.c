/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The udi_scsi client behind pd.h. The kernel and every region run on one
 * thread, so the test reads the unit table directly. */
#define UDI_SCSI_VERSION 0x101
#include <udi_env.h>
#include <udi_scsi.h>
#include "mk.h"
#include "mk_udi.h"
#include "region_callback.h"
#include "pd.h"

#define SCSI_META	1
#define PD_OPS		1
#define CB_BIND		1
#define CB_IO		2
#define CB_CTL		3

#define SENSE_MAX	32

enum { FREE, SENT, DONE };

typedef struct {
	udi_scsi_io_cb_t *cb;
	int state;
	int with_us;			/* the cb, not with the driver */
	udi_ubit8_t cdb[16], cdb_len;
	int dir;
	udi_ubit8_t *data;
	unsigned len, ms;
	pd_result_t r;
} slot_t;

typedef struct {
	int claimed, bound;
	udi_ubit32_t target, lun;
	slot_t slot[PD_SLOTS];
	int ctl_state;
	unsigned ctl_func, ctl_depth, ctl_status;
	udi_scsi_ctl_cb_t *ctl;
	udi_scsi_bind_cb_t *bind;
	int abort_slot;
} unit_t;
static unit_t units[PD_UNITS];
static unsigned completions;

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_scsi_bind_cb_t *bind;
	udi_buf_path_t path;
	udi_mgmt_cb_t *unbind;
	unit_t *unit;
	int ncbs, got_target;
	udi_ubit8_t attr[8];
} region_t;

/* ---- pd.h -------------------------------------------------------------- */

int
pd_units(void)
{
	int i, n = 0;

	for (i = 0; i < PD_UNITS; i++)
		n += units[i].bound;
	return n;
}

int
pd_unit(unsigned target, unsigned lun)
{
	int i;

	for (i = 0; i < PD_UNITS; i++)
		if (units[i].bound && units[i].target == target && units[i].lun == lun)
			return i;
	return -1;
}

static void
issue(udi_cb_t *gcb, udi_buf_t *buf)
{
	slot_t *s = gcb->initiator_context;
	udi_scsi_io_cb_t *cb = UDI_MCB(gcb, udi_scsi_io_cb_t);

	cb->data_buf = buf;
	cb->timeout = s->ms;
	cb->flags = s->dir == PD_IN ? UDI_SCSI_DATA_IN :
		s->dir == PD_OUT ? UDI_SCSI_DATA_OUT : 0;
	cb->attribute = UDI_SCSI_SIMPLE_TASK;
	cb->cdb_len = s->cdb_len;
	udi_memcpy(cb->cdb_ptr, s->cdb, 16);
	s->with_us = 0;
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
pd_start(int unit, int slot, const mk_u8 *cdb, unsigned cdb_len, int dir, void *buf,
	 unsigned len, unsigned ms)
{
	slot_t *s;

	if (unit < 0 || unit >= PD_UNITS || slot < 0 || slot >= PD_SLOTS ||
	    !units[unit].bound)
		return -1;
	s = &units[unit].slot[slot];
	if (s->state != FREE)
		return -1;
	s->state = SENT;
	udi_memset(s->cdb, 0, sizeof s->cdb);
	udi_memcpy(s->cdb, cdb, cdb_len < 16 ? cdb_len : 16);
	s->cdb_len = (udi_ubit8_t)cdb_len;
	s->dir = dir;
	s->data = buf;
	s->len = len;
	s->ms = ms;
	region_callback(UDI_GCB(s->cb), start);
	return 0;
}

int
pd_done(int unit, int slot, pd_result_t *r)
{
	slot_t *s = &units[unit].slot[slot];

	if (s->state != DONE)
		return 0;
	s->state = FREE;
	if (r != NULL)
		*r = s->r;
	return 1;
}

static void
do_abort(udi_cb_t *gcb)
{
	unit_t *u = ((region_t *)gcb->context)->unit;
	slot_t *s = &u->slot[u->abort_slot];

	if (!s->with_us)
		udi_channel_op_abort(UDI_GCB(u->bind)->channel, UDI_GCB(s->cb));
}

int
pd_abort(int unit, int slot)
{
	units[unit].abort_slot = slot;
	region_callback(UDI_GCB(units[unit].bind), do_abort);
	return 0;
}

static void
do_ctl(udi_cb_t *gcb)
{
	unit_t *u = ((region_t *)gcb->context)->unit;
	udi_scsi_ctl_cb_t *cb = u->ctl;

	cb->ctrl_func = (udi_ubit8_t)u->ctl_func;
	cb->queue_depth = (udi_ubit16_t)u->ctl_depth;
	udi_scsi_ctl_req(cb);
}

int
pd_ctl(int unit, unsigned func, unsigned depth)
{
	unit_t *u = &units[unit];

	if (!u->bound || u->ctl_state != FREE)
		return -1;
	u->ctl_state = SENT;
	u->ctl_func = func;
	u->ctl_depth = depth;
	region_callback(UDI_GCB(u->ctl), do_ctl);
	return 0;
}

int
pd_ctl_done(int unit, unsigned *status)
{
	if (units[unit].ctl_state != DONE)
		return 0;
	units[unit].ctl_state = FREE;
	*status = units[unit].ctl_status;
	return 1;
}

/* ---- udi_scsi client ops ----------------------------------------------- */

static void
complete(udi_scsi_io_cb_t *cb, udi_status_t status, udi_ubit8_t scsi, udi_buf_t *sense)
{
	slot_t *s = UDI_GCB(cb)->initiator_context;
	udi_buf_t *buf = cb->data_buf;
	udi_ubit8_t b[SENSE_MAX];
	udi_size_t n;

	if (s->state != SENT || s->with_us)
		mk_printf("FAIL: mptsas_pd: a command was answered twice\n");
	udi_memset(&s->r, 0, sizeof s->r);
	s->r.status = status;
	s->r.scsi = scsi;
	s->r.order = ++completions;
	if (buf != NULL) {
		n = s->r.actual = buf->buf_size;
		if (status == UDI_OK && s->dir == PD_IN)
			udi_buf_read(buf, 0, n < s->len ? n : s->len, s->data);
		udi_buf_free(buf);
		cb->data_buf = NULL;
	}
	if (sense != NULL) {
		n = s->r.sense_len = sense->buf_size;
		udi_memset(b, 0, sizeof b);
		udi_buf_read(sense, 0, n < sizeof b ? n : sizeof b, b);
		if ((b[0] & 0x7E) == 0x70)
			s->r.sense = (udi_ubit32_t)(b[2] & 0xF) << 16 |
				     (udi_ubit32_t)b[12] << 8 | b[13];
		udi_buf_free(sense);
	}
	s->with_us = 1;
	s->state = DONE;
}

static void io_ack(udi_scsi_io_cb_t *cb) { complete(cb, UDI_OK, 0, NULL); }

static void
io_nak(udi_scsi_io_cb_t *cb, udi_status_t status, udi_ubit8_t scsi,
       udi_ubit8_t sense_status, udi_buf_t *sense)
{
	(void)sense_status;
	complete(cb, status, scsi, sense);
}

static void
ctl_ack(udi_scsi_ctl_cb_t *cb, udi_status_t status)
{
	unit_t *u = ((region_t *)UDI_GCB(cb)->context)->unit;

	u->ctl_status = status;
	u->ctl_state = DONE;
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
	udi_scsi_bind_req(r->bind, 0, 0, SENSE_MAX, 0);
}

static void
got_ctl(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	region_t *r = gcb->context;

	new_cb->context = r;
	r->unit->ctl = UDI_MCB(new_cb, udi_scsi_ctl_cb_t);
	r->unit->bound = 1;
	udi_channel_event_complete(r->channel, UDI_OK);
}

static void
got_io(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	region_t *r = gcb->context;
	slot_t *s = &r->unit->slot[r->ncbs++];

	new_cb->context = r;
	new_cb->initiator_context = s;
	s->cb = UDI_MCB(new_cb, udi_scsi_io_cb_t);
	s->cb->data_buf = NULL;
	s->with_us = 1;
	if (r->ncbs < PD_SLOTS)
		udi_cb_alloc(got_io, gcb, CB_IO, gcb->channel);
	else
		udi_cb_alloc(got_ctl, gcb, CB_CTL, gcb->channel);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	((region_t *)gcb->context)->path = path;
	udi_cb_alloc(got_io, gcb, CB_IO, gcb->channel);
}

static void
got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	region_t *r = gcb->context;

	(void)type;
	(void)len;
	if (!r->got_target) {
		r->got_target = 1;
		r->unit->target = UDI_ATTR32_GET(r->attr);
		udi_instance_attr_get(got_attr, gcb, "scsi_lun", 0, r->attr, 8);
		return;
	}
	r->unit->lun = r->attr[1];
	udi_buf_path_alloc(got_path, gcb);
}

static void
bind_ack(udi_scsi_bind_cb_t *cb, udi_ubit32_t increase, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;
	int i;

	(void)increase;
	for (i = 0; i < PD_UNITS && units[i].claimed; i++)
		;
	if (status == UDI_OK && i == PD_UNITS)
		status = UDI_STAT_RESOURCE_UNAVAIL;
	if (status != UDI_OK) {
		udi_channel_event_complete(r->channel, status);
		return;
	}
	r->unit = &units[i];
	udi_memset(r->unit, 0, sizeof *r->unit);
	r->unit->claimed = 1;
	r->unit->bind = cb;
	udi_instance_attr_get(got_attr, UDI_GCB(cb), "scsi_target", 0, r->attr, 4);
}

static void
unbind_ack(udi_scsi_bind_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;
	int i, kept = 0;

	for (i = 0; i < r->ncbs; i++)
		kept += !r->unit->slot[i].with_us;
	if (kept != 0)
		mk_printf("FAIL: mptsas_pd: the driver kept %d commands at unbind\n", kept);
	udi_devmgmt_ack(r->unbind, 0, UDI_OK);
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
	if (op == UDI_DMGMT_UNBIND && r->unit != NULL && r->unit->bound) {
		r->unit->bound = 0;
		r->unbind = cb;
		udi_scsi_unbind_req(r->bind);
		return;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
cleanup(udi_mgmt_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;
	int i;

	for (i = 0; i < r->ncbs; i++)
		if (r->unit->slot[i].with_us)
			udi_cb_free(UDI_GCB(r->unit->slot[i].cb));
	if (r->unit != NULL) {
		if (r->unit->ctl != NULL)
			udi_cb_free(UDI_GCB(r->unit->ctl));
		r->unit->claimed = 0;
	}
	if (r->path != UDI_NULL_BUF_PATH)
		udi_buf_path_free(r->path);
	if (r->bind != NULL)
		udi_cb_free(UDI_GCB(r->bind));
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t mgmt = { usage, enumerate, management, cleanup };
static udi_scsi_pd_ops_t client = {
	channel_event, bind_ack, unbind_ack, io_ack, io_nak, ctl_ack, event_ind
};
static udi_ubit8_t flags[8];
static udi_primary_init_t primary = {
	&mgmt, flags, 0, 0, sizeof(region_t), 0, 0
};
static udi_ops_init_t ops[] = {
	{PD_OPS, SCSI_META, UDI_SCSI_PD_OPS_NUM, 0, (udi_ops_vector_t *)&client, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{CB_BIND, SCSI_META, UDI_SCSI_BIND_CB_NUM, 0, 0, NULL},
	{CB_IO, SCSI_META, UDI_SCSI_IO_CB_NUM, 0, 16, NULL},
	{CB_CTL, SCSI_META, UDI_SCSI_CTL_CB_NUM, 0, 0, NULL},
	{0}
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
