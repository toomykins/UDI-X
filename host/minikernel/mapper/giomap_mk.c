/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The shared udi_gio client behind mk_gio.h. The kernel and every region run
 * on one thread, so the tests read the unit table directly. */
#define UDI_GIO_VERSION 0x101
#include <udi_env.h>
#include "mk.h"
#include "mk_udi.h"
#include "region_callback.h"
#include "mk_gio.h"

#define GIO_META	1
#define GIO_OPS		1
#define GIO_CB_BIND	1
#define GIO_CB_XFER	2

/* Where a request is. DONE keeps the answer until the test takes it. */
enum { FREE, SENT, DONE };

typedef struct {
	udi_gio_xfer_cb_t *cb;		/* NULL while the driver has it */
	int state;
	unsigned op;
	unsigned long offset, len, actual;
	udi_ubit8_t *data;
	unsigned status;
	int late;			/* mk_gio() gave up: data may be gone */
} slot_t;

/* The answers have to outlive the region. */
typedef struct {
	int claimed;			/* by a region, until its cleanup */
	int bound;
	unsigned long size;
	unsigned events, event_code;
	slot_t slot[MK_GIO_SLOTS];
} unit_t;
static unit_t units[MK_GIO_UNITS];

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_gio_bind_cb_t *bind;
	udi_buf_path_t path;
	udi_mgmt_cb_t *unbind;
	unit_t *unit;			/* NULL: refused, or unbound */
	int ncbs;
} region_t;

/* ---- mk_gio.h ----------------------------------------------------------------- */

int
mk_gio_units(void)
{
	int i, n = 0;

	for (i = 0; i < MK_GIO_UNITS; i++)
		n += units[i].bound;
	return n;
}

static unit_t *
unit_of(int unit)
{
	return unit >= 0 && unit < MK_GIO_UNITS ? &units[unit] : NULL;
}

unsigned long
mk_gio_size(int unit)
{
	unit_t *u = unit_of(unit);

	return u != NULL ? u->size : 0;
}

unsigned
mk_gio_events(int unit, unsigned *code)
{
	unit_t *u = unit_of(unit);

	if (u != NULL && code != NULL)
		*code = u->event_code;
	return u != NULL ? u->events : 0;
}

static void
issue(udi_cb_t *gcb, udi_buf_t *buf)
{
	slot_t *s = gcb->initiator_context;
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);
	udi_gio_rw_params_t *params = cb->tr_params;

	cb->data_buf = buf;
	cb->op = (udi_gio_op_t)s->op;
	params->offset_lo = (udi_ubit32_t)s->offset;
	params->offset_hi = (udi_ubit32_t)(s->offset >> 32);
	s->cb = NULL;
	udi_gio_xfer_req(cb);
}

static void
start(udi_cb_t *gcb)
{
	region_t *r = gcb->context;
	slot_t *s = gcb->initiator_context;

	if (s->len == 0 || s->late)
		issue(gcb, NULL);
	else
		UDI_BUF_ALLOC(issue, gcb, s->data, s->len, r->path);
}

int
mk_gio_start(int unit, int slot, unsigned op, unsigned long offset, void *buf,
	     unsigned long len)
{
	unit_t *u = unit_of(unit);
	slot_t *s;

	if (u == NULL || !u->bound || slot < 0 || slot >= MK_GIO_SLOTS)
		return -1;
	s = &u->slot[slot];
	if (s->state != FREE)
		return -1;
	s->state = SENT;
	s->op = op;
	s->offset = offset;
	s->data = buf;
	s->len = len;
	s->late = 0;
	region_callback(UDI_GCB(s->cb), start);
	return 0;
}

int
mk_gio_done(int unit, int slot, unsigned *status, unsigned long *actual)
{
	unit_t *u = unit_of(unit);
	slot_t *s;

	if (u == NULL || slot < 0 || slot >= MK_GIO_SLOTS || u->slot[slot].state != DONE)
		return 0;
	s = &u->slot[slot];
	s->state = FREE;
	if (status != NULL)
		*status = s->status;
	if (actual != NULL)
		*actual = s->actual;
	return 1;
}

unsigned
mk_gio(int unit, unsigned op, unsigned long offset, void *buf, unsigned long len,
       unsigned long ms)
{
	mk_u64 end = mk_ticks + ms;
	unsigned long actual;
	unsigned status;

	if (mk_gio_start(unit, 0, op, offset, buf, len) != 0)
		return MK_GIO_FAILED;
	while (!mk_gio_done(unit, 0, &status, &actual)) {
		if (mk_ticks >= end) {
			units[unit].slot[0].late = 1;
			return MK_GIO_TIMEOUT;
		}
		if (!mk_udi_poll())
			mk_idle();
	}
	return status == UDI_OK && actual != len ? MK_GIO_SHORT : status;
}

/* ---- udi_gio client ops ---------------------------------------------------------- */

static void
complete(udi_gio_xfer_cb_t *cb, udi_status_t status)
{
	slot_t *s = UDI_GCB(cb)->initiator_context;
	udi_buf_t *buf = cb->data_buf;

	s->status = status;
	s->actual = buf != NULL ? buf->buf_size : 0;
	if (buf != NULL) {
		if (status == UDI_OK && (s->op & UDI_GIO_DIR_READ) && !s->late)
			udi_buf_read(buf, 0, s->actual < s->len ? s->actual : s->len,
				     s->data);
		udi_buf_free(buf);
		cb->data_buf = NULL;
	}
	s->cb = cb;
	s->state = s->late ? FREE : DONE;
}

static void xfer_ack(udi_gio_xfer_cb_t *cb) { complete(cb, UDI_OK); }
static void xfer_nak(udi_gio_xfer_cb_t *cb, udi_status_t status) { complete(cb, status); }

static void
event_ind(udi_gio_event_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	if (r->unit != NULL) {
		r->unit->events++;
		r->unit->event_code = cb->event_code;
	}
	udi_gio_event_res(cb);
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
	r->path = UDI_NULL_BUF_PATH;
	r->bind = UDI_MCB(cb->params.parent_bound.bind_cb, udi_gio_bind_cb_t);
	udi_gio_bind_req(r->bind);
}

static void
got_xfer(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	region_t *r = gcb->context;
	slot_t *s = &r->unit->slot[r->ncbs++];

	new_cb->context = r;
	new_cb->initiator_context = s;
	s->cb = UDI_MCB(new_cb, udi_gio_xfer_cb_t);
	s->cb->data_buf = NULL;
	s->state = FREE;
	if (r->ncbs < MK_GIO_SLOTS) {
		udi_cb_alloc(got_xfer, gcb, GIO_CB_XFER, gcb->channel);
		return;
	}
	r->unit->bound = 1;
	udi_channel_event_complete(r->channel, UDI_OK);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	region_t *r = gcb->context;

	r->path = path;
	udi_cb_alloc(got_xfer, gcb, GIO_CB_XFER, gcb->channel);
}

static void
bind_ack(udi_gio_bind_cb_t *cb, udi_ubit32_t size_lo, udi_ubit32_t size_hi,
	 udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;
	int i;

	for (i = 0; i < MK_GIO_UNITS && units[i].claimed; i++)
		;
	if (status == UDI_OK && i == MK_GIO_UNITS)
		status = UDI_STAT_RESOURCE_UNAVAIL;
	if (status != UDI_OK) {
		udi_channel_event_complete(r->channel, status);
		return;
	}
	r->unit = &units[i];
	udi_memset(r->unit, 0, sizeof *r->unit);
	r->unit->claimed = 1;
	r->unit->size = (unsigned long)size_hi << 32 | size_lo;
	udi_buf_path_alloc(got_path, UDI_GCB(cb));
}

static void
unbind_ack(udi_gio_bind_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	udi_devmgmt_ack(r->unbind, 0, UDI_OK);
}

/* ---- management ------------------------------------------------------------------- */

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
		udi_gio_unbind_req(r->bind);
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

	for (i = 0; i < r->ncbs; i++)
		if (r->unit->slot[i].cb != NULL) {
			udi_cb_free(UDI_GCB(r->unit->slot[i].cb));
			r->unit->slot[i].cb = NULL;
		} else
			kept++;
	if (r->unit != NULL)
		r->unit->claimed = 0;
	if (kept != 0)
		mk_printf("FAIL: giomap: the driver kept %d requests at unbind\n", kept);
	if (r->path != UDI_NULL_BUF_PATH)
		udi_buf_path_free(r->path);
	if (r->bind != NULL)
		udi_cb_free(UDI_GCB(r->bind));
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t mgmt = { usage, enumerate, management, cleanup };
static udi_gio_client_ops_t client = {
	channel_event, bind_ack, unbind_ack, xfer_ack, xfer_nak, event_ind
};
static udi_ubit8_t flags[6];
static udi_layout_t rw_layout[] = { UDI_DL_UBIT32_T, UDI_DL_UBIT32_T, UDI_DL_END };
static udi_primary_init_t primary = {
	&mgmt, flags, 0, 0, sizeof(region_t), 0, 0
};
static udi_ops_init_t ops[] = {
	{GIO_OPS, GIO_META, UDI_GIO_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&client, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{GIO_CB_BIND, GIO_META, UDI_GIO_BIND_CB_NUM, 0, 0, NULL},
	{GIO_CB_XFER, GIO_META, UDI_GIO_XFER_CB_NUM, 0, sizeof(udi_gio_rw_params_t), rw_layout},
	{0}
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
