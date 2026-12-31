/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The udi_x_display client of qt_display.h. */
#include <udi_env.h>
#include <udi_MA_util.h>
#include "mk.h"
#include "mk_udi.h"
#include "region_callback.h"
#include "qt_display.h"

/* udi_MA_util.c has it, no header does */
void _udi_sync_devmgmt_req(_udi_dev_node_t *node, _OSDEP_EVENT_T *event, udi_status_t *status,
			   udi_ubit8_t *flags, udi_ubit8_t mgmt_op, udi_ubit8_t parent_ID);

#define META		1
#define OPS		1
#define CB_STARTER	9		/* after the numbers of the request cbs */
#define HELD		8		/* more than any driver's n_ind */

enum state { FREE, STARTING, SENT, DONE };

struct slot {
	enum state state;
	unsigned kind, status;
	union qt_display_request *r;
	const void *data;
	size_t size;
	udi_cb_t *starter;		/* carries the request into the region */
};

/* The host and all regions run on the same thread. These outlive the region:
 * a test collects the answers after an unbind. */
static struct unit {
	int used;
	udi_x_display_bind_cb_t *bound;
	_udi_dev_node_t *driver;
	struct slot slot[QT_DISPLAY_REQUESTS];
	struct qt_display_events events;
	int hold;
	unsigned n_held;
	size_t edid_size;
	unsigned char edid[QT_DISPLAY_EDID];
	udi_x_display_event_cb_t *held[HELD];
} units[QT_DISPLAYS];

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_x_display_bind_cb_t *bind;
	udi_buf_path_t path;
	udi_mgmt_cb_t *unbind;
	struct unit *u;
	unsigned starters;
} region_t;

static size_t visible_size(unsigned kind)
{
	static const size_t size[] = {
		[UDI_X_DISPLAY_CONN_CB_NUM] = sizeof(udi_x_display_conn_cb_t),
		[UDI_X_DISPLAY_MODES_CB_NUM] = sizeof(udi_x_display_modes_cb_t),
		[UDI_X_DISPLAY_MODESET_CB_NUM] = sizeof(udi_x_display_modeset_cb_t),
		[UDI_X_DISPLAY_FLIP_CB_NUM] = sizeof(udi_x_display_flip_cb_t),
		[UDI_X_DISPLAY_FLUSH_CB_NUM] = sizeof(udi_x_display_flush_cb_t),
		[UDI_X_DISPLAY_CTRL_CB_NUM] = sizeof(udi_x_display_ctrl_cb_t),
	};

	return size[kind] - sizeof(udi_cb_t);
}

static struct slot *slot_of(udi_cb_t *gcb)
{
	return gcb->initiator_context;
}

/* ---- requests ---------------------------------------------------------- */

/* The driver gets the unbind behind every request that was started before. */
static void try_unbind(region_t *r)
{
	unsigned k;

	for (k = 0; k < QT_DISPLAY_REQUESTS; k++)
		if (r->u->slot[k].state == STARTING)
			return;
	udi_x_display_unbind_req(r->bind);
}

static void send(udi_cb_t *gcb, udi_buf_t *buf)
{
	region_t *r = gcb->context;
	struct slot *s = slot_of(gcb);

	s->state = SENT;
	switch (s->kind) {
	case UDI_X_DISPLAY_CONN_CB_NUM:
		udi_x_display_connector_req(UDI_MCB(gcb, udi_x_display_conn_cb_t));
		break;
	case UDI_X_DISPLAY_MODES_CB_NUM:
		udi_x_display_modes_req(UDI_MCB(gcb, udi_x_display_modes_cb_t));
		break;
	case UDI_X_DISPLAY_MODESET_CB_NUM:
		udi_x_display_modeset_req(UDI_MCB(gcb, udi_x_display_modeset_cb_t));
		break;
	case UDI_X_DISPLAY_FLIP_CB_NUM:
		udi_x_display_flip_req(UDI_MCB(gcb, udi_x_display_flip_cb_t));
		break;
	case UDI_X_DISPLAY_FLUSH_CB_NUM:
		UDI_MCB(gcb, udi_x_display_flush_cb_t)->data_buf = buf;
		udi_x_display_flush_req(UDI_MCB(gcb, udi_x_display_flush_cb_t));
		break;
	default:
		udi_x_display_ctrl_req(UDI_MCB(gcb, udi_x_display_ctrl_cb_t));
		break;
	}
	if (r->unbind != NULL)
		try_unbind(r);
}

static void got_request(udi_cb_t *gcb, udi_cb_t *cb)
{
	struct slot *s = slot_of(gcb);

	cb->context = gcb->context;
	cb->initiator_context = s;
	udi_memcpy(cb + 1, &s->r->gcb + 1, visible_size(s->kind));
	if (s->kind == UDI_X_DISPLAY_FLUSH_CB_NUM && s->data != NULL)
		UDI_BUF_ALLOC(send, cb, (void *)s->data, s->size, ((region_t *)gcb->context)->path);
	else
		send(cb, NULL);
}

static void start(udi_cb_t *gcb)
{
	udi_cb_alloc(got_request, gcb, (udi_index_t)slot_of(gcb)->kind, gcb->channel);
}

static void answered(udi_cb_t *gcb, udi_status_t status)
{
	struct slot *s = slot_of(gcb);

	udi_memcpy(&s->r->gcb + 1, gcb + 1, visible_size(s->kind));
	udi_cb_free(gcb);
	s->status = status;
	s->state = DONE;
}

const udi_x_display_bind_cb_t *qt_display_bound(unsigned unit) { return units[unit].bound; }
struct qt_display_events *qt_display_events(unsigned unit) { return &units[unit].events; }

const unsigned char *qt_display_edid(unsigned unit, size_t *size)
{
	*size = units[unit].edid_size;
	return units[unit].edid;
}

void qt_display_hold(unsigned unit, int hold)
{
	struct unit *u = &units[unit];

	u->hold = hold;
	while (!hold && u->n_held > 0)
		udi_x_display_event_res(u->held[--u->n_held]);
}

int qt_display_pause(unsigned unit, int on)
{
	static _udi_region_t *paused;
	_udi_channel_t *channel;

	if (on) {
		if (units[unit].bound == NULL || paused != NULL)
			return 0;
		channel = UDI_GCB(units[unit].bound)->channel;
		paused = channel->other_end->chan_region;
		if (_udi_set_region_active(paused))
			return 1;
		paused = NULL;
		return 0;
	}
	if (paused != NULL) {
		paused->reg_active = FALSE;
		REGION_LOCK(paused);
		osdep_region_schedule(paused);		/* unlocks */
		paused = NULL;
	}
	return 1;
}

int qt_display_send(unsigned unit, unsigned k, unsigned kind, union qt_display_request *r,
		    const void *data, size_t size)
{
	struct slot *s = &units[unit].slot[k];

	if (units[unit].bound == NULL || s->state != FREE)
		return 0;
	s->state = STARTING;
	s->kind = kind;
	s->r = r;
	s->data = data;
	s->size = size;
	region_callback(s->starter, start);
	return 1;
}

int qt_display_done(unsigned unit, unsigned k, unsigned *status)
{
	struct slot *s = &units[unit].slot[k];

	if (s->state != DONE)
		return 0;
	*status = s->status;
	s->state = FREE;
	return 1;
}

unsigned qt_display_call(unsigned unit, unsigned kind, union qt_display_request *r,
			 const void *data, size_t size)
{
	mk_u64 end = mk_ticks + 20000;
	unsigned status;

	if (!qt_display_send(unit, 0, kind, r, data, size))
		return QT_DISPLAY_LOST;
	while (!qt_display_done(unit, 0, &status)) {
		if (mk_ticks > end)
			return QT_DISPLAY_LOST;
		if (!mk_udi_poll())
			mk_idle();
	}
	return status;
}

unsigned qt_display_power(unsigned unit, int resume)
{
	struct unit *u = &units[unit];
	_OSDEP_EVENT_T event;
	udi_status_t status;
	udi_ubit8_t flags;

	if (u->bound == NULL)
		return QT_DISPLAY_LOST;
	_OSDEP_EVENT_INIT(&event);
	_udi_sync_devmgmt_req(u->driver, &event, &status, &flags,
			      resume ? UDI_DMGMT_RESUME : UDI_DMGMT_SUSPEND, 0);
	return status;
}

/* ---- udi_x_display client ops -------------------------------------------- */

static void connector_ack(udi_x_display_conn_cb_t *cb, udi_status_t st)
{
	struct unit *u = ((region_t *)UDI_GCB(cb)->context)->u;

	u->edid_size = 0;
	if (cb->edid_buf != NULL) {
		u->edid_size = cb->edid_buf->buf_size;
		udi_buf_read(cb->edid_buf, 0, u->edid_size < QT_DISPLAY_EDID ? u->edid_size : QT_DISPLAY_EDID, u->edid);
		udi_buf_free(cb->edid_buf);
		cb->edid_buf = NULL;
	}
	answered(UDI_GCB(cb), st);
}

static void modes_ack(udi_x_display_modes_cb_t *cb, udi_status_t st)
{
	answered(UDI_GCB(cb), st);
}

static void modeset_ack(udi_x_display_modeset_cb_t *cb, udi_status_t st)
{
	answered(UDI_GCB(cb), st);
}

static void flip_ack(udi_x_display_flip_cb_t *cb, udi_status_t st)
{
	answered(UDI_GCB(cb), st);
}

static void flush_ack(udi_x_display_flush_cb_t *cb, udi_status_t st)
{
	if (cb->data_buf != NULL)
		mk_printf("FAIL: rawdisplay: flush_ack with a buffer\n");
	answered(UDI_GCB(cb), st);
}

static void ctrl_ack(udi_x_display_ctrl_cb_t *cb, udi_status_t st)
{
	answered(UDI_GCB(cb), st);
}

static void event_ind(udi_x_display_event_cb_t *cb)
{
	struct unit *u = ((region_t *)UDI_GCB(cb)->context)->u;
	struct qt_display_events *e = &u->events;

	if (cb->kind != UDI_X_DISPLAY_EV_VBLANK || cb->connector != 0) {
		e->other++;
		e->other_kind = cb->kind;
		e->other_flags = cb->flags;
	} else {
		if (e->vblanks++ && cb->frame_lo != e->frame + 1)
			e->gaps++;
		e->frame = cb->frame_lo;
		e->stamp = cb->stamp;
		e->flags = cb->flags;
	}
	if (u->hold && u->n_held < HELD)
		u->held[u->n_held++] = cb;
	else
		udi_x_display_event_res(cb);
}

/* channel_event, bind_ack, got_path, got_starter for each request */
static void channel_event(udi_channel_event_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	r->channel = cb;
	r->path = UDI_NULL_BUF_PATH;
	r->bind = UDI_MCB(cb->params.parent_bound.bind_cb, udi_x_display_bind_cb_t);
	udi_memset(&r->bind->gcb + 1, 0, sizeof *r->bind - sizeof(udi_cb_t));
	r->bind->meta_version = UDI_X_DISPLAY_VERSION;
	udi_x_display_bind_req(r->bind);
}

static void got_starter(udi_cb_t *gcb, udi_cb_t *cb)
{
	region_t *r = gcb->context;
	struct slot *s = &r->u->slot[r->starters++];

	cb->context = r;
	cb->initiator_context = s;
	s->state = FREE;
	s->starter = cb;
	if (r->starters < QT_DISPLAY_REQUESTS) {
		udi_cb_alloc(got_starter, gcb, CB_STARTER, gcb->channel);
		return;
	}
	r->u->driver = ((_udi_channel_t *)gcb->channel)->chan_region->reg_node->parent_node;
	r->u->bound = r->bind;
	udi_channel_event_complete(r->channel, UDI_OK);
}

static void got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	((region_t *)gcb->context)->path = path;
	udi_cb_alloc(got_starter, gcb, CB_STARTER, gcb->channel);
}

static void bind_ack(udi_x_display_bind_cb_t *cb, udi_status_t st)
{
	region_t *r = UDI_GCB(cb)->context;
	unsigned i;

	for (i = 0; i < QT_DISPLAYS && units[i].used; i++)
		;
	if (st == UDI_OK && i == QT_DISPLAYS)
		st = UDI_STAT_CANNOT_BIND;
	if (st != UDI_OK) {
		udi_channel_event_complete(r->channel, st);
		return;
	}
	r->u = &units[i];
	udi_memset(&r->u->events, 0, sizeof r->u->events);
	r->u->used = 1;
	r->u->hold = 0;
	udi_buf_path_alloc(got_path, UDI_GCB(cb));
}

static void unbind_ack(udi_x_display_bind_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;
	unsigned k;

	for (k = 0; k < QT_DISPLAY_REQUESTS; k++)
		if (r->u->slot[k].state == SENT)
			mk_printf("FAIL: rawdisplay: the driver kept request %u at unbind\n", k);
	udi_devmgmt_ack(r->unbind, 0, UDI_OK);
}

/* ---- management ------------------------------------------------------------ */

static void usage(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void enumerate(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_enumerate_ack(cb, UDI_ENUMERATE_LEAF, 0);
}

static void management(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent)
{
	region_t *r = UDI_GCB(cb)->context;

	(void)parent;
	if (op != UDI_DMGMT_UNBIND || r->u == NULL || r->u->bound == NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	r->u->bound = NULL;
	r->unbind = cb;
	try_unbind(r);
}

static void cleanup(udi_mgmt_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	while (r->starters > 0)
		udi_cb_free(r->u->slot[--r->starters].starter);
	if (r->u != NULL)
		r->u->used = 0;
	if (r->path != UDI_NULL_BUF_PATH)
		udi_buf_path_free(r->path);
	if (r->bind != NULL)
		udi_cb_free(UDI_GCB(r->bind));
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t mgmt_ops = { usage, enumerate, management, cleanup };
static udi_x_display_client_ops_t client_ops = {
	channel_event, bind_ack, unbind_ack, connector_ack, modes_ack, modeset_ack,
	flip_ack, flush_ack, ctrl_ack, event_ind
};
static udi_ubit8_t flags[10];
static udi_primary_init_t primary = { &mgmt_ops, flags, 0, 0, sizeof(region_t), 0, 0 };
static udi_ops_init_t ops[] = {
	{ OPS, META, UDI_X_DISPLAY_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&client_ops, flags },
	{ 0, 0, 0, 0, NULL, NULL }
};
#define CB(num)	{ num, META, num, 0, 0, NULL }
static udi_cb_init_t cbs[] = {
	CB(UDI_X_DISPLAY_BIND_CB_NUM), CB(UDI_X_DISPLAY_CONN_CB_NUM), CB(UDI_X_DISPLAY_MODES_CB_NUM),
	CB(UDI_X_DISPLAY_MODESET_CB_NUM), CB(UDI_X_DISPLAY_FLIP_CB_NUM),
	CB(UDI_X_DISPLAY_FLUSH_CB_NUM), CB(UDI_X_DISPLAY_CTRL_CB_NUM), { 0, 0, 0, 0, 0, NULL }
};
static udi_gcb_init_t gcbs[] = { { CB_STARTER, 0 }, { 0, 0 } };
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, gcbs, NULL };
