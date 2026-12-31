/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Minimal udi_x_clk and udi_x_reset consumer, serving qt_clk.h. */
#define UDI_X_CLK_VERSION 0x091
#define UDI_X_RESET_VERSION 0x091
#include <udi_env.h>
#include <udi_x_clk.h>
#include <udi_x_reset.h>
#include "region_callback.h"
#include "qt_clk.h"

/* udiprops: the metas and ops of the kinds, and the first of two cbs of each */
#define META(kind)	((kind) + 1)
#define OPS(kind)	((kind) + 1)
#define CB_ATTACH(kind)	(2 * (kind) + 1)
#define CB_REQ(kind)	(2 * (kind) + 2)

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_cb_t *attach;		/* the bind cb */
	udi_cb_t *req;
	udi_mgmt_cb_t *unbind;
	udi_ubit32_t slot;
	udi_ubit8_t attr[4];
	enum qt_res_kind kind;
	int attach_out, req_out;	/* the provider has it */
	int count;			/* the grant, as asked for */
	struct qt_res_spec spec[UDI_X_RES_MAX_SPEC];
	unsigned op, index, rate;
	struct qt_res_answer answer;
} res_region_t;

/* The host and all regions run on the same thread. */
static res_region_t *bound[2][QT_RES_SLOTS];

/* ---- qt_clk.h ----------------------------------------------------------- */

static res_region_t *
find(enum qt_res_kind kind, unsigned slot)
{
	return slot < QT_RES_SLOTS ? bound[kind][slot] : NULL;
}

int
qt_res_bound(enum qt_res_kind kind, unsigned slot)
{
	return find(kind, slot) != NULL;
}

static void
start_attach(udi_cb_t *gcb)
{
	res_region_t *r = gcb->context;
	udi_x_res_spec_t spec[UDI_X_RES_MAX_SPEC];
	int i;

	udi_memset(spec, 0, sizeof(spec));
	for (i = 0; i < r->count && i < UDI_X_RES_MAX_SPEC; i++) {
		spec[i].index = (udi_ubit8_t)r->spec[i].index;
		spec[i].ncells = (udi_ubit8_t)r->spec[i].cells;
		spec[i].cell[0] = r->spec[i].number;
	}
	if (r->kind == QT_CLK) {
		udi_x_clk_attach_cb_t *cb = UDI_MCB(gcb, udi_x_clk_attach_cb_t);

		cb->meta_version = UDI_X_CLK_VERSION;
		cb->count = (udi_ubit8_t)r->count;
		udi_memcpy(cb->spec, spec, sizeof(spec));
		udi_x_clk_attach_req(cb);
	} else {
		udi_x_reset_attach_cb_t *cb = UDI_MCB(gcb, udi_x_reset_attach_cb_t);

		cb->meta_version = UDI_X_RESET_VERSION;
		cb->count = (udi_ubit8_t)r->count;
		udi_memcpy(cb->spec, spec, sizeof(spec));
		udi_x_reset_attach_req(cb);
	}
}

static void
start_detach(udi_cb_t *gcb)
{
	res_region_t *r = gcb->context;

	if (r->kind == QT_CLK)
		udi_x_clk_detach_req(UDI_MCB(gcb, udi_x_clk_attach_cb_t));
	else
		udi_x_reset_detach_req(UDI_MCB(gcb, udi_x_reset_attach_cb_t));
}

static void
start_req(udi_cb_t *gcb)
{
	res_region_t *r = gcb->context;

	if (r->kind == QT_CLK) {
		udi_x_clk_req_cb_t *cb = UDI_MCB(gcb, udi_x_clk_req_cb_t);

		cb->op = (udi_ubit8_t)r->op;
		cb->index = (udi_ubit8_t)r->index;
		cb->flags = cb->state = 0;
		cb->rate = r->rate;
		udi_x_clk_req(cb);
	} else {
		udi_x_reset_req_cb_t *cb = UDI_MCB(gcb, udi_x_reset_req_cb_t);

		cb->op = (udi_ubit8_t)r->op;
		cb->index = (udi_ubit8_t)r->index;
		cb->state = 0;
		udi_x_reset_req(cb);
	}
}

int
qt_res_attach(enum qt_res_kind kind, unsigned slot, const struct qt_res_spec *spec, unsigned count)
{
	res_region_t *r = find(kind, slot);
	unsigned i;

	if (r == NULL || r->attach_out || r->req_out || count > 0xFF)
		return -1;
	/* A count beyond the array goes to the provider, to be refused. */
	r->count = (int)count;
	for (i = 0; i < count && i < UDI_X_RES_MAX_SPEC; i++)
		r->spec[i] = spec[i];
	r->attach_out = 1;
	region_callback(r->attach, start_attach);
	return 0;
}

int
qt_res_detach(enum qt_res_kind kind, unsigned slot)
{
	res_region_t *r = find(kind, slot);

	if (r == NULL || r->attach_out)
		return -1;
	r->attach_out = 1;
	region_callback(r->attach, start_detach);
	return 0;
}

int
qt_res_start(enum qt_res_kind kind, unsigned slot, unsigned op, unsigned index, unsigned rate)
{
	res_region_t *r = find(kind, slot);

	if (r == NULL || r->attach_out || r->req_out)
		return -1;
	r->op = op;
	r->index = index;
	r->rate = rate;
	r->req_out = 1;
	region_callback(r->req, start_req);
	return 0;
}

int
qt_res_done(enum qt_res_kind kind, unsigned slot, struct qt_res_answer *answer)
{
	res_region_t *r = find(kind, slot);

	if (r == NULL || r->attach_out || r->req_out)
		return 0;
	*answer = r->answer;
	return 1;
}

/* ---- the answers --------------------------------------------------------- */

static void
attached(udi_cb_t *gcb, udi_status_t status)
{
	res_region_t *r = gcb->context;

	r->attach_out = 0;
	r->answer.status = status;
	r->answer.state = r->answer.rate = 0;
}

static void
detached(udi_cb_t *gcb)
{
	res_region_t *r = gcb->context;

	r->attach_out = 0;
	if (r->unbind != NULL)
		udi_devmgmt_ack(r->unbind, 0, UDI_OK);
}

static void
clk_attach_ack(udi_x_clk_attach_cb_t *cb, udi_status_t status)
{
	attached(UDI_GCB(cb), status);
}

static void
clk_detach_ack(udi_x_clk_attach_cb_t *cb)
{
	detached(UDI_GCB(cb));
}

static void
clk_ack(udi_x_clk_req_cb_t *cb, udi_status_t status)
{
	res_region_t *r = UDI_GCB(cb)->context;

	r->answer.status = status;
	r->answer.state = cb->state;
	r->answer.rate = cb->rate;
	r->req_out = 0;
}

static void
reset_attach_ack(udi_x_reset_attach_cb_t *cb, udi_status_t status)
{
	attached(UDI_GCB(cb), status);
}

static void
reset_detach_ack(udi_x_reset_attach_cb_t *cb)
{
	detached(UDI_GCB(cb));
}

static void
reset_ack(udi_x_reset_req_cb_t *cb, udi_status_t status)
{
	res_region_t *r = UDI_GCB(cb)->context;

	r->answer.status = status;
	r->answer.state = cb->state;
	r->answer.rate = 0;
	r->req_out = 0;
}

/* ---- bind ---------------------------------------------------------------- */

static void
got_req(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	res_region_t *r = gcb->context;
	udi_status_t status = UDI_OK;

	new_cb->context = r;
	r->req = new_cb;
	if (r->slot >= QT_RES_SLOTS || bound[r->kind][r->slot] != NULL)
		status = UDI_STAT_CANNOT_BIND;
	else
		bound[r->kind][r->slot] = r;
	udi_channel_event_complete(r->channel, status);
}

static void
got_slot(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	res_region_t *r = gcb->context;

	r->slot = type == UDI_ATTR_UBIT32 && length == 4 ? UDI_ATTR32_GET(r->attr) : QT_RES_SLOTS;
	udi_cb_alloc(got_req, r->attach, CB_REQ(r->kind), r->attach->channel);
}

static void
channel_event(udi_channel_event_cb_t *cb, enum qt_res_kind kind)
{
	res_region_t *r = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	r->channel = cb;
	r->kind = kind;
	r->attach = cb->params.parent_bound.bind_cb;
	udi_instance_attr_get(got_slot, UDI_GCB(cb), "x_res_slot", 0, r->attr, sizeof(r->attr));
}

static void clk_event(udi_channel_event_cb_t *cb) { channel_event(cb, QT_CLK); }
static void reset_event(udi_channel_event_cb_t *cb) { channel_event(cb, QT_RESET); }

/* ---- management ----------------------------------------------------------- */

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
	res_region_t *r = UDI_GCB(cb)->context;

	(void)parent;
	if (op == UDI_DMGMT_UNBIND && r->slot < QT_RES_SLOTS && bound[r->kind][r->slot] == r) {
		/* The provider answers what is still out, then this. */
		bound[r->kind][r->slot] = NULL;
		r->unbind = cb;
		if (!r->attach_out) {
			r->attach_out = 1;
			start_detach(r->attach);
		}
		return;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
cleanup(udi_mgmt_cb_t *cb)
{
	res_region_t *r = UDI_GCB(cb)->context;

	/* A cb that the provider kept shows up as a leak. */
	if (r->req != NULL && !r->req_out)
		udi_cb_free(r->req);
	if (r->attach != NULL)
		udi_cb_free(r->attach);
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t mgmt = { usage, enumerate, management, cleanup };
static udi_x_clk_consumer_ops_t clk_ops = {
	clk_event, clk_attach_ack, clk_detach_ack, clk_ack
};
static udi_x_reset_consumer_ops_t reset_ops = {
	reset_event, reset_attach_ack, reset_detach_ack, reset_ack
};
static udi_ubit8_t flags[4];
static udi_primary_init_t primary = {
	&mgmt, flags, 0, 0, sizeof(res_region_t), 0, 0
};
static udi_ops_init_t ops[] = {
	{OPS(QT_CLK), META(QT_CLK), UDI_X_CLK_CONSUMER_OPS_NUM, 0, (udi_ops_vector_t *)&clk_ops, flags},
	{OPS(QT_RESET), META(QT_RESET), UDI_X_RESET_CONSUMER_OPS_NUM, 0, (udi_ops_vector_t *)&reset_ops, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{CB_ATTACH(QT_CLK), META(QT_CLK), UDI_X_CLK_ATTACH_CB_NUM, 0, 0, NULL},
	{CB_REQ(QT_CLK), META(QT_CLK), UDI_X_CLK_REQ_CB_NUM, 0, 0, NULL},
	{CB_ATTACH(QT_RESET), META(QT_RESET), UDI_X_RESET_ATTACH_CB_NUM, 0, 0, NULL},
	{CB_REQ(QT_RESET), META(QT_RESET), UDI_X_RESET_REQ_CB_NUM, 0, 0, NULL},
	{0}
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
