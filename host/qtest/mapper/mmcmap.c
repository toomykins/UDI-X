/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Minimal udi_x_mmc client, serving qt_mmc.h. An unbind is passed on at once,
 * also while commands are under way: the controller must end them. */
#define UDI_X_MMC_VERSION 0x091
#include <udi_env.h>
#include <udi_x_mmc.h>
#include <string.h>
#include "qtest.h"
#include "region_callback.h"
#include "qt_mmc.h"

#define MMC_META	1
#define MMC_OPS		1
#define MMC_CB_INFO	1
#define MMC_CB_CMD	2
#define MMC_CB_IOS	3
#define PATIENCE	60000	/* virtual ms */

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_x_mmc_info_cb_t *info;
	udi_x_mmc_cmd_cb_t *cmd[QT_MMC_MAX];
	struct qt_mmc_command *owner[QT_MMC_MAX];
	int ncmd;
	udi_x_mmc_ios_cb_t *ios;
	udi_buf_path_t path;
	udi_mgmt_cb_t *unbind;
} mmc_region_t;

/* The host and all regions run on the same thread. */
static mmc_region_t *bound;
static struct qt_mmc_info info;
static struct {
	unsigned power, vdd, width, status;
	uint32_t clock;
	int busy;
} bus;

/* ---- qt_mmc.h --------------------------------------------------------- */

const struct qt_mmc_info *
qt_mmc_info(void)
{
	return bound != NULL ? &info : NULL;
}

static int
slot_of(mmc_region_t *r, udi_x_mmc_cmd_cb_t *cb)
{
	int i;

	for (i = 0; r->cmd[i] != cb; i++)
		;
	return i;
}

static void
send(udi_cb_t *gcb, udi_buf_t *buf)
{
	mmc_region_t *r = gcb->context;
	udi_x_mmc_cmd_cb_t *cb = UDI_MCB(gcb, udi_x_mmc_cmd_cb_t);
	struct qt_mmc_command *c = r->owner[slot_of(r, cb)];

	cb->data = (udi_ubit8_t)c->data;
	cb->data_flags = (udi_ubit8_t)c->data_flags;
	cb->opcode = (udi_ubit8_t)c->opcode;
	cb->resp_type = (udi_ubit8_t)c->resp_type;
	cb->arg = c->arg;
	cb->blksz = (udi_ubit16_t)c->blksz;
	cb->reserved = 0;
	cb->blocks = c->blocks;
	cb->sbc_arg = c->sbc_arg;
	cb->timeout_ms = c->timeout_ms;
	cb->slot_gen = c->slot_gen;
	/* The answer must not be what happened to be here. */
	memset(cb->resp, 0xee, sizeof cb->resp);
	cb->done = cb->stop_resp = cb->detail = 0xeeeeeeee;
	cb->data_buf = buf;
	udi_x_mmc_cmd_req(cb);
}

static void
start(udi_cb_t *gcb)
{
	mmc_region_t *r = gcb->context;
	struct qt_mmc_command *c = r->owner[slot_of(r, UDI_MCB(gcb, udi_x_mmc_cmd_cb_t))];

	if (c->data == UDI_X_MMC_DATA_WRITE && c->buf != NULL)
		udi_buf_write(send, gcb, c->buf, c->size, NULL, 0, 0, r->path);
	else
		send(gcb, NULL);
}

void
qt_mmc_start(struct qt_mmc_command *c)
{
	int i;

	if (bound == NULL)
		qt_fatal("no SD slot is bound");
	for (i = 0; i < QT_MMC_MAX && bound->owner[i] != NULL; i++)
		;
	if (i == QT_MMC_MAX)
		qt_fatal("more than %d commands at a time", QT_MMC_MAX);
	c->done = 0;
	c->got = 0;
	bound->owner[i] = c;
	region_callback(UDI_GCB(bound->cmd[i]), start);
}

unsigned
qt_mmc_run(struct qt_mmc_command *c)
{
	qt_mmc_start(c);
	if (!QT_WAIT(c->done, PATIENCE))
		qt_fatal("CMD%u is never answered", c->opcode);
	return c->status;
}

static void
start_ios(udi_cb_t *gcb)
{
	udi_x_mmc_ios_cb_t *cb = UDI_MCB(gcb, udi_x_mmc_ios_cb_t);

	cb->power = (udi_ubit8_t)bus.power;
	cb->vdd = (udi_ubit8_t)bus.vdd;
	cb->bus_width = (udi_ubit8_t)bus.width;
	cb->timing = UDI_X_MMC_TIMING_LEGACY;
	cb->signal = UDI_X_MMC_SIGNAL_330;
	cb->state = 0;
	cb->reserved = 0;
	cb->clock = bus.clock;
	cb->slot_gen = 0;
	udi_x_mmc_ios_req(cb);
}

unsigned
qt_mmc_bus(unsigned power, unsigned vdd, unsigned width, uint32_t clock, uint32_t *set)
{
	if (bound == NULL)
		qt_fatal("no SD slot is bound");
	bus.power = power;
	bus.vdd = vdd;
	bus.width = width;
	bus.clock = clock;
	bus.busy = 1;
	region_callback(UDI_GCB(bound->ios), start_ios);
	if (!QT_WAIT(!bus.busy, PATIENCE))
		qt_fatal("the bus request is never answered");
	if (set != NULL)
		*set = bus.clock;
	return bus.status;
}

/* ---- udi_x_mmc client ops ---------------------------------------------- */

static void
cmd_ack(udi_x_mmc_cmd_cb_t *cb, udi_status_t status)
{
	mmc_region_t *r = UDI_GCB(cb)->context;
	int i = slot_of(r, cb);
	struct qt_mmc_command *c = r->owner[i];
	udi_buf_t *buf = cb->data_buf;

	c->status = status;
	memcpy(c->resp, cb->resp, sizeof c->resp);
	c->blocks_done = cb->done;
	c->stop_resp = cb->stop_resp;
	if (buf != NULL) {
		if (c->data == UDI_X_MMC_DATA_READ) {
			c->got = buf->buf_size;
			udi_buf_read(buf, 0, c->got < c->size ? c->got : c->size, c->buf);
		}
		udi_buf_free(buf);
		cb->data_buf = NULL;
	}
	r->owner[i] = NULL;
	c->done = 1;
}

static void
ios_ack(udi_x_mmc_ios_cb_t *cb, udi_status_t status)
{
	bus.status = status;
	bus.clock = cb->clock;
	bus.busy = 0;
}

static void
event_ind(udi_x_mmc_event_cb_t *cb)
{
	udi_x_mmc_event_res(cb);
}

static void
channel_event(udi_channel_event_cb_t *cb)
{
	mmc_region_t *r = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	r->channel = cb;
	r->info = UDI_MCB(cb->params.parent_bound.bind_cb, udi_x_mmc_info_cb_t);
	r->info->meta_version = UDI_X_MMC_VERSION;
	udi_x_mmc_bind_req(r->info);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	mmc_region_t *r = gcb->context;

	r->path = path;
	bound = r;
	udi_channel_event_complete(r->channel, UDI_OK);
}

static void
got_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	mmc_region_t *r = gcb->context;

	new_cb->context = r;
	if (r->ncmd < QT_MMC_MAX) {
		r->cmd[r->ncmd++] = UDI_MCB(new_cb, udi_x_mmc_cmd_cb_t);
		udi_cb_alloc(got_cb, gcb, r->ncmd < QT_MMC_MAX ? MMC_CB_CMD : MMC_CB_IOS, gcb->channel);
		return;
	}
	r->ios = UDI_MCB(new_cb, udi_x_mmc_ios_cb_t);
	udi_buf_path_alloc(got_path, gcb);
}

static void
bind_ack(udi_x_mmc_info_cb_t *cb, udi_status_t status)
{
	mmc_region_t *r = UDI_GCB(cb)->context;

	if (status == UDI_OK && bound != NULL) {
		/* One slot is enough. The provider must know that we go. */
		udi_x_mmc_unbind_req(cb);
		return;
	}
	if (status != UDI_OK) {
		udi_channel_event_complete(r->channel, status);
		return;
	}
	info.caps = cb->caps;
	info.ocr_avail = cb->ocr_avail;
	info.f_min = cb->f_min;
	info.f_max = cb->f_max;
	info.max_blocks = cb->max_blocks;
	info.max_blk_len = cb->max_blk_len;
	info.slot_gen = cb->slot_gen;
	info.max_req = cb->max_req;
	info.state = cb->state;
	udi_cb_alloc(got_cb, UDI_GCB(cb), MMC_CB_CMD, UDI_GCB(cb)->channel);
}

static void
unbind_ack(udi_x_mmc_info_cb_t *cb)
{
	mmc_region_t *r = UDI_GCB(cb)->context;
	int i;

	if (r->unbind == NULL) {
		udi_channel_event_complete(r->channel, UDI_STAT_CANNOT_BIND);
		return;
	}
	for (i = 0; i < QT_MMC_MAX; i++)
		if (r->owner[i] != NULL)
			qt_check(false, "the unbind is acknowledged with CMD%u under way", r->owner[i]->opcode);
	udi_devmgmt_ack(r->unbind, 0, UDI_OK);
}

/* ---- management --------------------------------------------------------- */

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
	mmc_region_t *r = UDI_GCB(cb)->context;

	(void)parent;
	if (op == UDI_DMGMT_UNBIND && bound == r) {
		bound = NULL;
		r->unbind = cb;
		udi_x_mmc_unbind_req(r->info);
		return;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
cleanup(udi_mgmt_cb_t *cb)
{
	mmc_region_t *r = UDI_GCB(cb)->context;
	int i;

	for (i = 0; i < r->ncmd; i++)
		udi_cb_free(UDI_GCB(r->cmd[i]));
	if (r->ios != NULL) {
		udi_cb_free(UDI_GCB(r->ios));
		udi_buf_path_free(r->path);
	}
	if (r->info != NULL)
		udi_cb_free(UDI_GCB(r->info));
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t mgmt = { usage, enumerate, management, cleanup };
static udi_x_mmc_client_ops_t client = {
	channel_event, bind_ack, unbind_ack, cmd_ack, ios_ack, event_ind
};
static udi_ubit8_t flags[6];
static udi_primary_init_t primary = {
	&mgmt, flags, 0, 0, sizeof(mmc_region_t), 0, 0
};
static udi_ops_init_t ops[] = {
	{MMC_OPS, MMC_META, UDI_X_MMC_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&client, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{MMC_CB_INFO, MMC_META, UDI_X_MMC_INFO_CB_NUM, 0, 0, NULL},
	{MMC_CB_CMD, MMC_META, UDI_X_MMC_CMD_CB_NUM, 0, 0, NULL},
	{MMC_CB_IOS, MMC_META, UDI_X_MMC_IOS_CB_NUM, 0, 0, NULL},
	{0}
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
