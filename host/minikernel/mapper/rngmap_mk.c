/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Minimal udi_gio client for the entropy driver, serving mk_rng.h. */
#define UDI_GIO_VERSION 0x101
#include <udi_env.h>
#include "region_callback.h"
#include "mk_rng.h"

#define RNG_META	1
#define RNG_OPS		1
#define RNG_CB_BIND	1
#define RNG_CB_XFER	2

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_gio_bind_cb_t *bind;
	udi_gio_xfer_cb_t *xfer;	/* NULL while the driver has it */
	udi_buf_path_t path;
	udi_mgmt_cb_t *unbind;
} rng_region_t;

/* The kernel and all regions run on the same thread. */
static rng_region_t *bound;
static struct {
	int write, busy, done;
	const void *in;
	void *out;
	unsigned long len, guard;
	struct mk_rng_result result;
} io;

/* ---- mk_rng.h --------------------------------------------------------- */

static void
issue(udi_cb_t *gcb, udi_buf_t *buf)
{
	rng_region_t *r = gcb->context;
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);
	udi_gio_rw_params_t *params = cb->tr_params;

	if (buf != NULL)
		buf->buf_size = io.len;		/* hide the guard */
	cb->data_buf = buf;
	cb->op = io.write ? UDI_GIO_OP_WRITE : UDI_GIO_OP_READ;
	params->offset_lo = params->offset_hi = 0;
	r->xfer = NULL;
	udi_gio_xfer_req(cb);
}

static void
start(udi_cb_t *gcb)
{
	rng_region_t *r = gcb->context;

	if (io.len == 0)
		issue(gcb, NULL);
	else
		UDI_BUF_ALLOC(issue, gcb, (void *)io.in, io.len + io.guard, r->path);
}

int
mk_rng_ready(void)
{
	return bound != NULL && bound->xfer != NULL;
}

int
mk_rng_start(int write, const void *in, void *out, unsigned long len,
	     unsigned long guard)
{
	if (!mk_rng_ready() || io.busy)
		return -1;
	io.write = write;
	io.in = in;
	io.out = out;
	io.len = len;
	io.guard = guard;
	io.busy = 1;
	io.done = 0;
	region_callback(UDI_GCB(bound->xfer), start);
	return 0;
}

int
mk_rng_done(struct mk_rng_result *result)
{
	if (!io.busy || !io.done)
		return 0;
	*result = io.result;
	io.busy = 0;
	return 1;
}

/* ---- udi_gio client ops ------------------------------------------------ */

static void
complete(udi_gio_xfer_cb_t *cb, int ok, udi_status_t status)
{
	rng_region_t *r = UDI_GCB(cb)->context;
	udi_buf_t *buf = cb->data_buf;

	io.result.ok = ok;
	io.result.status = status;
	io.result.unsupported = !ok && status == UDI_STAT_NOT_SUPPORTED;
	io.result.size = buf != NULL ? buf->buf_size : 0;
	if (buf != NULL) {
		buf->buf_size = io.len + io.guard;	/* show the guard */
		udi_buf_read(buf, 0, io.len + io.guard, io.out);
		udi_buf_free(buf);
		cb->data_buf = NULL;
	}
	r->xfer = cb;
	io.done = 1;
}

static void
xfer_ack(udi_gio_xfer_cb_t *cb)
{
	complete(cb, 1, UDI_OK);
}

static void
xfer_nak(udi_gio_xfer_cb_t *cb, udi_status_t status)
{
	complete(cb, 0, status);
}

static void
channel_event(udi_channel_event_cb_t *cb)
{
	rng_region_t *r = UDI_GCB(cb)->context;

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
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rng_region_t *r = gcb->context;

	r->path = path;
	bound = r;
	udi_channel_event_complete(r->channel, UDI_OK);
}

static void
got_xfer(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rng_region_t *r = gcb->context;

	new_cb->context = r;
	r->xfer = UDI_MCB(new_cb, udi_gio_xfer_cb_t);
	r->xfer->data_buf = NULL;
	udi_buf_path_alloc(got_path, gcb);
}

static void
bind_ack(udi_gio_bind_cb_t *cb, udi_ubit32_t size_lo, udi_ubit32_t size_hi,
	 udi_status_t status)
{
	rng_region_t *r = UDI_GCB(cb)->context;

	/* The driver's contract: an unsized device. Serve one of them. */
	if (status == UDI_OK && (size_lo || size_hi || bound != NULL))
		status = UDI_STAT_CANNOT_BIND;
	if (status != UDI_OK) {
		udi_channel_event_complete(r->channel, status);
		return;
	}
	udi_cb_alloc(got_xfer, UDI_GCB(cb), RNG_CB_XFER, UDI_GCB(cb)->channel);
}

static void
unbind_ack(udi_gio_bind_cb_t *cb)
{
	rng_region_t *r = UDI_GCB(cb)->context;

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
	rng_region_t *r = UDI_GCB(cb)->context;

	(void)parent;
	if (op == UDI_DMGMT_UNBIND && bound == r) {
		bound = NULL;
		r->unbind = cb;
		udi_gio_unbind_req(r->bind);
		return;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
cleanup(udi_mgmt_cb_t *cb)
{
	rng_region_t *r = UDI_GCB(cb)->context;

	if (r->xfer != NULL)
		udi_cb_free(UDI_GCB(r->xfer));
	if (r->path != UDI_NULL_BUF_PATH)
		udi_buf_path_free(r->path);
	if (r->bind != NULL)
		udi_cb_free(UDI_GCB(r->bind));
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t mgmt = { usage, enumerate, management, cleanup };
static udi_gio_client_ops_t client = {
	channel_event, bind_ack, unbind_ack, xfer_ack, xfer_nak,
	udi_gio_event_ind_unused
};
static udi_ubit8_t flags[6];
static udi_layout_t rw_layout[] = { UDI_DL_UBIT32_T, UDI_DL_UBIT32_T, UDI_DL_END };
static udi_primary_init_t primary = {
	&mgmt, flags, 0, 0, sizeof(rng_region_t), 0, 0
};
static udi_ops_init_t ops[] = {
	{RNG_OPS, RNG_META, UDI_GIO_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&client, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{RNG_CB_BIND, RNG_META, UDI_GIO_BIND_CB_NUM, 0, 0, NULL},
	{RNG_CB_XFER, RNG_META, UDI_GIO_XFER_CB_NUM, 0, sizeof(udi_gio_rw_params_t), rw_layout},
	{0}
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
