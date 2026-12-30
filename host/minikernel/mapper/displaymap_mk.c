/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_x_display client for one display, serving mk_display.h. */
#define UDI_X_DISPLAY_VERSION 0x091
#include <udi_env.h>
#include <udi_x_display.h>
#include "mk.h"
#include "mk_udi.h"
#include "region_callback.h"
#include "mk_display.h"

#if MK_DISPLAY_XRGB8888 != UDI_X_DISPLAY_FMT_XRGB8888 || \
    MK_DISPLAY_RGB565 != UDI_X_DISPLAY_FMT_RGB565 || \
    MK_DISPLAY_MAPPABLE != UDI_X_DISPLAY_CAP_FB_MAPPABLE || \
    MK_DISPLAY_FLUSH_DATA != UDI_X_DISPLAY_CAP_FLUSH_DATA || \
    MK_DISPLAY_FLIP != UDI_X_DISPLAY_CAP_FLIP
#error "mk_display.h does not match udi_x_display.h"
#endif

#define DISP_META	1
#define DISP_OPS	1
#define DISP_CB_BIND	1
#define DISP_CB_CONN	2
#define DISP_CB_MODES	3
#define DISP_CB_MODESET	4
#define DISP_CB_FLIP	5
#define DISP_CB_FLUSH	6

#define TIMEOUT		10000	/* ms, per request */

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_x_display_bind_cb_t *bind;
	udi_buf_path_t path;
	udi_mgmt_cb_t *unbind;
} display_region_t;

/* The kernel and all regions run on the same thread. */
static display_region_t *bound;
static struct mk_display_info device;

/* The one request, and its answer. Its cb exists only while it is busy. */
static struct {
	int busy, result;
	udi_index_t cb_idx;		/* the kind of request */
	struct mk_display_connector connector;
	unsigned width, height;		/* the mode to look for */
	unsigned start, total;		/* mode list position */
	int found;
	udi_x_display_mode_t mode;
	unsigned format, pitch, flags;
	unsigned long offset;
	udi_x_display_rect_t rect;
	const void *pixels;
	unsigned long size;
} req;

/* ---- requests ---------------------------------------------------------- */

static void
finish(udi_cb_t *gcb, udi_status_t status)
{
	display_region_t *r = gcb->context;

	udi_cb_free(gcb);
	req.result = status == UDI_OK ? 0 :
		     status == UDI_STAT_NOT_SUPPORTED ? MK_DISPLAY_UNSUPPORTED :
		     MK_DISPLAY_FAILED;
	req.busy = 0;
	if (r->unbind != NULL)
		udi_x_display_unbind_req(r->bind);
}

static void
send_flush(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_x_display_flush_cb_t *cb = UDI_MCB(gcb, udi_x_display_flush_cb_t);

	cb->data_buf = buf;
	cb->rect[0] = req.rect;
	cb->connector = 0;
	cb->n_rects = 1;
	udi_x_display_flush_req(cb);
}

static void
send_modeset(udi_x_display_modeset_cb_t *cb)
{
	cb->mode = req.mode;
	cb->fb_offset = (udi_ubit32_t)req.offset;
	cb->pitch = req.pitch;
	cb->width = req.mode.hdisplay;
	cb->height = req.mode.vdisplay;
	cb->connector = 0;
	cb->format = (udi_ubit8_t)req.format;
	cb->flags = (udi_ubit8_t)req.flags;
	cb->pipe = 0;
	udi_x_display_modeset_req(cb);
}

static void
got_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	display_region_t *r = gcb->context;
	udi_x_display_conn_cb_t *conn;
	udi_x_display_modes_cb_t *modes;
	udi_x_display_flip_cb_t *flip;

	new_cb->context = r;
	switch (req.cb_idx) {
	case DISP_CB_CONN:
		conn = UDI_MCB(new_cb, udi_x_display_conn_cb_t);
		conn->edid_buf = NULL;
		conn->connector = 0;
		udi_x_display_connector_req(conn);
		break;
	case DISP_CB_MODES:
		modes = UDI_MCB(new_cb, udi_x_display_modes_cb_t);
		modes->start = (udi_ubit16_t)req.start;
		modes->connector = 0;
		udi_x_display_modes_req(modes);
		break;
	case DISP_CB_MODESET:
		send_modeset(UDI_MCB(new_cb, udi_x_display_modeset_cb_t));
		break;
	case DISP_CB_FLIP:
		flip = UDI_MCB(new_cb, udi_x_display_flip_cb_t);
		flip->fb_offset = (udi_ubit32_t)req.offset;
		flip->stamp = 0;
		flip->connector = 0;
		flip->flags = 0;
		udi_x_display_flip_req(flip);
		break;
	default:
		if (req.pixels == NULL)
			send_flush(new_cb, NULL);
		else
			UDI_BUF_ALLOC(send_flush, new_cb, (void *)req.pixels,
				      req.size, r->path);
		break;
	}
}

static void
start(udi_cb_t *gcb)
{
	udi_cb_alloc(got_cb, gcb, req.cb_idx, gcb->channel);
}

static int
request(udi_index_t cb_idx)
{
	mk_u64 until = mk_ticks + TIMEOUT;

	req.cb_idx = cb_idx;
	req.busy = 1;
	region_callback(UDI_GCB(bound->bind), start);
	while (req.busy) {
		if (mk_ticks >= until)
			return MK_DISPLAY_TIMEOUT;
		if (!mk_udi_poll())
			mk_idle();
	}
	return req.result;
}

static int
usable(void)
{
	return bound == NULL ? MK_DISPLAY_NONE : req.busy ? MK_DISPLAY_BUSY : 0;
}

/* ---- mk_display.h ------------------------------------------------------ */

int
mk_display_info(struct mk_display_info *info)
{
	if (bound == NULL)
		return MK_DISPLAY_NONE;
	*info = device;
	return 0;
}

int
mk_display_connector(struct mk_display_connector *connector)
{
	int rc = usable();

	if (rc == 0 && (rc = request(DISP_CB_CONN)) == 0)
		*connector = req.connector;
	return rc;
}

int
mk_display_modeset(unsigned width, unsigned height, unsigned format,
		   unsigned long offset, unsigned *pitch)
{
	int rc = usable();

	if (rc != 0)
		return rc;
	req.width = width;
	req.height = height;
	req.start = req.total = 0;
	req.found = 0;
	do {
		if ((rc = request(DISP_CB_MODES)) != 0)
			return rc;
	} while (!req.found && req.start < req.total);
	if (!req.found)
		return MK_DISPLAY_NONE;
	req.format = format;
	req.offset = offset;
	req.pitch = *pitch;
	req.flags = 0;
	if ((rc = request(DISP_CB_MODESET)) == 0)
		*pitch = req.pitch;
	return rc;
}

int
mk_display_off(void)
{
	int rc = usable();

	if (rc != 0)
		return rc;
	req.flags = UDI_X_DISPLAY_MODESET_OFF;
	return request(DISP_CB_MODESET);
}

int
mk_display_flush(unsigned x, unsigned y, unsigned width, unsigned height,
		 const void *pixels, unsigned long size)
{
	int rc = usable();

	if (rc != 0)
		return rc;
	req.rect.x = (udi_ubit16_t)x;
	req.rect.y = (udi_ubit16_t)y;
	req.rect.w = (udi_ubit16_t)width;
	req.rect.h = (udi_ubit16_t)height;
	req.pixels = pixels;
	req.size = size;
	return request(DISP_CB_FLUSH);
}

int
mk_display_flip(unsigned long offset)
{
	int rc = usable();

	if (rc != 0)
		return rc;
	req.offset = offset;
	return request(DISP_CB_FLIP);
}

/* ---- udi_x_display client ops ------------------------------------------ */

static void
connector_ack(udi_x_display_conn_cb_t *cb, udi_status_t status)
{
	req.connector.connected = cb->status == UDI_X_DISPLAY_CONNECTED;
	req.connector.active = (cb->flags & UDI_X_DISPLAY_CONN_ACTIVE) != 0;
	req.connector.modes = cb->n_modes;
	req.connector.edid_size = 0;
	if (cb->edid_buf != NULL) {
		req.connector.edid_size = cb->edid_buf->buf_size;
		udi_buf_free(cb->edid_buf);
		cb->edid_buf = NULL;
	}
	finish(UDI_GCB(cb), status);
}

static void
modes_ack(udi_x_display_modes_cb_t *cb, udi_status_t status)
{
	unsigned i;

	if (status == UDI_OK && cb->count > UDI_X_DISPLAY_MODES_PER_CB)
		status = UDI_STAT_NOT_UNDERSTOOD;
	if (status == UDI_OK) {
		for (i = 0; i < cb->count && !req.found; i++)
			if (cb->mode[i].hdisplay == req.width &&
			    cb->mode[i].vdisplay == req.height) {
				req.mode = cb->mode[i];
				req.found = 1;
			}
		req.start += cb->count;
		req.total = cb->count ? cb->total : 0;	/* empty: the end */
	}
	finish(UDI_GCB(cb), status);
}

static void
modeset_ack(udi_x_display_modeset_cb_t *cb, udi_status_t status)
{
	req.pitch = cb->pitch;
	finish(UDI_GCB(cb), status);
}

static void
flip_ack(udi_x_display_flip_cb_t *cb, udi_status_t status)
{
	finish(UDI_GCB(cb), status);
}

static void
flush_ack(udi_x_display_flush_cb_t *cb, udi_status_t status)
{
	finish(UDI_GCB(cb), status);
}

static void
ctrl_ack(udi_x_display_ctrl_cb_t *cb, udi_status_t status)
{
	(void)status;
	udi_cb_free(UDI_GCB(cb));	/* never sent */
}

static void
event_ind(udi_x_display_event_cb_t *cb)
{
	udi_x_display_event_res(cb);
}

static void
channel_event(udi_channel_event_cb_t *cb)
{
	display_region_t *r = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	r->channel = cb;
	r->path = UDI_NULL_BUF_PATH;
	r->bind = UDI_MCB(cb->params.parent_bound.bind_cb, udi_x_display_bind_cb_t);
	r->bind->meta_version = UDI_X_DISPLAY_VERSION;
	r->bind->max_req = 0;
	r->bind->n_ind = 0;
	r->bind->instance_flags = 0;
	r->bind->fw_buf = NULL;
	r->bind->fw_kind = UDI_X_DISPLAY_FW_NONE;
	r->bind->client_flags = UDI_X_DISPLAY_CLIENT_MAPS_FB;
	udi_x_display_bind_req(r->bind);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	display_region_t *r = gcb->context;

	r->path = path;
	bound = r;
	udi_channel_event_complete(r->channel, UDI_OK);
}

static void
bind_ack(udi_x_display_bind_cb_t *cb, udi_status_t status)
{
	display_region_t *r = UDI_GCB(cb)->context;

	if (status == UDI_OK && bound != NULL)
		status = UDI_STAT_CANNOT_BIND;		/* serve one display */
	if (status != UDI_OK) {
		udi_channel_event_complete(r->channel, status);
		return;
	}
	device.vendor = cb->vendor_id;
	device.device = cb->device_id;
	device.caps = cb->caps;
	device.formats = cb->formats;
	device.max_width = cb->max_width;
	device.max_height = cb->max_height;
	device.pitch_align = cb->pitch_align;
	device.connectors = cb->n_connectors;
	device.fb_bar = cb->fb_regset;
	device.fb_offset = cb->fb_offset;
	device.fb_size = cb->fb_size;
	udi_buf_path_alloc(got_path, UDI_GCB(cb));
}

static void
unbind_ack(udi_x_display_bind_cb_t *cb)
{
	display_region_t *r = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = r->unbind;

	r->unbind = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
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
	display_region_t *r = UDI_GCB(cb)->context;

	(void)parent;
	if (op != UDI_DMGMT_UNBIND || bound != r) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	bound = NULL;
	r->unbind = cb;
	if (!req.busy)			/* else finish() goes on */
		udi_x_display_unbind_req(r->bind);
}

static void
cleanup(udi_mgmt_cb_t *cb)
{
	display_region_t *r = UDI_GCB(cb)->context;

	if (r->path != UDI_NULL_BUF_PATH)
		udi_buf_path_free(r->path);
	if (r->bind != NULL)
		udi_cb_free(UDI_GCB(r->bind));
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t mgmt = { usage, enumerate, management, cleanup };
static udi_x_display_client_ops_t client = {
	channel_event, bind_ack, unbind_ack, connector_ack, modes_ack,
	modeset_ack, flip_ack, flush_ack, ctrl_ack, event_ind
};
static udi_ubit8_t flags[10];
static udi_primary_init_t primary = {
	&mgmt, flags, 0, 0, sizeof(display_region_t), 0, 0
};
static udi_ops_init_t ops[] = {
	{DISP_OPS, DISP_META, UDI_X_DISPLAY_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&client, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{DISP_CB_BIND, DISP_META, UDI_X_DISPLAY_BIND_CB_NUM, 0, 0, NULL},
	{DISP_CB_CONN, DISP_META, UDI_X_DISPLAY_CONN_CB_NUM, 0, 0, NULL},
	{DISP_CB_MODES, DISP_META, UDI_X_DISPLAY_MODES_CB_NUM, 0, 0, NULL},
	{DISP_CB_MODESET, DISP_META, UDI_X_DISPLAY_MODESET_CB_NUM, 0, 0, NULL},
	{DISP_CB_FLIP, DISP_META, UDI_X_DISPLAY_FLIP_CB_NUM, 0, 0, NULL},
	{DISP_CB_FLUSH, DISP_META, UDI_X_DISPLAY_FLUSH_CB_NUM, 0, 0, NULL},
	{0}
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
