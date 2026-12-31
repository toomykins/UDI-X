/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* See oled.h. Requests are served one at a time, in order. */

#define UDI_VERSION		0x101
#define UDI_X_DISPLAY_VERSION	0x091
#include <udi.h>
#include <udi_x_display.h>
#include "oled.h"

/* Kinds of client requests. */
enum { Q_CONN, Q_MODES, Q_MODESET, Q_FLIP, Q_FLUSH, Q_CTRL };

static void kick(oled_t *o);

/* ---- the driver's part ---------------------------------------------------------- */

void
oled_done(oled_t *o, udi_status_t st)
{
	oled_step_t *step = o->step;

	o->step = NULL;
	step(o, st);
}

static void
setup(oled_t *o, oled_step_t *then)
{
	o->step = then;
	oled_setup(o->rdata);
}

static void
draw(oled_t *o, oled_step_t *then)
{
	o->step = then;
	oled_draw(o->rdata);
}

static void
draw_all(oled_t *o, oled_step_t *then)
{
	o->area.x = o->area.y = 0;
	o->area.w = o->w;
	o->area.h = o->h;
	draw(o, then);
}

static void
switch_to(oled_t *o, udi_boolean_t on, oled_step_t *then)
{
	o->step = then;
	oled_switch(o->rdata, on);
}

static void
started(oled_t *o, udi_status_t st)
{
	o->running = st == UDI_OK;
	oled_started(o->rdata, st);
}

static void
got_block(udi_cb_t *gcb, void *mem)
{
	oled_t *o = oled_of(gcb->context);
	int i;

	for (i = 0; o->block[i] != NULL; i++)
		;
	o->block[i++] = mem;
	if (i * OLED_BLOCK_LINES < o->h)
		udi_mem_alloc(got_block, gcb, (udi_size_t)OLED_BLOCK_LINES * o->w, 0);
	else
		setup(o, started);
}

void
oled_start(oled_t *o, udi_cb_t *gcb)
{
	udi_mem_alloc(got_block, gcb, (udi_size_t)OLED_BLOCK_LINES * o->w, 0);
}

static void
free_blocks(oled_t *o)
{
	int i;

	for (i = 0; i < OLED_BLOCKS; i++) {
		if (o->block[i] != NULL)
			udi_mem_free(o->block[i]);
		o->block[i] = NULL;
	}
}

/* ---- client requests: queue -------------------------------------------------------- */

static udi_ubit32_t
pixel_size(const oled_t *o)
{
	return o->format == UDI_X_DISPLAY_FMT_RGB565 ? 2 : 4;
}

/* Return a request to the client. */
static void
answer(udi_cb_t *gcb, udi_ubit8_t kind, udi_status_t st)
{
	udi_x_display_flush_cb_t *f;

	switch (kind) {
	case Q_CONN:
		udi_x_display_connector_ack(UDI_MCB(gcb, udi_x_display_conn_cb_t), st);
		break;
	case Q_MODES:
		udi_x_display_modes_ack(UDI_MCB(gcb, udi_x_display_modes_cb_t), st);
		break;
	case Q_MODESET:
		udi_x_display_modeset_ack(UDI_MCB(gcb, udi_x_display_modeset_cb_t), st);
		break;
	case Q_FLIP:
		udi_x_display_flip_ack(UDI_MCB(gcb, udi_x_display_flip_cb_t), st);
		break;
	case Q_FLUSH:
		f = UDI_MCB(gcb, udi_x_display_flush_cb_t);
		if (f->data_buf != NULL)
			udi_buf_free(f->data_buf);
		f->data_buf = NULL;
		udi_x_display_flush_ack(f, st);
		break;
	default:
		udi_x_display_ctrl_ack(UDI_MCB(gcb, udi_x_display_ctrl_cb_t), st);
		break;
	}
}

static void
enqueue(void *rdata, udi_cb_t *gcb, udi_ubit8_t kind)
{
	oled_t *o = oled_of(rdata);

	/* what an ack carries even if the request fails */
	if (kind == Q_CONN)
		UDI_MCB(gcb, udi_x_display_conn_cb_t)->edid_buf = NULL;
	else if (kind == Q_MODES)
		UDI_MCB(gcb, udi_x_display_modes_cb_t)->count = 0;
	if (!o->child_bound || o->child_unbind != NULL) {
		answer(gcb, kind, UDI_STAT_TERMINATED);
		return;
	}
	if (o->qn == OLED_QUEUE) {
		answer(gcb, kind, UDI_STAT_BUSY);
		return;
	}
	o->q[o->qn] = gcb;
	o->qk[o->qn++] = kind;
	kick(o);
}

static void
served(oled_t *o, udi_status_t st)
{
	udi_cb_t *gcb = o->q[0];
	udi_ubit8_t kind = o->qk[0], i;

	o->qn--;
	for (i = 0; i < o->qn; i++) {
		o->q[i] = o->q[i + 1];
		o->qk[i] = o->qk[i + 1];
	}
	o->serving = FALSE;
	answer(gcb, kind, st);
	kick(o);
}

/* Buses have errors that a display's client does not know. */
static udi_status_t
for_client(udi_status_t st)
{
	return st == UDI_OK ? UDI_OK : UDI_STAT_HW_PROBLEM;
}

/* ---- client requests ------------------------------------------------------------------ */

static void
serve_connector(oled_t *o, udi_x_display_conn_cb_t *cb)
{
	if (cb->connector != 0) {
		served(o, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	cb->type = UDI_X_DISPLAY_CONN_UNKNOWN;
	cb->status = UDI_X_DISPLAY_CONNECTED;
	cb->flags = UDI_X_DISPLAY_CONN_INTERNAL | UDI_X_DISPLAY_CONN_NON_DESKTOP;
	if (o->lit && !o->dpms_off)
		cb->flags |= UDI_X_DISPLAY_CONN_ACTIVE;
	cb->pipe_mask = 1;
	cb->n_modes = 1;
	cb->width_mm = cb->height_mm = 0;
	cb->backlight_max = cb->backlight = 0;
	cb->epoch = 1;
	cb->sink_id = 0;
	cb->link_status = UDI_X_DISPLAY_LINK_GOOD;
	cb->subpixel = UDI_X_DISPLAY_SUBPIXEL_NONE;
	cb->orientation = UDI_X_DISPLAY_ORIENT_NORMAL;
	served(o, UDI_OK);
}

/* The panel makes its own timing. That of the mode only keeps to the rules. */
static void
serve_modes(oled_t *o, udi_x_display_modes_cb_t *cb)
{
	udi_x_display_mode_t *m = &cb->mode[0];

	cb->total = 1;
	if (cb->connector != 0) {
		served(o, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->start == 0) {
		udi_memset(m, 0, sizeof *m);
		m->hdisplay = o->w;
		m->hsync_start = (udi_ubit16_t)(o->w + 1);
		m->hsync_end = m->htotal = (udi_ubit16_t)(o->w + 2);
		m->vdisplay = o->h;
		m->vsync_start = (udi_ubit16_t)(o->h + 1);
		m->vsync_end = m->vtotal = (udi_ubit16_t)(o->h + 2);
		m->flags = UDI_X_DISPLAY_MODE_PREFERRED | UDI_X_DISPLAY_MODE_NATIVE;
		cb->count = 1;
	}
	served(o, UDI_OK);
}

static void
modeset_done(oled_t *o, udi_status_t st)
{
	udi_x_display_modeset_cb_t *cb = UDI_MCB(o->q[0], udi_x_display_modeset_cb_t);

	o->lit = st == UDI_OK && !(cb->flags & UDI_X_DISPLAY_MODESET_OFF);
	o->dpms_off = FALSE;
	if (o->lit) {
		cb->pitch = o->w * pixel_size(o);
		cb->pipe = 0;
	}
	served(o, for_client(st));
}

static void
modeset_drawn(oled_t *o, udi_status_t st)
{
	if (st == UDI_OK)
		switch_to(o, TRUE, modeset_done);
	else
		modeset_done(o, st);
}

static void
serve_modeset(oled_t *o, udi_x_display_modeset_cb_t *cb)
{
	udi_ubit32_t bpp = cb->format == UDI_X_DISPLAY_FMT_RGB565 ? 2 : 4, y;

	if (cb->connector != 0 || (cb->flags & ~UDI_X_DISPLAY_MODESET_OFF)) {
		served(o, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->flags & UDI_X_DISPLAY_MODESET_OFF) {
		if (o->lit)
			switch_to(o, FALSE, modeset_done);
		else
			modeset_done(o, UDI_OK);
		return;
	}
	if ((cb->format != UDI_X_DISPLAY_FMT_XRGB8888 &&
	     cb->format != UDI_X_DISPLAY_FMT_RGB565) ||
	    cb->width != o->w || cb->height != o->h ||
	    cb->mode.hdisplay != o->w || cb->mode.vdisplay != o->h) {
		served(o, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (cb->fb_offset != 0 || (cb->pitch != 0 && cb->pitch != o->w * bpp)) {
		served(o, UDI_STAT_INVALID_STATE);
		return;
	}
	o->format = cb->format;
	for (y = 0; y < o->h; y++)
		udi_memset(OLED_LINE(o, y), 0, o->w);
	draw_all(o, modeset_drawn);
}

/* The brightness of a pixel, 0 to 255, with the usual weights. */
static udi_ubit8_t
brightness(const udi_ubit8_t *p, udi_ubit8_t format)
{
	udi_ubit32_t r, g, b, v;

	if (format == UDI_X_DISPLAY_FMT_RGB565) {
		v = (udi_ubit32_t)p[1] << 8 | p[0];
		r = v >> 11;
		g = v >> 5 & 0x3F;
		b = v & 0x1F;
		r = r << 3 | r >> 2;
		g = g << 2 | g >> 4;
		b = b << 3 | b >> 2;
	} else {
		b = p[0];
		g = p[1];
		r = p[2];
	}
	return (udi_ubit8_t)((77 * r + 150 * g + 29 * b) >> 8);
}

static void
next_rect(oled_t *o, udi_status_t st)
{
	udi_x_display_flush_cb_t *cb = UDI_MCB(o->q[0], udi_x_display_flush_cb_t);
	udi_ubit32_t size = pixel_size(o), x, y;
	udi_ubit8_t *grey;

	if (st != UDI_OK || o->rect == cb->n_rects) {
		served(o, for_client(st));
		return;
	}
	o->area = cb->rect[o->rect++];
	for (y = 0; y < o->area.h; y++) {
		udi_buf_read(cb->data_buf, o->at, o->area.w * size, o->line);
		o->at += o->area.w * size;
		grey = OLED_LINE(o, o->area.y + y) + o->area.x;
		for (x = 0; x < o->area.w; x++)
			grey[x] = brightness(o->line + x * size, o->format);
	}
	draw(o, next_rect);
}

static void
serve_flush(oled_t *o, udi_x_display_flush_cb_t *cb)
{
	const udi_x_display_rect_t *r;
	udi_ubit32_t left, n;
	int i;

	if (cb->connector != 0 || cb->n_rects == 0 ||
	    cb->n_rects > UDI_X_DISPLAY_MAX_RECTS) {
		served(o, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->data_buf == NULL) {		/* the client has nothing mapped */
		served(o, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (!o->lit) {
		served(o, UDI_STAT_INVALID_STATE);
		return;
	}
	left = (udi_ubit32_t)cb->data_buf->buf_size;
	for (i = 0; i < cb->n_rects; i++) {
		r = &cb->rect[i];
		if (r->w == 0 || r->h == 0 || (udi_ubit32_t)r->x + r->w > o->w ||
		    (udi_ubit32_t)r->y + r->h > o->h) {
			served(o, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		n = (udi_ubit32_t)r->w * r->h * pixel_size(o);
		if (n > left) {
			served(o, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		left -= n;
	}
	o->rect = 0;
	o->at = 0;
	next_rect(o, UDI_OK);
}

static void
dpms_done(oled_t *o, udi_status_t st)
{
	udi_x_display_ctrl_cb_t *cb = UDI_MCB(o->q[0], udi_x_display_ctrl_cb_t);

	if (st == UDI_OK)
		o->dpms_off = cb->value != 0;
	served(o, for_client(st));
}

static void
serve_ctrl(oled_t *o, udi_x_display_ctrl_cb_t *cb)
{
	if (cb->connector != 0)
		served(o, UDI_STAT_NOT_UNDERSTOOD);
	else if (cb->op != UDI_X_DISPLAY_CTRL_DPMS)
		served(o, UDI_STAT_NOT_SUPPORTED);	/* no backlight or vblank */
	else if (cb->value > 3)
		served(o, UDI_STAT_NOT_UNDERSTOOD);
	else if (!o->lit)
		served(o, UDI_STAT_INVALID_STATE);
	else
		switch_to(o, cb->value == 0, dpms_done);
}

/* ---- power management ------------------------------------------------------------------- */

/* A resume has failed. If the client still has the event, it hears of it when
 * it returns that. */
static void
tell_state_lost(oled_t *o)
{
	udi_x_display_event_cb_t *ev = o->event;

	if (!o->state_lost || !o->child_bound || o->child_unbind != NULL || ev == NULL)
		return;
	o->state_lost = FALSE;
	o->event = NULL;
	ev->kind = UDI_X_DISPLAY_EV_HOTPLUG;
	ev->connector = 0;
	ev->status = UDI_X_DISPLAY_CONNECTED;
	ev->flags = UDI_X_DISPLAY_EVF_STATE_LOST;
	ev->frame_lo = ev->frame_hi = 0;
	ev->time.sec = ev->time.nsec = 0;	/* unknown */
	ev->time_flags = 0;
	ev->stamp = 0;
	udi_x_display_event_ind(ev);
}

static void
pm_done(oled_t *o, udi_status_t st)
{
	udi_mgmt_cb_t *cb = o->pm_cb;

	o->pm_cb = NULL;
	o->busy = FALSE;
	o->suspended = o->pm_op == UDI_DMGMT_SUSPEND;
	if (o->suspended)
		st = UDI_OK;		/* a panel that stays lit harms nobody */
	else if (st != UDI_OK) {	/* the client has to set the mode */
		o->lit = FALSE;
		o->state_lost = TRUE;
		tell_state_lost(o);
	}
	udi_devmgmt_ack(cb, 0, for_client(st));
	kick(o);
}

static void
resume_drawn(oled_t *o, udi_status_t st)
{
	if (st == UDI_OK && !o->dpms_off)
		switch_to(o, TRUE, pm_done);
	else
		pm_done(o, st);
}

static void
resume_set_up(oled_t *o, udi_status_t st)
{
	if (st == UDI_OK && o->lit)
		draw_all(o, resume_drawn);
	else
		pm_done(o, st);
}

static void
pm_start(oled_t *o)
{
	o->busy = TRUE;
	if (o->pm_op == UDI_DMGMT_RESUME)	/* the panel may have had no power */
		setup(o, resume_set_up);
	else if (o->lit && !o->dpms_off)
		switch_to(o, FALSE, pm_done);
	else
		pm_done(o, UDI_OK);
}

/* ---- scheduling ----------------------------------------------------------------------------- */

static void
serve(oled_t *o)
{
	udi_cb_t *gcb = o->q[0];

	o->serving = TRUE;
	switch (o->qk[0]) {
	case Q_CONN:
		serve_connector(o, UDI_MCB(gcb, udi_x_display_conn_cb_t));
		break;
	case Q_MODES:
		serve_modes(o, UDI_MCB(gcb, udi_x_display_modes_cb_t));
		break;
	case Q_MODESET:
		serve_modeset(o, UDI_MCB(gcb, udi_x_display_modeset_cb_t));
		break;
	case Q_FLIP:
		served(o, UDI_STAT_NOT_SUPPORTED);
		break;
	case Q_FLUSH:
		serve_flush(o, UDI_MCB(gcb, udi_x_display_flush_cb_t));
		break;
	default:
		serve_ctrl(o, UDI_MCB(gcb, udi_x_display_ctrl_cb_t));
		break;
	}
}

/* unbind_ack, once every request and the event are back where they belong */
static void
child_unbound(oled_t *o)
{
	udi_x_display_bind_cb_t *cb = o->child_unbind;

	if (o->event == NULL)
		return;				/* event_res comes here again */
	udi_cb_free(UDI_GCB(o->event));
	o->event = NULL;
	o->child_unbind = NULL;
	o->child_bound = FALSE;
	udi_x_display_unbind_ack(cb);
}

static void
left(oled_t *o, udi_status_t st)
{
	udi_mgmt_cb_t *cb = o->unbind;

	(void)st;				/* there is nothing more to try */
	o->unbind = NULL;
	free_blocks(o);
	oled_release(o->rdata, cb);
}

/* Nothing runs: start what comes next. */
static void
kick(oled_t *o)
{
	if (o->serving || o->busy)
		return;
	if (o->pm_cb != NULL) {
		pm_start(o);
		return;
	}
	if (o->child_unbind != NULL)
		child_unbound(o);
	if (o->unbind != NULL && !o->child_bound) {
		o->busy = TRUE;			/* the last thing it does */
		switch_to(o, FALSE, left);
		return;
	}
	if (o->qn > 0 && !o->suspended)
		serve(o);
}

/* ---- udi_x_display provider ops --------------------------------------------------------------- */

static void
channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_event(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	oled_t *o = oled_of(gcb->context);
	udi_x_display_bind_cb_t *cb = UDI_MCB(gcb, udi_x_display_bind_cb_t);

	new_cb->context = gcb->context;
	o->event = UDI_MCB(new_cb, udi_x_display_event_cb_t);
	o->state_lost = FALSE;			/* not this client's */
	cb->max_req = OLED_QUEUE;
	cb->n_ind = 1;
	cb->instance_flags = 0;
	cb->caps = UDI_X_DISPLAY_CAP_FLUSH_DATA;
	cb->formats = UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_XRGB8888) |
		      UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_RGB565);
	cb->fb_offset = 0;
	cb->fb_size = (udi_ubit32_t)o->w * o->h * 4;
	cb->fb_region = UDI_X_REGION_NONE;
	cb->max_width = o->w;
	cb->max_height = o->h;
	cb->pitch_align = 4;
	cb->vendor_id = cb->device_id = 0;	/* not a PCI device */
	cb->n_connectors = 1;
	cb->n_pipes = 1;
	cb->fb_regset = UDI_X_DISPLAY_NO_REGSET;
	cb->fb_flags = 0;
	cb->n_planes = 1;
	cb->reserved = 0;
	udi_x_display_bind_ack(cb, UDI_OK);
}

static void
bind_req(udi_x_display_bind_cb_t *cb)
{
	oled_t *o = oled_of(UDI_GCB(cb)->context);

	if (cb->fw_buf != NULL)			/* of no use here */
		udi_buf_free(cb->fw_buf);
	cb->fw_buf = NULL;
	if (cb->meta_version != UDI_X_DISPLAY_VERSION) {
		cb->meta_version = UDI_X_DISPLAY_VERSION;
		udi_x_display_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (!o->running || o->child_bound) {
		udi_x_display_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	o->child_bound = TRUE;
	udi_cb_alloc(got_event, UDI_GCB(cb), OLED_CB_EVENT, UDI_GCB(cb)->channel);
}

/* The picture stays until the driver itself is unbound. */
static void
unbind_req(udi_x_display_bind_cb_t *cb)
{
	oled_t *o = oled_of(UDI_GCB(cb)->context);
	udi_ubit8_t from = o->serving ? 1 : 0;

	o->child_unbind = cb;
	while (o->qn > from) {
		o->qn--;
		answer(o->q[o->qn], o->qk[o->qn], UDI_STAT_TERMINATED);
	}
	kick(o);
}

static void
connector_req(udi_x_display_conn_cb_t *cb)
{
	enqueue(UDI_GCB(cb)->context, UDI_GCB(cb), Q_CONN);
}

static void
modes_req(udi_x_display_modes_cb_t *cb)
{
	enqueue(UDI_GCB(cb)->context, UDI_GCB(cb), Q_MODES);
}

static void
modeset_req(udi_x_display_modeset_cb_t *cb)
{
	enqueue(UDI_GCB(cb)->context, UDI_GCB(cb), Q_MODESET);
}

static void
flip_req(udi_x_display_flip_cb_t *cb)
{
	enqueue(UDI_GCB(cb)->context, UDI_GCB(cb), Q_FLIP);
}

static void
flush_req(udi_x_display_flush_cb_t *cb)
{
	enqueue(UDI_GCB(cb)->context, UDI_GCB(cb), Q_FLUSH);
}

static void
ctrl_req(udi_x_display_ctrl_cb_t *cb)
{
	enqueue(UDI_GCB(cb)->context, UDI_GCB(cb), Q_CTRL);
}

static void
event_res(udi_x_display_event_cb_t *cb)
{
	oled_t *o = oled_of(UDI_GCB(cb)->context);

	o->event = cb;
	tell_state_lost(o);
	kick(o);
}

/* ---- management --------------------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	oled_t *o = oled_of(UDI_GCB(cb)->context);

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!o->running)
			break;
		cb->attr_valid_length = 0;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OLED_OPS);
		return;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:				/* the one child never changes */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	oled_t *o = oled_of(UDI_GCB(cb)->context);

	(void)parent_id;
	switch (op) {
	case UDI_DMGMT_SUSPEND:
	case UDI_DMGMT_RESUME:
		if (!o->running || o->pm_cb != NULL ||
		    (op == UDI_DMGMT_SUSPEND) == o->suspended)
			break;
		o->pm_cb = cb;
		o->pm_op = op;
		kick(o);			/* after the request being served */
		return;
	case UDI_DMGMT_UNBIND:
		if (!o->running) {		/* the bind failed */
			free_blocks(o);
			oled_release(UDI_GCB(cb)->context, cb);
			return;
		}
		o->running = FALSE;
		o->unbind = cb;
		kick(o);			/* after the client's unbind */
		return;
	default:
		break;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

udi_mgmt_ops_t oled_mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
udi_x_display_provider_ops_t oled_display_ops = {
	channel_event_ind, bind_req, unbind_req, connector_req, modes_req,
	modeset_req, flip_req, flush_req, ctrl_req, event_res
};
