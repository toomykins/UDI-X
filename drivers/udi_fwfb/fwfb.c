/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_fwfb/fwfb.c -- UDI display driver for a linear framebuffer that
 * firmware has set up, a udi_x_display provider. See PROVENANCE.md. One region,
 * strict C90.
 *
 * The parent is the platform bus. Its attributes describe the picture
 * (fwfb_desc.h), and register set 0 is the memory. There is no other hardware:
 * one mode, which is always on. The description comes from firmware, so it is
 * checked before the memory is mapped, and no more is mapped than the picture
 * needs.
 *
 * Requests are served one at a time in order. All but flushes with pixels end
 * at once. Those copy a piece at a time with one PIO transaction each, and stop
 * after the current piece when the client unbinds.
 *
 * XRGB8888 and RGB565 memory is what the metalanguage knows, so clients may map
 * it. For the other layouts the client sends XRGB8888 and the driver converts.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_X_PLATFORM_VERSION	0x091
#define UDI_X_DISPLAY_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_platform.h>
#include <udi_x_display.h>
#include "fwfb_desc.h"

#define META_BUS	1
#define META_DISP	2

#define OPS_BUS		1
#define OPS_DISP	2

#define CB_BUS_BIND	1
#define CB_DISP_EVENT	2

#define QUEUE		8		/* requests accepted at once */

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- one piece of a flush: rows of the same length ----------------------------- */

/* The start of rd->mem, for the trans lists */
enum { P_TO, P_COUNT, P_ROWS, P_STRIDE, P_ROW, N_PARAMS };
#define PIXELS		32		/* where the pixels start */
#define MEM_SIZE	UDI_MIN_ALLOC_LIMIT
#define PIECE		((MEM_SIZE - PIXELS) / 4)	/* pixels at a time */

/* Start labels: by the size of an access. A 24-bit pixel is three bytes. */
#define COPY32		0
#define COPY16		1
#define COPY8		2

#define B2		UDI_PIO_2BYTE
#define B4		UDI_PIO_4BYTE
#define R0		UDI_PIO_R0
#define R1		UDI_PIO_R1
#define R2		UDI_PIO_R2
#define R3		UDI_PIO_R3
#define R4		UDI_PIO_R4
#define R5		UDI_PIO_R5
#define R6		UDI_PIO_R6

#define PARAM(r, n) \
	{ UDI_PIO_LOAD_IMM + R0, B2, 4 * (n) }, \
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R0, B4, (r) }

/* R1 where in the framebuffer, R2 where in memory, R3 accesses in a row, R4 rows,
 * R5 stride, R6 bytes of a row */
#define COPY(loop, size) \
	PARAM(R1, P_TO), PARAM(R3, P_COUNT), PARAM(R4, P_ROWS), \
	PARAM(R5, P_STRIDE), PARAM(R6, P_ROW), \
	{ UDI_PIO_LOAD_IMM + R2, B2, PIXELS }, \
	{ UDI_PIO_LABEL, 0, (loop) }, \
	{ UDI_PIO_REP_OUT_IND, (size), \
	  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R2, 1, R1, 1, R3) }, \
	{ UDI_PIO_ADD + R1, B4, R5 }, \
	{ UDI_PIO_ADD + R2, B4, R6 }, \
	{ UDI_PIO_ADD_IMM + R4, B4, 0xFFFF }, \
	{ UDI_PIO_CSKIP + R4, B4, UDI_PIO_Z }, \
	{ UDI_PIO_BRANCH, 0, (loop) }, \
	{ UDI_PIO_END_IMM, B2, 0 }

static udi_pio_trans_t copy_list[] = {
	COPY(10, UDI_PIO_4BYTE),
	{ UDI_PIO_LABEL, 0, COPY16 },
	COPY(11, UDI_PIO_2BYTE),
	{ UDI_PIO_LABEL, 0, COPY8 },
	COPY(12, UDI_PIO_1BYTE)
};

/* ---- region data --------------------------------------------------------------- */

/* Kinds of client requests. */
enum { Q_CONN, Q_MODES, Q_MODESET, Q_FLIP, Q_FLUSH, Q_CTRL };

typedef struct {
	udi_init_context_t init_context;
	udi_channel_event_cb_t *bound_cb;	/* the bind in progress */
	udi_mgmt_cb_t	*unbind;
	udi_boolean_t	running;		/* bound, not yet unbinding */
	udi_boolean_t	was_running;		/* the bind has succeeded */

	udi_bus_bind_cb_t *bus;
	udi_dma_constraints_t constraints;
	udi_pio_handle_t fb;
	udi_ubit32_t	*mem;			/* parameters and pixels of a piece */

	/* the description */
	udi_ubit8_t	attr[8];
	udi_ubit8_t	n_attr;			/* the attribute being read */
	fwfb_desc_t	desc;
	fwfb_shape_t	shape;

	/* what the client sees */
	udi_ubit8_t	format, bpp;		/* bytes of its pixels */
	udi_boolean_t	native;			/* they are those of the memory */
	udi_ubit32_t	pitch;

	/* client requests: q[0] is being served if `serving' */
	udi_cb_t	*q[QUEUE];
	udi_ubit8_t	qk[QUEUE];
	udi_ubit8_t	qn;
	udi_boolean_t	serving;

	/* the flush being served: the next piece */
	udi_ubit8_t	rect;
	udi_ubit16_t	x, y;			/* in the rectangle */
	udi_ubit32_t	at;			/* in the buffer */

	udi_boolean_t	child_bound;
	udi_x_display_bind_cb_t *child_unbind;
	udi_x_display_event_cb_t *event;	/* NULL: the client has it */

	/* power management */
	udi_mgmt_cb_t	*pm_cb;
	udi_ubit8_t	pm_op;
	udi_boolean_t	suspended;
	udi_boolean_t	state_lost;		/* the client does not know yet */

	udi_ubit32_t	n_flushes, n_stopped;
} rdata_t;

static void kick(rdata_t *rd);

/* ---- client requests: queue ------------------------------------------------------ */

/* Return a request to the client. Buffers travel one way only. */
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
enqueue(rdata_t *rd, udi_cb_t *gcb, udi_ubit8_t kind)
{
	/* what an ack carries even if the request fails */
	if (kind == Q_CONN)
		UDI_MCB(gcb, udi_x_display_conn_cb_t)->edid_buf = NULL;
	else if (kind == Q_MODES)
		UDI_MCB(gcb, udi_x_display_modes_cb_t)->count = 0;
	if (!rd->child_bound || rd->child_unbind != NULL) {
		answer(gcb, kind, UDI_STAT_TERMINATED);
		return;
	}
	if (rd->qn == QUEUE) {
		answer(gcb, kind, UDI_STAT_BUSY);
		return;
	}
	rd->q[rd->qn] = gcb;
	rd->qk[rd->qn++] = kind;
	kick(rd);
}

static void
served(rdata_t *rd, udi_status_t st)
{
	udi_cb_t *gcb = rd->q[0];
	udi_ubit8_t kind = rd->qk[0], i;

	rd->qn--;
	for (i = 0; i < rd->qn; i++) {
		rd->q[i] = rd->q[i + 1];
		rd->qk[i] = rd->qk[i + 1];
	}
	rd->serving = FALSE;
	answer(gcb, kind, st);
	kick(rd);
}

/* ---- client requests: all but flushes ---------------------------------------------- */

static void
serve_connector(rdata_t *rd, udi_x_display_conn_cb_t *cb)
{
	if (cb->connector != 0) {
		served(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	cb->type = UDI_X_DISPLAY_CONN_UNKNOWN;
	cb->status = UDI_X_DISPLAY_CONNECTED;	/* firmware chose it to be seen */
	cb->flags = UDI_X_DISPLAY_CONN_ACTIVE;
	cb->pipe_mask = 1;
	cb->n_modes = 1;
	cb->width_mm = cb->height_mm = 0;
	cb->backlight_max = cb->backlight = 0;
	cb->epoch = 1;
	cb->sink_id = 0;
	cb->link_status = UDI_X_DISPLAY_LINK_GOOD;
	cb->subpixel = UDI_X_DISPLAY_SUBPIXEL_UNKNOWN;
	cb->orientation = UDI_X_DISPLAY_ORIENT_UNKNOWN;
	served(rd, UDI_OK);
}

/* The one mode. Its timing is unknown: here are the smallest sync pulses that make a
 * well-formed one, and no clock. */
static void
serve_modes(rdata_t *rd, udi_x_display_modes_cb_t *cb)
{
	udi_x_display_mode_t *m = &cb->mode[0];

	cb->total = 1;
	if (cb->connector != 0) {
		served(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->start == 0) {
		udi_memset(m, 0, sizeof *m);
		m->hdisplay = (udi_ubit16_t)rd->desc.width;
		m->hsync_start = (udi_ubit16_t)(m->hdisplay + 1);
		m->hsync_end = m->htotal = (udi_ubit16_t)(m->hdisplay + 2);
		m->vdisplay = (udi_ubit16_t)rd->desc.height;
		m->vsync_start = (udi_ubit16_t)(m->vdisplay + 1);
		m->vsync_end = m->vtotal = (udi_ubit16_t)(m->vdisplay + 2);
		m->flags = UDI_X_DISPLAY_MODE_PREFERRED;
		cb->count = 1;
	}
	served(rd, UDI_OK);
}

/* The mode is on already, and the picture stays as it is. */
static void
serve_modeset(rdata_t *rd, udi_x_display_modeset_cb_t *cb)
{
	udi_status_t st = UDI_OK;

	if (cb->connector != 0 || (cb->flags & ~UDI_X_DISPLAY_MODESET_OFF))
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if ((cb->flags & UDI_X_DISPLAY_MODESET_OFF) || cb->format != rd->format ||
		 cb->width != rd->desc.width || cb->height != rd->desc.height ||
		 cb->mode.hdisplay != cb->width || cb->mode.vdisplay != cb->height ||
		 (cb->pitch != 0 && cb->pitch != rd->pitch))
		st = UDI_STAT_NOT_SUPPORTED;
	else if (cb->fb_offset != 0)
		st = UDI_STAT_INVALID_STATE;	/* there is room for one picture */
	else {
		cb->pitch = rd->pitch;
		cb->pipe = 0;
	}
	served(rd, st);
}

static void
serve_flip(rdata_t *rd, udi_x_display_flip_cb_t *cb)
{
	served(rd, cb->connector != 0 || (cb->flags & ~UDI_X_DISPLAY_FLIP_ASYNC) ?
	       UDI_STAT_NOT_UNDERSTOOD : UDI_STAT_NOT_SUPPORTED);
}

static void
serve_ctrl(rdata_t *rd, udi_x_display_ctrl_cb_t *cb)
{
	/* no DPMS, backlight or vblank: these need the GPU's registers */
	served(rd, cb->connector != 0 ||
	       (cb->op == UDI_X_DISPLAY_CTRL_DPMS && cb->value > 3) ?
	       UDI_STAT_NOT_UNDERSTOOD : UDI_STAT_NOT_SUPPORTED);
}

/* ---- client requests: flush ---------------------------------------------------------- */

/* n XRGB8888 pixels to those of the memory. In place, as they never get longer.
 * The unused byte is set, in case the hardware takes it for opacity. */
static void
convert(rdata_t *rd, udi_ubit8_t *p, udi_ubit32_t n)
{
	udi_ubit8_t *to = p, r, b;
	udi_boolean_t red_first = rd->shape.layout == FWFB_RGBX ||
				  rd->shape.layout == FWFB_RGB;

	for (; n != 0; n--, p += 4) {
		r = p[2];
		b = p[0];
		to[1] = p[1];
		to[0] = red_first ? r : b;
		to[2] = red_first ? b : r;
		if (rd->shape.bytes == 4)
			to[3] = 0xFF;
		to += rd->shape.bytes;
	}
}

static void piece_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result);

/* Copy the next piece: rows of a rectangle, or a part of one that is too long. */
static void
next_piece(rdata_t *rd)
{
	udi_x_display_flush_cb_t *cb = UDI_MCB(rd->q[0], udi_x_display_flush_cb_t);
	udi_x_display_rect_t *r = &cb->rect[rd->rect];
	udi_ubit32_t w, h = 1, bytes = rd->shape.bytes;
	udi_ubit8_t *pixels = (udi_ubit8_t *)rd->mem + PIXELS;

	if (rd->child_unbind != NULL) {
		rd->n_stopped++;
		served(rd, UDI_STAT_TERMINATED);
		return;
	}
	if (rd->rect == cb->n_rects) {
		rd->n_flushes++;
		served(rd, UDI_OK);
		return;
	}
	w = (udi_ubit32_t)r->w - rd->x;
	if (w > PIECE)
		w = PIECE;
	else if (rd->x == 0) {
		h = PIECE / w;
		if (h > (udi_ubit32_t)r->h - rd->y)
			h = (udi_ubit32_t)r->h - rd->y;
	}
	udi_buf_read(cb->data_buf, rd->at, w * h * rd->bpp, pixels);
	rd->at += w * h * rd->bpp;
	if (!rd->native)
		convert(rd, pixels, w * h);
	rd->mem[P_TO] = ((udi_ubit32_t)r->y + rd->y) * rd->desc.stride +
			((udi_ubit32_t)r->x + rd->x) * bytes;
	rd->mem[P_COUNT] = bytes == 3 ? w * 3 : w;
	rd->mem[P_ROWS] = h;
	rd->mem[P_STRIDE] = rd->desc.stride;
	rd->mem[P_ROW] = w * bytes;
	/* the piece after this one */
	rd->x = (udi_ubit16_t)(rd->x + w);
	if (rd->x == r->w) {
		rd->x = 0;
		rd->y = (udi_ubit16_t)(rd->y + h);
	}
	if (rd->y == r->h) {
		rd->y = 0;
		rd->rect++;
	}
	udi_pio_trans(piece_done, UDI_GCB(rd->bus), rd->fb,
		      (udi_index_t)(bytes == 4 ? COPY32 : bytes == 2 ? COPY16 : COPY8),
		      NULL, rd->mem);
}

static void
piece_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	(void)result;
	if (st != UDI_OK)
		served(rd, UDI_STAT_HW_PROBLEM);
	else
		next_piece(rd);
}

static void
serve_flush(rdata_t *rd, udi_x_display_flush_cb_t *cb)
{
	udi_ubit32_t left, n;
	udi_x_display_rect_t *r;
	int i;

	if (cb->connector != 0 || cb->n_rects == 0 ||
	    cb->n_rects > UDI_X_DISPLAY_MAX_RECTS) {
		served(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	left = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	for (i = 0; i < cb->n_rects; i++) {
		r = &cb->rect[i];
		if (r->w == 0 || r->h == 0 ||
		    (udi_ubit32_t)r->x + r->w > rd->desc.width ||
		    (udi_ubit32_t)r->y + r->h > rd->desc.height) {
			served(rd, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		if (cb->data_buf == NULL)
			continue;
		n = (udi_ubit32_t)r->w * r->h;
		/* the pixels of three bytes make four times n too large for 32 bits */
		if (n > left / rd->bpp) {
			served(rd, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		left -= n * rd->bpp;
	}
	if (cb->data_buf == NULL) {
		/* The client drew in the memory itself, if that was possible. */
		served(rd, rd->native ? UDI_OK : UDI_STAT_NOT_SUPPORTED);
		return;
	}
	rd->rect = 0;
	rd->x = rd->y = 0;
	rd->at = 0;
	next_piece(rd);
}

/* ---- power management ------------------------------------------------------------------ */

/* Nobody can say whether the picture has survived a suspend. So the client hears
 * that it has not, as soon as the event is here. */
static void
tell_state_lost(rdata_t *rd)
{
	udi_x_display_event_cb_t *ev = rd->event;

	if (!rd->state_lost || !rd->child_bound || rd->child_unbind != NULL || ev == NULL)
		return;
	rd->state_lost = FALSE;
	rd->event = NULL;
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

/* While suspended the driver leaves the memory alone. It cannot switch the screen
 * off. */
static void
power(rdata_t *rd)
{
	udi_mgmt_cb_t *cb = rd->pm_cb;

	rd->pm_cb = NULL;
	rd->suspended = rd->pm_op == UDI_DMGMT_SUSPEND;
	if (!rd->suspended) {
		rd->state_lost = rd->child_bound;
		tell_state_lost(rd);
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

/* ---- scheduling -------------------------------------------------------------------------- */

static void
serve(rdata_t *rd)
{
	udi_cb_t *gcb = rd->q[0];

	rd->serving = TRUE;
	switch (rd->qk[0]) {
	case Q_CONN:
		serve_connector(rd, UDI_MCB(gcb, udi_x_display_conn_cb_t));
		break;
	case Q_MODES:
		serve_modes(rd, UDI_MCB(gcb, udi_x_display_modes_cb_t));
		break;
	case Q_MODESET:
		serve_modeset(rd, UDI_MCB(gcb, udi_x_display_modeset_cb_t));
		break;
	case Q_FLIP:
		serve_flip(rd, UDI_MCB(gcb, udi_x_display_flip_cb_t));
		break;
	case Q_FLUSH:
		serve_flush(rd, UDI_MCB(gcb, udi_x_display_flush_cb_t));
		break;
	default:
		serve_ctrl(rd, UDI_MCB(gcb, udi_x_display_ctrl_cb_t));
		break;
	}
}

/* unbind_ack, once every request and the event are back where they belong */
static void
child_unbound(rdata_t *rd)
{
	udi_x_display_bind_cb_t *cb = rd->child_unbind;

	if (rd->event == NULL)
		return;				/* event_res comes here again */
	udi_cb_free(UDI_GCB(rd->event));
	rd->event = NULL;
	rd->child_unbind = NULL;
	rd->child_bound = FALSE;
	udi_x_display_unbind_ack(cb);
}

/* The last thing that the driver does. With the mapping goes every way to the
 * memory, and that before the management agent hears that the driver is gone. */
static void
leave(rdata_t *rd)
{
	udi_pio_unmap(rd->fb);
	rd->fb = UDI_NULL_PIO_HANDLE;
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	rd->mem = NULL;
	udi_bus_unbind_req(rd->bus);
}

/* Nothing runs: start what comes next. */
static void
kick(rdata_t *rd)
{
	if (rd->serving)
		return;
	if (rd->pm_cb != NULL)
		power(rd);
	if (rd->child_unbind != NULL)
		child_unbound(rd);
	if (rd->unbind != NULL && !rd->child_bound) {
		leave(rd);
		return;
	}
	if (rd->qn > 0 && !rd->suspended)
		serve(rd);
}

/* ---- udi_x_display provider ops ------------------------------------------------------------ */

static void
disp_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_event(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_x_display_bind_cb_t *cb = UDI_MCB(gcb, udi_x_display_bind_cb_t);

	new_cb->context = rd;
	rd->event = UDI_MCB(new_cb, udi_x_display_event_cb_t);
	rd->state_lost = FALSE;			/* not this client's */
	cb->max_req = QUEUE;
	cb->n_ind = 1;
	cb->instance_flags = 0;
	cb->caps = UDI_X_DISPLAY_CAP_FLUSH_DATA;
	cb->formats = UDI_X_DISPLAY_FMT_MASK(rd->format);
	cb->fb_offset = 0;
	cb->fb_size = rd->shape.used;
	cb->fb_region = UDI_X_REGION_NONE;
	cb->max_width = (udi_ubit16_t)rd->desc.width;
	cb->max_height = (udi_ubit16_t)rd->desc.height;
	/* A client that rounds its lines up to this gets the only pitch there is. */
	cb->pitch_align = rd->pitch <= 0xFFFF ? (udi_ubit16_t)rd->pitch : rd->bpp;
	cb->vendor_id = cb->device_id = 0;	/* the driver does not look */
	cb->n_connectors = 1;
	cb->n_pipes = 1;
	cb->fb_regset = UDI_X_DISPLAY_NO_REGSET;
	cb->fb_flags = 0;
	cb->n_planes = 1;
	cb->reserved = 0;
	if (rd->native) {
		cb->caps |= UDI_X_DISPLAY_CAP_FB_MAPPABLE;
		cb->fb_regset = FWFB_REGSET;
		cb->fb_flags = UDI_X_DISPLAY_FB_WC;
	}
	udi_x_display_bind_ack(cb, UDI_OK);
}

static void
disp_bind_req(udi_x_display_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	/* No firmware table is of use here. The ack carries none. */
	if (cb->fw_buf != NULL)
		udi_buf_free(cb->fw_buf);
	cb->fw_buf = NULL;
	if (cb->meta_version != UDI_X_DISPLAY_VERSION) {
		cb->meta_version = UDI_X_DISPLAY_VERSION;
		udi_x_display_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (!rd->running || rd->child_bound) {
		udi_x_display_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	udi_cb_alloc(got_event, UDI_GCB(cb), CB_DISP_EVENT, UDI_GCB(cb)->channel);
}

/* The picture stays, for whoever shows something next. */
static void
disp_unbind_req(udi_x_display_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit8_t from = rd->serving ? 1 : 0;

	rd->child_unbind = cb;
	while (rd->qn > from) {
		rd->qn--;
		answer(rd->q[rd->qn], rd->qk[rd->qn], UDI_STAT_TERMINATED);
	}
	kick(rd);
}

static void
disp_connector_req(udi_x_display_conn_cb_t *cb)
{
	enqueue(UDI_GCB(cb)->context, UDI_GCB(cb), Q_CONN);
}

static void
disp_modes_req(udi_x_display_modes_cb_t *cb)
{
	enqueue(UDI_GCB(cb)->context, UDI_GCB(cb), Q_MODES);
}

static void
disp_modeset_req(udi_x_display_modeset_cb_t *cb)
{
	enqueue(UDI_GCB(cb)->context, UDI_GCB(cb), Q_MODESET);
}

static void
disp_flip_req(udi_x_display_flip_cb_t *cb)
{
	enqueue(UDI_GCB(cb)->context, UDI_GCB(cb), Q_FLIP);
}

static void
disp_flush_req(udi_x_display_flush_cb_t *cb)
{
	enqueue(UDI_GCB(cb)->context, UDI_GCB(cb), Q_FLUSH);
}

static void
disp_ctrl_req(udi_x_display_ctrl_cb_t *cb)
{
	enqueue(UDI_GCB(cb)->context, UDI_GCB(cb), Q_CTRL);
}

static void
disp_event_res(udi_x_display_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	rd->event = cb;
	tell_state_lost(rd);
	kick(rd);
}

/* ---- bind, in the order of the functions ------------------------------------------------------ */

static void
bind_done(rdata_t *rd, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
refuse(rdata_t *rd, const char *problem, udi_status_t st)
{
	udi_debug_printf("udi_fwfb: refused: %s\n", problem);
	bind_done(rd, st);
}

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->fb = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;
	static const char *const layouts[] = { "BGRX", "RGBX", "BGR", "RGB", "RGB565" };

	if (mem == NULL) {
		refuse(rd, "out of memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->mem = mem;
	rd->running = rd->was_running = TRUE;
	udi_debug_printf("udi_fwfb: %ux%u %s, %u bytes from line to line, %u of %u bytes\n",
			 (unsigned)rd->desc.width, (unsigned)rd->desc.height,
			 layouts[rd->shape.layout], (unsigned)rd->desc.stride,
			 (unsigned)rd->shape.used, (unsigned)rd->desc.size);
	bind_done(rd, UDI_OK);
}

static void
got_fb(udi_cb_t *gcb, udi_pio_handle_t handle)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(handle, udi_pio_handle_t)) {
		refuse(rd, "the memory cannot be mapped", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->fb = handle;
	udi_mem_alloc(got_mem, gcb, MEM_SIZE, UDI_MEM_MOVABLE);
}

/* Every attribute is there. */
static void
described(rdata_t *rd)
{
	const char *problem = fwfb_check(&rd->desc, &rd->shape);
	udi_ubit32_t one = 1;

	if (problem != NULL) {
		udi_debug_printf("udi_fwfb: %ux%u, %u bits, stride %u, masks %x %x %x, %u bytes at %08x%08x\n",
				 (unsigned)rd->desc.width, (unsigned)rd->desc.height,
				 (unsigned)rd->desc.bpp, (unsigned)rd->desc.stride,
				 (unsigned)rd->desc.red, (unsigned)rd->desc.green,
				 (unsigned)rd->desc.blue, (unsigned)rd->desc.size,
				 (unsigned)rd->desc.base_hi, (unsigned)rd->desc.base_lo);
		refuse(rd, problem, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->native = rd->shape.layout == FWFB_BGRX || rd->shape.layout == FWFB_RGB565;
	rd->format = rd->shape.layout == FWFB_RGB565 ? UDI_X_DISPLAY_FMT_RGB565 :
		     UDI_X_DISPLAY_FMT_XRGB8888;
	rd->bpp = rd->shape.layout == FWFB_RGB565 ? 2 : 4;
	rd->pitch = rd->native ? rd->desc.stride : rd->desc.width * rd->bpp;
	/* The pixels are bytes in the order of the memory. With the processor's own
	 * byte order none are swapped on the way. The mapping ends with the
	 * picture, so the environment stops an access behind it too. */
	udi_pio_map(got_fb, UDI_GCB(rd->bus), FWFB_REGSET, 0, rd->shape.used, copy_list,
		    NELEM(copy_list), UDI_PIO_MERGING_OK |
		    (*(const udi_ubit8_t *)&one != 0 ? UDI_PIO_LITTLE_ENDIAN :
		     UDI_PIO_BIG_ENDIAN), 0, 0);
}

/* The attributes in the order in which they are read. The bus need not tell the
 * address, which only allows one more check. */
static const char *const attrs[] = {
	"plat_reg0_size", FWFB_A_WIDTH, FWFB_A_HEIGHT, FWFB_A_STRIDE, FWFB_A_BPP, FWFB_A_RED,
	FWFB_A_GREEN, FWFB_A_BLUE, "plat_reg0_base"
};

static udi_ubit32_t
le32(const udi_ubit8_t *b)
{
	return (udi_ubit32_t)b[3] << 24 | (udi_ubit32_t)b[2] << 16 |
	       (udi_ubit32_t)b[1] << 8 | (udi_ubit32_t)b[0];
}

static void
got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	fwfb_desc_t *d = &rd->desc;
	udi_ubit32_t v = 0;

	if (rd->n_attr == NELEM(attrs) - 1) {
		d->have_base = type == UDI_ATTR_ARRAY8 && length == 8;
		d->base_lo = d->have_base ? le32(rd->attr) : 0;
		d->base_hi = d->have_base ? le32(rd->attr + 4) : 0;
		described(rd);
		return;
	}
	if (type != UDI_ATTR_UBIT32 || length != 4) {
		udi_debug_printf("udi_fwfb: no number %s\n", attrs[rd->n_attr]);
		refuse(rd, "the description is incomplete", UDI_STAT_CANNOT_BIND);
		return;
	}
	v = UDI_ATTR32_GET(rd->attr);
	switch (rd->n_attr) {
	case 0: d->size = v; break;
	case 1: d->width = v; break;
	case 2: d->height = v; break;
	case 3: d->stride = v; break;
	case 4: d->bpp = v; break;
	case 5: d->red = v; break;
	case 6: d->green = v; break;
	default: d->blue = v; break;
	}
	rd->n_attr++;
	udi_instance_attr_get(got_attr, gcb, attrs[rd->n_attr], 0, rd->attr, sizeof rd->attr);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		refuse(rd, "the bus does not bind", st);
		return;
	}
	rd->bus = cb;
	rd->constraints = constraints;
	rd->n_attr = 0;
	udi_instance_attr_get(got_attr, UDI_GCB(cb), attrs[0], 0, rd->attr, sizeof rd->attr);
}

/* ---- unbind ---------------------------------------------------------------------------------------- */

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	udi_dma_constraints_free(rd->constraints);
	udi_cb_free(UDI_GCB(cb));
	rd->bus = NULL;
	rd->unbind = NULL;
	if (rd->was_running)
		udi_debug_printf("udi_fwfb: unbound after %u flushes, %u stopped\n",
				 (unsigned)rd->n_flushes, (unsigned)rd->n_stopped);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	(void)cb;
	(void)st;
	udi_assert(FALSE);			/* there is no interrupt */
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	(void)cb;
	udi_assert(FALSE);
}

/* ---- management -------------------------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->running)
			break;
		cb->attr_valid_length = 0;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_DISP);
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
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	switch (op) {
	case UDI_DMGMT_SUSPEND:
	case UDI_DMGMT_RESUME:
		if (!rd->running || rd->pm_cb != NULL ||
		    (op == UDI_DMGMT_SUSPEND) == rd->suspended)
			break;
		rd->pm_cb = cb;
		rd->pm_op = op;
		kick(rd);			/* after the request being served */
		return;
	case UDI_DMGMT_UNBIND:
		if (rd->bus == NULL || rd->unbind != NULL)
			break;
		rd->unbind = cb;
		rd->running = FALSE;
		kick(rd);			/* after the client's unbind */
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

/* ---- init tables -------------------------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};
static udi_x_display_provider_ops_t disp_ops = {
	disp_channel_event_ind, disp_bind_req, disp_unbind_req, disp_connector_req,
	disp_modes_req, disp_modeset_req, disp_flip_req, disp_flush_req,
	disp_ctrl_req, disp_event_res
};

static const udi_ubit8_t op_flags[10] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 0, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_DISP, META_DISP, UDI_X_DISPLAY_PROVIDER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&disp_ops, op_flags },
	{ 0, 0, 0, 0, NULL, NULL }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_DISP_EVENT, META_DISP, UDI_X_DISPLAY_EVENT_CB_NUM, 0, 0, NULL },
	{ 0, 0, 0, 0, 0, NULL }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
