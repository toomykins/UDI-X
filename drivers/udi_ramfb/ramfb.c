/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_ramfb/ramfb.c -- UDI display driver for QEMU's ramfb, a
 * udi_x_display provider. See PROVENANCE.md. One region, strict C90.
 *
 * The device has no registers. It shows a picture in the guest's memory, and
 * the fw_cfg file etc/ramfb says where that is and what it looks like. So this
 * is a client of drivers/udi_fwcfg, which does the writing. The memory is
 * allocated at bind, in one piece. It is not in a register set, so a client
 * cannot map it: pixels come with flush_req and are copied. A client may show
 * any part of the memory.
 *
 * The device ignores a picture that it does not like and says nothing. The
 * driver therefore checks everything itself before it writes.
 *
 * The device cannot be switched off either. What is dark here is a black
 * picture of the smallest size that the device takes, at the end of the memory.
 *
 * Requests are served one at a time in order. All but modesets, flips and DPMS,
 * which write to the file, end at once.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_DISPLAY_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_display.h>
#include <udi_x_display_edid.h>
#include "../udi_fwcfg/fwcfg_gio.h"

#define META_GIO	1
#define META_DISP	2

#define OPS_GIO		1
#define OPS_DISP	2

#define CB_GIO_BIND	1
#define CB_GIO_XFER	2
#define CB_DISP_EVENT	3

/* ---- the file -------------------------------------------------------------- */

#define FILE_NAME	"etc/ramfb"

/* The picture. All numbers are big-endian. */
#define PIC_ADDR	0		/* 64 bits */
#define PIC_FOURCC	8
#define PIC_FLAGS	12		/* 0 */
#define PIC_WIDTH	16
#define PIC_HEIGHT	20
#define PIC_STRIDE	24
#define PIC_SIZE	28

#define FOURCC_XR24	0x34325258UL	/* DRM_FORMAT_XRGB8888 */

/* what QEMU 8.2.2 accepts */
#define MIN_SIDE	16
#define MAX_WIDTH	16000
#define MAX_HEIGHT	12000
/* QEMU gives the stride to pixman, which wants whole 32-bit words. */
#define PITCH_ALIGN	4

/* ---- memory ------------------------------------------------------------------ */

#define BPP		4
#define BLOCK		4096
#define FB_BLOCKS	2048
#define FB_SIZE		((udi_ubit32_t)FB_BLOCKS * BLOCK)	/* 1920x1080, or 1024x768 twice */
#define BLACK		FB_SIZE		/* the dark picture, in a block of its own */

#define QUEUE		8		/* requests accepted at once */
#define MAX_MODES	UDI_X_DMT_N

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- region data --------------------------------------------------------------- */

/* Kinds of client requests. */
enum { Q_CONN, Q_MODES, Q_MODESET, Q_FLIP, Q_FLUSH, Q_CTRL };

struct rdata;
typedef void step_t(struct rdata *rd, udi_status_t st);

typedef struct {
	udi_ubit16_t	w, h;
	udi_ubit32_t	pitch, off;
} picture_t;

typedef struct rdata {
	udi_init_context_t init_context;
	udi_channel_event_cb_t *bound_cb;	/* the bind in progress */
	udi_mgmt_cb_t	*unbind;
	udi_boolean_t	running;		/* bound, not yet unbinding */

	/* fw_cfg */
	udi_gio_bind_cb_t *parent;
	udi_gio_xfer_cb_t *xfer;		/* NULL while udi_fwcfg has it */
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	step_t		*io_done;
	udi_ubit32_t	io_len;
	udi_ubit8_t	io[FWCFG_ENTRY_SIZE];
	udi_ubit32_t	key;			/* of the file */
	udi_ubit8_t	found[PIC_SIZE];	/* the firmware's picture */
	udi_boolean_t	have_found;
	udi_boolean_t	ours;			/* the device may show our memory */
	udi_boolean_t	were_ours;		/* the same before the last write */

	/* the picture's memory */
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_dma_handle_t dmah;
	udi_ubit8_t	*fb;			/* NULL: none */
	udi_ubit32_t	bus;

	/* what is on the screen, or was before DPMS switched it off */
	udi_boolean_t	lit, dpms_off;
	picture_t	now;
	picture_t	next;			/* for the request being served */

	udi_x_display_mode_t mode[MAX_MODES];
	udi_ubit16_t	n_modes;

	/* client requests: q[0] is being served if `serving' */
	udi_cb_t	*q[QUEUE];
	udi_ubit8_t	qk[QUEUE];
	udi_ubit8_t	qn;
	udi_boolean_t	serving;

	udi_boolean_t	child_bound;
	udi_x_display_bind_cb_t *child_unbind;
	udi_x_display_event_cb_t *event;	/* NULL: the client has it */

	/* power management */
	udi_mgmt_cb_t	*pm_cb;
	udi_ubit8_t	pm_op;
	udi_boolean_t	busy;			/* with that, or with leaving */
	udi_boolean_t	suspended;
	udi_boolean_t	state_lost;		/* the client does not know yet */

	udi_ubit32_t	n_writes, n_flushes;
} rdata_t;

static void kick(rdata_t *rd);

/* ---- access to fw_cfg ------------------------------------------------------------ */

static void
io_send(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;
	udi_gio_xfer_cb_t *cb = rd->xfer;

	rd->xfer = NULL;
	cb->data_buf = buf;
	udi_gio_xfer_req(cb);
}

/* One operation with len bytes of rd->io. What it reads is there when done is
 * called. udi_fwcfg answers in any case, so there is no timer here. */
static void
io(rdata_t *rd, udi_gio_op_t op, udi_ubit32_t len, step_t *done)
{
	udi_gio_rw_params_t *params = rd->xfer->tr_params;

	rd->xfer->op = op;
	params->offset_lo = 0;
	params->offset_hi = rd->key;
	rd->io_len = len;
	rd->io_done = done;
	UDI_BUF_ALLOC(io_send, UDI_GCB(rd->xfer), rd->io, len, rd->path);
}

static void
io_ended(udi_gio_xfer_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_buf_t *buf = cb->data_buf;

	cb->data_buf = NULL;
	rd->xfer = cb;
	if (st == UDI_OK && (cb->op & UDI_GIO_DIR_READ)) {
		if (buf != NULL && buf->buf_size == rd->io_len)
			udi_buf_read(buf, 0, rd->io_len, rd->io);
		else
			st = UDI_STAT_HW_PROBLEM;
	}
	if (buf != NULL)
		udi_buf_free(buf);
	rd->io_done(rd, st);
}

static void
gio_xfer_ack(udi_gio_xfer_cb_t *cb)
{
	io_ended(cb, UDI_OK);
}

static void
gio_xfer_nak(udi_gio_xfer_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_debug_printf("udi_ramfb: fw_cfg refused with status %x\n", (unsigned)st);
	if (st == UDI_STAT_DATA_ERROR)		/* it has not written anything */
		rd->ours = rd->were_ours;
	/* the display's client knows nothing of files */
	io_ended(cb, UDI_STAT_HW_PROBLEM);
}

static udi_ubit32_t
le32(const udi_ubit8_t *b)
{
	return (udi_ubit32_t)b[3] << 24 | (udi_ubit32_t)b[2] << 16 |
	       (udi_ubit32_t)b[1] << 8 | (udi_ubit32_t)b[0];
}

static udi_ubit32_t
be32(const udi_ubit8_t *b)
{
	return (udi_ubit32_t)b[0] << 24 | (udi_ubit32_t)b[1] << 16 |
	       (udi_ubit32_t)b[2] << 8 | (udi_ubit32_t)b[3];
}

static void
put_be32(udi_ubit8_t *b, udi_ubit32_t v)
{
	b[0] = (udi_ubit8_t)(v >> 24 & 0xFF);
	b[1] = (udi_ubit8_t)(v >> 16 & 0xFF);
	b[2] = (udi_ubit8_t)(v >> 8 & 0xFF);
	b[3] = (udi_ubit8_t)(v & 0xFF);
}

/* ---- pictures ----------------------------------------------------------------------- */

/* Have the device show this part of our memory. */
static void
show(rdata_t *rd, const picture_t *p, step_t *done)
{
	udi_dma_mem_barrier(rd->dmah);
	put_be32(rd->io + PIC_ADDR, 0);
	put_be32(rd->io + PIC_ADDR + 4, rd->bus + p->off);
	put_be32(rd->io + PIC_FOURCC, FOURCC_XR24);
	put_be32(rd->io + PIC_FLAGS, 0);
	put_be32(rd->io + PIC_WIDTH, p->w);
	put_be32(rd->io + PIC_HEIGHT, p->h);
	put_be32(rd->io + PIC_STRIDE, p->pitch);
	rd->were_ours = rd->ours;
	rd->ours = TRUE;
	rd->n_writes++;
	io(rd, UDI_GIO_OP_WRITE, PIC_SIZE, done);
}

static void
show_black(rdata_t *rd, step_t *done)
{
	static const picture_t black = { MIN_SIDE, MIN_SIDE, MIN_SIDE * BPP, BLACK };

	show(rd, &black, done);
}

/* Is all of the picture inside our memory, and its start where a pixel can be? */
static udi_boolean_t
fits(const picture_t *p)
{
	udi_ubit32_t line = (udi_ubit32_t)p->w * BPP, room;

	if (p->off % BPP != 0 || p->pitch % PITCH_ALIGN != 0 || p->pitch < line ||
	    p->off > FB_SIZE || FB_SIZE - p->off < line)
		return FALSE;
	room = FB_SIZE - p->off - line;		/* for the starts of the other lines */
	return p->pitch <= room / (p->h - 1U);
}

static void
list_modes(rdata_t *rd)
{
	const udi_x_display_mode_t *first = udi_x_dmt_find(1024, 768);
	int i, n = 1;

	/* The header's functions for an EDID, which this device has not. */
	(void)udi_x_edid_valid;
	(void)udi_x_edid_modes;
	rd->mode[0] = *first;
	rd->mode[0].flags |= UDI_X_DISPLAY_MODE_PREFERRED;
	for (i = 0; i < UDI_X_DMT_N; i++)
		if ((udi_ubit32_t)udi_x_dmt[i].hdisplay * udi_x_dmt[i].vdisplay <=
		    FB_SIZE / BPP)
			n = udi_x_mode_add(rd->mode, n, MAX_MODES, &udi_x_dmt[i]);
	rd->n_modes = (udi_ubit16_t)n;
}

/* ---- client requests: queue ------------------------------------------------------------ */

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

/* ---- client requests --------------------------------------------------------------------- */

static void
serve_connector(rdata_t *rd, udi_x_display_conn_cb_t *cb)
{
	if (cb->connector != 0) {
		served(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	cb->type = UDI_X_DISPLAY_CONN_VIRTUAL;
	cb->status = UDI_X_DISPLAY_CONNECTED;
	cb->flags = rd->lit && !rd->dpms_off ? UDI_X_DISPLAY_CONN_ACTIVE : 0;
	cb->pipe_mask = 1;
	cb->n_modes = rd->n_modes;
	cb->width_mm = cb->height_mm = 0;
	cb->backlight_max = cb->backlight = 0;
	cb->epoch = 1;
	cb->sink_id = 0;
	cb->link_status = UDI_X_DISPLAY_LINK_GOOD;
	cb->subpixel = UDI_X_DISPLAY_SUBPIXEL_UNKNOWN;
	cb->orientation = UDI_X_DISPLAY_ORIENT_NORMAL;
	served(rd, UDI_OK);
}

static void
serve_modes(rdata_t *rd, udi_x_display_modes_cb_t *cb)
{
	udi_ubit32_t i;

	cb->total = rd->n_modes;
	if (cb->connector != 0) {
		served(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	for (i = cb->start; i < rd->n_modes && cb->count < UDI_X_DISPLAY_MODES_PER_CB;
	     i++)
		cb->mode[cb->count++] = rd->mode[i];
	served(rd, UDI_OK);
}

static void
modeset_done(rdata_t *rd, udi_status_t st)
{
	udi_x_display_modeset_cb_t *cb = UDI_MCB(rd->q[0], udi_x_display_modeset_cb_t);

	/* The device may show either picture after a failure. A client that tries
	 * again gets a defined one. */
	rd->lit = st == UDI_OK && !(cb->flags & UDI_X_DISPLAY_MODESET_OFF);
	rd->dpms_off = FALSE;
	if (rd->lit) {
		rd->now = rd->next;
		cb->pitch = rd->now.pitch;
		cb->pipe = 0;
	}
	served(rd, st);
}

static void
serve_modeset(rdata_t *rd, udi_x_display_modeset_cb_t *cb)
{
	const udi_x_display_mode_t *m = &cb->mode;
	picture_t *p = &rd->next;
	udi_ubit32_t y;

	if (cb->connector != 0 || (cb->flags & ~UDI_X_DISPLAY_MODESET_OFF)) {
		served(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->flags & UDI_X_DISPLAY_MODESET_OFF) {
		if (rd->lit)
			show_black(rd, modeset_done);
		else
			modeset_done(rd, UDI_OK);
		return;
	}
	if (cb->format != UDI_X_DISPLAY_FMT_XRGB8888 || cb->width != m->hdisplay ||
	    cb->height != m->vdisplay || cb->width < MIN_SIDE || cb->width > MAX_WIDTH ||
	    cb->height < MIN_SIDE || cb->height > MAX_HEIGHT) {
		served(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	p->w = cb->width;
	p->h = cb->height;
	p->pitch = cb->pitch != 0 ? cb->pitch : (udi_ubit32_t)p->w * BPP;
	p->off = cb->fb_offset;
	if (!fits(p)) {
		served(rd, UDI_STAT_INVALID_STATE);
		return;
	}
	/* The client cannot reach the memory before, and what an earlier mode
	 * left there makes no sense. */
	for (y = 0; y < p->h; y++)
		udi_memset(rd->fb + p->off + y * p->pitch, 0, (udi_size_t)p->w * BPP);
	show(rd, p, modeset_done);
}

static void
flip_done(rdata_t *rd, udi_status_t st)
{
	udi_x_display_flip_cb_t *cb = UDI_MCB(rd->q[0], udi_x_display_flip_cb_t);

	if (st == UDI_OK) {
		rd->now = rd->next;
		cb->frame_lo = cb->frame_hi = 0;	/* there is no counter */
		cb->time.sec = cb->time.nsec = 0;	/* unknown */
		cb->time_flags = UDI_X_DISPLAY_TIME_ESTIMATED;
	}
	served(rd, st);
}

static void
serve_flip(rdata_t *rd, udi_x_display_flip_cb_t *cb)
{
	if (cb->connector != 0 || (cb->flags & ~UDI_X_DISPLAY_FLIP_ASYNC)) {
		served(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	rd->next = rd->now;
	rd->next.off = cb->fb_offset;
	if (!rd->lit || rd->dpms_off || !fits(&rd->next))
		served(rd, UDI_STAT_INVALID_STATE);
	else
		show(rd, &rd->next, flip_done);
}

static void
serve_flush(rdata_t *rd, udi_x_display_flush_cb_t *cb)
{
	udi_ubit32_t left, n, at = 0, y;
	udi_x_display_rect_t *r;
	int i;

	if (cb->connector != 0 || cb->n_rects == 0 ||
	    cb->n_rects > UDI_X_DISPLAY_MAX_RECTS) {
		served(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->data_buf == NULL) {		/* the client has nothing mapped */
		served(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (!rd->lit) {
		served(rd, UDI_STAT_INVALID_STATE);
		return;
	}
	left = cb->data_buf->buf_size;
	for (i = 0; i < cb->n_rects; i++) {
		r = &cb->rect[i];
		if (r->w == 0 || r->h == 0 || (udi_ubit32_t)r->x + r->w > rd->now.w ||
		    (udi_ubit32_t)r->y + r->h > rd->now.h) {
			served(rd, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		n = (udi_ubit32_t)r->w * r->h * BPP;	/* at most FB_SIZE */
		if (n > left) {
			served(rd, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		left -= n;
	}
	for (i = 0; i < cb->n_rects; i++) {
		r = &cb->rect[i];
		n = (udi_ubit32_t)r->w * BPP;
		for (y = r->y; y < (udi_ubit32_t)r->y + r->h; y++) {
			udi_buf_read(cb->data_buf, at, n, rd->fb + rd->now.off +
				     y * rd->now.pitch + (udi_ubit32_t)r->x * BPP);
			at += n;
		}
	}
	udi_dma_mem_barrier(rd->dmah);
	rd->n_flushes++;
	served(rd, UDI_OK);
}

static void
dpms_done(rdata_t *rd, udi_status_t st)
{
	udi_x_display_ctrl_cb_t *cb = UDI_MCB(rd->q[0], udi_x_display_ctrl_cb_t);

	if (st == UDI_OK)
		rd->dpms_off = cb->value != 0;
	served(rd, st);
}

static void
serve_ctrl(rdata_t *rd, udi_x_display_ctrl_cb_t *cb)
{
	if (cb->connector != 0)
		served(rd, UDI_STAT_NOT_UNDERSTOOD);
	else if (cb->op != UDI_X_DISPLAY_CTRL_DPMS)
		served(rd, UDI_STAT_NOT_SUPPORTED);	/* no backlight or vblank */
	else if (cb->value > 3)
		served(rd, UDI_STAT_NOT_UNDERSTOOD);
	else if (!rd->lit)
		served(rd, UDI_STAT_INVALID_STATE);
	else if (cb->value != 0)
		show_black(rd, dpms_done);
	else
		show(rd, &rd->now, dpms_done);
}

/* ---- power management ---------------------------------------------------------------------- */

/* A resume has failed. If the client still has the event, it hears of it when
 * it returns that. */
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

static void
pm_done(rdata_t *rd, udi_status_t st)
{
	udi_mgmt_cb_t *cb = rd->pm_cb;

	rd->pm_cb = NULL;
	rd->busy = FALSE;
	if (rd->pm_op == UDI_DMGMT_SUSPEND) {
		/* A picture that stays harms nobody. */
		rd->suspended = TRUE;
		st = UDI_OK;
	} else {
		rd->suspended = FALSE;
		if (st != UDI_OK) {		/* the client has to set a mode */
			rd->lit = FALSE;
			rd->state_lost = TRUE;
			tell_state_lost(rd);
		}
	}
	udi_devmgmt_ack(cb, 0, st);
	kick(rd);
}

/* The memory keeps the picture. The firmware may have used the device while the
 * machine slept, so a resume also restores the dark. */
static void
pm_start(rdata_t *rd)
{
	udi_boolean_t visible = rd->lit && !rd->dpms_off;

	rd->busy = TRUE;
	if (rd->pm_op == UDI_DMGMT_SUSPEND ? !visible : !rd->ours)
		pm_done(rd, UDI_OK);
	else if (rd->pm_op == UDI_DMGMT_SUSPEND || !visible)
		show_black(rd, pm_done);
	else
		show(rd, &rd->now, pm_done);
}

/* ---- scheduling ------------------------------------------------------------------------------ */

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

static void leave(rdata_t *rd);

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

/* Nothing runs: start what comes next. */
static void
kick(rdata_t *rd)
{
	if (rd->serving || rd->busy)
		return;
	if (rd->pm_cb != NULL) {
		pm_start(rd);
		return;
	}
	if (rd->child_unbind != NULL)
		child_unbound(rd);
	if (rd->unbind != NULL && !rd->child_bound) {
		rd->busy = TRUE;		/* the last thing it does */
		leave(rd);
		return;
	}
	if (rd->qn > 0 && !rd->suspended)
		serve(rd);
}

/* ---- udi_x_display provider ops -------------------------------------------------------------- */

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
	cb->caps = UDI_X_DISPLAY_CAP_FLUSH_DATA | UDI_X_DISPLAY_CAP_FLIP;
	cb->formats = UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_XRGB8888);
	cb->fb_offset = 0;
	cb->fb_size = FB_SIZE;
	cb->fb_region = UDI_X_REGION_NONE;
	cb->max_width = MAX_WIDTH;
	cb->max_height = MAX_HEIGHT;
	cb->pitch_align = PITCH_ALIGN;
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

/* The picture stays until the driver itself is unbound. */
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
bind_done(rdata_t *rd, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	if (problem != NULL)
		udi_debug_printf("udi_ramfb: bind failed: %s\n", problem);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	udi_gio_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_gio_bind_cb_t));
}

static void
got_fb(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
       udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;

	(void)gap;
	(void)must_swap;			/* the client sends bytes */
	if (mem == NULL) {
		bind_done(rd, "no memory for the picture", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->dmah = h;
	rd->fb = mem;
	if (!single || sg->scgth_num_elements != 1 || !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < FB_SIZE + BLOCK) {
		bind_done(rd, "memory in pieces", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->bus = sg->scgth_elements.el32p[0].block_busaddr;
	list_modes(rd);
	rd->running = TRUE;
	udi_debug_printf("udi_ramfb: file %x, %u KiB, found a picture of %ux%u\n",
			 (unsigned)rd->key, (unsigned)(FB_SIZE >> 10),
			 (unsigned)be32(rd->found + PIC_WIDTH),
			 (unsigned)be32(rd->found + PIC_HEIGHT));
	bind_done(rd, NULL, UDI_OK);
}

static void
got_constraints(udi_cb_t *gcb, udi_dma_constraints_t constraints, udi_status_t st)
{
	rdata_t *rd = gcb->context;

	if (st != UDI_OK) {
		bind_done(rd, "DMA constraints refused", st);
		return;
	}
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	udi_dma_mem_alloc(got_fb, gcb, constraints, UDI_DMA_OUT | UDI_DMA_NEVERSWAP,
			  FB_BLOCKS + 1, BLOCK, 0);
}

static void
b_found(rdata_t *rd, udi_status_t st)
{
	/* The device takes 64-bit addresses, but this is simpler. fw_cfg is on
	 * no bus with constraints that a child could inherit. */
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 12 }
	};

	if (st != UDI_OK) {
		bind_done(rd, "the file cannot be read", st);
		return;
	}
	udi_memcpy(rd->found, rd->io, PIC_SIZE);
	/* Not the black picture that an earlier instance has left. */
	rd->have_found = be32(rd->found + PIC_WIDTH) > MIN_SIDE &&
			 be32(rd->found + PIC_HEIGHT) > MIN_SIDE;
	udi_dma_constraints_attr_set(got_constraints, UDI_GCB(rd->parent),
				     UDI_NULL_DMA_CONSTRAINTS, attrs, NELEM(attrs), 0);
}

static void
b_looked_up(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t size = le32(rd->io + FWCFG_ENTRY_LENGTH);

	rd->key = le32(rd->io + FWCFG_ENTRY_KEY);
	if (st != UDI_OK)
		bind_done(rd, "no answer from fw_cfg", st);
	else if (rd->key == 0)
		bind_done(rd, "there is no " FILE_NAME, UDI_STAT_CANNOT_BIND);
	else if (size != PIC_SIZE) {
		udi_debug_printf("udi_ramfb: %u bytes\n", (unsigned)size);
		bind_done(rd, FILE_NAME " has the wrong size", UDI_STAT_CANNOT_BIND);
	} else
		io(rd, UDI_GIO_OP_READ, PIC_SIZE, b_found);
}

static void
got_xfer(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->xfer = UDI_MCB(new_cb, udi_gio_xfer_cb_t);
	rd->xfer->data_buf = NULL;
	udi_strcpy((char *)rd->io + FWCFG_ENTRY_NAME, FILE_NAME);
	io(rd, FWCFG_OP_LOOKUP, FWCFG_ENTRY_SIZE, b_looked_up);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_cb_alloc(got_xfer, gcb, CB_GIO_XFER, gcb->channel);
}

static void
gio_bind_ack(udi_gio_bind_cb_t *cb, udi_ubit32_t size_lo, udi_ubit32_t size_hi,
	     udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)size_lo;
	(void)size_hi;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_done(rd, "refused by fw_cfg", st);
		return;
	}
	rd->parent = cb;
	udi_buf_path_alloc(got_path, UDI_GCB(cb));
}

/* ---- unbind -------------------------------------------------------------------------------------- */

static void
left(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK)
		udi_debug_printf("udi_ramfb: the screen may show memory that is free\n");
	if (rd->fb != NULL)
		udi_dma_free(rd->dmah);
	rd->fb = NULL;
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	rd->have_constraints = FALSE;
	if (rd->xfer != NULL)
		udi_cb_free(UDI_GCB(rd->xfer));
	rd->xfer = NULL;
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	rd->have_path = FALSE;
	udi_gio_unbind_req(rd->parent);
}

/* If this fails, the picture before it may be on the screen still, black or not. */
static void
restore(rdata_t *rd, udi_status_t st)
{
	if (!rd->have_found) {
		left(rd, st);
		return;
	}
	udi_memcpy(rd->io, rd->found, PIC_SIZE);
	io(rd, UDI_GIO_OP_WRITE, PIC_SIZE, left);
}

/*
 * The memory goes, but the device will show something. If there was a picture by
 * the firmware, that is still in memory which the firmware has reserved for it.
 * Otherwise the screen gets the black one, of which 1 KiB is free memory from
 * now on. The device only reads it. The black one comes first in any case, as the
 * device may have refused what was in the file, and will then refuse it again.
 */
static void
leave(rdata_t *rd)
{
	if (rd->ours)
		show_black(rd, restore);
	else
		left(rd, UDI_OK);
}

static void
gio_unbind_ack(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	udi_cb_free(UDI_GCB(cb));
	rd->parent = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_ramfb: unbound after %u writes and %u flushes\n",
			 (unsigned)rd->n_writes, (unsigned)rd->n_flushes);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- management ------------------------------------------------------------------------------------ */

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
		if (rd->parent == NULL || rd->unbind != NULL)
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

/* ---- init tables ------------------------------------------------------------------------------------ */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_gio_client_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_ack, gio_unbind_ack, gio_xfer_ack, gio_xfer_nak,
	udi_gio_event_ind_unused
};
static udi_x_display_provider_ops_t disp_ops = {
	disp_channel_event_ind, disp_bind_req, disp_unbind_req, disp_connector_req,
	disp_modes_req, disp_modeset_req, disp_flip_req, disp_flush_req,
	disp_ctrl_req, disp_event_res
};

static const udi_ubit8_t op_flags[10] = { 0 };

static udi_layout_t rw_params_layout[] = {
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T, UDI_DL_END
};

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 0, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_GIO, META_GIO, UDI_GIO_CLIENT_OPS_NUM, 0,
	  (udi_ops_vector_t *)&gio_ops, op_flags },
	{ OPS_DISP, META_DISP, UDI_X_DISPLAY_PROVIDER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&disp_ops, op_flags },
	{ 0, 0, 0, 0, NULL, NULL }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_GIO_BIND, META_GIO, UDI_GIO_BIND_CB_NUM, 0, 0, NULL },
	{ CB_GIO_XFER, META_GIO, UDI_GIO_XFER_CB_NUM, 0,
	  sizeof (udi_gio_rw_params_t), rw_params_layout },
	{ CB_DISP_EVENT, META_DISP, UDI_X_DISPLAY_EVENT_CB_NUM, 0, 0, NULL },
	{ 0, 0, 0, 0, 0, NULL }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
