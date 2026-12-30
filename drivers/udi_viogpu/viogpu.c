/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_viogpu/viogpu.c -- UDI driver for the 2D part of the virtio
 * GPU device (OASIS VIRTIO 1.2 section 5.7), a udi_x_display provider.  The
 * transport, initialisation and the virtqueue are the shared library in
 * drivers/virtio.  Strict ISO C90, one region.
 *
 * Scope: scanout 0 as one virtual connector with one fixed mode, 640x480
 * XRGB8888.  The device has no framebuffer a client could map, so pixels
 * come with flush_req (CAP_FLUSH_DATA).  They go into a shadow of the frame
 * in guest pages, which back the one host resource; TRANSFER_TO_HOST_2D
 * and RESOURCE_FLUSH then bring the damaged rectangle to the screen.
 * Flips, other modes and formats are refused.  No cursor, EDID or 3D.
 *
 * DMA memory is fixed at bind: VG_FB_PAGES for the shadow and
 * VG_CMD_PAGES for one command and its response.  Client requests are
 * served in order, one command at a time on the control queue.  Each
 * command is fenced and must be answered within VG_TIMEOUT seconds with
 * the expected type, length and fence.  A device that breaks that rule is
 * not used again: later requests fail until the driver is bound anew.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_X_DISPLAY_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_display.h>

#include "../virtio/virtio.h"
#include "viogpu_hw.h"

/* ---- indices (udiprops.txt) --------------------------------------------- */

#define VG_META_BUS	1
#define VG_META_DISP	2

#define VG_OPS_DEV	1
#define VG_OPS_DISP	2
#define VG_OPS_INTR	3

#define VG_CB_BUS_BIND		1
#define VG_CB_INTR_ATTACH	2
#define VG_CB_INTR_EVENT	3
#define VG_CB_INTR_DETACH	4
#define VG_CB_GCB		5

/* ---- the frame and its memory ------------------------------------------- */

#define VG_WIDTH	640
#define VG_HEIGHT	480
#define VG_BPP		4
#define VG_PITCH	((udi_ubit32_t)VG_WIDTH * VG_BPP)
#define VG_FB_BYTES	(VG_PITCH * VG_HEIGHT)
#define VG_FB_PAGES	300	/* VG_FB_BYTES / VIO_PAGE, exactly */

/* page descriptors, in blocks below UDI's guaranteed allocation limit */
#define VG_BLOCK	100
#define VG_BLOCKS	(VG_FB_PAGES / VG_BLOCK)

/* page 0: request and response; then the backing entries */
#define VG_RESP_OFF	2048
#define VG_ENT_PER_PAGE	(VIO_PAGE / VIOGPU_MEM_ENTRY_LEN)
#define VG_ENT_PAGES	((VG_FB_PAGES + VG_ENT_PER_PAGE - 1) / VG_ENT_PER_PAGE)
#define VG_CMD_PAGES	(1 + VG_ENT_PAGES)

#define VG_RESOURCE	1	/* our only resource id */
#define VG_TIMEOUT	5	/* seconds, per command */
#define VG_QLEN		4	/* client requests held */

static const udi_x_display_mode_t vg_mode = {
	25175, VG_WIDTH, 656, 752, 800, VG_HEIGHT, 490, 492, 525,
	UDI_X_DISPLAY_MODE_NHSYNC | UDI_X_DISPLAY_MODE_NVSYNC |
	UDI_X_DISPLAY_MODE_PREFERRED,
	0, 59940, 0, UDI_X_DISPLAY_ASPECT_4_3, 0
};

/* ---- region data ---------------------------------------------------------- */

/* the host resource */
#define RES_NONE	0
#define RES_CREATED	1
#define RES_BACKED	2

enum { Q_CONN, Q_MODES, Q_MODESET, Q_FLIP, Q_FLUSH, Q_CTRL };

struct vg_rdata;
typedef void vg_done_t(struct vg_rdata *rd, udi_status_t st);

typedef struct vg_rdata {
	vio_dev_t	v;		/* first: the library's */

	vio_page_t	cmd[VG_CMD_PAGES];
	vio_page_t	*fb[VG_BLOCKS];	/* VG_BLOCK pages each */
	udi_ubit8_t	n_fb;		/* blocks allocated */
	udi_ubit8_t	cfg[4];

	/* the command with the device */
	udi_boolean_t	in_flight;
	udi_ubit32_t	fence;
	udi_ubit32_t	want_type, want_len;	/* the response */
	vg_done_t	*done;
	udi_status_t	dead;		/* not UDI_OK: the device failed */

	/* scanout 0 */
	udi_ubit8_t	res;		/* RES_* */
	udi_boolean_t	lit;		/* a mode is set */
	udi_boolean_t	dpms_off;	/* ... but not shown */
	udi_boolean_t	connected;
	udi_ubit32_t	epoch;

	/* client requests: q[0] is being served */
	udi_cb_t	*q[VG_QLEN];
	udi_ubit8_t	qk[VG_QLEN];	/* Q_* kind of each */
	udi_ubit8_t	qn;
	udi_ubit8_t	step;		/* of q[0] */
	udi_ubit8_t	rect;		/* flush: rectangle in progress */
	udi_ubit32_t	boff;		/* flush: its start in data_buf */

	udi_boolean_t	child_bound;
	udi_x_display_bind_cb_t *child_unbind;	/* waits for q[0] */
	udi_mgmt_cb_t	*devmgmt_wait;		/* waits for the child */

	udi_ubit32_t	n_cmd, n_err;
} vg_rdata_t;

#define RD(v)	((vg_rdata_t *)(v))
#define REQ(rd)		((udi_ubit8_t *)(rd)->cmd[0].va)
#define RESP(rd)	(REQ(rd) + VG_RESP_OFF)
#define FBPAGE(rd, n)	(&(rd)->fb[(n) / VG_BLOCK][(n) % VG_BLOCK])

/* ---- commands --------------------------------------------------------------- */

/* The device can no longer be trusted, or is gone. */
static void
vg_kill(vg_rdata_t *rd, udi_status_t st)
{
	if (rd->dead == UDI_OK)
		rd->dead = st;
	rd->v.broken = TRUE;		/* a late answer is not looked at */
}

static void
cmd_end(vg_rdata_t *rd, udi_status_t st)
{
	rd->in_flight = FALSE;
	if (st != UDI_OK)
		rd->n_err++;
	rd->done(rd, st);
}

static void
cmd_timeout(udi_cb_t *gcb)
{
	vg_rdata_t *rd = gcb->context;

	if (!rd->in_flight)
		return;
	udi_debug_printf("viogpu: no answer to command 0x%x\n",
			 (unsigned)vio_le32(REQ(rd) + VIOGPU_HDR_TYPE));
	vg_kill(rd, UDI_STAT_NOT_RESPONDING);
	cmd_end(rd, UDI_STAT_NOT_RESPONDING);
}

/* a cleared request of this type; the caller fills in the rest */
static udi_ubit8_t *
cmd_new(vg_rdata_t *rd, udi_ubit32_t type)
{
	udi_ubit8_t *p = REQ(rd);

	udi_assert(!rd->in_flight);
	udi_memset(p, 0, VG_RESP_OFF + VIOGPU_DISPLAY_INFO_LEN);
	vio_put32(p + VIOGPU_HDR_TYPE, type);
	vio_put32(p + VIOGPU_HDR_FLAGS, VIOGPU_FLAG_FENCE);
	vio_put32(p + VIOGPU_HDR_FENCE_LO, ++rd->fence);
	return p;
}

/*
 * Send the request: len bytes, then entries bytes of the backing list.
 * done runs once, later, or at once if the device is known to be dead.
 */
static void
cmd_send(vg_rdata_t *rd, udi_ubit32_t len, udi_ubit32_t entries,
	 udi_ubit32_t want_type, udi_ubit32_t want_len, vg_done_t *done)
{
	vio_seg_t seg[2 + VG_ENT_PAGES];
	udi_time_t t;
	udi_ubit32_t part;
	int n = 0, i;

	rd->done = done;
	rd->want_type = want_type;
	rd->want_len = want_len;
	seg[n].bus = rd->cmd[0].bus;
	seg[n].len = len;
	seg[n++].dev_writes = 0;
	for (i = 1; entries > 0; i++, entries -= part) {
		part = entries < VIO_PAGE ? entries : VIO_PAGE;
		udi_dma_mem_barrier(rd->cmd[i].dmah);
		seg[n].bus = rd->cmd[i].bus;
		seg[n].len = part;
		seg[n++].dev_writes = 0;
	}
	seg[n].bus = rd->cmd[0].bus + VG_RESP_OFF;
	seg[n].len = want_len;
	seg[n++].dev_writes = 1;
	udi_dma_mem_barrier(rd->cmd[0].dmah);
	if (rd->dead != UDI_OK || !rd->v.running ||
	    !vio_vq_add(&rd->v.vq[VIOGPU_CONTROLQ], seg, n, &rd->fence)) {
		cmd_end(rd, rd->dead != UDI_OK ? rd->dead : UDI_STAT_HW_PROBLEM);
		return;
	}
	rd->in_flight = TRUE;
	rd->n_cmd++;
	t.seconds = VG_TIMEOUT;
	t.nanoseconds = 0;
	udi_timer_start(cmd_timeout, rd->v.d_gcb, t);
	vio_vq_publish(&rd->v, &rd->v.vq[VIOGPU_CONTROLQ]);
}

/* Judge the response; the device says it wrote len bytes. */
static udi_status_t
cmd_check(vg_rdata_t *rd, udi_ubit32_t len)
{
	const udi_ubit8_t *p = RESP(rd);
	udi_ubit32_t type = vio_le32(p + VIOGPU_HDR_TYPE);
	udi_ubit32_t cmd = vio_le32(REQ(rd) + VIOGPU_HDR_TYPE);

	if (len >= VIOGPU_HDR_LEN && len <= rd->want_len &&
	    (vio_le32(p + VIOGPU_HDR_FLAGS) & VIOGPU_FLAG_FENCE) &&
	    vio_le32(p + VIOGPU_HDR_FENCE_LO) == rd->fence &&
	    vio_le32(p + VIOGPU_HDR_FENCE_HI) == 0) {
		if (type == rd->want_type && len == rd->want_len)
			return UDI_OK;
		if (type >= VIOGPU_ERR_FIRST && type <= VIOGPU_ERR_LAST) {
			udi_debug_printf("viogpu: command 0x%x: error 0x%x\n",
					 (unsigned)cmd, (unsigned)type);
			return type == VIOGPU_ERR_OUT_OF_MEMORY ?
			       UDI_STAT_RESOURCE_UNAVAIL : UDI_STAT_HW_PROBLEM;
		}
	}
	udi_debug_printf("viogpu: command 0x%x: bad response 0x%x, %u bytes\n",
			 (unsigned)cmd, (unsigned)type, (unsigned)len);
	vg_kill(rd, UDI_STAT_HW_PROBLEM);
	return UDI_STAT_HW_PROBLEM;
}

static void
put_rect(udi_ubit8_t *p, udi_ubit32_t x, udi_ubit32_t y, udi_ubit32_t w,
	 udi_ubit32_t h)
{
	vio_put32(p, x);
	vio_put32(p + 4, y);
	vio_put32(p + 8, w);
	vio_put32(p + 12, h);
}

static void
send_create(vg_rdata_t *rd, vg_done_t *done)
{
	udi_ubit8_t *p = cmd_new(rd, VIOGPU_RESOURCE_CREATE_2D);

	vio_put32(p + VIOGPU_CREATE_ID, VG_RESOURCE);
	vio_put32(p + VIOGPU_CREATE_FORMAT, VIOGPU_FORMAT_B8G8R8X8);
	vio_put32(p + VIOGPU_CREATE_WIDTH, VG_WIDTH);
	vio_put32(p + VIOGPU_CREATE_HEIGHT, VG_HEIGHT);
	cmd_send(rd, VIOGPU_CREATE_LEN, 0, VIOGPU_OK_NODATA, VIOGPU_HDR_LEN,
		 done);
}

static void
send_attach(vg_rdata_t *rd, vg_done_t *done)
{
	udi_ubit8_t *p = cmd_new(rd, VIOGPU_ATTACH_BACKING), *e;
	udi_ubit32_t i;

	vio_put32(p + VIOGPU_ATTACH_ID, VG_RESOURCE);
	vio_put32(p + VIOGPU_ATTACH_COUNT, VG_FB_PAGES);
	for (i = 0; i < VG_FB_PAGES; i++) {
		e = (udi_ubit8_t *)rd->cmd[1 + i / VG_ENT_PER_PAGE].va +
		    i % VG_ENT_PER_PAGE * VIOGPU_MEM_ENTRY_LEN;
		vio_put32(e, FBPAGE(rd, i)->bus);
		vio_put32(e + 4, 0);
		vio_put32(e + 8, VIO_PAGE);
		vio_put32(e + 12, 0);
	}
	cmd_send(rd, VIOGPU_ATTACH_LEN,
		 (udi_ubit32_t)VG_FB_PAGES * VIOGPU_MEM_ENTRY_LEN,
		 VIOGPU_OK_NODATA, VIOGPU_HDR_LEN, done);
}

/* resource VG_RESOURCE, or 0 to turn the scanout off */
static void
send_scanout(vg_rdata_t *rd, udi_ubit32_t resource, vg_done_t *done)
{
	udi_ubit8_t *p = cmd_new(rd, VIOGPU_SET_SCANOUT);

	if (resource != 0)
		put_rect(p + VIOGPU_SCANOUT_RECT, 0, 0, VG_WIDTH, VG_HEIGHT);
	vio_put32(p + VIOGPU_SCANOUT_INDEX, 0);
	vio_put32(p + VIOGPU_SCANOUT_ID, resource);
	cmd_send(rd, VIOGPU_SCANOUT_LEN, 0, VIOGPU_OK_NODATA, VIOGPU_HDR_LEN,
		 done);
}

static void
send_transfer(vg_rdata_t *rd, udi_ubit32_t x, udi_ubit32_t y, udi_ubit32_t w,
	      udi_ubit32_t h, vg_done_t *done)
{
	udi_ubit8_t *p = cmd_new(rd, VIOGPU_TRANSFER_TO_HOST_2D);

	put_rect(p + VIOGPU_TRANSFER_RECT, x, y, w, h);
	vio_put32(p + VIOGPU_TRANSFER_OFFSET, y * VG_PITCH + x * VG_BPP);
	vio_put32(p + VIOGPU_TRANSFER_ID, VG_RESOURCE);
	cmd_send(rd, VIOGPU_TRANSFER_LEN, 0, VIOGPU_OK_NODATA, VIOGPU_HDR_LEN,
		 done);
}

static void
send_flush(vg_rdata_t *rd, udi_ubit32_t x, udi_ubit32_t y, udi_ubit32_t w,
	   udi_ubit32_t h, vg_done_t *done)
{
	udi_ubit8_t *p = cmd_new(rd, VIOGPU_RESOURCE_FLUSH);

	put_rect(p + VIOGPU_FLUSH_RECT, x, y, w, h);
	vio_put32(p + VIOGPU_FLUSH_ID, VG_RESOURCE);
	cmd_send(rd, VIOGPU_FLUSH_LEN, 0, VIOGPU_OK_NODATA, VIOGPU_HDR_LEN,
		 done);
}

/* ---- client requests: queue ------------------------------------------------ */

static void q_serve(vg_rdata_t *rd);

/* Return a request to the client.  Buffers travel one way only. */
static void
q_answer(udi_cb_t *gcb, udi_ubit8_t kind, udi_status_t st)
{
	udi_x_display_flush_cb_t *f;

	switch (kind) {
	case Q_CONN:
		UDI_MCB(gcb, udi_x_display_conn_cb_t)->edid_buf = NULL;
		udi_x_display_connector_ack(UDI_MCB(gcb,
					    udi_x_display_conn_cb_t), st);
		break;
	case Q_MODES:
		udi_x_display_modes_ack(UDI_MCB(gcb, udi_x_display_modes_cb_t),
					st);
		break;
	case Q_MODESET:
		udi_x_display_modeset_ack(UDI_MCB(gcb,
					  udi_x_display_modeset_cb_t), st);
		break;
	case Q_FLIP:
		udi_x_display_flip_ack(UDI_MCB(gcb, udi_x_display_flip_cb_t),
				       st);
		break;
	case Q_FLUSH:
		f = UDI_MCB(gcb, udi_x_display_flush_cb_t);
		if (f->data_buf != NULL)
			udi_buf_free(f->data_buf);
		f->data_buf = NULL;
		udi_x_display_flush_ack(f, st);
		break;
	default:
		udi_x_display_ctrl_ack(UDI_MCB(gcb, udi_x_display_ctrl_cb_t),
				       st);
		break;
	}
}

/* unbinding: answer q[from..] without serving it */
static void
q_terminate(vg_rdata_t *rd, udi_ubit8_t from)
{
	while (rd->qn > from) {
		rd->qn--;
		q_answer(rd->q[rd->qn], rd->qk[rd->qn], UDI_STAT_TERMINATED);
	}
}

/* unbind_ack once every request is answered, then the driver's own unbind */
static void
child_unbind_try(vg_rdata_t *rd)
{
	udi_x_display_bind_cb_t *cb = rd->child_unbind;
	udi_mgmt_cb_t *m = rd->devmgmt_wait;

	if (cb == NULL || rd->qn > 0)
		return;
	rd->child_unbind = NULL;
	rd->child_bound = FALSE;
	udi_x_display_unbind_ack(cb);
	if (m != NULL) {
		rd->devmgmt_wait = NULL;
		vio_teardown(&rd->v, m);
	}
}

static void
q_put(vg_rdata_t *rd, udi_cb_t *gcb, udi_ubit8_t kind)
{
	/* what an ack carries even when the request fails */
	if (kind == Q_MODES)
		UDI_MCB(gcb, udi_x_display_modes_cb_t)->count = 0;
	if (!rd->child_bound || rd->child_unbind != NULL) {
		q_answer(gcb, kind, UDI_STAT_TERMINATED);
		return;
	}
	if (rd->qn == VG_QLEN) {	/* more than max_req */
		q_answer(gcb, kind, UDI_STAT_BUSY);
		return;
	}
	rd->qk[rd->qn] = kind;
	rd->q[rd->qn++] = gcb;
	if (rd->qn == 1)
		q_serve(rd);
}

/* q[0] is done: answer it and serve the next */
static void
q_done(vg_rdata_t *rd, udi_status_t st)
{
	udi_cb_t *gcb = rd->q[0];
	udi_ubit8_t kind = rd->qk[0], i;

	rd->qn--;
	for (i = 0; i < rd->qn; i++) {
		rd->q[i] = rd->q[i + 1];
		rd->qk[i] = rd->qk[i + 1];
	}
	q_answer(gcb, kind, st);
	if (rd->child_unbind != NULL)
		child_unbind_try(rd);	/* it emptied the queue */
	else if (rd->qn > 0)
		q_serve(rd);
}

/* ---- connector and modes ----------------------------------------------------- */

static void
conn_got(vg_rdata_t *rd, udi_status_t st)
{
	udi_x_display_conn_cb_t *cb = UDI_MCB(rd->q[0],
					      udi_x_display_conn_cb_t);
	udi_boolean_t on;

	if (st == UDI_OK) {
		/* The size the host would like is ignored: one fixed mode. */
		on = vio_le32(RESP(rd) + VIOGPU_PMODE_ENABLED) != 0;
		if (on != rd->connected || rd->epoch == 0)
			rd->epoch++;
		rd->connected = on;
		cb->epoch = rd->epoch;
		cb->sink_id = 0;
		cb->width_mm = cb->height_mm = 0;
		cb->n_modes = 1;
		cb->backlight_max = cb->backlight = 0;
		cb->type = UDI_X_DISPLAY_CONN_VIRTUAL;
		cb->status = on ? UDI_X_DISPLAY_CONNECTED :
			     UDI_X_DISPLAY_DISCONNECTED;
		cb->flags = rd->lit && !rd->dpms_off ?
			    UDI_X_DISPLAY_CONN_ACTIVE : 0;
		cb->pipe_mask = 1;
		cb->link_status = UDI_X_DISPLAY_LINK_GOOD;
		cb->subpixel = UDI_X_DISPLAY_SUBPIXEL_UNKNOWN;
		cb->orientation = UDI_X_DISPLAY_ORIENT_NORMAL;
	}
	q_done(rd, st);
}

static void
serve_connector(vg_rdata_t *rd, udi_x_display_conn_cb_t *cb)
{
	if (cb->connector != 0) {
		q_done(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	(void)cmd_new(rd, VIOGPU_GET_DISPLAY_INFO);
	cmd_send(rd, VIOGPU_HDR_LEN, 0, VIOGPU_OK_DISPLAY_INFO,
		 VIOGPU_DISPLAY_INFO_LEN, conn_got);
}

static void
serve_modes(vg_rdata_t *rd, udi_x_display_modes_cb_t *cb)
{
	cb->total = 1;
	if (cb->connector != 0) {
		q_done(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->start == 0)
		cb->mode[cb->count++] = vg_mode;
	q_done(rd, UDI_OK);
}

/* ---- modeset and DPMS ---------------------------------------------------------- */

#define L_START		0
#define L_CREATED	1
#define L_BACKED	2
#define L_SENT		3
#define L_SCANOUT	4
#define L_SHOWN		5

/* Light the scanout: the resource (once), the shadow's pixels, the scanout. */
static void
light_step(vg_rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		q_done(rd, st);
		return;
	}
	switch (rd->step) {
	case L_CREATED:
		rd->res = RES_CREATED;
		break;
	case L_BACKED:
		rd->res = RES_BACKED;
		break;
	case L_SENT:
		rd->step = L_SCANOUT;
		send_scanout(rd, VG_RESOURCE, light_step);
		return;
	case L_SCANOUT:
		rd->lit = TRUE;
		rd->dpms_off = FALSE;
		rd->step = L_SHOWN;
		send_flush(rd, 0, 0, VG_WIDTH, VG_HEIGHT, light_step);
		return;
	case L_SHOWN:
		q_done(rd, UDI_OK);
		return;
	default:
		break;
	}
	switch (rd->res) {
	case RES_NONE:
		rd->step = L_CREATED;
		send_create(rd, light_step);
		break;
	case RES_CREATED:
		rd->step = L_BACKED;
		send_attach(rd, light_step);
		break;
	default:
		rd->step = L_SENT;
		send_transfer(rd, 0, 0, VG_WIDTH, VG_HEIGHT, light_step);
		break;
	}
}

static void
modeset_off(vg_rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK)
		rd->lit = rd->dpms_off = FALSE;
	q_done(rd, st);
}

static void
serve_modeset(vg_rdata_t *rd, udi_x_display_modeset_cb_t *cb)
{
	udi_status_t st = UDI_OK;

	if (cb->connector != 0 || (cb->flags & ~UDI_X_DISPLAY_MODESET_OFF)) {
		q_done(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->flags & UDI_X_DISPLAY_MODESET_OFF) {
		send_scanout(rd, 0, modeset_off);
		return;
	}
	if (cb->format != UDI_X_DISPLAY_FMT_XRGB8888 ||
	    cb->mode.hdisplay != VG_WIDTH || cb->mode.vdisplay != VG_HEIGHT ||
	    cb->width != VG_WIDTH || cb->height != VG_HEIGHT ||
	    (cb->mode.flags & (UDI_X_DISPLAY_MODE_INTERLACE |
			       UDI_X_DISPLAY_MODE_DBLSCAN)))
		st = UDI_STAT_NOT_SUPPORTED;
	else if (cb->fb_offset != 0 ||
		 (cb->pitch != 0 && cb->pitch != VG_PITCH))
		st = UDI_STAT_INVALID_STATE;
	if (st != UDI_OK) {
		q_done(rd, st);
		return;
	}
	cb->pitch = VG_PITCH;
	cb->pipe = 0;
	rd->step = L_START;
	light_step(rd, UDI_OK);
}

static void
dpms_done(vg_rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK)
		rd->dpms_off = TRUE;
	q_done(rd, st);
}

static void
serve_ctrl(vg_rdata_t *rd, udi_x_display_ctrl_cb_t *cb)
{
	if (cb->connector != 0)
		q_done(rd, UDI_STAT_NOT_UNDERSTOOD);
	else if (cb->op != UDI_X_DISPLAY_CTRL_DPMS)
		q_done(rd, UDI_STAT_NOT_SUPPORTED);
	else if (cb->value > 3)
		q_done(rd, UDI_STAT_NOT_UNDERSTOOD);
	else if (!rd->lit)
		q_done(rd, UDI_STAT_INVALID_STATE);
	else if (cb->value != 0)
		send_scanout(rd, 0, dpms_done);
	else {
		rd->step = L_START;
		light_step(rd, UDI_OK);
	}
}

/* ---- flush ------------------------------------------------------------------------ */

static void flush_next(vg_rdata_t *rd, udi_status_t st);

/* one rectangle of the client's pixels into the shadow */
static void
copy_rect(vg_rdata_t *rd, udi_buf_t *buf, udi_ubit32_t boff,
	  const udi_x_display_rect_t *r)
{
	udi_ubit32_t y, at, left, n;
	vio_page_t *pg;

	for (y = 0; y < r->h; y++) {
		at = (r->y + y) * VG_PITCH + (udi_ubit32_t)r->x * VG_BPP;
		for (left = (udi_ubit32_t)r->w * VG_BPP; left > 0; left -= n) {
			pg = FBPAGE(rd, at / VIO_PAGE);
			n = VIO_PAGE - at % VIO_PAGE;
			if (n > left)
				n = left;
			udi_buf_read(buf, boff, n,
				     (udi_ubit8_t *)pg->va + at % VIO_PAGE);
			udi_dma_mem_barrier(pg->dmah);
			at += n;
			boff += n;
		}
	}
}

/* the rectangle is in the host resource: show it */
static void
flush_sent(vg_rdata_t *rd, udi_status_t st)
{
	udi_x_display_rect_t *r = &UDI_MCB(rd->q[0],
			udi_x_display_flush_cb_t)->rect[rd->rect];

	if (st != UDI_OK) {
		q_done(rd, st);
		return;
	}
	rd->boff += (udi_ubit32_t)r->w * r->h * VG_BPP;
	rd->rect++;
	send_flush(rd, r->x, r->y, r->w, r->h, flush_next);
}

static void
flush_next(vg_rdata_t *rd, udi_status_t st)
{
	udi_x_display_flush_cb_t *cb = UDI_MCB(rd->q[0],
					       udi_x_display_flush_cb_t);
	udi_x_display_rect_t *r = &cb->rect[rd->rect];

	if (st != UDI_OK || rd->rect == cb->n_rects) {
		q_done(rd, st);
		return;
	}
	copy_rect(rd, cb->data_buf, rd->boff, r);
	send_transfer(rd, r->x, r->y, r->w, r->h, flush_sent);
}

static void
serve_flush(vg_rdata_t *rd, udi_x_display_flush_cb_t *cb)
{
	udi_x_display_rect_t *r;
	udi_ubit32_t need = 0;
	udi_ubit8_t i;

	if (cb->connector != 0 || cb->n_rects == 0 ||
	    cb->n_rects > UDI_X_DISPLAY_MAX_RECTS) {
		q_done(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->data_buf == NULL) {	/* nothing is mapped to flush from */
		q_done(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (!rd->lit) {
		q_done(rd, UDI_STAT_INVALID_STATE);
		return;
	}
	for (i = 0; i < cb->n_rects; i++) {
		r = &cb->rect[i];
		if (r->w == 0 || r->h == 0 ||
		    (udi_ubit32_t)r->x + r->w > VG_WIDTH ||
		    (udi_ubit32_t)r->y + r->h > VG_HEIGHT) {
			q_done(rd, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		need += (udi_ubit32_t)r->w * r->h * VG_BPP;
	}
	if (cb->data_buf->buf_size != need) {
		q_done(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	rd->rect = 0;
	rd->boff = 0;
	flush_next(rd, UDI_OK);
}

/* serve q[0] */
static void
q_serve(vg_rdata_t *rd)
{
	udi_cb_t *gcb = rd->q[0];

	if (rd->dead != UDI_OK) {
		q_done(rd, rd->dead);
		return;
	}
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
		q_done(rd, UDI_STAT_NOT_SUPPORTED);	/* no CAP_FLIP */
		break;
	case Q_FLUSH:
		serve_flush(rd, UDI_MCB(gcb, udi_x_display_flush_cb_t));
		break;
	default:
		serve_ctrl(rd, UDI_MCB(gcb, udi_x_display_ctrl_cb_t));
		break;
	}
}

/* ---- the library's hooks ------------------------------------------------------------ */

/* The library found the device gone or broken. */
static void
vg_config_changed(vio_dev_t *v)
{
	vg_rdata_t *rd = RD(v);

	if (!v->gone && !v->broken)
		return;			/* connector_req asks again */
	vg_kill(rd, v->gone ? UDI_STAT_NOT_RESPONDING : UDI_STAT_HW_PROBLEM);
	if (rd->in_flight) {
		udi_timer_cancel(v->d_gcb);
		cmd_end(rd, rd->dead);
	}
}

static void
vg_queue_intr(vio_dev_t *v)
{
	vg_rdata_t *rd = RD(v);
	udi_ubit32_t len = 0;

	if (!rd->in_flight)
		return;
	if (vio_vq_used(v, &v->vq[VIOGPU_CONTROLQ], &len) == NULL) {
		vg_config_changed(v);	/* a bad used entry breaks the device */
		return;
	}
	udi_timer_cancel(v->d_gcb);
	udi_dma_mem_barrier(rd->cmd[0].dmah);
	cmd_end(rd, cmd_check(rd, len));
}

static void vg_block_got(udi_cb_t *gcb, void *mem);

/* the shadow, a block of pages at a time; also after the command pages */
static void
vg_pages_got(vio_dev_t *v, udi_status_t st)
{
	if (st != UDI_OK || RD(v)->n_fb == VG_BLOCKS) {
		vio_start_done(v, st);
		return;
	}
	udi_mem_alloc(vg_block_got, v->d_gcb, VG_BLOCK * sizeof (vio_page_t),
		      0);
}

static void
vg_block_got(udi_cb_t *gcb, void *mem)
{
	vg_rdata_t *rd = gcb->context;

	rd->fb[rd->n_fb] = mem;
	vio_pages_alloc(&rd->v, rd->fb[rd->n_fb++], VG_BLOCK, vg_pages_got);
}

static void
vg_scanouts_got(vio_dev_t *v, udi_status_t st)
{
	vg_rdata_t *rd = RD(v);
	udi_ubit32_t n = vio_le32(rd->cfg);

	if (st == UDI_OK && (n == 0 || n > VIOGPU_MAX_SCANOUTS)) {
		udi_debug_printf("viogpu: bad number of scanouts (%u)\n",
				 (unsigned)n);
		st = UDI_STAT_HW_PROBLEM;
	}
	if (st != UDI_OK) {
		vio_start_done(v, st);
		return;
	}
	udi_debug_printf("viogpu: %u scanouts, using 0 at %dx%d\n", (unsigned)n,
			 VG_WIDTH, VG_HEIGHT);
	vio_pages_alloc(v, rd->cmd, VG_CMD_PAGES, vg_pages_got);
}

static void
vg_start(vio_dev_t *v)
{
	udi_assert(VG_FB_BYTES == (udi_ubit32_t)VG_FB_PAGES * VIO_PAGE);
	if (v->devcfg == UDI_NULL_PIO_HANDLE ||
	    !vio_cfg_xfer(v, 0, NULL, 0, VIOGPU_CFG_NUM_SCANOUTS, 4,
			  RD(v)->cfg, vg_scanouts_got))
		vio_start_done(v, UDI_STAT_HW_PROBLEM);
}

/* The device is reset: it has dropped the resource and all its memory. */
static void
vg_release(vio_dev_t *v)
{
	vg_rdata_t *rd = RD(v);

	while (rd->n_fb > 0) {
		rd->n_fb--;
		vio_pages_free(rd->fb[rd->n_fb], VG_BLOCK);
		udi_mem_free(rd->fb[rd->n_fb]);
		rd->fb[rd->n_fb] = NULL;
	}
	vio_pages_free(rd->cmd, VG_CMD_PAGES);
	rd->res = RES_NONE;
	rd->lit = rd->dpms_off = FALSE;
	udi_debug_printf("viogpu: released (%u commands, %u errors)\n",
			 (unsigned)rd->n_cmd, (unsigned)rd->n_err);
}

const vio_driver_t vio_driver = {
	VIRTIO_ID_GPU, "viogpu",
	(1UL << VIRTIO_F_EVENT_IDX), 0,
	1, { 16, 0, 0 },
	VG_OPS_INTR, VG_CB_INTR_ATTACH, VG_CB_INTR_EVENT, VG_CB_INTR_DETACH,
	VG_CB_GCB,
	vg_start, NULL, vg_queue_intr, vg_config_changed, vg_release
};

/* ---- udi_x_display provider ops ------------------------------------------------------- */

static void
vg_disp_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
vg_bind_req(udi_x_display_bind_cb_t *cb)
{
	vg_rdata_t *rd = UDI_GCB(cb)->context;

	/* nothing for us in a firmware table; it travels one way */
	if (cb->fw_buf != NULL)
		udi_buf_free(cb->fw_buf);
	cb->fw_buf = NULL;
	if (cb->meta_version != UDI_X_DISPLAY_VERSION) {
		cb->meta_version = UDI_X_DISPLAY_VERSION;
		udi_x_display_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (!rd->v.running || rd->dead != UDI_OK || rd->child_bound) {
		udi_x_display_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	cb->max_req = VG_QLEN;
	cb->n_ind = 0;			/* sends no events */
	cb->instance_flags = 0;
	cb->caps = UDI_X_DISPLAY_CAP_FLUSH_DATA;
	cb->formats = UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_XRGB8888);
	cb->fb_offset = 0;
	cb->fb_size = VG_FB_BYTES;
	cb->fb_region = UDI_X_REGION_NONE;
	cb->max_width = VG_WIDTH;
	cb->max_height = VG_HEIGHT;
	cb->pitch_align = VG_PITCH;
	cb->vendor_id = VIRTIO_PCI_VENDOR;
	cb->device_id = VIRTIO_PCI_MODERN_BASE + VIRTIO_ID_GPU;
	cb->n_connectors = 1;
	cb->n_pipes = 1;
	cb->fb_regset = UDI_X_DISPLAY_NO_REGSET;
	cb->fb_flags = 0;
	cb->n_planes = 1;
	cb->reserved = 0;
	udi_x_display_bind_ack(cb, UDI_OK);
}

/* The scanout stays as it is; q[0] may be with the device and finishes. */
static void
vg_unbind_req(udi_x_display_bind_cb_t *cb)
{
	vg_rdata_t *rd = UDI_GCB(cb)->context;

	rd->child_unbind = cb;
	q_terminate(rd, 1);
	child_unbind_try(rd);
}

static void
vg_connector_req(udi_x_display_conn_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_CONN);
}

static void
vg_modes_req(udi_x_display_modes_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_MODES);
}

static void
vg_modeset_req(udi_x_display_modeset_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_MODESET);
}

static void
vg_flip_req(udi_x_display_flip_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_FLIP);
}

static void
vg_flush_req(udi_x_display_flush_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_FLUSH);
}

static void
vg_ctrl_req(udi_x_display_ctrl_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_CTRL);
}

static void
vg_event_res(udi_x_display_event_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));	/* we send none; never reached */
}

/* ---- enumeration and management ---------------------------------------------------------- */

static void
vg_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	vg_rdata_t *rd = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->v.running || rd->v.gone) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		cb->attr_valid_length = 0;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, VG_OPS_DISP);
		return;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

static void
vg_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
vg_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	vg_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->devmgmt_wait != NULL ||
	    rd->v.unbind_mgmt != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	if (rd->child_bound) {
		rd->devmgmt_wait = cb;	/* the client's unbind first */
		return;
	}
	vio_teardown(&rd->v, cb);
}

static void
vg_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables --------------------------------------------------------------------------- */

static udi_mgmt_ops_t vg_mgmt_ops = {
	vg_usage_ind,
	vg_enumerate_req,
	vg_devmgmt_req,
	vg_final_cleanup_req
};

static udi_x_display_provider_ops_t vg_disp_ops = {
	vg_disp_channel_event_ind,
	vg_bind_req,
	vg_unbind_req,
	vg_connector_req,
	vg_modes_req,
	vg_modeset_req,
	vg_flip_req,
	vg_flush_req,
	vg_ctrl_req,
	vg_event_res
};

static const udi_ubit8_t vg_flags[10] = { 0 };

static udi_primary_init_t vg_primary_init = {
	&vg_mgmt_ops,
	vg_flags,
	0,			/* mgmt scratch */
	0,			/* enumeration attr list length */
	sizeof (vg_rdata_t),
	0,			/* child data */
	0			/* per-parent paths */
};

static udi_ops_init_t vg_ops_init_list[] = {
	{ VG_OPS_DEV, VG_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vio_bus_device_ops, vg_flags },
	{ VG_OPS_DISP, VG_META_DISP, UDI_X_DISPLAY_PROVIDER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vg_disp_ops, vg_flags },
	{ VG_OPS_INTR, VG_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vio_intr_handler_ops, vg_flags },
	{ 0, 0, 0, 0, NULL, NULL }
};

static udi_cb_init_t vg_cb_init_list[] = {
	{ VG_CB_BUS_BIND, VG_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ VG_CB_INTR_ATTACH, VG_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0,
	  NULL },
	{ VG_CB_INTR_EVENT, VG_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ VG_CB_INTR_DETACH, VG_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,
	  NULL },
	{ 0, 0, 0, 0, 0, NULL }
};

static udi_gcb_init_t vg_gcb_init_list[] = {
	{ VG_CB_GCB, 0 },
	{ 0, 0 }
};

udi_init_t udi_init_info = {
	&vg_primary_init,
	NULL,
	vg_ops_init_list,
	vg_cb_init_list,
	vg_gcb_init_list,
	NULL
};
