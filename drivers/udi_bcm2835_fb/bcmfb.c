/*
 * drivers/udi_bcm2835_fb/bcmfb.c -- UDI display driver for the Raspberry
 * Pi 1 (BCM2835): the VideoCore firmware's framebuffer, reached through
 * the mailbox property interface (channel 8, ARM -> VC), offered as a
 * udi_x_display provider (meta/display/udi_x_display.h).
 *
 * Parent: the platform bus (meta/platform/udi_x_platform.h, 0.9 draft),
 *         device-tree node "brcm,bcm2835-mbox":
 *           register set 0  = reg[0], the mailbox registers (0x40 bytes)
 *           register set 1  = reg[1], a LOCAL addition to the node: the
 *                             VideoCore memory window (the SDRAM the
 *                             firmware keeps, ARM RAM end .. top), where
 *                             the firmware allocates the framebuffer
 *           interrupt 0     = ARM basic interrupt 1, "ARM Mailbox"
 * Child:  one, through udi_x_display (the OS display mapper).
 *
 * The mailbox and the property message code are in bcm_mbox.h (see there
 * for the sources); this file is the display on top of it:
 *
 *   bind     one property call in polled mode, before the interrupt is
 *            attached: firmware revision, board model and revision, MAC,
 *            serial, ARM and VC memory, the display's size (logged through
 *            the message catalog); then the interrupt; then the EDID
 *            block (if the firmware has one, HDMI) and the framebuffer
 *            POOL: one allocation of 2 * max_h lines of max_w at 32 bpp
 *            (one page if the firmware cannot give two).  The pool's bus
 *            address becomes an offset in register set 1 (bus -> ARM
 *            physical -> minus the window's base); a pool outside the
 *            window is released and the display refused.
 *   bind_ack names the pool: fb_regset 1, fb_offset, fb_size,
 *            CAP_FB_MAPPABLE | CAP_FLUSH_DATA | CAP_FLIP.  The pool stays
 *            allocated until the driver goes away (the range is valid
 *            until unbind_ack and longer: a console may still show it).
 *   modes    the EDID's modes, else the display's own size plus 640x480,
 *            800x600, 1024x768, 1280x720, 1920x1080, all clipped to the
 *            size the firmware reported (tag 0x00040003 before any set).
 *            The firmware's scaler (HVS) owns the timing: any size up to
 *            the maximum is accepted; the timings are informational.
 *   modeset  one property call: physical size, virtual size (the pool's
 *            lines at the new pitch), depth 32 (XRGB8888) or 16 (RGB565),
 *            pixel order, virtual offset (the client's fb_offset inside
 *            the pool as x, y), allocate (which must answer the pool's
 *            address again), pitch, unblank.  If the firmware's pitch is
 *            not the estimate, a second call sets the offset again.
 *   flip     set virtual offset (0x00048009); no vblank is known, so no
 *            CAP_VBLANK and the ack follows the firmware's answer.
 *   DPMS     blank screen (0x00040002); modeset OFF blanks too (the pool
 *            is kept).
 *   flush    damage hints are acked at once (the scanout is the memory
 *            the client maps); pixel data is written into the pool with
 *            one PIO trans per rectangle on a register-set-1 handle.
 *
 * Every request is validated before any property call, so a refused
 * request leaves the device as it was.  Requests are served one at a time
 * in arrival order.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHORS ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED.  IN NO EVENT SHALL THE AUTHORS BE LIABLE FOR ANY DIRECT,
 * INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
 * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
 * IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_X_DISPLAY_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_display.h>
#include <udi_x_display_edid.h>
#include "bcm_mbox.h"

/* ---- indices (udiprops.txt) ---------------------------------------------- */

#define BF_META_BUS	1
#define BF_META_DISP	2

#define BF_OPS_DEV	1
#define BF_OPS_DISP	2
#define BF_OPS_IRQ	3

#define BF_CB_BUS_BIND	1
#define BF_CB_GCB	2
#define BF_CB_INTR	3
#define BF_CB_EVENT	4
#define BF_CB_DETACH	5

/* message catalog (udiprops.txt) */
#define MSG_FW_INFO	200
#define MSG_BOARD_ID	201
#define MSG_MEMORY	202
#define MSG_DISPLAY	203
#define MSG_POOL	204
#define MSG_POOL_OUT	205
#define MSG_POOL_FAIL	206
#define MSG_NO_WINDOW	207
#define MSG_MOVED	208
#define MSG_FW_REFUSED	209
#define MSG_NO_FW	210
#define MSG_POLLED	211
#define MSG_EDID	212
#define MSG_BAD_MAX	213

/* ---- device -------------------------------------------------------------- */

#define BF_REGS		0		/* register set 0: the mailbox */
#define BF_WINDOW	1		/* register set 1: VC memory */
#define BF_VENDOR	0x14E4		/* Broadcom's PCI vendor id, and the */
#define BF_DEVICE	0x2835		/* SoC number: an identity only */
#define BF_PITCH_ALIGN	64
#define BF_FB_ALIGN	16		/* allocate-buffer alignment */
#define BF_MIN_SIZE	16
#define BF_MAX_MODES	16
#define BF_N_EVENT	2
#define BF_DFLT_W	640		/* the firmware reported no size */
#define BF_DFLT_H	480

/*
 * Pixel order per depth (TAG_FB_SET_PIXEL_ORDER; the firmware wiki says
 * only "0x0: BGR, 0x1: RGB").  Chosen so that the scanout shows
 * XRGB8888 as little-endian words 0x00RRGGBB (red in byte 2) and RGB565
 * with red in bits 15:11, as checked by screendump on QEMU's model, which
 * reads "RGB" at 32 bpp as red in byte 0 and at 16 bpp as red in the top
 * bits.  Whether the real firmware agrees for both depths is on the
 * hardware checklist (PROVENANCE.md); override with -D if not.
 */
#ifndef BF_ORDER_32
#define BF_ORDER_32	0
#endif
#ifndef BF_ORDER_16
#define BF_ORDER_16	1
#endif

/* ---- PIO: framebuffer writes for flush with data ------------------------- */

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define R7	UDI_PIO_R7
#define MINUS(n)	((udi_ubit16_t)(0x10000L - (n)))
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LDM(ra, rd)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (ra), B4, (rd) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define ADDR(r, s)	{ UDI_PIO_ADD + (r), B4, (s) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* R0 dst, R1 src (buffer offset), R2 units per row, R3 rows, R4 pitch,
 * R5 bytes per row: from fbmem[0..5] */
#define FB_PARAMS	IMM(R7, 0), LDM(R7, R0), ADDI(R7, 4), LDM(R7, R1), \
			ADDI(R7, 4), LDM(R7, R2), ADDI(R7, 4), LDM(R7, R3), \
			ADDI(R7, 4), LDM(R7, R4), ADDI(R7, 4), LDM(R7, R5)
#define FB_ROWS(sz, l)	LABEL(l), \
	{ UDI_PIO_REP_OUT_IND, (sz), \
	  UDI_PIO_REP_ARGS(UDI_PIO_BUF, R1, 1, R0, 1, R2) }, \
	ADDR(R0, R4), ADDR(R1, R5), ADDI(R3, MINUS(1)), SKIPZ(R3), BR(l), \
	ENDI(0)

#define FB_L_COPY32	1	/* rows of 4-byte units */
#define FB_L_COPY16	2	/* rows of 2-byte units */
#define FB_MEM_SIZE	32

static udi_pio_trans_t fb_list[] = {
	ENDI(0),
	LABEL(FB_L_COPY32), FB_PARAMS, FB_ROWS(B4, 8),
	LABEL(FB_L_COPY16), FB_PARAMS, FB_ROWS(B2, 9)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- region data --------------------------------------------------------- */

#define BF_QLEN		8
#define BF_LOGQ		6
#define BF_LOG_ARGS	8

enum { Q_CONN, Q_MODES, Q_MODESET, Q_FLIP, Q_FLUSH, Q_CTRL };

/* the tags of the call in flight (rd->tag[]); the bind-time info call
 * uses all eight slots in order */
enum { T_PHYS, T_VIRT, T_DEPTH, T_ORDER, T_VOFF, T_ALLOC, T_PITCH, T_BLANK,
       T_N };

typedef struct {
	udi_ubit32_t	msg;
	udi_ubit8_t	severity;
	udi_ubit32_t	a[BF_LOG_ARGS];
} bf_log_t;

typedef struct bf_rdata {
	udi_init_context_t init_context;
	udi_cb_t	*active_cb;	/* bus channel event during bind */
	udi_bus_bind_cb_t *bind_cb;	/* kept for unbind */
	udi_mgmt_cb_t	*unbind_mgmt;
	udi_cb_t	*gcb;		/* bind steps, flush PIO */
	udi_cb_t	*log_gcb;
	bcm_mbox_t	mb;
	udi_dma_constraints_t constraints;
	udi_pio_handle_t isr, fb;
	udi_ubit32_t	*fbmem;
	udi_buf_path_t	path;
	udi_channel_t	intr_chan;
	udi_boolean_t	intr_attached, irq_on, detaching, bound;
	udi_status_t	fail_st;	/* bind failing, waiting for the log */
	int		n_event;
	int		step;
	udi_ubit8_t	attr[16];
	/* platform */
	udi_boolean_t	platform, win_base_known;
	udi_ubit32_t	nreg, reg0_size, win_size, win_base;
	/* firmware facts */
	udi_ubit32_t	fw_rev, board_model, board_rev;
	udi_ubit32_t	arm_base, arm_size, vc_base, vc_size;
	udi_ubit32_t	serial_lo, serial_hi;
	udi_ubit8_t	mac[6];
	udi_ubit16_t	max_w, max_h;
	udi_ubit8_t	edid[UDI_X_EDID_LEN];
	udi_boolean_t	edid_ok;
	udi_x_display_mode_t modes[BF_MAX_MODES];
	int		n_modes;
	udi_ubit16_t	w_mm, h_mm;
	/* the framebuffer pool (register set 1) */
	udi_boolean_t	pool_ok;
	udi_ubit8_t	pool_pages;	/* max-size pages asked for: 2, 1 */
	udi_ubit32_t	pool_off, pool_size, pool_phys;
	/* current scanout */
	udi_boolean_t	lit, blanked;
	udi_ubit16_t	w, h, vw, vh;
	udi_ubit8_t	fmt;
	udi_ubit32_t	pitch, scan_off;
	/* modeset / flip in progress */
	udi_ubit16_t	ms_w, ms_h, ms_vw, ms_vh, ms_x, ms_y;
	udi_ubit8_t	ms_fmt;
	udi_ubit32_t	ms_pitch, ms_off;
	udi_boolean_t	ms_fixed_pitch;
	udi_ubit32_t	tag[T_N];	/* offsets of the call's tags */
	/* flush in progress */
	udi_ubit32_t	fl_rect, fl_boff;
	udi_boolean_t	flushing;
	/* client requests: q[0] is being served */
	udi_cb_t	*q[BF_QLEN];
	int		qk[BF_QLEN];
	int		qn;
	udi_x_display_bind_cb_t *child_bind;
	udi_x_display_bind_cb_t *child_unbind;	/* waits for q[0] */
	udi_ubit32_t	epoch;		/* connector epoch (one EDID read) */
	/* log messages waiting for log_gcb */
	bf_log_t	logq[BF_LOGQ];
	int		log_n;
	udi_boolean_t	log_busy;
	udi_ubit32_t	log_lost;
} bf_rdata_t;

/* UDI_MIN_ALLOC_LIMIT: region data must stay within 4000 bytes */
typedef char bf_rdata_size_check[sizeof (bf_rdata_t) <= 4000 ? 1 : -1];

static void teardown_try(bf_rdata_t *rd);
static void bind_fail_try(bf_rdata_t *rd);
static void q_next(bf_rdata_t *rd);

/* ---- logging (message catalog) ------------------------------------------- */

static void log_kick(bf_rdata_t *rd);

static void
log_done(udi_cb_t *gcb, udi_status_t correlated_status)
{
	bf_rdata_t *rd = gcb->context;
	int i;

	(void)correlated_status;
	rd->log_busy = FALSE;
	for (i = 1; i < rd->log_n; i++)
		rd->logq[i - 1] = rd->logq[i];
	rd->log_n--;
	log_kick(rd);
	bind_fail_try(rd);
	teardown_try(rd);
}

static void
log_kick(bf_rdata_t *rd)
{
	bf_log_t *l = &rd->logq[0];

	if (rd->log_busy || rd->log_n == 0 || rd->log_gcb == NULL)
		return;
	rd->log_busy = TRUE;
	udi_log_write(log_done, rd->log_gcb, UDI_TREVENT_LOG, l->severity, 0,
		      UDI_OK, l->msg, l->a[0], l->a[1], l->a[2], l->a[3],
		      l->a[4], l->a[5], l->a[6], l->a[7]);
}

/* queue catalog message msg with n (<= 8) 32-bit arguments */
static void
log_msg(bf_rdata_t *rd, udi_ubit8_t severity, udi_ubit32_t msg,
	const udi_ubit32_t *a, int n)
{
	bf_log_t *l;
	int i;

	if (rd->log_n == BF_LOGQ) {
		rd->log_lost++;
		return;
	}
	l = &rd->logq[rd->log_n++];
	l->msg = msg;
	l->severity = severity;
	for (i = 0; i < BF_LOG_ARGS; i++)
		l->a[i] = i < n ? a[i] : 0;
	log_kick(rd);
}

static void
log_two(bf_rdata_t *rd, udi_ubit8_t sev, udi_ubit32_t msg, udi_ubit32_t a,
     udi_ubit32_t b)
{
	udi_ubit32_t v[2];

	v[0] = a;
	v[1] = b;
	log_msg(rd, sev, msg, v, 2);
}

/* ---- modes --------------------------------------------------------------- */

static int
mode_fits(bf_rdata_t *rd, const udi_x_display_mode_t *m)
{
	return m != NULL && m->hdisplay >= BF_MIN_SIZE &&
	       m->vdisplay >= BF_MIN_SIZE && m->hdisplay <= rd->max_w &&
	       m->vdisplay <= rd->max_h;
}

static void
build_modes(bf_rdata_t *rd)
{
	static const udi_ubit16_t std[][2] = {
		{ 640, 480 }, { 800, 600 }, { 1024, 768 }, { 1280, 720 },
		{ 1920, 1080 }
	};
	udi_x_display_mode_t tmp[BF_MAX_MODES], m;
	const udi_x_display_mode_t *d;
	int i, n = 0;

	rd->n_modes = 0;
	rd->w_mm = rd->h_mm = 0;
	if (rd->edid_ok)
		n = udi_x_edid_modes(rd->edid, tmp, BF_MAX_MODES, &rd->w_mm,
				     &rd->h_mm);
	for (i = 0; i < n; i++)
		if (mode_fits(rd, &tmp[i]))
			rd->n_modes = udi_x_mode_add(rd->modes, rd->n_modes,
						     BF_MAX_MODES, &tmp[i]);
	if (rd->n_modes == 0) {
		/* the display's own size first: a DMT timing if it is one,
		   else a virtual mode (no clock; the firmware times it) */
		d = udi_x_dmt_find(rd->max_w, rd->max_h);
		if (d != NULL) {
			m = *d;
		} else {
			udi_memset(&m, 0, sizeof m);
			m.hdisplay = rd->max_w;
			m.hsync_start = (udi_ubit16_t)(rd->max_w + 16);
			m.hsync_end = (udi_ubit16_t)(rd->max_w + 32);
			m.htotal = (udi_ubit16_t)(rd->max_w + 48);
			m.vdisplay = rd->max_h;
			m.vsync_start = (udi_ubit16_t)(rd->max_h + 1);
			m.vsync_end = (udi_ubit16_t)(rd->max_h + 2);
			m.vtotal = (udi_ubit16_t)(rd->max_h + 3);
			m.vrefresh_mhz = 60000;
		}
		m.flags |= UDI_X_DISPLAY_MODE_PREFERRED |
			   UDI_X_DISPLAY_MODE_NATIVE;
		rd->modes[0] = m;
		rd->n_modes = 1;
	}
	for (i = 0; i < (int)NELEM(std); i++) {
		d = udi_x_dmt_find(std[i][0], std[i][1]);
		if (mode_fits(rd, d))
			rd->n_modes = udi_x_mode_add(rd->modes, rd->n_modes,
						     BF_MAX_MODES, d);
	}
}

static udi_ubit32_t
fmt_bpp(udi_ubit8_t fmt)
{
	return fmt == UDI_X_DISPLAY_FMT_XRGB8888 ? 32 :
	       fmt == UDI_X_DISPLAY_FMT_RGB565 ? 16 : 0;
}

/*
 * Our pitch for lines of w pixels: at least one pixel more than the width,
 * so that the virtual screen is wider than the physical one and offsets
 * (page flips) apply; see voff_of.
 */
static udi_ubit32_t
own_pitch(udi_ubit32_t w, udi_ubit32_t Bpp)
{
	return ((w + 1) * Bpp + BF_PITCH_ALIGN - 1) &
	       ~(udi_ubit32_t)(BF_PITCH_ALIGN - 1);
}

/*
 * The lines that a flip may use: those the firmware names, but none that
 * ends behind size bytes, as flushes write where the scanout is.
 */
static udi_ubit32_t
pool_lines(udi_ubit32_t vh, udi_ubit32_t size, udi_ubit32_t pitch)
{
	if (vh > size / pitch)
		vh = size / pitch;
	return vh > 0xFFFF ? 0xFFFF : vh;
}

/* ---- client requests: queue ---------------------------------------------- */

static void q_serve(bf_rdata_t *rd);

/* answer a request of kind with st without serving it */
static void
q_refuse(udi_cb_t *gcb, int kind, udi_status_t st)
{
	udi_x_display_flush_cb_t *f;
	udi_x_display_flip_cb_t *fl;

	switch (kind) {
	case Q_CONN:
		UDI_MCB(gcb, udi_x_display_conn_cb_t)->edid_buf = NULL;
		udi_x_display_connector_ack(UDI_MCB(gcb,
					    udi_x_display_conn_cb_t), st);
		break;
	case Q_MODES:
		UDI_MCB(gcb, udi_x_display_modes_cb_t)->count = 0;
		udi_x_display_modes_ack(UDI_MCB(gcb,
					udi_x_display_modes_cb_t), st);
		break;
	case Q_MODESET:
		udi_x_display_modeset_ack(UDI_MCB(gcb,
					  udi_x_display_modeset_cb_t), st);
		break;
	case Q_FLIP:
		fl = UDI_MCB(gcb, udi_x_display_flip_cb_t);
		fl->frame_lo = fl->frame_hi = 0;
		fl->time.sec = fl->time.nsec = 0;
		fl->time_flags = UDI_X_DISPLAY_TIME_ESTIMATED;
		udi_x_display_flip_ack(fl, st);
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

/* unbinding: answer q[from..] TERMINATED without serving
   (META_CATALOGUE.md 1.5) */
static void
q_terminate(bf_rdata_t *rd, int from)
{
	while (rd->qn > from) {
		udi_cb_t *gcb = rd->q[--rd->qn];

		rd->q[rd->qn] = NULL;
		q_refuse(gcb, rd->qk[rd->qn], UDI_STAT_TERMINATED);
	}
}

/* unbind_ack once every request is answered */
static void
child_unbind_try(bf_rdata_t *rd)
{
	udi_x_display_bind_cb_t *cb = rd->child_unbind;

	if (cb == NULL || rd->qn > 0)
		return;		/* q_next calls again */
	rd->child_unbind = NULL;
	rd->child_bind = NULL;
	udi_x_display_unbind_ack(cb);
}

static void
q_put(bf_rdata_t *rd, udi_cb_t *gcb, int kind)
{
	if (rd->child_unbind != NULL) {	/* after unbind_req */
		q_refuse(gcb, kind, UDI_STAT_TERMINATED);
		return;
	}
	if (rd->qn == BF_QLEN) {
		/* more than max_req (BF_QLEN) outstanding: BUSY
		   (META_CATALOGUE.md 1.3) */
		q_refuse(gcb, kind, UDI_STAT_BUSY);
		return;
	}
	rd->qk[rd->qn] = kind;
	rd->q[rd->qn++] = gcb;
	if (rd->qn == 1)
		q_serve(rd);
}

static void
q_next(bf_rdata_t *rd)
{
	int i;

	for (i = 1; i < rd->qn; i++) {
		rd->q[i - 1] = rd->q[i];
		rd->qk[i - 1] = rd->qk[i];
	}
	rd->q[--rd->qn] = NULL;
	if (rd->child_unbind != NULL) {	/* serve nothing more */
		q_terminate(rd, 0);
		child_unbind_try(rd);
		teardown_try(rd);
		return;
	}
	if (rd->qn > 0)
		q_serve(rd);
	else
		teardown_try(rd);
}

/* ---- connector and modes ------------------------------------------------- */

static void
conn_edid_got(udi_cb_t *gcb, udi_buf_t *buf)
{
	bf_rdata_t *rd = gcb->context;
	udi_x_display_conn_cb_t *cb = UDI_MCB(rd->q[0],
					      udi_x_display_conn_cb_t);

	cb->edid_buf = buf;
	udi_x_display_connector_ack(cb, UDI_OK);
	q_next(rd);
}

static void
serve_connector(bf_rdata_t *rd, udi_x_display_conn_cb_t *cb)
{
	cb->edid_buf = NULL;
	if (cb->connector != 0) {
		udi_x_display_connector_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		q_next(rd);
		return;
	}
	/* the firmware drives HDMI when it read an EDID, else HDMI or
	   composite as its configuration says: not known here */
	cb->type = rd->edid_ok ? UDI_X_DISPLAY_CONN_HDMI :
		   UDI_X_DISPLAY_CONN_UNKNOWN;
	cb->status = UDI_X_DISPLAY_CONNECTED;
	cb->flags = rd->lit && !rd->blanked ? UDI_X_DISPLAY_CONN_ACTIVE : 0;
	cb->pipe_mask = 1;
	cb->width_mm = rd->w_mm;
	cb->height_mm = rd->h_mm;
	cb->n_modes = (udi_ubit16_t)rd->n_modes;
	cb->backlight_max = 0;
	cb->backlight = 0;
	cb->epoch = rd->epoch;
	cb->sink_id = 0;
	cb->link_status = UDI_X_DISPLAY_LINK_GOOD;
	cb->subpixel = UDI_X_DISPLAY_SUBPIXEL_UNKNOWN;
	cb->orientation = UDI_X_DISPLAY_ORIENT_NORMAL;
	if (rd->edid_ok) {
		UDI_BUF_ALLOC(conn_edid_got, rd->gcb, rd->edid,
			      UDI_X_EDID_LEN, rd->path);
		return;
	}
	udi_x_display_connector_ack(cb, UDI_OK);
	q_next(rd);
}

static void
serve_modes(bf_rdata_t *rd, udi_x_display_modes_cb_t *cb)
{
	int i;

	cb->count = 0;
	cb->total = (udi_ubit16_t)rd->n_modes;
	if (cb->connector != 0) {
		udi_x_display_modes_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		q_next(rd);
		return;
	}
	for (i = cb->start; i < rd->n_modes &&
	     cb->count < UDI_X_DISPLAY_MODES_PER_CB; i++)
		cb->mode[cb->count++] = rd->modes[i];
	udi_x_display_modes_ack(cb, UDI_OK);
	q_next(rd);
}

/* ---- modeset ------------------------------------------------------------- */

/*
 * Offset off (bytes into the pool) as a virtual offset at pitch with
 * Bpp bytes per pixel, for a w x h scanout in a vw x vh virtual screen:
 * 0 if it does not fit.
 */
static int
voff_of(udi_ubit32_t off, udi_ubit32_t pitch, udi_ubit32_t Bpp,
	udi_ubit32_t w, udi_ubit32_t h, udi_ubit32_t vw, udi_ubit32_t vh,
	udi_ubit16_t *x, udi_ubit16_t *y)
{
	udi_ubit32_t xx, yy;

	if (pitch == 0 || Bpp == 0 || off % Bpp != 0)
		return 0;
	yy = off / pitch;
	xx = (off % pitch) / Bpp;
	if (xx + w > vw || yy > vh || h > vh - yy || yy > 0xFFFF)
		return 0;
	/* an offset is applied only while the virtual screen is larger
	   than the physical one in both directions (QEMU's model, which
	   says the hardware does the same; on the hardware checklist) */
	if ((xx != 0 || yy != 0) && (vw <= w || vh <= h))
		return 0;
	*x = (udi_ubit16_t)xx;
	*y = (udi_ubit16_t)yy;
	return 1;
}

static void
modeset_ack(bf_rdata_t *rd, udi_status_t st)
{
	udi_x_display_modeset_cb_t *cb = UDI_MCB(rd->q[0],
						 udi_x_display_modeset_cb_t);

	if (st == UDI_OK) {
		rd->lit = TRUE;
		rd->blanked = FALSE;
		rd->w = rd->ms_w;
		rd->h = rd->ms_h;
		rd->vw = rd->ms_vw;
		rd->vh = rd->ms_vh;
		rd->fmt = rd->ms_fmt;
		rd->pitch = rd->ms_pitch;
		rd->scan_off = rd->ms_off;
		cb->pitch = rd->pitch;
		cb->pipe = 0;
	}
	udi_x_display_modeset_ack(cb, st);
	q_next(rd);
}

static void
modeset_voff_done(void *owner, udi_status_t st)
{
	bf_rdata_t *rd = owner;
	bcm_mbox_t *mb = &rd->mb;
	udi_ubit32_t v = bcm_prop_resp(mb, rd->tag[T_VOFF], 8);

	if (st == UDI_OK && (v == 0 || bcm_get32(mb, v) != rd->ms_x ||
			     bcm_get32(mb, v + 4) != rd->ms_y))
		st = UDI_STAT_NOT_SUPPORTED;
	if (st != UDI_OK)
		rd->lit = FALSE;
	modeset_ack(rd, st);
}

static void
modeset_done(void *owner, udi_status_t st)
{
	bf_rdata_t *rd = owner;
	bcm_mbox_t *mb = &rd->mb;
	udi_ubit32_t Bpp = fmt_bpp(rd->ms_fmt) / 8, p, a, v, b, pitch = 0;
	udi_ubit32_t base = 0, size = 0;

	if (st != UDI_OK) {
		if (st == UDI_STAT_NOT_UNDERSTOOD)
			log_two(rd, UDI_LOG_ERROR, MSG_FW_REFUSED, 0, 0);
		rd->lit = FALSE;
		modeset_ack(rd, st == UDI_STAT_NOT_UNDERSTOOD ?
			    UDI_STAT_NOT_SUPPORTED : st);
		return;
	}
	st = UDI_STAT_NOT_SUPPORTED;
	p = bcm_prop_resp(mb, rd->tag[T_PHYS], 8);
	v = bcm_prop_resp(mb, rd->tag[T_VIRT], 8);
	b = bcm_prop_resp(mb, rd->tag[T_DEPTH], 4);
	a = bcm_prop_resp(mb, rd->tag[T_ALLOC], 8);
	if (bcm_prop_resp(mb, rd->tag[T_PITCH], 4) != 0)
		pitch = bcm_get32(mb, bcm_prop_resp(mb, rd->tag[T_PITCH], 4));
	if (a != 0) {
		base = MBOX_BUS_TO_PHYS(bcm_get32(mb, a));
		size = bcm_get32(mb, a + 4);
	}
	if (p == 0 || v == 0 || b == 0 || a == 0 ||
	    bcm_get32(mb, p) != rd->ms_w || bcm_get32(mb, p + 4) != rd->ms_h ||
	    bcm_get32(mb, v) != rd->ms_vw || bcm_get32(mb, b) != Bpp * 8 ||
	    pitch < (udi_ubit32_t)rd->ms_w * Bpp) {
		udi_debug_printf("bcmfb: mode %ux%u-%u not taken\n",
				 (unsigned)rd->ms_w, (unsigned)rd->ms_h,
				 (unsigned)(Bpp * 8));
		rd->lit = FALSE;
		modeset_ack(rd, st);
		return;
	}
	if (base != rd->pool_phys) {
		/* the bind_ack range is no longer the scanout */
		log_two(rd, UDI_LOG_ERROR, MSG_MOVED, rd->pool_phys, base);
		rd->lit = FALSE;
		modeset_ack(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	/* the client maps, and flushes write, the pool and no more */
	if (size > rd->pool_size)
		size = rd->pool_size;
	if (pitch < rd->ms_pitch || pitch % Bpp != 0 ||
	    pitch > size / rd->ms_h) {	/* it can be any number: no product */
		rd->lit = FALSE;
		modeset_ack(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	rd->ms_vh = (udi_ubit16_t)pool_lines(bcm_get32(mb, v + 4), size,
					     pitch);
	if (pitch != rd->ms_pitch) {
		/* the firmware padded the lines: the offset as x, y moves */
		if (rd->ms_fixed_pitch ||
		    !voff_of(rd->ms_off, pitch, Bpp, rd->ms_w, rd->ms_h,
			     rd->ms_vw, rd->ms_vh, &rd->ms_x, &rd->ms_y) ||
		    (udi_ubit32_t)rd->ms_y * pitch + rd->ms_h * pitch > size) {
			rd->lit = FALSE;
			modeset_ack(rd, UDI_STAT_NOT_SUPPORTED);
			return;
		}
		rd->ms_pitch = pitch;
		bcm_prop_begin(mb);
		rd->tag[T_VOFF] = bcm_prop_tag2(mb, TAG_FB_SET_VIRT_OFFSET,
						rd->ms_x, rd->ms_y);
		bcm_prop_end(mb);
		bcm_mbox_call(mb, modeset_voff_done);
		return;
	}
	if ((udi_ubit32_t)(rd->ms_y + rd->ms_h) * pitch > size ||
	    rd->ms_y + rd->ms_h > rd->ms_vh) {
		rd->lit = FALSE;
		modeset_ack(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	modeset_voff_done(rd, UDI_OK);
}

static void
blank_done(void *owner, udi_status_t st);

static void
serve_modeset(bf_rdata_t *rd, udi_x_display_modeset_cb_t *cb)
{
	udi_x_display_mode_t *m = &cb->mode;
	bcm_mbox_t *mb = &rd->mb;
	udi_ubit32_t Bpp, pitch, vw, vh;
	udi_ubit16_t x, y;

	if (cb->connector != 0) {
		modeset_ack(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (!rd->pool_ok) {
		modeset_ack(rd, UDI_STAT_INVALID_STATE);
		return;
	}
	if (cb->flags & UDI_X_DISPLAY_MODESET_OFF) {
		/* darken; the pool and the mode stay for the next modeset */
		bcm_prop_begin(mb);
		rd->tag[T_BLANK] = bcm_prop_tag1(mb, TAG_FB_BLANK, 4, 1);
		bcm_prop_end(mb);
		bcm_mbox_call(mb, blank_done);
		return;
	}
	Bpp = fmt_bpp(cb->format) / 8;
	if (Bpp == 0 || cb->width != m->hdisplay ||
	    cb->height != m->vdisplay || m->hdisplay < BF_MIN_SIZE ||
	    m->vdisplay < BF_MIN_SIZE || m->hdisplay > rd->max_w ||
	    m->vdisplay > rd->max_h) {
		modeset_ack(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	pitch = cb->pitch != 0 ? cb->pitch : own_pitch(m->hdisplay, Bpp);
	vw = pitch / Bpp;
	vh = rd->pool_size / pitch;
	if (vh > 0xFFFF)
		vh = 0xFFFF;
	if (pitch % Bpp != 0 || pitch < m->hdisplay * Bpp || vw > 0xFFFF ||
	    !voff_of(cb->fb_offset, pitch, Bpp, m->hdisplay, m->vdisplay, vw,
		     vh, &x, &y)) {
		modeset_ack(rd, UDI_STAT_INVALID_STATE);
		return;
	}
	rd->ms_w = m->hdisplay;
	rd->ms_h = m->vdisplay;
	rd->ms_vw = (udi_ubit16_t)vw;
	rd->ms_vh = (udi_ubit16_t)vh;
	rd->ms_x = x;
	rd->ms_y = y;
	rd->ms_fmt = cb->format;
	rd->ms_pitch = pitch;
	rd->ms_off = cb->fb_offset;
	rd->ms_fixed_pitch = cb->pitch != 0;
	bcm_prop_begin(mb);
	rd->tag[T_PHYS] = bcm_prop_tag2(mb, TAG_FB_SET_PHYS, m->hdisplay,
					m->vdisplay);
	rd->tag[T_VIRT] = bcm_prop_tag2(mb, TAG_FB_SET_VIRT, vw, vh);
	rd->tag[T_DEPTH] = bcm_prop_tag1(mb, TAG_FB_SET_DEPTH, 4, Bpp * 8);
	rd->tag[T_ORDER] = bcm_prop_tag1(mb, TAG_FB_SET_PIXEL_ORDER, 4,
					 Bpp == 4 ? BF_ORDER_32 : BF_ORDER_16);
	rd->tag[T_VOFF] = bcm_prop_tag2(mb, TAG_FB_SET_VIRT_OFFSET, x, y);
	rd->tag[T_ALLOC] = bcm_prop_tag1(mb, TAG_FB_ALLOCATE, 8, BF_FB_ALIGN);
	rd->tag[T_PITCH] = bcm_prop_tag(mb, TAG_FB_GET_PITCH, 4, NULL, 0);
	rd->tag[T_BLANK] = bcm_prop_tag1(mb, TAG_FB_BLANK, 4, 0);
	bcm_prop_end(mb);
	bcm_mbox_call(mb, modeset_done);
}

/* ---- flip ---------------------------------------------------------------- */

static void
flip_done(void *owner, udi_status_t st)
{
	bf_rdata_t *rd = owner;
	bcm_mbox_t *mb = &rd->mb;
	udi_x_display_flip_cb_t *cb = UDI_MCB(rd->q[0],
					      udi_x_display_flip_cb_t);
	udi_ubit32_t v = bcm_prop_resp(mb, rd->tag[T_VOFF], 8);

	if (st == UDI_OK && (v == 0 || bcm_get32(mb, v) != rd->ms_x ||
			     bcm_get32(mb, v + 4) != rd->ms_y))
		st = UDI_STAT_HW_PROBLEM;
	else if (st == UDI_STAT_NOT_UNDERSTOOD)
		st = UDI_STAT_NOT_SUPPORTED;
	if (st == UDI_OK)
		rd->scan_off = cb->fb_offset;
	/* no frame counter; latched by the firmware at its next frame:
	   an estimate, and no env clock yet ({0, 0}, META_CATALOGUE.md
	   1.6) */
	cb->frame_lo = cb->frame_hi = 0;
	cb->time.sec = cb->time.nsec = 0;
	cb->time_flags = UDI_X_DISPLAY_TIME_ESTIMATED;
	udi_x_display_flip_ack(cb, st);
	q_next(rd);
}

static void
serve_flip(bf_rdata_t *rd, udi_x_display_flip_cb_t *cb)
{
	bcm_mbox_t *mb = &rd->mb;
	udi_status_t st = UDI_OK;

	if (cb->connector != 0)
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (!rd->lit)
		st = UDI_STAT_INVALID_STATE;
	else if (!voff_of(cb->fb_offset, rd->pitch, fmt_bpp(rd->fmt) / 8,
			  rd->w, rd->h, rd->vw, rd->vh, &rd->ms_x, &rd->ms_y))
		st = UDI_STAT_INVALID_STATE;
	if (st != UDI_OK) {
		cb->frame_lo = cb->frame_hi = 0;
		cb->time.sec = cb->time.nsec = 0;
		cb->time_flags = UDI_X_DISPLAY_TIME_ESTIMATED;
		udi_x_display_flip_ack(cb, st);
		q_next(rd);
		return;
	}
	bcm_prop_begin(mb);
	rd->tag[T_VOFF] = bcm_prop_tag2(mb, TAG_FB_SET_VIRT_OFFSET,
					rd->ms_x, rd->ms_y);
	bcm_prop_end(mb);
	bcm_mbox_call(mb, flip_done);
}

/* ---- flush --------------------------------------------------------------- */

static void flush_next(bf_rdata_t *rd);

static void
flush_finish(bf_rdata_t *rd, udi_status_t st)
{
	udi_x_display_flush_cb_t *cb = UDI_MCB(rd->q[0],
					       udi_x_display_flush_cb_t);

	rd->flushing = FALSE;
	/* the pixels travel one way: the provider frees them */
	if (cb->data_buf != NULL)
		udi_buf_free(cb->data_buf);
	cb->data_buf = NULL;
	udi_x_display_flush_ack(cb, st);
	q_next(rd);
}

static void
flush_rect_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		udi_ubit16_t result)
{
	bf_rdata_t *rd = gcb->context;
	udi_x_display_flush_cb_t *cb = UDI_MCB(rd->q[0],
					       udi_x_display_flush_cb_t);
	udi_x_display_rect_t *r = &cb->rect[rd->fl_rect];

	(void)result;
	cb->data_buf = buf;
	if (st != UDI_OK) {
		flush_finish(rd, st);
		return;
	}
	rd->fl_boff += (udi_ubit32_t)r->w * r->h * (fmt_bpp(rd->fmt) / 8);
	rd->fl_rect++;
	flush_next(rd);
}

/* write the pixels of rect fl_rect into the scanout buffer */
static void
flush_next(bf_rdata_t *rd)
{
	udi_x_display_flush_cb_t *cb = UDI_MCB(rd->q[0],
					       udi_x_display_flush_cb_t);
	udi_x_display_rect_t *r;
	udi_ubit32_t Bpp = fmt_bpp(rd->fmt) / 8, row, *p = rd->fbmem;

	while (rd->fl_rect < cb->n_rects &&
	       (cb->rect[rd->fl_rect].w == 0 || cb->rect[rd->fl_rect].h == 0))
		rd->fl_rect++;
	if (rd->fl_rect == cb->n_rects) {
		flush_finish(rd, UDI_OK);
		return;
	}
	r = &cb->rect[rd->fl_rect];
	row = (udi_ubit32_t)r->w * Bpp;
	p[0] = rd->scan_off + (udi_ubit32_t)r->y * rd->pitch +
	       (udi_ubit32_t)r->x * Bpp;
	p[1] = rd->fl_boff;
	p[3] = r->h;
	p[4] = rd->pitch;
	p[5] = row;
	if ((row & 3) == 0 && (p[0] & 3) == 0) {
		p[2] = row / 4;
		udi_pio_trans(flush_rect_done, rd->gcb, rd->fb, FB_L_COPY32,
			      cb->data_buf, p);
	} else {
		p[2] = row / 2;
		udi_pio_trans(flush_rect_done, rd->gcb, rd->fb, FB_L_COPY16,
			      cb->data_buf, p);
	}
}

static void
serve_flush(bf_rdata_t *rd, udi_x_display_flush_cb_t *cb)
{
	udi_ubit32_t Bpp = fmt_bpp(rd->fmt) / 8, need = 0, i;
	udi_x_display_rect_t *r;

	if (cb->connector != 0 || cb->n_rects == 0 ||
	    cb->n_rects > UDI_X_DISPLAY_MAX_RECTS) {
		flush_finish(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->data_buf == NULL) {
		/* the client drew into the scanout itself */
		flush_finish(rd, UDI_OK);
		return;
	}
	if (!rd->lit) {
		flush_finish(rd, UDI_STAT_INVALID_STATE);
		return;
	}
	for (i = 0; i < cb->n_rects; i++) {
		r = &cb->rect[i];
		if ((udi_ubit32_t)r->x + r->w > rd->w ||
		    (udi_ubit32_t)r->y + r->h > rd->h) {
			flush_finish(rd, UDI_STAT_INVALID_STATE);
			return;
		}
		need += (udi_ubit32_t)r->w * r->h * Bpp;
	}
	if (cb->data_buf->buf_size < need) {
		flush_finish(rd, UDI_STAT_INVALID_STATE);
		return;
	}
	rd->fl_rect = rd->fl_boff = 0;
	rd->flushing = TRUE;
	flush_next(rd);
}

/* ---- control ------------------------------------------------------------- */

static void
blank_done(void *owner, udi_status_t st)
{
	bf_rdata_t *rd = owner;
	bcm_mbox_t *mb = &rd->mb;
	udi_ubit32_t v = bcm_prop_resp(mb, rd->tag[T_BLANK], 4);
	udi_boolean_t off = rd->qk[0] == Q_MODESET;

	if (st == UDI_OK && v == 0)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (st == UDI_STAT_NOT_UNDERSTOOD)
		st = UDI_STAT_NOT_SUPPORTED;
	if (st == UDI_OK)
		rd->blanked = (bcm_get32(mb, v) & 1) != 0;
	if (off) {
		udi_x_display_modeset_cb_t *cb =
			UDI_MCB(rd->q[0], udi_x_display_modeset_cb_t);

		if (st == UDI_OK)
			rd->lit = FALSE;
		udi_x_display_modeset_ack(cb, st);
	} else {
		udi_x_display_ctrl_cb_t *cb = UDI_MCB(rd->q[0],
						      udi_x_display_ctrl_cb_t);

		if (st == UDI_OK && rd->blanked != (cb->value != 0))
			st = UDI_STAT_NOT_SUPPORTED;	/* not taken */
		udi_x_display_ctrl_ack(cb, st);
	}
	q_next(rd);
}

static void
serve_ctrl(bf_rdata_t *rd, udi_x_display_ctrl_cb_t *cb)
{
	bcm_mbox_t *mb = &rd->mb;
	udi_status_t st = UDI_STAT_NOT_SUPPORTED;

	if (cb->connector != 0) {
		st = UDI_STAT_NOT_UNDERSTOOD;
	} else if (cb->op == UDI_X_DISPLAY_CTRL_DPMS) {
		if (!rd->lit) {
			st = UDI_STAT_INVALID_STATE;
		} else {
			/* 0 on; 1, 2, 3 off (the firmware has one level) */
			bcm_prop_begin(mb);
			rd->tag[T_BLANK] = bcm_prop_tag1(mb, TAG_FB_BLANK, 4,
							 cb->value != 0);
			bcm_prop_end(mb);
			bcm_mbox_call(mb, blank_done);
			return;
		}
	}
	/* no backlight, no vblank through the property interface */
	udi_x_display_ctrl_ack(cb, st);
	q_next(rd);
}

static void
q_serve(bf_rdata_t *rd)
{
	udi_cb_t *gcb = rd->q[0];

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

/* ---- udi_x_display provider ops ------------------------------------------ */

static void
bf_disp_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
bf_bind_req(udi_x_display_bind_cb_t *cb)
{
	bf_rdata_t *rd = UDI_GCB(cb)->context;

	/* no firmware table applies; it travels one way: ours to free */
	if (cb->fw_buf != NULL)
		udi_buf_free(cb->fw_buf);
	cb->fw_buf = NULL;
	if (cb->meta_version != UDI_X_DISPLAY_VERSION) {
		cb->meta_version = UDI_X_DISPLAY_VERSION;
		udi_x_display_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (!rd->pool_ok) {
		udi_x_display_bind_ack(cb, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->child_bind = cb;
	rd->child_unbind = NULL;
	rd->epoch++;			/* the EDID is read once, at attach */
	cb->max_req = BF_QLEN;
	cb->n_ind = 0;			/* sends no events */
	cb->instance_flags = 0;
	cb->fb_region = UDI_X_REGION_NONE;
	cb->n_planes = 1;
	cb->reserved = 0;
	cb->caps = UDI_X_DISPLAY_CAP_FB_MAPPABLE |
		   UDI_X_DISPLAY_CAP_FLUSH_DATA | UDI_X_DISPLAY_CAP_FLIP;
	cb->formats = UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_XRGB8888) |
		      UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_RGB565);
	cb->fb_offset = rd->pool_off;
	cb->fb_size = rd->pool_size;
	cb->max_width = rd->max_w;
	cb->max_height = rd->max_h;
	cb->pitch_align = BF_PITCH_ALIGN;
	cb->vendor_id = BF_VENDOR;
	cb->device_id = BF_DEVICE;
	cb->n_connectors = 1;
	cb->n_pipes = 1;
	cb->fb_regset = BF_WINDOW;
	cb->fb_flags = UDI_X_DISPLAY_FB_WC;
	udi_x_display_bind_ack(cb, UDI_OK);
}

static void
bf_unbind_req(udi_x_display_bind_cb_t *cb)
{
	bf_rdata_t *rd = UDI_GCB(cb)->context;

	/*
	 * The scanout stays as it is (a console may still show it).  q[0]
	 * may be at the firmware or waiting for UDI_BUF_ALLOC: it finishes
	 * and its q_next acks the unbind; the rest are refused now
	 * (META_CATALOGUE.md 1.5).
	 */
	rd->child_unbind = cb;
	q_terminate(rd, 1);
	child_unbind_try(rd);
}

static void
bf_connector_req(udi_x_display_conn_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_CONN);
}

static void
bf_modes_req(udi_x_display_modes_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_MODES);
}

static void
bf_modeset_req(udi_x_display_modeset_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_MODESET);
}

static void
bf_flip_req(udi_x_display_flip_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_FLIP);
}

static void
bf_flush_req(udi_x_display_flush_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_FLUSH);
}

static void
bf_ctrl_req(udi_x_display_ctrl_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_CTRL);
}

static void
bf_event_res(udi_x_display_event_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));	/* we send none */
}

/* ---- interrupts ---------------------------------------------------------- */

static void
bf_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	bf_rdata_t *rd = UDI_GCB(cb)->context;

	(void)flags;
	/* the preprocessing popped mailbox 0, so the line is low */
	udi_intr_event_rdy(cb);
	bcm_mbox_event(&rd->mb);
}

static void
bf_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- teardown ------------------------------------------------------------ */

/* free what is ours (idempotent; nothing asynchronous may be running) */
static void
release_all(bf_rdata_t *rd)
{
	if (rd->mb.dma != UDI_NULL_DMA_HANDLE)
		udi_dma_free(rd->mb.dma);
	rd->mb.dma = UDI_NULL_DMA_HANDLE;
	rd->mb.buf = NULL;
	if (rd->constraints != UDI_NULL_DMA_CONSTRAINTS)
		udi_dma_constraints_free(rd->constraints);
	rd->constraints = UDI_NULL_DMA_CONSTRAINTS;
	if (rd->mb.pio != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->mb.pio);
	if (rd->isr != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->isr);
	if (rd->fb != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->fb);
	rd->mb.pio = rd->isr = rd->fb = UDI_NULL_PIO_HANDLE;
	if (rd->mb.mem != NULL)
		udi_mem_free(rd->mb.mem);
	if (rd->fbmem != NULL)
		udi_mem_free(rd->fbmem);
	rd->mb.mem = rd->fbmem = NULL;
	if (rd->path != UDI_NULL_BUF_PATH)
		udi_buf_path_free(rd->path);
	rd->path = UDI_NULL_BUF_PATH;
	if (rd->mb.gcb != NULL)
		udi_cb_free(rd->mb.gcb);
	if (rd->mb.tick != NULL)
		udi_cb_free(rd->mb.tick);
	if (rd->log_gcb != NULL)
		udi_cb_free(rd->log_gcb);
	rd->mb.gcb = rd->mb.tick = rd->log_gcb = NULL;
	rd->log_n = 0;
	rd->pool_ok = FALSE;
}

static void
detach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	bf_rdata_t *rd = gcb->context;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = rd;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
irq_off_done(void *owner, udi_status_t st)
{
	bf_rdata_t *rd = owner;

	(void)st;
	rd->irq_on = FALSE;
	teardown_try(rd);
}

/*
 * UDI_DMGMT_UNBIND: once no request, property call, flush or log
 * message is in flight: mailbox interrupt off, detach (the bridge frees
 * the event cbs), close the interrupt channel, free everything, unbind
 * from the bus; devmgmt_ack at bus_unbind_ack.  The pool stays allocated
 * in the firmware (the scanout stays as it is).
 */
static void
teardown_try(bf_rdata_t *rd)
{
	if (rd->unbind_mgmt == NULL || rd->bind_cb == NULL || rd->qn != 0 ||
	    rd->flushing || !bcm_mbox_idle(&rd->mb) || rd->log_busy ||
	    rd->detaching)
		return;
	if (rd->irq_on) {
		bcm_mbox_config(&rd->mb, 0, irq_off_done);
		return;
	}
	if (rd->intr_attached) {
		rd->detaching = TRUE;
		udi_cb_alloc(detach_got, rd->gcb, BF_CB_DETACH,
			     UDI_GCB(rd->bind_cb)->channel);
		return;
	}
	udi_debug_printf("bcmfb: %u calls: %u by irq, %u by tick; %u full, "
			 "%u popped\n",
			 (unsigned)rd->mb.n_calls, (unsigned)rd->mb.n_by_event,
			 (unsigned)rd->mb.n_by_tick, (unsigned)rd->mb.n_full,
			 (unsigned)rd->mb.n_popped);
	release_all(rd);
	if (rd->gcb != NULL)
		udi_cb_free(rd->gcb);
	rd->gcb = NULL;
	rd->bound = FALSE;
	udi_bus_unbind_req(rd->bind_cb);
	rd->bind_cb = NULL;
}

static void
bf_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	bf_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	udi_channel_close(rd->intr_chan);
	rd->intr_chan = UDI_NULL_CHANNEL;
	rd->intr_attached = FALSE;
	rd->detaching = FALSE;
	teardown_try(rd);
}

static void
bf_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	bf_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind_mgmt;

	rd->unbind_mgmt = NULL;
	udi_cb_free(UDI_GCB(cb));
	if (m != NULL)
		udi_devmgmt_ack(m, 0, UDI_OK);
}

/* ---- management ---------------------------------------------------------- */

static void
bf_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t resource_level)
{
	(void)resource_level;
	udi_usage_res(cb);
}

static void
bf_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	bf_rdata_t *rd = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->bound) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			break;
		}
		cb->attr_valid_length = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, BF_OPS_DISP);
		break;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		break;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		break;
	}
}

static void
bf_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t mgmt_op, udi_ubit8_t parent_id)
{
	bf_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (mgmt_op != UDI_DMGMT_UNBIND || rd->unbind_mgmt != NULL ||
	    rd->bind_cb == NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->unbind_mgmt = cb;
	teardown_try(rd);
}

static void
bf_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	bf_rdata_t *rd = UDI_GCB(cb)->context;

	release_all(rd);	/* a failed bind left them */
	if (rd->gcb != NULL)
		udi_cb_free(rd->gcb);
	rd->gcb = NULL;
	udi_final_cleanup_ack(cb);
}

/* ---- parent (bus) bind --------------------------------------------------- */

static void bind_step(bf_rdata_t *rd);

/* a failed bind completes once its log messages are written (log_gcb
 * is freed with the rest) */
static void
bind_fail_try(bf_rdata_t *rd)
{
	udi_cb_t *ev = rd->active_cb;

	if (rd->fail_st == UDI_OK || rd->log_busy)
		return;
	rd->active_cb = NULL;
	release_all(rd);	/* nothing else asynchronous is out */
	udi_channel_event_complete(UDI_MCB(ev, udi_channel_event_cb_t),
				   rd->fail_st);
	rd->fail_st = UDI_OK;
}

static void
bind_finish(bf_rdata_t *rd, udi_status_t st)
{
	udi_cb_t *ev = rd->active_cb;

	if (st != UDI_OK) {
		rd->fail_st = st;
		bind_fail_try(rd);
		return;
	}
	rd->active_cb = NULL;
	rd->bound = TRUE;
	udi_channel_event_complete(UDI_MCB(ev, udi_channel_event_cb_t), st);
}

static void
bf_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	bf_rdata_t *rd = UDI_GCB(cb)->context;

	switch (cb->event) {
	case UDI_CHANNEL_BOUND:
		rd->active_cb = UDI_GCB(cb);
		rd->bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb,
				      udi_bus_bind_cb_t);
		udi_bus_bind_req(rd->bind_cb);
		break;
	default:
		udi_channel_event_complete(cb, UDI_OK);
		break;
	}
}

/* the bind steps, in order (rd->step) */
enum {
	S_GCB, S_MBGCB, S_TICK, S_LOG, S_ATTR, S_MEM, S_FBMEM, S_PIO, S_ISR,
	S_PATH, S_CONSTR, S_DMA, S_INFO, S_INTR, S_EDID, S_POOL, S_FBPIO,
	S_DONE
};

static void
bf_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		udi_ubit8_t endianness, udi_status_t st)
{
	bf_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_dma_constraints_free(constraints);
		bind_finish(rd, st);
		return;
	}
	rd->constraints = constraints;
	rd->mb.owner = rd;
	rd->step = S_GCB;
	bind_step(rd);
}

static void
bind_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	bf_rdata_t *rd = gcb->context;

	switch (rd->step) {
	case S_GCB:
		new_cb->context = rd;
		rd->gcb = new_cb;
		break;
	case S_MBGCB:
		new_cb->context = &rd->mb;
		rd->mb.gcb = new_cb;
		break;
	case S_TICK:
		new_cb->context = &rd->mb;
		rd->mb.tick = new_cb;
		break;
	default:
		new_cb->context = rd;
		rd->log_gcb = new_cb;
		break;
	}
	rd->step++;
	bind_step(rd);
}

/* the platform attributes read at bind, in order */
static const char *const plat_attrs[] = {
	"bus_type", "plat_nreg", "plat_reg0_size", "plat_reg1_size",
	"plat_reg1_base"
};

static void
bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	bf_rdata_t *rd = gcb->context;
	udi_ubit32_t v = (type == UDI_ATTR_UBIT32 && len == 4) ?
		UDI_ATTR32_GET(rd->attr) : 0;
	int i = rd->n_event;	/* reused as the attribute index */

	switch (i) {
	case 0:
		rd->platform = type == UDI_ATTR_STRING &&
			udi_strcmp((char *)rd->attr, "platform") == 0;
		break;
	case 1:
		rd->nreg = v;
		break;
	case 2:
		rd->reg0_size = v;
		break;
	case 3:
		rd->win_size = v;
		break;
	default:
		/* 8 bytes little-endian; above 4 GiB is no window of ours */
		if (type == UDI_ATTR_ARRAY8 && len == 8 &&
		    (rd->attr[4] | rd->attr[5] | rd->attr[6] | rd->attr[7])
		    == 0) {
			rd->win_base = (udi_ubit32_t)rd->attr[0] |
				(udi_ubit32_t)rd->attr[1] << 8 |
				(udi_ubit32_t)rd->attr[2] << 16 |
				(udi_ubit32_t)rd->attr[3] << 24;
			rd->win_base_known = TRUE;
		}
		break;
	}
	if (++rd->n_event < (int)NELEM(plat_attrs)) {
		udi_instance_attr_get(bind_attr_got, gcb,
				      plat_attrs[rd->n_event], 0, rd->attr,
				      sizeof (rd->attr));
		return;
	}
	rd->n_event = 0;
	if (!rd->platform || rd->nreg < 1 || rd->reg0_size < MBOX_REGS_LEN) {
		udi_debug_printf("bcmfb: not a mailbox node (platform %d, "
				 "%u reg, reg0 0x%x)\n", (int)rd->platform,
				 (unsigned)rd->nreg, (unsigned)rd->reg0_size);
		bind_finish(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (rd->nreg < 2)
		rd->win_size = 0;	/* no window: no framebuffer */
	rd->step++;
	bind_step(rd);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	bf_rdata_t *rd = gcb->context;

	if (rd->step == S_MEM)
		rd->mb.mem = mem;
	else
		rd->fbmem = mem;
	rd->step++;
	bind_step(rd);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	bf_rdata_t *rd = gcb->context;

	switch (rd->step) {
	case S_PIO:
		rd->mb.pio = h;
		break;
	case S_ISR:
		rd->isr = h;
		break;
	default:
		rd->fb = h;
		break;
	}
	rd->step++;
	bind_step(rd);
}

static void
bind_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	bf_rdata_t *rd = gcb->context;

	rd->path = path;
	rd->step++;
	bind_step(rd);
}

static void
bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st)
{
	bf_rdata_t *rd = gcb->context;

	rd->constraints = c;
	if (st != UDI_OK) {
		bind_finish(rd, st);
		return;
	}
	rd->step++;
	bind_step(rd);
}

static void
bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	     udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	bf_rdata_t *rd = gcb->context;

	(void)gap;
	(void)must_swap;	/* the buffer is written bytewise, LE */
	rd->mb.dma = h;
	if (mem == NULL || !single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < MBOX_BUF_SIZE ||
	    (sg->scgth_elements.el32p[0].block_busaddr & 15) != 0) {
		udi_debug_printf("bcmfb: property buffer unusable\n");
		bind_finish(rd, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->mb.buf = mem;
	rd->mb.bus = sg->scgth_elements.el32p[0].block_busaddr;
	rd->step++;
	bind_step(rd);
}

/* the bind-time facts: one property call, before the interrupt */
static void
info_done(void *owner, udi_status_t st)
{
	bf_rdata_t *rd = owner;
	bcm_mbox_t *mb = &rd->mb;
	udi_ubit32_t *t = &rd->tag[T_PHYS], v, a[8];
	int i;

	if (st != UDI_OK) {
		log_two(rd, UDI_LOG_ERROR, MSG_NO_FW, (udi_ubit32_t)st, 0);
		bind_finish(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	/* tag[0..7] hold the 8 tags' offsets (see S_INFO) */
	if ((v = bcm_prop_resp(mb, t[0], 4)) != 0)
		rd->fw_rev = bcm_get32(mb, v);
	if ((v = bcm_prop_resp(mb, t[1], 4)) != 0)
		rd->board_model = bcm_get32(mb, v);
	if ((v = bcm_prop_resp(mb, t[2], 4)) != 0)
		rd->board_rev = bcm_get32(mb, v);
	if ((v = bcm_prop_resp(mb, t[3], 6)) != 0)
		for (i = 0; i < 6; i++)
			rd->mac[i] = mb->buf[v + i];
	if ((v = bcm_prop_resp(mb, t[4], 8)) != 0) {
		rd->serial_lo = bcm_get32(mb, v);
		rd->serial_hi = bcm_get32(mb, v + 4);
	}
	if ((v = bcm_prop_resp(mb, t[5], 8)) != 0) {
		rd->arm_base = bcm_get32(mb, v);
		rd->arm_size = bcm_get32(mb, v + 4);
	}
	if ((v = bcm_prop_resp(mb, t[6], 8)) != 0) {
		rd->vc_base = bcm_get32(mb, v);
		rd->vc_size = bcm_get32(mb, v + 4);
	}
	if ((v = bcm_prop_resp(mb, t[7], 8)) != 0) {
		a[0] = bcm_get32(mb, v);
		a[1] = bcm_get32(mb, v + 4);
		if (a[0] >= BF_MIN_SIZE && a[1] >= BF_MIN_SIZE &&
		    a[0] <= 4096 && a[1] <= 4096) {
			rd->max_w = (udi_ubit16_t)a[0];
			rd->max_h = (udi_ubit16_t)a[1];
		}
	}
	if (rd->max_w == 0) {
		rd->max_w = BF_DFLT_W;
		rd->max_h = BF_DFLT_H;
		log_two(rd, UDI_LOG_WARNING, MSG_BAD_MAX, BF_DFLT_W, BF_DFLT_H);
	}
	a[0] = rd->fw_rev;
	a[1] = rd->fw_rev;
	a[2] = rd->board_model;
	a[3] = rd->board_rev;
	log_msg(rd, UDI_LOG_INFORMATION, MSG_FW_INFO, a, 4);
	for (i = 0; i < 6; i++)
		a[i] = rd->mac[i];
	a[6] = rd->serial_hi;
	a[7] = rd->serial_lo;
	log_msg(rd, UDI_LOG_INFORMATION, MSG_BOARD_ID, a, 8);
	a[0] = rd->arm_base;
	a[1] = rd->arm_size;
	a[2] = rd->vc_base;
	a[3] = rd->vc_size;
	log_msg(rd, UDI_LOG_INFORMATION, MSG_MEMORY, a, 4);
	/* register set 1's CPU address: the platform's, else the firmware's
	   VC memory base (the window is defined to start there) */
	if (!rd->win_base_known)
		rd->win_base = rd->vc_base;
	rd->step++;
	bind_step(rd);
}

static void
irq_on_done(void *owner, udi_status_t st)
{
	bf_rdata_t *rd = owner;

	if (st != UDI_OK)
		rd->irq_on = FALSE;
	rd->step++;
	bind_step(rd);
}

static void
bind_event_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	bf_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_event < BF_N_EVENT) {
		udi_cb_alloc(bind_event_got, gcb, BF_CB_EVENT, rd->intr_chan);
		return;
	}
	rd->irq_on = TRUE;
	bcm_mbox_config(&rd->mb, MBOX_IRQ_DATA, irq_on_done);
}

static void
bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	bf_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = BF_N_EVENT;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
bind_intr_chan(udi_cb_t *gcb, udi_channel_t ch)
{
	bf_rdata_t *rd = gcb->context;

	rd->intr_chan = ch;
	udi_cb_alloc(bind_intr_attach, gcb, BF_CB_INTR,
		     UDI_GCB(rd->bind_cb)->channel);
}

static void
bf_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	bf_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		/* the polling tick does the work */
		log_two(rd, UDI_LOG_WARNING, MSG_POLLED, (udi_ubit32_t)st, 0);
		udi_channel_close(rd->intr_chan);
		rd->intr_chan = UDI_NULL_CHANNEL;
		rd->step++;
		bind_step(rd);
		return;
	}
	rd->intr_attached = TRUE;
	rd->isr = UDI_NULL_PIO_HANDLE;	/* the bridge's now */
	rd->n_event = 0;
	udi_cb_alloc(bind_event_got, rd->gcb, BF_CB_EVENT, rd->intr_chan);
}

static void
edid_done(void *owner, udi_status_t st)
{
	bf_rdata_t *rd = owner;
	bcm_mbox_t *mb = &rd->mb;
	udi_ubit32_t v = st == UDI_OK ? bcm_prop_resp(mb, rd->tag[T_PHYS], 8 +
				UDI_X_EDID_LEN) : 0;
	int i;

	/* optional: QEMU and composite output have none */
	if (v != 0 && bcm_get32(mb, v) == 0 && bcm_get32(mb, v + 4) == 0) {
		for (i = 0; i < UDI_X_EDID_LEN; i++)
			rd->edid[i] = mb->buf[v + 8 + i];
		rd->edid_ok = udi_x_edid_valid(rd->edid);
	}
	if (rd->edid_ok)
		log_two(rd, UDI_LOG_INFORMATION, MSG_EDID,
		     (udi_ubit32_t)rd->edid[8] << 8 | rd->edid[9],
		     (udi_ubit32_t)rd->edid[11] << 8 | rd->edid[10]);
	build_modes(rd);
	rd->pool_pages = 2;
	rd->step++;
	bind_step(rd);
}

static void
release_done(void *owner, udi_status_t st)
{
	bf_rdata_t *rd = owner;

	(void)st;
	rd->step = S_DONE;
	bind_step(rd);
}

/* a pool unusable for its size: one page instead of two, else give up */
static void
pool_retry(bf_rdata_t *rd, udi_status_t st)
{
	if (rd->pool_pages == 2) {
		rd->pool_pages = 1;	/* no double buffering at max size */
		bind_step(rd);		/* S_POOL again */
		return;
	}
	log_two(rd, UDI_LOG_ERROR, MSG_POOL_FAIL, (udi_ubit32_t)st, 0);
	rd->step = S_DONE;
	bind_step(rd);
}

/*
 * The pool: 2 max_h lines of our pitch for max_w at 32 bpp, which every
 * mode fits in, with a second page at the largest mode (one page if the
 * firmware cannot).
 */
static void
pool_done(void *owner, udi_status_t st)
{
	bf_rdata_t *rd = owner;
	bcm_mbox_t *mb = &rd->mb;
	udi_ubit32_t a = 0, p = 0, v = 0;
	udi_ubit32_t bus, phys, size, pitch, vh, want;

	if (st == UDI_OK) {
		a = bcm_prop_resp(mb, rd->tag[T_ALLOC], 8);
		p = bcm_prop_resp(mb, rd->tag[T_PITCH], 4);
		v = bcm_prop_resp(mb, rd->tag[T_VIRT], 8);
	}
	if (a == 0 || p == 0 || v == 0 || bcm_get32(mb, a) == 0) {
		pool_retry(rd, st);
		return;
	}
	bus = bcm_get32(mb, a);
	size = bcm_get32(mb, a + 4);
	pitch = bcm_get32(mb, p);
	vh = bcm_get32(mb, v + 4);
	phys = MBOX_BUS_TO_PHYS(bus);
	want = own_pitch(rd->max_w, 4) * rd->pool_pages * rd->max_h;
	if (rd->win_size == 0 || phys < rd->win_base ||
	    phys - rd->win_base > rd->win_size ||
	    size > rd->win_size - (phys - rd->win_base)) {
		udi_ubit32_t x[4];

		x[0] = bus;
		x[1] = size;
		x[2] = rd->win_base;
		x[3] = rd->win_size;
		log_msg(rd, UDI_LOG_ERROR, rd->win_size == 0 ? MSG_NO_WINDOW :
			MSG_POOL_OUT, x, 4);
		/* not ours to use: give it back */
		bcm_prop_begin(mb);
		(void)bcm_prop_tag(mb, TAG_FB_RELEASE, 0, NULL, 0);
		bcm_prop_end(mb);
		bcm_mbox_call(mb, release_done);
		return;
	}
	if (size < want || (phys & (BF_FB_ALIGN - 1)) != 0 ||
	    pitch < own_pitch(rd->max_w, 4) || pitch % 4 != 0 ||
	    pitch > size / ((udi_ubit32_t)rd->pool_pages * rd->max_h) ||
	    vh < (udi_ubit32_t)rd->pool_pages * rd->max_h) {
		pool_retry(rd, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->pool_phys = phys;
	rd->pool_off = phys - rd->win_base;
	rd->pool_size = size;
	/* the pool is the scanout now: page 0 at max size, 32 bpp */
	rd->lit = TRUE;
	rd->blanked = FALSE;
	rd->w = rd->max_w;
	rd->h = rd->max_h;
	rd->vw = (udi_ubit16_t)(own_pitch(rd->max_w, 4) / 4);
	rd->vh = (udi_ubit16_t)pool_lines(vh, size, pitch);
	rd->fmt = UDI_X_DISPLAY_FMT_XRGB8888;
	rd->pitch = pitch;
	rd->scan_off = 0;
	{
		udi_ubit32_t x[4];

		x[0] = bus;
		x[1] = size;
		x[2] = rd->pool_off;
		x[3] = pitch;
		log_msg(rd, UDI_LOG_INFORMATION, MSG_POOL, x, 4);
	}
	rd->step++;
	bind_step(rd);
}

static void
bind_step(bf_rdata_t *rd)
{
	udi_cb_t *gcb = rd->active_cb;
	bcm_mbox_t *mb = &rd->mb;
	udi_ubit32_t *t;
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT,
		  UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 4 },	/* 16 bytes */
		{ UDI_DMA_ELEMENT_LENGTH_BITS, 11 }
	};

	switch (rd->step) {
	case S_GCB:
	case S_MBGCB:
	case S_TICK:
	case S_LOG:
		udi_cb_alloc(bind_cb_got, gcb, BF_CB_GCB, UDI_NULL_CHANNEL);
		return;
	case S_ATTR:
		rd->n_event = 0;
		udi_instance_attr_get(bind_attr_got, gcb, plat_attrs[0], 0,
				      rd->attr, sizeof (rd->attr));
		return;
	case S_MEM:
		udi_mem_alloc(bind_mem_got, gcb, MBOX_MEM_SIZE,
			      UDI_MEM_MOVABLE);
		return;
	case S_FBMEM:
		udi_mem_alloc(bind_mem_got, gcb, FB_MEM_SIZE, UDI_MEM_MOVABLE);
		return;
	case S_PIO:
		udi_pio_map(bind_pio_got, gcb, BF_REGS, 0, MBOX_REGS_LEN,
			    bcm_mbox_list, BCM_MBOX_NELEM(bcm_mbox_list),
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
		return;
	case S_ISR:
		udi_pio_map(bind_pio_got, gcb, BF_REGS, 0, MBOX_REGS_LEN,
			    bcm_mbox_isr_list,
			    BCM_MBOX_NELEM(bcm_mbox_isr_list),
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
		return;
	case S_PATH:
		udi_buf_path_alloc(bind_path_got, gcb);
		return;
	case S_CONSTR:
		udi_dma_constraints_attr_set(bind_constraints, gcb,
					     rd->constraints, attrs,
					     NELEM(attrs), 0);
		return;
	case S_DMA:
		udi_dma_mem_alloc(bind_dma_got, gcb, rd->constraints,
				  UDI_DMA_IN | UDI_DMA_OUT |
				  UDI_DMA_LITTLE_ENDIAN, 1, MBOX_BUF_SIZE, 0);
		return;
	case S_INFO:
		/* polled: the interrupt is attached only once the firmware
		   has answered, so a dead mailbox fails the bind cleanly */
		t = &rd->tag[T_PHYS];
		bcm_prop_begin(mb);
		t[0] = bcm_prop_tag(mb, TAG_FW_REVISION, 4, NULL, 0);
		t[1] = bcm_prop_tag(mb, TAG_BOARD_MODEL, 4, NULL, 0);
		t[2] = bcm_prop_tag(mb, TAG_BOARD_REVISION, 4, NULL, 0);
		t[3] = bcm_prop_tag(mb, TAG_BOARD_MAC, 6, NULL, 0);
		t[4] = bcm_prop_tag(mb, TAG_BOARD_SERIAL, 8, NULL, 0);
		t[5] = bcm_prop_tag(mb, TAG_ARM_MEMORY, 8, NULL, 0);
		t[6] = bcm_prop_tag(mb, TAG_VC_MEMORY, 8, NULL, 0);
		t[7] = bcm_prop_tag(mb, TAG_FB_GET_PHYS, 8, NULL, 0);
		bcm_prop_end(mb);
		bcm_mbox_call(mb, info_done);
		return;
	case S_INTR:
		udi_channel_spawn(bind_intr_chan, gcb, gcb->channel, 0,
				  BF_OPS_IRQ, rd);
		return;
	case S_EDID:
		bcm_prop_begin(mb);
		rd->tag[T_PHYS] = bcm_prop_tag1(mb, TAG_GET_EDID_BLOCK,
						8 + UDI_X_EDID_LEN, 0);
		bcm_prop_end(mb);
		bcm_mbox_call(mb, edid_done);
		return;
	case S_POOL:
		bcm_prop_begin(mb);
		rd->tag[T_PHYS] = bcm_prop_tag2(mb, TAG_FB_SET_PHYS,
						rd->max_w, rd->max_h);
		rd->tag[T_VIRT] = bcm_prop_tag2(mb, TAG_FB_SET_VIRT,
						own_pitch(rd->max_w, 4) / 4,
						(udi_ubit32_t)rd->pool_pages *
						rd->max_h);
		rd->tag[T_DEPTH] = bcm_prop_tag1(mb, TAG_FB_SET_DEPTH, 4, 32);
		rd->tag[T_ORDER] = bcm_prop_tag1(mb, TAG_FB_SET_PIXEL_ORDER, 4,
						 BF_ORDER_32);
		rd->tag[T_VOFF] = bcm_prop_tag2(mb, TAG_FB_SET_VIRT_OFFSET,
						0, 0);
		rd->tag[T_ALLOC] = bcm_prop_tag1(mb, TAG_FB_ALLOCATE, 8,
						 BF_FB_ALIGN);
		rd->tag[T_PITCH] = bcm_prop_tag(mb, TAG_FB_GET_PITCH, 4,
						 NULL, 0);
		bcm_prop_end(mb);
		bcm_mbox_call(mb, pool_done);
		return;
	case S_FBPIO:
		udi_pio_map(bind_pio_got, gcb, BF_WINDOW, rd->pool_off,
			    rd->pool_size, fb_list, NELEM(fb_list),
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
		return;
	default:
		if (rd->fb != UDI_NULL_PIO_HANDLE) {
			udi_ubit32_t x[3];

			rd->pool_ok = TRUE;
			x[0] = rd->max_w;
			x[1] = rd->max_h;
			x[2] = (udi_ubit32_t)rd->n_modes;
			log_msg(rd, UDI_LOG_INFORMATION, MSG_DISPLAY, x, 3);
		}
		bind_finish(rd, UDI_OK);
		return;
	}
}

/* ---- init ---------------------------------------------------------------- */

static udi_mgmt_ops_t bf_mgmt_ops = {
	bf_usage_ind,
	bf_enumerate_req,
	bf_devmgmt_req,
	bf_final_cleanup_req
};

static udi_bus_device_ops_t bf_bus_dev_ops = {
	bf_bus_channel_event_ind,
	bf_bus_bind_ack,
	bf_bus_unbind_ack,
	bf_intr_attach_ack,
	bf_intr_detach_ack
};

static udi_intr_handler_ops_t bf_intr_ops = {
	bf_intr_channel_event_ind,
	bf_intr_event_ind
};

static udi_x_display_provider_ops_t bf_disp_ops = {
	bf_disp_channel_event_ind,
	bf_bind_req,
	bf_unbind_req,
	bf_connector_req,
	bf_modes_req,
	bf_modeset_req,
	bf_flip_req,
	bf_flush_req,
	bf_ctrl_req,
	bf_event_res
};

static udi_ubit8_t bf_flags[10] = { 0 };

static udi_primary_init_t bf_primary_init = {
	&bf_mgmt_ops,
	bf_flags,		/* mgmt op flags */
	0,			/* mgmt scratch */
	0,			/* enumeration attr list length */
	sizeof (bf_rdata_t),
	0,			/* child data */
	0			/* per-parent paths */
};

static udi_ops_init_t bf_ops_init_list[] = {
	{ BF_OPS_DEV, BF_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bf_bus_dev_ops, bf_flags },
	{ BF_OPS_DISP, BF_META_DISP, UDI_X_DISPLAY_PROVIDER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bf_disp_ops, bf_flags },
	{ BF_OPS_IRQ, BF_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bf_intr_ops, bf_flags },
	{ 0 }
};

static udi_cb_init_t bf_cb_init_list[] = {
	{ BF_CB_BUS_BIND, BF_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ BF_CB_INTR, BF_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ BF_CB_EVENT, BF_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ BF_CB_DETACH, BF_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};

static udi_gcb_init_t bf_gcb_init_list[] = {
	{ BF_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&bf_primary_init,
	NULL,			/* secondary regions */
	bf_ops_init_list,
	bf_cb_init_list,
	bf_gcb_init_list,
	NULL			/* cb_select_list */
};
