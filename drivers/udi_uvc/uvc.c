/*	$OpenBSD: uvideo.c,v 1.270 2026/12/10 10:28:01 mglocker Exp $ */

/*
 * drivers/udi_uvc/uvc.c -- UDI USB Video Class (UVC 1.0/1.1) camera
 * driver.  One instance per VideoStreaming interface (class 0x0E,
 * subclass 0x02).
 *
 * Parent: udi_usbd through udi_usbdi (we are its client).
 * Child:  one, through udi_x_video (we are its provider).
 *
 * A port of OpenBSD's uvideo(4) (sys/dev/usb/uvideo.c rev 1.270) to UDI:
 * the descriptor walk (uvideo_vc_parse_desc*, uvideo_vs_parse_desc*),
 * the PROBE/COMMIT negotiation (uvideo_vs_negotiation and the nearest
 * discrete frame interval), the payload header decode
 * (uvideo_vs_decode_stream_header) and the processing-unit control
 * table (uvideo_ctrls) are ported; see PROVENANCE.md.  What is new: the
 * UDI structure (asynchronous control requests, isochronous transfers
 * through udi_usbdi, frames as UDI buffers to a udi_x_video client),
 * binding to the VideoStreaming interface rather than VideoControl (the
 * VC interface's descriptors are found through its VC header's
 * baInterfaceNr; its class requests go on the shared default pipe), and
 * a frame that ends on an FID toggle without EOF is delivered (flagged
 * ERROR if short) instead of dropped.  No decoding: YUYV and MJPEG are
 * passed through.  Strict ISO C90, one region.
 *
 * Copyright (c) 2008 Robert Nagy <robert@openbsd.org>
 * Copyright (c) 2008 Marcus Glocker <mglocker@openbsd.org>
 * UDI port: Copyright (c) 2026 the UDI-X port authors.
 *
 * Permission to use, copy, modify, and distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 */

#define UDI_VERSION 0x101
#ifndef UDI_USBDI_VERSION
#define UDI_USBDI_VERSION 0x091
#endif
#ifndef UDI_X_VIDEO_VERSION
#define UDI_X_VIDEO_VERSION 0x091
#endif
#include <udi.h>
#include <udi_usbdi.h>
#include <udi_x_video.h>

#define UVC_META_DI		1	/* udi_usbdi: parent */
#define UVC_META_VID		2	/* udi_x_video: child (we provide) */

#define UVC_OPS_DI		1
#define UVC_OPS_VID		2

#define UVC_CB_DI_BIND		1
#define UVC_CB_DI_INTFC		2
#define UVC_CB_DI_XFER		3
#define UVC_CB_DI_PIPE		4
#define UVC_CB_VID_FRAME	5
#define UVC_CB_GCB		6
#define UVC_CB_VID_EVENT	7	/* the reserved GONE event cb */

/* tunables */
#ifndef UVC_NXFER
#define UVC_NXFER		4	/* isochronous transfers in flight */
#endif
#ifndef UVC_NPKT
#define UVC_NPKT		32	/* packets a transfer */
#endif
#define UVC_N_FRAME		4	/* frame cbs we own */
#define UVC_STAGE		16384	/* payload staging, bytes */
#define UVC_MAX_MODE		16
#define UVC_MAX_ALT		8
#define UVC_JOBQ		8
#define UVC_CTL_TIMEOUT		1000	/* ms */
#define UVC_N_ATTR		4

/* USB 2.0 chapter 9 */
#define DESC_INTERFACE		4
#define DESC_ENDPOINT		5
#define DESC_IFACE_ASSOC	11

/* UVC 1.1 (uvideo.h) */
#define UDESC_CS_INTERFACE	0x24
#define UICLASS_VIDEO		0x0E
#define UISUBCLASS_VC		0x01
#define UISUBCLASS_VS		0x02
#define VC_HEADER		0x01
#define VC_PROCESSING_UNIT	0x05
#define VS_FORMAT_UNCOMPRESSED	0x04
#define VS_FRAME_UNCOMPRESSED	0x05
#define VS_FORMAT_MJPEG		0x06
#define VS_FRAME_MJPEG		0x07
#define SET_CUR			0x01
#define GET_CUR			0x81
#define GET_MIN			0x82
#define GET_MAX			0x83
#define GET_RES			0x84
#define GET_DEF			0x87
#define UVIDEO_SET_IF		0x21
#define UVIDEO_GET_IF		0xA1
#define VS_PROBE_CONTROL	0x01
#define VS_COMMIT_CONTROL	0x02
#define UVIDEO_SH_MIN_LEN	2
#define UVIDEO_SH_FLAG_FID	(1 << 0)
#define UVIDEO_SH_FLAG_EOF	(1 << 1)
#define UVIDEO_SH_FLAG_PTS	(1 << 2)
#define UVIDEO_SH_FLAG_SCR	(1 << 3)
#define UVIDEO_SH_FLAG_ERR	(1 << 6)

/* probe/commit (UVC 1.1 table 4-47) offsets */
#define PC_HINT			0
#define PC_FORMAT		2
#define PC_FRAME		3
#define PC_INTERVAL		4
#define PC_MAX_FRAME		18
#define PC_MAX_PAYLOAD		22
#define PC_LEN_MAX		48

#ifdef UVC_DEBUG
#define DPRINTF(args) udi_debug_printf args
#else
#define DPRINTF(args) ((void)0)
#endif

/*
 * Processing-unit controls: port of uvideo_ctrls[] (uvideo.h), the bit
 * in the PU's bmControls, the selector, the size and the signedness,
 * indexed by UDI_X_VIDEO_CTRL_* - 1.
 */
static const struct {
	udi_ubit8_t	bit, selector, size, sign;
} uvc_ctrls[UDI_X_VIDEO_CTRL_MAX] = {
	{ 0, 0x02, 2, 1 },	/* BRIGHTNESS	PU_BRIGHTNESS_CONTROL */
	{ 1, 0x03, 2, 0 },	/* CONTRAST	PU_CONTRAST_CONTROL */
	{ 2, 0x06, 2, 1 },	/* HUE		PU_HUE_CONTROL */
	{ 3, 0x07, 2, 0 },	/* SATURATION	PU_SATURATION_CONTROL */
	{ 4, 0x08, 2, 0 },	/* SHARPNESS	PU_SHARPNESS_CONTROL */
	{ 5, 0x09, 2, 0 },	/* GAMMA	PU_GAMMA_CONTROL */
	{ 9, 0x04, 2, 0 },	/* GAIN		PU_GAIN_CONTROL */
	{ 10, 0x05, 1, 0 },	/* POWER_LINE	PU_POWER_LINE_FREQUENCY */
	{ 8, 0x01, 2, 0 },	/* BACKLIGHT	PU_BACKLIGHT_COMPENSATION */
	{ 6, 0x0A, 2, 0 }	/* WB_TEMP	PU_WHITE_BALANCE_TEMPERATURE */
};

/* ---- state ------------------------------------------------------------- */

struct uvc_rdata;

typedef struct {
	struct uvc_rdata *rd;
	udi_ubit32_t	child_ID;
} uvc_chan_t;

typedef struct {
	udi_ubit8_t	fmt_index, frame_index;
	udi_boolean_t	mjpeg, continuous;
	udi_ubit8_t	bpp, n_int;
	udi_ubit16_t	w, h;
	udi_ubit32_t	fourcc;
	udi_ubit32_t	max_size;
	udi_ubit32_t	def_ival;
	udi_ubit32_t	ival[UDI_X_VIDEO_MAX_INTERVALS];
} uvc_mode_t;

typedef struct {
	udi_ubit8_t	alt, ep;
	udi_ubit32_t	payload;
} uvc_alt_t;

/* the isochronous transfer slot an ack belongs to (initiator_context) */
typedef struct {
	struct uvc_rdata *rd;
	int		i;
} uvc_xslot_t;

enum { A_NONE, A_BIND, A_DESC, A_DONE, A_FAILED };
enum { C_NONE, C_BINDING, C_BOUND, C_UNBINDING };
enum { T_RUN, T_DRAIN, T_ALT0, T_CLOSE, T_UNBIND, T_DONE };
enum { J_NONE, J_START, J_STOP, J_CTRL };
/* job steps */
enum {
	S_ABORT, S_ALT0, S_FREE,		/* stop */
	S_PROBE_SET, S_PROBE_GET, S_COMMIT, S_ALT, S_BUFS, S_GO,	/* start */
	S_CTL						/* ctrl */
};
/* packet processing state */
enum { P_HDR, P_DATA, P_NEXT };

typedef struct uvc_rdata {
	udi_init_context_t init_context;

	/* parent (udi_usbdi) */
	udi_cb_t	*bound_cb;
	udi_channel_t	di_chan;
	udi_buf_path_t	buf_path;
	udi_boolean_t	have_path;
	udi_usbdi_bind_cb_t *bind_cb;
	udi_usbdi_intfc_cb_t *intfc_cb;
	udi_usbdi_xfer_cb_t *ctl_cb;
	udi_usbdi_pipe_cb_t *pipe_cb;
	udi_usbdi_xfer_cb_t *xf[UVC_NXFER];
	uvc_xslot_t	xslot[UVC_NXFER];
	udi_cb_t	*gcb;		/* staging flushes */
	udi_ubit8_t	*stage;		/* UVC_STAGE bytes */
	int		attach;
	udi_boolean_t	di_bound, gone;
	udi_boolean_t	ctl_busy, intfc_busy, pipe_busy;

	/* descriptors */
	udi_ubit8_t	vs_intfc, vc_intfc, speed;
	udi_ubit8_t	pu_id;
	udi_ubit16_t	bcd_uvc, vid, pid;
	udi_ubit32_t	pu_ctrls;	/* bmControls of the PU */
	udi_ubit32_t	clock_hz;
	udi_ubit8_t	probe_len;
	int		n_modes, n_alts;
	uvc_mode_t	mode[UVC_MAX_MODE];
	uvc_alt_t	alts[UVC_MAX_ALT];

	/* jobs: stream and control requests, one at a time */
	int		job, jstep, jsub;
	udi_cb_t	*job_cb;
	udi_cb_t	*jq[UVC_JOBQ];
	udi_ubit8_t	jq_kind[UVC_JOBQ];	/* J_START (stream) / J_CTRL */
	int		jq_head, jq_len;
	udi_ubit8_t	probe[PC_LEN_MAX];
	udi_ubit8_t	ctl_out[PC_LEN_MAX];
	udi_ubit8_t	ctl_in[PC_LEN_MAX];
	udi_ubit8_t	ctl_res;
	udi_ubit32_t	ctl_act;
	udi_sbit32_t	cval[5];

	/* stream */
	udi_boolean_t	streaming, stopping;
	int		cur_mode;
	udi_ubit32_t	interval, max_frame, payload;
	udi_ubit8_t	alt, ep;
	udi_boolean_t	x_busy[UVC_NXFER];
	int		n_bufs;		/* transfers with buffers */
	udi_timestamp_t	t_start;

	/* processing completed transfers, in order */
	int		dq[UVC_NXFER];
	int		dq_head, dq_len;
	udi_boolean_t	p_busy, p_wait;
	int		p_x, p_pkt, p_st;
	udi_ubit32_t	p_poff, p_hl, p_n;
	udi_ubit8_t	p_fl;
	udi_ubit8_t	p_rec[UVC_NPKT * UDI_USB_ISOC_REC];

	/* the frame being assembled */
	udi_boolean_t	f_active, f_err, err_next, f_has_pts, have_last;
	udi_ubit8_t	f_fid, last_fid;
	udi_ubit32_t	f_len, f_pts, st_n, seq;
	udi_ubit32_t	f_scr_stc;	/* the frame's last SCR, or 0 */
	udi_ubit16_t	f_scr_sof;
	udi_buf_t	*f_buf;
	udi_boolean_t	fe_pending;	/* deliver after the flush */
	udi_boolean_t	dropped;
	unsigned	n_frames, n_err_frames, n_dropped;

	/* the child */
	int		child;
	udi_channel_t	child_chan;
	udi_x_video_bind_cb_t *child_unbind;
	udi_x_video_frame_cb_t *fr_free[UVC_N_FRAME];
	int		n_fr, n_fr_free;
	udi_x_video_event_cb_t *ev_cb;	/* the reserved GONE cb, when home */
	udi_boolean_t	ev_out;		/* it is with the client */
	udi_boolean_t	gone_pending, gone_sent;
	udi_boolean_t	gone_due;	/* DETACHED: GONE once no job runs */

	/* management */
	udi_mgmt_cb_t	*unbind_mgmt;
	int		teardown;
	udi_enumerate_cb_t *enum_new;
	int		enum_pos;
} uvc_rdata_t;

static void job_kick(uvc_rdata_t *rd);
static void job_step(uvc_rdata_t *rd);
static void proc_run(uvc_rdata_t *rd);
static void teardown_step(uvc_rdata_t *rd);
static void child_unbind_try(uvc_rdata_t *rd);
static void send_gone(uvc_rdata_t *rd);
static void gone_try(uvc_rdata_t *rd);

/* ---- helpers --------------------------------------------------------------- */

static udi_ubit16_t
le16(const udi_ubit8_t *p)
{
	return (udi_ubit16_t)(p[0] | (p[1] << 8));
}

static udi_ubit32_t
le32(const udi_ubit8_t *p)
{
	return (udi_ubit32_t)p[0] | ((udi_ubit32_t)p[1] << 8) |
		((udi_ubit32_t)p[2] << 16) | ((udi_ubit32_t)p[3] << 24);
}

static void
put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

static void ctl_out_got(udi_cb_t *gcb, udi_buf_t *buf);

/*
 * A request on the default pipe; its ack calls job_step.  out: len bytes
 * to send (host to device), else len bytes asked for.
 */
static void
ctl_req(uvc_rdata_t *rd, udi_ubit8_t type, udi_ubit8_t req,
	udi_ubit16_t value, udi_ubit16_t index, udi_ubit16_t len,
	const udi_ubit8_t *out)
{
	udi_usbdi_xfer_cb_t *x = rd->ctl_cb;

	x->ep_addr = 0;
	x->flags = (udi_ubit8_t)(UDI_USBDI_XFER_SETUP | ((type & 0x80) ?
		   UDI_USBDI_XFER_IN | UDI_USBDI_XFER_SHORT_OK : 0));
	x->result = UDI_USB_OK;
	x->setup[0] = type;
	x->setup[1] = req;
	x->setup[2] = (udi_ubit8_t)value;
	x->setup[3] = (udi_ubit8_t)(value >> 8);
	x->setup[4] = (udi_ubit8_t)index;
	x->setup[5] = (udi_ubit8_t)(index >> 8);
	x->setup[6] = (udi_ubit8_t)len;
	x->setup[7] = (udi_ubit8_t)(len >> 8);
	x->data_buf = NULL;
	x->length = len;
	x->actual = 0;
	x->timeout_ms = UVC_CTL_TIMEOUT;
	rd->ctl_busy = TRUE;
	if (out != NULL && len > 0) {
		udi_memcpy(rd->ctl_out, out, len);
		udi_buf_write(ctl_out_got, UDI_GCB(x), rd->ctl_out, len, NULL,
			      0, 0, rd->buf_path);
		return;
	}
	udi_usbdi_xfer_req(x);
}

static void
ctl_out_got(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_usbdi_xfer_cb_t *x = UDI_MCB(gcb, udi_usbdi_xfer_cb_t);

	x->data_buf = buf;
	udi_usbdi_xfer_req(x);
}

static void
ctl_done(uvc_rdata_t *rd, udi_usbdi_xfer_cb_t *x)
{
	udi_ubit32_t n = x->actual;

	rd->ctl_busy = FALSE;
	rd->ctl_res = x->result == UDI_USB_SHORT ? UDI_USB_OK : x->result;
	rd->ctl_act = n;
	udi_memset(rd->ctl_in, 0, sizeof rd->ctl_in);
	if ((x->flags & UDI_USBDI_XFER_IN) && x->data_buf != NULL) {
		if (n > sizeof rd->ctl_in)
			n = sizeof rd->ctl_in;
		if (n > x->data_buf->buf_size)
			n = (udi_ubit32_t)x->data_buf->buf_size;
		udi_buf_read(x->data_buf, 0, n, rd->ctl_in);
	}
	if (x->data_buf != NULL) {
		udi_buf_free(x->data_buf);
		x->data_buf = NULL;
	}
	if (rd->ctl_res == UDI_USB_NO_DEVICE)
		rd->gone = TRUE;
	if (rd->job != J_NONE)
		job_step(rd);
	else if (rd->teardown != T_RUN)
		teardown_step(rd);
}

static void
intfc_send(uvc_rdata_t *rd, udi_ubit8_t op, udi_ubit32_t bw)
{
	udi_usbdi_intfc_cb_t *c = rd->intfc_cb;

	c->op = op;
	c->alt_setting = 0;
	c->result = UDI_USB_OK;
	c->flags = 0;	/* (the byte was "reserved" before INTFC_CLAIM) */
	c->bandwidth = bw;
	rd->intfc_busy = TRUE;
	udi_usbdi_intfc_req(c);
}

/* ---- descriptors (port of uvideo_vc_parse_desc / uvideo_vs_parse_desc) -- */

/*
 * Our VS interface's format and frame descriptors (after its alt 0
 * interface descriptor, up to the next interface descriptor or IAD),
 * its alternate settings with an isochronous IN endpoint, and the VC
 * interface whose header lists it (clock, bcdUVC, processing unit).
 */
static const char *
parse_desc(uvc_rdata_t *rd, const udi_ubit8_t *d, udi_size_t len)
{
	udi_size_t o;
	int in_vs = 0, in_vc = 0, cur_alt = -1, cur_if = -1, i, k, nf = 0;
	udi_boolean_t vc_ours = FALSE, f_mjpeg = FALSE;
	udi_ubit8_t f_index = 0, f_bpp = 0;
	udi_ubit32_t f_fourcc = 0, n;
	uvc_mode_t *m;

	if (len < 18)
		return "no device descriptor";
	rd->vid = le16(d + 8);
	rd->pid = le16(d + 10);
	rd->n_modes = rd->n_alts = 0;
	rd->pu_id = 0;
	rd->pu_ctrls = 0;
	rd->vc_intfc = 0xFF;
	for (o = 18; o + 2 <= len && d[o] >= 2 && o + d[o] <= len;
	     o += d[o]) {
		const udi_ubit8_t *p = d + o;

		if (p[1] == DESC_IFACE_ASSOC) {
			in_vs = in_vc = 0;
			continue;
		}
		if (p[1] == DESC_INTERFACE && p[0] >= 9) {
			cur_if = p[2];
			cur_alt = p[3];
			in_vs = cur_if == rd->vs_intfc && cur_alt == 0;
			in_vc = p[5] == UICLASS_VIDEO &&
				p[6] == UISUBCLASS_VC && cur_alt == 0;
			vc_ours = FALSE;
			continue;
		}
		if (p[1] == DESC_ENDPOINT && p[0] >= 7 &&
		    cur_if == rd->vs_intfc && cur_alt > 0 &&
		    (p[2] & 0x80) && (p[3] & 3) == UDI_USB_EP_ISOC &&
		    rd->n_alts < UVC_MAX_ALT) {
			/* port of uvideo_vc_parse_max_packet_size */
			n = le16(p + 4);
			rd->alts[rd->n_alts].alt = (udi_ubit8_t)cur_alt;
			rd->alts[rd->n_alts].ep = p[2];
			rd->alts[rd->n_alts].payload =
				(n & 0x7FF) * (1 + ((n >> 11) & 3));
			rd->n_alts++;
			continue;
		}
		if (p[1] != UDESC_CS_INTERFACE || p[0] < 3)
			continue;
		if (in_vc && p[2] == VC_HEADER && p[0] >= 12) {
			/* uvideo_vc_parse_desc_header */
			vc_ours = FALSE;
			for (i = 0; i < p[11] && 12 + i < p[0]; i++)
				if (p[12 + i] == rd->vs_intfc)
					vc_ours = TRUE;
			if (vc_ours) {
				rd->vc_intfc = (udi_ubit8_t)cur_if;
				rd->bcd_uvc = le16(p + 3);
				rd->clock_hz = le32(p + 7);
			}
		} else if (in_vc && vc_ours && p[2] == VC_PROCESSING_UNIT &&
			   p[0] >= 8 && rd->pu_id == 0) {
			/* uvideo_vc_parse_desc_pu: the first PU */
			rd->pu_id = p[3];
			for (i = 0; i < p[7] && i < 4 && 8 + i < p[0]; i++)
				rd->pu_ctrls |= (udi_ubit32_t)p[8 + i] << (8 * i);
		} else if (in_vs && (p[2] == VS_FORMAT_UNCOMPRESSED ||
				     p[2] == VS_FORMAT_MJPEG)) {
			f_index = p[3];
			f_mjpeg = p[2] == VS_FORMAT_MJPEG;
			if (f_mjpeg) {
				f_bpp = 0;
				f_fourcc = UDI_X_VIDEO_FMT_MJPG;
			} else if (p[0] >= 23) {
				/* the GUID starts with the FourCC; YUY2 is
				   the YUYV byte order */
				f_bpp = p[21];
				f_fourcc = le32(p + 5);
				if (f_fourcc == UDI_X_VIDEO_FOURCC('Y', 'U',
								   'Y', '2'))
					f_fourcc = UDI_X_VIDEO_FMT_YUYV;
			} else
				f_index = 0;
			nf++;
		} else if (in_vs && f_index != 0 && p[0] >= 26 &&
			   ((p[2] == VS_FRAME_UNCOMPRESSED && !f_mjpeg) ||
			    (p[2] == VS_FRAME_MJPEG && f_mjpeg)) &&
			   rd->n_modes < UVC_MAX_MODE) {
			/* uvideo_vs_parse_desc_frame */
			m = &rd->mode[rd->n_modes++];
			udi_memset(m, 0, sizeof *m);
			m->fmt_index = f_index;
			m->frame_index = p[3];
			m->mjpeg = f_mjpeg;
			m->bpp = f_bpp;
			m->fourcc = f_fourcc;
			m->w = le16(p + 5);
			m->h = le16(p + 7);
			m->max_size = f_mjpeg ? le32(p + 17) :
				(udi_ubit32_t)m->w * m->h * f_bpp / 8;
			m->def_ival = le32(p + 21);
			if (p[25] == 0 && p[0] >= 38) {
				m->continuous = TRUE;
				m->n_int = 2;
				m->ival[0] = le32(p + 26);
				m->ival[1] = le32(p + 30);
			} else
				for (k = 0; k < p[25] && 26 + 4 * k + 4 <= p[0] &&
				     k < UDI_X_VIDEO_MAX_INTERVALS; k++)
					m->ival[m->n_int++] = le32(p + 26 + 4 * k);
		}
	}
	if (rd->vc_intfc == 0xFF)
		return "no VC_HEADER for this interface";
	if (nf == 0 || rd->n_modes == 0)
		return "no format descriptors";
	if (rd->n_alts == 0)
		return "no isochronous IN alternate setting";
	rd->probe_len = rd->bcd_uvc < 0x0110 ? 26 :
		rd->bcd_uvc < 0x0150 ? 34 : 48;
	return NULL;
}

/* ---- jobs: stream start/stop and controls --------------------------------- */

static void
job_queue(uvc_rdata_t *rd, udi_cb_t *cb, udi_ubit8_t kind)
{
	rd->jq_kind[(rd->jq_head + rd->jq_len) % UVC_JOBQ] = kind;
	rd->jq[(rd->jq_head + rd->jq_len) % UVC_JOBQ] = cb;
	rd->jq_len++;
	job_kick(rd);
}

static void
stream_answer(uvc_rdata_t *rd, udi_x_video_stream_cb_t *s, udi_status_t st)
{
	if (st != UDI_OK || s->op == UDI_X_VIDEO_STOP) {
		s->bandwidth = 0;
		if (s->op == UDI_X_VIDEO_STOP)
			s->max_frame_size = 0;
	} else {
		s->interval = rd->interval;
		s->max_frame_size = rd->max_frame;
		s->bandwidth = rd->payload;
	}
	udi_x_video_stream_ack(s, st);
}

/* finish the job in progress with status st, start the next */
static void
job_end(uvc_rdata_t *rd, udi_status_t st)
{
	udi_cb_t *cb = rd->job_cb;
	int job = rd->job;

	rd->job = J_NONE;
	rd->job_cb = NULL;
	if (cb != NULL) {
		if (job == J_CTRL)
			udi_x_video_ctrl_ack(UDI_MCB(cb, udi_x_video_ctrl_cb_t),
					     st);
		else
			stream_answer(rd, UDI_MCB(cb, udi_x_video_stream_cb_t),
				      st);
	}
	if (rd->teardown != T_RUN)
		teardown_step(rd);
	else if (rd->child == C_UNBINDING)
		child_unbind_try(rd);
	job_kick(rd);
	gone_try(rd);
}

static udi_status_t
usb_status(udi_ubit8_t r)
{
	switch (r) {
	case UDI_USB_OK:
		return UDI_OK;
	case UDI_USB_STALL:
		return UDI_STAT_NOT_UNDERSTOOD;
	case UDI_USB_NO_DEVICE:
		return UDI_STAT_NOT_RESPONDING;	/* udi_x_video: gone */
	case UDI_USB_NO_RESOURCES:
		return UDI_STAT_RESOURCE_UNAVAIL;
	default:
		return UDI_STAT_HW_PROBLEM;
	}
}

static void
job_kick(uvc_rdata_t *rd)
{
	udi_cb_t *cb;
	udi_x_video_stream_cb_t *s;
	udi_ubit8_t kind;

	if (rd->job != J_NONE || rd->jq_len == 0)
		return;
	cb = rd->jq[rd->jq_head];
	kind = rd->jq_kind[rd->jq_head];
	rd->jq_head = (rd->jq_head + 1) % UVC_JOBQ;
	rd->jq_len--;
	rd->job_cb = cb;
	rd->jsub = 0;
	if (kind == J_CTRL) {
		rd->job = J_CTRL;
		rd->jstep = S_CTL;
		rd->jsub = 0;
	} else {
		s = UDI_MCB(cb, udi_x_video_stream_cb_t);
		rd->job = s->op == UDI_X_VIDEO_START ? J_START : J_STOP;
		rd->jstep = rd->streaming || rd->n_bufs > 0 ? S_ABORT
							     : S_PROBE_SET;
		if (rd->job == J_STOP && rd->jstep == S_PROBE_SET) {
			job_end(rd, UDI_OK);	/* not streaming */
			return;
		}
	}
	if (rd->gone && rd->jstep != S_ABORT) {
		job_end(rd, UDI_STAT_NOT_RESPONDING);
		return;
	}
	job_step(rd);	/* gone: the abort quiets the stream first */
}

/* the stream is quiet: nothing at the HC, nothing being processed */
static udi_boolean_t
stream_quiet(uvc_rdata_t *rd)
{
	int i;

	for (i = 0; i < UVC_NXFER; i++)
		if (rd->x_busy[i])
			return FALSE;
	return !rd->p_busy && rd->dq_len == 0 && !rd->pipe_busy;
}

/* free the transfers' buffers and the frame being assembled */
static void
stream_free(uvc_rdata_t *rd)
{
	int i;

	for (i = 0; i < UVC_NXFER; i++) {
		if (rd->xf[i]->data_buf != NULL)
			udi_buf_free(rd->xf[i]->data_buf);
		if (rd->xf[i]->pkt_buf != NULL)
			udi_buf_free(rd->xf[i]->pkt_buf);
		rd->xf[i]->data_buf = NULL;
		rd->xf[i]->pkt_buf = NULL;
	}
	rd->n_bufs = 0;
	if (rd->f_buf != NULL)
		udi_buf_free(rd->f_buf);
	rd->f_buf = NULL;
	rd->f_active = FALSE;
	rd->st_n = 0;
	rd->fe_pending = FALSE;
}

/* port of the nearest discrete interval search in uvideo_vs_negotiation */
static udi_ubit32_t
pick_interval(uvc_mode_t *m, udi_ubit32_t want)
{
	udi_ubit32_t best, diff, d;
	int i;

	if (want == 0 || m->n_int == 0)
		return m->def_ival;
	if (m->continuous)
		return want < m->ival[0] ? m->ival[0] :
			want > m->ival[1] ? m->ival[1] : want;
	best = m->ival[0];
	diff = 0xFFFFFFFFUL;
	for (i = 0; i < m->n_int; i++) {
		d = m->ival[i] > want ? m->ival[i] - want : want - m->ival[i];
		if (d < diff) {
			diff = d;
			best = m->ival[i];
		}
	}
	return best;
}

static void bufs_got(udi_cb_t *gcb, udi_buf_t *buf);

static void
xfer_submit(uvc_rdata_t *rd, int i)
{
	udi_usbdi_xfer_cb_t *x = rd->xf[i];

	x->ep_addr = rd->ep;
	x->flags = UDI_USBDI_XFER_IN | UDI_USBDI_XFER_ASAP;
	x->result = UDI_USB_OK;
	x->length = UVC_NPKT * rd->payload;
	x->actual = 0;
	x->timeout_ms = 0;
	x->frame = 0;
	x->n_pkts = UVC_NPKT;
	rd->x_busy[i] = TRUE;
	udi_usbdi_xfer_req(x);
}

/* allocate the next transfer buffer: data, then records (bufs_got) */
static void
bufs_next(uvc_rdata_t *rd)
{
	int i = rd->n_bufs;
	udi_usbdi_xfer_cb_t *x;
	udi_ubit8_t rec[UVC_NPKT * UDI_USB_ISOC_REC];
	int k;

	if (i == UVC_NXFER) {
		rd->jstep = S_GO;
		job_step(rd);
		return;
	}
	x = rd->xf[i];
	if (x->data_buf == NULL) {
		udi_buf_write(bufs_got, rd->gcb, NULL,
			      (udi_size_t)UVC_NPKT * rd->payload, NULL, 0, 0,
			      rd->buf_path);
		return;
	}
	udi_memset(rec, 0, sizeof rec);
	for (k = 0; k < UVC_NPKT; k++) {
		rec[k * UDI_USB_ISOC_REC] = (udi_ubit8_t)rd->payload;
		rec[k * UDI_USB_ISOC_REC + 1] = (udi_ubit8_t)(rd->payload >> 8);
	}
	udi_buf_write(bufs_got, rd->gcb, rec, sizeof rec, NULL, 0, 0,
		      rd->buf_path);
}

static void
bufs_got(udi_cb_t *gcb, udi_buf_t *buf)
{
	uvc_rdata_t *rd = gcb->context;
	udi_usbdi_xfer_cb_t *x = rd->xf[rd->n_bufs];

	if (x->data_buf == NULL)
		x->data_buf = buf;
	else {
		x->pkt_buf = buf;
		rd->n_bufs++;
	}
	bufs_next(rd);
}

static void
job_step(uvc_rdata_t *rd)
{
	udi_x_video_stream_cb_t *s;
	udi_x_video_ctrl_cb_t *c;
	uvc_mode_t *m;
	udi_ubit8_t *pc = rd->probe;
	udi_ubit32_t v;
	int i, id;
	static const udi_ubit8_t qreq[5] = {
		GET_MIN, GET_MAX, GET_RES, GET_DEF, GET_CUR
	};

	if (rd->job == J_CTRL) {
		c = UDI_MCB(rd->job_cb, udi_x_video_ctrl_cb_t);
		id = c->id - 1;
		if (rd->jsub > 0) {		/* a request answered */
			if (rd->ctl_res != UDI_USB_OK) {
				job_end(rd, usb_status(rd->ctl_res));
				return;
			}
			v = uvc_ctrls[id].size == 1 ? rd->ctl_in[0] :
				le16(rd->ctl_in);
			if (uvc_ctrls[id].sign && uvc_ctrls[id].size == 2 &&
			    (v & 0x8000))
				rd->cval[rd->jsub - 1] =
					(udi_sbit32_t)v - 0x10000L;
			else
				rd->cval[rd->jsub - 1] = (udi_sbit32_t)v;
		}
		if (c->op == UDI_X_VIDEO_CTRL_SET && rd->jsub == 0) {
			rd->ctl_out[0] = (udi_ubit8_t)c->value;
			rd->ctl_out[1] = (udi_ubit8_t)((udi_ubit32_t)c->value
						       >> 8);
			rd->jsub = 5;
			ctl_req(rd, UVIDEO_SET_IF, SET_CUR,
				(udi_ubit16_t)(uvc_ctrls[id].selector << 8),
				(udi_ubit16_t)((rd->pu_id << 8) | rd->vc_intfc),
				uvc_ctrls[id].size, rd->ctl_out);
			return;
		}
		if (c->op == UDI_X_VIDEO_CTRL_SET ||
		    (c->op == UDI_X_VIDEO_CTRL_GET && rd->jsub == 1) ||
		    rd->jsub == 5) {
			if (c->op == UDI_X_VIDEO_CTRL_GET)
				c->value = rd->cval[0];
			else if (c->op == UDI_X_VIDEO_CTRL_QUERY) {
				c->min = rd->cval[0];
				c->max = rd->cval[1];
				c->step = rd->cval[2];
				c->def = rd->cval[3];
				c->value = rd->cval[4];
			}
			job_end(rd, UDI_OK);
			return;
		}
		/* GET: GET_CUR; QUERY: MIN, MAX, RES, DEF, CUR */
		ctl_req(rd, UVIDEO_GET_IF,
			c->op == UDI_X_VIDEO_CTRL_GET ? GET_CUR : qreq[rd->jsub],
			(udi_ubit16_t)(uvc_ctrls[id].selector << 8),
			(udi_ubit16_t)((rd->pu_id << 8) | rd->vc_intfc),
			uvc_ctrls[id].size, NULL);
		rd->jsub++;
		return;
	}

	s = UDI_MCB(rd->job_cb, udi_x_video_stream_cb_t);
	switch (rd->jstep) {
	case S_ABORT:
		/* stop: abort the pipe, wait until every transfer is back */
		rd->stopping = TRUE;
		rd->streaming = FALSE;
		if (!rd->pipe_busy && !stream_quiet(rd) && rd->jsub == 0) {
			rd->jsub = 1;
			rd->pipe_cb->op = UDI_USBDI_PIPE_ABORT;
			rd->pipe_cb->ep_addr = rd->ep;
			rd->pipe_cb->result = UDI_USB_OK;
			rd->pipe_busy = TRUE;
			udi_usbdi_pipe_req(rd->pipe_cb);
			return;
		}
		if (!stream_quiet(rd))
			return;		/* the last ack calls us again */
		rd->jsub = 0;
		rd->jstep = S_ALT0;
		if (rd->gone) {
			rd->jstep = S_FREE;
			job_step(rd);
			return;
		}
		intfc_send(rd, UDI_USBDI_INTFC_SELECT_ALT, 0);
		return;
	case S_ALT0:
		rd->jstep = S_FREE;
		/* FALLTHROUGH */
	case S_FREE:
		stream_free(rd);
		rd->stopping = FALSE;
		rd->alt = 0;
		if (rd->job == J_STOP) {
			udi_debug_printf("uvc: stream stopped after %u frames "
					 "(%u damaged, %u dropped)\n",
					 rd->n_frames, rd->n_err_frames,
					 rd->n_dropped);
			job_end(rd, UDI_OK);
			return;
		}
		rd->jstep = S_PROBE_SET;
		/* FALLTHROUGH */
	case S_PROBE_SET:
		/* uvideo_vs_negotiation: SET_CUR PROBE, bmHint frame rate */
		if (rd->gone) {
			job_end(rd, UDI_STAT_NOT_RESPONDING);
			return;
		}
		if (s->mode >= rd->n_modes) {
			job_end(rd, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		m = &rd->mode[s->mode];
		rd->cur_mode = s->mode;
		udi_memset(pc, 0, sizeof rd->probe);
		pc[PC_HINT] = 1;
		pc[PC_FORMAT] = m->fmt_index;
		pc[PC_FRAME] = m->frame_index;
		put32(pc + PC_INTERVAL, pick_interval(m, s->interval));
		rd->jstep = S_PROBE_GET;
		ctl_req(rd, UVIDEO_SET_IF, SET_CUR, VS_PROBE_CONTROL << 8,
			rd->vs_intfc, rd->probe_len, pc);
		return;
	case S_PROBE_GET:
		if (rd->ctl_res != UDI_USB_OK) {
			job_end(rd, usb_status(rd->ctl_res));
			return;
		}
		rd->jstep = S_COMMIT;
		ctl_req(rd, UVIDEO_GET_IF, GET_CUR, VS_PROBE_CONTROL << 8,
			rd->vs_intfc, rd->probe_len, NULL);
		return;
	case S_COMMIT:
		m = &rd->mode[rd->cur_mode];
		if (rd->ctl_res != UDI_USB_OK || rd->ctl_act < 26) {
			job_end(rd, rd->ctl_res != UDI_USB_OK ?
				usb_status(rd->ctl_res) : UDI_STAT_HW_PROBLEM);
			return;
		}
		udi_memcpy(pc, rd->ctl_in, rd->probe_len);
		if (pc[PC_FORMAT] != m->fmt_index ||
		    pc[PC_FRAME] != m->frame_index) {
			/* didn't get the frame format or size we wanted */
			udi_debug_printf("uvc: probe answered format %d frame "
					 "%d, wanted %d/%d\n", (int)pc[PC_FORMAT],
					 (int)pc[PC_FRAME], (int)m->fmt_index,
					 (int)m->frame_index);
			job_end(rd, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		/* uncompressed: the size follows from the frame; some
		   devices return wrong values (uvideo_vs_negotiation) */
		if (!m->mjpeg)
			put32(pc + PC_MAX_FRAME, m->max_size);
		else if (le32(pc + PC_MAX_FRAME) == 0)
			put32(pc + PC_MAX_FRAME, m->max_size);
		rd->interval = le32(pc + PC_INTERVAL);
		rd->max_frame = le32(pc + PC_MAX_FRAME);
#ifdef UVC_FRAME_LIMIT
		/* Budget all outstanding frames and the next assembly buffer. */
		if (!rd->max_frame || rd->max_frame > UVC_FRAME_LIMIT) {
			job_end(rd, UDI_STAT_RESOURCE_UNAVAIL);
			return;
		}
#endif
		rd->payload = le32(pc + PC_MAX_PAYLOAD);
		rd->jstep = S_ALT;
		ctl_req(rd, UVIDEO_SET_IF, SET_CUR, VS_COMMIT_CONTROL << 8,
			rd->vs_intfc, rd->probe_len, pc);
		return;
	case S_ALT:
		if (rd->ctl_res != UDI_USB_OK) {
			job_end(rd, usb_status(rd->ctl_res));
			return;
		}
		if (rd->payload == 0)	/* the largest the device has */
			for (i = 0; i < rd->n_alts; i++)
				if (rd->alts[i].payload > rd->payload)
					rd->payload = rd->alts[i].payload;
		rd->jstep = S_BUFS;
		/* uvideo_vs_set_alt: the closest alt with >= payload */
		intfc_send(rd, UDI_USBDI_INTFC_SELECT_ALT, rd->payload);
		return;
	case S_BUFS:
		if (rd->intfc_cb->result != UDI_USB_OK) {
			udi_debug_printf("uvc: no alternate setting for %u "
					 "bytes a packet (usb result %d)\n",
					 (unsigned)rd->payload,
					 (int)rd->intfc_cb->result);
			job_end(rd, rd->intfc_cb->result == UDI_USB_NO_DEVICE
				? UDI_STAT_INVALID_STATE
				: UDI_STAT_RESOURCE_UNAVAIL);
			return;
		}
		rd->alt = rd->intfc_cb->alt_setting;
		rd->payload = rd->intfc_cb->bandwidth;
		rd->ep = 0;
		for (i = 0; i < rd->n_alts; i++)
			if (rd->alts[i].alt == rd->alt)
				rd->ep = rd->alts[i].ep;
		rd->n_bufs = 0;
		bufs_next(rd);
		return;
	case S_GO:
		m = &rd->mode[rd->cur_mode];
		rd->streaming = TRUE;
		rd->stopping = FALSE;
		rd->seq = 0;
		rd->n_frames = rd->n_err_frames = rd->n_dropped = 0;
		rd->have_last = FALSE;
		rd->err_next = FALSE;
		rd->f_active = FALSE;
		rd->dropped = FALSE;
		rd->t_start = udi_time_current();
		udi_debug_printf("uvc: streaming %c%c%c%c %dx%d, interval %u, "
				 "alt %d, %u bytes a packet\n",
				 (int)(m->fourcc & 0xFF),
				 (int)((m->fourcc >> 8) & 0xFF),
				 (int)((m->fourcc >> 16) & 0xFF),
				 (int)(m->fourcc >> 24), (int)m->w, (int)m->h,
				 (unsigned)rd->interval, (int)rd->alt,
				 (unsigned)rd->payload);
		for (i = 0; i < UVC_NXFER; i++)
			xfer_submit(rd, i);
		job_end(rd, UDI_OK);
		return;
	default:
		return;
	}
}

/* ---- frames: assembly (port of uvideo_vs_decode_stream_header) ---------- */

static void flush_done(udi_cb_t *gcb, udi_buf_t *buf);

/* staging -> the frame's buffer (async); flush_done continues */
static void
flush(uvc_rdata_t *rd)
{
	rd->p_wait = TRUE;
	udi_buf_write(flush_done, rd->gcb, rd->stage, rd->st_n, rd->f_buf,
		      rd->f_buf != NULL ? rd->f_buf->buf_size : 0, 0,
		      rd->buf_path);
}

static void
deliver(uvc_rdata_t *rd)
{
	uvc_mode_t *m = &rd->mode[rd->cur_mode];
	udi_x_video_frame_cb_t *f;
	udi_boolean_t err = rd->f_err;

	rd->f_active = FALSE;
	rd->fe_pending = FALSE;
	if (rd->f_len == 0) {		/* header-only: no frame */
		if (rd->f_buf != NULL)
			udi_buf_free(rd->f_buf);
		rd->f_buf = NULL;
		return;
	}
	if (!m->mjpeg && rd->f_len != m->max_size)
		err = TRUE;		/* frame too small (or too large) */
	rd->n_frames++;
	if (err)
		rd->n_err_frames++;
	if (rd->child != C_BOUND || rd->n_fr_free == 0 || rd->gone) {
		udi_buf_free(rd->f_buf);
		rd->f_buf = NULL;
		rd->dropped = TRUE;
		rd->n_dropped++;
		rd->seq++;
		return;
	}
	f = rd->fr_free[--rd->n_fr_free];
	f->frame_buf = rd->f_buf;
	rd->f_buf = NULL;
	f->seq = rd->seq++;
	f->flags = (err ? UDI_X_VIDEO_FRAME_ERROR : 0) |
		(rd->dropped ? UDI_X_VIDEO_FRAME_DROPPED : 0) |
		UDI_X_VIDEO_FRAME_TS_EOF;
	rd->dropped = FALSE;
	f->fourcc = m->fourcc;
	f->pts = rd->f_has_pts ? rd->f_pts : 0;
	f->pts_hz = rd->f_has_pts ? rd->clock_hz : 0;
	/* the machine clock is not in the env yet (META_CATALOGUE.md 1.6) */
	f->time.sec = f->time.nsec = 0;
	f->scr_stc = rd->f_scr_stc;
	f->scr_sof = rd->f_scr_sof;
	f->stream = 0;
	f->reserved = 0;
	f->region = UDI_X_REGION_NONE;
	f->region_off = 0;
	DPRINTF(("uvc: frame %u, %u bytes%s\n", (unsigned)f->seq,
		 (unsigned)rd->f_len, err ? " (error)" : ""));
	udi_x_video_frame_ind(f);
}

/*
 * The frame ends: flush what is staged, then deliver.  TRUE if a flush
 * went out: the caller returns at once, flush_done continues (it may
 * already have, if udi_buf_write called back before returning).
 */
static udi_boolean_t
frame_end(uvc_rdata_t *rd)
{
	if (rd->st_n > 0) {
		rd->fe_pending = TRUE;
		flush(rd);
		return TRUE;
	}
	deliver(rd);
	return FALSE;
}

static void
flush_done(udi_cb_t *gcb, udi_buf_t *buf)
{
	uvc_rdata_t *rd = gcb->context;

	rd->f_buf = buf;
	rd->st_n = 0;
	rd->p_wait = FALSE;
	if (rd->fe_pending)
		deliver(rd);
	proc_run(rd);
}

static void
frame_start(uvc_rdata_t *rd, udi_ubit8_t fid)
{
	rd->f_active = TRUE;
	rd->f_fid = fid;
	rd->f_len = 0;
	rd->f_err = rd->err_next;
	rd->err_next = FALSE;
	rd->f_has_pts = FALSE;
	rd->f_scr_stc = 0;
	rd->f_scr_sof = 0;
	rd->st_n = 0;
}

/* the transfer being processed is done: resubmit it, take the next */
static void
proc_xfer_done(uvc_rdata_t *rd)
{
	int i = rd->p_x;

	rd->p_busy = FALSE;
	/* a transfer that failed as a whole is not resubmitted: the stream
	   runs on with the others (STOP/START recovers) */
	if (rd->streaming && !rd->stopping && !rd->gone &&
	    rd->xf[i]->result == UDI_USB_OK)
		xfer_submit(rd, i);
	if (rd->job != J_NONE && rd->jstep == S_ABORT && stream_quiet(rd))
		job_step(rd);
	else if (rd->teardown == T_DRAIN && stream_quiet(rd))
		teardown_step(rd);
}

static void
proc_kick(uvc_rdata_t *rd)
{
	udi_usbdi_xfer_cb_t *x;

	while (!rd->p_busy && rd->dq_len > 0) {
		rd->p_x = rd->dq[rd->dq_head];
		rd->dq_head = (rd->dq_head + 1) % UVC_NXFER;
		rd->dq_len--;
		x = rd->xf[rd->p_x];
		if (x->result != UDI_USB_OK || rd->stopping || !rd->streaming ||
		    x->pkt_buf == NULL || x->data_buf == NULL) {
			if (x->result != UDI_USB_OK &&
			    x->result != UDI_USB_ABORTED)
				udi_debug_printf("uvc: isochronous transfer "
						 "failed (usb result %d)\n",
						 (int)x->result);
			rd->p_busy = TRUE;
			proc_xfer_done(rd);
			continue;
		}
		rd->p_busy = TRUE;
		rd->p_pkt = 0;
		rd->p_st = P_HDR;
		udi_buf_read(x->pkt_buf, 0, sizeof rd->p_rec, rd->p_rec);
		proc_run(rd);
	}
}

/* walk the packets of the transfer being processed (resumable) */
static void
proc_run(uvc_rdata_t *rd)
{
	udi_usbdi_xfer_cb_t *x;
	const udi_ubit8_t *r;
	udi_ubit8_t h[12], fid, k;
	udi_ubit32_t act, off, c, room;

	if (!rd->p_busy || rd->p_wait)
		return;
	x = rd->xf[rd->p_x];
	for (;;) {
		if (rd->p_pkt == UVC_NPKT) {
			proc_xfer_done(rd);
			proc_kick(rd);
			return;
		}
		r = rd->p_rec + rd->p_pkt * UDI_USB_ISOC_REC;
		act = le16(r + 2);
		off = (udi_ubit32_t)rd->p_pkt * rd->payload;
		switch (rd->p_st) {
		case P_HDR:
			if (r[4] == UDI_USB_MISSED) {
				/* never on the wire: the device sent nothing
				   (a short frame still shows by its size,
				   FID and EOF) */
				rd->p_st = P_NEXT;
				break;
			}
			if (r[4] != UDI_USB_OK) {
				/* a lost packet: its frame is damaged */
				if (rd->f_active)
					rd->f_err = TRUE;
				else
					rd->err_next = TRUE;
				rd->p_st = P_NEXT;
				break;
			}
			if (act < UVIDEO_SH_MIN_LEN) {
				rd->p_st = P_NEXT;	/* empty */
				break;
			}
			udi_buf_read(x->data_buf, off, act < 12 ? act : 12, h);
			if (h[0] > act || h[0] < UVIDEO_SH_MIN_LEN) {
				rd->p_st = P_NEXT;	/* invalid header */
				break;
			}
			fid = h[1] & UVIDEO_SH_FLAG_FID;
			if (rd->f_active && fid != rd->f_fid) {
				/* a new frame without EOF on the last one */
				rd->last_fid = rd->f_fid;
				rd->have_last = TRUE;
				if (frame_end(rd))
					return;		/* re-parse after */
				break;
			}
			if (!rd->f_active) {
				if (rd->have_last && fid == rd->last_fid) {
					/* after EOF: out of sync, wait for
					   the FID to toggle */
					rd->p_st = P_NEXT;
					break;
				}
				frame_start(rd, fid);
			}
			if ((h[1] & UVIDEO_SH_FLAG_PTS) && h[0] >= 6 &&
			    !rd->f_has_pts) {
				rd->f_pts = le32(h + 2);
				rd->f_has_pts = TRUE;
			}
			/* SCR: 4 bytes of source clock, 2 of SOF counter,
			 * after the PTS if there is one (UVC 1.5 2.4.3.3) */
			k = (udi_ubit8_t)((h[1] & UVIDEO_SH_FLAG_PTS) ? 6 : 2);
			if ((h[1] & UVIDEO_SH_FLAG_SCR) && h[0] >= k + 6) {
				rd->f_scr_stc = le32(h + k);
				rd->f_scr_sof = (udi_ubit16_t)
					(le16(h + k + 4) & 0x7FF);
			}
			if (h[1] & UVIDEO_SH_FLAG_ERR)
				rd->f_err = TRUE;
			rd->p_fl = h[1];
			rd->p_hl = h[0];
			rd->p_n = act - h[0];
			rd->p_poff = 0;
			rd->p_st = P_DATA;
			/* FALLTHROUGH */
		case P_DATA:
			while (rd->p_poff < rd->p_n) {
				c = rd->p_n - rd->p_poff;
				if (rd->f_len + c > rd->max_frame) {
					/* frame too large: marked as error */
					rd->f_err = TRUE;
					c = rd->max_frame - rd->f_len;
					if (c == 0) {
						rd->p_poff = rd->p_n;
						break;
					}
				}
				room = UVC_STAGE - rd->st_n;
				if (c > room)
					c = room;
				udi_buf_read(x->data_buf,
					     off + rd->p_hl + rd->p_poff, c,
					     rd->stage + rd->st_n);
				rd->st_n += c;
				rd->f_len += c;
				rd->p_poff += c;
				if (rd->st_n == UVC_STAGE) {
					flush(rd);
					return;
				}
			}
			rd->p_st = P_NEXT;
			if (rd->p_fl & UVIDEO_SH_FLAG_EOF) {
				rd->last_fid = rd->f_fid;
				rd->have_last = TRUE;
				if (frame_end(rd))
					return;
			}
			break;
		default:	/* P_NEXT */
			rd->p_pkt++;
			rd->p_st = P_HDR;
			break;
		}
	}
}

static void
iso_ack(uvc_rdata_t *rd, int i, udi_usbdi_xfer_cb_t *cb)
{
	rd->xf[i] = cb;
	rd->x_busy[i] = FALSE;
	if (cb->result == UDI_USB_NO_DEVICE)
		rd->gone = TRUE;
	rd->dq[(rd->dq_head + rd->dq_len) % UVC_NXFER] = i;
	rd->dq_len++;
	proc_kick(rd);
	if (rd->job != J_NONE && rd->jstep == S_ABORT && stream_quiet(rd))
		job_step(rd);
	else if (rd->teardown == T_DRAIN)
		teardown_step(rd);
}

/* ---- udi_x_video provider ops (child channel) --------------------------- */

static void
uvc_vid_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void fr_got(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
ev_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	uvc_chan_t *ch = gcb->context;

	new_cb->context = ch;
	ch->rd->ev_cb = UDI_MCB(new_cb, udi_x_video_event_cb_t);
	ch->rd->ev_out = FALSE;
	fr_got(gcb, NULL);
}

static void
fr_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	uvc_chan_t *ch = gcb->context;
	uvc_rdata_t *rd = ch->rd;
	udi_x_video_bind_cb_t *b = UDI_MCB(gcb, udi_x_video_bind_cb_t);
	int i;

	if (new_cb != NULL) {
		new_cb->context = ch;
		rd->fr_free[rd->n_fr_free++] =
			UDI_MCB(new_cb, udi_x_video_frame_cb_t);
		rd->fr_free[rd->n_fr_free - 1]->frame_buf = NULL;
		rd->n_fr++;
	}
	if (rd->n_fr < UVC_N_FRAME) {
		udi_cb_alloc(fr_got, gcb, UVC_CB_VID_FRAME, rd->child_chan);
		return;
	}
	if (rd->ev_cb == NULL) {
		udi_cb_alloc(ev_got, gcb, UVC_CB_VID_EVENT, rd->child_chan);
		return;
	}
	b->meta_version = UDI_X_VIDEO_VERSION;
	b->max_req = UVC_JOBQ;
	b->n_ind = 1;			/* the reserved GONE cb */
	b->instance_flags = UDI_X_INST_REMOVABLE;
	b->n_modes = (udi_ubit16_t)rd->n_modes;
	b->n_frame_cbs = UVC_N_FRAME;
	b->role = UDI_X_VIDEO_ROLE_CAPTURE;
	b->n_streams = 1;
	b->bus_type = UDI_X_VIDEO_BUS_USB;
	b->reserved = 0;
	b->vendor_id = rd->vid;
	b->product_id = rd->pid;
	b->ctrls = 0;
	if (rd->pu_id != 0)
		for (i = 0; i < UDI_X_VIDEO_CTRL_MAX; i++)
			if (rd->pu_ctrls & ((udi_ubit32_t)1 << uvc_ctrls[i].bit))
				b->ctrls |= UDI_X_VIDEO_CTRL_BIT(i + 1);
	rd->child = C_BOUND;
	rd->gone_sent = FALSE;
	udi_debug_printf("uvc: %04x:%04x bound to its video client (%d "
			 "modes, controls 0x%x)\n", (int)rd->vid, (int)rd->pid,
			 rd->n_modes, (unsigned)b->ctrls);
	udi_x_video_bind_ack(b, UDI_OK);
	if (rd->gone)
		send_gone(rd);
}

static void
uvc_vid_bind_req(udi_x_video_bind_cb_t *cb)
{
	uvc_chan_t *ch = UDI_GCB(cb)->context;
	uvc_rdata_t *rd = ch->rd;

	if (rd->child != C_NONE || rd->attach != A_DONE || rd->gone ||
	    rd->teardown != T_RUN) {
		udi_x_video_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (cb->meta_version != UDI_X_VIDEO_VERSION) {
		cb->meta_version = UDI_X_VIDEO_VERSION;
		udi_x_video_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	rd->child = C_BINDING;
	rd->child_chan = UDI_GCB(cb)->channel;
	fr_got(UDI_GCB(cb), NULL);
}

/*
 * The client unbinds once every frame cb is back and no request of its
 * is in progress; a stream still running is stopped first.
 */
static void
child_unbind_try(uvc_rdata_t *rd)
{
	udi_x_video_bind_cb_t *cb = rd->child_unbind;

	if (cb == NULL || rd->n_fr_free < rd->n_fr || rd->ev_out ||
	    rd->job != J_NONE || rd->jq_len > 0)
		return;
	if (rd->streaming || rd->n_bufs > 0) {
		/* stop it: a job without a client cb */
		rd->job = J_STOP;
		rd->job_cb = NULL;
		rd->jstep = S_ABORT;
		rd->jsub = 0;
		job_step(rd);
		return;
	}
	rd->child_unbind = NULL;
	while (rd->n_fr_free > 0)
		udi_cb_free(UDI_GCB(rd->fr_free[--rd->n_fr_free]));
	rd->n_fr = 0;
	if (rd->ev_cb != NULL)
		udi_cb_free(UDI_GCB(rd->ev_cb));
	rd->ev_cb = NULL;
	rd->child = C_NONE;
	udi_x_video_unbind_ack(cb);
	if (rd->teardown != T_RUN)
		teardown_step(rd);
}

static void
uvc_vid_unbind_req(udi_x_video_bind_cb_t *cb)
{
	uvc_chan_t *ch = UDI_GCB(cb)->context;
	uvc_rdata_t *rd = ch->rd;

	if (rd->child != C_BOUND) {
		udi_x_video_unbind_ack(cb);
		return;
	}
	rd->child = C_UNBINDING;
	rd->child_unbind = cb;
	child_unbind_try(rd);
}

static void
uvc_vid_mode_req(udi_x_video_mode_cb_t *cb)
{
	uvc_chan_t *ch = UDI_GCB(cb)->context;
	uvc_rdata_t *rd = ch->rd;
	uvc_mode_t *m;
	int i;

	if (cb->stream != 0) {
		udi_x_video_mode_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (cb->index >= rd->n_modes) {
		udi_x_video_mode_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	m = &rd->mode[cb->index];
	cb->fourcc = m->fourcc;
	cb->width = m->w;
	cb->height = m->h;
	cb->max_frame_size = m->max_size;
	/* YUY2 is the only uncompressed format udi_uvc offers */
	cb->bytesperline = m->mjpeg ? 0 : 2UL * m->w;
	cb->colorspace = UDI_X_VIDEO_CS_DEFAULT;	/* no Color Matching */
	cb->xfer_func = cb->ycbcr_enc = cb->quantization = 0;
	cb->reserved[0] = cb->reserved[1] = cb->reserved[2] = 0;
	cb->flags = (udi_ubit8_t)((m->mjpeg ? UDI_X_VIDEO_MODE_COMPRESSED : 0) |
		(m->continuous ? UDI_X_VIDEO_MODE_CONTINUOUS : 0));
	cb->n_intervals = m->n_int;
	for (i = 0; i < UDI_X_VIDEO_MAX_INTERVALS; i++)
		cb->interval[i] = i < m->n_int ? m->ival[i] : 0;
	udi_x_video_mode_ack(cb, UDI_OK);
}

static void
uvc_vid_stream_req(udi_x_video_stream_cb_t *cb)
{
	uvc_chan_t *ch = UDI_GCB(cb)->context;
	uvc_rdata_t *rd = ch->rd;

	if (rd->gone) {
		udi_x_video_stream_ack(cb, UDI_STAT_NOT_RESPONDING);
		return;
	}
	if (rd->child != C_BOUND || rd->teardown != T_RUN) {
		udi_x_video_stream_ack(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	if (cb->op > UDI_X_VIDEO_STOP || cb->stream != 0) {
		udi_x_video_stream_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (cb->op == UDI_X_VIDEO_START && cb->mode >= rd->n_modes) {
		udi_x_video_stream_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (rd->jq_len == UVC_JOBQ) {
		udi_x_video_stream_ack(cb, UDI_STAT_BUSY);
		return;
	}
	job_queue(rd, UDI_GCB(cb), J_START);
}

static void
uvc_vid_ctrl_req(udi_x_video_ctrl_cb_t *cb)
{
	uvc_chan_t *ch = UDI_GCB(cb)->context;
	uvc_rdata_t *rd = ch->rd;

	if (cb->id < 1 || cb->id > UDI_X_VIDEO_CTRL_MAX || rd->pu_id == 0 ||
	    !(rd->pu_ctrls & ((udi_ubit32_t)1 << uvc_ctrls[cb->id - 1].bit)) ||
	    cb->op > UDI_X_VIDEO_CTRL_QUERY) {
		udi_x_video_ctrl_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (rd->gone) {
		udi_x_video_ctrl_ack(cb, UDI_STAT_NOT_RESPONDING);
		return;
	}
	if (rd->child != C_BOUND || rd->teardown != T_RUN) {
		udi_x_video_ctrl_ack(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	if (rd->jq_len == UVC_JOBQ) {
		udi_x_video_ctrl_ack(cb, UDI_STAT_BUSY);
		return;
	}
	job_queue(rd, UDI_GCB(cb), J_CTRL);
}

/* the final event, on the cb reserved for it since bind (never a frame
 * cb: the client may hold them all) */
static void
send_gone(uvc_rdata_t *rd)
{
	udi_x_video_event_cb_t *e = rd->ev_cb;

	if (rd->child != C_BOUND || rd->gone_sent)
		return;
	if (e == NULL || rd->ev_out) {
		rd->gone_pending = TRUE;	/* only before bind_ack */
		return;
	}
	rd->gone_pending = FALSE;
	rd->gone_sent = TRUE;
	rd->ev_out = TRUE;
	e->kind = UDI_X_VIDEO_EV_GONE;
	e->flags = 0;
	e->id = 0;
	e->value = 0;
	e->time.sec = e->time.nsec = 0;	/* no env clock yet */
	udi_x_video_event_ind(e);
}

/* the device is gone and no job is left: the final GONE */
static void
gone_try(uvc_rdata_t *rd)
{
	if (rd->gone_due && rd->job == J_NONE && rd->jq_len == 0)
		send_gone(rd);
}

static void
uvc_vid_event_res(udi_x_video_event_cb_t *cb)
{
	uvc_chan_t *ch = UDI_GCB(cb)->context;
	uvc_rdata_t *rd = ch->rd;

	rd->ev_cb = cb;
	rd->ev_out = FALSE;
	if (rd->child == C_UNBINDING)
		child_unbind_try(rd);
	else if (rd->gone_pending)
		send_gone(rd);
}

static void
uvc_vid_frame_res(udi_x_video_frame_cb_t *cb)
{
	uvc_chan_t *ch = UDI_GCB(cb)->context;
	uvc_rdata_t *rd = ch->rd;

	if (cb->frame_buf != NULL) {
		udi_buf_free(cb->frame_buf);
		cb->frame_buf = NULL;
	}
	if (rd->n_fr_free < UVC_N_FRAME)
		rd->fr_free[rd->n_fr_free++] = cb;
	else
		udi_cb_free(UDI_GCB(cb));
	if (rd->child == C_UNBINDING)
		child_unbind_try(rd);
}

/* ---- udi_usbdi client ops (parent channel) ------------------------------- */

static void
attach_fail(uvc_rdata_t *rd, const char *why)
{
	udi_debug_printf("uvc: attach failed: %s\n", why);
	rd->attach = A_FAILED;
	udi_channel_event_complete(UDI_MCB(rd->bound_cb,
				   udi_channel_event_cb_t),
				   UDI_STAT_CANNOT_BIND);
	rd->bound_cb = NULL;
}

static void alloc_next(udi_cb_t *gcb, udi_cb_t *new_cb);
static void alloc_mem(udi_cb_t *gcb, void *mem);
static void path_got(udi_cb_t *gcb, udi_buf_path_t path);

static void
alloc_step(uvc_rdata_t *rd, udi_cb_t *gcb)
{
	int i;

	if (rd->intfc_cb == NULL) {
		udi_cb_alloc(alloc_next, gcb, UVC_CB_DI_INTFC, rd->di_chan);
		return;
	}
	if (rd->ctl_cb == NULL) {
		udi_cb_alloc(alloc_next, gcb, UVC_CB_DI_XFER, rd->di_chan);
		return;
	}
	for (i = 0; i < UVC_NXFER; i++)
		if (rd->xf[i] == NULL) {
			udi_cb_alloc(alloc_next, gcb, UVC_CB_DI_XFER,
				     rd->di_chan);
			return;
		}
	if (rd->pipe_cb == NULL)
		udi_cb_alloc(alloc_next, gcb, UVC_CB_DI_PIPE, rd->di_chan);
	else if (rd->gcb == NULL)
		udi_cb_alloc(alloc_next, gcb, UVC_CB_GCB, UDI_NULL_CHANNEL);
	else if (rd->stage == NULL)
		udi_mem_alloc(alloc_mem, gcb, UVC_STAGE, UDI_MEM_NOZERO);
	else if (!rd->have_path)
		udi_buf_path_alloc(path_got, gcb);
	else {
		rd->attach = A_BIND;
		rd->bind_cb->meta_version = UDI_USBDI_VERSION;
		udi_usbdi_bind_req(rd->bind_cb);
	}
}

static void
alloc_next(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	uvc_rdata_t *rd = gcb->context;
	int i;

	new_cb->context = rd;
	if (rd->intfc_cb == NULL)
		rd->intfc_cb = UDI_MCB(new_cb, udi_usbdi_intfc_cb_t);
	else if (rd->ctl_cb == NULL) {
		rd->ctl_cb = UDI_MCB(new_cb, udi_usbdi_xfer_cb_t);
		rd->ctl_cb->data_buf = NULL;
	} else {
		for (i = 0; i < UVC_NXFER; i++)
			if (rd->xf[i] == NULL)
				break;
		if (i < UVC_NXFER) {
			rd->xf[i] = UDI_MCB(new_cb, udi_usbdi_xfer_cb_t);
			rd->xslot[i].rd = rd;
			rd->xslot[i].i = i;
			new_cb->initiator_context = &rd->xslot[i];
		} else if (rd->pipe_cb == NULL)
			rd->pipe_cb = UDI_MCB(new_cb, udi_usbdi_pipe_cb_t);
		else
			rd->gcb = new_cb;
	}
	alloc_step(rd, gcb);
}

static void
alloc_mem(udi_cb_t *gcb, void *mem)
{
	uvc_rdata_t *rd = gcb->context;

	rd->stage = mem;
	alloc_step(rd, gcb);
}

static void
path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	uvc_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	rd->have_path = TRUE;
	alloc_step(rd, gcb);
}

static void
uvc_di_channel_event_ind(udi_channel_event_cb_t *cb)
{
	uvc_rdata_t *rd = UDI_GCB(cb)->context;

	switch (cb->event) {
	case UDI_CHANNEL_BOUND:
		rd->bound_cb = UDI_GCB(cb);
		rd->di_chan = UDI_GCB(cb)->channel;
		rd->bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb,
				      udi_usbdi_bind_cb_t);
		alloc_step(rd, UDI_GCB(cb));
		return;
	default:
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
}

static void
desc_mem(udi_cb_t *gcb, void *mem)
{
	uvc_rdata_t *rd = gcb->context;
	udi_usbdi_bind_cb_t *cb = rd->bind_cb;
	udi_size_t len = cb->desc_buf->buf_size;
	const char *why;

	udi_buf_read(cb->desc_buf, 0, len, mem);
	udi_buf_free(cb->desc_buf);
	cb->desc_buf = NULL;
	why = parse_desc(rd, mem, len);
	udi_mem_free(mem);
	if (why != NULL) {
		attach_fail(rd, why);
		return;
	}
	rd->attach = A_DONE;
	udi_debug_printf("uvc: %04x:%04x UVC %x.%02x, VS %d (VC %d), %d "
			 "modes, %d alts\n", (int)rd->vid, (int)rd->pid,
			 (int)(rd->bcd_uvc >> 8), (int)(rd->bcd_uvc & 0xFF),
			 (int)rd->vs_intfc, (int)rd->vc_intfc, rd->n_modes,
			 rd->n_alts);
	udi_channel_event_complete(UDI_MCB(rd->bound_cb,
				   udi_channel_event_cb_t), UDI_OK);
	rd->bound_cb = NULL;
}

static void
uvc_di_bind_ack(udi_usbdi_bind_cb_t *cb, udi_status_t st)
{
	uvc_rdata_t *rd = UDI_GCB(cb)->context;

	rd->bind_cb = cb;
	if (st != UDI_OK || cb->desc_buf == NULL) {
		if (cb->desc_buf != NULL) {
			udi_buf_free(cb->desc_buf);
			cb->desc_buf = NULL;
		}
		attach_fail(rd, "usbdi bind");
		return;
	}
	rd->di_bound = TRUE;
	rd->vs_intfc = cb->intfc_num;
	rd->speed = cb->speed;
	rd->attach = A_DESC;
	udi_mem_alloc(desc_mem, rd->bound_cb, cb->desc_buf->buf_size,
		      UDI_MEM_NOZERO);
}

static void
uvc_di_unbind_ack(udi_usbdi_bind_cb_t *cb)
{
	uvc_rdata_t *rd = UDI_GCB(cb)->context;

	rd->bind_cb = cb;
	rd->di_bound = FALSE;
	if (rd->teardown == T_UNBIND) {
		rd->teardown = T_DONE;
		teardown_step(rd);
	}
}

static void
uvc_di_intfc_ack(udi_usbdi_intfc_cb_t *cb, udi_status_t st)
{
	uvc_rdata_t *rd = UDI_GCB(cb)->context;

	(void)st;	/* the USB detail is in cb->result */
	rd->intfc_cb = cb;
	rd->intfc_busy = FALSE;
	if (cb->result == UDI_USB_NO_DEVICE)
		rd->gone = TRUE;
	if (rd->job != J_NONE)
		job_step(rd);
	else if (rd->teardown != T_RUN)
		teardown_step(rd);
}

static void
uvc_di_xfer_ack(udi_usbdi_xfer_cb_t *cb, udi_status_t st)
{
	uvc_rdata_t *rd = UDI_GCB(cb)->context;
	uvc_xslot_t *xs = UDI_GCB(cb)->initiator_context;

	(void)st;	/* the USB detail is in cb->result */
	if (cb->ep_addr != 0 && xs != NULL) {
		iso_ack(rd, xs->i, cb);
		return;
	}
	rd->ctl_cb = cb;
	ctl_done(rd, cb);
}

static void
uvc_di_pipe_ack(udi_usbdi_pipe_cb_t *cb, udi_status_t st)
{
	uvc_rdata_t *rd = UDI_GCB(cb)->context;

	(void)st;	/* the USB detail is in cb->result */
	rd->pipe_cb = cb;
	rd->pipe_busy = FALSE;
	if (cb->result == UDI_USB_NO_DEVICE)
		rd->gone = TRUE;
	if (rd->job != J_NONE && rd->jstep == S_ABORT)
		job_step(rd);
	else if (rd->teardown != T_RUN)
		teardown_step(rd);
}

static void
uvc_di_event_ind(udi_usbdi_event_cb_t *cb)
{
	uvc_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event == UDI_USBDI_EV_DETACHED && !rd->gone_due) {
		/* (rd->gone may be set already, by a NO_DEVICE result) */
		udi_debug_printf("uvc: %04x:%04x gone\n", (int)rd->vid,
				 (int)rd->pid);
		rd->gone = TRUE;
		rd->gone_due = TRUE;
		/* META_CATALOGUE.md 1.4: the client's jobs end first (the
		   queued ones NOT_RESPONDING as job_kick reaches them),
		   then the one GONE (gone_try, also from job_end) */
		job_kick(rd);
		gone_try(rd);
	}
	udi_usbdi_event_res(cb);
}

/* ---- teardown ------------------------------------------------------------- *
 *
 * UDI_DMGMT_UNBIND: fail queued requests, let the one in progress end,
 * stop the stream (abort, alt 0), close the interface, unbind from
 * udi_usbdi, free what we own, then ack.
 */
static void
teardown_step(uvc_rdata_t *rd)
{
	udi_mgmt_cb_t *m;
	udi_cb_t *cb;
	int i;

	switch (rd->teardown) {
	case T_RUN:
		return;
	case T_DRAIN:
		while (rd->jq_len > 0) {
			cb = rd->jq[rd->jq_head];
			i = rd->jq_kind[rd->jq_head];
			rd->jq_head = (rd->jq_head + 1) % UVC_JOBQ;
			rd->jq_len--;
			if (i == J_CTRL)
				udi_x_video_ctrl_ack(UDI_MCB(cb,
						udi_x_video_ctrl_cb_t),
						UDI_STAT_ABORTED);
			else
				udi_x_video_stream_ack(UDI_MCB(cb,
						udi_x_video_stream_cb_t),
						UDI_STAT_ABORTED);
		}
		if (rd->job != J_NONE || rd->ctl_busy || rd->intfc_busy ||
		    rd->child_unbind != NULL)
			return;
		if (rd->streaming || rd->n_bufs > 0) {
			rd->stopping = TRUE;
			rd->streaming = FALSE;
			if (!stream_quiet(rd)) {
				if (!rd->pipe_busy && !rd->gone) {
					rd->pipe_cb->op = UDI_USBDI_PIPE_ABORT;
					rd->pipe_cb->ep_addr = rd->ep;
					rd->pipe_cb->result = UDI_USB_OK;
					rd->pipe_busy = TRUE;
					udi_usbdi_pipe_req(rd->pipe_cb);
				}
				return;
			}
			stream_free(rd);
			if (!rd->gone && rd->alt != 0) {
				rd->teardown = T_ALT0;
				rd->alt = 0;
				intfc_send(rd, UDI_USBDI_INTFC_SELECT_ALT, 0);
				return;
			}
		}
		/* FALLTHROUGH */
	case T_ALT0:
		rd->teardown = T_CLOSE;
		if (rd->di_bound) {
			intfc_send(rd, UDI_USBDI_INTFC_CLOSE, 0);
			return;
		}
		/* FALLTHROUGH */
	case T_CLOSE:
		rd->teardown = T_UNBIND;
		if (rd->di_bound) {
			udi_usbdi_unbind_req(rd->bind_cb);
			return;
		}
		rd->teardown = T_DONE;
		/* FALLTHROUGH */
	case T_UNBIND:
		if (rd->teardown == T_UNBIND)
			return;
		/* FALLTHROUGH */
	case T_DONE:
		if (rd->unbind_mgmt == NULL)
			return;
		while (rd->n_fr_free > 0)
			udi_cb_free(UDI_GCB(rd->fr_free[--rd->n_fr_free]));
		rd->n_fr = 0;
		for (i = 0; i < UVC_NXFER; i++)
			if (rd->xf[i] != NULL) {
				if (rd->xf[i]->data_buf != NULL)
					udi_buf_free(rd->xf[i]->data_buf);
				if (rd->xf[i]->pkt_buf != NULL)
					udi_buf_free(rd->xf[i]->pkt_buf);
				udi_cb_free(UDI_GCB(rd->xf[i]));
				rd->xf[i] = NULL;
			}
		if (rd->f_buf != NULL) {
			udi_buf_free(rd->f_buf);
			rd->f_buf = NULL;
		}
		if (rd->ctl_cb != NULL) {
			if (rd->ctl_cb->data_buf != NULL)
				udi_buf_free(rd->ctl_cb->data_buf);
			udi_cb_free(UDI_GCB(rd->ctl_cb));
			rd->ctl_cb = NULL;
		}
		if (rd->intfc_cb != NULL) {
			udi_cb_free(UDI_GCB(rd->intfc_cb));
			rd->intfc_cb = NULL;
		}
		if (rd->pipe_cb != NULL) {
			udi_cb_free(UDI_GCB(rd->pipe_cb));
			rd->pipe_cb = NULL;
		}
		if (rd->gcb != NULL) {
			udi_cb_free(rd->gcb);
			rd->gcb = NULL;
		}
		if (rd->stage != NULL) {
			udi_mem_free(rd->stage);
			rd->stage = NULL;
		}
		if (rd->bind_cb != NULL) {
			udi_cb_free(UDI_GCB(rd->bind_cb));
			rd->bind_cb = NULL;
		}
		if (rd->have_path) {
			udi_buf_path_free(rd->buf_path);
			rd->have_path = FALSE;
		}
		m = rd->unbind_mgmt;
		rd->unbind_mgmt = NULL;
		udi_devmgmt_ack(m, 0, UDI_OK);
		return;
	default:
		return;
	}
}

/* ---- enumeration: one child, the capture device --------------------------- */

static void
attr32(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t v)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, v);
	a->attr_length = sizeof (udi_ubit32_t);
	a->attr_type = UDI_ATTR_UBIT32;
}

static void
attrstr(udi_instance_attr_list_t *a, const char *name, const char *v)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, v);
	a->attr_length = (udi_ubit8_t)(udi_strlen(v) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
uvc_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	uvc_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	char s[16];

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (rd->enum_pos == 0 && rd->attach == A_DONE && !rd->gone &&
		    rd->teardown == T_RUN) {
			rd->enum_pos = 1;
			attr32(a++, "usb_vendor_id", rd->vid);
			attr32(a++, "usb_product_id", rd->pid);
			udi_snprintf(s, sizeof s, "%04x:%04x", (int)rd->vid,
				     (int)rd->pid);
			attrstr(a++, "identifier", s);
			attrstr(a++, "address_locator", "0");
			cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
			cb->child_ID = 0;
			udi_enumerate_ack(cb, UDI_ENUMERATE_OK, UVC_OPS_VID);
			return;
		}
		rd->enum_pos = 1;
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:
		if (rd->enum_new != NULL) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
			return;
		}
		rd->enum_new = cb;
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

/* ---- management ------------------------------------------------------------ */

static void
uvc_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
uvc_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	uvc_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->teardown != T_RUN) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	udi_debug_printf("uvc: unbind\n");
	if (rd->enum_new != NULL) {
		udi_enumerate_cb_t *e = rd->enum_new;

		rd->enum_new = NULL;
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	}
	rd->unbind_mgmt = cb;
	rd->teardown = T_DRAIN;
	teardown_step(rd);
}

static void
uvc_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t uvc_mgmt_ops = {
	uvc_usage_ind,
	uvc_enumerate_req,
	uvc_devmgmt_req,
	uvc_final_cleanup_req
};

static udi_usbdi_client_ops_t uvc_di_ops = {
	uvc_di_channel_event_ind,
	uvc_di_bind_ack,
	uvc_di_unbind_ack,
	uvc_di_intfc_ack,
	uvc_di_xfer_ack,
	uvc_di_pipe_ack,
	uvc_di_event_ind
};

static udi_x_video_provider_ops_t uvc_vid_ops = {
	uvc_vid_channel_event_ind,
	uvc_vid_bind_req,
	uvc_vid_unbind_req,
	uvc_vid_mode_req,
	uvc_vid_stream_req,
	uvc_vid_ctrl_req,
	uvc_vid_frame_res,
	uvc_vid_event_res
};

static udi_ubit8_t uvc_flags[8] = { 0 };

static udi_primary_init_t uvc_primary_init = {
	&uvc_mgmt_ops,
	uvc_flags,
	0,			/* mgmt scratch */
	UVC_N_ATTR,		/* enumeration attr list length */
	sizeof (uvc_rdata_t),
	0,
	0
};

static udi_ops_init_t uvc_ops_init_list[] = {
	{ UVC_OPS_DI, UVC_META_DI, UDI_USBDI_CLIENT_OPS_NUM, 0,
	  (udi_ops_vector_t *)&uvc_di_ops, uvc_flags },
	{ UVC_OPS_VID, UVC_META_VID, UDI_X_VIDEO_PROVIDER_OPS_NUM,
	  sizeof (uvc_chan_t),
	  (udi_ops_vector_t *)&uvc_vid_ops, uvc_flags },
	{ 0 }
};

static udi_cb_init_t uvc_cb_init_list[] = {
	{ UVC_CB_DI_BIND, UVC_META_DI, UDI_USBDI_BIND_CB_NUM, 0, 0, NULL },
	{ UVC_CB_DI_INTFC, UVC_META_DI, UDI_USBDI_INTFC_CB_NUM, 0, 0, NULL },
	{ UVC_CB_DI_XFER, UVC_META_DI, UDI_USBDI_XFER_CB_NUM, 0, 0, NULL },
	{ UVC_CB_DI_PIPE, UVC_META_DI, UDI_USBDI_PIPE_CB_NUM, 0, 0, NULL },
	{ UVC_CB_VID_FRAME, UVC_META_VID, UDI_X_VIDEO_FRAME_CB_NUM, 0, 0,
	  NULL },
	{ UVC_CB_VID_EVENT, UVC_META_VID, UDI_X_VIDEO_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ 0 }
};

static udi_gcb_init_t uvc_gcb_init_list[] = {
	{ UVC_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&uvc_primary_init,
	NULL,
	uvc_ops_init_list,
	uvc_cb_init_list,
	uvc_gcb_init_list,
	NULL
};
