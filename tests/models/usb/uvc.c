/*
 * tests/models/usb/uvc.c -- a packet-level model of a USB Video Class
 * 1.00 camera for the Linux host harness, modelled on the EeePC 901's
 * Chicony webcam (VID 04f2 PID b071) with descriptors of our choosing.  It
 * is controller-independent: the EHCI model (ehci.c) attaches it
 * at high speed, the UHCI model (uhci.c) at full speed, and both
 * hand it tokens (SETUP / OUT / IN on ep0, isochronous IN on 0x81) and
 * USB time.  It is the oracle for UVC drivers: model_uvc_frame() gives
 * the exact bytes of every video frame it streams.
 *
 * INDEPENDENT CHECK: written only from public specifications -- USB 2.0
 * ch. 5 (isochronous / high-bandwidth transfers), ch. 8, ch. 9; USB Video
 * Class 1.1 "Class Definitions for Video Devices" (descriptors ch. 3,
 * requests ch. 4, payload headers 2.4.3.3); "Uncompressed Payload" (YUY2);
 * "Motion-JPEG Payload".  No driver or emulator source was read.  Where
 * the specs leave freedom the model picks one behaviour and marks it
 * ASSUMED.
 *
 * Descriptors (speed fixed at model_uvc_new):
 *   device   bcdUSB 0x0200, class EF/02/01 (IAD), ep0 64, 04f2:b071,
 *            bcdDevice 0x0100, strings 1 (manufacturer) and 2 (product),
 *            one configuration.
 *   config   1, bmAttributes 0x80, bMaxPower 250 (500 mA), 2 interfaces:
 *            IAD (first 0, count 2, 0E/03/00);
 *            IF 0 alt 0 VideoControl 0E/01/00, no endpoints:
 *              VC header bcdUVC 0x0100, wTotalLength 51, dwClockFrequency
 *              48000000, baInterfaceNr {1};
 *              Input Terminal ID 1 ITT_CAMERA (0x0201), bControlSize 3,
 *              bmControls 0;
 *              Processing Unit ID 2, source 1, wMaxMultiplier 0,
 *              bControlSize 2, bmControls 0x0003 (Brightness, Contrast);
 *              Output Terminal ID 3 TT_STREAMING (0x0101), source 2;
 *            IF 1 alt 0 VideoStreaming 0E/02/00, no endpoints:
 *              VS input header bNumFormats 2, wTotalLength 255,
 *              bEndpointAddress 0x81, bmInfo 0, bTerminalLink 3, no still
 *              capture, no trigger, bControlSize 1, bmaControls 0, 0;
 *              format 1 VS_FORMAT_UNCOMPRESSED YUY2 (GUID 32595559-0000-
 *              0010-8000-00AA00389B71), 16 bpp, 3 frames, default frame 1;
 *              frames 1 640x480, 2 320x240, 3 160x120 (VS_FRAME_
 *              UNCOMPRESSED), each discrete intervals 333333, 666666,
 *              1000000 (default 333333), dwMaxVideoFrameBufferSize w*h*2,
 *              dwMin/MaxBitRate = buffer size * 8 * 10 / * 30;
 *              color matching (BT.709, BT.709, SMPTE 170M);
 *              format 2 VS_FORMAT_MJPEG, 2 frames, bmFlags 0, default 1;
 *              frames 1 640x480, 2 320x240 (VS_FRAME_MJPEG), same
 *              intervals, dwMaxVideoFrameBufferSize w*h; color matching;
 *            IF 1 alt 1..N, one endpoint 0x81 isochronous asynchronous
 *            (bmAttributes 0x05), bInterval 1:
 *              HS alt 1 128, 2 512, 3 1024, 4 0x0C00 (2x1024), 5 0x1400
 *              (3x1024);  FS alt 1 128, 2 256, 3 512, 4 1023.
 *   The device qualifier and the other-speed configuration are answered.
 *
 * Requests: standard (USB 2.0 ch. 9) as the HC models' devices plus
 * GET/SET_INTERFACE for IF 0 (alt 0) and IF 1 (alt 0..N); class requests
 * (UVC 1.1 ch. 4) on interfaces, wIndex = entity ID << 8 | interface:
 *   IF 0 entity 0  VC_REQUEST_ERROR_CODE_CONTROL (2): GET_CUR, GET_INFO
 *   IF 0 entity 2  PU_BRIGHTNESS_CONTROL (2): signed 16 bit, -64..64, RES
 *                  1, DEF 0;  PU_CONTRAST_CONTROL (3): 0..95, RES 1, DEF
 *                  32.  SET_CUR, GET_CUR/MIN/MAX/RES/DEF/LEN/INFO (INFO
 *                  0x03, LEN 2).  An out-of-range SET_CUR STALLs, error
 *                  code 4.
 *   IF 0 entity 1, 3: no controls (STALL, error code 6)
 *   IF 1 entity 0  VS_PROBE_CONTROL (1): SET_CUR, GET_CUR/MIN/MAX/DEF/LEN/
 *                  INFO;  VS_COMMIT_CONTROL (2): SET_CUR, GET_CUR/LEN/INFO.
 *                  26-byte UVC 1.0 structure, GET_INFO 0x03, GET_LEN 26.
 *
 * Negotiation (SET_CUR(PROBE), and SET_CUR(COMMIT) after its own check):
 *   - bFormatIndex not 1/2 -> format 1, frame 1; a valid format with a
 *     bad bFrameIndex -> frame 1 of that format.  SET_CUR(COMMIT) with an
 *     invalid format or frame index STALLs (error code 4) instead.
 *   - dwFrameInterval -> the nearest of 333333, 666666, 1000000 (a tie
 *     goes to the shorter interval).
 *   - dwMaxVideoFrameSize = w*h*2 (YUY2), w*h (MJPEG).
 *   - dwMaxPayloadTransferSize (ASSUMED values): HS 3072 for 640x480 YUY2
 *     at 333333, else 1024; FS 1023 for 640x480 and 320x240 (both
 *     formats), else 512.
 *   - bmHint is echoed; wKeyFrameRate, wPFrameRate, wCompQuality,
 *     wCompWindowSize 0; wDelay 32 (ms).  The host's values of the two
 *     sizes are ignored.
 *   - GET_MIN / GET_MAX(PROBE) = the current probe's format and frame
 *     negotiated at 333333 / 1000000; GET_DEF = format 1, frame 1, 333333.
 *   - power-on / bus reset: probe = commit = GET_DEF.
 *
 * Streaming (UVC 1.1 2.4.3, Uncompressed / MJPEG payload specs):
 *   - SET_INTERFACE(1, alt > 0) starts a stream with the COMMITTED state
 *     (the power-on default if nothing was ever committed: 640x480 YUY2,
 *     333333); frames are numbered n = 0, 1, 2... from there on, again
 *     from 0 at every alt > 0 selection.  SET_INTERFACE(1, 0), SET_
 *     CONFIGURATION and bus reset stop it.
 *   - Every isochronous IN (micro)frame gets one answer.  Payload size P =
 *     min(alt wMaxPacketSize x multiplier, dwMaxPayloadTransferSize);
 *     each payload is a 12-byte header and up to P - 12 bytes of the
 *     current frame; the last payload of a frame carries the rest (EOF).
 *   - Header: bHeaderLength 12, bmHeaderInfo EOH | SCR | PTS | FID
 *     [| EOF] [| ERR]; FID = n & 1; dwPTS = model_uvc_pts(interval, n);
 *     SCR = STC (32 bit, the 48 MHz clock: t125 * 6000) and the 11-bit SOF
 *     number of the (micro)frame, upper 5 bits 0.
 *   - Pacing: T0 = the camera time of the stream's first isochronous IN
 *     (ASSUMED: not the SET_INTERFACE); frame n is due at T0 + n *
 *     interval.  A frame starts at the first IN at or after its due time
 *     once the previous one has been sent completely.  While no frame is
 *     due the camera answers alternately with a zero-length packet and a
 *     header-only payload (12 bytes, PTS of the last frame, its FID, no
 *     EOF), starting with the zero-length one; the alternation runs over
 *     the whole stream.  A host polling slower than the data rate loses
 *     nothing: frames finish late and the next one, being due, starts at
 *     the very next IN (back to back until the camera is on time again).
 *   - High bandwidth (HS alt 4/5): the payload of a microframe is split
 *     into wMaxPacketSize packets; if the host issues fewer IN tokens
 *     (ntok) than P needs, the camera sends a shorter payload of ntok *
 *     1024 bytes (no data lost) and counts ISO_TOKENS.
 *   - Faults (one-shot, armed per frame number): ERR -> the middle payload
 *     (index (K-1)/2 of the frame's K payloads of nominal size) has
 *     bmHeaderInfo ERR set, its data is intact; DROP -> the middle payload
 *     gets no response at all (the HC sees a timeout) and its bytes are
 *     skipped, so the frame arrives that much short (with K = 1 the whole
 *     frame and its EOF are lost).  A faulted frame still counts in n.
 *
 * Frame content (the oracle, model_uvc_frame):
 *   YUY2 frame n: w*h*2 bytes, byte i = (uint8_t)(i*31 + n*7 + (i >> 9)).
 *   MJPEG frame n: len = min(1500 + (n * 977) % 4000, w*h) bytes:
 *   FF D8 ... FF D9, byte i (2 <= i < len-2) = (uint8_t)(i*13 + n) with
 *   0xFF replaced by 0xFE (no marker inside).
 *
 * ASSUMED (also):
 *   - Control pipe as the HC models' devices: tolerant status OUT stage,
 *     toggles with ACK-and-discard, protocol STALL for unsupported
 *     requests.  SET_INTERFACE takes effect at its SETUP stage.
 *   - Isochronous endpoints do not halt: CLEAR/SET_FEATURE(ENDPOINT_HALT,
 *     0x81) is accepted without effect while alt > 0, STALLs at alt 0
 *     (the endpoint does not exist then); GET_STATUS(0x81) reads 0.
 *   - A class request with a bad wIndex (interface > 1, entity not 0..3
 *     on IF 0, entity != 0 on IF 1, an endpoint other than 0x81 of a
 *     streaming alt) STALLs with error code 5 and counts ADDRESSING; an
 *     unknown selector or an unsupported request code STALLs (error code
 *     6 / 7) without a violation.  wLength != the control's length counts
 *     CLASS_LEN: SET_CUR then STALLs (error code 7), a GET is answered.
 *   - SET_CUR(COMMIT) while streaming STALLs with error code 2 (wrong
 *     state) and counts COMMIT_STREAMING.
 *   - The error code control is reset to 0 by every class request other
 *     than GET_CUR of itself.
 *   - A non-isochronous IN/OUT to endpoint 1 counts NOT_ISOC, to another
 *     endpoint NO_EP (no response either way).
 *   - No interrupt status endpoint.  Remote wakeup is stored only.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "uvc.h"

#define MPS0		64
#define NFAULT		16
#define CBUF		1024
#define WDELAY		32

enum { CT_IDLE, CT_DATA_IN, CT_DATA_OUT, CT_STATUS_IN, CT_STALL };

/* standard requests */
#define REQ_GET_STATUS		0
#define REQ_CLEAR_FEATURE	1
#define REQ_SET_FEATURE		3
#define REQ_SET_ADDRESS		5
#define REQ_GET_DESCRIPTOR	6
#define REQ_GET_CONFIGURATION	8
#define REQ_SET_CONFIGURATION	9
#define REQ_GET_INTERFACE	10
#define REQ_SET_INTERFACE	11

/* UVC request codes (A.8) */
#define SET_CUR		0x01
#define GET_CUR		0x81
#define GET_MIN		0x82
#define GET_MAX		0x83
#define GET_RES		0x84
#define GET_LEN		0x85
#define GET_INFO	0x86
#define GET_DEF		0x87

/* control selectors (A.9) */
#define VC_REQUEST_ERROR_CODE_CONTROL	0x02
#define PU_BRIGHTNESS_CONTROL		0x02
#define PU_CONTRAST_CONTROL		0x03
#define VS_PROBE_CONTROL		0x01
#define VS_COMMIT_CONTROL		0x02

/* request error codes (4.2.1.2) */
#define EC_NONE		0x00
#define EC_STATE	0x02
#define EC_RANGE	0x04
#define EC_UNIT		0x05
#define EC_CONTROL	0x06
#define EC_REQUEST	0x07

struct model_uvc {
	int		hs;
	int		state;
	uint8_t		addr, new_addr;
	int		addr_pending;
	uint8_t		config;
	int		rwake;
	int		alt;
	/* default control pipe */
	int		ct, cdone;
	uint8_t		tog_in0, tog_out0;
	uint8_t		setup[8];
	uint16_t	wlen, clen, coff;
	uint8_t		cbuf[CBUF];
	/* class state */
	model_uvc_params_t probe, commit;
	uint16_t	hint;
	int		bright, contrast;
	uint8_t		errcode;
	/* time */
	uint64_t	t125;
	unsigned	sof;
	/* the stream */
	int		streaming, started;
	model_uvc_params_t sp;
	unsigned	alt_mps, alt_mult, psize;
	uint64_t	t0;		/* 100 ns */
	unsigned	next_n, fn, pidx, mid, idle_k;
	int		in_frame, fid, err_now, drop_now;
	size_t		flen, foff;
	uint32_t	pts;
	/* faults */
	unsigned	ferr[NFAULT], fdrop[NFAULT];
	int		nferr, nfdrop;
	/* counters */
	unsigned long	cnt[MODEL_UVC_C_N], viol[MODEL_UVC_V_N], n_logs;
	/* descriptors */
	uint8_t		cfg[512], osc[512];
	int		cfglen, osclen;
	struct model_uvc *next;
};

static model_uvc_t *cams;	/* live cameras, newest first */

static const char *const vname[MODEL_UVC_V_N] = {
	"setup-busy", "setup-bad", "toggle-out", "ctrl-seq", "status-len",
	"req-state", "oversize", "unconf-ep", "no-ep", "not-isoc",
	"addressing", "class-len", "commit-streaming", "iso-tokens"
};

/* ---- the formats ---------------------------------------------------------- */

#ifdef MODEL_TEGRA_USB
/* The AC100 probe records maximum dimensions only. Frame lengths,
 * intervals, compression and alternate settings below are synthetic. */
static const unsigned fr_w[2][4] = { { 640, 320, 160, 1280 }, { 640, 320, 1280 } };
static const unsigned fr_h[2][4] = { { 480, 240, 120, 1024 }, { 480, 240, 1024 } };
static const int fr_n[2] = { 4, 3 };
#else
static const unsigned fr_w[2][3] = { { 640, 320, 160 }, { 640, 320, 0 } };
static const unsigned fr_h[2][3] = { { 480, 240, 120 }, { 480, 240, 0 } };
static const int fr_n[2] = { 3, 2 };
#endif
static const uint32_t ivals[3] = { 333333, 666666, 1000000 };

static const unsigned hs_alt[MODEL_UVC_HS_ALTS + 1] = {
	0, 128, 512, 1024, 0x0C00, 0x1400
};
static const unsigned fs_alt[MODEL_UVC_FS_ALTS + 1] = {
	0, 128, 256, 512, 1023
};

static int
valid(int fmt, int frm)
{
	return fmt >= 1 && fmt <= 2 && frm >= 1 && frm <= fr_n[fmt - 1];
}

static void
put16(uint8_t *p, unsigned v)
{
	p[0] = v & 0xff;
	p[1] = (v >> 8) & 0xff;
}

static void
put32(uint8_t *p, uint32_t v)
{
	p[0] = v & 0xff;
	p[1] = (v >> 8) & 0xff;
	p[2] = (v >> 16) & 0xff;
	p[3] = (v >> 24) & 0xff;
}

static uint32_t
get32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 |
	       (uint32_t)p[3] << 24;
}

static unsigned
umin(unsigned a, unsigned b)
{
	return a < b ? a : b;
}

static void
violation(model_uvc_t *c, int k)
{
	c->viol[k]++;
	if (c->n_logs++ < 16)
		fprintf(stderr, "[uvc-model] VIOLATION: %s\n", vname[k]);
}

/* ---- the oracle ------------------------------------------------------------- */

static size_t
frame_len(int fmt, int frm, unsigned n)
{
	size_t wh, len;

	if (!valid(fmt, frm))
		return 0;
	wh = (size_t)fr_w[fmt - 1][frm - 1] * fr_h[fmt - 1][frm - 1];
	if (fmt == MODEL_UVC_FMT_YUY2)
		return wh * 2;
#ifdef MODEL_TEGRA_USB
	if (frm == 3)
		return wh - (n % 4) * 65537;
#endif
	len = 1500 + (n * 977u) % 4000;
	return len < wh ? len : wh;
}

static uint8_t
frame_byte(int fmt, unsigned n, size_t i, size_t len)
{
	uint8_t v;

	if (fmt == MODEL_UVC_FMT_YUY2)
		return (uint8_t)(i * 31 + n * 7 + (i >> 9));
	if (i == 0 || i == len - 2)
		return 0xFF;
	if (i == 1)
		return 0xD8;
	if (i == len - 1)
		return 0xD9;
	v = (uint8_t)(i * 13 + n);
	return v == 0xFF ? 0xFE : v;
}

size_t
model_uvc_frame(int format_index, int frame_index, unsigned n,
		  uint8_t *buf, size_t cap)
{
	size_t len = frame_len(format_index, frame_index, n), i;

	for (i = 0; buf && i < len && i < cap; i++)
		buf[i] = frame_byte(format_index, n, i, len);
	return len;
}

uint32_t
model_uvc_pts(uint32_t interval, unsigned n)
{
	return MODEL_UVC_PTS_BASE + (uint32_t)((uint64_t)n * interval * 24 / 5);
}

long
model_uvc_pts_frame(uint32_t interval, uint32_t pts)
{
	uint64_t d = (uint32_t)(pts - MODEL_UVC_PTS_BASE), n;

	if (interval == 0)
		return pts == MODEL_UVC_PTS_BASE ? 0 : -1;
	/* n * interval * 4.8 = d (floor): n is near d / (4.8 * interval) */
	n = d * 5 / ((uint64_t)interval * 24);
	for (d = n ? n - 1 : 0; d <= n + 1 && d <= 1000000; d++)
		if (model_uvc_pts(interval, (unsigned)d) == pts)
			return (long)d;
	return -1;
}

static uint32_t
max_payload(int hs, int fmt, int frm, uint32_t ival)
{
	unsigned w = fr_w[fmt - 1][frm - 1];

#ifdef MODEL_TEGRA_USB
	if (hs && getenv("MODEL_UVC_MAX_PAYLOAD"))
		return atoi(getenv("MODEL_UVC_MAX_PAYLOAD"));
	if (hs && w == 1280)
		return 3072;
#endif
	if (hs)
		return fmt == MODEL_UVC_FMT_YUY2 && w == 640 && ival == 333333 ?
			3072 : 1024;
	return w == 640 || w == 320 ? 1023 : 512;
}

int
model_uvc_negotiate(int high_speed, int format, int frame,
		      uint32_t interval, model_uvc_params_t *out)
{
	int clamped = 0, i, best = 0;
	uint32_t d, bd = 0xFFFFFFFFu;

	if (format < 1 || format > 2) {
		format = 1;
		frame = 1;
		clamped = 1;
	} else if (frame < 1 || frame > fr_n[format - 1]) {
		frame = 1;
		clamped = 1;
	}
	for (i = 0; i < 3; i++) {
		d = interval > ivals[i] ? interval - ivals[i] :
		    ivals[i] - interval;
		if (d < bd) {
			bd = d;
			best = i;
		}
	}
	out->format = format;
	out->frame = frame;
	out->width = fr_w[format - 1][frame - 1];
	out->height = fr_h[format - 1][frame - 1];
	out->interval = ivals[best];
	out->max_frame = (uint32_t)out->width * out->height *
			 (format == MODEL_UVC_FMT_YUY2 ? 2 : 1);
#ifdef MODEL_TEGRA_USB
	if (frame == 4)
		out->interval = 2000000;
	/* Inject a probe reply one byte over the platform frame budget. */
	if (out->width == 1280 && out->interval == 666666)
		out->max_frame = 2621441;
#endif
	out->max_payload = max_payload(high_speed, format, frame,
				       out->interval);
	return clamped;
}

unsigned
model_uvc_alt_wmaxpacket(int high_speed, int alt)
{
	if (alt < 1 || alt > (high_speed ? MODEL_UVC_HS_ALTS : MODEL_UVC_FS_ALTS))
		return 0;
	return high_speed ? hs_alt[alt] : fs_alt[alt];
}

unsigned
model_uvc_alt_bytes(int high_speed, int alt)
{
	unsigned w = model_uvc_alt_wmaxpacket(high_speed, alt);

	return (w & 0x7FF) * (((w >> 11) & 3) + 1);
}

unsigned
model_uvc_payload_size(int high_speed, int alt, uint32_t max_payload)
{
	unsigned b = model_uvc_alt_bytes(high_speed, alt);

	return b < max_payload ? b : max_payload;
}

/* ---- descriptors ------------------------------------------------------------ */

static const uint8_t dev_desc[18] = {
	18, 1, 0x00, 0x02, 0xEF, 0x02, 0x01, MPS0,
	MODEL_UVC_VID & 0xff, MODEL_UVC_VID >> 8, MODEL_UVC_PID & 0xff, MODEL_UVC_PID >> 8,
	0x00, 0x01, 1, 2, 0, 1
};

static const uint8_t qual_desc[10] = {
	10, 6, 0x00, 0x02, 0xEF, 0x02, 0x01, MPS0, 1, 0
};

static const uint8_t yuy2_guid[16] = {
	0x59, 0x55, 0x59, 0x32, 0x00, 0x00, 0x10, 0x00,
	0x80, 0x00, 0x00, 0xAA, 0x00, 0x38, 0x9B, 0x71
};

static int
frame_desc(uint8_t *b, int fmt, int frm)
{
	unsigned w = fr_w[fmt - 1][frm - 1], h = fr_h[fmt - 1][frm - 1];
	uint32_t bytes = (uint32_t)w * h * (fmt == MODEL_UVC_FMT_YUY2 ? 2 : 1);
	int i;

	b[0] = 38;
	b[1] = 0x24;
	b[2] = fmt == MODEL_UVC_FMT_YUY2 ? 0x05 : 0x07;
	b[3] = (uint8_t)frm;
	b[4] = 0;				/* bmCapabilities */
	put16(b + 5, w);
	put16(b + 7, h);
#ifdef MODEL_TEGRA_USB
	if (frm == 4) {
		b[0] = 30;
		put32(b + 9, bytes * 8 * 5);
		put32(b + 13, bytes * 8 * 5);
		put32(b + 17, bytes);
		put32(b + 21, 2000000);
		b[25] = 1;
		put32(b + 26, 2000000);
		return 30;
	}
#endif
	put32(b + 9, bytes * 8 * 10);		/* dwMinBitRate: 10 fps */
	put32(b + 13, bytes * 8 * 30);		/* dwMaxBitRate: 30 fps */
	put32(b + 17, bytes);			/* dwMaxVideoFrameBufferSize */
	put32(b + 21, ivals[0]);		/* dwDefaultFrameInterval */
	b[25] = 3;				/* discrete */
	for (i = 0; i < 3; i++)
		put32(b + 26 + 4 * i, ivals[i]);
	return 38;
}

/* the configuration descriptor at speed hs, bDescriptorType type */
static int
build_config(uint8_t *b, int hs, int type)
{
	static const uint8_t color[6] = { 6, 0x24, 0x0D, 1, 1, 4 };
	int n = 0, vs, i, nalt = hs ? MODEL_UVC_HS_ALTS : MODEL_UVC_FS_ALTS;

	/* configuration */
	b[n++] = 9; b[n++] = (uint8_t)type; n += 2;
	b[n++] = 2; b[n++] = 1; b[n++] = 0; b[n++] = 0x80; b[n++] = 250;
	/* IAD */
	b[n++] = 8; b[n++] = 0x0B; b[n++] = 0; b[n++] = 2;
	b[n++] = 0x0E; b[n++] = 0x03; b[n++] = 0x00; b[n++] = 2;
	/* VideoControl interface */
	b[n++] = 9; b[n++] = 4; b[n++] = 0; b[n++] = 0; b[n++] = 0;
	b[n++] = 0x0E; b[n++] = 0x01; b[n++] = 0x00; b[n++] = 2;
	/* VC header */
	b[n++] = 13; b[n++] = 0x24; b[n++] = 0x01;
	put16(b + n, 0x0100); n += 2;
	put16(b + n, 13 + 18 + 11 + 9); n += 2;
	put32(b + n, MODEL_UVC_CLOCK_HZ); n += 4;
	b[n++] = 1; b[n++] = 1;
	/* Input Terminal: camera */
	b[n++] = 18; b[n++] = 0x24; b[n++] = 0x02; b[n++] = MODEL_UVC_ID_IT;
	put16(b + n, 0x0201); n += 2;
	b[n++] = 0; b[n++] = 0;
	put16(b + n, 0); n += 2;
	put16(b + n, 0); n += 2;
	put16(b + n, 0); n += 2;
	b[n++] = 3; b[n++] = 0; b[n++] = 0; b[n++] = 0;
	/* Processing Unit */
	b[n++] = 11; b[n++] = 0x24; b[n++] = 0x05; b[n++] = MODEL_UVC_ID_PU;
	b[n++] = MODEL_UVC_ID_IT;
	put16(b + n, 0); n += 2;
	b[n++] = 2; b[n++] = 0x03; b[n++] = 0x00; b[n++] = 0;
	/* Output Terminal: streaming */
	b[n++] = 9; b[n++] = 0x24; b[n++] = 0x03; b[n++] = MODEL_UVC_ID_OT;
	put16(b + n, 0x0101); n += 2;
	b[n++] = 0; b[n++] = MODEL_UVC_ID_PU; b[n++] = 0;
	/* VideoStreaming interface, alt 0 */
	b[n++] = 9; b[n++] = 4; b[n++] = 1; b[n++] = 0; b[n++] = 0;
	b[n++] = 0x0E; b[n++] = 0x02; b[n++] = 0x00; b[n++] = 0;
	/* VS input header */
	vs = n;
	b[n++] = 15; b[n++] = 0x24; b[n++] = 0x01; b[n++] = 2;
	n += 2;					/* wTotalLength below */
	b[n++] = MODEL_UVC_EP_ISOC; b[n++] = 0; b[n++] = MODEL_UVC_ID_OT;
	b[n++] = 0; b[n++] = 0; b[n++] = 0; b[n++] = 1; b[n++] = 0;
	b[n++] = 0;
	/* format 1: uncompressed YUY2 */
	b[n++] = 27; b[n++] = 0x24; b[n++] = 0x04; b[n++] = 1; b[n++] = (uint8_t)fr_n[0];
	memcpy(b + n, yuy2_guid, 16); n += 16;
	b[n++] = 16; b[n++] = 1; b[n++] = 0; b[n++] = 0; b[n++] = 0;
	b[n++] = 0;
	for (i = 1; i <= fr_n[0]; i++)
		n += frame_desc(b + n, 1, i);
	memcpy(b + n, color, 6); n += 6;
	/* format 2: MJPEG */
	b[n++] = 11; b[n++] = 0x24; b[n++] = 0x06; b[n++] = 2; b[n++] = (uint8_t)fr_n[1];
	b[n++] = 0; b[n++] = 1; b[n++] = 0; b[n++] = 0; b[n++] = 0;
	b[n++] = 0;
	for (i = 1; i <= fr_n[1]; i++)
		n += frame_desc(b + n, 2, i);
	memcpy(b + n, color, 6); n += 6;
	put16(b + vs + 4, (unsigned)(n - vs));
	/* alternate settings 1..N */
	for (i = 1; i <= nalt; i++) {
		unsigned w = hs ? hs_alt[i] : fs_alt[i];

		b[n++] = 9; b[n++] = 4; b[n++] = 1; b[n++] = (uint8_t)i;
		b[n++] = 1; b[n++] = 0x0E; b[n++] = 0x02; b[n++] = 0x00;
		b[n++] = 0;
		b[n++] = 7; b[n++] = 5; b[n++] = MODEL_UVC_EP_ISOC; b[n++] = 0x05;
		put16(b + n, w); n += 2;
		b[n++] = 1;
	}
	put16(b + 2, (unsigned)n);
	return n;
}

static int
string_desc(int idx, uint8_t *b)
{
	const char *s;
	int i, n;

	if (idx == 0) {
		b[0] = 4; b[1] = 3; b[2] = 0x09; b[3] = 0x04;
		return 4;
	}
	if (idx == 1)
		s = "UX UVC model";
	else if (idx == 2)
		s = "Model UVC camera";
	else
		return -1;
	n = (int)strlen(s);
	b[0] = (uint8_t)(2 + 2 * n);
	b[1] = 3;
	for (i = 0; i < n; i++) {
		b[2 + 2 * i] = (uint8_t)s[i];
		b[3 + 2 * i] = 0;
	}
	return 2 + 2 * n;
}

/* ---- state ------------------------------------------------------------------ */

static void
stream_stop(model_uvc_t *c)
{
	c->streaming = 0;
	c->started = 0;
	c->in_frame = 0;
	c->psize = 0;
}

static void
stream_start(model_uvc_t *c, int alt)
{
	unsigned w = model_uvc_alt_wmaxpacket(c->hs, alt);

	c->streaming = 1;
	c->started = 0;
	c->sp = c->commit;
	c->alt_mps = w & 0x7FF;
	c->alt_mult = ((w >> 11) & 3) + 1;
	c->psize = model_uvc_payload_size(c->hs, alt, c->sp.max_payload);
	c->next_n = 0;
	c->in_frame = 0;
	c->idle_k = 0;
	c->fid = 0;
	c->pts = model_uvc_pts(c->sp.interval, 0);
	c->cnt[MODEL_UVC_C_STREAM_STARTS]++;
}

static void
class_defaults(model_uvc_t *c)
{
	model_uvc_negotiate(c->hs, 1, 1, ivals[0], &c->probe);
	c->commit = c->probe;
	c->hint = 0;
	c->bright = 0;
	c->contrast = 32;
	c->errcode = EC_NONE;
}

model_uvc_t *
model_uvc_new(int high_speed)
{
	model_uvc_t *c = calloc(1, sizeof *c);

	if (!c)
		return NULL;
	c->hs = high_speed != 0;
	c->state = MODEL_UVC_DEV_POWERED;
	c->cfglen = build_config(c->cfg, c->hs, 2);
	c->osclen = build_config(c->osc, !c->hs, 7);
	class_defaults(c);
	c->next = cams;
	cams = c;
	return c;
}

void
model_uvc_free(model_uvc_t *c)
{
	model_uvc_t **pp;

	if (!c)
		return;
	for (pp = &cams; *pp; pp = &(*pp)->next)
		if (*pp == c) {
			*pp = c->next;
			break;
		}
	free(c);
}

model_uvc_t *
model_uvc_current(void)
{
	return cams;
}

void
model_uvc_bus_reset(model_uvc_t *c)
{
	c->state = MODEL_UVC_DEV_RESET;
	c->addr = 0;
	c->addr_pending = 0;
	c->config = 0;
	c->rwake = 0;
	c->alt = 0;
	c->ct = CT_IDLE;
	c->tog_in0 = c->tog_out0 = 0;
	stream_stop(c);
	class_defaults(c);
}

void
model_uvc_reset_done(model_uvc_t *c)
{
	if (c->state == MODEL_UVC_DEV_RESET)
		c->state = MODEL_UVC_DEV_DEFAULT;
}

void
model_uvc_clock(model_uvc_t *c, uint64_t t125, unsigned sof)
{
	c->t125 = t125;
	c->sof = sof & 0x7FF;
}

/* ---- class requests (UVC 1.1 ch. 4) ----------------------------------------- */

static void
probe_put(model_uvc_t *c, uint8_t *b, const model_uvc_params_t *p)
{
	memset(b, 0, MODEL_UVC_PROBE_LEN);
	put16(b, c->hint);
	b[2] = (uint8_t)p->format;
	b[3] = (uint8_t)p->frame;
	put32(b + 4, p->interval);
	put16(b + 16, WDELAY);
	put32(b + 18, p->max_frame);
	put32(b + 22, p->max_payload);
}

/* parameter length of a control (0 = no such control) */
static unsigned
ctl_len(unsigned ifc, unsigned ent, unsigned sel)
{
	if (ifc == 0 && ent == 0 && sel == VC_REQUEST_ERROR_CODE_CONTROL)
		return 1;
	if (ifc == 0 && ent == MODEL_UVC_ID_PU &&
	    (sel == PU_BRIGHTNESS_CONTROL || sel == PU_CONTRAST_CONTROL))
		return 2;
	if (ifc == 1 && ent == 0 &&
	    (sel == VS_PROBE_CONTROL || sel == VS_COMMIT_CONTROL))
		return MODEL_UVC_PROBE_LEN;
	return 0;
}

/* is request req supported by the control? */
static int
ctl_supports(unsigned ifc, unsigned ent, unsigned sel, unsigned req)
{
	if (ifc == 0 && ent == 0)		/* error code: read-only */
		return req == GET_CUR || req == GET_INFO;
	if (ifc == 0)				/* PU controls: all */
		return 1;
	if (sel == VS_PROBE_CONTROL)
		return req != GET_RES;
	return req == SET_CUR || req == GET_CUR || req == GET_LEN ||
	       req == GET_INFO;
}

static int
pu_value(model_uvc_t *c, unsigned sel, unsigned req)
{
	int br = sel == PU_BRIGHTNESS_CONTROL;

	switch (req) {
	case GET_CUR:	return br ? c->bright : c->contrast;
	case GET_MIN:	return br ? -64 : 0;
	case GET_MAX:	return br ? 64 : 95;
	case GET_RES:	return 1;
	default:	return br ? 0 : 32;		/* GET_DEF */
	}
}

/* a class request at its SETUP: -1 STALL, else IN bytes in cbuf */
static int
class_request(model_uvc_t *c, int in, int rcp, unsigned req, unsigned wv,
	      unsigned wi, unsigned wl)
{
	unsigned ifc = wi & 0xff, ent = wi >> 8, sel = wv >> 8, len;
	uint8_t *b = c->cbuf;
	model_uvc_params_t p;

	if (!(req == GET_CUR && rcp == 1 && ifc == 0 && ent == 0 &&
	      sel == VC_REQUEST_ERROR_CODE_CONTROL))
		c->errcode = EC_NONE;
	if (rcp == 2) {				/* endpoint: no controls */
		if (wi != MODEL_UVC_EP_ISOC || c->alt == 0)
			violation(c, MODEL_UVC_V_ADDRESSING);
		c->errcode = EC_CONTROL;
		return -1;
	}
	if (rcp != 1)
		return -1;
	if (ifc > 1 || (ifc == 0 && ent > MODEL_UVC_ID_OT) ||
	    (ifc == 1 && ent != 0)) {
		violation(c, MODEL_UVC_V_ADDRESSING);
		c->errcode = EC_UNIT;
		return -1;
	}
	len = ctl_len(ifc, ent, sel);
	if (len == 0 || (wv & 0xff) != 0) {
		c->errcode = EC_CONTROL;
		return -1;
	}
	if ((req != SET_CUR && (req < GET_CUR || req > GET_DEF)) ||
	    in != (req != SET_CUR) || !ctl_supports(ifc, ent, sel, req)) {
		c->errcode = EC_REQUEST;
		return -1;
	}
	if (req == GET_LEN) {
		if (wl != 2)
			violation(c, MODEL_UVC_V_CLASS_LEN);
		put16(b, len);
		return 2;
	}
	if (req == GET_INFO) {
		if (wl != 1)
			violation(c, MODEL_UVC_V_CLASS_LEN);
		b[0] = ifc == 0 && ent == 0 ? 0x01 : 0x03;
		return 1;
	}
	if (wl != len) {
		violation(c, MODEL_UVC_V_CLASS_LEN);
		if (req == SET_CUR) {
			c->errcode = EC_REQUEST;
			return -1;
		}
	}
	if (req == SET_CUR)
		return 0;		/* done when the data stage ends */
	if (ifc == 0 && ent == 0) {
		b[0] = c->errcode;
		return 1;
	}
	if (ifc == 0) {
		put16(b, (unsigned)pu_value(c, sel, req) & 0xFFFFu);
		return 2;
	}
	if (sel == VS_COMMIT_CONTROL) {
		probe_put(c, b, &c->commit);
		return MODEL_UVC_PROBE_LEN;
	}
	switch (req) {
	case GET_CUR:
		p = c->probe;
		break;
	case GET_MIN:
	case GET_MAX:
		model_uvc_negotiate(c->hs, c->probe.format, c->probe.frame,
				      req == GET_MIN ? ivals[0] : ivals[2], &p);
		break;
	default:		/* GET_DEF */
		model_uvc_negotiate(c->hs, 1, 1, ivals[0], &p);
		break;
	}
	probe_put(c, b, &p);
	return MODEL_UVC_PROBE_LEN;
}

/* SET_CUR data stage complete: 0 ok, -1 STALL the status stage */
static int
class_set(model_uvc_t *c)
{
	const uint8_t *s = c->setup, *b = c->cbuf;
	unsigned ifc = s[4], sel = s[3];
	int v;

	if (ifc == 0) {
		v = (int)(b[0] | b[1] << 8);
		if (sel == PU_BRIGHTNESS_CONTROL) {
			v = (int16_t)v;
			if (v < -64 || v > 64)
				goto range;
			c->bright = v;
		} else {
			if (v > 95)
				goto range;
			c->contrast = v;
		}
		return 0;
	}
	if (sel == VS_PROBE_CONTROL) {
		c->hint = (uint16_t)(b[0] | b[1] << 8);
		model_uvc_negotiate(c->hs, b[2], b[3], get32(b + 4),
				      &c->probe);
		return 0;
	}
	/* COMMIT */
	if (c->alt != 0) {
		violation(c, MODEL_UVC_V_COMMIT_STREAMING);
		c->errcode = EC_STATE;
		return -1;
	}
	if (!valid(b[2], b[3]))
		goto range;
	model_uvc_negotiate(c->hs, b[2], b[3], get32(b + 4), &c->commit);
	c->cnt[MODEL_UVC_C_COMMITS]++;
	return 0;
range:
	c->errcode = EC_RANGE;
	return -1;
}

/* ---- standard requests (USB 2.0 ch. 9) -------------------------------------- */

static int
ctl_request(model_uvc_t *c)
{
	const uint8_t *s = c->setup;
	uint8_t bm = s[0], req = s[1], *b = c->cbuf;
	unsigned wv = s[2] | s[3] << 8, wi = s[4] | s[5] << 8;
	unsigned wl = s[6] | s[7] << 8;
	int type = (bm >> 5) & 3, rcp = bm & 0x1f, in = (bm & 0x80) != 0;
	int nalt = c->hs ? MODEL_UVC_HS_ALTS : MODEL_UVC_FS_ALTS;

	if (type == 0 && c->state == MODEL_UVC_DEV_DEFAULT &&
	    req != REQ_GET_DESCRIPTOR && req != REQ_SET_ADDRESS &&
	    req != REQ_GET_STATUS) {
		violation(c, MODEL_UVC_V_REQ_STATE);
		return -1;
	}
	if (c->state != MODEL_UVC_DEV_CONFIGURED &&
	    ((rcp == 1 && !(type == 0 && req == REQ_GET_DESCRIPTOR)) ||
	     (rcp == 2 && (wi & 0x0f) != 0) || type == 1)) {
		violation(c, MODEL_UVC_V_REQ_STATE);
		return -1;
	}
	if (type == 1)
		return class_request(c, in, rcp, req, wv, wi, wl);
	if (type != 0)
		return -1;
	switch (req) {
	case REQ_GET_STATUS:
		if (!in || wv != 0 || wl != 2)
			return -1;
		b[0] = b[1] = 0;
		if (rcp == 0)
			b[0] = (uint8_t)(c->rwake ? 2 : 0);
		else if (rcp == 1) {
			if (wi > 1)
				return -1;
		} else if (rcp == 2) {
			if (wi != 0 && wi != 0x80 &&
			    !(wi == MODEL_UVC_EP_ISOC && c->alt))
				return -1;
		} else
			return -1;
		return 2;
	case REQ_CLEAR_FEATURE:
	case REQ_SET_FEATURE:
		if (in || wl != 0)
			return -1;
		if (rcp == 0 && wv == 1 && wi == 0) {	/* REMOTE_WAKEUP */
			c->rwake = req == REQ_SET_FEATURE;
			return 0;
		}
		if (rcp == 2 && wv == 0 &&		/* ENDPOINT_HALT */
		    (wi == 0 || wi == 0x80 ||
		     (wi == MODEL_UVC_EP_ISOC && c->alt)))
			return 0;	/* ep0 / isochronous: no halt */
		return -1;
	case REQ_SET_ADDRESS:
		if (in || rcp != 0 || wl != 0 || wi != 0 || wv > 127)
			return -1;
		if (c->state == MODEL_UVC_DEV_CONFIGURED)
			violation(c, MODEL_UVC_V_REQ_STATE);
		c->new_addr = (uint8_t)wv;
		c->addr_pending = 1;
		return 0;
	case REQ_GET_DESCRIPTOR:
		if (!in || rcp != 0)
			return -1;
		switch (wv >> 8) {
		case 1:
			if (wv & 0xff)
				return -1;
			memcpy(b, dev_desc, 18);
			return 18;
		case 2:
			if (wv & 0xff)
				return -1;
			memcpy(b, c->cfg, (size_t)c->cfglen);
			return c->cfglen;
		case 7:
			if (wv & 0xff)
				return -1;
			memcpy(b, c->osc, (size_t)c->osclen);
			return c->osclen;
		case 3:
			return string_desc(wv & 0xff, b);
		case 6:
			if (wv & 0xff)
				return -1;
			memcpy(b, qual_desc, sizeof qual_desc);
			return sizeof qual_desc;
		}
		return -1;
	case REQ_GET_CONFIGURATION:
		if (!in || rcp != 0 || wl != 1)
			return -1;
		b[0] = c->config;
		return 1;
	case REQ_SET_CONFIGURATION:
		if (in || rcp != 0 || wl != 0 || wv > 1)
			return -1;
		c->config = (uint8_t)wv;
		c->state = wv ? MODEL_UVC_DEV_CONFIGURED : MODEL_UVC_DEV_ADDRESS;
		c->alt = 0;
		stream_stop(c);
		return 0;
	case REQ_GET_INTERFACE:
		if (!in || rcp != 1 || wv != 0 || wl != 1 || wi > 1)
			return -1;
		b[0] = (uint8_t)(wi == 1 ? c->alt : 0);
		return 1;
	case REQ_SET_INTERFACE:
		if (in || rcp != 1 || wl != 0 || wi > 1)
			return -1;
		if (wi == 0)
			return wv == 0 ? 0 : -1;
		if ((int)wv > nalt)
			return -1;
		c->alt = (int)wv;
		stream_stop(c);
		if (wv)
			stream_start(c, (int)wv);
		return 0;
	}
	return -1;
}

/* ---- the default control pipe ------------------------------------------------- */

static int
ctl_setup(model_uvc_t *c, int tog, const uint8_t *p, unsigned n)
{
	int r;
	unsigned wl;

	if (n != 8) {
		violation(c, MODEL_UVC_V_SETUP_BAD);
		return MODEL_UVC_H_NONE;
	}
	if (tog)
		violation(c, MODEL_UVC_V_SETUP_BAD);
	if (c->ct != CT_IDLE && c->ct != CT_STALL)
		violation(c, MODEL_UVC_V_SETUP_BUSY);
	memcpy(c->setup, p, 8);
	wl = p[6] | p[7] << 8;
	c->wlen = (uint16_t)wl;
	c->coff = 0;
	c->cdone = 0;
	c->addr_pending = 0;
	c->tog_in0 = c->tog_out0 = 1;
	r = ctl_request(c);
	if (r < 0) {
		c->ct = CT_STALL;
	} else if (wl == 0) {
		c->ct = CT_STATUS_IN;
	} else if (p[0] & 0x80) {
		c->clen = (uint16_t)umin((unsigned)r, wl);
		c->ct = CT_DATA_IN;
	} else if (wl > sizeof c->cbuf) {
		c->ct = CT_STALL;
	} else {
		c->clen = (uint16_t)wl;
		c->ct = CT_DATA_OUT;
	}
	return MODEL_UVC_H_ACK;
}

static int
ctl_in(model_uvc_t *c, uint8_t *buf, unsigned *n, int *tog)
{
	switch (c->ct) {
	case CT_STALL:
		return MODEL_UVC_H_STALL;
	case CT_DATA_IN:
		if (c->cdone)
			break;
		*n = umin(MPS0, (unsigned)(c->clen - c->coff));
		memcpy(buf, c->cbuf + c->coff, *n);
		*tog = c->tog_in0;
		return MODEL_UVC_H_DATA;
	case CT_STATUS_IN:
		*n = 0;
		*tog = 1;
		return MODEL_UVC_H_DATA;
	}
	violation(c, MODEL_UVC_V_CTRL_SEQ);
	c->ct = CT_STALL;
	return MODEL_UVC_H_STALL;
}

static void
ctl_in_ack(model_uvc_t *c, unsigned n)
{
	if (c->ct == CT_DATA_IN) {
		c->coff = (uint16_t)(c->coff + n);
		c->tog_in0 ^= 1;
		if (n < MPS0 || c->coff >= c->wlen)
			c->cdone = 1;
	} else if (c->ct == CT_STATUS_IN) {
		if (c->addr_pending) {
			c->addr = c->new_addr;
			c->addr_pending = 0;
			if (c->state != MODEL_UVC_DEV_CONFIGURED)
				c->state = c->addr ? MODEL_UVC_DEV_ADDRESS
						   : MODEL_UVC_DEV_DEFAULT;
		}
		c->ct = CT_IDLE;
	}
}

static int
ctl_out(model_uvc_t *c, int tog, const uint8_t *p, unsigned n)
{
	unsigned k;

	switch (c->ct) {
	case CT_STALL:
		return MODEL_UVC_H_STALL;
	case CT_DATA_IN:	/* status stage (early termination allowed) */
		if (tog != 1) {
			violation(c, MODEL_UVC_V_TOGGLE_OUT);
			return MODEL_UVC_H_ACK;
		}
		if (n)
			violation(c, MODEL_UVC_V_STATUS_LEN);
		c->ct = CT_IDLE;
		return MODEL_UVC_H_ACK;
	case CT_DATA_OUT:
		if (n > MPS0) {
			violation(c, MODEL_UVC_V_OVERSIZE);
			return MODEL_UVC_H_NONE;
		}
		if (tog != c->tog_out0) {
			violation(c, MODEL_UVC_V_TOGGLE_OUT);
			return MODEL_UVC_H_ACK;
		}
		c->tog_out0 ^= 1;
		k = umin(n, (unsigned)(c->clen - c->coff));
		memcpy(c->cbuf + c->coff, p, k);
		c->coff = (uint16_t)(c->coff + k);
		if (c->coff >= c->clen || n < MPS0) {
			/* only class SET_CUR has an OUT data stage */
			if (((c->setup[0] >> 5) & 3) == 1 && c->coff >= c->clen)
				c->ct = class_set(c) < 0 ? CT_STALL
							 : CT_STATUS_IN;
			else
				c->ct = CT_STALL;
		}
		return MODEL_UVC_H_ACK;
	}
	violation(c, MODEL_UVC_V_CTRL_SEQ);
	c->ct = CT_STALL;
	return MODEL_UVC_H_STALL;
}

/* ---- tokens ------------------------------------------------------------------- */

static int
ep_check(model_uvc_t *c, int ep)
{
	if (c->state != MODEL_UVC_DEV_CONFIGURED) {
		violation(c, MODEL_UVC_V_UNCONF_EP);
		return 0;
	}
	violation(c, ep == 1 ? MODEL_UVC_V_NOT_ISOC : MODEL_UVC_V_NO_EP);
	return 0;
}

int
model_uvc_setup(model_uvc_t *c, int ep, int tog, const uint8_t *p,
		  unsigned n)
{
	if (ep != 0) {
		violation(c, MODEL_UVC_V_SETUP_BAD);
		return MODEL_UVC_H_NONE;
	}
	return ctl_setup(c, tog, p, n);
}

int
model_uvc_out(model_uvc_t *c, int ep, int tog, const uint8_t *p,
		unsigned n)
{
	if (ep == 0)
		return ctl_out(c, tog, p, n);
	ep_check(c, ep);
	return MODEL_UVC_H_NONE;
}

int
model_uvc_in(model_uvc_t *c, int ep, uint8_t *buf, unsigned *n, int *tog)
{
	if (ep == 0)
		return ctl_in(c, buf, n, tog);
	ep_check(c, ep);
	return MODEL_UVC_H_NONE;
}

void
model_uvc_in_ack(model_uvc_t *c, int ep, unsigned n)
{
	if (ep == 0)
		ctl_in_ack(c, n);
}

int
model_uvc_isoc_ep(model_uvc_t *c, int epaddr)
{
	return c && c->state == MODEL_UVC_DEV_CONFIGURED && c->alt > 0 &&
	       epaddr == MODEL_UVC_EP_ISOC;
}

/* take a one-shot fault for frame n out of a table: 1 if armed */
static int
take_fault(unsigned *t, int *nt, unsigned n)
{
	int i;

	for (i = 0; i < *nt; i++)
		if (t[i] == n) {
			t[i] = t[--*nt];
			return 1;
		}
	return 0;
}

static void
frame_start(model_uvc_t *c)
{
	size_t per = c->psize - MODEL_UVC_HDR_LEN, k;

	c->fn = c->next_n;
	c->flen = frame_len(c->sp.format, c->sp.frame, c->fn);
	c->foff = 0;
	c->pidx = 0;
	k = (c->flen + per - 1) / per;
	c->mid = (unsigned)((k ? k - 1 : 0) / 2);
	c->fid = (int)(c->fn & 1);
	c->pts = model_uvc_pts(c->sp.interval, c->fn);
	c->err_now = take_fault(c->ferr, &c->nferr, c->fn);
	c->drop_now = take_fault(c->fdrop, &c->nfdrop, c->fn);
	c->in_frame = 1;
	c->cnt[MODEL_UVC_C_FRAMES_STARTED]++;
}

static void
header(model_uvc_t *c, uint8_t *b, uint8_t bits)
{
	b[0] = MODEL_UVC_HDR_LEN;
	b[1] = (uint8_t)(MODEL_UVC_BH_EOH | MODEL_UVC_BH_SCR | MODEL_UVC_BH_PTS |
			 (c->fid ? MODEL_UVC_BH_FID : 0) | bits);
	put32(b + 2, c->pts);
	put32(b + 6, (uint32_t)(c->t125 * 6000u));
	put16(b + 10, c->sof & 0x7FF);
}

int
model_uvc_isoc_in(model_uvc_t *c, int ep, unsigned ntok, uint8_t *buf,
		    unsigned *n)
{
	unsigned p, need, chunk, i;
	uint64_t now;
	uint8_t bits = 0;
	int last;

	*n = 0;
	if (c->state != MODEL_UVC_DEV_CONFIGURED) {
		violation(c, MODEL_UVC_V_UNCONF_EP);
		return MODEL_UVC_H_NONE;
	}
	if (ep != 1 || !c->streaming) {
		violation(c, MODEL_UVC_V_NO_EP);
		return MODEL_UVC_H_NONE;
	}
	c->cnt[MODEL_UVC_C_ISOC_INS]++;
	p = c->psize;
	need = (p + c->alt_mps - 1) / c->alt_mps;
	if (ntok < 1)
		ntok = 1;
	if (ntok < need) {
		violation(c, MODEL_UVC_V_ISO_TOKENS);
		p = ntok * c->alt_mps;
	}
	now = c->t125 * 1250u;
	if (!c->started) {
		c->started = 1;
		c->t0 = now;
	}
	if (!c->in_frame &&
	    now >= c->t0 + (uint64_t)c->next_n * c->sp.interval)
		frame_start(c);
	if (!c->in_frame) {
		if (c->idle_k++ & 1) {
			header(c, buf, 0);
			*n = MODEL_UVC_HDR_LEN;
			c->cnt[MODEL_UVC_C_IDLE_HEADERS]++;
			c->cnt[MODEL_UVC_C_PAYLOADS]++;
		} else
			c->cnt[MODEL_UVC_C_ZLPS]++;
		return MODEL_UVC_H_DATA;
	}
	chunk = umin(p - MODEL_UVC_HDR_LEN, (unsigned)(c->flen - c->foff));
	last = c->foff + chunk == c->flen;
	if (c->pidx == c->mid && c->drop_now) {
		c->foff += chunk;
		c->pidx++;
		c->cnt[MODEL_UVC_C_DROPPED]++;
		if (last) {
			c->in_frame = 0;
			c->next_n++;
			c->cnt[MODEL_UVC_C_FRAMES_DONE]++;
		}
		return MODEL_UVC_H_NONE;
	}
	if (last)
		bits |= MODEL_UVC_BH_EOF;
	if (c->pidx == c->mid && c->err_now) {
		bits |= MODEL_UVC_BH_ERR;
		c->cnt[MODEL_UVC_C_ERR_PAYLOADS]++;
	}
	header(c, buf, bits);
	for (i = 0; i < chunk; i++)
		buf[MODEL_UVC_HDR_LEN + i] = frame_byte(c->sp.format, c->fn,
						     c->foff + i, c->flen);
	c->foff += chunk;
	c->pidx++;
	*n = MODEL_UVC_HDR_LEN + chunk;
	c->cnt[MODEL_UVC_C_PAYLOADS]++;
	c->cnt[MODEL_UVC_C_DATA_BYTES] += chunk;
	if (last) {
		c->in_frame = 0;
		c->next_n++;
		c->cnt[MODEL_UVC_C_FRAMES_DONE]++;
	}
	return MODEL_UVC_H_DATA;
}

/* ---- test hooks ------------------------------------------------------------------ */

static model_uvc_t *
cam(model_uvc_t *c)
{
	return c ? c : cams;
}

int
model_uvc_high_speed(model_uvc_t *c)
{
	return (c = cam(c)) ? c->hs : -1;
}

int
model_uvc_state(model_uvc_t *c)
{
	return (c = cam(c)) ? c->state : -1;
}

int
model_uvc_address(model_uvc_t *c)
{
	return (c = cam(c)) ? c->addr : -1;
}

int
model_uvc_config(model_uvc_t *c)
{
	return (c = cam(c)) ? c->config : -1;
}

int
model_uvc_alt(model_uvc_t *c)
{
	return (c = cam(c)) ? c->alt : -1;
}

int
model_uvc_streaming(model_uvc_t *c)
{
	return (c = cam(c)) ? c->streaming : -1;
}

int
model_uvc_probe(model_uvc_t *c, model_uvc_params_t *p)
{
	if (!(c = cam(c)))
		return -1;
	*p = c->probe;
	return 0;
}

int
model_uvc_commit(model_uvc_t *c, model_uvc_params_t *p)
{
	if (!(c = cam(c)))
		return -1;
	*p = c->commit;
	return 0;
}

unsigned
model_uvc_stream_payload(model_uvc_t *c)
{
	return (c = cam(c)) && c->streaming ? c->psize : 0;
}

int
model_uvc_brightness(model_uvc_t *c)
{
	return (c = cam(c)) ? c->bright : MODEL_UVC_NO_VALUE;
}

int
model_uvc_contrast(model_uvc_t *c)
{
	return (c = cam(c)) ? c->contrast : MODEL_UVC_NO_VALUE;
}

int
model_uvc_error_code(model_uvc_t *c)
{
	return (c = cam(c)) ? c->errcode : -1;
}

unsigned long
model_uvc_count(model_uvc_t *c, int what)
{
	if (!(c = cam(c)) || what < 0 || what >= MODEL_UVC_C_N)
		return 0;
	return c->cnt[what];
}

int
model_uvc_fault_err(model_uvc_t *c, unsigned n)
{
	if (!(c = cam(c)) || c->nferr == NFAULT)
		return -1;
	c->ferr[c->nferr++] = n;
	return 0;
}

int
model_uvc_fault_drop(model_uvc_t *c, unsigned n)
{
	if (!(c = cam(c)) || c->nfdrop == NFAULT)
		return -1;
	c->fdrop[c->nfdrop++] = n;
	return 0;
}

unsigned long
model_uvc_violations(model_uvc_t *c)
{
	unsigned long s = 0;
	int i;

	if (!(c = cam(c)))
		return 0;
	for (i = 0; i < MODEL_UVC_V_N; i++)
		s += c->viol[i];
	return s;
}

unsigned long
model_uvc_violation(model_uvc_t *c, int kind)
{
	if (!(c = cam(c)) || kind < 0 || kind >= MODEL_UVC_V_N)
		return 0;
	return c->viol[kind];
}

const char *
model_uvc_violation_name(int kind)
{
	return kind >= 0 && kind < MODEL_UVC_V_N ? vname[kind] : "?";
}

void
model_uvc_dump(model_uvc_t *c, FILE *f)
{
	static const char *const st[] = { "powered", "reset", "default",
					  "address", "configured" };
	int i;

	if (!(c = cam(c))) {
		fprintf(f, "uvc: no camera\n");
		return;
	}
	fprintf(f, "uvc: %s %s addr %u config %u alt %d ctl %d commit "
		"fmt %d frame %d %ux%u ival %u maxframe %u maxpayload %u "
		"bright %d contrast %d errcode %u\n", c->hs ? "HS" : "FS",
		st[c->state], c->addr, c->config, c->alt, c->ct,
		c->commit.format, c->commit.frame, c->commit.width,
		c->commit.height, c->commit.interval, c->commit.max_frame,
		c->commit.max_payload, c->bright, c->contrast, c->errcode);
	fprintf(f, "uvc: stream %d payload %u frames %lu/%lu payloads %lu "
		"bytes %lu zlp %lu idle-hdr %lu dropped %lu err %lu isoc-in "
		"%lu commits %lu starts %lu violations %lu", c->streaming,
		c->psize, c->cnt[MODEL_UVC_C_FRAMES_STARTED],
		c->cnt[MODEL_UVC_C_FRAMES_DONE], c->cnt[MODEL_UVC_C_PAYLOADS],
		c->cnt[MODEL_UVC_C_DATA_BYTES], c->cnt[MODEL_UVC_C_ZLPS],
		c->cnt[MODEL_UVC_C_IDLE_HEADERS], c->cnt[MODEL_UVC_C_DROPPED],
		c->cnt[MODEL_UVC_C_ERR_PAYLOADS], c->cnt[MODEL_UVC_C_ISOC_INS],
		c->cnt[MODEL_UVC_C_COMMITS], c->cnt[MODEL_UVC_C_STREAM_STARTS],
		model_uvc_violations(c));
	for (i = 0; i < MODEL_UVC_V_N; i++)
		if (c->viol[i])
			fprintf(f, " %s=%lu", vname[i], c->viol[i]);
	fputc('\n', f);
}
