/*
 * tests/models/usb/uvc.h -- interface of the host-side USB Video
 * Class camera model (uvc.c): a packet-level UVC 1.00 device,
 * modelled on the EeePC 901's webcam (04f2:b071), used by the EHCI model
 * (high speed) and the UHCI model (full speed).  See uvc.c for the
 * descriptors, the negotiation and streaming rules and the ASSUMED
 * choices.
 *
 * Written from public specifications only (USB 2.0 ch. 5/8/9, USB Video
 * Class 1.1 "Class Definitions for Video Devices", "Uncompressed Payload",
 * "Motion-JPEG Payload").
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */
#ifndef MODEL_UVC_H
#define MODEL_UVC_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

typedef struct model_uvc model_uvc_t;

/* ---- descriptor facts --------------------------------------------------- */

#ifdef MODEL_TEGRA_USB
#define MODEL_UVC_VID 0x0bda
#define MODEL_UVC_PID 0x58f2
#else
#define MODEL_UVC_VID		0x04f2
#define MODEL_UVC_PID		0xb071
#endif
#define MODEL_UVC_IF_VC		0	/* VideoControl interface */
#define MODEL_UVC_IF_VS		1	/* VideoStreaming interface */
#define MODEL_UVC_EP_ISOC		0x81	/* isochronous IN, alt 1..N of IF 1 */
#define MODEL_UVC_HS_ALTS		5	/* alt 1..5 at high speed */
#define MODEL_UVC_FS_ALTS		4	/* alt 1..4 at full speed */
#define MODEL_UVC_ID_IT		1	/* Input Terminal (ITT_CAMERA) */
#define MODEL_UVC_ID_PU		2	/* Processing Unit */
#define MODEL_UVC_ID_OT		3	/* Output Terminal (TT_STREAMING) */
#define MODEL_UVC_FMT_YUY2		1	/* frames 1 640x480, 2 320x240,
					   3 160x120 */
#define MODEL_UVC_FMT_MJPEG	2	/* frames 1 640x480, 2 320x240 */
#define MODEL_UVC_PROBE_LEN	26	/* UVC 1.0 probe/commit structure */
#define MODEL_UVC_HDR_LEN		12	/* payload header: PTS and SCR */
#define MODEL_UVC_MAX_PAYLOAD	3072	/* largest payload (HS alt 5) */
#define MODEL_UVC_CLOCK_HZ		48000000u
#define MODEL_UVC_PTS_BASE		0x10000000u

/* payload header bmHeaderInfo bits (UVC 1.1 2.4.3.3) */
#define MODEL_UVC_BH_FID		0x01
#define MODEL_UVC_BH_EOF		0x02
#define MODEL_UVC_BH_PTS		0x04
#define MODEL_UVC_BH_SCR		0x08
#define MODEL_UVC_BH_ERR		0x40
#define MODEL_UVC_BH_EOH		0x80

/* device states: the same values as MODEL_UHCI_DEV_* and MODEL_EHCI_DEV_* */
#define MODEL_UVC_DEV_POWERED	0
#define MODEL_UVC_DEV_RESET	1
#define MODEL_UVC_DEV_DEFAULT	2
#define MODEL_UVC_DEV_ADDRESS	3
#define MODEL_UVC_DEV_CONFIGURED	4

/* handshakes the token calls return: the order of the HC models' own */
#define MODEL_UVC_H_NONE		0	/* no response (timeout) */
#define MODEL_UVC_H_ACK		1
#define MODEL_UVC_H_NAK		2
#define MODEL_UVC_H_STALL		3
#define MODEL_UVC_H_DATA		4	/* IN data (*n bytes, maybe 0) */

/* host-side protocol violations seen by the camera (model_uvc_violation);
   they are NOT included in the HC models' violation counters */
enum {
	MODEL_UVC_V_SETUP_BUSY,	/* SETUP while a control transfer was open */
	MODEL_UVC_V_SETUP_BAD,	/* SETUP not 8 bytes / DATA1 / non-ep0 */
	MODEL_UVC_V_TOGGLE_OUT,	/* host sent ep0 OUT data with the wrong toggle */
	MODEL_UVC_V_CTRL_SEQ,	/* control stage out of sequence */
	MODEL_UVC_V_STATUS_LEN,	/* non-zero-length control status stage */
	MODEL_UVC_V_REQ_STATE,	/* request not allowed in the device state */
	MODEL_UVC_V_OVERSIZE,	/* ep0 OUT packet larger than 64 */
	MODEL_UVC_V_UNCONF_EP,	/* non-zero endpoint before SET_CONFIGURATION */
	MODEL_UVC_V_NO_EP,		/* endpoint absent (in the current alt) */
	MODEL_UVC_V_NOT_ISOC,	/* non-isochronous token to endpoint 0x81 */
	MODEL_UVC_V_ADDRESSING,	/* class request: bad wIndex (interface /
				   entity ID / endpoint) */
	MODEL_UVC_V_CLASS_LEN,	/* class request: wLength != parameter length */
	MODEL_UVC_V_COMMIT_STREAMING, /* SET_CUR(COMMIT) while alt > 0 */
	MODEL_UVC_V_ISO_TOKENS,	/* fewer IN tokens per (micro)frame than the
				   alt setting's payload needs */
	MODEL_UVC_V_N
};

/* counters (model_uvc_count) */
enum {
	MODEL_UVC_C_FRAMES_STARTED,	/* video frames begun */
	MODEL_UVC_C_FRAMES_DONE,		/* video frames whose last payload
					   was sent (or dropped) */
	MODEL_UVC_C_PAYLOADS,		/* payloads with a header (data and
					   header-only) */
	MODEL_UVC_C_DATA_BYTES,		/* frame bytes sent (not dropped) */
	MODEL_UVC_C_ZLPS,			/* zero-length answers */
	MODEL_UVC_C_IDLE_HEADERS,		/* header-only (12-byte) answers */
	MODEL_UVC_C_DROPPED,		/* payloads lost (fault_drop) */
	MODEL_UVC_C_ERR_PAYLOADS,		/* payloads sent with ERR (fault_err) */
	MODEL_UVC_C_ISOC_INS,		/* isochronous IN transactions served */
	MODEL_UVC_C_COMMITS,		/* successful SET_CUR(COMMIT) */
	MODEL_UVC_C_STREAM_STARTS,		/* SET_INTERFACE(1, alt > 0) */
	MODEL_UVC_C_N
};

/* probe / commit state */
typedef struct {
	int		format, frame;	/* bFormatIndex, bFrameIndex */
	unsigned	width, height;
	uint32_t	interval;	/* dwFrameInterval, 100 ns units */
	uint32_t	max_frame;	/* dwMaxVideoFrameSize */
	uint32_t	max_payload;	/* dwMaxPayloadTransferSize */
} model_uvc_params_t;

/* brightness / contrast getters' value when there is no camera */
#define MODEL_UVC_NO_VALUE		(-32768)

/* ---- the oracle (no camera needed) -------------------------------------- */

/* frame n (0, 1, 2... from stream start) of format/frame index: returns its
   length (0 for a bad index) and fills min(len, cap) bytes of buf (buf may
   be NULL when cap is 0) */
size_t model_uvc_frame(int format_index, int frame_index, unsigned n,
			 uint8_t *buf, size_t cap);
/* dwPTS of frame n at frame interval `interval' (100 ns):
   MODEL_UVC_PTS_BASE + floor(n * interval * 48 MHz / 10 MHz), mod 2^32 */
uint32_t model_uvc_pts(uint32_t interval, unsigned n);
/* the n whose PTS is pts (searched 0..1000000), or -1 */
long model_uvc_pts_frame(uint32_t interval, uint32_t pts);
/* what SET_CUR(PROBE) with these indices / interval negotiates at this
   speed (out filled); 0 if the indices were valid, 1 if clamped */
int model_uvc_negotiate(int high_speed, int format, int frame,
			  uint32_t interval, model_uvc_params_t *out);
/* wMaxPacketSize of alt setting `alt' of interface 1 at this speed, and
   the bytes it moves per (micro)frame (incl. the high-bandwidth
   multiplier); 0 for alt 0 / no such alt */
unsigned model_uvc_alt_wmaxpacket(int high_speed, int alt);
unsigned model_uvc_alt_bytes(int high_speed, int alt);
/* payload size (header included) a stream on `alt' with this
   dwMaxPayloadTransferSize uses: min(alt bytes, max_payload); 0 alt 0 */
unsigned model_uvc_payload_size(int high_speed, int alt,
				  uint32_t max_payload);

/* ---- camera instances (the HC models use these) ------------------------- */

/* a powered camera, not yet reset; high_speed 1 = HS (EHCI), 0 = FS */
model_uvc_t *model_uvc_new(int high_speed);
void model_uvc_free(model_uvc_t *c);

/* bus events: reset signalling begins (-> RESET, everything back to its
   power-on value but the counters, violations and armed faults), reset
   ends (-> DEFAULT) */
void model_uvc_bus_reset(model_uvc_t *c);
void model_uvc_reset_done(model_uvc_t *c);
/* the camera's time: t125 = 125 us units (microframes) of USB time, sof
   = the 11-bit frame number on the bus.  Called by the HC at the start of
   every (micro)frame */
void model_uvc_clock(model_uvc_t *c, uint64_t t125, unsigned sof);

/* tokens.  ep = endpoint number (0..15), tog = data toggle of the packet,
   buf of an IN holds >= 64 bytes (control) / MODEL_UVC_MAX_PAYLOAD bytes
   (isochronous).  Return MODEL_UVC_H_*.  in_ack: the host ACKed the IN data
   the last model_uvc_in returned (control pipe only). */
int model_uvc_setup(model_uvc_t *c, int ep, int tog, const uint8_t *p,
		      unsigned n);
int model_uvc_out(model_uvc_t *c, int ep, int tog, const uint8_t *p,
		    unsigned n);
int model_uvc_in(model_uvc_t *c, int ep, uint8_t *buf, unsigned *n,
		   int *tog);
void model_uvc_in_ack(model_uvc_t *c, int ep, unsigned n);
/* 1 if bEndpointAddress epaddr (direction bit included) is an
   isochronous endpoint of the current configuration / alt setting */
int model_uvc_isoc_ep(model_uvc_t *c, int epaddr);
/* one isochronous IN (micro)frame on endpoint number ep: ntok = IN tokens
   the host issues in it (FS 1, HS the iTD's Mult).  MODEL_UVC_H_DATA with *n
   bytes (a payload, a header-only payload, or 0), or MODEL_UVC_H_NONE (no
   response: a dropped payload, or the endpoint is not there) */
int model_uvc_isoc_in(model_uvc_t *c, int ep, unsigned ntok,
			uint8_t *buf, unsigned *n);

/* ---- test hooks: c NULL = the most recently created live camera -------- */

model_uvc_t *model_uvc_current(void);
int model_uvc_high_speed(model_uvc_t *c);	/* 1/0, -1 none */
int model_uvc_state(model_uvc_t *c);	/* MODEL_UVC_DEV_*, -1 none */
int model_uvc_address(model_uvc_t *c);
int model_uvc_config(model_uvc_t *c);	/* bConfigurationValue */
int model_uvc_alt(model_uvc_t *c);		/* alt setting of IF 1 */
int model_uvc_streaming(model_uvc_t *c);	/* alt > 0: 1/0 */
/* current probe / committed state; 0, -1 none */
int model_uvc_probe(model_uvc_t *c, model_uvc_params_t *p);
int model_uvc_commit(model_uvc_t *c, model_uvc_params_t *p);
/* the payload size the running stream uses (header included); 0 if not
   streaming */
unsigned model_uvc_stream_payload(model_uvc_t *c);
/* processing unit values; MODEL_UVC_NO_VALUE if no camera */
int model_uvc_brightness(model_uvc_t *c);
int model_uvc_contrast(model_uvc_t *c);
/* VC_REQUEST_ERROR_CODE_CONTROL value (UVC 1.1 4.2.1.2); -1 none */
int model_uvc_error_code(model_uvc_t *c);
unsigned long model_uvc_count(model_uvc_t *c, int what);
/* faults, one-shot, applied when frame n of a stream starts (up to 16 of
   each kind armed): err = the middle payload of frame n carries ERR;
   drop = the middle payload of frame n is not sent (no response) and its
   data skipped.  Middle payload = index (K - 1) / 2 of the K payloads of
   the frame.  0, or -1 (no camera / table full) */
int model_uvc_fault_err(model_uvc_t *c, unsigned n);
int model_uvc_fault_drop(model_uvc_t *c, unsigned n);
unsigned long model_uvc_violations(model_uvc_t *c);	/* sum */
unsigned long model_uvc_violation(model_uvc_t *c, int kind);
const char *model_uvc_violation_name(int kind);
void model_uvc_dump(model_uvc_t *c, FILE *f);

#endif /* MODEL_UVC_H */
