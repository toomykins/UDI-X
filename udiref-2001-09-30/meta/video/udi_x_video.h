/*
 * meta/video/udi_x_video.h -- Video Capture Metalanguage (udi_x_video)
 *
 * DRAFT 0.91 (UDI_X_VIDEO_VERSION_CURRENT 0x091).  Layouts may change
 * between draft minors (META_CATALOGUE.md 1.1).
 *
 * An extension to UDI 1.01 for this project (not a Project UDI
 * specification; UDI 1.01 has no video class).  See VIDEO_DESIGN.md and
 * DRIVER_SPLIT.md, "Extending UDI": new metalanguages live in the
 * udi_x_* namespace.  The conventions every udi_x_* meta follows (bind
 * header, status codes, time, gone, power, return table) are
 * META_CATALOGUE.md Part 1.
 *
 * SCOPE: this draft is the CAPTURE face of video devices: a camera (UVC
 * webcam) delivering frames to the OS.  bind_ack carries a `role'
 * (UDI_X_VIDEO_ROLE_CAPTURE, the only one in 0.91) and `n_streams' (1),
 * and the mode, stream and frame cbs carry a `stream' id (0), so that
 * output devices, mem-to-mem codecs (a second queue on one stream) and
 * multi-stream cameras (IR + RGB, metadata) can be added without moving
 * fields.  Whether those become roles of this meta or separate metas
 * (udi_x_vcodec, udi_x_camera_sensor) is open (REVIEW_FIXES.md V2).
 *
 * Roles (same orientation as udi_x_input):
 *   provider  the device driver (e.g. drivers/udi_uvc): the parent
 *   client    the OS's video mapper: the child;
 *             it initiates the bind
 *
 * What crosses the channel is device- and OS-neutral: capture modes
 * (pixel format as a FourCC, frame size, frame intervals), stream
 * start/stop, whole frames in UDI buffers with timestamps, a small set
 * of picture controls, and events (device gone, control changed).  No
 * decoding: compressed formats (MJPEG) are delivered as the device sent
 * them.
 *
 * Ownership (META_CATALOGUE.md 1.10):
 *
 *   op           cb allocated by       returned by   buffer
 *   bind_req     env (bind cb)         bind_ack      -
 *   unbind_req   client (bind cb)      unbind_ack    -
 *   mode_req     client                mode_ack      -
 *   stream_req   client                stream_ack    -
 *   ctrl_req     client                ctrl_ack      -
 *   frame_ind    provider (at bind,    frame_res     frame_buf: the
 *                n_frame_cbs)                        provider's, handed
 *                                                    to the client with
 *                                                    the ind; the client
 *                                                    takes it and sets it
 *                                                    NULL before frame_res
 *                                                    (frame_res never
 *                                                    carries data; the
 *                                                    provider frees what
 *                                                    is left)
 *   event_ind    provider (at bind,    event_res     -
 *                n_ind; one reserved
 *                for GONE)
 *
 * Status (META_CATALOGUE.md 1.3): every ack carries a UDI core code as
 * its udi_status_t parameter: UDI_OK; UDI_STAT_NOT_UNDERSTOOD (no such
 * mode, out-of-range value); UDI_STAT_NOT_SUPPORTED (unknown op, no such
 * control, a role/stream the provider lacks); UDI_STAT_RESOURCE_UNAVAIL
 * (no bus bandwidth); UDI_STAT_BUSY (more than max_req requests
 * outstanding); UDI_STAT_INVALID_STATE (not bound, unbinding);
 * UDI_STAT_HW_PROBLEM; UDI_STAT_NOT_RESPONDING (the device is gone: this
 * request and every later one).  bind_ack: UDI_OK, UDI_STAT_CANNOT_BIND,
 * UDI_STAT_ATTR_MISMATCH (meta_version differs).
 *
 * Gone (META_CATALOGUE.md 1.4): the provider keeps one event cb in
 * reserve from bind time.  When the device goes it completes every
 * outstanding request with UDI_STAT_NOT_RESPONDING, sends
 * UDI_X_VIDEO_EV_GONE on the reserved cb (never on a frame cb, which the
 * client may be holding), sends no more frames, and answers every later
 * request NOT_RESPONDING until unbind.
 *
 * Power (META_CATALOGUE.md 1.8): system suspend is udi_devmgmt_req.  On
 * SUSPEND a running stream stops (its bus bandwidth is released); frames
 * the client holds stay its.  On RESUME the provider restores the
 * controls the client set and restarts the stream with the same mode
 * and interval (frames after it have DROPPED set); if it cannot, it
 * sends UDI_X_VIDEO_EV_STATE_LOST and the client re-sends START and its
 * CTRL_SETs.  Runtime idle (USB selective suspend while stopped) is the
 * provider's business.  The privacy LED is the device's, never the
 * client's.  A camera's still-image button is a udi_x_input key, not a
 * video event.
 *
 * Bounds: UDI_X_VIDEO_MAX_INTERVALS intervals per mode; one frame per
 * frame cb, at most the mode's max_frame_size bytes.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#ifndef _UDI_X_VIDEO_H
#define _UDI_X_VIDEO_H

/* ---- BEGIN udi_x_common 0.91 ---- */
#ifndef _UDI_X_COMMON_BLOCK
#define _UDI_X_COMMON_BLOCK	0x091
/*
 * udi_x_* common block 0.91 (META_CATALOGUE.md Part 1).
 * Versions: a draft is 0x09m; a draft header accepts exactly its own
 * UDI_X_<NAME>_VERSION_CURRENT (no promise between draft minors); any
 * visible/marshal layout or op change bumps the minor.
 * Status: UDI_OK; TERMINATED = completed by unbind/channel close;
 * ABORTED = explicit cancel; NOT_RESPONDING = device gone (and every
 * later request); TIMEOUT = one transaction timed out; BUSY = only when
 * the client exceeds max_req; NOT_SUPPORTED = unknown op/sub-op or
 * capability absent; NOT_UNDERSTOOD = malformed request.
 * Every ack/res-carrying status takes it as its udi_status_t parameter.
 */

/*
 * Bind header: the first fields of the visible part of every udi_x_*
 * bind cb, spelled out in each meta's cb (not nested: env/common sizes
 * nested layouts wrongly).  Layout: UDI_X_BIND_HDR_LAYOUT.
 *   meta_version	req: client's version; ack: provider's (0x09m)
 *   max_req		ack: requests the provider accepts outstanding at
 *			once on this channel (it never answers BUSY below
 *			that); 0 = no stated limit
 *   n_ind		ack: indication cbs the provider will have
 *			outstanding at most (provider-owned events)
 *   instance_flags	ack: UDI_X_INST_*
 */
#define UDI_X_BIND_HDR_LAYOUT \
	UDI_DL_UBIT16_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT32_T

#define UDI_X_INST_WAKE_CAPABLE	0x0001	/* SET_WAKE can arm a wake source */
#define UDI_X_INST_REMOVABLE	0x0002	/* may report GONE (hot-unplug) */
#define UDI_X_INST_SHARED_HW	0x0004	/* firmware/SMM also drives it */
#define UDI_X_INST_SUSPEND_LATE	0x0008	/* suspend after / resume before
					   the other devices */

/*
 * Buffer preserve forms (META_CATALOGUE.md 1.7).  The preserve triple
 * after UDI_DL_BUF is (offset, mask, match): the buffer travels when
 * (visible[offset] & mask) == match; mask 0 means "always".  A buffer
 * that must never travel in an op (a consumed OUT buffer in its ack, an
 * empty IN buffer in its req) uses UDI_X_DL_BUF_NEVER, a test that can
 * never match.  Direction-dependent buffers use the meta's own flag.
 */
#define UDI_X_DL_BUF_ALWAYS	UDI_DL_BUF, 0, 0, 0
#define UDI_X_DL_BUF_NEVER	UDI_DL_BUF, 0, 0x01, 0x02

/*
 * Time.  Monotonic time since an env-defined epoch shared by every
 * process of one machine (META_CATALOGUE.md 1.6).  Layout:
 * UDI_X_MONO_LAYOUT.  Wall-clock (calendar) time is always UTC.
 *
 * udi_x_mono_now (Q2; an env addition outside UDI 1.01) fills *t with
 * the current instant: never backwards, not counting system suspend,
 * at least 1 us resolution.  Any region, interrupt preprocessing
 * included; never blocks or allocates.  {0, 0} still means "unknown"
 * (an env without the clock, a provider with nothing to stamp), and
 * clients must accept it.
 */
typedef struct {
	udi_ubit32_t	sec;
	udi_ubit32_t	nsec;		/* 0..999999999 */
} udi_x_mono_t;
#define UDI_X_MONO_LAYOUT	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T
void udi_x_mono_now(udi_x_mono_t *t);

/*
 * Mapped-region handle (META_CATALOGUE.md 1.7): a ubit32 the env will
 * translate across processes like a channel.  Until the env supports it
 * (open question Q3) it travels as UDI_DL_UBIT32_T and must be 0.
 */
typedef udi_ubit32_t udi_x_region_t;
#define UDI_X_REGION_NONE	0

/*
 * Return and replay table (PIECEMEAL_OS_PLAN.md 2.5).  One row per op
 * that hands a cb to the peer; plain data next to udi_meta_info in each
 * meta's .c, named udi_x_<meta>_ret_tbl[] and ended by a row with
 * ops_num 0.  Not on the wire.
 *   ops_num, op_idx	the op (ops vector number and index in it)
 *   ret_ops_num,	the op that returns this cb to the sender; 0, 0 if
 *   ret_idx		the cb is not returned (an ack or res itself)
 *   synth		UDI_X_SYNTH_*: what the env passes when it must
 *			synthesize the return op for a dead peer
 *   replay		UDI_X_REPLAY_*: whether the client env's shadow log
 *			replays this op into a restarted provider
 *   key_off		REPLAY_BY_KEY: byte offset, in the visible part, of
 *			the ubit8 sub-op code that keys "last value"
 *   n_keys, keys	REPLAY_BY_KEY: the state-setting sub-op codes
 *   groups		REPLAY_BY_KEY: NULL (each key is its own state), or
 *			n_keys group ids: keys with the same id set the same
 *			state, so only the last of them is replayed (rtc
 *			SET_ALARM / ALARM_OFF)
 *   inst_off, inst_len	0 bytes, or up to 8 bytes of the visible part that
 *			name the object the op sets (a station slot, a
 *			connector, a clock index): "last value" is then kept
 *			per (key, instance)
 * Rows written with the first nine fields only get no groups and no
 * instance (zero-initialised).
 */
#define UDI_X_SYNTH_NONE	0	/* return op has no status argument */
#define UDI_X_SYNTH_STATUS	1	/* status arg = UDI_STAT_TERMINATED */

#define UDI_X_REPLAY_NEVER	0	/* not state-setting, or unsafe */
#define UDI_X_REPLAY_LAST	1	/* replay the last value of this op */
#define UDI_X_REPLAY_BY_KEY	2	/* last value per listed sub-op code */

typedef struct {
	udi_index_t		ops_num;
	udi_index_t		op_idx;
	udi_index_t		ret_ops_num;
	udi_index_t		ret_idx;
	udi_ubit8_t		synth;
	udi_ubit8_t		replay;
	udi_ubit16_t		key_off;
	udi_ubit8_t		n_keys;
	const udi_ubit8_t	*keys;
	const udi_ubit8_t	*groups;
	udi_ubit16_t		inst_off;
	udi_ubit8_t		inst_len;
} udi_x_ret_entry_t;

#endif /* _UDI_X_COMMON_BLOCK */
/* ---- END udi_x_common ---- */

#ifndef UDI_X_VIDEO_VERSION
#error "UDI_X_VIDEO_VERSION must be defined."
#endif
#define UDI_X_VIDEO_VERSION_CURRENT	0x091	/* DRAFT 0.91 */
#if UDI_X_VIDEO_VERSION != UDI_X_VIDEO_VERSION_CURRENT
#error "Unsupported UDI_X_VIDEO_VERSION: this draft header is UDI_X_VIDEO_VERSION_CURRENT only (META_CATALOGUE.md 1.1)."
#endif

#define UDI_X_VIDEO_PROVIDER_OPS_NUM	1
#define UDI_X_VIDEO_CLIENT_OPS_NUM	2

#define UDI_X_VIDEO_BIND_CB_NUM		1
#define UDI_X_VIDEO_MODE_CB_NUM		2
#define UDI_X_VIDEO_STREAM_CB_NUM	3
#define UDI_X_VIDEO_CTRL_CB_NUM		4
#define UDI_X_VIDEO_FRAME_CB_NUM	5
#define UDI_X_VIDEO_EVENT_CB_NUM	6

/*
 * Pixel formats: FourCC codes, first character in the low byte (the
 * V4L2 and DRM convention).  For a UVC uncompressed format identified by
 * a GUID, the FourCC is the GUID's first four bytes (the UVC GUIDs are
 * built that way).
 */
#define UDI_X_VIDEO_FOURCC(a, b, c, d) \
	((udi_ubit32_t)(a) | ((udi_ubit32_t)(b) << 8) | \
	 ((udi_ubit32_t)(c) << 16) | ((udi_ubit32_t)(d) << 24))
#define UDI_X_VIDEO_FMT_YUYV	UDI_X_VIDEO_FOURCC('Y', 'U', 'Y', 'V')
#define UDI_X_VIDEO_FMT_MJPG	UDI_X_VIDEO_FOURCC('M', 'J', 'P', 'G')

/* ---- bind --------------------------------------------------------------
 * The client sends bind_req (meta_version = UDI_X_VIDEO_VERSION, the rest
 * 0); the provider answers bind_ack with what the device can do.  Modes
 * are numbered 0 .. n_modes - 1 and read one by one with mode_req.
 * max_req: requests (mode, stream, ctrl) the provider queues; n_ind:
 * event cbs, the reserved GONE cb included (frame cbs are n_frame_cbs).
 */

/* role (bind_ack) */
#define UDI_X_VIDEO_ROLE_CAPTURE	0	/* device -> client frames */
#define UDI_X_VIDEO_ROLE_OUTPUT		1	/* reserved */
#define UDI_X_VIDEO_ROLE_M2M		2	/* reserved: codec, scaler */

/* bus_type (bind_ack): what vendor_id/product_id mean */
#define UDI_X_VIDEO_BUS_UNKNOWN		0
#define UDI_X_VIDEO_BUS_USB		1	/* idVendor, idProduct */
#define UDI_X_VIDEO_BUS_PCI		2
#define UDI_X_VIDEO_BUS_PLATFORM	3

/* control ids (bit (id - 1) of udi_x_video_bind_cb_t.ctrls); the
 * numbering is UVC Processing Unit order, not a bus value */
#define UDI_X_VIDEO_CTRL_BRIGHTNESS	1
#define UDI_X_VIDEO_CTRL_CONTRAST	2
#define UDI_X_VIDEO_CTRL_HUE		3
#define UDI_X_VIDEO_CTRL_SATURATION	4
#define UDI_X_VIDEO_CTRL_SHARPNESS	5
#define UDI_X_VIDEO_CTRL_GAMMA		6
#define UDI_X_VIDEO_CTRL_GAIN		7
#define UDI_X_VIDEO_CTRL_POWER_LINE	8	/* 0 off, 1 50 Hz, 2 60 Hz */
#define UDI_X_VIDEO_CTRL_BACKLIGHT	9
#define UDI_X_VIDEO_CTRL_WB_TEMP	10	/* white balance, kelvin */
#define UDI_X_VIDEO_CTRL_MAX		10
#define UDI_X_VIDEO_CTRL_BIT(id)	((udi_ubit32_t)1 << ((id) - 1))

typedef struct {
	udi_cb_t	gcb;
	udi_ubit16_t	meta_version;
	udi_ubit8_t	max_req;
	udi_ubit8_t	n_ind;
	udi_ubit32_t	instance_flags;	/* ack: UDI_X_INST_* */
	udi_ubit16_t	n_modes;	/* ack */
	udi_ubit8_t	n_frame_cbs;	/* ack: frame cbs the provider owns
					   (frames the client may hold) */
	udi_ubit8_t	role;		/* ack: UDI_X_VIDEO_ROLE_* */
	udi_ubit8_t	n_streams;	/* ack: 1 in 0.91 */
	udi_ubit8_t	bus_type;	/* ack: UDI_X_VIDEO_BUS_* */
	udi_ubit16_t	vendor_id;	/* ack: 0 if the bus has none */
	udi_ubit16_t	product_id;	/* ack */
	udi_ubit16_t	reserved;
	udi_ubit32_t	ctrls;		/* ack: UDI_X_VIDEO_CTRL_BIT(id) set
					   for every control the device has */
} udi_x_video_bind_cb_t;

/* ---- modes (client -> provider) ---------------------------------------- */

#define UDI_X_VIDEO_MAX_INTERVALS	8

/* udi_x_video_mode_cb_t.flags */
#define UDI_X_VIDEO_MODE_COMPRESSED	0x01	/* frame sizes vary */
#define UDI_X_VIDEO_MODE_CONTINUOUS	0x02	/* interval[0..1] = min, max */

/* colorimetry (mode ack): the V4L2 enumerations' values
 * (v4l2_colorspace, v4l2_xfer_func, v4l2_ycbcr_encoding,
 * v4l2_quantization); 0 = default / unknown (the client assumes what
 * the format implies) */
#define UDI_X_VIDEO_CS_DEFAULT		0
#define UDI_X_VIDEO_CS_SMPTE170M	1
#define UDI_X_VIDEO_CS_REC709		3
#define UDI_X_VIDEO_CS_SRGB		8
#define UDI_X_VIDEO_QUANT_FULL		1
#define UDI_X_VIDEO_QUANT_LIMITED	2

/*
 * mode_req asks for mode `index' of stream `stream' (0); the ack fills
 * the rest (status UDI_STAT_NOT_UNDERSTOOD past the last mode).
 * Intervals are in 100 ns units (333333 is 30 frames/s), fastest first;
 * a device with more than UDI_X_VIDEO_MAX_INTERVALS discrete ones reports
 * the first ones only, a device with a continuous range reports min, max
 * (n_intervals 2, UDI_X_VIDEO_MODE_CONTINUOUS).  bytesperline is the
 * stride of an uncompressed frame (0 for compressed formats).
 */
typedef struct {
	udi_cb_t	gcb;
	udi_ubit16_t	index;		/* req */
	udi_ubit8_t	n_intervals;	/* ack */
	udi_ubit8_t	flags;		/* ack: UDI_X_VIDEO_MODE_* */
	udi_ubit32_t	fourcc;		/* ack: UDI_X_VIDEO_FMT_* */
	udi_ubit16_t	width, height;	/* ack: pixels */
	udi_ubit32_t	max_frame_size;	/* ack: bytes */
	udi_ubit32_t	bytesperline;	/* ack: stride, 0 if compressed */
	udi_ubit8_t	colorspace;	/* ack: UDI_X_VIDEO_CS_* */
	udi_ubit8_t	xfer_func;	/* ack */
	udi_ubit8_t	ycbcr_enc;	/* ack */
	udi_ubit8_t	quantization;	/* ack: UDI_X_VIDEO_QUANT_* */
	udi_ubit8_t	stream;		/* req: 0 */
	udi_ubit8_t	reserved[3];
	udi_ubit32_t	interval[UDI_X_VIDEO_MAX_INTERVALS];	/* ack */
} udi_x_video_mode_cb_t;

/* ---- stream (client -> provider) --------------------------------------
 * START negotiates the mode and the frame interval nearest to the one
 * asked for (0: the device's default), reserves the bus bandwidth and
 * starts capturing; the ack reports what was negotiated.  Frames then
 * arrive with frame_ind until STOP, whose ack comes once the device is
 * quiet (no frame_ind after it; frames the client still holds stay
 * its).  START while streaming restarts with the new mode.  bandwidth is
 * informational and bus-defined (USB: bytes per service interval of the
 * isochronous alt setting chosen).
 */
#define UDI_X_VIDEO_START	0
#define UDI_X_VIDEO_STOP	1

typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	op;		/* UDI_X_VIDEO_START / _STOP */
	udi_ubit8_t	stream;		/* req: 0 */
	udi_ubit16_t	mode;		/* START */
	udi_ubit32_t	interval;	/* req: wanted; ack: negotiated */
	udi_ubit32_t	max_frame_size;	/* ack */
	udi_ubit32_t	bandwidth;	/* ack: bus-defined (0 for STOP) */
} udi_x_video_stream_cb_t;

/* ---- controls (client -> provider) ------------------------------------- */

#define UDI_X_VIDEO_CTRL_GET	0	/* ack: value */
#define UDI_X_VIDEO_CTRL_SET	1	/* req: value */
#define UDI_X_VIDEO_CTRL_QUERY	2	/* ack: value, min, max, step, def */

/* status: UDI_OK, UDI_STAT_NOT_SUPPORTED (no such control, unknown op),
   UDI_STAT_NOT_UNDERSTOOD (out of range), UDI_STAT_HW_PROBLEM */
typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	op;		/* UDI_X_VIDEO_CTRL_GET/SET/QUERY */
	udi_ubit8_t	id;		/* UDI_X_VIDEO_CTRL_* */
	udi_ubit16_t	reserved;
	udi_sbit32_t	value;
	udi_sbit32_t	min, max, step, def;	/* QUERY ack */
} udi_x_video_ctrl_cb_t;

/* ---- frames (provider -> client) ---------------------------------------
 * One frame_ind per complete frame.  The client takes frame_buf (it
 * owns and frees it; it sets frame_buf NULL before frame_res, or the
 * provider frees what is left there) and gives the cb back with
 * frame_res.  The provider owns n_frame_cbs of them: while all are with
 * the client it drops frames and flags the next one DROPPED.
 *
 * seq counts frames since START, dropped and damaged ones included, so
 * gaps show what was lost.  pts is the device's presentation time in
 * pts_hz units (0/0 when it gives none).  time is the monotonic instant
 * (udi_x_mono_t, META_CATALOGUE.md 1.6) the flags TS_SOE / TS_EOF name
 * (start of exposure / the frame's last data); {0, 0} until the env
 * provides the machine clock.  scr_stc / scr_sof are the UVC source
 * clock reference of the frame's last payload header that had one
 * (device clock, USB frame number), for the client's PTS -> host time
 * conversion (that filter is policy); 0 / 0 without one.  A frame with
 * ERROR set is delivered as received (damaged, or short); the client
 * decides.
 *
 * region / region_off are reserved for frames in a mapped region (the
 * client-posted buffer pool, REVIEW_MEDIA V3): a udi_x_region_t that
 * must be 0 until the env supports region handles; frame_buf carries
 * the frame.
 */
#define UDI_X_VIDEO_FRAME_ERROR		0x01	/* damaged or incomplete */
#define UDI_X_VIDEO_FRAME_DROPPED	0x02	/* frames lost before this */
#define UDI_X_VIDEO_FRAME_TS_EOF	0x10	/* time: the frame's last data
						   arrived */
#define UDI_X_VIDEO_FRAME_TS_SOE	0x20	/* time: start of exposure */

typedef struct {
	udi_cb_t	gcb;
	udi_buf_t	*frame_buf;	/* the frame (buf_size = its length) */
	udi_ubit32_t	seq;
	udi_ubit32_t	flags;		/* UDI_X_VIDEO_FRAME_* */
	udi_ubit32_t	fourcc;		/* of this frame's mode */
	udi_ubit32_t	pts, pts_hz;
	udi_x_mono_t	time;
	udi_ubit32_t	scr_stc;
	udi_ubit16_t	scr_sof;
	udi_ubit8_t	stream;		/* 0 */
	udi_ubit8_t	reserved;
	udi_x_region_t	region;		/* reserved: 0 */
	udi_ubit32_t	region_off;	/* reserved: 0 */
} udi_x_video_frame_cb_t;

/* ---- events (provider -> client) ---------------------------------------
 * On provider-owned cbs (n_ind of them, one reserved for GONE), given
 * back with event_res.  State events are coalesced, never dropped: a
 * provider out of event cbs keeps the latest per (kind, id).
 *   GONE           the device went away; the last event
 *   CTRL_CHANGED   id = control changed by the device (auto controls,
 *                  UVC status interrupt): GET it
 *   SOURCE_CHANGE  stream `id': the source's format changed (an HDMI
 *                  capture input); enumerate modes and START again
 *   STATE_LOST     after RESUME: client-set state was lost; re-send
 *                  START and CTRL_SETs
 */
#define UDI_X_VIDEO_EV_GONE		1
#define UDI_X_VIDEO_EV_CTRL_CHANGED	2
#define UDI_X_VIDEO_EV_SOURCE_CHANGE	3
#define UDI_X_VIDEO_EV_STATE_LOST	4

#define UDI_X_VIDEO_EVF_COALESCED	0x01

typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	kind;		/* UDI_X_VIDEO_EV_* */
	udi_ubit8_t	flags;		/* UDI_X_VIDEO_EVF_* */
	udi_ubit16_t	id;
	udi_sbit32_t	value;
	udi_x_mono_t	time;		/* when it happened; {0, 0} unknown */
} udi_x_video_event_cb_t;

/* ---- operations ------------------------------------------------------ */

typedef void udi_x_video_bind_req_op_t(udi_x_video_bind_cb_t *cb);
typedef void udi_x_video_bind_ack_op_t(udi_x_video_bind_cb_t *cb,
				       udi_status_t status);
typedef void udi_x_video_unbind_req_op_t(udi_x_video_bind_cb_t *cb);
typedef void udi_x_video_unbind_ack_op_t(udi_x_video_bind_cb_t *cb);
typedef void udi_x_video_mode_req_op_t(udi_x_video_mode_cb_t *cb);
typedef void udi_x_video_mode_ack_op_t(udi_x_video_mode_cb_t *cb,
				       udi_status_t status);
typedef void udi_x_video_stream_req_op_t(udi_x_video_stream_cb_t *cb);
typedef void udi_x_video_stream_ack_op_t(udi_x_video_stream_cb_t *cb,
					 udi_status_t status);
typedef void udi_x_video_ctrl_req_op_t(udi_x_video_ctrl_cb_t *cb);
typedef void udi_x_video_ctrl_ack_op_t(udi_x_video_ctrl_cb_t *cb,
				       udi_status_t status);
typedef void udi_x_video_frame_ind_op_t(udi_x_video_frame_cb_t *cb);
typedef void udi_x_video_frame_res_op_t(udi_x_video_frame_cb_t *cb);
typedef void udi_x_video_event_ind_op_t(udi_x_video_event_cb_t *cb);
typedef void udi_x_video_event_res_op_t(udi_x_video_event_cb_t *cb);

udi_x_video_bind_req_op_t	udi_x_video_bind_req;
udi_x_video_bind_ack_op_t	udi_x_video_bind_ack;
udi_x_video_unbind_req_op_t	udi_x_video_unbind_req;
udi_x_video_unbind_ack_op_t	udi_x_video_unbind_ack;
udi_x_video_mode_req_op_t	udi_x_video_mode_req;
udi_x_video_mode_ack_op_t	udi_x_video_mode_ack;
udi_x_video_stream_req_op_t	udi_x_video_stream_req;
udi_x_video_stream_ack_op_t	udi_x_video_stream_ack;
udi_x_video_ctrl_req_op_t	udi_x_video_ctrl_req;
udi_x_video_ctrl_ack_op_t	udi_x_video_ctrl_ack;
udi_x_video_frame_ind_op_t	udi_x_video_frame_ind;
udi_x_video_frame_res_op_t	udi_x_video_frame_res;
udi_x_video_event_ind_op_t	udi_x_video_event_ind;
udi_x_video_event_res_op_t	udi_x_video_event_res;

/* provider (device driver) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_video_bind_req_op_t	*bind_req_op;
	udi_x_video_unbind_req_op_t	*unbind_req_op;
	udi_x_video_mode_req_op_t	*mode_req_op;
	udi_x_video_stream_req_op_t	*stream_req_op;
	udi_x_video_ctrl_req_op_t	*ctrl_req_op;
	udi_x_video_frame_res_op_t	*frame_res_op;
	udi_x_video_event_res_op_t	*event_res_op;
} udi_x_video_provider_ops_t;

/* client (OS mapper) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_video_bind_ack_op_t	*bind_ack_op;
	udi_x_video_unbind_ack_op_t	*unbind_ack_op;
	udi_x_video_mode_ack_op_t	*mode_ack_op;
	udi_x_video_stream_ack_op_t	*stream_ack_op;
	udi_x_video_ctrl_ack_op_t	*ctrl_ack_op;
	udi_x_video_frame_ind_op_t	*frame_ind_op;
	udi_x_video_event_ind_op_t	*event_ind_op;
} udi_x_video_client_ops_t;

/* the return/replay table (udi_x_video.c; META_CATALOGUE.md 1.9) */
extern const udi_x_ret_entry_t udi_x_video_ret_tbl[];

#endif /* _UDI_X_VIDEO_H */
