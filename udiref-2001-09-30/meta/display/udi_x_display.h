/*
 * meta/display/udi_x_display.h -- Display Metalanguage (udi_x_display)
 *
 * DRAFT 0.91 (UDI_X_DISPLAY_VERSION_CURRENT 0x091).  Layouts may change
 * between draft minors (META_CATALOGUE.md 1.1).
 *
 * An extension to UDI 1.01 for this project (not a Project UDI
 * specification; UDI 1.01 has no display class).  New metalanguages live
 * in the udi_x_* namespace (DRIVER_SPLIT.md, "Extending UDI").  The
 * design, its rationale and the comparison with Linux KMS, wsdisplay and
 * simple framebuffers are in DISPLAY_DESIGN.md at the repository root;
 * the conventions every udi_x_* meta follows (bind header, status codes,
 * time, gone, power, return table) are META_CATALOGUE.md Part 1.
 *
 * Roles (same orientation as udi_x_input and udi_usbdi):
 *   provider  the display controller driver (drivers/udi_bochs_display,
 *             drivers/udi_gma950): the parent
 *   client    the OS's display mapper: the child;
 *             it initiates the bind
 *
 * Model (draft 0.91, a modesetting "v1"):
 *   - CONNECTORS (0 .. n_connectors-1) are the outputs a monitor or panel
 *     sits on (an internal LVDS panel, a VGA socket, a virtual output).
 *     Each has a type, a connection status, an optional EDID, a mode list
 *     and an optional backlight.
 *   - PIPES are the scanout engines (CRTC + primary plane).  The provider
 *     assigns a pipe to a connector at modeset; n_pipes connectors can be
 *     lit at once.  No overlays, cursors, gamma or acceleration yet
 *     (n_planes is 1: the primary plane of each pipe).
 *   - The FRAMEBUFFER is one linear region of device memory, named the
 *     way UDI names device memory: a bus register set (PCI: BAR index,
 *     UDI_PCI_BAR_n) plus a byte range.  Scanout buffers are byte offsets
 *     inside it.  A client that can map it (its OS maps the register set,
 *     DISPLAY_DESIGN.md "Mapping the framebuffer") draws there directly.
 *     A client that cannot, or a provider without a linear framebuffer
 *     (CAP_FB_MAPPABLE clear), sends pixels with flush_req instead.
 *     Provider obligations: the range named at bind_ack stays valid
 *     until unbind_ack; the provider uses it only as scanout memory; if
 *     it lies behind a translation the provider controls (a GTT), the
 *     provider makes the whole range map device or stolen memory only,
 *     so a client writing anywhere in it cannot reach other RAM.
 *     fb_region (bind_ack) is reserved for the same range as a mapped-
 *     region handle (udi_x_region_t) that a client in another process
 *     can map; it must be 0 until the env supports region handles.  The
 *     planned successor of the BAR range is provider-allocated buffer
 *     objects (REVIEW_FIXES.md D4).
 *   - Pixel formats: XRGB8888 (32 bpp, little-endian 0xXXRRGGBB words;
 *     DRM_FORMAT_XRGB8888) and RGB565 (16 bpp, little-endian;
 *     DRM_FORMAT_RGB565), linear (DRM modifier 0).
 *   - Every request has exactly one ack; a request is never answered
 *     before the hardware state it asks for is in effect (modeset_ack
 *     after the pipe runs and the panel is powered; flip_ack after the
 *     new base is latched, i.e. after the next vblank unless the provider
 *     latches immediately).  Events (hot plug, vblank, gone) go the other
 *     way in provider-owned event CBs, as in udi_x_input.
 *
 * Ownership (META_CATALOGUE.md 1.10):
 *
 *   op             cb allocated by     returned by     buffer
 *   bind_req       env (bind cb)       bind_ack        fw_buf: the
 *                                                      client's; the
 *                                                      provider copies
 *                                                      what it needs and
 *                                                      frees it; the ack
 *                                                      carries NULL
 *   unbind_req     client (bind cb)    unbind_ack      -
 *   connector_req  client              connector_ack   edid_buf: the
 *                                                      provider's, given
 *                                                      to the client with
 *                                                      the ack (it frees
 *                                                      it); NULL in the
 *                                                      req
 *   modes_req      client              modes_ack       -
 *   modeset_req    client              modeset_ack     -
 *   flip_req       client              flip_ack        -
 *   flush_req      client              flush_ack       data_buf: the
 *                                                      client's pixels;
 *                                                      the provider frees
 *                                                      it; the ack
 *                                                      carries NULL
 *   ctrl_req       client              ctrl_ack        -
 *   event_ind      provider (at bind;  event_res       -
 *                  one reserved for
 *                  GONE)
 *
 * Status (META_CATALOGUE.md 1.3): every ack (but unbind_ack) carries a UDI
 * core code: UDI_OK; UDI_STAT_NOT_UNDERSTOOD (bad connector, rectangle,
 * value); UDI_STAT_NOT_SUPPORTED (unknown op, a mode or format the
 * hardware cannot do, a capability it lacks); UDI_STAT_RESOURCE_UNAVAIL
 * (no free pipe or PLL); UDI_STAT_INVALID_STATE (the connector is dark,
 * the buffer does not fit); UDI_STAT_BUSY (more than max_req requests);
 * UDI_STAT_HW_PROBLEM; UDI_STAT_NOT_RESPONDING (the device is gone, and
 * every later request).  bind_ack: UDI_OK, UDI_STAT_CANNOT_BIND,
 * UDI_STAT_ATTR_MISMATCH (meta_version differs).
 *
 * Gone (META_CATALOGUE.md 1.4): a removable provider (a USB display, an
 * eGPU; UDI_X_INST_REMOVABLE) keeps one event cb in reserve from bind
 * time; on removal it acks every outstanding request with
 * UDI_STAT_NOT_RESPONDING, sends EV_GONE on the reserved cb, and answers
 * every later request NOT_RESPONDING until unbind.  A provider that is not
 * removable sends EV_GONE only if its device stops answering.  On unbind
 * the scanout stays as it is (a console handover may keep showing it).
 *
 * Power (META_CATALOGUE.md 1.8): system suspend is udi_devmgmt_req.  On
 * SUSPEND the provider finishes or holds outstanding requests (a flip
 * waiting for its vblank is completed first) and turns the pipes off.
 * On RESUME it restores the last state the client committed (modes,
 * scanout bases, DPMS, backlight) itself, before acking the resume, and
 * sends HOTPLUG for every connector whose status or epoch changed while
 * it was suspended.  If it could not restore that state, its first event
 * after RESUME carries UDI_X_DISPLAY_EVF_STATE_LOST and the client sets
 * its modes again.
 *
 * Bounds: UDI_X_DISPLAY_MODES_PER_CB modes per modes cb (paged by start,
 * total); UDI_X_DISPLAY_MAX_RECTS rectangles per flush; fw_buf at most
 * 64 KiB; edid_buf a multiple of 128 bytes, at most 32 KiB (256 blocks);
 * data_buf the rectangles' bytes.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#ifndef _UDI_X_DISPLAY_H
#define _UDI_X_DISPLAY_H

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

#ifndef UDI_X_DISPLAY_VERSION
#error "UDI_X_DISPLAY_VERSION must be defined."
#endif
#define UDI_X_DISPLAY_VERSION_CURRENT	0x091	/* DRAFT 0.91 */
#if UDI_X_DISPLAY_VERSION != UDI_X_DISPLAY_VERSION_CURRENT
#error "Unsupported UDI_X_DISPLAY_VERSION: this draft header is UDI_X_DISPLAY_VERSION_CURRENT only (META_CATALOGUE.md 1.1)."
#endif

#define UDI_X_DISPLAY_PROVIDER_OPS_NUM	1
#define UDI_X_DISPLAY_CLIENT_OPS_NUM	2

#define UDI_X_DISPLAY_BIND_CB_NUM	1
#define UDI_X_DISPLAY_CONN_CB_NUM	2
#define UDI_X_DISPLAY_MODES_CB_NUM	3
#define UDI_X_DISPLAY_MODESET_CB_NUM	4
#define UDI_X_DISPLAY_FLIP_CB_NUM	5
#define UDI_X_DISPLAY_FLUSH_CB_NUM	6
#define UDI_X_DISPLAY_CTRL_CB_NUM	7
#define UDI_X_DISPLAY_EVENT_CB_NUM	8

/* ---- pixel formats (index; masks use 1 << index) ---------------------
 * A private index in 0.91; the planned list is (DRM FourCC, modifier)
 * pairs per plane (REVIEW_FIXES.md D6).  The DRM equivalent of
 * each index is given. */
#define UDI_X_DISPLAY_FMT_XRGB8888	1	/* 4 bytes, LE 0xXXRRGGBB;
						   DRM_FORMAT_XRGB8888 */
#define UDI_X_DISPLAY_FMT_RGB565	2	/* 2 bytes, LE RRRRRGGGGGGBBBBB;
						   DRM_FORMAT_RGB565 */
#define UDI_X_DISPLAY_FMT_MASK(f)	(1UL << (f))

/* ---- bind --------------------------------------------------------------
 * The client sends bind_req; the provider answers bind_ack with the
 * device description filled in.
 *
 * Request fields:
 *   meta_version     UDI_X_DISPLAY_VERSION (max_req, n_ind,
 *                    instance_flags 0)
 *   fw_buf, fw_kind  optional platform firmware data the OS found for
 *                    this device, which a driver cannot reach through UDI
 *                    (it is not in the device's register sets): the
 *                    Intel Video BIOS Table from the option ROM or ACPI
 *                    OpRegion, or an EDID override (ACPI _DDC, a quirk
 *                    table).  NULL / FW_NONE if none; at most 64 KiB.
 *                    The provider copies what it needs during the bind
 *                    and frees the buffer: the ack carries NULL (the
 *                    buffer travels one way only).
 *   client_flags     CLIENT_MAPS_FB: the client will map the framebuffer
 *                    region itself (else it will only use flush_req with
 *                    pixel data).
 * Ack: max_req (requests the provider queues), n_ind (event cbs, the
 * reserved GONE cb included), instance_flags, and the fields below.
 */
#define UDI_X_DISPLAY_FW_NONE		0
#define UDI_X_DISPLAY_FW_INTEL_VBT	1	/* "$VBT" header, BDB blocks */
#define UDI_X_DISPLAY_FW_EDID		2	/* EDID of the internal panel */

#define UDI_X_DISPLAY_FW_MAX		65536	/* fw_buf bytes */

#define UDI_X_DISPLAY_CLIENT_MAPS_FB	0x01

/* caps (ack) */
#define UDI_X_DISPLAY_CAP_FB_MAPPABLE	0x0001	/* fb_regset names a linear
						   framebuffer a client may
						   map and draw into */
#define UDI_X_DISPLAY_CAP_NEEDS_FLUSH	0x0002	/* a mapped framebuffer is a
						   shadow: the client must
						   flush_req damaged rects */
#define UDI_X_DISPLAY_CAP_FLUSH_DATA	0x0004	/* flush_req accepts pixel
						   data (unmapped clients) */
#define UDI_X_DISPLAY_CAP_VBLANK	0x0008	/* real vblank: VBLANK events
						   and vblank-latched flips */
#define UDI_X_DISPLAY_CAP_FLIP		0x0010	/* flip_req supported */
#define UDI_X_DISPLAY_CAP_HOTPLUG	0x0020	/* HOTPLUG events are sent */
#define UDI_X_DISPLAY_CAP_BACKLIGHT	0x0040	/* some connector has one */

/* fb_flags (ack) */
#define UDI_X_DISPLAY_FB_WC		0x01	/* prefetchable: the client
						   may map it write-combined */

#define UDI_X_DISPLAY_NO_REGSET		0xFF

typedef struct {
	udi_cb_t	gcb;
	udi_ubit16_t	meta_version;
	udi_ubit8_t	max_req;
	udi_ubit8_t	n_ind;
	udi_ubit32_t	instance_flags;	/* ack: UDI_X_INST_* */
	udi_buf_t	*fw_buf;	/* req: firmware table or NULL;
					   ack: NULL */
	udi_ubit32_t	caps;		/* ack: UDI_X_DISPLAY_CAP_* */
	udi_ubit32_t	formats;	/* ack: FMT_MASK() of formats */
	udi_ubit32_t	fb_offset;	/* ack: framebuffer start in regset */
	udi_ubit32_t	fb_size;	/* ack: bytes usable for scanout */
	udi_x_region_t	fb_region;	/* ack: reserved, 0 */
	udi_ubit16_t	max_width;	/* ack: largest mode the pipes do */
	udi_ubit16_t	max_height;
	udi_ubit16_t	pitch_align;	/* ack: pitch multiple, bytes */
	udi_ubit16_t	vendor_id;	/* ack: device identity (PCI ids) */
	udi_ubit16_t	device_id;
	udi_ubit8_t	fw_kind;	/* req: UDI_X_DISPLAY_FW_* */
	udi_ubit8_t	client_flags;	/* req: UDI_X_DISPLAY_CLIENT_* */
	udi_ubit8_t	n_connectors;	/* ack */
	udi_ubit8_t	n_pipes;	/* ack: connectors lit at once */
	udi_ubit8_t	fb_regset;	/* ack: bus register set (PCI BAR
					   index) or UDI_X_DISPLAY_NO_REGSET */
	udi_ubit8_t	fb_flags;	/* ack: UDI_X_DISPLAY_FB_* */
	udi_ubit8_t	n_planes;	/* ack: planes per pipe; 1 (primary)
					   in 0.91 */
	udi_ubit8_t	reserved;
} udi_x_display_bind_cb_t;

/* ---- connectors --------------------------------------------------------
 * connector_req(connector) -> connector_ack: type, status, EDID, size,
 * number of modes, backlight range, and the properties below.  It
 * re-probes (DDC, load detect) when the hardware allows it, so it may
 * take milliseconds.
 *
 * epoch: bumped by the provider whenever the EDID or the mode list may
 * have changed (a monitor swapped while "connected", a DP short HPD
 * pulse), so a client compares it instead of the EDID.  sink_id: the
 * value udi_x_audio's HDMI/DP terminal reports for the same sink, 0 if
 * none (REVIEW_MEDIA §4.6).  link_status: LINK_BAD means the link
 * failed after a modeset (DP training) and the client should set the
 * mode again; EV_LINK_BAD announces it.
 */
#define UDI_X_DISPLAY_CONN_UNKNOWN	0
#define UDI_X_DISPLAY_CONN_VGA		1
#define UDI_X_DISPLAY_CONN_LVDS		2
#define UDI_X_DISPLAY_CONN_DVI		3
#define UDI_X_DISPLAY_CONN_HDMI		4
#define UDI_X_DISPLAY_CONN_DP		5
#define UDI_X_DISPLAY_CONN_EDP		6
#define UDI_X_DISPLAY_CONN_VIRTUAL	7	/* emulated (QEMU, VM) */

#define UDI_X_DISPLAY_DISCONNECTED	0
#define UDI_X_DISPLAY_CONNECTED		1
#define UDI_X_DISPLAY_STATUS_UNKNOWN	2

/* connector flags */
#define UDI_X_DISPLAY_CONN_INTERNAL	0x01	/* built-in panel */
#define UDI_X_DISPLAY_CONN_ACTIVE	0x02	/* being scanned out now */
#define UDI_X_DISPLAY_CONN_HPD		0x04	/* status changes are
						   reported (HOTPLUG) */
#define UDI_X_DISPLAY_CONN_NON_DESKTOP	0x08	/* not for the desktop (a VR
						   headset) */

/* link_status */
#define UDI_X_DISPLAY_LINK_GOOD		0
#define UDI_X_DISPLAY_LINK_BAD		1

/* subpixel order (KMS's values) */
#define UDI_X_DISPLAY_SUBPIXEL_UNKNOWN	0
#define UDI_X_DISPLAY_SUBPIXEL_HRGB	1
#define UDI_X_DISPLAY_SUBPIXEL_HBGR	2
#define UDI_X_DISPLAY_SUBPIXEL_VRGB	3
#define UDI_X_DISPLAY_SUBPIXEL_VBGR	4
#define UDI_X_DISPLAY_SUBPIXEL_NONE	5

/* panel orientation: how the panel is mounted (firmware quirks) */
#define UDI_X_DISPLAY_ORIENT_NORMAL	0
#define UDI_X_DISPLAY_ORIENT_UPSIDE_DOWN 1
#define UDI_X_DISPLAY_ORIENT_LEFT_UP	2
#define UDI_X_DISPLAY_ORIENT_RIGHT_UP	3
#define UDI_X_DISPLAY_ORIENT_UNKNOWN	0xFF

typedef struct {
	udi_cb_t	gcb;
	udi_buf_t	*edid_buf;	/* ack: EDID (128 * n bytes) or NULL;
					   the client frees it */
	udi_ubit32_t	epoch;		/* ack */
	udi_ubit32_t	sink_id;	/* ack: 0 = none */
	udi_ubit16_t	width_mm;	/* ack: 0 if unknown */
	udi_ubit16_t	height_mm;
	udi_ubit16_t	n_modes;	/* ack: modes_req indexes 0..n-1 */
	udi_ubit16_t	backlight_max;	/* ack: 0 = no backlight control */
	udi_ubit16_t	backlight;	/* ack: current level */
	udi_ubit8_t	connector;	/* req */
	udi_ubit8_t	type;		/* ack: UDI_X_DISPLAY_CONN_* */
	udi_ubit8_t	status;		/* ack: CONNECTED, ... */
	udi_ubit8_t	flags;		/* ack: UDI_X_DISPLAY_CONN_* flags */
	udi_ubit8_t	pipe_mask;	/* ack: pipes that can drive it */
	udi_ubit8_t	link_status;	/* ack: UDI_X_DISPLAY_LINK_* */
	udi_ubit8_t	subpixel;	/* ack: UDI_X_DISPLAY_SUBPIXEL_* */
	udi_ubit8_t	orientation;	/* ack: UDI_X_DISPLAY_ORIENT_* */
} udi_x_display_conn_cb_t;

/* ---- modes -------------------------------------------------------------
 * A mode is a CEA/VESA-style timing ("modeline").  Horizontal values in
 * pixels, vertical in lines, all 1-based like a modeline: hdisplay <
 * hsync_start < hsync_end <= htotal.  The provider's list is ordered with
 * the preferred (native) mode first.  modes_req(connector, start) returns
 * up to UDI_X_DISPLAY_MODES_PER_CB modes from index start, and total.
 * vrefresh_mhz is the exact refresh in millihertz (59940 for 59.94 Hz),
 * informational; vic is the CTA-861 Video Identification Code (0: none)
 * and aspect the picture aspect ratio (UDI_X_DISPLAY_ASPECT_*), for
 * HDMI's AVI infoframe.  INTERLACE and DBLSCAN are declared; 0.91 lists
 * never contain them.
 */
#define UDI_X_DISPLAY_MODE_PHSYNC	0x0001
#define UDI_X_DISPLAY_MODE_NHSYNC	0x0002
#define UDI_X_DISPLAY_MODE_PVSYNC	0x0004
#define UDI_X_DISPLAY_MODE_NVSYNC	0x0008
#define UDI_X_DISPLAY_MODE_INTERLACE	0x0010
#define UDI_X_DISPLAY_MODE_DBLSCAN	0x0020
#define UDI_X_DISPLAY_MODE_PREFERRED	0x0100
#define UDI_X_DISPLAY_MODE_NATIVE	0x0200	/* a fixed panel's own mode */

#define UDI_X_DISPLAY_ASPECT_NONE	0
#define UDI_X_DISPLAY_ASPECT_4_3	1
#define UDI_X_DISPLAY_ASPECT_16_9	2
#define UDI_X_DISPLAY_ASPECT_64_27	3
#define UDI_X_DISPLAY_ASPECT_256_135	4

typedef struct {
	udi_ubit32_t	clock_khz;	/* pixel clock; 0 for virtual modes */
	udi_ubit16_t	hdisplay, hsync_start, hsync_end, htotal;
	udi_ubit16_t	vdisplay, vsync_start, vsync_end, vtotal;
	udi_ubit16_t	flags;		/* UDI_X_DISPLAY_MODE_* */
	udi_ubit16_t	hskew;
	udi_ubit32_t	vrefresh_mhz;	/* mHz, informational */
	udi_ubit8_t	vic;		/* CTA-861 VIC, 0 = none */
	udi_ubit8_t	aspect;		/* UDI_X_DISPLAY_ASPECT_* */
	udi_ubit16_t	reserved;
} udi_x_display_mode_t;			/* 32 bytes, align 4 */

#define UDI_X_DISPLAY_MODES_PER_CB	8

typedef struct {
	udi_cb_t	gcb;
	udi_ubit16_t	start;		/* req: first index */
	udi_ubit16_t	total;		/* ack: modes on the connector */
	udi_ubit8_t	connector;	/* req */
	udi_ubit8_t	count;		/* ack: modes filled in mode[] */
	udi_ubit8_t	reserved[2];
	udi_x_display_mode_t mode[UDI_X_DISPLAY_MODES_PER_CB];
} udi_x_display_modes_cb_t;

/* ---- modeset -----------------------------------------------------------
 * Light (or, with MODESET_OFF, darken) one connector.  The mode must be
 * one of the connector's list or, for providers that can, any timing the
 * hardware accepts (UDI_STAT_NOT_SUPPORTED otherwise).  v1 scans out an
 * unscaled width x height = hdisplay x vdisplay buffer starting at
 * fb_offset of the framebuffer region; pitch 0 lets the provider choose
 * (it returns it).  The provider fails with UDI_STAT_RESOURCE_UNAVAIL if
 * no pipe is free and UDI_STAT_INVALID_STATE if the buffer does not fit.
 * A modeset on a lit connector replaces its mode.  A whole-configuration
 * check/commit (several pipes at once, TEST_ONLY) is planned
 * (REVIEW_FIXES.md D2); this per-connector modeset stays as its
 * shorthand.
 */
#define UDI_X_DISPLAY_MODESET_OFF	0x01

typedef struct {
	udi_cb_t	gcb;
	udi_x_display_mode_t mode;	/* req */
	udi_ubit32_t	fb_offset;	/* req */
	udi_ubit32_t	pitch;		/* req (0: choose); ack: actual */
	udi_ubit16_t	width;		/* req: = mode.hdisplay in v1 */
	udi_ubit16_t	height;		/* req: = mode.vdisplay in v1 */
	udi_ubit8_t	connector;	/* req */
	udi_ubit8_t	format;		/* req: UDI_X_DISPLAY_FMT_* */
	udi_ubit8_t	flags;		/* req: UDI_X_DISPLAY_MODESET_* */
	udi_ubit8_t	pipe;		/* ack: pipe now driving it */
} udi_x_display_modeset_cb_t;

/* ---- page flip -----------------------------------------------------------
 * Scan out from another fb_offset (same pitch and format).  The ack
 * comes when the new base is latched: after the next vblank with
 * CAP_VBLANK, at once without.  FLIP_ASYNC: latch as soon as possible
 * (may tear).  One flip per connector may be outstanding.
 *
 * Ack: frame_hi:frame_lo is the pipe's 64-bit frame counter at the latch
 * (0 without a counter); time the monotonic instant (udi_x_mono_t,
 * META_CATALOGUE.md 1.6) the first frame showing the new buffer started
 * scanning out, {0, 0} until the env provides the machine clock;
 * time_flags says how it was obtained.  stamp is the client's id for
 * this flip, echoed in the ack and in later VBLANK events while it is
 * on screen.
 */
#define UDI_X_DISPLAY_FLIP_ASYNC	0x01

/* time_flags */
#define UDI_X_DISPLAY_TIME_HW_PRECISE	0x01	/* from the frame counter and
						   scanline */
#define UDI_X_DISPLAY_TIME_ESTIMATED	0x02	/* when the provider noticed
						   (polling, immediate latch) */

typedef struct {
	udi_cb_t	gcb;
	udi_ubit32_t	fb_offset;	/* req */
	udi_ubit32_t	frame_lo;	/* ack */
	udi_ubit32_t	frame_hi;	/* ack */
	udi_x_mono_t	time;		/* ack */
	udi_ubit32_t	stamp;		/* req; echoed */
	udi_ubit8_t	connector;	/* req */
	udi_ubit8_t	flags;		/* req: UDI_X_DISPLAY_FLIP_* */
	udi_ubit8_t	time_flags;	/* ack: UDI_X_DISPLAY_TIME_* */
	udi_ubit8_t	reserved;
} udi_x_display_flip_cb_t;

/* ---- damage / flush ----------------------------------------------------
 * Rectangles of the connector's current scanout buffer that changed.
 * data_buf NULL: the client drew into the mapped framebuffer; a provider
 * with CAP_NEEDS_FLUSH now pushes those rects to the device (shadow
 * buffer, USB or SPI panels), others ack at once.  data_buf non-NULL
 * (CAP_FLUSH_DATA): the pixels of rect[0], rect[1], ... in order, each
 * row-major with w * bytes-per-pixel bytes per row (no padding), in the
 * connector's scanout format; the provider writes them into the
 * scanout buffer and frees data_buf: the ack carries NULL.
 */
#define UDI_X_DISPLAY_MAX_RECTS		4

typedef struct {
	udi_ubit16_t	x, y, w, h;
} udi_x_display_rect_t;

typedef struct {
	udi_cb_t	gcb;
	udi_buf_t	*data_buf;	/* req: pixels or NULL; ack: NULL */
	udi_x_display_rect_t rect[UDI_X_DISPLAY_MAX_RECTS];	/* req */
	udi_ubit8_t	connector;	/* req */
	udi_ubit8_t	n_rects;	/* req: 1..MAX_RECTS */
	udi_ubit8_t	reserved[2];
} udi_x_display_flush_cb_t;

/* ---- control -----------------------------------------------------------
 *   SET_BACKLIGHT  value 0..backlight_max (connector_ack); ack value =
 *                  the level set
 *   GET_BACKLIGHT  ack value = current level
 *   VBLANK_ON/OFF  start/stop VBLANK events for the connector's pipe
 *                  (CAP_VBLANK); they stop by themselves at modeset OFF
 *   DPMS           value 0 on, 3 off (VESA DPMS levels; 1, 2 may act
 *                  as 3); the mode is kept for DPMS on
 * An unknown op is UDI_STAT_NOT_SUPPORTED.  Backlight here is the display
 * controller's own (its PWM); a backlight driven by ACPI, an EC or a
 * platform driver belongs to a separate meta (REVIEW_FIXES.md D11).
 */
#define UDI_X_DISPLAY_CTRL_SET_BACKLIGHT	1
#define UDI_X_DISPLAY_CTRL_GET_BACKLIGHT	2
#define UDI_X_DISPLAY_CTRL_VBLANK_ON		3
#define UDI_X_DISPLAY_CTRL_VBLANK_OFF		4
#define UDI_X_DISPLAY_CTRL_DPMS			5

typedef struct {
	udi_cb_t	gcb;
	udi_ubit32_t	value;		/* req argument; ack result */
	udi_ubit8_t	op;		/* req: UDI_X_DISPLAY_CTRL_* */
	udi_ubit8_t	connector;	/* req */
	udi_ubit8_t	reserved[2];
} udi_x_display_ctrl_cb_t;

/* ---- events (provider -> client) -----------------------------------------
 * The provider owns the event CBs (allocated on the child channel) and
 * may hold several out; the client returns each with event_res.  A
 * provider that runs out drops VBLANK events (the next one's frame
 * shows the gap) but keeps HOTPLUG pending until a CB is back: the
 * last status of each connector is always delivered (coalesced, never
 * dropped).
 *   HOTPLUG   connector's status (or epoch) changed to `status'; the
 *             client re-reads it with connector_req (EDID, modes)
 *   VBLANK    start of vertical blank on the connector's pipe;
 *             frame_hi:frame_lo its frame counter, time the instant
 *             (time_flags as for flips), stamp the flip on screen
 *   GONE      last event: the device went away (reserved cb)
 *   LINK_BAD  the connector's link failed; set its mode again
 * time is {0, 0} until the env provides the machine clock.
 */
#define UDI_X_DISPLAY_EV_HOTPLUG	1
#define UDI_X_DISPLAY_EV_VBLANK		2
#define UDI_X_DISPLAY_EV_GONE		3
#define UDI_X_DISPLAY_EV_LINK_BAD	4

/* event flags */
#define UDI_X_DISPLAY_EVF_STATE_LOST	0x01	/* after RESUME: the client's
						   modes were not restored */

typedef struct {
	udi_cb_t	gcb;
	udi_ubit32_t	frame_lo;	/* VBLANK */
	udi_ubit32_t	frame_hi;
	udi_x_mono_t	time;
	udi_ubit32_t	stamp;		/* VBLANK: flip stamp on screen */
	udi_ubit8_t	kind;		/* UDI_X_DISPLAY_EV_* */
	udi_ubit8_t	connector;
	udi_ubit8_t	status;		/* HOTPLUG: new status */
	udi_ubit8_t	flags;		/* UDI_X_DISPLAY_EVF_* */
	udi_ubit8_t	time_flags;	/* UDI_X_DISPLAY_TIME_* */
	udi_ubit8_t	reserved[3];
} udi_x_display_event_cb_t;

/* ---- operations ------------------------------------------------------ */

typedef void udi_x_display_bind_req_op_t(udi_x_display_bind_cb_t *cb);
typedef void udi_x_display_bind_ack_op_t(udi_x_display_bind_cb_t *cb,
					 udi_status_t status);
typedef void udi_x_display_unbind_req_op_t(udi_x_display_bind_cb_t *cb);
typedef void udi_x_display_unbind_ack_op_t(udi_x_display_bind_cb_t *cb);
typedef void udi_x_display_connector_req_op_t(udi_x_display_conn_cb_t *cb);
typedef void udi_x_display_connector_ack_op_t(udi_x_display_conn_cb_t *cb,
					      udi_status_t status);
typedef void udi_x_display_modes_req_op_t(udi_x_display_modes_cb_t *cb);
typedef void udi_x_display_modes_ack_op_t(udi_x_display_modes_cb_t *cb,
					  udi_status_t status);
typedef void udi_x_display_modeset_req_op_t(udi_x_display_modeset_cb_t *cb);
typedef void udi_x_display_modeset_ack_op_t(udi_x_display_modeset_cb_t *cb,
					    udi_status_t status);
typedef void udi_x_display_flip_req_op_t(udi_x_display_flip_cb_t *cb);
typedef void udi_x_display_flip_ack_op_t(udi_x_display_flip_cb_t *cb,
					 udi_status_t status);
typedef void udi_x_display_flush_req_op_t(udi_x_display_flush_cb_t *cb);
typedef void udi_x_display_flush_ack_op_t(udi_x_display_flush_cb_t *cb,
					  udi_status_t status);
typedef void udi_x_display_ctrl_req_op_t(udi_x_display_ctrl_cb_t *cb);
typedef void udi_x_display_ctrl_ack_op_t(udi_x_display_ctrl_cb_t *cb,
					 udi_status_t status);
typedef void udi_x_display_event_ind_op_t(udi_x_display_event_cb_t *cb);
typedef void udi_x_display_event_res_op_t(udi_x_display_event_cb_t *cb);

udi_x_display_bind_req_op_t		udi_x_display_bind_req;
udi_x_display_bind_ack_op_t		udi_x_display_bind_ack;
udi_x_display_unbind_req_op_t		udi_x_display_unbind_req;
udi_x_display_unbind_ack_op_t		udi_x_display_unbind_ack;
udi_x_display_connector_req_op_t	udi_x_display_connector_req;
udi_x_display_connector_ack_op_t	udi_x_display_connector_ack;
udi_x_display_modes_req_op_t		udi_x_display_modes_req;
udi_x_display_modes_ack_op_t		udi_x_display_modes_ack;
udi_x_display_modeset_req_op_t		udi_x_display_modeset_req;
udi_x_display_modeset_ack_op_t		udi_x_display_modeset_ack;
udi_x_display_flip_req_op_t		udi_x_display_flip_req;
udi_x_display_flip_ack_op_t		udi_x_display_flip_ack;
udi_x_display_flush_req_op_t		udi_x_display_flush_req;
udi_x_display_flush_ack_op_t		udi_x_display_flush_ack;
udi_x_display_ctrl_req_op_t		udi_x_display_ctrl_req;
udi_x_display_ctrl_ack_op_t		udi_x_display_ctrl_ack;
udi_x_display_event_ind_op_t		udi_x_display_event_ind;
udi_x_display_event_res_op_t		udi_x_display_event_res;

/* provider (device driver) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t		*channel_event_ind_op;
	udi_x_display_bind_req_op_t		*bind_req_op;
	udi_x_display_unbind_req_op_t		*unbind_req_op;
	udi_x_display_connector_req_op_t	*connector_req_op;
	udi_x_display_modes_req_op_t		*modes_req_op;
	udi_x_display_modeset_req_op_t		*modeset_req_op;
	udi_x_display_flip_req_op_t		*flip_req_op;
	udi_x_display_flush_req_op_t		*flush_req_op;
	udi_x_display_ctrl_req_op_t		*ctrl_req_op;
	udi_x_display_event_res_op_t		*event_res_op;
} udi_x_display_provider_ops_t;

/* client (OS mapper) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t		*channel_event_ind_op;
	udi_x_display_bind_ack_op_t		*bind_ack_op;
	udi_x_display_unbind_ack_op_t		*unbind_ack_op;
	udi_x_display_connector_ack_op_t	*connector_ack_op;
	udi_x_display_modes_ack_op_t		*modes_ack_op;
	udi_x_display_modeset_ack_op_t		*modeset_ack_op;
	udi_x_display_flip_ack_op_t		*flip_ack_op;
	udi_x_display_flush_ack_op_t		*flush_ack_op;
	udi_x_display_ctrl_ack_op_t		*ctrl_ack_op;
	udi_x_display_event_ind_op_t		*event_ind_op;
} udi_x_display_client_ops_t;

/* the return/replay table (udi_x_display.c; META_CATALOGUE.md 1.9) */
extern const udi_x_ret_entry_t udi_x_display_ret_tbl[];

#endif /* _UDI_X_DISPLAY_H */
