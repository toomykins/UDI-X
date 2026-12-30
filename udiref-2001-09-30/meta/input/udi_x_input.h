/*
 * meta/input/udi_x_input.h -- Input Device Metalanguage (udi_x_input)
 * DRAFT 0.91 (META_CATALOGUE.md Part 1): layouts may change between
 * minors until 1.00.
 *
 * An extension to UDI 1.01 for this project (not a Project UDI
 * specification; UDI 1.01 has no input class).  See DRIVER_SPLIT.md,
 * "Extending UDI": new metalanguages live in the udi_x_* namespace.
 *
 * Roles (same orientation as udi_usbdi):
 *   provider  the device driver (e.g. drivers/udi_uhid): the parent
 *   client    the OS's input mapper: the child;
 *             it initiates the bind
 *
 * What crosses the channel is device-neutral and OS-neutral:
 *   - every event names a control by its HID usage (HID Usage Tables
 *     1.12: a 16-bit usage page and a 16-bit usage), whatever bus the
 *     device is on.  The client maps usages to its OS's key codes;
 *   - the provider reports changes only.  Key repeat, keymaps, pointer
 *     acceleration and focus are OS policy and belong to the client.
 *
 * Events used by the boot-protocol driver (others may appear later; a
 * client ignores pages and usages it does not know):
 *   page 0x07 (Keyboard/Keypad), usage 0x04..0xE7: value 1 down, 0 up.
 *             Modifiers are their own usages 0xE0..0xE7.
 *   page 0x09 (Button), usage 1..n: value 1 down, 0 up.
 *   page 0x01 (Generic Desktop), usage 0x30 X, 0x31 Y, 0x38 Wheel:
 *             flags UDI_X_INPUT_REL, value a signed delta (Y and wheel
 *             as the device reports them: Y grows downwards, wheel
 *             positive away from the user).
 *   page 0x01, usage 0x30 X, 0x31 Y with flags UDI_X_INPUT_ABS: an
 *             absolute position (a tablet, a touch screen), value
 *             scaled to 0..UDI_X_INPUT_ABS_MAX over the device's range
 *             (0 left/top, ABS_MAX right/bottom).  Added on
 *             cloud/virtio for virtio-tablet; see "Absolute axes" below.
 *   page 0x0C (Consumer), usage 0x238 AC Pan: a horizontal wheel,
 *             flags UDI_X_INPUT_REL, positive to the right.
 *   Wheels: one detent is 1; a high-resolution wheel reports in 1/120
 *             of a detent with UDI_X_INPUT_REL_HIRES set (the Windows /
 *             Linux REL_WHEEL_HI_RES convention).
 *   page 0x0D (Digitizer), touch contacts (draft 0.91, no provider yet):
 *             0x51 Contact Identifier (value -1: the contact lifted),
 *             0x42 Tip Switch, 0x30 Tip Pressure, and page 0x01 X/Y
 *             with UDI_X_INPUT_ABS, each with `slot` set to the contact
 *             slot (0..max_contacts-1) the provider assigned (Linux MT
 *             protocol B).
 *   Switches (lid, tablet mode): levels 1 on / 0 off, in every SNAPSHOT,
 *             never repeated.  No HID usage was confirmed for them; the
 *             project page 0xFF4B is reserved (0x0001 lid closed, 0x0002
 *             tablet mode, 0x0003 docked) until HUT is checked.
 *
 * Frames.  One frame is the changes of one device report, in order; the
 * client treats a frame as simultaneous.  A frame is one event_ind, or
 * several when it does not fit in UDI_X_INPUT_MAX_EVENTS: every batch
 * but the last carries UDI_X_INPUT_MORE, and the client applies the
 * frame only when a batch without MORE arrives.  Releases come before
 * presses within a frame.  frame_seq counts frames (gaps mean loss);
 * ev_time is when the report arrived ({0, 0} until the env has a clock).
 *
 * Losses and resync.  When the provider runs out of event cbs it drops
 * whole reports and sets UDI_X_INPUT_DROPPED on the next batch it sends;
 * it then sends the current state of keys and buttons (and the latest
 * position) so nothing is left stuck down.  A batch flagged
 * UDI_X_INPUT_SNAPSHOT is full state, not a delta (the answer to
 * CTRL_GET_STATE, reserved).  UDI_X_INPUT_STATE_LOST: the device reset
 * itself or came back from a suspend; every key is up and the client
 * re-sends its state-setting controls (LEDs, mode, wake).
 *
 * Gone (META_CATALOGUE.md 1.4): UDI_X_INPUT_GONE (count 0) is the last
 * event_ind before the provider stops: the device went away; any key the
 * client still holds down must be treated as released, and every later
 * ctrl_req is answered NOT_RESPONDING.  The provider keeps one event cb
 * for it.
 *
 * Grab, fan-out to several readers and focus are the OS input service's
 * job: a provider has one client per channel.  Sensors (HID page 0x20)
 * belong in a udi_x_sensor meta, not here.  Raw HID report access
 * (hidraw) is a client of a transport meta (udi_x_hid, open decision
 * D4), not of this one.
 *
 * Power (META_CATALOGUE.md 1.8): on UDI_DMGMT_SUSPEND the provider stops
 * reporting and holds ctrl_reqs; on RESUME it re-initialises the device,
 * re-applies the LEDs it was given, and sends a batch flagged
 * STATE_LOST.  CTRL_SET_WAKE (arm "wake on any key") is NOT_SUPPORTED
 * until a provider sets UDI_X_INST_WAKE_CAPABLE.
 *
 * Text: none crosses the channel; keys are positions (HID usages), never
 * characters or layouts.
 *
 * Ownership (META_CATALOGUE.md 1.10):
 *   op            cb     allocated by  returned by   buffers
 *   bind_req      bind   client (env)  bind_ack      -
 *   unbind_req    bind   client        unbind_ack    -
 *   ctrl_req      ctrl   client        ctrl_ack      -
 *   event_ind     event  provider      event_res     ev[] inline
 *     (n_ind event cbs, allocated at bind, freed by the provider at
 *      unbind once all are back)
 *
 * Absolute axes (added on cloud/virtio, before 0.90; no layout change).  A provider with absolute axes sets
 * UDI_X_INPUT_KIND_ABSOLUTE in the bind ack and sends X/Y with
 * UDI_X_INPUT_ABS, already scaled, so a client needs no per-device range.
 * A client that predates this sees a kind bit and a flag it does not
 * know and must ignore those events (the existing rule: ignore pages,
 * usages and flags you do not know); it never mistakes them for relative
 * motion, which always carries UDI_X_INPUT_REL.  After a drop
 * (UDI_X_INPUT_DROPPED) the provider sends the latest position.
 * Used by drivers/udi_i8042 as well (same rules, value 1 down, 0 up):
 *   page 0x01 (Generic Desktop), usage 0x81..0x83: System Power Down,
 *             Sleep, Wake Up keys;
 *   page 0x0C (Consumer), e.g. 0xE2 Mute, 0xE9/0xEA Volume, 0xCD
 *             Play/Pause, 0xB5..0xB7 track keys, 0x18A.. application
 *             launch and browser keys.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#ifndef _UDI_X_INPUT_H
#define _UDI_X_INPUT_H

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

#ifndef UDI_X_INPUT_VERSION
#error "UDI_X_INPUT_VERSION must be defined."
#endif
#define UDI_X_INPUT_VERSION_CURRENT	0x091	/* DRAFT 0.91 */
#if UDI_X_INPUT_VERSION != UDI_X_INPUT_VERSION_CURRENT
#error "Unsupported UDI_X_INPUT_VERSION: this draft header is UDI_X_INPUT_VERSION_CURRENT only (META_CATALOGUE.md 1.1)."
#endif

#define UDI_X_INPUT_PROVIDER_OPS_NUM	1
#define UDI_X_INPUT_CLIENT_OPS_NUM	2

#define UDI_X_INPUT_BIND_CB_NUM		1
#define UDI_X_INPUT_CTRL_CB_NUM		2
#define UDI_X_INPUT_EVENT_CB_NUM	3

/* ---- bind --------------------------------------------------------------
 * The client sends bind_req (meta_version); the provider answers
 * bind_ack with the device's capabilities filled in.  `kinds` is a quick
 * filter.  The full description (every usage the device can report or
 * accept, with ranges, units, resolution) is REVIEW_SMALL I1's
 * descriptor query, which a later minor adds as desc_req/desc_ack;
 * n_desc says how many entries it will return (0 today: no description,
 * use kinds).
 */
#define UDI_X_INPUT_KIND_KEYBOARD	0x01
#define UDI_X_INPUT_KIND_POINTER	0x02	/* relative X/Y */
#define UDI_X_INPUT_KIND_WHEEL		0x04
#define UDI_X_INPUT_KIND_ABSOLUTE	0x08	/* absolute X/Y */
#define UDI_X_INPUT_KIND_TOUCH		0x10	/* contacts (max_contacts) */
#define UDI_X_INPUT_KIND_PEN		0x20
#define UDI_X_INPUT_KIND_GAME		0x40	/* gamepad, joystick */
#define UDI_X_INPUT_KIND_SWITCH		0x80	/* lid, tablet mode, ... */

/* props: what the surface is (Linux INPUT_PROP_*) */
#define UDI_X_INPUT_PROP_DIRECT		0x0001	/* touchscreen, pen display */
#define UDI_X_INPUT_PROP_POINTER	0x0002	/* indirect: mouse, touchpad */
#define UDI_X_INPUT_PROP_BUTTONPAD	0x0004	/* clickpad */
#define UDI_X_INPUT_PROP_TOPBUTTONPAD	0x0008
#define UDI_X_INPUT_PROP_ACCEL		0x0010	/* axes are an accelerometer */

/* bus_type */
#define UDI_X_INPUT_BUS_OTHER		0
#define UDI_X_INPUT_BUS_PCI		1
#define UDI_X_INPUT_BUS_USB		2
#define UDI_X_INPUT_BUS_I2C		3
#define UDI_X_INPUT_BUS_SPI		4
#define UDI_X_INPUT_BUS_LEGACY		5	/* ISA / i8042 */
#define UDI_X_INPUT_BUS_ACPI		6
#define UDI_X_INPUT_BUS_PLATFORM	7
#define UDI_X_INPUT_BUS_VIRTUAL		8	/* virtio, ... */
#define UDI_X_INPUT_BUS_BLUETOOTH	9

/* LED bits: HID LED page (0x08) usages 1..5, bit (usage - 1) */
#define UDI_X_INPUT_LED_NUM_LOCK	0x01
#define UDI_X_INPUT_LED_CAPS_LOCK	0x02
#define UDI_X_INPUT_LED_SCROLL_LOCK	0x04
#define UDI_X_INPUT_LED_COMPOSE		0x08
#define UDI_X_INPUT_LED_KANA		0x10

typedef struct {
	udi_cb_t	gcb;
	/* bind header (UDI_X_BIND_HDR_LAYOUT) */
	udi_ubit16_t	meta_version;	/* req: client's; ack: provider's */
	udi_ubit8_t	max_req;	/* ack: ctrl_reqs queued at most */
	udi_ubit8_t	n_ind;		/* ack: event cbs */
	udi_ubit32_t	instance_flags;	/* ack: UDI_X_INST_* */
	/* input */
	udi_ubit8_t	kinds;		/* ack: UDI_X_INPUT_KIND_* */
	udi_ubit8_t	n_buttons;	/* ack: pointer buttons (0 if none) */
	udi_ubit8_t	leds;		/* ack: LED bits the device has */
	udi_ubit8_t	max_contacts;	/* ack: touch contacts tracked (0) */
	udi_ubit16_t	vendor_id;	/* ack: 0 if the bus has none */
	udi_ubit16_t	product_id;	/* ack */
	udi_ubit16_t	version;	/* ack: device version (bcdDevice..) */
	udi_ubit16_t	bus_type;	/* ack: UDI_X_INPUT_BUS_* */
	udi_ubit16_t	props;		/* ack: UDI_X_INPUT_PROP_* */
	udi_ubit16_t	n_desc;		/* ack: descriptor entries (0: none,
					   see above) */
} udi_x_input_bind_cb_t;		/* visible 24 bytes */

/* ---- control (client -> provider) -------------------------------------
 * Carried out in order, up to max_req outstanding.  An op the provider
 * does not have is answered UDI_STAT_NOT_SUPPORTED.
 */
#define UDI_X_INPUT_CTRL_SET_LEDS	0	/* arg: LED bits (page 0x08
						   usages 1..5); state */
#define UDI_X_INPUT_CTRL_SET_OUTPUT	1	/* page, usage, value: any
						   output usage (backlight,
						   rumble, LED page) */
#define UDI_X_INPUT_CTRL_GET_STATE	2	/* answer: SNAPSHOT batches
						   (then the ack) */
#define UDI_X_INPUT_CTRL_SET_WAKE	3	/* arg: 1 wake on input, 0 off;
						   state */
#define UDI_X_INPUT_CTRL_SET_MODE	4	/* page, usage, value: a device
						   mode (e.g. the touchpad
						   Input Mode feature); state */
/* 0x10..0x1F reserved for force feedback (REVIEW_SMALL I5) */

typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	op;		/* UDI_X_INPUT_CTRL_* */
	udi_ubit8_t	arg;		/* SET_LEDS, SET_WAKE */
	udi_ubit16_t	reserved;	/* 0 */
	udi_ubit16_t	page;		/* SET_OUTPUT, SET_MODE */
	udi_ubit16_t	usage;
	udi_sbit32_t	value;
} udi_x_input_ctrl_cb_t;		/* visible 12 bytes */

/* ---- events (provider -> client) ---------------------------------------- */
#define UDI_X_INPUT_MAX_EVENTS	32

/* event flags */
#define UDI_X_INPUT_REL		0x01	/* value is a relative delta */
#define UDI_X_INPUT_ABS		0x02	/* value is an absolute position,
					   0..UDI_X_INPUT_ABS_MAX */
#define UDI_X_INPUT_REL_HIRES	0x04	/* with REL: 1/120 of a detent */
#define UDI_X_INPUT_ABS_MAX	0x7FFF

typedef struct {
	udi_ubit16_t	page;
	udi_ubit16_t	usage;
	udi_ubit8_t	flags;		/* UDI_X_INPUT_REL, _ABS, ... */
	udi_ubit8_t	slot;		/* touch contact slot for per-contact
					   usages, else 0 */
	udi_ubit8_t	reserved[2];	/* 0 */
	udi_sbit32_t	value;
} udi_x_input_event_t;

/* batch flags */
#define UDI_X_INPUT_DROPPED	0x01	/* reports were lost before this */
#define UDI_X_INPUT_GONE	0x02	/* device detached; final batch */
#define UDI_X_INPUT_MORE	0x04	/* the frame goes on in the next
					   batch */
#define UDI_X_INPUT_SNAPSHOT	0x08	/* full state, not a delta */
#define UDI_X_INPUT_STATE_LOST	0x10	/* the device reset or resumed */

typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	count;		/* events used, 0..MAX_EVENTS */
	udi_ubit8_t	flags;		/* UDI_X_INPUT_DROPPED, ... */
	udi_ubit16_t	frame_seq;	/* +1 per frame (wraps) */
	udi_x_mono_t	ev_time;	/* when the report arrived */
	udi_x_input_event_t ev[UDI_X_INPUT_MAX_EVENTS];
} udi_x_input_event_cb_t;		/* visible 396 bytes */

/* ---- operations ------------------------------------------------------ */

typedef void udi_x_input_bind_req_op_t(udi_x_input_bind_cb_t *cb);
typedef void udi_x_input_bind_ack_op_t(udi_x_input_bind_cb_t *cb,
				       udi_status_t status);
typedef void udi_x_input_unbind_req_op_t(udi_x_input_bind_cb_t *cb);
typedef void udi_x_input_unbind_ack_op_t(udi_x_input_bind_cb_t *cb);
typedef void udi_x_input_ctrl_req_op_t(udi_x_input_ctrl_cb_t *cb);
typedef void udi_x_input_ctrl_ack_op_t(udi_x_input_ctrl_cb_t *cb,
				       udi_status_t status);
typedef void udi_x_input_event_ind_op_t(udi_x_input_event_cb_t *cb);
typedef void udi_x_input_event_res_op_t(udi_x_input_event_cb_t *cb);

udi_x_input_bind_req_op_t	udi_x_input_bind_req;
udi_x_input_bind_ack_op_t	udi_x_input_bind_ack;
udi_x_input_unbind_req_op_t	udi_x_input_unbind_req;
udi_x_input_unbind_ack_op_t	udi_x_input_unbind_ack;
udi_x_input_ctrl_req_op_t	udi_x_input_ctrl_req;
udi_x_input_ctrl_ack_op_t	udi_x_input_ctrl_ack;
udi_x_input_event_ind_op_t	udi_x_input_event_ind;
udi_x_input_event_res_op_t	udi_x_input_event_res;

/* provider (device driver) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_input_bind_req_op_t	*bind_req_op;
	udi_x_input_unbind_req_op_t	*unbind_req_op;
	udi_x_input_ctrl_req_op_t	*ctrl_req_op;
	udi_x_input_event_res_op_t	*event_res_op;
} udi_x_input_provider_ops_t;

/* client (OS mapper) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_input_bind_ack_op_t	*bind_ack_op;
	udi_x_input_unbind_ack_op_t	*unbind_ack_op;
	udi_x_input_ctrl_ack_op_t	*ctrl_ack_op;
	udi_x_input_event_ind_op_t	*event_ind_op;
} udi_x_input_client_ops_t;

#endif /* _UDI_X_INPUT_H */
