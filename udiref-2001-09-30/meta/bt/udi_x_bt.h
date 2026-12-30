/*
 * meta/bt/udi_x_bt.h -- Bluetooth HCI Transport Metalanguage (udi_x_bt)
 *
 * DRAFT 0.91 - not stable (META_CATALOGUE.md 1.1: no compatibility
 * promise between 0.9 minors).  Spec: BT_DESIGN.md §2; review:
 * REVIEW_COMMS.md §4; per-finding record: REVIEW_FIXES.md.
 *
 * An extension to UDI 1.01 for this project (not a Project UDI
 * specification; UDI 1.01 has no Bluetooth class).  See DRIVER_SPLIT.md,
 * "Extending UDI", and BT_DESIGN.md.
 *
 * The line is drawn at the HCI transport (Bluetooth Core Specification,
 * Vol 4: "Host Controller Interface [Transport Layer]").  What crosses
 * the channel is HCI packets, byte for byte as the Core spec Vol 4 Part E
 * 5.4 defines them, without the UART (H4) packet indicator byte: the
 * packet type travels in a field instead.  The provider never parses or
 * changes a packet beyond what its bus needs to frame it.  Everything
 * above HCI (the HCI command/credit logic, L2CAP, SMP, SDP, RFCOMM,
 * profiles) is the host stack's: OS side or a portable library on top of
 * the client, never in the transport driver.
 *
 * Roles (same orientation as udi_x_input):
 *   provider  the transport driver (e.g. drivers/udi_ubt, HCI over USB):
 *             the parent
 *   client    the host stack's HCI layer: the
 *             child; it initiates the bind
 *
 * Flow control, two levels:
 *   1. Transport credits (this metalanguage).  bind_ack gives the
 *      client a tx window per packet type (n_tx_cmd, n_tx_acl,
 *      n_tx_sco, n_tx_iso): the number of tx_req of that type it may
 *      have outstanding (sent and not yet tx_ack'ed).  A tx_req beyond
 *      the window is answered at once with UDI_STAT_BUSY.  On the
 *      receive side the provider owns the rx cbs (n_rx of them): every
 *      rx_ind must come back with rx_res; while the client holds them
 *      all the provider buffers or drops, and flags UDI_X_BT_RX_DROPPED
 *      on the next rx_ind.
 *   2. HCI credits (Core Vol 2 Part E 4.4: Num_HCI_Command_Packets in
 *      Command Complete/Status, HC_Total_Num_ACL_Data_Packets from
 *      Read_Buffer_Size and Number_Of_Completed_Packets) are end to end
 *      between the host stack and the controller.  The provider does not
 *      count them; the client must.  A tx_ack means "handed to the bus",
 *      not "the controller has buffer room".
 *
 * Ownership (META_CATALOGUE.md 1.10):
 *   op           cb allocated by     buffer                returned by
 *   bind_req     client              -                     bind_ack
 *   unbind_req   client              -                     unbind_ack
 *   ctrl_req     client              -                     ctrl_ack
 *   tx_req       client (its tx      pkt: req -> provider, tx_ack (pkt
 *                windows)            which frees it        NULL)
 *   rx_ind       provider (n_rx,     pkt: ind -> client,   rx_res
 *                its rx window)      which may keep it
 *                                    (sets pkt NULL)
 *   event_ind    provider (one kept  -                     event_res
 *                for GONE)
 * A buffer travels only in the direction that carries data (REVIEW_COMMS
 * X2): tx_ack and rx_res never preserve pkt.
 *
 * Results (META_CATALOGUE.md 1.3): every ack carries its outcome as the
 * udi_status_t parameter.  UDI_OK; NOT_SUPPORTED (an op, packet type or
 * capability the transport lacks); NOT_UNDERSTOOD (a malformed packet or
 * argument); INVALID_STATE (not bound); BUSY (beyond a tx window: a
 * window is the per-type max_req); ABORTED (a RESET flushed it);
 * TERMINATED (unbind); NOT_RESPONDING (the device is gone); HW_PROBLEM
 * (the bus failed it); TIMEOUT.
 *
 * Device gone (META_CATALOGUE.md 1.4): the provider completes every
 * outstanding request with UDI_STAT_NOT_RESPONDING, then sends one
 * event_ind UDI_X_BT_EV_GONE on the event cb it kept from bind time,
 * then answers every later request NOT_RESPONDING until the client
 * unbinds.  (0.90 sent GONE as an rx_ind of type 0.)
 *
 * Unbind (META_CATALOGUE.md 1.5): every tx not yet answered is acked
 * UDI_STAT_TERMINATED; the provider waits for its rx and event cbs, then
 * answers unbind_ack.
 *
 * Power (META_CATALOGUE.md 1.8): system suspend is UDI's udi_devmgmt_req
 * (no meta op).  On SUSPEND the provider fails queued tx with
 * UDI_STAT_ABORTED and keeps its rx and event cbs.  If the controller
 * lost its HCI state across the suspend (USB: it was reset or powered
 * off), the first indication after RESUME is event_ind
 * UDI_X_BT_EV_STATE_LOST and the host stack starts again with HCI_Reset.
 * Wake from a BT keyboard (REVIEW_COMMS B5) will be CTRL_WAKE_EN with
 * UDI_X_BT_CAP_WAKE and UDI_X_INST_WAKE_CAPABLE.
 *
 * Replay (PIECEMEAL_OS_PLAN.md 2.5): nothing is replayed into a
 * restarted provider; a controller restart loses every connection, so
 * the host resets (EV_STATE_LOST).  See udi_x_bt_ret_tbl.
 *
 * No text crosses this channel: HCI packets are bytes (device names in
 * them are UTF-8 per the Core spec, the host stack's business).
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#ifndef _UDI_X_BT_H
#define _UDI_X_BT_H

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

#ifndef UDI_X_BT_VERSION
#error "UDI_X_BT_VERSION must be defined."
#endif
#define UDI_X_BT_VERSION_CURRENT	0x091	/* DRAFT 0.91 */
#if UDI_X_BT_VERSION != UDI_X_BT_VERSION_CURRENT
#error "Unsupported UDI_X_BT_VERSION: this draft header is UDI_X_BT_VERSION_CURRENT only (META_CATALOGUE.md 1.1)."
#endif

#define UDI_X_BT_PROVIDER_OPS_NUM	1
#define UDI_X_BT_CLIENT_OPS_NUM		2

#define UDI_X_BT_BIND_CB_NUM		1
#define UDI_X_BT_CTRL_CB_NUM		2
#define UDI_X_BT_TX_CB_NUM		3
#define UDI_X_BT_RX_CB_NUM		4
#define UDI_X_BT_EVENT_CB_NUM		5

/*
 * Packet types: the UART transport's (H4) packet indicator values, Core
 * Vol 4 Part A 2, so a client that already speaks H4 maps them 1:1.
 */
#define UDI_X_BT_PKT_CMD	0x01	/* host -> controller */
#define UDI_X_BT_PKT_ACL	0x02	/* both ways */
#define UDI_X_BT_PKT_SCO	0x03	/* both ways */
#define UDI_X_BT_PKT_EVT	0x04	/* controller -> host */
#define UDI_X_BT_PKT_ISO	0x05	/* both ways, Core 5.2+ (LE Audio);
					   only with UDI_X_BT_CAP_ISO */

/* the largest packets the formats allow (header + parameters/data) */
#define UDI_X_BT_CMD_MAX	(3 + 255)
#define UDI_X_BT_EVT_MAX	(2 + 255)
#define UDI_X_BT_SCO_MAX	(3 + 255)
#define UDI_X_BT_ACL_MAX	65535	/* bind max_acl is a u16: an ACL
					   packet longer than this (header
					   included) is never sent (B9) */
#define UDI_X_BT_ISO_MAX	(4 + 16383)	/* 14-bit length */

/* ---- bind --------------------------------------------------------------
 * The client sends bind_req with meta_version (every other field 0);
 * the provider answers bind_ack with the transport's description (a
 * meta_version other than UDI_X_BT_VERSION_CURRENT is refused with
 * UDI_STAT_ATTR_MISMATCH).
 */
#define UDI_X_BT_TRANSPORT_VIRTUAL	0
#define UDI_X_BT_TRANSPORT_USB		1	/* Core Vol 4 Part B */
#define UDI_X_BT_TRANSPORT_UART		2	/* Part A (H4) or H5 */
#define UDI_X_BT_TRANSPORT_SDIO		3	/* Part C */

/* caps */
#define UDI_X_BT_CAP_ACL	0x01	/* ACL tx/rx work */
#define UDI_X_BT_CAP_SCO	0x02	/* SCO tx/rx work (USB: isochronous
					   pipes; see UDI_X_BT_CTRL_SCO) */
#define UDI_X_BT_CAP_RESET_DEVICE 0x04	/* UDI_X_BT_CTRL_RESET_DEVICE */
#define UDI_X_BT_CAP_FW_PENDING	0x08	/* the controller runs boot/ROM
					   code a vendor patch would replace;
					   the client may load one with
					   vendor commands (BT_DESIGN.md §6).
					   Goes away if vendor setup moves
					   into the provider (REVIEW_COMMS
					   B3: open decision) */
#define UDI_X_BT_CAP_ISO	0x10	/* ISO tx/rx work (n_tx_iso, max_iso) */
#define UDI_X_BT_CAP_WAKE	0x20	/* UDI_X_BT_CTRL_WAKE_EN (B5) */

/*
 * quirks (bind_ack): what a vendor setup found that the host stack must
 * honour (Linux HCI_QUIRK_*).  Reserved for REVIEW_COMMS B3 (open
 * decision: vendor setup in the provider); 0 in 0.91.
 */
#define UDI_X_BT_Q_INVALID_BDADDR	0x0001	/* public address unusable:
						   set one (CTRL_SET_BDADDR)
						   or use a random address */
#define UDI_X_BT_Q_NON_PERSISTENT_SETUP	0x0002	/* after HCI_Reset or power
						   off, ask CTRL_SETUP again */
#define UDI_X_BT_Q_STRICT_DUP_FILTER	0x0004
#define UDI_X_BT_Q_BROKEN_LE_SCAN	0x0008

typedef struct {
	udi_cb_t	gcb;
	/* the udi_x_* bind header (UDI_X_BIND_HDR_LAYOUT) */
	udi_ubit16_t	meta_version;	/* req: client's; ack: provider's */
	udi_ubit8_t	max_req;	/* ack: ctrl requests accepted at once
					   (tx: the per-type windows) */
	udi_ubit8_t	n_ind;		/* ack: rx + event cbs the provider
					   owns (n_rx + its event cbs) */
	udi_ubit32_t	instance_flags;	/* ack: UDI_X_INST_* */
	udi_ubit8_t	transport;	/* ack: UDI_X_BT_TRANSPORT_* */
	udi_ubit8_t	caps;		/* ack: UDI_X_BT_CAP_* */
	udi_ubit8_t	n_tx_cmd;	/* ack: tx windows (>= 1 for cmd) */
	udi_ubit8_t	n_tx_acl;	/* ack: 0 if no ACL */
	udi_ubit8_t	n_tx_sco;	/* ack: 0 if no SCO */
	udi_ubit8_t	n_tx_iso;	/* ack: 0 if no ISO */
	udi_ubit8_t	n_rx;		/* ack: rx cbs the provider owns */
	udi_ubit8_t	reserved0;
	udi_ubit16_t	max_acl;	/* ack: largest ACL packet (header
					   included) the transport carries
					   either way */
	udi_ubit16_t	max_sco;	/* ack: same for SCO, 0 if none */
	udi_ubit16_t	max_iso;	/* ack: same for ISO, 0 if none */
	udi_ubit16_t	vendor_id;	/* ack: bus ids, 0 if the bus has none */
	udi_ubit16_t	product_id;	/* ack */
	udi_ubit16_t	reserved1;
	udi_ubit32_t	quirks;		/* ack: UDI_X_BT_Q_* */
} udi_x_bt_bind_cb_t;

/* ---- control (client -> provider) -------------------------------------
 * RESET          transport reset: fail every tx not yet on the bus with
 *                UDI_STAT_ABORTED, drop partial packets in both
 *                directions, restart reception.  Says nothing to the
 *                controller (HCI_Reset is a command like any other).
 * RESET_DEVICE   a bus-level reset of the controller (USB: port reset),
 *                then as RESET.  The controller loses all HCI state.
 *                Only with UDI_X_BT_CAP_RESET_DEVICE.
 * SCO            arg = number of SCO/eSCO links and air coding the
 *                client set up (USB: selects the isochronous alternate
 *                setting, Core Vol 4 Part B 2.1.1, with btusb's table:
 *                the choice is the transport's); 0 = none.  Only with
 *                UDI_X_BT_CAP_SCO.
 * Reserved, answered UDI_STAT_NOT_SUPPORTED until specified:
 * SETUP          re-run the vendor setup (B3, Q_NON_PERSISTENT_SETUP)
 * SET_BDADDR     data[0..5]: the public address, LSB first (B3)
 * WAKE_EN        arg 1: let the controller wake the system (B5)
 * DATA_PATH      SCO over PCM/I2S instead of HCI (B8)
 * An op the provider lacks is acked with UDI_STAT_NOT_SUPPORTED.
 */
#define UDI_X_BT_CTRL_RESET		0
#define UDI_X_BT_CTRL_RESET_DEVICE	1
#define UDI_X_BT_CTRL_SCO		2
#define UDI_X_BT_CTRL_SETUP		3
#define UDI_X_BT_CTRL_SET_BDADDR	4
#define UDI_X_BT_CTRL_WAKE_EN		5
#define UDI_X_BT_CTRL_DATA_PATH		6

/* SCO arg (B2) */
#define UDI_X_BT_SCO_LINKS(a)		((a) & 0xFF)	/* 0: none (alt 0) */
#define UDI_X_BT_SCO_16BIT		0x100	/* 16-bit linear PCM samples */
#define UDI_X_BT_SCO_CODING(a)		(((a) >> 12) & 0xF)
#define UDI_X_BT_SCO_CVSD		(0 << 12)
#define UDI_X_BT_SCO_TRANSPARENT	(1 << 12)	/* mSBC, LC3, any */
#define UDI_X_BT_SCO_ULAW		(2 << 12)
#define UDI_X_BT_SCO_ALAW		(3 << 12)
#define UDI_X_BT_SCO_KHZ(a)		(((a) >> 16) & 0xFF)	/* 8, 16, 32;
								   0: 8 */

typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	op;		/* UDI_X_BT_CTRL_*: keep first */
	udi_ubit8_t	reserved[3];
	udi_ubit32_t	arg;
	udi_ubit8_t	data[8];	/* SET_BDADDR */
} udi_x_bt_ctrl_cb_t;

/* ---- transmit (client -> provider) ------------------------------------
 * pkt holds one whole HCI packet of `type' (CMD, ACL, SCO or ISO),
 * header included, at most the type's bind_ack maximum.  The provider
 * owns pkt from tx_req on and frees it; tx_ack comes back with pkt NULL.
 * Packets of one type go out in tx_req order.  Status: UDI_OK (on the
 * bus), UDI_STAT_BUSY (beyond the window), UDI_STAT_NOT_SUPPORTED (a type
 * the transport lacks), UDI_STAT_NOT_UNDERSTOOD (malformed: an unknown
 * type, shorter than its header, longer than the maximum, or its header
 * length disagrees with the buffer), UDI_STAT_INVALID_STATE (not bound),
 * UDI_STAT_ABORTED (RESET), UDI_STAT_TERMINATED (unbind),
 * UDI_STAT_NOT_RESPONDING (the device is gone), UDI_STAT_HW_PROBLEM (the
 * bus failed it).
 */
typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	type;		/* UDI_X_BT_PKT_CMD/ACL/SCO/ISO */
	udi_ubit8_t	reserved[3];
	udi_buf_t	*pkt;
} udi_x_bt_tx_cb_t;

/* ---- receive (provider -> client) -------------------------------------
 * One rx_ind per whole HCI packet (EVT, ACL, SCO or ISO), header
 * included, reassembled from however the bus framed it.  The client may
 * keep pkt (set the field to NULL before rx_res) or leave it for the
 * provider to free.  The provider owns the rx cbs; the client returns
 * each with rx_res.
 *
 * UDI_X_BT_RX_DROPPED: packets were lost before this one (the client
 *   held every rx cb, or the bus lost data).
 * (0x02 was 0.90's RX_GONE; GONE is now event_ind UDI_X_BT_EV_GONE.)
 */
#define UDI_X_BT_RX_DROPPED	0x01

typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	type;		/* UDI_X_BT_PKT_EVT/ACL/SCO/ISO */
	udi_ubit8_t	flags;		/* UDI_X_BT_RX_* */
	udi_ubit8_t	reserved[2];
	udi_x_mono_t	time;		/* when its last byte arrived ({0,0}:
					   unknown, META_CATALOGUE.md 1.6) */
	udi_buf_t	*pkt;
} udi_x_bt_rx_cb_t;

/* ---- events (provider -> client) ---------------------------------------
 * Provider-owned cbs (allocated at bind, counted in n_ind), handed back
 * with event_res.  One is kept for GONE from bind time.
 * GONE         the device went away: the last indication (X6)
 * HW_ERROR     the transport saw the controller fail (arg: provider
 *              code); the controller was reset: EV_STATE_LOST follows
 * STATE_LOST   the controller lost its HCI state (RESUME, a reset the
 *              provider did): the host starts again with HCI_Reset
 * SETUP_DONE   reserved (B3: vendor setup finished, quirks in arg)
 * UDI_X_BT_EVF_DROPPED: events were coalesced before this one.
 */
#define UDI_X_BT_EV_GONE	1
#define UDI_X_BT_EV_HW_ERROR	2
#define UDI_X_BT_EV_STATE_LOST	3
#define UDI_X_BT_EV_SETUP_DONE	4

#define UDI_X_BT_EVF_DROPPED	0x01

typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	event;		/* UDI_X_BT_EV_* */
	udi_ubit8_t	flags;		/* UDI_X_BT_EVF_* */
	udi_ubit8_t	reserved[2];
	udi_ubit32_t	arg;
	udi_x_mono_t	time;		/* when it happened ({0,0}: unknown) */
} udi_x_bt_event_cb_t;

/* ---- operations ------------------------------------------------------ */

typedef void udi_x_bt_bind_req_op_t(udi_x_bt_bind_cb_t *cb);
typedef void udi_x_bt_bind_ack_op_t(udi_x_bt_bind_cb_t *cb,
				    udi_status_t status);
typedef void udi_x_bt_unbind_req_op_t(udi_x_bt_bind_cb_t *cb);
typedef void udi_x_bt_unbind_ack_op_t(udi_x_bt_bind_cb_t *cb);
typedef void udi_x_bt_ctrl_req_op_t(udi_x_bt_ctrl_cb_t *cb);
typedef void udi_x_bt_ctrl_ack_op_t(udi_x_bt_ctrl_cb_t *cb,
				    udi_status_t status);
typedef void udi_x_bt_tx_req_op_t(udi_x_bt_tx_cb_t *cb);
typedef void udi_x_bt_tx_ack_op_t(udi_x_bt_tx_cb_t *cb, udi_status_t status);
typedef void udi_x_bt_rx_ind_op_t(udi_x_bt_rx_cb_t *cb);
typedef void udi_x_bt_rx_res_op_t(udi_x_bt_rx_cb_t *cb);
typedef void udi_x_bt_event_ind_op_t(udi_x_bt_event_cb_t *cb);
typedef void udi_x_bt_event_res_op_t(udi_x_bt_event_cb_t *cb);

udi_x_bt_bind_req_op_t		udi_x_bt_bind_req;
udi_x_bt_bind_ack_op_t		udi_x_bt_bind_ack;
udi_x_bt_unbind_req_op_t	udi_x_bt_unbind_req;
udi_x_bt_unbind_ack_op_t	udi_x_bt_unbind_ack;
udi_x_bt_ctrl_req_op_t		udi_x_bt_ctrl_req;
udi_x_bt_ctrl_ack_op_t		udi_x_bt_ctrl_ack;
udi_x_bt_tx_req_op_t		udi_x_bt_tx_req;
udi_x_bt_tx_ack_op_t		udi_x_bt_tx_ack;
udi_x_bt_rx_ind_op_t		udi_x_bt_rx_ind;
udi_x_bt_rx_res_op_t		udi_x_bt_rx_res;
udi_x_bt_event_ind_op_t		udi_x_bt_event_ind;
udi_x_bt_event_res_op_t		udi_x_bt_event_res;

/* provider (transport driver) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_bt_bind_req_op_t		*bind_req_op;
	udi_x_bt_unbind_req_op_t	*unbind_req_op;
	udi_x_bt_ctrl_req_op_t		*ctrl_req_op;
	udi_x_bt_tx_req_op_t		*tx_req_op;
	udi_x_bt_rx_res_op_t		*rx_res_op;
	udi_x_bt_event_res_op_t		*event_res_op;
} udi_x_bt_provider_ops_t;

/* client (host stack / OS mapper) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_bt_bind_ack_op_t		*bind_ack_op;
	udi_x_bt_unbind_ack_op_t	*unbind_ack_op;
	udi_x_bt_ctrl_ack_op_t		*ctrl_ack_op;
	udi_x_bt_tx_ack_op_t		*tx_ack_op;
	udi_x_bt_rx_ind_op_t		*rx_ind_op;
	udi_x_bt_event_ind_op_t		*event_ind_op;
} udi_x_bt_client_ops_t;

#endif /* _UDI_X_BT_H */
