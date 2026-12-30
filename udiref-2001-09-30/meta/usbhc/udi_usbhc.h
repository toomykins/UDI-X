/*
 * meta/usbhc/udi_usbhc.h -- USB Host Controller Metalanguage (udi_usbhc)
 *
 * DRAFT 0.91 - not stable.  A project extension to UDI 1.01 (not a
 * Project UDI specification); spec: USB_DESIGN.md §4, conventions:
 * META_CATALOGUE.md Part 1.  The name predates the udi_x_* rule; the
 * rename to udi_x_usbhc is open question Q1.
 *
 * Roles:
 *   provider  the host-controller driver (udi_uhci, udi_ehci, udi_xhci):
 *             the parent
 *   client    the USB bus driver (udi_usbd): the child, binds per HC
 *
 * Every operation is asynchronous and carries its own control block.
 * Requests flow client -> provider and complete with the paired ack on
 * the same cb; every ack that reports an outcome takes it as its
 * udi_status_t parameter (USB detail in the cb's `result' field, see
 * UDI_USB_RESULT_STATUS).  Port-change indications flow provider ->
 * client on cbs the provider allocated, and come back with
 * udi_usbhc_event_res.
 *
 * Ownership (META_CATALOGUE.md 1.10):
 *   op            cb alloc / free   buffers                 returned by
 *   bind_req      client (env)      -                       bind_ack
 *   unbind_req    client            -                       unbind_ack
 *   port_req      client            -                       port_ack
 *   ep_req        client            -                       ep_ack
 *   xfer_req      client            data_buf: OUT travels   xfer_ack
 *                                   down only, IN back only;
 *                                   pkt_buf both ways; the
 *                                   client owns both after
 *                                   the ack (the HC may
 *                                   replace an IN buffer)
 *   event_ind     provider (bind)   -                       event_res
 *
 * Draft 0.91 (this round, REVIEW_COMMS.md X1-X9, U3, U9, U10): bind
 * header + limits in the bind cb, a udi_status_t parameter on ep_ack and
 * xfer_ack (the ep cb's status field is gone), client-chosen ep_handle,
 * directional buffer preserve, 32-bit port status with link state,
 * speed and protocol, new port ops (providers may refuse them),
 * EP_CLEAR_TOGGLE renamed EP_RESET with the halt rule, the abort-order
 * rule.  The device-level ops of REVIEW_COMMS U1/U2 are not here yet
 * (USB_DESIGN.md §4.3 has the plan); the xHCI F_SLOTS extension (§4.2)
 * stands in for them.
 *
 * Power (META_CATALOGUE.md 1.8): system suspend arrives as
 * udi_devmgmt_req on each driver's management channel, children (usbd)
 * before parents (the HC).  In 0.91 no USB driver can suspend: each
 * answers PREPARE_TO_SUSPEND / SUSPEND with UDI_STAT_NOT_SUPPORTED, so
 * the MA must keep the bus running (USB_DESIGN.md §4.3, U8).
 * PORT_SUSPEND / PORT_RESUME are defined for the selective-suspend work;
 * an HC that cannot do them answers UDI_STAT_NOT_SUPPORTED.
 *
 * Device gone (META_CATALOGUE.md 1.4): a device that leaves completes
 * its transfers with result NO_DEVICE (status NOT_RESPONDING) or, once
 * the client closes its endpoints, ABORTED.  The HC itself is gone or
 * dead after EV_HC_ERROR, its one GONE indication (the HC keeps one
 * event cb for it from bind time): every outstanding and later request
 * then fails (NO_DEVICE / ERROR, NOT_RESPONDING / HW_PROBLEM) until
 * the client unbinds.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#ifndef _UDI_USBHC_H
#define _UDI_USBHC_H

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

#ifndef UDI_USBHC_VERSION
#error "UDI_USBHC_VERSION must be defined."
#endif
#define UDI_USBHC_VERSION_CURRENT	0x091	/* DRAFT 0.91 */
#if UDI_USBHC_VERSION != UDI_USBHC_VERSION_CURRENT
#error "Unsupported UDI_USBHC_VERSION: this draft header is UDI_USBHC_VERSION_CURRENT only (META_CATALOGUE.md 1.1)."
#endif

/* ops_num roles (udi_meta_info template order) */
#define UDI_USBHC_PROVIDER_OPS_NUM	1
#define UDI_USBHC_CLIENT_OPS_NUM	2

/* cb_num (udi_cb_init_t.meta_cb_num) */
#define UDI_USBHC_BIND_CB_NUM		1
#define UDI_USBHC_PORT_CB_NUM		2
#define UDI_USBHC_EP_CB_NUM		3
#define UDI_USBHC_XFER_CB_NUM		4
#define UDI_USBHC_EVENT_CB_NUM		5

/*
 * ---- values shared by udi_usbhc and udi_usbdi ----------------------------
 * The same block is in udi_usbhc.h and udi_usbdi.h (guarded, so a driver
 * may include both); keep the two copies identical.
 */
#ifndef _UDI_USB_SHARED
#define _UDI_USB_SHARED

/* speeds (also bit numbers of udi_usbhc_bind_cb_t.speeds) */
#define UDI_USB_SPEED_LOW	0
#define UDI_USB_SPEED_FULL	1
#define UDI_USB_SPEED_HIGH	2
#define UDI_USB_SPEED_SUPER	3	/* 5 Gb/s, Gen 1x1 */
#define UDI_USB_SPEED_SUPER_PLUS 4	/* 10 Gb/s, Gen 2x1 */
#define UDI_USB_SPEED_SUPER_PLUS_X2 5	/* 20 Gb/s, Gen 2x2 (no HC yet) */

/* endpoint types (USB 2.0 table 9-13 bmAttributes 1:0) */
#define UDI_USB_EP_CONTROL	0
#define UDI_USB_EP_ISOC		1
#define UDI_USB_EP_BULK		2
#define UDI_USB_EP_INTR		3

/*
 * Transfer results: the USB detail of an outcome, in the cbs' `result'
 * field.  The generic outcome is the udi_status_t parameter of the ack
 * (META_CATALOGUE.md 1.3); UDI_USB_RESULT_STATUS() is the one mapping:
 *
 *   result		status (ack parameter)
 *   OK			UDI_OK
 *   STALL		UDI_USB_STAT_STALL (UDI_STAT_META_SPECIFIC | 1)
 *   TIMEOUT		UDI_STAT_TIMEOUT
 *   BABBLE		UDI_STAT_DATA_OVERRUN
 *   DATABUF		UDI_STAT_HW_PROBLEM
 *   SHORT		UDI_STAT_DATA_UNDERRUN
 *   ABORTED		UDI_STAT_ABORTED (UDI_STAT_TERMINATED when the
 *			channel is being unbound; the env synthesizes
 *			TERMINATED for a dead peer)
 *   NO_DEVICE		UDI_STAT_NOT_RESPONDING
 *   ERROR		UDI_STAT_HW_PROBLEM, or UDI_STAT_NOT_UNDERSTOOD for
 *			a malformed request (bad handle, length above the
 *			bind ack's limits, OUT without data) and
 *			UDI_STAT_NOT_SUPPORTED for an unknown op code
 *   NO_RESOURCES	UDI_STAT_RESOURCE_UNAVAIL
 *   MISSED		UDI_STAT_TIMEOUT (an isochronous start in the past)
 *
 * A client may test either; it must not assume a status the table does
 * not give for a result.
 */
#define UDI_USB_OK		0
#define UDI_USB_STALL		1	/* endpoint halted (or request error) */
#define UDI_USB_TIMEOUT		2	/* no handshake / CRC, retries spent */
#define UDI_USB_BABBLE		3
#define UDI_USB_DATABUF		4	/* HC buffer over/underrun */
#define UDI_USB_SHORT		5	/* short packet and SHORT_OK not set */
#define UDI_USB_ABORTED		6	/* cancelled by an abort */
#define UDI_USB_NO_DEVICE	7	/* port/device gone */
#define UDI_USB_ERROR		8	/* anything else (bad request, HC dead,
					   endpoint halted: see EP_RESET) */
#define UDI_USB_NO_RESOURCES	9	/* HC out of descriptors/DMA memory,
					   or (EP_OPEN) periodic bandwidth */
#define UDI_USB_MISSED		10	/* isoc packet: its (micro)frame
					   passed before it was scheduled */

#define UDI_USB_STAT_STALL	(UDI_STAT_META_SPECIFIC | 1)

#define UDI_USB_RESULT_STATUS(r) \
	((r) == UDI_USB_OK ? UDI_OK : \
	 (r) == UDI_USB_STALL ? UDI_USB_STAT_STALL : \
	 (r) == UDI_USB_TIMEOUT ? UDI_STAT_TIMEOUT : \
	 (r) == UDI_USB_BABBLE ? UDI_STAT_DATA_OVERRUN : \
	 (r) == UDI_USB_SHORT ? UDI_STAT_DATA_UNDERRUN : \
	 (r) == UDI_USB_ABORTED ? UDI_STAT_ABORTED : \
	 (r) == UDI_USB_NO_DEVICE ? UDI_STAT_NOT_RESPONDING : \
	 (r) == UDI_USB_NO_RESOURCES ? UDI_STAT_RESOURCE_UNAVAIL : \
	 (r) == UDI_USB_MISSED ? UDI_STAT_TIMEOUT : \
	 UDI_STAT_HW_PROBLEM)

/*
 * Isochronous packet records (USB_DESIGN.md §4.1).  An isochronous
 * transfer carries, besides its data buffer, a packet buffer (pkt_buf)
 * of n_pkts records of UDI_USB_ISOC_REC bytes, little-endian:
 *   [0..1] length   req: bytes for this packet (IN: room, OUT: data)
 *   [2..3] actual   ack: bytes moved
 *   [4]    result   ack: UDI_USB_OK, _TIMEOUT, _BABBLE, _DATABUF,
 *                   _MISSED, _ABORTED, _ERROR
 *   [5..7] reserved, 0
 * Packet i's data sits at offset sum(length[0..i-1]) of data_buf, IN
 * or OUT (not compacted: an IN packet shorter than its length leaves
 * the rest of its slot undefined).  n_pkts is at most the bind ack's
 * max_isoc_pkts.
 */
#define UDI_USB_ISOC_REC	8

#endif /* _UDI_USB_SHARED */

/* controller kinds */
#define UDI_USBHC_UHCI		1
#define UDI_USBHC_OHCI		2
#define UDI_USBHC_EHCI		3
#define UDI_USBHC_XHCI		4
#define UDI_USBHC_DWC2		5	/* Synopsys DWC2 host (udi_dwc2): an HS HC
					   with one root port and no companion
					   controllers */

/* ---- bind ------------------------------------------------------------- */

/* udi_usbhc_bind_cb_t.hc_flags (0 from UHCI/EHCI) */
#define UDI_USBHC_F_SLOTS	0x01	/* the HC keeps a device slot per
					   device and assigns its USB address:
					   the client sends EP_SET_ADDRESS
					   instead of a SET_ADDRESS request,
					   fills route/root_port in every
					   EP_OPEN and sends EP_HUB for hubs
					   (USB_DESIGN.md §4.2) */

/*
 * bind_req: the client fills meta_version (UDI_USBHC_VERSION) and
 * leaves the rest 0.  bind_ack: the provider's meta_version and every
 * field below; a bind_req with another meta_version is acked
 * UDI_STAT_ATTR_MISMATCH.  Visible size 24 bytes.
 */
typedef struct {
	udi_cb_t	gcb;
	/* bind header (UDI_X_BIND_HDR_LAYOUT) */
	udi_ubit16_t	meta_version;
	udi_ubit8_t	max_req;	/* ack: transfers the HC accepts
					   outstanding (it answers
					   NO_RESOURCES only above that) */
	udi_ubit8_t	n_ind;		/* ack: event cbs the HC may have
					   outstanding (ports + 1) */
	udi_ubit32_t	instance_flags;	/* ack: UDI_X_INST_* */
	/* the controller */
	udi_ubit8_t	hc_type;	/* ack: UDI_USBHC_UHCI ... */
	udi_ubit8_t	n_ports;	/* ack: root hub ports */
	udi_ubit8_t	speeds;		/* ack: 1 << UDI_USB_SPEED_* */
	udi_ubit8_t	hc_flags;	/* ack: UDI_USBHC_F_* */
	/* limits (REVIEW_COMMS X3, U7); an xfer_req above them is acked
	   ERROR / NOT_UNDERSTOOD */
	udi_ubit32_t	max_xfer;	/* ack: largest bulk/interrupt/
					   isochronous transfer, bytes */
	udi_ubit16_t	max_ctrl;	/* ack: largest control data stage */
	udi_ubit16_t	max_isoc_pkts;	/* ack: largest n_pkts */
	udi_ubit16_t	hci_version;	/* ack: HCIVERSION (BCD), 0 = none;
					   for logs */
	udi_ubit8_t	max_devices;	/* ack: devices the HC can address
					   at once (xHCI MaxSlots, else
					   127) */
	udi_ubit8_t	reserved;
} udi_usbhc_bind_cb_t;

/* ---- root hub ports --------------------------------------------------- */

/* udi_usbhc_port_cb_t.op; an HC answers an op it cannot do (and any
   unknown op) with UDI_STAT_NOT_SUPPORTED */
#define UDI_USBHC_PORT_STATUS	0	/* just report */
#define UDI_USBHC_PORT_RESET	1	/* reset (the HC times it), enable;
					   USB 3: hot reset */
#define UDI_USBHC_PORT_DISABLE	2
#define UDI_USBHC_PORT_POWER_ON	3
#define UDI_USBHC_PORT_POWER_OFF 4
#define UDI_USBHC_PORT_CLEAR_CHANGE 5	/* clear the bits given in .change */
#define UDI_USBHC_PORT_RELEASE	6	/* EHCI: hand to companion */
#define UDI_USBHC_PORT_WARM_RESET 7	/* USB 3 warm reset */
#define UDI_USBHC_PORT_SUSPEND	8	/* USB 2: suspend; USB 3: U3 */
#define UDI_USBHC_PORT_RESUME	9	/* the HC times resume signalling */
#define UDI_USBHC_PORT_SET_LINK	10	/* USB 3: arg = UDI_USBHC_LINK_* */
#define UDI_USBHC_PORT_SET_U1U2	11	/* USB 3: arg = U1 | U2 << 8
					   timeouts (LPM) */

/* status / change bits (match USB 2.0 table 11-21/11-22 where possible) */
#define UDI_USBHC_PS_CONNECT	0x00000001
#define UDI_USBHC_PS_ENABLE	0x00000002
#define UDI_USBHC_PS_SUSPEND	0x00000004
#define UDI_USBHC_PS_OVERCURRENT 0x00000008
#define UDI_USBHC_PS_RESET	0x00000010	/* change: reset (USB 3: also
						   warm reset) done */
#define UDI_USBHC_PS_POWER	0x00000100
#define UDI_USBHC_PS_LOW_SPEED	0x00000200
#define UDI_USBHC_PS_HIGH_SPEED	0x00000400
#define UDI_USBHC_PS_OWNER	0x00002000	/* EHCI: owned by a companion */
#define UDI_USBHC_PS_SUPER_SPEED 0x00004000	/* SuperSpeed (or faster)
						   device; LOW/HIGH 0 */
#define UDI_USBHC_PS_SUPER_PLUS	0x00008000	/* SuperSpeedPlus (with
						   SUPER_SPEED) */
/* change bits of USB 3 ports (defined; no HC reports them in 0.91) */
#define UDI_USBHC_PS_LINK_CHANGE 0x00010000	/* PLC */
#define UDI_USBHC_PS_WARM_RESET_CHG 0x00020000	/* WRC */
#define UDI_USBHC_PS_CONFIG_ERR	0x00040000	/* CEC */
#define UDI_USBHC_PS_REMOTE_WAKE 0x00080000	/* resume signalled by the
						   device */

/* udi_usbhc_port_cb_t.link_state: the xHCI PLS values (USB 3 link
   states; a USB 2 port reports U0 = L0, U2 = L1, U3 = L2) */
#define UDI_USBHC_LINK_U0	0
#define UDI_USBHC_LINK_U1	1
#define UDI_USBHC_LINK_U2	2
#define UDI_USBHC_LINK_U3	3	/* suspended */
#define UDI_USBHC_LINK_DISABLED	4
#define UDI_USBHC_LINK_RX_DETECT 5
#define UDI_USBHC_LINK_INACTIVE	6	/* USB 3: needs a warm reset */
#define UDI_USBHC_LINK_POLLING	7
#define UDI_USBHC_LINK_RECOVERY	8
#define UDI_USBHC_LINK_HOT_RESET 9
#define UDI_USBHC_LINK_COMPLIANCE 10
#define UDI_USBHC_LINK_TEST	11
#define UDI_USBHC_LINK_RESUME	15

/* Visible size 16 bytes. */
typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	port;		/* 1 .. n_ports */
	udi_ubit8_t	op;		/* UDI_USBHC_PORT_* */
	udi_ubit8_t	link_state;	/* ack: UDI_USBHC_LINK_* */
	udi_ubit8_t	speed;		/* ack: UDI_USB_SPEED_* of the device
					   (valid with PS_CONNECT) */
	udi_ubit32_t	status;		/* ack: UDI_USBHC_PS_* */
	udi_ubit32_t	change;		/* ack: changed PS_* bits;
					   req CLEAR_CHANGE: bits to clear */
	udi_ubit16_t	arg;		/* req SET_LINK, SET_U1U2 */
	udi_ubit8_t	proto;		/* ack: USB major version of this
					   root port (2 or 3; an xHCI has
					   both kinds), 0 = unknown */
	udi_ubit8_t	reserved;
} udi_usbhc_port_cb_t;

/* ---- endpoints -------------------------------------------------------- */

/*
 * udi_usbhc_ep_cb_t.op.  ep_handle is chosen by the client (REVIEW_COMMS
 * X4): a non-zero ubit32 that no other open endpoint of this channel
 * has.  OPEN refuses 0 or a handle in use with UDI_STAT_NOT_UNDERSTOOD;
 * every other op and every xfer_req names an open endpoint by it, and
 * an unknown handle gets UDI_STAT_INVALID_STATE (ep) or result ERROR
 * (xfer).
 *
 * Abort order (U10): every transfer that EP_CLOSE or EP_ABORT ends is
 * acked (result ABORTED, or NO_DEVICE when the device is gone) before
 * the ep_ack of that op.
 *
 * Halt rule (U9): after an xfer_ack with result STALL, TIMEOUT or BABBLE
 * on a bulk or interrupt endpoint, the client sends EP_RESET (after
 * CLEAR_FEATURE(ENDPOINT_HALT) to the device, for a STALL) before it
 * relies on the endpoint again.  Until then the HC may fail every
 * xfer_req on that endpoint with result ERROR (xHCI's halted ring);
 * the legacy HCs and udi_xhci 0.1 recover the endpoint themselves and
 * do not, which the rule allows.  A control endpoint needs no
 * EP_RESET: the next SETUP clears a STALL.
 */
#define UDI_USBHC_EP_OPEN	0	/* ep_handle: the client's new id */
#define UDI_USBHC_EP_CLOSE	1	/* aborts pending transfers first */
#define UDI_USBHC_EP_ABORT	2	/* all pending -> UDI_USB_ABORTED */
#define UDI_USBHC_EP_RESET	3	/* the HC's endpoint state after a
					   halt: data toggle / sequence to
					   DATA0 (xHCI: Reset Endpoint + Set
					   TR Dequeue, or drop + add) */
/*
 * Device operations of an HC with UDI_USBHC_F_SLOTS (USB_DESIGN.md
 * §4.2; other HCs answer UDI_STAT_NOT_SUPPORTED).  The HC's device slot
 * is created by the EP_OPEN of a device's default pipe at dev_addr 0
 * (route, root_port, speed and tt_* say where it is) and destroyed when
 * the last handle of that device's default pipe is closed.
 */
#define UDI_USBHC_EP_SET_ADDRESS 4	/* ep_handle: the default pipe at
					   address 0; dev_addr: the address
					   the client will use from now on;
					   max_packet: bMaxPacketSize0 in
					   bytes.  The HC addresses the
					   device (its own USB address); the
					   handle stays valid until closed */
#define UDI_USBHC_EP_HUB	5	/* dev_addr is a hub: hub_nports,
					   hub_ttt, tt_flags MULTI */

/* udi_usbhc_ep_cb_t.tt_flags */
#define UDI_USBHC_TT_MULTI	0x01	/* the hub's TTs are per port */

/* ep_ack status: UDI_OK; RESOURCE_UNAVAIL (no memory, no periodic
   bandwidth, no slot); NOT_UNDERSTOOD (bad handle or field);
   NOT_SUPPORTED (unknown op, or one this HC lacks); INVALID_STATE (the
   handle is not open); BUSY (the HC's request queue is full);
   HW_PROBLEM (the HC is dead).  Visible size 28 bytes. */
typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	op;		/* UDI_USBHC_EP_* */
	udi_ubit8_t	dev_addr;	/* 0 .. 127 */
	udi_ubit8_t	ep_addr;	/* bEndpointAddress (bit 7 = IN) */
	udi_ubit8_t	ep_type;	/* UDI_USB_EP_* */
	udi_ubit8_t	speed;		/* UDI_USB_SPEED_* */
	udi_ubit8_t	interval;	/* bInterval (interrupt, isochronous) */
	udi_ubit16_t	max_packet;	/* wMaxPacketSize; for isochronous
					   endpoints bits 12:11 are the
					   extra transactions per
					   microframe (high speed) */
	/*
	 * The transaction translator of a LS/FS device behind a high-speed
	 * hub (EHCI split transactions, USB 2.0 11.14): the address of the
	 * nearest high-speed hub upstream of the device and the number of
	 * that hub's downstream port on the device's path; 0/0 when the
	 * device is high speed or no high-speed hub is above it.  tt_flags
	 * UDI_USBHC_TT_MULTI: that hub runs one TT per port (multi-TT mode,
	 * USB 2.0 11.14.1.3); otherwise its single TT serves every port.
	 */
	udi_ubit8_t	tt_hub;
	udi_ubit8_t	tt_port;
	udi_ubit8_t	tt_flags;	/* UDI_USBHC_TT_* */
	udi_ubit8_t	reserved;
	udi_ubit32_t	ep_handle;	/* the client's id (see above) */
	/*
	 * For UDI_USBHC_F_SLOTS HCs (0 from other clients, ignored by
	 * other HCs).  route: the USB 3 route string (USB 3.2 10.16.2.6:
	 * the hub port of tier n+1 in bits 4n+3..4n, 15 for ports above
	 * 15), 0 for a device on a root port; root_port: the root hub port
	 * its path starts at.
	 */
	udi_ubit32_t	route;
	udi_ubit8_t	root_port;
	/* SuperSpeed endpoint companion descriptor (USB 3.2 9.6.7) */
	udi_ubit8_t	ss_max_burst;	/* bMaxBurst */
	udi_ubit8_t	ss_attr;	/* bmAttributes (isoc Mult: 1:0) */
	udi_ubit8_t	hub_nports;	/* EP_HUB: bNbrPorts */
	udi_ubit16_t	ss_bpi;		/* wBytesPerInterval */
	udi_ubit8_t	hub_ttt;	/* EP_HUB: TT think time, 0-3
					   (wHubCharacteristics 6:5) */
	udi_ubit8_t	reserved3;
} udi_usbhc_ep_cb_t;

/* ---- transfers -------------------------------------------------------- */

/* udi_usbhc_xfer_cb_t.flags */
#define UDI_USBHC_XFER_IN	0x01	/* data stage is device -> host */
#define UDI_USBHC_XFER_SETUP	0x02	/* control: setup[] holds the packet */
#define UDI_USBHC_XFER_SHORT_OK	0x04	/* a short IN is not an error */
#define UDI_USBHC_XFER_ASAP	0x08	/* isoc: start right after the
					   endpoint's previous transfer, or
					   as soon as possible; else at
					   .frame */

/*
 * Isochronous frame numbers (.frame) count microframes modulo 16384, as
 * EHCI's FRINDEX does: (USB frame number << 3) | microframe, on every
 * HC.  Full-speed transfers start on a frame boundary (low 3 bits 0).
 */
#define UDI_USBHC_FRAME_MASK	0x3FFF

/*
 * Buffer direction (REVIEW_COMMS X2): data_buf travels with the xfer_req
 * only when the data stage is OUT (flags & UDI_USBHC_XFER_IN clear) and
 * with the xfer_ack only when it is IN; an IN request carries the
 * buffer's size, not its bytes.  For a bulk/interrupt endpoint the
 * client sets XFER_IN to match bEndpointAddress bit 7.  pkt_buf travels
 * both ways.  The client owns both buffers again after the ack.
 * xfer_ack status: UDI_USB_RESULT_STATUS(result), see the table above.
 * Visible size 56 bytes (LP64).
 */
typedef struct {
	udi_cb_t	gcb;
	udi_ubit32_t	ep_handle;
	udi_ubit8_t	flags;		/* UDI_USBHC_XFER_* */
	udi_ubit8_t	result;		/* ack: UDI_USB_* */
	udi_ubit16_t	reserved;
	udi_ubit8_t	setup[8];	/* control only */
	udi_buf_t	*data_buf;	/* OUT: the data; IN: may be NULL or
					   any buffer: the HC writes [0,actual)
					   and may replace it */
	udi_ubit32_t	length;		/* requested data stage length, at
					   most max_xfer (max_ctrl for a
					   control transfer) */
	udi_ubit32_t	actual;		/* ack: bytes moved */
	udi_ubit32_t	timeout_ms;	/* 0 = none (interrupt polling);
					   isochronous: ignored */
	/* isochronous only (NULL / 0 for the other types) */
	udi_buf_t	*pkt_buf;	/* n_pkts UDI_USB_ISOC_REC records;
					   the HC writes actual/result and
					   may replace the buffer */
	udi_ubit32_t	frame;		/* req: start frame unless ASAP;
					   ack: frame of packet 0 */
	udi_ubit16_t	n_pkts;		/* packets, one per service
					   interval of the endpoint, at most
					   max_isoc_pkts */
	udi_ubit16_t	reserved2;
} udi_usbhc_xfer_cb_t;

/* offset of udi_usbhc_xfer_cb_t.flags in the visible part (the
   preserve tests of the data_buf layouts) */
#define UDI_USBHC_XFER_FLAGS_OFF	4

/* ---- events (provider -> client) -------------------------------------- */

/* udi_usbhc_event_cb_t.event */
#define UDI_USBHC_EV_PORT_CHANGE 1	/* .port has change bits set */
#define UDI_USBHC_EV_HC_ERROR	2	/* the HC stopped (host system error,
					   or gone): the GONE indication */

/* Visible size 4 bytes. */
typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	event;
	udi_ubit8_t	port;
	udi_ubit16_t	reserved;
} udi_usbhc_event_cb_t;

/* ---- operations ------------------------------------------------------- */

typedef void udi_usbhc_bind_req_op_t(udi_usbhc_bind_cb_t *cb);
typedef void udi_usbhc_bind_ack_op_t(udi_usbhc_bind_cb_t *cb,
				     udi_status_t status);
typedef void udi_usbhc_unbind_req_op_t(udi_usbhc_bind_cb_t *cb);
typedef void udi_usbhc_unbind_ack_op_t(udi_usbhc_bind_cb_t *cb);
typedef void udi_usbhc_port_req_op_t(udi_usbhc_port_cb_t *cb);
typedef void udi_usbhc_port_ack_op_t(udi_usbhc_port_cb_t *cb,
				     udi_status_t status);
typedef void udi_usbhc_ep_req_op_t(udi_usbhc_ep_cb_t *cb);
typedef void udi_usbhc_ep_ack_op_t(udi_usbhc_ep_cb_t *cb,
				   udi_status_t status);
typedef void udi_usbhc_xfer_req_op_t(udi_usbhc_xfer_cb_t *cb);
typedef void udi_usbhc_xfer_ack_op_t(udi_usbhc_xfer_cb_t *cb,
				     udi_status_t status);
typedef void udi_usbhc_event_ind_op_t(udi_usbhc_event_cb_t *cb);
typedef void udi_usbhc_event_res_op_t(udi_usbhc_event_cb_t *cb);

udi_usbhc_bind_req_op_t		udi_usbhc_bind_req;
udi_usbhc_bind_ack_op_t		udi_usbhc_bind_ack;
udi_usbhc_unbind_req_op_t	udi_usbhc_unbind_req;
udi_usbhc_unbind_ack_op_t	udi_usbhc_unbind_ack;
udi_usbhc_port_req_op_t		udi_usbhc_port_req;
udi_usbhc_port_ack_op_t		udi_usbhc_port_ack;
udi_usbhc_ep_req_op_t		udi_usbhc_ep_req;
udi_usbhc_ep_ack_op_t		udi_usbhc_ep_ack;
udi_usbhc_xfer_req_op_t		udi_usbhc_xfer_req;
udi_usbhc_xfer_ack_op_t		udi_usbhc_xfer_ack;
udi_usbhc_event_ind_op_t	udi_usbhc_event_ind;
udi_usbhc_event_res_op_t	udi_usbhc_event_res;

/* provider (HC driver) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_usbhc_bind_req_op_t		*bind_req_op;
	udi_usbhc_unbind_req_op_t	*unbind_req_op;
	udi_usbhc_port_req_op_t		*port_req_op;
	udi_usbhc_ep_req_op_t		*ep_req_op;
	udi_usbhc_xfer_req_op_t		*xfer_req_op;
	udi_usbhc_event_res_op_t	*event_res_op;
} udi_usbhc_provider_ops_t;

/* client (bus driver) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_usbhc_bind_ack_op_t		*bind_ack_op;
	udi_usbhc_unbind_ack_op_t	*unbind_ack_op;
	udi_usbhc_port_ack_op_t		*port_ack_op;
	udi_usbhc_ep_ack_op_t		*ep_ack_op;
	udi_usbhc_xfer_ack_op_t		*xfer_ack_op;
	udi_usbhc_event_ind_op_t	*event_ind_op;
} udi_usbhc_client_ops_t;

#endif /* _UDI_USBHC_H */
