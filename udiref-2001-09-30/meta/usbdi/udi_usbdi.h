/*
 * meta/usbdi/udi_usbdi.h -- USB Client Metalanguage (udi_usbdi)
 *
 * DRAFT 0.91 - not stable.  A project extension to UDI 1.01 (not a
 * Project UDI specification); spec: USB_DESIGN.md §5, conventions:
 * META_CATALOGUE.md Part 1.  Its shape follows the OpenUSBDI 0.9 draft
 * (bind per interface, pipes opened per interface, transfer cbs, async
 * events); that draft is used as a design reference only and no text
 * of it is reproduced here.  The name predates the udi_x_* rule; the
 * rename to udi_x_usbdi is open question Q1.
 *
 * Roles:
 *   provider  the USB bus driver (udi_usbd): the parent
 *   client    a class driver bound to one USB interface: the child
 *
 * Results: every ack takes a udi_status_t parameter (the generic
 * outcome); the USB detail stays in the cb's `result' field (UDI_USB_*,
 * mapped by UDI_USB_RESULT_STATUS, below).
 *
 * Ownership (META_CATALOGUE.md 1.10):
 *   op            cb alloc / free   buffers                 returned by
 *   bind_req      client (env)      desc_buf: ack only;     bind_ack
 *                                   the client owns and
 *                                   frees it after the ack
 *   unbind_req    client            -                       unbind_ack
 *   intfc_req     client            -                       intfc_ack
 *   xfer_req      client            data_buf: OUT travels   xfer_ack
 *                                   down only, IN back only;
 *                                   pkt_buf both ways; the
 *                                   client owns both after
 *                                   the ack
 *   pipe_req      client            -                       pipe_ack
 *   event_ind     provider (bind)   -                       event_res
 *
 * Draft 0.91 (this round, REVIEW_COMMS.md X1-X9): bind header and
 * limits (max_xfer, max_ctrl, max_isoc_pkts) in the bind cb; a
 * udi_status_t parameter on intfc_ack, xfer_ack and pipe_ack;
 * directional buffer preserve; the event cb without its byte array;
 * the GONE rule for EV_DETACHED.  Function children spanning interfaces
 * (U12), selective suspend / remote wakeup (U14) and an endpoint list
 * (U16) are open (USB_DESIGN.md §5.2).
 *
 * Device gone (META_CATALOGUE.md 1.4, REVIEW_COMMS X6): when the device
 * leaves, the provider first completes every outstanding request of the
 * client (queued and in-flight transfers, interface and pipe requests)
 * with status UDI_STAT_NOT_RESPONDING (result NO_DEVICE), then sends
 * EV_DETACHED, the one final indication, on the event cb it keeps for
 * it from bind time.  Every later request is acked NOT_RESPONDING at
 * once; the client waits for its unbind.
 *
 * Power (META_CATALOGUE.md 1.8): system suspend is udi_devmgmt_req to
 * the class driver, then to udi_usbd.  In 0.91 udi_usbd answers
 * PREPARE_TO_SUSPEND / SUSPEND with UDI_STAT_NOT_SUPPORTED (no USB
 * driver can suspend yet); a class driver may quiesce on SUSPEND but
 * gets no RESUMED event.  Runtime suspend and remote wakeup: U14, open.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#ifndef _UDI_USBDI_H
#define _UDI_USBDI_H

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

#ifndef UDI_USBDI_VERSION
#error "UDI_USBDI_VERSION must be defined."
#endif
#define UDI_USBDI_VERSION_CURRENT	0x091	/* DRAFT 0.91 */
#if UDI_USBDI_VERSION != UDI_USBDI_VERSION_CURRENT
#error "Unsupported UDI_USBDI_VERSION: this draft header is UDI_USBDI_VERSION_CURRENT only (META_CATALOGUE.md 1.1)."
#endif

#define UDI_USBDI_PROVIDER_OPS_NUM	1
#define UDI_USBDI_CLIENT_OPS_NUM	2

#define UDI_USBDI_BIND_CB_NUM		1
#define UDI_USBDI_INTFC_CB_NUM		2
#define UDI_USBDI_XFER_CB_NUM		3
#define UDI_USBDI_PIPE_CB_NUM		4
#define UDI_USBDI_EVENT_CB_NUM		5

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

/* ---- bind --------------------------------------------------------------
 * bind_req: the client fills meta_version (UDI_USBDI_VERSION), the rest
 * 0; a bind_req with another meta_version is acked
 * UDI_STAT_ATTR_MISMATCH.  bind_ack hands the client its descriptors in
 * desc_buf:
 *   [0, 18)          the device descriptor
 *   [18, 18 + wTotalLength)  the active configuration descriptor with all
 *                    its interface/endpoint/class descriptors
 * (at most 18 + 65535 bytes).  The client owns desc_buf after the ack
 * (free it when done).  Visible size 32 bytes (LP64).
 */
typedef struct {
	udi_cb_t	gcb;
	/* bind header (UDI_X_BIND_HDR_LAYOUT) */
	udi_ubit16_t	meta_version;
	udi_ubit8_t	max_req;	/* ack: transfers the bus driver
					   queues for its children before it
					   answers NO_RESOURCES */
	udi_ubit8_t	n_ind;		/* ack: 1 (the DETACHED event cb) */
	udi_ubit32_t	instance_flags;	/* ack: UDI_X_INST_REMOVABLE */
	udi_ubit8_t	speed;		/* ack: UDI_USB_SPEED_* */
	udi_ubit8_t	intfc_num;	/* ack: bInterfaceNumber */
	udi_ubit8_t	alt_setting;	/* ack: current alternate setting */
	udi_ubit8_t	address;	/* ack: USB device address (logs) */
	udi_ubit32_t	max_xfer;	/* ack: largest bulk/interrupt/isoc
					   transfer (the HC's), bytes */
	udi_ubit16_t	max_ctrl;	/* ack: largest control data stage */
	udi_ubit16_t	max_isoc_pkts;	/* ack: largest n_pkts */
	udi_ubit32_t	reserved;
	udi_buf_t	*desc_buf;	/* ack */
} udi_usbdi_bind_cb_t;

/* ---- interface ------------------------------------------------------- */

/* an unknown op: status UDI_STAT_NOT_SUPPORTED, result ERROR */
#define UDI_USBDI_INTFC_OPEN	0	/* open every endpoint of the alt */
#define UDI_USBDI_INTFC_CLOSE	1	/* abort and close them */
#define UDI_USBDI_INTFC_SET_ALT	2	/* SET_INTERFACE(alt), reopen */
#define UDI_USBDI_INTFC_SELECT_ALT 3	/* pick the alt by bandwidth, then
					   as SET_ALT */
#define UDI_USBDI_INTFC_CLAIM	4	/* take interface
					   intfc_num of the same device */

/* flags */
#define UDI_USBDI_INTFC_F_OTHER	0x01	/* the op is for the
					   claimed interface intfc_num */

/*
 * SET_ALT is the primitive: it closes the interface's pipes (pending
 * transfers ABORTED), opens the endpoints of alt_setting at the host
 * controller (which reserves periodic bandwidth; it may answer
 * NO_RESOURCES), and only then sends SET_INTERFACE to the device; the
 * new pipes are open at the ack.  On failure the device stays in its
 * old alternate setting with no pipe open (INTFC_OPEN reopens them).
 *
 * SELECT_ALT (USB_DESIGN.md §5.1) is a convenience (REVIEW_COMMS U15):
 * `bandwidth' is the payload the client needs per service interval of
 * its isochronous endpoint (for UVC, dwMaxPayloadTransferSize).  The
 * bus driver picks the alternate setting whose isochronous endpoint
 * offers the minimal sufficient payload, i.e. the smallest
 * (wMaxPacketSize x (1 + extra transactions)) >= bandwidth; bandwidth 0
 * picks alt 0.  The ack reports the choice in alt_setting and its
 * payload in bandwidth; NO_RESOURCES if no alternate setting is big
 * enough or the host controller refused it.  A client whose rule is
 * different (Bluetooth SCO: alt N for N links) uses SET_ALT.
 *
 * CLAIM (USB_DESIGN.md §5.2; from cloud/usb-net, added to 0.91 in
 * integration round 2).  INTERIM: it is replaced by function children
 * when REVIEW_COMMS U12 is designed, and kept until then (user decision,
 * 2026-12-15).  A function made of several interfaces (CDC: a
 * communications interface and a data interface tied by a Union
 * descriptor; RNDIS) is driven by one client
 * bound to its first interface.  CLAIM takes interface intfc_num of the
 * same device and configuration for this client: no driver may be bound
 * to it (its bind is refused from then on) and nobody else may have
 * claimed it; ERROR otherwise.  After it, OPEN, CLOSE, SET_ALT and
 * SELECT_ALT with UDI_USBDI_INTFC_F_OTHER in flags act on intfc_num
 * instead of the bound interface (ERROR if it is not claimed by this
 * client).  The claimed interface's pipes are used through xfer and
 * pipe requests by ep_addr like the client's own (endpoint addresses
 * are unique within a configuration).  The claim ends when the client
 * unbinds; it should CLOSE the claimed interface before.  Old clients
 * leave flags 0 (zeroed cbs) and never see the difference.
 * Visible size 10 bytes.
 */
typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	op;		/* UDI_USBDI_INTFC_* */
	udi_ubit8_t	alt_setting;	/* SET_ALT; ack of SELECT_ALT */
	udi_ubit8_t	result;		/* ack: UDI_USB_* */
	udi_ubit8_t	flags;		/* UDI_USBDI_INTFC_F_* (was reserved) */
	udi_ubit32_t	bandwidth;	/* SELECT_ALT: bytes per interval */
	/* appended for CLAIM (USB_DESIGN.md §5.2) */
	udi_ubit8_t	intfc_num;	/* CLAIM, F_OTHER: bInterfaceNumber */
	udi_ubit8_t	reserved2;
} udi_usbdi_intfc_cb_t;

/* ---- transfers ------------------------------------------------------- */

#define UDI_USBDI_XFER_IN	0x01	/* data stage device -> host; set it
					   for every IN endpoint too: it
					   decides which way data_buf
					   travels (X2) */
#define UDI_USBDI_XFER_SETUP	0x02	/* control: setup[] is valid */
#define UDI_USBDI_XFER_SHORT_OK	0x04
#define UDI_USBDI_XFER_ASAP	0x08	/* isoc: as UDI_USBHC_XFER_ASAP */

/*
 * Isochronous transfers go to an open isochronous pipe with pkt_buf,
 * frame and n_pkts as in udi_usbhc_xfer_cb_t (packet records, frame
 * numbers in microframes modulo 16384).  length is the sum of the
 * records' lengths.  result is UDI_USB_OK unless the whole transfer
 * failed (ABORTED, NO_DEVICE, ERROR, NO_RESOURCES); per-packet errors
 * are in the records.
 *
 * Buffer direction (REVIEW_COMMS X2): data_buf travels with the
 * request only when XFER_IN is clear (OUT) and with the ack only when
 * it is set (IN).  pkt_buf travels both ways.  length is at most the
 * bind ack's max_xfer (max_ctrl on the default pipe), n_pkts at most
 * max_isoc_pkts.  Halt rule: after STALL, TIMEOUT or BABBLE on a bulk
 * or interrupt pipe the client sends PIPE_CLEAR_HALT before it relies
 * on the pipe again (USB_DESIGN.md §4, EP_RESET).
 * Visible size 48 bytes (LP64).
 */
typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	ep_addr;	/* 0 = default control pipe, else
					   bEndpointAddress of an open pipe */
	udi_ubit8_t	flags;		/* UDI_USBDI_XFER_* */
	udi_ubit8_t	result;		/* ack: UDI_USB_* */
	udi_ubit8_t	reserved;
	udi_ubit8_t	setup[8];
	udi_buf_t	*data_buf;	/* as udi_usbhc_xfer_cb_t.data_buf */
	udi_ubit32_t	length;
	udi_ubit32_t	actual;		/* ack */
	udi_ubit32_t	timeout_ms;	/* 0 = none */
	/* isochronous only (NULL / 0 for the other types) */
	udi_buf_t	*pkt_buf;
	udi_ubit32_t	frame;
	udi_ubit16_t	n_pkts;
	udi_ubit16_t	reserved2;
} udi_usbdi_xfer_cb_t;

/* offset of udi_usbdi_xfer_cb_t.flags in the visible part */
#define UDI_USBDI_XFER_FLAGS_OFF	1

/* ---- pipe / device control ------------------------------------------- */

/* an unknown op: status UDI_STAT_NOT_SUPPORTED, result ERROR */
#define UDI_USBDI_PIPE_ABORT	  0	/* pending on ep_addr -> ABORTED,
					   all acked before the pipe_ack */
#define UDI_USBDI_PIPE_CLEAR_HALT 1	/* CLEAR_FEATURE(ENDPOINT_HALT) and
					   EP_RESET at the HC */
#define UDI_USBDI_PIPE_RESET_DEVICE 2	/* port reset, re-address, restore
					   config (ep_addr ignored) */

/* Visible size 4 bytes. */
typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	op;		/* UDI_USBDI_PIPE_* */
	udi_ubit8_t	ep_addr;
	udi_ubit8_t	result;		/* ack: UDI_USB_* */
	udi_ubit8_t	reserved;
} udi_usbdi_pipe_cb_t;

/* ---- events (provider -> client) ------------------------------------- */

#define UDI_USBDI_EV_DETACHED	1	/* GONE: the device left; sent after
					   every outstanding request was
					   acked NOT_RESPONDING */

/* Visible size 4 bytes. */
typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	event;
	udi_ubit8_t	flags;		/* 0 (reserved for EV_RESUMED's
					   STATE_LOST, U14) */
	udi_ubit16_t	reserved;
} udi_usbdi_event_cb_t;

/* ---- operations ------------------------------------------------------ */

typedef void udi_usbdi_bind_req_op_t(udi_usbdi_bind_cb_t *cb);
typedef void udi_usbdi_bind_ack_op_t(udi_usbdi_bind_cb_t *cb,
				     udi_status_t status);
typedef void udi_usbdi_unbind_req_op_t(udi_usbdi_bind_cb_t *cb);
typedef void udi_usbdi_unbind_ack_op_t(udi_usbdi_bind_cb_t *cb);
typedef void udi_usbdi_intfc_req_op_t(udi_usbdi_intfc_cb_t *cb);
typedef void udi_usbdi_intfc_ack_op_t(udi_usbdi_intfc_cb_t *cb,
				      udi_status_t status);
typedef void udi_usbdi_xfer_req_op_t(udi_usbdi_xfer_cb_t *cb);
typedef void udi_usbdi_xfer_ack_op_t(udi_usbdi_xfer_cb_t *cb,
				     udi_status_t status);
typedef void udi_usbdi_pipe_req_op_t(udi_usbdi_pipe_cb_t *cb);
typedef void udi_usbdi_pipe_ack_op_t(udi_usbdi_pipe_cb_t *cb,
				     udi_status_t status);
typedef void udi_usbdi_event_ind_op_t(udi_usbdi_event_cb_t *cb);
typedef void udi_usbdi_event_res_op_t(udi_usbdi_event_cb_t *cb);

udi_usbdi_bind_req_op_t		udi_usbdi_bind_req;
udi_usbdi_bind_ack_op_t		udi_usbdi_bind_ack;
udi_usbdi_unbind_req_op_t	udi_usbdi_unbind_req;
udi_usbdi_unbind_ack_op_t	udi_usbdi_unbind_ack;
udi_usbdi_intfc_req_op_t	udi_usbdi_intfc_req;
udi_usbdi_intfc_ack_op_t	udi_usbdi_intfc_ack;
udi_usbdi_xfer_req_op_t		udi_usbdi_xfer_req;
udi_usbdi_xfer_ack_op_t		udi_usbdi_xfer_ack;
udi_usbdi_pipe_req_op_t		udi_usbdi_pipe_req;
udi_usbdi_pipe_ack_op_t		udi_usbdi_pipe_ack;
udi_usbdi_event_ind_op_t	udi_usbdi_event_ind;
udi_usbdi_event_res_op_t	udi_usbdi_event_res;

/* provider (bus driver) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_usbdi_bind_req_op_t		*bind_req_op;
	udi_usbdi_unbind_req_op_t	*unbind_req_op;
	udi_usbdi_intfc_req_op_t	*intfc_req_op;
	udi_usbdi_xfer_req_op_t		*xfer_req_op;
	udi_usbdi_pipe_req_op_t		*pipe_req_op;
	udi_usbdi_event_res_op_t	*event_res_op;
} udi_usbdi_provider_ops_t;

/* client (class driver) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_usbdi_bind_ack_op_t		*bind_ack_op;
	udi_usbdi_unbind_ack_op_t	*unbind_ack_op;
	udi_usbdi_intfc_ack_op_t	*intfc_ack_op;
	udi_usbdi_xfer_ack_op_t		*xfer_ack_op;
	udi_usbdi_pipe_ack_op_t		*pipe_ack_op;
	udi_usbdi_event_ind_op_t	*event_ind_op;
} udi_usbdi_client_ops_t;

#endif /* _UDI_USBDI_H */
