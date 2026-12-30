/*
 * meta/ec/udi_x_ec.h -- ACPI Embedded Controller Metalanguage (udi_x_ec)
 * DRAFT 0.91 (META_CATALOGUE.md Part 1): layouts may change between
 * minors until 1.00.  This is the ACPI EC interface (ACPI 6.x ch. 12,
 * PNP0C09) only; whether to rename it udi_x_acpiec and keep udi_x_ec for
 * message-based ECs (ChromeOS EC, Surface SAM, Arm laptop ECs) is open
 * decision D7 (REVIEW_SMALL E3).
 *
 * An extension to UDI 1.01 for this project (not a Project UDI
 * specification; UDI 1.01 has no EC or ACPI class).  See DRIVER_SPLIT.md,
 * "Extending UDI", and EC_DESIGN.md for the protocol and the ownership
 * rules this interface enforces.
 *
 * Roles:
 *   provider  the EC transport driver (drivers/udi_ec): the parent.  It
 *             owns the EC's two ports (ACPI 12.2: data and
 *             command/status) and runs the byte protocol.
 *   client    an OS component that needs EC bytes: an AML interpreter's
 *             EmbeddedControl OperationRegion handler, a board layer
 *             (EC_DESIGN.md, "board layer"), or a test mapper.  It is the child; it initiates the bind.
 *
 * What crosses the channel is the EC's 256-byte register space (byte
 * addresses 0x00-0xFF) and its query events (QR_EC numbers 1-255).  The
 * MEANING of any register or event is the board's (from its DSDT), never
 * the provider's.
 *
 * Ownership (EC_DESIGN.md).  Exactly one agent may drive the EC ports.
 * The provider reports who that is in every bind_ack, policy_ack and
 * state event:
 *   UDI_X_EC_OWNER_FIRMWARE  SCI_EN = 0 (ACPI legacy mode): the
 *            firmware's SMM handler owns the EC (and with it the fan and
 *            thermal control).  The provider touches neither EC port;
 *            every io_req fails UDI_X_EC_STAT_FIRMWARE_OWNS, unless the
 *            client set UDI_X_EC_POL_FORCE_READ, and then reads only (no
 *            burst, no writes, no event queries).
 *   UDI_X_EC_OWNER_OS        SCI_EN = 1: the OS owns the EC.  Reads are
 *            allowed; writes need UDI_X_EC_POL_WRITE, event queries
 *            UDI_X_EC_POL_EVENTS.
 * The provider never switches the machine into ACPI mode (never writes
 * SMI_CMD or PM1_CNT): that is an OS decision that also hands fan and
 * thermal control to the OS, so it belongs to whoever also runs the
 * thermal policy.  owner_src (bind) names where `owner` comes from;
 * today only SCI_EN (REVIEW_SMALL E4: ALWAYS_OS for hardware-reduced
 * ACPI and PARENT for an ACPI component that tells the provider are
 * reserved).
 *
 * The ACPI Global Lock (REVIEW_SMALL E1).  When _GLK is 1 the firmware
 * (SMM) may drive the EC too, and every EC transaction (one RD_EC,
 * WR_EC or QR_EC) must run under the Global Lock.  The client, which
 * evaluated _GLK, says so in bind_req (glk = 1).  The lock belongs to
 * the ACPI component that owns the FACS; until a lock service exists for
 * the provider (UDI_X_EC_GLK_PROVIDER, reserved: a parent op pair
 * glock_req/glock_rel taken around each byte transaction), the provider
 * answers UDI_X_EC_GLK_CLIENT: it runs NO autonomous QR_EC; on SCI_EVT
 * it sends an event_ind of kind SCI_EVT and the client, holding the
 * lock, runs the query itself as an io_req op QUERY.  The client must
 * hold the lock only around one io_req, never across a batch.  With
 * glk = 0 (UDI_X_EC_GLK_NONE) the provider queries on its own as before.
 *
 * Raw commands (REVIEW_SMALL E2): op CMD sends a command byte other than
 * RD/WR/BE/BD/QR_EC, `count` data bytes, and reads `rcount` bytes back,
 * with the IBF/OBF handshake (an AML interpreter's SystemIO handler for
 * ports 0x62/0x66 turns the firmware's raw-port helpers, e.g. the 901's
 * vendor command 0xE1, into this; it must never map those ports itself).
 * Needs UDI_X_EC_POL_RAW and the OS as owner.
 *
 * Power (META_CATALOGUE.md 1.8, REVIEW_SMALL E7): the provider sets
 * UDI_X_INST_SUSPEND_LATE (suspend after its clients, resume before:
 * firmware writes EC flags on the way down and up).  On
 * UDI_DMGMT_SUSPEND it finishes the io in flight, stops polling and
 * querying, and holds requests; on RESUME it re-reads SCI_EN and sends
 * an OWNER event flagged STATE_LOST (the firmware may have re-owned the
 * EC; the client re-sends its policy if the ack shows it was dropped).
 *
 * Status (META_CATALOGUE.md 1.3) below; an unknown op is
 * NOT_SUPPORTED, a malformed request NOT_UNDERSTOOD.
 *
 * Ownership of cbs (META_CATALOGUE.md 1.10):
 *   op            cb      allocated by  returned by   buffers
 *   bind_req      bind    client (env)  bind_ack      -
 *   unbind_req    bind    client        unbind_ack    -
 *   io_req        io      client        io_ack        data[] inline
 *   policy_req    policy  client        policy_ack    -
 *   event_ind     event   provider      event_res     -
 *     (n_ind event cbs, allocated at bind, freed by the provider at
 *      unbind once all are back)
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#ifndef _UDI_X_EC_H
#define _UDI_X_EC_H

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

#ifndef UDI_X_EC_VERSION
#error "UDI_X_EC_VERSION must be defined."
#endif
#define UDI_X_EC_VERSION_CURRENT	0x091	/* DRAFT 0.91 */
#if UDI_X_EC_VERSION != UDI_X_EC_VERSION_CURRENT
#error "Unsupported UDI_X_EC_VERSION: this draft header is UDI_X_EC_VERSION_CURRENT only (META_CATALOGUE.md 1.1)."
#endif

#define UDI_X_EC_PROVIDER_OPS_NUM	1
#define UDI_X_EC_CLIENT_OPS_NUM		2

#define UDI_X_EC_BIND_CB_NUM		1
#define UDI_X_EC_IO_CB_NUM		2
#define UDI_X_EC_POLICY_CB_NUM		3
#define UDI_X_EC_EVENT_CB_NUM		4

/* ---- status codes (besides UDI_OK and the generic ones) --------------- *
 *   UDI_X_EC_STAT_FIRMWARE_OWNS  SCI_EN = 0 and the request is not a
 *                                forced read: nothing was touched
 *   UDI_X_EC_STAT_POLICY         a write, burst, query or raw command
 *                                the policy does not allow: nothing was
 *                                touched
 *   UDI_STAT_TIMEOUT             the EC did not drain IBF or fill OBF in
 *                                time; `done` says how far it got
 *   UDI_STAT_HW_PROBLEM          BE_EC not acknowledged with 0x90
 *   UDI_STAT_NOT_SUPPORTED       unknown op
 *   UDI_STAT_NOT_UNDERSTOOD      count 0 or > UDI_X_EC_MAX_IO, addr +
 *                                count beyond 0xFF, unknown flags, a CMD
 *                                with a standard command byte
 *   UDI_STAT_BUSY                more than max_req io_reqs outstanding
 *   UDI_STAT_INVALID_STATE       policy_req while unbinding
 *   UDI_STAT_TERMINATED          the client or the provider is unbinding
 */
#define UDI_X_EC_STAT_FIRMWARE_OWNS	(1 | UDI_STAT_META_SPECIFIC)
#define UDI_X_EC_STAT_POLICY		(2 | UDI_STAT_META_SPECIFIC)

/* ---- owner (bind_ack, policy_ack, io_ack, event_ind) -------------------- */
#define UDI_X_EC_OWNER_FIRMWARE		0	/* SCI_EN = 0: SMM owns it */
#define UDI_X_EC_OWNER_OS		1	/* SCI_EN = 1 */

/* owner_src (bind): where `owner` comes from */
#define UDI_X_EC_OWNER_SRC_SCI_EN	0	/* PM1a_CNT.SCI_EN (today) */
#define UDI_X_EC_OWNER_SRC_ALWAYS_OS	1	/* reserved: HW-reduced ACPI,
						   no SMM */
#define UDI_X_EC_OWNER_SRC_PARENT	2	/* reserved: told by the ACPI
						   component */

/* glk (bind) */
#define UDI_X_EC_GLK_NONE		0	/* ack: no lock needed; the
						   provider queries on its
						   own */
#define UDI_X_EC_GLK_PROVIDER		1	/* ack: reserved: the provider
						   takes the lock per
						   transaction */
#define UDI_X_EC_GLK_CLIENT		2	/* ack: the client runs queries
						   (op QUERY) under the lock;
						   SCI_EVT events */

/* ---- capabilities (bind_ack) -------------------------------------------- */
#define UDI_X_EC_CAP_INTR	0x01	/* the EC's SCI (GPE) is attached;
					   otherwise the provider polls */
#define UDI_X_EC_CAP_BURST	0x02	/* BE_EC/BD_EC supported */
#define UDI_X_EC_CAP_EVENTS	0x04	/* QR_EC supported */
#define UDI_X_EC_CAP_WRITE	0x08	/* built with WR_EC support (the
					   policy must still allow it) */
#define UDI_X_EC_CAP_RAW	0x10	/* op CMD supported */

/* ---- policy (policy_req / policy_ack; the bind_ack reports it too) ------ *
 * Everything is off at bind: the provider starts read-only, and refuses
 * even reads while the firmware owns the EC.  A client sets the flags it
 * wants; the ack carries what was granted, which is the request ANDed
 * with what the build supports (UDI_X_EC_CAP_*); asking for more than
 * that acks UDI_STAT_NOT_SUPPORTED with the rest granted.  Granting is
 * not using: while SCI_EN = 0 a granted WRITE, EVENTS or RAW stays inert.
 *
 * A client should set flags only from an explicit OS configuration
 * switch, never on its own (REVIEW_SMALL E10: the switch belongs in the
 * system description, as an instance attribute ec_policy_max the
 * provider caps policy_req with; not implemented yet).
 */
#define UDI_X_EC_POL_WRITE	0x01	/* allow WR_EC (only while the OS
					   owns the EC) */
#define UDI_X_EC_POL_FORCE_READ	0x02	/* allow RD_EC while the firmware
					   owns the EC (no burst, no
					   events, never a write): this
					   races the SMM handler, see
					   EC_DESIGN.md */
#define UDI_X_EC_POL_EVENTS	0x04	/* run QR_EC on SCI_EVT and send
					   event_ind, or (GLK_CLIENT) allow
					   op QUERY; only while the OS owns
					   the EC */
#define UDI_X_EC_POL_RAW	0x08	/* allow op CMD (only while the OS
					   owns the EC) */
#define UDI_X_EC_POL_BURST	0x10	/* honour UDI_X_EC_IO_BURST
					   (REVIEW_SMALL E5: burst is off by
					   default; without this flag a burst
					   request runs byte by byte) */

typedef struct {
	udi_cb_t	gcb;
	/* bind header (UDI_X_BIND_HDR_LAYOUT) */
	udi_ubit16_t	meta_version;	/* req: client's; ack: provider's */
	udi_ubit8_t	max_req;	/* ack: io_reqs queued at most */
	udi_ubit8_t	n_ind;		/* ack: event cbs */
	udi_ubit32_t	instance_flags;	/* ack: UDI_X_INST_* (SHARED_HW,
					   SUSPEND_LATE) */
	/* ec */
	udi_ubit8_t	caps;		/* ack: UDI_X_EC_CAP_* */
	udi_ubit8_t	owner;		/* ack: UDI_X_EC_OWNER_* */
	udi_ubit8_t	policy;		/* ack: UDI_X_EC_POL_* in force (0) */
	udi_ubit8_t	max_io;		/* ack: UDI_X_EC_MAX_IO */
	udi_ubit8_t	glk;		/* req: _GLK (0/1) as the client
					   evaluated it; ack: UDI_X_EC_GLK_* */
	udi_ubit8_t	owner_src;	/* req: wanted; ack: in use
					   (UDI_X_EC_OWNER_SRC_*) */
	udi_ubit8_t	burst_min;	/* req: the EC _DSM "FW-Granted Min
					   Burst Length" (0: none); the
					   provider never bursts fewer bytes */
	udi_ubit8_t	reserved;	/* 0 */
	udi_ubit32_t	ec_uid;		/* ack: which EC (ECDT UID or _UID),
					   0 unknown (REVIEW_SMALL E8) */
} udi_x_ec_bind_cb_t;			/* visible 20 bytes */

typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	policy;		/* req: wanted; ack: granted */
	udi_ubit8_t	owner;		/* ack: UDI_X_EC_OWNER_* */
	udi_ubit8_t	reserved[2];	/* 0 */
} udi_x_ec_policy_cb_t;

/* ---- register I/O (client -> provider) -----------------------------------
 * READ / WRITE: one io_req moves `count` bytes between data[] and EC
 * registers addr .. addr + count - 1 (no wrap past 0xFF), one RD_EC or
 * WR_EC per byte, in address order.  With UDI_X_EC_IO_BURST (and
 * POL_BURST granted, and count >= burst_min) the provider brackets the
 * run in BE_EC .. BD_EC (ACPI 12.3.3); the EC may leave burst mode on
 * its own, and the run then just goes on in normal mode.
 * QUERY (GLK_CLIENT, POL_EVENTS): one QR_EC; data[0] = the query number
 * (0: none pending), done = 1, count = 1.
 * CMD (POL_RAW): `cmd` to EC_SC, then data[0 .. count-1] to EC_DATA (IBF
 * handshake), then `rcount` bytes from EC_DATA (OBF handshake) into
 * data[0 .. rcount-1]; count + rcount <= UDI_X_EC_MAX_IO; done = bytes
 * written + bytes read.
 * Requests are served one at a time in arrival order; an event query is
 * never inserted inside a burst.  `done` (ack) is the number of bytes
 * completed: on an error data[0 .. done-1] are valid (read) or were
 * written (write).
 */
#define UDI_X_EC_MAX_IO		32

#define UDI_X_EC_READ		0
#define UDI_X_EC_WRITE		1
#define UDI_X_EC_QUERY		2
#define UDI_X_EC_CMD		3

#define UDI_X_EC_IO_BURST	0x01	/* req */
#define UDI_X_EC_IO_BURST_LOST	0x02	/* ack: reserved: the EC left burst
					   mid-run */

typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	op;		/* UDI_X_EC_READ / _WRITE / ... */
	udi_ubit8_t	flags;		/* UDI_X_EC_IO_* */
	udi_ubit8_t	addr;		/* first register */
	udi_ubit8_t	count;		/* 1 .. UDI_X_EC_MAX_IO */
	udi_ubit8_t	done;		/* ack: bytes completed */
	udi_ubit8_t	owner;		/* ack: UDI_X_EC_OWNER_* when served */
	udi_ubit8_t	cmd;		/* CMD: the command byte (not
					   0x80..0x84) */
	udi_ubit8_t	rcount;		/* CMD: bytes to read back */
	udi_ubit8_t	data[UDI_X_EC_MAX_IO];
} udi_x_ec_io_cb_t;			/* visible 40 bytes */

/* ---- events (provider -> client) -----------------------------------------
 * UDI_X_EC_EV_QUERY: the EC set SCI_EVT; the provider ran QR_EC and got
 * `query` (1..255), the number the board's _Qxx method would handle.
 * Only sent while the OS owns the EC and UDI_X_EC_POL_EVENTS is granted
 * (and glk is GLK_NONE).
 *
 * UDI_X_EC_EV_SCI_EVT (GLK_CLIENT): SCI_EVT is set; the client should
 * run an io_req op QUERY under the Global Lock.  Sent once per SCI_EVT
 * episode: again only after a QUERY io has run.
 *
 * UDI_X_EC_EV_OWNER: SCI_EN changed (the OS switched modes, or the
 * firmware did on resume); `owner` is the new one.  Sent whatever the
 * policy.  After a resume it carries STATE_LOST.
 *
 * The provider owns the event CBs; the client returns each with
 * event_res.  If it runs out, it keeps the EC's queue unread rather than
 * dropping an answered query; an OWNER change that cannot be sent at once
 * is sent when a CB comes back (only the latest owner counts) and the
 * next event carries UDI_X_EC_EV_DROPPED if anything was lost.  `when`
 * is the monotonic instant the event was seen ({0, 0}: unknown).
 */
#define UDI_X_EC_EV_QUERY	1
#define UDI_X_EC_EV_OWNER	2
#define UDI_X_EC_EV_SCI_EVT	3

#define UDI_X_EC_EV_DROPPED	0x01
#define UDI_X_EC_EV_STORM	0x02	/* reserved: GPE storm, polling */
#define UDI_X_EC_EV_STATE_LOST	0x04	/* first event after a resume */
#define UDI_X_EC_EV_GONE	0x08	/* reserved: a removable EC went
					   away; the last event */

typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	kind;		/* UDI_X_EC_EV_* */
	udi_ubit8_t	query;		/* EV_QUERY: 1..255 */
	udi_ubit8_t	owner;		/* UDI_X_EC_OWNER_* now */
	udi_ubit8_t	flags;		/* UDI_X_EC_EV_DROPPED, ... */
	udi_x_mono_t	when;
} udi_x_ec_event_cb_t;			/* visible 12 bytes */

/* ---- operations ------------------------------------------------------ */

typedef void udi_x_ec_bind_req_op_t(udi_x_ec_bind_cb_t *cb);
typedef void udi_x_ec_bind_ack_op_t(udi_x_ec_bind_cb_t *cb,
				    udi_status_t status);
typedef void udi_x_ec_unbind_req_op_t(udi_x_ec_bind_cb_t *cb);
typedef void udi_x_ec_unbind_ack_op_t(udi_x_ec_bind_cb_t *cb);
typedef void udi_x_ec_io_req_op_t(udi_x_ec_io_cb_t *cb);
typedef void udi_x_ec_io_ack_op_t(udi_x_ec_io_cb_t *cb,
				  udi_status_t status);
typedef void udi_x_ec_policy_req_op_t(udi_x_ec_policy_cb_t *cb);
typedef void udi_x_ec_policy_ack_op_t(udi_x_ec_policy_cb_t *cb,
				      udi_status_t status);
typedef void udi_x_ec_event_ind_op_t(udi_x_ec_event_cb_t *cb);
typedef void udi_x_ec_event_res_op_t(udi_x_ec_event_cb_t *cb);

udi_x_ec_bind_req_op_t		udi_x_ec_bind_req;
udi_x_ec_bind_ack_op_t		udi_x_ec_bind_ack;
udi_x_ec_unbind_req_op_t	udi_x_ec_unbind_req;
udi_x_ec_unbind_ack_op_t	udi_x_ec_unbind_ack;
udi_x_ec_io_req_op_t		udi_x_ec_io_req;
udi_x_ec_io_ack_op_t		udi_x_ec_io_ack;
udi_x_ec_policy_req_op_t	udi_x_ec_policy_req;
udi_x_ec_policy_ack_op_t	udi_x_ec_policy_ack;
udi_x_ec_event_ind_op_t		udi_x_ec_event_ind;
udi_x_ec_event_res_op_t		udi_x_ec_event_res;

/* provider (EC driver) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_ec_bind_req_op_t		*bind_req_op;
	udi_x_ec_unbind_req_op_t	*unbind_req_op;
	udi_x_ec_io_req_op_t		*io_req_op;
	udi_x_ec_policy_req_op_t	*policy_req_op;
	udi_x_ec_event_res_op_t		*event_res_op;
} udi_x_ec_provider_ops_t;

/* client (OS side) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_ec_bind_ack_op_t		*bind_ack_op;
	udi_x_ec_unbind_ack_op_t	*unbind_ack_op;
	udi_x_ec_io_ack_op_t		*io_ack_op;
	udi_x_ec_policy_ack_op_t	*policy_ack_op;
	udi_x_ec_event_ind_op_t		*event_ind_op;
} udi_x_ec_client_ops_t;

#endif /* _UDI_X_EC_H */
