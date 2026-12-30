/*
 * meta/rtc/udi_x_rtc.h -- Real-Time Clock Metalanguage (udi_x_rtc)
 * DRAFT 0.91 (META_CATALOGUE.md Part 1): layouts may change between
 * minors until 1.00.
 *
 * An extension to UDI 1.01 for this project (not a Project UDI
 * specification; UDI 1.01 has no clock class).  See DRIVER_SPLIT.md,
 * "Extending UDI": new metalanguages live in the udi_x_* namespace.
 *
 * Roles (same orientation as udi_x_input):
 *   provider  the clock driver (e.g. drivers/udi_rtc): the parent
 *   client    the OS's time service: the child; it initiates the bind
 *
 * Time crosses the channel as a broken-down calendar time in plain
 * binary, 24-hour, full year, with no time zone.  It is UTC
 * (META_CATALOGUE.md 1.6): the provider never converts, and a machine
 * whose RTC another OS keeps in local time (a Windows dual boot) is the
 * client's policy to detect and correct.  BCD, 12-hour formats, the
 * century and the hardware's update protocol are the provider's
 * business.  Years the hardware cannot tell apart (a 2-digit year
 * register) are mapped by the provider into min_year..max_year (bind
 * ack); sliding that window is client arithmetic.
 *
 * Requests (time_req, answered by time_ack with a udi_status_t):
 *   GET_TIME   read the clock.  The time is one consistent instant (no
 *              field from before a carry and another from after it).
 *              `sampled` is the monotonic instant it was read ({0, 0}
 *              until the env has a clock); resolution_ms (bind ack)
 *              says how exact it is.
 *   SET_TIME   set the clock to the fields given; wday may be
 *              UDI_X_RTC_ANY and the provider then computes it (unless
 *              CAP_NEED_WDAY).  A successful SET_TIME clears the
 *              hardware's "time invalid" state where software can.
 *              Sent best set_phase_ns after a second boundary.
 *   GET_ALARM  the armed alarm (flags ALARM_ON, ALARM_PENDING, WAKE).
 *   SET_ALARM  a ONE-SHOT absolute alarm at `time` (all date fields;
 *              wday ignored).  INVALID_STATE if it is not in the future
 *              or more than alarm_max_ahead seconds ahead (what the
 *              hardware can hold).  It fires once and disarms: the
 *              provider sends one event_ind (kind ALARM) with the time it
 *              read.  Repetition ("every day at 07:00") is client policy.
 *   ALARM_OFF  disarm.
 *   SET_WAKE   flags WAKE set: arm the device-side wake source for the
 *              alarm (e.g. AIE); clear: disarm.  NOT_SUPPORTED unless
 *              CAP_ALARM_WAKE (UDI_X_INST_WAKE_CAPABLE).  Platform-side
 *              enabling (ACPI PM1 RTC_EN, _PRW) is the platform's job.
 *   GET_OFFSET / SET_OFFSET  aging correction in ppb (offset_ppb);
 *              NOT_SUPPORTED unless CAP_OFFSET.
 * Requests are served in order, up to max_req (bind ack) outstanding.
 *
 * Status (META_CATALOGUE.md 1.3): UDI_OK; NOT_SUPPORTED (op unknown or
 * capability absent); INVALID_STATE (fields out of range, a year the
 * hardware cannot hold, an alarm in the past or too far ahead);
 * HW_PROBLEM (the clock did not answer within its protocol); BUSY (more
 * than max_req outstanding); TERMINATED (queued when the client
 * unbound); NOT_RESPONDING (the device is gone: every later request).
 *
 * Events (event_ind, provider -> client, returned with event_res): one
 * provider-owned cb (n_ind 1).  kind ALARM: the alarm fired (time = the
 * clock when it was seen, `when` = the monotonic instant).  kind
 * STATE_LOST: the hardware lost the alarm (or the time) across a resume
 * or a reset; the client re-sends SET_ALARM / SET_WAKE.  kind GONE: the
 * device went away (a removable RTC); the last event.  An event that
 * comes while the cb is out is sent when it comes back (an alarm is
 * one-shot, so nothing is counted).
 *
 * Power (META_CATALOGUE.md 1.8): on UDI_DMGMT_SUSPEND the provider
 * finishes the hardware access in flight, then holds requests until
 * RESUME; an armed alarm stays armed (and wakes the machine if SET_WAKE
 * armed it).  On RESUME it re-reads the hardware's format and re-writes
 * the alarm itself; it sends STATE_LOST only if it could not.
 *
 * Ownership (META_CATALOGUE.md 1.10):
 *   op            cb     allocated by  returned by   buffers
 *   bind_req      bind   client (env)  bind_ack      -
 *   unbind_req    bind   client        unbind_ack    -
 *   time_req      time   client        time_ack      -
 *   event_ind     event  provider      event_res     -
 *     (one event cb, allocated at bind, freed by the provider at unbind
 *      once it is back)
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#ifndef _UDI_X_RTC_H
#define _UDI_X_RTC_H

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

#ifndef UDI_X_RTC_VERSION
#error "UDI_X_RTC_VERSION must be defined."
#endif
#define UDI_X_RTC_VERSION_CURRENT	0x091	/* DRAFT 0.91 */
#if UDI_X_RTC_VERSION != UDI_X_RTC_VERSION_CURRENT
#error "Unsupported UDI_X_RTC_VERSION: this draft header is UDI_X_RTC_VERSION_CURRENT only (META_CATALOGUE.md 1.1)."
#endif

#define UDI_X_RTC_PROVIDER_OPS_NUM	1
#define UDI_X_RTC_CLIENT_OPS_NUM	2

#define UDI_X_RTC_BIND_CB_NUM		1
#define UDI_X_RTC_TIME_CB_NUM		2
#define UDI_X_RTC_EVENT_CB_NUM		3

/* ---- bind ---------------------------------------------------------------- */

/* capability bits */
#define UDI_X_RTC_CAP_ALARM		0x01	/* one-shot alarm (event_ind) */
#define UDI_X_RTC_CAP_ALARM_WAKE	0x02	/* the alarm can wake the
						   system (SET_WAKE) */
#define UDI_X_RTC_CAP_CENTURY		0x04	/* the hardware keeps the
						   century */
#define UDI_X_RTC_CAP_WDAY		0x08	/* the hardware keeps the
						   day of the week */
#define UDI_X_RTC_CAP_NEED_WDAY		0x10	/* SET_TIME needs a correct
						   wday (the provider will
						   not compute it) */
#define UDI_X_RTC_CAP_OFFSET		0x20	/* GET/SET_OFFSET */
#define UDI_X_RTC_CAP_UPDATE_IND	0x40	/* reserved: 1 Hz update
						   events (later) */
#define UDI_X_RTC_CAP_ALARM_IRQ		0x80	/* the alarm is reported while
						   running (clear: wake-only,
						   Linux ALARM_WAKEUP_ONLY) */

#define UDI_X_RTC_AHEAD_ANY		0xFFFFFFFFUL	/* alarm_max_ahead */

typedef struct {
	udi_cb_t	gcb;
	/* bind header (UDI_X_BIND_HDR_LAYOUT) */
	udi_ubit16_t	meta_version;	/* req: client's; ack: provider's */
	udi_ubit8_t	max_req;	/* ack: time requests queued at most */
	udi_ubit8_t	n_ind;		/* ack: event cbs (1) */
	udi_ubit32_t	instance_flags;	/* ack: UDI_X_INST_* */
	/* rtc */
	udi_ubit8_t	caps;		/* ack: UDI_X_RTC_CAP_* */
	udi_ubit8_t	alarm_res;	/* ack: seconds the alarm resolves
					   (1, 2, 60) */
	udi_ubit16_t	min_year;	/* ack: years the hardware can hold */
	udi_ubit16_t	max_year;
	udi_ubit16_t	resolution_ms;	/* ack: GET_TIME granularity (1000:
					   whole seconds) */
	udi_ubit32_t	alarm_max_ahead; /* ack: seconds from now an alarm
					   may be (86400: a CMOS RTC without
					   a day alarm; UDI_X_RTC_AHEAD_ANY) */
	udi_ubit32_t	set_phase_ns;	/* ack: SET_TIME is most exact when
					   sent this long after a second
					   boundary (0: no preference) */
} udi_x_rtc_bind_cb_t;

/* ---- time ------------------------------------------------------------------ */

#define UDI_X_RTC_GET_TIME		0
#define UDI_X_RTC_SET_TIME		1
#define UDI_X_RTC_GET_ALARM		2
#define UDI_X_RTC_SET_ALARM		3
#define UDI_X_RTC_ALARM_OFF		4
#define UDI_X_RTC_SET_WAKE		5	/* state-setting */
#define UDI_X_RTC_GET_OFFSET		6
#define UDI_X_RTC_SET_OFFSET		7	/* state-setting */

#define UDI_X_RTC_ANY			0xFF	/* wday (SET_TIME): compute */

/* time cb flags */
#define UDI_X_RTC_F_INVALID		0x01	/* GET_TIME: time not trusted
						   (battery lost, oscillator
						   stopped) */
#define UDI_X_RTC_F_ALARM_ON		0x02	/* GET_ALARM: armed */
#define UDI_X_RTC_F_ALARM_PENDING	0x04	/* GET_ALARM: fired, event not
						   yet taken by the client */
#define UDI_X_RTC_F_BACKUP_LOW		0x08	/* GET_TIME: backup battery
						   low */
#define UDI_X_RTC_F_BACKUP_EMPTY	0x10	/* GET_TIME: backup empty */
#define UDI_X_RTC_F_ACCURACY_LOW	0x20	/* GET_TIME: oscillator
						   unreliable */
#define UDI_X_RTC_F_WAKE		0x40	/* SET_WAKE req: arm (clear:
						   disarm); GET_ALARM: armed
						   for wake */

#define UDI_X_RTC_TZ_NONE		0x7FF	/* tz_min: no zone stored */

typedef struct {
	udi_ubit16_t	year;		/* e.g. 2026 */
	udi_ubit8_t	month;		/* 1..12 */
	udi_ubit8_t	day;		/* 1..31 */
	udi_ubit8_t	hour;		/* 0..23 */
	udi_ubit8_t	min;		/* 0..59 */
	udi_ubit8_t	sec;		/* 0..59 */
	udi_ubit8_t	wday;		/* 0..6, 0 = Sunday */
	udi_ubit16_t	msec;		/* 0..999; 0 when resolution_ms is
					   1000 */
} udi_x_rtc_time_t;			/* 10 bytes */
#define UDI_X_RTC_TIME_LAYOUT \
	UDI_DL_UBIT16_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, \
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT16_T

typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	op;		/* UDI_X_RTC_* */
	udi_ubit8_t	flags;		/* UDI_X_RTC_F_* (req: SET_WAKE;
					   ack: the rest) */
	udi_ubit16_t	reserved;	/* 0 */
	udi_x_rtc_time_t time;		/* GET/SET_TIME, GET/SET_ALARM */
	udi_sbit16_t	tz_min;		/* ack: the zone the hardware stores,
					   minutes east of UTC, read-only
					   (UDI_X_RTC_TZ_NONE: none; the
					   provider never converts) */
	udi_x_mono_t	sampled;	/* ack GET_TIME: when `time` was
					   valid ({0, 0}: unknown) */
	udi_sbit32_t	offset_ppb;	/* GET/SET_OFFSET */
} udi_x_rtc_time_cb_t;			/* visible 28 bytes */

/* ---- events (provider -> client) ------------------------------------------ */

#define UDI_X_RTC_EV_ALARM		0	/* the alarm fired */
#define UDI_X_RTC_EV_STATE_LOST		1	/* the alarm/wake state is
						   gone: re-send it */
#define UDI_X_RTC_EV_GONE		2	/* the device went away; the
						   last event */

typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	kind;		/* UDI_X_RTC_EV_* */
	udi_ubit8_t	flags;		/* UDI_X_RTC_F_INVALID */
	udi_ubit16_t	reserved;	/* 0 */
	udi_x_rtc_time_t time;		/* ALARM: the clock when it was seen */
	udi_ubit16_t	reserved2;	/* 0 */
	udi_x_mono_t	when;		/* ALARM: the monotonic instant
					   ({0, 0}: unknown) */
} udi_x_rtc_event_cb_t;			/* visible 24 bytes */

/* ---- operations ------------------------------------------------------ */

typedef void udi_x_rtc_bind_req_op_t(udi_x_rtc_bind_cb_t *cb);
typedef void udi_x_rtc_bind_ack_op_t(udi_x_rtc_bind_cb_t *cb,
				     udi_status_t status);
typedef void udi_x_rtc_unbind_req_op_t(udi_x_rtc_bind_cb_t *cb);
typedef void udi_x_rtc_unbind_ack_op_t(udi_x_rtc_bind_cb_t *cb);
typedef void udi_x_rtc_time_req_op_t(udi_x_rtc_time_cb_t *cb);
typedef void udi_x_rtc_time_ack_op_t(udi_x_rtc_time_cb_t *cb,
				     udi_status_t status);
typedef void udi_x_rtc_event_ind_op_t(udi_x_rtc_event_cb_t *cb);
typedef void udi_x_rtc_event_res_op_t(udi_x_rtc_event_cb_t *cb);

udi_x_rtc_bind_req_op_t		udi_x_rtc_bind_req;
udi_x_rtc_bind_ack_op_t		udi_x_rtc_bind_ack;
udi_x_rtc_unbind_req_op_t	udi_x_rtc_unbind_req;
udi_x_rtc_unbind_ack_op_t	udi_x_rtc_unbind_ack;
udi_x_rtc_time_req_op_t		udi_x_rtc_time_req;
udi_x_rtc_time_ack_op_t		udi_x_rtc_time_ack;
udi_x_rtc_event_ind_op_t	udi_x_rtc_event_ind;
udi_x_rtc_event_res_op_t	udi_x_rtc_event_res;

/* provider (clock driver) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_rtc_bind_req_op_t		*bind_req_op;
	udi_x_rtc_unbind_req_op_t	*unbind_req_op;
	udi_x_rtc_time_req_op_t		*time_req_op;
	udi_x_rtc_event_res_op_t	*event_res_op;
} udi_x_rtc_provider_ops_t;

/* client (OS time service) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_rtc_bind_ack_op_t		*bind_ack_op;
	udi_x_rtc_unbind_ack_op_t	*unbind_ack_op;
	udi_x_rtc_time_ack_op_t		*time_ack_op;
	udi_x_rtc_event_ind_op_t	*event_ind_op;
} udi_x_rtc_client_ops_t;

#endif /* _UDI_X_RTC_H */
