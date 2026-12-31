/*
 * meta/wdt/udi_x_wdt.h -- Watchdog Timer Metalanguage (udi_x_wdt)
 *
 * VERSION 0x091: a DRAFT pending design review.
 * An extension to UDI 1.01 for this project (not a Project UDI
 * specification; UDI 1.01 has no watchdog class).  New metalanguages live in the udi_x_* namespace.
 * Shaped like meta/input and meta/rtc: a bind pair, one request/ack pair
 * on a client-owned cb, fixed-size control blocks with no pointers, so a
 * channel can be marshalled from the layouts in udi_x_wdt.c.
 *
 * Roles (same orientation as udi_x_input and udi_x_rtc):
 *   provider  the watchdog driver (e.g. drivers/udi_sunxi_wdt): the parent
 *   client    the OS's watchdog service: the child; it initiates the bind
 *
 * Time crosses the channel in milliseconds.
 *
 * Bind (bind_req, answered by bind_ack): the provider reports
 *   caps          UDI_X_WDT_CAP_*
 *   min/max_timeout_ms   the shortest and longest timeout it can count
 *   step_ms       the timeouts are min, min + step, ... max; 0 when the
 *                 hardware has an irregular table (the provider then
 *                 rounds up, below, and reports what it chose)
 *   flags         UDI_X_WDT_F_RUNNING when the watchdog is already
 *                 counting (left running by firmware or by an earlier
 *                 client): the client must ping it or stop it
 *   timeout_ms    the timeout in effect (0 when not known)
 *   boot_status   UDI_X_WDT_BOOT_* (UNKNOWN unless CAP_BOOT_STATUS)
 *
 * Requests (ctrl_req, answered by ctrl_ack), one cb of the client's:
 *   SET_TIMEOUT  timeout_ms: the provider picks the shortest supported
 *                timeout >= timeout_ms and returns it in timeout_ms.  If
 *                the watchdog is running the new timeout applies at
 *                once and the count restarts.
 *   START        start counting; timeout_ms != 0 sets the timeout first
 *                (as SET_TIMEOUT), 0 keeps the one in effect.  Starting a
 *                running watchdog restarts its count.  The ack returns
 *                the timeout in effect.
 *   STOP         stop counting (UDI_STAT_NOT_SUPPORTED without
 *                CAP_STOP: such a watchdog, once started, runs until the
 *                system resets)
 *   PING         restart the count (keepalive); the ack returns the
 *                timeout in effect
 *   GET_STATUS   flags (RUNNING, TIME_LEFT), timeout_ms,
 *                time_left_ms (with CAP_TIME_LEFT: what remains before
 *                the reset), boot_status
 *   RESET_NOW    reset the system as soon as the hardware can
 *                (CAP_RESET_NOW).  UDI_OK means the reset is armed and
 *                will happen within timeout_ms of the ack; nothing more
 *                on this channel is guaranteed to complete after it.
 * Every ack fills flags, timeout_ms and boot_status as GET_STATUS does.
 *
 * Status (META_CATALOGUE.md 1.3): UDI_OK; UDI_STAT_NOT_SUPPORTED (an
 * unknown op, or one the caps rule out); UDI_STAT_NOT_UNDERSTOOD (a
 * timeout of 0 for SET_TIMEOUT, or above max_timeout_ms);
 * UDI_STAT_INVALID_STATE (the client is not bound); UDI_STAT_BUSY (only
 * beyond the bind ack's max_req outstanding); UDI_STAT_HW_PROBLEM (the
 * hardware did not take the setting); UDI_STAT_TERMINATED (the client
 * unbound before the request started).
 *
 * Unbind leaves the hardware as it is: a running watchdog keeps running
 * (a client that goes away without stopping it gets the reset, which is
 * what a watchdog is for; Linux's "no magic close").  A client that
 * wants it stopped sends STOP before unbind_req.  Requests not yet
 * started when unbind_req arrives complete UDI_STAT_TERMINATED; the
 * one in progress finishes.  The same holds when the provider instance
 * is unbound by the environment.
 *
 * Power (META_CATALOGUE.md 1.8).  At SUSPEND the provider stops a
 * running watchdog (whether or not its clock stops with the system, it
 * must not fire while nobody can ping it) and holds requests (up to
 * max_req); at RESUME it starts it again with the timeout it had and a
 * fresh count, then runs the held requests.  A watchdog without
 * CAP_STOP that keeps counting in suspend cannot be suspended safely;
 * its provider fails SUSPEND with UDI_STAT_NOT_SUPPORTED.  The client
 * re-sends nothing.  A watchdog never goes away: no GONE.
 *
 * Replay: SET_TIMEOUT and the last START/STOP, in the order they were
 * sent (udi_x_wdt.c).  While a provider is dead nobody can ping the
 * hardware; that is the watchdog doing its job.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHORS ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED.  IN NO EVENT SHALL THE AUTHORS BE LIABLE FOR ANY DIRECT,
 * INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
 * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
 * IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef _UDI_X_WDT_H
#define _UDI_X_WDT_H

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
 * Return and replay table (META_CATALOGUE.md 1.9).  One row per op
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

#ifndef UDI_X_WDT_VERSION
#error "UDI_X_WDT_VERSION must be defined."
#endif
#define UDI_X_WDT_VERSION_CURRENT	0x091	/* DRAFT 0.91 */
#if UDI_X_WDT_VERSION != UDI_X_WDT_VERSION_CURRENT
#error "Unsupported UDI_X_WDT_VERSION: this draft header is UDI_X_WDT_VERSION_CURRENT only (META_CATALOGUE.md 1.1)."
#endif

#define UDI_X_WDT_PROVIDER_OPS_NUM	1
#define UDI_X_WDT_CLIENT_OPS_NUM	2

#define UDI_X_WDT_BIND_CB_NUM		1
#define UDI_X_WDT_CTRL_CB_NUM		2

/* ---- shared values ------------------------------------------------------- */

/* capability bits (bind_cb.caps) */
#define UDI_X_WDT_CAP_STOP		0x0001	/* STOP works */
#define UDI_X_WDT_CAP_TIME_LEFT		0x0002	/* GET_STATUS time_left_ms */
#define UDI_X_WDT_CAP_BOOT_STATUS	0x0004	/* boot_status is known */
#define UDI_X_WDT_CAP_RESET_NOW		0x0008	/* RESET_NOW works */
#define UDI_X_WDT_CAP_SET_TIMEOUT	0x0010	/* the timeout can be set */

/* flags (bind ack, every ctrl ack) */
#define UDI_X_WDT_F_RUNNING		0x01	/* counting */
#define UDI_X_WDT_F_TIME_LEFT		0x02	/* time_left_ms is valid */

/* boot_status: why the system last reset */
#define UDI_X_WDT_BOOT_UNKNOWN		0
#define UDI_X_WDT_BOOT_POWER_ON		1	/* power-on / cold reset */
#define UDI_X_WDT_BOOT_WATCHDOG		2	/* this watchdog expired */
#define UDI_X_WDT_BOOT_OTHER		3	/* another cause the
						   hardware names */

/* ---- bind ---------------------------------------------------------------- */

typedef struct {
	udi_cb_t	gcb;
	/* bind header (UDI_X_BIND_HDR_LAYOUT, META_CATALOGUE.md 1.2) */
	udi_ubit16_t	meta_version;	/* req: client's; ack: provider's */
	udi_ubit8_t	max_req;	/* ack: ctrl_reqs queued at most */
	udi_ubit8_t	n_ind;		/* ack: 0 (no indications) */
	udi_ubit32_t	instance_flags;	/* ack: UDI_X_INST_* */
	/* wdt */
	udi_ubit16_t	caps;		/* ack: UDI_X_WDT_CAP_* */
	udi_ubit8_t	flags;		/* ack: UDI_X_WDT_F_RUNNING */
	udi_ubit8_t	boot_status;	/* ack: UDI_X_WDT_BOOT_* */
	udi_ubit32_t	min_timeout_ms;	/* ack */
	udi_ubit32_t	max_timeout_ms;	/* ack */
	udi_ubit32_t	step_ms;	/* ack: 0 = irregular table */
	udi_ubit32_t	timeout_ms;	/* ack: in effect, 0 = not known */
} udi_x_wdt_bind_cb_t;

/* ---- control ------------------------------------------------------------- */

#define UDI_X_WDT_SET_TIMEOUT		0
#define UDI_X_WDT_START			1
#define UDI_X_WDT_STOP			2
#define UDI_X_WDT_PING			3
#define UDI_X_WDT_GET_STATUS		4
#define UDI_X_WDT_RESET_NOW		5

typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	op;		/* UDI_X_WDT_* */
	udi_ubit8_t	flags;		/* ack: UDI_X_WDT_F_* */
	udi_ubit8_t	boot_status;	/* ack: UDI_X_WDT_BOOT_* */
	udi_ubit8_t	reserved;
	udi_ubit32_t	timeout_ms;	/* req: SET_TIMEOUT / START;
					   ack: in effect */
	udi_ubit32_t	time_left_ms;	/* ack: with F_TIME_LEFT */
} udi_x_wdt_ctrl_cb_t;

/* ---- operations ------------------------------------------------------ */

typedef void udi_x_wdt_bind_req_op_t(udi_x_wdt_bind_cb_t *cb);
typedef void udi_x_wdt_bind_ack_op_t(udi_x_wdt_bind_cb_t *cb,
				     udi_status_t status);
typedef void udi_x_wdt_unbind_req_op_t(udi_x_wdt_bind_cb_t *cb);
typedef void udi_x_wdt_unbind_ack_op_t(udi_x_wdt_bind_cb_t *cb);
typedef void udi_x_wdt_ctrl_req_op_t(udi_x_wdt_ctrl_cb_t *cb);
typedef void udi_x_wdt_ctrl_ack_op_t(udi_x_wdt_ctrl_cb_t *cb,
				     udi_status_t status);

udi_x_wdt_bind_req_op_t		udi_x_wdt_bind_req;
udi_x_wdt_bind_ack_op_t		udi_x_wdt_bind_ack;
udi_x_wdt_unbind_req_op_t	udi_x_wdt_unbind_req;
udi_x_wdt_unbind_ack_op_t	udi_x_wdt_unbind_ack;
udi_x_wdt_ctrl_req_op_t		udi_x_wdt_ctrl_req;
udi_x_wdt_ctrl_ack_op_t		udi_x_wdt_ctrl_ack;

/* provider (watchdog driver) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_wdt_bind_req_op_t		*bind_req_op;
	udi_x_wdt_unbind_req_op_t	*unbind_req_op;
	udi_x_wdt_ctrl_req_op_t		*ctrl_req_op;
} udi_x_wdt_provider_ops_t;

/* client (OS watchdog service) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_wdt_bind_ack_op_t		*bind_ack_op;
	udi_x_wdt_unbind_ack_op_t	*unbind_ack_op;
	udi_x_wdt_ctrl_ack_op_t		*ctrl_ack_op;
} udi_x_wdt_client_ops_t;

extern const udi_x_ret_entry_t udi_x_wdt_ret_tbl[];

#endif /* _UDI_X_WDT_H */
