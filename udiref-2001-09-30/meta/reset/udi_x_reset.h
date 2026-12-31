/*
 * meta/reset/udi_x_reset.h -- Reset Service Metalanguage (udi_x_reset),
 * version 0.91 (DRAFT, pending design review).
 *
 * The reset-controller twin of udi_x_clk (meta/clk/udi_x_clk.h): one
 * provider owns a reset controller (an SoC's CCU/CRU soft-reset
 * registers, a PMIC, a GPIO-driven reset line's owner) and is the only
 * writer of its registers; each consumer holds one channel to it and
 * names resets by ITS OWN index into its device-tree node's `resets'
 * list.  The attach exchange, its grant and trust rules are the same
 * as udi_x_clk's (identical attach cb, udi_x_res_spec_t entries with
 * #reset-cells cells).
 *
 * Sharing.  Resets are treated as SHARED, as clocks are (Linux's
 * shared reset_control with its deassert count): a channel either holds
 * a reset deasserted or not; the line is deasserted while any channel
 * holds it, and asserted when the last hold goes (EHCI0 and OHCI0 both
 * list RST_BUS_EHCI0 and RST_BUS_OHCI0).  ASSERT therefore means "I no
 * longer need it out of reset"; whether the line actually went into
 * reset is in the ack's `state'.  ASSERT on an index this channel does
 * not hold changes nothing, even when the line is deasserted (by
 * firmware, or by another channel).  A consumer that needs a real reset
 * cycle therefore first takes the hold (DEASSERT), then sends ASSERT,
 * checks that the ack's `state' is 1 (no other channel holds the line
 * out of reset), waits as long as the device needs (udi_timer_start),
 * and sends DEASSERT.  If `state' is 0 the line is shared and was not
 * reset; the consumer must not rely on a reset it did not see.
 *
 * Power (META_CATALOGUE.md 1.8): the provider keeps every hold across
 * SUSPEND/RESUME and restores the lines on RESUME if the controller lost
 * them; consumers re-send nothing.  A reset controller never goes away.
 *
 * Recovery: as udi_x_clk.  When a channel goes, its holds go; the
 * shadow-log state per index is the last ASSERT/DEASSERT, which a
 * restarted provider gets replayed exactly.  (0.90's PULSE was removed
 * in 0.91 for that reason: a replayed PULSE reset a working device
 * again, and after ASSERT, PULSE the log's last state was a stale
 * ASSERT.  Op code 3 stays reserved.)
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
#ifndef _UDI_X_RESET_H
#define _UDI_X_RESET_H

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

#ifndef UDI_X_RESET_VERSION
#error "UDI_X_RESET_VERSION must be defined."
#endif
#define UDI_X_RESET_VERSION_CURRENT	0x091	/* DRAFT 0.91 */
#if UDI_X_RESET_VERSION != UDI_X_RESET_VERSION_CURRENT
#error "Unsupported UDI_X_RESET_VERSION: this draft header is UDI_X_RESET_VERSION_CURRENT only (META_CATALOGUE.md 1.1)."
#endif

#define UDI_X_RESET_PROVIDER_OPS_NUM	1
#define UDI_X_RESET_CONSUMER_OPS_NUM	2

#define UDI_X_RESET_ATTACH_CB_NUM	1	/* also the bind cb */
#define UDI_X_RESET_REQ_CB_NUM		2

/* resource specifiers: the same type as udi_x_clk.h's */
#ifndef UDI_X_RES_SPEC_DEFINED
#define UDI_X_RES_SPEC_DEFINED
#define UDI_X_RES_MAX_SPEC	8	/* entries per channel */
#define UDI_X_RES_MAX_CELLS	2	/* cells per entry */

typedef struct {
	udi_ubit8_t	index;		/* the consumer's index, 0..254 */
	udi_ubit8_t	ncells;		/* cells used, 0..UDI_X_RES_MAX_CELLS */
	udi_ubit8_t	reserved[2];
	udi_ubit32_t	cell[UDI_X_RES_MAX_CELLS];
} udi_x_res_spec_t;			/* 12 bytes, align 4 */
#endif

/* ---- attach / detach: as udi_x_clk (statuses included) ---------------- */
typedef struct {
	udi_cb_t	gcb;
	/* bind header (UDI_X_BIND_HDR_LAYOUT, META_CATALOGUE.md 1.2) */
	udi_ubit16_t	meta_version;	/* req: consumer's; ack: provider's */
	udi_ubit8_t	max_req;	/* ack: reqs accepted outstanding */
	udi_ubit8_t	n_ind;		/* ack: 0 (no indications) */
	udi_ubit32_t	instance_flags;	/* ack: UDI_X_INST_* */
	/* reset */
	udi_ubit8_t	count;		/* entries used, 0..UDI_X_RES_MAX_SPEC */
	udi_ubit8_t	reserved[3];
	udi_x_res_spec_t spec[UDI_X_RES_MAX_SPEC];
} udi_x_reset_attach_cb_t;		/* fields: 108 bytes */

/* ---- requests ------------------------------------------------------------ */
#define UDI_X_RESET_OP_ASSERT	1	/* drop this channel's hold */
#define UDI_X_RESET_OP_DEASSERT	2	/* take it: line out of reset */
					/* 3: reserved (0.90 PULSE) */
#define UDI_X_RESET_OP_STATUS	4	/* report `state' only */

/*
 * Every successful ack carries the line's state as the provider sees
 * it: 1 asserted (in reset), 0 deasserted.
 * Status (META_CATALOGUE.md 1.3):
 *   UDI_OK
 *   UDI_STAT_NOT_UNDERSTOOD  index not in this channel's attach list,
 *                            or not attached
 *   UDI_STAT_NOT_SUPPORTED   unknown op (3 included), or a reset the
 *                            provider cannot drive (a protected line)
 *   UDI_STAT_BUSY            only when the consumer has more than the
 *                            attach ack's max_req requests outstanding
 *   UDI_STAT_HW_PROBLEM      the controller did not take the write
 */
typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	op;		/* UDI_X_RESET_OP_* */
	udi_ubit8_t	index;		/* the consumer's reset index */
	udi_ubit8_t	state;		/* ack: 1 asserted, 0 deasserted */
	udi_ubit8_t	reserved;
	udi_ubit32_t	reserved2;	/* 0 (0.90: PULSE's delay_us) */
} udi_x_reset_req_cb_t;

/* ---- operations ------------------------------------------------------ */

typedef void udi_x_reset_attach_req_op_t(udi_x_reset_attach_cb_t *cb);
typedef void udi_x_reset_attach_ack_op_t(udi_x_reset_attach_cb_t *cb,
					 udi_status_t status);
typedef void udi_x_reset_detach_req_op_t(udi_x_reset_attach_cb_t *cb);
typedef void udi_x_reset_detach_ack_op_t(udi_x_reset_attach_cb_t *cb);
typedef void udi_x_reset_req_op_t(udi_x_reset_req_cb_t *cb);
typedef void udi_x_reset_ack_op_t(udi_x_reset_req_cb_t *cb,
				  udi_status_t status);

udi_x_reset_attach_req_op_t	udi_x_reset_attach_req;
udi_x_reset_attach_ack_op_t	udi_x_reset_attach_ack;
udi_x_reset_detach_req_op_t	udi_x_reset_detach_req;
udi_x_reset_detach_ack_op_t	udi_x_reset_detach_ack;
udi_x_reset_req_op_t		udi_x_reset_req;
udi_x_reset_ack_op_t		udi_x_reset_ack;

/* provider (reset controller driver) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_reset_attach_req_op_t	*attach_req_op;
	udi_x_reset_detach_req_op_t	*detach_req_op;
	udi_x_reset_req_op_t		*req_op;
} udi_x_reset_provider_ops_t;

/* consumer (device driver) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_reset_attach_ack_op_t	*attach_ack_op;
	udi_x_reset_detach_ack_op_t	*detach_ack_op;
	udi_x_reset_ack_op_t		*ack_op;
} udi_x_reset_consumer_ops_t;

/* ---- recovery tables: as udi_x_clk.h ------------------------------------ */
extern const udi_x_ret_entry_t udi_x_reset_ret_tbl[];

#endif /* _UDI_X_RESET_H */
