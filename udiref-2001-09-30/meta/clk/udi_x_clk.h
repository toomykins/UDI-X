/*
 * meta/clk/udi_x_clk.h -- Clock Service Metalanguage (udi_x_clk),
 * version 0.91 (DRAFT, pending design review).
 *
 * A project extension to UDI 1.01.
 * One clock controller (an SoC's CCU/CRU, a PMIC's clock outputs) is
 * owned by ONE provider driver, which is the only code that touches its
 * registers.  Every device
 * that needs one of its clocks holds one channel to it and asks:
 * "enable clock 0 of mine", "what rate is clock 0", "set clock 1 to
 * 25 MHz".
 *
 * Roles:
 *   provider  the clock-controller driver (e.g. drivers/udi_sun8i_ccu,
 *             drivers/udi_resnull): the parent end
 *   consumer  a device driver that needs clocks: the child end; it
 *             initiates (attach_req, then req)
 *
 * Naming.  A consumer never sees a provider's clock numbers.  It names
 * a clock by ITS OWN index: entry N of its device-tree node's `clocks'
 * list (the order its DT binding fixes, e.g. sunxi-mmc: 0 "ahb", 1
 * "mmc", 2 "output", 3 "sample").  The attach exchange tells the
 * provider which of its clocks each of those indices means (the
 * specifier cells of that `clocks' entry).  Entries that point at
 * other providers are simply absent from this channel's attach list.
 *
 * Trust.  The attach list is a GRANT: it decides which clocks a
 * consumer may switch.  It is written by the binding authority (the OS
 * / L4 policy from the device tree, or the environment's service
 * binding on its behalf), never computed by the consumer driver.  In a
 * system where the consumer is not trusted, the provider's environment
 * replaces or checks it against the grant L4 attached to the
 * connection (open decision).
 *
 * Reference counting.  A channel either holds a clock enabled or not
 * (ENABLE twice on one channel and index is one hold; no nesting).  A
 * provider clock runs while at least one hold on any channel names it:
 * EHCI0 and OHCI0 both list CLK_BUS_EHCI0 and CLK_BUS_OHCI0, and the
 * gates stay open until both have disabled them.  The provider never
 * changes a clock nobody has touched (what firmware left on stays on).
 *
 * Recovery.  When a channel goes away -- detach_req, the consumer
 * instance's unbind (ENUMERATE_RELEASE of its slot), or a
 * udi_channel_event_ind(UDI_CHANNEL_CLOSED) on the provider's end (a
 * dead peer process) -- the provider drops every hold of that channel.
 * Because holds are not nested, a consumer's state per index is the
 * LAST of its ENABLE/DISABLE and the last SET_RATE, so an environment
 * can replay it into a restarted provider from a shadow log (see the
 * return/state tables at the end).
 *
 * Wire format: fixed-size control blocks with no pointers, described
 * by the layouts in udi_x_clk.c (META_CATALOGUE.md 1.11).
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
#ifndef _UDI_X_CLK_H
#define _UDI_X_CLK_H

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

#ifndef UDI_X_CLK_VERSION
#error "UDI_X_CLK_VERSION must be defined."
#endif
#define UDI_X_CLK_VERSION_CURRENT	0x091	/* DRAFT 0.91 */
#if UDI_X_CLK_VERSION != UDI_X_CLK_VERSION_CURRENT
#error "Unsupported UDI_X_CLK_VERSION: this draft header is UDI_X_CLK_VERSION_CURRENT only (META_CATALOGUE.md 1.1)."
#endif

#define UDI_X_CLK_PROVIDER_OPS_NUM	1
#define UDI_X_CLK_CONSUMER_OPS_NUM	2

#define UDI_X_CLK_ATTACH_CB_NUM		1	/* also the bind cb */
#define UDI_X_CLK_REQ_CB_NUM		2

/* ---- resource specifiers (shared with udi_x_reset) ---------------------
 * One entry of a consumer's `clocks' (or `resets') list that points at
 * this provider: the consumer's own index and the specifier cells that
 * follow the provider's phandle (#clock-cells of them, at most 2).
 */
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

/* ---- attach / detach (consumer -> provider) -----------------------------
 * attach_req carries the grant; the provider checks every entry (cell
 * count = its #clock-cells, clock number in its range, indices
 * distinct) and answers attach_ack:
 *   UDI_OK                 attached: req may name these indices
 *   UDI_STAT_NOT_UNDERSTOOD an entry is malformed or names no clock of
 *                          this provider (nothing attached)
 *   UDI_STAT_INVALID_STATE  already attached (detach first)
 *   UDI_STAT_ATTR_MISMATCH  meta_version is not the provider's (it
 *                          sets its own; nothing attached)
 * The attach cb starts with the bind header (META_CATALOGUE.md 1.2):
 * the consumer sets meta_version, the provider's ack fills max_req,
 * n_ind (0) and instance_flags.
 * A clock the provider knows by number but cannot drive is accepted
 * here and refused per request (UDI_STAT_NOT_SUPPORTED).
 * detach_req drops every hold of the channel (as at unbind) and leaves
 * the channel open for a new attach_req; on a channel that is not
 * attached it is a no-op.  Requests outstanding when detach_req arrives
 * complete first (the provider runs requests in order).
 * The grant holds at most UDI_X_RES_MAX_SPEC entries of at most
 * UDI_X_RES_MAX_CELLS cells: enough for every node of the H3, RK3328 and
 * BCM2835 trees (7 clocks at most, 1 cell), not for RK3588 or Qualcomm
 * nodes (up to 36 clocks) or 3-cell specifiers (REVIEW_BOARD K9).
 */
typedef struct {
	udi_cb_t	gcb;
	/* bind header (UDI_X_BIND_HDR_LAYOUT, META_CATALOGUE.md 1.2) */
	udi_ubit16_t	meta_version;	/* req: consumer's; ack: provider's */
	udi_ubit8_t	max_req;	/* ack: reqs accepted outstanding */
	udi_ubit8_t	n_ind;		/* ack: 0 (no indications) */
	udi_ubit32_t	instance_flags;	/* ack: UDI_X_INST_* */
	/* clk */
	udi_ubit8_t	count;		/* entries used, 0..UDI_X_RES_MAX_SPEC */
	udi_ubit8_t	reserved[3];
	udi_x_res_spec_t spec[UDI_X_RES_MAX_SPEC];
} udi_x_clk_attach_cb_t;		/* fields: 108 bytes */

/* ---- requests (consumer -> provider, one op code per cb) --------------- */
#define UDI_X_CLK_OP_ENABLE	1	/* take this channel's hold */
#define UDI_X_CLK_OP_DISABLE	2	/* drop it (UDI_OK if none held) */
#define UDI_X_CLK_OP_GET_RATE	3
#define UDI_X_CLK_OP_SET_RATE	4	/* rate in: wanted Hz */
#define UDI_X_CLK_OP_ROUND_RATE	5	/* rate in: wanted Hz; ack: the rate
					   SET_RATE would give; changes
					   nothing (REVIEW_BOARD K1) */
#define UDI_X_CLK_OP_GET_PHASE	6	/* ack: rate = phase, degrees */
#define UDI_X_CLK_OP_SET_PHASE	7	/* rate in: phase, degrees 0..359;
					   ack: the phase set (K4) */

/*
 * `flags' is reserved (0).  Bit 0x01 was 0.91's UDI_X_CLK_RATE_QUERY
 * (SET_RATE as a query); it is withdrawn because a query and a real
 * SET_RATE had the same replay key, so the shadow log could replay the
 * query and lose the rate (REVIEW_BOARD K1).  A provider answers
 * SET_RATE with that bit set UDI_STAT_NOT_SUPPORTED and changes
 * nothing; use ROUND_RATE.
 */
#define UDI_X_CLK_RATE_QUERY_WITHDRAWN	0x01

/*
 * Every successful ack carries the clock's current rate in Hz (0 if
 * unknown) and its state as the provider sees it (1 running: some hold
 * or firmware left it on; 0 gated); GET_PHASE and SET_PHASE return the
 * phase in `rate' instead.  SET_RATE gives the highest rate the clock
 * can make that is not above `rate' (the SD/MMC rule: never clock a
 * card faster than asked) and returns it; ROUND_RATE answers the same
 * without changing anything.  SET_RATE and SET_PHASE are refused with
 * UDI_STAT_INVALID_STATE while another channel holds the clock enabled
 * (the clock is shared; changing it would change it under that
 * consumer), and SET_RATE/ROUND_RATE with UDI_STAT_RESOURCE_UNAVAIL if
 * no rate <= `rate' exists.  SET_PHASE rounds to the nearest phase the
 * clock can make.
 *
 * Status (META_CATALOGUE.md 1.3):
 *   UDI_OK
 *   UDI_STAT_NOT_UNDERSTOOD  index not in this channel's attach list,
 *                            or not attached; a phase above 359
 *   UDI_STAT_NOT_SUPPORTED   unknown op, a reserved flag bit, or the
 *                            clock cannot do it (SET_RATE on a gate,
 *                            phases on a clock without them, an
 *                            unmodelled clock)
 *   UDI_STAT_INVALID_STATE   SET_RATE/SET_PHASE on a clock another
 *                            channel holds
 *   UDI_STAT_RESOURCE_UNAVAIL  SET_RATE/ROUND_RATE: no rate <= `rate'
 *   UDI_STAT_BUSY            only when the consumer has more than the
 *                            attach ack's max_req requests outstanding
 *   UDI_STAT_HW_PROBLEM      a PLL did not lock
 *
 * Power (META_CATALOGUE.md 1.8).  The provider keeps every hold and
 * every rate and phase a consumer set across SUSPEND/RESUME and restores
 * them on RESUME if the controller lost them; a consumer re-sends
 * nothing.  Consumers suspend before their provider (children before
 * parents, or the env's order for service channels) and drop holds they
 * do not need while suspended themselves.  A clock controller never
 * goes away: no GONE.
 */
typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	op;		/* UDI_X_CLK_OP_* */
	udi_ubit8_t	index;		/* the consumer's clock index */
	udi_ubit8_t	flags;		/* reserved, 0 */
	udi_ubit8_t	state;		/* ack: 1 running, 0 gated */
	udi_ubit32_t	rate;		/* SET/ROUND_RATE in: Hz; SET_PHASE
					   in: degrees; ack: current Hz (or
					   phase for GET/SET_PHASE) */
} udi_x_clk_req_cb_t;

/* ---- operations ------------------------------------------------------ */

typedef void udi_x_clk_attach_req_op_t(udi_x_clk_attach_cb_t *cb);
typedef void udi_x_clk_attach_ack_op_t(udi_x_clk_attach_cb_t *cb,
				       udi_status_t status);
typedef void udi_x_clk_detach_req_op_t(udi_x_clk_attach_cb_t *cb);
typedef void udi_x_clk_detach_ack_op_t(udi_x_clk_attach_cb_t *cb);
typedef void udi_x_clk_req_op_t(udi_x_clk_req_cb_t *cb);
typedef void udi_x_clk_ack_op_t(udi_x_clk_req_cb_t *cb, udi_status_t status);

udi_x_clk_attach_req_op_t	udi_x_clk_attach_req;
udi_x_clk_attach_ack_op_t	udi_x_clk_attach_ack;
udi_x_clk_detach_req_op_t	udi_x_clk_detach_req;
udi_x_clk_detach_ack_op_t	udi_x_clk_detach_ack;
udi_x_clk_req_op_t		udi_x_clk_req;
udi_x_clk_ack_op_t		udi_x_clk_ack;

/* provider (clock controller driver) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_clk_attach_req_op_t	*attach_req_op;
	udi_x_clk_detach_req_op_t	*detach_req_op;
	udi_x_clk_req_op_t		*req_op;
} udi_x_clk_provider_ops_t;

/* consumer (device driver) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_clk_attach_ack_op_t	*attach_ack_op;
	udi_x_clk_detach_ack_op_t	*detach_ack_op;
	udi_x_clk_ack_op_t		*ack_op;
} udi_x_clk_consumer_ops_t;

/* ---- recovery tables (META_CATALOGUE.md 1.9) ------------------
 * Return table: for each provider op (ops vector index), the consumer op
 * that hands its cb back and the status an environment synthesizes
 * when the provider dies with the cb: { op, return op, status }.
 * State-setting ops (replayed into a restarted provider from the
 * consumer environment's shadow log, in the order they were sent):
 * attach_req (the grant), and per consumer index the last
 * ENABLE/DISABLE, the last SET_RATE and the last SET_PHASE.  GET_RATE,
 * ROUND_RATE and GET_PHASE change nothing and are never replayed.
 */
extern const udi_x_ret_entry_t udi_x_clk_ret_tbl[];

#endif /* _UDI_X_CLK_H */
