/*
 * meta/blk/udi_x_blk.h -- Block Device Metalanguage (udi_x_blk)
 *
 * DRAFT 0.91 (UDI_X_BLK_VERSION_CURRENT 0x091) - not stable.
 * Not a Project UDI specification: a project extension in the udi_x_*
 * namespace.  See META_CATALOGUE.md Part 1 for shared conventions.
 *
 * Roles (the orientation of udi_scsi and udi_x_input):
 *   provider  the block device: the parent (drivers/udi_sd over udi_scsi,
 *             drivers/udi_ramdisk, the partition component's children,
 *             future NVMe/virtio-blk/AHCI front ends).  It enumerates one
 *             child per block device it offers.
 *   client    the child: it initiates the bind (bind_req) and issues
 *             requests (a partition component, a filesystem, an OS
 *             mapper, a test client).
 *
 * Every cb field is a fixed-size UDI integer except the one udi_buf_t in
 * the io cb: no pointers, no 64-bit fields, no unions, so the visible
 * layouts describe the cbs completely and a channel can cross processes
 * (META_CATALOGUE.md 1.11).  64-bit quantities travel as lo/hi
 * ubit32 halves.
 *
 * Ownership (META_CATALOGUE.md 1.10):
 *   op           cb allocated by   buffer                 returned by
 *   bind_req     client (info cb)  -                      bind_ack
 *   info_req     client (info cb)  -                      info_ack
 *   unbind_req   client (info cb)  -                      unbind_ack
 *   io_req       client (io cb)    data_buf moves with    io_ack (the
 *                                  the cb both ways;      client frees
 *                                  contents travel only   the cb and any
 *                                  with WRITE req / READ  data_buf)
 *                                  ack (preserve tests)
 *   event_ind    provider: one     -                      event_res; the
 *                event cb per      provider frees it
 *                channel, from     before unbind_ack
 *                bind time
 *
 * Changes in 0.91: the bind header (meta_version, max_req, n_ind,
 * instance_flags) replaces version/queue_depth; malformed requests are
 * UDI_STAT_NOT_UNDERSTOOD and unknown ops UDI_STAT_NOT_SUPPORTED (the
 * meta-specific BAD_REQ is gone); a gone device answers
 * UDI_STAT_NOT_RESPONDING (the meta-specific GONE is gone); the event
 * cb carries a udi_x_mono_t; unbind completes queued requests with
 * UDI_STAT_TERMINATED; the return table udi_x_blk_ret_tbl.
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

#ifndef _UDI_X_BLK_H
#define _UDI_X_BLK_H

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

#ifndef UDI_X_BLK_VERSION
#error "UDI_X_BLK_VERSION must be defined."
#endif
#define UDI_X_BLK_VERSION_CURRENT	0x091	/* DRAFT 0.91 */
#if UDI_X_BLK_VERSION != UDI_X_BLK_VERSION_CURRENT
#error "Unsupported UDI_X_BLK_VERSION: this draft header is UDI_X_BLK_VERSION_CURRENT only (META_CATALOGUE.md 1.1)."
#endif

#define UDI_X_BLK_PROVIDER_OPS_NUM	1
#define UDI_X_BLK_CLIENT_OPS_NUM	2

#define UDI_X_BLK_INFO_CB_NUM		1	/* bind, unbind, info */
#define UDI_X_BLK_IO_CB_NUM		2
#define UDI_X_BLK_EVENT_CB_NUM		3

/* ---- status ----------------------------------------------------------------
 * Every outcome is the udi_status_t parameter of bind_ack, info_ack and
 * io_ack.  Core codes (META_CATALOGUE.md 1.3): UDI_OK; NOT_UNDERSTOOD
 * (a malformed request: a flag not allowed on the op, count over the
 * limit, a wrong WRITE buffer); NOT_SUPPORTED (an unknown op, or an op
 * whose flag the provider does not offer); BUSY (max_req exceeded);
 * NOT_RESPONDING (the device is gone: every request from then on);
 * TERMINATED (unbind, or a dead cross-process peer); TIMEOUT,
 * HW_PROBLEM, DATA_ERROR, RESOURCE_UNAVAIL (device failure after the
 * provider's own retries); ATTR_MISMATCH (bind: meta_version differs).
 * Meta-specific codes, for outcomes with no core equivalent, are below.
 * Codes 2 and 7 were BAD_REQ and GONE in 0.90: retired, never reused.
 */
#define UDI_X_BLK_STAT_RANGE		(1 | UDI_STAT_META_SPECIFIC)
#define UDI_X_BLK_STAT_READ_ONLY	(3 | UDI_STAT_META_SPECIFIC)
#define UDI_X_BLK_STAT_MEDIUM		(4 | UDI_STAT_META_SPECIFIC)
#define UDI_X_BLK_STAT_NO_MEDIUM	(5 | UDI_STAT_META_SPECIFIC)
#define UDI_X_BLK_STAT_MEDIA_CHANGED	(6 | UDI_STAT_META_SPECIFIC)

/* ---- info: bind_req/ack, unbind_req/ack, info_req/ack -------------------
 * bind_req: the client sets meta_version (its UDI_X_BLK_VERSION) and
 * zeroes max_req, n_ind and instance_flags; nothing else is read.
 * bind_ack and info_ack fill every field (meta_version: the provider's).
 * A provider answers a meta_version other than its own with
 * UDI_STAT_ATTR_MISMATCH.  unbind uses the same cb; its fields are
 * ignored.
 */

/* flags */
#define UDI_X_BLK_F_READ_ONLY		0x0001	/* writes fail READ_ONLY */
#define UDI_X_BLK_F_REMOVABLE		0x0002	/* the medium can change */
#define UDI_X_BLK_F_NO_MEDIUM		0x0004	/* blocks == 0 */
#define UDI_X_BLK_F_GONE		0x0008	/* final */
#define UDI_X_BLK_F_FLUSH		0x0010	/* volatile write cache */
#define UDI_X_BLK_F_FUA			0x0020	/* FUA is native (cheap) */
#define UDI_X_BLK_F_DISCARD		0x0040	/* DISCARD offered */
#define UDI_X_BLK_F_WRITE_ZEROES	0x0080	/* WRITE_ZEROES offered */
#define UDI_X_BLK_F_ROTATIONAL		0x0100	/* seek cost: a hint */
#define UDI_X_BLK_F_ZONED		0x0200	/* reserved: never in 0.9x */

#define UDI_X_BLK_IDENT_LEN		32

/* the most bytes one READ or WRITE carries: max_transfer * block_size
 * never exceeds it (one record under a 1 MiB call limit) */
#define UDI_X_BLK_MAX_XFER_BYTES	0x100000

typedef struct {
	udi_cb_t	gcb;
	/* bind header (META_CATALOGUE.md 1.2, UDI_X_BIND_HDR_LAYOUT) */
	udi_ubit16_t	meta_version;	/* req: client's; ack: provider's */
	udi_ubit8_t	max_req;	/* ack: io requests the client may
					   have outstanding, >= 1 */
	udi_ubit8_t	n_ind;		/* ack: 1 (the one event cb) */
	udi_ubit32_t	instance_flags;	/* ack: UDI_X_INST_REMOVABLE if the
					   device can go (hot-unplug) */
	/* the device */
	udi_ubit32_t	flags;		/* UDI_X_BLK_F_* */
	udi_ubit32_t	block_size;	/* bytes: power of 2, 512..65536 */
	udi_ubit32_t	blocks_lo;	/* capacity in blocks */
	udi_ubit32_t	blocks_hi;
	udi_ubit32_t	media_gen;	/* bumped when the medium or capacity
					   may have changed; != 0 */
	udi_ubit32_t	max_transfer;	/* blocks per READ/WRITE, >= 1 */
	udi_ubit32_t	opt_transfer;	/* blocks, hint; 0: unknown */
	udi_ubit32_t	max_discard;	/* blocks per DISCARD/WRITE_ZEROES */
	udi_ubit32_t	discard_gran;	/* blocks, hint; 0: 1 */
	udi_ubit16_t	align_offset;	/* blocks: first physically aligned
					   LBA (hint) */
	udi_ubit8_t	phys_shift;	/* physical = block_size << shift */
	udi_ubit8_t	reserved;
	udi_ubit8_t	ident[UDI_X_BLK_IDENT_LEN];	/* UTF-8 (device
					   data, e.g. SCSI INQUIRY ASCII),
					   NUL-padded; "" if none */
} udi_x_blk_info_cb_t;

/* ---- io: io_req / io_ack -------------------------------------------------
 * One contiguous range.  data_buf: see the op table.  The client fills
 * op, flags, lba, count, media_gen and data_buf; the provider returns
 * done, detail and data_buf (and the status as io_ack's parameter) and
 * leaves the request fields as they were.  `op' must stay the first byte
 * of the meta part: the layouts' buffer preserve tests read it at
 * offset 0.  data_buf is at most max_transfer * block_size bytes
 * (<= UDI_X_BLK_MAX_XFER_BYTES).
 */
#define UDI_X_BLK_OP_READ		1	/* buf: filled, count*bs */
#define UDI_X_BLK_OP_WRITE		2	/* buf: exactly count*bs */
#define UDI_X_BLK_OP_FLUSH		3	/* no buf; lba, count 0 */
#define UDI_X_BLK_OP_DISCARD		4	/* no buf (F_DISCARD) */
#define UDI_X_BLK_OP_WRITE_ZEROES	5	/* no buf (F_WRITE_ZEROES) */
/* 16..31 reserved for zoned operations; any other op: NOT_SUPPORTED */

#define UDI_X_BLK_IO_FUA		0x01	/* WRITE, WRITE_ZEROES */

typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	op;		/* UDI_X_BLK_OP_*; offset 0 */
	udi_ubit8_t	flags;		/* UDI_X_BLK_IO_* */
	udi_ubit16_t	reserved;
	udi_ubit32_t	lba_lo;
	udi_ubit32_t	lba_hi;
	udi_ubit32_t	count;		/* blocks */
	udi_ubit32_t	media_gen;	/* expected; 0: any */
	udi_ubit32_t	done;		/* ack: blocks complete from lba */
	udi_ubit32_t	detail;		/* ack: diagnostics only (SCSI:
					   key << 16 | asc << 8 | ascq) */
	udi_buf_t	*data_buf;
} udi_x_blk_io_cb_t;

/* ---- events: event_ind / event_res ----------------------------------------
 * The provider allocates exactly one event cb per bound child channel
 * (n_ind 1), sends it when something happens, and coalesces further
 * events until event_res returns it; GONE supersedes CHANGED.  GONE is
 * sent only after every request outstanding at that moment has been
 * completed with UDI_STAT_NOT_RESPONDING (META_CATALOGUE.md 1.4); the
 * client returns the cb promptly, so the provider never needs a second
 * one for GONE.
 */
#define UDI_X_BLK_EV_CHANGED		1	/* re-read info; a new media_gen:
						   new medium or capacity */
#define UDI_X_BLK_EV_GONE		2	/* final */

typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	event;		/* UDI_X_BLK_EV_* */
	udi_ubit8_t	reserved[3];
	udi_ubit32_t	media_gen;	/* the provider's, now */
	udi_x_mono_t	when;		/* when the provider saw it; {0, 0}:
					   unknown (META_CATALOGUE.md 1.6) */
} udi_x_blk_event_cb_t;

/*
 * Power (META_CATALOGUE.md 1.8): no ops.  On udi_devmgmt_req SUSPEND a
 * provider finishes the commands it has passed to the device, writes
 * back a volatile cache, and holds requests that arrive or are queued
 * (up to max_req) until RESUME; none is failed because of the suspend.
 * On RESUME it checks the device again: if the medium or capacity may
 * have changed (removable media, a device that lost power) it bumps
 * media_gen and sends EV_CHANGED.  The client sets no state, so there is
 * no STATE_LOST flag and nothing to replay.
 */

/* ---- operations ------------------------------------------------------ */

typedef void udi_x_blk_bind_req_op_t(udi_x_blk_info_cb_t *cb);
typedef void udi_x_blk_bind_ack_op_t(udi_x_blk_info_cb_t *cb,
				     udi_status_t status);
typedef void udi_x_blk_unbind_req_op_t(udi_x_blk_info_cb_t *cb);
typedef void udi_x_blk_unbind_ack_op_t(udi_x_blk_info_cb_t *cb);
typedef void udi_x_blk_info_req_op_t(udi_x_blk_info_cb_t *cb);
typedef void udi_x_blk_info_ack_op_t(udi_x_blk_info_cb_t *cb,
				     udi_status_t status);
typedef void udi_x_blk_io_req_op_t(udi_x_blk_io_cb_t *cb);
typedef void udi_x_blk_io_ack_op_t(udi_x_blk_io_cb_t *cb,
				   udi_status_t status);
typedef void udi_x_blk_event_ind_op_t(udi_x_blk_event_cb_t *cb);
typedef void udi_x_blk_event_res_op_t(udi_x_blk_event_cb_t *cb);

udi_x_blk_bind_req_op_t		udi_x_blk_bind_req;
udi_x_blk_bind_ack_op_t		udi_x_blk_bind_ack;
udi_x_blk_unbind_req_op_t	udi_x_blk_unbind_req;
udi_x_blk_unbind_ack_op_t	udi_x_blk_unbind_ack;
udi_x_blk_info_req_op_t		udi_x_blk_info_req;
udi_x_blk_info_ack_op_t		udi_x_blk_info_ack;
udi_x_blk_io_req_op_t		udi_x_blk_io_req;
udi_x_blk_io_ack_op_t		udi_x_blk_io_ack;
udi_x_blk_event_ind_op_t	udi_x_blk_event_ind;
udi_x_blk_event_res_op_t	udi_x_blk_event_res;

/* provider (block device) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_blk_bind_req_op_t		*bind_req_op;
	udi_x_blk_unbind_req_op_t	*unbind_req_op;
	udi_x_blk_info_req_op_t		*info_req_op;
	udi_x_blk_io_req_op_t		*io_req_op;
	udi_x_blk_event_res_op_t	*event_res_op;
} udi_x_blk_provider_ops_t;

/* client ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_blk_bind_ack_op_t		*bind_ack_op;
	udi_x_blk_unbind_ack_op_t	*unbind_ack_op;
	udi_x_blk_info_ack_op_t		*info_ack_op;
	udi_x_blk_io_ack_op_t		*io_ack_op;
	udi_x_blk_event_ind_op_t	*event_ind_op;
} udi_x_blk_client_ops_t;

/* return and replay table (META_CATALOGUE.md 1.9), in udi_x_blk.c: no
 * op is state-setting, so nothing is replayed */
extern const udi_x_ret_entry_t udi_x_blk_ret_tbl[];

#endif /* _UDI_X_BLK_H */
