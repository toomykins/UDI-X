/*
 * meta/mmc/udi_x_mmc.h -- SD/MMC Host Metalanguage (udi_x_mmc)
 *
 * DRAFT, version 0.91 (UDI_X_MMC_VERSION 0x091), pending design review.
 * Not a Project UDI specification: a project extension in the udi_x_*
 * namespace.  See META_CATALOGUE.md Part 1 for shared conventions.
 *
 * What it carries: the protocol between an SD/MMC host controller and
 * the driver of whatever sits in its slot -- commands and responses,
 * block data transfers, bus parameters (clock, width, timing, signal
 * voltage, power) and slot events (card detect; SDIO card interrupts
 * reserved).  The host knows nothing about cards: it moves one command
 * (with optional data) at a time and reports what the bus did.  Card
 * initialisation, CSD/EXT_CSD parsing, retries and the block interface
 * are the card driver's (drivers/udi_sdmmc).
 *
 * Roles (the orientation of udi_x_blk and udi_scsi):
 *   provider  the host controller driver (drivers/udi_sdhci,
 *             drivers/udi_sunxi_mmc): the parent.  It enumerates one
 *             child per slot, at bind, whether or not a card is in it.
 *   client    the slot's driver (drivers/udi_sdmmc): the child.  It
 *             binds with bind_req and issues every other request.
 *
 * Every cb field is a fixed-size UDI integer except the one udi_buf_t in
 * the command cb: no pointers, no 64-bit fields, no unions, so the
 * visible layouts describe the cbs completely and a channel can cross
 * processes (META_CATALOGUE.md 1.11).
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

#ifndef _UDI_X_MMC_H
#define _UDI_X_MMC_H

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

#ifndef UDI_X_MMC_VERSION
#error "UDI_X_MMC_VERSION must be defined."
#endif
#define UDI_X_MMC_VERSION_CURRENT	0x091	/* DRAFT 0.91 */
#if UDI_X_MMC_VERSION != UDI_X_MMC_VERSION_CURRENT
#error "Unsupported UDI_X_MMC_VERSION: this draft header is UDI_X_MMC_VERSION_CURRENT only (META_CATALOGUE.md 1.1)."
#endif

#define UDI_X_MMC_PROVIDER_OPS_NUM	1
#define UDI_X_MMC_CLIENT_OPS_NUM	2

#define UDI_X_MMC_INFO_CB_NUM		1	/* bind, unbind */
#define UDI_X_MMC_CMD_CB_NUM		2
#define UDI_X_MMC_IOS_CB_NUM		3
#define UDI_X_MMC_EVENT_CB_NUM		4

/*
 * Enumeration attributes of a slot child (the host sets them; a card
 * driver's udiprops `device' line matches mmc_kind):
 *   mmc_kind        STRING  "slot"
 *   mmc_slot        UBIT32  slot index on this host, from 0
 *   mmc_removable   BOOLEAN FALSE for a soldered device (eMMC, DT
 *                           `non-removable'); also UDI_X_MMC_CAP_NONREMOVABLE
 *   identifier      STRING  "mmc-slot"
 *   address_locator STRING  the slot index in decimal
 */
#define UDI_X_MMC_A_KIND		"mmc_kind"
#define UDI_X_MMC_KIND_SLOT		"slot"
#define UDI_X_MMC_A_SLOT		"mmc_slot"
#define UDI_X_MMC_A_REMOVABLE		"mmc_removable"

/* ---- meta-specific status values ---------------------------------------
 * Generic statuses also used
 * (META_CATALOGUE.md 1.3): UDI_OK, UDI_STAT_NOT_SUPPORTED (a capability
 * the host lacks: 8-bit bus, 1.8 V, a response type, PIO block sizes),
 * UDI_STAT_NOT_UNDERSTOOD (a malformed request: opcode > 63, unknown
 * `data', 0 blocks or block size, data with RSP_NONE, beyond the bind
 * ack's max_blocks/max_blk_len, a WRITE buffer of the wrong size),
 * UDI_STAT_INVALID_STATE (a command with the clock off or power down),
 * UDI_STAT_HW_PROBLEM (the controller misbehaved; it has been reset),
 * UDI_STAT_TERMINATED (the client unbound or the host is going away),
 * UDI_STAT_NOT_RESPONDING (the controller is gone),
 * UDI_STAT_BUSY (beyond max_req outstanding).
 */
#define UDI_X_MMC_STAT_CMD_TIMEOUT	(1 | UDI_STAT_META_SPECIFIC)
	/* no response (no card, wrong voltage, unsupported command) */
#define UDI_X_MMC_STAT_CMD_CRC		(2 | UDI_STAT_META_SPECIFIC)
#define UDI_X_MMC_STAT_CMD_ERROR	(3 | UDI_STAT_META_SPECIFIC)
	/* end bit, index mismatch, conflict */
#define UDI_X_MMC_STAT_DATA_TIMEOUT	(4 | UDI_STAT_META_SPECIFIC)
	/* also: busy (R1b) not released in time */
#define UDI_X_MMC_STAT_DATA_CRC		(5 | UDI_STAT_META_SPECIFIC)
#define UDI_X_MMC_STAT_DATA_ERROR	(6 | UDI_STAT_META_SPECIFIC)
	/* end bit, FIFO under/overrun, DMA error */
#define UDI_X_MMC_STAT_NO_CARD		(7 | UDI_STAT_META_SPECIFIC)
	/* the slot is empty (card detect): nothing was sent; or
	   the card was removed during the command */
#define UDI_X_MMC_STAT_CARD_CHANGED	(8 | UDI_STAT_META_SPECIFIC)
	/* cmd's slot_gen is not the slot's: nothing was sent */

/* ---- info: bind_req/ack, unbind_req/ack ---------------------------------
 * bind_req: the client sets meta_version and nothing else; a provider
 * of another draft answers UDI_STAT_ATTR_MISMATCH with its own
 * meta_version.  bind_ack fills every field.  unbind uses the same cb;
 * its fields are ignored.  At unbind_req the host completes every
 * outstanding cmd and ios request UDI_STAT_TERMINATED (META_CATALOGUE.md
 * 1.5), powers the slot off and acks once its event cb is back.
 */

/* caps */
#define UDI_X_MMC_CAP_4BIT		0x00000001	/* 4-bit data bus */
#define UDI_X_MMC_CAP_8BIT		0x00000002	/* 8-bit (eMMC) */
#define UDI_X_MMC_CAP_SD_HS		0x00000004	/* SD high speed 50 MHz */
#define UDI_X_MMC_CAP_MMC_HS		0x00000008	/* MMC high speed 52 MHz */
#define UDI_X_MMC_CAP_CD		0x00000010	/* card detect works:
							   events are sent */
#define UDI_X_MMC_CAP_WP		0x00000020	/* write-protect switch
							   is reported */
#define UDI_X_MMC_CAP_NONREMOVABLE	0x00000040	/* soldered: assume
							   present, no events */
#define UDI_X_MMC_CAP_1V8		0x00000080	/* can switch signalling
							   to 1.8 V */
#define UDI_X_MMC_CAP_AUTO_STOP		0x00000100	/* DATA_F_STOP done by
							   hardware (info) */
#define UDI_X_MMC_CAP_SET_COUNT		0x00000200	/* DATA_F_SET_COUNT
							   accepted */
#define UDI_X_MMC_CAP_BUSY_DETECT	0x00000400	/* R1b busy waited on
							   by the host */
#define UDI_X_MMC_CAP_MMC_DDR52		0x00000800	/* reserved in 0.9 */
#define UDI_X_MMC_CAP_UHS		0x00001000	/* reserved in 0.9 */
#define UDI_X_MMC_CAP_SDIO_IRQ		0x00002000	/* reserved in 0.9 */

/* state: in bind_ack, ios_ack and event_ind */
#define UDI_X_MMC_ST_PRESENT		0x01	/* a card is in the slot */
#define UDI_X_MMC_ST_WP			0x02	/* write-protect switch on */
#define UDI_X_MMC_ST_POWERED		0x04	/* VDD is on */

typedef struct {
	udi_cb_t	gcb;
	/* bind header (UDI_X_BIND_HDR_LAYOUT, META_CATALOGUE.md 1.2) */
	udi_ubit16_t	meta_version;	/* req: client's; ack: provider's */
	udi_ubit8_t	max_req;	/* ack: cmd_reqs the host queues,
					   >= 1 (was queue_depth) */
	udi_ubit8_t	n_ind;		/* ack: event cbs it keeps (1 with
					   CAP_CD, else 0) */
	udi_ubit32_t	instance_flags;	/* ack: UDI_X_INST_REMOVABLE unless
					   CAP_NONREMOVABLE */
	/* mmc */
	udi_ubit8_t	slot;		/* this slot's index */
	udi_ubit8_t	state;		/* UDI_X_MMC_ST_* now */
	udi_ubit16_t	reserved;	/* 0 */
	udi_ubit32_t	caps;		/* UDI_X_MMC_CAP_* */
	udi_ubit32_t	ocr_avail;	/* OCR voltage window bits 7..23 the
					   slot can supply (bit 7: 1.65-1.95,
					   bit 20: 3.2-3.3, bit 21: 3.3-3.4) */
	udi_ubit32_t	f_min;		/* Hz: lowest card clock (<= 400 kHz) */
	udi_ubit32_t	f_max;		/* Hz: highest card clock */
	udi_ubit32_t	max_blocks;	/* blocks per data command, >= 1 */
	udi_ubit16_t	max_blk_len;	/* bytes: largest block, >= 512 */
	udi_ubit16_t	reserved2;	/* 0 */
	udi_ubit32_t	slot_gen;	/* card generation now, != 0 */
} udi_x_mmc_info_cb_t;

/* ---- cmd: cmd_req / cmd_ack ----------------------------------------------
 * One command, with an optional block data phase.  The client fills
 * every field before `resp'; the host returns resp, done, detail and
 * data_buf (and the status as cmd_ack's parameter) and leaves the
 * request fields as they were.  `data' must stay the first byte of the
 * meta part: the layouts' buffer preserve tests read it at offset 0.
 */
#define UDI_X_MMC_DATA_NONE		0
#define UDI_X_MMC_DATA_READ		1	/* card -> host; buf filled */
#define UDI_X_MMC_DATA_WRITE		2	/* host -> card; buf exactly
						   blocks * blksz bytes */

/* data_flags */
#define UDI_X_MMC_DATA_F_STOP		0x01	/* end an open-ended multiple
						   block transfer with CMD12
						   (R1b), also after an error */
#define UDI_X_MMC_DATA_F_SET_COUNT	0x02	/* send CMD23 (arg sbc_arg)
						   before the command
						   (CAP_SET_COUNT) */

/* resp: response type, the SD/MMC names */
#define UDI_X_MMC_RSP_NONE		0
#define UDI_X_MMC_RSP_R1		1	/* 48 bit, CRC, index */
#define UDI_X_MMC_RSP_R1B		2	/* R1, then busy on DAT0 */
#define UDI_X_MMC_RSP_R2		3	/* 136 bit (CID, CSD), CRC */
#define UDI_X_MMC_RSP_R3		4	/* 48 bit, no CRC, no index
						   (OCR; also SD R4/MMC R4) */
#define UDI_X_MMC_RSP_R6		5	/* as R1 (SD RCA) */
#define UDI_X_MMC_RSP_R7		6	/* as R1 (SD CMD8) */
#define UDI_X_MMC_RSP_R5		7	/* as R1 (SDIO, reserved) */

typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	data;		/* UDI_X_MMC_DATA_*; offset 0 */
	udi_ubit8_t	data_flags;	/* UDI_X_MMC_DATA_F_* */
	udi_ubit8_t	opcode;		/* command index 0..63 */
	udi_ubit8_t	resp_type;	/* UDI_X_MMC_RSP_* */
	udi_ubit32_t	arg;
	udi_ubit16_t	blksz;		/* bytes per block: 1..max_blk_len */
	udi_ubit16_t	reserved;
	udi_ubit32_t	blocks;		/* 1..max_blocks; 0 with DATA_NONE */
	udi_ubit32_t	sbc_arg;	/* CMD23 argument (DATA_F_SET_COUNT) */
	udi_ubit32_t	timeout_ms;	/* busy / data timeout; 0: the
					   host's default (>= 1 s, R1b and
					   writes >= 3 s) */
	udi_ubit32_t	slot_gen;	/* expected; 0: any */
	udi_ubit32_t	resp[4];	/* ack.  Short responses: resp[0] is
					   bits 39..8 (the 32-bit card
					   status / OCR / RCA field).  R2:
					   resp[0] = bits 127..96 of the
					   register (CID/CSD) ... resp[3] =
					   bits 31..0, with bits 7..0 (CRC7
					   and end bit) zero */
	udi_ubit32_t	done;		/* ack: blocks transferred without
					   error (reads: valid in data_buf) */
	udi_ubit32_t	stop_resp;	/* ack: card status from the CMD12
					   sent for DATA_F_STOP; 0 if none */
	udi_ubit32_t	detail;		/* ack: host diagnostics only (e.g.
					   SDHCI's error interrupt status) */
	udi_buf_t	*data_buf;	/* NULL with DATA_NONE */
} udi_x_mmc_cmd_cb_t;

/* ---- ios: ios_req / ios_ack ---------------------------------------------
 * Bus parameters, applied in the order power, voltage, width, timing,
 * clock.  The client fills the request fields; the ack returns the
 * clock actually set and the slot state.  A request the host cannot do
 * fails UDI_STAT_NOT_SUPPORTED and changes nothing.
 */
#define UDI_X_MMC_POWER_OFF		0
#define UDI_X_MMC_POWER_ON		1	/* VDD on at `vdd' */

#define UDI_X_MMC_TIMING_LEGACY		0	/* default speed, <= 25 MHz */
#define UDI_X_MMC_TIMING_SD_HS		1	/* SD high speed */
#define UDI_X_MMC_TIMING_MMC_HS		2	/* MMC high speed */
/* 3..15 reserved: DDR52, HS200, HS400, UHS SDR12..SDR104, DDR50 */

#define UDI_X_MMC_SIGNAL_330		0
#define UDI_X_MMC_SIGNAL_180		1	/* CAP_1V8 */

typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	power;		/* UDI_X_MMC_POWER_* */
	udi_ubit8_t	vdd;		/* OCR bit number of the chosen
					   window (e.g. 20); with POWER_ON */
	udi_ubit8_t	bus_width;	/* 1, 4 or 8 */
	udi_ubit8_t	timing;		/* UDI_X_MMC_TIMING_* */
	udi_ubit8_t	signal;		/* UDI_X_MMC_SIGNAL_* */
	udi_ubit8_t	state;		/* ack: UDI_X_MMC_ST_* */
	udi_ubit16_t	reserved;
	udi_ubit32_t	clock;		/* req: Hz wanted, 0 = stop; ack: Hz
					   set (<= wanted) */
	udi_ubit32_t	slot_gen;	/* ack: the slot's now */
} udi_x_mmc_ios_cb_t;

/* ---- events: event_ind / event_res ----------------------------------------
 * The host allocates exactly one event cb per bound slot channel, sends
 * it when card detect changes (CAP_CD), and coalesces further changes
 * until event_res returns it: the cb always carries the latest state.
 */
#define UDI_X_MMC_EV_CARD		1	/* card detect changed:
						   state, slot_gen are new */
#define UDI_X_MMC_EV_SDIO_IRQ		2	/* reserved */
#define UDI_X_MMC_EV_GONE		3	/* the controller is gone
						   and this is the
						   last event; state 0 */

typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	event;		/* UDI_X_MMC_EV_* */
	udi_ubit8_t	state;		/* UDI_X_MMC_ST_* now */
	udi_ubit8_t	reserved[2];
	udi_ubit32_t	slot_gen;	/* now */
} udi_x_mmc_event_cb_t;

/* ---- operations ------------------------------------------------------ */

typedef void udi_x_mmc_bind_req_op_t(udi_x_mmc_info_cb_t *cb);
typedef void udi_x_mmc_bind_ack_op_t(udi_x_mmc_info_cb_t *cb,
				     udi_status_t status);
typedef void udi_x_mmc_unbind_req_op_t(udi_x_mmc_info_cb_t *cb);
typedef void udi_x_mmc_unbind_ack_op_t(udi_x_mmc_info_cb_t *cb);
typedef void udi_x_mmc_cmd_req_op_t(udi_x_mmc_cmd_cb_t *cb);
typedef void udi_x_mmc_cmd_ack_op_t(udi_x_mmc_cmd_cb_t *cb,
				    udi_status_t status);
typedef void udi_x_mmc_ios_req_op_t(udi_x_mmc_ios_cb_t *cb);
typedef void udi_x_mmc_ios_ack_op_t(udi_x_mmc_ios_cb_t *cb,
				    udi_status_t status);
typedef void udi_x_mmc_event_ind_op_t(udi_x_mmc_event_cb_t *cb);
typedef void udi_x_mmc_event_res_op_t(udi_x_mmc_event_cb_t *cb);

udi_x_mmc_bind_req_op_t		udi_x_mmc_bind_req;
udi_x_mmc_bind_ack_op_t		udi_x_mmc_bind_ack;
udi_x_mmc_unbind_req_op_t	udi_x_mmc_unbind_req;
udi_x_mmc_unbind_ack_op_t	udi_x_mmc_unbind_ack;
udi_x_mmc_cmd_req_op_t		udi_x_mmc_cmd_req;
udi_x_mmc_cmd_ack_op_t		udi_x_mmc_cmd_ack;
udi_x_mmc_ios_req_op_t		udi_x_mmc_ios_req;
udi_x_mmc_ios_ack_op_t		udi_x_mmc_ios_ack;
udi_x_mmc_event_ind_op_t	udi_x_mmc_event_ind;
udi_x_mmc_event_res_op_t	udi_x_mmc_event_res;

/* provider (host controller) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_mmc_bind_req_op_t		*bind_req_op;
	udi_x_mmc_unbind_req_op_t	*unbind_req_op;
	udi_x_mmc_cmd_req_op_t		*cmd_req_op;
	udi_x_mmc_ios_req_op_t		*ios_req_op;
	udi_x_mmc_event_res_op_t	*event_res_op;
} udi_x_mmc_provider_ops_t;

/* client (slot driver) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_mmc_bind_ack_op_t		*bind_ack_op;
	udi_x_mmc_unbind_ack_op_t	*unbind_ack_op;
	udi_x_mmc_cmd_ack_op_t		*cmd_ack_op;
	udi_x_mmc_ios_ack_op_t		*ios_ack_op;
	udi_x_mmc_event_ind_op_t	*event_ind_op;
} udi_x_mmc_client_ops_t;

extern const udi_x_ret_entry_t udi_x_mmc_ret_tbl[];

#endif /* _UDI_X_MMC_H */
