/*
 * meta/audio/udi_x_audio.h -- Audio Metalanguage (udi_x_audio)
 *
 * DRAFT 0.91 (UDI_X_AUDIO_VERSION_CURRENT 0x091).  Layouts may change
 * between draft minors (META_CATALOGUE.md 1.1).
 *
 * An extension to UDI 1.01 for this project (not a Project UDI
 * specification), in the udi_x_* namespace for new metalanguages
 * (DRIVER_SPLIT.md "Extending UDI").  The design and its rationale are in
 * HDA_DESIGN.md §4; the normative text is meta/audio/UDI_X_AUDIO.md, and
 * this header must stay consistent with it.  The conventions every
 * udi_x_* meta follows (bind header, status codes, time, gone, power,
 * return table) are META_CATALOGUE.md Part 1.  Library: udi_x_audio.c
 * (marshalling stubs, visible layouts, return/replay table); static
 * properties: udiprops.txt.  First provider: drivers/udi_hda; first
 * client: the host audio mapper.
 *
 * Roles:
 *   provider  an audio device driver (first: udi_hda): the parent.  It
 *             enumerates one child per audio function (an HDA codec's
 *             audio function group; a USB audio interface collection...)
 *   client    the OS audio mapper: the child, bound per audio function
 *
 * The provider owns every hardware decision: codec parsing, path
 * finding, quirks, amplifier steps, the DMA ring.  The client owns every
 * policy decision: mixing, resampling, format conversion, routing
 * between endpoints, volume persistence (HDA_DESIGN.md §5).  The
 * provider never converts samples: it advertises the exact layout its
 * hardware takes.
 *
 * Model (HDA_DESIGN.md §4.1):
 *   endpoint  a point where PCM frames enter or leave the function (one
 *             HDA converter, or a set of them that run together).  At
 *             most one stream per endpoint at a time.
 *   terminal  a physical connection (jack, built-in speaker, built-in
 *             mic, HDMI sink).  An endpoint reaches one or more
 *             terminals; terminal types come from the usage table below.
 *   control   a typed value attached to the function, an endpoint or a
 *             terminal (volume, mute, jack presence, input select...),
 *             identified by a usage code, HID-style, so a client needs no
 *             per-driver names.
 *   stream    an open endpoint with a format; PCM travels in udi_buf_t
 *             data cbs, one per period (message per period, §4.4).
 *
 * Ownership (META_CATALOGUE.md 1.10):
 *
 *   op              cb allocated by     returned by     buffer
 *   bind_req        env (bind cb)       bind_ack        -
 *   unbind_req      client (bind cb)    unbind_ack      -
 *   endpoint_req    client              endpoint_ack    -
 *   terminal_req    client              terminal_ack    -
 *   control_req     client              control_ack     -
 *   stream_req      client              stream_ack      -
 *   data_req        client (posted)     data_ack        playback: the
 *                                                       client's frames
 *                                                       go to the
 *                                                       provider, which
 *                                                       may keep or free
 *                                                       them (ack buf may
 *                                                       be NULL); capture:
 *                                                       the req carries
 *                                                       no data, the ack
 *                                                       brings a buffer
 *                                                       the client owns
 *   event_ind       provider (at bind)  event_res       -
 *
 * Every ack and event_res returns the cb to its sender, which frees it
 * or reuses it.  The client frees its cbs after unbind_ack; the provider
 * frees its event cbs before unbind_ack, once every one is back.
 *
 * Status (META_CATALOGUE.md 1.3): every ack carries the outcome as its
 * udi_status_t parameter, a UDI core code:
 *   UDI_OK                    done
 *   UDI_STAT_NOT_UNDERSTOOD   bad id, op or argument (malformed)
 *   UDI_STAT_NOT_SUPPORTED    unknown op, or a format/rate/channel
 *                             count/flag the endpoint does not offer
 *   UDI_STAT_RESOURCE_UNAVAIL the endpoint (or its exclusive group) is
 *                             streaming, or no stream descriptor/DMA is
 *                             free
 *   UDI_STAT_BUSY             the client has more than max_req requests
 *                             outstanding
 *   UDI_STAT_INVALID_STATE    op not valid in the stream's state
 *   UDI_STAT_ABORTED          data cb returned by FLUSH or CLOSE
 *   UDI_STAT_TERMINATED       data cb returned by unbind
 *   UDI_STAT_HW_PROBLEM       hardware error (DMA, codec not answering)
 *   UDI_STAT_NOT_RESPONDING   the function went away (hot-unplug); every
 *                             later request gets it too
 * bind_ack: UDI_OK, UDI_STAT_CANNOT_BIND, UDI_STAT_ATTR_MISMATCH (the
 * client's meta_version is not the provider's).
 *
 * Gone (META_CATALOGUE.md 1.4): a provider that sets
 * UDI_X_INST_REMOVABLE keeps one event cb in reserve from bind time; on
 * removal it completes every outstanding request with
 * UDI_STAT_NOT_RESPONDING, sends UDI_X_AUDIO_EV_GONE on the reserved
 * cb, and answers every later request NOT_RESPONDING until unbind.
 *
 * Power (META_CATALOGUE.md 1.8): system suspend is udi_devmgmt_req
 * (SUSPEND / RESUME), never an op of this meta.  On SUSPEND each running
 * stream stops; its queued data cbs stay queued; other requests are
 * held.  On RESUME the provider restores the codec state and every
 * control the client set (amplifiers, pin widgets, EAPD, AUTO_MUTE...),
 * does not restart streams, and sends UDI_X_AUDIO_EV_STREAM_ERROR
 * (value[0] UDI_STAT_ABORTED, value[1] UDI_X_AUDIO_SE_SUSPEND) for each
 * stream that was running; the client restarts it (START: the position
 * restarts at 0 and the next data ack has DF_DISCONT).  If the provider
 * could not restore client-set state, its first event after RESUME
 * carries UDI_X_AUDIO_EVF_STATE_LOST and the client re-sends its SETs.
 * Audio functions do not wake the machine (no SET_WAKE); headset buttons
 * are udi_x_input keys, not audio events.
 *
 * Every cb field is a fixed-size UDI type (no pointers but udi_buf_t, no
 * 64-bit integers, no unions), so the visible layouts are expressible
 * with UDI_DL_* and the cbs can cross a region or domain boundary.
 * 64-bit frame positions travel as two ubit32 halves.  Bounds: at most
 * 32 terminals and 32 endpoints per function (the masks; a provider
 * with more splits the function), at most 8 values per control cb
 * (first_channel pages wider controls), one period per data buffer
 * (period_max frames).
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

#ifndef _UDI_X_AUDIO_H
#define _UDI_X_AUDIO_H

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

#ifndef UDI_X_AUDIO_VERSION
#error "UDI_X_AUDIO_VERSION must be defined."
#endif
#define UDI_X_AUDIO_VERSION_CURRENT	0x091	/* DRAFT 0.91 */
#if UDI_X_AUDIO_VERSION != UDI_X_AUDIO_VERSION_CURRENT
#error "Unsupported UDI_X_AUDIO_VERSION: this draft header is UDI_X_AUDIO_VERSION_CURRENT only (META_CATALOGUE.md 1.1)."
#endif

/* ops_num roles (udi_meta_info template order) */
#define UDI_X_AUDIO_PROVIDER_OPS_NUM	1
#define UDI_X_AUDIO_CLIENT_OPS_NUM	2

/* cb_num (udi_cb_init_t.meta_cb_num) */
#define UDI_X_AUDIO_BIND_CB_NUM		1
#define UDI_X_AUDIO_ENDPOINT_CB_NUM	2
#define UDI_X_AUDIO_TERMINAL_CB_NUM	3
#define UDI_X_AUDIO_CONTROL_CB_NUM	4
#define UDI_X_AUDIO_STREAM_CB_NUM	5
#define UDI_X_AUDIO_DATA_CB_NUM		6
#define UDI_X_AUDIO_EVENT_CB_NUM	7

/* ======================================================================
 * Shared values
 * ====================================================================== */

/* Directions */
#define UDI_X_AUDIO_DIR_PLAYBACK	0	/* client -> device */
#define UDI_X_AUDIO_DIR_CAPTURE		1	/* device -> client */

/*
 * Sample formats: the meta's own definitions, not any hardware's.  Bit n
 * of a format mask means format code n.  Frames are interleaved in
 * channel order (chmap).  The provider advertises exactly the layouts its
 * hardware takes and never converts (the client converts: that is
 * policy).  Unless the name says _BE, multi-byte samples are
 * little-endian.  S32: a 32-bit container whose valid_bits (20, 24 or
 * 32) are the most significant bits, the rest zero (HDA's layout).
 * S24_LSB: 24 valid bits in the least significant bits of a 32-bit
 * container, sign-extended (many USB devices).
 */
#define UDI_X_AUDIO_FMT_U8		0	/* unsigned 8, 0x80 = silence */
#define UDI_X_AUDIO_FMT_S16		1	/* signed 16 */
#define UDI_X_AUDIO_FMT_S24_3		2	/* signed 24, packed in 3 bytes */
#define UDI_X_AUDIO_FMT_S32		3	/* signed 32 container, MSB-
						   justified, see valid_bits */
#define UDI_X_AUDIO_FMT_F32		4	/* IEEE 754 binary32, +-1.0 */
#define UDI_X_AUDIO_FMT_IEC61937	5	/* compressed bitstream in S16
						   frames (S/PDIF, HDMI) */
#define UDI_X_AUDIO_FMT_S24_LSB		6	/* signed 24 in 32, LSB-
						   justified, sign-extended */
#define UDI_X_AUDIO_FMT_S20_3		7	/* signed 20 in 3 bytes, LSB-
						   justified */
#define UDI_X_AUDIO_FMT_S16_BE		8
#define UDI_X_AUDIO_FMT_S24_3_BE	9
#define UDI_X_AUDIO_FMT_S32_BE		10

/*
 * Rates: bit n of a rate mask (the same order as HDA 1.0a's PCM size/rate
 * parameter, §7.3.4.7, which is also the usual set).  Hardware with a
 * continuous range sets UDI_X_AUDIO_RATE_CONT and rate_min/rate_max.
 */
#define UDI_X_AUDIO_RATE_8000		0x00000001
#define UDI_X_AUDIO_RATE_11025		0x00000002
#define UDI_X_AUDIO_RATE_16000		0x00000004
#define UDI_X_AUDIO_RATE_22050		0x00000008
#define UDI_X_AUDIO_RATE_32000		0x00000010
#define UDI_X_AUDIO_RATE_44100		0x00000020
#define UDI_X_AUDIO_RATE_48000		0x00000040
#define UDI_X_AUDIO_RATE_88200		0x00000080
#define UDI_X_AUDIO_RATE_96000		0x00000100
#define UDI_X_AUDIO_RATE_176400		0x00000200
#define UDI_X_AUDIO_RATE_192000		0x00000400
#define UDI_X_AUDIO_RATE_384000		0x00000800
#define UDI_X_AUDIO_RATE_CONT		0x80000000

/*
 * Channel positions (chmap entries): the public ALSA channel-map
 * numbering (SNDRV_CHMAP_*, include/uapi/sound/asound.h), so that an ALSA
 * bridge needs no table and 7.1.4 / CTA-861 layouts have names.
 */
#define UDI_X_AUDIO_CH_UNKNOWN	0	/* position unknown */
#define UDI_X_AUDIO_CH_NONE	0	/* unused chmap slot (past channels) */
#define UDI_X_AUDIO_CH_NA	1	/* not available: silent */
#define UDI_X_AUDIO_CH_MONO	2
#define UDI_X_AUDIO_CH_FL	3	/* front left */
#define UDI_X_AUDIO_CH_FR	4
#define UDI_X_AUDIO_CH_RL	5	/* rear (back) left */
#define UDI_X_AUDIO_CH_RR	6
#define UDI_X_AUDIO_CH_FC	7
#define UDI_X_AUDIO_CH_LFE	8
#define UDI_X_AUDIO_CH_SL	9	/* side left */
#define UDI_X_AUDIO_CH_SR	10
#define UDI_X_AUDIO_CH_RC	11	/* rear centre */
#define UDI_X_AUDIO_CH_FLC	12
#define UDI_X_AUDIO_CH_FRC	13
#define UDI_X_AUDIO_CH_RLC	14
#define UDI_X_AUDIO_CH_RRC	15
#define UDI_X_AUDIO_CH_FLW	16	/* front left wide */
#define UDI_X_AUDIO_CH_FRW	17
#define UDI_X_AUDIO_CH_FLH	18	/* front left high */
#define UDI_X_AUDIO_CH_FCH	19
#define UDI_X_AUDIO_CH_FRH	20
#define UDI_X_AUDIO_CH_TC	21	/* top centre */
#define UDI_X_AUDIO_CH_TFL	22
#define UDI_X_AUDIO_CH_TFR	23
#define UDI_X_AUDIO_CH_TFC	24
#define UDI_X_AUDIO_CH_TRL	25
#define UDI_X_AUDIO_CH_TRR	26
#define UDI_X_AUDIO_CH_TRC	27
#define UDI_X_AUDIO_CH_TFLC	28
#define UDI_X_AUDIO_CH_TFRC	29
#define UDI_X_AUDIO_CH_TSL	30
#define UDI_X_AUDIO_CH_TSR	31
#define UDI_X_AUDIO_CH_LLFE	32
#define UDI_X_AUDIO_CH_RLFE	33
#define UDI_X_AUDIO_CH_BC	34	/* bottom centre */
#define UDI_X_AUDIO_CH_BLC	35
#define UDI_X_AUDIO_CH_BRC	36
#define UDI_X_AUDIO_CH_MAX	8	/* chmap slots and control values
					   in a cb (see first_channel) */

/*
 * Terminal usages.  The numbers are the public USB Audio Class "Terminal
 * Types" (USB Device Class Definition for Terminal Types 1.0), reused as
 * a usage table so that a USB audio driver and an HDA driver describe a
 * headphone jack the same way.  0x0Fxx is this project's extension.
 * HDA_DESIGN.md §4.2 maps HDA "default device" values onto these.
 */
#define UDI_X_AUDIO_TT_UNDEFINED	0x0100
#define UDI_X_AUDIO_TT_MIC		0x0201
#define UDI_X_AUDIO_TT_MIC_DESKTOP	0x0202
#define UDI_X_AUDIO_TT_MIC_PERSONAL	0x0203
#define UDI_X_AUDIO_TT_MIC_ARRAY	0x0205
#define UDI_X_AUDIO_TT_SPEAKER		0x0301
#define UDI_X_AUDIO_TT_HEADPHONES	0x0302
#define UDI_X_AUDIO_TT_SPEAKER_DESKTOP	0x0304
#define UDI_X_AUDIO_TT_SPEAKER_LFE	0x0307
#define UDI_X_AUDIO_TT_HANDSET		0x0401
#define UDI_X_AUDIO_TT_HEADSET		0x0402
#define UDI_X_AUDIO_TT_PHONE_LINE	0x0501
#define UDI_X_AUDIO_TT_ANALOG		0x0601	/* analog connector */
#define UDI_X_AUDIO_TT_DIGITAL		0x0602	/* other digital interface */
#define UDI_X_AUDIO_TT_LINE		0x0603	/* line in / line out */
#define UDI_X_AUDIO_TT_LEGACY		0x0604	/* aux, legacy connector */
#define UDI_X_AUDIO_TT_SPDIF		0x0605
#define UDI_X_AUDIO_TT_CD		0x0703
#define UDI_X_AUDIO_TT_HDMI		0x0F01	/* project extension */
#define UDI_X_AUDIO_TT_DISPLAYPORT	0x0F02	/* project extension */

/* Terminal location (where it is), as two nibbles: place << 4 | side */
#define UDI_X_AUDIO_LOC_EXTERNAL	0x00	/* chassis jack */
#define UDI_X_AUDIO_LOC_INTERNAL	0x10	/* built in, not removable */
#define UDI_X_AUDIO_LOC_SEPARATE	0x20	/* separate chassis, dock */
#define UDI_X_AUDIO_LOC_OTHER		0x30
#define UDI_X_AUDIO_LOC_ANY		0x00	/* side unknown */
#define UDI_X_AUDIO_LOC_REAR		0x01
#define UDI_X_AUDIO_LOC_FRONT		0x02
#define UDI_X_AUDIO_LOC_LEFT		0x03
#define UDI_X_AUDIO_LOC_RIGHT		0x04
#define UDI_X_AUDIO_LOC_TOP		0x05
#define UDI_X_AUDIO_LOC_BOTTOM		0x06
#define UDI_X_AUDIO_LOC_LID		0x07	/* laptop lid (mic arrays) */

/* Terminal flags */
#define UDI_X_AUDIO_TF_JACK_DETECT	0x01	/* presence is reported (a
						   JACK_PRESENT control) */
#define UDI_X_AUDIO_TF_PRESENT		0x02	/* ack: present now (always
						   1 for fixed terminals) */
#define UDI_X_AUDIO_TF_FIXED		0x04	/* built in: cannot be
						   unplugged */
#define UDI_X_AUDIO_TF_HP_DRIVE		0x08	/* headphone amplifier */

/* "no such id" in id fields */
#define UDI_X_AUDIO_NONE		0xFFFF

/* ======================================================================
 * bind: the client binds to one audio function
 * ====================================================================== */

/* function flags (bind_ack) */
#define UDI_X_AUDIO_FF_HOTPLUG		0x0001	/* endpoints/terminals may
						   change (HDMI): watch for
						   UDI_X_AUDIO_EV_TOPOLOGY */
#define UDI_X_AUDIO_FF_AUTO_MUTE	0x0002	/* the provider implements
						   the AUTO_MUTE control */

/* bus_type (bind_ack): what function_id and subsystem_id mean */
#define UDI_X_AUDIO_BUS_UNKNOWN		0
#define UDI_X_AUDIO_BUS_HDA		1	/* function_id: codec vendor
						   ID parameter (vendor << 16
						   | device); subsystem_id:
						   F20; function_rev:
						   revision ID parameter */
#define UDI_X_AUDIO_BUS_USB		2	/* function_id: idVendor << 16
						   | idProduct; function_rev:
						   bcdDevice */
#define UDI_X_AUDIO_BUS_PLATFORM	3	/* SoC audio; ids from the
						   platform description */

/*
 * The bind header (meta_version .. instance_flags) is the common one
 * (META_CATALOGUE.md 1.2).  req: the client sets meta_version to
 * UDI_X_AUDIO_VERSION and the rest to 0; ack: the provider's version,
 * max_req (requests it accepts outstanding on this channel, data cbs
 * included; it answers UDI_STAT_BUSY only above that), n_ind (event cbs
 * it may have outstanding, the reserved GONE cb included) and
 * instance_flags (UDI_X_INST_REMOVABLE for hot-pluggable functions).
 */
typedef struct {
	udi_cb_t	gcb;
	udi_ubit16_t	meta_version;
	udi_ubit8_t	max_req;
	udi_ubit8_t	n_ind;
	udi_ubit32_t	instance_flags;
	/* ack */
	udi_ubit32_t	function_id;	/* bus-defined, see bus_type */
	udi_ubit32_t	function_rev;
	udi_ubit32_t	subsystem_id;
	udi_ubit16_t	n_endpoints;	/* <= 32 */
	udi_ubit16_t	n_terminals;	/* <= 32 */
	udi_ubit16_t	n_controls;
	udi_ubit16_t	flags;		/* UDI_X_AUDIO_FF_* */
	udi_ubit8_t	bus_type;	/* UDI_X_AUDIO_BUS_* */
	udi_ubit8_t	reserved[3];
} udi_x_audio_bind_cb_t;

/* ======================================================================
 * enumeration: endpoints and terminals (ids are 0..n-1, stable for the
 * life of the binding unless UDI_X_AUDIO_EV_TOPOLOGY says otherwise)
 * ====================================================================== */

/* endpoint flags (ep_flags) */
#define UDI_X_AUDIO_EPF_MAPPED_RING	0x0001	/* SF_MAPPED_RING is offered
						   (reserved: no provider
						   offers it in 0.91) */

/* clock_domain values; clock_flags */
#define UDI_X_AUDIO_CLK_OWN		0x0000	/* a clock of its own */
#define UDI_X_AUDIO_CLK_UNKNOWN		0xFFFF
#define UDI_X_AUDIO_CLKF_RATE_LOCKED	0x0001	/* opening one endpoint of
						   the domain at rate R forces
						   R on every endpoint of it
						   (UAC2 shared clock source) */

/*
 * The format space here is one product set: formats x rates x
 * channels_min..channels_max (valid_bits_max for S32).  n_fmtsets is
 * reserved for the paged format-set op (REVIEW_MEDIA A4): 0 in 0.91,
 * meaning "this cb's fields are the only set".  chmap names the first
 * UDI_X_AUDIO_CH_MAX channels of a channels_max-channel stream; wider
 * endpoints need the paged channel-map op planned for 0.92.
 *
 * Latency: hw_delay is the fixed delay, in frames, between the position
 * point and the terminal (codec, converter); ext_delay_ns the delay
 * outside the function (an HDMI sink's lip-sync latency), 0 if unknown;
 * either changing is announced with UDI_X_AUDIO_EV_DELAY.  The DMA
 * read-ahead before the position point is the stream's
 * transfer_frames (OPEN ack), not latency.
 */
typedef struct {
	udi_cb_t	gcb;
	udi_ubit16_t	id;		/* req */
	udi_ubit8_t	direction;	/* UDI_X_AUDIO_DIR_* */
	udi_ubit8_t	excl_group;	/* endpoints in one group (> 0)
					   cannot stream at once (shared
					   converter); 0 = none */
	udi_ubit32_t	formats;	/* mask of 1 << UDI_X_AUDIO_FMT_* */
	udi_ubit8_t	valid_bits_max;	/* for S32: largest valid_bits */
	udi_ubit8_t	channels_min;
	udi_ubit8_t	channels_max;
	udi_ubit8_t	n_fmtsets;	/* 0 (reserved, see above) */
	udi_ubit32_t	rates;		/* UDI_X_AUDIO_RATE_* */
	udi_ubit32_t	rate_min;	/* RATE_CONT only */
	udi_ubit32_t	rate_max;
	udi_ubit8_t	chmap[UDI_X_AUDIO_CH_MAX]; /* UDI_X_AUDIO_CH_* */
	udi_ubit32_t	terminals;	/* mask: terminal ids 0..31 this
					   endpoint reaches */
	udi_ubit32_t	period_min;	/* frames per period, limits */
	udi_ubit32_t	period_max;
	udi_ubit32_t	period_align;	/* period bytes % this == 0 (HDA:
					   128-byte BDL buffers) */
	udi_ubit16_t	periods_max;	/* periods the provider can queue
					   in its own ring */
	udi_ubit16_t	ep_flags;	/* UDI_X_AUDIO_EPF_* */
	udi_ubit32_t	hw_delay;	/* frames after the position point */
	udi_ubit32_t	ext_delay_ns;	/* outside the function; 0 unknown */
	udi_ubit16_t	clock_domain;	/* endpoints with equal non-zero
					   values share one sample clock
					   (HDA: one per controller, the
					   link's BCLK); UDI_X_AUDIO_CLK_* */
	udi_ubit16_t	clock_flags;	/* UDI_X_AUDIO_CLKF_* */
} udi_x_audio_endpoint_cb_t;

typedef struct {
	udi_cb_t	gcb;
	udi_ubit16_t	id;		/* req */
	udi_ubit8_t	direction;	/* UDI_X_AUDIO_DIR_*: output terminal
					   (playback) or input */
	udi_ubit8_t	location;	/* UDI_X_AUDIO_LOC_* */
	udi_ubit16_t	usage;		/* UDI_X_AUDIO_TT_* */
	udi_ubit8_t	flags;		/* UDI_X_AUDIO_TF_* */
	udi_ubit8_t	sequence;	/* order within the group (HDA:
					   sequence) */
	udi_ubit32_t	color;		/* 0x00RRGGBB jack colour, or
					   0xFFFFFFFF unknown */
	udi_ubit16_t	jack_control;	/* JACK_PRESENT control id, or
					   UDI_X_AUDIO_NONE */
	udi_ubit16_t	group;		/* terminals with one group number
					   form one device (HDA: default
					   association); 0 = alone */
	udi_ubit32_t	endpoints;	/* mask: endpoint ids feeding it */
	udi_ubit32_t	sink_id;	/* HDMI/DP: the display connector's
					   sink_id (udi_x_display), so a
					   client can pair them; 0 = none
					   or unknown (REVIEW_MEDIA §4.6) */
} udi_x_audio_terminal_cb_t;

/* ======================================================================
 * controls: describe, get, set
 * ====================================================================== */

/* control usages (the "usage page" of audio controls) */
#define UDI_X_AUDIO_CU_VOLUME		0x0001	/* DB: gain */
#define UDI_X_AUDIO_CU_MUTE		0x0002	/* BOOL: 1 = muted */
#define UDI_X_AUDIO_CU_BOOST		0x0003	/* DB: input boost stage */
#define UDI_X_AUDIO_CU_JACK_PRESENT	0x0004	/* BOOL, read-only, evented */
#define UDI_X_AUDIO_CU_INPUT_SELECT	0x0005	/* ENUM: value = terminal
						   id feeding a capture
						   endpoint */
#define UDI_X_AUDIO_CU_AUTO_MUTE	0x0006	/* BOOL: provider mutes a
						   group's other outputs while
						   a headphone is present */
#define UDI_X_AUDIO_CU_MIC_BIAS		0x0007	/* ENUM: 0 Hi-Z, 1 50%, 2
						   ground, 3 80%, 4 100% of
						   the bias supply (HDA VRef
						   levels; others map onto the
						   nearest) */
#define UDI_X_AUDIO_CU_POWER_SAVE	0x0008	/* INT: ms idle before the
						   provider powers converters
						   down; 0 = never */
#define UDI_X_AUDIO_CU_LOOPBACK		0x0009	/* DB: analog pass-through
						   (input to output mixer) */
#define UDI_X_AUDIO_CU_BEEP		0x000A	/* DB: PC beep level */
#define UDI_X_AUDIO_CU_IEC958_STATUS	0x000B	/* INT x6: channel status
						   bytes, 4 per value */
#define UDI_X_AUDIO_CU_VENDOR_BASE	0x8000	/* 0x8000..0xFFFF: vendor
						   controls; INFO's label_msg
						   names them */

/*
 * MUTE and AUTO_MUTE: a MUTE value read back (GET, or the value a SET
 * ack carries) is the effective state.  While AUTO_MUTE holds a terminal
 * muted (its group's headphone is present), MUTE reads 1; a SET of 0 is
 * remembered and takes effect when the headphone goes, and its ack
 * carries 1.  Every change the provider makes on its own (auto-mute,
 * hardware keys) is announced with UDI_X_AUDIO_EV_CONTROL.
 *
 * INPUT_SELECT: the value is a terminal id; the valid ones are the
 * capture endpoint's `terminals` mask (min 0, max 31, step 1).
 */

/* control targets */
#define UDI_X_AUDIO_TGT_FUNCTION	0
#define UDI_X_AUDIO_TGT_ENDPOINT	1
#define UDI_X_AUDIO_TGT_TERMINAL	2

/* value types */
#define UDI_X_AUDIO_CT_BOOL		0
#define UDI_X_AUDIO_CT_INT		1	/* min..max step */
#define UDI_X_AUDIO_CT_DB		2	/* in 1/256 dB, min..max step */
#define UDI_X_AUDIO_CT_ENUM		3	/* 0..max */

/* control flags */
#define UDI_X_AUDIO_CF_READ		0x01
#define UDI_X_AUDIO_CF_WRITE		0x02
#define UDI_X_AUDIO_CF_EVENT		0x04	/* changes arrive as events */
#define UDI_X_AUDIO_CF_PER_CHANNEL	0x08	/* one value per channel */
#define UDI_X_AUDIO_CF_MUTE_AT_MIN	0x10	/* DB: min means silence */

/* control ops (an unknown op is UDI_STAT_NOT_SUPPORTED) */
#define UDI_X_AUDIO_CTL_INFO		0	/* describe control id */
#define UDI_X_AUDIO_CTL_GET		1
#define UDI_X_AUDIO_CTL_SET		2

/*
 * n_values (INFO ack) is the number of values of the control (1, or the
 * channels for PER_CHANNEL).  GET and SET carry the values first_channel
 * .. first_channel + UDI_X_AUDIO_CH_MAX - 1 (those below n_values) in
 * value[]; a control with more than UDI_X_AUDIO_CH_MAX values is read
 * and written in pages.  first_channel >= n_values (other than 0) is
 * UDI_STAT_NOT_UNDERSTOOD.
 *
 * label_msg (INFO ack): for vendor usages, the number of a message in
 * the provider's udiprops.txt message catalogue that names the control
 * (user-visible text travels as a message number, META_CATALOGUE.md
 * 1.12); 0 for standard usages, which need no label.
 */
typedef struct {
	udi_cb_t	gcb;
	udi_ubit16_t	id;		/* req */
	udi_ubit8_t	op;		/* req: UDI_X_AUDIO_CTL_* */
	udi_ubit8_t	first_channel;	/* GET/SET req: first value */
	/* INFO ack */
	udi_ubit16_t	usage;		/* UDI_X_AUDIO_CU_* */
	udi_ubit8_t	target_kind;	/* UDI_X_AUDIO_TGT_* */
	udi_ubit8_t	type;		/* UDI_X_AUDIO_CT_* */
	udi_ubit16_t	target;		/* endpoint or terminal id */
	udi_ubit8_t	flags;		/* UDI_X_AUDIO_CF_* */
	udi_ubit8_t	n_values;	/* 1, or channels for PER_CHANNEL */
	udi_sbit32_t	min;
	udi_sbit32_t	max;
	udi_sbit32_t	step;		/* DB: hardware step (HDA: (StepSize
					   + 1) * 64); SET rounds to it */
	udi_ubit16_t	label_msg;	/* vendor usages: message number */
	udi_ubit16_t	reserved;
	/* GET ack, SET req and ack (the value actually set) */
	udi_sbit32_t	value[UDI_X_AUDIO_CH_MAX];
} udi_x_audio_control_cb_t;

/* ======================================================================
 * streams
 * ====================================================================== */

#define UDI_X_AUDIO_ST_OPEN		0	/* endpoint, format -> stream */
#define UDI_X_AUDIO_ST_START		1	/* begin at the next period */
#define UDI_X_AUDIO_ST_STOP		2	/* stop now; queued data stays
						   queued; position kept */
#define UDI_X_AUDIO_ST_DRAIN		3	/* ack when every queued
						   playback period was played;
						   then stopped */
#define UDI_X_AUDIO_ST_FLUSH		4	/* stop and return every queued
						   data cb (UDI_STAT_ABORTED) */
#define UDI_X_AUDIO_ST_POSITION		5	/* ack carries the position */
#define UDI_X_AUDIO_ST_CLOSE		6	/* flush, then free the stream */
#define UDI_X_AUDIO_ST_START_LINKED	7	/* START `stream' and every
						   stream in link_mask on one
						   sample (HDA SSYNC); a
						   provider that cannot answers
						   UDI_STAT_NOT_SUPPORTED
						   (udi_hda 0.91 does) */

/* stream flags (OPEN req) */
#define UDI_X_AUDIO_SF_XRUN_STOP	0x0001	/* stop on an underrun /
						   overrun (default: play
						   silence / drop, report, and
						   keep the clock running) */
#define UDI_X_AUDIO_SF_NO_PERIOD_ACK	0x0002	/* playback: ack data cbs in
						   batches, not per period */
#define UDI_X_AUDIO_SF_MAPPED_RING	0x0004	/* the client asks for the DMA
						   ring as a mapped region
						   (EPF_MAPPED_RING; reserved,
						   see ring_region) */

/*
 * Position: frames that have passed the position point (HDA: LPIB or the
 * DMA position buffer, i.e. the controller's link side; not the moment a
 * sample leaves the speaker, which is hw_delay later) since START,
 * modulo 2^64.  pos_time is the monotonic instant (udi_x_mono_t, META_
 * CATALOGUE.md 1.6) at which the position was sampled; {0, 0} until the
 * env provides the machine clock.  start_time (START ack) is the instant
 * frame 0 crossed the position point, {0, 0} likewise.
 *
 * The ring fields are reserved for the mapped-ring mode (REVIEW_MEDIA
 * A7): ring_region is a udi_x_region_t, which must be 0 until the env
 * supports region handles, so every 0.91 provider refuses SF_MAPPED_RING
 * with UDI_STAT_NOT_SUPPORTED and leaves the three fields 0.
 */
typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	op;		/* req: UDI_X_AUDIO_ST_* */
	udi_ubit8_t	format;		/* OPEN: UDI_X_AUDIO_FMT_* */
	udi_ubit16_t	stream;		/* OPEN ack: stream id; other ops:
					   req */
	udi_ubit16_t	endpoint;	/* OPEN req */
	udi_ubit16_t	flags;		/* OPEN req: UDI_X_AUDIO_SF_* */
	/* OPEN req, and in the ack the values the provider took */
	udi_ubit8_t	valid_bits;	/* S32: 20, 24 or 32; else 0 */
	udi_ubit8_t	channels;
	udi_ubit16_t	periods;	/* the provider's ring depth */
	udi_ubit32_t	rate;		/* Hz */
	udi_ubit32_t	period_frames;
	udi_ubit32_t	hw_delay;	/* OPEN ack: frames (endpoint value) */
	udi_ubit32_t	transfer_frames; /* OPEN ack: DMA read-ahead (HDA:
					   the stream FIFO), frames */
	/* ack of every op: the position (see above) */
	udi_ubit32_t	pos_hi;
	udi_ubit32_t	pos_lo;
	udi_x_mono_t	pos_time;
	udi_ubit32_t	xruns;		/* underruns/overruns so far */
	udi_x_mono_t	start_time;	/* START ack */
	udi_ubit32_t	link_mask;	/* START_LINKED req: stream ids */
	udi_x_region_t	ring_region;	/* reserved: 0 */
	udi_ubit32_t	ring_bytes;	/* reserved: 0 */
	udi_ubit32_t	pos_region_off;	/* reserved: 0 */
} udi_x_audio_stream_cb_t;

/*
 * data: one cb per period.  Playback: the client sends filled buffers in
 * order; the provider copies each into its DMA ring when a ring slot is
 * free and acks it when the hardware has played it (or, with
 * SF_NO_PERIOD_ACK, a batch at a time).  Capture: the client sends empty
 * buffers; the provider fills them in order and acks.  The client keeps
 * at least `periods` cbs outstanding to avoid an xrun.
 *
 * dir: the client sets it to the stream's direction (a mismatch is
 * UDI_STAT_NOT_UNDERSTOOD).  It selects the way the buffer's contents
 * travel (META_CATALOGUE.md 1.7): data_req preserves buf only for
 * playback, data_ack only for capture, so an empty capture buffer and a
 * played playback buffer cross a process boundary as their size only.
 *
 * Sizes: a playback buffer holds exactly period_frames frames (frames
 * x channels x sample bytes); with DF_LAST it may hold fewer, and the
 * provider pads the period with silence.  Any other size is refused with
 * UDI_STAT_NOT_UNDERSTOOD.  A capture request may carry no buffer (NULL)
 * or any buffer: the ack carries period_frames frames.  Position and
 * pos_time: as in the stream cb, sampled at the interrupt that
 * completed this period.
 */

/* data flags */
#define UDI_X_AUDIO_DF_DISCONT		0x01	/* ack: silence was inserted
						   (playback) or frames dropped
						   (capture) before this one */
#define UDI_X_AUDIO_DF_LAST		0x02	/* req: end of stream; the
						   provider pads the period
						   with silence */

typedef struct {
	udi_cb_t	gcb;
	udi_ubit16_t	stream;		/* req */
	udi_ubit8_t	flags;		/* UDI_X_AUDIO_DF_* */
	udi_ubit8_t	dir;		/* req: UDI_X_AUDIO_DIR_* */
	udi_buf_t	*buf;		/* playback req: frames; capture req:
					   empty, ack: frames */
	udi_ubit32_t	frames;		/* ack: frames played / captured */
	udi_ubit32_t	pos_hi;		/* ack */
	udi_ubit32_t	pos_lo;
	udi_x_mono_t	pos_time;	/* ack */
} udi_x_audio_data_cb_t;

/* ======================================================================
 * events (provider -> client)
 * ====================================================================== */

#define UDI_X_AUDIO_EV_JACK		1	/* id = control, value[0] =
						   present */
#define UDI_X_AUDIO_EV_CONTROL		2	/* id = control changed by the
						   provider (auto-mute, hardware
						   volume keys): GET it */
#define UDI_X_AUDIO_EV_XRUN		3	/* id = stream, value[0] =
						   frames of silence inserted or
						   dropped (summed when
						   coalesced) */
#define UDI_X_AUDIO_EV_STREAM_ERROR	4	/* id = stream, value[0] = a
						   udi_status_t, value[1] =
						   UDI_X_AUDIO_SE_*: the stream
						   stopped */
#define UDI_X_AUDIO_EV_TOPOLOGY		5	/* endpoints/terminals changed:
						   enumerate again */
#define UDI_X_AUDIO_EV_POWER		6	/* value[0] = 1 converters
						   powered, 0 powered down */
#define UDI_X_AUDIO_EV_DELAY		7	/* id = endpoint: hw_delay or
						   ext_delay_ns changed; read
						   the endpoint again */
#define UDI_X_AUDIO_EV_GONE		8	/* the function went away; the
						   last event (reserved cb) */

/* stream error reasons (EV_STREAM_ERROR value[1]) */
#define UDI_X_AUDIO_SE_HW		1	/* FIFO or descriptor error */
#define UDI_X_AUDIO_SE_XRUN		2	/* SF_XRUN_STOP took effect */
#define UDI_X_AUDIO_SE_SUSPEND		3	/* a system suspend stopped it */

/* event flags */
#define UDI_X_AUDIO_EVF_COALESCED	0x01	/* earlier events of this kind
						   and id were merged into this
						   one (state events: the value
						   is the latest; XRUN: summed) */
#define UDI_X_AUDIO_EVF_OVERFLOW	0x02	/* events were lost: re-read
						   every control and terminal */
#define UDI_X_AUDIO_EVF_STATE_LOST	0x04	/* after RESUME: client-set
						   state was lost; SET again */

/*
 * State events (JACK, CONTROL, TOPOLOGY, POWER, DELAY) are coalesced per
 * (event, id) while the provider waits for event cbs: the latest value
 * is always delivered.  Countable events (XRUN) are summed.  Only when
 * its queue of distinct (event, id) pairs overflows does it lose events,
 * and then the next event carries EVF_OVERFLOW.  time: the monotonic
 * instant the hardware change happened (jack sensed, xrun detected);
 * {0, 0} until the env provides the clock.
 */
typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	event;		/* UDI_X_AUDIO_EV_* */
	udi_ubit8_t	flags;		/* UDI_X_AUDIO_EVF_* */
	udi_ubit16_t	id;
	udi_sbit32_t	value[2];
	udi_x_mono_t	time;
} udi_x_audio_event_cb_t;

/* ======================================================================
 * operations
 * ====================================================================== */

typedef void udi_x_audio_bind_req_op_t(udi_x_audio_bind_cb_t *cb);
typedef void udi_x_audio_bind_ack_op_t(udi_x_audio_bind_cb_t *cb,
				       udi_status_t status);
typedef void udi_x_audio_unbind_req_op_t(udi_x_audio_bind_cb_t *cb);
typedef void udi_x_audio_unbind_ack_op_t(udi_x_audio_bind_cb_t *cb);
typedef void udi_x_audio_endpoint_req_op_t(udi_x_audio_endpoint_cb_t *cb);
typedef void udi_x_audio_endpoint_ack_op_t(udi_x_audio_endpoint_cb_t *cb,
					   udi_status_t status);
typedef void udi_x_audio_terminal_req_op_t(udi_x_audio_terminal_cb_t *cb);
typedef void udi_x_audio_terminal_ack_op_t(udi_x_audio_terminal_cb_t *cb,
					   udi_status_t status);
typedef void udi_x_audio_control_req_op_t(udi_x_audio_control_cb_t *cb);
typedef void udi_x_audio_control_ack_op_t(udi_x_audio_control_cb_t *cb,
					  udi_status_t status);
typedef void udi_x_audio_stream_req_op_t(udi_x_audio_stream_cb_t *cb);
typedef void udi_x_audio_stream_ack_op_t(udi_x_audio_stream_cb_t *cb,
					 udi_status_t status);
typedef void udi_x_audio_data_req_op_t(udi_x_audio_data_cb_t *cb);
typedef void udi_x_audio_data_ack_op_t(udi_x_audio_data_cb_t *cb,
				       udi_status_t status);
typedef void udi_x_audio_event_ind_op_t(udi_x_audio_event_cb_t *cb);
typedef void udi_x_audio_event_res_op_t(udi_x_audio_event_cb_t *cb);

udi_x_audio_bind_req_op_t	udi_x_audio_bind_req;
udi_x_audio_bind_ack_op_t	udi_x_audio_bind_ack;
udi_x_audio_unbind_req_op_t	udi_x_audio_unbind_req;
udi_x_audio_unbind_ack_op_t	udi_x_audio_unbind_ack;
udi_x_audio_endpoint_req_op_t	udi_x_audio_endpoint_req;
udi_x_audio_endpoint_ack_op_t	udi_x_audio_endpoint_ack;
udi_x_audio_terminal_req_op_t	udi_x_audio_terminal_req;
udi_x_audio_terminal_ack_op_t	udi_x_audio_terminal_ack;
udi_x_audio_control_req_op_t	udi_x_audio_control_req;
udi_x_audio_control_ack_op_t	udi_x_audio_control_ack;
udi_x_audio_stream_req_op_t	udi_x_audio_stream_req;
udi_x_audio_stream_ack_op_t	udi_x_audio_stream_ack;
udi_x_audio_data_req_op_t	udi_x_audio_data_req;
udi_x_audio_data_ack_op_t	udi_x_audio_data_ack;
udi_x_audio_event_ind_op_t	udi_x_audio_event_ind;
udi_x_audio_event_res_op_t	udi_x_audio_event_res;

/* provider (audio driver) ops vector: what the client calls */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_audio_bind_req_op_t	*bind_req_op;
	udi_x_audio_unbind_req_op_t	*unbind_req_op;
	udi_x_audio_endpoint_req_op_t	*endpoint_req_op;
	udi_x_audio_terminal_req_op_t	*terminal_req_op;
	udi_x_audio_control_req_op_t	*control_req_op;
	udi_x_audio_stream_req_op_t	*stream_req_op;
	udi_x_audio_data_req_op_t	*data_req_op;
	udi_x_audio_event_res_op_t	*event_res_op;
} udi_x_audio_provider_ops_t;

/* client (OS mapper) ops vector: what the provider calls */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_audio_bind_ack_op_t	*bind_ack_op;
	udi_x_audio_unbind_ack_op_t	*unbind_ack_op;
	udi_x_audio_endpoint_ack_op_t	*endpoint_ack_op;
	udi_x_audio_terminal_ack_op_t	*terminal_ack_op;
	udi_x_audio_control_ack_op_t	*control_ack_op;
	udi_x_audio_stream_ack_op_t	*stream_ack_op;
	udi_x_audio_data_ack_op_t	*data_ack_op;
	udi_x_audio_event_ind_op_t	*event_ind_op;
} udi_x_audio_client_ops_t;

/* the return/replay table (udi_x_audio.c; META_CATALOGUE.md 1.9) */
extern const udi_x_ret_entry_t udi_x_audio_ret_tbl[];

/*
 * Enumeration attributes (provider -> its audio-function children), for
 * udiprops `device` lines of a client and for the OS's naming:
 *   audio_bus_type        ubit32 as bind_ack.bus_type
 *   audio_function_id     ubit32 as bind_ack.function_id
 *   audio_subsystem_id    ubit32 as bind_ack.subsystem_id
 *   audio_locator         ubit32 bus-specific position of the function
 *                         on its device (HDA: codec address << 8 | AFG
 *                         NID; USB: interface number)
 *   identifier, address_locator  the UDI conventions
 * A provider's own instance attributes (udi_hda's %hda_*) are documented
 * with the driver (drivers/udi_hda, HDA_DESIGN.md §3.3), not here.
 */

#endif /* _UDI_X_AUDIO_H */
