/*
 * meta/wlan/udi_x_wlan.h -- Wireless LAN Device Metalanguage (udi_x_wlan)
 *
 * DRAFT 0.91 - not stable (META_CATALOGUE.md 1.1: no compatibility
 * promise between 0.9 minors).  Spec: WLAN_DESIGN.md §2; review:
 * REVIEW_COMMS.md §2; per-finding record: REVIEW_FIXES.md.
 *
 * An extension to UDI 1.01 for this project (not a Project UDI
 * specification; UDI 1.01 has no wireless class).  See DRIVER_SPLIT.md,
 * "Extending UDI", and WLAN_DESIGN.md (the design and the split).
 *
 * The level: a SoftMAC chip.  The driver moves raw IEEE 802.11 frames
 * (MPDUs: header + body, no FCS) between the radio and the client, with
 * per-frame rate, retry and status, and it programs the radio (channel,
 * band, bandwidth, power), the MAC (addresses, filters, timing, EDCA),
 * the hardware key table and the beacon engine.  It knows nothing of
 * scanning, authentication, association, rate control, WPA or 802.11
 * state: those belong to the client, the OS-side 802.11 stack (e.g. a
 * port of OpenBSD net80211 and a supplicant), which builds every frame
 * itself.  Where a device does one of those itself (rate control, scan,
 * aggregation reordering, power save) it says so with an OFF_* bit and
 * the client skips its own.  A FullMAC chip needs a different, higher
 * metalanguage (REVIEW_COMMS W17: open decision).
 *
 * Roles (same orientation as udi_x_input and udi_usbdi):
 *   provider  the device driver (e.g. drivers/udi_rt2800): the parent
 *   client    the OS's 802.11 stack or its mapper:
 *             the child; it initiates the bind
 *
 * Ownership (META_CATALOGUE.md 1.10):
 *   op           cb allocated by   buffer                 returned by
 *   bind_req     client            ext: provider's, ack   bind_ack
 *   unbind_req   client            -                      unbind_ack
 *   ctrl_req     client            buf: req -> provider   ctrl_ack (buf
 *                                  (BEACON, ...); the     handed back
 *                                  provider may keep it   for the client
 *                                  and set buf NULL       to free/reuse)
 *   tx_req       client (the       frame: req ->          tx_ack (frame
 *                send window)      provider, read only    handed back,
 *                                                         not preserved)
 *   rx_ind       provider (its     frame: ind -> client;  rx_res (frame
 *                receive window)   the client may keep it handed back,
 *                                  and set frame NULL     not preserved)
 *   event_ind    provider          data: ind -> client    event_res
 *   fw_req       provider          image: ack -> provider fw_ack
 *                                  (the provider owns it)
 * A buffer travels only in the direction that carries data
 * (REVIEW_COMMS X2): the layouts of tx_ack, rx_res, event_res, ctrl_ack
 * and fw_req say "never preserve", so a cross-process env sends its
 * handle and size, not its bytes.
 *
 * Bind sequence:
 *   client  -> bind_req (meta_version)
 *   provider  (may send fw_req, once per image it needs, and waits for
 *             each fw_ack: the provider keeps a copy and loads it into
 *             the chip itself, whenever the chip needs it)
 *   provider -> bind_ack (capabilities); a meta_version other than
 *             UDI_X_WLAN_VERSION_CURRENT is refused with
 *             UDI_STAT_ATTR_MISMATCH before anything else
 *   client  -> ctrl_req RADIO on, SET_CHANNEL, ...  (the radio is off
 *             after bind; frames are queued only while it is on)
 *
 * Results (META_CATALOGUE.md 1.3): every ack carries the generic outcome
 * as its udi_status_t parameter; 802.11 detail (txs, retries) is in the
 * cb.  UDI_OK; UDI_STAT_NOT_SUPPORTED: an op, sub-op, argument or
 * capability the device lacks; UDI_STAT_NOT_UNDERSTOOD: a malformed
 * request (bad length, slot out of range); UDI_STAT_INVALID_STATE: not
 * possible now (radio off, slot not in use / already in use);
 * UDI_STAT_BUSY: only beyond bind_ack max_req; UDI_STAT_ABORTED:
 * cancelled by the client (RADIO off flushes TX); UDI_STAT_TERMINATED:
 * completed by unbind; UDI_STAT_NOT_RESPONDING: the device is gone.
 *
 * Device gone (META_CATALOGUE.md 1.4): the provider completes every
 * outstanding request with UDI_STAT_NOT_RESPONDING, then sends one
 * event_ind UDI_X_WLAN_EV_GONE on an event cb it kept in reserve from
 * bind time, then answers every later request NOT_RESPONDING until the
 * client unbinds.  A provider that can report GONE sets
 * UDI_X_INST_REMOVABLE.
 *
 * Unbind (META_CATALOGUE.md 1.5): outstanding ctrl and tx requests are
 * acked UDI_STAT_TERMINATED (tx: txs DROPPED); the provider waits for
 * every rx and event cb it sent, then answers unbind_ack.
 *
 * Power (META_CATALOGUE.md 1.8): system suspend is UDI's udi_devmgmt_req
 * (no meta op).  On SUSPEND the provider stops the radio as RADIO off
 * does (queued TX acked ABORTED, txs DROPPED; rx and event cbs stay with
 * it) and holds new ctrl requests until RESUME.  On RESUME the chip has
 * lost the client's state (keys, stations, beacon, channel): the
 * provider sends EV_RADIO (arg0 0) with UDI_X_WLAN_EVF_STATE_LOST and
 * the client re-sends its state-setting ops (the ret table's keys),
 * RADIO on first.  WoWLAN (W18) will be SET_WAKE plus patterns.
 * In 0.91 drivers/udi_rt2800 does not implement this yet: it answers
 * PREPARE_TO_SUSPEND / SUSPEND with UDI_STAT_NOT_SUPPORTED (as udi_usbd
 * and the USB HC drivers do), the radio staying as it is.
 *
 * Integers on this channel are UDI layout fields (the env marshals
 * them); multi-byte values inside buffers (frames, IEs) are as on the
 * air (little-endian 802.11).  No text crosses this channel: firmware
 * names are byte strings (linux-firmware paths), country codes are the
 * two ASCII letters of ISO 3166-1 alpha-2.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#ifndef _UDI_X_WLAN_H
#define _UDI_X_WLAN_H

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

#ifndef UDI_X_WLAN_VERSION
#error "UDI_X_WLAN_VERSION must be defined."
#endif
#define UDI_X_WLAN_VERSION_CURRENT	0x091	/* DRAFT 0.91 */
#if UDI_X_WLAN_VERSION != UDI_X_WLAN_VERSION_CURRENT
#error "Unsupported UDI_X_WLAN_VERSION: this draft header is UDI_X_WLAN_VERSION_CURRENT only (META_CATALOGUE.md 1.1)."
#endif

#define UDI_X_WLAN_PROVIDER_OPS_NUM	1
#define UDI_X_WLAN_CLIENT_OPS_NUM	2

#define UDI_X_WLAN_BIND_CB_NUM		1
#define UDI_X_WLAN_CTRL_CB_NUM		2
#define UDI_X_WLAN_TX_CB_NUM		3
#define UDI_X_WLAN_RX_CB_NUM		4
#define UDI_X_WLAN_EVENT_CB_NUM		5
#define UDI_X_WLAN_FW_CB_NUM		6

/* ---- common encodings ----------------------------------------------- */

/* bands (bind bands: a mask; chandef/rx band: one bit) */
#define UDI_X_WLAN_BAND_2GHZ		0x01
#define UDI_X_WLAN_BAND_5GHZ		0x02
#define UDI_X_WLAN_BAND_6GHZ		0x04
#define UDI_X_WLAN_BAND_60GHZ		0x08

/* bandwidths (rate record bw, chandef width) */
#define UDI_X_WLAN_BW_20		0
#define UDI_X_WLAN_BW_40		1
#define UDI_X_WLAN_BW_80		2
#define UDI_X_WLAN_BW_160		3
#define UDI_X_WLAN_BW_320		4
#define UDI_X_WLAN_BW_80P80		5	/* chandef only */

/*
 * A channel (cfg80211_chan_def's shape): ctrl SET_CHANNEL, ROC_START.
 * An HT40 channel is freq + center1 = freq +/- 10.  Layout: U16, U16,
 * U16, U8, U8 (UDI_X_WLAN_CHANDEF_LAYOUT).
 */
typedef struct {
	udi_ubit16_t	freq;		/* MHz, primary 20 MHz channel */
	udi_ubit16_t	center1;	/* MHz, centre of the whole channel
					   (= freq for 20 MHz) */
	udi_ubit16_t	center2;	/* MHz, second 80 MHz segment
					   (BW_80P80), else 0 */
	udi_ubit8_t	width;		/* UDI_X_WLAN_BW_* */
	udi_ubit8_t	band;		/* UDI_X_WLAN_BAND_* (one bit): 6 GHz
					   channel numbers overlap 2.4 GHz */
} udi_x_wlan_chandef_t;

/*
 * A rate (tx retry chain, tx final rate, rx, beacon).  Eight bytes, so
 * VHT, HE and EHT need no layout change.  Layout: 8 x U8
 * (UDI_X_WLAN_RATE_LAYOUT).
 *   phy     UDI_X_WLAN_PHY_*; UDI_X_WLAN_PHY_NONE ends a tx chain; as
 *           rates[0] it means "the provider chooses" (its rate control
 *           with OFF_RATE_CONTROL, else its lowest basic rate); as a tx
 *           final rate or an rx rate it means "unknown"
 *   mcs     PHY_LEGACY: the rate in 500 kb/s units as in the Supported
 *           Rates element without its basic bit (2, 4, 11, 22 DSSS/CCK;
 *           12, 18, 24, 36, 48, 72, 96, 108 OFDM); otherwise the MCS
 *           index (HT 0..76; VHT 0..9; HE 0..11; EHT 0..15)
 *   nss     spatial streams 1..8 (legacy and HT: 1; HT's MCS index
 *           already encodes the streams)
 *   bw      UDI_X_WLAN_BW_20..320
 *   gi      UDI_X_WLAN_GI_*
 *   rflags  UDI_X_WLAN_RF_*
 *   he_ru   HE/EHT RU allocation (0: the full channel)
 *   count   tx req: tries at this entry (0: provider default); tx ack
 *           (TXA_PER_RATE): tries made; final rate: total tries made
 *           (0: unknown); rx and beacon: 0
 */
#define UDI_X_WLAN_PHY_LEGACY		0	/* DSSS/CCK/OFDM */
#define UDI_X_WLAN_PHY_HT		1	/* 802.11n */
#define UDI_X_WLAN_PHY_VHT		2	/* 802.11ac */
#define UDI_X_WLAN_PHY_HE		3	/* 802.11ax */
#define UDI_X_WLAN_PHY_EHT		4	/* 802.11be */
#define UDI_X_WLAN_PHY_NONE		0xFF

#define UDI_X_WLAN_GI_LONG		0	/* 0.8 us */
#define UDI_X_WLAN_GI_SHORT		1	/* 0.4 us (HT, VHT) */
#define UDI_X_WLAN_GI_1_6		2	/* 1.6 us (HE, EHT) */
#define UDI_X_WLAN_GI_3_2		3	/* 3.2 us (HE, EHT) */

#define UDI_X_WLAN_RF_LDPC		0x01
#define UDI_X_WLAN_RF_STBC		0x02
#define UDI_X_WLAN_RF_DCM		0x04	/* HE dual carrier modulation */
#define UDI_X_WLAN_RF_SHORT_PREAMBLE	0x08	/* CCK rates only */
#define UDI_X_WLAN_RF_RTS		0x10	/* tx: protect this try with
						   RTS/CTS */
#define UDI_X_WLAN_RF_CTS		0x20	/* tx: CTS-to-self first */
#define UDI_X_WLAN_RF_GREENFIELD	0x40	/* HT greenfield */

typedef struct {
	udi_ubit8_t	phy;
	udi_ubit8_t	mcs;
	udi_ubit8_t	nss;
	udi_ubit8_t	bw;
	udi_ubit8_t	gi;
	udi_ubit8_t	rflags;
	udi_ubit8_t	he_ru;
	udi_ubit8_t	count;
} udi_x_wlan_rate_t;

#define UDI_X_WLAN_N_RATES		4	/* tx retry chain entries */

/*
 * Legacy rate masks (bind rates_2ghz/rates_5ghz, ctrl SET_BSS basic
 * rates): bit i stands for legacy rate (500 kb/s units) i of
 *   { 2, 4, 11, 22, 12, 18, 24, 36, 48, 72, 96, 108 }.
 */
#define UDI_X_WLAN_N_LEGACY		12
#define UDI_X_WLAN_RATES_CCK		0x000F
#define UDI_X_WLAN_RATES_OFDM		0x0FF0

/* operating modes (bind modes mask; ctrl SET_MODE value; VIF_ADD type) */
#define UDI_X_WLAN_MODE_STA		0x01
#define UDI_X_WLAN_MODE_IBSS		0x02
#define UDI_X_WLAN_MODE_AP		0x04
#define UDI_X_WLAN_MODE_MONITOR		0x08
#define UDI_X_WLAN_MODE_P2P_DEVICE	0x10	/* VIF_ADD (W4) */
#define UDI_X_WLAN_MODE_MESH		0x20

/* ciphers (bind cipher mask: bit (1 << cipher); ctrl KEY_SET cipher) */
#define UDI_X_WLAN_CIPHER_NONE		0
#define UDI_X_WLAN_CIPHER_WEP40		1
#define UDI_X_WLAN_CIPHER_WEP104	2
#define UDI_X_WLAN_CIPHER_TKIP		3
#define UDI_X_WLAN_CIPHER_CCMP		4	/* CCMP-128 */
#define UDI_X_WLAN_CIPHER_GCMP		5	/* GCMP-128 */
#define UDI_X_WLAN_CIPHER_GCMP_256	6
#define UDI_X_WLAN_CIPHER_CCMP_256	7
#define UDI_X_WLAN_CIPHER_BIP_CMAC	8	/* BIP-CMAC-128 (802.11w) */
#define UDI_X_WLAN_CIPHER_BIP_GMAC_128	9
#define UDI_X_WLAN_CIPHER_BIP_GMAC_256	10
#define UDI_X_WLAN_CIPHER_BIP_CMAC_256	11

/* "no station slot" (tx sta_slot, rx sta_slot) */
#define UDI_X_WLAN_NO_SLOT		0xFF
/* "no virtual interface matched" (rx vif_id) */
#define UDI_X_WLAN_NO_VIF		0xFF

/*
 * Virtual interfaces and links (W4, W19).  vif_id names a virtual
 * interface, link_id an 802.11be MLO link.  Until VIF_ADD is specified
 * there is one interface, vif 0, created at bind; a provider answers
 * UDI_STAT_NOT_SUPPORTED to any vif_id or link_id other than 0.  The
 * fields are in the layouts now so that adding vifs is not a layout
 * change.
 */

/* ---- bind -------------------------------------------------------------
 * The client sends bind_req with meta_version (the rest 0); the provider
 * answers bind_ack with its capabilities (every other field below is an
 * ack field).
 */

/* caps */
#define UDI_X_WLAN_CAP_SHORT_PREAMBLE	0x00000001	/* CCK short preamble */
#define UDI_X_WLAN_CAP_SHORT_SLOT	0x00000002
#define UDI_X_WLAN_CAP_HT		0x00000004	/* 802.11n */
#define UDI_X_WLAN_CAP_HT40		0x00000008
#define UDI_X_WLAN_CAP_SGI20		0x00000010
#define UDI_X_WLAN_CAP_SGI40		0x00000020
#define UDI_X_WLAN_CAP_GREENFIELD	0x00000040
#define UDI_X_WLAN_CAP_RFKILL		0x00000080	/* reports a radio switch */
#define UDI_X_WLAN_CAP_VHT		0x00000100	/* 802.11ac */
#define UDI_X_WLAN_CAP_HE		0x00000200	/* 802.11ax */
#define UDI_X_WLAN_CAP_EHT		0x00000400	/* 802.11be */

/*
 * offload: what the hardware does for the client.  Anything not offered
 * the client does itself (and must then not ask for it per frame).
 */
#define UDI_X_WLAN_OFF_HW_SEQ		0x00000001	/* TX_HW_SEQ honoured */
#define UDI_X_WLAN_OFF_CRYPT_TX		0x00000002	/* TX_HWCRYPT: encrypt
							   pairwise frames */
#define UDI_X_WLAN_OFF_CRYPT_RX		0x00000004	/* decrypts frames for
							   installed keys */
#define UDI_X_WLAN_OFF_TKIP_MIC		0x00000008	/* Michael MIC added on
							   TX / checked on RX */
#define UDI_X_WLAN_OFF_RATE_FALLBACK	0x00000010	/* multi-rate retry */
#define UDI_X_WLAN_OFF_TX_STATUS	0x00000020	/* per-frame ACK status */
#define UDI_X_WLAN_OFF_TIMESTAMP	0x00000040	/* TX_TIMESTAMP honoured */
#define UDI_X_WLAN_OFF_BEACON		0x00000080	/* ctrl BEACON: the chip
							   sends beacons at TBTT */
#define UDI_X_WLAN_OFF_TSF		0x00000100	/* ctrl TSF_SYNC */
#define UDI_X_WLAN_OFF_RATE_CONTROL	0x00000200	/* the device picks
							   rates (rates[0] may be
							   PHY_NONE) */
#define UDI_X_WLAN_OFF_AMPDU_TX		0x00000400	/* BA_START TX,
							   TX_AMPDU_OK */
#define UDI_X_WLAN_OFF_AMPDU_RX_REORDER	0x00000800	/* the device keeps the
							   reorder buffer
							   (RX_REORDERED) */
#define UDI_X_WLAN_OFF_AMSDU_TX		0x00001000
#define UDI_X_WLAN_OFF_HW_SCAN		0x00002000	/* SCAN_*, ROC_* */
#define UDI_X_WLAN_OFF_PS		0x00004000	/* SET_PS: device-
							   managed STA power
							   save */
#define UDI_X_WLAN_OFF_BEACON_FILTER	0x00008000	/* the device filters
							   beacons: it sends
							   EV_BEACON_LOSS and
							   EV_CQM */
#define UDI_X_WLAN_OFF_SELF_REGD	0x00010000	/* self-managed
							   regulatory:
							   EV_REGDOM */
#define UDI_X_WLAN_OFF_PN_CHECK		0x00020000	/* RX replay check
							   (RX_PN_VALIDATED) */
#define UDI_X_WLAN_OFF_MGMT_CRYPT	0x00040000	/* BIP keys (KEY_MGMT,
							   KEY_BIGTK) */
#define UDI_X_WLAN_OFF_TX_IV		0x00080000	/* TX_IV_SPACE: the
							   device fills an IV
							   the frame left room
							   for */

typedef struct {
	udi_cb_t	gcb;
	/* the udi_x_* bind header (UDI_X_BIND_HDR_LAYOUT) */
	udi_ubit16_t	meta_version;	/* req: client's; ack: provider's */
	udi_ubit8_t	max_req;	/* ack: ctrl + tx requests accepted
					   outstanding at once (beyond:
					   UDI_STAT_BUSY) */
	udi_ubit8_t	n_ind;		/* ack: rx + event cbs the provider
					   will have outstanding at most */
	udi_ubit32_t	instance_flags;	/* ack: UDI_X_INST_* */
	udi_ubit8_t	mac_addr[8];	/* [0..5] permanent address */
	udi_buf_t	*ext;		/* ack: NULL in 0.91.  Reserved for
					   the per-channel list (W3), the
					   HT/VHT/HE capability elements
					   (W2, W5) and the vif combination
					   table (W4) */
	udi_ubit32_t	caps;		/* UDI_X_WLAN_CAP_* */
	udi_ubit32_t	offload;	/* UDI_X_WLAN_OFF_* */
	udi_ubit32_t	ciphers;	/* 1 << UDI_X_WLAN_CIPHER_* (hardware) */
	udi_ubit32_t	hw_rev;		/* chip revision, for logs */
	udi_ubit8_t	chan_5ghz[64];	/* 5 GHz channel numbers, 0-ended */
	udi_ubit16_t	chan_2ghz;	/* bit n: channel n (1..14) */
	udi_ubit16_t	rates_2ghz;	/* legacy rate mask */
	udi_ubit16_t	rates_5ghz;	/* legacy rate mask (0: no 5 GHz) */
	udi_ubit16_t	ht_mcs_rx;	/* bit n: RX MCS n (0..15) */
	udi_ubit16_t	ht_mcs_tx;	/* bit n: TX MCS n (0..15) */
	udi_ubit16_t	max_frame;	/* largest MPDU it moves, bytes: the
					   bound of tx and rx frame */
	udi_ubit16_t	vendor_id;	/* bus ids, for logs (0: none) */
	udi_ubit16_t	device_id;
	udi_ubit16_t	max_beacon;	/* largest BEACON frame, bytes (0:
					   no beacon engine) */
	udi_ubit8_t	bands;		/* UDI_X_WLAN_BAND_* */
	udi_ubit8_t	modes;		/* UDI_X_WLAN_MODE_* */
	udi_ubit8_t	n_tx_chains;
	udi_ubit8_t	n_rx_chains;	/* 1..4 */
	udi_ubit8_t	n_sta_slots;	/* station table entries (keys, RX
					   station match, TX status): the
					   client picks slots 1..n_sta_slots
					   (slot 0 is never a station) */
	udi_ubit8_t	n_group_keys;	/* group key indices (0..n-1) */
	udi_sbit8_t	max_tx_power;	/* dBm per chain, or 0: unknown */
	udi_ubit8_t	tx_queues;	/* TX queues (AC + management) */
	udi_ubit8_t	n_vifs;		/* virtual interfaces at once (>= 1) */
	udi_ubit8_t	reserved[5];
} udi_x_wlan_bind_cb_t;

/* ---- control (client -> provider) --------------------------------------
 * One op per ctrl_req, answered by ctrl_ack with a UDI status.  Unused
 * fields are sent as 0 and ignored.  Ops are carried out in order.
 * Every op acts on vif_id (0 until VIF_ADD) and link_id (0).
 * `op' is the first byte of the visible part: the replay table keys on
 * it (udi_x_wlan_ret_tbl, key_off 0).
 *
 * op            arguments (req)                          results (ack)
 * RADIO         val[0] 1 on, 0 off.  On: (re)initialise
 *               the chip (firmware, rings), start RX.
 *               Off: stop; queued tx acked ABORTED, txs
 *               DROPPED
 * SET_CHANNEL   chan
 * SET_TXPOWER   val[0] limit, dBm (signed)               val[0] what was set
 * SET_MODE      val[0] UDI_X_WLAN_MODE_* (vif 0's type;
 *               goes away with VIF_ADD)
 * SET_MACADDR   addr[0..5]
 * SET_BSSID     addr[0..5] (zero: none)
 * SET_FILTER    val[0] UDI_X_WLAN_RXF_*
 * SET_BSS       flags UDI_X_WLAN_BSS_*; val[0] basic rate
 *               mask; val[1] RTS threshold (bytes, 0 off)
 * SET_EDCA      slot = AC (0 BE, 1 BK, 2 VI, 3 VO); val[0]
 *               AIFSN, val[1] ECWmin, val[2] ECWmax,
 *               val[3] TXOP limit (32 us units)
 * STA_ADD       slot (client-chosen, 1..n_sta_slots;
 *               INVALID_STATE if in use), addr, val[0]
 *               AID; buf: NULL, or the peer's Supported
 *               Rates and HT/VHT/HE/EHT Capabilities
 *               elements as received (IE bytes)
 * STA_DEL       slot
 * KEY_SET       see below
 * KEY_DEL       slot / key_idx, flags
 * BEACON        buf: the beacon frame (NULL: stop), at
 *               most max_beacon bytes; rate
 * TSF_SYNC      val[0] 0 off, else the UDI_X_WLAN_MODE_*
 *               to sync as; val[1] beacon interval (TU)
 * GET_STATS     -                                        val[0..3] TX frames,
 *                                                        TX failures, RX
 *                                                        frames, RX errors
 *                                                        (since bind)
 * STA_STATE     slot; val[0] UDI_X_WLAN_STA_*.  A provider
 *               that keeps no station state acks UDI_OK
 * The ops below are reserved with their arguments (REVIEW_COMMS W4-W11),
 * so that adding them needs no layout change.  A provider without the
 * matching OFF_/CAP_ bit answers UDI_STAT_NOT_SUPPORTED; their exact
 * semantics are fixed by the 0.9x minor that first implements them.
 * SET_TIM       slot; val[0] 1 set, 0 clear (AP)          (W10)
 * SET_PS        val[0] enable, val[1] listen interval,    (W10, OFF_PS)
 *               val[2] DTIM period
 * SET_COUNTRY   addr[0..1] ISO 3166-1 alpha-2 (ASCII),    (W11)
 *               addr[2] environment (' ', 'I', 'O')
 * BA_START      slot; val[0] SSN, val[1] buffer size,    val[1] agreed size
 *               val[2] TID; flags UDI_X_WLAN_BA_*         (W6)
 * BA_STOP       slot; val[2] TID; flags UDI_X_WLAN_BA_*
 * SCAN_START    buf: channels, SSIDs, probe IEs; val[0]  val[0] scan id
 *               dwell (TU), val[1] flags                  (W7, OFF_HW_SCAN)
 * SCAN_STOP     val[0] scan id
 * ROC_START     chan; val[0] duration (ms)                (W7)
 * ROC_STOP      -
 * VIF_ADD       vif_id (client-chosen), val[0] type       (W4)
 *               (UDI_X_WLAN_MODE_*), addr
 * VIF_DEL       vif_id
 * SET_WAKE      val[0] 1 arm, 0 disarm; buf: patterns     (W18)
 */
#define UDI_X_WLAN_CTRL_RADIO		1
#define UDI_X_WLAN_CTRL_SET_CHANNEL	2
#define UDI_X_WLAN_CTRL_SET_TXPOWER	3
#define UDI_X_WLAN_CTRL_SET_MODE	4
#define UDI_X_WLAN_CTRL_SET_MACADDR	5
#define UDI_X_WLAN_CTRL_SET_BSSID	6
#define UDI_X_WLAN_CTRL_SET_FILTER	7
#define UDI_X_WLAN_CTRL_SET_BSS		8
#define UDI_X_WLAN_CTRL_SET_EDCA	9
#define UDI_X_WLAN_CTRL_STA_ADD		10
#define UDI_X_WLAN_CTRL_STA_DEL		11
#define UDI_X_WLAN_CTRL_KEY_SET		12
#define UDI_X_WLAN_CTRL_KEY_DEL		13
#define UDI_X_WLAN_CTRL_BEACON		14
#define UDI_X_WLAN_CTRL_TSF_SYNC	15
#define UDI_X_WLAN_CTRL_GET_STATS	16
#define UDI_X_WLAN_CTRL_STA_STATE	17
#define UDI_X_WLAN_CTRL_SET_TIM		18
#define UDI_X_WLAN_CTRL_SET_PS		19
#define UDI_X_WLAN_CTRL_SET_COUNTRY	20
#define UDI_X_WLAN_CTRL_BA_START	21
#define UDI_X_WLAN_CTRL_BA_STOP		22
#define UDI_X_WLAN_CTRL_SCAN_START	23
#define UDI_X_WLAN_CTRL_SCAN_STOP	24
#define UDI_X_WLAN_CTRL_ROC_START	25
#define UDI_X_WLAN_CTRL_ROC_STOP	26
#define UDI_X_WLAN_CTRL_VIF_ADD		27
#define UDI_X_WLAN_CTRL_VIF_DEL		28
#define UDI_X_WLAN_CTRL_SET_WAKE	29

/* RX filter (SET_FILTER): what to pass up besides frames for us */
#define UDI_X_WLAN_RXF_PROMISC		0x01	/* frames for other stations */
#define UDI_X_WLAN_RXF_OTHER_BSS	0x02	/* beacons/probe responses of
						   other BSSs (scanning) */
#define UDI_X_WLAN_RXF_CONTROL		0x04	/* control frames */
#define UDI_X_WLAN_RXF_FCS_FAIL		0x08	/* frames failing the FCS
						   (flagged RX_FCS_ERR) */
#define UDI_X_WLAN_RXF_PSPOLL		0x10	/* PS-Poll (AP mode) */

/* SET_BSS flags */
#define UDI_X_WLAN_BSS_SHORT_SLOT	0x01
#define UDI_X_WLAN_BSS_SHORT_PREAMBLE	0x02
#define UDI_X_WLAN_BSS_PROT_RTS		0x04	/* ERP protection: RTS/CTS */
#define UDI_X_WLAN_BSS_PROT_CTS		0x08	/* ERP protection: CTS-to-self */

/* STA_STATE values (mac80211's sta_state) */
#define UDI_X_WLAN_STA_NONE		1
#define UDI_X_WLAN_STA_AUTH		2
#define UDI_X_WLAN_STA_ASSOC		3
#define UDI_X_WLAN_STA_AUTHORIZED	4

/* BA_START / BA_STOP flags */
#define UDI_X_WLAN_BA_TX		0x01
#define UDI_X_WLAN_BA_RX		0x02
#define UDI_X_WLAN_BA_AMSDU		0x04	/* A-MSDU in A-MPDU allowed */

/*
 * KEY_SET:
 *   cipher   UDI_X_WLAN_CIPHER_*
 *   flags    UDI_X_WLAN_KEY_GROUP: a group key at key_idx (slot ignored);
 *            otherwise the pairwise key of station slot `slot`.
 *            UDI_X_WLAN_KEY_TX: the key also protects frames we send
 *            (always so for pairwise keys).
 *            UDI_X_WLAN_KEY_MGMT: an IGTK (BIP ciphers, key_idx 4..5).
 *            UDI_X_WLAN_KEY_BIGTK: a beacon protection key (key_idx 6..7).
 *   key_idx  the key ID carried in the IV (0..3), or 4..7 as above
 *   key[]    [0..15] the temporal key (WEP: 5 or 13 bytes, rest zero;
 *            256-bit ciphers: [0..31]); TKIP: [16..23] the Michael key
 *            for frames THIS station sends, [24..31] the one for frames
 *            it receives
 *   seq[]    initial TX packet number (TKIP TSC / CCMP, GCMP PN / BIP
 *            IPN), 48 bits, least significant byte first; for WEP the
 *            IV's 24 bits
 */
#define UDI_X_WLAN_KEY_GROUP		0x01
#define UDI_X_WLAN_KEY_TX		0x02
#define UDI_X_WLAN_KEY_MGMT		0x04
#define UDI_X_WLAN_KEY_BIGTK		0x08

typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	op;		/* UDI_X_WLAN_CTRL_*: keep first */
	udi_ubit8_t	cipher;		/* KEY_SET */
	udi_ubit8_t	key_idx;	/* KEY_SET, KEY_DEL */
	udi_ubit8_t	slot;		/* station slot (client-chosen) / AC */
	udi_ubit8_t	flags;		/* op flags */
	udi_ubit8_t	vif_id;		/* 0 (W4) */
	udi_ubit8_t	link_id;	/* 0 (W19) */
	udi_ubit8_t	reserved0;
	udi_ubit8_t	key[32];	/* KEY_SET */
	udi_ubit8_t	addr[8];	/* [0..5] SET_MACADDR, _BSSID, STA_ADD */
	udi_ubit8_t	seq[8];		/* KEY_SET */
	udi_buf_t	*buf;		/* req: BEACON, STA_ADD IEs (reserved:
					   SCAN_START, SET_WAKE) */
	udi_ubit32_t	val[4];		/* op arguments and results */
	udi_x_wlan_chandef_t chan;	/* SET_CHANNEL, ROC_START */
	udi_x_wlan_rate_t rate;		/* BEACON (phy NONE: provider's
					   lowest basic rate) */
} udi_x_wlan_ctrl_cb_t;

/* ---- transmit (client -> provider) --------------------------------------
 * tx_req hands one MPDU (802.11 header + body, no FCS, at most
 * bind_ack max_frame bytes) to the provider.  The frame is sent as
 * given: the client fills every header field, including Duration/ID,
 * and (unless TX_HW_SEQ) the sequence number.  rates[] is the retry
 * chain (ended by PHY_NONE; rates[0].phy NONE: the provider chooses).
 * tx_ack returns the CB once the frame's fate is known; `txs' says what
 * happened, final_rate and retries how.  Status: UDI_OK when the frame
 * was tried (txs ACKED, SENT, FAILED, UNKNOWN); otherwise txs DROPPED
 * and NOT_SUPPORTED (a rate, queue, flag or slot the device cannot
 * use), NOT_UNDERSTOOD (too short or too long), INVALID_STATE (radio
 * off), BUSY (beyond max_req), ABORTED (RADIO off), TERMINATED
 * (unbind) or NOT_RESPONDING (gone).
 */
#define UDI_X_WLAN_TX_NO_ACK		0x0001	/* do not wait for an ACK
						   (group-addressed frames,
						   QoS no-ack) */
/* 0x0002, 0x0004, 0x0008: 0.90's SHORT_PREAMBLE, RTS, CTS_TO_SELF, now
   UDI_X_WLAN_RF_* per rate */
#define UDI_X_WLAN_TX_HW_SEQ		0x0010	/* hardware sets the sequence
						   number (OFF_HW_SEQ) */
#define UDI_X_WLAN_TX_HWCRYPT		0x0020	/* the hardware encrypts with
						   sta_slot's pairwise key:
						   the frame has the Protected
						   bit set and a plaintext
						   body without IV, MIC or ICV
						   (OFF_CRYPT_TX) */
#define UDI_X_WLAN_TX_TIMESTAMP		0x0040	/* insert TSF (beacons, probe
						   responses) */
/* 0x0080, 0x0100: 0.90's BW40, SGI, now rate bw / gi */
#define UDI_X_WLAN_TX_NO_FALLBACK	0x0200	/* only the rates in rates[]:
						   no hardware fallback table */
#define UDI_X_WLAN_TX_AMPDU_OK		0x0400	/* may be aggregated
						   (OFF_AMPDU_TX, W6) */
#define UDI_X_WLAN_TX_IV_SPACE		0x0800	/* with HWCRYPT: the frame has
						   room for the IV/Extended IV
						   after the header, which the
						   device fills (OFF_TX_IV) */

/* queues */
#define UDI_X_WLAN_Q_BE			0
#define UDI_X_WLAN_Q_BK			1
#define UDI_X_WLAN_Q_VI			2
#define UDI_X_WLAN_Q_VO			3
#define UDI_X_WLAN_Q_MGMT		4
#define UDI_X_WLAN_Q_CAB		5	/* after the next DTIM beacon
						   (AP, W10) */

/* txs (ack): the frame's fate */
#define UDI_X_WLAN_TXS_ACKED		1	/* sent and acknowledged */
#define UDI_X_WLAN_TXS_SENT		2	/* sent; no ACK was asked for */
#define UDI_X_WLAN_TXS_FAILED		3	/* no ACK after every retry */
#define UDI_X_WLAN_TXS_UNKNOWN		4	/* sent; the hardware gave no
						   ACK report for it */
#define UDI_X_WLAN_TXS_DROPPED		5	/* never sent */

/* ack_flags */
#define UDI_X_WLAN_TXA_RETRIES_EST	0x01	/* retries is a lower bound
						   inferred from the rate the
						   hardware fell back to */
#define UDI_X_WLAN_TXA_PER_RATE		0x02	/* rates[i].count = tries made
						   at entry i */
#define UDI_X_WLAN_TXA_AMPDU		0x04	/* status from a BlockAck */

typedef struct {
	udi_cb_t	gcb;
	udi_buf_t	*frame;		/* req: the MPDU */
	udi_ubit32_t	flags;		/* req: UDI_X_WLAN_TX_* */
	udi_x_wlan_rate_t rates[UDI_X_WLAN_N_RATES];	/* req: retry chain */
	udi_x_wlan_rate_t final_rate;	/* ack: rate of the last try (phy
					   NONE: unknown); count: tries */
	udi_ubit8_t	sta_slot;	/* req: station slot of the receiver,
					   or UDI_X_WLAN_NO_SLOT */
	udi_ubit8_t	queue;		/* req: UDI_X_WLAN_Q_* */
	udi_ubit8_t	tid;		/* req: QoS TID 0..15 (aggregation) */
	udi_ubit8_t	vif_id;		/* req: 0 (W4) */
	udi_ubit8_t	link_id;	/* req: 0 (W19) */
	udi_ubit8_t	txs;		/* ack: UDI_X_WLAN_TXS_* */
	udi_ubit8_t	retries;	/* ack: retries (0xFF: unknown) */
	udi_ubit8_t	ack_flags;	/* ack: UDI_X_WLAN_TXA_* */
	udi_ubit8_t	reserved[4];
} udi_x_wlan_tx_cb_t;

/* ---- receive (provider -> client) ----------------------------------------
 * rx_ind carries one MPDU as received (header + body, no FCS, any
 * hardware padding removed; at most max_frame bytes).  When the hardware
 * decrypted it (RX_DECRYPTED) the Protected bit is still set as received
 * and the IV/Extended IV are still in the frame (unless RX_IV_STRIPPED);
 * MIC and ICV have been removed (RX_MIC_STRIPPED says so explicitly).
 * The client returns the CB (and may keep the buffer: it sets frame to
 * NULL; the provider allocates a new one as needed).
 */
#define UDI_X_WLAN_RX_DECRYPTED		0x00000001
#define UDI_X_WLAN_RX_MIC_FAIL		0x00000002	/* TKIP Michael failure
							   (countermeasures) */
#define UDI_X_WLAN_RX_ICV_ERR		0x00000004	/* decryption failed */
#define UDI_X_WLAN_RX_FCS_ERR		0x00000008	/* RXF_FCS_FAIL only */
/* 0x10, 0x20, 0x40: 0.90's SHORT_PREAMBLE, BW40, SGI, now in rate */
#define UDI_X_WLAN_RX_AMPDU		0x00000080	/* part of an A-MPDU
							   (ampdu_ref) */
#define UDI_X_WLAN_RX_MYBSS		0x00000100	/* BSSID matches ours */
#define UDI_X_WLAN_RX_TO_ME		0x00000200	/* unicast to our addr */
#define UDI_X_WLAN_RX_TSF_VALID		0x00000400	/* tsf_lo/hi valid */
#define UDI_X_WLAN_RX_PN_VALIDATED	0x00000800	/* the device did the
							   replay check */
#define UDI_X_WLAN_RX_IV_STRIPPED	0x00001000
#define UDI_X_WLAN_RX_MIC_STRIPPED	0x00002000
#define UDI_X_WLAN_RX_REORDERED		0x00004000	/* the device did the
							   A-MPDU reordering */

#define UDI_X_WLAN_RSSI_NONE		(-128)

typedef struct {
	udi_cb_t	gcb;
	udi_buf_t	*frame;		/* the MPDU */
	udi_ubit32_t	flags;		/* UDI_X_WLAN_RX_* */
	udi_ubit32_t	tsf_lo;		/* TSF at the first symbol (mactime) */
	udi_ubit32_t	tsf_hi;
	udi_x_mono_t	time;		/* when it was received ({0,0}:
					   unknown, META_CATALOGUE.md 1.6) */
	udi_ubit32_t	ampdu_ref;	/* RX_AMPDU: frames of one A-MPDU
					   share it */
	udi_x_wlan_rate_t rate;		/* as received (phy NONE: unknown) */
	udi_ubit16_t	freq;		/* MHz of the channel it came on */
	udi_sbit8_t	rssi;		/* dBm, best chain */
	udi_sbit8_t	rssi_chain[4];	/* dBm per chain, RSSI_NONE if
					   absent */
	udi_sbit8_t	noise;		/* dBm, or RSSI_NONE */
	udi_ubit8_t	band;		/* UDI_X_WLAN_BAND_* */
	udi_ubit8_t	sta_slot;	/* station slot of the transmitter
					   (hardware match), or NO_SLOT */
	udi_ubit8_t	key_idx;	/* key used (RX_DECRYPTED) */
	udi_ubit8_t	vif_id;		/* the vif it matched, or NO_VIF */
	udi_ubit8_t	link_id;	/* 0 (W19) */
	udi_ubit8_t	reserved[3];
} udi_x_wlan_rx_cb_t;

/* ---- events (provider -> client) -----------------------------------------
 * Provider-owned cbs (allocated at bind, counted in n_ind); one is kept
 * for GONE.  Events that would find no free cb are coalesced: the next
 * one carries UDI_X_WLAN_EVF_DROPPED.  `data' is NULL unless the event
 * says otherwise (reserved for EV_REGDOM's channel list, W16).
 *
 * event          arg0                       arg1
 * RADIO          1 on, 0 off (by the        -
 *                provider: fatal error,
 *                RESUME with STATE_LOST)
 * RFKILL         1 blocked, 0 released      -
 * HW_ERROR       driver code; the provider  -
 *                reset the chip:
 *                EVF_STATE_LOST
 * TBTT           -  (beacon time, AP/IBSS: update the beacon now)
 * GONE           -  (final event: the device went away)
 * Reserved (W6-W16; sent only by a provider with the matching bit):
 * TXQ            queue                      room (frames) (W14)
 * SCAN_DONE      scan id                    1 aborted     (W7)
 * ROC_READY / ROC_EXPIRED                                 (W7)
 * BA_TIMEOUT     slot                       TID           (W6)
 * STA_PS         slot                       1 asleep      (W10)
 * REGDOM         ISO 3166-1 alpha-2 in the low 16 bits;   (W11)
 *                data: channel list
 * RADAR          freq (MHz)                 width (BW_*)  (W12)
 * BEACON_LOSS    -                                        (W16)
 * CQM            1 RSSI below, 0 above      RSSI (dBm)    (W16)
 */
#define UDI_X_WLAN_EV_RADIO		1
#define UDI_X_WLAN_EV_RFKILL		2
#define UDI_X_WLAN_EV_HW_ERROR		3
#define UDI_X_WLAN_EV_TBTT		4
#define UDI_X_WLAN_EV_GONE		5
#define UDI_X_WLAN_EV_TXQ		6
#define UDI_X_WLAN_EV_SCAN_DONE		7
#define UDI_X_WLAN_EV_ROC_READY		8
#define UDI_X_WLAN_EV_ROC_EXPIRED	9
#define UDI_X_WLAN_EV_BA_TIMEOUT	10
#define UDI_X_WLAN_EV_STA_PS		11
#define UDI_X_WLAN_EV_REGDOM		12
#define UDI_X_WLAN_EV_RADAR		13
#define UDI_X_WLAN_EV_BEACON_LOSS	14
#define UDI_X_WLAN_EV_CQM		15

/* event flags */
#define UDI_X_WLAN_EVF_DROPPED		0x01	/* events were coalesced */
#define UDI_X_WLAN_EVF_STATE_LOST	0x02	/* the device lost the
						   client's state (keys,
						   stations, beacon,
						   channel): re-send it */

typedef struct {
	udi_cb_t	gcb;
	udi_buf_t	*data;		/* NULL (see above) */
	udi_ubit32_t	arg0;
	udi_ubit32_t	arg1;
	udi_x_mono_t	time;		/* when it happened ({0,0}: unknown) */
	udi_ubit8_t	event;		/* UDI_X_WLAN_EV_* */
	udi_ubit8_t	flags;		/* UDI_X_WLAN_EVF_* */
	udi_ubit8_t	vif_id;		/* 0 (W4) */
	udi_ubit8_t	reserved[5];
} udi_x_wlan_event_cb_t;

/* ---- firmware (provider -> client) ----------------------------------------
 * fw_req asks the client for a firmware file by name (as linux-firmware
 * names it, e.g. "rt2860.bin": bytes, NUL-ended, at most
 * UDI_X_WLAN_FW_NAME_MAX - 1); fw_ack hands it over in `image' (the
 * provider owns it from then on, at most max_len bytes) with UDI_OK, or
 * UDI_STAT_NOT_UNDERSTOOD (no such file, or larger than max_len) with
 * image NULL.  Firmware is data, never part of a driver or of this
 * metalanguage.
 * Deprecated in favour of a shared firmware service (udi_x_fw,
 * REVIEW_COMMS X8: open decision), which reads in chunks of at most
 * 64 KiB; kept in 0.9x for drivers/udi_rt2800.
 */
#define UDI_X_WLAN_FW_NAME_MAX		64

typedef struct {
	udi_cb_t	gcb;
	udi_ubit8_t	name[UDI_X_WLAN_FW_NAME_MAX];	/* req: NUL-ended */
	udi_buf_t	*image;		/* ack */
	udi_ubit32_t	max_len;	/* req: largest image acceptable */
	udi_ubit8_t	reserved[4];
} udi_x_wlan_fw_cb_t;

/* ---- operations ------------------------------------------------------ */

typedef void udi_x_wlan_bind_req_op_t(udi_x_wlan_bind_cb_t *cb);
typedef void udi_x_wlan_bind_ack_op_t(udi_x_wlan_bind_cb_t *cb,
				      udi_status_t status);
typedef void udi_x_wlan_unbind_req_op_t(udi_x_wlan_bind_cb_t *cb);
typedef void udi_x_wlan_unbind_ack_op_t(udi_x_wlan_bind_cb_t *cb);
typedef void udi_x_wlan_ctrl_req_op_t(udi_x_wlan_ctrl_cb_t *cb);
typedef void udi_x_wlan_ctrl_ack_op_t(udi_x_wlan_ctrl_cb_t *cb,
				      udi_status_t status);
typedef void udi_x_wlan_tx_req_op_t(udi_x_wlan_tx_cb_t *cb);
typedef void udi_x_wlan_tx_ack_op_t(udi_x_wlan_tx_cb_t *cb,
				    udi_status_t status);
typedef void udi_x_wlan_rx_ind_op_t(udi_x_wlan_rx_cb_t *cb);
typedef void udi_x_wlan_rx_res_op_t(udi_x_wlan_rx_cb_t *cb);
typedef void udi_x_wlan_event_ind_op_t(udi_x_wlan_event_cb_t *cb);
typedef void udi_x_wlan_event_res_op_t(udi_x_wlan_event_cb_t *cb);
typedef void udi_x_wlan_fw_req_op_t(udi_x_wlan_fw_cb_t *cb);
typedef void udi_x_wlan_fw_ack_op_t(udi_x_wlan_fw_cb_t *cb,
				    udi_status_t status);

udi_x_wlan_bind_req_op_t	udi_x_wlan_bind_req;
udi_x_wlan_bind_ack_op_t	udi_x_wlan_bind_ack;
udi_x_wlan_unbind_req_op_t	udi_x_wlan_unbind_req;
udi_x_wlan_unbind_ack_op_t	udi_x_wlan_unbind_ack;
udi_x_wlan_ctrl_req_op_t	udi_x_wlan_ctrl_req;
udi_x_wlan_ctrl_ack_op_t	udi_x_wlan_ctrl_ack;
udi_x_wlan_tx_req_op_t		udi_x_wlan_tx_req;
udi_x_wlan_tx_ack_op_t		udi_x_wlan_tx_ack;
udi_x_wlan_rx_ind_op_t		udi_x_wlan_rx_ind;
udi_x_wlan_rx_res_op_t		udi_x_wlan_rx_res;
udi_x_wlan_event_ind_op_t	udi_x_wlan_event_ind;
udi_x_wlan_event_res_op_t	udi_x_wlan_event_res;
udi_x_wlan_fw_req_op_t		udi_x_wlan_fw_req;
udi_x_wlan_fw_ack_op_t		udi_x_wlan_fw_ack;

/* provider (device driver) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_wlan_bind_req_op_t	*bind_req_op;
	udi_x_wlan_unbind_req_op_t	*unbind_req_op;
	udi_x_wlan_ctrl_req_op_t	*ctrl_req_op;
	udi_x_wlan_tx_req_op_t		*tx_req_op;
	udi_x_wlan_rx_res_op_t		*rx_res_op;
	udi_x_wlan_event_res_op_t	*event_res_op;
	udi_x_wlan_fw_ack_op_t		*fw_ack_op;
} udi_x_wlan_provider_ops_t;

/* client (OS 802.11 stack) ops vector */
typedef const struct {
	udi_channel_event_ind_op_t	*channel_event_ind_op;
	udi_x_wlan_bind_ack_op_t	*bind_ack_op;
	udi_x_wlan_unbind_ack_op_t	*unbind_ack_op;
	udi_x_wlan_ctrl_ack_op_t	*ctrl_ack_op;
	udi_x_wlan_tx_ack_op_t		*tx_ack_op;
	udi_x_wlan_rx_ind_op_t		*rx_ind_op;
	udi_x_wlan_event_ind_op_t	*event_ind_op;
	udi_x_wlan_fw_req_op_t		*fw_req_op;
} udi_x_wlan_client_ops_t;

#endif /* _UDI_X_WLAN_H */
