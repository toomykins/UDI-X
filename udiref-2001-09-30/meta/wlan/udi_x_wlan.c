/*
 * meta/wlan/udi_x_wlan.c -- Wireless LAN Device Metalanguage library
 *
 * Marshalling stubs and op templates for udi_x_wlan (udi_x_wlan.h).
 * Patterned on the input metalanguage library (meta/input).
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */

#define UDI_VERSION 0x101
#ifndef UDI_X_WLAN_VERSION
#define UDI_X_WLAN_VERSION 0x091
#endif
#include <udi.h>
#include <udi_x_wlan.h>

/* op_idx: provider ops vector order (index 0 is channel_event_ind) */
#define WLAN_BIND_REQ		1
#define WLAN_UNBIND_REQ		2
#define WLAN_CTRL_REQ		3
#define WLAN_TX_REQ		4
#define WLAN_RX_RES		5
#define WLAN_EVENT_RES		6
#define WLAN_FW_ACK		7
/* op_idx: client ops vector order */
#define WLAN_BIND_ACK		1
#define WLAN_UNBIND_ACK		2
#define WLAN_CTRL_ACK		3
#define WLAN_TX_ACK		4
#define WLAN_RX_IND		5
#define WLAN_EVENT_IND		6
#define WLAN_FW_REQ		7

/* ---- visible layouts (must follow the cb structs field by field) ----
 *
 * env/common/udi_layout.c aligns a UDI_DL_ARRAY to its whole size, so
 * only 8-byte arrays at multiples of 8 (and name[64] at 0) stay arrays;
 * every other array, and the nested rate and chandef records, is spelled
 * out element by element (META_CATALOGUE.md 1.11).  Every visible part
 * is a multiple of the pointer size, so the C struct has no tail padding
 * the layout does not count.  tests/meta-layout.c and the rt2800 host
 * test check each size against sizeof.
 *
 * Buffers travel only in the direction that carries data
 * (see META_CATALOGUE.md 1.7).  BUF_ALWAYS on the op that hands data over, BUF_NEVER on the one
 * that only hands the buffer back.  BUF_NEVER is a preserve test that
 * can never match: (byte 0 & 0x01) == 0x02.  A mask of 0 would mean
 * "always preserve".
 */

#define U8	UDI_DL_UBIT8_T
#define S8	UDI_DL_SBIT8_T
#define U16	UDI_DL_UBIT16_T
#define U32	UDI_DL_UBIT32_T
#define U8X8	U8, U8, U8, U8, U8, U8, U8, U8
#define BUF_ALWAYS	UDI_X_DL_BUF_ALWAYS
#define BUF_NEVER	UDI_X_DL_BUF_NEVER
#define CHANDEF		U16, U16, U16, U8, U8		/* udi_x_wlan_chandef_t */
#define RATE		U8X8				/* udi_x_wlan_rate_t */

#define BIND_LAYOUT(ext) \
	UDI_X_BIND_HDR_LAYOUT,				/* meta_version .. */ \
	UDI_DL_ARRAY, 8, U8, UDI_DL_END,		/* mac_addr */ \
	ext,						/* ext */ \
	U32, U32, U32, U32,				/* caps .. hw_rev */ \
	U8X8, U8X8, U8X8, U8X8, U8X8, U8X8, U8X8, U8X8,	/* chan_5ghz */ \
	U16, U16, U16, U16, U16, U16, U16, U16, U16,	/* chan_2ghz.. */ \
	U8, U8, U8, U8, U8, U8, S8, U8, U8,		/* bands .. n_vifs */ \
	U8, U8, U8, U8, U8,				/* reserved */ \
	UDI_DL_END

static udi_layout_t bind_req_layout[] = { BIND_LAYOUT(BUF_NEVER) };
static udi_layout_t bind_ack_layout[] = { BIND_LAYOUT(BUF_ALWAYS) };

#define CTRL_LAYOUT(buf) \
	U8X8,					/* op .. reserved0 */ \
	U8X8, U8X8, U8X8, U8X8,			/* key */ \
	UDI_DL_ARRAY, 8, U8, UDI_DL_END,	/* addr */ \
	UDI_DL_ARRAY, 8, U8, UDI_DL_END,	/* seq */ \
	buf,					/* buf */ \
	U32, U32, U32, U32,			/* val */ \
	CHANDEF,				/* chan */ \
	RATE,					/* rate */ \
	UDI_DL_END

static udi_layout_t ctrl_req_layout[] = { CTRL_LAYOUT(BUF_ALWAYS) };
static udi_layout_t ctrl_ack_layout[] = { CTRL_LAYOUT(BUF_NEVER) };

#define TX_LAYOUT(buf) \
	buf,					/* frame */ \
	U32,					/* flags */ \
	RATE, RATE, RATE, RATE,			/* rates */ \
	RATE,					/* final_rate */ \
	U8X8,					/* sta_slot .. ack_flags */ \
	U8, U8, U8, U8,				/* reserved */ \
	UDI_DL_END

static udi_layout_t tx_req_layout[] = { TX_LAYOUT(BUF_ALWAYS) };
static udi_layout_t tx_ack_layout[] = { TX_LAYOUT(BUF_NEVER) };

#define RX_LAYOUT(buf) \
	buf,					/* frame */ \
	U32, U32, U32,				/* flags, tsf_lo, tsf_hi */ \
	UDI_X_MONO_LAYOUT,			/* time */ \
	U32,					/* ampdu_ref */ \
	RATE,					/* rate */ \
	U16,					/* freq */ \
	S8, S8, S8, S8, S8, S8,			/* rssi, rssi_chain, noise */ \
	U8, U8, U8, U8, U8,			/* band .. link_id */ \
	U8, U8, U8,				/* reserved */ \
	UDI_DL_END

static udi_layout_t rx_ind_layout[] = { RX_LAYOUT(BUF_ALWAYS) };
static udi_layout_t rx_res_layout[] = { RX_LAYOUT(BUF_NEVER) };

#define EVENT_LAYOUT(buf) \
	buf,					/* data */ \
	U32, U32,				/* arg0, arg1 */ \
	UDI_X_MONO_LAYOUT,			/* time */ \
	U8, U8, U8,				/* event, flags, vif_id */ \
	U8, U8, U8, U8, U8,			/* reserved */ \
	UDI_DL_END

static udi_layout_t event_ind_layout[] = { EVENT_LAYOUT(BUF_ALWAYS) };
static udi_layout_t event_res_layout[] = { EVENT_LAYOUT(BUF_NEVER) };

#define FW_LAYOUT(buf) \
	UDI_DL_ARRAY, UDI_X_WLAN_FW_NAME_MAX, U8, UDI_DL_END,	/* name */ \
	buf,					/* image */ \
	U32,					/* max_len */ \
	U8, U8, U8, U8,				/* reserved */ \
	UDI_DL_END

static udi_layout_t fw_req_layout[] = { FW_LAYOUT(BUF_NEVER) };
static udi_layout_t fw_ack_layout[] = { FW_LAYOUT(BUF_ALWAYS) };

#undef U8
#undef S8
#undef U16
#undef U32
#undef U8X8

static udi_layout_t empty_layout[] = { UDI_DL_END };
static udi_layout_t status_layout[] = { UDI_DL_STATUS_T, UDI_DL_END };

/*
 * For the host test: the visible layout of cb number
 * n (UDI_X_WLAN_*_CB_NUM) as the op that hands the cb over uses it
 * (bind_req, ctrl_req, tx_req, rx_ind, event_ind, fw_req), or NULL.
 * udi_x_wlan_cb_layout_back: the layout of the op that hands it back
 * (bind_ack, ctrl_ack, tx_ack, rx_res, event_res, fw_ack); same size,
 * other buffer direction.
 */
udi_layout_t *udi_x_wlan_cb_layout(udi_index_t n);
udi_layout_t *udi_x_wlan_cb_layout_back(udi_index_t n);

udi_layout_t *
udi_x_wlan_cb_layout(udi_index_t n)
{
	switch (n) {
	case UDI_X_WLAN_BIND_CB_NUM:	return bind_req_layout;
	case UDI_X_WLAN_CTRL_CB_NUM:	return ctrl_req_layout;
	case UDI_X_WLAN_TX_CB_NUM:	return tx_req_layout;
	case UDI_X_WLAN_RX_CB_NUM:	return rx_ind_layout;
	case UDI_X_WLAN_EVENT_CB_NUM:	return event_ind_layout;
	case UDI_X_WLAN_FW_CB_NUM:	return fw_req_layout;
	}
	return NULL;
}

udi_layout_t *
udi_x_wlan_cb_layout_back(udi_index_t n)
{
	switch (n) {
	case UDI_X_WLAN_BIND_CB_NUM:	return bind_ack_layout;
	case UDI_X_WLAN_CTRL_CB_NUM:	return ctrl_ack_layout;
	case UDI_X_WLAN_TX_CB_NUM:	return tx_ack_layout;
	case UDI_X_WLAN_RX_CB_NUM:	return rx_res_layout;
	case UDI_X_WLAN_EVENT_CB_NUM:	return event_res_layout;
	case UDI_X_WLAN_FW_CB_NUM:	return fw_ack_layout;
	}
	return NULL;
}

/* For the host test: the C size of cb number n's visible part. */
udi_size_t udi_x_wlan_cb_visible(udi_index_t n);

udi_size_t
udi_x_wlan_cb_visible(udi_index_t n)
{
	switch (n) {
	case UDI_X_WLAN_BIND_CB_NUM:
		return sizeof (udi_x_wlan_bind_cb_t) - sizeof (udi_cb_t);
	case UDI_X_WLAN_CTRL_CB_NUM:
		return sizeof (udi_x_wlan_ctrl_cb_t) - sizeof (udi_cb_t);
	case UDI_X_WLAN_TX_CB_NUM:
		return sizeof (udi_x_wlan_tx_cb_t) - sizeof (udi_cb_t);
	case UDI_X_WLAN_RX_CB_NUM:
		return sizeof (udi_x_wlan_rx_cb_t) - sizeof (udi_cb_t);
	case UDI_X_WLAN_EVENT_CB_NUM:
		return sizeof (udi_x_wlan_event_cb_t) - sizeof (udi_cb_t);
	case UDI_X_WLAN_FW_CB_NUM:
		return sizeof (udi_x_wlan_fw_cb_t) - sizeof (udi_cb_t);
	}
	return 0;
}

/* ---- return and replay table (META_CATALOGUE.md 1.9) -------------------
 * One row per op that hands a cb over (req, ind).  ctrl_req is replayed
 * by sub-op (the `op' byte, offset 0 of the visible part), in the order
 * of wlan_state_ops: what a restarted provider needs to be back where
 * the client left it.  RADIO is first: it reloads the firmware.
 * Known limit: "last value per sub-op" keeps one STA_ADD/KEY_SET/
 * SET_EDCA, though the client sets one per slot/key index/AC; a replay
 * keyed by (op, slot/key_idx) is open question Q-W1 in
 * META_CATALOGUE.md.  tx is never replayed (it transmits).
 */
static const udi_ubit8_t wlan_state_ops[] = {
	UDI_X_WLAN_CTRL_RADIO, UDI_X_WLAN_CTRL_SET_CHANNEL,
	UDI_X_WLAN_CTRL_SET_TXPOWER, UDI_X_WLAN_CTRL_SET_MODE,
	UDI_X_WLAN_CTRL_VIF_ADD, UDI_X_WLAN_CTRL_SET_MACADDR,
	UDI_X_WLAN_CTRL_SET_BSSID, UDI_X_WLAN_CTRL_SET_FILTER,
	UDI_X_WLAN_CTRL_SET_BSS, UDI_X_WLAN_CTRL_SET_EDCA,
	UDI_X_WLAN_CTRL_SET_COUNTRY, UDI_X_WLAN_CTRL_STA_ADD,
	UDI_X_WLAN_CTRL_STA_STATE, UDI_X_WLAN_CTRL_KEY_SET,
	UDI_X_WLAN_CTRL_BEACON, UDI_X_WLAN_CTRL_TSF_SYNC,
	UDI_X_WLAN_CTRL_BA_START, UDI_X_WLAN_CTRL_SET_PS,
	UDI_X_WLAN_CTRL_SET_TIM, UDI_X_WLAN_CTRL_SET_WAKE
};

#define P	UDI_X_WLAN_PROVIDER_OPS_NUM
#define C	UDI_X_WLAN_CLIENT_OPS_NUM

const udi_x_ret_entry_t udi_x_wlan_ret_tbl[] = {
	{ P, WLAN_BIND_REQ, C, WLAN_BIND_ACK, UDI_X_SYNTH_STATUS,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ P, WLAN_UNBIND_REQ, C, WLAN_UNBIND_ACK, UDI_X_SYNTH_NONE,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ P, WLAN_CTRL_REQ, C, WLAN_CTRL_ACK, UDI_X_SYNTH_STATUS,
	  UDI_X_REPLAY_BY_KEY, 0, sizeof wlan_state_ops, wlan_state_ops, NULL, 0, 0 },
	{ P, WLAN_TX_REQ, C, WLAN_TX_ACK, UDI_X_SYNTH_STATUS,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ C, WLAN_RX_IND, P, WLAN_RX_RES, UDI_X_SYNTH_NONE,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ C, WLAN_EVENT_IND, P, WLAN_EVENT_RES, UDI_X_SYNTH_NONE,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ C, WLAN_FW_REQ, P, WLAN_FW_ACK, UDI_X_SYNTH_STATUS,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ 0, 0, 0, 0, 0, 0, 0, 0, NULL, NULL, 0, 0 }
};

#undef P
#undef C

/* ---- stubs ---------------------------------------------------------- */

extern udi_mei_init_t udi_meta_info;

UDI_MEI_STUBS(udi_x_wlan_bind_req, udi_x_wlan_bind_cb_t, 0, (), (), (),
	      UDI_X_WLAN_PROVIDER_OPS_NUM, WLAN_BIND_REQ)
UDI_MEI_STUBS(udi_x_wlan_bind_ack, udi_x_wlan_bind_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_WLAN_CLIENT_OPS_NUM, WLAN_BIND_ACK)
UDI_MEI_STUBS(udi_x_wlan_unbind_req, udi_x_wlan_bind_cb_t, 0, (), (), (),
	      UDI_X_WLAN_PROVIDER_OPS_NUM, WLAN_UNBIND_REQ)
UDI_MEI_STUBS(udi_x_wlan_unbind_ack, udi_x_wlan_bind_cb_t, 0, (), (), (),
	      UDI_X_WLAN_CLIENT_OPS_NUM, WLAN_UNBIND_ACK)
UDI_MEI_STUBS(udi_x_wlan_ctrl_req, udi_x_wlan_ctrl_cb_t, 0, (), (), (),
	      UDI_X_WLAN_PROVIDER_OPS_NUM, WLAN_CTRL_REQ)
UDI_MEI_STUBS(udi_x_wlan_ctrl_ack, udi_x_wlan_ctrl_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_WLAN_CLIENT_OPS_NUM, WLAN_CTRL_ACK)
UDI_MEI_STUBS(udi_x_wlan_tx_req, udi_x_wlan_tx_cb_t, 0, (), (), (),
	      UDI_X_WLAN_PROVIDER_OPS_NUM, WLAN_TX_REQ)
UDI_MEI_STUBS(udi_x_wlan_tx_ack, udi_x_wlan_tx_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_WLAN_CLIENT_OPS_NUM, WLAN_TX_ACK)
UDI_MEI_STUBS(udi_x_wlan_rx_ind, udi_x_wlan_rx_cb_t, 0, (), (), (),
	      UDI_X_WLAN_CLIENT_OPS_NUM, WLAN_RX_IND)
UDI_MEI_STUBS(udi_x_wlan_rx_res, udi_x_wlan_rx_cb_t, 0, (), (), (),
	      UDI_X_WLAN_PROVIDER_OPS_NUM, WLAN_RX_RES)
UDI_MEI_STUBS(udi_x_wlan_event_ind, udi_x_wlan_event_cb_t, 0, (), (), (),
	      UDI_X_WLAN_CLIENT_OPS_NUM, WLAN_EVENT_IND)
UDI_MEI_STUBS(udi_x_wlan_event_res, udi_x_wlan_event_cb_t, 0, (), (), (),
	      UDI_X_WLAN_PROVIDER_OPS_NUM, WLAN_EVENT_RES)
UDI_MEI_STUBS(udi_x_wlan_fw_req, udi_x_wlan_fw_cb_t, 0, (), (), (),
	      UDI_X_WLAN_CLIENT_OPS_NUM, WLAN_FW_REQ)
UDI_MEI_STUBS(udi_x_wlan_fw_ack, udi_x_wlan_fw_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_WLAN_PROVIDER_OPS_NUM, WLAN_FW_ACK)

/* ---- op templates --------------------------------------------------- */

#define T(name, cat, flags, cbnum, cops, cidx, eops, eidx, vis, mar) \
	{ #name, cat, flags, cbnum, cops, cidx, eops, eidx, \
	  name##_direct, name##_backend, vis, mar }

static udi_mei_op_template_t provider_templates[] = {
	T(udi_x_wlan_bind_req, UDI_MEI_OPCAT_REQ, 0,
	  UDI_X_WLAN_BIND_CB_NUM,
	  UDI_X_WLAN_CLIENT_OPS_NUM, WLAN_BIND_ACK, 0, 0,
	  bind_req_layout, empty_layout),
	T(udi_x_wlan_unbind_req, UDI_MEI_OPCAT_REQ, 0,
	  UDI_X_WLAN_BIND_CB_NUM,
	  UDI_X_WLAN_CLIENT_OPS_NUM, WLAN_UNBIND_ACK, 0, 0,
	  bind_req_layout, empty_layout),
	T(udi_x_wlan_ctrl_req, UDI_MEI_OPCAT_REQ, 0,
	  UDI_X_WLAN_CTRL_CB_NUM,
	  UDI_X_WLAN_CLIENT_OPS_NUM, WLAN_CTRL_ACK, 0, 0,
	  ctrl_req_layout, empty_layout),
	T(udi_x_wlan_tx_req, UDI_MEI_OPCAT_REQ, 0,
	  UDI_X_WLAN_TX_CB_NUM,
	  UDI_X_WLAN_CLIENT_OPS_NUM, WLAN_TX_ACK, 0, 0,
	  tx_req_layout, empty_layout),
	T(udi_x_wlan_rx_res, UDI_MEI_OPCAT_RES, 0,
	  UDI_X_WLAN_RX_CB_NUM,
	  0, 0, 0, 0, rx_res_layout, empty_layout),
	T(udi_x_wlan_event_res, UDI_MEI_OPCAT_RES, 0,
	  UDI_X_WLAN_EVENT_CB_NUM,
	  0, 0, 0, 0, event_res_layout, empty_layout),
	T(udi_x_wlan_fw_ack, UDI_MEI_OPCAT_ACK, 0,
	  UDI_X_WLAN_FW_CB_NUM,
	  0, 0, 0, 0, fw_ack_layout, status_layout),
	{ NULL }
};

static udi_mei_op_template_t client_templates[] = {
	T(udi_x_wlan_bind_ack, UDI_MEI_OPCAT_ACK, 0,
	  UDI_X_WLAN_BIND_CB_NUM,
	  0, 0, 0, 0, bind_ack_layout, status_layout),
	T(udi_x_wlan_unbind_ack, UDI_MEI_OPCAT_ACK, 0,
	  UDI_X_WLAN_BIND_CB_NUM,
	  0, 0, 0, 0, bind_req_layout, empty_layout),
	T(udi_x_wlan_ctrl_ack, UDI_MEI_OPCAT_ACK, 0,
	  UDI_X_WLAN_CTRL_CB_NUM,
	  0, 0, 0, 0, ctrl_ack_layout, status_layout),
	T(udi_x_wlan_tx_ack, UDI_MEI_OPCAT_ACK, 0,
	  UDI_X_WLAN_TX_CB_NUM,
	  0, 0, 0, 0, tx_ack_layout, status_layout),
	T(udi_x_wlan_rx_ind, UDI_MEI_OPCAT_IND, 0,
	  UDI_X_WLAN_RX_CB_NUM,
	  UDI_X_WLAN_PROVIDER_OPS_NUM, WLAN_RX_RES, 0, 0,
	  rx_ind_layout, empty_layout),
	T(udi_x_wlan_event_ind, UDI_MEI_OPCAT_IND, 0,
	  UDI_X_WLAN_EVENT_CB_NUM,
	  UDI_X_WLAN_PROVIDER_OPS_NUM, WLAN_EVENT_RES, 0, 0,
	  event_ind_layout, empty_layout),
	T(udi_x_wlan_fw_req, UDI_MEI_OPCAT_REQ, 0,
	  UDI_X_WLAN_FW_CB_NUM,
	  UDI_X_WLAN_PROVIDER_OPS_NUM, WLAN_FW_ACK, 0, 0,
	  fw_req_layout, empty_layout),
	{ NULL }
};

#undef T

static udi_mei_ops_vec_template_t wlan_ops_vec_templates[] = {
	{ UDI_X_WLAN_PROVIDER_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  provider_templates },
	{ UDI_X_WLAN_CLIENT_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_INITIATOR |
	  UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  client_templates },
	{ 0, 0, NULL }
};

static udi_ubit8_t
wlan_rank(udi_ubit32_t attr_device_match, void **attr_value_list)
{
	(void)attr_device_match;
	(void)attr_value_list;
	return 0;	/* the env ranks by attribute count */
}

udi_mei_init_t udi_meta_info = {
	wlan_ops_vec_templates,
	wlan_rank
};
