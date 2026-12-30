/*
 * meta/bt/udi_x_bt.c -- Bluetooth HCI Transport Metalanguage library
 *
 * Marshalling stubs and op templates for udi_x_bt (udi_x_bt.h).
 * Patterned on meta/input and meta/usbdi.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#define UDI_VERSION 0x101
#ifndef UDI_X_BT_VERSION
#define UDI_X_BT_VERSION 0x091
#endif
#include <udi.h>
#include <udi_x_bt.h>

/* op_idx: provider ops vector order (index 0 is channel_event_ind) */
#define BT_BIND_REQ	1
#define BT_UNBIND_REQ	2
#define BT_CTRL_REQ	3
#define BT_TX_REQ	4
#define BT_RX_RES	5
#define BT_EVENT_RES	6
/* op_idx: client ops vector order */
#define BT_BIND_ACK	1
#define BT_UNBIND_ACK	2
#define BT_CTRL_ACK	3
#define BT_TX_ACK	4
#define BT_RX_IND	5
#define BT_EVENT_IND	6

/* ---- visible layouts (must follow the cb structs field by field) ----
 *
 * A buffer travels only in the direction that carries data
 * (REVIEW_COMMS X2): BUF_ALWAYS on tx_req and rx_ind, BUF_NEVER on tx_ack
 * (pkt is NULL there anyway) and rx_res.  BUF_NEVER is a preserve test
 * that never matches: (byte 0 & 0x01) == 0x02 (a mask of 0 would mean
 * "always preserve").
 */
#define U8	UDI_DL_UBIT8_T
#define U16	UDI_DL_UBIT16_T
#define U32	UDI_DL_UBIT32_T
#define BUF_ALWAYS	UDI_X_DL_BUF_ALWAYS
#define BUF_NEVER	UDI_X_DL_BUF_NEVER

static udi_layout_t bind_layout[] = {
	UDI_X_BIND_HDR_LAYOUT,		/* meta_version .. instance_flags */
	U8, U8, U8, U8, U8, U8, U8, U8,	/* transport .. reserved0 */
	U16, U16, U16, U16, U16, U16,	/* max_acl .. reserved1 */
	U32,				/* quirks */
	UDI_DL_END
};
static udi_layout_t ctrl_layout[] = {
	U8, U8, U8, U8,			/* op, reserved */
	U32,				/* arg */
	UDI_DL_ARRAY, 8, U8, UDI_DL_END,	/* data */
	UDI_DL_END
};
static udi_layout_t tx_req_layout[] = {
	U8, U8, U8, U8,			/* type, reserved */
	BUF_ALWAYS,			/* pkt */
	UDI_DL_END
};
static udi_layout_t tx_ack_layout[] = {
	U8, U8, U8, U8,
	BUF_NEVER,
	UDI_DL_END
};
#define RX_LAYOUT(buf) \
	U8, U8, U8, U8,			/* type, flags, reserved */ \
	UDI_X_MONO_LAYOUT,		/* time */ \
	buf,				/* pkt */ \
	UDI_DL_END
static udi_layout_t rx_ind_layout[] = { RX_LAYOUT(BUF_ALWAYS) };
static udi_layout_t rx_res_layout[] = { RX_LAYOUT(BUF_NEVER) };
static udi_layout_t event_layout[] = {
	U8, U8, U8, U8,			/* event, flags, reserved */
	U32,				/* arg */
	UDI_X_MONO_LAYOUT,		/* time */
	UDI_DL_END
};
static udi_layout_t empty_layout[] = { UDI_DL_END };
static udi_layout_t status_layout[] = { UDI_DL_STATUS_T, UDI_DL_END };

#undef U8
#undef U16
#undef U32

/*
 * For the host test: the visible layout of cb number n
 * (UDI_X_BT_*_CB_NUM) as the op that hands it over uses it, the layout
 * of the op that hands it back, and the C size of its visible part.
 */
udi_layout_t *udi_x_bt_cb_layout(udi_index_t n);
udi_layout_t *udi_x_bt_cb_layout_back(udi_index_t n);
udi_size_t udi_x_bt_cb_visible(udi_index_t n);

udi_layout_t *
udi_x_bt_cb_layout(udi_index_t n)
{
	switch (n) {
	case UDI_X_BT_BIND_CB_NUM:	return bind_layout;
	case UDI_X_BT_CTRL_CB_NUM:	return ctrl_layout;
	case UDI_X_BT_TX_CB_NUM:	return tx_req_layout;
	case UDI_X_BT_RX_CB_NUM:	return rx_ind_layout;
	case UDI_X_BT_EVENT_CB_NUM:	return event_layout;
	}
	return NULL;
}

udi_layout_t *
udi_x_bt_cb_layout_back(udi_index_t n)
{
	switch (n) {
	case UDI_X_BT_TX_CB_NUM:	return tx_ack_layout;
	case UDI_X_BT_RX_CB_NUM:	return rx_res_layout;
	}
	return udi_x_bt_cb_layout(n);
}

udi_size_t
udi_x_bt_cb_visible(udi_index_t n)
{
	switch (n) {
	case UDI_X_BT_BIND_CB_NUM:
		return sizeof (udi_x_bt_bind_cb_t) - sizeof (udi_cb_t);
	case UDI_X_BT_CTRL_CB_NUM:
		return sizeof (udi_x_bt_ctrl_cb_t) - sizeof (udi_cb_t);
	case UDI_X_BT_TX_CB_NUM:
		return sizeof (udi_x_bt_tx_cb_t) - sizeof (udi_cb_t);
	case UDI_X_BT_RX_CB_NUM:
		return sizeof (udi_x_bt_rx_cb_t) - sizeof (udi_cb_t);
	case UDI_X_BT_EVENT_CB_NUM:
		return sizeof (udi_x_bt_event_cb_t) - sizeof (udi_cb_t);
	}
	return 0;
}

/* ---- return and replay table (META_CATALOGUE.md 1.9) -------------------
 * One row per op that hands a cb over (req, ind).  Nothing is replayed
 * into a restarted provider (REVIEW_COMMS 4.5): a controller restart
 * loses every connection, so the env closes the channel and the host
 * stack resets (EV_STATE_LOST).  SCO, the one state-setting op, is
 * re-issued by the host after it re-establishes its SCO links.
 */
#define P	UDI_X_BT_PROVIDER_OPS_NUM
#define C	UDI_X_BT_CLIENT_OPS_NUM

const udi_x_ret_entry_t udi_x_bt_ret_tbl[] = {
	{ P, BT_BIND_REQ, C, BT_BIND_ACK, UDI_X_SYNTH_STATUS,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ P, BT_UNBIND_REQ, C, BT_UNBIND_ACK, UDI_X_SYNTH_NONE,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ P, BT_CTRL_REQ, C, BT_CTRL_ACK, UDI_X_SYNTH_STATUS,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ P, BT_TX_REQ, C, BT_TX_ACK, UDI_X_SYNTH_STATUS,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ C, BT_RX_IND, P, BT_RX_RES, UDI_X_SYNTH_NONE,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ C, BT_EVENT_IND, P, BT_EVENT_RES, UDI_X_SYNTH_NONE,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ 0, 0, 0, 0, 0, 0, 0, 0, NULL, NULL, 0, 0 }
};

#undef P
#undef C

/* ---- stubs ---------------------------------------------------------- */

extern udi_mei_init_t udi_meta_info;

UDI_MEI_STUBS(udi_x_bt_bind_req, udi_x_bt_bind_cb_t, 0, (), (), (),
	      UDI_X_BT_PROVIDER_OPS_NUM, BT_BIND_REQ)
UDI_MEI_STUBS(udi_x_bt_bind_ack, udi_x_bt_bind_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_BT_CLIENT_OPS_NUM, BT_BIND_ACK)
UDI_MEI_STUBS(udi_x_bt_unbind_req, udi_x_bt_bind_cb_t, 0, (), (), (),
	      UDI_X_BT_PROVIDER_OPS_NUM, BT_UNBIND_REQ)
UDI_MEI_STUBS(udi_x_bt_unbind_ack, udi_x_bt_bind_cb_t, 0, (), (), (),
	      UDI_X_BT_CLIENT_OPS_NUM, BT_UNBIND_ACK)
UDI_MEI_STUBS(udi_x_bt_ctrl_req, udi_x_bt_ctrl_cb_t, 0, (), (), (),
	      UDI_X_BT_PROVIDER_OPS_NUM, BT_CTRL_REQ)
UDI_MEI_STUBS(udi_x_bt_ctrl_ack, udi_x_bt_ctrl_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_BT_CLIENT_OPS_NUM, BT_CTRL_ACK)
UDI_MEI_STUBS(udi_x_bt_tx_req, udi_x_bt_tx_cb_t, 0, (), (), (),
	      UDI_X_BT_PROVIDER_OPS_NUM, BT_TX_REQ)
UDI_MEI_STUBS(udi_x_bt_tx_ack, udi_x_bt_tx_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_BT_CLIENT_OPS_NUM, BT_TX_ACK)
UDI_MEI_STUBS(udi_x_bt_rx_ind, udi_x_bt_rx_cb_t, 0, (), (), (),
	      UDI_X_BT_CLIENT_OPS_NUM, BT_RX_IND)
UDI_MEI_STUBS(udi_x_bt_rx_res, udi_x_bt_rx_cb_t, 0, (), (), (),
	      UDI_X_BT_PROVIDER_OPS_NUM, BT_RX_RES)
UDI_MEI_STUBS(udi_x_bt_event_ind, udi_x_bt_event_cb_t, 0, (), (), (),
	      UDI_X_BT_CLIENT_OPS_NUM, BT_EVENT_IND)
UDI_MEI_STUBS(udi_x_bt_event_res, udi_x_bt_event_cb_t, 0, (), (), (),
	      UDI_X_BT_PROVIDER_OPS_NUM, BT_EVENT_RES)

/* ---- op templates --------------------------------------------------- */

#define T(name, cat, flags, cbnum, cops, cidx, eops, eidx, vis, mar) \
	{ #name, cat, flags, cbnum, cops, cidx, eops, eidx, \
	  name##_direct, name##_backend, vis, mar }

static udi_mei_op_template_t provider_templates[] = {
	T(udi_x_bt_bind_req, UDI_MEI_OPCAT_REQ, 0, UDI_X_BT_BIND_CB_NUM,
	  UDI_X_BT_CLIENT_OPS_NUM, BT_BIND_ACK, 0, 0,
	  bind_layout, empty_layout),
	T(udi_x_bt_unbind_req, UDI_MEI_OPCAT_REQ, 0, UDI_X_BT_BIND_CB_NUM,
	  UDI_X_BT_CLIENT_OPS_NUM, BT_UNBIND_ACK, 0, 0,
	  bind_layout, empty_layout),
	T(udi_x_bt_ctrl_req, UDI_MEI_OPCAT_REQ, 0, UDI_X_BT_CTRL_CB_NUM,
	  UDI_X_BT_CLIENT_OPS_NUM, BT_CTRL_ACK, 0, 0,
	  ctrl_layout, empty_layout),
	T(udi_x_bt_tx_req, UDI_MEI_OPCAT_REQ, 0, UDI_X_BT_TX_CB_NUM,
	  UDI_X_BT_CLIENT_OPS_NUM, BT_TX_ACK, 0, 0,
	  tx_req_layout, empty_layout),
	T(udi_x_bt_rx_res, UDI_MEI_OPCAT_RES, 0, UDI_X_BT_RX_CB_NUM,
	  0, 0, 0, 0, rx_res_layout, empty_layout),
	T(udi_x_bt_event_res, UDI_MEI_OPCAT_RES, 0, UDI_X_BT_EVENT_CB_NUM,
	  0, 0, 0, 0, event_layout, empty_layout),
	{ NULL }
};

static udi_mei_op_template_t client_templates[] = {
	T(udi_x_bt_bind_ack, UDI_MEI_OPCAT_ACK, 0, UDI_X_BT_BIND_CB_NUM,
	  0, 0, 0, 0, bind_layout, status_layout),
	T(udi_x_bt_unbind_ack, UDI_MEI_OPCAT_ACK, 0, UDI_X_BT_BIND_CB_NUM,
	  0, 0, 0, 0, bind_layout, empty_layout),
	T(udi_x_bt_ctrl_ack, UDI_MEI_OPCAT_ACK, 0, UDI_X_BT_CTRL_CB_NUM,
	  0, 0, 0, 0, ctrl_layout, status_layout),
	T(udi_x_bt_tx_ack, UDI_MEI_OPCAT_ACK, 0, UDI_X_BT_TX_CB_NUM,
	  0, 0, 0, 0, tx_ack_layout, status_layout),
	T(udi_x_bt_rx_ind, UDI_MEI_OPCAT_IND, 0, UDI_X_BT_RX_CB_NUM,
	  UDI_X_BT_PROVIDER_OPS_NUM, BT_RX_RES, 0, 0,
	  rx_ind_layout, empty_layout),
	T(udi_x_bt_event_ind, UDI_MEI_OPCAT_IND, 0, UDI_X_BT_EVENT_CB_NUM,
	  UDI_X_BT_PROVIDER_OPS_NUM, BT_EVENT_RES, 0, 0,
	  event_layout, empty_layout),
	{ NULL }
};

#undef T

static udi_mei_ops_vec_template_t bt_ops_vec_templates[] = {
	{ UDI_X_BT_PROVIDER_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  provider_templates },
	{ UDI_X_BT_CLIENT_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_INITIATOR |
	  UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  client_templates },
	{ 0, 0, NULL }
};

static udi_ubit8_t
bt_rank(udi_ubit32_t attr_device_match, void **attr_value_list)
{
	(void)attr_device_match;
	(void)attr_value_list;
	return 0;	/* the env ranks by attribute count */
}

udi_mei_init_t udi_meta_info = {
	bt_ops_vec_templates,
	bt_rank
};
