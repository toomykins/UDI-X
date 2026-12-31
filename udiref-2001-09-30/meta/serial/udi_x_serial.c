/*
 * meta/serial/udi_x_serial.c -- Serial Line Metalanguage library
 *
 * Marshalling stubs, op templates and the return/replay table for
 * udi_x_serial (udi_x_serial.h).  Patterned on meta/input.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */

#define UDI_VERSION 0x101
#ifndef UDI_X_SERIAL_VERSION
#define UDI_X_SERIAL_VERSION 0x091
#endif
#include <udi.h>
#include <udi_x_serial.h>

/* op_idx: provider ops vector order (index 0 is channel_event_ind) */
#define SER_BIND_REQ		1
#define SER_UNBIND_REQ		2
#define SER_CTRL_REQ		3
#define SER_TX_REQ		4
#define SER_RX_RES		5
#define SER_INFO_REQ		6
/* op_idx: client ops vector order */
#define SER_BIND_ACK		1
#define SER_UNBIND_ACK		2
#define SER_CTRL_ACK		3
#define SER_TX_ACK		4
#define SER_RX_IND		5
#define SER_INFO_ACK		6

/* ---- visible layouts (must follow the cb structs field by field) ----
 * Byte arrays are spelled out element by element rather than as
 * UDI_DL_ARRAY (see meta/input/udi_x_input.c: env/common's layout code
 * aligns an array to its whole size).
 */

#define U8	UDI_DL_UBIT8_T
#define U8x4	U8, U8, U8, U8
#define U8x16	U8x4, U8x4, U8x4, U8x4
#define U16	UDI_DL_UBIT16_T
#define U32	UDI_DL_UBIT32_T

static udi_layout_t bind_layout[] = {
	UDI_X_BIND_HDR_LAYOUT,
	U8, U8, U16,			/* kind, type, caps */
	U16, U16,			/* fifo_size, max_xfer */
	U32, U32,			/* max_baud, min_baud */
	UDI_DL_END
};
static udi_layout_t ctrl_layout[] = {
	U8x4, U8x4, U8x4,		/* op .. reserved */
	U16, U16,			/* xoff_limit, xon_limit */
	U32, U32,			/* baud, arg */
	U16, U16, U16, U16,		/* rs485_flags, rts delays, res. */
	UDI_DL_END
};
static udi_layout_t info_layout[] = {
	U32, U32, U32, U32, U32, U32, U32,	/* bytes and errors */
	U32, U32, U32, U32,			/* modem edges */
	UDI_DL_END
};
static udi_layout_t data_layout[] = {
	U8, U8, U16,			/* count, modem, flags */
	U8x4,				/* modem_delta, reserved[3] */
	UDI_X_MONO_LAYOUT,		/* time */
	U8x16, U8x16, U8x16, U8x16,	/* data[UDI_X_SERIAL_DATA_MAX] */
	UDI_DL_END
};

#undef U32
#undef U16
#undef U8x16
#undef U8x4
#undef U8

static udi_layout_t empty_layout[] = { UDI_DL_END };
static udi_layout_t status_layout[] = { UDI_DL_STATUS_T, UDI_DL_END };

/* ---- return / replay table (META_CATALOGUE.md 1.9) -------------------
 * One row per req/ind op (its completion op as in the templates).
 * ctrl_req is replayed per sub-op code (key = op, the first visible
 * byte) for SET_LINE, SET_MODEM, SET_RS485 and SET_WAKE: the line
 * state.  Never BREAK, FLUSH, DRAIN, SEND_XCHAR or tx data (they act
 * once on the wire).
 */
static const udi_ubit8_t ctrl_keys[] = {
	UDI_X_SERIAL_CTRL_SET_LINE, UDI_X_SERIAL_CTRL_SET_MODEM,
	UDI_X_SERIAL_CTRL_SET_RS485, UDI_X_SERIAL_CTRL_SET_WAKE
};

#define P	UDI_X_SERIAL_PROVIDER_OPS_NUM
#define C	UDI_X_SERIAL_CLIENT_OPS_NUM
const udi_x_ret_entry_t udi_x_serial_ret_tbl[] = {
	{ P, SER_BIND_REQ, C, SER_BIND_ACK, UDI_X_SYNTH_STATUS,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ P, SER_UNBIND_REQ, C, SER_UNBIND_ACK, UDI_X_SYNTH_NONE,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ P, SER_CTRL_REQ, C, SER_CTRL_ACK, UDI_X_SYNTH_STATUS,
	  UDI_X_REPLAY_BY_KEY, 0, sizeof ctrl_keys, ctrl_keys, NULL, 0, 0 },
	{ P, SER_TX_REQ, C, SER_TX_ACK, UDI_X_SYNTH_STATUS,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ P, SER_INFO_REQ, C, SER_INFO_ACK, UDI_X_SYNTH_STATUS,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ C, SER_RX_IND, P, SER_RX_RES, UDI_X_SYNTH_NONE,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ 0, 0, 0, 0, 0, 0, 0, 0, NULL, NULL, 0, 0 }
};
#undef C
#undef P

/* ---- stubs ---------------------------------------------------------- */

extern udi_mei_init_t udi_meta_info;

UDI_MEI_STUBS(udi_x_serial_bind_req, udi_x_serial_bind_cb_t, 0, (), (), (),
	      UDI_X_SERIAL_PROVIDER_OPS_NUM, SER_BIND_REQ)
UDI_MEI_STUBS(udi_x_serial_bind_ack, udi_x_serial_bind_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_SERIAL_CLIENT_OPS_NUM, SER_BIND_ACK)
UDI_MEI_STUBS(udi_x_serial_unbind_req, udi_x_serial_bind_cb_t, 0, (), (), (),
	      UDI_X_SERIAL_PROVIDER_OPS_NUM, SER_UNBIND_REQ)
UDI_MEI_STUBS(udi_x_serial_unbind_ack, udi_x_serial_bind_cb_t, 0, (), (), (),
	      UDI_X_SERIAL_CLIENT_OPS_NUM, SER_UNBIND_ACK)
UDI_MEI_STUBS(udi_x_serial_ctrl_req, udi_x_serial_ctrl_cb_t, 0, (), (), (),
	      UDI_X_SERIAL_PROVIDER_OPS_NUM, SER_CTRL_REQ)
UDI_MEI_STUBS(udi_x_serial_ctrl_ack, udi_x_serial_ctrl_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_SERIAL_CLIENT_OPS_NUM, SER_CTRL_ACK)
UDI_MEI_STUBS(udi_x_serial_tx_req, udi_x_serial_data_cb_t, 0, (), (), (),
	      UDI_X_SERIAL_PROVIDER_OPS_NUM, SER_TX_REQ)
UDI_MEI_STUBS(udi_x_serial_tx_ack, udi_x_serial_data_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_SERIAL_CLIENT_OPS_NUM, SER_TX_ACK)
UDI_MEI_STUBS(udi_x_serial_rx_ind, udi_x_serial_data_cb_t, 0, (), (), (),
	      UDI_X_SERIAL_CLIENT_OPS_NUM, SER_RX_IND)
UDI_MEI_STUBS(udi_x_serial_rx_res, udi_x_serial_data_cb_t, 0, (), (), (),
	      UDI_X_SERIAL_PROVIDER_OPS_NUM, SER_RX_RES)
UDI_MEI_STUBS(udi_x_serial_info_req, udi_x_serial_info_cb_t, 0, (), (), (),
	      UDI_X_SERIAL_PROVIDER_OPS_NUM, SER_INFO_REQ)
UDI_MEI_STUBS(udi_x_serial_info_ack, udi_x_serial_info_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_SERIAL_CLIENT_OPS_NUM, SER_INFO_ACK)

/* ---- op templates --------------------------------------------------- */

#define T(name, cat, flags, cbnum, cops, cidx, eops, eidx, vis, mar) \
	{ #name, cat, flags, cbnum, cops, cidx, eops, eidx, \
	  name##_direct, name##_backend, vis, mar }

static udi_mei_op_template_t provider_templates[] = {
	T(udi_x_serial_bind_req, UDI_MEI_OPCAT_REQ, 0,
	  UDI_X_SERIAL_BIND_CB_NUM,
	  UDI_X_SERIAL_CLIENT_OPS_NUM, SER_BIND_ACK, 0, 0,
	  bind_layout, empty_layout),
	T(udi_x_serial_unbind_req, UDI_MEI_OPCAT_REQ, 0,
	  UDI_X_SERIAL_BIND_CB_NUM,
	  UDI_X_SERIAL_CLIENT_OPS_NUM, SER_UNBIND_ACK, 0, 0,
	  bind_layout, empty_layout),
	T(udi_x_serial_ctrl_req, UDI_MEI_OPCAT_REQ, UDI_MEI_OP_ABORTABLE,
	  UDI_X_SERIAL_CTRL_CB_NUM,
	  UDI_X_SERIAL_CLIENT_OPS_NUM, SER_CTRL_ACK, 0, 0,
	  ctrl_layout, empty_layout),
	T(udi_x_serial_tx_req, UDI_MEI_OPCAT_REQ, UDI_MEI_OP_ABORTABLE,
	  UDI_X_SERIAL_DATA_CB_NUM,
	  UDI_X_SERIAL_CLIENT_OPS_NUM, SER_TX_ACK, 0, 0,
	  data_layout, empty_layout),
	T(udi_x_serial_rx_res, UDI_MEI_OPCAT_RES, 0,
	  UDI_X_SERIAL_DATA_CB_NUM,
	  0, 0, 0, 0, data_layout, empty_layout),
	T(udi_x_serial_info_req, UDI_MEI_OPCAT_REQ, 0,
	  UDI_X_SERIAL_INFO_CB_NUM,
	  UDI_X_SERIAL_CLIENT_OPS_NUM, SER_INFO_ACK, 0, 0,
	  info_layout, empty_layout),
	{ NULL }
};

static udi_mei_op_template_t client_templates[] = {
	T(udi_x_serial_bind_ack, UDI_MEI_OPCAT_ACK, 0,
	  UDI_X_SERIAL_BIND_CB_NUM,
	  0, 0, 0, 0, bind_layout, status_layout),
	T(udi_x_serial_unbind_ack, UDI_MEI_OPCAT_ACK, 0,
	  UDI_X_SERIAL_BIND_CB_NUM,
	  0, 0, 0, 0, bind_layout, empty_layout),
	T(udi_x_serial_ctrl_ack, UDI_MEI_OPCAT_ACK, 0,
	  UDI_X_SERIAL_CTRL_CB_NUM,
	  0, 0, 0, 0, ctrl_layout, status_layout),
	T(udi_x_serial_tx_ack, UDI_MEI_OPCAT_ACK, 0,
	  UDI_X_SERIAL_DATA_CB_NUM,
	  0, 0, 0, 0, data_layout, status_layout),
	T(udi_x_serial_rx_ind, UDI_MEI_OPCAT_IND, 0,
	  UDI_X_SERIAL_DATA_CB_NUM,
	  UDI_X_SERIAL_PROVIDER_OPS_NUM, SER_RX_RES, 0, 0,
	  data_layout, empty_layout),
	T(udi_x_serial_info_ack, UDI_MEI_OPCAT_ACK, 0,
	  UDI_X_SERIAL_INFO_CB_NUM,
	  0, 0, 0, 0, info_layout, status_layout),
	{ NULL }
};

#undef T

static udi_mei_ops_vec_template_t serial_ops_vec_templates[] = {
	{ UDI_X_SERIAL_PROVIDER_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  provider_templates },
	{ UDI_X_SERIAL_CLIENT_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_INITIATOR |
	  UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  client_templates },
	{ 0, 0, NULL }
};

static udi_ubit8_t
serial_rank(udi_ubit32_t attr_device_match, void **attr_value_list)
{
	(void)attr_device_match;
	(void)attr_value_list;
	return 0;	/* the env ranks by attribute count */
}

udi_mei_init_t udi_meta_info = {
	serial_ops_vec_templates,
	serial_rank
};
