/*
 * meta/input/udi_x_input.c -- Input Device Metalanguage library
 *
 * Marshalling stubs, op templates and the return/replay table for
 * udi_x_input (udi_x_input.h).
 * Patterned on the USB client metalanguage library (meta/usbdi).
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#define UDI_VERSION 0x101
#ifndef UDI_X_INPUT_VERSION
#define UDI_X_INPUT_VERSION 0x091
#endif
#include <udi.h>
#include <udi_x_input.h>

/* op_idx: provider ops vector order (index 0 is channel_event_ind) */
#define INPUT_BIND_REQ		1
#define INPUT_UNBIND_REQ	2
#define INPUT_CTRL_REQ		3
#define INPUT_EVENT_RES		4
/* op_idx: client ops vector order */
#define INPUT_BIND_ACK		1
#define INPUT_UNBIND_ACK	2
#define INPUT_CTRL_ACK		3
#define INPUT_EVENT_IND		4

/* ---- visible layouts (must follow the cb structs field by field) ----
 *
 * The event cb's ev[] is spelled out element by element instead of as
 * UDI_DL_ARRAY: env/common/udi_layout.c aligns an array to its whole
 * size (12 * 32 = 384, not a power of two), and skips a nested layout
 * only up to its first UDI_DL_END, so neither an ARRAY of a struct nor
 * the struct's reserved[3] as a nested ARRAY sizes correctly there.
 * The flat form gives every field its natural alignment, which is what
 * the C compiler does with udi_x_input_event_t (12 bytes, align 4).
 */

static udi_layout_t bind_layout[] = {
	UDI_X_BIND_HDR_LAYOUT,
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T,
	UDI_DL_UBIT16_T, UDI_DL_UBIT16_T, UDI_DL_UBIT16_T,
	UDI_DL_UBIT16_T, UDI_DL_UBIT16_T, UDI_DL_UBIT16_T,
	UDI_DL_END
};
static udi_layout_t ctrl_layout[] = {
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT16_T,	/* op, arg, res. */
	UDI_DL_UBIT16_T, UDI_DL_UBIT16_T, UDI_DL_SBIT32_T,	/* page .. */
	UDI_DL_END
};

/* one udi_x_input_event_t: page, usage, flags, slot, reserved[2], value */
#define EV	UDI_DL_UBIT16_T, UDI_DL_UBIT16_T, UDI_DL_UBIT8_T, \
		UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, \
		UDI_DL_SBIT32_T
#define EV4	EV, EV, EV, EV
#define EV16	EV4, EV4, EV4, EV4

static udi_layout_t event_layout[] = {
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT16_T,	/* count .. seq */
	UDI_X_MONO_LAYOUT,					/* ev_time */
	EV16, EV16,			/* ev[UDI_X_INPUT_MAX_EVENTS] */
	UDI_DL_END
};

#undef EV16
#undef EV4
#undef EV

static udi_layout_t empty_layout[] = { UDI_DL_END };
static udi_layout_t status_layout[] = { UDI_DL_STATUS_T, UDI_DL_END };

/* ---- return / replay table (META_CATALOGUE.md 1.9) -------------------
 * One row per req/ind op (its completion op as in the templates).
 * ctrl_req is replayed per sub-op code (key = op, the first visible
 * byte): SET_LEDS, SET_WAKE and SET_MODE are device state.  SET_OUTPUT
 * is keyed by page/usage, which a one-byte key cannot express: not
 * replayed (the client re-sends it on STATE_LOST).  GET_STATE is a
 * query.
 */
static const udi_ubit8_t ctrl_keys[] = {
	UDI_X_INPUT_CTRL_SET_LEDS, UDI_X_INPUT_CTRL_SET_WAKE,
	UDI_X_INPUT_CTRL_SET_MODE
};

#define P	UDI_X_INPUT_PROVIDER_OPS_NUM
#define C	UDI_X_INPUT_CLIENT_OPS_NUM
const udi_x_ret_entry_t udi_x_input_ret_tbl[] = {
	{ P, INPUT_BIND_REQ, C, INPUT_BIND_ACK, UDI_X_SYNTH_STATUS,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ P, INPUT_UNBIND_REQ, C, INPUT_UNBIND_ACK, UDI_X_SYNTH_NONE,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ P, INPUT_CTRL_REQ, C, INPUT_CTRL_ACK, UDI_X_SYNTH_STATUS,
	  UDI_X_REPLAY_BY_KEY, 0, sizeof ctrl_keys, ctrl_keys, NULL, 0, 0 },
	{ C, INPUT_EVENT_IND, P, INPUT_EVENT_RES, UDI_X_SYNTH_NONE,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ 0, 0, 0, 0, 0, 0, 0, 0, NULL, NULL, 0, 0 }
};
#undef C
#undef P

/* ---- stubs ---------------------------------------------------------- */

extern udi_mei_init_t udi_meta_info;

UDI_MEI_STUBS(udi_x_input_bind_req, udi_x_input_bind_cb_t, 0, (), (), (),
	      UDI_X_INPUT_PROVIDER_OPS_NUM, INPUT_BIND_REQ)
UDI_MEI_STUBS(udi_x_input_bind_ack, udi_x_input_bind_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_INPUT_CLIENT_OPS_NUM, INPUT_BIND_ACK)
UDI_MEI_STUBS(udi_x_input_unbind_req, udi_x_input_bind_cb_t, 0, (), (), (),
	      UDI_X_INPUT_PROVIDER_OPS_NUM, INPUT_UNBIND_REQ)
UDI_MEI_STUBS(udi_x_input_unbind_ack, udi_x_input_bind_cb_t, 0, (), (), (),
	      UDI_X_INPUT_CLIENT_OPS_NUM, INPUT_UNBIND_ACK)
UDI_MEI_STUBS(udi_x_input_ctrl_req, udi_x_input_ctrl_cb_t, 0, (), (), (),
	      UDI_X_INPUT_PROVIDER_OPS_NUM, INPUT_CTRL_REQ)
UDI_MEI_STUBS(udi_x_input_ctrl_ack, udi_x_input_ctrl_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_INPUT_CLIENT_OPS_NUM, INPUT_CTRL_ACK)
UDI_MEI_STUBS(udi_x_input_event_ind, udi_x_input_event_cb_t, 0, (), (), (),
	      UDI_X_INPUT_CLIENT_OPS_NUM, INPUT_EVENT_IND)
UDI_MEI_STUBS(udi_x_input_event_res, udi_x_input_event_cb_t, 0, (), (), (),
	      UDI_X_INPUT_PROVIDER_OPS_NUM, INPUT_EVENT_RES)

/* ---- op templates --------------------------------------------------- */

#define T(name, cat, flags, cbnum, cops, cidx, eops, eidx, vis, mar) \
	{ #name, cat, flags, cbnum, cops, cidx, eops, eidx, \
	  name##_direct, name##_backend, vis, mar }

static udi_mei_op_template_t provider_templates[] = {
	T(udi_x_input_bind_req, UDI_MEI_OPCAT_REQ, 0,
	  UDI_X_INPUT_BIND_CB_NUM,
	  UDI_X_INPUT_CLIENT_OPS_NUM, INPUT_BIND_ACK, 0, 0,
	  bind_layout, empty_layout),
	T(udi_x_input_unbind_req, UDI_MEI_OPCAT_REQ, 0,
	  UDI_X_INPUT_BIND_CB_NUM,
	  UDI_X_INPUT_CLIENT_OPS_NUM, INPUT_UNBIND_ACK, 0, 0,
	  bind_layout, empty_layout),
	T(udi_x_input_ctrl_req, UDI_MEI_OPCAT_REQ, 0,
	  UDI_X_INPUT_CTRL_CB_NUM,
	  UDI_X_INPUT_CLIENT_OPS_NUM, INPUT_CTRL_ACK, 0, 0,
	  ctrl_layout, empty_layout),
	T(udi_x_input_event_res, UDI_MEI_OPCAT_RES, 0,
	  UDI_X_INPUT_EVENT_CB_NUM,
	  0, 0, 0, 0, event_layout, empty_layout),
	{ NULL }
};

static udi_mei_op_template_t client_templates[] = {
	T(udi_x_input_bind_ack, UDI_MEI_OPCAT_ACK, 0,
	  UDI_X_INPUT_BIND_CB_NUM,
	  0, 0, 0, 0, bind_layout, status_layout),
	T(udi_x_input_unbind_ack, UDI_MEI_OPCAT_ACK, 0,
	  UDI_X_INPUT_BIND_CB_NUM,
	  0, 0, 0, 0, bind_layout, empty_layout),
	T(udi_x_input_ctrl_ack, UDI_MEI_OPCAT_ACK, 0,
	  UDI_X_INPUT_CTRL_CB_NUM,
	  0, 0, 0, 0, ctrl_layout, status_layout),
	T(udi_x_input_event_ind, UDI_MEI_OPCAT_IND, 0,
	  UDI_X_INPUT_EVENT_CB_NUM,
	  UDI_X_INPUT_PROVIDER_OPS_NUM, INPUT_EVENT_RES, 0, 0,
	  event_layout, empty_layout),
	{ NULL }
};

#undef T

static udi_mei_ops_vec_template_t input_ops_vec_templates[] = {
	{ UDI_X_INPUT_PROVIDER_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  provider_templates },
	{ UDI_X_INPUT_CLIENT_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_INITIATOR |
	  UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  client_templates },
	{ 0, 0, NULL }
};

static udi_ubit8_t
input_rank(udi_ubit32_t attr_device_match, void **attr_value_list)
{
	(void)attr_device_match;
	(void)attr_value_list;
	return 0;	/* the env ranks by attribute count */
}

udi_mei_init_t udi_meta_info = {
	input_ops_vec_templates,
	input_rank
};
