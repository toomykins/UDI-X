/*
 * meta/wdt/udi_x_wdt.c -- Watchdog Timer Metalanguage library (0.91 draft)
 *
 * Marshalling stubs, layouts and op templates for udi_x_wdt
 * (udi_x_wdt.h).  Patterned on meta/rtc and meta/input.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause (see
 * udi_x_wdt.h for the full text).
 */

#define UDI_VERSION 0x101
#ifndef UDI_X_WDT_VERSION
#define UDI_X_WDT_VERSION 0x091
#endif
#include <udi.h>
#include <udi_x_wdt.h>

/* op_idx: provider ops vector order (index 0 is channel_event_ind) */
#define WDT_BIND_REQ		1
#define WDT_UNBIND_REQ		2
#define WDT_CTRL_REQ		3
/* op_idx: client ops vector order */
#define WDT_BIND_ACK		1
#define WDT_UNBIND_ACK		2
#define WDT_CTRL_ACK		3

/* ---- visible layouts (field by field: the wire format) ---------------- */

#define U8	UDI_DL_UBIT8_T
#define U16	UDI_DL_UBIT16_T
#define U32	UDI_DL_UBIT32_T

/* bind header; caps, flags, boot_status, min, max, step, timeout */
static udi_layout_t bind_layout[] = {
	UDI_X_BIND_HDR_LAYOUT,
	U16, U8, U8, U32, U32, U32, U32,
	UDI_DL_END
};
/* op, flags, boot_status, reserved, timeout_ms, time_left_ms */
static udi_layout_t ctrl_layout[] = {
	U8, U8, U8, U8, U32, U32,
	UDI_DL_END
};

#undef U32
#undef U16
#undef U8

static udi_layout_t empty_layout[] = { UDI_DL_END };
static udi_layout_t status_layout[] = { UDI_DL_STATUS_T, UDI_DL_END };

/* ---- return / replay table (META_CATALOGUE.md 1.9) -------------------
 * ctrl_req: replayed per sub-op code (key = op, the first visible byte)
 * for the state it sets: the timeout (SET_TIMEOUT, group 1) and running
 * or not (START/STOP, group 2; START carries its timeout too).  Never
 * PING, GET_STATUS or RESET_NOW.
 */
static const udi_ubit8_t ctrl_keys[] = {
	UDI_X_WDT_SET_TIMEOUT, UDI_X_WDT_START, UDI_X_WDT_STOP
};
static const udi_ubit8_t ctrl_groups[] = { 1, 2, 2 };

#define P	UDI_X_WDT_PROVIDER_OPS_NUM
#define C	UDI_X_WDT_CLIENT_OPS_NUM
const udi_x_ret_entry_t udi_x_wdt_ret_tbl[] = {
	{ P, WDT_BIND_REQ, C, WDT_BIND_ACK, UDI_X_SYNTH_STATUS,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ P, WDT_UNBIND_REQ, C, WDT_UNBIND_ACK, UDI_X_SYNTH_NONE,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ P, WDT_CTRL_REQ, C, WDT_CTRL_ACK, UDI_X_SYNTH_STATUS,
	  UDI_X_REPLAY_BY_KEY, 0, sizeof ctrl_keys, ctrl_keys, ctrl_groups,
	  0, 0 },
	{ 0, 0, 0, 0, 0, 0, 0, 0, NULL, NULL, 0, 0 }
};
#undef C
#undef P

/* ---- stubs ---------------------------------------------------------- */

extern udi_mei_init_t udi_meta_info;

UDI_MEI_STUBS(udi_x_wdt_bind_req, udi_x_wdt_bind_cb_t, 0, (), (), (),
	      UDI_X_WDT_PROVIDER_OPS_NUM, WDT_BIND_REQ)
UDI_MEI_STUBS(udi_x_wdt_bind_ack, udi_x_wdt_bind_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_WDT_CLIENT_OPS_NUM, WDT_BIND_ACK)
UDI_MEI_STUBS(udi_x_wdt_unbind_req, udi_x_wdt_bind_cb_t, 0, (), (), (),
	      UDI_X_WDT_PROVIDER_OPS_NUM, WDT_UNBIND_REQ)
UDI_MEI_STUBS(udi_x_wdt_unbind_ack, udi_x_wdt_bind_cb_t, 0, (), (), (),
	      UDI_X_WDT_CLIENT_OPS_NUM, WDT_UNBIND_ACK)
UDI_MEI_STUBS(udi_x_wdt_ctrl_req, udi_x_wdt_ctrl_cb_t, 0, (), (), (),
	      UDI_X_WDT_PROVIDER_OPS_NUM, WDT_CTRL_REQ)
UDI_MEI_STUBS(udi_x_wdt_ctrl_ack, udi_x_wdt_ctrl_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_WDT_CLIENT_OPS_NUM, WDT_CTRL_ACK)

/* ---- op templates --------------------------------------------------- */

#define T(name, cat, flags, cbnum, cops, cidx, eops, eidx, vis, mar) \
	{ #name, cat, flags, cbnum, cops, cidx, eops, eidx, \
	  name##_direct, name##_backend, vis, mar }

static udi_mei_op_template_t provider_templates[] = {
	T(udi_x_wdt_bind_req, UDI_MEI_OPCAT_REQ, 0, UDI_X_WDT_BIND_CB_NUM,
	  UDI_X_WDT_CLIENT_OPS_NUM, WDT_BIND_ACK, 0, 0,
	  bind_layout, empty_layout),
	T(udi_x_wdt_unbind_req, UDI_MEI_OPCAT_REQ, 0, UDI_X_WDT_BIND_CB_NUM,
	  UDI_X_WDT_CLIENT_OPS_NUM, WDT_UNBIND_ACK, 0, 0,
	  bind_layout, empty_layout),
	T(udi_x_wdt_ctrl_req, UDI_MEI_OPCAT_REQ, 0, UDI_X_WDT_CTRL_CB_NUM,
	  UDI_X_WDT_CLIENT_OPS_NUM, WDT_CTRL_ACK, 0, 0,
	  ctrl_layout, empty_layout),
	{ NULL }
};

static udi_mei_op_template_t client_templates[] = {
	T(udi_x_wdt_bind_ack, UDI_MEI_OPCAT_ACK, 0, UDI_X_WDT_BIND_CB_NUM,
	  0, 0, 0, 0, bind_layout, status_layout),
	T(udi_x_wdt_unbind_ack, UDI_MEI_OPCAT_ACK, 0, UDI_X_WDT_BIND_CB_NUM,
	  0, 0, 0, 0, bind_layout, empty_layout),
	T(udi_x_wdt_ctrl_ack, UDI_MEI_OPCAT_ACK, 0, UDI_X_WDT_CTRL_CB_NUM,
	  0, 0, 0, 0, ctrl_layout, status_layout),
	{ NULL }
};

#undef T

static udi_mei_ops_vec_template_t wdt_ops_vec_templates[] = {
	{ UDI_X_WDT_PROVIDER_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  provider_templates },
	{ UDI_X_WDT_CLIENT_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_INITIATOR |
	  UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  client_templates },
	{ 0, 0, NULL }
};

static udi_ubit8_t
wdt_rank(udi_ubit32_t attr_device_match, void **attr_value_list)
{
	(void)attr_device_match;
	(void)attr_value_list;
	return 0;	/* the env ranks by attribute count */
}

udi_mei_init_t udi_meta_info = {
	wdt_ops_vec_templates,
	wdt_rank
};
