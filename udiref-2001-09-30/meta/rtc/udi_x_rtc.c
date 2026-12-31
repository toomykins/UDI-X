/*
 * meta/rtc/udi_x_rtc.c -- Real-Time Clock Metalanguage library
 *
 * Marshalling stubs and op templates for udi_x_rtc (udi_x_rtc.h).
 * Patterned on meta/input.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */

#define UDI_VERSION 0x101
#ifndef UDI_X_RTC_VERSION
#define UDI_X_RTC_VERSION 0x091
#endif
#include <udi.h>
#include <udi_x_rtc.h>

/* op_idx: provider ops vector order (index 0 is channel_event_ind) */
#define RTC_BIND_REQ		1
#define RTC_UNBIND_REQ		2
#define RTC_TIME_REQ		3
#define RTC_EVENT_RES		4
/* op_idx: client ops vector order */
#define RTC_BIND_ACK		1
#define RTC_UNBIND_ACK		2
#define RTC_TIME_ACK		3
#define RTC_EVENT_IND		4

/* ---- visible layouts (field by field, as meta/input) ---------------- */

#define U8	UDI_DL_UBIT8_T
#define U16	UDI_DL_UBIT16_T
#define U32	UDI_DL_UBIT32_T

static udi_layout_t bind_layout[] = {
	UDI_X_BIND_HDR_LAYOUT,
	U8, U8, U16, U16, U16,		/* caps, alarm_res, years, res_ms */
	U32, U32,			/* alarm_max_ahead, set_phase_ns */
	UDI_DL_END
};
static udi_layout_t time_layout[] = {
	U8, U8, U16,			/* op, flags, reserved */
	UDI_X_RTC_TIME_LAYOUT,
	UDI_DL_SBIT16_T,		/* tz_min */
	UDI_X_MONO_LAYOUT,		/* sampled */
	UDI_DL_SBIT32_T,		/* offset_ppb */
	UDI_DL_END
};
static udi_layout_t event_layout[] = {
	U8, U8, U16,			/* kind, flags, reserved */
	UDI_X_RTC_TIME_LAYOUT,
	U16,				/* reserved2 */
	UDI_X_MONO_LAYOUT,		/* when */
	UDI_DL_END
};

#undef U32
#undef U16
#undef U8

static udi_layout_t empty_layout[] = { UDI_DL_END };
static udi_layout_t status_layout[] = { UDI_DL_STATUS_T, UDI_DL_END };

/* ---- return / replay table (META_CATALOGUE.md 1.9) -------------------
 * One row per req/ind op (its completion op as in the templates).
 * time_req: replayed per sub-op code (key = op, the first visible byte)
 * for SET_WAKE and SET_OFFSET only.  Never SET_TIME (a stale time would
 * set the clock back by the restart delay).  Never SET_ALARM/ALARM_OFF:
 * the alarm is one-shot, and "last of the two" cannot be keyed per code
 * (a replayed SET_ALARM after a later ALARM_OFF would re-arm it); after a
 * provider restart the client re-arms from its own state.
 */
static const udi_ubit8_t time_keys[] = {
	UDI_X_RTC_SET_WAKE, UDI_X_RTC_SET_OFFSET
};

#define P	UDI_X_RTC_PROVIDER_OPS_NUM
#define C	UDI_X_RTC_CLIENT_OPS_NUM
const udi_x_ret_entry_t udi_x_rtc_ret_tbl[] = {
	{ P, RTC_BIND_REQ, C, RTC_BIND_ACK, UDI_X_SYNTH_STATUS,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ P, RTC_UNBIND_REQ, C, RTC_UNBIND_ACK, UDI_X_SYNTH_NONE,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ P, RTC_TIME_REQ, C, RTC_TIME_ACK, UDI_X_SYNTH_STATUS,
	  UDI_X_REPLAY_BY_KEY, 0, sizeof time_keys, time_keys, NULL, 0, 0 },
	{ C, RTC_EVENT_IND, P, RTC_EVENT_RES, UDI_X_SYNTH_NONE,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ 0, 0, 0, 0, 0, 0, 0, 0, NULL, NULL, 0, 0 }
};
#undef C
#undef P

/* ---- stubs ---------------------------------------------------------- */

extern udi_mei_init_t udi_meta_info;

UDI_MEI_STUBS(udi_x_rtc_bind_req, udi_x_rtc_bind_cb_t, 0, (), (), (),
	      UDI_X_RTC_PROVIDER_OPS_NUM, RTC_BIND_REQ)
UDI_MEI_STUBS(udi_x_rtc_bind_ack, udi_x_rtc_bind_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_RTC_CLIENT_OPS_NUM, RTC_BIND_ACK)
UDI_MEI_STUBS(udi_x_rtc_unbind_req, udi_x_rtc_bind_cb_t, 0, (), (), (),
	      UDI_X_RTC_PROVIDER_OPS_NUM, RTC_UNBIND_REQ)
UDI_MEI_STUBS(udi_x_rtc_unbind_ack, udi_x_rtc_bind_cb_t, 0, (), (), (),
	      UDI_X_RTC_CLIENT_OPS_NUM, RTC_UNBIND_ACK)
UDI_MEI_STUBS(udi_x_rtc_time_req, udi_x_rtc_time_cb_t, 0, (), (), (),
	      UDI_X_RTC_PROVIDER_OPS_NUM, RTC_TIME_REQ)
UDI_MEI_STUBS(udi_x_rtc_time_ack, udi_x_rtc_time_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_RTC_CLIENT_OPS_NUM, RTC_TIME_ACK)
UDI_MEI_STUBS(udi_x_rtc_event_ind, udi_x_rtc_event_cb_t, 0, (), (), (),
	      UDI_X_RTC_CLIENT_OPS_NUM, RTC_EVENT_IND)
UDI_MEI_STUBS(udi_x_rtc_event_res, udi_x_rtc_event_cb_t, 0, (), (), (),
	      UDI_X_RTC_PROVIDER_OPS_NUM, RTC_EVENT_RES)

/* ---- op templates --------------------------------------------------- */

#define T(name, cat, flags, cbnum, cops, cidx, eops, eidx, vis, mar) \
	{ #name, cat, flags, cbnum, cops, cidx, eops, eidx, \
	  name##_direct, name##_backend, vis, mar }

static udi_mei_op_template_t provider_templates[] = {
	T(udi_x_rtc_bind_req, UDI_MEI_OPCAT_REQ, 0, UDI_X_RTC_BIND_CB_NUM,
	  UDI_X_RTC_CLIENT_OPS_NUM, RTC_BIND_ACK, 0, 0,
	  bind_layout, empty_layout),
	T(udi_x_rtc_unbind_req, UDI_MEI_OPCAT_REQ, 0, UDI_X_RTC_BIND_CB_NUM,
	  UDI_X_RTC_CLIENT_OPS_NUM, RTC_UNBIND_ACK, 0, 0,
	  bind_layout, empty_layout),
	T(udi_x_rtc_time_req, UDI_MEI_OPCAT_REQ, 0, UDI_X_RTC_TIME_CB_NUM,
	  UDI_X_RTC_CLIENT_OPS_NUM, RTC_TIME_ACK, 0, 0,
	  time_layout, empty_layout),
	T(udi_x_rtc_event_res, UDI_MEI_OPCAT_RES, 0, UDI_X_RTC_EVENT_CB_NUM,
	  0, 0, 0, 0, event_layout, empty_layout),
	{ NULL }
};

static udi_mei_op_template_t client_templates[] = {
	T(udi_x_rtc_bind_ack, UDI_MEI_OPCAT_ACK, 0, UDI_X_RTC_BIND_CB_NUM,
	  0, 0, 0, 0, bind_layout, status_layout),
	T(udi_x_rtc_unbind_ack, UDI_MEI_OPCAT_ACK, 0, UDI_X_RTC_BIND_CB_NUM,
	  0, 0, 0, 0, bind_layout, empty_layout),
	T(udi_x_rtc_time_ack, UDI_MEI_OPCAT_ACK, 0, UDI_X_RTC_TIME_CB_NUM,
	  0, 0, 0, 0, time_layout, status_layout),
	T(udi_x_rtc_event_ind, UDI_MEI_OPCAT_IND, 0, UDI_X_RTC_EVENT_CB_NUM,
	  UDI_X_RTC_PROVIDER_OPS_NUM, RTC_EVENT_RES, 0, 0,
	  event_layout, empty_layout),
	{ NULL }
};

#undef T

static udi_mei_ops_vec_template_t rtc_ops_vec_templates[] = {
	{ UDI_X_RTC_PROVIDER_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  provider_templates },
	{ UDI_X_RTC_CLIENT_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_INITIATOR |
	  UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  client_templates },
	{ 0, 0, NULL }
};

static udi_ubit8_t
rtc_rank(udi_ubit32_t attr_device_match, void **attr_value_list)
{
	(void)attr_device_match;
	(void)attr_value_list;
	return 0;	/* the env ranks by attribute count */
}

udi_mei_init_t udi_meta_info = {
	rtc_ops_vec_templates,
	rtc_rank
};
