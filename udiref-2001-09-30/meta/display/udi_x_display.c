/*
 * meta/display/udi_x_display.c -- Display Metalanguage library
 *
 * Marshalling stubs, op templates and the return/replay table for
 * udi_x_display (udi_x_display.h).
 * Patterned on meta/input/udi_x_input.c.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#define UDI_VERSION 0x101
#ifndef UDI_X_DISPLAY_VERSION
#define UDI_X_DISPLAY_VERSION 0x091
#endif
#include <udi.h>
#include <udi_x_display.h>

/* op_idx: provider ops vector order (index 0 is channel_event_ind) */
#define DISP_BIND_REQ		1
#define DISP_UNBIND_REQ		2
#define DISP_CONNECTOR_REQ	3
#define DISP_MODES_REQ		4
#define DISP_MODESET_REQ	5
#define DISP_FLIP_REQ		6
#define DISP_FLUSH_REQ		7
#define DISP_CTRL_REQ		8
#define DISP_EVENT_RES		9
/* op_idx: client ops vector order */
#define DISP_BIND_ACK		1
#define DISP_UNBIND_ACK		2
#define DISP_CONNECTOR_ACK	3
#define DISP_MODES_ACK		4
#define DISP_MODESET_ACK	5
#define DISP_FLIP_ACK		6
#define DISP_FLUSH_ACK		7
#define DISP_CTRL_ACK		8
#define DISP_EVENT_IND		9

/* ---- visible layouts (must follow the cb structs field by field) ----
 *
 * Arrays of structs are spelled out element by element, as in
 * udi_x_input.c: env/common/udi_layout.c aligns a UDI_DL_ARRAY to its
 * whole size, which is wrong for a struct element.  Every field here has
 * its natural alignment, which is what the C compiler does with the
 * structs.
 */

#define U8	UDI_DL_UBIT8_T
#define U16	UDI_DL_UBIT16_T
#define U32	UDI_DL_UBIT32_T
#define MONO	UDI_X_MONO_LAYOUT
/* buffers travel one way (META_CATALOGUE.md 1.7) */
#define BUF_YES	UDI_X_DL_BUF_ALWAYS
#define BUF_NO	UDI_X_DL_BUF_NEVER	/* never preserve (mask 0 would mean always) */

/* bind: fw_buf goes to the provider, which frees it */
#define BIND_FIELDS(buf) \
	UDI_X_BIND_HDR_LAYOUT, \
	buf, \
	U32, U32, U32, U32, U32,	/* caps .. fb_region */ \
	U16, U16, U16, U16, U16,	/* max_width .. device_id */ \
	U8, U8, U8, U8, U8, U8, U8, U8	/* fw_kind .. reserved */
static udi_layout_t bind_req_layout[] = { BIND_FIELDS(BUF_YES), UDI_DL_END };
static udi_layout_t bind_ack_layout[] = { BIND_FIELDS(BUF_NO), UDI_DL_END };
#undef BIND_FIELDS

/* connector: the EDID comes back with the ack only */
#define CONN_FIELDS(buf) \
	buf, \
	U32, U32,			/* epoch, sink_id */ \
	U16, U16, U16, U16, U16,	/* width_mm .. backlight */ \
	U8, U8, U8, U8, U8, U8, U8, U8	/* connector .. orientation */
static udi_layout_t conn_req_layout[] = { CONN_FIELDS(BUF_NO), UDI_DL_END };
static udi_layout_t conn_ack_layout[] = { CONN_FIELDS(BUF_YES), UDI_DL_END };
#undef CONN_FIELDS

/* one udi_x_display_mode_t (32 bytes) */
#define MODE	U32, U16, U16, U16, U16, U16, U16, U16, U16, \
		U16, U16, U32, U8, U8, U16
#define MODE4	MODE, MODE, MODE, MODE

static udi_layout_t modes_layout[] = {
	U16, U16, U8, U8, U8, U8,
	MODE4, MODE4,			/* mode[UDI_X_DISPLAY_MODES_PER_CB] */
	UDI_DL_END
};
static udi_layout_t modeset_layout[] = {
	MODE,
	U32, U32, U16, U16, U8, U8, U8, U8,
	UDI_DL_END
};
static udi_layout_t flip_layout[] = {
	U32, U32, U32, MONO, U32,	/* fb_offset, frame, time, stamp */
	U8, U8, U8, U8,
	UDI_DL_END
};

#define RECT	U16, U16, U16, U16

/* flush: the pixels go to the provider, which frees them */
#define FLUSH_FIELDS(buf) \
	buf, \
	RECT, RECT, RECT, RECT,		/* rect[UDI_X_DISPLAY_MAX_RECTS] */ \
	U8, U8, U8, U8
static udi_layout_t flush_req_layout[] = { FLUSH_FIELDS(BUF_YES), UDI_DL_END };
static udi_layout_t flush_ack_layout[] = { FLUSH_FIELDS(BUF_NO), UDI_DL_END };
#undef FLUSH_FIELDS
static udi_layout_t ctrl_layout[] = {
	U32, U8, U8, U8, U8,
	UDI_DL_END
};
static udi_layout_t event_layout[] = {
	U32, U32, MONO, U32,		/* frame, time, stamp */
	U8, U8, U8, U8, U8, U8, U8, U8,	/* kind .. reserved[3] */
	UDI_DL_END
};

#undef RECT
#undef MODE4
#undef MODE
#undef BUF_NO
#undef BUF_YES
#undef MONO
#undef U32
#undef U16
#undef U8

static udi_layout_t empty_layout[] = { UDI_DL_END };
static udi_layout_t status_layout[] = { UDI_DL_STATUS_T, UDI_DL_END };

/* ---- stubs ---------------------------------------------------------- */

extern udi_mei_init_t udi_meta_info;

#define REQ(name, cbt, idx) \
	UDI_MEI_STUBS(name, cbt, 0, (), (), (), \
		      UDI_X_DISPLAY_PROVIDER_OPS_NUM, idx)
#define ACK(name, cbt, idx) \
	UDI_MEI_STUBS(name, cbt, 1, (status), (udi_status_t), \
		      (UDI_VA_STATUS_T), UDI_X_DISPLAY_CLIENT_OPS_NUM, idx)

REQ(udi_x_display_bind_req, udi_x_display_bind_cb_t, DISP_BIND_REQ)
ACK(udi_x_display_bind_ack, udi_x_display_bind_cb_t, DISP_BIND_ACK)
REQ(udi_x_display_unbind_req, udi_x_display_bind_cb_t, DISP_UNBIND_REQ)
UDI_MEI_STUBS(udi_x_display_unbind_ack, udi_x_display_bind_cb_t, 0, (), (),
	      (), UDI_X_DISPLAY_CLIENT_OPS_NUM, DISP_UNBIND_ACK)
REQ(udi_x_display_connector_req, udi_x_display_conn_cb_t, DISP_CONNECTOR_REQ)
ACK(udi_x_display_connector_ack, udi_x_display_conn_cb_t, DISP_CONNECTOR_ACK)
REQ(udi_x_display_modes_req, udi_x_display_modes_cb_t, DISP_MODES_REQ)
ACK(udi_x_display_modes_ack, udi_x_display_modes_cb_t, DISP_MODES_ACK)
REQ(udi_x_display_modeset_req, udi_x_display_modeset_cb_t, DISP_MODESET_REQ)
ACK(udi_x_display_modeset_ack, udi_x_display_modeset_cb_t, DISP_MODESET_ACK)
REQ(udi_x_display_flip_req, udi_x_display_flip_cb_t, DISP_FLIP_REQ)
ACK(udi_x_display_flip_ack, udi_x_display_flip_cb_t, DISP_FLIP_ACK)
REQ(udi_x_display_flush_req, udi_x_display_flush_cb_t, DISP_FLUSH_REQ)
ACK(udi_x_display_flush_ack, udi_x_display_flush_cb_t, DISP_FLUSH_ACK)
REQ(udi_x_display_ctrl_req, udi_x_display_ctrl_cb_t, DISP_CTRL_REQ)
ACK(udi_x_display_ctrl_ack, udi_x_display_ctrl_cb_t, DISP_CTRL_ACK)
UDI_MEI_STUBS(udi_x_display_event_ind, udi_x_display_event_cb_t, 0, (), (),
	      (), UDI_X_DISPLAY_CLIENT_OPS_NUM, DISP_EVENT_IND)
REQ(udi_x_display_event_res, udi_x_display_event_cb_t, DISP_EVENT_RES)

#undef ACK
#undef REQ

/* ---- op templates --------------------------------------------------- */

#define T(name, cat, flags, cbnum, cops, cidx, eops, eidx, vis, mar) \
	{ #name, cat, flags, cbnum, cops, cidx, eops, eidx, \
	  name##_direct, name##_backend, vis, mar }
#define TREQ(name, cbnum, ackidx, vis) \
	T(name, UDI_MEI_OPCAT_REQ, 0, cbnum, \
	  UDI_X_DISPLAY_CLIENT_OPS_NUM, ackidx, 0, 0, vis, empty_layout)
#define TACK(name, cbnum, vis, mar) \
	T(name, UDI_MEI_OPCAT_ACK, 0, cbnum, 0, 0, 0, 0, vis, mar)

static udi_mei_op_template_t provider_templates[] = {
	TREQ(udi_x_display_bind_req, UDI_X_DISPLAY_BIND_CB_NUM,
	     DISP_BIND_ACK, bind_req_layout),
	TREQ(udi_x_display_unbind_req, UDI_X_DISPLAY_BIND_CB_NUM,
	     DISP_UNBIND_ACK, bind_ack_layout),
	TREQ(udi_x_display_connector_req, UDI_X_DISPLAY_CONN_CB_NUM,
	     DISP_CONNECTOR_ACK, conn_req_layout),
	TREQ(udi_x_display_modes_req, UDI_X_DISPLAY_MODES_CB_NUM,
	     DISP_MODES_ACK, modes_layout),
	TREQ(udi_x_display_modeset_req, UDI_X_DISPLAY_MODESET_CB_NUM,
	     DISP_MODESET_ACK, modeset_layout),
	TREQ(udi_x_display_flip_req, UDI_X_DISPLAY_FLIP_CB_NUM,
	     DISP_FLIP_ACK, flip_layout),
	TREQ(udi_x_display_flush_req, UDI_X_DISPLAY_FLUSH_CB_NUM,
	     DISP_FLUSH_ACK, flush_req_layout),
	TREQ(udi_x_display_ctrl_req, UDI_X_DISPLAY_CTRL_CB_NUM,
	     DISP_CTRL_ACK, ctrl_layout),
	T(udi_x_display_event_res, UDI_MEI_OPCAT_RES, 0,
	  UDI_X_DISPLAY_EVENT_CB_NUM, 0, 0, 0, 0, event_layout, empty_layout),
	{ NULL }
};

static udi_mei_op_template_t client_templates[] = {
	TACK(udi_x_display_bind_ack, UDI_X_DISPLAY_BIND_CB_NUM,
	     bind_ack_layout, status_layout),
	TACK(udi_x_display_unbind_ack, UDI_X_DISPLAY_BIND_CB_NUM,
	     bind_ack_layout, empty_layout),
	TACK(udi_x_display_connector_ack, UDI_X_DISPLAY_CONN_CB_NUM,
	     conn_ack_layout, status_layout),
	TACK(udi_x_display_modes_ack, UDI_X_DISPLAY_MODES_CB_NUM,
	     modes_layout, status_layout),
	TACK(udi_x_display_modeset_ack, UDI_X_DISPLAY_MODESET_CB_NUM,
	     modeset_layout, status_layout),
	TACK(udi_x_display_flip_ack, UDI_X_DISPLAY_FLIP_CB_NUM,
	     flip_layout, status_layout),
	TACK(udi_x_display_flush_ack, UDI_X_DISPLAY_FLUSH_CB_NUM,
	     flush_ack_layout, status_layout),
	TACK(udi_x_display_ctrl_ack, UDI_X_DISPLAY_CTRL_CB_NUM,
	     ctrl_layout, status_layout),
	T(udi_x_display_event_ind, UDI_MEI_OPCAT_IND, 0,
	  UDI_X_DISPLAY_EVENT_CB_NUM,
	  UDI_X_DISPLAY_PROVIDER_OPS_NUM, DISP_EVENT_RES, 0, 0,
	  event_layout, empty_layout),
	{ NULL }
};

#undef TACK
#undef TREQ
#undef T

static udi_mei_ops_vec_template_t display_ops_vec_templates[] = {
	{ UDI_X_DISPLAY_PROVIDER_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  provider_templates },
	{ UDI_X_DISPLAY_CLIENT_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_INITIATOR |
	  UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  client_templates },
	{ 0, 0, NULL }
};

static udi_ubit8_t
display_rank(udi_ubit32_t attr_device_match, void **attr_value_list)
{
	(void)attr_device_match;
	(void)attr_value_list;
	return 0;	/* the env ranks by attribute count */
}

udi_mei_init_t udi_meta_info = {
	display_ops_vec_templates,
	display_rank
};

/* ---- return and replay table (META_CATALOGUE.md 1.9) -----------------
 *
 * Replayed into a restarted provider: the last modeset and the last
 * flip per connector (keyed by the cb's `connector' byte: offset 44 in
 * the modeset cb, 24 in the flip cb; connectors 0..3), and the
 * state-setting controls (keyed by the sub-op `op', offset 4; a client
 * with several connectors also needs the connector in the key, which a
 * one-byte key cannot say: noted in META_CATALOGUE.md).  Flushes
 * are not replayed: the client redraws after a restart.
 */
static const udi_ubit8_t conn_keys[] = { 0, 1, 2, 3 };
static const udi_ubit8_t ctrl_keys[] = {
	UDI_X_DISPLAY_CTRL_SET_BACKLIGHT, UDI_X_DISPLAY_CTRL_VBLANK_ON,
	UDI_X_DISPLAY_CTRL_VBLANK_OFF, UDI_X_DISPLAY_CTRL_DPMS
};
/* VBLANK_ON/OFF set one state: replay only the last of the two; every
   ctrl is kept per connector (common block 0.91 groups and instance) */
static const udi_ubit8_t ctrl_groups[] = { 1, 2, 2, 3 };

#define PROV	UDI_X_DISPLAY_PROVIDER_OPS_NUM
#define CLNT	UDI_X_DISPLAY_CLIENT_OPS_NUM

const udi_x_ret_entry_t udi_x_display_ret_tbl[] = {
	{ PROV, DISP_BIND_REQ, CLNT, DISP_BIND_ACK,
	  UDI_X_SYNTH_STATUS, UDI_X_REPLAY_LAST, 0, 0, NULL, NULL, 0, 0 },
	{ PROV, DISP_UNBIND_REQ, CLNT, DISP_UNBIND_ACK,
	  UDI_X_SYNTH_NONE, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ PROV, DISP_CONNECTOR_REQ, CLNT, DISP_CONNECTOR_ACK,
	  UDI_X_SYNTH_STATUS, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ PROV, DISP_MODES_REQ, CLNT, DISP_MODES_ACK,
	  UDI_X_SYNTH_STATUS, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ PROV, DISP_MODESET_REQ, CLNT, DISP_MODESET_ACK,
	  UDI_X_SYNTH_STATUS, UDI_X_REPLAY_BY_KEY, 44,
	  sizeof conn_keys, conn_keys, NULL, 0, 0 },
	{ PROV, DISP_FLIP_REQ, CLNT, DISP_FLIP_ACK,
	  UDI_X_SYNTH_STATUS, UDI_X_REPLAY_BY_KEY, 24,
	  sizeof conn_keys, conn_keys, NULL, 0, 0 },
	{ PROV, DISP_FLUSH_REQ, CLNT, DISP_FLUSH_ACK,
	  UDI_X_SYNTH_STATUS, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ PROV, DISP_CTRL_REQ, CLNT, DISP_CTRL_ACK,
	  UDI_X_SYNTH_STATUS, UDI_X_REPLAY_BY_KEY, 4,
	  sizeof ctrl_keys, ctrl_keys, ctrl_groups, 5, 1 },
	{ CLNT, DISP_EVENT_IND, PROV, DISP_EVENT_RES,
	  UDI_X_SYNTH_NONE, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ 0, 0, 0, 0, 0, 0, 0, 0, NULL, NULL, 0, 0 }
};

#undef CLNT
#undef PROV
