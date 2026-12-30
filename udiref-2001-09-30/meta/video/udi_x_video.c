/*
 * meta/video/udi_x_video.c -- Video Capture Metalanguage library
 *
 * Marshalling stubs, op templates and the return/replay table for
 * udi_x_video (udi_x_video.h).  Patterned on the input metalanguage
 * library (meta/input).
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#define UDI_VERSION 0x101
#ifndef UDI_X_VIDEO_VERSION
#define UDI_X_VIDEO_VERSION 0x091
#endif
#include <udi.h>
#include <udi_x_video.h>

/* op_idx: provider ops vector order (index 0 is channel_event_ind) */
#define VIDEO_BIND_REQ		1
#define VIDEO_UNBIND_REQ	2
#define VIDEO_MODE_REQ		3
#define VIDEO_STREAM_REQ	4
#define VIDEO_CTRL_REQ		5
#define VIDEO_FRAME_RES		6
#define VIDEO_EVENT_RES		7
/* op_idx: client ops vector order */
#define VIDEO_BIND_ACK		1
#define VIDEO_UNBIND_ACK	2
#define VIDEO_MODE_ACK		3
#define VIDEO_STREAM_ACK	4
#define VIDEO_CTRL_ACK		5
#define VIDEO_FRAME_IND		6
#define VIDEO_EVENT_IND		7

/* ---- visible layouts (must follow the cb structs field by field) ----
 * interval[] is spelled out, not UDI_DL_ARRAY: env/common/udi_layout.c
 * aligns an array to its whole size (see meta/input/udi_x_input.c).
 */

#define U8	UDI_DL_UBIT8_T
#define U16	UDI_DL_UBIT16_T
#define U32	UDI_DL_UBIT32_T
#define S32	UDI_DL_SBIT32_T
#define MONO	UDI_X_MONO_LAYOUT

static udi_layout_t bind_layout[] = {
	UDI_X_BIND_HDR_LAYOUT,		/* meta_version .. instance_flags */
	U16, U8, U8,			/* n_modes, n_frame_cbs, role */
	U8, U8, U16,			/* n_streams, bus_type, vendor_id */
	U16, U16,			/* product_id, reserved */
	U32,				/* ctrls */
	UDI_DL_END
};
static udi_layout_t mode_layout[] = {
	U16, U8, U8,			/* index, n_intervals, flags */
	U32, U16, U16, U32,		/* fourcc, width, height, max_size */
	U32,				/* bytesperline */
	U8, U8, U8, U8,			/* colorimetry */
	U8, U8, U8, U8,			/* stream, reserved[3] */
	U32, U32, U32, U32, U32, U32, U32, U32,	/* interval[8] */
	UDI_DL_END
};
static udi_layout_t stream_layout[] = {
	U8, U8, U16,			/* op, stream, mode */
	U32, U32, U32,			/* interval, max_frame_size, bw */
	UDI_DL_END
};
static udi_layout_t ctrl_layout[] = {
	U8, U8, U16,			/* op, id, reserved */
	S32, S32, S32, S32, S32,	/* value, min, max, step, def */
	UDI_DL_END
};
/* the frame travels with the ind only: the client takes it */
#define FRAME_FIELDS \
	U32, U32, U32,			/* seq, flags, fourcc */ \
	U32, U32, MONO,			/* pts, pts_hz, time */ \
	U32, U16, U8, U8,		/* scr_stc, scr_sof, stream, rsvd */ \
	U32, U32			/* region, region_off */
static udi_layout_t frame_ind_layout[] = {
	UDI_X_DL_BUF_ALWAYS,		/* always preserve */
	FRAME_FIELDS,
	UDI_DL_END
};
static udi_layout_t frame_res_layout[] = {
	UDI_X_DL_BUF_NEVER,		/* never preserve */
	FRAME_FIELDS,
	UDI_DL_END
};
#undef FRAME_FIELDS
static udi_layout_t event_layout[] = {
	U8, U8, U16,			/* kind, flags, id */
	S32,				/* value */
	MONO,				/* time */
	UDI_DL_END
};

#undef MONO
#undef S32
#undef U32
#undef U16
#undef U8

static udi_layout_t empty_layout[] = { UDI_DL_END };
static udi_layout_t status_layout[] = { UDI_DL_STATUS_T, UDI_DL_END };

/* ---- stubs ---------------------------------------------------------- */

extern udi_mei_init_t udi_meta_info;

#define PROV	UDI_X_VIDEO_PROVIDER_OPS_NUM
#define CLNT	UDI_X_VIDEO_CLIENT_OPS_NUM

UDI_MEI_STUBS(udi_x_video_bind_req, udi_x_video_bind_cb_t, 0, (), (), (),
	      PROV, VIDEO_BIND_REQ)
UDI_MEI_STUBS(udi_x_video_bind_ack, udi_x_video_bind_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      CLNT, VIDEO_BIND_ACK)
UDI_MEI_STUBS(udi_x_video_unbind_req, udi_x_video_bind_cb_t, 0, (), (), (),
	      PROV, VIDEO_UNBIND_REQ)
UDI_MEI_STUBS(udi_x_video_unbind_ack, udi_x_video_bind_cb_t, 0, (), (), (),
	      CLNT, VIDEO_UNBIND_ACK)
UDI_MEI_STUBS(udi_x_video_mode_req, udi_x_video_mode_cb_t, 0, (), (), (),
	      PROV, VIDEO_MODE_REQ)
UDI_MEI_STUBS(udi_x_video_mode_ack, udi_x_video_mode_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      CLNT, VIDEO_MODE_ACK)
UDI_MEI_STUBS(udi_x_video_stream_req, udi_x_video_stream_cb_t, 0, (), (), (),
	      PROV, VIDEO_STREAM_REQ)
UDI_MEI_STUBS(udi_x_video_stream_ack, udi_x_video_stream_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      CLNT, VIDEO_STREAM_ACK)
UDI_MEI_STUBS(udi_x_video_ctrl_req, udi_x_video_ctrl_cb_t, 0, (), (), (),
	      PROV, VIDEO_CTRL_REQ)
UDI_MEI_STUBS(udi_x_video_ctrl_ack, udi_x_video_ctrl_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      CLNT, VIDEO_CTRL_ACK)
UDI_MEI_STUBS(udi_x_video_frame_ind, udi_x_video_frame_cb_t, 0, (), (), (),
	      CLNT, VIDEO_FRAME_IND)
UDI_MEI_STUBS(udi_x_video_frame_res, udi_x_video_frame_cb_t, 0, (), (), (),
	      PROV, VIDEO_FRAME_RES)
UDI_MEI_STUBS(udi_x_video_event_ind, udi_x_video_event_cb_t, 0, (), (), (),
	      CLNT, VIDEO_EVENT_IND)
UDI_MEI_STUBS(udi_x_video_event_res, udi_x_video_event_cb_t, 0, (), (), (),
	      PROV, VIDEO_EVENT_RES)

/* ---- op templates --------------------------------------------------- */

#define T(name, cat, flags, cbnum, cops, cidx, eops, eidx, vis, mar) \
	{ #name, cat, flags, cbnum, cops, cidx, eops, eidx, \
	  name##_direct, name##_backend, vis, mar }
#define REQ(name, cbnum, ackidx, vis) \
	T(name, UDI_MEI_OPCAT_REQ, 0, cbnum, CLNT, ackidx, 0, 0, vis, \
	  empty_layout)
#define ACK(name, cbnum, vis) \
	T(name, UDI_MEI_OPCAT_ACK, 0, cbnum, 0, 0, 0, 0, vis, status_layout)

static udi_mei_op_template_t provider_templates[] = {
	REQ(udi_x_video_bind_req, UDI_X_VIDEO_BIND_CB_NUM, VIDEO_BIND_ACK,
	    bind_layout),
	REQ(udi_x_video_unbind_req, UDI_X_VIDEO_BIND_CB_NUM,
	    VIDEO_UNBIND_ACK, bind_layout),
	REQ(udi_x_video_mode_req, UDI_X_VIDEO_MODE_CB_NUM, VIDEO_MODE_ACK,
	    mode_layout),
	REQ(udi_x_video_stream_req, UDI_X_VIDEO_STREAM_CB_NUM,
	    VIDEO_STREAM_ACK, stream_layout),
	REQ(udi_x_video_ctrl_req, UDI_X_VIDEO_CTRL_CB_NUM, VIDEO_CTRL_ACK,
	    ctrl_layout),
	T(udi_x_video_frame_res, UDI_MEI_OPCAT_RES, 0,
	  UDI_X_VIDEO_FRAME_CB_NUM, 0, 0, 0, 0, frame_res_layout,
	  empty_layout),
	T(udi_x_video_event_res, UDI_MEI_OPCAT_RES, 0,
	  UDI_X_VIDEO_EVENT_CB_NUM, 0, 0, 0, 0, event_layout, empty_layout),
	{ NULL }
};

static udi_mei_op_template_t client_templates[] = {
	ACK(udi_x_video_bind_ack, UDI_X_VIDEO_BIND_CB_NUM, bind_layout),
	T(udi_x_video_unbind_ack, UDI_MEI_OPCAT_ACK, 0,
	  UDI_X_VIDEO_BIND_CB_NUM, 0, 0, 0, 0, bind_layout, empty_layout),
	ACK(udi_x_video_mode_ack, UDI_X_VIDEO_MODE_CB_NUM, mode_layout),
	ACK(udi_x_video_stream_ack, UDI_X_VIDEO_STREAM_CB_NUM,
	    stream_layout),
	ACK(udi_x_video_ctrl_ack, UDI_X_VIDEO_CTRL_CB_NUM, ctrl_layout),
	T(udi_x_video_frame_ind, UDI_MEI_OPCAT_IND, 0,
	  UDI_X_VIDEO_FRAME_CB_NUM, PROV, VIDEO_FRAME_RES, 0, 0,
	  frame_ind_layout, empty_layout),
	T(udi_x_video_event_ind, UDI_MEI_OPCAT_IND, 0,
	  UDI_X_VIDEO_EVENT_CB_NUM, PROV, VIDEO_EVENT_RES, 0, 0,
	  event_layout, empty_layout),
	{ NULL }
};

#undef ACK
#undef REQ
#undef T

static udi_mei_ops_vec_template_t video_ops_vec_templates[] = {
	{ PROV,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  provider_templates },
	{ CLNT,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_INITIATOR |
	  UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  client_templates },
	{ 0, 0, NULL }
};

static udi_ubit8_t
video_rank(udi_ubit32_t attr_device_match, void **attr_value_list)
{
	(void)attr_device_match;
	(void)attr_value_list;
	return 0;	/* the env ranks by attribute count */
}

udi_mei_init_t udi_meta_info = {
	video_ops_vec_templates,
	video_rank
};

/* ---- return and replay table (META_CATALOGUE.md 1.9) -----------------
 *
 * Replayed into a restarted provider: the last CTRL_SET per control
 * (ctrl cb sub-op `op' at offset 0; absolute values) and the last
 * stream op (START with its mode and interval, or STOP).
 */
static const udi_ubit8_t ctrl_keys[] = { UDI_X_VIDEO_CTRL_SET };

const udi_x_ret_entry_t udi_x_video_ret_tbl[] = {
	{ PROV, VIDEO_BIND_REQ, CLNT, VIDEO_BIND_ACK,
	  UDI_X_SYNTH_STATUS, UDI_X_REPLAY_LAST, 0, 0, NULL, NULL, 0, 0 },
	{ PROV, VIDEO_UNBIND_REQ, CLNT, VIDEO_UNBIND_ACK,
	  UDI_X_SYNTH_NONE, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ PROV, VIDEO_MODE_REQ, CLNT, VIDEO_MODE_ACK,
	  UDI_X_SYNTH_STATUS, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ PROV, VIDEO_STREAM_REQ, CLNT, VIDEO_STREAM_ACK,
	  UDI_X_SYNTH_STATUS, UDI_X_REPLAY_LAST, 0, 0, NULL, NULL, 0, 0 },
	{ PROV, VIDEO_CTRL_REQ, CLNT, VIDEO_CTRL_ACK,
	  UDI_X_SYNTH_STATUS, UDI_X_REPLAY_BY_KEY, 0,
	  sizeof ctrl_keys, ctrl_keys, NULL, 0, 0 },
	{ CLNT, VIDEO_FRAME_IND, PROV, VIDEO_FRAME_RES,
	  UDI_X_SYNTH_NONE, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ CLNT, VIDEO_EVENT_IND, PROV, VIDEO_EVENT_RES,
	  UDI_X_SYNTH_NONE, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ 0, 0, 0, 0, 0, 0, 0, 0, NULL, NULL, 0, 0 }
};
