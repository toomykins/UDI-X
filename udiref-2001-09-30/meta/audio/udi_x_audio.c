/*
 * meta/audio/udi_x_audio.c -- Audio Metalanguage library
 *
 * Marshalling stubs and op templates for udi_x_audio (udi_x_audio.h).  Patterned on meta/usbdi and meta/input.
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
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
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

#define UDI_VERSION 0x101
#ifndef UDI_X_AUDIO_VERSION
#define UDI_X_AUDIO_VERSION 0x091
#endif
#include <udi.h>
#include <udi_x_audio.h>

/* op_idx: provider ops vector order (index 0 is channel_event_ind) */
#define AUDIO_BIND_REQ		1
#define AUDIO_UNBIND_REQ	2
#define AUDIO_ENDPOINT_REQ	3
#define AUDIO_TERMINAL_REQ	4
#define AUDIO_CONTROL_REQ	5
#define AUDIO_STREAM_REQ	6
#define AUDIO_DATA_REQ		7
#define AUDIO_EVENT_RES		8
/* op_idx: client ops vector order */
#define AUDIO_BIND_ACK		1
#define AUDIO_UNBIND_ACK	2
#define AUDIO_ENDPOINT_ACK	3
#define AUDIO_TERMINAL_ACK	4
#define AUDIO_CONTROL_ACK	5
#define AUDIO_STREAM_ACK	6
#define AUDIO_DATA_ACK		7
#define AUDIO_EVENT_IND		8

/* ---- visible layouts (must follow the cb structs field by field) ----
 *
 * Arrays are spelled out element by element, as in meta/input: the
 * env/common layout code aligns a UDI_DL_ARRAY to its whole size, which
 * is not what the C compiler does with a member array.  A udi_x_mono_t
 * is UDI_X_MONO_LAYOUT (two ubit32), a udi_x_region_t one ubit32.
 */

#define U8	UDI_DL_UBIT8_T
#define U16	UDI_DL_UBIT16_T
#define U32	UDI_DL_UBIT32_T
#define S32	UDI_DL_SBIT32_T
#define MONO	UDI_X_MONO_LAYOUT

static udi_layout_t bind_layout[] = {
	UDI_X_BIND_HDR_LAYOUT,		/* meta_version .. instance_flags */
	U32, U32, U32,			/* function_id, _rev, subsystem_id */
	U16, U16, U16, U16,		/* n_endpoints .. flags */
	U8, U8, U8, U8,			/* bus_type, reserved[3] */
	UDI_DL_END
};
static udi_layout_t endpoint_layout[] = {
	U16, U8, U8,			/* id, direction, excl_group */
	U32,				/* formats */
	U8, U8, U8, U8,			/* valid_bits_max .. n_fmtsets */
	U32, U32, U32,			/* rates, rate_min, rate_max */
	U8, U8, U8, U8, U8, U8, U8, U8,	/* chmap[8] */
	U32,				/* terminals */
	U32, U32, U32,			/* period_min, _max, _align */
	U16, U16,			/* periods_max, ep_flags */
	U32, U32,			/* hw_delay, ext_delay_ns */
	U16, U16,			/* clock_domain, clock_flags */
	UDI_DL_END
};
static udi_layout_t terminal_layout[] = {
	U16, U8, U8,			/* id, direction, location */
	U16, U8, U8,			/* usage, flags, sequence */
	U32,				/* color */
	U16, U16,			/* jack_control, group */
	U32, U32,			/* endpoints, sink_id */
	UDI_DL_END
};
static udi_layout_t control_layout[] = {
	U16, U8, U8,			/* id, op, first_channel */
	U16, U8, U8,			/* usage, target_kind, type */
	U16, U8, U8,			/* target, flags, n_values */
	S32, S32, S32,			/* min, max, step */
	U16, U16,			/* label_msg, reserved */
	S32, S32, S32, S32, S32, S32, S32, S32,	/* value[8] */
	UDI_DL_END
};
static udi_layout_t stream_layout[] = {
	U8, U8, U16,			/* op, format, stream */
	U16, U16,			/* endpoint, flags */
	U8, U8, U16,			/* valid_bits, channels, periods */
	U32, U32,			/* rate, period_frames */
	U32, U32,			/* hw_delay, transfer_frames */
	U32, U32, MONO,			/* pos_hi, pos_lo, pos_time */
	U32,				/* xruns */
	MONO,				/* start_time */
	U32,				/* link_mask */
	U32, U32, U32,			/* ring_region, ring_bytes,
					   pos_region_off */
	UDI_DL_END
};
/*
 * data: the buffer's contents travel one way only (META_CATALOGUE.md
 * 1.7): a data_req preserves them when dir (offset 3) is PLAYBACK, a
 * data_ack when it is CAPTURE.
 */
static udi_layout_t data_req_layout[] = {
	U16, U8, U8,			/* stream, flags, dir */
	UDI_DL_BUF, 3, 0xFF, UDI_X_AUDIO_DIR_PLAYBACK,
	U32, U32, U32, MONO,		/* frames, pos_hi, pos_lo, pos_time */
	UDI_DL_END
};
static udi_layout_t data_ack_layout[] = {
	U16, U8, U8,			/* stream, flags, dir */
	UDI_DL_BUF, 3, 0xFF, UDI_X_AUDIO_DIR_CAPTURE,
	U32, U32, U32, MONO,		/* frames, pos_hi, pos_lo, pos_time */
	UDI_DL_END
};
static udi_layout_t event_layout[] = {
	U8, U8, U16,			/* event, flags, id */
	S32, S32,			/* value[2] */
	MONO,				/* time */
	UDI_DL_END
};

#undef MONO
#undef U8
#undef U16
#undef U32
#undef S32

static udi_layout_t empty_layout[] = { UDI_DL_END };
static udi_layout_t status_layout[] = { UDI_DL_STATUS_T, UDI_DL_END };

/* ---- stubs ---------------------------------------------------------- */

extern udi_mei_init_t udi_meta_info;

#define PROV	UDI_X_AUDIO_PROVIDER_OPS_NUM
#define CLNT	UDI_X_AUDIO_CLIENT_OPS_NUM

#define STUB_REQ(name, cbt, idx) \
	UDI_MEI_STUBS(name, cbt, 0, (), (), (), PROV, idx)
#define STUB_ACK(name, cbt, idx) \
	UDI_MEI_STUBS(name, cbt, 1, (status), (udi_status_t), \
		      (UDI_VA_STATUS_T), CLNT, idx)

STUB_REQ(udi_x_audio_bind_req, udi_x_audio_bind_cb_t, AUDIO_BIND_REQ)
STUB_ACK(udi_x_audio_bind_ack, udi_x_audio_bind_cb_t, AUDIO_BIND_ACK)
STUB_REQ(udi_x_audio_unbind_req, udi_x_audio_bind_cb_t, AUDIO_UNBIND_REQ)
UDI_MEI_STUBS(udi_x_audio_unbind_ack, udi_x_audio_bind_cb_t, 0, (), (), (),
	      CLNT, AUDIO_UNBIND_ACK)
STUB_REQ(udi_x_audio_endpoint_req, udi_x_audio_endpoint_cb_t,
	 AUDIO_ENDPOINT_REQ)
STUB_ACK(udi_x_audio_endpoint_ack, udi_x_audio_endpoint_cb_t,
	 AUDIO_ENDPOINT_ACK)
STUB_REQ(udi_x_audio_terminal_req, udi_x_audio_terminal_cb_t,
	 AUDIO_TERMINAL_REQ)
STUB_ACK(udi_x_audio_terminal_ack, udi_x_audio_terminal_cb_t,
	 AUDIO_TERMINAL_ACK)
STUB_REQ(udi_x_audio_control_req, udi_x_audio_control_cb_t,
	 AUDIO_CONTROL_REQ)
STUB_ACK(udi_x_audio_control_ack, udi_x_audio_control_cb_t,
	 AUDIO_CONTROL_ACK)
STUB_REQ(udi_x_audio_stream_req, udi_x_audio_stream_cb_t, AUDIO_STREAM_REQ)
STUB_ACK(udi_x_audio_stream_ack, udi_x_audio_stream_cb_t, AUDIO_STREAM_ACK)
STUB_REQ(udi_x_audio_data_req, udi_x_audio_data_cb_t, AUDIO_DATA_REQ)
STUB_ACK(udi_x_audio_data_ack, udi_x_audio_data_cb_t, AUDIO_DATA_ACK)
UDI_MEI_STUBS(udi_x_audio_event_ind, udi_x_audio_event_cb_t, 0, (), (), (),
	      CLNT, AUDIO_EVENT_IND)
STUB_REQ(udi_x_audio_event_res, udi_x_audio_event_cb_t, AUDIO_EVENT_RES)

#undef STUB_ACK
#undef STUB_REQ

/* ---- op templates --------------------------------------------------- */

#define T(name, cat, flags, cbnum, cops, cidx, eops, eidx, vis, mar) \
	{ #name, cat, flags, cbnum, cops, cidx, eops, eidx, \
	  name##_direct, name##_backend, vis, mar }

#define REQ(name, cbnum, ack, vis) \
	T(name, UDI_MEI_OPCAT_REQ, 0, cbnum, CLNT, ack, 0, 0, vis, \
	  empty_layout)

static udi_mei_op_template_t provider_templates[] = {
	REQ(udi_x_audio_bind_req, UDI_X_AUDIO_BIND_CB_NUM, AUDIO_BIND_ACK,
	    bind_layout),
	REQ(udi_x_audio_unbind_req, UDI_X_AUDIO_BIND_CB_NUM,
	    AUDIO_UNBIND_ACK, bind_layout),
	REQ(udi_x_audio_endpoint_req, UDI_X_AUDIO_ENDPOINT_CB_NUM,
	    AUDIO_ENDPOINT_ACK, endpoint_layout),
	REQ(udi_x_audio_terminal_req, UDI_X_AUDIO_TERMINAL_CB_NUM,
	    AUDIO_TERMINAL_ACK, terminal_layout),
	REQ(udi_x_audio_control_req, UDI_X_AUDIO_CONTROL_CB_NUM,
	    AUDIO_CONTROL_ACK, control_layout),
	REQ(udi_x_audio_stream_req, UDI_X_AUDIO_STREAM_CB_NUM,
	    AUDIO_STREAM_ACK, stream_layout),
	REQ(udi_x_audio_data_req, UDI_X_AUDIO_DATA_CB_NUM, AUDIO_DATA_ACK,
	    data_req_layout),
	T(udi_x_audio_event_res, UDI_MEI_OPCAT_RES, 0,
	  UDI_X_AUDIO_EVENT_CB_NUM, 0, 0, 0, 0, event_layout, empty_layout),
	{ NULL }
};

#define ACK(name, cbnum, vis) \
	T(name, UDI_MEI_OPCAT_ACK, 0, cbnum, 0, 0, 0, 0, vis, status_layout)

static udi_mei_op_template_t client_templates[] = {
	ACK(udi_x_audio_bind_ack, UDI_X_AUDIO_BIND_CB_NUM, bind_layout),
	T(udi_x_audio_unbind_ack, UDI_MEI_OPCAT_ACK, 0,
	  UDI_X_AUDIO_BIND_CB_NUM, 0, 0, 0, 0, bind_layout, empty_layout),
	ACK(udi_x_audio_endpoint_ack, UDI_X_AUDIO_ENDPOINT_CB_NUM,
	    endpoint_layout),
	ACK(udi_x_audio_terminal_ack, UDI_X_AUDIO_TERMINAL_CB_NUM,
	    terminal_layout),
	ACK(udi_x_audio_control_ack, UDI_X_AUDIO_CONTROL_CB_NUM,
	    control_layout),
	ACK(udi_x_audio_stream_ack, UDI_X_AUDIO_STREAM_CB_NUM,
	    stream_layout),
	ACK(udi_x_audio_data_ack, UDI_X_AUDIO_DATA_CB_NUM, data_ack_layout),
	T(udi_x_audio_event_ind, UDI_MEI_OPCAT_IND, 0,
	  UDI_X_AUDIO_EVENT_CB_NUM, PROV, AUDIO_EVENT_RES, 0, 0,
	  event_layout, empty_layout),
	{ NULL }
};

#undef ACK
#undef REQ
#undef T

static udi_mei_ops_vec_template_t audio_ops_vec_templates[] = {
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
audio_rank(udi_ubit32_t attr_device_match, void **attr_value_list)
{
	(void)attr_device_match;
	(void)attr_value_list;
	return 0;	/* the env ranks by attribute count */
}

udi_mei_init_t udi_meta_info = {
	audio_ops_vec_templates,
	audio_rank
};

/* ---- return and replay table (META_CATALOGUE.md 1.9) -----------------
 *
 * Replayed into a restarted provider: the last CTL_SET per control (the
 * control cb's sub-op byte is `op', offset 2; values are absolute, so a
 * replay is idempotent).  Streams are not replayed: the client sees
 * TERMINATED on its data cbs and reopens (a stream's position cannot be
 * restored).  Enumeration is read-only.
 */
static const udi_ubit8_t ctl_keys[] = { UDI_X_AUDIO_CTL_SET };

const udi_x_ret_entry_t udi_x_audio_ret_tbl[] = {
	{ PROV, AUDIO_BIND_REQ, CLNT, AUDIO_BIND_ACK,
	  UDI_X_SYNTH_STATUS, UDI_X_REPLAY_LAST, 0, 0, NULL, NULL, 0, 0 },
	{ PROV, AUDIO_UNBIND_REQ, CLNT, AUDIO_UNBIND_ACK,
	  UDI_X_SYNTH_NONE, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ PROV, AUDIO_ENDPOINT_REQ, CLNT, AUDIO_ENDPOINT_ACK,
	  UDI_X_SYNTH_STATUS, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ PROV, AUDIO_TERMINAL_REQ, CLNT, AUDIO_TERMINAL_ACK,
	  UDI_X_SYNTH_STATUS, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ PROV, AUDIO_CONTROL_REQ, CLNT, AUDIO_CONTROL_ACK,
	  UDI_X_SYNTH_STATUS, UDI_X_REPLAY_BY_KEY, 2,
	  sizeof ctl_keys, ctl_keys, NULL, 0, 0 },
	{ PROV, AUDIO_STREAM_REQ, CLNT, AUDIO_STREAM_ACK,
	  UDI_X_SYNTH_STATUS, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ PROV, AUDIO_DATA_REQ, CLNT, AUDIO_DATA_ACK,
	  UDI_X_SYNTH_STATUS, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ CLNT, AUDIO_EVENT_IND, PROV, AUDIO_EVENT_RES,
	  UDI_X_SYNTH_NONE, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ CLNT, AUDIO_BIND_ACK, 0, 0,
	  UDI_X_SYNTH_NONE, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ CLNT, AUDIO_UNBIND_ACK, 0, 0,
	  UDI_X_SYNTH_NONE, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ CLNT, AUDIO_ENDPOINT_ACK, 0, 0,
	  UDI_X_SYNTH_NONE, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ CLNT, AUDIO_TERMINAL_ACK, 0, 0,
	  UDI_X_SYNTH_NONE, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ CLNT, AUDIO_CONTROL_ACK, 0, 0,
	  UDI_X_SYNTH_NONE, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ CLNT, AUDIO_STREAM_ACK, 0, 0,
	  UDI_X_SYNTH_NONE, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ CLNT, AUDIO_DATA_ACK, 0, 0,
	  UDI_X_SYNTH_NONE, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ PROV, AUDIO_EVENT_RES, 0, 0,
	  UDI_X_SYNTH_NONE, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ 0, 0, 0, 0, 0, 0, 0, 0, NULL, NULL, 0, 0 }
};
