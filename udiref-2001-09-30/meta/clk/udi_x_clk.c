/*
 * meta/clk/udi_x_clk.c -- Clock Service Metalanguage library (0.91 draft)
 *
 * Marshalling stubs, layouts and op templates for udi_x_clk
 * (udi_x_clk.h).  Patterned on meta/input/udi_x_input.c.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause (see
 * udi_x_clk.h for the full text).
 */

#define UDI_VERSION 0x101
#ifndef UDI_X_CLK_VERSION
#define UDI_X_CLK_VERSION 0x091
#endif
#include <udi.h>
#include <udi_x_clk.h>

/* op_idx: provider ops vector order (index 0 is channel_event_ind) */
#define CLK_ATTACH_REQ		1
#define CLK_DETACH_REQ		2
#define CLK_REQ			3
/* op_idx: consumer ops vector order */
#define CLK_ATTACH_ACK		1
#define CLK_DETACH_ACK		2
#define CLK_ACK			3

/* ---- visible layouts (field by field; arrays spelled out, as in
 * udi_x_input.c: env/common's UDI_DL_ARRAY aligns to the whole array) */

/* one udi_x_res_spec_t: index, ncells, reserved[2], cell[2] */
#define SPEC	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, \
		UDI_DL_UBIT8_T, UDI_DL_UBIT32_T, UDI_DL_UBIT32_T

static udi_layout_t attach_layout[] = {
	UDI_X_BIND_HDR_LAYOUT,
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T,
	SPEC, SPEC, SPEC, SPEC, SPEC, SPEC, SPEC, SPEC,	/* MAX_SPEC = 8 */
	UDI_DL_END
};

#undef SPEC

static udi_layout_t req_layout[] = {
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T,
	UDI_DL_UBIT32_T,
	UDI_DL_END
};

static udi_layout_t empty_layout[] = { UDI_DL_END };
static udi_layout_t status_layout[] = { UDI_DL_STATUS_T, UDI_DL_END };

/* ---- return / replay table (META_CATALOGUE.md 1.9) -------------------
 * attach_req is the grant: replayed (its last value) into a restarted
 * provider.  req: replayed per consumer index (instance key: `index`,
 * byte 1) and per state: ENABLE/DISABLE set one state (group 1), the
 * last SET_RATE another (group 2), the last SET_PHASE a third (group 3).
 * ROUND_RATE (0.91's SET_RATE + QUERY flag, which shared SET_RATE's key
 * and so could displace the real rate in the log) is not a key.
 * detach_req is not replayed: it ends
 * the channel's state, so an environment drops its shadow log instead.
 */
static const udi_ubit8_t req_keys[] = {
	UDI_X_CLK_OP_ENABLE, UDI_X_CLK_OP_DISABLE, UDI_X_CLK_OP_SET_RATE,
	UDI_X_CLK_OP_SET_PHASE
};
static const udi_ubit8_t req_groups[] = { 1, 1, 2, 3 };

#define P	UDI_X_CLK_PROVIDER_OPS_NUM
#define C	UDI_X_CLK_CONSUMER_OPS_NUM
const udi_x_ret_entry_t udi_x_clk_ret_tbl[] = {
	{ P, CLK_ATTACH_REQ, C, CLK_ATTACH_ACK, UDI_X_SYNTH_STATUS,
	  UDI_X_REPLAY_LAST, 0, 0, NULL, NULL, 0, 0 },
	{ P, CLK_DETACH_REQ, C, CLK_DETACH_ACK, UDI_X_SYNTH_NONE,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ P, CLK_REQ, C, CLK_ACK, UDI_X_SYNTH_STATUS,
	  UDI_X_REPLAY_BY_KEY, 0, sizeof req_keys, req_keys, req_groups,
	  1, 1 },
	{ 0, 0, 0, 0, 0, 0, 0, 0, NULL, NULL, 0, 0 }
};
#undef C
#undef P

/* ---- stubs ---------------------------------------------------------- */

extern udi_mei_init_t udi_meta_info;

UDI_MEI_STUBS(udi_x_clk_attach_req, udi_x_clk_attach_cb_t, 0, (), (), (),
	      UDI_X_CLK_PROVIDER_OPS_NUM, CLK_ATTACH_REQ)
UDI_MEI_STUBS(udi_x_clk_attach_ack, udi_x_clk_attach_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_CLK_CONSUMER_OPS_NUM, CLK_ATTACH_ACK)
UDI_MEI_STUBS(udi_x_clk_detach_req, udi_x_clk_attach_cb_t, 0, (), (), (),
	      UDI_X_CLK_PROVIDER_OPS_NUM, CLK_DETACH_REQ)
UDI_MEI_STUBS(udi_x_clk_detach_ack, udi_x_clk_attach_cb_t, 0, (), (), (),
	      UDI_X_CLK_CONSUMER_OPS_NUM, CLK_DETACH_ACK)
UDI_MEI_STUBS(udi_x_clk_req, udi_x_clk_req_cb_t, 0, (), (), (),
	      UDI_X_CLK_PROVIDER_OPS_NUM, CLK_REQ)
UDI_MEI_STUBS(udi_x_clk_ack, udi_x_clk_req_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_CLK_CONSUMER_OPS_NUM, CLK_ACK)

/* ---- op templates --------------------------------------------------- */

#define T(name, cat, flags, cbnum, cops, cidx, eops, eidx, vis, mar) \
	{ #name, cat, flags, cbnum, cops, cidx, eops, eidx, \
	  name##_direct, name##_backend, vis, mar }

static udi_mei_op_template_t provider_templates[] = {
	T(udi_x_clk_attach_req, UDI_MEI_OPCAT_REQ, 0,
	  UDI_X_CLK_ATTACH_CB_NUM,
	  UDI_X_CLK_CONSUMER_OPS_NUM, CLK_ATTACH_ACK, 0, 0,
	  attach_layout, empty_layout),
	T(udi_x_clk_detach_req, UDI_MEI_OPCAT_REQ, 0,
	  UDI_X_CLK_ATTACH_CB_NUM,
	  UDI_X_CLK_CONSUMER_OPS_NUM, CLK_DETACH_ACK, 0, 0,
	  attach_layout, empty_layout),
	T(udi_x_clk_req, UDI_MEI_OPCAT_REQ, 0,
	  UDI_X_CLK_REQ_CB_NUM,
	  UDI_X_CLK_CONSUMER_OPS_NUM, CLK_ACK, 0, 0,
	  req_layout, empty_layout),
	{ NULL }
};

static udi_mei_op_template_t consumer_templates[] = {
	T(udi_x_clk_attach_ack, UDI_MEI_OPCAT_ACK, 0,
	  UDI_X_CLK_ATTACH_CB_NUM,
	  0, 0, 0, 0, attach_layout, status_layout),
	T(udi_x_clk_detach_ack, UDI_MEI_OPCAT_ACK, 0,
	  UDI_X_CLK_ATTACH_CB_NUM,
	  0, 0, 0, 0, attach_layout, empty_layout),
	T(udi_x_clk_ack, UDI_MEI_OPCAT_ACK, 0,
	  UDI_X_CLK_REQ_CB_NUM,
	  0, 0, 0, 0, req_layout, status_layout),
	{ NULL }
};

#undef T

static udi_mei_ops_vec_template_t clk_ops_vec_templates[] = {
	{ UDI_X_CLK_PROVIDER_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  provider_templates },
	{ UDI_X_CLK_CONSUMER_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_INITIATOR |
	  UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  consumer_templates },
	{ 0, 0, NULL }
};

static udi_ubit8_t
clk_rank(udi_ubit32_t attr_device_match, void **attr_value_list)
{
	(void)attr_device_match;
	(void)attr_value_list;
	return 0;	/* the env ranks by attribute count */
}

udi_mei_init_t udi_meta_info = {
	clk_ops_vec_templates,
	clk_rank
};
