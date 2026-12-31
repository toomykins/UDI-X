/*
 * meta/ec/udi_x_ec.c -- ACPI Embedded Controller Metalanguage library
 *
 * Marshalling stubs, op templates and the return/replay table for
 * udi_x_ec (udi_x_ec.h).
 * Patterned on the input metalanguage library (meta/input).
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */

#define UDI_VERSION 0x101
#ifndef UDI_X_EC_VERSION
#define UDI_X_EC_VERSION 0x091
#endif
#include <udi.h>
#include <udi_x_ec.h>

/* op_idx: provider ops vector order (index 0 is channel_event_ind) */
#define EC_BIND_REQ		1
#define EC_UNBIND_REQ		2
#define EC_IO_REQ		3
#define EC_POLICY_REQ		4
#define EC_EVENT_RES		5
/* op_idx: client ops vector order */
#define EC_BIND_ACK		1
#define EC_UNBIND_ACK		2
#define EC_IO_ACK		3
#define EC_POLICY_ACK		4
#define EC_EVENT_IND		5

/* ---- visible layouts (must follow the cb structs field by field) ----
 *
 * data[] is spelled out byte by byte instead of as UDI_DL_ARRAY, for the
 * reason given in meta/input/udi_x_input.c (env/common/udi_layout.c
 * aligns an array to its whole size).
 */

#define B	UDI_DL_UBIT8_T
#define B4	B, B, B, B
#define B16	B4, B4, B4, B4

static udi_layout_t bind_layout[] = {
	UDI_X_BIND_HDR_LAYOUT,
	B4,				/* caps, owner, policy, max_io */
	B4,				/* glk, owner_src, burst_min, res. */
	UDI_DL_UBIT32_T,		/* ec_uid */
	UDI_DL_END
};
static udi_layout_t policy_layout[] = { B4, UDI_DL_END };
static udi_layout_t io_layout[] = {
	B4, B4,				/* op .. rcount */
	B16, B16,			/* data[UDI_X_EC_MAX_IO] */
	UDI_DL_END
};
static udi_layout_t event_layout[] = {
	B4,				/* kind, query, owner, flags */
	UDI_X_MONO_LAYOUT,		/* when */
	UDI_DL_END
};

#undef B16
#undef B4
#undef B

static udi_layout_t empty_layout[] = { UDI_DL_END };
static udi_layout_t status_layout[] = { UDI_DL_STATUS_T, UDI_DL_END };

/* ---- return / replay table (META_CATALOGUE.md 1.9) -------------------
 * One row per req/ind op (its completion op as in the templates).
 * policy_req is state-setting (last value).  io_req is NEVER replayed:
 * EC registers are side-effecting (fan duty, the 901's "about to change
 * FSB" vendor command), and a QUERY consumes an event.
 */
#define P	UDI_X_EC_PROVIDER_OPS_NUM
#define C	UDI_X_EC_CLIENT_OPS_NUM
const udi_x_ret_entry_t udi_x_ec_ret_tbl[] = {
	{ P, EC_BIND_REQ, C, EC_BIND_ACK, UDI_X_SYNTH_STATUS,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ P, EC_UNBIND_REQ, C, EC_UNBIND_ACK, UDI_X_SYNTH_NONE,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ P, EC_IO_REQ, C, EC_IO_ACK, UDI_X_SYNTH_STATUS,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ P, EC_POLICY_REQ, C, EC_POLICY_ACK, UDI_X_SYNTH_STATUS,
	  UDI_X_REPLAY_LAST, 0, 0, NULL, NULL, 0, 0 },
	{ C, EC_EVENT_IND, P, EC_EVENT_RES, UDI_X_SYNTH_NONE,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ 0, 0, 0, 0, 0, 0, 0, 0, NULL, NULL, 0, 0 }
};
#undef C
#undef P

/* ---- stubs ---------------------------------------------------------- */

extern udi_mei_init_t udi_meta_info;

UDI_MEI_STUBS(udi_x_ec_bind_req, udi_x_ec_bind_cb_t, 0, (), (), (),
	      UDI_X_EC_PROVIDER_OPS_NUM, EC_BIND_REQ)
UDI_MEI_STUBS(udi_x_ec_bind_ack, udi_x_ec_bind_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_EC_CLIENT_OPS_NUM, EC_BIND_ACK)
UDI_MEI_STUBS(udi_x_ec_unbind_req, udi_x_ec_bind_cb_t, 0, (), (), (),
	      UDI_X_EC_PROVIDER_OPS_NUM, EC_UNBIND_REQ)
UDI_MEI_STUBS(udi_x_ec_unbind_ack, udi_x_ec_bind_cb_t, 0, (), (), (),
	      UDI_X_EC_CLIENT_OPS_NUM, EC_UNBIND_ACK)
UDI_MEI_STUBS(udi_x_ec_io_req, udi_x_ec_io_cb_t, 0, (), (), (),
	      UDI_X_EC_PROVIDER_OPS_NUM, EC_IO_REQ)
UDI_MEI_STUBS(udi_x_ec_io_ack, udi_x_ec_io_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_EC_CLIENT_OPS_NUM, EC_IO_ACK)
UDI_MEI_STUBS(udi_x_ec_policy_req, udi_x_ec_policy_cb_t, 0, (), (), (),
	      UDI_X_EC_PROVIDER_OPS_NUM, EC_POLICY_REQ)
UDI_MEI_STUBS(udi_x_ec_policy_ack, udi_x_ec_policy_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_EC_CLIENT_OPS_NUM, EC_POLICY_ACK)
UDI_MEI_STUBS(udi_x_ec_event_ind, udi_x_ec_event_cb_t, 0, (), (), (),
	      UDI_X_EC_CLIENT_OPS_NUM, EC_EVENT_IND)
UDI_MEI_STUBS(udi_x_ec_event_res, udi_x_ec_event_cb_t, 0, (), (), (),
	      UDI_X_EC_PROVIDER_OPS_NUM, EC_EVENT_RES)

/* ---- op templates --------------------------------------------------- */

#define T(name, cat, flags, cbnum, cops, cidx, eops, eidx, vis, mar) \
	{ #name, cat, flags, cbnum, cops, cidx, eops, eidx, \
	  name##_direct, name##_backend, vis, mar }

static udi_mei_op_template_t provider_templates[] = {
	T(udi_x_ec_bind_req, UDI_MEI_OPCAT_REQ, 0, UDI_X_EC_BIND_CB_NUM,
	  UDI_X_EC_CLIENT_OPS_NUM, EC_BIND_ACK, 0, 0,
	  bind_layout, empty_layout),
	T(udi_x_ec_unbind_req, UDI_MEI_OPCAT_REQ, 0, UDI_X_EC_BIND_CB_NUM,
	  UDI_X_EC_CLIENT_OPS_NUM, EC_UNBIND_ACK, 0, 0,
	  bind_layout, empty_layout),
	T(udi_x_ec_io_req, UDI_MEI_OPCAT_REQ, 0, UDI_X_EC_IO_CB_NUM,
	  UDI_X_EC_CLIENT_OPS_NUM, EC_IO_ACK, 0, 0,
	  io_layout, empty_layout),
	T(udi_x_ec_policy_req, UDI_MEI_OPCAT_REQ, 0, UDI_X_EC_POLICY_CB_NUM,
	  UDI_X_EC_CLIENT_OPS_NUM, EC_POLICY_ACK, 0, 0,
	  policy_layout, empty_layout),
	T(udi_x_ec_event_res, UDI_MEI_OPCAT_RES, 0, UDI_X_EC_EVENT_CB_NUM,
	  0, 0, 0, 0, event_layout, empty_layout),
	{ NULL }
};

static udi_mei_op_template_t client_templates[] = {
	T(udi_x_ec_bind_ack, UDI_MEI_OPCAT_ACK, 0, UDI_X_EC_BIND_CB_NUM,
	  0, 0, 0, 0, bind_layout, status_layout),
	T(udi_x_ec_unbind_ack, UDI_MEI_OPCAT_ACK, 0, UDI_X_EC_BIND_CB_NUM,
	  0, 0, 0, 0, bind_layout, empty_layout),
	T(udi_x_ec_io_ack, UDI_MEI_OPCAT_ACK, 0, UDI_X_EC_IO_CB_NUM,
	  0, 0, 0, 0, io_layout, status_layout),
	T(udi_x_ec_policy_ack, UDI_MEI_OPCAT_ACK, 0, UDI_X_EC_POLICY_CB_NUM,
	  0, 0, 0, 0, policy_layout, status_layout),
	T(udi_x_ec_event_ind, UDI_MEI_OPCAT_IND, 0, UDI_X_EC_EVENT_CB_NUM,
	  UDI_X_EC_PROVIDER_OPS_NUM, EC_EVENT_RES, 0, 0,
	  event_layout, empty_layout),
	{ NULL }
};

#undef T

static udi_mei_ops_vec_template_t ec_ops_vec_templates[] = {
	{ UDI_X_EC_PROVIDER_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  provider_templates },
	{ UDI_X_EC_CLIENT_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_INITIATOR |
	  UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  client_templates },
	{ 0, 0, NULL }
};

static udi_ubit8_t
ec_rank(udi_ubit32_t attr_device_match, void **attr_value_list)
{
	(void)attr_device_match;
	(void)attr_value_list;
	return 0;	/* the env ranks by attribute count */
}

udi_mei_init_t udi_meta_info = {
	ec_ops_vec_templates,
	ec_rank
};
