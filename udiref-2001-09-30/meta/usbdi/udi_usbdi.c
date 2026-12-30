/*
 * meta/usbdi/udi_usbdi.c -- USB Client Metalanguage library
 *
 * Marshalling stubs and op templates for udi_usbdi (udi_usbdi.h).
 * Patterned on the reference GIO metalanguage library (meta/gio).
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#define UDI_VERSION 0x101
#ifndef UDI_USBDI_VERSION
#define UDI_USBDI_VERSION 0x091
#endif
#include <udi.h>
#include <udi_usbdi.h>

/* op_idx: provider ops vector order (index 0 is channel_event_ind) */
#define USBDI_BIND_REQ		1
#define USBDI_UNBIND_REQ	2
#define USBDI_INTFC_REQ		3
#define USBDI_XFER_REQ		4
#define USBDI_PIPE_REQ		5
#define USBDI_EVENT_RES		6
/* op_idx: client ops vector order */
#define USBDI_BIND_ACK		1
#define USBDI_UNBIND_ACK	2
#define USBDI_INTFC_ACK		3
#define USBDI_XFER_ACK		4
#define USBDI_PIPE_ACK		5
#define USBDI_EVENT_IND		6

/* ---- visible layouts (must follow the cb structs field by field) ---- */

#define OFF	UDI_USBDI_XFER_FLAGS_OFF
#define IN	UDI_USBDI_XFER_IN

/* desc_buf travels with the ack only (mask 0x01, match 0x02: a test that
   never holds, so never on the request; mask 0 would mean "always") */
#define BIND_LAYOUT(mask, match) \
	UDI_X_BIND_HDR_LAYOUT, \
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, \
	UDI_DL_UBIT32_T, UDI_DL_UBIT16_T, UDI_DL_UBIT16_T, UDI_DL_UBIT32_T, \
	UDI_DL_BUF, 0, (mask), (match), \
	UDI_DL_END
static udi_layout_t bind_req_layout[] = { BIND_LAYOUT(0x01, 0x02) };
static udi_layout_t bind_ack_layout[] = { BIND_LAYOUT(0, 0) };
static udi_layout_t intfc_layout[] = {
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T,
	UDI_DL_UBIT32_T,
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T,		/* intfc_num, reserved2 */
	UDI_DL_END
};
/* data_buf: request for OUT only, ack for IN only (REVIEW_COMMS X2) */
#define XFER_LAYOUT(match) \
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, \
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, \
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, \
	UDI_DL_BUF, OFF, IN, (match), \
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T, UDI_DL_UBIT32_T, \
	UDI_DL_BUF, 0, 0, 0, \
	UDI_DL_UBIT32_T, UDI_DL_UBIT16_T, UDI_DL_UBIT16_T, \
	UDI_DL_END
static udi_layout_t xfer_req_layout[] = { XFER_LAYOUT(0) };
static udi_layout_t xfer_ack_layout[] = { XFER_LAYOUT(IN) };
static udi_layout_t pipe_layout[] = {
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T,
	UDI_DL_END
};
static udi_layout_t event_layout[] = {
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT16_T,
	UDI_DL_END
};
static udi_layout_t empty_layout[] = { UDI_DL_END };
static udi_layout_t status_layout[] = { UDI_DL_STATUS_T, UDI_DL_END };

#undef OFF
#undef IN

/*
 * Layout self-test (REVIEW_COMMS X9): the visible layout of cb number n
 * (UDI_USBDI_*_CB_NUM) and the C size of its visible part.
 */
udi_layout_t *udi_usbdi_cb_layout(udi_index_t n);
udi_size_t udi_usbdi_cb_visible(udi_index_t n);

udi_layout_t *
udi_usbdi_cb_layout(udi_index_t n)
{
	switch (n) {
	case UDI_USBDI_BIND_CB_NUM:	return bind_ack_layout;
	case UDI_USBDI_INTFC_CB_NUM:	return intfc_layout;
	case UDI_USBDI_XFER_CB_NUM:	return xfer_req_layout;
	case UDI_USBDI_PIPE_CB_NUM:	return pipe_layout;
	case UDI_USBDI_EVENT_CB_NUM:	return event_layout;
	}
	return NULL;
}

udi_size_t
udi_usbdi_cb_visible(udi_index_t n)
{
	switch (n) {
	case UDI_USBDI_BIND_CB_NUM:
		return sizeof (udi_usbdi_bind_cb_t) - sizeof (udi_cb_t);
	case UDI_USBDI_INTFC_CB_NUM:
		return sizeof (udi_usbdi_intfc_cb_t) - sizeof (udi_cb_t);
	case UDI_USBDI_XFER_CB_NUM:
		return sizeof (udi_usbdi_xfer_cb_t) - sizeof (udi_cb_t);
	case UDI_USBDI_PIPE_CB_NUM:
		return sizeof (udi_usbdi_pipe_cb_t) - sizeof (udi_cb_t);
	case UDI_USBDI_EVENT_CB_NUM:
		return sizeof (udi_usbdi_event_cb_t) - sizeof (udi_cb_t);
	}
	return 0;
}

/*
 * Return and replay table (META_CATALOGUE.md 1.9): one row per req/ind
 * op.  Recovery for usbdi is `closed' (REVIEW_COMMS §3.4): a restarted
 * usbd re-enumerates and the class driver binds again, so nothing is
 * replayed (INTFC_OPEN / SET_ALT would be the state-setting ops).
 */
const udi_x_ret_entry_t udi_usbdi_ret_tbl[] = {
	{ UDI_USBDI_PROVIDER_OPS_NUM, USBDI_BIND_REQ,
	  UDI_USBDI_CLIENT_OPS_NUM, USBDI_BIND_ACK,
	  UDI_X_SYNTH_STATUS, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ UDI_USBDI_PROVIDER_OPS_NUM, USBDI_UNBIND_REQ,
	  UDI_USBDI_CLIENT_OPS_NUM, USBDI_UNBIND_ACK,
	  UDI_X_SYNTH_NONE, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ UDI_USBDI_PROVIDER_OPS_NUM, USBDI_INTFC_REQ,
	  UDI_USBDI_CLIENT_OPS_NUM, USBDI_INTFC_ACK,
	  UDI_X_SYNTH_STATUS, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ UDI_USBDI_PROVIDER_OPS_NUM, USBDI_XFER_REQ,
	  UDI_USBDI_CLIENT_OPS_NUM, USBDI_XFER_ACK,
	  UDI_X_SYNTH_STATUS, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ UDI_USBDI_PROVIDER_OPS_NUM, USBDI_PIPE_REQ,
	  UDI_USBDI_CLIENT_OPS_NUM, USBDI_PIPE_ACK,
	  UDI_X_SYNTH_STATUS, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ UDI_USBDI_CLIENT_OPS_NUM, USBDI_EVENT_IND,
	  UDI_USBDI_PROVIDER_OPS_NUM, USBDI_EVENT_RES,
	  UDI_X_SYNTH_NONE, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ 0, 0, 0, 0, 0, 0, 0, 0, NULL, NULL, 0, 0 }
};

/* ---- stubs ---------------------------------------------------------- */

extern udi_mei_init_t udi_meta_info;

UDI_MEI_STUBS(udi_usbdi_bind_req, udi_usbdi_bind_cb_t, 0, (), (), (),
	      UDI_USBDI_PROVIDER_OPS_NUM, USBDI_BIND_REQ)
UDI_MEI_STUBS(udi_usbdi_bind_ack, udi_usbdi_bind_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_USBDI_CLIENT_OPS_NUM, USBDI_BIND_ACK)
UDI_MEI_STUBS(udi_usbdi_unbind_req, udi_usbdi_bind_cb_t, 0, (), (), (),
	      UDI_USBDI_PROVIDER_OPS_NUM, USBDI_UNBIND_REQ)
UDI_MEI_STUBS(udi_usbdi_unbind_ack, udi_usbdi_bind_cb_t, 0, (), (), (),
	      UDI_USBDI_CLIENT_OPS_NUM, USBDI_UNBIND_ACK)
UDI_MEI_STUBS(udi_usbdi_intfc_req, udi_usbdi_intfc_cb_t, 0, (), (), (),
	      UDI_USBDI_PROVIDER_OPS_NUM, USBDI_INTFC_REQ)
UDI_MEI_STUBS(udi_usbdi_intfc_ack, udi_usbdi_intfc_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_USBDI_CLIENT_OPS_NUM, USBDI_INTFC_ACK)
UDI_MEI_STUBS(udi_usbdi_xfer_req, udi_usbdi_xfer_cb_t, 0, (), (), (),
	      UDI_USBDI_PROVIDER_OPS_NUM, USBDI_XFER_REQ)
UDI_MEI_STUBS(udi_usbdi_xfer_ack, udi_usbdi_xfer_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_USBDI_CLIENT_OPS_NUM, USBDI_XFER_ACK)
UDI_MEI_STUBS(udi_usbdi_pipe_req, udi_usbdi_pipe_cb_t, 0, (), (), (),
	      UDI_USBDI_PROVIDER_OPS_NUM, USBDI_PIPE_REQ)
UDI_MEI_STUBS(udi_usbdi_pipe_ack, udi_usbdi_pipe_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_USBDI_CLIENT_OPS_NUM, USBDI_PIPE_ACK)
UDI_MEI_STUBS(udi_usbdi_event_ind, udi_usbdi_event_cb_t, 0, (), (), (),
	      UDI_USBDI_CLIENT_OPS_NUM, USBDI_EVENT_IND)
UDI_MEI_STUBS(udi_usbdi_event_res, udi_usbdi_event_cb_t, 0, (), (), (),
	      UDI_USBDI_PROVIDER_OPS_NUM, USBDI_EVENT_RES)

/* ---- op templates --------------------------------------------------- */

#define T(name, cat, flags, cbnum, cops, cidx, eops, eidx, vis, mar) \
	{ #name, cat, flags, cbnum, cops, cidx, eops, eidx, \
	  name##_direct, name##_backend, vis, mar }

static udi_mei_op_template_t provider_templates[] = {
	T(udi_usbdi_bind_req, UDI_MEI_OPCAT_REQ, 0, UDI_USBDI_BIND_CB_NUM,
	  UDI_USBDI_CLIENT_OPS_NUM, USBDI_BIND_ACK, 0, 0,
	  bind_req_layout, empty_layout),
	T(udi_usbdi_unbind_req, UDI_MEI_OPCAT_REQ, 0, UDI_USBDI_BIND_CB_NUM,
	  UDI_USBDI_CLIENT_OPS_NUM, USBDI_UNBIND_ACK, 0, 0,
	  bind_req_layout, empty_layout),
	T(udi_usbdi_intfc_req, UDI_MEI_OPCAT_REQ, 0, UDI_USBDI_INTFC_CB_NUM,
	  UDI_USBDI_CLIENT_OPS_NUM, USBDI_INTFC_ACK, 0, 0,
	  intfc_layout, empty_layout),
	T(udi_usbdi_xfer_req, UDI_MEI_OPCAT_REQ, UDI_MEI_OP_ABORTABLE,
	  UDI_USBDI_XFER_CB_NUM,
	  UDI_USBDI_CLIENT_OPS_NUM, USBDI_XFER_ACK, 0, 0,
	  xfer_req_layout, empty_layout),
	T(udi_usbdi_pipe_req, UDI_MEI_OPCAT_REQ, 0, UDI_USBDI_PIPE_CB_NUM,
	  UDI_USBDI_CLIENT_OPS_NUM, USBDI_PIPE_ACK, 0, 0,
	  pipe_layout, empty_layout),
	T(udi_usbdi_event_res, UDI_MEI_OPCAT_RES, 0, UDI_USBDI_EVENT_CB_NUM,
	  0, 0, 0, 0, event_layout, empty_layout),
	{ NULL }
};

static udi_mei_op_template_t client_templates[] = {
	T(udi_usbdi_bind_ack, UDI_MEI_OPCAT_ACK, 0, UDI_USBDI_BIND_CB_NUM,
	  0, 0, 0, 0, bind_ack_layout, status_layout),
	T(udi_usbdi_unbind_ack, UDI_MEI_OPCAT_ACK, 0, UDI_USBDI_BIND_CB_NUM,
	  0, 0, 0, 0, bind_req_layout, empty_layout),
	T(udi_usbdi_intfc_ack, UDI_MEI_OPCAT_ACK, 0, UDI_USBDI_INTFC_CB_NUM,
	  0, 0, 0, 0, intfc_layout, status_layout),
	T(udi_usbdi_xfer_ack, UDI_MEI_OPCAT_ACK, 0, UDI_USBDI_XFER_CB_NUM,
	  0, 0, 0, 0, xfer_ack_layout, status_layout),
	T(udi_usbdi_pipe_ack, UDI_MEI_OPCAT_ACK, 0, UDI_USBDI_PIPE_CB_NUM,
	  0, 0, 0, 0, pipe_layout, status_layout),
	T(udi_usbdi_event_ind, UDI_MEI_OPCAT_IND, 0, UDI_USBDI_EVENT_CB_NUM,
	  UDI_USBDI_PROVIDER_OPS_NUM, USBDI_EVENT_RES, 0, 0,
	  event_layout, empty_layout),
	{ NULL }
};

#undef T

static udi_mei_ops_vec_template_t usbdi_ops_vec_templates[] = {
	{ UDI_USBDI_PROVIDER_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  provider_templates },
	{ UDI_USBDI_CLIENT_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_INITIATOR |
	  UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  client_templates },
	{ 0, 0, NULL }
};

static udi_ubit8_t
usbdi_rank(udi_ubit32_t attr_device_match, void **attr_value_list)
{
	(void)attr_device_match;
	(void)attr_value_list;
	return 0;	/* the env ranks by attribute count */
}

udi_mei_init_t udi_meta_info = {
	usbdi_ops_vec_templates,
	usbdi_rank
};
