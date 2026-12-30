/*
 * meta/usbhc/udi_usbhc.c -- USB Host Controller Metalanguage library
 *
 * Marshalling stubs and op templates for udi_usbhc (udi_usbhc.h).
 * Patterned on the reference GIO metalanguage library (meta/gio).
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#define UDI_VERSION 0x101
#ifndef UDI_USBHC_VERSION
#define UDI_USBHC_VERSION 0x091
#endif
#include <udi.h>
#include <udi_usbhc.h>

/* op_idx: provider ops vector order (index 0 is channel_event_ind) */
#define USBHC_BIND_REQ		1
#define USBHC_UNBIND_REQ	2
#define USBHC_PORT_REQ		3
#define USBHC_EP_REQ		4
#define USBHC_XFER_REQ		5
#define USBHC_EVENT_RES		6
/* op_idx: client ops vector order */
#define USBHC_BIND_ACK		1
#define USBHC_UNBIND_ACK	2
#define USBHC_PORT_ACK		3
#define USBHC_EP_ACK		4
#define USBHC_XFER_ACK		5
#define USBHC_EVENT_IND		6

/* ---- visible layouts (must follow the cb structs field by field) ---- */

#define OFF	UDI_USBHC_XFER_FLAGS_OFF
#define IN	UDI_USBHC_XFER_IN

static udi_layout_t bind_layout[] = {
	UDI_X_BIND_HDR_LAYOUT,
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T,
	UDI_DL_UBIT32_T,
	UDI_DL_UBIT16_T, UDI_DL_UBIT16_T,
	UDI_DL_UBIT16_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T,
	UDI_DL_END
};
static udi_layout_t port_layout[] = {
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T,
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T,
	UDI_DL_UBIT16_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T,
	UDI_DL_END
};
static udi_layout_t ep_layout[] = {
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T,
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT16_T,
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T,
	UDI_DL_UBIT32_T,
	/* F_SLOTS fields */
	UDI_DL_UBIT32_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T,
	UDI_DL_UBIT8_T, UDI_DL_UBIT16_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T,
	UDI_DL_END
};
/*
 * The xfer cb has two layouts that differ only in data_buf's preserve
 * test (REVIEW_COMMS X2): the request carries the bytes only for OUT
 * ((flags & IN) == 0), the ack only for IN ((flags & IN) == IN).
 * pkt_buf travels both ways.
 */
#define XFER_LAYOUT(match) \
	UDI_DL_UBIT32_T, \
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT16_T, \
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, \
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, \
	UDI_DL_BUF, OFF, IN, (match), \
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T, UDI_DL_UBIT32_T, \
	UDI_DL_BUF, 0, 0, 0, \
	UDI_DL_UBIT32_T, UDI_DL_UBIT16_T, UDI_DL_UBIT16_T, \
	UDI_DL_END
static udi_layout_t xfer_req_layout[] = { XFER_LAYOUT(0) };
static udi_layout_t xfer_ack_layout[] = { XFER_LAYOUT(IN) };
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
 * (UDI_USBHC_*_CB_NUM) and the C size of its visible part, for the host
 * tests and tests/meta-layout.c.
 */
udi_layout_t *udi_usbhc_cb_layout(udi_index_t n);
udi_size_t udi_usbhc_cb_visible(udi_index_t n);

udi_layout_t *
udi_usbhc_cb_layout(udi_index_t n)
{
	switch (n) {
	case UDI_USBHC_BIND_CB_NUM:	return bind_layout;
	case UDI_USBHC_PORT_CB_NUM:	return port_layout;
	case UDI_USBHC_EP_CB_NUM:	return ep_layout;
	case UDI_USBHC_XFER_CB_NUM:	return xfer_req_layout;
	case UDI_USBHC_EVENT_CB_NUM:	return event_layout;
	}
	return NULL;
}

udi_size_t
udi_usbhc_cb_visible(udi_index_t n)
{
	switch (n) {
	case UDI_USBHC_BIND_CB_NUM:
		return sizeof (udi_usbhc_bind_cb_t) - sizeof (udi_cb_t);
	case UDI_USBHC_PORT_CB_NUM:
		return sizeof (udi_usbhc_port_cb_t) - sizeof (udi_cb_t);
	case UDI_USBHC_EP_CB_NUM:
		return sizeof (udi_usbhc_ep_cb_t) - sizeof (udi_cb_t);
	case UDI_USBHC_XFER_CB_NUM:
		return sizeof (udi_usbhc_xfer_cb_t) - sizeof (udi_cb_t);
	case UDI_USBHC_EVENT_CB_NUM:
		return sizeof (udi_usbhc_event_cb_t) - sizeof (udi_cb_t);
	}
	return 0;
}

/*
 * Return and replay table (META_CATALOGUE.md 1.9): one row per req/ind
 * op.  Nothing is replayed: an HC restart loses every device address
 * and slot, so the recovery policy for usbhc is `closed' plus
 * re-enumeration (REVIEW_COMMS §3.4).
 */
const udi_x_ret_entry_t udi_usbhc_ret_tbl[] = {
	{ UDI_USBHC_PROVIDER_OPS_NUM, USBHC_BIND_REQ,
	  UDI_USBHC_CLIENT_OPS_NUM, USBHC_BIND_ACK,
	  UDI_X_SYNTH_STATUS, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ UDI_USBHC_PROVIDER_OPS_NUM, USBHC_UNBIND_REQ,
	  UDI_USBHC_CLIENT_OPS_NUM, USBHC_UNBIND_ACK,
	  UDI_X_SYNTH_NONE, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ UDI_USBHC_PROVIDER_OPS_NUM, USBHC_PORT_REQ,
	  UDI_USBHC_CLIENT_OPS_NUM, USBHC_PORT_ACK,
	  UDI_X_SYNTH_STATUS, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ UDI_USBHC_PROVIDER_OPS_NUM, USBHC_EP_REQ,
	  UDI_USBHC_CLIENT_OPS_NUM, USBHC_EP_ACK,
	  UDI_X_SYNTH_STATUS, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ UDI_USBHC_PROVIDER_OPS_NUM, USBHC_XFER_REQ,
	  UDI_USBHC_CLIENT_OPS_NUM, USBHC_XFER_ACK,
	  UDI_X_SYNTH_STATUS, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ UDI_USBHC_CLIENT_OPS_NUM, USBHC_EVENT_IND,
	  UDI_USBHC_PROVIDER_OPS_NUM, USBHC_EVENT_RES,
	  UDI_X_SYNTH_NONE, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ 0, 0, 0, 0, 0, 0, 0, 0, NULL, NULL, 0, 0 }
};

/* ---- stubs ---------------------------------------------------------- */

extern udi_mei_init_t udi_meta_info;


UDI_MEI_STUBS(udi_usbhc_bind_req, udi_usbhc_bind_cb_t, 0, (), (), (),
	      UDI_USBHC_PROVIDER_OPS_NUM, USBHC_BIND_REQ)
UDI_MEI_STUBS(udi_usbhc_bind_ack, udi_usbhc_bind_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_USBHC_CLIENT_OPS_NUM, USBHC_BIND_ACK)
UDI_MEI_STUBS(udi_usbhc_unbind_req, udi_usbhc_bind_cb_t, 0, (), (), (),
	      UDI_USBHC_PROVIDER_OPS_NUM, USBHC_UNBIND_REQ)
UDI_MEI_STUBS(udi_usbhc_unbind_ack, udi_usbhc_bind_cb_t, 0, (), (), (),
	      UDI_USBHC_CLIENT_OPS_NUM, USBHC_UNBIND_ACK)
UDI_MEI_STUBS(udi_usbhc_port_req, udi_usbhc_port_cb_t, 0, (), (), (),
	      UDI_USBHC_PROVIDER_OPS_NUM, USBHC_PORT_REQ)
UDI_MEI_STUBS(udi_usbhc_port_ack, udi_usbhc_port_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_USBHC_CLIENT_OPS_NUM, USBHC_PORT_ACK)
UDI_MEI_STUBS(udi_usbhc_ep_req, udi_usbhc_ep_cb_t, 0, (), (), (),
	      UDI_USBHC_PROVIDER_OPS_NUM, USBHC_EP_REQ)
UDI_MEI_STUBS(udi_usbhc_ep_ack, udi_usbhc_ep_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_USBHC_CLIENT_OPS_NUM, USBHC_EP_ACK)
UDI_MEI_STUBS(udi_usbhc_xfer_req, udi_usbhc_xfer_cb_t, 0, (), (), (),
	      UDI_USBHC_PROVIDER_OPS_NUM, USBHC_XFER_REQ)
UDI_MEI_STUBS(udi_usbhc_xfer_ack, udi_usbhc_xfer_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_USBHC_CLIENT_OPS_NUM, USBHC_XFER_ACK)
UDI_MEI_STUBS(udi_usbhc_event_ind, udi_usbhc_event_cb_t, 0, (), (), (),
	      UDI_USBHC_CLIENT_OPS_NUM, USBHC_EVENT_IND)
UDI_MEI_STUBS(udi_usbhc_event_res, udi_usbhc_event_cb_t, 0, (), (), (),
	      UDI_USBHC_PROVIDER_OPS_NUM, USBHC_EVENT_RES)

/* ---- op templates --------------------------------------------------- */

#define T(name, cat, flags, cbnum, cops, cidx, eops, eidx, vis, mar) \
	{ #name, cat, flags, cbnum, cops, cidx, eops, eidx, \
	  name##_direct, name##_backend, vis, mar }

static udi_mei_op_template_t provider_templates[] = {
	T(udi_usbhc_bind_req, UDI_MEI_OPCAT_REQ, 0, UDI_USBHC_BIND_CB_NUM,
	  UDI_USBHC_CLIENT_OPS_NUM, USBHC_BIND_ACK, 0, 0,
	  bind_layout, empty_layout),
	T(udi_usbhc_unbind_req, UDI_MEI_OPCAT_REQ, 0, UDI_USBHC_BIND_CB_NUM,
	  UDI_USBHC_CLIENT_OPS_NUM, USBHC_UNBIND_ACK, 0, 0,
	  bind_layout, empty_layout),
	T(udi_usbhc_port_req, UDI_MEI_OPCAT_REQ, 0, UDI_USBHC_PORT_CB_NUM,
	  UDI_USBHC_CLIENT_OPS_NUM, USBHC_PORT_ACK, 0, 0,
	  port_layout, empty_layout),
	T(udi_usbhc_ep_req, UDI_MEI_OPCAT_REQ, 0, UDI_USBHC_EP_CB_NUM,
	  UDI_USBHC_CLIENT_OPS_NUM, USBHC_EP_ACK, 0, 0,
	  ep_layout, empty_layout),
	T(udi_usbhc_xfer_req, UDI_MEI_OPCAT_REQ, UDI_MEI_OP_ABORTABLE,
	  UDI_USBHC_XFER_CB_NUM,
	  UDI_USBHC_CLIENT_OPS_NUM, USBHC_XFER_ACK, 0, 0,
	  xfer_req_layout, empty_layout),
	T(udi_usbhc_event_res, UDI_MEI_OPCAT_RES, 0, UDI_USBHC_EVENT_CB_NUM,
	  0, 0, 0, 0, event_layout, empty_layout),
	{ NULL }
};

static udi_mei_op_template_t client_templates[] = {
	T(udi_usbhc_bind_ack, UDI_MEI_OPCAT_ACK, 0, UDI_USBHC_BIND_CB_NUM,
	  0, 0, 0, 0, bind_layout, status_layout),
	T(udi_usbhc_unbind_ack, UDI_MEI_OPCAT_ACK, 0, UDI_USBHC_BIND_CB_NUM,
	  0, 0, 0, 0, bind_layout, empty_layout),
	T(udi_usbhc_port_ack, UDI_MEI_OPCAT_ACK, 0, UDI_USBHC_PORT_CB_NUM,
	  0, 0, 0, 0, port_layout, status_layout),
	T(udi_usbhc_ep_ack, UDI_MEI_OPCAT_ACK, 0, UDI_USBHC_EP_CB_NUM,
	  0, 0, 0, 0, ep_layout, status_layout),
	T(udi_usbhc_xfer_ack, UDI_MEI_OPCAT_ACK, 0, UDI_USBHC_XFER_CB_NUM,
	  0, 0, 0, 0, xfer_ack_layout, status_layout),
	T(udi_usbhc_event_ind, UDI_MEI_OPCAT_IND, 0, UDI_USBHC_EVENT_CB_NUM,
	  UDI_USBHC_PROVIDER_OPS_NUM, USBHC_EVENT_RES, 0, 0,
	  event_layout, empty_layout),
	{ NULL }
};

#undef T

static udi_mei_ops_vec_template_t usbhc_ops_vec_templates[] = {
	{ UDI_USBHC_PROVIDER_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  provider_templates },
	{ UDI_USBHC_CLIENT_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_INITIATOR |
	  UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  client_templates },
	{ 0, 0, NULL }
};

static udi_ubit8_t
usbhc_rank(udi_ubit32_t attr_device_match, void **attr_value_list)
{
	(void)attr_device_match;
	(void)attr_value_list;
	return 0;	/* the env ranks by attribute count */
}

udi_mei_init_t udi_meta_info = {
	usbhc_ops_vec_templates,
	usbhc_rank
};
