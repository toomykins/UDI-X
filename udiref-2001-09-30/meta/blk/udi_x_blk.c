/*
 * meta/blk/udi_x_blk.c -- Block Device Metalanguage library (draft 0.91)
 *
 * Marshalling stubs, visible layouts and op templates for udi_x_blk
 * (udi_x_blk.h, UDI_X_BLK.md).  Patterned on meta/input.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#define UDI_VERSION 0x101
#ifndef UDI_X_BLK_VERSION
#define UDI_X_BLK_VERSION 0x091
#endif
#include <udi.h>
#include <udi_x_blk.h>

/* op_idx: provider ops vector order (index 0 is channel_event_ind) */
#define BLK_BIND_REQ		1
#define BLK_UNBIND_REQ		2
#define BLK_INFO_REQ		3
#define BLK_IO_REQ		4
#define BLK_EVENT_RES		5
/* op_idx: client ops vector order */
#define BLK_BIND_ACK		1
#define BLK_UNBIND_ACK		2
#define BLK_INFO_ACK		3
#define BLK_IO_ACK		4
#define BLK_EVENT_IND		5

/* ---- visible layouts (field by field, as in the cb structs) ----------
 *
 * Arrays are spelled element by element: env/common/udi_layout.c aligns
 * a UDI_DL_ARRAY to its whole size (see meta/input/udi_x_input.c).
 */
#define B4	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT8_T
#define B16	B4, B4, B4, B4

static udi_layout_t info_layout[] = {
	UDI_X_BIND_HDR_LAYOUT,	/* meta_version, max_req, n_ind,
				   instance_flags */
	UDI_DL_UBIT32_T,			/* flags */
	UDI_DL_UBIT32_T,			/* block_size */
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T,	/* blocks_lo, blocks_hi */
	UDI_DL_UBIT32_T,			/* media_gen */
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T,	/* max_transfer, opt_transfer */
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T,	/* max_discard, discard_gran */
	UDI_DL_UBIT16_T,			/* align_offset */
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T,		/* phys_shift, reserved */
	B16, B16,				/* ident[32] */
	UDI_DL_END
};

/*
 * The io cb: the buffer's preserve test (offset 0 = `op', mask, match)
 * carries the data direction: contents travel with io_req only for a
 * WRITE, with io_ack only for a READ.
 */
#define IO_FIELDS \
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T, UDI_DL_UBIT16_T, /* op, flags, rsv */ \
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T,	/* lba_lo, lba_hi */ \
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T,	/* count, media_gen */ \
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T	/* done, detail */

static udi_layout_t io_req_layout[] = {
	IO_FIELDS,
	UDI_DL_BUF, 0, 0xFF, UDI_X_BLK_OP_WRITE,
	UDI_DL_END
};
static udi_layout_t io_ack_layout[] = {
	IO_FIELDS,
	UDI_DL_BUF, 0, 0xFF, UDI_X_BLK_OP_READ,
	UDI_DL_END
};

static udi_layout_t event_layout[] = {
	B4,					/* event, reserved[3] */
	UDI_DL_UBIT32_T,			/* media_gen */
	UDI_X_MONO_LAYOUT,			/* when */
	UDI_DL_END
};

#undef IO_FIELDS
#undef B16
#undef B4

static udi_layout_t empty_layout[] = { UDI_DL_END };
static udi_layout_t status_layout[] = { UDI_DL_STATUS_T, UDI_DL_END };

/* ---- stubs ---------------------------------------------------------- */

extern udi_mei_init_t udi_meta_info;

UDI_MEI_STUBS(udi_x_blk_bind_req, udi_x_blk_info_cb_t, 0, (), (), (),
	      UDI_X_BLK_PROVIDER_OPS_NUM, BLK_BIND_REQ)
UDI_MEI_STUBS(udi_x_blk_bind_ack, udi_x_blk_info_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_BLK_CLIENT_OPS_NUM, BLK_BIND_ACK)
UDI_MEI_STUBS(udi_x_blk_unbind_req, udi_x_blk_info_cb_t, 0, (), (), (),
	      UDI_X_BLK_PROVIDER_OPS_NUM, BLK_UNBIND_REQ)
UDI_MEI_STUBS(udi_x_blk_unbind_ack, udi_x_blk_info_cb_t, 0, (), (), (),
	      UDI_X_BLK_CLIENT_OPS_NUM, BLK_UNBIND_ACK)
UDI_MEI_STUBS(udi_x_blk_info_req, udi_x_blk_info_cb_t, 0, (), (), (),
	      UDI_X_BLK_PROVIDER_OPS_NUM, BLK_INFO_REQ)
UDI_MEI_STUBS(udi_x_blk_info_ack, udi_x_blk_info_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_BLK_CLIENT_OPS_NUM, BLK_INFO_ACK)
UDI_MEI_STUBS(udi_x_blk_io_req, udi_x_blk_io_cb_t, 0, (), (), (),
	      UDI_X_BLK_PROVIDER_OPS_NUM, BLK_IO_REQ)
UDI_MEI_STUBS(udi_x_blk_io_ack, udi_x_blk_io_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_BLK_CLIENT_OPS_NUM, BLK_IO_ACK)
UDI_MEI_STUBS(udi_x_blk_event_ind, udi_x_blk_event_cb_t, 0, (), (), (),
	      UDI_X_BLK_CLIENT_OPS_NUM, BLK_EVENT_IND)
UDI_MEI_STUBS(udi_x_blk_event_res, udi_x_blk_event_cb_t, 0, (), (), (),
	      UDI_X_BLK_PROVIDER_OPS_NUM, BLK_EVENT_RES)

/* ---- op templates --------------------------------------------------- */

#define T(name, cat, flags, cbnum, cops, cidx, eops, eidx, vis, mar) \
	{ #name, cat, flags, cbnum, cops, cidx, eops, eidx, \
	  name##_direct, name##_backend, vis, mar }

static udi_mei_op_template_t provider_templates[] = {
	T(udi_x_blk_bind_req, UDI_MEI_OPCAT_REQ, 0, UDI_X_BLK_INFO_CB_NUM,
	  UDI_X_BLK_CLIENT_OPS_NUM, BLK_BIND_ACK, 0, 0,
	  info_layout, empty_layout),
	T(udi_x_blk_unbind_req, UDI_MEI_OPCAT_REQ, 0, UDI_X_BLK_INFO_CB_NUM,
	  UDI_X_BLK_CLIENT_OPS_NUM, BLK_UNBIND_ACK, 0, 0,
	  info_layout, empty_layout),
	T(udi_x_blk_info_req, UDI_MEI_OPCAT_REQ, 0, UDI_X_BLK_INFO_CB_NUM,
	  UDI_X_BLK_CLIENT_OPS_NUM, BLK_INFO_ACK, 0, 0,
	  info_layout, empty_layout),
	T(udi_x_blk_io_req, UDI_MEI_OPCAT_REQ, 0, UDI_X_BLK_IO_CB_NUM,
	  UDI_X_BLK_CLIENT_OPS_NUM, BLK_IO_ACK, 0, 0,
	  io_req_layout, empty_layout),
	T(udi_x_blk_event_res, UDI_MEI_OPCAT_RES, 0, UDI_X_BLK_EVENT_CB_NUM,
	  0, 0, 0, 0, event_layout, empty_layout),
	{ NULL }
};

static udi_mei_op_template_t client_templates[] = {
	T(udi_x_blk_bind_ack, UDI_MEI_OPCAT_ACK, 0, UDI_X_BLK_INFO_CB_NUM,
	  0, 0, 0, 0, info_layout, status_layout),
	T(udi_x_blk_unbind_ack, UDI_MEI_OPCAT_ACK, 0, UDI_X_BLK_INFO_CB_NUM,
	  0, 0, 0, 0, info_layout, empty_layout),
	T(udi_x_blk_info_ack, UDI_MEI_OPCAT_ACK, 0, UDI_X_BLK_INFO_CB_NUM,
	  0, 0, 0, 0, info_layout, status_layout),
	T(udi_x_blk_io_ack, UDI_MEI_OPCAT_ACK, 0, UDI_X_BLK_IO_CB_NUM,
	  0, 0, 0, 0, io_ack_layout, status_layout),
	T(udi_x_blk_event_ind, UDI_MEI_OPCAT_IND, 0, UDI_X_BLK_EVENT_CB_NUM,
	  UDI_X_BLK_PROVIDER_OPS_NUM, BLK_EVENT_RES, 0, 0,
	  event_layout, empty_layout),
	{ NULL }
};

#undef T

static udi_mei_ops_vec_template_t blk_ops_vec_templates[] = {
	{ UDI_X_BLK_PROVIDER_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  provider_templates },
	{ UDI_X_BLK_CLIENT_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_INITIATOR |
	  UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  client_templates },
	{ 0, 0, NULL }
};

static udi_ubit8_t
blk_rank(udi_ubit32_t attr_device_match, void **attr_value_list)
{
	(void)attr_device_match;
	(void)attr_value_list;
	return 0;	/* the env ranks by attribute count */
}

/* ---- return and replay table (META_CATALOGUE.md 1.9) ----------------
 * Every request is answered on the cb it came with; the env synthesizes
 * a TERMINATED status for a dead peer where the ack has one.  No op sets
 * state a restarted provider must be given again: nothing is replayed
 * (a restarted provider is a new device instance, new media_gen).
 */
#define RET(o, i, ro, ri, syn) \
	{ o, i, ro, ri, syn, UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 }
const udi_x_ret_entry_t udi_x_blk_ret_tbl[] = {
	RET(UDI_X_BLK_PROVIDER_OPS_NUM, BLK_BIND_REQ,
	    UDI_X_BLK_CLIENT_OPS_NUM, BLK_BIND_ACK, UDI_X_SYNTH_STATUS),
	RET(UDI_X_BLK_PROVIDER_OPS_NUM, BLK_UNBIND_REQ,
	    UDI_X_BLK_CLIENT_OPS_NUM, BLK_UNBIND_ACK, UDI_X_SYNTH_NONE),
	RET(UDI_X_BLK_PROVIDER_OPS_NUM, BLK_INFO_REQ,
	    UDI_X_BLK_CLIENT_OPS_NUM, BLK_INFO_ACK, UDI_X_SYNTH_STATUS),
	RET(UDI_X_BLK_PROVIDER_OPS_NUM, BLK_IO_REQ,
	    UDI_X_BLK_CLIENT_OPS_NUM, BLK_IO_ACK, UDI_X_SYNTH_STATUS),
	RET(UDI_X_BLK_CLIENT_OPS_NUM, BLK_EVENT_IND,
	    UDI_X_BLK_PROVIDER_OPS_NUM, BLK_EVENT_RES, UDI_X_SYNTH_NONE),
	RET(0, 0, 0, 0, UDI_X_SYNTH_NONE)
};
#undef RET

udi_mei_init_t udi_meta_info = {
	blk_ops_vec_templates,
	blk_rank
};
