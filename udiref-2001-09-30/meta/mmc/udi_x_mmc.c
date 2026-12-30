/*
 * meta/mmc/udi_x_mmc.c -- SD/MMC Host Metalanguage library (0.91 draft)
 *
 * Marshalling stubs, visible layouts and op templates for udi_x_mmc
 * (udi_x_mmc.h, UDI_X_MMC.md).  Patterned on meta/blk.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#define UDI_VERSION 0x101
#ifndef UDI_X_MMC_VERSION
#define UDI_X_MMC_VERSION 0x091
#endif
#include <udi.h>
#include <udi_x_mmc.h>

/* op_idx: provider ops vector order (index 0 is channel_event_ind) */
#define MMC_BIND_REQ		1
#define MMC_UNBIND_REQ		2
#define MMC_CMD_REQ		3
#define MMC_IOS_REQ		4
#define MMC_EVENT_RES		5
/* op_idx: client ops vector order */
#define MMC_BIND_ACK		1
#define MMC_UNBIND_ACK		2
#define MMC_CMD_ACK		3
#define MMC_IOS_ACK		4
#define MMC_EVENT_IND		5

/* ---- visible layouts (field by field, as in the cb structs) ---------- */

static udi_layout_t info_layout[] = {
	UDI_X_BIND_HDR_LAYOUT,
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T,		/* slot, state */
	UDI_DL_UBIT16_T,			/* reserved */
	UDI_DL_UBIT32_T,			/* caps */
	UDI_DL_UBIT32_T,			/* ocr_avail */
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T,	/* f_min, f_max */
	UDI_DL_UBIT32_T,			/* max_blocks */
	UDI_DL_UBIT16_T, UDI_DL_UBIT16_T,	/* max_blk_len, reserved2 */
	UDI_DL_UBIT32_T,			/* slot_gen */
	UDI_DL_END
};

/*
 * The cmd cb: the buffer's preserve test (offset 0 = `data', mask,
 * match) carries the data direction: contents travel with cmd_req only
 * for a WRITE, with cmd_ack only for a READ.
 */
#define CMD_FIELDS \
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T,		/* data, data_flags */ \
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T,		/* opcode, resp_type */ \
	UDI_DL_UBIT32_T,			/* arg */ \
	UDI_DL_UBIT16_T, UDI_DL_UBIT16_T,	/* blksz, reserved */ \
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T,	/* blocks, sbc_arg */ \
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T,	/* timeout_ms, slot_gen */ \
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T,	/* resp[0..1] */ \
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T,	/* resp[2..3] */ \
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T,	/* done, stop_resp */ \
	UDI_DL_UBIT32_T				/* detail */

static udi_layout_t cmd_req_layout[] = {
	CMD_FIELDS,
	UDI_DL_BUF, 0, 0xFF, UDI_X_MMC_DATA_WRITE,
	UDI_DL_END
};
static udi_layout_t cmd_ack_layout[] = {
	CMD_FIELDS,
	UDI_DL_BUF, 0, 0xFF, UDI_X_MMC_DATA_READ,
	UDI_DL_END
};

#undef CMD_FIELDS

static udi_layout_t ios_layout[] = {
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T,		/* power, vdd */
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T,		/* bus_width, timing */
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T,		/* signal, state */
	UDI_DL_UBIT16_T,			/* reserved */
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T,	/* clock, slot_gen */
	UDI_DL_END
};

static udi_layout_t event_layout[] = {
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T,		/* event, state */
	UDI_DL_UBIT8_T, UDI_DL_UBIT8_T,		/* reserved[2] */
	UDI_DL_UBIT32_T,			/* slot_gen */
	UDI_DL_END
};

static udi_layout_t empty_layout[] = { UDI_DL_END };
static udi_layout_t status_layout[] = { UDI_DL_STATUS_T, UDI_DL_END };

/* ---- return / replay table (META_CATALOGUE.md 1.9) -------------------
 * Nothing is replayed (REVIEW_BOARD M3).  cmd_req is an action.
 * ios_req looks like state, but a restarted host's bind powers the slot
 * off (UDI_X_MMC.md 2.4), so the card is back in its idle state: the
 * last ios (power on, 4-bit, high-speed clock) replayed onto an
 * uninitialised card is wrong.  The client sees INVALID_STATE on its
 * next command and re-initialises the card, as after CARD_CHANGED.
 */
#define P	UDI_X_MMC_PROVIDER_OPS_NUM
#define C	UDI_X_MMC_CLIENT_OPS_NUM
const udi_x_ret_entry_t udi_x_mmc_ret_tbl[] = {
	{ P, MMC_BIND_REQ, C, MMC_BIND_ACK, UDI_X_SYNTH_STATUS,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ P, MMC_UNBIND_REQ, C, MMC_UNBIND_ACK, UDI_X_SYNTH_NONE,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ P, MMC_CMD_REQ, C, MMC_CMD_ACK, UDI_X_SYNTH_STATUS,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ P, MMC_IOS_REQ, C, MMC_IOS_ACK, UDI_X_SYNTH_STATUS,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ C, MMC_EVENT_IND, P, MMC_EVENT_RES, UDI_X_SYNTH_NONE,
	  UDI_X_REPLAY_NEVER, 0, 0, NULL, NULL, 0, 0 },
	{ 0, 0, 0, 0, 0, 0, 0, 0, NULL, NULL, 0, 0 }
};
#undef C
#undef P

/* ---- stubs ---------------------------------------------------------- */

extern udi_mei_init_t udi_meta_info;

UDI_MEI_STUBS(udi_x_mmc_bind_req, udi_x_mmc_info_cb_t, 0, (), (), (),
	      UDI_X_MMC_PROVIDER_OPS_NUM, MMC_BIND_REQ)
UDI_MEI_STUBS(udi_x_mmc_bind_ack, udi_x_mmc_info_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_MMC_CLIENT_OPS_NUM, MMC_BIND_ACK)
UDI_MEI_STUBS(udi_x_mmc_unbind_req, udi_x_mmc_info_cb_t, 0, (), (), (),
	      UDI_X_MMC_PROVIDER_OPS_NUM, MMC_UNBIND_REQ)
UDI_MEI_STUBS(udi_x_mmc_unbind_ack, udi_x_mmc_info_cb_t, 0, (), (), (),
	      UDI_X_MMC_CLIENT_OPS_NUM, MMC_UNBIND_ACK)
UDI_MEI_STUBS(udi_x_mmc_cmd_req, udi_x_mmc_cmd_cb_t, 0, (), (), (),
	      UDI_X_MMC_PROVIDER_OPS_NUM, MMC_CMD_REQ)
UDI_MEI_STUBS(udi_x_mmc_cmd_ack, udi_x_mmc_cmd_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_MMC_CLIENT_OPS_NUM, MMC_CMD_ACK)
UDI_MEI_STUBS(udi_x_mmc_ios_req, udi_x_mmc_ios_cb_t, 0, (), (), (),
	      UDI_X_MMC_PROVIDER_OPS_NUM, MMC_IOS_REQ)
UDI_MEI_STUBS(udi_x_mmc_ios_ack, udi_x_mmc_ios_cb_t,
	      1, (status), (udi_status_t), (UDI_VA_STATUS_T),
	      UDI_X_MMC_CLIENT_OPS_NUM, MMC_IOS_ACK)
UDI_MEI_STUBS(udi_x_mmc_event_ind, udi_x_mmc_event_cb_t, 0, (), (), (),
	      UDI_X_MMC_CLIENT_OPS_NUM, MMC_EVENT_IND)
UDI_MEI_STUBS(udi_x_mmc_event_res, udi_x_mmc_event_cb_t, 0, (), (), (),
	      UDI_X_MMC_PROVIDER_OPS_NUM, MMC_EVENT_RES)

/* ---- op templates --------------------------------------------------- */

#define T(name, cat, flags, cbnum, cops, cidx, eops, eidx, vis, mar) \
	{ #name, cat, flags, cbnum, cops, cidx, eops, eidx, \
	  name##_direct, name##_backend, vis, mar }

static udi_mei_op_template_t provider_templates[] = {
	T(udi_x_mmc_bind_req, UDI_MEI_OPCAT_REQ, 0, UDI_X_MMC_INFO_CB_NUM,
	  UDI_X_MMC_CLIENT_OPS_NUM, MMC_BIND_ACK, 0, 0,
	  info_layout, empty_layout),
	T(udi_x_mmc_unbind_req, UDI_MEI_OPCAT_REQ, 0, UDI_X_MMC_INFO_CB_NUM,
	  UDI_X_MMC_CLIENT_OPS_NUM, MMC_UNBIND_ACK, 0, 0,
	  info_layout, empty_layout),
	T(udi_x_mmc_cmd_req, UDI_MEI_OPCAT_REQ, 0, UDI_X_MMC_CMD_CB_NUM,
	  UDI_X_MMC_CLIENT_OPS_NUM, MMC_CMD_ACK, 0, 0,
	  cmd_req_layout, empty_layout),
	T(udi_x_mmc_ios_req, UDI_MEI_OPCAT_REQ, 0, UDI_X_MMC_IOS_CB_NUM,
	  UDI_X_MMC_CLIENT_OPS_NUM, MMC_IOS_ACK, 0, 0,
	  ios_layout, empty_layout),
	T(udi_x_mmc_event_res, UDI_MEI_OPCAT_RES, 0, UDI_X_MMC_EVENT_CB_NUM,
	  0, 0, 0, 0, event_layout, empty_layout),
	{ NULL }
};

static udi_mei_op_template_t client_templates[] = {
	T(udi_x_mmc_bind_ack, UDI_MEI_OPCAT_ACK, 0, UDI_X_MMC_INFO_CB_NUM,
	  0, 0, 0, 0, info_layout, status_layout),
	T(udi_x_mmc_unbind_ack, UDI_MEI_OPCAT_ACK, 0, UDI_X_MMC_INFO_CB_NUM,
	  0, 0, 0, 0, info_layout, empty_layout),
	T(udi_x_mmc_cmd_ack, UDI_MEI_OPCAT_ACK, 0, UDI_X_MMC_CMD_CB_NUM,
	  0, 0, 0, 0, cmd_ack_layout, status_layout),
	T(udi_x_mmc_ios_ack, UDI_MEI_OPCAT_ACK, 0, UDI_X_MMC_IOS_CB_NUM,
	  0, 0, 0, 0, ios_layout, status_layout),
	T(udi_x_mmc_event_ind, UDI_MEI_OPCAT_IND, 0, UDI_X_MMC_EVENT_CB_NUM,
	  UDI_X_MMC_PROVIDER_OPS_NUM, MMC_EVENT_RES, 0, 0,
	  event_layout, empty_layout),
	{ NULL }
};

#undef T

static udi_mei_ops_vec_template_t mmc_ops_vec_templates[] = {
	{ UDI_X_MMC_PROVIDER_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  provider_templates },
	{ UDI_X_MMC_CLIENT_OPS_NUM,
	  UDI_MEI_REL_BIND | UDI_MEI_REL_INITIATOR |
	  UDI_MEI_REL_EXTERNAL | UDI_MEI_REL_INTERNAL,
	  client_templates },
	{ 0, 0, NULL }
};

static udi_ubit8_t
mmc_rank(udi_ubit32_t attr_device_match, void **attr_value_list)
{
	(void)attr_device_match;
	(void)attr_value_list;
	return 0;	/* the env ranks by attribute count */
}

udi_mei_init_t udi_meta_info = {
	mmc_ops_vec_templates,
	mmc_rank
};
