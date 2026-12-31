/*
 * drivers/udi_resnull/resnull.c -- the "resources already on" clock and
 * reset provider: udi_x_clk and udi_x_reset (0.9 drafts) with nothing
 * behind them.
 *
 * On QEMU machines and simple boards the OS (or firmware) has every
 * clock running and every reset deasserted before a driver binds, and
 * says so with plat_resources_ready TRUE.  A consumer driver that
 * always binds its clock/reset services still works there if the OS
 * binds those channels to this provider: it accepts any well-formed
 * grant, answers every ENABLE/DISABLE/ASSERT/DEASSERT/STATUS with UDI_OK
 * (state: running / deasserted), GET_RATE with its own node's
 * plat_clock_frequency (0 if it has none), and SET_RATE, ROUND_RATE,
 * GET_PHASE and SET_PHASE with UDI_STAT_NOT_SUPPORTED: it cannot change
 * anything.  An index outside
 * the grant is still refused (UDI_STAT_NOT_UNDERSTOOD), so a consumer
 * tested against it is held to the same contract as against a real
 * controller.
 *
 * Binding: a platform-bus child of a node `udi,resources-ready' that
 * the OS adds for the purpose (no registers are mapped); it enumerates
 * RN_NSLOT client slots per service exactly as drivers/udi_sun8i_ccu
 * does.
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

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_X_CLK_VERSION	0x091
#define UDI_X_RESET_VERSION	0x091

#include <udi.h>
#include <udi_physio.h>
#include <udi_x_clk.h>
#include <udi_x_reset.h>

#define RN_META_BUS	1
#define RN_META_CLK	2
#define RN_META_RST	3
#define RN_OPS_BUS	1
#define RN_OPS_CLK	2
#define RN_OPS_RST	3
#define RN_CB_BIND	1

#define RN_NSLOT	4	/* consumer slots per service */

typedef struct {
	udi_ubit8_t	attached;
	udi_ubit8_t	count;
	udi_ubit8_t	idx[UDI_X_RES_MAX_SPEC];
} rn_slot_t;

typedef struct {
	udi_init_context_t init_context;
	udi_bus_bind_cb_t *bind_cb;
	udi_cb_t	*active_cb;
	udi_mgmt_cb_t	*unbind_mgmt;
	udi_ubit32_t	hz;
	udi_ubit8_t	bound;
	udi_ubit8_t	enum_pos;
	udi_ubit8_t	attr[8];
	rn_slot_t	slot[2 * RN_NSLOT];
} rn_rdata_t;

typedef struct {
	udi_child_chan_context_t c;	/* child_ID = slot */
} rn_chan_t;

static rn_slot_t *
slot_of(udi_cb_t *gcb, rn_rdata_t **rdp)
{
	rn_chan_t *ch = gcb->context;
	rn_rdata_t *rd = ch->c.rdata;

	*rdp = rd;
	return &rd->slot[ch->c.child_ID % (2 * RN_NSLOT)];
}

static udi_status_t
take_grant(rn_slot_t *s, udi_ubit8_t count, udi_x_res_spec_t *spec)
{
	int e, f;

	if (s->attached)
		return UDI_STAT_INVALID_STATE;
	if (count > UDI_X_RES_MAX_SPEC)
		return UDI_STAT_NOT_UNDERSTOOD;
	for (e = 0; e < count; e++) {
		if (spec[e].ncells > UDI_X_RES_MAX_CELLS ||
		    spec[e].index == 0xFF)
			return UDI_STAT_NOT_UNDERSTOOD;
		for (f = 0; f < e; f++)
			if (spec[f].index == spec[e].index)
				return UDI_STAT_NOT_UNDERSTOOD;
	}
	for (e = 0; e < count; e++)
		s->idx[e] = spec[e].index;
	s->count = count;
	s->attached = TRUE;
	return UDI_OK;
}

static int
granted(rn_slot_t *s, udi_ubit8_t idx)
{
	int e;

	for (e = 0; s->attached && e < s->count; e++)
		if (s->idx[e] == idx)
			return 1;
	return 0;
}

/* ---- provider ops --------------------------------------------------------- */

static void
rn_child_event_ind(udi_channel_event_cb_t *cb)
{
	rn_rdata_t *rd;
	rn_slot_t *s = slot_of(UDI_GCB(cb), &rd);

	if (cb->event == UDI_CHANNEL_CLOSED)
		s->attached = FALSE;	/* nothing held, nothing to undo */
	udi_channel_event_complete(cb, UDI_OK);
}

static void
rn_clk_attach_req(udi_x_clk_attach_cb_t *cb)
{
	rn_rdata_t *rd;
	rn_slot_t *s = slot_of(UDI_GCB(cb), &rd);

	cb->max_req = 0;		/* answers at once: no limit */
	cb->n_ind = 0;
	cb->instance_flags = 0;
	if (cb->meta_version != UDI_X_CLK_VERSION) {
		cb->meta_version = UDI_X_CLK_VERSION;
		udi_x_clk_attach_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	udi_x_clk_attach_ack(cb, take_grant(s, cb->count, cb->spec));
}

static void
rn_clk_detach_req(udi_x_clk_attach_cb_t *cb)
{
	rn_rdata_t *rd;

	slot_of(UDI_GCB(cb), &rd)->attached = FALSE;
	udi_x_clk_detach_ack(cb);
}

static void
rn_clk_req(udi_x_clk_req_cb_t *cb)
{
	rn_rdata_t *rd;
	rn_slot_t *s = slot_of(UDI_GCB(cb), &rd);

	if (cb->op < UDI_X_CLK_OP_ENABLE || cb->op > UDI_X_CLK_OP_SET_PHASE ||
	    cb->flags != 0) {
		/* flags are reserved (0x01: 0.91's withdrawn QUERY) */
		udi_x_clk_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (!granted(s, cb->index)) {
		udi_x_clk_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->op != UDI_X_CLK_OP_ENABLE && cb->op != UDI_X_CLK_OP_DISABLE &&
	    cb->op != UDI_X_CLK_OP_GET_RATE) {
		/* SET/ROUND_RATE, GET/SET_PHASE: nothing can change */
		udi_x_clk_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	cb->state = 1;
	cb->rate = rd->hz;
	udi_x_clk_ack(cb, UDI_OK);
}

static void
rn_rst_attach_req(udi_x_reset_attach_cb_t *cb)
{
	rn_rdata_t *rd;
	rn_slot_t *s = slot_of(UDI_GCB(cb), &rd);

	cb->max_req = 0;		/* answers at once: no limit */
	cb->n_ind = 0;
	cb->instance_flags = 0;
	if (cb->meta_version != UDI_X_RESET_VERSION) {
		cb->meta_version = UDI_X_RESET_VERSION;
		udi_x_reset_attach_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	udi_x_reset_attach_ack(cb, take_grant(s, cb->count, cb->spec));
}

static void
rn_rst_detach_req(udi_x_reset_attach_cb_t *cb)
{
	rn_rdata_t *rd;

	slot_of(UDI_GCB(cb), &rd)->attached = FALSE;
	udi_x_reset_detach_ack(cb);
}

static void
rn_rst_req(udi_x_reset_req_cb_t *cb)
{
	rn_rdata_t *rd;
	rn_slot_t *s = slot_of(UDI_GCB(cb), &rd);

	if (cb->op != UDI_X_RESET_OP_ASSERT &&
	    cb->op != UDI_X_RESET_OP_DEASSERT &&
	    cb->op != UDI_X_RESET_OP_STATUS) {	/* 3: 0.90's PULSE */
		udi_x_reset_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (!granted(s, cb->index)) {
		udi_x_reset_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	cb->state = 0;		/* deasserted: the OS holds it so */
	udi_x_reset_ack(cb, UDI_OK);
}

/* ---- bind to the platform bus ---------------------------------------------- */

static void
bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rn_rdata_t *rd = gcb->context;

	rd->hz = type == UDI_ATTR_UBIT32 && len == 4 ?
		UDI_ATTR32_GET(rd->attr) : 0;
	rd->bound = TRUE;
	udi_debug_printf("resnull: bound, rate %u Hz for every clock\n",
			 (unsigned)rd->hz);
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), UDI_OK);
	rd->active_cb = NULL;
}

static void
rn_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		udi_ubit8_t endianness, udi_status_t st)
{
	rn_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	udi_dma_constraints_free(constraints);
	if (st != UDI_OK) {
		udi_channel_event_complete(UDI_MCB(rd->active_cb,
					   udi_channel_event_cb_t), st);
		rd->active_cb = NULL;
		return;
	}
	udi_instance_attr_get(bind_attr_got, UDI_GCB(cb),
			      "plat_clock_frequency", 0, rd->attr,
			      sizeof (rd->attr));
}

static void
rn_bus_event_ind(udi_channel_event_cb_t *cb)
{
	rn_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event == UDI_CHANNEL_BOUND) {
		rd->active_cb = UDI_GCB(cb);
		rd->bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb,
				      udi_bus_bind_cb_t);
		udi_bus_bind_req(rd->bind_cb);
		return;
	}
	udi_channel_event_complete(cb, UDI_OK);
}

static void
rn_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rn_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind_mgmt;

	rd->unbind_mgmt = NULL;
	if (m != NULL)
		udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
rn_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));
}

static void
rn_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- management -------------------------------------------------------------- */

static void
rn_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
attr_str(udi_instance_attr_list_t *a, const char *name, const char *s)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, s);
	a->attr_length = (udi_ubit8_t)(udi_strlen(s) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
rn_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rn_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	udi_ubit8_t n;
	char loc[2];

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (!rd->bound || rd->enum_pos >= 2 * RN_NSLOT) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		n = rd->enum_pos++;
		attr_str(a++, "identifier",
			 n < RN_NSLOT ? "x_clk_slot" : "x_reset_slot");
		loc[0] = (char)('0' + n % RN_NSLOT);
		loc[1] = '\0';
		attr_str(a++, "address_locator", loc);
		udi_strcpy(a->attr_name, "x_res_slot");
		UDI_ATTR32_SET(a->attr_value, n % RN_NSLOT);
		a->attr_length = 4;
		a->attr_type = UDI_ATTR_UBIT32;
		a++;
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		cb->child_ID = n;
		rd->slot[n].attached = FALSE;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK,
				  n < RN_NSLOT ? RN_OPS_CLK : RN_OPS_RST);
		return;
	case UDI_ENUMERATE_RELEASE:
		if (cb->child_ID < 2 * RN_NSLOT)
			rd->slot[cb->child_ID].attached = FALSE;
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

static void
rn_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rn_rdata_t *rd = UDI_GCB(cb)->context;
	udi_bus_bind_cb_t *b = rd->bind_cb;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || b == NULL || rd->unbind_mgmt != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->unbind_mgmt = cb;
	rd->bind_cb = NULL;
	rd->bound = FALSE;
	udi_bus_unbind_req(b);
}

static void
rn_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ---------------------------------------------------------------- */

static udi_mgmt_ops_t rn_mgmt_ops = {
	rn_usage_ind,
	rn_enumerate_req,
	rn_devmgmt_req,
	rn_final_cleanup_req
};

static udi_bus_device_ops_t rn_bus_ops = {
	rn_bus_event_ind,
	rn_bus_bind_ack,
	rn_bus_unbind_ack,
	rn_intr_attach_ack,
	rn_intr_detach_ack
};

static udi_x_clk_provider_ops_t rn_clk_ops = {
	rn_child_event_ind,
	rn_clk_attach_req,
	rn_clk_detach_req,
	rn_clk_req
};

static udi_x_reset_provider_ops_t rn_rst_ops = {
	rn_child_event_ind,
	rn_rst_attach_req,
	rn_rst_detach_req,
	rn_rst_req
};

static udi_ubit8_t rn_flags[8] = { 0 };

static udi_primary_init_t rn_primary_init = {
	&rn_mgmt_ops,
	rn_flags,
	0,
	3,			/* enumeration attrs per child */
	sizeof (rn_rdata_t),
	0,
	0
};

static udi_ops_init_t rn_ops_init_list[] = {
	{ RN_OPS_BUS, RN_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&rn_bus_ops, rn_flags },
	{ RN_OPS_CLK, RN_META_CLK, UDI_X_CLK_PROVIDER_OPS_NUM,
	  sizeof (rn_chan_t), (udi_ops_vector_t *)&rn_clk_ops, rn_flags },
	{ RN_OPS_RST, RN_META_RST, UDI_X_RESET_PROVIDER_OPS_NUM,
	  sizeof (rn_chan_t), (udi_ops_vector_t *)&rn_rst_ops, rn_flags },
	{ 0 }
};

static udi_cb_init_t rn_cb_init_list[] = {
	{ RN_CB_BIND, RN_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&rn_primary_init,
	NULL,
	rn_ops_init_list,
	rn_cb_init_list,
	NULL,
	NULL
};
