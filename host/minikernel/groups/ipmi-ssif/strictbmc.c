/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* See strict.h. */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "i2c_gio.h"
#include "i2c_slave.h"
#include "gio_children.h"
#include "group.h"
#include "strict.h"

#define OPS_BUS		1
#define OPS_SLAVE	2
#define CB_BUS_BIND	1

#define APP		(0x06 << 2)
#define OEM		(STRICT_OEM << 2)

typedef struct {
	udi_init_context_t init_context;
	gio_children_t	g;
	gio_child_t	child;
	struct strict_bmc *bmc;
	udi_channel_event_cb_t *bound_cb;
	udi_bus_bind_cb_t *bus_cb;
	udi_buf_path_t	path;
	udi_mgmt_cb_t	*unbind;
	udi_ubit8_t	bytes[2 + I2C_GIO_BLOCK_MAX];
} rdata_t;

struct strict_bmc strict_bmc[STRICT_BMCS];

/* ---- the BMC ----------------------------------------------------------------- */

static void
broken(struct strict_bmc *b, const char *rule)
{
	if (b->error == NULL)
		b->error = rule;
}

static void
execute(struct strict_bmc *b)
{
	static const udi_ubit8_t id[11] = { 0x20, 0, 1, 0, 0x02, 0, 1, 2, 3, 4, 5 };
	udi_ubit8_t *r = b->rsp;
	unsigned n = b->req_len, i;

	b->ready = TRUE;
	b->block = 0;
	r[0] = b->req[0] | 4;
	r[1] = b->req[1];
	r[2] = 0;
	b->rsp_len = 3;
	if (b->req[0] == OEM) {
		b->executed++;
		for (i = 3; i < n; i++)
			if (b->req[i] != mk_pattern(n - 2, i - 2))
				broken(b, "the data of a request");
		b->endless = r[1] == STRICT_ENDLESS;
		b->rsp_len += b->endless ? 255U : b->req[2];
		for (i = 3; i < b->rsp_len; i++)
			r[i] = mk_pattern(1000 + n - 2, i - 3);
	} else if (b->req[0] == APP && r[1] == 0x01) {		/* device ID */
		udi_memcpy(r + 3, id, sizeof id);
		b->rsp_len += sizeof id;
	} else if (b->req[0] == APP && r[1] == 0x57 && b->multi >= 0) {
		r[3] = 0;
		r[4] = (udi_ubit8_t)(b->multi << 6);
		r[5] = (udi_ubit8_t)b->max;
		r[6] = 255;
		b->rsp_len += 4;
	} else if (b->req[0] == APP && r[1] == 0x31) {		/* message flags */
		r[3] = 0;
		b->rsp_len++;
	} else {
		r[2] = 0xC1;
	}
}

static udi_status_t
write_block(struct strict_bmc *b, const udi_ubit8_t *msg, unsigned size)
{
	unsigned command = msg[0], n = msg[1];
	udi_boolean_t first = command == 0x02 || command == 0x06;
	udi_boolean_t last = command == 0x02 || command == 0x08;

	if (size != 2 + n || n == 0 || n > I2C_GIO_BLOCK_MAX ||
	    (!last && n != I2C_GIO_BLOCK_MAX) || (!last && command != 0x06 && command != 0x07))
		broken(b, "the form of a write");
	if (first) {
		b->req_len = 0;
		b->blocks = 0;
		b->ready = FALSE;
	} else if (b->req_len == 0) {
		broken(b, "a request without a beginning");
		return UDI_STAT_NOT_RESPONDING;
	}
	if (((first ? msg[2] : b->req[0]) == OEM) && b->refuse > 0 &&
	    b->refuse_block == (int)b->blocks) {
		b->refuse--;
		b->req_len = 0;
		return UDI_STAT_NOT_RESPONDING;
	}
	b->blocks++;
	if (b->req_len + n > (b->max ? b->max : I2C_GIO_BLOCK_MAX) ||
	    b->blocks > (b->multi == 2 ? 8U : b->multi == 1 ? 2U : 1U)) {
		broken(b, "the limit of a request");
		return UDI_STAT_NOT_RESPONDING;
	}
	udi_memcpy(b->req + b->req_len, msg + 2, n);
	b->req_len += n;
	if (last)
		execute(b);
	return UDI_OK;
}

/* A block of the response with its count to out. */
static udi_status_t
read_block(struct strict_bmc *b, unsigned command, udi_ubit8_t *out)
{
	unsigned at, left, n, k;
	int fault = STRICT_GOOD;

	if (command != 0x03 && command != 0x09)
		broken(b, "the command of a read");
	if (!b->ready)
		return UDI_STAT_NOT_RESPONDING;
	if (b->rsp[0] == (OEM | 4) && b->busy > 0) {
		b->busy--;
		return UDI_STAT_NOT_RESPONDING;
	}
	k = b->block = command == 0x03 ? 0 : b->block + 1;
	if (b->rsp[0] == (OEM | 4) && b->faults > 0 && b->fault_block == (int)k) {
		b->faults--;
		fault = b->fault;
	}
	if (fault == STRICT_REFUSED)
		return UDI_STAT_NOT_RESPONDING;
	if (fault == STRICT_BUS_ERROR)
		return UDI_STAT_HW_PROBLEM;
	if (fault == STRICT_BAD_COUNT)
		return UDI_STAT_DATA_ERROR;
	if (fault == STRICT_SKIPPED)
		k = ++b->block;
	if (k == 0 && b->rsp_len <= I2C_GIO_BLOCK_MAX) {
		out[0] = (udi_ubit8_t)b->rsp_len;
		udi_memcpy(out + 1, b->rsp, b->rsp_len);
		return UDI_OK;
	}
	if (k == 0) {
		out[0] = 32;
		out[1] = 0;
		out[2] = 1;
		udi_memcpy(out + 3, b->rsp, 30);
		return UDI_OK;
	}
	if (b->endless && b->rsp[0] == (OEM | 4)) {
		out[0] = 32;
		out[1] = (udi_ubit8_t)(k - 1);
		udi_memset(out + 2, 0xFF, 31);
		return UDI_OK;
	}
	at = 30 + (k - 1) * 31;
	if (at >= b->rsp_len) {
		broken(b, "a read behind the end");
		return UDI_STAT_NOT_RESPONDING;
	}
	left = b->rsp_len - at;
	n = left > 31 ? 31 : left;
	out[1] = (udi_ubit8_t)(left > 31 ? k - 1 : 0xFF);
	if (fault == STRICT_SHORT)
		n = 19;
	out[0] = (udi_ubit8_t)(n + 1);
	udi_memcpy(out + 2, b->rsp + at, n);
	return UDI_OK;
}

/* ---- the bus ------------------------------------------------------------------- */

gio_children_t *
gio_children_of(void *rdata)
{
	return &((rdata_t *)rdata)->g;
}

void
gio_children_start(void *rdata)
{
	rdata_t *rd = rdata;
	udi_gio_xfer_cb_t *cb = rd->g.req;
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t size = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_ubit32_t address = STRICT_ADDRESS + (udi_ubit32_t)(rd->bmc - strict_bmc);
	udi_status_t st;

	if (cb->op == I2C_GIO_OP_XFER && params->offset_lo == address &&
	    params->offset_hi == size && size >= 3 && size <= sizeof rd->bytes) {
		udi_buf_read(cb->data_buf, 0, size, rd->bytes);
		gio_children_done(&rd->g, write_block(rd->bmc, rd->bytes, (unsigned)size));
		return;
	}
	if (cb->op != I2C_GIO_OP_XFER || params->offset_lo != (address | I2C_GIO_COUNTED) ||
	    params->offset_hi != 1 || size != 2 + I2C_GIO_BLOCK_MAX) {
		broken(rd->bmc, "the form of a transfer");
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	udi_buf_read(cb->data_buf, 0, 1, rd->bytes);
	st = read_block(rd->bmc, rd->bytes[0], rd->bytes + 1);
	if (st != UDI_OK)
		gio_children_done(&rd->g, st);
	else
		gio_children_reply(&rd->g, rd->bytes, 2U + rd->bytes[1], rd->path);
}

/* ---- bind and unbind --------------------------------------------------------------- */

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	static int bound;
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->bmc = &strict_bmc[bound++ % STRICT_BMCS];
	rd->g.child = &rd->child;
	rd->g.n = 1;
	rd->g.size_lo = 2 + I2C_GIO_BLOCK_MAX;
	rd->g.only = GIO_CHILDREN_ANY;
	rd->g.open = TRUE;
	udi_channel_event_complete(rd->bound_cb, UDI_OK);
}

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	(void)st;				/* the bridge refuses nobody */
	rd->bus_cb = cb;
	udi_dma_constraints_free(constraints);
	udi_buf_path_alloc(got_path, UDI_GCB(cb));
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	udi_buf_path_free(rd->path);
	udi_cb_free(UDI_GCB(cb));
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- management ----------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	udi_ubit32_t address = STRICT_ADDRESS + (udi_ubit32_t)(rd->bmc - strict_bmc);
	char text[4];

	if (level == UDI_ENUMERATE_RELEASE) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	}
	if (level != UDI_ENUMERATE_START && level != UDI_ENUMERATE_START_RESCAN) {
		udi_enumerate_ack(cb, level == UDI_ENUMERATE_NEXT ? UDI_ENUMERATE_DONE :
				  UDI_ENUMERATE_FAILED, 0);
		return;
	}
	udi_snprintf(text, sizeof text, "%02x", (unsigned)address);
	a = gio_children_string(a, "gio_type", I2C_SLAVE_TYPE);
	a = gio_children_string(a, "compatible", "ipmi-ssif");
	a = gio_children_string(a, "address_locator", text);
	a = gio_children_ubit32(a, "i2c_address", address);
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = 0;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_SLAVE);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->g.open = FALSE;
	rd->unbind = cb;
	udi_bus_unbind_req(rd->bus_cb);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------------ */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack,
	udi_intr_attach_ack_unused, udi_intr_detach_ack_unused
};
static const udi_ubit8_t op_flags[8] = { 0 };
static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 4, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, 1, UDI_BUS_DEVICE_OPS_NUM, 0, (udi_ops_vector_t *)&bus_ops, op_flags },
	GIO_CHILDREN_OPS(OPS_SLAVE, 2, op_flags),
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, 1, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
