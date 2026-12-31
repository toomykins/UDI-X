/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_bcm2835_mphi/mphi.c -- UDI driver for the software interrupt in
 * the MPHI block of the Raspberry Pi's chips, a udi_gio provider with the
 * operations of swirq_gio.h. See PROVENANCE.md. One region, strict C90.
 *
 * SWIRQ is one register at two addresses. Writing to the first sets bits,
 * writing to the second clears them, and both read the bits. While any is set
 * the block asserts its interrupt.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/platform/plat_dev.h"
#include "../common/gio/gio_events.h"
#include "swirq_gio.h"

#define META_GIO	2
#define OPS_GIO		3
#define CB_EVENT	5

/* registers, 32 bits */
#define R_SWIRQ_SET	0x1F0
#define R_SWIRQ_CLR	0x1F4
#define REG_SIZE	0x1F8

#define SIGNALS		0xFFFFUL
#define TEST_PATTERN	0x5AA5

/* ---- PIO ------------------------------------------------------------------- */

typedef struct {
	udi_ubit32_t	signals;
} mem_t;
#define M_SIGNALS	0

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define OR(r, s)	{ UDI_PIO_OR + (r), B4, (s) }
#define XOR(r, s)	{ UDI_PIO_XOR + (r), B4, (s) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }

#define L_PROBE		1
#define L_RAISE		2

/* The bus may read all ones where nothing answers. */
#define CHECK	IN(R0, R_SWIRQ_SET), ADDI(R0, 1), SKIPNZ(R0), ENDI(1)

static udi_pio_trans_t reg_list[] = {
	/* There is no identification: do bits stay, and go? What was raised
	 * before the bind is lost. Nobody listens to the interrupt yet. */
	LABEL(L_PROBE),
	CHECK,
	IN(R1, R_SWIRQ_CLR), OUT(R1, R_SWIRQ_CLR),
	IMM(R1, TEST_PATTERN), OUT(R1, R_SWIRQ_SET),
	IN(R0, R_SWIRQ_CLR), OUT(R1, R_SWIRQ_CLR),
	XOR(R0, R1), SKIPZ(R0), ENDI(1),
	IN(R0, R_SWIRQ_SET), SKIPZ(R0), ENDI(1),
	ENDI(0),

	LABEL(L_RAISE),
	CHECK,
	IMM(R6, M_SIGNALS), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, R1 },
	OUT(R1, R_SWIRQ_SET),
	ENDI(0)
};

/* Interrupt preprocessing: take the bits. A bit that was raised between the
 * read and the write is still set afterwards, so look again. QEMU 8.2 has
 * lowered the interrupt then. The result is what was found. */
#define MORE	IN(R0, R_SWIRQ_SET), SKIPNZ(R0), BR(8), \
		OUT(R0, R_SWIRQ_CLR), OR(R2, R0)

static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_SWIRQ_SET),
	SKIPNZ(R0), BR(9),
	MOV(R1, R0), ADDI(R1, 1), SKIPNZ(R1), BR(9),	/* absent */
	OUT(R0, R_SWIRQ_CLR), MOV(R2, R0),
	MORE, MORE,
	LABEL(8),
	{ UDI_PIO_END, B2, R2 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

static const plat_dev_kind_t kind = {
	reg_list, NELEM(reg_list), REG_SIZE, intr_list, NELEM(intr_list), sizeof (mem_t)
};

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	plat_dev_t	d;		/* first: plat_dev.h */
	gio_children_t	g;
	gio_events_t	e;
	gio_child_t	child[1];
	udi_boolean_t	enumerated;
	udi_boolean_t	probing;
	udi_ubit32_t	seen;		/* signals since the last READ */
	udi_ubit8_t	bytes[SWIRQ_GIO_READ_SIZE];
} rdata_t;

/* ---- requests ------------------------------------------------------------------ */

static void
put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

/* Like gio_children_reply(), which does not tell gio_events when it has ended. */
static void
replied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((gio_child_chan_t *)gcb->context)->rdata;

	rd->g.req->data_buf = buf;
	gio_children_done(&rd->g, UDI_OK);
	gio_events_settle(rd);
}

static void
reply(rdata_t *rd, udi_size_t size)
{
	/* may call back before it returns: nothing after this */
	udi_buf_write(replied, UDI_GCB(rd->g.req), rd->bytes, size, rd->g.req->data_buf,
		      0, size, rd->d.path);
}

gio_children_t *
gio_children_of(void *rdata)
{
	return &((rdata_t *)rdata)->g;
}

gio_events_t *
gio_events_of(void *rdata)
{
	return &((rdata_t *)rdata)->e;
}

void
gio_children_start(void *rdata)
{
	rdata_t *rd = rdata;
	mem_t *mem = rd->d.mem;
	udi_gio_xfer_cb_t *cb = rd->g.req;
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t size = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_ubit32_t signals;

	if (gio_events_refuse(&rd->e, &rd->g))
		return;
	if (cb->op != SWIRQ_GIO_OP_RAISE && cb->op != SWIRQ_GIO_OP_READ) {
		gio_children_done(&rd->g, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (params->offset_lo != 0 || params->offset_hi != 0 ||
	    size != (cb->op == SWIRQ_GIO_OP_READ ? SWIRQ_GIO_READ_SIZE :
		     SWIRQ_GIO_RAISE_SIZE)) {
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->op == SWIRQ_GIO_OP_READ) {
		put32(rd->bytes, rd->seen);
		put32(rd->bytes + 4, rd->d.interrupts);
		rd->seen = 0;
		reply(rd, SWIRQ_GIO_READ_SIZE);
		return;
	}
	udi_buf_read(cb->data_buf, 0, SWIRQ_GIO_RAISE_SIZE, rd->bytes);
	signals = rd->bytes[0] | (udi_ubit32_t)rd->bytes[1] << 8 |
		(udi_ubit32_t)rd->bytes[2] << 16 | (udi_ubit32_t)rd->bytes[3] << 24;
	if (signals == 0 || (signals & ~SIGNALS) != 0) {
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	mem->signals = signals;
	plat_dev_io(&rd->d, L_RAISE);
}

/* The client leaves. Its successor does not see these signals. */
void
gio_events_quiet(void *rdata)
{
	rdata_t *rd = rdata;

	rd->seen = 0;
	gio_events_stopped(rd);
}

/* ---- the device ------------------------------------------------------------------ */

void
plat_dev_done(plat_dev_t *d, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = (rdata_t *)d;
	udi_boolean_t ok = st == UDI_OK && result == 0;

	if (rd->probing) {
		rd->probing = FALSE;
		if (!ok)
			udi_debug_printf("bcm2835_mphi: no software interrupt\n");
		rd->g.open = ok;
		plat_dev_bound(d, ok ? UDI_OK : UDI_STAT_CANNOT_BIND);
		return;
	}
	gio_children_done(&rd->g, ok ? UDI_OK : UDI_STAT_HW_PROBLEM);
	gio_events_settle(rd);
}

void
plat_dev_intr(plat_dev_t *d, udi_ubit16_t result)
{
	rdata_t *rd = (rdata_t *)d;
	udi_ubit8_t i;

	rd->seen |= result;
	for (i = 0; i < SWIRQ_GIO_SIGNALS; i++)
		if (result >> i & 1)
			gio_events_send(&rd->e, i);
}

const plat_dev_kind_t *
plat_dev_kind(plat_dev_t *d)
{
	return d->n_irq == 0 ? NULL : &kind;	/* it would be of no use */
}

void
plat_dev_ready(plat_dev_t *d)
{
	rdata_t *rd = (rdata_t *)d;

	rd->g.child = rd->child;
	rd->g.n = 1;
	rd->g.size_lo = SWIRQ_GIO_SIGNALS;
	rd->g.only = GIO_CHILDREN_ANY;
	rd->e.cb_idx = CB_EVENT;
	rd->probing = TRUE;
	plat_dev_io(d, L_PROBE);
}

/* ---- management -------------------------------------------------------------------- */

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

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enumerated = FALSE;
		break;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the child never changes */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	if (!rd->g.open || rd->enumerated) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	rd->enumerated = TRUE;
	a = gio_children_string(a, "gio_type", SWIRQ_GIO_TYPE);
	a = gio_children_string(a, "address_locator", "0");
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = 0;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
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
	/* The child is gone by now, after the end of its last request. */
	rd->g.open = FALSE;
	plat_dev_release(&rd->d, cb);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static const udi_ubit8_t op_flags[8] = { 0 };
static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	PLAT_DEV_OPS(op_flags),
	GIO_EVENTS_OPS(OPS_GIO, META_GIO, op_flags),
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	PLAT_DEV_CBS,
	{ CB_EVENT, META_GIO, UDI_GIO_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
