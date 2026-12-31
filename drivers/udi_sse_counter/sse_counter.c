/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_sse_counter/sse_counter.c -- UDI driver for the system counter of
 * Arm's SSE-300 and SSE-123 subsystems, through its control frame. A udi_gio
 * provider with the operations of sse_counter_gio.h. See PROVENANCE.md. One
 * region, strict C90.
 *
 * The system timers (udi_sse_timer) compare with this counter, so the driver
 * starts it if the firmware has not, and never leaves it stopped.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/platform/plat_dev.h"
#include "../common/gio/gio_children.h"
#include "sse_counter_gio.h"

#define META_GIO	2
#define OPS_GIO		3

/* registers of the control frame, 32 bits */
#define R_CR		0x00
#define  CR_ENABLE	0x1UL
#define  CR_SCALE	0x4UL		/* add SCR to the counter, not 1 */
#define  CR_RESERVED	0xFFFFFFC0UL
#define R_COUNT_LO	0x08
#define R_COUNT_HI	0x0C
#define R_SCR		0x10		/* 8.24 bits. Only while disabled */
#define R_ID		0x1C
#define  ID_SCALES	0xFUL
#define PERIPH_ID0	0xFE0
#define CELL_ID0	0xFF0
#define REG_SIZE	0x1000

#define ONE		0x01000000UL	/* as a scale */
#define PROBE_US	20
#define RATE_MIN	100000UL	/* two ticks in that time */

/* ---- PIO ------------------------------------------------------------------- */

typedef struct {
	udi_ubit32_t	cr;
	udi_ubit32_t	scr;
	udi_ubit32_t	lo, hi;
	udi_ubit32_t	id;
} mem_t;
#define M_CR		0
#define M_SCR		4
#define M_LO		8
#define M_HI		12
#define M_ID		16

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define XOR(r, s)	{ UDI_PIO_XOR + (r), B4, (s) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* CPU register <- memory, memory <- CPU register. R6 is the address. */
#define LOAD(r, at)	IMM(R6, at), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(at, r)	IMM(R6, at), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
#define ID_IS(reg, mask, v) \
	IN(R0, reg), ANDI(R0, mask), IMM(R1, v), XOR(R0, R1), SKIPZ(R0), ENDI(1)

#define L_IDENT		1	/* 1: another device */
#define L_READ		2
#define L_CONTROL	3
#define L_MOVES		4	/* 1: it does not */
#define L_SET		5

static udi_pio_trans_t reg_list[] = {
	/* Part 0x0BA by Arm (JEP106 code 0x3B), any revision */
	LABEL(L_IDENT),
	ID_IS(PERIPH_ID0, 0xFF, 0xBA), ID_IS(PERIPH_ID0 + 4, 0xFF, 0xB0),
	ID_IS(PERIPH_ID0 + 8, 0x0F, 0x0B),
	ID_IS(CELL_ID0, 0xFF, 0x0D), ID_IS(CELL_ID0 + 4, 0xFF, 0xF0),
	ID_IS(CELL_ID0 + 8, 0xFF, 0x05), ID_IS(CELL_ID0 + 12, 0xFF, 0xB1),
	IN(R0, R_ID), STORE(M_ID, R0),

	/* If the high half changes meanwhile, the low one has just begun again. */
	LABEL(L_READ),
	IN(R0, R_CR), STORE(M_CR, R0),
	IN(R0, R_SCR), STORE(M_SCR, R0),
	IN(R0, R_COUNT_HI), IN(R1, R_COUNT_LO), IN(R2, R_COUNT_HI),
	XOR(R0, R2), SKIPZ(R0), IN(R1, R_COUNT_LO),
	STORE(M_LO, R1), STORE(M_HI, R2),
	ENDI(0),

	/* The scale may only change while the counter is off. */
	LABEL(L_CONTROL),
	IMM(R3, 0), OUT(R3, R_CR),
	LOAD(R0, M_SCR), OUT(R0, R_SCR),
	LOAD(R0, M_CR), OUT(R0, R_CR),
	ENDI(0),

	LABEL(L_MOVES),
	IN(R0, R_COUNT_LO), { UDI_PIO_DELAY, 0, PROBE_US }, IN(R1, R_COUNT_LO),
	XOR(R0, R1), SKIPNZ(R0), ENDI(1),
	ENDI(0),

	LABEL(L_SET),
	IN(R2, R_CR), IMM(R3, 0), OUT(R3, R_CR),
	LOAD(R0, M_LO), OUT(R0, R_COUNT_LO),
	LOAD(R0, M_HI), OUT(R0, R_COUNT_HI),
	OUT(R2, R_CR),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

static const plat_dev_kind_t kind = {
	reg_list, NELEM(reg_list), REG_SIZE, NULL, 0, sizeof (mem_t)
};

/* ---- state ------------------------------------------------------------------- */

enum { NOTHING, IDENT, START, MOVES, READ, SCALE_READ, SCALE_WRITE, SCALE_CHECK,
       SET_READ, SET };

typedef struct {
	plat_dev_t	d;		/* first: plat_dev.h */
	gio_children_t	g;
	gio_child_t	child[1];
	udi_boolean_t	enumerated;
	int		doing;
	udi_boolean_t	scales;
	udi_ubit32_t	new_scale;
	udi_ubit8_t	bytes[SSE_COUNTER_GIO_READ_SIZE];
} rdata_t;

static void
io(rdata_t *rd, int what, udi_index_t label)
{
	rd->doing = what;
	plat_dev_io(&rd->d, label);
}

/* ---- requests ------------------------------------------------------------------ */

static void
put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

/* The rate of a clock multiplied by a scale, or 0 if that needs over 32 bits. */
static udi_ubit32_t
rate(udi_ubit32_t clock, udi_ubit32_t scale)
{
	udi_ubit32_t hi = (clock >> 16) * (scale >> 16);	/* 2^32 */
	udi_ubit32_t a = (clock >> 16) * (scale & 0xFFFF);	/* 2^16 */
	udi_ubit32_t b = (clock & 0xFFFF) * (scale >> 16);
	udi_ubit32_t lo = (clock & 0xFFFF) * (scale & 0xFFFF);
	udi_ubit32_t mid = (a & 0xFFFF) + (b & 0xFFFF) + (lo >> 16);

	hi += (a >> 16) + (b >> 16) + (mid >> 16);
	lo = mid << 16 | (lo & 0xFFFF);
	return hi >> 24 != 0 ? 0 : hi << 8 | lo >> 24;
}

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
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t size = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_boolean_t right;

	switch (cb->op) {
	case SSE_COUNTER_GIO_OP_READ:
		right = size == SSE_COUNTER_GIO_READ_SIZE && params->offset_lo == 0 &&
			params->offset_hi == 0;
		break;
	case SSE_COUNTER_GIO_OP_SET:
		right = size == 0;
		break;
	case SSE_COUNTER_GIO_OP_SET_SCALE:
		if (!rd->scales) {
			gio_children_done(&rd->g, UDI_STAT_NOT_SUPPORTED);
			return;
		}
		right = size == 0 && params->offset_hi == 0 &&
			rate(rd->d.clock, params->offset_lo) >= RATE_MIN;
		break;
	default:
		gio_children_done(&rd->g, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (!right) {
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->op == SSE_COUNTER_GIO_OP_READ)
		io(rd, READ, L_READ);
	else if (cb->op == SSE_COUNTER_GIO_OP_SET)
		io(rd, SET_READ, L_READ);
	else {
		rd->new_scale = params->offset_lo;
		io(rd, SCALE_READ, L_READ);
	}
}

static udi_boolean_t
healthy(const mem_t *mem)
{
	return (mem->cr & CR_RESERVED) == 0 && (mem->cr & CR_ENABLE) != 0;
}

static void
reply(rdata_t *rd)
{
	const mem_t *mem = rd->d.mem;
	udi_ubit32_t scale = mem->cr & CR_SCALE ? mem->scr : ONE;

	put32(rd->bytes, mem->lo);
	put32(rd->bytes + 4, mem->hi);
	put32(rd->bytes + 8, rate(rd->d.clock, scale));
	put32(rd->bytes + 12, scale);
	gio_children_reply(&rd->g, rd->bytes, SSE_COUNTER_GIO_READ_SIZE, rd->d.path);
}

/* ---- the device ------------------------------------------------------------------ */

static void
bound(rdata_t *rd, const char *problem)
{
	if (problem != NULL)
		udi_debug_printf("sse_counter: bind failed: %s\n", problem);
	rd->g.open = problem == NULL;
	plat_dev_bound(&rd->d, problem == NULL ? UDI_OK : UDI_STAT_CANNOT_BIND);
}

void
plat_dev_done(plat_dev_t *d, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = (rdata_t *)d;
	mem_t *mem = d->mem;
	const udi_gio_rw_params_t *params;
	int was = rd->doing;

	rd->doing = NOTHING;
	switch (was) {
	case IDENT:
		if (st != UDI_OK || result != 0 || (mem->cr & CR_RESERVED) != 0) {
			bound(rd, "another device");
			return;
		}
		rd->scales = (mem->id & ID_SCALES) != 0;
		if (mem->cr & CR_ENABLE) {
			io(rd, MOVES, L_MOVES);
			return;
		}
		mem->cr |= CR_ENABLE;
		io(rd, START, L_CONTROL);
		return;
	case START:
		io(rd, MOVES, L_MOVES);
		return;
	case MOVES:
		bound(rd, st != UDI_OK || result != 0 ? "it does not count" : NULL);
		return;
	case SCALE_READ:
		if (st != UDI_OK || !healthy(mem))
			break;
		mem->scr = rd->new_scale;
		mem->cr = rd->new_scale == ONE ? mem->cr & ~CR_SCALE : mem->cr | CR_SCALE;
		io(rd, SCALE_WRITE, L_CONTROL);
		return;
	case SCALE_WRITE:
		if (st != UDI_OK)
			break;
		io(rd, SCALE_CHECK, L_READ);
		return;
	case SCALE_CHECK:
		if (st != UDI_OK || !healthy(mem) || mem->scr != rd->new_scale)
			break;
		gio_children_done(&rd->g, UDI_OK);
		return;
	case READ:
		if (st != UDI_OK || !healthy(mem))
			break;
		reply(rd);
		return;
	case SET_READ:
		if (st != UDI_OK || !healthy(mem))
			break;
		params = rd->g.req->tr_params;
		mem->lo = params->offset_lo;
		mem->hi = params->offset_hi;
		io(rd, SET, L_SET);
		return;
	case SET:
		if (st != UDI_OK)
			break;
		gio_children_done(&rd->g, UDI_OK);
		return;
	default:
		return;
	}
	gio_children_done(&rd->g, UDI_STAT_HW_PROBLEM);
}

const plat_dev_kind_t *
plat_dev_kind(plat_dev_t *d)
{
	if (d->clock < RATE_MIN) {
		udi_debug_printf("sse_counter: no usable plat_clock_frequency\n");
		return NULL;
	}
	return &kind;
}

void
plat_dev_ready(plat_dev_t *d)
{
	rdata_t *rd = (rdata_t *)d;

	rd->g.child = rd->child;
	rd->g.n = 1;
	rd->g.only = GIO_CHILDREN_ANY;
	io(rd, IDENT, L_IDENT);
}

void
plat_dev_intr(plat_dev_t *d, udi_ubit16_t result)	/* it has none */
{
	(void)d;
	(void)result;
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
	a = gio_children_string(a, "gio_type", SSE_COUNTER_GIO_TYPE);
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
	/* The child is gone by now. The counter goes on: others live by it. */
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
	GIO_CHILDREN_OPS(OPS_GIO, META_GIO, op_flags),
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	PLAT_DEV_CBS,
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
