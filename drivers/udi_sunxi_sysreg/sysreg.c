/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_sunxi_sysreg/sysreg.c -- UDI driver for register blocks of
 * Allwinner's processors that belong to no single device: the security ID
 * fuses, system control and CPU configuration. A udi_gio provider
 * (sunxi_sysreg_gio.h). See PROVENANCE.md. One region, strict C90.
 *
 * A client reaches only the registers in a table and changes only the bits
 * that the table lets it. Nothing here can reset or start a CPU.
 *
 * common/gio/gio_children.c has the requests' queue and serves one at a time,
 * with the parent's control block. Binding reads one register and writes none.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_PLATFORM_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_platform.h>
#include "../common/gio/gio_children.h"
#include "sunxi_sysreg_gio.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2

#define CB_BUS_BIND	1
#define CB_GIO_XFER	2

/* H3 security ID */
#define SID_PRCTL	0x40
#define  PRCTL_READ	0x0002U		/* goes back to 0 when RDKEY is there */
#define  PRCTL_UNLOCK	0xAC00U
#define  PRCTL_OFFSET	16		/* of the fuses, bytes */
#define SID_RDKEY	0x60
#define SID_FUSES	256

#define ALL_ONES	0xFFFFFFFFUL	/* where nothing answers */

/* ---- models ------------------------------------------------------------------ */

typedef struct {
	udi_ubit16_t	offset;
	udi_boolean_t	locked;		/* reads as 0 until bit 15 is set */
	udi_ubit32_t	bits;		/* that a client may change */
} reg_t;

static const reg_t h3_control[] = {
	{ 0x24, FALSE, 0 },			/* version */
	{ 0x30, FALSE, 0xFFFFBFFFUL }		/* EMAC and PHY */
};
static const reg_t r40_control[] = {
	{ 0x04, FALSE, 0x80001331UL },		/* the other SRAM areas */
	{ 0x00, FALSE, 0x7FFFFFFFUL },		/* SRAM C1 */
	{ 0x24, TRUE, 0 },			/* version */
	{ 0xBC, FALSE, 0 }			/* where CPUs start */
};
#define CPU(n)	{ 0x40 + 0x40 * (n), FALSE, 0 }, { 0x44 + 0x40 * (n), FALSE, 0 }, \
		{ 0x48 + 0x40 * (n), FALSE, 0 }
static const reg_t h3_cpu[] = {
	{ 0x00, FALSE, 0 }, CPU(0), CPU(1), CPU(2), CPU(3),
	{ 0x140, FALSE, 0 }, { 0x144, FALSE, 0 }, { 0x184, FALSE, 0 },
	{ 0x1A0, FALSE, 0 }, { 0x1A4, FALSE, 0 }
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

typedef struct {
	const char	*compatible;
	const reg_t	*regs;		/* NULL: the fuses */
	udi_ubit8_t	n_regs;
	udi_ubit16_t	size;		/* bytes that the node must have */
	udi_ubit16_t	probe;		/* a register that is never all ones */
} model_t;

static const model_t models[] = {
	{ "allwinner,sun8i-h3-sid", NULL, 0, SID_RDKEY + 4, SID_PRCTL },
	{ "allwinner,sun8i-h3-system-control", h3_control, NELEM(h3_control), 0x34, 0x24 },
	{ "allwinner,sun8i-r40-system-control", r40_control, NELEM(r40_control), 0x28, 0x04 },
	{ "allwinner,sun8i-h3-cpucfg", h3_cpu, NELEM(h3_cpu), 0x1A8, 0x00 }
};

/* ---- PIO ------------------------------------------------------------------- */

/* Words of the scratch space */
#define S_VALUE		0	/* read, or for the fuses the command */
#define S_REG		1	/* a register's offset */
#define S_KEEP		2	/* L_UPDATE: bits to keep, */
#define S_SET		3	/* and bits to set */
#define S_WORDS		4

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define AND(r, by)	{ UDI_PIO_AND + (r), B4, (by) }
#define OR(r, by)	{ UDI_PIO_OR + (r), B4, (by) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* the same with the register's offset in a CPU register */
#define IN_AT(r, at)	{ UDI_PIO_IN_IND + (r), B4, (at) }
#define OUT_AT(r, at)	{ UDI_PIO_OUT_IND + (r), B4, (at) }
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R6, B4, (r) }

#define L_READ		1
#define L_READ_LOCKED	2
#define L_UPDATE	3
#define READ_LIST \
	LABEL(L_READ), \
	LOAD(R0, S_REG), IN_AT(R1, R0), STORE(S_VALUE, R1), \
	ENDI(0)

static udi_pio_trans_t reg_list[] = {
	READ_LIST,

	LABEL(L_READ_LOCKED),
	LOAD(R0, S_REG), IN_AT(R1, R0),
	IMM(R2, 0x8000), OR(R2, R1), OUT_AT(R2, R0), IN_AT(R3, R0),
	OUT_AT(R1, R0), STORE(S_VALUE, R3),
	ENDI(0),

	LABEL(L_UPDATE),
	LOAD(R0, S_REG), IN_AT(R1, R0), LOAD(R2, S_KEEP), AND(R1, R2),
	LOAD(R2, S_SET), OR(R1, R2), OUT_AT(R1, R0),
	ENDI(0)
};

/* Each reading of the fuses polls for 100 us. After that a timer asks again. */
#define L_FUSE		2
#define L_FUSE_WAIT	3
#define L_FUSE_STOP	4
#define SPINS		20
#define SPIN_US		5
#define RETRY_MS	1
#define RETRIES		250

static udi_pio_trans_t sid_list[] = {
	READ_LIST,

	LABEL(L_FUSE),
	LOAD(R1, S_VALUE), OUT(R1, SID_PRCTL),
	LABEL(L_FUSE_WAIT),
	IMM(R5, SPINS),
	LABEL(10),
	IN(R1, SID_PRCTL), ANDI(R1, PRCTL_READ), SKIPNZ(R1), BR(11),
	{ UDI_PIO_DELAY, 0, SPIN_US }, ADDI(R5, 0xFFFF), SKIPZ(R5), BR(10),
	ENDI(1),
	LABEL(11),
	IN(R1, SID_RDKEY), STORE(S_VALUE, R1),
	LABEL(L_FUSE_STOP),
	IMM(R1, 0), OUT(R1, SID_PRCTL),
	ENDI(0)
};

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_bus_bind_cb_t *bus_cb;		/* NULL: not bound */
	const model_t	*model;
	udi_ubit32_t	size;			/* of the node's registers */
	udi_pio_handle_t regs;
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];

	gio_children_t	g;
	gio_child_t	child[1];
	udi_ubit32_t	at, end;		/* fuse words of the request */
	udi_status_t	result;
	udi_ubit16_t	tries;
	udi_boolean_t	reading;		/* a word is on its way */
	udi_boolean_t	looping;
	udi_ubit8_t	bytes[SID_FUSES];

	udi_mgmt_cb_t	*unbind;
} rdata_t;

static void
put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

static udi_ubit32_t
get32(const udi_ubit8_t *p)
{
	return (udi_ubit32_t)p[0] | (udi_ubit32_t)p[1] << 8 |
	       (udi_ubit32_t)p[2] << 16 | (udi_ubit32_t)p[3] << 24;
}

/* ---- fuses ----------------------------------------------------------------------- */

static void fuse_read(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result);

/* A word may arrive before udi_pio_trans() returns. That comes back here, and
 * the loop goes on with the next. */
static void
next_fuses(rdata_t *rd)
{
	const udi_gio_rw_params_t *params;
	udi_cb_t *gcb = UDI_GCB(rd->bus_cb);
	udi_ubit32_t *s = gcb->scratch;

	if (rd->looping)
		return;
	rd->looping = TRUE;
	while (!rd->reading && rd->at < rd->end) {
		rd->reading = TRUE;
		rd->tries = 0;
		s[S_VALUE] = rd->at << PRCTL_OFFSET | PRCTL_UNLOCK | PRCTL_READ;
		udi_pio_trans(fuse_read, gcb, rd->regs, L_FUSE, NULL, NULL);
	}
	rd->looping = FALSE;
	if (rd->reading)
		return;
	if (rd->result != UDI_OK) {
		gio_children_done(&rd->g, rd->result);
		return;
	}
	params = rd->g.req->tr_params;
	gio_children_reply(&rd->g, rd->bytes + params->offset_lo, rd->g.req->data_buf->buf_size,
			   UDI_NULL_BUF_PATH);
}

static void
fuses_failed(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	(void)st;
	(void)result;
	rd->result = UDI_STAT_HW_PROBLEM;
	rd->at = rd->end;
	rd->reading = FALSE;
	next_fuses(rd);
}

static void
ask_again(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	udi_pio_trans(fuse_read, gcb, rd->regs, L_FUSE_WAIT, NULL, NULL);
}

static void
fuse_read(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	const udi_ubit32_t *s = gcb->scratch;
	udi_time_t t;

	(void)buf;
	if (st == UDI_OK && result == 0) {
		put32(rd->bytes + rd->at, s[S_VALUE]);
		rd->at += 4;
		rd->reading = FALSE;
		next_fuses(rd);
		return;
	}
	/* The client may have left, which must not wait for long. */
	if (st != UDI_OK || ++rd->tries > RETRIES || rd->child[0].unbind != NULL) {
		udi_pio_trans(fuses_failed, gcb, rd->regs, L_FUSE_STOP, NULL, NULL);
		return;
	}
	t.seconds = 0;
	t.nanoseconds = RETRY_MS * 1000000UL;
	udi_timer_start(ask_again, gcb, t);
}

/* ---- requests ------------------------------------------------------------------ */

gio_children_t *
gio_children_of(void *rdata)
{
	return &((rdata_t *)rdata)->g;
}

static void
reg_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	const udi_ubit32_t *s = gcb->scratch;

	(void)buf;
	(void)result;
	if (st != UDI_OK) {
		gio_children_done(&rd->g, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (rd->g.req->op != UDI_GIO_OP_READ) {
		gio_children_done(&rd->g, UDI_OK);
		return;
	}
	put32(rd->bytes, s[S_VALUE]);
	gio_children_reply(&rd->g, rd->bytes, 4, UDI_NULL_BUF_PATH);
}

static void
start_register(rdata_t *rd, udi_ubit32_t offset, udi_size_t len)
{
	udi_gio_xfer_cb_t *cb = rd->g.req;
	udi_ubit32_t *s = UDI_GCB(rd->bus_cb)->scratch;
	const reg_t *r = NULL;
	udi_ubit8_t i, words[8];
	udi_index_t label;

	for (i = 0; i < rd->model->n_regs; i++)
		if (rd->model->regs[i].offset == offset && offset + 4 <= rd->size)
			r = &rd->model->regs[i];
	if (r == NULL || len != (cb->op == UDI_GIO_OP_READ ? 4U : 8U)) {
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	s[S_REG] = offset;
	label = r->locked ? L_READ_LOCKED : L_READ;
	if (cb->op != UDI_GIO_OP_READ) {
		udi_buf_read(cb->data_buf, 0, 8, words);
		if (get32(words) == 0 || (get32(words) & ~r->bits) != 0) {
			gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		s[S_KEEP] = ~get32(words);
		s[S_SET] = get32(words) & get32(words + 4);
		label = L_UPDATE;
	}
	udi_pio_trans(reg_done, UDI_GCB(rd->bus_cb), rd->regs, label, NULL, NULL);
}

void
gio_children_start(void *rdata)
{
	rdata_t *rd = rdata;
	udi_gio_xfer_cb_t *cb = rd->g.req;
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_ubit32_t offset = params->offset_lo;

	if (cb->op != UDI_GIO_OP_READ &&
	    (cb->op != SYSREG_GIO_OP_UPDATE || rd->model->regs == NULL)) {
		gio_children_done(&rd->g, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (params->offset_hi != 0) {
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (rd->model->regs != NULL) {
		start_register(rd, offset, len);
		return;
	}
	if (len == 0 || len > SID_FUSES || offset > SID_FUSES - len) {
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	rd->at = offset & ~3UL;
	rd->end = offset + (udi_ubit32_t)len;
	rd->result = UDI_OK;
	next_fuses(rd);
}

/* ---- bind, in the order of the functions ------------------------------------------- */

static void
bind_done(rdata_t *rd, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	if (st != UDI_OK)
		udi_debug_printf("udi_sunxi_sysreg: bind failed: %s\n", problem);
	rd->g.open = st == UDI_OK;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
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
	rd->regs = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
probed(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	const udi_ubit32_t *s = gcb->scratch;

	(void)buf;
	(void)result;
	if (st != UDI_OK || s[S_VALUE] == ALL_ONES) {
		bind_done(rd, "no registers answer", UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->g.child = rd->child;
	rd->g.n = 1;
	rd->g.size_lo = rd->model->regs == NULL ? SID_FUSES : 0;
	rd->g.only = GIO_CHILDREN_ANY;
	bind_done(rd, NULL, UDI_OK);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t *s = gcb->scratch;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_done(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->regs = h;
	s[S_REG] = rd->model->probe;
	udi_pio_trans(probed, gcb, h, L_READ, NULL, NULL);
}

static void
got_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	udi_boolean_t sid = rd->model->regs == NULL;

	(void)length;
	rd->size = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(rd->attr) : 0;
	if (rd->size < rd->model->size) {
		bind_done(rd, "too few registers", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_pio_map(regs_mapped, gcb, 0, 0, rd->size, sid ? sid_list : reg_list,
		    (udi_ubit16_t)(sid ? NELEM(sid_list) : NELEM(reg_list)),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_compatible(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	udi_ubit8_t i;

	if (type != UDI_ATTR_STRING || length == 0)
		rd->attr[0] = 0;
	rd->attr[sizeof rd->attr - 1] = 0;
	for (i = 0; i < NELEM(models); i++)
		if (udi_strcmp((const char *)rd->attr, models[i].compatible) == 0)
			rd->model = &models[i];
	if (rd->model == NULL) {
		bind_done(rd, "unknown device", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_instance_attr_get(got_size, gcb, "plat_reg0_size", 0, rd->attr, sizeof rd->attr);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_done(rd, "no bus", st);
		return;
	}
	udi_dma_constraints_free(constraints);	/* no DMA */
	rd->bus_cb = cb;
	udi_instance_attr_get(got_compatible, UDI_GCB(cb), UDI_X_PLAT_A_COMPATIBLE, 0,
			      rd->attr, sizeof rd->attr);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	udi_pio_unmap(rd->regs);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_cb = NULL;
	rd->unbind = NULL;
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* The driver attaches no interrupt, so neither of these is called. */
static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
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

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->g.open)
			break;
		a = gio_children_string(a, "gio_type", rd->model->regs == NULL ?
					FUSES_GIO_TYPE : SYSREG_GIO_TYPE);
		a = gio_children_string(a, "compatible", rd->model->compatible);
		a = gio_children_string(a, "address_locator", "0");
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
		return;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the one child never changes */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->bus_cb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The child was unbound before, so no request is left. */
	rd->unbind = cb;
	rd->g.open = FALSE;
	udi_bus_unbind_req(rd->bus_cb);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ---------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 3, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	GIO_CHILDREN_OPS(OPS_GIO, META_GIO, op_flags),
	{ 0 }
};
static udi_layout_t rw_params_layout[] = {
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T, UDI_DL_END
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, S_WORDS * 4, 0, NULL },
	{ CB_GIO_XFER, META_GIO, UDI_GIO_XFER_CB_NUM, 0,
	  sizeof (udi_gio_rw_params_t), rw_params_layout },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
