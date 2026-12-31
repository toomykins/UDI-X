/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_nrf51_nvmc/nvmc.c -- UDI driver for the flash memory of Nordic's
 * nRF51 and its controller (NVMC), a udi_gio provider with the operations of
 * nvm_gio.h. See PROVENANCE.md. One region, strict C90.
 *
 * The controller is register set 0, which plat_dev.c maps. This file maps the
 * factory's and the user's configuration and the code flash. The memory can
 * only be changed while a mode is set in CONFIG, and the driver sets one for
 * each piece of up to CHUNK words or each page, and takes it back.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/platform/plat_dev.h"
#include "../common/gio/gio_children.h"
#include "nvm_gio.h"

#define META_GIO	2
#define OPS_GIO		3

/* the controller's registers, 32 bits */
#define READY		0x400
#define CONFIG		0x504
#define  READ_ONLY	0
#define  WRITE_ENABLE	1
#define  ERASE_ENABLE	2		/* never both */
#define ERASEPAGE	0x508		/* erases the page at this address */
#define REG_SIZE	0x50C

/* words of the factory's configuration */
#define F_CODEPAGESIZE	4
#define F_CODESIZE	5		/* pages */
#define INFO_SIZE	0x100		/* bytes, UICR too */
#define PAGES_MAX	1024		/* four times as many as any nRF51 has */

#define CHUNK		16		/* words. On the chip each takes 46 us */
#define POLLS		50		/* of 10 us in a list */
#define BUSY_MS		100		/* and then of 1 ms. An erase takes 22 */

/* ---- PIO ------------------------------------------------------------------- */

typedef struct {
	udi_ubit32_t	offset;		/* in the area, or the page to erase */
	udi_ubit32_t	count;		/* words */
	udi_ubit32_t	mode;		/* for CONFIG */
	udi_ubit32_t	word[CHUNK];
} mem_t;
#define M_OFFSET	0
#define M_COUNT		4
#define M_MODE		8
#define M_WORDS		12

/* what a list returns */
#define DONE		0
#define PENDING		1
#define GONE		2

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define XOR(r, s)	{ UDI_PIO_XOR + (r), B4, (s) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPNNEG(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NNEG }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define IN_AT(r, at)	{ UDI_PIO_IN_IND + (r), B4, (at) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT_AT(r, at)	{ UDI_PIO_OUT_IND + (r), B4, (at) }
#define OUTI(reg, v)	IMM(R3, v), OUT(R3, reg)
/* CPU register <- memory. R6 is the address. */
#define LOAD(r, at)	IMM(R6, at), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }

#define L_PROBE		1
#define L_MODE		2	/* allow writing */
#define L_ERASE		3	/* and wait */
#define L_WAIT		4	/* until it is ready, then allow nothing */
#define L_LOCK		5

static udi_pio_trans_t reg_list[] = {
	/* READY has one bit and CONFIG two. */
	LABEL(L_PROBE),
	IN(R0, READY), SHR(R0, 1), SKIPZ(R0), ENDI(GONE),
	IN(R0, CONFIG), SHR(R0, 2), SKIPZ(R0), ENDI(GONE),
	BR(L_WAIT),

	/* Whether the mode has arrived shows that the controller is there. */
	LABEL(L_MODE),
	LOAD(R1, M_MODE), OUT(R1, CONFIG),
	IN(R0, CONFIG), XOR(R0, R1), SKIPZ(R0), ENDI(GONE),
	ENDI(DONE),

	LABEL(L_ERASE),
	LOAD(R1, M_MODE), OUT(R1, CONFIG),
	IN(R0, CONFIG), XOR(R0, R1), SKIPZ(R0), ENDI(GONE),
	LOAD(R0, M_OFFSET), OUT(R0, ERASEPAGE),

	LABEL(L_WAIT),
	IMM(R2, POLLS),
	LABEL(10),
	IN(R0, READY), SKIPNNEG(R0), ENDI(GONE),
	SKIPZ(R0), BR(11),
	DELAY(10), ADDI(R2, 0xFFFF), SKIPZ(R2), BR(10),
	ENDI(PENDING),
	LABEL(11),
	OUTI(CONFIG, READ_ONLY),
	ENDI(DONE),

	LABEL(L_LOCK),
	OUTI(CONFIG, READ_ONLY),
	ENDI(DONE)
};

/* For the memory. R3 goes through the area and R5 through mem_t. */
#define L_READ		1
#define L_WRITE		2

static udi_pio_trans_t area_list[] = {
	LABEL(L_READ),
	LOAD(R3, M_OFFSET), LOAD(R4, M_COUNT), IMM(R5, M_WORDS),
	LABEL(10),
	IN_AT(R0, R3), { UDI_PIO_STORE + UDI_PIO_MEM + R5, B4, R0 },
	ADDI(R3, 4), ADDI(R5, 4), ADDI(R4, 0xFFFF), SKIPZ(R4), BR(10),
	ENDI(DONE),

	/* Reading the next word waits until the one before is written. */
	LABEL(L_WRITE),
	LOAD(R3, M_OFFSET), LOAD(R4, M_COUNT), IMM(R5, M_WORDS),
	LABEL(11),
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R5, B4, R1 },
	IN_AT(R0, R3), XOR(R0, R1), SKIPZ(R0), OUT_AT(R1, R3),
	ADDI(R3, 4), ADDI(R5, 4), ADDI(R4, 0xFFFF), SKIPZ(R4), BR(11),
	ENDI(DONE)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

static const plat_dev_kind_t kind = {
	reg_list, NELEM(reg_list), REG_SIZE, NULL, 0, sizeof (mem_t)
};

/* ---- state ------------------------------------------------------------------- */

#define AREAS		3
/* The register set of each area. They are mapped from the last to the first. */
static const struct {
	udi_ubit8_t	regset;
	const char	*size;
} areas[AREAS] = {
	{ 3, "plat_reg3_size" }, { 2, "plat_reg2_size" }, { 1, "plat_reg1_size" }
};

/* the step that runs */
enum {
	IDLE, PROBE, GEOMETRY,		/* bind */
	COPY,				/* READ: one piece after the other */
	CHECK,				/* WRITE: look at all of it, */
	UNLOCK, PROGRAM, SETTLE, COMPARE, /* then these for each piece */
	ERASE, BLANK,			/* ERASE, and look at the page */
	LOCK				/* after a failure */
};

typedef struct {
	plat_dev_t	d;		/* first: plat_dev.h */
	gio_children_t	g;
	gio_child_t	child[1];
	udi_boolean_t	enumerated;
	udi_pio_handle_t area[AREAS];
	udi_ubit8_t	attr[4];
	udi_ubit32_t	size;		/* of the code flash */

	int		step;
	udi_boolean_t	late;		/* the timer runs */
	udi_ubit32_t	polls;
	udi_ubit32_t	where;		/* the request's area, */
	udi_ubit32_t	start, len;	/* and its bytes */
	udi_ubit32_t	pos;		/* the piece that begins here, in bytes */
	udi_ubit32_t	n;		/* bytes in it */
	udi_status_t	result;
	udi_ubit8_t	bytes[CHUNK * 4];
} rdata_t;

static void go_on(rdata_t *rd, int was, udi_ubit16_t result);
static void map_area(rdata_t *rd, udi_ubit32_t which);

/* ---- steps --------------------------------------------------------------------- */

/* A list for the controller */
static void
control(rdata_t *rd, int what, udi_index_t label)
{
	rd->step = what;
	rd->polls = 0;
	plat_dev_io(&rd->d, label);
}

static void
area_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	go_on(rd, rd->step, st == UDI_OK ? result : GONE);
}

/* A list for the memory. The control block belongs to plat_dev.c, which does not
 * use it now: neither its registers nor its timer are busy, and an unbind waits
 * for the request. */
static void
memory(rdata_t *rd, int what, udi_index_t label)
{
	mem_t *mem = rd->d.mem;

	rd->step = what;
	mem->offset = rd->start + rd->pos;
	mem->count = rd->n / 4;
	udi_pio_trans(area_done, UDI_GCB(rd->d.bus_cb), rd->area[rd->where], label,
		      NULL, mem);
}

static void
finish(rdata_t *rd, udi_status_t st)
{
	rd->step = IDLE;
	gio_children_done(&rd->g, st);
}

/* The controller may still allow to change something. */
static void
fail(rdata_t *rd, udi_status_t st)
{
	rd->result = st;
	control(rd, LOCK, L_LOCK);
}

/* The next piece. FALSE: there is none. */
static udi_boolean_t
next_piece(rdata_t *rd)
{
	udi_ubit32_t left;

	rd->pos += rd->n;
	left = rd->len - rd->pos;
	rd->n = left < CHUNK * 4 ? left : CHUNK * 4;
	return left != 0;
}

static udi_ubit32_t
get32(const udi_ubit8_t *p)
{
	return (udi_ubit32_t)p[0] | (udi_ubit32_t)p[1] << 8 |
	       (udi_ubit32_t)p[2] << 16 | (udi_ubit32_t)p[3] << 24;
}

/* The piece of the request's data into bytes[] */
static void
fetch(rdata_t *rd)
{
	udi_buf_read(rd->g.req->data_buf, rd->pos, rd->n, rd->bytes);
}

/* Read the first piece, or the next one, or end the request. */
static void
copy_next(rdata_t *rd)
{
	if (!next_piece(rd))
		finish(rd, UDI_OK);
	else if (rd->child[0].unbind != NULL)
		finish(rd, UDI_STAT_TERMINATED);
	else
		memory(rd, COPY, L_READ);
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((gio_child_chan_t *)gcb->context)->rdata;

	rd->g.req->data_buf = buf;
	copy_next(rd);
}

static void
copy(rdata_t *rd)
{
	const mem_t *mem = rd->d.mem;
	udi_ubit32_t i;

	for (i = 0; i < rd->n; i++)
		rd->bytes[i] = (udi_ubit8_t)(mem->word[i / 4] >> i % 4 * 8);
	udi_buf_write(copied, UDI_GCB(rd->g.req), rd->bytes, rd->n,
		      rd->g.req->data_buf, rd->pos, rd->n, rd->d.path);
}

/* Look at the next piece of what is to be written. After the last, write. */
static void
check_next(rdata_t *rd)
{
	if (next_piece(rd)) {
		memory(rd, CHECK, L_READ);
		return;
	}
	rd->pos = rd->n = 0;
	go_on(rd, COMPARE, DONE);
}

/* The words that were just read, as they should be: with other ones only, or
 * the same. */
static udi_boolean_t
fits(rdata_t *rd, udi_boolean_t same)
{
	const mem_t *mem = rd->d.mem;
	udi_ubit32_t i, want;

	fetch(rd);
	for (i = 0; i < rd->n / 4; i++) {
		want = get32(rd->bytes + 4 * i);
		if (same ? mem->word[i] != want : (want & ~mem->word[i]) != 0)
			return FALSE;
	}
	return TRUE;
}

static udi_boolean_t
blank(rdata_t *rd)
{
	const mem_t *mem = rd->d.mem;
	udi_ubit32_t i;

	for (i = 0; i < rd->n / 4; i++)
		if (mem->word[i] != 0xFFFFFFFFUL)
			return FALSE;
	return TRUE;
}

static void
bind_failed(rdata_t *rd, const char *problem)
{
	udi_debug_printf("nrf51nvmc: %s\n", problem);
	plat_dev_bound(&rd->d, UDI_STAT_CANNOT_BIND);
}

/* What follows when a step has ended. */
static void
go_on(rdata_t *rd, int was, udi_ubit16_t result)
{
	mem_t *mem = rd->d.mem;
	udi_ubit32_t i;

	if (was == GEOMETRY) {
		rd->step = IDLE;
		if (result != DONE || mem->word[F_CODEPAGESIZE] != NVM_GIO_PAGE ||
		    mem->word[F_CODESIZE] == 0 || mem->word[F_CODESIZE] > PAGES_MAX) {
			bind_failed(rd, "the factory's configuration makes no sense");
			return;
		}
		rd->size = mem->word[F_CODESIZE] * NVM_GIO_PAGE;
		map_area(rd, NVM_GIO_UICR);
		return;
	}
	if (was == LOCK) {
		finish(rd, rd->result);
		return;
	}
	if (result != DONE) {
		fail(rd, result == PENDING ? UDI_STAT_TIMEOUT : UDI_STAT_HW_PROBLEM);
		return;
	}
	switch (was) {
	case COPY:
		copy(rd);
		return;
	case CHECK:
		if (!fits(rd, FALSE))
			finish(rd, UDI_STAT_DATA_ERROR);
		else if (rd->child[0].unbind != NULL)
			finish(rd, UDI_STAT_TERMINATED);
		else
			check_next(rd);
		return;
	case COMPARE:
		if (rd->n != 0 && !fits(rd, TRUE)) {
			fail(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		if (!next_piece(rd)) {
			finish(rd, UDI_OK);
			return;
		}
		if (rd->child[0].unbind != NULL) {
			finish(rd, UDI_STAT_TERMINATED);
			return;
		}
		mem->mode = WRITE_ENABLE;
		control(rd, UNLOCK, L_MODE);
		return;
	case UNLOCK:
		fetch(rd);
		for (i = 0; i < rd->n / 4; i++)
			mem->word[i] = get32(rd->bytes + 4 * i);
		memory(rd, PROGRAM, L_WRITE);
		return;
	case PROGRAM:
		control(rd, SETTLE, L_WAIT);
		return;
	case SETTLE:
		memory(rd, COMPARE, L_READ);
		return;
	case BLANK:
		if (!blank(rd)) {
			fail(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		/* fall through */
	case ERASE:
		if (next_piece(rd))
			memory(rd, BLANK, L_READ);
		else
			finish(rd, UDI_OK);
		return;
	default:
		return;
	}
}

void
plat_dev_done(plat_dev_t *d, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = (rdata_t *)d;

	if (rd->late) {
		rd->late = FALSE;
		plat_dev_io(d, L_WAIT);
		return;
	}
	if (st != UDI_OK)
		result = GONE;
	if (rd->step == PROBE) {
		if (result == DONE)
			map_area(rd, NVM_GIO_FICR);
		else
			bind_failed(rd, "no controller, or it is busy");
		return;
	}
	if (result == PENDING && rd->polls < BUSY_MS) {
		rd->polls++;
		rd->late = TRUE;
		plat_dev_wait(d, 1);
		return;
	}
	go_on(rd, rd->step, result);
}

/* ---- requests ----------------------------------------------------------------------- */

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
	udi_ubit32_t start = params->offset_lo, area = params->offset_hi;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_ubit32_t size = area == NVM_GIO_CODE ? rd->size : INFO_SIZE;

	if (cb->op != UDI_GIO_OP_READ && cb->op != UDI_GIO_OP_WRITE &&
	    cb->op != NVM_GIO_OP_ERASE) {
		finish(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (area >= AREAS) {
		finish(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if ((cb->op == NVM_GIO_OP_ERASE && area != NVM_GIO_CODE) ||
	    (cb->op == UDI_GIO_OP_WRITE &&
	     (area == NVM_GIO_FICR ||
	      (area == NVM_GIO_UICR && start < NVM_GIO_CUSTOMER)))) {
		finish(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (cb->op == NVM_GIO_OP_ERASE)		/* len is what to compare then */
		len = len != 0 || start % NVM_GIO_PAGE != 0 ? 0 : NVM_GIO_PAGE;
	if (start % 4 != 0 || len % 4 != 0 || len == 0 || start >= size ||
	    len > size - start) {
		finish(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	rd->where = area;
	rd->start = start;
	rd->len = (udi_ubit32_t)len;
	rd->pos = rd->n = 0;
	switch (cb->op) {
	case UDI_GIO_OP_READ:
		copy_next(rd);
		return;
	case UDI_GIO_OP_WRITE:
		check_next(rd);
		return;
	default:
		((mem_t *)rd->d.mem)->offset = start;
		((mem_t *)rd->d.mem)->mode = ERASE_ENABLE;
		control(rd, ERASE, L_ERASE);
		return;
	}
}

/* ---- bind ------------------------------------------------------------------------- */

static void
area_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_failed(rd, "no registers");
		return;
	}
	rd->area[rd->where] = h;
	if (rd->where == NVM_GIO_FICR) {
		rd->start = rd->pos = 0;
		rd->n = CHUNK * 4;
		memory(rd, GEOMETRY, L_READ);
		return;
	}
	if (rd->where == NVM_GIO_UICR) {
		map_area(rd, NVM_GIO_CODE);
		return;
	}
	rd->g.size_lo = rd->size;
	rd->g.open = TRUE;
	plat_dev_bound(&rd->d, UDI_OK);
}

static void
got_area_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t size = rd->where == NVM_GIO_CODE ? rd->size : INFO_SIZE;

	(void)length;
	if (type != UDI_ATTR_UBIT32 || UDI_ATTR32_GET(rd->attr) < size) {
		bind_failed(rd, "a register set is missing or too small");
		return;
	}
	udi_pio_map(area_mapped, gcb, areas[rd->where].regset, 0, size, area_list,
		    NELEM(area_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER,
		    0, 0);
}

static void
map_area(rdata_t *rd, udi_ubit32_t which)
{
	rd->where = which;
	udi_instance_attr_get(got_area_size, UDI_GCB(rd->d.bus_cb), areas[which].size,
			      0, rd->attr, sizeof rd->attr);
}

const plat_dev_kind_t *
plat_dev_kind(plat_dev_t *d)
{
	(void)d;
	return &kind;
}

void
plat_dev_ready(plat_dev_t *d)
{
	rdata_t *rd = (rdata_t *)d;
	udi_ubit8_t i;

	for (i = 0; i < AREAS; i++)
		rd->area[i] = UDI_NULL_PIO_HANDLE;
	rd->g.child = rd->child;
	rd->g.n = 1;
	rd->g.only = GIO_CHILDREN_ANY;
	control(rd, PROBE, L_PROBE);
}

void
plat_dev_intr(plat_dev_t *d, udi_ubit16_t result)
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
	a = gio_children_string(a, "gio_type", NVM_GIO_TYPE);
	a = gio_children_string(a, "address_locator", "0");
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = 0;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit8_t i;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The child is gone by now, after the end of its last request. */
	rd->g.open = FALSE;
	for (i = 0; i < AREAS; i++) {
		udi_pio_unmap(rd->area[i]);
		rd->area[i] = UDI_NULL_PIO_HANDLE;
	}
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
