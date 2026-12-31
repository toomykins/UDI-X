/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_versatile_i2c/versatile_i2c.c -- UDI driver for the two-wire
 * serial port of Arm's Versatile, RealView and Versatile Express boards: a
 * register with a bit for each wire. A udi_gio provider with the shared I2C
 * operation (common/i2c/i2c_gio.h). See PROVENANCE.md. One region, strict C90.
 *
 * The driver makes START, the bits and STOP itself. Each of its transaction
 * lists does one step, a byte with its acknowledge at most. That takes 0.1 ms,
 * and other work gets its turn between two steps. A slave may hold SCL low for
 * longer than a list should wait. The list then ends, a timer runs, and the step
 * goes on where it was.
 *
 * Between two steps of a transfer SCL is low, and outside of one both wires are
 * released.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/platform/plat_dev.h"
#include "../common/gio/gio_children.h"
#include "../common/i2c/i2c_gio.h"

#define META_GIO	2
#define OPS_GIO		3

/* registers, 32 bits with two in use */
#define R_LINES		0x00	/* read: the wires as they are */
#define R_RELEASE	0x00	/* write 1: released, a resistor makes it high */
#define R_LOW		0x04	/* write 1: pulled low */
#define  SCL		0x01
#define  SDA		0x02
#define REG_SIZE	0x08

/*
 * Standard mode, 100 kHz: SCL is low for 4.7 us and high for 4 us at least, and
 * all other times are shorter. A register access comes on top.
 */
#define HALF		5	/* us */
#define STRETCH_POLLS	10	/* of 5 us in the list */
#define STRETCH_MS	35	/* and then of 1 ms. SMBus allows 25 ms in all */

#define XFER_MAX	1024

/* ---- PIO ------------------------------------------------------------------- */

typedef struct {
	udi_ubit32_t	shift;		/* nine bits to send, from bit 8 down */
	udi_ubit32_t	left;		/* of them */
	udi_ubit32_t	in;		/* bits sampled so far */
	udi_ubit32_t	data;		/* bits that nobody else may pull low */
} mem_t;
#define M_SHIFT		0
#define M_LEFT		4
#define M_IN		8
#define M_DATA		12

/* what a list returns */
#define DONE		0
#define STRETCHED	1	/* SCL is still low. Resume */
#define LOST		2	/* SDA is low although nobody here pulls it */
#define BROKEN		3	/* the register does not do as it is told */

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define R7	UDI_PIO_R7
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define DEC(r)		{ UDI_PIO_ADD_IMM + (r), B4, 0xFFFF }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define LINES(r)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, R_LINES }
#define RELEASE(bits)	IMM(R1, bits), { UDI_PIO_OUT + UDI_PIO_DIRECT + R1, B4, R_RELEASE }
#define PULL(bits)	IMM(R1, bits), { UDI_PIO_OUT + UDI_PIO_DIRECT + R1, B4, R_LOW }
/* CPU register <- memory, memory <- CPU register. R6 is the address. */
#define LOAD(r, at)	IMM(R6, at), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(at, r)	IMM(R6, at), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }

/* Release SCL and wait until it is high. After too long go to a label. Uses
 * R0 to R2, and the labels n and n + 1. */
#define CLOCK_HIGH(n, late) \
	RELEASE(SCL), IMM(R2, STRETCH_POLLS), \
	LABEL(n), \
	LINES(R0), ANDI(R0, SCL), SKIPZ(R0), BR((n) + 1), \
	DELAY(HALF), DEC(R2), SKIPZ(R2), BR(n), \
	BR(late), \
	LABEL((n) + 1)

#define L_START		1	/* can be repeated as a whole */
#define L_BITS		2
#define L_RESUME	3	/* L_BITS, where SCL was released */
#define L_STOP		4	/* can be repeated as a whole */
#define L_CLEAR		5	/* get SDA back from a slave */
#define L_PROBE		6
#define L_RELEASE	7

static udi_pio_trans_t reg_list[] = {
	LABEL(L_START),
	RELEASE(SDA), DELAY(HALF),
	CLOCK_HIGH(10, 40),
	DELAY(HALF),
	LINES(R0), ANDI(R0, SDA), SKIPNZ(R0), ENDI(LOST),
	PULL(SDA), DELAY(HALF),
	PULL(SCL),
	ENDI(DONE),

	/* R4: the bits to send, R5: how many, R7: those received */
	LABEL(L_BITS),
	LOAD(R4, M_SHIFT), LOAD(R5, M_LEFT), LOAD(R7, M_IN),
	LABEL(20),
	MOV(R0, R4), ANDI(R0, 0x100),
	SKIPNZ(R0), BR(21),
	RELEASE(SDA), BR(22),
	LABEL(21),
	PULL(SDA),
	LABEL(22),
	DELAY(HALF),
	CLOCK_HIGH(23, 41),
	LABEL(26),
	DELAY(HALF),
	LINES(R0), ANDI(R0, SDA),
	{ UDI_PIO_SHIFT_LEFT + R7, B4, 1 },
	SKIPZ(R0), { UDI_PIO_OR_IMM + R7, B4, 1 },
	SKIPZ(R0), BR(25),			/* it is high */
	/* Low. Is it a bit that should be high? */
	LOAD(R0, M_DATA), { UDI_PIO_AND + R0, B4, R4 }, ANDI(R0, 0x100),
	SKIPZ(R0), ENDI(LOST),			/* both wires are released */
	LABEL(25),
	PULL(SCL),
	{ UDI_PIO_SHIFT_LEFT + R4, B4, 1 },
	LOAD(R0, M_DATA), { UDI_PIO_SHIFT_LEFT + R0, B4, 1 }, STORE(M_DATA, R0),
	DEC(R5), SKIPZ(R5), BR(20),
	STORE(M_IN, R7),
	ENDI(DONE),

	LABEL(L_RESUME),
	LOAD(R4, M_SHIFT), LOAD(R5, M_LEFT), LOAD(R7, M_IN),
	LINES(R0), ANDI(R0, SCL), SKIPNZ(R0), ENDI(STRETCHED),
	BR(26),

	LABEL(L_STOP),
	PULL(SDA), DELAY(HALF),
	CLOCK_HIGH(30, 40),
	DELAY(HALF),
	RELEASE(SDA), DELAY(HALF),
	LINES(R0), ANDI(R0, SDA), SKIPNZ(R0), ENDI(LOST),
	ENDI(DONE),

	/* A slave that was interrupted in a byte goes on with the next clocks,
	 * and lets go of SDA at the ninth at the latest. */
	LABEL(L_CLEAR),
	RELEASE(SDA), IMM(R5, 9),
	LABEL(32),
	PULL(SCL), DELAY(HALF),
	CLOCK_HIGH(33, 40),
	DELAY(HALF),
	LINES(R0), ANDI(R0, SDA), SKIPZ(R0), BR(35),
	DEC(R5), SKIPZ(R5), BR(32),
	ENDI(LOST),
	LABEL(35),
	PULL(SCL), DELAY(HALF),			/* L_STOP is next */
	ENDI(DONE),

	/* A clock alone means nothing to a slave. */
	LABEL(L_PROBE),
	RELEASE(SCL | SDA), DELAY(HALF),
	PULL(SCL), DELAY(HALF),
	LINES(R0), ANDI(R0, SCL), SKIPZ(R0), ENDI(BROKEN),
	CLOCK_HIGH(37, 39),
	DELAY(HALF),
	ENDI(DONE),
	LABEL(39),
	ENDI(BROKEN),

	LABEL(L_RELEASE),
	RELEASE(SCL | SDA),
	ENDI(DONE),

	LABEL(41),
	STORE(M_SHIFT, R4), STORE(M_LEFT, R5), STORE(M_IN, R7),
	LABEL(40),
	ENDI(STRETCHED)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

static const plat_dev_kind_t kind = {
	reg_list, NELEM(reg_list), REG_SIZE, NULL, 0, sizeof (mem_t)
};

/* ---- state ------------------------------------------------------------------- */

/* the step that runs */
enum { IDLE, PROBE, START, ADDRESS, SEND, RECEIVE, STOP, CLEAR, CLEAR_STOP, GIVE_UP };

typedef struct {
	plat_dev_t	d;		/* first: plat_dev.h */
	gio_children_t	g;
	gio_child_t	child[1];
	udi_boolean_t	enumerated;

	int		step;
	udi_index_t	label;		/* to repeat or resume it with */
	udi_boolean_t	late;		/* the timer runs, SCL was low */
	udi_ubit32_t	polls;
	udi_boolean_t	cleared;	/* for this request */

	udi_ubit32_t	address;	/* with the read bit */
	udi_boolean_t	counted;
	udi_ubit32_t	n_out, n_in;	/* n_in: what is known of it so far */
	udi_ubit32_t	pos;
	udi_boolean_t	last;		/* the byte on its way in */
	udi_status_t	result;
	udi_ubit8_t	bytes[XFER_MAX];
} rdata_t;

/* ---- steps --------------------------------------------------------------------- */

static void
step(rdata_t *rd, int what, udi_index_t label)
{
	rd->step = what;
	rd->label = label;
	rd->polls = 0;
	plat_dev_io(&rd->d, label);
}

/* Eight bits and the ninth: 1 leaves the acknowledge to the other side. */
static void
bits(rdata_t *rd, int what, udi_ubit32_t byte, udi_ubit32_t ninth, udi_ubit32_t data)
{
	mem_t *mem = rd->d.mem;

	mem->shift = byte << 1 | ninth;
	mem->left = 9;
	mem->in = 0;
	mem->data = data;
	step(rd, what, L_BITS);
}

static void
send(rdata_t *rd, int what, udi_ubit32_t byte)
{
	bits(rd, what, byte, 1, 0x1FE);
}

/* Acknowledge all bytes but the last, so that the slave lets go of SDA. */
static void
receive(rdata_t *rd)
{
	rd->last = rd->n_in - rd->pos == 1;
	bits(rd, RECEIVE, 0xFF, rd->last, 0);
}

static void
start(rdata_t *rd, udi_ubit32_t read)
{
	rd->address = (rd->address & ~1UL) | read;
	rd->pos = 0;
	step(rd, START, L_START);
}

static void
stop(rdata_t *rd, udi_status_t st)
{
	rd->result = st;
	step(rd, STOP, L_STOP);
}

static void
finish(rdata_t *rd, udi_status_t st)
{
	rd->step = IDLE;
	if (st == UDI_OK && rd->g.req->data_buf != NULL)
		gio_children_reply(&rd->g, rd->bytes, rd->n_out + rd->n_in, rd->d.path);
	else
		gio_children_done(&rd->g, st);
}

/* The byte is out and was acknowledged. */
static void
sent(rdata_t *rd)
{
	if (rd->step == ADDRESS && (rd->address & 1)) {
		receive(rd);
		return;
	}
	if (rd->step == SEND)
		rd->pos++;
	if (rd->pos < rd->n_out)
		send(rd, SEND, rd->bytes[rd->pos]);
	else if (rd->n_in != 0)
		start(rd, 1);
	else
		stop(rd, UDI_OK);
}

static void
received(rdata_t *rd, udi_ubit32_t byte)
{
	rd->bytes[rd->n_out + rd->pos] = (udi_ubit8_t)byte;
	if (rd->counted && rd->pos == 0) {
		if (byte == 0 || byte > I2C_GIO_BLOCK_MAX) {
			/* The slave has the acknowledge and sends another. */
			rd->result = UDI_STAT_DATA_ERROR;
			rd->n_in = 2;
		} else {
			rd->n_in = 1 + byte;
		}
	}
	rd->pos++;
	if (rd->pos == rd->n_in)
		stop(rd, rd->result);
	else
		receive(rd);
}

/* SCL is low for too long, or was. */
static udi_boolean_t
stretched(rdata_t *rd)
{
	if (rd->polls == STRETCH_MS)
		return FALSE;
	rd->polls++;
	rd->late = TRUE;
	plat_dev_wait(&rd->d, 1);
	return TRUE;
}

static void
bind_done(rdata_t *rd, udi_boolean_t good)
{
	rd->step = IDLE;
	rd->g.open = good;
	if (!good)
		udi_debug_printf("udi_versatile_i2c: SCL does not follow its register\n");
	plat_dev_bound(&rd->d, good ? UDI_OK : UDI_STAT_CANNOT_BIND);
}

void
plat_dev_done(plat_dev_t *d, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = (rdata_t *)d;
	const mem_t *mem = d->mem;

	if (rd->late) {
		rd->late = FALSE;
		plat_dev_io(d, rd->label == L_BITS ? L_RESUME : rd->label);
		return;
	}
	if (rd->step == PROBE) {
		bind_done(rd, st == UDI_OK && result == DONE);
		return;
	}
	if (st != UDI_OK) {
		finish(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (result == STRETCHED) {
		if (stretched(rd))
			return;
		/* A STOP is impossible. This side may still pull SDA. */
		udi_debug_printf("udi_versatile_i2c: SCL is stuck low\n");
		rd->result = UDI_STAT_TIMEOUT;
		step(rd, GIVE_UP, L_RELEASE);
		return;
	}
	if (result == LOST) {
		/* Not at a repeated START, which goes on with a transfer. */
		if (rd->step == START && !rd->cleared &&
		    (rd->n_out == 0 || !(rd->address & 1))) {
			rd->cleared = TRUE;
			step(rd, CLEAR, L_CLEAR);
		} else if (rd->step == ADDRESS || rd->step == SEND) {
			finish(rd, UDI_STAT_ABORTED);
		} else {
			finish(rd, UDI_STAT_HW_PROBLEM);
		}
		return;
	}
	switch (rd->step) {
	case START:
		send(rd, ADDRESS, rd->address);
		break;
	case ADDRESS:
	case SEND:
		if (mem->in & 1)
			stop(rd, UDI_STAT_NOT_RESPONDING);
		else
			sent(rd);
		break;
	case RECEIVE:
		received(rd, mem->in >> 1 & 0xFF);
		break;
	case CLEAR:
		step(rd, CLEAR_STOP, L_STOP);
		break;
	case CLEAR_STOP:
		start(rd, rd->address & 1);
		break;
	default:			/* STOP, GIVE_UP */
		finish(rd, rd->result);
	}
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
	udi_ubit32_t lo = params->offset_lo;
	udi_size_t size = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;

	if (cb->op != I2C_GIO_OP_XFER) {
		gio_children_done(&rd->g, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	rd->counted = (lo & I2C_GIO_COUNTED) != 0;
	if ((lo & ~(I2C_GIO_ADDR | I2C_GIO_COUNTED)) != 0 || size > XFER_MAX ||
	    params->offset_hi > size ||
	    (rd->counted && size - params->offset_hi != 1 + I2C_GIO_BLOCK_MAX)) {
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	rd->n_out = params->offset_hi;
	rd->n_in = (udi_ubit32_t)size - rd->n_out;
	if (rd->n_out != 0)
		udi_buf_read(cb->data_buf, 0, rd->n_out, rd->bytes);
	rd->address = (lo & I2C_GIO_ADDR) << 1;
	rd->result = UDI_OK;
	rd->cleared = FALSE;
	start(rd, rd->n_out == 0 && rd->n_in != 0);
}

/* ---- bind ------------------------------------------------------------------------- */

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

	rd->g.child = rd->child;
	rd->g.n = 1;
	rd->g.size_lo = XFER_MAX;
	rd->g.only = GIO_CHILDREN_ANY;
	step(rd, PROBE, L_PROBE);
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
	a = gio_children_string(a, "gio_type", I2C_GIO_TYPE);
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
	/* The child is gone by now, after the end of its last transfer. */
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
