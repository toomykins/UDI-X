/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_stellaris_i2c/stellaris_i2c.c -- UDI driver for the I2C master of
 * the Stellaris LM3S microcontrollers. A udi_gio provider with the shared I2C
 * operation (common/i2c/i2c_gio.h). See PROVENANCE.md. One region, strict C90.
 *
 * The controller moves one byte at a time, if told so together with START and
 * the address before it or STOP after it, and then raises an interrupt. So a
 * transfer is a row of commands. A command has ended when its register access
 * has completed and its interrupt has come, or when a timer looks and the
 * controller is no longer busy.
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
#define CB_TIMER	5

/* registers, 32 bits */
#define R_MSA		0x00	/* the address byte */
#define R_MCS		0x04
#define  MCS_BUSY	0x01	/* read. The other bits mean nothing with it */
#define  MCS_ERROR	0x02
#define  MCS_ARBLST	0x10	/* the data sheet does not say that ERROR comes with it */
#define  MCS_FAILED	(MCS_ERROR | MCS_ARBLST)
#define  MCS_BUSBSY	0x40	/* between START and STOP, of anybody */
#define  MCS_BITS	7
#define  MCS_RUN	0x01	/* write */
#define  MCS_START	0x02
#define  MCS_STOP	0x04
#define  MCS_ACK	0x08	/* the byte received, for there will be another */
#define R_MDR		0x08	/* reading it has side effects */
#define R_MTPR		0x0C	/* SCL period = 20 * (MTPR + 1) clocks */
#define  MTPR_MAX	0x7F
#define R_MIMR		0x10
#define R_MMIS		0x18
#define R_MICR		0x1C
#define R_MCR		0x20
#define  MCR_MFE	0x10	/* the master is on */
#define  MCR_BITS	0x31
#define REG_SIZE	0x24

#define SCL_HZ		100000UL
#define CLOCK_MAX	50000000UL	/* of the family, Hz */

#define XFER_MAX	1024
#define LOOK_MS		1	/* a byte takes 0.1 ms */
#define STUCK_LOOKS	35	/* as long as SMBus lets a slave hold SCL, and more */

/* ---- PIO ------------------------------------------------------------------- */

typedef struct {
	udi_ubit32_t	msa, mdr, mcs;	/* L_COMMAND */
	udi_ubit32_t	receive;	/* L_LOOK: take the byte */
	udi_ubit32_t	period;		/* L_SETUP */
	udi_ubit32_t	status;		/* out: MCS */
} mem_t;
#define M_MSA		0
#define M_MDR		4
#define M_MCS		8
#define M_RECEIVE	12
#define M_PERIOD	16
#define M_STATUS	20

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define DEC(r)		{ UDI_PIO_ADD_IMM + (r), B4, 0xFFFF }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUTI(reg, v)	IMM(R3, v), OUT(R3, reg)
/* CPU register <- memory, memory <- CPU register. R6 is the address. */
#define LOAD(r, at)	IMM(R6, at), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(at, r)	IMM(R6, at), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }

#define L_COMMAND	1
#define L_LOOK		2
#define L_STOP		3	/* and wait for its end. STILL: it does not come */
#define L_SETUP		4	/* reset the master. ABSENT: there is none */
#define L_OFF		5
#define STILL		1
#define ABSENT		1

/* STOP takes less than a period of SCL. Labels n and n + 1. */
#define STOP_BUS(n) \
	OUTI(R_MCS, MCS_STOP), IMM(R2, 10), \
	LABEL(n), \
	DELAY(5), \
	IN(R0, R_MCS), ANDI(R0, MCS_BUSBSY), SKIPNZ(R0), BR((n) + 1), \
	DEC(R2), SKIPZ(R2), BR(n), \
	ENDI(STILL), \
	LABEL((n) + 1)

static udi_pio_trans_t reg_list[] = {
	LABEL(L_COMMAND),
	OUTI(R_MICR, 1),
	LOAD(R0, M_MSA), OUT(R0, R_MSA),
	LOAD(R0, M_MDR), OUT(R0, R_MDR),
	LOAD(R0, M_MCS), OUT(R0, R_MCS),
	ENDI(0),

	LABEL(L_LOOK),
	IN(R0, R_MCS), STORE(M_STATUS, R0),
	MOV(R1, R0), SHR(R1, MCS_BITS), SKIPZ(R1), ENDI(ABSENT),
	ANDI(R0, MCS_BUSY | MCS_FAILED), SKIPZ(R0), ENDI(0),
	LOAD(R1, M_RECEIVE), SKIPNZ(R1), ENDI(0),
	IN(R0, R_MDR), STORE(M_MDR, R0),
	ENDI(0),

	LABEL(L_STOP),
	STOP_BUS(10),
	ENDI(0),

	/* There is no identification. Whoever used the master before may have
	 * left the bus without STOP. */
	LABEL(L_SETUP),
	IN(R0, R_MCR), MOV(R1, R0), ANDI(R0, MCR_BITS),
	{ UDI_PIO_XOR + R0, B4, R1 }, SKIPZ(R0), ENDI(ABSENT),
	OUTI(R_MCR, 0),
	LOAD(R1, M_PERIOD), OUT(R1, R_MTPR), IN(R0, R_MTPR),
	{ UDI_PIO_XOR + R0, B4, R1 }, SKIPZ(R0), ENDI(ABSENT),
	OUTI(R_MCR, MCR_MFE),
	IN(R0, R_MCS), ANDI(R0, MCS_BUSBSY), SKIPNZ(R0), BR(14),
	STOP_BUS(12),
	LABEL(14),
	OUTI(R_MICR, 1), OUTI(R_MIMR, 1),
	ENDI(0),

	LABEL(L_OFF),
	OUTI(R_MIMR, 0), OUTI(R_MICR, 1), OUTI(R_MCR, 0),
	ENDI(0)
};

/* Interrupt preprocessing: clear the only interrupt there is. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_MMIS), DEC(R0),			/* exactly 1 */
	SKIPZ(R0), BR(9),
	OUTI(R_MICR, 1), IN(R0, R_MMIS),
	ENDI(1),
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

/* the list that runs */
enum { NOTHING, SETUP, COMMAND, LOOK, STOPPING, RESET, OFF };

typedef struct {
	plat_dev_t	d;		/* first: plat_dev.h */
	gio_children_t	g;
	gio_child_t	child[1];
	udi_boolean_t	enumerated;
	udi_cb_t	*timer_gcb;
	udi_boolean_t	timer_on;
	udi_mgmt_cb_t	*unbind;	/* waits for OFF */

	int		io;
	udi_boolean_t	waiting;	/* a command is under way */
	udi_boolean_t	due;		/* its interrupt or the timer has come */
	udi_ubit32_t	looks;		/* of the timer, at this command */

	udi_ubit32_t	address;	/* with the read bit */
	udi_boolean_t	counted;
	udi_ubit32_t	n_out, n_in;	/* n_in: what is known of it so far */
	udi_ubit32_t	pos;		/* bytes of data_buf that have moved */
	udi_status_t	result;
	udi_ubit8_t	bytes[XFER_MAX];
} rdata_t;

static void
io(rdata_t *rd, int what, udi_index_t label)
{
	rd->io = what;
	plat_dev_io(&rd->d, label);
}

/* ---- the timer ----------------------------------------------------------------- */

static void
look(rdata_t *rd)
{
	if (!rd->waiting || !rd->due || rd->io != NOTHING)
		return;
	rd->due = FALSE;
	io(rd, LOOK, L_LOOK);
}

static void
expired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	rd->looks++;
	rd->due = TRUE;
	look(rd);
}

static void
start_timer(rdata_t *rd)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = LOOK_MS * 1000000UL;
	rd->timer_on = TRUE;
	udi_timer_start(expired, rd->timer_gcb, t);
}

static void
stop_timer(rdata_t *rd)
{
	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = FALSE;
}

/* ---- a transfer ------------------------------------------------------------------ */

static void
finish(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK)
		gio_children_reply(&rd->g, rd->bytes, rd->n_out + rd->n_in, rd->d.path);
	else
		gio_children_done(&rd->g, st);
}

/* Move byte rd->pos, with what has to come before and after it. */
static void
command(rdata_t *rd)
{
	mem_t *mem = rd->d.mem;
	udi_boolean_t in = rd->pos >= rd->n_out;
	udi_ubit32_t what = MCS_RUN;

	if (rd->pos == 0 || rd->pos == rd->n_out)
		what |= MCS_START;
	if (rd->pos + 1 == rd->n_out + rd->n_in)
		what |= MCS_STOP;
	else if (in)
		what |= MCS_ACK;
	mem->msa = rd->address | (in ? 1 : 0);
	mem->mdr = in ? 0 : rd->bytes[rd->pos];
	mem->mcs = what;
	mem->receive = in;
	rd->waiting = TRUE;
	rd->due = FALSE;
	rd->looks = 0;
	io(rd, COMMAND, L_COMMAND);
}

static void
received(rdata_t *rd, udi_ubit32_t byte)
{
	rd->bytes[rd->pos] = (udi_ubit8_t)byte;
	if (!rd->counted || rd->pos != rd->n_out)
		return;
	if (byte == 0 || byte > I2C_GIO_BLOCK_MAX) {
		/* The slave has the acknowledge and sends another. */
		rd->result = UDI_STAT_DATA_ERROR;
		rd->n_in = 2;
	} else
		rd->n_in = 1 + byte;
}

static void
looked(rdata_t *rd, udi_boolean_t good)
{
	const mem_t *mem = rd->d.mem;
	udi_ubit32_t status = mem->status;

	if (good && (status & MCS_BUSY) && rd->looks < STUCK_LOOKS) {
		if (!rd->timer_on)
			start_timer(rd);
		look(rd);
		return;
	}
	rd->waiting = FALSE;
	stop_timer(rd);
	if (!good) {
		finish(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (status & MCS_BUSY) {
		udi_debug_printf("udi_stellaris_i2c: the bus is stuck\n");
		rd->result = UDI_STAT_TIMEOUT;
		io(rd, RESET, L_SETUP);
		return;
	}
	if (status & MCS_FAILED) {
		/* Without a slave QEMU calls the arbitration lost, but nobody
		 * else has the bus then. */
		rd->result = (status & MCS_ARBLST) && (status & MCS_BUSBSY) ?
			     UDI_STAT_ABORTED : UDI_STAT_NOT_RESPONDING;
		if ((status & MCS_BUSBSY) && !(status & MCS_ARBLST))
			io(rd, STOPPING, L_STOP);
		else
			finish(rd, rd->result);
		return;
	}
	if (rd->pos >= rd->n_out)
		received(rd, mem->mdr & 0xFF);
	rd->pos++;
	if (rd->pos < rd->n_out + rd->n_in)
		command(rd);
	else
		finish(rd, rd->result);
}

static void
bind_done(rdata_t *rd, udi_boolean_t good)
{
	rd->g.open = good;
	if (!good)
		udi_debug_printf("udi_stellaris_i2c: no controller here\n");
	plat_dev_bound(&rd->d, good ? UDI_OK : UDI_STAT_CANNOT_BIND);
}

void
plat_dev_done(plat_dev_t *d, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = (rdata_t *)d;
	int was = rd->io;

	rd->io = NOTHING;
	switch (was) {
	case SETUP:
		bind_done(rd, st == UDI_OK && result == 0);
		return;
	case COMMAND:
		if (st != UDI_OK) {
			rd->waiting = FALSE;
			finish(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		start_timer(rd);
		look(rd);
		return;
	case LOOK:
		looked(rd, st == UDI_OK && result == 0);
		return;
	case STOPPING:
		if (st != UDI_OK || result != 0) {
			io(rd, RESET, L_SETUP);
			return;
		}
		finish(rd, rd->result);
		return;
	case RESET:
		finish(rd, rd->result);
		return;
	default:			/* OFF */
		plat_dev_release(d, rd->unbind);
	}
}

void
plat_dev_intr(plat_dev_t *d, udi_ubit16_t result)
{
	rdata_t *rd = (rdata_t *)d;

	(void)result;
	rd->due = TRUE;
	look(rd);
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
	if (size == 0) {		/* no address without a byte after it */
		gio_children_done(&rd->g, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	rd->n_out = params->offset_hi;
	rd->n_in = (udi_ubit32_t)size - rd->n_out;
	if (rd->n_out != 0)
		udi_buf_read(cb->data_buf, 0, rd->n_out, rd->bytes);
	rd->address = (lo & I2C_GIO_ADDR) << 1;
	rd->pos = 0;
	rd->result = UDI_OK;
	command(rd);
}

/* ---- bind ------------------------------------------------------------------------- */

const plat_dev_kind_t *
plat_dev_kind(plat_dev_t *d)
{
	return d->n_irq == 0 ? NULL : &kind;
}

static void
got_timer(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	mem_t *mem = rd->d.mem;
	udi_ubit32_t clock = rd->d.clock, period;

	new_cb->context = rd;
	rd->timer_gcb = new_cb;
	if (clock == 0 || clock > CLOCK_MAX)
		clock = CLOCK_MAX;
	period = (clock + 20 * SCL_HZ - 1) / (20 * SCL_HZ) - 1;
	mem->period = period == 0 ? 1 : period > MTPR_MAX ? MTPR_MAX : period;
	io(rd, SETUP, L_SETUP);
}

void
plat_dev_ready(plat_dev_t *d)
{
	rdata_t *rd = (rdata_t *)d;

	rd->g.child = rd->child;
	rd->g.n = 1;
	rd->g.size_lo = XFER_MAX;
	rd->g.only = GIO_CHILDREN_ANY;
	udi_cb_alloc(got_timer, UDI_GCB(d->bus_cb), CB_TIMER, UDI_NULL_CHANNEL);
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
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	rd->timer_gcb = NULL;
	if (!rd->g.open) {
		plat_dev_release(&rd->d, cb);
		return;
	}
	/* The child is gone by now, after the end of its last transfer. */
	rd->g.open = FALSE;
	rd->unbind = cb;
	io(rd, OFF, L_OFF);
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
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_TIMER, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
