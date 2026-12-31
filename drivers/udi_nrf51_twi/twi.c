/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_nrf51_twi/twi.c -- UDI driver for the two-wire interface (TWI) of
 * Nordic's nRF51, an I2C master. A udi_gio provider with the shared I2C
 * operation (common/i2c/i2c_gio.h). See PROVENANCE.md. One region, strict C90.
 *
 * The interface sends or receives a byte at a time and holds SCL low until the
 * driver goes on, so nothing is lost if that takes long. Each transaction
 * starts one step and waits for it, for 0.3 ms at most. A slave that holds SCL
 * low for longer is waited for with a timer.
 *
 * The end of a read has to be known before its last byte: a shortcut in the
 * hardware makes the byte boundary (BB) after each byte cause SUSPEND, or for
 * the last one STOP, with the acknowledge that belongs to it.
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

/* registers, 32 bits. A task runs when 1 is written to it, and an event is 1
 * once it has happened, until 0 is written to it. */
#define STARTRX		0x000
#define STARTTX		0x008
#define STOP		0x014
#define RESUME		0x020
#define STOPPED		0x104
#define RXDREADY	0x108
#define TXDSENT		0x11C		/* and acknowledged, or not: ERROR */
#define ERROR		0x124
#define SHORTS		0x200
#define  BB_SUSPEND	0x01
#define  BB_STOP	0x02
#define INTENCLR	0x308
#define  INT_ALL	0x4286
#define ERRORSRC	0x4C4		/* write 1 to clear */
#define  ERR_NACK	0x06		/* of the address or a byte */
#define  ERR_ALL	0x07
#define ENABLE		0x500
#define  ENABLED	5
#define PSELSCL		0x508		/* pin numbers. Only change while it is off */
#define PSELSDA		0x50C
#define  PINS		32		/* above: not connected */
#define RXD		0x518
#define TXD		0x51C
#define FREQUENCY	0x524
#define  KHZ100		0x0198		/* and 16 zeroes */
#define ADDRESS		0x588
#define REG_SIZE	0x58C

/* A byte takes 90 us, and with START and the address 190 us. */
#define POLLS		30		/* of 10 us in a list */
#define STRETCH_MS	35		/* and then of 1 ms. SMBus allows 25 ms in all */

#define XFER_MAX	1024

/* ---- PIO ------------------------------------------------------------------- */

typedef struct {
	udi_ubit32_t	op;		/* which step */
	udi_ubit32_t	event;		/* register of the event waited for */
	udi_ubit32_t	address;
	udi_ubit32_t	byte;		/* to send, or received. ABORT: this is a read */
	udi_ubit32_t	shorts;
	udi_ubit32_t	error;		/* from ERRORSRC */
	udi_ubit32_t	set_pins;	/* PROBE: write these two first */
	udi_ubit32_t	scl, sda;
} mem_t;
#define M_OP		0
#define M_EVENT		4
#define M_ADDRESS	8
#define M_BYTE		12
#define M_SHORTS	16
#define M_ERROR		20
#define M_SET_PINS	24
#define M_SCL		28
#define M_SDA		32

/* what a list returns */
#define DONE		0
#define PENDING		1	/* not yet. WAIT again */
#define FAILED		2	/* ERROR */
#define GONE		3	/* the registers do not answer */

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R6	UDI_PIO_R6
#define R7	UDI_PIO_R7
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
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
#define OUTI(reg, v)	IMM(R3, v), OUT(R3, reg)
/* CPU register <- memory, memory <- CPU register. R6 is the address. */
#define LOAD(r, at)	IMM(R6, at), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(at, r)	IMM(R6, at), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
/* Go on at WAIT for this event. */
#define WAIT_FOR(ev)	IMM(R7, ev), STORE(M_EVENT, R7), BR(L_WAIT)
/* If the last transfer was given up, something may be left of it. */
#define CLEAR		OUTI(ERRORSRC, ERR_ALL), OUTI(ERROR, 0), OUTI(STOPPED, 0), \
			OUTI(TXDSENT, 0), OUTI(RXDREADY, 0)

/* The steps. Only the first labels can be the start of a transaction, so all
 * start at the same one, which finds the others. */
#define L_RUN		1
#define L_PROBE		11
#define L_OFF		12
#define L_SEND_START	13	/* START, the address and a byte */
#define L_SEND		14
#define L_RECV_START	15	/* START, the address, then a byte comes */
#define L_RECV		16	/* the next one */
#define L_TAKE		17	/* read the byte that has come */
#define L_STOP		18
#define L_ABORT		19	/* read the error and STOP */
#define L_LAST		20	/* the hardware has its STOP already */
#define L_RESET		21
#define L_WAIT		22
#define NEXT(n)		ADDI(R0, 0xFFFF), SKIPNZ(R0), BR(n)

static udi_pio_trans_t reg_list[] = {
	LABEL(L_RUN),
	LOAD(R0, M_OP), ADDI(R0, 0x10000 - 10),
	NEXT(L_PROBE), NEXT(L_OFF), NEXT(L_SEND_START), NEXT(L_SEND),
	NEXT(L_RECV_START), NEXT(L_RECV), NEXT(L_TAKE), NEXT(L_STOP),
	NEXT(L_ABORT), NEXT(L_LAST), NEXT(L_RESET),
	BR(L_WAIT),

	/* SPI and a slave interface share these registers. ENABLE says which of
	 * them is on, in three bits, and turning it off covers all. */
	LABEL(L_PROBE),
	IN(R0, ENABLE), SHR(R0, 3), SKIPZ(R0), ENDI(GONE),
	OUTI(ENABLE, 0), OUTI(INTENCLR, INT_ALL), OUTI(SHORTS, 0),
	LOAD(R0, M_SET_PINS), SKIPNZ(R0), BR(40),
	LOAD(R0, M_SCL), OUT(R0, PSELSCL),
	LOAD(R0, M_SDA), OUT(R0, PSELSDA),
	LABEL(40),
	IN(R0, PSELSCL), STORE(M_SCL, R0),
	IN(R0, PSELSDA), STORE(M_SDA, R0),
	IMM(R0, KHZ100), SHL(R0, 16), OUT(R0, FREQUENCY),
	IN(R1, FREQUENCY), { UDI_PIO_XOR + R1, B4, R0 }, SKIPZ(R1), ENDI(GONE),
	ENDI(DONE),

	LABEL(L_OFF),
	OUTI(ENABLE, 0),
	ENDI(DONE),

	LABEL(L_RESET),
	OUTI(SHORTS, 0), OUTI(ENABLE, 0), CLEAR, OUTI(ENABLE, ENABLED),
	ENDI(DONE),

	LABEL(L_SEND_START),
	OUTI(SHORTS, 0), CLEAR,
	LOAD(R0, M_ADDRESS), OUT(R0, ADDRESS),
	OUTI(STARTTX, 1),
	LOAD(R0, M_BYTE), OUT(R0, TXD),
	WAIT_FOR(TXDSENT),

	LABEL(L_SEND),
	OUTI(TXDSENT, 0),
	LOAD(R0, M_BYTE), OUT(R0, TXD),
	WAIT_FOR(TXDSENT),

	LABEL(L_RECV_START),
	CLEAR,
	LOAD(R0, M_SHORTS), OUT(R0, SHORTS),
	LOAD(R0, M_ADDRESS), OUT(R0, ADDRESS),
	OUTI(STARTRX, 1),
	WAIT_FOR(RXDREADY),

	LABEL(L_RECV),
	LOAD(R0, M_SHORTS), OUT(R0, SHORTS),
	OUTI(RESUME, 1),
	WAIT_FOR(RXDREADY),

	LABEL(L_TAKE),
	OUTI(RXDREADY, 0),
	IN(R0, RXD), STORE(M_BYTE, R0),
	ENDI(DONE),

	LABEL(L_STOP),
	OUTI(STOP, 1),
	WAIT_FOR(STOPPED),

	/* It may be suspended. A byte that has come, if this was a read, would
	 * be in the way of the next one. */
	LABEL(L_ABORT),
	IN(R0, ERRORSRC), STORE(M_ERROR, R0),
	LOAD(R0, M_BYTE), SKIPNZ(R0), BR(42),
	IN(R0, RXDREADY), SKIPNZ(R0), BR(42),
	IN(R0, RXD),
	LABEL(42),
	OUTI(ERRORSRC, ERR_ALL), OUTI(ERROR, 0), OUTI(SHORTS, 0),
	OUTI(RESUME, 1), OUTI(STOP, 1),
	WAIT_FOR(STOPPED),

	LABEL(L_LAST),
	WAIT_FOR(STOPPED),

	/* An error is there when the event is, or comes alone. */
	LABEL(L_WAIT),
	LOAD(R7, M_EVENT), IMM(R2, POLLS),
	LABEL(41),
	IN_AT(R1, R7),
	IN(R0, ERROR), SKIPNNEG(R0), ENDI(GONE),
	SKIPZ(R0), ENDI(FAILED),
	SKIPZ(R1), ENDI(DONE),
	DELAY(10), ADDI(R2, 0xFFFF), SKIPZ(R2), BR(41),
	ENDI(PENDING)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

static const plat_dev_kind_t kind = {
	reg_list, NELEM(reg_list), REG_SIZE, NULL, 0, sizeof (mem_t)
};

/* ---- state ------------------------------------------------------------------- */

/* the step that runs */
enum { IDLE, PROBE, POWER_UP, SEND, RECEIVE, TAKE, STOPPING, ABORT, RESET, SWITCH_OFF };

typedef struct {
	plat_dev_t	d;		/* first: plat_dev.h */
	gio_children_t	g;
	gio_child_t	child[1];
	udi_boolean_t	enumerated;
	udi_ubit8_t	attr[4];

	int		step;
	udi_boolean_t	late;		/* the timer runs */
	udi_ubit32_t	polls;

	udi_boolean_t	counted;
	udi_ubit32_t	n_out, n_in;	/* n_in: what is known of it so far */
	udi_ubit32_t	pos;
	udi_status_t	result;
	udi_ubit8_t	bytes[XFER_MAX];
	udi_mgmt_cb_t	*unbind;	/* waits for SWITCH_OFF */
} rdata_t;

/* ---- steps --------------------------------------------------------------------- */

static void
step(rdata_t *rd, int what, udi_ubit32_t label)
{
	rd->step = what;
	rd->polls = 0;
	((mem_t *)rd->d.mem)->op = label;
	plat_dev_io(&rd->d, L_RUN);
}

static void
finish(rdata_t *rd, udi_status_t st)
{
	rd->step = IDLE;
	if (st == UDI_OK)
		gio_children_reply(&rd->g, rd->bytes, rd->n_out + rd->n_in, rd->d.path);
	else
		gio_children_done(&rd->g, st);
}

static void
send(rdata_t *rd, udi_ubit32_t label)
{
	((mem_t *)rd->d.mem)->byte = rd->bytes[rd->pos];
	step(rd, SEND, label);
}

/* Wait for the byte at pos. All but the last are acknowledged. */
static void
receive(rdata_t *rd, udi_ubit32_t label)
{
	((mem_t *)rd->d.mem)->shorts =
		rd->pos + 1 == rd->n_in ? BB_STOP : BB_SUSPEND;
	step(rd, RECEIVE, label);
}

static void
start_receive(rdata_t *rd)
{
	rd->pos = 0;
	receive(rd, L_RECV_START);
}

/* A byte was read. If it was the last, STOP is on its way. */
static void
received(rdata_t *rd, udi_ubit32_t byte)
{
	rd->bytes[rd->n_out + rd->pos] = (udi_ubit8_t)byte;
	if (rd->counted && rd->pos == 0) {
		if (byte == 0 || byte > I2C_GIO_BLOCK_MAX) {
			/* This one gets an acknowledge, so there is another. */
			rd->result = UDI_STAT_DATA_ERROR;
			rd->n_in = 2;
		} else {
			rd->n_in = 1 + byte;
		}
	}
	if (++rd->pos == rd->n_in)
		step(rd, STOPPING, L_LAST);
	else
		receive(rd, L_RECV);
}

/* The registers are there but nothing happens. Only switching it off helps. */
static void
give_up(rdata_t *rd, udi_status_t st)
{
	rd->result = st;
	step(rd, RESET, L_RESET);
}

static void
probed(rdata_t *rd, udi_boolean_t good)
{
	const mem_t *mem = rd->d.mem;

	if (good && mem->scl < PINS && mem->sda < PINS && mem->scl != mem->sda) {
		step(rd, POWER_UP, L_RESET);
		return;
	}
	udi_debug_printf("nrf51twi: %s\n", good ? "it has no pins" : "no TWI");
	rd->step = IDLE;
	plat_dev_bound(&rd->d, UDI_STAT_CANNOT_BIND);
}

void
plat_dev_done(plat_dev_t *d, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = (rdata_t *)d;
	mem_t *mem = d->mem;

	if (rd->late) {
		rd->late = FALSE;
		mem->op = L_WAIT;
		plat_dev_io(d, L_RUN);
		return;
	}
	if (st != UDI_OK)
		result = GONE;
	switch (rd->step) {			/* these do not wait for anything */
	case PROBE:
		probed(rd, result == DONE);
		return;
	case POWER_UP:
		rd->step = IDLE;
		rd->g.open = TRUE;
		plat_dev_bound(d, UDI_OK);
		return;
	case RESET:
		finish(rd, rd->result);
		return;
	case SWITCH_OFF:
		plat_dev_release(d, rd->unbind);
		return;
	default:
		break;
	}
	if (result == PENDING && rd->polls < STRETCH_MS) {
		rd->polls++;
		rd->late = TRUE;
		plat_dev_wait(d, 1);
		return;
	}
	if (result == GONE || (result == FAILED && rd->step == ABORT)) {
		give_up(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (result == PENDING) {
		udi_debug_printf("nrf51twi: the bus is stuck\n");
		give_up(rd, UDI_STAT_TIMEOUT);
		return;
	}
	if (result == FAILED) {
		mem->byte = rd->step == RECEIVE;
		step(rd, ABORT, L_ABORT);
		return;
	}
	switch (rd->step) {
	case SEND:
		if (++rd->pos < rd->n_out)
			send(rd, L_SEND);
		else if (rd->n_in != 0)
			start_receive(rd);	/* a repeated START */
		else
			step(rd, STOPPING, L_STOP);
		return;
	case RECEIVE:
		step(rd, TAKE, L_TAKE);
		return;
	case TAKE:
		received(rd, mem->byte);
		return;
	case ABORT:
		finish(rd, mem->error & ERR_NACK ? UDI_STAT_NOT_RESPONDING :
		       UDI_STAT_HW_PROBLEM);
		return;
	default:				/* STOPPING */
		finish(rd, rd->result);
		return;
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
	if (size == 0) {
		/* After the address the interface always waits for a byte. */
		gio_children_done(&rd->g, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	rd->n_out = params->offset_hi;
	rd->n_in = (udi_ubit32_t)size - rd->n_out;
	rd->result = UDI_OK;
	rd->pos = 0;
	((mem_t *)rd->d.mem)->address = lo & I2C_GIO_ADDR;
	if (rd->n_out == 0) {
		start_receive(rd);
		return;
	}
	udi_buf_read(cb->data_buf, 0, rd->n_out, rd->bytes);
	send(rd, L_SEND_START);
}

/* ---- bind ------------------------------------------------------------------------- */

const plat_dev_kind_t *
plat_dev_kind(plat_dev_t *d)
{
	(void)d;
	return &kind;
}

static void
got_sda(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	mem_t *mem = rd->d.mem;

	(void)length;
	/* One pin without the other shows as "not connected" later. */
	mem->sda = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(rd->attr) : PINS;
	mem->set_pins = mem->sda != PINS || mem->scl != PINS;
	step(rd, PROBE, L_PROBE);
}

static void
got_scl(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	mem_t *mem = rd->d.mem;

	(void)length;
	mem->scl = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(rd->attr) : PINS;
	udi_instance_attr_get(got_sda, gcb, "nrf51_pin_sda", 0, rd->attr, sizeof rd->attr);
}

void
plat_dev_ready(plat_dev_t *d)
{
	rdata_t *rd = (rdata_t *)d;

	rd->g.child = rd->child;
	rd->g.n = 1;
	rd->g.size_lo = XFER_MAX;
	rd->g.only = GIO_CHILDREN_ANY;
	/* Nothing else uses this control block until the first plat_dev_io(). */
	udi_instance_attr_get(got_scl, UDI_GCB(d->bus_cb), "nrf51_pin_scl", 0, rd->attr,
			      sizeof rd->attr);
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
	if (!rd->g.open) {
		plat_dev_release(&rd->d, cb);
		return;
	}
	rd->g.open = FALSE;
	rd->unbind = cb;
	step(rd, SWITCH_OFF, L_OFF);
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
