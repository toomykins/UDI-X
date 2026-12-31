/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_nrf51_rng/rng.c -- UDI driver for the random number generator of
 * Nordic's nRF51, a udi_gio provider. See PROVENANCE.md. One region, strict C90.
 *
 * The generator makes a byte in about 0.7 ms and interrupts for each. It runs
 * while there are requests. A tick every TICK ms looks after it: it notices when
 * nothing arrives, when the client leaves, and when the generator can stop.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/platform/plat_dev.h"
#include "../common/gio/gio_children.h"

#define META_GIO	2
#define OPS_GIO		3

/* registers, 32 bits. A task runs when 1 is written to it. */
#define START		0x000
#define STOP		0x004
#define VALRDY		0x100		/* there is a new value. Write 0 to clear */
#define SHORTS		0x200
#define INTENSET	0x304		/* interrupts. Bit 0: VALRDY */
#define INTENCLR	0x308
#define CONFIG		0x504
#define  CONFIG_DERCEN	0x01		/* remove the bias. Takes longer */
#define VALUE		0x508		/* 8 bits */
#define REG_SIZE	0x50C

#define TICK		20		/* ms */
#define QUIET_MAX	25		/* ticks without a byte */
#define SAME_MAX	6		/* equal bytes in a row, chance 2^-40 */

/* ---- PIO ------------------------------------------------------------------- */

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R3	UDI_PIO_R3
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ORI(r, v)	{ UDI_PIO_OR_IMM + (r), B4, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUTI(reg, v)	IMM(R3, v), { UDI_PIO_OUT + UDI_PIO_DIRECT + R3, B4, (reg) }

/* Go on if the register is 1, or end with GONE. */
#define GONE		1
#define IS_ONE(reg)	IN(R0, reg), ADDI(R0, 0xFFFF), SKIPZ(R0), ENDI(GONE)

#define L_PROBE		1
#define L_START		2
#define L_STOP		3

static udi_pio_trans_t reg_list[] = {
	LABEL(L_PROBE),
	IN(R0, VALRDY), SHR(R0, 1), SKIPZ(R0), ENDI(GONE),
	OUTI(STOP, 1), OUTI(INTENCLR, 1), OUTI(SHORTS, 0), OUTI(VALRDY, 0),
	OUTI(CONFIG, CONFIG_DERCEN), IS_ONE(CONFIG),
	ENDI(0),

	LABEL(L_START),
	IS_ONE(CONFIG),
	OUTI(VALRDY, 0), OUTI(INTENSET, 1), OUTI(START, 1),
	ENDI(0),

	LABEL(L_STOP),
	OUTI(STOP, 1), OUTI(INTENCLR, 1), OUTI(VALRDY, 0),
	ENDI(0)
};

/* What an interrupt brings: a byte with HAVE_BYTE, or NO_BYTE. */
#define HAVE_BYTE	0x100
#define NO_BYTE		0x200

/* The value goes first. If another comes before the flag is cleared, that one is
 * lost. In the other order it would be delivered twice. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, VALRDY), ADDI(R0, 0xFFFF), SKIPZ(R0), BR(9),
	IN(R0, VALUE), OUTI(VALRDY, 0),
	MOV(R1, R0), SHR(R1, 8), SKIPZ(R1), ENDI(NO_BYTE),
	ORI(R0, HAVE_BYTE),
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

static const plat_dev_kind_t kind = {
	reg_list, NELEM(reg_list), REG_SIZE, intr_list, NELEM(intr_list), 4
};

/* ---- state ------------------------------------------------------------------- */

enum { NOTHING, PROBE, STARTING, TICKING, STOPPING };

typedef struct {
	plat_dev_t	d;		/* first: plat_dev.h */
	gio_children_t	g;
	gio_child_t	child[1];
	udi_boolean_t	enumerated;
	int		doing;

	udi_boolean_t	collecting;	/* bytes go to the request */
	udi_size_t	pos;		/* bytes in its buffer already */
	udi_ubit32_t	n;		/* and in bytes[] */
	udi_ubit8_t	bytes[64];
	udi_boolean_t	arrived;	/* one did, since the last tick */
	udi_ubit32_t	quiet;		/* ticks */
	udi_ubit32_t	last, same;	/* the last byte, and its repetitions */
	udi_mgmt_cb_t	*unbind;	/* waits for the generator to stop */
} rdata_t;

static void
io(rdata_t *rd, int what, udi_index_t label)
{
	rd->doing = what;
	plat_dev_io(&rd->d, label);
}

static void
tick(rdata_t *rd)
{
	rd->doing = TICKING;
	plat_dev_wait(&rd->d, TICK);
}

/* ---- requests ------------------------------------------------------------------ */

static void
finish(rdata_t *rd, udi_status_t st)
{
	rd->collecting = FALSE;
	gio_children_done(&rd->g, st);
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

	if (cb->op != UDI_GIO_OP_READ) {
		finish(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (params->offset_lo != 0 || params->offset_hi != 0) {
		finish(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->data_buf == NULL || cb->data_buf->buf_size == 0) {
		finish(rd, UDI_OK);
		return;
	}
	rd->pos = 0;
	rd->n = 0;
	rd->quiet = 0;
	rd->same = 0;
	rd->collecting = TRUE;
	/* If it is about to stop, that has to end first. */
	if (rd->doing == NOTHING)
		io(rd, STARTING, L_START);
}

static void
stored(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((gio_child_chan_t *)gcb->context)->rdata;

	rd->g.req->data_buf = buf;
	rd->pos += rd->n;
	rd->n = 0;
	if (rd->pos == buf->buf_size)
		finish(rd, UDI_OK);
	else
		rd->collecting = TRUE;
}

void
plat_dev_intr(plat_dev_t *d, udi_ubit16_t result)
{
	rdata_t *rd = (rdata_t *)d;
	udi_ubit32_t byte = result & 0xFF;
	udi_buf_t *buf;

	rd->arrived = TRUE;
	if (!rd->collecting)
		return;
	if (result == NO_BYTE) {
		finish(rd, UDI_STAT_NOT_RESPONDING);
		return;
	}
	rd->same = rd->same != 0 && byte == rd->last ? rd->same + 1 : 1;
	rd->last = byte;
	if (rd->same == SAME_MAX) {
		udi_debug_printf("nrf51rng: the source is stuck\n");
		finish(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	buf = rd->g.req->data_buf;
	rd->bytes[rd->n++] = (udi_ubit8_t)byte;
	if (rd->n < sizeof rd->bytes && rd->pos + rd->n < buf->buf_size)
		return;
	rd->collecting = FALSE;		/* bytes[] is in use */
	udi_buf_write(stored, UDI_GCB(rd->g.req), rd->bytes, rd->n, buf, rd->pos,
		      rd->n, d->path);
}

/* ---- the device ------------------------------------------------------------------ */

static void
ticked(rdata_t *rd)
{
	udi_boolean_t silent = FALSE;

	/* The end of a request begins the next one, which must not start the
	 * generator: that is done below. */
	rd->doing = TICKING;
	if (rd->collecting && rd->child[0].unbind != NULL)
		finish(rd, UDI_STAT_TERMINATED);
	rd->quiet = rd->arrived ? 0 : rd->quiet + 1;
	rd->arrived = FALSE;
	if (rd->collecting && rd->quiet >= QUIET_MAX) {
		silent = TRUE;
		finish(rd, UDI_STAT_TIMEOUT);
	}
	if (rd->g.req == NULL)
		io(rd, STOPPING, L_STOP);
	else if (silent)
		io(rd, STARTING, L_START);	/* once more, for the next one */
	else
		tick(rd);
}

void
plat_dev_done(plat_dev_t *d, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = (rdata_t *)d;
	int was = rd->doing;

	rd->doing = NOTHING;
	switch (was) {
	case PROBE:
		rd->g.open = st == UDI_OK && result == 0;
		if (!rd->g.open)
			udi_debug_printf("nrf51rng: no generator\n");
		plat_dev_bound(d, rd->g.open ? UDI_OK : UDI_STAT_CANNOT_BIND);
		return;
	case STARTING:
		rd->arrived = FALSE;
		if (st == UDI_OK && result == 0)
			tick(rd);
		else
			finish(rd, UDI_STAT_NOT_RESPONDING);
		return;
	case TICKING:
		ticked(rd);
		return;
	case STOPPING:
		if (rd->unbind != NULL)
			plat_dev_release(d, rd->unbind);
		else if (rd->collecting)
			io(rd, STARTING, L_START);
		return;
	default:
		return;
	}
}

const plat_dev_kind_t *
plat_dev_kind(plat_dev_t *d)
{
	return d->n_irq != 0 ? &kind : NULL;
}

void
plat_dev_ready(plat_dev_t *d)
{
	rdata_t *rd = (rdata_t *)d;

	rd->g.child = rd->child;
	rd->g.n = 1;			/* bind_ack says 0 bytes: unsized */
	rd->g.only = GIO_CHILDREN_ANY;
	io(rd, PROBE, L_PROBE);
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
	a = gio_children_string(a, "gio_type", "entropy");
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
	/* The child is gone by now, after the end of its last request. The next
	 * tick stops the generator. */
	rd->g.open = FALSE;
	if (rd->doing == NOTHING)
		plat_dev_release(&rd->d, cb);
	else
		rd->unbind = cb;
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
