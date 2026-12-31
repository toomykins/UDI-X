/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_zynq_xadc/xadc.c -- UDI driver for the analog-to-digital
 * converter of the Xilinx Zynq-7000, as the sensor of the chip's temperature and
 * supply voltages: a udi_gio provider with the operations of hwmon_gio.h. See
 * PROVENANCE.md. One region, strict C90.
 *
 * The converter is behind a serial link with two FIFOs. Each command brings one
 * word back, which is the result of the command before it. So a request is always
 * three commands, and the third word is the answer. The link says with an
 * interrupt that it is there. The driver also looks every millisecond.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/platform/plat_dev.h"
#include "../common/gio/gio_children.h"
#include "../common/hwmon/hwmon_gio.h"

#define META_GIO	2
#define OPS_GIO		3

/* Registers of the link, 32 bits */
#define R_CFG		0x00
#define  CFG_ENABLE	0x80000000UL	/* this link, and not the debugger's */
#define  CFG_LEVEL(n)	((udi_ubit32_t)(n) << 16)	/* interrupt with more words */
#define  CFG_EDGES	0x00003000UL	/* write on the falling, read on the rising */
#define  CFG_TCK(n)	((udi_ubit32_t)(n) << 8)	/* divides by 2 << n */
#define  CFG_GAP	20		/* clocks between commands, the reset value */
#define R_INT_STS	0x04		/* write 1 to clear */
#define R_INT_MASK	0x08		/* 1: off */
#define  INT_ALL	0x03FF
#define  INT_ANSWER	0x0100
#define R_MSTS		0x0C
#define  MSTS_LEVEL	0xF000		/* words that have come back */
#define  MSTS_EMPTY	0x0100
#define R_CMDFIFO	0x10
#define R_RDFIFO	0x14
#define R_MCTL		0x18
#define  MCTL_RESET	0x10
#define REG_SIZE	0x1C

#define FIFO_DEPTH	15
#define COMMANDS	3		/* in a request */

#define CMD_NOP		0UL
#define CMD_READ(r)	(1UL << 26 | (udi_ubit32_t)(r) << 16)
#define CMD_WRITE(r, v)	(2UL << 26 | (udi_ubit32_t)(r) << 16 | (v))

#define TCK_MAX		50000000UL
#define TRIES		10		/* 1 ms apart. The link needs microseconds */

/* ---- PIO ------------------------------------------------------------------- */

typedef struct {
	udi_ubit32_t	cfg, ctl;	/* the link's settings, and what was found */
	udi_ubit32_t	cmd[COMMANDS];
	udi_ubit32_t	value;
} mem_t;
#define M_CFG		0
#define M_CTL		4
#define M_CMD(n)	(8 + 4 * (n))
#define M_VALUE		20

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPNNEG(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NNEG }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define SUB(r, by)	{ UDI_PIO_SUB + (r), B4, (by) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUTI(reg, v)	IMM(R0, v), OUT(R0, reg)
/* CPU register <- memory, memory <- CPU register. R6 is the address. */
#define LOAD(r, at)	IMM(R6, at), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(at, r)	IMM(R6, at), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }

#define L_FIND		1
#define L_SETUP		2
#define L_RESTORE	3
#define L_COMMAND	4
#define L_ANSWER	5
#define L_DRAIN		6	/* for the lists themselves */
#define L_EMPTY		7

/* Each list ends with 0 or one of these. */
#define BROKEN		1	/* nothing answers, or not as it should */
#define NOT_YET		2

/* An absent device reads as all ones. */
#define CHECK		IN(R0, R_MSTS), SKIPNNEG(R0), ENDI(BROKEN)

static udi_pio_trans_t reg_list[] = {
	LABEL(L_FIND),
	CHECK,
	IN(R0, R_CFG), STORE(M_CFG, R0),
	IN(R0, R_MCTL), STORE(M_CTL, R0),
	ENDI(0),

	/* The reset empties the FIFOs. */
	LABEL(L_SETUP),
	OUTI(R_INT_MASK, INT_ALL),
	OUTI(R_MCTL, MCTL_RESET), OUTI(R_MCTL, 0),
	LOAD(R0, M_CFG), OUT(R0, R_CFG),
	IN(R1, R_CFG), { UDI_PIO_XOR + R1, B4, R0 }, SKIPZ(R1), ENDI(BROKEN),
	IN(R1, R_MCTL), SKIPZ(R1), ENDI(BROKEN),
	ENDI(0),

	LABEL(L_RESTORE),
	OUTI(R_INT_MASK, INT_ALL),
	LOAD(R0, M_CFG), OUT(R0, R_CFG),
	LOAD(R0, M_CTL), OUT(R0, R_MCTL),
	ENDI(0),

	/* Words may be left of a request that took too long. */
	LABEL(L_COMMAND),
	CHECK,
	IN(R0, R_MCTL), ANDI(R0, MCTL_RESET), SKIPZ(R0), ENDI(BROKEN),
	IMM(R5, FIFO_DEPTH + 1), IMM(R1, 1),
	LABEL(L_DRAIN),
	IN(R0, R_MSTS), ANDI(R0, MSTS_EMPTY), SKIPZ(R0), BR(L_EMPTY),
	IN(R0, R_RDFIFO),
	SUB(R5, R1), SKIPZ(R5), BR(L_DRAIN),
	ENDI(BROKEN),
	LABEL(L_EMPTY),
	OUTI(R_INT_STS, INT_ANSWER),
	LOAD(R0, M_CMD(0)), OUT(R0, R_CMDFIFO),
	LOAD(R0, M_CMD(1)), OUT(R0, R_CMDFIFO),
	LOAD(R0, M_CMD(2)), OUT(R0, R_CMDFIFO),
	OUTI(R_INT_MASK, INT_ALL & ~INT_ANSWER),
	ENDI(0),

	LABEL(L_ANSWER),
	CHECK,
	ANDI(R0, MSTS_LEVEL), IMM(R1, COMMANDS << 12), SUB(R0, R1),
	SKIPNNEG(R0), ENDI(NOT_YET),
	OUTI(R_INT_MASK, INT_ALL),
	IN(R0, R_RDFIFO), IN(R0, R_RDFIFO), IN(R0, R_RDFIFO),
	STORE(M_VALUE, R0),
	ENDI(0)
};

/* Interrupt preprocessing: turn it off until the next request. If there is no
 * control block for the event, which is 2 and 3, the driver looks by itself. */
#define OURS \
	IN(R0, R_INT_STS), SKIPNNEG(R0), BR(9), \
	ANDI(R0, INT_ANSWER), SKIPNZ(R0), BR(9), \
	IN(R0, R_INT_MASK), ANDI(R0, INT_ANSWER), SKIPZ(R0), BR(9), \
	OUTI(R_INT_MASK, INT_ALL)
#define ANSWER(flags) \
	IMM(R0, flags), IMM(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 }, \
	ENDI(0)
static udi_pio_trans_t intr_list[] = {
	ANSWER(UDI_INTR_NO_EVENT),
	LABEL(1), OURS, ENDI(0),
	LABEL(2), LABEL(3), OURS, ANSWER(UDI_INTR_NO_EVENT),
	LABEL(9), ANSWER(UDI_INTR_UNCLAIMED)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

static const plat_dev_kind_t kind = {
	reg_list, NELEM(reg_list), REG_SIZE, intr_list, NELEM(intr_list), sizeof (mem_t)
};

/* ---- channels ------------------------------------------------------------------ */

/* Registers of the converter. The values are the upper 12 of 16 bits. The four
 * limits of the temperature are two pairs, an alarm and the value at which it
 * ends, so it has no lower limit. */
static const struct {
	udi_ubit8_t	value;
	udi_ubit8_t	high, low;	/* 0: none */
} channels[] = {
	{ 0x00, 0x50, 0 },		/* temperature */
	{ 0x01, 0x51, 0x55 },		/* VCCINT, the programmable logic */
	{ 0x02, 0x52, 0x56 },		/* VCCAUX */
	{ 0x06, 0x58, 0x5C },		/* VCCBRAM */
	{ 0x0D, 0x59, 0x5D },		/* VCCPINT, the processors */
	{ 0x0E, 0x5A, 0x5E },		/* VCCPAUX */
	{ 0x0F, 0x5B, 0x5F }		/* VCCO_DDR */
};
#define CHANNELS	NELEM(channels)

#define STEPS		4096UL
#define KELVIN_RANGE	503975UL	/* 0.001 K for all steps */
#define ZERO_CELSIUS	273150UL
#define VOLT_RANGE	3000UL		/* mV */

static udi_ubit32_t
to_unit(udi_ubit32_t channel, udi_ubit32_t steps)
{
	udi_ubit32_t range = channel == 0 ? KELVIN_RANGE : VOLT_RANGE;

	return (steps * range + STEPS / 2) / STEPS - (channel == 0 ? ZERO_CELSIUS : 0);
}

/* STEPS or more if the value is out of range */
static udi_ubit32_t
to_steps(udi_ubit32_t channel, udi_ubit32_t v)
{
	udi_ubit32_t range = channel == 0 ? KELVIN_RANGE : VOLT_RANGE;

	if (channel == 0)
		v += ZERO_CELSIUS;	/* wraps if it is below 0 K */
	return v >= range ? STEPS : (v * STEPS + range / 2) / range;
}

/* ---- state ------------------------------------------------------------------- */

enum { NOTHING, FIND, SETUP, COMMAND, REPLY, RECOVER, RESTORE };

typedef struct {
	plat_dev_t	d;		/* first: plat_dev.h */
	gio_children_t	g;
	gio_child_t	child[1];
	udi_boolean_t	enumerated;
	int		doing;		/* with the registers */
	udi_ubit32_t	cfg;
	udi_ubit32_t	found_cfg, found_ctl;
	udi_boolean_t	restore;	/* at unbind */
	/* the request */
	udi_boolean_t	waiting;	/* the timer runs in its control block */
	udi_boolean_t	early;		/* interrupt before COMMAND has ended */
	udi_ubit8_t	tries;
	udi_ubit32_t	set;		/* SET_LIMIT: what to read back */
	udi_ubit8_t	bytes[8];
	udi_mgmt_cb_t	*unbind;	/* waits for RESTORE */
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

static udi_ubit32_t
get32(const udi_ubit8_t *p)
{
	return (udi_ubit32_t)p[0] | (udi_ubit32_t)p[1] << 8 |
	       (udi_ubit32_t)p[2] << 16 | (udi_ubit32_t)p[3] << 24;
}

gio_children_t *
gio_children_of(void *rdata)
{
	return &((rdata_t *)rdata)->g;
}

/* The register of a request, or -1. */
static int
register_of(const udi_gio_xfer_cb_t *cb)
{
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t size = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_boolean_t limit = cb->op == HWMON_GIO_OP_LIMIT || cb->op == HWMON_GIO_OP_SET_LIMIT;
	udi_ubit8_t reg;

	if (params->offset_lo >= CHANNELS || size != (cb->op == HWMON_GIO_OP_READ ? 8U : 4U))
		return -1;
	if (!limit)
		return params->offset_hi == 0 ? channels[params->offset_lo].value : -1;
	if (params->offset_hi != HWMON_LIMIT_HIGH && params->offset_hi != HWMON_LIMIT_LOW)
		return -1;
	reg = params->offset_hi == HWMON_LIMIT_HIGH ? channels[params->offset_lo].high :
		channels[params->offset_lo].low;
	return reg == 0 ? -1 : reg;
}

void
gio_children_start(void *rdata)
{
	rdata_t *rd = rdata;
	udi_gio_xfer_cb_t *cb = rd->g.req;
	const udi_gio_rw_params_t *params = cb->tr_params;
	mem_t *mem = rd->d.mem;
	int reg;

	if (cb->op != HWMON_GIO_OP_CHANNEL && cb->op != HWMON_GIO_OP_READ &&
	    cb->op != HWMON_GIO_OP_LIMIT && cb->op != HWMON_GIO_OP_SET_LIMIT) {
		gio_children_done(&rd->g, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	reg = register_of(cb);
	if (reg < 0) {
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->op == HWMON_GIO_OP_CHANNEL) {
		put32(rd->bytes, params->offset_lo == 0 ? HWMON_TEMPERATURE | HWMON_LIMIT_HIGH :
		      HWMON_VOLTAGE | HWMON_LIMIT_LOW | HWMON_LIMIT_HIGH);
		gio_children_reply(&rd->g, rd->bytes, 4, rd->d.path);
		return;
	}
	mem->cmd[0] = CMD_NOP;
	if (cb->op == HWMON_GIO_OP_SET_LIMIT) {
		udi_buf_read(cb->data_buf, 0, 4, rd->bytes);
		rd->set = to_steps(params->offset_lo, get32(rd->bytes));
		if (rd->set >= STEPS) {
			gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		mem->cmd[0] = CMD_WRITE(reg, rd->set << 4);
	}
	mem->cmd[1] = CMD_READ(reg);
	mem->cmd[2] = CMD_NOP;
	rd->tries = 0;
	rd->early = FALSE;
	io(rd, COMMAND, L_COMMAND);
}

static void
waited(udi_cb_t *gcb)
{
	rdata_t *rd = ((gio_child_chan_t *)gcb->context)->rdata;

	rd->waiting = FALSE;
	io(rd, REPLY, L_ANSWER);
}

static void
wait_for_answer(rdata_t *rd)
{
	udi_time_t ms;

	ms.seconds = 0;
	ms.nanoseconds = 1000000;
	rd->tries++;
	rd->waiting = TRUE;
	udi_timer_start(waited, UDI_GCB(rd->g.req), ms);
}

void
plat_dev_intr(plat_dev_t *d, udi_ubit16_t result)
{
	rdata_t *rd = (rdata_t *)d;

	(void)result;
	if (rd->waiting) {
		udi_timer_cancel(UDI_GCB(rd->g.req));
		waited(UDI_GCB(rd->g.req));
	} else if (rd->doing == COMMAND) {
		rd->early = TRUE;
	}
}

/* The answer to the second command */
static void
have_value(rdata_t *rd, udi_ubit32_t steps)
{
	udi_gio_xfer_cb_t *cb = rd->g.req;
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t flags = 0;

	if (cb->op == HWMON_GIO_OP_SET_LIMIT) {
		gio_children_done(&rd->g, steps == rd->set ? UDI_OK : UDI_STAT_HW_PROBLEM);
		return;
	}
	put32(rd->bytes, to_unit(params->offset_lo, steps));
	if (cb->op == HWMON_GIO_OP_LIMIT) {
		gio_children_reply(&rd->g, rd->bytes, 4, rd->d.path);
		return;
	}
	if (steps == STEPS - 1)
		flags = HWMON_RANGE;
	else if (steps == 0 && params->offset_lo == 0)	/* 0 K: never measured */
		flags = HWMON_FAULT;
	put32(rd->bytes + 4, flags);
	gio_children_reply(&rd->g, rd->bytes, 8, rd->d.path);
}

/* ---- the device ------------------------------------------------------------------ */

static void
bound(rdata_t *rd, udi_boolean_t ok)
{
	if (!ok)
		udi_debug_printf("zynq_xadc: no converter\n");
	rd->g.open = ok;
	plat_dev_bound(&rd->d, ok ? UDI_OK : UDI_STAT_CANNOT_BIND);
}

static void
setup(rdata_t *rd, int what)
{
	((mem_t *)rd->d.mem)->cfg = rd->cfg;
	io(rd, what, L_SETUP);
}

void
plat_dev_done(plat_dev_t *d, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = (rdata_t *)d;
	mem_t *mem = d->mem;
	int was = rd->doing;
	udi_boolean_t ok = st == UDI_OK && result == 0;

	rd->doing = NOTHING;
	switch (was) {
	case FIND:
		if (!ok) {
			bound(rd, FALSE);
			return;
		}
		rd->found_cfg = mem->cfg;
		rd->found_ctl = mem->ctl;
		rd->restore = TRUE;
		setup(rd, SETUP);
		return;
	case SETUP:
		bound(rd, ok);
		return;
	case COMMAND:
		if (!ok)
			setup(rd, RECOVER);
		else if (rd->early)
			io(rd, REPLY, L_ANSWER);
		else
			wait_for_answer(rd);
		return;
	case REPLY:
		if (ok)
			have_value(rd, mem->value >> 4 & (STEPS - 1));
		else if (st == UDI_OK && result == NOT_YET && rd->tries < TRIES)
			wait_for_answer(rd);
		else
			setup(rd, RECOVER);
		return;
	case RECOVER:			/* for the next request */
		gio_children_done(&rd->g, UDI_STAT_HW_PROBLEM);
		return;
	case RESTORE:
		plat_dev_release(d, rd->unbind);
		return;
	default:
		return;
	}
}

const plat_dev_kind_t *
plat_dev_kind(plat_dev_t *d)
{
	rdata_t *rd = (rdata_t *)d;
	udi_ubit32_t n = 0;

	/* The slowest clock of the link is right for any if the rate is not known. */
	while (n < 3 && (d->clock == 0 || d->clock / (2UL << n) > TCK_MAX))
		n++;
	if (d->clock / (2UL << n) > TCK_MAX)
		return NULL;
	rd->cfg = CFG_ENABLE | CFG_LEVEL(COMMANDS - 1) | CFG_EDGES | CFG_TCK(n) | CFG_GAP;
	return &kind;
}

void
plat_dev_ready(plat_dev_t *d)
{
	rdata_t *rd = (rdata_t *)d;

	rd->g.child = rd->child;
	rd->g.n = 1;
	rd->g.size_lo = CHANNELS;
	rd->g.only = GIO_CHILDREN_ANY;
	io(rd, FIND, L_FIND);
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
	a = gio_children_string(a, "gio_type", HWMON_GIO_TYPE);
	a = gio_children_string(a, "address_locator", "0");
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = 0;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	mem_t *mem = rd->d.mem;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The child is gone by now, after the end of its last request. */
	rd->g.open = FALSE;
	if (!rd->restore) {
		plat_dev_release(&rd->d, cb);
		return;
	}
	rd->restore = FALSE;
	rd->unbind = cb;
	mem->cfg = rd->found_cfg;
	mem->ctl = rd->found_ctl;
	io(rd, RESTORE, L_RESTORE);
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
