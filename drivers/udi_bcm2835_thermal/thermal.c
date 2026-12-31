/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_bcm2835_thermal/thermal.c -- UDI driver for the temperature
 * sensor of the BCM2835, BCM2836 and BCM2837, a udi_gio provider with the
 * operations of hwmon_gio.h. See PROVENANCE.md. One region, strict C90.
 *
 * The firmware normally has the sensor running. The driver starts it if not, and
 * switches it off again when it goes.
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

/* registers, 32 bits */
#define R_CTL		0x00
#define  CTL_RSTB	0x0002		/* 0 holds the sensor in reset */
#define  CTL_BANDGAP	(1UL << 2)	/* the usual value of a field of 3 bits */
#define  CTL_DELAY	(0xFEUL << 18)	/* of the reset */
#define R_STAT		0x04
#define  STAT_VALUE	0x03FFUL
#define  STAT_VALID	0x0400UL
#define REG_SIZE	0x08

#define ONES		0xFFFFFFFFUL

/* 0.001 degrees = offset - 538 * value. Only the offset depends on the chip. */
#define SLOPE		538
#define OFFSET_2835	407000L		/* and the BCM2836 */
#define OFFSET_2837	412000L

#define TRIES		20		/* 1 ms apart, for a measurement */

/* ---- PIO ------------------------------------------------------------------- */

typedef struct {
	udi_ubit32_t	ctl;
	udi_ubit32_t	stat;
} mem_t;
#define M_CTL		0
#define M_STAT		4

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* CPU register <- memory, memory <- CPU register. R6 is the address. */
#define LOAD(r, at)	IMM(R6, at), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(at, r)	IMM(R6, at), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }

#define L_READ		1
#define L_START		2
#define L_RESTORE	3

static udi_pio_trans_t reg_list[] = {
	LABEL(L_READ),
	IN(R0, R_CTL), STORE(M_CTL, R0),
	IN(R0, R_STAT), STORE(M_STAT, R0),
	ENDI(0),

	/* The fields first, then out of reset with them. */
	LABEL(L_START),
	LOAD(R0, M_CTL), OUT(R0, R_CTL),
	{ UDI_PIO_OR_IMM + R0, B4, CTL_RSTB }, OUT(R0, R_CTL),
	IN(R0, R_CTL), STORE(M_CTL, R0),
	ENDI(0),

	LABEL(L_RESTORE),
	LOAD(R0, M_CTL), OUT(R0, R_CTL),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

static const plat_dev_kind_t kind = {
	reg_list, NELEM(reg_list), REG_SIZE, NULL, 0, sizeof (mem_t)
};

/* ---- state ------------------------------------------------------------------- */

enum { NOTHING, PROBE, START, READ, PAUSE, RESTORE };

typedef struct {
	plat_dev_t	d;		/* first: plat_dev.h */
	gio_children_t	g;
	gio_child_t	child[1];
	udi_boolean_t	enumerated;
	int		doing;
	udi_ubit8_t	tries;
	udi_sbit32_t	offset;
	udi_boolean_t	started;	/* by this driver */
	udi_ubit32_t	found;		/* the control register before that */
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
	udi_size_t need = 0;		/* limits: there are none */

	switch (cb->op) {
	case HWMON_GIO_OP_CHANNEL:
		need = 4;
		break;
	case HWMON_GIO_OP_READ:
		need = 8;
		break;
	case HWMON_GIO_OP_LIMIT:
	case HWMON_GIO_OP_SET_LIMIT:
		break;
	default:
		gio_children_done(&rd->g, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (need == 0 || size != need || params->offset_lo != 0 ||
	    params->offset_hi != 0) {
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->op == HWMON_GIO_OP_CHANNEL) {
		put32(rd->bytes, HWMON_TEMPERATURE);
		gio_children_reply(&rd->g, rd->bytes, 4, rd->d.path);
		return;
	}
	rd->tries = 0;
	io(rd, READ, L_READ);
}

/* A look at the sensor for a request. */
static void
have_read(rdata_t *rd)
{
	const mem_t *mem = rd->d.mem;
	udi_boolean_t valid = (mem->stat & STAT_VALID) != 0;
	udi_sbit32_t value = (udi_sbit32_t)(mem->stat & STAT_VALUE);

	if (mem->stat == ONES || mem->ctl == ONES) {	/* nothing answers */
		gio_children_done(&rd->g, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (!valid && ++rd->tries < TRIES) {
		rd->doing = PAUSE;
		plat_dev_wait(&rd->d, 1);
		return;
	}
	put32(rd->bytes, valid ? (udi_ubit32_t)(rd->offset - SLOPE * value) : 0);
	put32(rd->bytes + 4, valid ? 0 : HWMON_FAULT);
	gio_children_reply(&rd->g, rd->bytes, 8, rd->d.path);
}

/* ---- the device ------------------------------------------------------------------ */

static void
bound(rdata_t *rd, udi_boolean_t ok)
{
	if (!ok)
		udi_debug_printf("bcm2835_thermal: no sensor\n");
	rd->g.open = ok;
	plat_dev_bound(&rd->d, ok ? UDI_OK : UDI_STAT_CANNOT_BIND);
}

void
plat_dev_done(plat_dev_t *d, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = (rdata_t *)d;
	mem_t *mem = d->mem;
	int was = rd->doing;

	(void)result;
	rd->doing = NOTHING;
	switch (was) {
	case PROBE:
		if (st != UDI_OK || mem->ctl == ONES || mem->stat == ONES) {
			bound(rd, FALSE);
			return;
		}
		if (mem->ctl & CTL_RSTB) {
			bound(rd, TRUE);
			return;
		}
		rd->found = mem->ctl;
		rd->started = TRUE;
		mem->ctl = CTL_BANDGAP | CTL_DELAY;
		io(rd, START, L_START);
		return;
	case START:
		bound(rd, st == UDI_OK && mem->ctl != ONES && (mem->ctl & CTL_RSTB));
		return;
	case READ:
		if (st == UDI_OK)
			have_read(rd);
		else
			gio_children_done(&rd->g, UDI_STAT_HW_PROBLEM);
		return;
	case PAUSE:
		io(rd, READ, L_READ);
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

	/* The BCM2711 has another sensor and another name. */
	if (udi_strcmp(d->compatible, "brcm,bcm2837-thermal") == 0)
		rd->offset = OFFSET_2837;
	else if (udi_strcmp(d->compatible, "brcm,bcm2835-thermal") == 0 ||
		 udi_strcmp(d->compatible, "brcm,bcm2836-thermal") == 0)
		rd->offset = OFFSET_2835;
	else
		return NULL;
	return &kind;
}

void
plat_dev_ready(plat_dev_t *d)
{
	rdata_t *rd = (rdata_t *)d;

	rd->g.child = rd->child;
	rd->g.n = 1;
	rd->g.size_lo = 1;		/* channels */
	rd->g.only = GIO_CHILDREN_ANY;
	io(rd, PROBE, L_READ);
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
	if (!rd->started) {
		plat_dev_release(&rd->d, cb);
		return;
	}
	rd->started = FALSE;
	rd->unbind = cb;
	mem->ctl = rd->found;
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
