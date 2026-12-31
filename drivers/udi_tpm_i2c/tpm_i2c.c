/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_tpm_i2c/tpm_i2c.c -- UDI driver for a TPM on an I2C bus, a
 * udi_gio provider (../udi_tpm/tpm_gio.h). It has the bus side: registers over
 * I2C, bind and unbind. The protocol is in ../udi_tpm/tpm_core.c. One region,
 * strict C90. See PROVENANCE.md.
 */

#define UDI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include "../common/i2c/i2c_client.h"
#include "../udi_tpm/tpm_core.h"

#define OPS_GIO		2

/* The registers of the TCG's I2C interface. The bytes of a register follow
 * each other, low first. The FIFO takes and gives any number of bytes. */
#define R_LOC_SEL	0x00
#define R_ACCESS	0x04
#define R_STS		0x18
#define R_FIFO		0x24
#define R_CAPABILITY	0x30
#define  CAP_TYPE(v)	((v) & 0xF)
#define  CAP_TYPE_I2C	2
#define  CAP_FAMILY(v)	(((v) >> 7) & 3)
#define  CAP_FAMILY_2	1
#define  CAP_GAP	0x001E0000UL	/* pause between two transfers */
#define  CAP_GAP_SR	0x40000000UL	/* and before a repeated START */
#define R_SUM_ENABLE	0x40
#define R_SUM		0x44
#define R_ID		0x48
#define R_REV		0x4C

/* A TPM may refuse its address or a byte while it is busy, and forgets what
 * it got in that transfer. The profile recommends to repeat it after 2 ms. */
#define TRIES		50
#define RETRY_MS	2
#define GAP_MS		1		/* the longest it can ask for is 255 us */

#define CHUNK_MAX	256		/* bytes of the FIFO in a transfer */

/* the parts of an access */
enum { P_WRITE, P_SELECT, P_SELECTED, P_READ, P_GAP, P_RETRY };

/* what the access is for */
enum { FOR_LOCALITY, FOR_CAPABILITY, FOR_SUM, FOR_SUM_CHECK, FOR_CORE, FOR_SLEEP };

typedef struct {
	i2c_client_t	c;		/* first: i2c_client.h */
	tpm_core_t	core;
	void		*mem;
	udi_ubit32_t	chunk;
	udi_boolean_t	gap, split;	/* pauses that the TPM needs */
	udi_mgmt_cb_t	*unbind;

	/* the access that is running */
	int		what, part;
	udi_boolean_t	out;
	udi_ubit8_t	reg;
	udi_ubit8_t	*data;
	udi_ubit32_t	left, n;	/* bytes, of which n in this transfer */
	udi_ubit32_t	tries;
	udi_ubit8_t	val[4];
} rdata_t;

/* The core is a member of the region's data. */
tpm_core_t *
tpm_core_of(void *rdata)
{
	return &((rdata_t *)rdata)->core;
}

static rdata_t *
rdata_of(tpm_core_t *t)
{
	return UDI_BASE_STRUCT(t, rdata_t, core);
}

/* ---- register access ----------------------------------------------------------- */

static void
transfer(rdata_t *rd)
{
	udi_ubit8_t *bytes = rd->c.bytes;

	rd->n = rd->left < rd->chunk ? rd->left : rd->chunk;
	bytes[0] = rd->reg;
	if (rd->out) {
		rd->part = P_WRITE;
		udi_memcpy(bytes + 1, rd->data, rd->n);
		i2c_client_start(&rd->c, rd->c.address, 1 + rd->n, 0);
	} else {
		rd->part = rd->split ? P_SELECT : P_READ;
		i2c_client_start(&rd->c, rd->c.address, 1, rd->split ? 0 : rd->n);
	}
}

static void
access(rdata_t *rd, int what, udi_boolean_t out, udi_ubit32_t reg, udi_ubit8_t *data,
       udi_ubit32_t n)
{
	rd->what = what;
	rd->out = out;
	rd->reg = (udi_ubit8_t)reg;
	rd->data = data;
	rd->left = n;
	rd->tries = 0;
	transfer(rd);
}

static void
put(rdata_t *rd, int what, udi_ubit32_t reg, udi_ubit32_t size, udi_ubit32_t val)
{
	rd->val[0] = (udi_ubit8_t)val;
	rd->val[1] = (udi_ubit8_t)(val >> 8);
	rd->val[2] = (udi_ubit8_t)(val >> 16);
	rd->val[3] = (udi_ubit8_t)(val >> 24);
	access(rd, what, TRUE, reg, rd->val, size);
}

static void
get(rdata_t *rd, int what, udi_ubit32_t reg, udi_ubit32_t size)
{
	udi_memset(rd->val, 0, sizeof rd->val);
	access(rd, what, FALSE, reg, rd->val, size);
}

/* ---- for the core ------------------------------------------------------------------ */

void
tpm_get(tpm_core_t *t, udi_ubit32_t reg)
{
	/* A read beyond the end of a register gives anything. */
	get(rdata_of(t), FOR_CORE, reg,
	    reg == R_ACCESS || reg == R_REV ? 1 : reg == R_SUM ? 2 : 4);
}

void
tpm_put(tpm_core_t *t, udi_ubit32_t reg, udi_ubit32_t size, udi_ubit32_t val)
{
	put(rdata_of(t), FOR_CORE, reg, size, val);
}

void
tpm_in(tpm_core_t *t, udi_ubit32_t reg, udi_ubit32_t at, udi_ubit32_t n)
{
	udi_assert(n <= t->max && at <= t->max - n);
	access(rdata_of(t), FOR_CORE, FALSE, reg, t->bytes + at, n);
}

void
tpm_out(tpm_core_t *t, udi_ubit32_t reg, udi_ubit32_t at, udi_ubit32_t n)
{
	udi_assert(n <= t->max && at <= t->max - n);
	access(rdata_of(t), FOR_CORE, TRUE, reg, t->bytes + at, n);
}

void
tpm_sleep(tpm_core_t *t, udi_ubit32_t ms)
{
	rdata_of(t)->what = FOR_SLEEP;
	i2c_client_wait(&rdata_of(t)->c, ms);
}

udi_boolean_t
tpm_wake(tpm_core_t *t)
{
	(void)t;
	return FALSE;			/* without interrupts it never sleeps long */
}

void
tpm_set_intr(tpm_core_t *t, udi_boolean_t on)
{
	(void)on;			/* use_intr is off: not called */
	tpm_core_done(t, UDI_OK);
}

/* ---- bind, in the order of the functions --------------------------------------------- */

static void
bind_fail(rdata_t *rd, const char *why)
{
	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_tpm_i2c: address 0x%02x: %s\n", (unsigned)rd->c.address, why);
	i2c_client_bound(&rd->c, UDI_STAT_CANNOT_BIND);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	rd->core.bytes = mem;
	rd->c.bytes = rd->core.bytes + rd->core.max;
	put(rd, FOR_LOCALITY, R_LOC_SEL, 1, 0);
}

void
i2c_client_ready(i2c_client_t *c)
{
	rdata_t *rd = (rdata_t *)c;
	udi_size_t limit = c->init_context.limits.max_legal_alloc;

	rd->core.name = "udi_tpm_i2c";
	if (c->address == I2C_CLIENT_NO_ADDRESS || c->max < 1 + 4) {
		bind_fail(rd, "not a slave that can be reached");
		return;
	}
	rd->chunk = c->max - 1 < CHUNK_MAX ? c->max - 1 : CHUNK_MAX;
	/* UDI promises no more than 4000 bytes. */
	limit -= 1 + rd->chunk;
	rd->core.max = limit < TPM_MAX ? (udi_ubit32_t)limit : TPM_MAX;
	/* so until the TPM says something else */
	rd->gap = rd->split = TRUE;
	udi_mem_alloc(got_mem, UDI_GCB(c->bind), rd->core.max + 1 + rd->chunk,
		      UDI_MEM_MOVABLE);
}

static void
bind_step(rdata_t *rd, udi_status_t st, udi_ubit32_t v)
{
	tpm_core_t *t = &rd->core;

	if (st != UDI_OK) {
		bind_fail(rd, "no TPM answers");
		return;
	}
	switch (rd->what) {
	case FOR_LOCALITY:
		get(rd, FOR_CAPABILITY, R_CAPABILITY, 4);
		return;
	case FOR_CAPABILITY:
		if (CAP_TYPE(v) != CAP_TYPE_I2C || v == 0xFFFFFFFFUL) {
			bind_fail(rd, "no TPM with the TCG's interface");
			return;
		}
		t->tpm2 = CAP_FAMILY(v) == CAP_FAMILY_2;
		rd->gap = (v & CAP_GAP) != 0;
		rd->split = (v & CAP_GAP_SR) != 0;
		put(rd, FOR_SUM, R_SUM_ENABLE, 1, 1);
		return;
	case FOR_SUM:
		get(rd, FOR_SUM_CHECK, R_SUM_ENABLE, 1);
		return;
	default:
		t->r_access = R_ACCESS;
		t->r_sts = R_STS;
		t->r_fifo = R_FIFO;
		t->r_id = R_ID;
		t->r_rev = R_REV;
		t->r_sum = v == 1 ? R_SUM : 0;
		tpm_core_probe(t);
		return;
	}
}

void
tpm_core_probed(tpm_core_t *t, udi_status_t st)
{
	rdata_t *rd = rdata_of(t);

	if (st != UDI_OK) {
		bind_fail(rd, "the TPM does not get ready");
		return;
	}
	udi_debug_printf("udi_tpm_i2c: TPM %s, vendor %04x device %04x rev %02x, %s\n",
			 t->tpm2 ? "2.0" : "1.2", (unsigned)(t->id & 0xFFFF),
			 (unsigned)(t->id >> 16), (unsigned)t->rev,
			 t->r_sum != 0 ? "checksums" : "no checksums");
	i2c_client_bound(&rd->c, UDI_OK);
}

/* ---- the end of a transfer or a pause ---------------------------------------------------- */

static void
access_ended(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t v = (udi_ubit32_t)rd->val[0] | (udi_ubit32_t)rd->val[1] << 8 |
			 (udi_ubit32_t)rd->val[2] << 16 | (udi_ubit32_t)rd->val[3] << 24;

	if (rd->what != FOR_CORE) {
		bind_step(rd, st, v);
		return;
	}
	rd->core.val = v;
	tpm_core_done(&rd->core, st);
}

static void
wait(rdata_t *rd, int part, udi_ubit32_t ms)
{
	rd->part = part;
	i2c_client_wait(&rd->c, ms);
}

/* All bytes of this transfer have been moved, and the pause is over. */
static void
moved(rdata_t *rd)
{
	rd->data += rd->n;
	rd->left -= rd->n;
	rd->tries = 0;
	if (rd->left > 0)
		transfer(rd);
	else
		access_ended(rd, UDI_OK);
}

void
i2c_client_done(i2c_client_t *c, udi_status_t st)
{
	rdata_t *rd = (rdata_t *)c;

	if (rd->what == FOR_SLEEP) {
		tpm_core_done(&rd->core, UDI_OK);
		return;
	}
	if ((st == UDI_STAT_NOT_RESPONDING || st == UDI_STAT_BUSY) && ++rd->tries < TRIES) {
		wait(rd, P_RETRY, RETRY_MS);
		return;
	}
	if (st != UDI_OK) {
		access_ended(rd, st == UDI_STAT_NOT_RESPONDING ? st : UDI_STAT_HW_PROBLEM);
		return;
	}
	switch (rd->part) {
	case P_RETRY:
		transfer(rd);
		return;
	case P_SELECT:
		wait(rd, P_SELECTED, GAP_MS);
		return;
	case P_SELECTED:
		rd->part = P_READ;
		i2c_client_start(c, c->address, 0, rd->n);
		return;
	case P_READ:
		udi_memcpy(rd->data, c->bytes + (rd->split ? 0 : 1), rd->n);
		break;
	case P_GAP:
		moved(rd);
		return;
	default:					/* P_WRITE */
		break;
	}
	if (rd->gap)
		wait(rd, P_GAP, GAP_MS);
	else
		moved(rd);
}

/* ---- management ----------------------------------------------------------------------------- */

void
tpm_core_stopped(tpm_core_t *t)
{
	rdata_t *rd = rdata_of(t);

	udi_debug_printf("udi_tpm_i2c: unbound after %u commands\n", (unsigned)t->n_commands);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	rd->mem = NULL;
	i2c_client_release(&rd->c, rd->unbind);
}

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

	tpm_core_enumerate(&rd->core, cb, level, OPS_GIO);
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
	rd->unbind = cb;
	tpm_core_stop(&rd->core);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 3, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	I2C_CLIENT_OPS(op_flags),
	{ OPS_GIO, I2C_META, UDI_GIO_PROVIDER_OPS_NUM, sizeof (tpm_chan_t),
	  (udi_ops_vector_t *)&tpm_core_gio_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	I2C_CLIENT_CBS,
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
