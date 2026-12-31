/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The 8 KiB of NVRAM of a Power Macintosh as plain bytes, 1 to 16 registers
 * apart: UDI_GIO_OP_READ and UDI_GIO_OP_WRITE at any offset. The bytes that are
 * written are read back. A long request is done in parts, and if the client
 * unbinds only the part that is on its way is finished.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/gio/gio_platform.h"
#include "../common/gio/gio_platform_pio.h"
#include "macio_misc.h"

#define NVRAM_SIZE	0x2000
#define STRIDE_MAX	16
#define PART		512	/* bytes in one transaction */
#define PAUSE_US	10	/* between two, for the others in this region */

/* The memory block */
#define M_REG		0	/* the first register */
#define M_STRIDE	1
#define M_COUNT		2
#define M_DATA		3	/* PART bytes that are read or written */
#define M_BACK		(M_DATA + PART / 4)	/* and those read back */
#define M_BYTES		(M_BACK * 4 + PART)

#define L_READ		1
#define L_WRITE		2

/* Read M_COUNT bytes to the address at. The labels are n and n + 1. */
#define READ_BYTES(at, n) \
	LOAD(R0, M_REG), LOAD(R3, M_STRIDE), LOAD(R2, M_COUNT), \
	IMM(R1, (at) * 4), IMM(R5, 1), \
	LABEL(n), \
	SKIPNZ(R2), BR((n) + 1), \
	IN_AT(R4, B1, R0), STORE_AT(R1, B1, R4), \
	ADD(R0, R3), ADD(R1, R5), SUB(R2, R5), BR(n), \
	LABEL((n) + 1)

static udi_pio_trans_t reg_list[] = {
	LABEL(L_READ),
	READ_BYTES(M_DATA, 10),
	ENDI(0),

	LABEL(L_WRITE),
	LOAD(R0, M_REG), LOAD(R3, M_STRIDE), LOAD(R2, M_COUNT),
	IMM(R1, M_DATA * 4), IMM(R5, 1),
	LABEL(12),
	SKIPNZ(R2), BR(13),
	LOAD_AT(R4, B1, R1), OUT_AT(R4, B1, R0),
	ADD(R0, R3), ADD(R1, R5), SUB(R2, R5), BR(12),
	LABEL(13),
	READ_BYTES(M_BACK, 14),
	ENDI(0)
};

/* Nothing short of a write shows whether the memory is there, so the device's
 * node has to be right. */
static void
nvram_probe(gio_platform_t *p)
{
	macio_misc_t *m = (macio_misc_t *)p;
	udi_ubit32_t stride = p->reg_size / NVRAM_SIZE;

	if (p->reg_size % NVRAM_SIZE != 0 || stride > STRIDE_MAX ||
	    (stride & (stride - 1)) != 0) {
		gio_platform_probed(p, "an odd size");
		return;
	}
	m->stride = (udi_ubit8_t)stride;
	p->gio.size_lo = NVRAM_SIZE;
	gio_platform_probed(p, NULL);
}

/* Move the next part of the request. */
static void
next_part(gio_platform_t *p)
{
	macio_misc_t *m = (macio_misc_t *)p;
	udi_size_t left = gio_platform_length(p) - m->done;

	m->part = left < PART ? (udi_ubit32_t)left : PART;
	p->mem[M_REG] = (gio_platform_params(p)->offset_lo + m->done) * m->stride;
	p->mem[M_STRIDE] = m->stride;
	p->mem[M_COUNT] = m->part;
	if (p->gio.req->op == UDI_GIO_OP_WRITE)
		udi_buf_read(p->gio.req->data_buf, m->done, m->part, &p->mem[M_DATA]);
	gio_platform_io(p, p->gio.req->op == UDI_GIO_OP_WRITE ? L_WRITE : L_READ);
}

static void
nvram_start(gio_platform_t *p)
{
	const udi_gio_rw_params_t *params = gio_platform_params(p);
	udi_status_t st = UDI_OK;

	if (p->gio.req->op != UDI_GIO_OP_READ && p->gio.req->op != UDI_GIO_OP_WRITE)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (params->offset_hi != 0 || params->offset_lo > NVRAM_SIZE ||
		 gio_platform_length(p) > NVRAM_SIZE - params->offset_lo)
		st = UDI_STAT_NOT_UNDERSTOOD;
	if (st != UDI_OK) {
		gio_platform_done(p, st);
		return;
	}
	((macio_misc_t *)p)->done = 0;
	if (gio_platform_length(p) == 0)
		gio_platform_done(p, UDI_OK);
	else
		next_part(p);
}

static void
stored(udi_cb_t *gcb, udi_buf_t *buf)
{
	gio_platform_t *p = ((gio_child_chan_t *)gcb->context)->rdata;
	macio_misc_t *m = (macio_misc_t *)p;

	p->gio.req->data_buf = buf;
	m->done += m->part;
	if (m->done == gio_platform_length(p))
		gio_platform_done(p, UDI_OK);
	else
		gio_platform_timer(p, PAUSE_US);
}

static void
nvram_expired(gio_platform_t *p)
{
	if (p->child_unbind != NULL)
		gio_platform_done(p, UDI_STAT_TERMINATED);
	else
		next_part(p);
}

static void
nvram_io_done(gio_platform_t *p, udi_status_t st, udi_ubit16_t result)
{
	macio_misc_t *m = (macio_misc_t *)p;
	const udi_ubit8_t *data = (const udi_ubit8_t *)&p->mem[M_DATA];

	(void)result;
	if (st != UDI_OK)
		gio_platform_done(p, UDI_STAT_HW_PROBLEM);
	else if (p->gio.req->op == UDI_GIO_OP_READ)
		udi_buf_write(stored, UDI_GCB(p->gio.req), data, m->part,
			      p->gio.req->data_buf, m->done, m->part, UDI_NULL_BUF_PATH);
	else if (udi_memcmp(data, &p->mem[M_BACK], m->part) != 0)
		gio_platform_done(p, UDI_STAT_DATA_ERROR);
	else
		stored(UDI_GCB(p->gio.req), p->gio.req->data_buf);
}

const gio_platform_kind_t macio_nvram = {
	"udi,macio-nvram", "nvram",
	reg_list, NELEM(reg_list), UDI_PIO_LITTLE_ENDIAN, NVRAM_SIZE, M_BYTES,
	NULL, 0, FALSE, FALSE, 0,
	nvram_probe, nvram_start, nvram_io_done, NULL, nvram_expired, NULL
};
