/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The two registers in the FPGA of the 405EP evaluation board: LEDs, and
 * how clocks, PCI and flash are set up. See bubinga_fpga_gio.h.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/gio/gio_platform.h"
#include "../common/gio/gio_platform_pio.h"
#include "bubinga_fpga_gio.h"
#include "ppc_soc.h"

#define REGS		2

/* The memory block, for register n */
#define M_VALUE(n)	(n)		/* L_READ */
#define M_TOUCH(n)	(2 + (n))	/* L_WRITE: 0 leaves it alone */
#define M_KEEP(n)	(4 + (n))	/* bits that stay */
#define M_SET(n)	(6 + (n))
#define M_WORDS		8

#define L_READ		1
#define L_WRITE		2

#define READ(n)		IMM(R0, 0), IN(R0, B1, n), STORE(M_VALUE(n), R0)
#define WRITE(n, label)	\
	LOAD(R0, M_TOUCH(n)), SKIPNZ(R0), BR(label), \
	IN(R0, B1, n), \
	LOAD(R1, M_KEEP(n)), AND(R0, R1), LOAD(R1, M_SET(n)), OR(R0, R1), \
	OUT(R0, B1, n), \
	LABEL(label)

static udi_pio_trans_t reg_list[] = {
	LABEL(L_READ),
	READ(0), READ(1),
	ENDI(0),

	LABEL(L_WRITE),
	WRITE(0, 10), WRITE(1, 11),
	ENDI(0)
};

static void
fpga_probe(gio_platform_t *p)
{
	gio_platform_io(p, L_READ);
}

static void
fpga_start(gio_platform_t *p)
{
	const udi_gio_rw_params_t *params = gio_platform_params(p);
	udi_size_t len = gio_platform_length(p), i;
	udi_ubit32_t n = params->offset_lo;
	udi_boolean_t valid = n < REGS && params->offset_hi == 0 && len != 0;
	udi_ubit8_t b[2];
	udi_status_t st = UDI_STAT_NOT_UNDERSTOOD;
	udi_index_t label = L_WRITE;

	p->mem[M_TOUCH(0)] = p->mem[M_TOUCH(1)] = FALSE;
	switch (p->gio.req->op) {
	case UDI_GIO_OP_READ:
		label = L_READ;
		if (valid && len <= REGS - n)
			st = UDI_OK;
		break;
	case UDI_GIO_OP_WRITE:
		if (!valid || len > REGS - n)
			break;
		udi_buf_read(p->gio.req->data_buf, 0, len, b);
		for (i = 0; i < len; i++) {
			p->mem[M_TOUCH(n + i)] = TRUE;
			p->mem[M_KEEP(n + i)] = 0;
			p->mem[M_SET(n + i)] = b[i];
		}
		st = UDI_OK;
		break;
	case BUBINGA_FPGA_GIO_OP_UPDATE:
		if (!valid || len != 2)
			break;
		udi_buf_read(p->gio.req->data_buf, 0, 2, b);
		p->mem[M_TOUCH(n)] = TRUE;
		p->mem[M_KEEP(n)] = (udi_ubit8_t)~b[0];
		p->mem[M_SET(n)] = b[0] & b[1];
		st = UDI_OK;
		break;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
		break;
	}
	if (st != UDI_OK)
		gio_platform_done(p, st);
	else
		gio_platform_io(p, label);
}

static void
fpga_io_done(gio_platform_t *p, udi_status_t st, udi_ubit16_t result)
{
	(void)result;
	if (p->gio.req == NULL) {	/* the probe */
		p->gio.size_lo = REGS;
		gio_platform_probed(p, st != UDI_OK ||
			(p->mem[M_VALUE(0)] == 0xFF && p->mem[M_VALUE(1)] == 0xFF) ?
			"nothing there" : NULL);
		return;
	}
	if (st != UDI_OK) {
		gio_platform_done(p, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (p->gio.req->op != UDI_GIO_OP_READ) {
		gio_platform_done(p, UDI_OK);
		return;
	}
	p->word[0] = (udi_ubit8_t)p->mem[M_VALUE(0)];
	p->word[1] = (udi_ubit8_t)p->mem[M_VALUE(1)];
	gio_platform_reply(p, p->word + gio_platform_params(p)->offset_lo,
			   gio_platform_length(p));
}

const gio_platform_kind_t bubinga_fpga = {
	"udi,bubinga-fpga", BUBINGA_FPGA_GIO_TYPE,
	reg_list, NELEM(reg_list), UDI_PIO_BIG_ENDIAN, REGS, M_WORDS * 4,
	NULL, 0, FALSE, FALSE, 0,
	fpga_probe, fpga_start, fpga_io_done, NULL, NULL, NULL
};
