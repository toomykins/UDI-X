/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The I2C controller (IIC) of the PowerPC 4xx as a master, with the shared
 * operation (../common/i2c/i2c_gio.h).
 *
 * The controller moves 1 to 4 bytes at a time through a FIFO and makes START,
 * address and STOP itself. A part of a transfer that is not the last has CHT
 * (chain) set, and the last one before a repeated START has RPST. An interrupt
 * reports the end of a part. The driver then reads the status, so an interrupt
 * that comes late or twice does no harm.
 *
 * The last part is always a single byte. The chip does not need this. QEMU's
 * model does: without CHT it makes each byte of a part a transfer of its own.
 *
 * A transfer that has started is never cut short except by the timeout: a slave
 * could be left with half a command. The client's unbind waits for its end.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/gio/gio_platform.h"
#include "../common/gio/gio_platform_pio.h"
#include "../common/i2c/i2c_gio.h"
#include "ppc_soc.h"

/* Registers of 8 bits */
#define MDBUF		0x00	/* 4 bytes deep */
#define LMADR		0x04	/* the slave, in bits 7:1 */
#define HMADR		0x05
#define CNTL		0x06
#define  CNTL_HMT	0x80	/* halt */
#define  CNTL_COUNT(n)	(((n) - 1) << 4)
#define  CNTL_RPST	0x08	/* a repeated START follows */
#define  CNTL_CHT	0x04	/* more follows */
#define  CNTL_READ	0x02
#define  CNTL_PT	0x01	/* go */
#define MDCNTL		0x07
#define  MDCNTL_FMDB	0x40	/* empty MDBUF, clears itself */
#define  MDCNTL_EINT	0x04
#define  MDCNTL_EUBS	0x02	/* leave the unknown state after a reset */
#define STS		0x08
#define  STS_MDBS	0x20	/* there is something in MDBUF */
#define  STS_SCMP	0x08	/* write 1 to clear */
#define  STS_ERR	0x04
#define  STS_IRQA	0x02	/* write 1 to clear */
#define  STS_PT		0x01	/* not done yet */
#define EXTSTS		0x09
#define  EXTSTS_BCS	0x70	/* state of the bus */
#define  EXTSTS_FREE	0x40
#define  EXTSTS_LA	0x04	/* arbitration was lost */
#define  EXTSTS_CLEAR	0x8F	/* all that can be cleared */
#define LSADR		0x0A
#define HSADR		0x0B
#define CLKDIV		0x0C
#define INTRMSK		0x0D
#define  INTRMSK_ALL	0x07	/* incomplete, aborted, complete */
#define XFRCNT		0x0E
#define  XFRCNT_MASTER	0x07
#define XTCNTLSS	0x0F
#define  XTCNTLSS_CLEAR	0xF0
#define  XTCNTLSS_SRST	0x01
#define DIRECTCNTL	0x10	/* the lines, by hand */
#define  DIRECT_SDA	0x08
#define  DIRECT_SCL	0x04
#define  DIRECT_HIGH	0x03	/* both are high */
#define REG_SIZE	0x11

#define CLOCK_MIN	20000000UL
#define CLOCK_MAX	150000000UL

/* A byte takes 0.1 ms, and an SMBus slave may stretch the clock for 25 ms. */
#define TIMEOUT_US	50000

#define XFER_MAX	1024

/* The memory block */
#define M_CLKDIV	0	/* in and out */
#define M_LMADR		1	/* L_GO */
#define M_CNTL		2
#define M_OUT		3	/* bytes to put into MDBUF */
#define M_AT		4	/* where they are, and where those read go */
#define M_IN		5	/* L_TAKE: how many */
#define M_STS		6
#define M_EXTSTS	7
#define M_XFRCNT	8
#define M_DATA		9	/* XFER_MAX bytes: those to send, then those read */
#define M_BYTES		(M_DATA * 4 + XFER_MAX)

#define L_INIT		1
#define L_GO		2
#define L_STATUS	3
#define L_TAKE		4
#define L_HALT		5

#define GET(word, reg)	IMM(R1, 0), IN(R1, B1, reg), STORE(word, R1)
#define SET(reg, v)	IMM(R1, v), OUT(R1, B1, reg)
#define STATUS		GET(M_STS, STS), GET(M_EXTSTS, EXTSTS), GET(M_XFRCNT, XFRCNT)
/* What an earlier transfer has left in MDBUF would be sent, or taken for new.
 * QEMU keeps what was sent there. */
#define FLUSH(label) \
	IMM(R1, 0), IN(R1, B1, STS), ANDI(R1, STS_MDBS), SKIPNZ(R1), BR((label) + 1), \
	SET(MDCNTL, MDCNTL_FMDB | MDCNTL_EINT | MDCNTL_EUBS), \
	IMM(R2, 10), IMM(R3, 1), \
	LABEL(label), \
	IN(R1, B1, MDCNTL), ANDI(R1, MDCNTL_FMDB), SKIPNZ(R1), BR((label) + 1), \
	DELAY(1), SUB(R2, R3), SKIPZ(R2), BR(label), \
	LABEL((label) + 1)

static udi_pio_trans_t reg_list[] = {
	LABEL(L_INIT),
	SET(XTCNTLSS, XTCNTLSS_SRST),
	/* If a slave holds SDA it waits for the rest of a byte. It gets up to 9
	 * clocks. */
	IMM(R2, 9), IMM(R3, 1),
	LABEL(10),
	IMM(R1, 0), IN(R1, B1, DIRECTCNTL), ANDI(R1, DIRECT_HIGH),
	IMM(R4, DIRECT_HIGH), XOR(R1, R4), SKIPNZ(R1), BR(11),
	SET(DIRECTCNTL, DIRECT_SDA), DELAY(5),
	SET(DIRECTCNTL, DIRECT_SDA | DIRECT_SCL), DELAY(5),
	SUB(R2, R3), SKIPZ(R2), BR(10),
	LABEL(11),
	SET(XTCNTLSS, 0),
	/* A master with 7-bit addresses that nobody can address */
	SET(CNTL, 0), SET(HMADR, 0), SET(HSADR, 0), SET(LSADR, 0),
	LOAD(R1, M_CLKDIV), OUT(R1, B1, CLKDIV), GET(M_CLKDIV, CLKDIV),
	/* Forget what was, and only then let it work and interrupt. */
	SET(XFRCNT, 0), SET(XTCNTLSS, XTCNTLSS_CLEAR),
	SET(EXTSTS, EXTSTS_CLEAR), SET(STS, STS_SCMP | STS_IRQA),
	SET(INTRMSK, INTRMSK_ALL),
	SET(MDCNTL, MDCNTL_FMDB | MDCNTL_EINT | MDCNTL_EUBS),
	ENDI(0),

	LABEL(L_GO),
	FLUSH(12),
	SET(STS, STS_SCMP | STS_IRQA),
	LOAD(R1, M_LMADR), OUT(R1, B1, LMADR),
	LOAD(R0, M_AT), LOAD(R2, M_OUT), IMM(R3, 1),
	LABEL(14),
	SKIPNZ(R2), BR(15),
	LOAD_AT(R1, B1, R0), OUT(R1, B1, MDBUF),
	ADD(R0, R3), SUB(R2, R3), BR(14),
	LABEL(15),
	LOAD(R1, M_CNTL), OUT(R1, B1, CNTL),
	LABEL(L_STATUS),
	STATUS,
	ENDI(0),

	LABEL(L_TAKE),
	LOAD(R0, M_AT), LOAD(R2, M_IN), IMM(R3, 1),
	LABEL(16),
	SKIPNZ(R2), ENDI(0),
	IN(R1, B1, MDBUF), STORE_AT(R0, B1, R1),
	ADD(R0, R3), SUB(R2, R3), BR(16),

	/* End what is still going on, and wait up to 0.25 ms for the STOP. */
	LABEL(L_HALT),
	FLUSH(17),
	SET(EXTSTS, EXTSTS_CLEAR),
	IMM(R2, 50), IMM(R3, 1),
	GET(M_EXTSTS, EXTSTS),
	ANDI(R1, EXTSTS_BCS), IMM(R4, EXTSTS_FREE), XOR(R1, R4), SKIPNZ(R1), BR(20),
	SET(CNTL, CNTL_HMT),
	LABEL(19),
	GET(M_EXTSTS, EXTSTS),
	ANDI(R1, EXTSTS_BCS), IMM(R4, EXTSTS_FREE), XOR(R1, R4), SKIPNZ(R1), BR(20),
	DELAY(5), SUB(R2, R3), SKIPZ(R2), BR(19),
	LABEL(20),
	SET(STS, STS_SCMP | STS_IRQA),
	ENDI(0)
};

/* The preprocessing only ends the interrupt. */
static udi_pio_trans_t intr_list[] = {
	INTR_BEGIN,
	IMM(R0, 0), IN(R0, B1, STS), ANDI(R0, STS_IRQA),
	SKIPNZ(R0), BR(9),
	IMM(R0, STS_IRQA), OUT(R0, B1, STS),
	ENDI(0),
	INTR_UNCLAIMED(9)
};

enum { S_IDLE, S_GO, S_WAIT, S_TAKE, S_HALT, S_RESET };

static void
init_chip(gio_platform_t *p, int step)
{
	((ppc_soc_t *)p)->u.iic.step = step;
	/* The table in the manual, and its continuation */
	p->mem[M_CLKDIV] = (p->clock_hz + 9999999UL) / 10000000UL - 1;
	gio_platform_io(p, L_INIT);
}

static void
iic_probe(gio_platform_t *p)
{
	if (p->clock_hz < CLOCK_MIN || p->clock_hz > CLOCK_MAX) {
		gio_platform_probed(p, "no usable clock-frequency");
		return;
	}
	init_chip(p, S_RESET);
}

/* ---- a transfer -------------------------------------------------------------------- */

/* Send or receive the next bytes. */
static void
next_part(gio_platform_t *p)
{
	iic_state_t *t = &((ppc_soc_t *)p)->u.iic;
	udi_ubit32_t left = (t->reading ? t->n_in : t->n_out) - t->pos;
	udi_boolean_t last;
	udi_ubit32_t cntl;

	t->part = left == 1 ? 1 : left > 4 ? 4 : left - 1;
	if (t->reading && t->counted && t->pos == 0)
		t->part = 1;		/* it says how much there is */
	last = t->part == left;
	cntl = CNTL_PT | CNTL_COUNT(t->part);
	if (t->reading)
		cntl |= CNTL_READ;
	if (!last)
		cntl |= CNTL_CHT;
	else if (!t->reading && t->n_in != 0)
		cntl |= CNTL_RPST;
	p->mem[M_CNTL] = cntl;
	p->mem[M_OUT] = t->reading ? 0 : t->part;
	p->mem[M_IN] = t->part;
	p->mem[M_AT] = M_DATA * 4 + t->pos + (t->reading ? t->n_out : 0);
	t->seen = t->expired = FALSE;
	t->step = S_GO;
	gio_platform_timer(p, TIMEOUT_US);
	gio_platform_io(p, L_GO);
}

static void
iic_start(gio_platform_t *p)
{
	iic_state_t *t = &((ppc_soc_t *)p)->u.iic;
	const udi_gio_rw_params_t *params = gio_platform_params(p);
	udi_size_t len = gio_platform_length(p);
	udi_ubit32_t lo = params->offset_lo, out = params->offset_hi;
	udi_status_t st = UDI_OK;

	if (p->gio.req->op != I2C_GIO_OP_XFER)
		st = UDI_STAT_NOT_SUPPORTED;
	else if ((lo & ~(I2C_GIO_ADDR | I2C_GIO_COUNTED)) != 0 || len > XFER_MAX ||
		 out > len ||
		 ((lo & I2C_GIO_COUNTED) != 0 && len - out != 1 + I2C_GIO_BLOCK_MAX))
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (len == 0)		/* an address without data */
		st = UDI_STAT_NOT_SUPPORTED;
	if (st != UDI_OK) {
		gio_platform_done(p, st);
		return;
	}
	if (out != 0)
		udi_buf_read(p->gio.req->data_buf, 0, out, &p->mem[M_DATA]);
	p->mem[M_LMADR] = (lo & I2C_GIO_ADDR) << 1;
	t->counted = (lo & I2C_GIO_COUNTED) != 0;
	t->n_out = out;
	t->n_in = (udi_ubit32_t)len - out;
	t->reading = out == 0;
	t->pos = 0;
	t->result = UDI_OK;
	next_part(p);
}

/* The controller is ready for the next transfer. */
static void
transfer_over(gio_platform_t *p)
{
	iic_state_t *t = &((ppc_soc_t *)p)->u.iic;

	t->step = S_IDLE;
	if (t->result != UDI_OK || t->n_in == 0)
		gio_platform_done(p, t->result);
	else
		gio_platform_reply(p, &p->mem[M_DATA], t->n_out + t->n_in);
}

static void
halt(gio_platform_t *p, udi_status_t why)
{
	iic_state_t *t = &((ppc_soc_t *)p)->u.iic;

	t->result = why;
	t->step = S_HALT;
	gio_platform_io(p, L_HALT);
}

/* A part has been moved. */
static void
part_done(gio_platform_t *p)
{
	iic_state_t *t = &((ppc_soc_t *)p)->u.iic;
	udi_ubit32_t count;

	t->pos += t->part;
	if (t->reading && t->counted && t->pos == 1) {
		count = ((udi_ubit8_t *)&p->mem[M_DATA])[t->n_out];
		t->n_in = 1 + count;
		if (count == 0 || count > I2C_GIO_BLOCK_MAX) {
			/* The count is acknowledged, so one more has to come. */
			t->result = UDI_STAT_DATA_ERROR;
			t->n_in = 2;
		}
	}
	if (t->pos == (t->reading ? t->n_in : t->n_out)) {
		if (t->reading || t->n_in == 0) {
			transfer_over(p);
			return;
		}
		t->reading = TRUE;
		t->pos = 0;
	}
	next_part(p);
}

/* The status is here. Is the part done, and how? */
static void
look(gio_platform_t *p)
{
	iic_state_t *t = &((ppc_soc_t *)p)->u.iic;
	udi_ubit32_t sts = p->mem[M_STS];

	if ((sts & STS_PT) != 0 || ((sts & STS_IRQA) != 0 && !t->expired)) {
		if (t->expired) {
			udi_debug_printf("udi_ppc_soc: a transfer with 0x%02x takes too long\n",
					 (unsigned)(p->mem[M_LMADR] >> 1));
			halt(p, UDI_STAT_TIMEOUT);
			return;
		}
		/* Look again when the interrupt comes, or if one came
		 * since the status was read. */
		t->step = S_WAIT;
		if (t->seen) {
			t->seen = FALSE;
			t->step = S_GO;
			gio_platform_io(p, L_STATUS);
		}
		return;
	}
	gio_platform_timer_stop(p);
	if ((sts & STS_ERR) != 0 || (p->mem[M_XFRCNT] & XFRCNT_MASTER) != t->part) {
		halt(p, (p->mem[M_EXTSTS] & EXTSTS_LA) != 0 ? UDI_STAT_ABORTED :
			UDI_STAT_NOT_RESPONDING);
		return;
	}
	if (t->reading) {
		t->step = S_TAKE;
		gio_platform_io(p, L_TAKE);
	} else
		part_done(p);
}

static void
iic_io_done(gio_platform_t *p, udi_status_t st, udi_ubit16_t result)
{
	iic_state_t *t = &((ppc_soc_t *)p)->u.iic;
	udi_boolean_t works;

	(void)result;
	if (!t->bound) {
		t->step = S_IDLE;
		works = st == UDI_OK && p->mem[M_CLKDIV] ==
			(p->clock_hz + 9999999UL) / 10000000UL - 1;
		t->bound = works;
		p->gio.size_lo = XFER_MAX;
		gio_platform_probed(p, works ? NULL : "nothing there");
		return;
	}
	if (st != UDI_OK) {
		/* The registers are out of reach, so there is no more to do. */
		gio_platform_timer_stop(p);
		t->result = UDI_STAT_HW_PROBLEM;
		transfer_over(p);
		return;
	}
	switch (t->step) {
	case S_GO:
		look(p);
		return;
	case S_TAKE:
		part_done(p);
		return;
	case S_HALT:
		/* After a loss the bus is the other master's. */
		if (t->result == UDI_STAT_TIMEOUT ||
		    ((p->mem[M_EXTSTS] & EXTSTS_BCS) != EXTSTS_FREE &&
		     t->result != UDI_STAT_ABORTED)) {
			udi_debug_printf("udi_ppc_soc: reset of the I2C controller\n");
			init_chip(p, S_RESET);
			return;
		}
		/* FALLTHROUGH */
	default:
		transfer_over(p);
		return;
	}
}

static void
iic_interrupt(gio_platform_t *p, udi_intr_event_cb_t *cb)
{
	iic_state_t *t = &((ppc_soc_t *)p)->u.iic;

	udi_intr_event_rdy(cb);
	if (t->step == S_WAIT) {
		t->step = S_GO;
		gio_platform_io(p, L_STATUS);
	} else
		t->seen = TRUE;
}

static void
iic_expired(gio_platform_t *p)
{
	iic_state_t *t = &((ppc_soc_t *)p)->u.iic;

	/* If the part is done after all, only its interrupt is missing. */
	t->expired = TRUE;
	if (t->step == S_WAIT) {
		t->step = S_GO;
		gio_platform_io(p, L_STATUS);
	}
}

const gio_platform_kind_t ppc4xx_iic = {
	"ibm,iic", I2C_GIO_TYPE,
	reg_list, NELEM(reg_list), UDI_PIO_BIG_ENDIAN, REG_SIZE, M_BYTES,
	intr_list, NELEM(intr_list), TRUE, FALSE, 0,
	iic_probe, iic_start, iic_io_done, iic_interrupt, iic_expired, NULL
};
