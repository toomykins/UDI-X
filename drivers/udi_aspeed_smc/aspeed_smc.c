/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_aspeed_smc/aspeed_smc.c -- UDI driver for the flash memory (FMC)
 * and SPI controllers of ASPEED's AST2400, AST2500, AST2600 and AST1030, a
 * udi_gio provider with the operations in common/spi/spi_gio.h and
 * spi_flash_gio.h. See PROVENANCE.md. One region, strict C90.
 *
 * Each chip select has a control register and a window onto memory. The
 * register's mode says what an access to the window does:
 *
 *   user mode   The chip select is active as long as software wants. A write
 *               clocks bytes out and a read clocks bytes in, at any address.
 *   read mode   A read makes a whole flash command by itself, with the address
 *               that was read. The DMA engine reads the window like this too.
 *
 * SEND and RECEIVE use the first, READ_FLASH the second. The processor waits
 * for the bytes of every access, so a trans list moves only CHUNK bytes.
 *
 * There is one interrupt, for the end of a DMA transfer. A timer covers
 * controllers without it.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/spi/spi_flash_gio.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2
#define OPS_INTR	3

#define CB_BUS_BIND	1
#define CB_INTR_ATTACH	2
#define CB_INTR_EVENT	3
#define CB_INTR_DETACH	4
#define CB_GCB		5

/* Registers, 32 bits wide. The AST2400's SPI controller has only the first and
 * the control register, at 0x04. */
#define R_CONF		0x00
#define  CONF_TYPE(cs)	((cs) * 2)	/* AST2400 and AST2500 FMC: kind of flash */
#define  TYPE_SPI	2UL
#define  CONF_WE	16		/* 1 bit per chip select: writes allowed */
#define R_ADDR4		0x04		/* 1 bit per chip select: 4 address bytes */
#define R_INTR		0x08
#define  INTR_DMA_EN	0x0008UL
#define  INTR_DMA	0x0800
#define R_CTRL		0x10
#define  CTRL_COMMAND	16
#define  CTRL_DUMMY2	14		/* bit 2 of the number of dummy bytes */
#define  CTRL_ADDR4	0x2000UL	/* AST2400 SPI only */
#define  CTRL_SLOW	0x2000UL	/* AST2500: 4 times the divisor */
#define  CTRL_DIV16	24		/* AST2600, AST1030: + 16 times this */
#define  CTRL_DIV	8
#define  CTRL_DUMMY	6		/* bits 1 and 0 of it */
#define  CTRL_STOP	4UL		/* user mode: chip select idle */
#define  CTRL_MODE	3UL
#define   MODE_READ	1UL		/* with the command in this register */
#define   MODE_WRITE	2UL
#define   MODE_USER	3UL
#define R_SEG		0x30		/* where a chip select's window is */
#define R_DMA_CTRL	0x80
#define  DMA_REQUEST	0x80000000UL
#define  DMA_GRANT	0x40000000UL
#define  DMA_ENABLE	1UL
#define  DMA_ASK_HIGH	0xAEED		/* in bits 31:16: ask for the engine, */
#define  DMA_LEAVE_HIGH	0xDEEA		/* which others use too, and return it */
#define R_DMA_FLASH	0x84
#define R_DMA_RAM	0x88
#define R_DMA_LEN	0x8C
#define REG_SIZE	0x90
#define REG_SIZE_SMALL	0x08

#define DMA_ASK		((udi_ubit32_t)DMA_ASK_HIGH << 16)
#define DMA_LEAVE	((udi_ubit32_t)DMA_LEAVE_HIGH << 16)

#define MAX_CS		5
#define MB		0x100000UL
#define XFER_MAX	65536UL
#define CHUNK		256		/* bytes per trans list */
#define DMA_SIZE	16384UL
#define DMA_MIN		256UL		/* less is not worth an interrupt */
#define EVENT_CBS	2
#define LOOKS		16
#define COMPAT_SIZE	64

/* Above AHB clock / 5 the controller needs a read delay that has to be found
 * by experiment (R 0x94). This driver does not do that and stays below. */
#define DIV_MIN		6UL

/* ---- the kinds --------------------------------------------------------------- */

typedef struct {
	const char	*compatible;
	udi_ubit8_t	max_cs;
	udi_ubit8_t	sure_cs;	/* every one of this name has them */
	udi_ubit16_t	flags;
	udi_ubit32_t	max_div;
	/* What the DMA engine adds to the processor's addresses */
	udi_ubit32_t	dma_flash, dma_ram;
	/* The bit that all of its RAM addresses have. The engine's address
	 * register may leave it out. */
	udi_ubit32_t	ram_bit;
} kind_t;

#define K_SMALL		0x01		/* the AST2400's SPI controller */
#define K_TYPE		0x02		/* CONF_TYPE */
#define K_ABSOLUTE	0x04		/* R_SEG: 8 MB units, processor addresses */
#define K_HALF_MB	0x08		/* R_SEG: bit 19 counts */
#define K_SLOW		0x10		/* CTRL_SLOW */
#define K_NEW		0x20		/* AST2600 or AST1030 */
#define K_DMA		0x40

static const kind_t kinds[] = {
	{ "aspeed,ast2400-fmc", 5, 5, K_TYPE | K_ABSOLUTE | K_DMA, 16, 0, 0, 0x40000000UL },
	{ "aspeed,ast2400-spi", 1, 1, K_SMALL, 16, 0, 0, 0 },
	{ "aspeed,ast2500-fmc", 3, 3, K_TYPE | K_ABSOLUTE | K_SLOW | K_DMA, 64, 0, 0,
	  0x80000000UL },
	{ "aspeed,ast2500-spi", 2, 2, K_ABSOLUTE | K_SLOW, 64, 0, 0, 0 },
	{ "aspeed,ast2600-fmc", 3, 3, K_NEW | K_DMA, 240, 0, 0, 0x80000000UL },
	/* the first has 2 and the second 3 */
	{ "aspeed,ast2600-spi", 3, 2, K_NEW | K_DMA, 240, 0, 0, 0x80000000UL },
	{ "aspeed,ast1030-fmc", 2, 2, K_NEW | K_HALF_MB | K_DMA, 240, 0xA0000000UL, 0x80000000UL,
	  0x80000000UL },
	{ "aspeed,ast1030-spi", 2, 2, K_NEW | K_DMA, 240, 0xA0000000UL, 0x80000000UL,
	  0x80000000UL }
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- PIO ------------------------------------------------------------------- */

/* words of the trans memory */
#define SCRIPT_MAX	32
#define M_COUNT		0
#define M_SCRIPT	1			/* (what, value) pairs */
#define M_OFFSET	(M_SCRIPT + 2 * SCRIPT_MAX)	/* in the window */
#define M_WORDS		(M_OFFSET + 1)
#define M_BYTES		(M_OFFSET + 2)		/* 0 to 3 more */
#define M_TAIL		(M_OFFSET + 3)		/* these, as bytes */
#define M_DATA		(M_OFFSET + 4)
#define MEM_SIZE	(M_DATA * 4 + CHUNK)

#define SCRIPT_READ	0x10000UL

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define MINUS(n)	((udi_ubit16_t)(0x10000L - (n)))
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* CPU register <- memory at the address in ra, and back */
#define LDM(ra, r)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (ra), B4, (r) }
#define STM(ra, r)	{ UDI_PIO_STORE + UDI_PIO_MEM + (ra), B4, (r) }
#define LOAD(r, w)	IMM(R6, (w) * 4), LDM(R6, r)
/* R3 items between the memory at R1 and the window at R2 */
#define REP(op, size, stride) \
	{ (op), (size), UDI_PIO_REP_ARGS(UDI_PIO_MEM, R1, 1, R2, (stride), R3) }

/* End the DMA transfer. This clears its status and takes the interrupt away.
 * With an arbiter the register listens to those who were granted the engine.
 * QEMU's SPI controllers of the AST2600 take the grant back when the transfer
 * is over, so ask again. */
#define DMA_END_PLAIN \
	IMM(R1, 0), OUT(R1, R_DMA_CTRL)
#define DMA_END_ASKED \
	IMM(R1, DMA_ASK_HIGH), SHL(R1, 16), OUT(R1, R_DMA_CTRL), \
	IMM(R1, 0), OUT(R1, R_DMA_CTRL), \
	IMM(R1, DMA_LEAVE_HIGH), SHL(R1, 16), OUT(R1, R_DMA_CTRL)

/* Read and write the registers in M_SCRIPT. */
static udi_pio_trans_t script_list[] = {
	LOAD(R5, M_COUNT),
	IMM(R2, M_SCRIPT * 4),
	LABEL(1),
	SKIPNZ(R5), ENDI(0),
	LDM(R2, R3), ADDI(R2, 4),
	MOV(R4, R3), ANDI(R4, 0xFF),
	SHR(R3, 16), SKIPZ(R3), BR(2),
	LDM(R2, R1), { UDI_PIO_OUT_IND + R1, B4, R4 },
	BR(3),
	LABEL(2),
	{ UDI_PIO_IN_IND + R1, B4, R4 }, STM(R2, R1),
	LABEL(3),
	ADDI(R2, 4), ADDI(R5, MINUS(1)),
	BR(1)
};

/* If the DMA transfer is over, end it and return 1. This and the interrupt's
 * list never run at the same time. Whoever finds the status set clears it, so
 * the end is seen once. */
#define POLL_LIST(dma_end) \
	IN(R0, R_INTR), ANDI(R0, INTR_DMA), SKIPNZ(R0), ENDI(0), \
	dma_end, \
	ENDI(1)

static udi_pio_trans_t poll_list[] = { POLL_LIST(DMA_END_PLAIN) };
static udi_pio_trans_t poll_asked_list[] = { POLL_LIST(DMA_END_ASKED) };

#define L_SEND		1	/* user mode */
#define L_RECEIVE	2	/* user mode */
#define L_READ		3	/* read mode, whole words */

/* Data is packed into words here, not by the processor's byte order. */
static udi_pio_trans_t window_list[] = {
	LABEL(L_SEND),
	IMM(R2, 0),
	IMM(R1, M_DATA * 4), LOAD(R3, M_WORDS), REP(UDI_PIO_REP_OUT_IND, B4, 0),
	IMM(R1, M_TAIL * 4), LOAD(R3, M_BYTES), REP(UDI_PIO_REP_OUT_IND, B1, 0),
	ENDI(0),
	LABEL(L_RECEIVE),
	IMM(R2, 0),
	IMM(R1, M_DATA * 4), LOAD(R3, M_WORDS), REP(UDI_PIO_REP_IN_IND, B4, 0),
	IMM(R1, M_TAIL * 4), LOAD(R3, M_BYTES), REP(UDI_PIO_REP_IN_IND, B1, 0),
	ENDI(0),
	LABEL(L_READ),
	LOAD(R2, M_OFFSET),
	IMM(R1, M_DATA * 4), LOAD(R3, M_WORDS), REP(UDI_PIO_REP_IN_IND, B4, 1),
	ENDI(0)
};

/* Interrupt preprocessing. A controller that is gone reads as ones: bit 31 is
 * not defined and otherwise 0. */
#define INTR_LIST(dma_end) \
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */ \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, \
	ENDI(0), \
	LABEL(1), LABEL(2), LABEL(3), \
	IN(R0, R_INTR), \
	MOV(R1, R0), SHR(R1, 31), SKIPZ(R1), BR(9), \
	MOV(R1, R0), ANDI(R1, INTR_DMA), SKIPNZ(R1), BR(9), \
	MOV(R1, R0), ANDI(R1, INTR_DMA_EN), SKIPNZ(R1), BR(9), \
	IMM(R1, 0), OUT(R1, R_INTR), \
	dma_end, \
	ENDI(1), \
	LABEL(9), \
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, \
	ENDI(0)

static udi_pio_trans_t intr_list[] = { INTR_LIST(DMA_END_PLAIN) };
static udi_pio_trans_t intr_asked_list[] = { INTR_LIST(DMA_END_ASKED) };

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;	/* the chip select */
} chan_t;

/* what the timer is for */
enum { WAIT_NONE, WAIT_GRANT, WAIT_DMA };
/* the attributes read at bind */
enum { A_KIND, A_CLOCK, A_WINDOW_SIZE, A_WINDOW, A_NUM_IRQ, A_NUM_CS,
       A_COMPATIBLE, A_MAX_HZ };

typedef struct {
	udi_pio_handle_t window;
	udi_ubit32_t	offset, size;	/* of it, in register set 1 */
	udi_ubit32_t	idle;		/* the control register between requests */
	udi_ubit32_t	max_hz;		/* 0: unknown */
	char		compatible[COMPAT_SIZE];
	udi_ubit8_t	compat_len;	/* 0: unknown */
	udi_boolean_t	bound;
	udi_gio_xfer_cb_t *q[SPI_GIO_QUEUE];
	udi_ubit8_t	q_head, q_n;
} cs_t;

typedef struct rdata rdata_t;
typedef void step_t(rdata_t *rd, udi_ubit16_t result);

struct rdata {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t regs, poll;
	udi_pio_handle_t intr_regs;	/* until the interrupt is attached */
	udi_ubit32_t	*mem;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_boolean_t	configured, running;

	int		attr;		/* A_xxx */
	udi_ubit32_t	attr_n;
	udi_ubit32_t	attr_value[COMPAT_SIZE / 4];
	char		attr_name[32];

	const kind_t	*kind;
	udi_ubit32_t	clock;
	udi_ubit32_t	windows, windows_size;	/* register set 1 */
	udi_boolean_t	know_windows;	/* where it is */
	udi_boolean_t	has_irq;
	udi_ubit32_t	n_cs;
	udi_ubit32_t	n_seg;		/* chip selects whose windows we know */
	cs_t		cs[MAX_CS];

	/* registers as they were, and new windows if some were closed */
	udi_ubit32_t	conf, intr, addr4, seg[MAX_CS], new_seg[MAX_CS];
	udi_boolean_t	move_windows;

	udi_boolean_t	dma;		/* the engine works */
	udi_dma_handle_t dma_handle;
	udi_boolean_t	have_dma_handle;
	udi_ubit8_t	*dma_mem;
	udi_ubit32_t	dma_address;

	udi_boolean_t	busy;		/* a trans list or a sync runs */
	step_t		*then;
	int		wait;		/* the timer runs for this */
	udi_ubit32_t	looks, wait_us;
	udi_boolean_t	dma_event;	/* its interrupt came */

	udi_gio_xfer_cb_t *cur;
	udi_ubit32_t	cur_cs;		/* also the last one served */
	udi_boolean_t	active;		/* a request, or cleaning up after it */
	udi_boolean_t	stop;		/* it has failed or its client is gone */
	udi_boolean_t	copying;	/* cur is in udi_buf_write() */
	udi_boolean_t	keep;
	udi_boolean_t	held;		/* cur_cs has the bus */
	udi_ubit32_t	held_lo, held_hz;	/* with these settings */
	udi_status_t	result;
	udi_boolean_t	send;
	udi_boolean_t	flash, window;	/* READ_FLASH, in read mode */
	udi_boolean_t	four;		/* with 4 address bytes */
	udi_boolean_t	try_dma;	/* it has not failed in this request */
	udi_ubit32_t	ctrl;		/* the control register's value */
	udi_ubit32_t	hz;
	udi_ubit32_t	address;
	udi_ubit32_t	len, done, part, skip;
	udi_ubit8_t	header[12];	/* READ_FLASH in user mode */
	udi_ubit32_t	header_len;
	udi_ubit8_t	bytes[CHUNK + 4];

	udi_gio_bind_cb_t *child_unbind;	/* waits for copying */
	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	n_intr, n_dma;
};

static void next(rdata_t *rd);
static void advance(rdata_t *rd);
static void teardown(rdata_t *rd);
static void bind_fail(rdata_t *rd, const char *why, udi_status_t st);

/* ---- trans lists ------------------------------------------------------------------ */

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	rd->busy = FALSE;
	if (st != UDI_OK) {
		udi_debug_printf("aspeedsmc: register access failed\n");
		if (rd->bound_cb != NULL) {
			bind_fail(rd, "access failed", UDI_STAT_CANNOT_BIND);
			return;
		}
		if (!rd->stop)
			rd->result = UDI_STAT_HW_PROBLEM;
		rd->stop = TRUE;
	}
	rd->then(rd, result);
}

static void
io(rdata_t *rd, udi_pio_handle_t h, udi_index_t label, step_t *then)
{
	udi_assert(!rd->busy);
	rd->busy = TRUE;
	rd->then = then;
	udi_pio_trans(io_done, rd->io_gcb, h, label, NULL, rd->mem);
}

static void
script(rdata_t *rd)
{
	rd->mem[M_COUNT] = 0;
}

static void
script_add(rdata_t *rd, udi_ubit32_t what, udi_ubit32_t value)
{
	udi_ubit32_t n = rd->mem[M_COUNT]++;

	udi_assert(n < SCRIPT_MAX);
	rd->mem[M_SCRIPT + 2 * n] = what;
	rd->mem[M_SCRIPT + 2 * n + 1] = value;
}

#define WRITE(rd, reg, value)	script_add(rd, reg, value)
#define READ(rd, reg)		script_add(rd, SCRIPT_READ | (reg), 0)
/* What the nth entry of the last script read, and its last entry */
#define GOT(rd, n)		((rd)->mem[M_SCRIPT + 2 * (n) + 1])
#define GOT_LAST(rd)		GOT(rd, (rd)->mem[M_COUNT] - 1)

static void
run_script(rdata_t *rd, step_t *then)
{
	io(rd, rd->regs, 0, then);
}

static udi_ubit32_t
ctrl_reg(rdata_t *rd, udi_ubit32_t cs)
{
	return (rd->kind->flags & K_SMALL ? 0x04 : R_CTRL) + 4 * cs;
}

/* Whatever the engine does, make it stop and give it back. */
static void
script_end_dma(rdata_t *rd, udi_boolean_t granted)
{
	if ((rd->kind->flags & K_NEW) && !granted)	/* see DMA_END_ASKED */
		WRITE(rd, R_DMA_CTRL, DMA_ASK);
	WRITE(rd, R_DMA_CTRL, 0);
	if (rd->kind->flags & K_NEW)
		WRITE(rd, R_DMA_CTRL, DMA_LEAVE);
}

/* ---- the timer ----------------------------------------------------------------- */

static void looked_at_grant(rdata_t *rd, udi_ubit16_t result);
static void polled(rdata_t *rd, udi_ubit16_t result);

static void
expired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	int was = rd->wait;

	rd->wait = WAIT_NONE;
	if (was == WAIT_GRANT) {
		script(rd);
		READ(rd, R_DMA_CTRL);
		run_script(rd, looked_at_grant);
	} else
		io(rd, rd->poll, 0, polled);
}

static void
stop_timer(rdata_t *rd)
{
	if (rd->wait != WAIT_NONE)
		udi_timer_cancel(rd->timer_gcb);
	rd->wait = WAIT_NONE;
}

static void
start_timer(rdata_t *rd, int wait, udi_ubit32_t us)
{
	udi_time_t t;

	t.seconds = us / 1000000UL;
	t.nanoseconds = us % 1000000UL * 1000;
	rd->wait = wait;
	udi_timer_start(expired, rd->timer_gcb, t);
}

/* ---- settings ------------------------------------------------------------------ */

/*
 * The bits for the fastest clock not above hz, which becomes that clock. Less
 * than 1 Hz does not count, or the limits that we report would be refused.
 * Returns FALSE if even the slowest is faster.
 */
static udi_boolean_t
divide(rdata_t *rd, udi_ubit32_t *hz, udi_ubit32_t *bits)
{
	/* what CTRL_DIV takes for divisors from 1 to 16 */
	static const udi_ubit8_t code[16] = {
		15, 7, 14, 6, 13, 5, 12, 4, 11, 3, 10, 2, 9, 1, 8, 0
	};
	udi_ubit32_t div;

	if (*hz == 0)
		return FALSE;
	div = *hz < rd->clock ? rd->clock / (*hz + 1) + 1 : 1;
	if (div > rd->kind->max_div)
		return FALSE;
	if (div < DIV_MIN)
		div = DIV_MIN;
	if (div > 16 && (rd->kind->flags & K_SLOW)) {
		div = (div + 3) / 4;
		*bits = CTRL_SLOW | (udi_ubit32_t)code[div - 1] << CTRL_DIV;
		div *= 4;
	} else
		*bits = (div - 1) / 16 << CTRL_DIV16 |
			(udi_ubit32_t)code[(div - 1) % 16] << CTRL_DIV;
	*hz = rd->clock / div;
	return TRUE;
}

static void
put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

/* The answer to SPI_GIO_OP_LIMITS, in rd->bytes. */
static void
limits(rdata_t *rd, udi_ubit32_t n)
{
	udi_ubit32_t max = rd->clock / DIV_MIN;

	if (rd->cs[n].max_hz != 0 && rd->cs[n].max_hz < max)
		max = rd->cs[n].max_hz;
	put32(rd->bytes + SPI_LIM_FLAGS, SPI_GIO_HOLD | SPI_LIM_F_HALF | SPI_LIM_F_FLASH);
	put32(rd->bytes + SPI_LIM_LENGTH, XFER_MAX);
	put32(rd->bytes + SPI_LIM_MIN_HZ, rd->clock / rd->kind->max_div);
	put32(rd->bytes + SPI_LIM_MAX_HZ, max);
	put32(rd->bytes + SPI_LIM_WORDS, 0x80);		/* 8 */
	put32(rd->bytes + SPI_LIM_CS, n);
}

/* Check SEND, RECEIVE or XFER, and work out the control register. */
static udi_status_t
prepare(rdata_t *rd, udi_gio_rw_params_t *params, udi_size_t len)
{
	cs_t *cs = &rd->cs[rd->cur_cs];
	udi_ubit32_t lo = params->offset_lo, hz = params->offset_hi, bits;

	bits = SPI_GIO_WORD_OF(lo);
	if ((lo & ~SPI_GIO_KNOWN) != 0 || bits > 32 ||
	    ((lo & SPI_GIO_HOLD) && (lo & (SPI_GIO_NO_CS | SPI_GIO_LOOP))))
		return UDI_STAT_NOT_UNDERSTOOD;
	if ((bits != 0 && bits != 8) ||
	    (lo & (SPI_GIO_CPHA | SPI_GIO_CPOL | SPI_GIO_NO_CS | SPI_GIO_LOOP)) ||
	    (rd->cur->op == SPI_GIO_OP_XFER && len != 0))
		return UDI_STAT_NOT_SUPPORTED;
	if (rd->held && ((lo ^ rd->held_lo) & ~SPI_GIO_HOLD || hz != rd->held_hz))
		return UDI_STAT_NOT_UNDERSTOOD;
	if (cs->max_hz != 0 && (hz == 0 || hz > cs->max_hz))
		hz = cs->max_hz;
	if (!divide(rd, &hz, &bits))
		return UDI_STAT_NOT_UNDERSTOOD;
	rd->ctrl = bits | MODE_USER;
	rd->hz = hz;
	rd->send = rd->cur->op == SPI_GIO_OP_SEND;
	rd->keep = (lo & SPI_GIO_HOLD) != 0;
	rd->flash = rd->window = FALSE;
	rd->header_len = 0;
	rd->held_lo = lo;
	rd->held_hz = params->offset_hi;
	return UDI_OK;
}

/* The same for READ_FLASH. */
static udi_status_t
prepare_flash(rdata_t *rd, udi_gio_rw_params_t *params, udi_size_t len)
{
	cs_t *cs = &rd->cs[rd->cur_cs];
	udi_ubit32_t how = params->offset_hi, hz = SPI_FLASH_KHZ(how), bits, n, i;
	udi_ubit32_t dummies = SPI_FLASH_DUMMIES(how);
	udi_boolean_t four = (how & SPI_FLASH_ADDR4) != 0;

	rd->address = params->offset_lo;
	/* 20 bits of kHz do not overflow */
	hz *= 1000;
	if (rd->held || SPI_FLASH_COMMAND(how) == 0 ||
	    (len != 0 && (udi_ubit32_t)len - 1 > (four ? 0xFFFFFFFFUL : 0xFFFFFFUL) - rd->address) ||
	    (!four && rd->address > 0xFFFFFFUL))
		return UDI_STAT_NOT_UNDERSTOOD;
	if (cs->max_hz != 0 && (hz == 0 || hz > cs->max_hz))
		hz = cs->max_hz;
	if (!divide(rd, &hz, &bits))
		return UDI_STAT_NOT_UNDERSTOOD;
	rd->hz = hz;
	rd->send = rd->keep = FALSE;
	rd->flash = TRUE;
	rd->four = four;
	rd->window = rd->address < cs->size && len <= cs->size - rd->address;
	rd->header_len = 0;
	if (rd->window) {
		rd->ctrl = bits | MODE_READ | SPI_FLASH_COMMAND(how) << CTRL_COMMAND |
			   (dummies & 3) << CTRL_DUMMY | dummies >> 2 << CTRL_DUMMY2;
		if (four && (rd->kind->flags & K_SMALL))
			rd->ctrl |= CTRL_ADDR4;
		return UDI_OK;
	}
	rd->ctrl = bits | MODE_USER;
	/* Not needed for commands made here, but QEMU's idea of the length of
	 * an address comes from this bit, like the other kinds' from R_ADDR4. */
	if (four && (rd->kind->flags & K_SMALL))
		rd->ctrl |= CTRL_ADDR4;
	n = 0;
	rd->header[n++] = (udi_ubit8_t)SPI_FLASH_COMMAND(how);
	if (four)
		rd->header[n++] = (udi_ubit8_t)(rd->address >> 24);
	rd->header[n++] = (udi_ubit8_t)(rd->address >> 16);
	rd->header[n++] = (udi_ubit8_t)(rd->address >> 8);
	rd->header[n++] = (udi_ubit8_t)rd->address;
	for (i = 0; i < dummies; i++)
		rd->header[n++] = 0xFF;
	rd->header_len = n;
	return UDI_OK;
}

/* ---- requests ------------------------------------------------------------------ */

/* Answer the current request, if its client still waits for it. */
static void
answer(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->cur;

	rd->cur = NULL;
	if (cb == NULL)
		return;
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
}

static udi_gio_xfer_cb_t *
dequeue(cs_t *cs)
{
	udi_gio_xfer_cb_t *cb = cs->q[cs->q_head];

	cs->q_head = (udi_ubit8_t)((cs->q_head + 1) % SPI_GIO_QUEUE);
	cs->q_n--;
	return cb;
}

/* The bus is free, or held. */
static void
finish(rdata_t *rd, udi_ubit16_t result)
{
	(void)result;
	rd->active = FALSE;
	answer(rd, rd->result);
	next(rd);
}

/* Make the chip select idle and restore what the request changed. */
static void
release(rdata_t *rd)
{
	udi_ubit32_t reg = ctrl_reg(rd, rd->cur_cs);

	rd->held = FALSE;
	script(rd);
	if (!rd->window)
		WRITE(rd, reg, rd->ctrl | CTRL_STOP);
	WRITE(rd, reg, rd->cs[rd->cur_cs].idle);
	if (rd->flash && !(rd->kind->flags & K_SMALL))
		WRITE(rd, R_ADDR4, rd->addr4);
	READ(rd, reg);			/* the writes have arrived */
	run_script(rd, finish);
}

static void
fail(rdata_t *rd, udi_status_t st)
{
	if (!rd->stop)
		rd->result = st;
	rd->stop = TRUE;
	release(rd);
}

/* A part of the data, or the limits, is in the client's buffer. */
static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	udi_gio_bind_cb_t *u = rd->child_unbind;

	rd->copying = FALSE;
	rd->cur->data_buf = buf;
	if (u != NULL) {
		rd->child_unbind = NULL;
		answer(rd, UDI_STAT_TERMINATED);
		rd->stop = TRUE;
		/* Its hold ends too, also if this was only the limits. */
		if (rd->active || rd->held) {
			rd->active = TRUE;
			release(rd);
		}
		udi_gio_unbind_ack(u);
		next(rd);
		return;
	}
	if (!rd->active) {			/* limits */
		answer(rd, UDI_OK);
		next(rd);
		return;
	}
	rd->done += rd->part;
	advance(rd);
}

static void
copy(rdata_t *rd, udi_ubit8_t *from, udi_ubit32_t n)
{
	rd->copying = TRUE;
	/* This may call back before it returns: nothing after it. */
	udi_buf_write(copied, UDI_GCB(rd->cur), from, n, rd->cur->data_buf,
		      rd->done, n, rd->path);
}

/* ---- data by the processor ------------------------------------------------------------ */

static void
sent(rdata_t *rd, udi_ubit16_t result)
{
	(void)result;
	if (rd->header_len != 0)
		rd->header_len = 0;
	else
		rd->done += rd->part;
	advance(rd);
}

static void
send(rdata_t *rd, udi_ubit32_t n)
{
	udi_ubit8_t *b = rd->bytes, *tail = (udi_ubit8_t *)(rd->mem + M_TAIL);
	udi_ubit32_t i;

	rd->mem[M_WORDS] = n / 4;
	rd->mem[M_BYTES] = n % 4;
	for (i = 0; i < n / 4; i++, b += 4)
		rd->mem[M_DATA + i] = b[0] | (udi_ubit32_t)b[1] << 8 |
			(udi_ubit32_t)b[2] << 16 | (udi_ubit32_t)b[3] << 24;
	udi_memcpy(tail, b, n % 4);
	io(rd, rd->cs[rd->cur_cs].window, L_SEND, sent);
}

static void
received(rdata_t *rd, udi_ubit16_t result)
{
	udi_ubit32_t words = rd->mem[M_WORDS], i;

	(void)result;
	if (rd->stop) {
		release(rd);
		return;
	}
	for (i = 0; i < words; i++)
		put32(rd->bytes + 4 * i, rd->mem[M_DATA + i]);
	udi_memcpy(rd->bytes + 4 * i, rd->mem + M_TAIL, rd->mem[M_BYTES]);
	copy(rd, rd->bytes + rd->skip, rd->part);
}

/* From the window: whole words. More bytes than wanted do no harm. */
static void
read_window(rdata_t *rd)
{
	udi_ubit32_t at = rd->address + rd->done, n = rd->len - rd->done;

	rd->skip = at % 4;
	if (n > CHUNK - rd->skip)
		n = CHUNK - rd->skip;
	rd->part = n;
	rd->mem[M_OFFSET] = at - rd->skip;
	rd->mem[M_WORDS] = (rd->skip + n + 3) / 4;
	rd->mem[M_BYTES] = 0;
	io(rd, rd->cs[rd->cur_cs].window, L_READ, received);
}

/* ---- data by DMA --------------------------------------------------------------------- */

/* The engine does not work or somebody keeps it. The processor can do this. */
static void
without_dma(rdata_t *rd, udi_ubit16_t result)
{
	(void)result;
	if (rd->stop)
		release(rd);
	else
		read_window(rd);
}

static void
give_up_dma(rdata_t *rd, const char *why, udi_boolean_t granted)
{
	if (why != NULL) {
		udi_debug_printf("aspeedsmc: no DMA from now on: %s\n", why);
		rd->dma = FALSE;
	}
	/* Do not wait again for each piece of this request. */
	rd->try_dma = FALSE;
	script(rd);
	WRITE(rd, R_INTR, rd->intr);
	script_end_dma(rd, granted);
	READ(rd, R_INTR);
	run_script(rd, without_dma);
}

static void
synced(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->busy = FALSE;
	if (rd->stop)
		release(rd);
	else
		copy(rd, rd->dma_mem + rd->skip, rd->part);
}

static void
dma_done(rdata_t *rd)
{
	rd->n_dma++;
	rd->busy = TRUE;
	udi_dma_sync(synced, rd->io_gcb, rd->dma_handle, 0, 0, UDI_DMA_IN);
}

static void wait_for_dma(rdata_t *rd, udi_ubit32_t us);

static void
confirmed(rdata_t *rd, udi_ubit16_t result)
{
	(void)result;
	if (GOT_LAST(rd) & DMA_ENABLE)
		wait_for_dma(rd, rd->wait_us + 1000);
	else
		dma_done(rd);
}

static void
wait_for_dma(rdata_t *rd, udi_ubit32_t us)
{
	if (rd->dma_event) {
		/* An interrupt switches the engine off. If it is on, this was
		 * the late interrupt of a transfer that was given up. */
		rd->dma_event = FALSE;
		script(rd);
		READ(rd, R_DMA_CTRL);
		run_script(rd, confirmed);
	} else if (rd->stop)
		give_up_dma(rd, NULL, FALSE);
	else
		start_timer(rd, WAIT_DMA, us);
}

static void
polled(rdata_t *rd, udi_ubit16_t result)
{
	if (result != 0)
		dma_done(rd);
	else if (!rd->dma_event && ++rd->looks >= LOOKS)
		give_up_dma(rd, "a transfer did not end", FALSE);
	else
		wait_for_dma(rd, rd->wait_us / 4 + 50);
}

static void
dma_started(rdata_t *rd, udi_ubit16_t result)
{
	(void)result;
	/* With an interrupt the timer is only for the case that it is lost. */
	wait_for_dma(rd, rd->wait_us + (rd->has_irq ? rd->wait_us + 1000 : 1));
}

static void
dma_programmed(rdata_t *rd, udi_ubit16_t result)
{
	(void)result;
	if (rd->stop) {
		give_up_dma(rd, NULL, TRUE);
		return;
	}
	/* If the register loses any other bit, the engine would write to
	 * somebody else's memory. */
	if (((GOT(rd, 2) ^ rd->dma_address) & ~(rd->kind->ram_bit | 3UL)) != 0) {
		give_up_dma(rd, "it cannot reach the memory", TRUE);
		return;
	}
	rd->looks = 0;
	rd->dma_event = FALSE;
	script(rd);
	WRITE(rd, R_INTR, rd->intr | (rd->has_irq ? INTR_DMA_EN : 0));
	WRITE(rd, R_DMA_CTRL, DMA_ENABLE);
	run_script(rd, dma_started);
}

static void
program_dma(rdata_t *rd)
{
	udi_ubit32_t at = rd->address + rd->done - rd->skip;

	script(rd);
	WRITE(rd, R_DMA_FLASH, rd->windows + rd->cs[rd->cur_cs].offset + at +
			       rd->kind->dma_flash);
	WRITE(rd, R_DMA_RAM, rd->dma_address);
	READ(rd, R_DMA_RAM);
	/* The hardware adds 4 bytes to this, or 1 on the newer chips, and QEMU
	 * 8.2 nothing. So there is room for a word more. */
	WRITE(rd, R_DMA_LEN, (rd->skip + rd->part + 3) & ~3UL);
	run_script(rd, dma_programmed);
}

static void
looked_at_grant(rdata_t *rd, udi_ubit16_t result)
{
	udi_ubit32_t v = GOT_LAST(rd);

	(void)result;
	if (rd->stop)
		give_up_dma(rd, NULL, TRUE);
	else if ((v & DMA_GRANT) || !(v & DMA_REQUEST))
		program_dma(rd);
	else if (++rd->looks >= LOOKS)
		give_up_dma(rd, NULL, TRUE);	/* it may be free next time */
	else
		start_timer(rd, WAIT_GRANT, 100);
}

/* The next piece of a READ_FLASH in read mode. */
static void
next_piece(rdata_t *rd)
{
	udi_ubit32_t at = rd->address + rd->done, left = rd->len - rd->done;
	udi_ubit32_t skip = at % 4, max, bits;

	max = rd->cs[rd->cur_cs].size - (at - skip);
	max = max > DMA_SIZE + 4 ? DMA_SIZE : max - 4;	/* a word to spare */
	if (!rd->try_dma || left < DMA_MIN || max < DMA_MIN + skip) {
		read_window(rd);
		return;
	}
	rd->skip = skip;
	rd->part = left < max - skip ? left : max - skip;
	bits = (rd->part + 8) * 8;
	rd->wait_us = bits * 1000 / (rd->hz / 1000 + 1) + 1;
	rd->looks = 0;
	if (!(rd->kind->flags & K_NEW)) {
		program_dma(rd);
		return;
	}
	script(rd);
	WRITE(rd, R_DMA_CTRL, DMA_ASK);
	READ(rd, R_DMA_CTRL);
	run_script(rd, looked_at_grant);
}

/* ---- a request --------------------------------------------------------------------------- */

static void
advance(rdata_t *rd)
{
	udi_ubit32_t n = rd->len - rd->done;

	if (rd->stop)
		release(rd);
	else if (rd->header_len != 0) {
		udi_memcpy(rd->bytes, rd->header, rd->header_len);
		send(rd, rd->header_len);
	} else if (n == 0) {
		if (rd->keep) {
			rd->held = TRUE;
			finish(rd, 0);
		} else
			release(rd);
	} else if (rd->window)
		next_piece(rd);
	else {
		if (n > CHUNK)
			n = CHUNK;
		rd->part = n;
		if (rd->send) {
			udi_buf_read(rd->cur->data_buf, rd->done, n, rd->bytes);
			send(rd, n);
			return;
		}
		rd->skip = 0;
		rd->mem[M_WORDS] = n / 4;
		rd->mem[M_BYTES] = n % 4;
		io(rd, rd->cs[rd->cur_cs].window, L_RECEIVE, received);
	}
}

/* The control register is set. */
static void
started(rdata_t *rd, udi_ubit16_t result)
{
	udi_ubit32_t v = GOT_LAST(rd);

	(void)result;
	if (!rd->stop && (v ^ rd->ctrl) & (CTRL_STOP | CTRL_MODE)) {
		udi_debug_printf("aspeedsmc: control register %x instead of %x\n",
				 (unsigned)v, (unsigned)rd->ctrl);
		fail(rd, v == 0xFFFFFFFFUL ? UDI_STAT_NOT_RESPONDING : UDI_STAT_HW_PROBLEM);
		return;
	}
	advance(rd);
}

static void
start(rdata_t *rd)
{
	udi_ubit32_t reg = ctrl_reg(rd, rd->cur_cs), four;

	rd->active = TRUE;
	rd->stop = FALSE;
	rd->try_dma = rd->dma;
	rd->result = UDI_OK;
	rd->done = 0;
	if (rd->held) {
		advance(rd);
		return;
	}
	script(rd);
	if (rd->flash && !(rd->kind->flags & K_SMALL)) {
		/* The AST2600 has another bit for the command's address. */
		four = (rd->kind->flags & K_NEW ? 0x11UL : 1UL) << rd->cur_cs;
		WRITE(rd, R_ADDR4, rd->four ? rd->addr4 | four : rd->addr4 & ~four);
	}
	if (!rd->window)
		WRITE(rd, reg, rd->ctrl | CTRL_STOP);
	WRITE(rd, reg, rd->ctrl);
	READ(rd, reg);
	run_script(rd, started);
}

/* Start the next request if the controller and the driver are free. */
static void
next(rdata_t *rd)
{
	udi_ubit32_t i, n;
	udi_gio_rw_params_t *params;
	udi_size_t len;
	udi_status_t st;

	if (rd->unbind != NULL) {
		teardown(rd);
		return;
	}
	while (rd->running && !rd->busy && !rd->active && !rd->copying &&
	       rd->cur == NULL) {
		/* whoever holds the bus, or the others in turn */
		for (i = rd->held ? 0 : 1; i <= rd->n_cs; i++) {
			n = (rd->cur_cs + i) % rd->n_cs;
			if (rd->cs[n].q_n > 0 || rd->held)
				break;
		}
		if (i > rd->n_cs || rd->cs[n].q_n == 0)
			return;
		rd->cur_cs = n;
		rd->cur = dequeue(&rd->cs[n]);
		params = rd->cur->tr_params;
		len = rd->cur->data_buf != NULL ? rd->cur->data_buf->buf_size : 0;
		switch (rd->cur->op) {
		case SPI_GIO_OP_LIMITS:
			if (len != SPI_LIMITS_SIZE) {
				answer(rd, UDI_STAT_NOT_UNDERSTOOD);
				continue;
			}
			limits(rd, n);
			rd->done = 0;
			copy(rd, rd->bytes, SPI_LIMITS_SIZE);
			return;
		case SPI_GIO_OP_XFER:
		case SPI_GIO_OP_SEND:
		case SPI_GIO_OP_RECEIVE:
		case SPI_GIO_OP_READ_FLASH:
			if (params == NULL || len > XFER_MAX)
				st = UDI_STAT_NOT_UNDERSTOOD;
			else if (rd->cur->op == SPI_GIO_OP_READ_FLASH)
				st = prepare_flash(rd, params, len);
			else
				st = prepare(rd, params, len);
			break;
		default:
			st = UDI_STAT_NOT_SUPPORTED;
			break;
		}
		if (st != UDI_OK) {
			answer(rd, st);
			continue;
		}
		rd->len = (udi_ubit32_t)len;
		start(rd);
		return;
	}
}

/* The client of cur_cs is gone, and with it its request and its hold. */
static void
drop(rdata_t *rd)
{
	answer(rd, UDI_STAT_TERMINATED);
	if (rd->active) {
		rd->stop = TRUE;		/* the next step sees it */
		if (rd->wait == WAIT_DMA) {
			stop_timer(rd);
			give_up_dma(rd, NULL, FALSE);
		} else if (rd->wait == WAIT_GRANT) {
			stop_timer(rd);
			give_up_dma(rd, NULL, TRUE);
		}
	} else if (rd->held) {
		rd->active = rd->stop = TRUE;
		release(rd);
	}
}

/* ---- interrupts ---------------------------------------------------------------------- */

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)flags;
	rd->n_intr++;
	udi_intr_event_rdy(cb);
	rd->dma_event = TRUE;
	if (rd->wait == WAIT_DMA) {
		stop_timer(rd);
		wait_for_dma(rd, 0);
	}
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("aspeedsmc: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	int i;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->regs = rd->poll = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	for (i = 0; i < MAX_CS; i++)
		rd->cs[i].window = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len);

static void
get_attr(rdata_t *rd)
{
	static const char *const names[] = {
		"compatible%u", "plat_clock_frequency", "plat_reg1_size",
		"plat_reg1_base", "plat_nirq", "spi_num_cs", "spi_cs%u_compatible",
		"spi_cs%u_max_hz"
	};

	/* the first compatible string has no number */
	udi_snprintf(rd->attr_name, sizeof rd->attr_name,
		     rd->attr == A_KIND && rd->attr_n == 0 ? "compatible" : names[rd->attr],
		     (unsigned)rd->attr_n);
	udi_instance_attr_get(got_attr, rd->bus_gcb, rd->attr_name, 0,
			      rd->attr_value, sizeof rd->attr_value);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h);

static void
got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;
	cs_t *cs = &rd->cs[rd->attr_n % MAX_CS];
	udi_boolean_t number = type == UDI_ATTR_UBIT32 && len == 4;
	udi_ubit8_t *b = (udi_ubit8_t *)rd->attr_value;
	udi_ubit32_t value = number ? UDI_ATTR32_GET(b) : 0, i;

	switch (rd->attr) {
	case A_KIND:
		if (type == UDI_ATTR_STRING && len > 1 && len <= COMPAT_SIZE) {
			b[len - 1] = '\0';
			for (i = 0; i < NELEM(kinds); i++)
				if (udi_strcmp((char *)b, kinds[i].compatible) == 0)
					rd->kind = &kinds[i];
		}
		if (rd->kind == NULL && ++rd->attr_n < 8) {
			get_attr(rd);
			return;
		}
		if (rd->kind == NULL) {
			bind_fail(rd, "unknown kind", UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->attr_n = 0;
		break;
	case A_CLOCK:
		/* The lower bound keeps the slowest SPI clock above 1 kHz. */
		if (value < 1000000UL) {
			bind_fail(rd, "clock frequency unknown", UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->clock = value;
		break;
	case A_WINDOW_SIZE:
		if (value == 0) {
			bind_fail(rd, "no window", UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->windows_size = value;
		break;
	case A_WINDOW:
		/* 64 bits, the lowest byte first. Only DMA needs it. */
		if (type == UDI_ATTR_ARRAY8 && len == 8 &&
		    (b[4] | b[5] | b[6] | b[7]) == 0) {
			rd->windows = UDI_ATTR32_GET(b);
			rd->know_windows = TRUE;
		}
		break;
	case A_NUM_IRQ:
		rd->has_irq = value != 0 && (rd->kind->flags & K_DMA);
		break;
	case A_NUM_CS:
		rd->n_cs = number ? value : 1;
		if (rd->n_cs == 0 || rd->n_cs > rd->kind->max_cs) {
			bind_fail(rd, "0 or too many chip selects", UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->n_seg = rd->n_cs > rd->kind->sure_cs ? rd->n_cs : rd->kind->sure_cs;
		break;
	case A_COMPATIBLE:
		if (type == UDI_ATTR_STRING && len > 1 && len <= COMPAT_SIZE) {
			udi_memcpy(cs->compatible, b, len);
			cs->compatible[len - 1] = '\0';
			cs->compat_len = (udi_ubit8_t)len;
		}
		break;
	default:
		cs->max_hz = value;
		rd->attr = A_NUM_CS;		/* round again */
		rd->attr_n++;
		break;
	}
	if (rd->attr_n < rd->n_cs || rd->attr < A_NUM_CS) {
		rd->attr++;
		get_attr(rd);
		return;
	}
	udi_pio_map(regs_mapped, rd->bus_gcb, 0, 0,
		    rd->kind->flags & K_SMALL ? REG_SIZE_SMALL : REG_SIZE,
		    script_list, NELEM(script_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	rd->attr = A_KIND;
	get_attr(rd);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->io_gcb == NULL) {
		rd->io_gcb = new_cb;
		udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	rd->timer_gcb = new_cb;
	udi_mem_alloc(got_mem, gcb, MEM_SIZE, UDI_MEM_MOVABLE);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_fail(rd, "no bus", st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void identified(rdata_t *rd, udi_ubit16_t result);

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t i;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->regs = h;
	script(rd);
	READ(rd, R_CONF);
	for (i = 0; i < rd->n_cs; i++)
		READ(rd, ctrl_reg(rd, i));
	if (!(rd->kind->flags & K_SMALL)) {
		READ(rd, R_INTR);
		READ(rd, R_ADDR4);
		for (i = 0; i < rd->n_seg; i++)
			READ(rd, R_SEG + 4 * i);
	}
	run_script(rd, identified);
}

/* Where a window register says that the window is. */
static void
decode(rdata_t *rd, udi_ubit32_t reg, udi_ubit32_t *offset, udi_ubit32_t *size)
{
	udi_ubit32_t unit = rd->kind->flags & K_HALF_MB ? MB / 2 : MB, first, end;

	if (rd->kind->flags & K_ABSOLUTE) {
		/* The first window always starts where all of them do. */
		first = (reg >> 16 & 0xFF) - (rd->seg[0] >> 16 & 0xFF);
		end = (reg >> 24) - (rd->seg[0] >> 16 & 0xFF);
		*offset = first << 23;
		*size = first < 32 && end <= 32 && end > first ? (end - first) << 23 : 0;
		return;
	}
	first = reg << 16 & (0x10000000UL - unit);
	end = reg & (0x10000000UL - unit);
	*offset = first;
	*size = reg != 0 && end >= first ? end + unit - first : 0;
}

/*
 * Find the windows. After a reset, some of the newer chips' are closed, and
 * without a window there is no user mode either. Then share the space out
 * evenly. Otherwise leave them where the firmware wants them.
 */
static udi_boolean_t
plan_windows(rdata_t *rd)
{
	udi_ubit32_t i, j, offset, size, part = 256 * MB, n = 1;
	udi_boolean_t good = TRUE;

	if (rd->kind->flags & K_SMALL) {
		/* no register: the first 64 MB */
		rd->cs[0].size = 64 * MB;
		return rd->windows_size >= 64 * MB;
	}
	for (i = 0; i < rd->n_cs; i++) {
		cs_t *cs = &rd->cs[i];

		decode(rd, rd->seg[i], &cs->offset, &cs->size);
		if (cs->size == 0 || cs->size > rd->windows_size ||
		    cs->offset > rd->windows_size - cs->size)
			good = FALSE;
		for (j = 0; j < rd->n_seg; j++) {
			decode(rd, rd->seg[j], &offset, &size);
			if (j != i && size != 0 && offset < cs->offset + cs->size &&
			    cs->offset < offset + size)
				good = FALSE;
		}
	}
	if (good)
		return TRUE;
	if ((rd->kind->flags & K_ABSOLUTE) || rd->windows_size < part)
		return FALSE;
	while (n < rd->n_cs || part > 128 * MB) {
		n *= 2;
		part /= 2;
	}
	for (i = 0; i < rd->n_cs; i++) {
		rd->cs[i].offset = i * part;
		rd->cs[i].size = part;
		rd->new_seg[i] = i * part >> 16 | ((i + 1) * part - MB);
		if (rd->kind->flags & K_HALF_MB)
			rd->new_seg[i] += MB / 2;
	}
	rd->move_windows = TRUE;
	return TRUE;
}

static void window_mapped(udi_cb_t *gcb, udi_pio_handle_t h);
static void got_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st);
static void set_up_dma(rdata_t *rd);

static void
map_window(rdata_t *rd)
{
	cs_t *cs = &rd->cs[rd->attr_n];

	udi_pio_map(window_mapped, rd->bus_gcb, 1, cs->offset, cs->size,
		    window_list, NELEM(window_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
identified(rdata_t *rd, udi_ubit16_t result)
{
	udi_ubit32_t n = 0, i;

	(void)result;
	rd->conf = GOT(rd, n);
	n++;
	if (rd->conf == 0xFFFFFFFFUL) {
		bind_fail(rd, "nothing there", UDI_STAT_CANNOT_BIND);
		return;
	}
	for (i = 0; i < rd->n_cs; i++, n++) {
		/* Reads of the window work between requests as before, unless
		 * somebody left the register in user mode. */
		rd->cs[i].idle = GOT(rd, n);
		if ((rd->cs[i].idle & CTRL_MODE) >= MODE_WRITE)
			rd->cs[i].idle = 0;
	}
	if (!(rd->kind->flags & K_SMALL)) {
		/* A status written back could look like the end of ours. */
		rd->intr = GOT(rd, n) & ~(INTR_DMA_EN | INTR_DMA);
		rd->addr4 = GOT(rd, n + 1);
		for (i = 0; i < rd->n_seg; i++)
			rd->seg[i] = GOT(rd, n + 2 + i);
	}
	if (!plan_windows(rd)) {
		bind_fail(rd, "chip select without a window", UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->attr_n = 0;
	map_window(rd);
}

static void
window_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "window not mapped", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->cs[rd->attr_n].window = h;
	if (++rd->attr_n < rd->n_cs) {
		map_window(rd);
		return;
	}
	set_up_dma(rd);
}

static void allocate_path(rdata_t *rd);

/* Without DMA everything works, only slower. */
static void
set_up_dma(rdata_t *rd)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 2 },
		{ UDI_DMA_ELEMENT_LENGTH_BITS, 15 }
	};

	if (!(rd->kind->flags & K_DMA) || !rd->know_windows) {
		rd->has_irq = FALSE;
		allocate_path(rd);
		return;
	}
	rd->have_constraints = FALSE;		/* attr_set consumes them */
	udi_dma_constraints_attr_set(got_constraints, rd->bus_gcb, rd->constraints,
				     attrs, NELEM(attrs), 0);
}

static void got_dma_mem(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
			udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap);

static void
got_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st)
{
	rdata_t *rd = gcb->context;

	rd->constraints = c;
	rd->have_constraints = TRUE;
	if (st != UDI_OK) {
		bind_fail(rd, "DMA constraints", st);
		return;
	}
	udi_dma_mem_alloc(got_dma_mem, gcb, c, UDI_DMA_IN | UDI_DMA_NEVERSWAP,
			  1, DMA_SIZE + 8, 0);
}

static void poll_mapped(udi_cb_t *gcb, udi_pio_handle_t h);

static void
got_dma_mem(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	    udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;
	udi_boolean_t asked = (rd->kind->flags & K_NEW) != 0;

	(void)gap;
	(void)single;
	(void)must_swap;
	rd->dma_handle = h;
	rd->have_dma_handle = TRUE;
	if (mem == NULL || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < DMA_SIZE + 8 ||
	    sg->scgth_elements.el32p[0].block_busaddr % 4 != 0) {
		bind_fail(rd, "DMA memory unusable", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->dma_mem = mem;
	rd->dma_address = sg->scgth_elements.el32p[0].block_busaddr + rd->kind->dma_ram;
	rd->dma = TRUE;
	udi_pio_map(poll_mapped, gcb, 0, 0, REG_SIZE,
		    asked ? poll_asked_list : poll_list,
		    asked ? NELEM(poll_asked_list) : NELEM(poll_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h);

static void
poll_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;
	udi_boolean_t asked = (rd->kind->flags & K_NEW) != 0;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->poll = h;
	if (!rd->has_irq) {
		allocate_path(rd);
		return;
	}
	udi_pio_map(intr_mapped, gcb, 0, 0, REG_SIZE,
		    asked ? intr_asked_list : intr_list,
		    asked ? NELEM(intr_asked_list) : NELEM(intr_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = EVENT_CBS;
	a->preprocessing_handle = rd->intr_regs;
	udi_intr_attach_req(a);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->intr_channel = channel;
	udi_cb_alloc(got_attach, gcb, CB_INTR_ATTACH, rd->bus_gcb->channel);
}

static void
intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->intr_regs = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, rd);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_event_cbs < EVENT_CBS) {
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, rd->intr_channel);
		return;
	}
	allocate_path(rd);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_channel_close(rd->intr_channel);
		bind_fail(rd, "no interrupt", st);
		return;
	}
	rd->intr_attached = TRUE;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;	/* the bridge's from now on */
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT, rd->intr_channel);
}

static void configured(rdata_t *rd, udi_ubit16_t result);

/* Windows must not overlap, not even for a moment. */
static void
script_windows(rdata_t *rd, udi_ubit32_t *to)
{
	udi_ubit32_t i;

	for (i = 1; i < rd->n_seg; i++)
		WRITE(rd, R_SEG + 4 * i, 0);
	for (i = 0; i < rd->n_seg; i++)
		if (to[i] != 0)
			WRITE(rd, R_SEG + 4 * i, to[i]);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t conf = rd->conf, i;

	rd->path = path;
	rd->have_path = TRUE;
	rd->configured = TRUE;
	script(rd);
	if (rd->kind->flags & K_DMA) {
		WRITE(rd, R_INTR, rd->intr);
		script_end_dma(rd, FALSE);
	}
	if (rd->move_windows)
		script_windows(rd, rd->new_seg);
	for (i = 0; i < rd->n_cs; i++) {
		WRITE(rd, ctrl_reg(rd, i), rd->cs[i].idle);
		conf |= 1UL << (rd->kind->flags & K_SMALL ? 0 : CONF_WE + i);
		if (rd->kind->flags & K_TYPE)
			conf = (conf & ~(3UL << CONF_TYPE(i))) | TYPE_SPI << CONF_TYPE(i);
	}
	WRITE(rd, R_CONF, conf);
	rd->attr_value[0] = conf;
	for (i = 0; rd->move_windows && i < rd->n_cs; i++)
		READ(rd, R_SEG + 4 * i);
	READ(rd, R_CONF);
	run_script(rd, configured);
}

static void
allocate_path(rdata_t *rd)
{
	udi_buf_path_alloc(got_path, rd->bus_gcb);
}

static void
configured(rdata_t *rd, udi_ubit16_t result)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;
	udi_ubit32_t i, first = rd->mem[M_COUNT] - 1 - rd->n_cs;

	(void)result;
	for (i = 0; rd->move_windows && i < rd->n_cs; i++)
		if (GOT(rd, first + i) != rd->new_seg[i]) {
			bind_fail(rd, "windows cannot be moved", UDI_STAT_CANNOT_BIND);
			return;
		}
	if (GOT_LAST(rd) != rd->attr_value[0]) {
		bind_fail(rd, "configuration not accepted", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_debug_printf("aspeedsmc: %s, %u chip selects, clock %u Hz, %s\n",
			 rd->kind->compatible, (unsigned)rd->n_cs, (unsigned)rd->clock,
			 !rd->dma ? "no DMA" : rd->has_irq ? "DMA with interrupt" :
							     "DMA without interrupt");
	rd->running = TRUE;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- unbind ---------------------------------------------------------------------------------- */

static void
got_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	udi_channel_close(rd->intr_channel);
	teardown(rd);
}

static void
restored(rdata_t *rd, udi_ubit16_t result)
{
	(void)result;
	teardown(rd);
}

/* Called whenever something ends while an unbind waits. */
static void
teardown(rdata_t *rd)
{
	/* A request always ends: the timer sees to that. */
	if (rd->busy || rd->copying || rd->active)
		return;
	rd->running = FALSE;
	if (rd->configured) {
		rd->configured = FALSE;
		script(rd);
		if (rd->kind->flags & K_DMA) {
			WRITE(rd, R_INTR, rd->intr);
			script_end_dma(rd, FALSE);
		}
		WRITE(rd, R_CONF, rd->conf);
		if (rd->move_windows)
			script_windows(rd, rd->seg);
		READ(rd, R_CONF);
		run_script(rd, restored);
		return;
	}
	if (rd->intr_attached) {
		udi_cb_alloc(got_detach, rd->io_gcb, CB_INTR_DETACH,
			     rd->bus_gcb->channel);
		return;
	}
	udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;
	int i;

	if (rd->have_path)
		udi_buf_path_free(rd->path);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->poll);
	udi_pio_unmap(rd->intr_regs);
	for (i = 0; i < MAX_CS; i++)
		udi_pio_unmap(rd->cs[i].window);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->have_dma_handle)
		udi_dma_free(rd->dma_handle);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("aspeedsmc: unbound after %u DMA transfers and %u interrupts\n",
			 (unsigned)rd->n_dma, (unsigned)rd->n_intr);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- udi_gio provider -------------------------------------------------------------------------- */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	chan_t *chan = UDI_GCB(cb)->context;
	rdata_t *rd = chan->rdata;

	if (!rd->running || rd->unbind != NULL || chan->child_ID >= rd->n_cs ||
	    rd->cs[chan->child_ID].bound) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->cs[chan->child_ID].bound = TRUE;
	udi_gio_bind_ack(cb, XFER_MAX, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	chan_t *chan = UDI_GCB(cb)->context;
	rdata_t *rd = chan->rdata;
	cs_t *cs = &rd->cs[chan->child_ID];

	cs->bound = FALSE;
	while (cs->q_n > 0)
		udi_gio_xfer_nak(dequeue(cs), UDI_STAT_TERMINATED);
	if (rd->cur_cs == chan->child_ID) {
		if (rd->copying) {
			rd->child_unbind = cb;		/* copied() goes on */
			return;
		}
		drop(rd);
	}
	udi_gio_unbind_ack(cb);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	chan_t *chan = UDI_GCB(cb)->context;
	rdata_t *rd = chan->rdata;
	cs_t *cs = &rd->cs[chan->child_ID];

	if (!cs->bound || cs->q_n == SPI_GIO_QUEUE) {
		udi_gio_xfer_nak(cb, cs->bound ? UDI_STAT_BUSY : UDI_STAT_TERMINATED);
		return;
	}
	cs->q[(cs->q_head + cs->q_n) % SPI_GIO_QUEUE] = cb;
	cs->q_n++;
	next(rd);
}

/* ---- management -------------------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
string_attr(udi_instance_attr_list_t *a, const char *name, const char *value)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, value);
	a->attr_length = udi_strlen(value) + 1;
	a->attr_type = UDI_ATTR_STRING;
}

#define N_ATTRS	4

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	char number[12];
	udi_ubit32_t n = 0;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		break;
	case UDI_ENUMERATE_NEXT:
		n = cb->child_ID + 1;
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the children never change */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	if (!rd->running || n >= rd->n_cs) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	udi_snprintf(number, sizeof number, "%u", (unsigned)n);
	string_attr(&a[0], "gio_type", SPI_GIO_TYPE);
	string_attr(&a[1], "address_locator", number);
	udi_strcpy(a[2].attr_name, "spi_cs");
	UDI_ATTR32_SET(a[2].attr_value, n);
	a[2].attr_length = 4;
	a[2].attr_type = UDI_ATTR_UBIT32;
	cb->attr_valid_length = 3;
	if (rd->cs[n].compat_len != 0) {
		string_attr(&a[3], "compatible", rd->cs[n].compatible);
		cb->attr_valid_length = 4;
	}
	cb->child_ID = n;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->bus_gcb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->unbind = cb;
	teardown(rd);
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
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};
static udi_intr_handler_ops_t intr_ops = {
	intr_channel_event_ind, intr_event_ind
};
static udi_gio_provider_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req,
	udi_gio_event_res_unused
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, N_ATTRS, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_GIO, META_GIO, UDI_GIO_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&gio_ops, op_flags },
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
