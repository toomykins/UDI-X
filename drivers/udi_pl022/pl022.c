/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_pl022/pl022.c -- UDI driver for the Arm PrimeCell Synchronous
 * Serial Port (PL022) as an SPI master, a udi_gio provider with the
 * operations in common/spi/spi_gio.h. See PROVENANCE.md. One region, strict
 * C90.
 *
 * The device is two FIFOs of 8 words with a shift register between them.
 * There is one way to lose data, a full receive FIFO, so the driver never has
 * more than 8 words under way: it writes as many as it has read. The receive
 * interrupt comes at 4 words. A tail of 1 to 3 raises the receive timeout
 * interrupt, 32 bit times after the last word. A timer looks after transfers
 * whose interrupt is late or missing, and after the end of the last clock,
 * which has no interrupt.
 *
 * Chip selects. The PL022 has one frame output, FSS, that it drives by itself:
 * low during a word and, if CPHA is 0, high between any two words. It cannot
 * be held, and it moves for every device on the bus. So boards wire most
 * devices to GPIO pins instead. A chip select with the attributes spi_cs<N>_on
 * and spi_cs<N>_off has a 32-bit register in register set N + 1 that takes
 * these values. A single chip select may do without and is then FSS.
 *
 * A pin that tells the device data from commands (SPI_GIO_DATA) is a register
 * of the same kind, in register set spi_cs<N>_dc_set, with the values
 * spi_cs<N>_command and spi_cs<N>_data. Without all three there is no pin.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/spi/spi_gio.h"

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

/* Registers, 32 bits apart and 16 wide (ARM DDI 0194H). The unused bits of
 * SSPSR are "unpredictable". Those of SSPRIS and SSPMIS read as zero, so ones
 * there mean that nothing answers. */
#define R_CR0		0x00
#define  CR0_SPO	0x40		/* CPOL */
#define  CR0_SPH	0x80		/* CPHA */
#define  CR0_SCR_SHIFT	8
#define R_CR1		0x04
#define  CR1_LBM	0x01
#define  CR1_SSE	0x02
#define  CR1_MS		0x04
#define R_DR		0x08
#define R_SR		0x0C
#define  SR_TFE		0x01
#define  SR_RNE		0x04
#define  SR_BSY		0x10
#define R_CPSR		0x10
#define R_IMSC		0x14
#define R_RIS		0x18
#define R_MIS		0x1C
#define  INT_ROR	0x01		/* receive overrun */
#define  INT_RT		0x02		/* receive timeout */
#define  INT_RX		0x04		/* 4 words or more */
#define  INT_BITS	4
#define R_ICR		0x20
#define R_DMACR		0x24
#define R_PERIPHID0	0xFE0
#define R_PCELLID0	0xFF0
#define REG_SIZE	0x1000

/* Part 022 by Arm ('A'). Revision and configuration do not matter. ST's
 * derivatives have the same part number and other registers. */
#define PERIPHID	0x00041022UL
#define PERIPHID_MASK	0x000FFFFFUL
#define PCELLID		0xB105F00DUL

#define FIFO		8
#define RX_LEVEL	4
#define DIV_MIN		2UL
#define DIV_MAX		(254UL * 256)

#define MAX_CS		5	/* register sets 1 to 5 of the platform bus */
#define XFER_MAX	65535UL	/* bytes */
#define CHUNK		512	/* words */
#define EVENT_CBS	2
#define STRIKES		6	/* looks without progress until we give up */
#define COMPAT_SIZE	64

/* ---- PIO ------------------------------------------------------------------- */

/* words of the trans memory, then CHUNK 16-bit words of data */
#define M_SR		0	/* out */
#define M_RIS		1	/* out */
#define M_TXP		2	/* offset in this memory of the next word to send */
#define M_TXN		3	/* words to send */
#define M_RXP		4
#define M_RXN		5	/* words to receive */
#define M_SETUP		6	/* 0: leave the next three as they are */
#define M_CR0		7
#define M_CPSR		8
#define M_CR1		9
#define M_SELECT	10	/* for a chip select register */
#define M_ID		11	/* PeriphID, PCellID */
#define M_WORDS		13
#define DATA_AT		(M_WORDS * 4)
#define MEM_SIZE	(DATA_AT + CHUNK * 2)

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
#define R7	UDI_PIO_R7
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
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
#define PUT(reg, w)	LOAD(R0, w), OUT(R0, reg)
/* one byte of an ID, the highest first, shifted into R1 */
#define ID_BYTE(reg)	SHL(R1, 8), IN(R0, reg), ANDI(R0, 0xFF), { UDI_PIO_OR + R1, B4, R0 }

#define L_START		1	/* 1: not idle, or gone. Look again later */
#define L_SERVICE	2	/* empty the receive FIFO and send as much */
#define L_MASK		3
#define L_ID		4
#define L_STOP		5	/* master mode off */

static udi_pio_trans_t reg_list[] = {
	LABEL(L_START),
	IN(R0, R_RIS), STORE(M_RIS, R0),
	SHR(R0, INT_BITS), SKIPZ(R0), BR(12),
	IN(R0, R_SR), STORE(M_SR, R0),
	ANDI(R0, SR_BSY | SR_TFE), IMM(R1, SR_TFE), { UDI_PIO_XOR + R0, B4, R1 },
	SKIPZ(R0), BR(13),
	IMM(R2, FIFO),
	LABEL(10),				/* left by a failed transfer */
	IN(R0, R_SR), ANDI(R0, SR_RNE), SKIPNZ(R0), BR(11),
	IN(R0, R_DR),
	ADDI(R2, MINUS(1)), SKIPZ(R2), BR(10),
	LABEL(11),
	LOAD(R0, M_SETUP), SKIPNZ(R0), ENDI(0),
	/* the other settings may only change while SSE is 0 */
	IMM(R0, 0), OUT(R0, R_CR1),
	PUT(R_CPSR, M_CPSR),
	PUT(R_CR0, M_CR0),
	IMM(R0, INT_ROR | INT_RT), OUT(R0, R_ICR),
	PUT(R_CR1, M_CR1),
	ENDI(0),
	/* Words that did not go out before the port was switched off do so
	 * now, while the chip selects on pins are idle. */
	LABEL(13),
	IMM(R2, FIFO),
	LABEL(14),
	IN(R0, R_SR), ANDI(R0, SR_RNE), SKIPNZ(R0), BR(15),
	IN(R0, R_DR),
	ADDI(R2, MINUS(1)), SKIPZ(R2), BR(14),
	LABEL(15),
	IN(R0, R_CR1), ANDI(R0, CR1_SSE), SKIPZ(R0), BR(12),
	IMM(R0, CR1_SSE), OUT(R0, R_CR1),
	LABEL(12),
	ENDI(1),

	LABEL(L_SERVICE),
	LOAD(R2, M_RXP), LOAD(R3, M_RXN), LOAD(R4, M_TXP), LOAD(R5, M_TXN),
	MOV(R7, R3), { UDI_PIO_SUB + R7, B4, R5 },	/* under way */
	LABEL(20),
	SKIPNZ(R7), BR(21),
	IN(R0, R_SR), ANDI(R0, SR_RNE), SKIPNZ(R0), BR(21),
	IN(R1, R_DR), { UDI_PIO_STORE + UDI_PIO_MEM + R2, B2, R1 },
	ADDI(R2, 2), ADDI(R3, MINUS(1)), ADDI(R7, MINUS(1)),
	BR(20),
	LABEL(21),
	SKIPNZ(R5), BR(22),
	MOV(R0, R7), ADDI(R0, MINUS(FIFO)), SKIPNZ(R0), BR(22),
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R4, B2, R1 }, OUT(R1, R_DR),
	ADDI(R4, 2), ADDI(R5, MINUS(1)), ADDI(R7, 1),
	BR(21),
	LABEL(22),
	LOAD(R7, M_RXN), { UDI_PIO_XOR + R7, B4, R3 },
	LOAD(R1, M_TXN), { UDI_PIO_XOR + R1, B4, R5 },
	{ UDI_PIO_OR + R7, B4, R1 },
	STORE(M_RXP, R2), STORE(M_RXN, R3), STORE(M_TXP, R4), STORE(M_TXN, R5),
	IN(R0, R_SR), STORE(M_SR, R0),
	IN(R0, R_RIS), STORE(M_RIS, R0),	/* last: are they all real? */
	/* Only if something has moved: an interrupt without data must not
	 * come again and again. The timer gets over it. */
	SKIPNZ(R7), ENDI(0),
	IMM(R0, 0), SKIPZ(R3), IMM(R0, INT_RX | INT_RT | INT_ROR),
	OUT(R0, R_IMSC),
	ENDI(0),

	LABEL(L_MASK),
	IMM(R0, 0), OUT(R0, R_IMSC),
	ENDI(0),

	LABEL(L_ID),
	IMM(R1, 0),
	ID_BYTE(R_PERIPHID0 + 12), ID_BYTE(R_PERIPHID0 + 8),
	ID_BYTE(R_PERIPHID0 + 4), ID_BYTE(R_PERIPHID0),
	STORE(M_ID, R1),
	IMM(R1, 0),
	ID_BYTE(R_PCELLID0 + 12), ID_BYTE(R_PCELLID0 + 8),
	ID_BYTE(R_PCELLID0 + 4), ID_BYTE(R_PCELLID0),
	STORE(M_ID + 1, R1),
	ENDI(0),

	LABEL(L_STOP),
	IMM(R0, 0), OUT(R0, R_IMSC), OUT(R0, R_DMACR),
	/* MS, which selects slave mode, may only change after SSE */
	IN(R0, R_CR1), ANDI(R0, CR1_MS), OUT(R0, R_CR1),
	IMM(R0, 0), OUT(R0, R_CR1),
	ENDI(0)
};

/* A chip select. Reading it back makes sure that it has changed before the
 * SPI controller, another device on the bus, sees the next access. */
static udi_pio_trans_t select_list[] = {
	LOAD(R0, M_SELECT), OUT(R0, 0),
	{ UDI_PIO_BARRIER, 0, 0 },
	IN(R0, 0),
	ENDI(0)
};

/* Interrupt preprocessing: mask everything until the next L_SERVICE. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_MIS),
	SKIPNZ(R0), BR(9),
	MOV(R1, R0), SHR(R1, INT_BITS), SKIPZ(R1), BR(9),
	IMM(R1, 0), OUT(R1, R_IMSC),
	IMM(R1, INT_ROR | INT_RT), OUT(R1, R_ICR),
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;	/* the chip select */
} chan_t;

/* the trans list that is running */
enum { IO_NONE, IO_ID, IO_PARK, IO_START, IO_PIN, IO_SELECT, IO_SERVICE, IO_MASK,
       IO_DESELECT, IO_SETTLE, IO_STOP, IO_PARK_PIN };
/* what the controller is doing */
enum { HW_IDLE, HW_RUN, HW_CLEANUP };
/* the attributes read at bind */
enum { A_CLOCK, A_NUM_CS, A_COMPATIBLE, A_MAX_HZ, A_ON, A_OFF,
       A_DC_SET, A_COMMAND, A_DATA };

typedef struct {
	udi_pio_handle_t reg;		/* null: FSS */
	udi_boolean_t	has_reg;
	udi_ubit32_t	on, off;
	udi_pio_handle_t dc_reg;	/* null: no such pin */
	udi_ubit32_t	dc_set;		/* its register set, 0: none */
	udi_ubit32_t	command, data;
	udi_ubit32_t	max_hz;		/* 0: unknown */
	char		compatible[COMPAT_SIZE];
	udi_ubit8_t	compat_len;	/* 0: unknown */
	udi_boolean_t	bound;
	udi_gio_xfer_cb_t *q[SPI_GIO_QUEUE];
	udi_ubit8_t	q_head, q_n;
} cs_t;

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;	/* until the interrupt is attached */
	udi_ubit32_t	*mem;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_boolean_t	running;

	int		attr;		/* A_xxx */
	udi_ubit32_t	attr_cs;
	udi_ubit32_t	attr_value[COMPAT_SIZE / 4];
	char		attr_name[32];

	udi_ubit32_t	clock;
	udi_ubit32_t	n_cs;
	cs_t		cs[MAX_CS];

	int		io, hw;
	udi_boolean_t	starting;	/* HW_RUN, but not idle before */
	udi_boolean_t	timer_on, tail_timer;
	udi_boolean_t	event, expired;	/* reasons to look at the FIFOs */
	udi_boolean_t	by_timer;	/* the reason for this look */
	udi_boolean_t	overrun;
	udi_ubit32_t	strikes;
	udi_ubit32_t	rx_left;	/* M_RXN the last time */

	udi_gio_xfer_cb_t *cur;
	udi_ubit32_t	cur_cs;		/* also the last one served */
	udi_boolean_t	cancel;		/* cur is gone, stop its transfer */
	udi_boolean_t	copying;	/* cur is in udi_buf_write() */
	udi_boolean_t	use_select, active;	/* cur_cs has to be, is active */
	udi_boolean_t	keep;
	udi_boolean_t	held;		/* cur_cs has the bus */
	udi_ubit32_t	held_lo, held_hz;	/* with these settings */
	udi_status_t	result;
	udi_ubit32_t	len, done, part;	/* bytes, part: this chunk */
	udi_ubit32_t	bits, hz;
	udi_ubit8_t	bytes[CHUNK * 2];

	udi_gio_bind_cb_t *child_unbind;	/* waits for copying */
	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	n_intr;
} rdata_t;

#define DATA(rd)	((udi_ubit16_t *)(void *)((rd)->mem + M_WORDS))

static void next(rdata_t *rd);
static void teardown(rdata_t *rd);
static void bind_step(rdata_t *rd, int was, udi_status_t st);
static void io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		    udi_ubit16_t result);

/* ---- settings ------------------------------------------------------------------ */

/*
 * The clock is clock / (CPSDVSR * (1 + SCR)), CPSDVSR even from 2 to 254 and
 * SCR from 0 to 255. Find the fastest one not above hz. Returns 0 if even the
 * slowest is.
 */
static udi_ubit32_t
divide(udi_ubit32_t clock, udi_ubit32_t hz, udi_ubit32_t *cpsr, udi_ubit32_t *scr)
{
	udi_ubit32_t want, pre, post, best = 0;

	if (hz == 0)
		return 0;
	want = clock / hz + (clock % hz != 0);
	if (want > DIV_MAX)
		return 0;
	if (want < DIV_MIN)
		want = DIV_MIN;
	for (pre = 2; pre <= 254; pre += 2) {
		post = (want + pre - 1) / pre;
		if (post > 256 || (best != 0 && pre * post >= best))
			continue;
		best = pre * post;
		*cpsr = pre;
		*scr = post - 1;
	}
	return clock / best;
}

/* Microseconds that n words need, rounded up. */
static udi_ubit32_t
wire_us(rdata_t *rd, udi_ubit32_t n)
{
	return n * rd->bits * 1000000UL / rd->hz + 1;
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
	cs_t *cs = &rd->cs[n];
	udi_ubit32_t max = rd->clock / DIV_MIN, flags;

	if (cs->max_hz != 0 && cs->max_hz < max)
		max = cs->max_hz;
	flags = SPI_GIO_CPHA | SPI_GIO_CPOL | SPI_GIO_LOOP;
	flags |= cs->has_reg ? SPI_GIO_HOLD | SPI_GIO_NO_CS : SPI_LIM_F_GAPS;
	flags |= cs->dc_set != 0 ? SPI_GIO_DATA : 0;
	put32(rd->bytes + SPI_LIM_FLAGS, flags);
	put32(rd->bytes + SPI_LIM_LENGTH, XFER_MAX);
	put32(rd->bytes + SPI_LIM_MIN_HZ, rd->clock / DIV_MAX + (rd->clock % DIV_MAX != 0));
	put32(rd->bytes + SPI_LIM_MAX_HZ, max);
	put32(rd->bytes + SPI_LIM_WORDS, 0xFFF8UL);	/* 4 to 16 */
	put32(rd->bytes + SPI_LIM_CS, n);
}

/* Check a transfer and turn it into register values. */
static udi_status_t
prepare(rdata_t *rd)
{
	cs_t *cs = &rd->cs[rd->cur_cs];
	udi_gio_xfer_cb_t *cb = rd->cur;
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t lo, hz, bits, cpsr = 0, scr = 0;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;

	if (params == NULL)
		return UDI_STAT_NOT_UNDERSTOOD;
	lo = params->offset_lo;
	hz = params->offset_hi;
	bits = SPI_GIO_WORD_OF(lo);
	if (bits == 0)
		bits = 8;
	if ((lo & ~(SPI_GIO_KNOWN | (cs->dc_set != 0 ? SPI_GIO_DATA : 0))) != 0 || bits > 32 || len > XFER_MAX ||
	    ((lo & SPI_GIO_HOLD) && (lo & (SPI_GIO_NO_CS | SPI_GIO_LOOP))))
		return UDI_STAT_NOT_UNDERSTOOD;
	if (bits < 4 || bits > 16 ||
	    (!cs->has_reg && (lo & (SPI_GIO_HOLD | SPI_GIO_NO_CS))))
		return UDI_STAT_NOT_SUPPORTED;
	if (bits > 8 && len % 2 != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (rd->held && ((lo ^ rd->held_lo) & ~SPI_GIO_HOLD || hz != rd->held_hz))
		return UDI_STAT_NOT_UNDERSTOOD;
	if (cs->max_hz != 0 && (hz == 0 || hz > cs->max_hz))
		hz = cs->max_hz;
	hz = divide(rd->clock, hz, &cpsr, &scr);
	if (hz == 0)
		return UDI_STAT_NOT_UNDERSTOOD;

	rd->bits = bits;
	rd->hz = hz;
	rd->len = (udi_ubit32_t)len;
	rd->done = 0;
	rd->use_select = cs->has_reg && !(lo & (SPI_GIO_NO_CS | SPI_GIO_LOOP));
	rd->keep = (lo & SPI_GIO_HOLD) != 0;
	rd->mem[M_SETUP] = !rd->held;
	rd->mem[M_CR0] = scr << CR0_SCR_SHIFT | (bits - 1) |
			 (lo & SPI_GIO_CPHA ? CR0_SPH : 0) |
			 (lo & SPI_GIO_CPOL ? CR0_SPO : 0);
	rd->mem[M_CPSR] = cpsr;
	rd->mem[M_CR1] = CR1_SSE | (lo & SPI_GIO_LOOP ? CR1_LBM : 0);
	rd->held_lo = lo;
	rd->held_hz = params->offset_hi;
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

static void
io_on(rdata_t *rd, udi_pio_handle_t h, int what, udi_index_t label)
{
	udi_assert(rd->io == IO_NONE);
	rd->io = what;
	udi_pio_trans(io_done, rd->io_gcb, h, label, NULL, rd->mem);
}

static void
io(rdata_t *rd, int what, udi_index_t label)
{
	io_on(rd, rd->regs, what, label);
}

static void
chip_select(rdata_t *rd, int what, udi_ubit32_t n, udi_boolean_t on)
{
	rd->active = on;
	rd->mem[M_SELECT] = on ? rd->cs[n].on : rd->cs[n].off;
	io_on(rd, rd->cs[n].reg, what, 0);
}

/* The pin that tells data from commands. */
static void
set_pin(rdata_t *rd, int what, udi_ubit32_t n, udi_boolean_t data)
{
	rd->mem[M_SELECT] = data ? rd->cs[n].data : rd->cs[n].command;
	io_on(rd, rd->cs[n].dc_reg, what, 0);
}

/* ---- the timer ----------------------------------------------------------------- */

static void fail(rdata_t *rd, udi_status_t st);
static void service(rdata_t *rd);

static void
expired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	if (rd->hw == HW_CLEANUP) {
		io(rd, IO_SETTLE, L_START);
		return;
	}
	if (rd->starting) {
		io(rd, IO_START, L_START);
		return;
	}
	rd->expired = TRUE;
	if (rd->io == IO_NONE)
		service(rd);
}

static void
stop_timer(rdata_t *rd)
{
	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = FALSE;
}

static void
start_timer(rdata_t *rd, udi_ubit32_t us)
{
	udi_time_t t;

	stop_timer(rd);
	t.seconds = us / 1000000UL;
	t.nanoseconds = us % 1000000UL * 1000;
	rd->timer_on = TRUE;
	udi_timer_start(expired, rd->timer_gcb, t);
}

/* Look again when an interrupt should long have come, or, for the few last
 * words, soon after they should have arrived. */
static void
watch(rdata_t *rd)
{
	udi_ubit32_t left = rd->mem[M_RXN];

	if (left < RX_LEVEL && rd->strikes == 0) {
		if (!rd->timer_on || !rd->tail_timer)
			start_timer(rd, wire_us(rd, left + 1));
		rd->tail_timer = TRUE;
	} else if (!rd->timer_on) {
		start_timer(rd, 2 * wire_us(rd, FIFO) + 1000);
		rd->tail_timer = FALSE;
	}
}

/* ---- a transfer ----------------------------------------------------------------- */

/* The bus is free, or held. */
static void
finish(rdata_t *rd)
{
	rd->hw = HW_IDLE;
	rd->cancel = FALSE;
	answer(rd, rd->result);
	next(rd);
}

static void
end_transfer(rdata_t *rd)
{
	stop_timer(rd);
	rd->result = UDI_OK;
	rd->held = rd->keep;
	if (rd->active && !rd->keep)
		chip_select(rd, IO_DESELECT, rd->cur_cs, FALSE);
	else
		finish(rd);
}

static void
service(rdata_t *rd)
{
	rd->by_timer = rd->expired;
	rd->event = rd->expired = FALSE;
	io(rd, IO_SERVICE, L_SERVICE);
}

static void
next_chunk(rdata_t *rd)
{
	udi_ubit32_t size = rd->bits > 8 ? 2 : 1, n = rd->len - rd->done, i;
	udi_ubit16_t *data = DATA(rd);

	if (n == 0) {
		end_transfer(rd);
		return;
	}
	if (n > CHUNK * size)
		n = CHUNK * size;
	rd->part = n;
	udi_buf_read(rd->cur->data_buf, rd->done, n, rd->bytes);
	n /= size;
	for (i = 0; i < n; i++)
		data[i] = size == 1 ? rd->bytes[i] :
			  (udi_ubit16_t)(rd->bytes[2 * i] << 8 | rd->bytes[2 * i + 1]);
	/* What arrives goes where it was sent from: it cannot overtake. */
	rd->mem[M_TXP] = rd->mem[M_RXP] = DATA_AT;
	rd->mem[M_TXN] = rd->mem[M_RXN] = n;
	rd->rx_left = n;
	rd->strikes = 0;
	rd->overrun = rd->expired = FALSE;
	service(rd);
}

/* The client of cur_cs is gone, and with it its transfer and its hold. */
static void
drop(rdata_t *rd)
{
	answer(rd, UDI_STAT_TERMINATED);
	if (rd->hw == HW_RUN) {
		rd->cancel = TRUE;			/* see io_done() */
		if (rd->io == IO_NONE)
			fail(rd, UDI_STAT_TERMINATED);
	} else if (rd->hw == HW_IDLE && rd->held) {
		rd->hw = HW_RUN;
		rd->keep = FALSE;
		end_transfer(rd);
	}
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
		drop(rd);
		udi_gio_unbind_ack(u);
		next(rd);
		return;
	}
	if (rd->hw == HW_IDLE) {		/* limits */
		answer(rd, UDI_OK);
		next(rd);
		return;
	}
	rd->done += rd->part;
	next_chunk(rd);
}

static void
copy(rdata_t *rd, udi_ubit32_t n)
{
	rd->copying = TRUE;
	/* This may call back before it returns: nothing after it. */
	udi_buf_write(copied, UDI_GCB(rd->cur), rd->bytes, n, rd->cur->data_buf,
		      rd->done, n, rd->path);
}

/* L_SERVICE has run. */
static void
serviced(rdata_t *rd)
{
	udi_ubit32_t left = rd->mem[M_RXN], n, i;
	udi_ubit16_t *data = DATA(rd), mask;

	if (rd->mem[M_RIS] >> INT_BITS != 0) {
		udi_debug_printf("pl022: the registers are gone\n");
		fail(rd, UDI_STAT_NOT_RESPONDING);
		return;
	}
	if (rd->overrun || (rd->mem[M_RIS] & INT_ROR)) {
		udi_debug_printf("pl022: receive overrun\n");
		fail(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (left == 0 && !(rd->mem[M_SR] & SR_BSY)) {
		mask = (udi_ubit16_t)((1UL << rd->bits) - 1);
		n = rd->bits > 8 ? rd->part / 2 : rd->part;
		for (i = 0; i < n; i++) {
			data[i] &= mask;
			if (rd->bits <= 8)
				rd->bytes[i] = (udi_ubit8_t)data[i];
			else {
				rd->bytes[2 * i] = (udi_ubit8_t)(data[i] >> 8);
				rd->bytes[2 * i + 1] = (udi_ubit8_t)data[i];
			}
		}
		stop_timer(rd);
		copy(rd, rd->part);
		return;
	}
	if (left != rd->rx_left) {
		rd->rx_left = left;
		rd->strikes = 0;
	} else if (rd->by_timer) {
		if (++rd->strikes >= STRIKES) {
			udi_debug_printf("pl022: stuck with %u words to come, status %x\n",
					 (unsigned)left, (unsigned)rd->mem[M_SR]);
			fail(rd, UDI_STAT_TIMEOUT);
			return;
		}
	}
	if (rd->event || rd->expired)
		service(rd);
	else
		watch(rd);
}

/*
 * Give up a transfer: no interrupts, chip select idle, and then wait until the
 * words that are already in the FIFO have gone out to nobody. The port has no
 * way to discard them.
 */
static void
fail(rdata_t *rd, udi_status_t st)
{
	stop_timer(rd);
	rd->result = st;
	rd->hw = HW_CLEANUP;
	rd->starting = FALSE;
	rd->held = FALSE;
	rd->strikes = 0;
	io(rd, IO_MASK, L_MASK);
}

/* The port is ready. */
static void
select_or_go(rdata_t *rd)
{
	if (rd->use_select && !rd->active)
		chip_select(rd, IO_SELECT, rd->cur_cs, TRUE);
	else
		next_chunk(rd);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	int was = rd->io;

	(void)buf;
	rd->io = IO_NONE;
	if (rd->hw == HW_RUN && (st != UDI_OK || rd->cancel)) {
		fail(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	switch (was) {
	case IO_START:
		if (result != 0 && rd->mem[M_RIS] >> INT_BITS == 0 &&
		    ++rd->strikes < STRIKES) {
			start_timer(rd, 2 * wire_us(rd, FIFO) + 1000);
			return;
		}
		rd->starting = FALSE;
		if (result != 0) {
			udi_debug_printf("pl022: not idle, status %x, interrupts %x\n",
					 (unsigned)rd->mem[M_SR], (unsigned)rd->mem[M_RIS]);
			fail(rd, rd->mem[M_RIS] >> INT_BITS ? UDI_STAT_NOT_RESPONDING :
							    UDI_STAT_HW_PROBLEM);
		} else if (rd->cs[rd->cur_cs].dc_set != 0)
			set_pin(rd, IO_PIN, rd->cur_cs, (rd->held_lo & SPI_GIO_DATA) != 0);
		else
			select_or_go(rd);
		return;
	case IO_PIN:
		select_or_go(rd);
		return;
	case IO_SELECT:
		next_chunk(rd);
		return;
	case IO_SERVICE:
		serviced(rd);
		return;
	case IO_MASK:
		if (rd->active) {
			chip_select(rd, IO_DESELECT, rd->cur_cs, FALSE);
			return;
		}
		rd->mem[M_SETUP] = 0;
		io(rd, IO_SETTLE, L_START);
		return;
	case IO_DESELECT:
		if (rd->hw == HW_CLEANUP) {
			rd->mem[M_SETUP] = 0;
			io(rd, IO_SETTLE, L_START);
		} else
			finish(rd);
		return;
	case IO_SETTLE:
		if (st == UDI_OK && result != 0 && ++rd->strikes < STRIKES)
			start_timer(rd, wire_us(rd, FIFO));
		else
			finish(rd);	/* the next start looks again */
		return;
	default:
		bind_step(rd, was, st);
		return;
	}
}

/* Start the next request if the controller and the driver are free. */
static void
next(rdata_t *rd)
{
	udi_ubit32_t i, n;
	udi_status_t st;

	if (rd->unbind != NULL) {
		teardown(rd);
		return;
	}
	while (rd->running && rd->io == IO_NONE && rd->hw == HW_IDLE &&
	       !rd->copying && rd->cur == NULL) {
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
		if (rd->cur->op == SPI_GIO_OP_LIMITS) {
			if (rd->cur->data_buf == NULL ||
			    rd->cur->data_buf->buf_size != SPI_LIMITS_SIZE) {
				answer(rd, UDI_STAT_NOT_UNDERSTOOD);
				continue;
			}
			limits(rd, n);
			rd->done = 0;
			copy(rd, SPI_LIMITS_SIZE);
			return;
		}
		st = rd->cur->op == SPI_GIO_OP_XFER ? prepare(rd) :
						      UDI_STAT_NOT_SUPPORTED;
		if (st != UDI_OK) {
			answer(rd, st);
			continue;
		}
		rd->hw = HW_RUN;
		rd->starting = TRUE;
		rd->strikes = 0;
		io(rd, IO_START, L_START);
		return;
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
	if (cb->intr_result & INT_ROR)
		rd->overrun = TRUE;
	udi_intr_event_rdy(cb);
	/* It may be late: then everything is done already, or a new chunk
	 * gets an extra look. */
	if (rd->hw != HW_RUN || rd->starting || rd->copying)
		return;
	rd->event = TRUE;
	if (rd->io == IO_NONE)
		service(rd);
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("pl022: bind failed: %s\n", why);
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
	rd->regs = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	for (i = 0; i < MAX_CS; i++)
		rd->cs[i].reg = rd->cs[i].dc_reg = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->regs = h;
	io(rd, IO_ID, L_ID);
}

static void got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len);

static void
get_attr(rdata_t *rd)
{
	static const char *const names[] = {
		"plat_clock_frequency", "spi_num_cs", "spi_cs%u_compatible",
		"spi_cs%u_max_hz", "spi_cs%u_on", "spi_cs%u_off",
		"spi_cs%u_dc_set", "spi_cs%u_command", "spi_cs%u_data"
	};

	udi_snprintf(rd->attr_name, sizeof rd->attr_name, names[rd->attr],
		     (unsigned)rd->attr_cs);
	udi_instance_attr_get(got_attr, rd->bus_gcb, rd->attr_name, 0,
			      rd->attr_value, sizeof rd->attr_value);
}

static void
got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;
	cs_t *cs = &rd->cs[rd->attr_cs];
	udi_boolean_t number = type == UDI_ATTR_UBIT32 && len == 4;
	udi_ubit32_t value = number ?
		UDI_ATTR32_GET((udi_ubit8_t *)rd->attr_value) : 0, i;

	switch (rd->attr) {
	case A_CLOCK:
		/* The lower bound keeps the slowest SPI clock above 10 Hz. */
		if (value < 1000000UL) {
			bind_fail(rd, "clock frequency unknown", UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->clock = value;
		break;
	case A_NUM_CS:
		rd->n_cs = number ? value : 1;
		if (rd->n_cs == 0 || rd->n_cs > MAX_CS) {
			bind_fail(rd, "0 or too many chip selects", UDI_STAT_CANNOT_BIND);
			return;
		}
		break;
	case A_COMPATIBLE:
		if (type == UDI_ATTR_STRING && len > 1 && len <= COMPAT_SIZE) {
			udi_memcpy(cs->compatible, rd->attr_value, len);
			cs->compatible[len - 1] = '\0';
			cs->compat_len = (udi_ubit8_t)len;
		}
		break;
	case A_MAX_HZ:
		cs->max_hz = value;
		break;
	case A_ON:
		cs->on = value;
		cs->has_reg = number;
		break;
	case A_OFF:
		cs->off = value;
		if (cs->has_reg != number) {
			bind_fail(rd, "half a chip select register", UDI_STAT_CANNOT_BIND);
			return;
		}
		break;
	case A_DC_SET:
		cs->dc_set = value;
		break;
	case A_COMMAND:
		cs->command = value;
		if (!number)
			cs->dc_set = 0;
		break;
	default:				/* A_DATA */
		cs->data = value;
		if (!number)
			cs->dc_set = 0;
		rd->attr_cs++;
		rd->attr = A_NUM_CS;		/* round again */
		break;
	}
	if (rd->attr_cs < rd->n_cs || rd->attr == A_CLOCK) {
		rd->attr++;
		get_attr(rd);
		return;
	}
	/* FSS would select its device in every transfer of the others. */
	for (i = 0; rd->n_cs > 1 && i < rd->n_cs; i++)
		if (!rd->cs[i].has_reg) {
			bind_fail(rd, "chip select without a register", UDI_STAT_CANNOT_BIND);
			return;
		}
	udi_pio_map(regs_mapped, rd->bus_gcb, 0, 0, REG_SIZE, reg_list,
		    NELEM(reg_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	rd->attr = A_CLOCK;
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

static void
bind_done(rdata_t *rd)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	udi_debug_printf("pl022: %u chip selects, clock %u Hz\n",
			 (unsigned)rd->n_cs, (unsigned)rd->clock);
	rd->running = TRUE;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	bind_done(rd);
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
	udi_buf_path_alloc(got_path, gcb);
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

static void park(rdata_t *rd);

static void
select_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no chip select register", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->cs[rd->attr_cs].reg = h;
	chip_select(rd, IO_PARK, rd->attr_cs, FALSE);
}

static void
pin_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no data or command register", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->cs[rd->attr_cs].dc_reg = h;
	set_pin(rd, IO_PARK_PIN, rd->attr_cs, FALSE);
}

/* Make the chip selects from attr_cs on idle, and have the pins beside them
 * say "command". */
static void
park(rdata_t *rd)
{
	cs_t *cs = &rd->cs[rd->attr_cs];

	if (rd->attr_cs < rd->n_cs && cs->dc_set != 0 &&
	    UDI_HANDLE_IS_NULL(cs->dc_reg, udi_pio_handle_t))
		udi_pio_map(pin_mapped, rd->bus_gcb, cs->dc_set, 0, 4,
			    select_list, NELEM(select_list),
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
	else if (rd->attr_cs < rd->n_cs && rd->cs[rd->attr_cs].has_reg)
		udi_pio_map(select_mapped, rd->bus_gcb, rd->attr_cs + 1, 0, 4,
			    select_list, NELEM(select_list),
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
	else
		udi_pio_map(intr_mapped, rd->bus_gcb, 0, 0, REG_SIZE, intr_list,
			    NELEM(intr_list),
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

/* A trans list of the bind or the unbind has ended. */
static void
bind_step(rdata_t *rd, int was, udi_status_t st)
{
	if (rd->unbind != NULL) {
		rd->running = FALSE;
		teardown(rd);
		return;
	}
	if (st != UDI_OK) {
		bind_fail(rd, "access failed", UDI_STAT_CANNOT_BIND);
		return;
	}
	switch (was) {
	case IO_ID:
		if (rd->mem[M_ID + 1] != PCELLID ||
		    (rd->mem[M_ID] & PERIPHID_MASK) != PERIPHID) {
			bind_fail(rd, "not an Arm PL022", UDI_STAT_CANNOT_BIND);
			return;
		}
		io(rd, IO_STOP, L_STOP);
		return;
	case IO_STOP:
		rd->attr_cs = 0;
		park(rd);
		return;
	case IO_PARK_PIN:
		park(rd);
		return;
	default:				/* IO_PARK */
		rd->attr_cs++;
		park(rd);
		return;
	}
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

/* Called whenever something ends while an unbind waits. */
static void
teardown(rdata_t *rd)
{
	/* A transfer always ends: the timer sees to that. */
	if (rd->io != IO_NONE || rd->copying || rd->hw != HW_IDLE)
		return;
	if (rd->running) {
		io(rd, IO_STOP, L_STOP);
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
	udi_pio_unmap(rd->intr_regs);
	for (i = 0; i < MAX_CS; i++) {
		udi_pio_unmap(rd->cs[i].reg);
		udi_pio_unmap(rd->cs[i].dc_reg);
	}
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("pl022: unbound after %u interrupts\n",
			 (unsigned)rd->n_intr);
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
