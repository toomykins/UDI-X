/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_imx_spi/imx_spi.c -- UDI driver for the enhanced configurable
 * SPI controller (ECSPI) of Freescale/NXP i.MX chips as an SPI master, a
 * udi_gio provider with the operations in common/spi/spi_gio.h. See
 * PROVENANCE.md. One region, strict C90.
 *
 * The device sends "bursts" of 1 to 4096 bits out of a FIFO of 64 words of 32
 * bits. It selects one of four devices by itself, from before the first bit of
 * a burst until after the last, and stops the clock while the transmit FIFO is
 * empty. So for a device at one of its own chip selects one burst is one
 * transfer, 512 bytes at most, and nothing can keep the device selected
 * between two of them. Boards wire many devices to GPIO pins instead. A chip
 * select with the attributes spi_cs<N>_on and spi_cs<N>_off is a pin with a
 * register in register set N + 1, and has no such limits.
 *
 * Bits go out from the highest to the lowest of a word. If the burst is not a
 * whole number of words, the first word has the rest, in its low bits. In this
 * form words of 8, 16 and 32 bits are all the same.
 *
 * There is one way to lose data, a full receive FIFO, so the driver never has
 * more than 64 words under way. It sleeps until the transmit FIFO is empty,
 * and for the last word until that has arrived. A timer looks after transfers
 * whose interrupt is late or missing.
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

/* Registers, all 32 bits wide, with the reference manuals' names. While CON_EN
 * is 0 only CONREG can be written. Clearing it resets the rest. */
#define R_RXDATA	0x00
#define R_TXDATA	0x04
#define R_CONREG	0x08
#define  CON_EN		0x00000001UL
#define  CON_XCH	0x00000004UL	/* start. Reads as 1 until all is out */
#define  CON_MASTER	0x000000F0UL	/* of all four chip selects */
#define  CON_POST_SHIFT	8
#define  CON_PRE_SHIFT	12
#define  CON_CS_SHIFT	18
#define  CON_BURST_SHIFT 20		/* bits - 1 */
#define R_CONFIGREG	0x0C		/* four fields of a bit per chip select */
#define  CFG_PHA	0x00000001UL
#define  CFG_POL	0x00000010UL
#define  CFG_SS_CTL	0x00000100UL	/* deselect after each burst */
#define  CFG_SCLK_HIGH	0x00100000UL	/* the clock when idle */
#define R_INTREG	0x10		/* enables, as in STATREG */
#define R_DMAREG	0x14
#define R_STATREG	0x18
#define  ST_TE		0x01		/* transmit FIFO empty */
#define  ST_TDR		0x02		/* ... below its threshold */
#define  ST_RR		0x08		/* receive FIFO not empty */
#define  ST_RO		0x40		/* receive overflow */
#define  ST_TC		0x80		/* transfer complete */
#define  ST_BITS	8		/* the others read as 0 */
#define R_PERIODREG	0x1C
#define R_TESTREG	0x20
#define REG_SIZE	0x24

#define FIFO		64		/* words */
#define DIV_MAX		(16UL << 15)
#define MAX_CS		4
#define BURST_MAX	512UL		/* bytes */
#define BURST_WORDS	128
#define XFER_MAX	65535UL		/* with a chip select on a pin */
#define EVENT_CBS	2
#define STRIKES		6	/* looks without progress until we give up */
#define SPIN_MAX	10	/* us that a trans list may wait */
#define COMPAT_SIZE	64

/* ---- PIO ------------------------------------------------------------------- */

/* words of the trans memory, then the data */
#define M_STAT		0	/* out */
#define M_CON		1	/* out */
#define M_TXP		2	/* offset in this memory of the next word to send */
#define M_TXN		3	/* words to send */
#define M_RXP		4
#define M_RXN		5	/* words to receive */
#define M_SETUP		6	/* CONREG */
#define M_CFG		7	/* CONFIGREG */
#define M_SPIN		8	/* us to wait after a change of the clock, 1 or more */
#define M_PROBE		9	/* out */
#define M_KEEP		10	/* for a chip select register: the bits of others */
#define M_SELECT	11	/* and the new value of its own */
#define M_WORDS		12
#define DATA_AT		(M_WORDS * 4)
#define MEM_SIZE	(DATA_AT + BURST_WORDS * 4)
#define PROBE_VALUE	0x1234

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
#define ORI(r, v)	{ UDI_PIO_OR_IMM + (r), B4, (v) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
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
/* wait M_SPIN us. Uses R1 */
#define SPIN(n)		LOAD(R1, M_SPIN), LABEL(n), { UDI_PIO_DELAY, 0, 1 }, \
			ADDI(R1, MINUS(1)), SKIPZ(R1), BR(n)

#define L_START		1	/* set the controller up, do not send yet */
#define L_SERVICE	2	/* empty the receive FIFO and send as much */
#define L_BURST		3	/* the first L_SERVICE of a burst */
#define L_STOP		4	/* off */
#define L_PROBE		5

static udi_pio_trans_t reg_list[] = {
	LABEL(L_START),
	/* Off and on: this empties the FIFOs and forgets an unfinished burst. */
	IMM(R0, CON_MASTER), OUT(R0, R_CONREG),
	PUT(R_CONREG, M_SETUP),
	IMM(R0, 0), OUT(R0, R_INTREG), OUT(R0, R_DMAREG),
	OUT(R0, R_PERIODREG), OUT(R0, R_TESTREG),
	PUT(R_CONFIGREG, M_CFG),
	IN(R0, R_STATREG), STORE(M_STAT, R0),
	/* CONFIGREG takes effect with the SPI clock. The start must wait. */
	SPIN(10),
	ENDI(0),

	LABEL(L_BURST),
	PUT(R_CONREG, M_SETUP),
	LABEL(L_SERVICE),
	LOAD(R2, M_RXP), LOAD(R3, M_RXN), LOAD(R4, M_TXP), LOAD(R5, M_TXN),
	MOV(R7, R3), { UDI_PIO_SUB + R7, B4, R5 },	/* under way */
	LABEL(20),
	SKIPNZ(R7), BR(21),
	IN(R0, R_STATREG), ANDI(R0, ST_RR), SKIPNZ(R0), BR(21),
	IN(R1, R_RXDATA), { UDI_PIO_STORE + UDI_PIO_MEM + R2, B4, R1 },
	ADDI(R2, 4), ADDI(R3, MINUS(1)), ADDI(R7, MINUS(1)),
	BR(20),
	LABEL(21),
	SKIPNZ(R5), BR(22),
	MOV(R0, R7), ADDI(R0, MINUS(FIFO)), SKIPNZ(R0), BR(22),
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R4, B4, R1 }, OUT(R1, R_TXDATA),
	ADDI(R4, 4), ADDI(R5, MINUS(1)), ADDI(R7, 1),
	BR(21),
	LABEL(22),
	LOAD(R1, M_TXN), { UDI_PIO_XOR + R1, B4, R5 },
	/* A burst that ran out of data may need this again to go on. */
	SKIPNZ(R1), BR(23),
	LOAD(R0, M_SETUP), ORI(R0, CON_XCH), OUT(R0, R_CONREG),
	LABEL(23),
	LOAD(R7, M_RXN), { UDI_PIO_XOR + R7, B4, R3 },
	{ UDI_PIO_OR + R7, B4, R1 },
	STORE(M_RXP, R2), STORE(M_RXN, R3), STORE(M_TXP, R4), STORE(M_TXN, R5),
	IN(R0, R_CONREG), STORE(M_CON, R0),
	IN(R0, R_STATREG), STORE(M_STAT, R0),	/* last: are they all real? */
	/* Only if something has moved: an interrupt without data must not
	 * come again and again. The timer gets over it. */
	SKIPNZ(R7), ENDI(0),
	SKIPNZ(R3), ENDI(0),
	/* With the FIFO empty at most one word is left on the wire. */
	ANDI(R0, ST_TE),
	IMM(R1, ST_RR | ST_RO),
	SKIPNZ(R0), IMM(R1, ST_TE | ST_RO),
	OUT(R1, R_INTREG),
	ENDI(0),

	LABEL(L_STOP),
	SPIN(30),				/* the last edges of a transfer */
	IMM(R0, 0), OUT(R0, R_INTREG),
	IMM(R0, CON_MASTER), OUT(R0, R_CONREG),
	ENDI(0),

	/* There is no ID. Look at what follows a reset, and at a register that
	 * does nothing without a burst. */
	LABEL(L_PROBE),
	IMM(R0, CON_MASTER), OUT(R0, R_CONREG),
	IMM(R0, CON_MASTER | CON_EN), OUT(R0, R_CONREG),
	IMM(R0, 0), OUT(R0, R_INTREG),
	IMM(R0, PROBE_VALUE), OUT(R0, R_PERIODREG),
	IN(R0, R_CONREG), STORE(M_CON, R0),
	IN(R0, R_STATREG), STORE(M_STAT, R0),
	IN(R0, R_PERIODREG), STORE(M_PROBE, R0),
	IMM(R0, 0), OUT(R0, R_PERIODREG),
	IMM(R0, CON_MASTER), OUT(R0, R_CONREG),
	ENDI(0)
};

/* A chip select on a pin. Reading it back makes sure that it has changed before
 * the SPI controller, another device on the bus, sees the next access. The
 * wait is for the last clock edge before a device is deselected. */
static udi_pio_trans_t select_list[] = {
	SPIN(1),
	IN(R0, 0), LOAD(R1, M_KEEP), { UDI_PIO_AND + R0, B4, R1 },
	LOAD(R1, M_SELECT), { UDI_PIO_OR + R0, B4, R1 }, OUT(R0, 0),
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
	IN(R0, R_STATREG),
	MOV(R1, R0), SHR(R1, ST_BITS), SKIPZ(R1), BR(9),
	IN(R1, R_INTREG), { UDI_PIO_AND + R0, B4, R1 },
	SKIPNZ(R0), BR(9),
	IMM(R1, 0), OUT(R1, R_INTREG),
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
enum { IO_NONE, IO_PROBE, IO_PARK, IO_START, IO_SELECT, IO_SERVICE, IO_DESELECT,
       IO_OFF, IO_STOP };
/* what the controller is doing */
enum { HW_IDLE, HW_RUN, HW_CLEANUP };
/* the attributes read at bind */
enum { A_CLOCK, A_NUM_CS, A_COMPATIBLE, A_MAX_HZ, A_ON, A_OFF, A_MASK };

typedef struct {
	udi_pio_handle_t reg;		/* null: the controller's own */
	udi_boolean_t	has_reg;
	udi_ubit32_t	on, off, mask;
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
	udi_boolean_t	starting;	/* HW_RUN, but nothing sent yet */
	udi_boolean_t	timer_on, tail_timer;
	udi_boolean_t	event, expired;	/* reasons to look at the FIFOs */
	udi_boolean_t	by_timer;	/* the reason for this look */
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
	udi_ubit32_t	len, done, part;	/* bytes, part: this burst */
	udi_ubit32_t	hz;
	udi_ubit8_t	bytes[BURST_MAX];

	udi_gio_bind_cb_t *child_unbind;	/* waits for copying */
	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	n_intr;
} rdata_t;

#define DATA(rd)	((rd)->mem + M_WORDS)

static void next(rdata_t *rd);
static void teardown(rdata_t *rd);
static void bind_step(rdata_t *rd, int was, udi_status_t st);
static void io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		    udi_ubit16_t result);

/* ---- settings ------------------------------------------------------------------ */

/*
 * The clock is clock / ((PRE + 1) * 2^POST), both 0 to 15. Find the fastest one
 * not above hz. Returns 0 if even the slowest is.
 */
static udi_ubit32_t
divide(udi_ubit32_t clock, udi_ubit32_t hz, udi_ubit32_t *con)
{
	udi_ubit32_t want, pre, post, best = 0;

	if (hz == 0)
		return 0;
	want = clock / hz + (clock % hz != 0);
	if (want == 0)
		want = 1;
	for (post = 0; post <= 15; post++) {
		/* want can be close to 2^32: do not round up by adding */
		pre = (want >> post) + ((want & ((1UL << post) - 1)) != 0);
		if (pre > 16 || (best != 0 && pre << post >= best))
			continue;
		best = pre << post;
		*con = (pre - 1) << CON_PRE_SHIFT | post << CON_POST_SHIFT;
	}
	return best != 0 ? clock / best : 0;
}

/* Microseconds that n words need, rounded up. */
static udi_ubit32_t
wire_us(rdata_t *rd, udi_ubit32_t n)
{
	return n * 32 * 1000000UL / rd->hz + 1;
}

/* Two clocks, for CONFIGREG and for the last edges of a transfer. */
static udi_ubit32_t
settle_us(udi_ubit32_t hz)
{
	return 2000000UL / hz + 1;
}

static void
put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

static udi_ubit32_t
max_len(cs_t *cs)
{
	return cs->has_reg ? XFER_MAX : BURST_MAX;
}

/* The answer to SPI_GIO_OP_LIMITS, in rd->bytes. */
static void
limits(rdata_t *rd, udi_ubit32_t n)
{
	cs_t *cs = &rd->cs[n];
	udi_ubit32_t max = rd->clock, flags = SPI_GIO_CPHA | SPI_GIO_CPOL;

	if (cs->max_hz != 0 && cs->max_hz < max)
		max = cs->max_hz;
	if (cs->has_reg)
		flags |= SPI_GIO_HOLD | SPI_GIO_NO_CS;
	put32(rd->bytes + SPI_LIM_FLAGS, flags);
	put32(rd->bytes + SPI_LIM_LENGTH, max_len(cs));
	put32(rd->bytes + SPI_LIM_MIN_HZ, rd->clock / DIV_MAX + (rd->clock % DIV_MAX != 0));
	put32(rd->bytes + SPI_LIM_MAX_HZ, max);
	put32(rd->bytes + SPI_LIM_WORDS, 0x80008080UL);	/* 8, 16 and 32 */
	put32(rd->bytes + SPI_LIM_CS, n);
}

/* Check a transfer and turn it into register values. */
static udi_status_t
prepare(rdata_t *rd)
{
	cs_t *cs = &rd->cs[rd->cur_cs];
	udi_gio_xfer_cb_t *cb = rd->cur;
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t lo, hz, bits, con = 0, cfg, wait;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;

	if (params == NULL)
		return UDI_STAT_NOT_UNDERSTOOD;
	lo = params->offset_lo;
	hz = params->offset_hi;
	bits = SPI_GIO_WORD_OF(lo);
	if (bits == 0)
		bits = 8;
	if ((lo & ~SPI_GIO_KNOWN) != 0 || bits > 32 || len > max_len(cs) ||
	    ((lo & SPI_GIO_HOLD) && (lo & (SPI_GIO_NO_CS | SPI_GIO_LOOP))))
		return UDI_STAT_NOT_UNDERSTOOD;
	if ((bits != 8 && bits != 16 && bits != 32) || (lo & SPI_GIO_LOOP) ||
	    (!cs->has_reg && (lo & (SPI_GIO_HOLD | SPI_GIO_NO_CS))))
		return UDI_STAT_NOT_SUPPORTED;
	if (len % (bits / 8) != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (rd->held && ((lo ^ rd->held_lo) & ~SPI_GIO_HOLD || hz != rd->held_hz))
		return UDI_STAT_NOT_UNDERSTOOD;
	if (cs->max_hz != 0 && (hz == 0 || hz > cs->max_hz))
		hz = cs->max_hz;
	hz = divide(rd->clock, hz, &con);
	if (hz == 0)
		return UDI_STAT_NOT_UNDERSTOOD;

	rd->hz = hz;
	rd->len = (udi_ubit32_t)len;
	rd->done = 0;
	rd->use_select = cs->has_reg && !(lo & SPI_GIO_NO_CS);
	rd->keep = (lo & SPI_GIO_HOLD) != 0;
	rd->held_lo = lo;
	rd->held_hz = params->offset_hi;
	/* SS_CTL allows a second burst. There is none, but this is how Linux
	 * runs the hardware. */
	cfg = CFG_SS_CTL;
	if (lo & SPI_GIO_CPHA)
		cfg |= CFG_PHA;
	if (lo & SPI_GIO_CPOL)
		cfg |= CFG_POL | CFG_SCLK_HIGH;
	wait = settle_us(hz);
	/* A device on a pin leaves the controller's own output of that number
	 * unused. It moves with each burst, for nobody. */
	rd->mem[M_SETUP] = con | CON_MASTER | CON_EN | rd->cur_cs << CON_CS_SHIFT;
	rd->mem[M_CFG] = cfg << rd->cur_cs;
	rd->mem[M_SPIN] = wait < SPIN_MAX ? wait : SPIN_MAX;
	return UDI_OK;
}

/* The client's bytes as FIFO words, and back. */
static void
pack(rdata_t *rd)
{
	udi_ubit32_t *data = DATA(rd), at = (4 - rd->part % 4) % 4, i;

	data[0] = 0;
	for (i = 0; i < rd->part; i++, at++)
		data[at / 4] = data[at / 4] << 8 | rd->bytes[i];
}

static void
unpack(rdata_t *rd)
{
	udi_ubit32_t *data = DATA(rd), at = (4 - rd->part % 4) % 4, i;

	for (i = 0; i < rd->part; i++, at++)
		rd->bytes[i] = (udi_ubit8_t)(data[at / 4] >> (24 - at % 4 * 8));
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
	cs_t *cs = &rd->cs[n];

	rd->active = on;
	rd->mem[M_KEEP] = ~cs->mask;
	rd->mem[M_SELECT] = (on ? cs->on : cs->off) & cs->mask;
	io_on(rd, cs->reg, what, 0);
}

/* ---- the timer ----------------------------------------------------------------- */

static void burst(rdata_t *rd);

static void
service(rdata_t *rd)
{
	rd->by_timer = rd->expired;
	rd->event = rd->expired = FALSE;
	io(rd, IO_SERVICE, L_SERVICE);
}

static void
expired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	if (rd->starting) {
		burst(rd);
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

/* Look again when an interrupt should long have come, or soon if only the end
 * of the last clock is missing, which has none. */
static void
watch(rdata_t *rd)
{
	if (rd->mem[M_RXN] == 0 && rd->strikes == 0) {
		if (!rd->timer_on || !rd->tail_timer)
			start_timer(rd, wire_us(rd, 1));
		rd->tail_timer = TRUE;
	} else if (!rd->timer_on) {
		start_timer(rd, 2 * wire_us(rd, FIFO) + 1000);
		rd->tail_timer = FALSE;
	}
}

/* ---- a transfer ----------------------------------------------------------------- */

/* The controller is off, or the bus is held. */
static void
finish(rdata_t *rd)
{
	rd->hw = HW_IDLE;
	rd->cancel = FALSE;
	answer(rd, rd->result);
	next(rd);
}

/* Deselect the device and switch the controller off, which deselects one at
 * its own chip selects, empties the FIFOs and forgets an unfinished burst. */
static void
end(rdata_t *rd, udi_status_t st)
{
	stop_timer(rd);
	rd->result = st;
	rd->hw = HW_CLEANUP;
	rd->starting = FALSE;
	rd->held = FALSE;
	if (rd->active)
		chip_select(rd, IO_DESELECT, rd->cur_cs, FALSE);
	else
		io(rd, IO_OFF, L_STOP);
}

/* The next burst of the transfer, or its first after L_START. */
static void
burst(rdata_t *rd)
{
	udi_ubit32_t n = rd->len - rd->done;

	rd->starting = FALSE;
	if (rd->use_select && !rd->active) {
		chip_select(rd, IO_SELECT, rd->cur_cs, TRUE);
		return;
	}
	if (n == 0) {
		if (rd->keep) {
			rd->held = TRUE;
			rd->result = UDI_OK;
			finish(rd);
		} else
			end(rd, UDI_OK);
		return;
	}
	if (n > BURST_MAX)
		n = BURST_MAX;
	rd->part = n;
	udi_buf_read(rd->cur->data_buf, rd->done, n, rd->bytes);
	pack(rd);
	rd->mem[M_SETUP] = (rd->mem[M_SETUP] & ((1UL << CON_BURST_SHIFT) - 1)) |
			   (n * 8 - 1) << CON_BURST_SHIFT;
	n = (n + 3) / 4;
	/* What arrives goes where it was sent from: it cannot overtake. */
	rd->mem[M_TXP] = rd->mem[M_RXP] = DATA_AT;
	rd->mem[M_TXN] = rd->mem[M_RXN] = n;
	rd->rx_left = n;
	rd->strikes = 0;
	rd->event = rd->expired = rd->by_timer = FALSE;
	io(rd, IO_SERVICE, L_BURST);
}

/* The client of cur_cs is gone, and with it its transfer and its hold. */
static void
drop(rdata_t *rd)
{
	answer(rd, UDI_STAT_TERMINATED);
	if (rd->hw == HW_RUN) {
		rd->cancel = TRUE;			/* see io_done() */
		if (rd->io == IO_NONE)
			end(rd, UDI_STAT_TERMINATED);
	} else if (rd->hw == HW_IDLE && rd->held)
		end(rd, UDI_OK);
}

/* The data of a burst, or the limits, are in the client's buffer. */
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
	} else if (rd->hw == HW_IDLE) {		/* limits */
		answer(rd, UDI_OK);
		next(rd);
	} else {
		rd->done += rd->part;
		burst(rd);
	}
}

static void
copy(rdata_t *rd, udi_ubit32_t n)
{
	rd->copying = TRUE;
	/* This may call back before it returns: nothing after it. */
	udi_buf_write(copied, UDI_GCB(rd->cur), rd->bytes, n, rd->cur->data_buf,
		      rd->done, n, rd->path);
}

/* L_START has run. */
static void
started(rdata_t *rd)
{
	udi_ubit32_t st = rd->mem[M_STAT], wait;

	if (st >> ST_BITS != 0) {
		udi_debug_printf("imxspi: the registers are gone\n");
		end(rd, UDI_STAT_NOT_RESPONDING);
		return;
	}
	if ((st & ~(udi_ubit32_t)ST_TDR) != ST_TE) {
		udi_debug_printf("imxspi: not idle, status %x\n", (unsigned)st);
		end(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	wait = settle_us(rd->hz);
	if (wait > SPIN_MAX)
		start_timer(rd, wait);
	else
		burst(rd);
}

/* L_SERVICE has run. */
static void
serviced(rdata_t *rd)
{
	udi_ubit32_t left = rd->mem[M_RXN], st = rd->mem[M_STAT];

	if (st >> ST_BITS != 0) {
		udi_debug_printf("imxspi: the registers are gone\n");
		end(rd, UDI_STAT_NOT_RESPONDING);
		return;
	}
	if (st & ST_RO) {
		udi_debug_printf("imxspi: receive overflow\n");
		end(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (left == 0 && !(rd->mem[M_CON] & CON_XCH)) {
		stop_timer(rd);
		unpack(rd);
		copy(rd, rd->part);
		return;
	}
	if (left != rd->rx_left) {
		rd->rx_left = left;
		rd->strikes = 0;
	} else if (rd->by_timer) {
		if (++rd->strikes >= STRIKES) {
			udi_debug_printf("imxspi: stuck with %u words to come, status %x\n",
					 (unsigned)left, (unsigned)st);
			end(rd, UDI_STAT_TIMEOUT);
			return;
		}
	}
	if (rd->event || rd->expired)
		service(rd);
	else
		watch(rd);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	int was = rd->io;

	(void)buf;
	(void)result;
	rd->io = IO_NONE;
	if (rd->hw == HW_RUN && (st != UDI_OK || rd->cancel)) {
		end(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	switch (was) {
	case IO_START:
		started(rd);
		return;
	case IO_SERVICE:
		serviced(rd);
		return;
	case IO_SELECT:
		burst(rd);
		return;
	case IO_DESELECT:
		io(rd, IO_OFF, L_STOP);
		return;
	case IO_OFF:
		finish(rd);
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
		/* An own chip select does not move without a clock. */
		if (st != UDI_OK || (rd->len == 0 && !rd->use_select)) {
			answer(rd, st);
			continue;
		}
		rd->hw = HW_RUN;
		if (rd->held) {			/* it is still set up */
			burst(rd);
			return;
		}
		rd->starting = TRUE;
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
	udi_intr_event_rdy(cb);
	/* It may be late: then everything is done already, or a new transfer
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
	udi_debug_printf("imxspi: bind failed: %s\n", why);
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
		rd->cs[i].reg = UDI_NULL_PIO_HANDLE;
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
	io(rd, IO_PROBE, L_PROBE);
}

static void got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len);

static void
get_attr(rdata_t *rd)
{
	static const char *const names[] = {
		"plat_clock_frequency", "spi_num_cs", "spi_cs%u_compatible",
		"spi_cs%u_max_hz", "spi_cs%u_on", "spi_cs%u_off", "spi_cs%u_mask"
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
		UDI_ATTR32_GET((udi_ubit8_t *)rd->attr_value) : 0;

	switch (rd->attr) {
	case A_CLOCK:
		/* The lower bound keeps the slowest SPI clock above 1 Hz. */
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
	default:
		cs->mask = number ? value : 0xFFFFFFFFUL;
		if (cs->has_reg && ((cs->on ^ cs->off) & cs->mask) == 0) {
			bind_fail(rd, "chip select that never changes", UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->attr_cs++;
		rd->attr = A_NUM_CS;		/* round again */
		break;
	}
	if (rd->attr_cs < rd->n_cs || rd->attr == A_CLOCK) {
		rd->attr++;
		get_attr(rd);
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
	rd->mem[M_SPIN] = 1;		/* L_STOP may come before a transfer */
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

	udi_debug_printf("imxspi: %u chip select(s), clock %u Hz\n",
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

/* Make the chip selects on pins idle, from attr_cs on. */
static void
park(rdata_t *rd)
{
	while (rd->attr_cs < rd->n_cs && !rd->cs[rd->attr_cs].has_reg)
		rd->attr_cs++;
	if (rd->attr_cs < rd->n_cs)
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
	if (was == IO_PARK) {
		rd->attr_cs++;
		park(rd);
		return;
	}
	/* TDR depends on a threshold. The rest is what a reset leaves. */
	if (rd->mem[M_CON] != (CON_MASTER | CON_EN) ||
	    (rd->mem[M_STAT] & ~(udi_ubit32_t)ST_TDR) != ST_TE ||
	    rd->mem[M_PROBE] != PROBE_VALUE) {
		bind_fail(rd, "not an ECSPI", UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->attr_cs = 0;
	park(rd);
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
	for (i = 0; i < MAX_CS; i++)
		udi_pio_unmap(rd->cs[i].reg);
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
	udi_debug_printf("imxspi: unbound after %u interrupts\n",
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
	udi_gio_bind_ack(cb, max_len(&rd->cs[chan->child_ID]), 0, UDI_OK);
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
