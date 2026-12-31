/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_opentitan_spi/otspi.c -- UDI driver for OpenTitan's SPI host
 * with one chip select, a udi_gio provider with the operations in
 * common/spi/spi_gio.h. See PROVENANCE.md. One region, strict C90.
 *
 * The controller works on segments: the driver puts the words to send into a
 * FIFO, writes a command with the number of bytes, and takes what has arrived
 * out of another FIFO. A segment is as long as the FIFOs allow. The chip select
 * is active from the first segment on until the end of one without CSAAT.
 *
 * QEMU's model counts the bytes of a segment in another way than the hardware
 * and drops a word after each reset. The driver finds out at bind which of the
 * two it has, with the outputs off.
 *
 * Only a reset ends a transfer early or lets go of a chip select that is held.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/platform/plat_dev.h"
#include "../common/gio/gio_events.h"
#include "../common/spi/spi_gio.h"

#define META_GIO	2
#define OPS_GIO		3
#define CB_EVENT	5
#define CB_GCB		6

/* registers, 32 bits */
#define R_INTR_STATE	0x00		/* 1 clears a bit */
#define R_INTR_ENABLE	0x04
#define R_INTR_TEST	0x08
#define  INTR_ERROR	0x01
#define  INTR_EVENT	0x02		/* also the number of its interrupt, 1 */
#define R_CONTROL	0x10
#define  CONTROL_SPIEN	0x80000000UL
#define  CONTROL_SW_RST	0x40000000UL
#define  CONTROL_OUTPUT	0x20000000UL
#define  CONTROL_RESET	0x7FUL		/* its value after a reset; 7:0 is a level */
#define R_STATUS	0x14
#define  STATUS_READY	0x80000000UL	/* for a command */
#define  STATUS_ACTIVE	0x40000000UL
#define  STATUS_TXEMPTY	0x10000000UL
#define  STATUS_RXEMPTY	0x01000000UL
#define  STATUS_LSB	0x00400000UL	/* the first byte is the lowest of a word */
#define  STATUS_RXQD	8		/* shift: words received, 8 bits */
#define R_CONFIGOPTS	0x18
#define  CONFIG_CPOL	0x80000000UL
#define  CONFIG_CPHA	0x40000000UL
#define  CONFIG_TIMES	0x01110000UL	/* a clock before, after and between selects */
#define R_CSID		0x1C
#define R_COMMAND	0x20
#define  COMMAND_BIDIR	0x3000UL
#define  COMMAND_CSAAT	0x0200UL
#define R_RXDATA	0x24
#define R_TXDATA	0x28
#define R_ERROR_ENABLE	0x2C
#define R_ERROR_STATUS	0x30		/* 1 clears a bit */
#define  ERROR_ALL	0x3F
#define R_EVENT_ENABLE	0x34
#define  EVENT_RXWM	0x04
#define  EVENT_READY	0x10
#define REG_SIZE	0x38

#define DIV_MAX		65536UL		/* f = clock / 2 / (1 to this) */
#define CLOCK_MIN	1000000UL
#define CLOCK_MAX	1000000000UL
#define XFER_MAX	65535UL		/* bytes */
#define SEGMENT		252		/* bytes: 63 words, and the FIFOs have 64 */
#define SETTLE_US	1000
#define STRIKES		3		/* looks without a result until we give up */
#define COMPAT_SIZE	64

/* ---- PIO ------------------------------------------------------------------- */

/* words of the trans memory */
enum {
	W_STATUS, W_ERROR,		/* out */
	W_PRIME,			/* in: words that a reset swallows, 0 or 1 */
	W_CONTROL, W_CONFIG, W_EVENT, W_COMMAND,	/* in */
	W_COUNT,			/* in: words in both directions */
	W_MASK, W_WANT,			/* in: of STATUS, when the segment is over */
	W_DATA,
	N_WORDS = W_DATA + SEGMENT / 4
};

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define AND(r, s)	{ UDI_PIO_AND + (r), B4, (s) }
#define XOR(r, s)	{ UDI_PIO_XOR + (r), B4, (s) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUTI(reg, v)	IMM(R3, v), OUT(R3, reg)
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
#define PUT(reg, w)	LOAD(R0, w), OUT(R0, reg)
/* the same with the address of the word in a CPU register */
#define LOADX(r, at)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (at), B4, (r) }
#define STOREX(at, r)	{ UDI_PIO_STORE + UDI_PIO_MEM + (at), B4, (r) }

#define L_RESET		1
#define L_INIT		2
#define L_START		3
#define L_COLLECT	4
#define L_PROBE		5

/* how the lists end */
#define END_OK		0
#define END_GONE	1
#define END_NOT_YET	2

/* The reserved bit 21 is 0. Without a device the bus may read all ones. */
#define CHECK		IN(R1, R_STATUS), STORE(W_STATUS, R1), \
			ADDI(R1, 1), SKIPNZ(R1), ENDI(END_GONE)
/* The model lowers its line only in the write to INTR_TEST, which does nothing in
 * hardware. */
#define QUIET		OUTI(R_EVENT_ENABLE, 0), OUT(R3, R_INTR_ENABLE), \
			OUTI(R_INTR_STATE, INTR_ERROR | INTR_EVENT), \
			OUTI(R_INTR_TEST, 0)
#define RESET		IMM(R3, CONTROL_SW_RST >> 16), SHL(R3, 16), OUT(R3, R_CONTROL)

static udi_pio_trans_t reg_list[] = {
	/* There is no identification. Look at bits that are 0 in every version,
	 * and see whether CONFIGOPTS keeps what it is given. */
	LABEL(L_PROBE),
	CHECK,
	IN(R1, R_INTR_ENABLE), SHR(R1, 2), SKIPZ(R1), ENDI(END_GONE),
	IN(R1, R_ERROR_ENABLE), SHR(R1, 5), SKIPZ(R1), ENDI(END_GONE),
	IN(R2, R_CONFIGOPTS),
	OUTI(R_CONFIGOPTS, 0x5A5A), IN(R1, R_CONFIGOPTS), XOR(R1, R3),
	OUT(R2, R_CONFIGOPTS),
	SKIPZ(R1), ENDI(END_GONE),
	/* fall through */

	/* The reset lasts until L_INIT, which comes later. */
	LABEL(L_RESET),
	CHECK, QUIET, RESET,
	ENDI(END_OK),

	/* A segment that was under way in the model has ended only now, so
	 * reset once more. */
	LABEL(L_INIT),
	CHECK, QUIET, RESET,
	IN(R1, R_STATUS), STORE(W_STATUS, R1),
	SHL(R1, 1), SHR(R1, 31), SKIPZ(R1), ENDI(END_NOT_YET),	/* ACTIVE */
	OUTI(R_ERROR_ENABLE, 0), OUTI(R_ERROR_STATUS, ERROR_ALL), OUTI(R_CSID, 0),
	PUT(R_CONTROL, W_CONTROL),
	LOAD(R1, W_PRIME), SKIPZ(R1), OUT(R1, R_TXDATA),
	ENDI(END_OK),

	LABEL(L_START),
	CHECK, QUIET,
	OUTI(R_ERROR_STATUS, ERROR_ALL),
	PUT(R_CONTROL, W_CONTROL),
	PUT(R_CONFIGOPTS, W_CONFIG),
	LOAD(R2, W_COUNT), IMM(R4, W_DATA * 4),
	LABEL(20),
	LOADX(R1, R4), OUT(R1, R_TXDATA), ADDI(R4, 4),
	ADDI(R2, 0xFFFF), SKIPZ(R2), BR(20),
	IN(R1, R_STATUS), STORE(W_STATUS, R1), SHR(R1, 31),	/* READY */
	SKIPNZ(R1), ENDI(END_NOT_YET),
	PUT(R_EVENT_ENABLE, W_EVENT),
	PUT(R_COMMAND, W_COMMAND),
	/* The event is latched if it has come already. */
	OUTI(R_INTR_ENABLE, INTR_EVENT),
	ENDI(END_OK),

	LABEL(L_COLLECT),
	IN(R0, R_ERROR_STATUS), STORE(W_ERROR, R0),
	CHECK, QUIET,
	/* again: an event before QUIET is lost, so do not miss its cause */
	IN(R1, R_STATUS), STORE(W_STATUS, R1), LOAD(R2, W_MASK), AND(R1, R2),
	LOAD(R2, W_WANT), XOR(R1, R2), SKIPZ(R1), BR(30),
	LOAD(R2, W_COUNT), IMM(R4, W_DATA * 4),
	LABEL(31),
	IN(R1, R_RXDATA), STOREX(R4, R1), ADDI(R4, 4),
	ADDI(R2, 0xFFFF), SKIPZ(R2), BR(31),
	ENDI(END_OK),
	LABEL(30),
	PUT(R_EVENT_ENABLE, W_EVENT),
	OUTI(R_INTR_ENABLE, INTR_EVENT),
	ENDI(END_NOT_YET)
};

/* Interrupt preprocessing: nothing more until the next segment. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_INTR_STATE), IN(R1, R_INTR_ENABLE), AND(R0, R1),
	ADDI(R0, 0xFFFE), SKIPZ(R0), BR(9),		/* exactly INTR_EVENT */
	QUIET,
	ENDI(0),
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

static const plat_dev_kind_t kind = {
	reg_list, NELEM(reg_list), REG_SIZE, intr_list, NELEM(intr_list), N_WORDS * 4
};

/* ---- state ------------------------------------------------------------------- */

/* the list that runs, or that ended last */
enum { IO_NONE, IO_PROBE, IO_RESET, IO_INIT, IO_START, IO_COLLECT };
/* what the reset is for */
enum { FOR_TEST, FOR_BIND, FOR_START, FOR_ANSWER, FOR_QUIET, FOR_UNBIND };

typedef struct {
	plat_dev_t	d;		/* first: plat_dev.h */
	gio_children_t	g;
	gio_events_t	e;
	gio_child_t	child[1];
	udi_boolean_t	enumerated;
	udi_cb_t	*timer_gcb;
	udi_boolean_t	timer_on;
	udi_mgmt_cb_t	*leaving;

	udi_ubit32_t	max_hz;		/* of the device, 0: unknown */
	udi_ubit32_t	attr[COMPAT_SIZE / 4];
	char		compatible[COMPAT_SIZE];	/* empty: unknown */

	udi_boolean_t	model;		/* it counts as QEMU does */
	int		io, why;
	udi_boolean_t	resetting;	/* the timer ends L_RESET */
	udi_boolean_t	testing;	/* the segment is that of the bind */
	udi_boolean_t	look_due;	/* an interrupt or the timer */
	udi_boolean_t	by_timer;
	udi_boolean_t	broken;		/* the last reset has failed */
	udi_ubit32_t	strikes;

	udi_boolean_t	running, copying;
	udi_boolean_t	keep, held;
	udi_ubit32_t	held_lo, held_hz;	/* with these settings */
	udi_status_t	result;
	udi_ubit32_t	len, done, part;	/* bytes; part: of this segment */
	udi_ubit32_t	hz;
	udi_ubit8_t	bytes[SEGMENT];
} rdata_t;

static void reset(rdata_t *rd, int why);
static void collect(rdata_t *rd);
static void test_done(rdata_t *rd, udi_boolean_t ok);

static udi_ubit32_t *
words(rdata_t *rd)
{
	return rd->d.mem;
}

static void
io(rdata_t *rd, int what, udi_index_t label)
{
	rd->io = what;
	plat_dev_io(&rd->d, label);
}

/* ---- the timer ----------------------------------------------------------------- */

static void
expired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	if (rd->resetting) {
		rd->resetting = FALSE;
		io(rd, IO_INIT, L_INIT);
		return;
	}
	rd->by_timer = TRUE;
	collect(rd);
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

/* ---- segments -------------------------------------------------------------------- */

/* Look at the FIFO, now or as soon as a list has ended. */
static void
collect(rdata_t *rd)
{
	if (rd->d.busy) {
		rd->look_due = TRUE;
		return;
	}
	rd->look_due = FALSE;
	io(rd, IO_COLLECT, L_COLLECT);
}

/* Send the first n bytes of the data in memory. */
static void
segment(rdata_t *rd, udi_ubit32_t n, udi_ubit32_t flags)
{
	udi_ubit32_t *mem = words(rd), count = (n + 3) / 4;

	mem[W_COUNT] = count;
	mem[W_COMMAND] = COMMAND_BIDIR | flags | (rd->model ? n : n - 1);
	if (rd->model) {
		mem[W_CONTROL] = CONTROL_SPIEN | CONTROL_OUTPUT | CONTROL_RESET;
		mem[W_EVENT] = EVENT_READY;
		mem[W_MASK] = STATUS_READY | STATUS_RXEMPTY;
		mem[W_WANT] = STATUS_READY;
	} else {
		mem[W_CONTROL] = CONTROL_SPIEN | CONTROL_OUTPUT | count;
		mem[W_EVENT] = EVENT_RXWM;
		mem[W_MASK] = 0xFFUL << STATUS_RXQD;
		mem[W_WANT] = count << STATUS_RXQD;
	}
	rd->strikes = 0;
	rd->by_timer = rd->look_due = FALSE;
	io(rd, IO_START, L_START);
}

/* Look again when the interrupt should long have come. */
static void
watch(rdata_t *rd)
{
	start_timer(rd, rd->part * 16 * (1000000UL / 4) / (rd->hz / 4 + 1) + 1000);
}

/* ---- a transfer ------------------------------------------------------------------ */

static void
finish(rdata_t *rd, udi_status_t st)
{
	rd->running = FALSE;
	gio_children_done(&rd->g, st);
	gio_events_settle(rd);
}

/* Only a reset stops it. */
static void
fail(rdata_t *rd, udi_status_t st)
{
	rd->result = st;
	rd->held = FALSE;
	reset(rd, FOR_ANSWER);
}

static void
next_segment(rdata_t *rd)
{
	udi_ubit32_t n = rd->len - rd->done, i, *mem = words(rd);
	const udi_ubit8_t *b = rd->bytes;

	if (rd->e.unbind != NULL) {		/* nobody waits for the rest */
		fail(rd, UDI_STAT_TERMINATED);
		return;
	}
	if (n == 0) {
		rd->held = rd->keep;
		finish(rd, UDI_OK);
		return;
	}
	if (n > SEGMENT)
		n = SEGMENT;
	rd->part = n;
	udi_memset(rd->bytes, 0, SEGMENT);
	udi_buf_read(rd->g.req->data_buf, rd->done, n, rd->bytes);
	/* the first byte is the lowest in a word */
	for (i = 0; i < (n + 3) / 4; i++, b += 4)
		mem[W_DATA + i] = b[0] | (udi_ubit32_t)b[1] << 8 |
			(udi_ubit32_t)b[2] << 16 | (udi_ubit32_t)b[3] << 24;
	segment(rd, n, rd->keep || rd->done + n < rd->len ? COMMAND_CSAAT : 0);
}

/* A segment is in the client's buffer. */
static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((gio_child_chan_t *)gcb->context)->rdata;

	rd->g.req->data_buf = buf;
	rd->done += rd->part;
	rd->copying = FALSE;
	next_segment(rd);
}

static void
collected(rdata_t *rd, udi_ubit16_t result)
{
	udi_ubit32_t *mem = words(rd), i;

	if (rd->e.unbind != NULL) {
		fail(rd, UDI_STAT_TERMINATED);
	} else if (result == END_GONE) {
		fail(rd, UDI_STAT_NOT_RESPONDING);
	} else if (mem[W_ERROR] != 0) {
		udi_debug_printf("otspi: error status 0x%x\n", (unsigned)mem[W_ERROR]);
		fail(rd, UDI_STAT_HW_PROBLEM);
	} else if (result == END_OK) {
		stop_timer(rd);
		for (i = 0; i < rd->part; i++)
			rd->bytes[i] = (udi_ubit8_t)(mem[W_DATA + i / 4] >> 8 * (i % 4));
		rd->copying = TRUE;
		udi_buf_write(copied, UDI_GCB(rd->g.req), rd->bytes, rd->part,
			      rd->g.req->data_buf, rd->done, rd->part, rd->d.path);
	} else if (rd->by_timer && ++rd->strikes >= STRIKES) {
		udi_debug_printf("otspi: stuck, status 0x%x\n", (unsigned)mem[W_STATUS]);
		fail(rd, UDI_STAT_TIMEOUT);
	} else {
		rd->by_timer = FALSE;
		if (rd->look_due)
			collect(rd);
		else if (!rd->timer_on)
			watch(rd);
	}
}

/* ---- resets ------------------------------------------------------------------------ */

static void
reset(rdata_t *rd, int why)
{
	udi_ubit32_t *mem = words(rd);

	stop_timer(rd);
	rd->running = FALSE;
	rd->held = FALSE;
	rd->look_due = FALSE;
	rd->why = why;
	mem[W_PRIME] = rd->model;
	/* While nobody uses it the outputs are off. */
	mem[W_CONTROL] = why == FOR_TEST ? CONTROL_SPIEN | CONTROL_RESET :
		why == FOR_START || why == FOR_ANSWER ?
		CONTROL_SPIEN | CONTROL_OUTPUT | CONTROL_RESET : CONTROL_RESET;
	if (why == FOR_BIND || why == FOR_UNBIND || why == FOR_QUIET)
		mem[W_PRIME] = 0;
	io(rd, why == FOR_TEST ? IO_PROBE : IO_RESET,
	   why == FOR_TEST ? L_PROBE : L_RESET);
}

static void
was_reset(rdata_t *rd, udi_boolean_t ok)
{
	udi_ubit32_t *mem = words(rd);
	udi_mgmt_cb_t *cb;

	/* The outputs are off after most of them. */
	rd->broken = !ok || rd->why == FOR_QUIET || rd->why == FOR_BIND;
	switch (rd->why) {
	case FOR_TEST:
		if (!ok) {
			test_done(rd, FALSE);
			return;
		}
		/* 2 words, and a length of 4. The hardware sends 5 bytes and
		 * says that it has 2 words. The model has dropped the first
		 * word, sends 4 bytes and always says 0. */
		rd->testing = TRUE;
		mem[W_COUNT] = 2;
		mem[W_DATA] = mem[W_DATA + 1] = 0;
		mem[W_CONFIG] = CONFIG_TIMES;
		mem[W_COMMAND] = COMMAND_BIDIR | 4;
		mem[W_EVENT] = 0;
		mem[W_MASK] = mem[W_WANT] = 0;
		io(rd, IO_START, L_START);
		return;
	case FOR_BIND:
		test_done(rd, ok);
		return;
	case FOR_START:
		if (ok) {
			rd->running = TRUE;
			next_segment(rd);
		} else {
			finish(rd, UDI_STAT_NOT_RESPONDING);
		}
		return;
	case FOR_ANSWER:
		/* UDI_OK: it was to let go of the chip, and may not have */
		finish(rd, ok || rd->result != UDI_OK ? rd->result :
							UDI_STAT_NOT_RESPONDING);
		return;
	case FOR_QUIET:
		gio_events_stopped(rd);
		return;
	default:
		cb = rd->leaving;
		rd->leaving = NULL;
		udi_cb_free(rd->timer_gcb);
		rd->timer_gcb = NULL;
		plat_dev_release(&rd->d, cb);
		return;
	}
}

/* The segment of the bind should have ended. */
static void
measured(rdata_t *rd)
{
	udi_ubit32_t *mem = words(rd), st = mem[W_STATUS];

	rd->testing = FALSE;
	rd->model = (st >> STATUS_RXQD & 0xFF) == 0 && !(st & STATUS_LSB);
	if (rd->model ? (st & (STATUS_READY | STATUS_TXEMPTY | STATUS_RXEMPTY)) !=
			(STATUS_READY | STATUS_TXEMPTY) :
	    (st >> STATUS_RXQD & 0xFF) != 2 || !(st & STATUS_LSB)) {
		udi_debug_printf("otspi: not a version that this driver knows, "
				 "status 0x%x\n", (unsigned)st);
		test_done(rd, FALSE);
		return;
	}
	reset(rd, FOR_BIND);
}

void
plat_dev_done(plat_dev_t *d, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = (rdata_t *)d;

	if (st != UDI_OK)
		result = END_GONE;
	switch (rd->io) {
	case IO_PROBE:
	case IO_RESET:
		if (result != END_OK) {
			was_reset(rd, FALSE);
			return;
		}
		rd->resetting = TRUE;
		start_timer(rd, SETTLE_US);
		return;
	case IO_INIT:
		was_reset(rd, result == END_OK);
		return;
	case IO_START:
		if (rd->testing) {
			if (result != END_OK) {
				rd->testing = FALSE;
				test_done(rd, FALSE);
				return;
			}
			words(rd)[W_COUNT] = 1;		/* read what the model has */
			start_timer(rd, SETTLE_US);
			return;
		}
		if (result != END_OK) {
			udi_debug_printf("otspi: not ready, status 0x%x\n",
					 (unsigned)words(rd)[W_STATUS]);
			fail(rd, result == END_GONE ? UDI_STAT_NOT_RESPONDING :
						      UDI_STAT_HW_PROBLEM);
		} else if (rd->look_due) {
			collect(rd);
		} else {
			watch(rd);
		}
		return;
	default:				/* IO_COLLECT */
		if (rd->testing)
			measured(rd);
		else
			collected(rd, result);
		return;
	}
}

/* ---- requests ------------------------------------------------------------------ */

/*
 * The clock is clock / (2 * (div + 1)). Find the fastest one not above hz.
 * Returns 0 if even the slowest is.
 */
static udi_ubit32_t
divide(udi_ubit32_t clock, udi_ubit32_t hz, udi_ubit32_t *div)
{
	udi_ubit32_t n, half = clock / 2;

	if (hz == 0)
		return 0;
	n = half / hz + (half % hz != 0);
	if (n > DIV_MAX)
		return 0;
	if (n == 0)
		n = 1;
	*div = n - 1;
	return half / n;
}

static void
put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

static void
limits(rdata_t *rd)
{
	udi_ubit32_t half = rd->d.clock / 2;

	put32(rd->bytes + SPI_LIM_FLAGS, SPI_GIO_CPHA | SPI_GIO_CPOL | SPI_GIO_HOLD);
	put32(rd->bytes + SPI_LIM_LENGTH, XFER_MAX);
	put32(rd->bytes + SPI_LIM_MIN_HZ, (half - 1) / DIV_MAX + 1);
	put32(rd->bytes + SPI_LIM_MAX_HZ,
	      rd->max_hz != 0 && rd->max_hz < half ? rd->max_hz : half);
	put32(rd->bytes + SPI_LIM_WORDS, 0x80008080UL);		/* 8, 16, 32 */
	put32(rd->bytes + SPI_LIM_CS, 0);
	gio_events_reply(rd, rd->bytes, SPI_LIMITS_SIZE, rd->d.path);
}

/* Check a transfer and turn it into register values. */
static udi_status_t
prepare(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->g.req;
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t lo = params->offset_lo, hz = params->offset_hi, div = 0;
	udi_ubit32_t bits = SPI_GIO_WORD_OF(lo);
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;

	if (bits == 0)
		bits = 8;
	if ((lo & ~SPI_GIO_KNOWN) != 0 || bits > 32 || len > XFER_MAX ||
	    ((lo & SPI_GIO_HOLD) && (lo & (SPI_GIO_NO_CS | SPI_GIO_LOOP))))
		return UDI_STAT_NOT_UNDERSTOOD;
	if ((bits != 8 && bits != 16 && bits != 32) ||
	    (lo & (SPI_GIO_NO_CS | SPI_GIO_LOOP)))
		return UDI_STAT_NOT_SUPPORTED;
	/* The high byte comes first in data_buf and on the wire. */
	if (len % (bits / 8) != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (rd->held && ((lo ^ rd->held_lo) & ~SPI_GIO_HOLD || hz != rd->held_hz))
		return UDI_STAT_NOT_UNDERSTOOD;
	if (rd->max_hz != 0 && (hz == 0 || hz > rd->max_hz))
		hz = rd->max_hz;
	hz = divide(rd->d.clock, hz, &div);
	if (hz == 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	/* The chip select only comes with a clock. */
	if (len == 0 && (lo & SPI_GIO_HOLD) && !rd->held)
		return UDI_STAT_NOT_SUPPORTED;

	rd->hz = hz;
	rd->len = (udi_ubit32_t)len;
	rd->done = 0;
	rd->keep = (lo & SPI_GIO_HOLD) != 0;
	rd->held_lo = lo;
	rd->held_hz = params->offset_hi;
	words(rd)[W_CONFIG] = (lo & SPI_GIO_CPOL ? CONFIG_CPOL : 0) |
		(lo & SPI_GIO_CPHA ? CONFIG_CPHA : 0) | CONFIG_TIMES | div;
	return UDI_OK;
}

gio_children_t *
gio_children_of(void *rdata)
{
	return &((rdata_t *)rdata)->g;
}

gio_events_t *
gio_events_of(void *rdata)
{
	return &((rdata_t *)rdata)->e;
}

void
gio_children_start(void *rdata)
{
	rdata_t *rd = rdata;
	udi_gio_xfer_cb_t *cb = rd->g.req;
	udi_status_t st;

	if (gio_events_refuse(&rd->e, &rd->g))
		return;
	if (cb->op == SPI_GIO_OP_LIMITS) {
		if (cb->data_buf == NULL || cb->data_buf->buf_size != SPI_LIMITS_SIZE)
			gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
		else
			limits(rd);
		return;
	}
	st = cb->op == SPI_GIO_OP_XFER ? prepare(rd) : UDI_STAT_NOT_SUPPORTED;
	if (st != UDI_OK || (rd->len == 0 && rd->held == rd->keep)) {
		gio_children_done(&rd->g, st);
	} else if (rd->len == 0) {		/* the end of a hold */
		rd->result = UDI_OK;
		reset(rd, FOR_ANSWER);
	} else if (rd->broken) {
		reset(rd, FOR_START);
	} else {
		rd->running = TRUE;
		next_segment(rd);
	}
}

/* The client leaves. */
void
gio_events_quiet(void *rdata)
{
	reset(rdata, FOR_QUIET);
}

void
plat_dev_intr(plat_dev_t *d, udi_ubit16_t result)
{
	rdata_t *rd = (rdata_t *)d;

	(void)result;
	/* It may be late: then there is an extra look at the next segment. */
	if (rd->running && !rd->copying)
		collect(rd);
}

/* ---- bind, in the order of the functions ---------------------------------------- */

const plat_dev_kind_t *
plat_dev_kind(plat_dev_t *d)
{
	d->irq = 1;				/* spi_event */
	return d->n_irq < 2 || d->clock < CLOCK_MIN || d->clock > CLOCK_MAX ?
		NULL : &kind;
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->timer_gcb = new_cb;
	reset(rd, FOR_TEST);
}

static void
got_max_hz(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;

	(void)len;
	rd->max_hz = type == UDI_ATTR_UBIT32 ?
		UDI_ATTR32_GET((udi_ubit8_t *)rd->attr) : 0;
	udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
got_compatible(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;

	if (type != UDI_ATTR_STRING || len > COMPAT_SIZE)
		rd->compatible[0] = '\0';
	rd->compatible[COMPAT_SIZE - 1] = '\0';
	udi_instance_attr_get(got_max_hz, gcb, "spi_cs0_max_hz", 0, rd->attr,
			      sizeof rd->attr);
}

static void
got_num_cs(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;

	(void)len;
	if (type == UDI_ATTR_UBIT32 && UDI_ATTR32_GET((udi_ubit8_t *)rd->attr) != 1) {
		udi_debug_printf("otspi: this driver has one chip select\n");
		plat_dev_bound(&rd->d, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_instance_attr_get(got_compatible, gcb, "spi_cs0_compatible", 0,
			      rd->compatible, sizeof rd->compatible);
}

void
plat_dev_ready(plat_dev_t *d)
{
	rdata_t *rd = (rdata_t *)d;

	rd->g.child = rd->child;
	rd->g.n = 1;
	rd->g.size_lo = XFER_MAX;
	rd->g.only = GIO_CHILDREN_ANY;
	rd->e.cb_idx = CB_EVENT;
	udi_instance_attr_get(got_num_cs, UDI_GCB(d->bus_cb), "spi_num_cs", 0,
			      rd->attr, sizeof rd->attr);
}

static void
test_done(rdata_t *rd, udi_boolean_t ok)
{
	if (!ok)
		udi_debug_printf("otspi: no controller here\n");
	rd->g.open = ok;
	plat_dev_bound(&rd->d, ok ? UDI_OK : UDI_STAT_CANNOT_BIND);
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
	a = gio_children_string(a, "gio_type", SPI_GIO_TYPE);
	if (rd->compatible[0] != '\0')
		a = gio_children_string(a, "compatible", rd->compatible);
	a = gio_children_ubit32(a, "spi_cs", 0);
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
	/* The child is gone by now, or the bind has failed. */
	if (rd->g.open) {
		rd->g.open = FALSE;
		rd->leaving = cb;
		reset(rd, FOR_UNBIND);
		return;
	}
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	rd->timer_gcb = NULL;
	plat_dev_release(&rd->d, cb);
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
	&mgmt_ops, op_flags, 0, 4, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	PLAT_DEV_OPS(op_flags),
	GIO_EVENTS_OPS(OPS_GIO, META_GIO, op_flags),
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	PLAT_DEV_CBS,
	{ CB_EVENT, META_GIO, UDI_GIO_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0, 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
