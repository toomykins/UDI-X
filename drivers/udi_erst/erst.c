/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_erst/erst.c -- UDI driver for QEMU's ACPI error record store
 * "acpi-erst", a udi_gio provider (erst_gio.h). Written from ACPI 6.5, 18.5
 * "Error Serialization", and QEMU's docs/specs/acpi_erst.rst. See
 * PROVENANCE.md. One region, strict C90.
 *
 * BAR 0 has two registers. A write to ACTION starts one of ACPI's
 * serialization actions, with its argument or its result in VALUE. BAR 1 is
 * the exchange buffer for one record. ACPI describes the same accesses to an
 * operating system in its ERST table. The driver knows them and needs no
 * table.
 *
 * There is no interrupt, no DMA and no reset. An operation that is not over at
 * once is polled. If it takes longer than a second the request fails, and
 * later ones are refused until the device is ready again.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include "erst_gio.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2

#define CB_BUS_BIND	1
#define CB_GCB		2

/* PCI configuration space */
#define CFG_COMMAND	0x04
#define CFG_BARS	0x10
#define CFG_SIZE	0x40
#define N_BARS		2

/* registers in BAR 0, 64 bits each. ACTION takes 32-bit writes. */
#define R_ACTION	0x00
#define R_VALUE		0x08
#define R_VALUE_HI	0x0C
#define REG_SIZE	0x10

/* ACPI's serialization actions */
#define A_BEGIN_WRITE	0x0
#define A_BEGIN_READ	0x1
#define A_BEGIN_CLEAR	0x2
#define A_END		0x3
#define A_SET_OFFSET	0x4
#define A_EXECUTE	0x5
#define  EXECUTE_KEY	0x9C		/* QEMU wants this in VALUE */
#define A_GET_BUSY	0x6
#define  BUSY		0x1
#define A_GET_STATUS	0x7
#define A_GET_ID	0x8		/* and step to the next */
#define A_SET_ID	0x9
#define A_GET_COUNT	0xA
#define A_GET_LENGTH	0xE		/* of the exchange buffer */
#define A_GET_ATTR	0xF
#define  ATTR_NVRAM	0x2		/* the buffer is the store itself */
#define A_GET_TIMES	0x10

/* ACPI's command status */
#define S_SUCCESS	0
#define S_NO_SPACE	1
#define S_EMPTY		4
#define S_NOT_FOUND	5

/* the header of a record: UEFI, appendix N */
#define REC_SIGNATURE	0
#define REC_LENGTH	20
#define REC_ID		96

#define RECORD_SIZE_MIN	4096UL		/* what QEMU allows, and one READ piece */
#define ONES		0xFFFFFFFFUL
#define POLL_MS		10
#define MAX_POLLS	100
#define SCAN_IDS	64		/* in one trans list */
#define MAX_SCANS	1024		/* a store with more IDs never ends */

/* ---- PIO ------------------------------------------------------------------- */

/* words of the trans memory */
#define M_ONES		0
#define M_BARS		1		/* out: what the BARs hold, */
#define M_SIZES		3		/* and what they answer to all ones */
#define M_TEST		1		/* in: any two words */
#define M_ECHO		3		/* out: the same, if a device is there */
#define M_BUSY		5		/* out */
#define M_COUNT		6		/* out: records */
#define M_LENGTH	7		/* out, two words */
#define M_ATTR		9
#define M_TIMES		10		/* out, two words */
#define M_BEGIN		12		/* in: an action */
#define M_ID		13		/* in, two words */
#define M_STATUS	15		/* out */
#define M_AT		16		/* in: offset in the exchange buffer */
#define M_NUMBER	17		/* in: words, or IDs */
#define M_DATA		18
#define DATA_SIZE	2048
#define MEM_SIZE	(M_DATA * 4 + DATA_SIZE)

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define BARRIER		{ UDI_PIO_BARRIER, 0, 0 }
#define END		{ UDI_PIO_END_IMM, B2, 0 }
#define IN(r, sz, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), sz, (reg) }
#define OUT(r, sz, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), sz, (reg) }
/* register r <- word w, word w <- register r */
#define GETW(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define PUTW(r, w)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
/* R2 times between the trans memory at R1 and the device at R0 */
#define REP_IN(ms)	{ UDI_PIO_REP_IN_IND, B4, \
			  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R1, ms, R0, 1, R2) }
#define REP_OUT(ms)	{ UDI_PIO_REP_OUT_IND, B4, \
			  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R1, ms, R0, 1, R2) }
#define ACTION(a)	IMM(R0, a), OUT(R0, B4, R_ACTION)
#define VALUE(v)	IMM(R0, v), OUT(R0, B4, R_VALUE), \
			IMM(R0, 0), OUT(R0, B4, R_VALUE_HI)
#define SET(w)		GETW(R0, w), OUT(R0, B4, R_VALUE), \
			GETW(R0, (w) + 1), OUT(R0, B4, R_VALUE_HI)
#define GET(w)		IN(R0, B4, R_VALUE), PUTW(R0, w)
#define GET2(w)		GET(w), IN(R0, B4, R_VALUE_HI), PUTW(R0, (w) + 1)

/* The usual way to size BARs, with decoding off meanwhile. */
static udi_pio_trans_t cfg_list[] = {
	IN(R5, B2, CFG_COMMAND),
	IN(R4, B2, CFG_COMMAND), { UDI_PIO_AND_IMM + R4, B2, 0xFFFC },
	OUT(R4, B2, CFG_COMMAND),
	IMM(R0, CFG_BARS), IMM(R2, N_BARS),
	IMM(R1, M_BARS * 4), REP_IN(1),
	IMM(R1, M_ONES * 4), REP_OUT(0),
	IMM(R1, M_SIZES * 4), REP_IN(1),
	IMM(R1, M_BARS * 4), REP_OUT(1),
	OUT(R5, B2, CFG_COMMAND),
	END
};

#define L_PROBE		1
#define L_READY		2
#define L_EXECUTE	3
#define L_POLL		4
#define L_SCAN		5
#define L_NEXT_ID	6
#define L_LAST_ID	7

static udi_pio_trans_t reg_list[] = {
	LABEL(L_PROBE),
	ACTION(A_END),			/* whoever was here before us */
	ACTION(A_GET_LENGTH), GET2(M_LENGTH),
	ACTION(A_GET_ATTR), GET(M_ATTR),
	ACTION(A_GET_TIMES), GET2(M_TIMES),
	/* VALUE keeps what is written to it. A missing device does not. */
	LABEL(L_READY),
	SET(M_TEST), GET2(M_ECHO),
	ACTION(A_GET_BUSY), GET(M_BUSY),
	ACTION(A_GET_COUNT), GET(M_COUNT),
	END,
	LABEL(L_EXECUTE),
	BARRIER,			/* after the exchange buffer */
	GETW(R0, M_BEGIN), OUT(R0, B4, R_ACTION),
	VALUE(0), ACTION(A_SET_OFFSET),
	SET(M_ID), ACTION(A_SET_ID),
	VALUE(EXECUTE_KEY), ACTION(A_EXECUTE),
	LABEL(L_POLL),
	ACTION(A_GET_BUSY), GET(M_BUSY),
	{ UDI_PIO_AND_IMM + R0, B4, BUSY },
	SKIPZ(R0), END,
	ACTION(A_GET_STATUS), GET(M_STATUS),
	ACTION(A_END),
	END,
	/* Up to M_NUMBER IDs. The last one, all ones, resets the device's
	 * position to the first. */
	LABEL(L_SCAN),
	GETW(R2, M_NUMBER), IMM(R1, M_DATA * 4),
	LABEL(L_NEXT_ID),
	ACTION(A_GET_ID),
	IN(R3, B4, R_VALUE), { UDI_PIO_STORE + UDI_PIO_MEM + R1, B4, R3 }, ADDI(R1, 4),
	IN(R4, B4, R_VALUE_HI), { UDI_PIO_STORE + UDI_PIO_MEM + R1, B4, R4 }, ADDI(R1, 4),
	{ UDI_PIO_AND + R3, B4, R4 }, ADDI(R3, 1),
	SKIPNZ(R3), BR(L_LAST_ID),
	IMM(R0, 1), { UDI_PIO_SUB + R2, B4, R0 },
	SKIPZ(R2), BR(L_NEXT_ID),
	LABEL(L_LAST_ID),
	END
};

#define L_GET		1
#define L_PUT		2

/* M_NUMBER words between the data area and the exchange buffer */
static udi_pio_trans_t buffer_list[] = {
	LABEL(L_GET),
	GETW(R0, M_AT), IMM(R1, M_DATA * 4), GETW(R2, M_NUMBER),
	REP_IN(1),
	END,
	LABEL(L_PUT),
	GETW(R0, M_AT), IMM(R1, M_DATA * 4), GETW(R2, M_NUMBER),
	REP_OUT(1),
	END
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))
#define PIO_ATTR	(UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER)

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

/* The trans list that runs, or the next step of the current request. */
enum {
	NOTHING, SIZE_BARS, PROBE,	/* at bind */
	READY,				/* is the device there and free? */
	PUT, EXECUTE, POLL, GET,	/* one record */
	REWIND, SCAN,			/* LIST */
	FINISH				/* only the answer is left */
};

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t cfg, regs, buffer;
	udi_ubit32_t	*mem;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_boolean_t	running;
	udi_ubit32_t	record_size;	/* the largest record */
	udi_ubit32_t	times[2];	/* usual and longest, microseconds */
	udi_ubit32_t	test;		/* the latest M_TEST */
	int		io;

	udi_boolean_t	child_bound;
	udi_gio_bind_cb_t *child_unbind;
	udi_gio_xfer_cb_t *cur;
	int		step;
	udi_boolean_t	copying;	/* cur is in udi_buf_write() */
	udi_boolean_t	timer_on;
	udi_ubit8_t	polls;
	udi_ubit16_t	scans;
	udi_ubit32_t	at;		/* bytes moved so far, */
	udi_ubit32_t	length;		/* out of these */
	udi_ubit32_t	piece;
	udi_gio_xfer_cb_t *q[ERST_QUEUE];
	udi_ubit8_t	q_head, q_n;

	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	n_done;
} rdata_t;

static void run(rdata_t *rd);
static void after_probe(rdata_t *rd, int was);

static udi_ubit32_t
le32(const udi_ubit8_t *b)
{
	return (udi_ubit32_t)b[0] | (udi_ubit32_t)b[1] << 8 |
	       (udi_ubit32_t)b[2] << 16 | (udi_ubit32_t)b[3] << 24;
}

static void
put_le32(udi_ubit8_t *b, udi_ubit32_t v)
{
	int i;

	for (i = 0; i < 4; i++, v >>= 8)
		b[i] = (udi_ubit8_t)(v & 0xFF);
}

static udi_ubit8_t *
data(rdata_t *rd)
{
	return (udi_ubit8_t *)&rd->mem[M_DATA];
}

/* PIO moves words as numbers, and a record is a string of bytes: swap the
 * words of the data area if this CPU is big-endian. */
static void
word_order(rdata_t *rd, udi_ubit32_t words)
{
	udi_ubit32_t *w = &rd->mem[M_DATA];

	for (; words > 0; words--, w++)
		*w = le32((udi_ubit8_t *)w);
}

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_erst: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

/* ---- the current request ------------------------------------------------------- */

static void
answer(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->cur;

	rd->cur = NULL;
	if (st == UDI_OK) {
		rd->n_done++;
		udi_gio_xfer_ack(cb);
	} else
		udi_gio_xfer_nak(cb, st);
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	rd->copying = FALSE;
	rd->cur->data_buf = buf;
	run(rd);
}

/* The next len bytes of the answer, from the data area. The first ones
 * replace all that the client had in the buffer. */
static void
copy_out(rdata_t *rd, udi_ubit32_t len)
{
	udi_buf_t *buf = rd->cur->data_buf;
	udi_ubit32_t to = rd->at;

	rd->at += len;
	rd->copying = TRUE;
	/* may call back before it returns: nothing after this */
	udi_buf_write(copied, UDI_GCB(rd->cur), len != 0 ? data(rd) : NULL, len, buf,
		      to, to == 0 ? buf->buf_size : 0, rd->path);
}

static void
timer_expired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	run(rd);
}

static void
start_timer(rdata_t *rd)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = POLL_MS * 1000000UL;
	rd->timer_on = TRUE;
	udi_timer_start(timer_expired, rd->timer_gcb, t);
}

static void
stop_timer(rdata_t *rd)
{
	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = FALSE;
}

/* L_READY has run: take the first real step. */
static void
ready(rdata_t *rd)
{
	udi_gio_rw_params_t *params = rd->cur->tr_params;

	if (rd->mem[M_ECHO] != rd->test ||
	    rd->mem[M_ECHO + 1] != (~rd->test & ONES)) {
		udi_debug_printf("udi_erst: the device does not answer\n");
		answer(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (rd->mem[M_BUSY] & BUSY) {
		answer(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	rd->at = rd->length = 0;
	rd->polls = 0;
	rd->scans = 0;
	switch (rd->cur->op) {
	case ERST_OP_INFO:
		put_le32(data(rd), rd->mem[M_COUNT]);
		put_le32(data(rd) + 4, rd->record_size);
		put_le32(data(rd) + 8, rd->times[0]);
		put_le32(data(rd) + 12, rd->times[1]);
		rd->step = FINISH;
		copy_out(rd, ERST_INFO_SIZE);
		return;
	case ERST_OP_LIST:
		rd->length = (udi_ubit32_t)rd->cur->data_buf->buf_size;
		rd->step = REWIND;
		return;
	case ERST_OP_WRITE:
		rd->length = (udi_ubit32_t)rd->cur->data_buf->buf_size;
		rd->step = PUT;
		return;
	default:				/* READ or CLEAR */
		rd->mem[M_ID] = params->offset_lo;
		rd->mem[M_ID + 1] = params->offset_hi;
		rd->mem[M_BEGIN] = rd->cur->op == ERST_OP_READ ?
				   A_BEGIN_READ : A_BEGIN_CLEAR;
		rd->step = EXECUTE;
		return;
	}
}

/* Bring the next piece of a record into the data area for L_PUT. FALSE: this
 * is not a record, and nothing has reached the device. */
static udi_boolean_t
take_piece(rdata_t *rd)
{
	udi_ubit8_t *b = data(rd);
	udi_ubit32_t words;

	rd->piece = rd->length - rd->at;
	if (rd->piece > DATA_SIZE)
		rd->piece = DATA_SIZE;
	words = (rd->piece + 3) / 4;
	rd->mem[M_DATA + words - 1] = 0;	/* what follows an odd end */
	udi_buf_read(rd->cur->data_buf, rd->at, rd->piece, b);
	if (rd->at == 0) {
		rd->mem[M_ID] = le32(b + REC_ID);
		rd->mem[M_ID + 1] = le32(b + REC_ID + 4);
		rd->mem[M_BEGIN] = A_BEGIN_WRITE;
		if (udi_memcmp(b + REC_SIGNATURE, "CPER", 4) != 0 ||
		    le32(b + REC_LENGTH) != rd->length ||
		    (rd->mem[M_ID] | rd->mem[M_ID + 1]) == 0 ||
		    (rd->mem[M_ID] & rd->mem[M_ID + 1]) == ONES)
			return FALSE;
	}
	word_order(rd, words);
	rd->mem[M_AT] = rd->at;
	rd->mem[M_NUMBER] = words;
	return TRUE;
}

/* L_EXECUTE or L_POLL has run. */
static void
executed(rdata_t *rd)
{
	udi_ubit32_t status = rd->mem[M_STATUS];

	if (rd->mem[M_BUSY] & BUSY) {
		if (rd->polls++ == MAX_POLLS) {
			udi_debug_printf("udi_erst: action %u timed out\n",
					 (unsigned)rd->mem[M_BEGIN]);
			answer(rd, UDI_STAT_TIMEOUT);
			return;
		}
		rd->step = POLL;
		start_timer(rd);
		return;
	}
	switch (status) {
	case S_SUCCESS:
		if (rd->cur->op == ERST_OP_READ)
			rd->step = GET;
		else
			answer(rd, UDI_OK);
		return;
	case S_NO_SPACE:
		answer(rd, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	case S_EMPTY:
	case S_NOT_FOUND:
		answer(rd, UDI_STAT_INVALID_STATE);
		return;
	default:
		udi_debug_printf("udi_erst: action %u failed with status %u\n",
				 (unsigned)rd->mem[M_BEGIN], (unsigned)status);
		answer(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
}

/* L_GET has run. The first piece holds the header, which nobody has checked:
 * the store may come from elsewhere. */
static void
got_piece(rdata_t *rd)
{
	udi_ubit8_t *b = data(rd);
	udi_gio_rw_params_t *params = rd->cur->tr_params;
	udi_ubit32_t lo, hi;

	word_order(rd, rd->mem[M_NUMBER]);
	if (rd->at == 0) {
		rd->length = le32(b + REC_LENGTH);
		lo = le32(b + REC_ID);
		hi = le32(b + REC_ID + 4);
		if (rd->length < ERST_RECORD_MIN || rd->length > rd->record_size ||
		    ((params->offset_lo | params->offset_hi) != 0 &&
		     (params->offset_lo != lo || params->offset_hi != hi))) {
			udi_debug_printf("udi_erst: record %08x%08x is damaged\n",
					 (unsigned)params->offset_hi,
					 (unsigned)params->offset_lo);
			answer(rd, UDI_STAT_DATA_ERROR);
			return;
		}
		if (rd->length > rd->cur->data_buf->buf_size) {
			answer(rd, UDI_STAT_DATA_OVERRUN);
			return;
		}
	}
	rd->piece = rd->length - rd->at;
	if (rd->piece > DATA_SIZE)
		rd->piece = DATA_SIZE;
	rd->step = rd->at + rd->piece == rd->length ? FINISH : GET;
	copy_out(rd, rd->piece);
}

/* L_SCAN has run, for REWIND until the end was seen, then for the IDs. */
static void
scanned(rdata_t *rd)
{
	udi_ubit32_t n, i, *id = &rd->mem[M_DATA];
	udi_boolean_t end = FALSE;

	for (n = 0; n < rd->mem[M_NUMBER]; n++) {
		end = (id[2 * n] & id[2 * n + 1]) == ONES;
		if (end || (id[2 * n] | id[2 * n + 1]) == 0)
			break;
	}
	if (!end && (n < rd->mem[M_NUMBER] || ++rd->scans == MAX_SCANS)) {
		udi_debug_printf("udi_erst: the list of records has no end\n");
		answer(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (rd->step == REWIND) {
		if (end) {
			rd->step = SCAN;
			rd->scans = 0;
		}
		return;
	}
	if (end || rd->at + n * 8 == rd->length)
		rd->step = FINISH;
	if (n == 0 && rd->at != 0)
		return;			/* the end, after a full last scan */
	for (i = 0; i < 2 * n; i++)
		put_le32((udi_ubit8_t *)&id[i], id[i]);
	copy_out(rd, n * 8);
}

/* ---- the engine ------------------------------------------------------------------ */

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	int was = rd->io;

	(void)buf;
	(void)result;
	rd->io = NOTHING;
	if (was == SIZE_BARS || was == PROBE) {
		if (st != UDI_OK)
			bind_fail(rd, "register access", UDI_STAT_HW_PROBLEM);
		else
			after_probe(rd, was);
		return;
	}
	if (st != UDI_OK)
		answer(rd, UDI_STAT_HW_PROBLEM);
	else switch (was) {
	case READY:
		ready(rd);
		break;
	case PUT:
		rd->at += rd->piece;
		if (rd->at == rd->length)
			rd->step = EXECUTE;
		break;
	case EXECUTE:
	case POLL:
		executed(rd);
		break;
	case GET:
		got_piece(rd);
		break;
	default:				/* REWIND or SCAN */
		scanned(rd);
		break;
	}
	run(rd);
}

static void
io(rdata_t *rd, int what, udi_pio_handle_t h, udi_index_t label)
{
	udi_assert(rd->io == NOTHING);
	rd->io = what;
	/* may call back before it returns: nothing after this */
	udi_pio_trans(io_done, rd->io_gcb, h, label, NULL, rd->mem);
}

/* Is the device there? A new number each time, never 0 or all ones. */
static void
io_ready(rdata_t *rd, int what, udi_index_t label)
{
	rd->test = (rd->test + 1) & 0xFFFF;
	rd->test |= 0x5AC30000UL;
	rd->mem[M_TEST] = rd->test;
	rd->mem[M_TEST + 1] = ~rd->test & ONES;
	io(rd, what, rd->regs, label);
}

static void
next_step(rdata_t *rd)
{
	udi_ubit32_t left;

	switch (rd->step) {
	case READY:
		io_ready(rd, READY, L_READY);
		return;
	case PUT:
		if (!take_piece(rd)) {
			answer(rd, UDI_STAT_NOT_UNDERSTOOD);
			run(rd);
			return;
		}
		io(rd, PUT, rd->buffer, L_PUT);
		return;
	case EXECUTE:
		io(rd, EXECUTE, rd->regs, L_EXECUTE);
		return;
	case POLL:
		io(rd, POLL, rd->regs, L_POLL);
		return;
	case GET:
		/* The first piece is always there, as DATA_SIZE is less than
		 * RECORD_SIZE_MIN. */
		left = rd->at == 0 ? DATA_SIZE : rd->length - rd->at;
		rd->mem[M_AT] = rd->at;
		rd->mem[M_NUMBER] = left < DATA_SIZE ? (left + 3) / 4 : DATA_SIZE / 4;
		io(rd, GET, rd->buffer, L_GET);
		return;
	case REWIND:
	case SCAN:
		left = rd->step == REWIND ? SCAN_IDS : (rd->length - rd->at) / 8;
		rd->mem[M_NUMBER] = left < SCAN_IDS ? left : SCAN_IDS;
		io(rd, rd->step, rd->regs, L_SCAN);
		return;
	default:				/* FINISH */
		answer(rd, UDI_OK);
		run(rd);
		return;
	}
}

static udi_gio_xfer_cb_t *
dequeue(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->q[rd->q_head];

	rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % ERST_QUEUE);
	rd->q_n--;
	return cb;
}

/* Do the next thing. Called whenever something has ended or arrived. */
static void
run(rdata_t *rd)
{
	udi_gio_bind_cb_t *u = rd->child_unbind;

	if (rd->io != NOTHING || rd->copying)
		return;
	if (u != NULL) {
		/* An operation that the device still works on goes on. The
		 * next request finds out. */
		stop_timer(rd);
		if (rd->cur != NULL)
			answer(rd, UDI_STAT_TERMINATED);
		while (rd->q_n > 0)
			udi_gio_xfer_nak(dequeue(rd), UDI_STAT_TERMINATED);
		rd->child_unbind = NULL;
		rd->child_bound = FALSE;
		udi_gio_unbind_ack(u);
		return;
	}
	if (rd->unbind != NULL) {
		rd->running = FALSE;
		udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
		return;
	}
	if (rd->timer_on)
		return;
	if (rd->cur == NULL) {
		if (rd->q_n == 0)
			return;
		rd->cur = dequeue(rd);
		rd->step = READY;
	}
	next_step(rd);
}

/* ---- bind, in the order of the functions ------------------------------------------ */

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->cfg = rd->regs = rd->buffer = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static udi_boolean_t
mapped(rdata_t *rd, udi_pio_handle_t h)
{
	if (!UDI_HANDLE_IS_NULL(h, udi_pio_handle_t))
		return TRUE;
	bind_fail(rd, "no register mapping", UDI_STAT_RESOURCE_UNAVAIL);
	return FALSE;
}

static void
cfg_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->cfg = h;
	if (!mapped(rd, h))
		return;
	io(rd, SIZE_BARS, h, 0);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	rd->mem[M_ONES] = ONES;
	udi_pio_map(cfg_mapped, gcb, UDI_PCI_CONFIG_SPACE, 0, CFG_SIZE, cfg_list,
		    NELEM(cfg_list), PIO_ATTR, 0, 0);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_mem_alloc(got_mem, gcb, MEM_SIZE, UDI_MEM_MOVABLE);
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
	udi_buf_path_alloc(got_path, gcb);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));	/* an unbind will not see it */
		bind_fail(rd, "no bus", st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	rd->constraints = constraints;		/* ours to free */
	rd->have_constraints = TRUE;
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

/* The size of a 32-bit memory BAR, or 0. */
static udi_ubit32_t
bar_size(rdata_t *rd, unsigned bar)
{
	udi_ubit32_t v = rd->mem[M_SIZES + bar];

	if ((v & 7) != 0 || v < 0x10)
		return 0;
	return (~(v & 0xFFFFFFF0UL) + 1) & ONES;
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	if (!mapped(rd, h))
		return;
	io_ready(rd, PROBE, L_PROBE);
}

static void
buffer_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;
	udi_channel_event_cb_t *cb = rd->bound_cb;

	rd->buffer = h;
	if (!mapped(rd, h))
		return;
	udi_debug_printf("udi_erst: %u records of up to %u bytes\n",
			 (unsigned)rd->mem[M_COUNT], (unsigned)rd->record_size);
	rd->running = TRUE;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, UDI_OK);
}

static void
after_probe(rdata_t *rd, int was)
{
	udi_ubit32_t size;

	if (was == SIZE_BARS) {
		/* The words are used again: keep the one that matters. */
		rd->record_size = bar_size(rd, 1);
		if (bar_size(rd, 0) < REG_SIZE || rd->record_size < RECORD_SIZE_MIN) {
			bind_fail(rd, "unexpected BARs", UDI_STAT_CANNOT_BIND);
			return;
		}
		udi_pio_map(regs_mapped, rd->bus_gcb, UDI_PCI_BAR_0, 0, REG_SIZE,
			    reg_list, NELEM(reg_list), PIO_ATTR, 0, 0);
		return;
	}
	size = rd->mem[M_LENGTH];
	if (rd->mem[M_ECHO] != rd->test || rd->mem[M_ECHO + 1] != (~rd->test & ONES)) {
		bind_fail(rd, "the registers do not answer", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (rd->mem[M_LENGTH + 1] != 0 || size < RECORD_SIZE_MIN ||
	    (size & (size - 1)) != 0 || size > rd->record_size) {
		bind_fail(rd, "odd record size", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (rd->mem[M_ATTR] & ATTR_NVRAM) {
		bind_fail(rd, "no support for a store in NVRAM", UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->record_size = size;
	rd->times[0] = rd->mem[M_TIMES];
	rd->times[1] = rd->mem[M_TIMES + 1];
	udi_pio_map(buffer_mapped, rd->bus_gcb, UDI_PCI_BAR_1, 0, size, buffer_list,
		    NELEM(buffer_list), PIO_ATTR, 0, 0);
}

/* ---- unbind -------------------------------------------------------------------------- */

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	udi_pio_unmap(rd->buffer);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->cfg);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_erst: unbound after %u requests\n",
			 (unsigned)rd->n_done);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- udi_gio provider ------------------------------------------------------------------ */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (!rd->running || rd->child_bound || rd->unbind != NULL) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	udi_gio_bind_ack(cb, 0, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->child_unbind = cb;
	run(rd);
}

/* Is the ID in tr_params one that a record can have? */
static udi_boolean_t
valid_id(const udi_gio_rw_params_t *params, udi_boolean_t first)
{
	if (params == NULL || (params->offset_lo & params->offset_hi) == ONES)
		return FALSE;
	return first || (params->offset_lo | params->offset_hi) != 0;
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_boolean_t good;
	udi_status_t st = UDI_OK;

	switch (cb->op) {
	case ERST_OP_INFO:
		good = len == ERST_INFO_SIZE;
		break;
	case ERST_OP_LIST:
		good = len != 0 && len % 8 == 0;
		break;
	case ERST_OP_READ:
		good = len >= ERST_RECORD_MIN && valid_id(cb->tr_params, TRUE);
		break;
	case ERST_OP_WRITE:
		good = len >= ERST_RECORD_MIN && len <= rd->record_size;
		break;
	case ERST_OP_CLEAR:
		good = valid_id(cb->tr_params, FALSE);
		break;
	default:
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (!good)
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (!rd->child_bound || rd->child_unbind != NULL)
		st = UDI_STAT_TERMINATED;
	else if (rd->q_n == ERST_QUEUE)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % ERST_QUEUE] = cb;
	rd->q_n++;
	/* A request between two of its steps goes on by itself. */
	if (rd->cur == NULL)
		run(rd);
}

/* ---- management ------------------------------------------------------------------------ */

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
		if (!rd->running)
			break;
		udi_strcpy(a[0].attr_name, "gio_type");
		udi_strcpy((char *)a[0].attr_value, "erst");
		a[0].attr_length = 5;
		a[0].attr_type = UDI_ATTR_STRING;
		udi_strcpy(a[1].attr_name, "address_locator");
		udi_strcpy((char *)a[1].attr_value, "0");
		a[1].attr_length = 2;
		a[1].attr_type = UDI_ATTR_STRING;
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
		return;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the one child never changes */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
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
	run(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ----------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack,
	udi_intr_attach_ack_unused, udi_intr_detach_ack_unused
};
static udi_gio_provider_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req,
	udi_gio_event_res_unused
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_GIO, META_GIO, UDI_GIO_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&gio_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
