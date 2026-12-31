/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_i8237/i8237.c -- UDI driver for the two 8237 DMA controllers of
 * a PC/AT and of Intel's 82374EB, a udi_gio provider with a child for each
 * channel (i8237_gio.h). See PROVENANCE.md. One region, strict C90.
 *
 * Three things in the hardware concern all channels of a controller, so one
 * driver has to own it: the flip-flop that selects the low or high byte of an
 * address or count, the status register, whose terminal count bits go away when
 * it is read, and the reset.
 *
 * One trans list or copy runs at a time. step() picks what is next.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "i8237_gio.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2

#define CB_BUS_BIND	1
#define CB_GCB		2

/* register sets, see udiprops.txt */
enum { SET_BYTES, SET_PAGE, SET_WORDS, SET_HIGH, SET_SG, N_SETS, N_SETS_PC = SET_HIGH };
static const udi_ubit8_t set_size[N_SETS] = { 0x10, 0x10, 0x20, 0x10, 0x40 };

/* The 8237: registers 0 to 7 are the address and count of each channel. */
#define DMA_COMMAND	0x8		/* write */
#define DMA_STATUS	0x8		/* read; the low bits are gone afterwards */
#define DMA_MASK	0xA		/* bit 2 closes the channel in bits 0 and 1 */
#define DMA_MODE	0xB
#define DMA_CLEAR	0xC		/* any value: the low byte is next */
#define DMA_RESET	0xD		/* any value: also closes all channels */
#define MASK_CLOSE	0x04
#define MODE_SINGLE	0x40		/* the CPU gets the bus after each byte */
#define MODE_CASCADE	0xC0

#define SG_COMMAND	0x10		/* 82374, one for each channel */
#define SG_STOP		0x42

#define CHANNELS	8		/* number 4 connects the controllers */
#define CASCADE		4
#define BUFFER_BITS	15
#define BUFFER_SIZE	(1UL << BUFFER_BITS)
#define QUEUE		4		/* requests waiting, for each channel */
#define POLL_MS		5		/* while a client waits for an end */

/* ---- PIO ------------------------------------------------------------------- */

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define R7	UDI_PIO_R7
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B2, UDI_PIO_Z }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B1, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B1, (reg) }
#define INAT(r, at)	{ UDI_PIO_IN_IND + (r), B1, (at) }	/* at: a register */
#define OUTAT(r, at)	{ UDI_PIO_OUT_IND + (r), B1, (at) }
#define GET(r, i)	IMM(R7, i), IMM(r, 0), \
			{ UDI_PIO_LOAD + UDI_PIO_SCRATCH + R7, B1, (r) }
#define XOR(r, s)	{ UDI_PIO_XOR + (r), B2, (s) }
#define OR(r, s)	{ UDI_PIO_OR + (r), B2, (s) }
#define HIGH(r)		{ UDI_PIO_SHIFT_LEFT + (r), B2, 8 }
#define END(r)		{ UDI_PIO_END, B2, (r) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }

/* bytes in scratch */
enum { S_PORT, S_COUNT_PORT, S_ADDRESS, S_COUNT = S_ADDRESS + 2, S_MODE = S_COUNT + 2,
       S_MASK, S_RESULT, SCRATCH = S_RESULT + 2 };

#define L_RESET		1	/* the result is 0 if the registers work */
#define L_CASCADE	2
#define L_PROGRAM	3	/* the channel is closed afterwards */
#define L_CLOSE		4
#define L_COUNT		5	/* also store the count in scratch */
#define L_STATUS	6
#define L_OPEN		7	/* the last number at which a list can start */
#define L_SECOND	8
#define L_BAD		9
/* L_PROGRAM to L_STATUS give the status register, or this: the controller did
 * not take the count. */
#define BAD_COUNT	0x100

/* The registers of the second controller are two ports apart. */
#define CONTROLLER(k) { \
	LABEL(L_RESET), \
	IMM(R0, 0), OUT(R0, DMA_RESET * (k)), OUT(R0, DMA_COMMAND * (k)), \
	OUT(R0, DMA_CLEAR * (k)), \
	IMM(R1, 0x55), OUT(R1, 0), IMM(R2, 0xAA), OUT(R2, 0), \
	OUT(R0, DMA_CLEAR * (k)), \
	IMM(R3, 0), IN(R3, 0), IMM(R4, 0), IN(R4, 0), \
	XOR(R3, R1), XOR(R4, R2), OR(R3, R4), END(R3), \
	\
	LABEL(L_CASCADE), \
	IMM(R0, MODE_CASCADE), OUT(R0, DMA_MODE * (k)), \
	IMM(R0, 0), OUT(R0, DMA_MASK * (k)), ENDI(0), \
	\
	LABEL(L_PROGRAM), \
	GET(R0, S_MASK), OUT(R0, DMA_MASK * (k)), OUT(R0, DMA_CLEAR * (k)), \
	GET(R0, S_MODE), OUT(R0, DMA_MODE * (k)), \
	GET(R4, S_PORT), GET(R5, S_COUNT_PORT), \
	GET(R0, S_ADDRESS), OUTAT(R0, R4), GET(R0, S_ADDRESS + 1), OUTAT(R0, R4), \
	GET(R1, S_COUNT), OUTAT(R1, R5), GET(R2, S_COUNT + 1), OUTAT(R2, R5), \
	OUT(R0, DMA_CLEAR * (k)), \
	IMM(R3, 0), INAT(R3, R5), XOR(R3, R1), SKIPZ(R3), BR(L_BAD), \
	INAT(R3, R5), XOR(R3, R2), SKIPZ(R3), BR(L_BAD), \
	/* an end that this shows is that of an earlier transfer */ \
	IMM(R6, 0), IN(R6, DMA_STATUS * (k)), END(R6), \
	LABEL(L_BAD), \
	ENDI(BAD_COUNT), \
	\
	LABEL(L_OPEN), \
	GET(R0, S_MASK), { UDI_PIO_AND_IMM + R0, B2, 3 }, OUT(R0, DMA_MASK * (k)), \
	ENDI(0), \
	\
	LABEL(L_CLOSE), \
	GET(R0, S_MASK), OUT(R0, DMA_MASK * (k)), \
	LABEL(L_STATUS), \
	IMM(R6, 0), IN(R6, DMA_STATUS * (k)), END(R6), \
	\
	/* The two halves of a running count are not from one moment. If the \
	 * high byte is the same twice, the second pair is right. Otherwise it \
	 * has just changed, and the first pair is. */ \
	LABEL(L_COUNT), \
	GET(R4, S_COUNT_PORT), OUT(R4, DMA_CLEAR * (k)), \
	IMM(R0, 0), IMM(R1, 0), IMM(R2, 0), IMM(R3, 0), \
	INAT(R0, R4), INAT(R1, R4), INAT(R2, R4), INAT(R3, R4), \
	IMM(R6, 0), IN(R6, DMA_STATUS * (k)), \
	IMM(R7, S_RESULT), \
	IMM(R5, 0), XOR(R5, R1), XOR(R5, R3), \
	SKIPZ(R5), BR(L_SECOND), \
	HIGH(R3), OR(R3, R2), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R7, B2, R3 }, END(R6), \
	LABEL(L_SECOND), \
	HIGH(R1), OR(R1, R0), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R7, B2, R1 }, END(R6) }

static udi_pio_trans_t bytes_list[] = CONTROLLER(1);
static udi_pio_trans_t words_list[] = CONTROLLER(2);

static udi_pio_trans_t page_list[] = {
	GET(R4, S_PORT), GET(R0, S_ADDRESS), OUTAT(R0, R4), ENDI(0)
};

/* Firmware may have left a scatter/gather transfer. */
static udi_pio_trans_t sg_list[] = {
	IMM(R0, SG_STOP),
	OUT(R0, SG_COMMAND + 0), OUT(R0, SG_COMMAND + 1), OUT(R0, SG_COMMAND + 2),
	OUT(R0, SG_COMMAND + 3), OUT(R0, SG_COMMAND + 5), OUT(R0, SG_COMMAND + 6),
	OUT(R0, SG_COMMAND + 7), ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))
static const struct {
	udi_pio_trans_t	*list;
	udi_ubit16_t	n;
} lists[N_SETS] = {
	{ bytes_list, NELEM(bytes_list) }, { page_list, NELEM(page_list) },
	{ words_list, NELEM(words_list) }, { page_list, NELEM(page_list) },
	{ sg_list, NELEM(sg_list) }
};

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;	/* the channel's number */
} chan_t;

typedef struct {
	udi_ubit8_t	number;
	udi_boolean_t	bound;
	udi_gio_bind_cb_t *unbind;
	udi_gio_xfer_cb_t *q[QUEUE];
	udi_ubit8_t	q_head, q_n;

	udi_dma_handle_t dmah;
	udi_ubit8_t	*mem;		/* BUFFER_SIZE; NULL: none */
	udi_ubit32_t	bus;

	udi_boolean_t	open, cyclic;
	udi_boolean_t	ended;		/* the end was seen and no WAIT took it */
	udi_ubit32_t	len;		/* 0: never started */
	udi_gio_xfer_cb_t *wait;
	udi_timestamp_t	since;
	udi_ubit32_t	limit;		/* ms, 0: none */
} channel_t;

/* The trans list that is running. Those from IO_PROGRAM on give the status
 * register. A start takes PAGE, PROGRAM, HIGH and OPEN, in this order: the 82374
 * clears a channel's high page register when its page or address register is
 * written. */
enum { IO_RESET, IO_CASCADE, IO_SG, IO_PAGE, IO_HIGH, IO_OPEN, IO_PROGRAM, IO_CLOSE,
       IO_COUNT, IO_STATUS };

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;		/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	char		compatible[UDI_MAX_ATTR_SIZE];
	udi_boolean_t	eisa;			/* an 82374 */
	udi_pio_handle_t regs[N_SETS];
	udi_index_t	n_regs;
	udi_boolean_t	running;
	udi_mgmt_cb_t	*unbind;

	udi_boolean_t	busy;			/* a trans list or a copy */
	udi_boolean_t	looping;
	int		io;
	udi_index_t	io_controller;
	channel_t	*io_ch;
	udi_gio_xfer_cb_t *cur;			/* the request, of channel io_ch */
	udi_index_t	turn;
	udi_boolean_t	look[2];		/* read this controller's status */
	udi_boolean_t	timer_on, ticked;
	udi_ubit8_t	reply[I8237_STATUS_SIZE];
	channel_t	ch[CHANNELS];
} rdata_t;

static void next(rdata_t *rd);
static void bind_next(rdata_t *rd);

/* ---- the registers --------------------------------------------------------------- */

static void io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result);

/* channel_io() sets the scratch space for those that need it. */
static void
io(rdata_t *rd, int what, udi_index_t controller)
{
	static const udi_ubit8_t label[] = {
		L_RESET, L_CASCADE, 0, 0, 0, L_OPEN, L_PROGRAM, L_CLOSE, L_COUNT, L_STATUS
	};
	udi_ubit8_t set;

	set = what == IO_SG ? SET_SG : what == IO_PAGE ? SET_PAGE :
	      what == IO_HIGH ? SET_HIGH : controller == 0 ? SET_BYTES : SET_WORDS;
	rd->busy = TRUE;
	rd->io = what;
	rd->io_controller = controller;
	udi_pio_trans(io_done, rd->io_gcb, rd->regs[set], label[what], NULL, NULL);
}

static void
channel_io(rdata_t *rd, int what, channel_t *ch)
{
	/* ports of the page registers, from 0x80 or 0x480 */
	static const udi_ubit8_t page[CHANNELS] = { 7, 3, 1, 2, 0xF, 0xB, 9, 0xA };
	udi_ubit8_t *s = rd->io_gcb->scratch;
	udi_index_t controller = ch->number >> 2, n = ch->number & 3;
	udi_ubit32_t at = ch->bus >> controller, count = (ch->len >> controller) - 1;

	rd->io_ch = ch;
	if (what == IO_PAGE || what == IO_HIGH) {
		s[S_PORT] = page[ch->number];
		s[S_ADDRESS] = (udi_ubit8_t)(ch->bus >> (what == IO_PAGE ? 16 : 24) & 0xFF);
	} else {
		s[S_PORT] = (udi_ubit8_t)(2 * n << controller);
		s[S_COUNT_PORT] = (udi_ubit8_t)((2 * n + 1) << controller);
		s[S_ADDRESS] = (udi_ubit8_t)(at & 0xFF);
		s[S_ADDRESS + 1] = (udi_ubit8_t)(at >> 8 & 0xFF);
		s[S_COUNT] = (udi_ubit8_t)(count & 0xFF);
		s[S_COUNT + 1] = (udi_ubit8_t)(count >> 8 & 0xFF);
		s[S_MASK] = (udi_ubit8_t)(MASK_CLOSE | n);
		if (what == IO_PROGRAM) {
			udi_gio_rw_params_t *params = rd->cur->tr_params;

			s[S_MODE] = (udi_ubit8_t)(MODE_SINGLE | params->offset_hi | n);
		}
	}
	io(rd, what, controller);
}

/* The terminal count bits of all four channels. */
static void
collect(rdata_t *rd, udi_index_t controller, udi_ubit16_t status)
{
	udi_index_t i;

	for (i = 0; i < 4; i++)
		if ((status >> i & 1) != 0 && rd->ch[4 * controller + i].open)
			rd->ch[4 * controller + i].ended = TRUE;
}

/* ---- requests ------------------------------------------------------------------ */

static void
answer(udi_gio_xfer_cb_t *cb, udi_status_t st)
{
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
}

static void
finish(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->cur;

	rd->cur = NULL;
	answer(cb, rd->io_ch->unbind != NULL ? UDI_STAT_TERMINATED : st);
}

static void
end_wait(channel_t *ch, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = ch->wait;

	ch->wait = NULL;
	if (cb != NULL)
		answer(cb, st);
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	rd->cur->data_buf = buf;
	rd->busy = FALSE;
	finish(rd, UDI_OK);
	next(rd);
}

/* Replace what is in data_buf, and finish. */
static void
copy(rdata_t *rd, const void *from, udi_size_t len)
{
	udi_buf_t *buf = rd->cur->data_buf;

	rd->busy = TRUE;
	udi_buf_write(copied, UDI_GCB(rd->cur), from, len, buf, 0, buf->buf_size, rd->path);
}

/* The count is one less than what is left, and 0xFFFF at the end. */
static udi_status_t
status_reply(rdata_t *rd, udi_ubit16_t status)
{
	const channel_t *ch = rd->io_ch;
	udi_ubit16_t count = *(udi_ubit16_t *)((udi_ubit8_t *)rd->io_gcb->scratch + S_RESULT);
	udi_ubit32_t left = (((udi_ubit32_t)count + 1) & 0xFFFF) << (ch->number >> 2);
	udi_ubit32_t flags = 0;
	udi_index_t i;

	if (ch->len == 0 || (ch->ended && !ch->cyclic))
		left = 0;		/* it may have begun again */
	if (left > ch->len)
		return UDI_STAT_HW_PROBLEM;
	if (ch->open && (!ch->ended || ch->cyclic))
		flags |= I8237_S_OPEN;
	if (ch->ended)
		flags |= I8237_S_ENDED;
	if ((status >> (4 + (ch->number & 3)) & 1) != 0)
		flags |= I8237_S_REQUEST;
	for (i = 0; i < 4; i++) {
		rd->reply[i] = (udi_ubit8_t)(left >> 8 * i & 0xFF);
		rd->reply[4 + i] = (udi_ubit8_t)(flags >> 8 * i & 0xFF);
	}
	return UDI_OK;
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	channel_t *ch = rd->io_ch;
	udi_index_t i;

	(void)buf;
	rd->busy = FALSE;
	if (!rd->running) {
		if (st != UDI_OK || result != 0)
			rd->io = -1;
		bind_next(rd);
		return;
	}
	if (st == UDI_OK && rd->io >= IO_PROGRAM && result < BAD_COUNT)
		collect(rd, rd->io_controller, result);
	switch (rd->io) {
	case IO_PAGE:
	case IO_HIGH:
		if (st != UDI_OK)
			finish(rd, UDI_STAT_HW_PROBLEM);
		else
			channel_io(rd, rd->io == IO_PAGE ? IO_PROGRAM : IO_OPEN, ch);
		break;
	case IO_PROGRAM:
		if (st != UDI_OK || result >= BAD_COUNT) {
			udi_debug_printf("udi_i8237: channel %u does not take a count\n",
					 (unsigned)ch->number);
			finish(rd, UDI_STAT_HW_PROBLEM);
			break;
		}
		channel_io(rd, rd->eisa ? IO_HIGH : IO_OPEN, ch);
		break;
	case IO_OPEN:
		ch->open = st == UDI_OK;
		finish(rd, st != UDI_OK ? UDI_STAT_HW_PROBLEM : UDI_OK);
		break;
	case IO_CLOSE:
		/* After a failure there is nothing else to try. */
		if (st != UDI_OK)
			udi_debug_printf("udi_i8237: cannot close channel %u\n",
					 (unsigned)ch->number);
		ch->open = FALSE;
		if (rd->cur != NULL) {		/* a STOP */
			end_wait(ch, ch->ended ? UDI_OK : UDI_STAT_ABORTED);
			finish(rd, st != UDI_OK ? UDI_STAT_HW_PROBLEM : UDI_OK);
		}
		break;
	case IO_COUNT:
		st = st != UDI_OK ? UDI_STAT_HW_PROBLEM : status_reply(rd, result);
		if (st != UDI_OK)
			finish(rd, st);
		else
			copy(rd, rd->reply, sizeof rd->reply);
		break;
	case IO_STATUS:
		if (st != UDI_OK)
			for (i = 0; i < 4; i++)
				end_wait(&rd->ch[4 * rd->io_controller + i],
					 UDI_STAT_HW_PROBLEM);
		break;
	default:
		break;
	}
	next(rd);
}

static void
serve(rdata_t *rd, channel_t *ch, udi_gio_xfer_cb_t *cb)
{
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t lo = params->offset_lo, hi = params->offset_hi;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_status_t st = UDI_STAT_NOT_UNDERSTOOD;

	rd->cur = cb;
	rd->io_ch = ch;
	switch (cb->op) {
	case UDI_GIO_OP_READ:
	case UDI_GIO_OP_WRITE:
		if (hi != 0 || lo > BUFFER_SIZE || len > BUFFER_SIZE - lo)
			break;
		st = UDI_OK;
		if (len == 0)
			break;
		if (cb->op == UDI_GIO_OP_READ) {
			udi_dma_mem_barrier(ch->dmah);
			copy(rd, ch->mem + lo, len);
			return;
		}
		udi_buf_read(cb->data_buf, 0, len, ch->mem + lo);
		udi_dma_mem_barrier(ch->dmah);
		break;
	case I8237_GIO_OP_START:
		if (((hi & ~(udi_ubit32_t)I8237_CYCLIC) != I8237_FROM_DEVICE &&
		     (hi & ~(udi_ubit32_t)I8237_CYCLIC) != I8237_TO_DEVICE) || len != 0 ||
		    lo == 0 || lo > BUFFER_SIZE || (lo & ch->number >> 2) != 0)
			break;
		if (ch->open) {
			st = UDI_STAT_INVALID_STATE;
			break;
		}
		ch->len = lo;
		ch->cyclic = (hi & I8237_CYCLIC) != 0;
		ch->ended = FALSE;
		udi_dma_mem_barrier(ch->dmah);
		channel_io(rd, IO_PAGE, ch);
		return;
	case I8237_GIO_OP_WAIT:
		if (hi != 0 || len != 0)
			break;
		if (ch->wait != NULL) {
			st = UDI_STAT_BUSY;
		} else if (!ch->open && !ch->ended) {
			st = UDI_STAT_INVALID_STATE;
		} else {
			rd->cur = NULL;
			ch->wait = cb;
			ch->since = udi_time_current();
			ch->limit = lo;
			rd->look[ch->number >> 2] = TRUE;
			return;
		}
		break;
	case I8237_GIO_OP_STOP:
		if (lo != 0 || hi != 0 || len != 0)
			break;
		if (ch->open) {
			channel_io(rd, IO_CLOSE, ch);
			return;
		}
		st = UDI_OK;
		break;
	case I8237_GIO_OP_STATUS:
		if (lo != 0 || hi != 0 || len != I8237_STATUS_SIZE)
			break;
		channel_io(rd, IO_COUNT, ch);
		return;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
		break;
	}
	finish(rd, st);
}

/* ---- what is next ----------------------------------------------------------------- */

static void
tick(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	udi_index_t i;

	rd->timer_on = FALSE;
	rd->ticked = TRUE;
	for (i = 0; i < CHANNELS; i++)
		if (rd->ch[i].wait != NULL)
			rd->look[i >> 2] = TRUE;
	next(rd);
}

static udi_boolean_t
expired(const channel_t *ch)
{
	udi_time_t t;

	if (ch->limit == 0)
		return FALSE;
	t = udi_time_since(ch->since);
	return t.seconds > ch->limit / 1000 ||
	       (t.seconds == ch->limit / 1000 &&
		t.nanoseconds >= ch->limit % 1000 * 1000000UL);
}

/* FALSE: nothing is left to do for channel ch. */
static udi_boolean_t
step_channel(rdata_t *rd, channel_t *ch)
{
	udi_gio_xfer_cb_t *cb;
	udi_gio_bind_cb_t *u;

	/* The 8237 closes a channel at the end, but not every one of its
	 * successors does. */
	if (ch->open && (ch->unbind != NULL || (ch->ended && !ch->cyclic))) {
		channel_io(rd, IO_CLOSE, ch);
		return TRUE;
	}
	if (ch->ended && ch->wait != NULL) {
		if (ch->cyclic)
			ch->ended = FALSE;
		end_wait(ch, UDI_OK);
		return TRUE;
	}
	if (ch->unbind != NULL) {
		u = ch->unbind;
		udi_dma_free(ch->dmah);
		ch->mem = NULL;
		ch->unbind = NULL;
		ch->bound = FALSE;
		udi_gio_unbind_ack(u);
		return TRUE;
	}
	if (ch->q_n != 0) {
		cb = ch->q[ch->q_head];
		ch->q_head = (udi_ubit8_t)((ch->q_head + 1) % QUEUE);
		ch->q_n--;
		serve(rd, ch, cb);
		return TRUE;
	}
	return FALSE;
}

/* Do one thing. FALSE: there is nothing to do now. The waits come first, or a
 * client that always has another request would keep them from their end. */
static udi_boolean_t
step(rdata_t *rd)
{
	udi_boolean_t waiting = FALSE;
	udi_index_t i, k;
	udi_time_t t;

	for (i = 0; i < 2; i++)
		if (rd->look[i]) {
			rd->look[i] = FALSE;
			io(rd, IO_STATUS, i);
			return TRUE;
		}
	for (i = 0; i < CHANNELS; i++) {
		if (rd->ch[i].wait == NULL || rd->ch[i].ended)
			continue;
		if (rd->ticked && expired(&rd->ch[i])) {
			end_wait(&rd->ch[i], UDI_STAT_TIMEOUT);
			return TRUE;
		}
		waiting = TRUE;
	}
	rd->ticked = FALSE;
	if (waiting && !rd->timer_on) {
		t.seconds = 0;
		t.nanoseconds = POLL_MS * 1000000UL;
		rd->timer_on = TRUE;
		udi_timer_start(tick, rd->timer_gcb, t);
	}
	for (i = 0; i < CHANNELS; i++) {
		k = (udi_index_t)((rd->turn + i) % CHANNELS);
		if (step_channel(rd, &rd->ch[k])) {
			rd->turn = (udi_index_t)(k + 1);
			return TRUE;
		}
	}
	if (rd->unbind != NULL) {	/* the children were unbound before */
		if (rd->timer_on)
			udi_timer_cancel(rd->timer_gcb);
		rd->timer_on = FALSE;
		rd->running = FALSE;
		udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
	}
	return FALSE;
}

/* An answer may bring a new request before it returns. That comes back here,
 * and the loop goes on with it. */
static void
next(rdata_t *rd)
{
	if (rd->looping)
		return;
	rd->looping = TRUE;
	while (rd->running && !rd->busy && step(rd))
		;
	rd->looping = FALSE;
}

/* ---- udi_gio provider ------------------------------------------------------------ */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_buffer(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	   udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	chan_t *chan = gcb->context;
	rdata_t *rd = chan->rdata;
	channel_t *ch = &rd->ch[chan->child_ID];
	udi_ubit32_t last;

	(void)gap;
	(void)must_swap;
	if (mem != NULL && single && sg->scgth_num_elements == 1) {
		ch->bus = sg->scgth_elements.el32p[0].block_busaddr;
		last = ch->bus + (BUFFER_SIZE - 1);
		if (last >> 16 == ch->bus >> 16 && last >> (rd->eisa ? 31 : 24) == 0) {
			ch->dmah = h;
			ch->mem = mem;
			udi_gio_bind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t), BUFFER_SIZE, 0,
					 UDI_OK);
			return;
		}
	}
	if (mem != NULL)
		udi_dma_free(h);
	ch->bound = FALSE;
	udi_gio_bind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t), 0, 0, UDI_STAT_RESOURCE_UNAVAIL);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	chan_t *chan = UDI_GCB(cb)->context;
	rdata_t *rd = chan->rdata;
	channel_t *ch;

	if (!rd->running || rd->unbind != NULL || chan->child_ID >= CHANNELS ||
	    chan->child_ID == CASCADE || rd->ch[chan->child_ID].bound) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	ch = &rd->ch[chan->child_ID];
	ch->number = (udi_ubit8_t)chan->child_ID;
	ch->bound = TRUE;
	ch->ended = FALSE;
	ch->len = 0;
	udi_dma_mem_alloc(got_buffer, UDI_GCB(cb), rd->constraints,
			  UDI_DMA_IN | UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN, 1, BUFFER_SIZE, 0);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	chan_t *chan = UDI_GCB(cb)->context;
	rdata_t *rd = chan->rdata;
	channel_t *ch = &rd->ch[chan->child_ID];
	udi_gio_xfer_cb_t *old;

	ch->unbind = cb;
	while (ch->q_n != 0) {
		old = ch->q[ch->q_head];
		ch->q_head = (udi_ubit8_t)((ch->q_head + 1) % QUEUE);
		ch->q_n--;
		udi_gio_xfer_nak(old, UDI_STAT_TERMINATED);
	}
	end_wait(ch, UDI_STAT_TERMINATED);
	next(rd);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	chan_t *chan = UDI_GCB(cb)->context;
	rdata_t *rd = chan->rdata;
	channel_t *ch = &rd->ch[chan->child_ID];

	if (ch->mem == NULL || ch->unbind != NULL) {
		udi_gio_xfer_nak(cb, UDI_STAT_TERMINATED);
		return;
	}
	if (ch->q_n == QUEUE) {
		udi_gio_xfer_nak(cb, UDI_STAT_BUSY);
		return;
	}
	ch->q[(ch->q_head + ch->q_n) % QUEUE] = cb;
	ch->q_n++;
	next(rd);
}

/* ---- bind ---------------------------------------------------------------------------- */

static void
bind_done(rdata_t *rd, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	if (st != UDI_OK)
		udi_debug_printf("udi_i8237: bind failed: %s\n", problem);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
got_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_done(rd, "a register set is missing", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->regs[rd->n_regs++] = h;
	bind_next(rd);
}

/* Map the registers, then bring the controllers into a known state. */
static void
bind_next(rdata_t *rd)
{
	udi_index_t n = rd->n_regs;

	if (n < (rd->eisa ? N_SETS : N_SETS_PC)) {
		rd->io_controller = 2;		/* none yet */
		udi_pio_map(got_regs, rd->bus_gcb, n, 0, set_size[n], lists[n].list,
			    lists[n].n, UDI_PIO_NEVERSWAP | UDI_PIO_STRICTORDER, 0, 0);
	} else if (rd->io_controller == 2) {
		io(rd, IO_RESET, 0);
	} else if (rd->io < 0) {
		bind_done(rd, "no DMA controller", UDI_STAT_CANNOT_BIND);
	} else if (rd->io == IO_RESET) {
		io(rd, rd->io_controller == 0 ? IO_RESET : IO_CASCADE, 1);
	} else if (rd->io == IO_CASCADE && rd->eisa) {
		io(rd, IO_SG, 1);
	} else {
		udi_debug_printf("udi_i8237: ISA DMA channels 0 to 3 and 5 to 7, %u address bits\n",
				 rd->eisa ? 31U : 24U);
		rd->running = TRUE;
		bind_done(rd, NULL, UDI_OK);
	}
}

static void
got_constraints(udi_cb_t *gcb, udi_dma_constraints_t constraints, udi_status_t st)
{
	rdata_t *rd = gcb->context;

	if (st != UDI_OK) {
		bind_done(rd, "DMA constraints refused", st);
		return;
	}
	rd->constraints = constraints;
	bind_next(rd);
}

/* Only the 82374 is on the platform bus. */
static void
got_compatible(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	/* The page registers do not count, so a transfer has to stay within
	 * 64 KiB. A buffer that is aligned to its size does. The 82374 has
	 * seven address bits more in QEMU, and eight in hardware. */
	static const udi_dma_constraints_attr_spec_t pc[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 24 },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, BUFFER_BITS },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED }
	}, eisa[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 31 },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, BUFFER_BITS },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED }
	};
	rdata_t *rd = gcb->context;

	rd->eisa = type == UDI_ATTR_STRING && length != 0;
	udi_dma_constraints_attr_set(got_constraints, gcb, rd->constraints,
				     rd->eisa ? eisa : pc, NELEM(pc), 0);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_instance_attr_get(got_compatible, gcb, "compatible", 0, rd->compatible,
			      sizeof rd->compatible);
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
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));	/* an unbind will not see it */
		bind_done(rd, "no bus", st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	while (rd->n_regs != 0)
		udi_pio_unmap(rd->regs[--rd->n_regs]);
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
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* The controllers have no interrupt, so neither of these is called. */
static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- management ----------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static udi_instance_attr_list_t *
number_attr(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t value)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, value);
	a->attr_length = 4;
	a->attr_type = UDI_ATTR_UBIT32;
	return a + 1;
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	udi_ubit32_t n = 0;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		break;
	case UDI_ENUMERATE_NEXT:
		n = cb->child_ID + 1;
		if (n == CASCADE)
			n++;
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:				/* the children never change */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	if (!rd->running || n >= CHANNELS) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	udi_strcpy(a->attr_name, "gio_type");
	udi_strcpy((char *)a->attr_value, I8237_GIO_TYPE);
	a->attr_length = sizeof I8237_GIO_TYPE;
	a->attr_type = UDI_ATTR_STRING;
	a++;
	udi_strcpy(a->attr_name, "address_locator");
	a->attr_value[0] = (udi_ubit8_t)('0' + n);
	a->attr_value[1] = 0;
	a->attr_length = 2;
	a->attr_type = UDI_ATTR_STRING;
	a++;
	a = number_attr(a, "dma_channel", n);
	a = number_attr(a, "dma_width", n < CASCADE ? 1 : 2);
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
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
	if (rd->running)
		next(rd);
	else					/* the bind has failed */
		udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ---------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};
static udi_gio_provider_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req,
	udi_gio_event_res_unused
};

static const udi_ubit8_t op_flags[5] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 4, sizeof (rdata_t), 0, 0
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
	{ CB_GCB, SCRATCH },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
