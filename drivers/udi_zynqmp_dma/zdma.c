/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_zynqmp_dma/zdma.c -- UDI driver for a channel of the general
 * purpose DMA engines of Xilinx' Zynq UltraScale+ MPSoC and Versal. A udi_gio
 * provider: it reads, writes, copies and fills a window of memory that the
 * platform names. See PROVENANCE.md and zdma_gio.h. One region, strict C90.
 *
 * Each transfer uses the "simple" mode of the channel, where registers and not
 * descriptors in memory say what to do. Data of a client goes through DMA
 * memory of the driver and never through the client's buffer, because nothing
 * promises that the channel can be stopped at once. A request, and the unbind
 * of the client, wait until the channel has finished the part it is at.
 *
 * Each part has a one second timer:
 *   - finished, but no interrupt came: go on;
 *   - still busy: fail the requests, refuse new ones, ask the channel to stop
 *     and keep looking until it has. Its memory is not freed before that.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "zdma_gio.h"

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

#define R_ISR		0x100		/* write 1 to clear */
#define R_IMR		0x104		/* 1: masked */
#define R_IEN		0x108		/* write 1 to unmask */
#define R_IDS		0x10C		/* write 1 to mask */
#define  I_DONE		0x0400
#define  I_ERRORS	0x0300		/* AXI: writing 9, reading 8 */
#define  I_ALL		0x0FFF
#define R_CTRL0		0x110
#define  MODE_COPY	0x00		/* simple, no reads past the end */
#define  MODE_FILL	0x10
#define R_CTRL1		0x114
#define  CTRL1_RESET	0x03FF
#define R_FCI		0x118		/* flow control by a peripheral */
#define R_STATUS	0x11C
#define  STATE_MASK	3		/* 1 and 2: paused and busy */
#define  STATE_IDLE	0
#define  STATE_ERROR	3		/* idle after an error */
#define R_DATA_ATTR	0x120
/* The reset value: incrementing bursts of 16, not coherent. */
#define  DATA_ATTR_RESET 0x0483D20FUL
#define R_SRC		0x128		/* address, size, control */
#define R_DST		0x138
#define R_FILL		0x148		/* 4 words, 2 count on a 64-bit bus */
#define R_CTRL2		0x200
#define  CTRL2_EN	1		/* 0 again at the end */
#define REGS_SIZE	0x204
#define ADDR_HI_MAX	0x1FFFFUL	/* 49 bits of address */

#define BOUNCE_SIZE	16384UL
#define PART_MAX	0x100000UL	/* of a copy or fill */
#define EVENT_CBS	2
#define MAX_DRAIN	3		/* timeouts to sit out at unbind */

/* ---- PIO ------------------------------------------------------------------- */

/* words of the trans memory */
#define M_MODE		0	/* in */
#define M_SIZE		1
#define M_SRC		2	/* low, high */
#define M_DST		4
#define M_FILL		6
#define M_ATTR		8
#define M_STATE		9	/* out */
#define M_ISR		10
#define M_ENABLED	11	/* L_PROBE: R_CTRL2 */
#define M_NOT_ZERO	12	/* L_PROBE: bits that are always 0 */
#define M_WORDS		13

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define SET(reg, v)	IMM(R0, v), OUT(R0, reg)
#define LOAD(r, w)	IMM(R6, (w) * 4), \
			{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), \
			{ UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
/* register <- word, word <- register */
#define PUT(reg, w)	LOAD(R1, w), OUT(R1, reg)
#define GET(w, reg)	IN(R1, reg), STORE(w, R1)

#define L_PROBE		1
#define L_START		2	/* 1: the registers do not keep a value */
#define L_CHECK		3
#define L_STOP		4
#define L_RELEASE	5

static udi_pio_trans_t reg_list[] = {
	LABEL(L_PROBE),
	GET(M_STATE, R_STATUS),
	GET(M_ENABLED, R_CTRL2),
	IN(R1, R_IMR), SHR(R1, 12), STORE(M_NOT_ZERO, R1),
	ENDI(0),

	/* All settings each time: nobody has to restore them after a loss of
	 * power. */
	LABEL(L_START),
	SET(R_IDS, I_ALL),
	SET(R_ISR, I_ALL),
	PUT(R_CTRL0, M_MODE),
	SET(R_CTRL1, CTRL1_RESET),
	SET(R_FCI, 0),
	PUT(R_DATA_ATTR, M_ATTR),
	PUT(R_SRC, M_SRC), PUT(R_SRC + 4, M_SRC + 1),
	PUT(R_SRC + 8, M_SIZE), SET(R_SRC + 12, 0),
	PUT(R_DST, M_DST), PUT(R_DST + 4, M_DST + 1),
	PUT(R_DST + 8, M_SIZE), SET(R_DST + 12, 0),
	PUT(R_FILL, M_FILL), PUT(R_FILL + 4, M_FILL + 1),
	PUT(R_FILL + 8, M_FILL), PUT(R_FILL + 12, M_FILL + 1),
	IN(R0, R_DST + 8), LOAD(R1, M_SIZE),
	{ UDI_PIO_XOR + R0, B4, R1 }, SKIPZ(R0), ENDI(1),
	SET(R_IEN, I_DONE | I_ERRORS),
	SET(R_CTRL2, CTRL2_EN),
	ENDI(0),

	/* The state first. The other way round a transfer that ends in between
	 * would look like one that stopped without reaching its end. */
	LABEL(L_CHECK),
	GET(M_STATE, R_STATUS),
	GET(M_ISR, R_ISR),
	ENDI(0),

	LABEL(L_STOP),
	SET(R_CTRL2, 0),
	SET(R_IDS, I_ALL),
	ENDI(0),

	LABEL(L_RELEASE),
	SET(R_CTRL2, 0),
	SET(R_IDS, I_ALL),
	SET(R_ISR, I_ALL),
	ENDI(0)
};

/* Interrupt preprocessing: is there a reason that is not masked? Then mask them
 * all and leave the reasons for L_CHECK. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_ISR),
	IN(R1, R_IMR),
	{ UDI_PIO_AND + R1, B4, R0 },
	{ UDI_PIO_XOR + R0, B4, R1 },
	ANDI(R0, I_ALL),
	SKIPNZ(R0), BR(9),
	SET(R_IDS, I_ALL),
	ENDI(0),
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

/* the trans list that is running */
enum { IO_NONE, IO_PROBE, IO_RELEASE, IO_START, IO_CHECK, IO_STOP };

/* the attributes read at bind */
enum { A_SIZE, A_NIRQ, A_WINDOW, A_WINDOW_SIZE, A_COUNT };

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_channel_t	intr_channel;
	udi_boolean_t	attached;
	udi_ubit8_t	n_event_cbs;
	udi_boolean_t	claimed;	/* the channel is ours */
	udi_boolean_t	running;

	int		attr;		/* A_xxx */
	udi_ubit8_t	attr_value[8];
	udi_ubit32_t	window[2];	/* bus address: low, high */
	udi_ubit32_t	window_size;

	udi_ubit32_t	*mem;
	udi_dma_handle_t dmah;
	udi_ubit8_t	*bounce;
	udi_ubit32_t	bounce_bus;

	int		io;
	udi_boolean_t	busy;		/* a transfer is in the channel */
	udi_boolean_t	timer_on;
	udi_boolean_t	event, expired;	/* reasons to look at it */
	udi_boolean_t	stuck;		/* a request failed, busy goes on */
	udi_ubit8_t	drained;

	udi_boolean_t	child_bound;
	udi_gio_xfer_cb_t *cur;
	udi_ubit32_t	at, from, len, done, part;
	udi_gio_xfer_cb_t *q[ZDMA_GIO_QUEUE];
	udi_ubit8_t	q_head, q_n;
	udi_gio_bind_cb_t *child_unbind;	/* waits for cur */

	udi_boolean_t	suspended;
	udi_mgmt_cb_t	*suspend;	/* waits for cur */
	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	n_intr;
} rdata_t;

static void next(rdata_t *rd);
static void teardown(rdata_t *rd);
static void bind_fail(rdata_t *rd, const char *why, udi_status_t st);

/* ---- requests ------------------------------------------------------------------ */

/* Answer the current request, and the unbind that waits for it. */
static void
finish(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->cur;
	udi_gio_bind_cb_t *u = rd->child_unbind;

	rd->cur = NULL;
	rd->child_unbind = NULL;
	if (u != NULL)
		st = UDI_STAT_TERMINATED;
	if (cb != NULL && st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else if (cb != NULL)
		udi_gio_xfer_nak(cb, st);
	if (u != NULL)
		udi_gio_unbind_ack(u);
}

static udi_gio_xfer_cb_t *
dequeue(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->q[rd->q_head];

	rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % ZDMA_GIO_QUEUE);
	rd->q_n--;
	return cb;
}

static void
flush(rdata_t *rd, udi_status_t st)
{
	while (rd->q_n > 0)
		udi_gio_xfer_nak(dequeue(rd), st);
}

static void io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		    udi_ubit16_t result);

static void
io(rdata_t *rd, int what, udi_index_t label)
{
	udi_assert(rd->io == IO_NONE);
	rd->io = what;
	udi_pio_trans(io_done, rd->io_gcb, rd->regs, label, NULL, rd->mem);
}

static udi_ubit32_t
get32(const udi_ubit8_t *b)
{
	return (udi_ubit32_t)b[0] | (udi_ubit32_t)b[1] << 8 |
	       (udi_ubit32_t)b[2] << 16 | (udi_ubit32_t)b[3] << 24;
}

/* The bus address of a place in the window. */
static void
set_address(rdata_t *rd, int word, udi_ubit32_t at)
{
	udi_ubit32_t low = rd->window[0] + at;

	rd->mem[word] = low;
	rd->mem[word + 1] = rd->window[1] + (low < at);
}

/* Start the next part of the current request. */
static void
start(rdata_t *rd)
{
	udi_ubit32_t n = rd->len - rd->done, max;
	udi_gio_op_t op = rd->cur->op;

	max = op == UDI_GIO_OP_READ || op == UDI_GIO_OP_WRITE ?
	      BOUNCE_SIZE : PART_MAX;
	if (n > max)
		n = max;
	rd->part = n;
	rd->mem[M_SIZE] = n;
	rd->mem[M_ATTR] = DATA_ATTR_RESET;
	rd->mem[M_MODE] = op == ZDMA_GIO_OP_FILL ? MODE_FILL : MODE_COPY;
	rd->mem[M_SRC] = rd->mem[M_DST] = rd->bounce_bus;
	rd->mem[M_SRC + 1] = rd->mem[M_DST + 1] = 0;
	if (op == UDI_GIO_OP_READ)
		set_address(rd, M_SRC, rd->at + rd->done);
	else
		set_address(rd, M_DST, rd->at + rd->done);
	if (op == ZDMA_GIO_OP_COPY)
		set_address(rd, M_SRC, rd->from + rd->done);
	if (op == UDI_GIO_OP_WRITE)
		udi_buf_read(rd->cur->data_buf, rd->done, n, rd->bounce);
	udi_dma_mem_barrier(rd->dmah);
	rd->event = rd->expired = FALSE;
	rd->busy = TRUE;
	io(rd, IO_START, L_START);
}

/* Do what waits for the channel, if that is free. */
static void
next(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb;
	udi_mgmt_cb_t *mgmt = rd->suspend;
	udi_ubit8_t b[ZDMA_GIO_FILL_SIZE];

	if (rd->unbind != NULL) {
		teardown(rd);
		return;
	}
	if (!rd->running || rd->io != IO_NONE || rd->cur != NULL)
		return;
	if (mgmt != NULL && (!rd->busy || rd->stuck)) {
		rd->suspend = NULL;
		udi_devmgmt_ack(mgmt, 0, UDI_OK);
		return;
	}
	if (rd->suspended || rd->busy || rd->q_n == 0)
		return;
	rd->cur = cb = dequeue(rd);
	rd->at = ((udi_gio_rw_params_t *)cb->tr_params)->offset_lo;
	rd->len = (udi_ubit32_t)cb->data_buf->buf_size;
	rd->done = 0;
	/* request_status() has checked these. */
	if (cb->op == ZDMA_GIO_OP_COPY) {
		udi_buf_read(cb->data_buf, 0, ZDMA_GIO_COPY_SIZE, b);
		rd->from = get32(b);
		rd->len = get32(b + 4);
	} else if (cb->op == ZDMA_GIO_OP_FILL) {
		udi_buf_read(cb->data_buf, 0, ZDMA_GIO_FILL_SIZE, b);
		rd->len = get32(b);
		rd->mem[M_FILL] = get32(b + 4);
		rd->mem[M_FILL + 1] = get32(b + 8);
	}
	start(rd);
}

/* A part of the current request is done. */
static void
advance(rdata_t *rd)
{
	rd->done += rd->part;
	if (rd->done < rd->len && rd->child_unbind == NULL) {
		start(rd);
		return;
	}
	finish(rd, UDI_OK);
	next(rd);
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;

	rd->cur->data_buf = buf;
	advance(rd);
}

/* ---- the channel ------------------------------------------------------------------ */

static void
check(rdata_t *rd)
{
	rd->event = FALSE;
	io(rd, IO_CHECK, L_CHECK);
}

static void
expired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	rd->expired = TRUE;
	if (rd->io == IO_NONE)
		check(rd);
}

static void
start_timer(rdata_t *rd)
{
	udi_time_t t;

	t.seconds = 1;
	t.nanoseconds = 0;
	rd->timer_on = TRUE;
	udi_timer_start(expired, rd->timer_gcb, t);
}

static void
stop_timer(rdata_t *rd)
{
	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = FALSE;
}

/* L_CHECK has read the state of a transfer. */
static void
checked(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t state = rd->mem[M_STATE], isr = rd->mem[M_ISR];
	udi_boolean_t late = rd->expired, gone, error, ended;

	rd->expired = FALSE;
	gone = st != UDI_OK || (state & ~(udi_ubit32_t)STATE_MASK) != 0 ||
	       (isr & ~(udi_ubit32_t)I_ALL) != 0;
	error = !gone && (isr & I_ERRORS) != 0;
	ended = !gone && ((isr & I_DONE) != 0 ||
		((late || error) &&
		 (state == STATE_IDLE || state == STATE_ERROR)));
	if (!ended) {
		if (!late && !error)
			return;		/* a stale interrupt: the timer runs on */
		if (late) {
			start_timer(rd);
			if (rd->unbind != NULL)
				rd->drained++;
		}
		if (rd->stuck) {
			next(rd);
			return;
		}
		udi_debug_printf("zynqmp_dma: %s, state %x, interrupts %x\n",
				 error ? "error" : "timeout", (unsigned)state,
				 (unsigned)isr);
		rd->stuck = TRUE;
		io(rd, IO_STOP, L_STOP);
		flush(rd, UDI_STAT_HW_PROBLEM);
		finish(rd, gone ? UDI_STAT_NOT_RESPONDING :
			   error ? UDI_STAT_HW_PROBLEM : UDI_STAT_TIMEOUT);
		next(rd);
		return;
	}
	stop_timer(rd);
	rd->busy = FALSE;
	if (rd->stuck)
		udi_debug_printf("zynqmp_dma: the channel is free again\n");
	rd->stuck = FALSE;
	if (rd->cur == NULL) {
		next(rd);
		return;
	}
	if (error || !(isr & I_DONE)) {
		udi_debug_printf("zynqmp_dma: failed, state %x, interrupts %x\n",
				 (unsigned)state, (unsigned)isr);
		finish(rd, UDI_STAT_HW_PROBLEM);
		next(rd);
		return;
	}
	if (rd->cur->op != UDI_GIO_OP_READ) {
		advance(rd);
		return;
	}
	udi_dma_mem_barrier(rd->dmah);
	/* may call back before it returns: nothing after this */
	udi_buf_write(copied, UDI_GCB(rd->cur), rd->bounce, rd->part,
		      rd->cur->data_buf, rd->done, rd->part, rd->path);
}

static void intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h);

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	int was = rd->io;

	(void)buf;
	rd->io = IO_NONE;
	switch (was) {
	case IO_PROBE:
		/* Bits that do not exist, or a transfer of somebody else */
		if (st != UDI_OK || rd->mem[M_ENABLED] != 0 ||
		    rd->mem[M_NOT_ZERO] != 0 ||
		    (rd->mem[M_STATE] != STATE_IDLE &&
		     rd->mem[M_STATE] != STATE_ERROR)) {
			bind_fail(rd, "no DMA channel, or in use",
				  UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->claimed = TRUE;
		io(rd, IO_RELEASE, L_RELEASE);
		return;
	case IO_RELEASE:
		if (rd->unbind != NULL) {
			teardown(rd);
			return;
		}
		udi_pio_map(intr_mapped, rd->bus_gcb, 0, 0, REGS_SIZE, intr_list,
			    NELEM(intr_list),
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
		return;
	case IO_START:
		if (st == UDI_OK && result != 0) {
			rd->busy = FALSE;
			finish(rd, UDI_STAT_HW_PROBLEM);
			next(rd);
			return;
		}
		start_timer(rd);
		break;
	case IO_CHECK:
		checked(rd, st);
		break;
	default:				/* IO_STOP */
		next(rd);
		break;
	}
	/* An interrupt or the timer may have come meanwhile. But if an unbind has
	 * just given up the channel, that goes on by itself. */
	if (rd->busy && rd->running && rd->io == IO_NONE &&
	    (rd->event || rd->expired))
		check(rd);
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
	if (!rd->busy || !rd->running)	/* or an unbind has given it up */
		return;
	rd->event = TRUE;
	if (rd->io == IO_NONE)
		check(rd);
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("zynqmp_dma: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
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
	rd->regs = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	rd->intr_channel = UDI_NULL_CHANNEL;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len);

static void
get_attr(rdata_t *rd)
{
	static const char *const names[] = {
		"plat_reg0_size", "plat_nirq", "plat_reg1_base", "plat_reg1_size"
	};

	udi_instance_attr_get(got_attr, rd->bus_gcb, names[rd->attr], 0,
			      rd->attr_value, sizeof rd->attr_value);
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
	rd->attr = A_SIZE;
	get_attr(rd);
}

static void got_constraints(udi_cb_t *gcb, udi_dma_constraints_t constraints,
			    udi_status_t st);

static void
got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 6 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED }
	};
	rdata_t *rd = gcb->context;
	const udi_ubit8_t *v = rd->attr_value;
	udi_ubit32_t value = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(v) : 0;
	const char *why = NULL;

	switch (rd->attr) {
	case A_SIZE:
		if (value != 0 && value < REGS_SIZE)
			why = "too few registers";
		break;
	case A_NIRQ:
		if (value < 1)
			why = "no interrupt";
		break;
	case A_WINDOW:
		if (type != UDI_ATTR_ARRAY8 || len != 8)
			why = "no window of memory";
		rd->window[0] = UDI_ATTR32_GET(v);
		rd->window[1] = UDI_ATTR32_GET(v + 4);
		break;
	default:
		if (value == 0)
			why = "no window of memory";
		else if (rd->window[1] > ADDR_HI_MAX ||
			 (rd->window[1] == ADDR_HI_MAX &&
			  rd->window[0] + (value - 1) < rd->window[0]))
			why = "window beyond 49 bits";
		rd->window_size = value;
		break;
	}
	if (why != NULL)
		bind_fail(rd, why, UDI_STAT_CANNOT_BIND);
	else if (++rd->attr < A_COUNT)
		get_attr(rd);
	else
		udi_dma_constraints_attr_set(got_constraints, gcb, rd->constraints,
					     attrs, NELEM(attrs), 0);
}

static void got_path(udi_cb_t *gcb, udi_buf_path_t path);
static void got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb);
static void got_mem(udi_cb_t *gcb, void *mem);

static void
got_constraints(udi_cb_t *gcb, udi_dma_constraints_t constraints, udi_status_t st)
{
	rdata_t *rd = gcb->context;

	if (st != UDI_OK) {
		bind_fail(rd, "DMA constraints refused", st);
		return;
	}
	rd->constraints = constraints;
	udi_buf_path_alloc(got_path, gcb);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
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
	udi_mem_alloc(got_mem, gcb, M_WORDS * 4, UDI_MEM_MOVABLE);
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
	io(rd, IO_PROBE, L_PROBE);	/* goes on in io_done() */
}

static void
got_bounce(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	   udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;

	(void)gap;
	(void)must_swap;			/* it only holds bytes */
	if (mem == NULL) {
		bind_fail(rd, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->bounce = mem;
	rd->dmah = h;
	if (!single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < BOUNCE_SIZE) {
		bind_fail(rd, "DMA memory in pieces", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->bounce_bus = sg->scgth_elements.el32p[0].block_busaddr;
	udi_pio_map(regs_mapped, gcb, 0, 0, REGS_SIZE, reg_list, NELEM(reg_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_dma_mem_alloc(got_bounce, gcb, rd->constraints, UDI_DMA_IN |
			  UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN, 1, BOUNCE_SIZE, 0);
}

static void got_intr_channel(udi_cb_t *gcb, udi_channel_t channel);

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
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_channel_event_cb_t *cb = rd->bound_cb;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_event_cbs < EVENT_CBS) {
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, rd->intr_channel);
		return;
	}
	rd->running = TRUE;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_channel_close(rd->intr_channel);
		rd->intr_channel = UDI_NULL_CHANNEL;
		bind_fail(rd, "no interrupt", st);
		return;
	}
	rd->attached = TRUE;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;	/* the bridge's from now on */
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT, rd->intr_channel);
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
	rd->attached = FALSE;
	udi_channel_close(rd->intr_channel);
	rd->intr_channel = UDI_NULL_CHANNEL;
	teardown(rd);
}

/* Called whenever something ends while an unbind waits. The child is unbound
 * by now, so there is no request. */
static void
teardown(rdata_t *rd)
{
	if (rd->io != IO_NONE || (rd->busy && rd->drained < MAX_DRAIN))
		return;
	stop_timer(rd);
	rd->running = FALSE;
	if (rd->claimed) {
		rd->claimed = FALSE;
		io(rd, IO_RELEASE, L_RELEASE);
	} else if (rd->attached)
		udi_cb_alloc(got_detach, rd->io_gcb, CB_INTR_DETACH,
			     rd->bus_gcb->channel);
	else
		udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	if (rd->busy)			/* the channel may still write to it */
		udi_debug_printf("zynqmp_dma: a transfer never ended, its memory is lost\n");
	else if (rd->bounce != NULL)
		udi_dma_free(rd->dmah);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->intr_regs);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("zynqmp_dma: unbound after %u interrupts\n",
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
	rdata_t *rd = UDI_GCB(cb)->context;

	if (!rd->running || rd->unbind != NULL || rd->child_bound) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	udi_gio_bind_ack(cb, rd->window_size, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	rd->child_bound = FALSE;
	flush(rd, UDI_STAT_TERMINATED);
	if (rd->cur != NULL)
		rd->child_unbind = cb;	/* until its part is over */
	else
		udi_gio_unbind_ack(cb);
}

static udi_boolean_t
in_window(rdata_t *rd, udi_size_t at, udi_size_t len)
{
	return at <= rd->window_size && len <= rd->window_size - at;
}

/* UDI_OK, or why the request cannot be done. *len: the bytes to transfer. */
static udi_status_t
request_status(rdata_t *rd, udi_gio_xfer_cb_t *cb, udi_ubit32_t *len)
{
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t at = params->offset_lo, from;
	udi_size_t size = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_ubit8_t b[ZDMA_GIO_COPY_SIZE];

	*len = 0;
	if (cb->op != UDI_GIO_OP_READ && cb->op != UDI_GIO_OP_WRITE &&
	    cb->op != ZDMA_GIO_OP_COPY && cb->op != ZDMA_GIO_OP_FILL)
		return UDI_STAT_NOT_SUPPORTED;
	if (params->offset_hi != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (cb->op == ZDMA_GIO_OP_COPY) {
		if (size != ZDMA_GIO_COPY_SIZE)
			return UDI_STAT_NOT_UNDERSTOOD;
		udi_buf_read(cb->data_buf, 0, ZDMA_GIO_COPY_SIZE, b);
		from = get32(b);
		size = get32(b + 4);
		if (!in_window(rd, from, size) || !in_window(rd, at, size) ||
		    (size != 0 && (at < from ? from - at : at - from) < size))
			return UDI_STAT_NOT_UNDERSTOOD;
	} else if (cb->op == ZDMA_GIO_OP_FILL) {
		if (size != ZDMA_GIO_FILL_SIZE)
			return UDI_STAT_NOT_UNDERSTOOD;
		udi_buf_read(cb->data_buf, 0, 4, b);
		size = get32(b);
		/* Where the channel starts in its words of data when the
		 * address is not a multiple of the bus width is not documented. */
		if (((rd->window[0] + at) | size) & (ZDMA_GIO_FILL_ALIGN - 1))
			return UDI_STAT_NOT_UNDERSTOOD;
	}
	if (!in_window(rd, at, size))
		return UDI_STAT_NOT_UNDERSTOOD;
	*len = (udi_ubit32_t)size;
	return UDI_OK;
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit32_t len;
	udi_status_t st;

	if (!rd->child_bound)
		st = UDI_STAT_TERMINATED;
	else if ((st = request_status(rd, cb, &len)) != UDI_OK)
		;
	else if (rd->stuck)
		st = UDI_STAT_HW_PROBLEM;
	else if (rd->q_n == ZDMA_GIO_QUEUE)
		st = UDI_STAT_BUSY;
	else if (len == 0) {
		udi_gio_xfer_ack(cb);
		return;
	}
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % ZDMA_GIO_QUEUE] = cb;
	rd->q_n++;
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
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		break;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the child never changes */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	if (!rd->running) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	udi_strcpy(a[0].attr_name, "gio_type");
	udi_strcpy((char *)a[0].attr_value, ZDMA_GIO_TYPE);
	a[0].attr_length = sizeof ZDMA_GIO_TYPE;
	a[0].attr_type = UDI_ATTR_STRING;
	udi_strcpy(a[1].attr_name, "address_locator");
	udi_strcpy((char *)a[1].attr_value, "0");
	a[1].attr_length = 2;
	a[1].attr_type = UDI_ATTR_STRING;
	cb->attr_valid_length = 2;
	cb->child_ID = 0;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op == UDI_DMGMT_UNBIND && rd->bus_gcb != NULL && rd->unbind == NULL) {
		rd->unbind = cb;
		teardown(rd);
	} else if (op == UDI_DMGMT_SUSPEND && rd->running && rd->suspend == NULL) {
		/* Requests that wait stay in the queue. */
		rd->suspended = TRUE;
		rd->suspend = cb;
		next(rd);
	} else {
		if (op == UDI_DMGMT_RESUME)
			rd->suspended = FALSE;
		udi_devmgmt_ack(cb, 0, UDI_OK);
		if (op == UDI_DMGMT_RESUME)
			next(rd);
	}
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
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_GIO, META_GIO, UDI_GIO_PROVIDER_OPS_NUM, 0,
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
