/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_qtestdev/qtestdev.c -- UDI driver for the two devices with which
 * QEMU tests hypervisors: pci-testdev and, on a PC, the ISA device pc-testdev.
 * A udi_gio provider (qtestdev_gio.h). See PROVENANCE.md for the sources. One
 * region, strict C90.
 *
 * pci-testdev has a memory and an I/O BAR with the same registers. Writing a
 * number selects one of three tests for that BAR. The device then shows a
 * description, which names an address, and counts the writes to it.
 *
 * pc-testdev has a 32-bit register behind two port ranges, a port that takes
 * a page address, 64 KiB of memory and a port for each ISA interrupt line.
 * The driver maps only the port of its own line: QEMU aborts when a line
 * above 15 is set, and other lines belong to other devices.
 *
 * One request is worked on at a time. Long ones go in pieces with a
 * millisecond between them, in which others can run: an environment may have
 * one thread for everything, and it does not leave a region that has work.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include "qtestdev_gio.h"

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

#define PCI_TESTDEV	0x0005		/* pci_device_id */

/* pci-testdev, both BARs */
#define T_TEST		0
#define T_WIDTH		1
#define T_OFFSET	4
#define T_DATA		8
#define T_COUNT		12
#define T_NAME		16
#define T_HEADER	48		/* with the longest name, padded */
#define T_NONE		0xFF		/* selects no test */
#define T_PER_BAR	3
#define MMIO_SIZE	0x1000UL
#define PORT_SIZE	0x100UL
#define CFG_BAR2	0x18

/* pc-testdev: register sets and the ports in set 0 */
#define SET_PORTS	UDI_PCI_BAR_0
#define SET_LINES	UDI_PCI_BAR_1
#define SET_MEM		UDI_PCI_BAR_2
#define P_WORD		0
#define P_FLUSH		4
#define P_BYTES		8
#define P_SIZE		12

#define EVENT_CBS	2
#define PIECE		2048		/* bytes or writes in one trans list */

/* ---- PIO ------------------------------------------------------------------- */

/* The trans memory: two numbers, then bytes. */
#define M_AT		0		/* offset, or the value for a port */
#define M_COUNT		4
#define M_DATA		8
#define M_SIZE		(M_DATA + PIECE)

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define IN(r, b, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), (b), (reg) }
#define OUT(r, b, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), (b), (reg) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define GETM(r, at)	IMM(R6, (at)), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define PUTM(at, r)	IMM(R6, (at)), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
/* R0 bytes between M_DATA and the registers from R2 on */
#define BYTES_IN	IMM(R3, M_DATA), { UDI_PIO_REP_IN_IND, B1, \
			UDI_PIO_REP_ARGS(UDI_PIO_MEM, R3, 1, R2, 1, R0) }
#define BYTES_OUT(step)	IMM(R3, M_DATA), { UDI_PIO_REP_OUT_IND, B1, \
			UDI_PIO_REP_ARGS(UDI_PIO_MEM, R3, (step), R2, (step), R0) }

/* pci-testdev and the memory of pc-testdev */
#define L_IN		1	/* M_COUNT bytes from M_AT on */
#define L_OUT		2
#define L_REPEAT	3	/* write one byte to M_AT, M_COUNT times */
#define L_SELECT	4	/* test M_AT, then read the header */
static udi_pio_trans_t window_list[] = {
	LABEL(L_IN),
	GETM(R2, M_AT), GETM(R0, M_COUNT), BYTES_IN,
	ENDI(0),
	LABEL(L_OUT),
	GETM(R2, M_AT), GETM(R0, M_COUNT), BYTES_OUT(1),
	ENDI(0),
	LABEL(L_REPEAT),
	GETM(R2, M_AT), GETM(R0, M_COUNT), BYTES_OUT(0),
	ENDI(0),
	LABEL(L_SELECT),
	GETM(R0, M_AT), OUT(R0, B1, T_TEST),
	IMM(R2, 0), IMM(R0, T_HEADER), BYTES_IN,
	ENDI(0)
};

/* The ports of pc-testdev. The register is written in pieces of 4, 2 or 1
 * bytes, or through the second range, and read through both. */
#define L_WORD		1
#define L_HALVES	2
#define L_BYTES		3
#define L_SECOND	4
#define L_FLUSH		5
static udi_pio_trans_t port_list[] = {
	LABEL(L_WORD),
	GETM(R0, M_AT), OUT(R0, B4, P_WORD), BR(9),
	LABEL(L_HALVES),
	GETM(R0, M_AT), OUT(R0, B2, P_WORD), SHR(R0, 16), OUT(R0, B2, P_WORD + 2),
	BR(9),
	LABEL(L_BYTES),
	GETM(R0, M_AT), OUT(R0, B1, P_WORD), SHR(R0, 8), OUT(R0, B1, P_WORD + 1),
	SHR(R0, 8), OUT(R0, B1, P_WORD + 2), SHR(R0, 8), OUT(R0, B1, P_WORD + 3),
	BR(9),
	LABEL(L_SECOND),
	GETM(R0, M_AT), OUT(R0, B1, P_BYTES), SHR(R0, 8), OUT(R0, B1, P_BYTES + 1),
	SHR(R0, 8), OUT(R0, B1, P_BYTES + 2), SHR(R0, 8), OUT(R0, B1, P_BYTES + 3),
	LABEL(9),
	IN(R1, B4, P_WORD), PUTM(M_AT, R1),
	IMM(R2, P_BYTES), IMM(R0, 4), BYTES_IN,
	ENDI(0),
	LABEL(L_FLUSH),
	GETM(R0, M_AT), OUT(R0, B4, P_FLUSH),
	ENDI(0)
};

/* The port of the interrupt line, which is all that this maps */
#define L_RAISE		1
#define L_LOWER		2
static udi_pio_trans_t line_list[] = {
	LABEL(L_RAISE), IMM(R0, 1), OUT(R0, B1, 0), ENDI(0),
	LABEL(L_LOWER), IMM(R0, 0), OUT(R0, B1, 0), ENDI(0)
};

/* Interrupt preprocessing: lower the line. The device cannot tell whether it
 * is high, and nothing else can share an edge-triggered line, so each
 * interrupt is ours. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IMM(R0, 0), OUT(R0, B1, 0),
	ENDI(1)
};

static udi_pio_trans_t cfg_list[] = {
	IN(R0, B4, 0), PUTM(M_AT, R0),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))
#define PIO_ATTR	(UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER)

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

/* What the driver waits for: S_WAIT for an interrupt and the timer, S_PAUSE
 * for the timer, the others for a trans list or a copy. */
enum { S_IDLE, S_SELECT, S_REPEAT, S_COUNTED, S_ANSWER, S_LATCH, S_FLUSH,
       S_READ, S_READ_COPY, S_WRITE, S_PAUSE, S_RAISE, S_WAIT, S_LOWER, S_QUIET,
       /* and at bind: */
       S_CONFIG, S_CHECK_MMIO, S_CHECK_PORTS, S_CHECK_WORD, S_CHECK_INVERSE };

/* handles */
enum { H_FIRST, H_SECOND, H_MEM, H_LINE, H_INTR, H_CONFIG, HANDLES };
#define H_MMIO		H_FIRST		/* pci-testdev */
#define H_IO		H_SECOND
#define H_PORTS		H_FIRST		/* pc-testdev */

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb;
	int		bind_step;
	udi_ubit32_t	kind;		/* pci_device_id */
	udi_ubit32_t	line;		/* pc-testdev's interrupt, 0: unknown */
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t pio[HANDLES];
	udi_index_t	mapping;	/* the handle that is being mapped */
	void		*mem;
	udi_dma_handle_t page_dmah;
	void		*page;
	udi_ubit32_t	page_bus;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_boolean_t	running;

	int		step;
	udi_boolean_t	timer_on;
	udi_boolean_t	event;		/* an interrupt since L_RAISE */
	udi_status_t	status;		/* for the answer after S_LOWER */
	udi_ubit32_t	at, left;	/* rest of a transfer or of the writes */
	udi_ubit32_t	piece;
	int		piece_step, piece_handle;	/* after S_PAUSE */
	udi_index_t	piece_label;
	udi_ubit8_t	test;
	udi_boolean_t	other;		/* write another value than expected */
	udi_ubit8_t	head[T_HEADER];	/* the selected test */
	udi_ubit32_t	n_intr;

	udi_boolean_t	child_bound;
	udi_gio_xfer_cb_t *cur;
	udi_gio_xfer_cb_t *q[QTD_QUEUE];
	udi_ubit8_t	q_head, q_n;
	udi_gio_bind_cb_t *child_unbind;	/* waits for cur */
	udi_mgmt_cb_t	*unbind;
} rdata_t;

static void next(rdata_t *rd);
static void teardown(rdata_t *rd);
static void bind_next(rdata_t *rd);

#define WORD(rd, at)	(*(udi_ubit32_t *)((udi_ubit8_t *)(rd)->mem + (at)))
#define DATA(rd)	((udi_ubit8_t *)(rd)->mem + M_DATA)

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

/* ---- requests ------------------------------------------------------------------ */

static void
flush_queue(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb;

	while (rd->q_n > 0) {
		cb = rd->q[rd->q_head];
		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % QTD_QUEUE);
		rd->q_n--;
		udi_gio_xfer_nak(cb, st);
	}
}

/* Answer the current request, then the client that wants to leave. */
static void
finish(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->cur;
	udi_gio_bind_cb_t *u = rd->child_unbind;

	rd->step = S_IDLE;
	rd->cur = NULL;
	if (u != NULL)
		st = UDI_STAT_TERMINATED;
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
	if (u != NULL) {
		rd->child_unbind = NULL;
		udi_gio_unbind_ack(u);
	}
	next(rd);
}

static void expired(udi_cb_t *gcb);
static void io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		    udi_ubit16_t result);

static void
io(rdata_t *rd, int step, int handle, udi_index_t label)
{
	rd->step = step;
	udi_pio_trans(io_done, rd->io_gcb, rd->pio[handle], label, NULL, rd->mem);
}

static void
start_timer(rdata_t *rd, int step, udi_ubit32_t ms)
{
	udi_time_t t;

	rd->step = step;
	rd->timer_on = TRUE;
	t.seconds = ms / 1000;
	t.nanoseconds = ms % 1000 * 1000000;
	udi_timer_start(expired, rd->timer_gcb, t);
}

static void
stop_timer(rdata_t *rd)
{
	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = FALSE;
}

/* ---- pieces of long requests */

/* The next piece, of up to PIECE units from rd->at on */
static void
piece(rdata_t *rd, int step, int handle, udi_index_t label, udi_boolean_t first)
{
	rd->piece = rd->left < PIECE ? rd->left : PIECE;
	WORD(rd, M_AT) = rd->at;
	WORD(rd, M_COUNT) = rd->piece;
	if (step == S_WRITE)
		udi_buf_read(rd->cur->data_buf,
			     rd->cur->data_buf->buf_size - rd->left, rd->piece,
			     DATA(rd));
	if (first) {
		io(rd, step, handle, label);
		return;
	}
	rd->piece_step = step;
	rd->piece_handle = handle;
	rd->piece_label = label;
	start_timer(rd, S_PAUSE, 1);
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	rd->cur->data_buf = buf;
	if (rd->step == S_ANSWER || rd->child_unbind != NULL ||
	    rd->left == rd->piece) {
		finish(rd, UDI_OK);
		return;
	}
	rd->at += rd->piece;
	rd->left -= rd->piece;
	piece(rd, S_READ, H_MEM, L_IN, FALSE);
}

/* Replace len bytes of the request's buffer from offset on. */
static void
copy(rdata_t *rd, int step, udi_size_t offset, void *src, udi_ubit32_t len)
{
	rd->step = step;
	/* may call back before it returns: nothing after this */
	udi_buf_write(copied, UDI_GCB(rd->cur), src, len, rd->cur->data_buf,
		      offset, len, rd->path);
}

/* ---- pci-testdev */

static int
bar_of(udi_ubit8_t test)
{
	return test < T_PER_BAR ? H_MMIO : H_IO;
}

/* The device's own description of a test must make sense: the driver is about
 * to write where it says. */
static udi_boolean_t
sane_header(rdata_t *rd, udi_ubit8_t test)
{
	udi_ubit32_t size = test < T_PER_BAR ? MMIO_SIZE : PORT_SIZE;
	udi_ubit32_t offset = le32(rd->head + T_OFFSET);

	if (rd->head[T_TEST] == test && rd->head[T_WIDTH] == 1 &&
	    offset >= T_HEADER && offset < size)
		return TRUE;
	udi_debug_printf("udi_qtestdev: test %d says number %d, width %d, offset %x\n",
			 (int)test, rd->head[T_TEST], rd->head[T_WIDTH],
			 (unsigned)offset);
	return FALSE;
}

static void
read_count(rdata_t *rd)
{
	WORD(rd, M_AT) = T_COUNT;
	WORD(rd, M_COUNT) = 4;
	io(rd, S_COUNTED, bar_of(rd->test), L_IN);
}

/* The request was copied to DATA. */
static void
run_test(rdata_t *rd)
{
	udi_ubit8_t *req = DATA(rd);

	rd->test = req[0];
	rd->other = (req[1] & QTD_OTHER_VALUE) != 0;
	rd->left = le32(req + 4);
	if (req[0] >= QTD_TESTS || (req[1] & ~QTD_OTHER_VALUE) != 0 ||
	    rd->left > QTD_MAX_WRITES) {
		finish(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	WORD(rd, M_AT) = rd->test % T_PER_BAR;
	io(rd, S_SELECT, bar_of(rd->test), L_SELECT);
}

/* ---- the engine ------------------------------------------------------------------ */

/* Start the next piece, or give up waiting for the interrupt. */
static void
expired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	if (rd->step == S_PAUSE) {
		io(rd, rd->piece_step, rd->piece_handle, rd->piece_label);
		return;
	}
	udi_debug_printf("udi_qtestdev: no interrupt on line %d\n", (int)rd->line);
	rd->status = UDI_STAT_TIMEOUT;
	io(rd, S_LOWER, H_LINE, L_LOWER);
}

static void
interrupted(rdata_t *rd)
{
	stop_timer(rd);
	put_le32(DATA(rd), rd->n_intr);
	copy(rd, S_ANSWER, 0, DATA(rd), QTD_INTERRUPT_SIZE);
}

/* Start the next request if the driver is free. */
static void
next(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb;
	udi_ubit32_t len;
	udi_ubit8_t *data;

	if (rd->step != S_IDLE)
		return;
	if (rd->unbind != NULL) {
		teardown(rd);
		return;
	}
	if (rd->q_n == 0)
		return;
	cb = rd->cur = rd->q[rd->q_head];
	rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % QTD_QUEUE);
	rd->q_n--;
	len = (udi_ubit32_t)cb->data_buf->buf_size;
	data = DATA(rd);

	switch (cb->op) {
	case QTD_OP_RUN:
		udi_buf_read(cb->data_buf, 0, 8, data);
		run_test(rd);
		return;
	case QTD_OP_LATCH:
		udi_buf_read(cb->data_buf, 0, 5, data);
		WORD(rd, M_AT) = le32(data);
		switch (data[4]) {
		case 0:	io(rd, S_LATCH, H_PORTS, L_SECOND); return;
		case 1:	io(rd, S_LATCH, H_PORTS, L_BYTES); return;
		case 2:	io(rd, S_LATCH, H_PORTS, L_HALVES); return;
		case 4:	io(rd, S_LATCH, H_PORTS, L_WORD); return;
		default: finish(rd, UDI_STAT_NOT_UNDERSTOOD); return;
		}
	case QTD_OP_FLUSH:
		udi_buf_read(cb->data_buf, 0, len, rd->page);
		udi_dma_mem_barrier(rd->page_dmah);
		WORD(rd, M_AT) = rd->page_bus;
		io(rd, S_FLUSH, H_PORTS, L_FLUSH);
		return;
	case QTD_OP_INTERRUPT:
		rd->event = FALSE;
		io(rd, S_RAISE, H_LINE, L_RAISE);
		return;
	default:				/* READ or WRITE */
		rd->at = ((udi_gio_rw_params_t *)cb->tr_params)->offset_lo;
		rd->left = len;
		if (cb->op == UDI_GIO_OP_WRITE)
			piece(rd, S_WRITE, H_MEM, L_OUT, TRUE);
		else
			piece(rd, S_READ, H_MEM, L_IN, TRUE);
		return;
	}
}

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_qtestdev: bind failed: %s\n", why);
	rd->step = S_IDLE;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

/* The answers to the driver's look at the device during a bind */
static void
checked(rdata_t *rd)
{
	static const char mmio[] = "mmio-no-eventfd", ports[] = "portio-no-eventfd";
	udi_ubit32_t want;

	switch (rd->step) {
	case S_CONFIG:
		/* The BAR reads 0 if it does not exist. Nothing answers in it,
		 * so that its size is all there is to test. */
		udi_debug_printf("udi_qtestdev: pci-testdev %s a memory window\n",
				 WORD(rd, M_AT) != 0 ? "with" : "without");
		break;
	case S_CHECK_MMIO:
	case S_CHECK_PORTS:
		udi_memcpy(rd->head, DATA(rd), T_HEADER);
		if (!sane_header(rd, rd->step == S_CHECK_MMIO ? 0 : T_PER_BAR) ||
		    (rd->step == S_CHECK_MMIO ?
		     udi_memcmp(rd->head + T_NAME, mmio, sizeof mmio) :
		     udi_memcmp(rd->head + T_NAME, ports, sizeof ports)) != 0) {
			bind_fail(rd, "not a pci-testdev", UDI_STAT_CANNOT_BIND);
			return;
		}
		break;
	default:
		want = rd->step == S_CHECK_WORD ? 0xA5C30FF1UL : 0x5A3CF00EUL;
		if (WORD(rd, M_AT) != want || le32(DATA(rd)) != want) {
			bind_fail(rd, "no pc-testdev at these ports",
				  UDI_STAT_CANNOT_BIND);
			return;
		}
	}
	rd->step = S_IDLE;
	bind_next(rd);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_ubit8_t *data = DATA(rd);

	(void)buf;
	(void)result;
	if (rd->step >= S_CONFIG) {
		if (st != UDI_OK)
			bind_fail(rd, "register access", st);
		else
			checked(rd);
		return;
	}
	if (rd->step == S_QUIET) {
		rd->step = S_IDLE;
		teardown(rd);
		return;
	}
	if (rd->step == S_LOWER) {
		finish(rd, rd->status);
		return;
	}
	if (st != UDI_OK) {
		finish(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (rd->child_unbind != NULL && rd->step != S_RAISE) {
		finish(rd, UDI_STAT_TERMINATED);
		return;
	}

	switch (rd->step) {
	case S_SELECT:
		udi_memcpy(rd->head, data, T_HEADER);
		if (!sane_header(rd, rd->test)) {
			finish(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		rd->at = le32(rd->head + T_OFFSET);
		data[0] = rd->other ? (udi_ubit8_t)(rd->head[T_DATA] ^ 0xFF) :
			  rd->head[T_DATA];
		if (rd->left != 0) {
			piece(rd, S_REPEAT, bar_of(rd->test), L_REPEAT, TRUE);
			return;
		}
		read_count(rd);
		return;
	case S_REPEAT:
		rd->left -= rd->piece;
		if (rd->left != 0)
			piece(rd, S_REPEAT, bar_of(rd->test), L_REPEAT, FALSE);
		else
			read_count(rd);
		return;
	case S_COUNTED:
		udi_memmove(data + 4, data, 4);
		data[0] = rd->head[T_TEST];
		data[1] = rd->head[T_WIDTH];
		data[2] = data[3] = 0;
		udi_memcpy(data + 8, rd->head + T_OFFSET, 4);
		data[12] = rd->head[T_DATA];
		data[13] = data[14] = data[15] = 0;
		udi_memcpy(data + 16, rd->head + T_NAME, T_HEADER - T_NAME);
		copy(rd, S_ANSWER, 0, data, QTD_RUN_SIZE);
		return;
	case S_LATCH:
		udi_memmove(data + 4, data, 4);
		put_le32(data, WORD(rd, M_AT));
		copy(rd, S_ANSWER, 0, data, QTD_LATCH_SIZE);
		return;
	case S_FLUSH:
		udi_dma_mem_barrier(rd->page_dmah);
		copy(rd, S_ANSWER, 0, rd->page,
		     (udi_ubit32_t)rd->cur->data_buf->buf_size);
		return;
	case S_READ:
		copy(rd, S_READ_COPY, rd->cur->data_buf->buf_size - rd->left, data,
		     rd->piece);
		return;
	case S_WRITE:
		rd->at += rd->piece;
		rd->left -= rd->piece;
		if (rd->left != 0)
			piece(rd, S_WRITE, H_MEM, L_OUT, FALSE);
		else
			finish(rd, UDI_OK);
		return;
	case S_RAISE:
		if (rd->event) {		/* it was that quick */
			interrupted(rd);
			return;
		}
		if (rd->child_unbind != NULL) {
			rd->status = UDI_STAT_TERMINATED;
			io(rd, S_LOWER, H_LINE, L_LOWER);
			return;
		}
		start_timer(rd, S_WAIT, 1000);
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
	if (rd->step == S_RAISE)
		rd->event = TRUE;
	else if (rd->step == S_WAIT)
		interrupted(rd);
}

/* ---- bind ---------------------------------------------------------------------------------- */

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
	for (i = 0; i < HANDLES; i++)
		rd->pio[i] = UDI_NULL_PIO_HANDLE;
	rd->intr_channel = UDI_NULL_CHANNEL;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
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
	bind_next(rd);
}

static void
got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;

	if (type != UDI_ATTR_UBIT32 || len != 4) {
		bind_fail(rd, rd->kind == 0 ? "no device ID" : "no interrupt line",
			  UDI_STAT_CANNOT_BIND);
		return;
	}
	bind_next(rd);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->io_gcb == NULL)
		rd->io_gcb = new_cb;
	else
		rd->timer_gcb = new_cb;
	bind_next(rd);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	bind_next(rd);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	bind_next(rd);
}

static void
mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->pio[rd->mapping] = h;
	bind_next(rd);
}

static void
map(rdata_t *rd, udi_index_t handle, udi_ubit32_t set, udi_ubit32_t offset,
    udi_ubit32_t length, udi_pio_trans_t *list, udi_ubit16_t n)
{
	rd->mapping = handle;
	udi_pio_map(mapped, rd->bus_gcb, set, offset, length, list, n, PIO_ATTR, 0, 0);
}

static void
got_constraints(udi_cb_t *gcb, udi_dma_constraints_t constraints, udi_status_t st)
{
	rdata_t *rd = gcb->context;

	if (st != UDI_OK) {
		bind_fail(rd, "DMA constraints refused", st);
		return;
	}
	rd->constraints = constraints;
	bind_next(rd);
}

static void
got_page(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	 udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;

	(void)gap;
	(void)must_swap;			/* only bytes go in the page */
	if (mem == NULL) {
		bind_fail(rd, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->page = mem;
	rd->page_dmah = h;
	if (!single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < QTD_PAGE) {
		bind_fail(rd, "DMA memory in pieces", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->page_bus = sg->scgth_elements.el32p[0].block_busaddr;
	bind_next(rd);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->intr_channel = channel;
	bind_next(rd);
}

static void
got_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = EVENT_CBS;
	a->preprocessing_handle = rd->pio[H_INTR];
	udi_intr_attach_req(a);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		bind_fail(rd, "no interrupt", st);
		return;
	}
	rd->pio[H_INTR] = UDI_NULL_PIO_HANDLE;	/* the bridge has it now */
	rd->intr_attached = TRUE;
	bind_next(rd);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_event_cbs < EVENT_CBS)
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, rd->intr_channel);
	else
		bind_next(rd);
}

/* One step after the other. Whatever a step waits for calls this again. */
static void
bind_next(rdata_t *rd)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 12 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED }
	};
	udi_cb_t *gcb = rd->bus_gcb;
	udi_channel_event_cb_t *cb;

	switch (rd->bind_step++) {
	case 0:
		udi_instance_attr_get(got_attr, gcb, "pci_device_id", 0, &rd->kind,
				      sizeof rd->kind);
		return;
	case 1:
	case 2:
		udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
		return;
	case 3:
		udi_mem_alloc(got_mem, gcb, M_SIZE, UDI_MEM_MOVABLE);
		return;
	case 4:
		if (rd->kind != PCI_TESTDEV)
			rd->bind_step = 20;
		udi_buf_path_alloc(got_path, gcb);
		return;

	/* ---- pci-testdev */
	case 5:
		map(rd, H_CONFIG, UDI_PCI_CONFIG_SPACE, CFG_BAR2, 4, cfg_list,
		    NELEM(cfg_list));
		return;
	case 6:
		map(rd, H_MMIO, UDI_PCI_BAR_0, 0, MMIO_SIZE, window_list,
		    NELEM(window_list));
		return;
	case 7:
		map(rd, H_IO, UDI_PCI_BAR_1, 0, PORT_SIZE, window_list,
		    NELEM(window_list));
		return;
	case 8:
		io(rd, S_CONFIG, H_CONFIG, 0);
		return;
	case 9:
		WORD(rd, M_AT) = 0;
		io(rd, S_CHECK_MMIO, H_MMIO, L_SELECT);
		return;
	case 10:
		WORD(rd, M_AT) = 0;
		io(rd, S_CHECK_PORTS, H_IO, L_SELECT);
		return;

	/* ---- pc-testdev */
	case 20:
		udi_instance_attr_get(got_attr, gcb, "%isa_irq0", 0, &rd->line,
				      sizeof rd->line);
		return;
	case 21:
		if (rd->line < 1 || rd->line > 15) {
			bind_fail(rd, "bad interrupt line", UDI_STAT_CANNOT_BIND);
			return;
		}
		map(rd, H_PORTS, SET_PORTS, 0, P_SIZE, port_list, NELEM(port_list));
		return;
	case 22:
		WORD(rd, M_AT) = 0xA5C30FF1UL;
		io(rd, S_CHECK_WORD, H_PORTS, L_WORD);
		return;
	case 23:
		WORD(rd, M_AT) = 0x5A3CF00EUL;
		io(rd, S_CHECK_INVERSE, H_PORTS, L_WORD);
		return;
	case 24:
		map(rd, H_MEM, SET_MEM, 0, QTD_MEM_SIZE, window_list,
		    NELEM(window_list));
		return;
	case 25:
		map(rd, H_LINE, SET_LINES, rd->line, 1, line_list, NELEM(line_list));
		return;
	case 26:
		udi_dma_constraints_attr_set(got_constraints, gcb, rd->constraints,
					     attrs, NELEM(attrs), 0);
		return;
	case 27:
		udi_dma_mem_alloc(got_page, gcb, rd->constraints, UDI_DMA_IN |
				  UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN, 1, QTD_PAGE, 0);
		return;
	case 28:
		map(rd, H_INTR, SET_LINES, rd->line, 1, intr_list, NELEM(intr_list));
		return;
	case 29:
		udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, rd);
		return;
	case 30:
		udi_cb_alloc(got_attach, gcb, CB_INTR_ATTACH, gcb->channel);
		return;
	case 31:
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, rd->intr_channel);
		return;
	default:
		if (rd->kind != PCI_TESTDEV)
			udi_debug_printf("udi_qtestdev: pc-testdev on line %d\n",
					 (int)rd->line);
		rd->running = TRUE;
		cb = rd->bound_cb;
		rd->bound_cb = NULL;
		udi_channel_event_complete(cb, UDI_OK);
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
leave_bus(rdata_t *rd)
{
	udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	leave_bus(rd);
}

/* The driver is idle. Called again, with running FALSE, once the device is
 * quiet: no test selected, or the interrupt line low. */
static void
teardown(rdata_t *rd)
{
	if (rd->running) {
		rd->running = FALSE;
		if (rd->kind == PCI_TESTDEV) {
			WORD(rd, M_AT) = T_NONE;
			io(rd, S_QUIET, H_MMIO, L_SELECT);
		} else
			io(rd, S_QUIET, H_LINE, L_LOWER);
		return;
	}
	if (rd->intr_attached)
		udi_cb_alloc(got_detach, rd->io_gcb, CB_INTR_DETACH,
			     rd->bus_gcb->channel);
	else
		leave_bus(rd);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;
	int i;

	if (rd->page != NULL)
		udi_dma_free(rd->page_dmah);
	/* The environment closes only bind channels by itself. */
	if (rd->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_channel);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	for (i = 0; i < HANDLES; i++)
		udi_pio_unmap(rd->pio[i]);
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
	udi_debug_printf("udi_qtestdev: unbound after %u interrupts\n",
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
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (!rd->running || rd->child_bound || rd->unbind != NULL) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	udi_gio_bind_ack(cb, rd->kind == PCI_TESTDEV ? 0 : QTD_MEM_SIZE, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->child_bound = FALSE;
	flush_queue(rd, UDI_STAT_TERMINATED);
	if (rd->cur == NULL) {
		udi_gio_unbind_ack(cb);
		return;
	}
	rd->child_unbind = cb;		/* finish() ends both */
	if (rd->step == S_WAIT) {
		stop_timer(rd);
		rd->status = UDI_STAT_TERMINATED;
		io(rd, S_LOWER, H_LINE, L_LOWER);
	} else if (rd->step == S_PAUSE) {
		stop_timer(rd);
		finish(rd, UDI_STAT_TERMINATED);
	}
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_boolean_t pci = rd->kind == PCI_TESTDEV;
	udi_boolean_t mine = !pci, good = TRUE;
	udi_status_t st = UDI_OK;

	switch (cb->op) {
	case UDI_GIO_OP_READ:
	case UDI_GIO_OP_WRITE:
		good = params->offset_hi == 0 && params->offset_lo <= QTD_MEM_SIZE &&
		       len <= QTD_MEM_SIZE - params->offset_lo;
		break;
	case QTD_OP_RUN:
		mine = pci;
		good = len == QTD_RUN_SIZE;
		break;
	case QTD_OP_LATCH:
		good = len == QTD_LATCH_SIZE;
		break;
	case QTD_OP_FLUSH:
		good = len >= 1 && len <= QTD_PAGE;
		break;
	case QTD_OP_INTERRUPT:
		good = len == QTD_INTERRUPT_SIZE;
		break;
	default:
		mine = FALSE;
	}
	if (!mine)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (!good)
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (!rd->child_bound)
		st = UDI_STAT_TERMINATED;
	else if (len == 0) {
		udi_gio_xfer_ack(cb);
		return;
	} else if (rd->q_n == QTD_QUEUE)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % QTD_QUEUE] = cb;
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
	static const char pci[] = "pci-testdev", pc[] = "pc-testdev";
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	udi_boolean_t is_pci = rd->kind == PCI_TESTDEV;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->running)
			break;
		udi_strcpy(a[0].attr_name, "gio_type");
		udi_strcpy((char *)a[0].attr_value, is_pci ? pci : pc);
		a[0].attr_length = is_pci ? sizeof pci : sizeof pc;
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
	next(rd);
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
