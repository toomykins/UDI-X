/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_ivshmem/ivshmem.c -- UDI driver for QEMU's inter-VM shared
 * memory device, a udi_gio provider (ivshmem_gio.h). Written from QEMU's
 * docs/specs/ivshmem-spec.rst. See PROVENANCE.md. One region, strict C90.
 *
 * BAR 2 is the shared memory. Clients read and write it through PIO, a chunk
 * at a time. The doorbell variant has a register to interrupt a peer and gets
 * its own interrupts by MSI-X only. UDI 1.01 has no service for MSI-X. But an
 * MSI-X message is a plain 32-bit write to an address that the driver chooses.
 * So the driver points each vector at a word of its own DMA page and looks at
 * the page every POLL_MS while a client is bound.
 *
 * Whether that works depends on the host, and the device does not tell which
 * vectors are connected. So the driver rings all its own vectors at bind and
 * counts the messages that arrive.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include "ivshmem_gio.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2

#define CB_BUS_BIND	1
#define CB_GIO_EVENT	2
#define CB_GCB		3

/* PCI configuration space */
#define CFG_ID		0x00
#define CFG_COMMAND	0x04
#define CFG_STATUS	0x06
#define  STATUS_CAPS	0x10
#define CFG_REVISION	0x08
#define CFG_BARS	0x10
#define CFG_CAPS	0x34
#define CFG_SIZE	0x100
#define CAP_MSIX	0x11
#define CTRL_ENABLE	0x8000		/* MSI-X message control */
#define CTRL_MASK_ALL	0x4000

/* registers in BAR 0 */
#define R_POSITION	0x08
#define R_DOORBELL	0x0C
#define REG_SIZE	0x100

#define BAR_REGS	0
#define BAR_MEMORY	2
#define N_BARS		6

#define MSIX_ENTRY	16		/* bytes: address, upper, data, control */
#define MESSAGE		0x1D00B311UL	/* any value but 0 */

#define POLL_MS		10
#define PIECES		16		/* of a copy, before others get a turn */
#define SELF_TEST_POLLS	200		/* two seconds, for a busy host */

/* ---- PIO ------------------------------------------------------------------- */

/* words of the trans memory */
#define M_ONES		0
#define M_ARG		1		/* in: a value or an offset */
#define M_COUNT		2
#define M_ANSWER	3		/* out */
#define M_SIZES		4		/* out: what the BARs answer to all ones */
#define M_RUNS		10		/* in: three runs of a copy, see run_t */
#define M_CONFIG	20		/* out: configuration space */
#define M_DATA		(M_CONFIG + CFG_SIZE / 4)
#define DATA_SIZE	3584
#define MEM_SIZE	(M_DATA * 4 + DATA_SIZE)
typedef char mem_fits[MEM_SIZE <= UDI_MIN_ALLOC_LIMIT ? 1 : -1];

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BARRIER		{ UDI_PIO_BARRIER, 0, 0 }
#define END		{ UDI_PIO_END_IMM, B2, 0 }
#define IN(r, sz, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), sz, (reg) }
#define OUT(r, sz, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), sz, (reg) }
/* register r <- word w, word w <- register r */
#define GETW(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define PUTW(r, w)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
/* R2 times between the trans memory at R1 and the device at R0 */
#define REP_IN(sz, ms, ds)	{ UDI_PIO_REP_IN_IND, sz, \
				  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R1, ms, R0, ds, R2) }
#define REP_OUT(sz, ms, ds)	{ UDI_PIO_REP_OUT_IND, sz, \
				  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R1, ms, R0, ds, R2) }
#define RUN(n)		GETW(R0, M_RUNS + 3 * (n)), GETW(R1, M_RUNS + 3 * (n) + 1), \
			GETW(R2, M_RUNS + 3 * (n) + 2)

#define L_CONFIG	1
#define L_SIZES		2
#define L_CONTROL	3

/* configuration space */
static udi_pio_trans_t cfg_list[] = {
	LABEL(L_CONFIG),
	IMM(R0, 0), IMM(R1, M_CONFIG * 4), IMM(R2, CFG_SIZE / 4),
	REP_IN(B4, 1, 1),
	END,
	/* The usual way to size BARs, with decoding off meanwhile. */
	LABEL(L_SIZES),
	IN(R5, B2, CFG_COMMAND),
	IN(R4, B2, CFG_COMMAND), { UDI_PIO_AND_IMM + R4, B2, 0xFFFC },
	OUT(R4, B2, CFG_COMMAND),
	IMM(R0, CFG_BARS), IMM(R2, N_BARS),
	IMM(R1, M_ONES * 4), REP_OUT(B4, 0, 1),
	IMM(R1, M_SIZES * 4), REP_IN(B4, 1, 1),
	IMM(R1, M_CONFIG * 4 + CFG_BARS), REP_OUT(B4, 1, 1),
	OUT(R5, B2, CFG_COMMAND),
	END,
	/* The read back pushes out messages that are under way. */
	LABEL(L_CONTROL),
	GETW(R0, M_COUNT), GETW(R1, M_ARG),
	{ UDI_PIO_OUT_IND + R1, B2, R0 },
	IMM(R1, 0), { UDI_PIO_IN_IND + R1, B2, R0 },
	PUTW(R1, M_ANSWER),
	END
};

#define L_POSITION	1
#define L_RING		2

static udi_pio_trans_t reg_list[] = {
	LABEL(L_POSITION),
	IN(R1, B4, R_POSITION),
	PUTW(R1, M_ANSWER),
	END,
	/* M_COUNT values from the data area to the doorbell */
	LABEL(L_RING),
	BARRIER,
	IMM(R0, R_DOORBELL), IMM(R1, M_DATA * 4), GETW(R2, M_COUNT),
	REP_OUT(B4, 1, 0),
	END
};

/* M_COUNT words to offset M_ARG of the MSI-X table */
static udi_pio_trans_t table_list[] = {
	GETW(R0, M_ARG), IMM(R1, M_DATA * 4), GETW(R2, M_COUNT),
	REP_OUT(B4, 1, 1),
	END
};

#define L_READ		1
#define L_WRITE		2

/* the shared memory: bytes up to a word, words, bytes */
static udi_pio_trans_t shm_list[] = {
	LABEL(L_READ),
	BARRIER,
	RUN(0), REP_IN(B1, 1, 1),
	RUN(1), REP_IN(B4, 1, 1),
	RUN(2), REP_IN(B1, 1, 1),
	END,
	LABEL(L_WRITE),
	RUN(0), REP_OUT(B1, 1, 1),
	RUN(1), REP_OUT(B4, 1, 1),
	RUN(2), REP_OUT(B1, 1, 1),
	BARRIER,
	END
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))
#define PIO_ATTR	(UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER)

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

/* the trans list that is running, or the pause in a long copy */
enum {
	IO_NONE, IO_CONFIG, IO_SIZES, IO_POSITION, IO_MSIX_ON, IO_TABLE,
	IO_UNMASK, IO_SELF_TEST, IO_RING, IO_COPY, IO_PAUSE, IO_MSIX_OFF
};

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t cfg, regs, table, shm;
	udi_ubit32_t	*mem;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_boolean_t	running;
	int		io;

	udi_ubit32_t	size;		/* of the shared memory */
	udi_ubit32_t	position;

	/* the doorbell variant */
	udi_ubit16_t	msix;		/* the capability's offset, or 0 */
	udi_ubit16_t	control;	/* its message control */
	udi_boolean_t	msix_on;
	udi_ubit16_t	n_set;		/* table entries written */
	udi_ubit16_t	n_vec;		/* vectors in the table, up to 256 */
	udi_ubit16_t	n_heard;	/* that have delivered a message */
	udi_ubit8_t	heard[IVSHMEM_VECTORS];
	udi_dma_handle_t page_dmah;
	volatile udi_ubit32_t *page;	/* a word for each vector's message */
	udi_ubit32_t	page_bus;
	udi_boolean_t	timer_on;
	udi_ubit16_t	polls;		/* of the self-test */

	/* the client */
	udi_boolean_t	child_bound;
	udi_gio_bind_cb_t *child_unbind;
	udi_gio_event_cb_t *event_cb;	/* NULL: the client has it */
	udi_ubit8_t	pending[IVSHMEM_VECTORS];
	udi_ubit16_t	next_event;
	udi_gio_xfer_cb_t *cur;
	udi_boolean_t	copying;	/* cur is in udi_buf_write() */
	udi_ubit32_t	at, left;	/* what is still to be copied */
	udi_ubit32_t	piece;
	udi_ubit8_t	pieces;		/* since the last pause */
	udi_gio_xfer_cb_t *q[IVSHMEM_QUEUE];
	udi_ubit8_t	q_head, q_n;

	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	n_events;
} rdata_t;

static void run(rdata_t *rd);
static void after_probe(rdata_t *rd, int was);
static void start_timer(rdata_t *rd);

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

/* ---- register access ----------------------------------------------------------- */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_ivshmem: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
answer(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->cur;

	rd->cur = NULL;
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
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

/* Bytes into cur's buffer, then on with run(). */
static void
copy_out(rdata_t *rd, void *src, udi_ubit32_t to, udi_ubit32_t len)
{
	rd->copying = TRUE;
	/* may call back before it returns: nothing after this */
	udi_buf_write(copied, UDI_GCB(rd->cur), src, len, rd->cur->data_buf, to,
		      len, rd->path);
}

/* PIO moves words as numbers, and the memory is a string of bytes: swap the
 * words of a copy if this CPU is big-endian. */
static void
word_order(rdata_t *rd)
{
	udi_ubit32_t i = rd->mem[M_RUNS + 4] / 4, n = rd->mem[M_RUNS + 5];

	for (; n > 0; n--, i++)
		rd->mem[i] = le32((udi_ubit8_t *)&rd->mem[i]);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	int was = rd->io;
	udi_ubit32_t done;

	(void)buf;
	(void)result;
	rd->io = IO_NONE;
	switch (was) {
	case IO_COPY:
		if (st != UDI_OK) {
			answer(rd, UDI_STAT_HW_PROBLEM);
			break;
		}
		done = (udi_ubit32_t)rd->cur->data_buf->buf_size - rd->left;
		rd->at += rd->piece;
		rd->left -= rd->piece;
		if (rd->cur->op == UDI_GIO_OP_READ) {
			word_order(rd);
			copy_out(rd, (udi_ubit8_t *)rd->mem + rd->mem[M_RUNS + 1],
				 done, rd->piece);
			return;
		}
		break;
	case IO_RING:
		answer(rd, st == UDI_OK ? UDI_OK : UDI_STAT_HW_PROBLEM);
		break;
	case IO_MSIX_OFF:
		rd->msix_on = FALSE;
		if (st != UDI_OK || (rd->mem[M_ANSWER] & CTRL_ENABLE)) {
			/* It may still write there: lose the page rather than
			 * let messages overwrite its next user's data. */
			udi_debug_printf("udi_ivshmem: MSI-X stays on\n");
			rd->page = NULL;
		}
		break;
	default:
		if (st != UDI_OK)
			bind_fail(rd, "register access", UDI_STAT_HW_PROBLEM);
		else
			after_probe(rd, was);
		return;
	}
	run(rd);
}

static void
io(rdata_t *rd, int what, udi_pio_handle_t h, udi_index_t label)
{
	udi_assert(rd->io == IO_NONE);
	rd->io = what;
	/* may call back before it returns: nothing after this */
	udi_pio_trans(io_done, rd->io_gcb, h, label, NULL, rd->mem);
}

static void
set_control(rdata_t *rd, int what, udi_ubit16_t bits)
{
	rd->mem[M_COUNT] = (udi_ubit32_t)rd->msix + 2;
	rd->mem[M_ARG] = (udi_ubit32_t)
		((rd->control & ~(CTRL_ENABLE | CTRL_MASK_ALL)) | bits);
	io(rd, what, rd->cfg, L_CONTROL);
}

/* ---- requests ------------------------------------------------------------------ */

static void
start_piece(rdata_t *rd)
{
	udi_ubit32_t skew = rd->at & 3, head, words;
	udi_ubit32_t *run_of = &rd->mem[M_RUNS], from = M_DATA * 4 + skew;
	udi_gio_xfer_cb_t *cb = rd->cur;

	/* The same alignment in the trans memory as in the device. */
	rd->piece = DATA_SIZE - skew;
	if (rd->piece > rd->left)
		rd->piece = rd->left;
	head = (4 - skew) & 3;
	if (head > rd->piece)
		head = rd->piece;
	words = (rd->piece - head) / 4;
	run_of[0] = rd->at;
	run_of[1] = from;
	run_of[2] = head;
	run_of[3] = rd->at + head;
	run_of[4] = from + head;
	run_of[5] = words;
	run_of[6] = rd->at + head + words * 4;
	run_of[7] = from + head + words * 4;
	run_of[8] = rd->piece - head - words * 4;
	if (cb->op == UDI_GIO_OP_WRITE) {
		udi_buf_read(cb->data_buf, cb->data_buf->buf_size - rd->left,
			     rd->piece, (udi_ubit8_t *)rd->mem + from);
		word_order(rd);
	}
	io(rd, IO_COPY, rd->shm, cb->op == UDI_GIO_OP_WRITE ? L_WRITE : L_READ);
}

static void
start_request(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->cur = rd->q[rd->q_head];

	rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % IVSHMEM_QUEUE);
	rd->q_n--;
	rd->left = 0;
	switch (cb->op) {
	case IVSHMEM_OP_INFO:
		put_le32(data(rd), rd->position);
		put_le32(data(rd) + 4, rd->n_vec);
		put_le32(data(rd) + 8, rd->n_heard);
		copy_out(rd, data(rd), 0, IVSHMEM_INFO_SIZE);
		return;
	case IVSHMEM_OP_RING:
		udi_buf_read(cb->data_buf, 0, 4, data(rd));
		rd->mem[M_DATA] = le32(data(rd));
		if ((rd->mem[M_DATA] & 0xFFFF) >= IVSHMEM_VECTORS) {
			/* the device would drop the upper bits */
			answer(rd, UDI_STAT_NOT_UNDERSTOOD);
			run(rd);
			return;
		}
		rd->mem[M_COUNT] = 1;
		io(rd, IO_RING, rd->regs, L_RING);
		return;
	default:				/* READ or WRITE */
		rd->at = ((udi_gio_rw_params_t *)cb->tr_params)->offset_lo;
		rd->left = (udi_ubit32_t)cb->data_buf->buf_size;
		start_piece(rd);
		return;
	}
}

/* ---- events ---------------------------------------------------------------------- */

/* Take the messages out of the page. */
static void
collect(rdata_t *rd)
{
	udi_ubit16_t v;

	udi_dma_mem_barrier(rd->page_dmah);
	for (v = 0; v < rd->n_vec; v++) {
		if (rd->page[v] == 0)
			continue;
		rd->page[v] = 0;
		rd->pending[v] = TRUE;
		if (!rd->heard[v]) {
			rd->heard[v] = TRUE;
			rd->n_heard++;
		}
	}
	/* The words are clear before the client looks at the memory. A ring
	 * after that finds a clear word and causes another event. */
	udi_dma_mem_barrier(rd->page_dmah);
}

static void
send_event(rdata_t *rd)
{
	udi_gio_event_cb_t *cb = rd->event_cb;
	udi_ubit16_t i, v;

	if (cb == NULL || rd->child_unbind != NULL)
		return;
	for (i = 0; i < rd->n_vec; i++) {
		v = (udi_ubit16_t)((rd->next_event + i) % rd->n_vec);
		if (!rd->pending[v])
			continue;
		rd->pending[v] = FALSE;
		rd->next_event = (udi_ubit16_t)(v + 1);
		rd->event_cb = NULL;
		rd->n_events++;
		cb->event_code = (udi_ubit8_t)v;
		udi_gio_event_ind(cb);
		return;
	}
}

static void
self_tested(rdata_t *rd)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	if (rd->n_vec != 0) {
		udi_memset(rd->pending, 0, sizeof rd->pending);
		udi_debug_printf("udi_ivshmem: %u KiB, doorbell, ID %u, "
				 "%u of %u vectors receive\n",
				 (unsigned)(rd->size >> 10), (unsigned)rd->position,
				 (unsigned)rd->n_heard, (unsigned)rd->n_vec);
	} else
		udi_debug_printf("udi_ivshmem: %u KiB, no doorbell\n",
				 (unsigned)(rd->size >> 10));
	rd->running = TRUE;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, UDI_OK);
}

static void
tick(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	collect(rd);
	if (rd->running) {
		start_timer(rd);
		send_event(rd);
	} else if (rd->n_heard == rd->n_vec || ++rd->polls == SELF_TEST_POLLS)
		self_tested(rd);
	else
		start_timer(rd);
}

static void
start_timer(rdata_t *rd)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = POLL_MS * 1000000UL;
	rd->timer_on = TRUE;
	udi_timer_start(tick, rd->timer_gcb, t);
}

static void
stop_timer(rdata_t *rd)
{
	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = FALSE;
}

/* ---- the engine ------------------------------------------------------------------ */

static void
paused(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->io = IO_NONE;
	run(rd);
}

/* PIO keeps the processor. Let others run during a long copy, among them the
 * one that wants to unbind this driver. */
static void
pause(rdata_t *rd)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = 1000000UL;
	rd->pieces = 0;
	rd->io = IO_PAUSE;
	udi_timer_start(paused, rd->io_gcb, t);
}

static void
flush(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb;

	if (rd->cur != NULL)
		answer(rd, UDI_STAT_TERMINATED);
	while (rd->q_n > 0) {
		cb = rd->q[rd->q_head];
		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % IVSHMEM_QUEUE);
		rd->q_n--;
		udi_gio_xfer_nak(cb, UDI_STAT_TERMINATED);
	}
}

static void
client_gone(rdata_t *rd)
{
	udi_gio_bind_cb_t *u = rd->child_unbind;

	stop_timer(rd);
	udi_cb_free(UDI_GCB(rd->event_cb));
	rd->event_cb = NULL;
	rd->child_unbind = NULL;
	rd->child_bound = FALSE;
	udi_gio_unbind_ack(u);
}

/* Do the next thing. Called whenever something has ended or arrived. */
static void
run(rdata_t *rd)
{
	if (rd->io != IO_NONE || rd->copying)
		return;
	if (rd->child_unbind != NULL) {
		flush(rd);
		if (rd->event_cb != NULL)
			client_gone(rd);
		return;
	}
	if (rd->unbind != NULL) {
		rd->running = FALSE;
		stop_timer(rd);
		if (rd->msix_on)
			set_control(rd, IO_MSIX_OFF, CTRL_MASK_ALL);
		else
			udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
		return;
	}
	if (rd->cur != NULL) {
		if (rd->left > 0) {
			if (++rd->pieces > PIECES)
				pause(rd);
			else
				start_piece(rd);
			return;
		}
		answer(rd, UDI_OK);
	}
	if (rd->q_n > 0)
		start_request(rd);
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
	rd->cfg = rd->regs = rd->table = rd->shm = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
cfg_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->cfg = h;
	io(rd, IO_CONFIG, h, L_CONFIG);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	rd->mem[M_ONES] = 0xFFFFFFFFUL;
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
		bind_fail(rd, "no bus", st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

/* A field of the saved configuration space. */
static udi_ubit32_t
config(rdata_t *rd, unsigned at, unsigned bytes)
{
	udi_ubit32_t v = rd->mem[M_CONFIG + at / 4] >> (at & 3) * 8;

	return bytes == 4 ? v : v & ((1UL << bytes * 8) - 1);
}

/* The size of a memory BAR below 4 GiB, or 0. */
static udi_ubit32_t
bar_size(rdata_t *rd, unsigned bar)
{
	udi_ubit32_t v = rd->mem[M_SIZES + bar];

	if (v & 1)
		return 0;
	/* 64 bits wide: the upper half says whether it is 4 GiB or more */
	if ((v & 6) == 4 && (bar == N_BARS - 1 ||
			     rd->mem[M_SIZES + bar + 1] != 0xFFFFFFFFUL))
		return 0;
	v &= 0xFFFFFFF0UL;
	return v == 0 ? 0 : (~v + 1) & 0xFFFFFFFFUL;
}

/* Look for the MSI-X capability. A list that loops ends after 48 entries, all
 * that fit. */
static void
find_msix(rdata_t *rd)
{
	unsigned at, n;

	rd->msix = 0;
	if (!(config(rd, CFG_STATUS, 2) & STATUS_CAPS))
		return;
	at = (unsigned)config(rd, CFG_CAPS, 1) & 0xFC;
	for (n = 0; n < 48 && at >= 0x40; n++) {
		if (config(rd, at, 1) == CAP_MSIX && at <= CFG_SIZE - 12) {
			rd->msix = (udi_ubit16_t)at;
			return;
		}
		at = (unsigned)config(rd, at + 1, 1) & 0xFC;
	}
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	io(rd, IO_POSITION, h, L_POSITION);
}

static void
table_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->table = h;
	/* Masked while the table is written. */
	rd->msix_on = TRUE;
	set_control(rd, IO_MSIX_ON, CTRL_ENABLE | CTRL_MASK_ALL);
}

static void
got_page(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	 udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t at;

	(void)gap;
	(void)must_swap;		/* a word is 0 or it is not */
	if (mem == NULL) {
		bind_fail(rd, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->page = mem;
	rd->page_dmah = h;
	if (!single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < IVSHMEM_VECTORS * 4) {
		bind_fail(rd, "DMA memory in pieces", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->page_bus = sg->scgth_elements.el32p[0].block_busaddr;
	at = config(rd, rd->msix + 4U, 4);
	udi_pio_map(table_mapped, gcb, UDI_PCI_BAR_0 + (at & 7), at & 0xFFFFFFF8UL,
		    (udi_ubit32_t)rd->n_vec * MSIX_ENTRY, table_list,
		    NELEM(table_list), PIO_ATTR, 0, 0);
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
	udi_dma_mem_alloc(got_page, gcb, constraints, UDI_DMA_IN |
			  UDI_DMA_LITTLE_ENDIAN, 1, IVSHMEM_VECTORS * 4, 0);
}

static void
shm_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED }
	};
	rdata_t *rd = gcb->context;

	rd->shm = h;
	if (rd->msix == 0) {
		self_tested(rd);
		return;
	}
	udi_dma_constraints_attr_set(got_constraints, gcb, rd->constraints, attrs,
				     NELEM(attrs), 0);
}

/* Configuration space and the BAR sizes are known: check them. */
static void
sized(rdata_t *rd)
{
	udi_ubit32_t table, room;

	rd->size = bar_size(rd, BAR_MEMORY);
	if (bar_size(rd, BAR_REGS) < REG_SIZE || rd->size == 0) {
		bind_fail(rd, "BARs missing or too large", UDI_STAT_CANNOT_BIND);
		return;
	}
	find_msix(rd);
	if (rd->msix != 0) {
		rd->control = (udi_ubit16_t)config(rd, rd->msix + 2U, 2);
		rd->n_vec = (udi_ubit16_t)((rd->control & 0x7FF) + 1);
		if (rd->n_vec > IVSHMEM_VECTORS)
			rd->n_vec = IVSHMEM_VECTORS;
		table = config(rd, rd->msix + 4U, 4);
		room = (table & 7) < N_BARS ? bar_size(rd, table & 7) : 0;
		table &= 0xFFFFFFF8UL;
		if (table >= room ||
		    room - table < (udi_ubit32_t)rd->n_vec * MSIX_ENTRY) {
			bind_fail(rd, "MSI-X table outside its BAR",
				  UDI_STAT_CANNOT_BIND);
			return;
		}
	}
	udi_pio_map(regs_mapped, rd->bus_gcb, UDI_PCI_BAR_0 + BAR_REGS, 0, REG_SIZE,
		    reg_list, NELEM(reg_list), PIO_ATTR, 0, 0);
}

/* The next part of the MSI-X table. */
static void
write_table(rdata_t *rd)
{
	udi_ubit32_t *w = &rd->mem[M_DATA];
	udi_ubit16_t v = rd->n_set, end = rd->n_vec;

	if (end - v > DATA_SIZE / MSIX_ENTRY)
		end = (udi_ubit16_t)(v + DATA_SIZE / MSIX_ENTRY);
	rd->mem[M_ARG] = (udi_ubit32_t)v * MSIX_ENTRY;
	rd->mem[M_COUNT] = (udi_ubit32_t)(end - v) * (MSIX_ENTRY / 4);
	rd->n_set = end;
	for (; v < end; v++) {
		*w++ = rd->page_bus + v * 4U;
		*w++ = 0;
		*w++ = MESSAGE;
		*w++ = 0;		/* not masked */
	}
	io(rd, IO_TABLE, rd->table, 0);
}

static void
after_probe(rdata_t *rd, int was)
{
	udi_ubit32_t *w = &rd->mem[M_DATA];
	udi_ubit16_t v;

	switch (was) {
	case IO_CONFIG:
		if (config(rd, CFG_ID, 4) != 0x11101AF4UL ||
		    config(rd, CFG_REVISION, 1) != 1) {
			bind_fail(rd, "not an ivshmem device of revision 1",
				  UDI_STAT_CANNOT_BIND);
			return;
		}
		io(rd, IO_SIZES, rd->cfg, L_SIZES);
		return;
	case IO_SIZES:
		sized(rd);
		return;
	case IO_POSITION:
		rd->position = rd->mem[M_ANSWER];
		if (rd->position > 0xFFFF) {
			bind_fail(rd, "no valid ID", UDI_STAT_CANNOT_BIND);
			return;
		}
		udi_pio_map(shm_mapped, rd->bus_gcb, UDI_PCI_BAR_0 + BAR_MEMORY, 0,
			    rd->size, shm_list, NELEM(shm_list), PIO_ATTR, 0, 0);
		return;
	case IO_MSIX_ON:
		if ((rd->mem[M_ANSWER] & (CTRL_ENABLE | CTRL_MASK_ALL)) !=
		    (CTRL_ENABLE | CTRL_MASK_ALL)) {
			bind_fail(rd, "MSI-X stays off", UDI_STAT_HW_PROBLEM);
			return;
		}
		write_table(rd);
		return;
	case IO_TABLE:
		if (rd->n_set < rd->n_vec) {
			write_table(rd);
			return;
		}
		set_control(rd, IO_UNMASK, CTRL_ENABLE);
		return;
	case IO_UNMASK:
		for (v = 0; v < rd->n_vec; v++)
			*w++ = IVSHMEM_RING(rd->position, v);
		rd->mem[M_COUNT] = rd->n_vec;
		io(rd, IO_SELF_TEST, rd->regs, L_RING);
		return;
	default:				/* IO_SELF_TEST */
		start_timer(rd);
		return;
	}
}

/* ---- unbind -------------------------------------------------------------------------- */

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	if (rd->page != NULL)		/* MSI-X is off: no more messages */
		udi_dma_free(rd->page_dmah);
	udi_pio_unmap(rd->shm);
	udi_pio_unmap(rd->table);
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
	udi_debug_printf("udi_ivshmem: unbound after %u events\n",
			 (unsigned)rd->n_events);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- udi_gio provider ------------------------------------------------------------------ */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	new_cb->context = gcb->context;
	rd->event_cb = UDI_MCB(new_cb, udi_gio_event_cb_t);
	/* Rings that no client saw are still in the page and come first. */
	if (rd->n_vec != 0)
		start_timer(rd);
	udi_gio_bind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t), rd->size, 0, UDI_OK);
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
	udi_cb_alloc(got_event_cb, UDI_GCB(cb), CB_GIO_EVENT, UDI_GCB(cb)->channel);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->child_unbind = cb;
	run(rd);
}

static void
gio_event_res(udi_gio_event_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->event_cb = cb;
	if (rd->child_unbind != NULL)
		run(rd);
	else
		send_event(rd);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_status_t st = UDI_OK;

	switch (cb->op) {
	case UDI_GIO_OP_READ:
	case UDI_GIO_OP_WRITE:
		if (params->offset_hi != 0 || params->offset_lo > rd->size ||
		    len > rd->size - params->offset_lo)
			st = UDI_STAT_NOT_UNDERSTOOD;
		else if (len == 0) {
			udi_gio_xfer_ack(cb);
			return;
		}
		break;
	case IVSHMEM_OP_INFO:
		if (len != IVSHMEM_INFO_SIZE)
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	case IVSHMEM_OP_RING:
		if (rd->n_vec == 0)
			st = UDI_STAT_NOT_SUPPORTED;
		else if (len != 4)
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
	}
	if (st == UDI_OK && (!rd->child_bound || rd->child_unbind != NULL))
		st = UDI_STAT_TERMINATED;
	if (st == UDI_OK && rd->q_n == IVSHMEM_QUEUE)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % IVSHMEM_QUEUE] = cb;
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
		udi_strcpy((char *)a[0].attr_value, "ivshmem");
		a[0].attr_length = 8;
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
	gio_event_res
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
	{ CB_GIO_EVENT, META_GIO, UDI_GIO_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
