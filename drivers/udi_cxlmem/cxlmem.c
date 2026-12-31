/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_cxlmem/cxlmem.c -- UDI driver for CXL memory expanders (type 3
 * devices) and for the management mailbox of CXL switches, a udi_gio provider
 * (cxlmem_gio.h). See PROVENANCE.md. One region, strict C90.
 *
 * Both devices describe themselves in PCI Express's extended configuration
 * space. A register locator there names the BAR and offset of the register
 * blocks. The device block has the mailbox, through which nearly everything
 * goes: write a command and its payload, ring the doorbell, wait until the
 * device takes the doorbell back. A memory device also has a component block
 * with its address decoders and error registers.
 *
 * The engine does one thing at a time. Each step names the function that goes
 * on when it is done: run() a trans list, pause(), command() on the mailbox.
 * A second trans list with memory of its own polls for events once a second,
 * because the devices interrupt with MSI and MSI-X only, which UDI 1.01 has
 * no binding for.
 *
 * Capacities and address ranges are counted in blocks of 256 MiB, the
 * granularity of the hardware, so that they fit into 32 bits.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include "../common/gio/gio_events.h"
#include "cxlmem_gio.h"
#include "cxl_reg.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2

#define CB_BUS_BIND	1
#define CB_GIO_EVENT	2
#define CB_GCB		3

#define PAYLOAD_MIN	256
#ifndef PAYLOAD_MAX			/* a test uses less */
#define PAYLOAD_MAX	2048		/* used of what the device offers */
#endif
#define MAX_DECODERS	10
#define MAX_EXT_CAPS	64		/* against a chain that goes round */

#define COMMAND_MS	2000		/* 8.2.8.4.4 */
#define COMMIT_MS	100
#define READY_MS	60000UL
#define POLL_MS		10

/* ---- PIO ---------------------------------------------------------------- */

/* words of the trans memory */
#define M_OFFSET	0	/* in: L_GET, L_PUT, L_PUT16 */
#define M_COUNT		1	/* in: words to move */
#define M_COMMAND	2	/* in: the command register */
#define M_CTRL		3	/* out: mailbox control */
#define M_RETURN	4	/* out: return code, vendor's return code */
#define M_LENGTH	5	/* out: of the answer */
#define M_DATA		8	/* registers, or the payload */
#define M_WORDS		(M_DATA + PAYLOAD_MAX / 4)
#define P_WORDS		(M_DATA + 2)	/* the poll's own */

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define B8	UDI_PIO_8BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, size, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), (size), (reg) }
#define OUT(r, size, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), (size), (reg) }
/* register <- word, word <- low half of the register */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
/* M_COUNT words between M_DATA and the registers from R0 on */
#define MOVE(op)	IMM(R1, M_DATA * 4), LOAD(R2, M_COUNT), \
			{ (op), B4, UDI_PIO_REP_ARGS(UDI_PIO_MEM, R1, 1, R0, 1, R2) }

#define L_GET		1
#define L_PUT		2
#define L_PUT16		3

/* any window: move whole words, or write 16 bits */
static udi_pio_trans_t window_list[] = {
	LABEL(L_GET),
	LOAD(R0, M_OFFSET), MOVE(UDI_PIO_REP_IN_IND),
	ENDI(0),
	LABEL(L_PUT),
	LOAD(R0, M_OFFSET), MOVE(UDI_PIO_REP_OUT_IND),
	ENDI(0),
	LABEL(L_PUT16),
	LOAD(R0, M_OFFSET), LOAD(R1, M_DATA),
	{ UDI_PIO_OUT_IND + R1, B2, R0 },
	ENDI(0)
};

#define L_SEND		1
#define L_CHECK		2
#define L_FETCH		3
#define L_BACKGROUND	4
#define L_CAPABILITY	5

/* results of L_SEND and L_CHECK */
#define SENT_DONE	0
#define SENT_REFUSED	1	/* the doorbell is still set from before */
#define SENT_WAIT	2

static udi_pio_trans_t mailbox_list[] = {
	LABEL(L_SEND),
	IN(R0, B4, MBOX_CTRL), STORE(M_CTRL, R0),
	{ UDI_PIO_AND_IMM + R0, B4, MBOX_DOORBELL },
	{ UDI_PIO_CSKIP + R0, B4, UDI_PIO_Z }, ENDI(SENT_REFUSED),
	/* The length ends at bit 35 and is short: the upper half is 0. */
	LOAD(R0, M_COMMAND), OUT(R0, B8, MBOX_COMMAND),
	IMM(R0, MBOX_PAYLOAD), MOVE(UDI_PIO_REP_OUT_IND),
	{ UDI_PIO_BARRIER, 0, 0 },
	IMM(R0, MBOX_DOORBELL), OUT(R0, B4, MBOX_CTRL),
	LABEL(L_CHECK),
	IN(R0, B4, MBOX_CTRL), STORE(M_CTRL, R0),
	{ UDI_PIO_AND_IMM + R0, B4, MBOX_DOORBELL },
	{ UDI_PIO_CSKIP + R0, B4, UDI_PIO_Z }, ENDI(SENT_WAIT),
	IN(R0, B4, MBOX_STATUS + 4), STORE(M_RETURN, R0),
	IN(R0, B8, MBOX_COMMAND), { UDI_PIO_SHIFT_RIGHT + R0, B8, 16 },
	STORE(M_LENGTH, R0),
	ENDI(SENT_DONE),
	LABEL(L_FETCH),
	IMM(R0, MBOX_PAYLOAD), MOVE(UDI_PIO_REP_IN_IND),
	ENDI(0),
	LABEL(L_BACKGROUND),			/* one access, as it may change */
	IN(R0, B8, MBOX_BACKGROUND), STORE(M_DATA, R0),
	{ UDI_PIO_SHIFT_RIGHT + R0, B8, 32 }, STORE(M_DATA + 1, R0),
	ENDI(0),
	LABEL(L_CAPABILITY),
	IN(R0, B4, MBOX_CAP), STORE(M_DATA, R0),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))
#define ALL_ONES	0xFFFFFFFFUL	/* what a removed device reads as */

/* ---- state -------------------------------------------------------------- */

typedef struct rdata rdata_t;
typedef void next_t(rdata_t *rd, udi_status_t st);

typedef struct {			/* in blocks */
	udi_ubit32_t	base, size, dpa;
	udi_ubit8_t	ig, iw;		/* as the register encodes them */
} decoder_t;

typedef struct {
	udi_boolean_t	found;
	udi_ubit32_t	bar, offset;
} place_t;

/* the register windows */
enum { W_CONFIG, W_CAPS, W_STATUS, W_MEMORY, W_COMPONENT, W_MAILBOX, WINDOWS };

struct rdata {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*gcb, *poll_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_pio_handle_t window[WINDOWS];
	udi_ubit32_t	*mem, *poll_mem;
	udi_mgmt_cb_t	*unbind;
	udi_boolean_t	leaving;

	/* the engine */
	next_t		*next;		/* NULL: idle */
	udi_status_t	st;		/* for it */
	udi_ubit16_t	result;		/* of the trans list */
	udi_boolean_t	ready, pumping;
	int		mapping;	/* the window that map() fills */

	/* a command */
	next_t		*then;
	udi_ubit32_t	opcode;
	udi_timestamp_t	since;		/* also for other waits */
	udi_ubit32_t	answer;		/* its length. rd->payload bytes are read */
	udi_ubit16_t	code;		/* the return code */

	/* the device */
	udi_boolean_t	is_switch;	/* from the class code */
	udi_ubit32_t	cap, hops;	/* the walk through configuration space */
	udi_ubit32_t	locator, locator_end;
	udi_ubit32_t	device_dvsec;	/* 0: none */
	place_t		block[2];	/* component and device registers */
	place_t		status, memory, mailbox;
	udi_ubit32_t	payload;	/* used of the mailbox */
	udi_ubit32_t	device_payload;	/* what the device may fill */
	udi_ubit32_t	serial_lo, serial_hi;
	udi_ubit32_t	total, volatile_part, persistent_part;	/* blocks */
	udi_ubit32_t	lsa;
	udi_ubit8_t	firmware[16];
	udi_ubit32_t	ras, hdm;	/* offsets of these registers, 0: none */
	udi_ubit32_t	mask, correctable_mask;	/* of RAS, as the driver found them */
	udi_boolean_t	unmasked;
	udi_ubit32_t	hdm_caps;

	decoder_t	decoder[MAX_DECODERS];
	udi_ubit32_t	n_decoders, n_committed;
	udi_ubit32_t	n_fixed;	/* of those, not the client's */
	decoder_t	wanted;
	next_t		*unmapped;
	udi_ubit32_t	hdm_control;	/* as the driver found it */
	udi_boolean_t	ranges;		/* the firmware maps without decoders */
	udi_boolean_t	enabled_mem, enabled_hdm;	/* by this driver */

	/* the client */
	gio_children_t	g;
	gio_child_t	child;
	gio_events_t	events;
	udi_ubit32_t	size, done, chunk;	/* of a label transfer */
	udi_ubit32_t	uncorrectable;
	udi_ubit8_t	reply[CXLMEM_ERRORS_SIZE];

	/* polling */
	udi_boolean_t	timer_on, polling;
	udi_boolean_t	stale;		/* something was cleared during a poll */
	udi_ubit32_t	seen_logs;	/* already indicated */
	udi_boolean_t	seen_errors;
	udi_boolean_t	background;	/* a command runs */
};

#define COMPONENT	0		/* rd->block[] */
#define DEVICE		1

#define PAYLOAD(rd)	((udi_ubit8_t *)((rd)->mem + M_DATA))

/* ---- little-endian numbers ---------------------------------------------- */

static udi_ubit32_t
le16(const udi_ubit8_t *b)
{
	return (udi_ubit32_t)b[0] | (udi_ubit32_t)b[1] << 8;
}

static udi_ubit32_t
le32(const udi_ubit8_t *b)
{
	return le16(b) | le16(b + 2) << 16;
}

static void
put32(udi_ubit8_t *b, udi_ubit32_t v)
{
	int i;

	for (i = 0; i < 4; i++, v >>= 8)
		b[i] = (udi_ubit8_t)(v & 0xFF);
}

static void
put64(udi_ubit8_t *b, udi_ubit32_t lo, udi_ubit32_t hi)
{
	put32(b, lo);
	put32(b + 4, hi);
}

/* A number of bytes as blocks. FALSE if it is not a whole number of them. */
static udi_boolean_t
to_blocks(udi_ubit32_t lo, udi_ubit32_t hi, udi_ubit32_t *blocks)
{
	*blocks = hi << 4 | lo >> 28;
	return (lo & 0x0FFFFFFFUL) == 0 && hi >> 28 == 0;
}

static void
put_blocks(udi_ubit8_t *b, udi_ubit32_t blocks)
{
	put64(b, blocks << 28, blocks >> 4);
}

/* A number of blocks from the device. More than 2^31 (512 PiB) make no sense,
 * and without them sums cannot overflow. */
static udi_boolean_t
get_blocks(const udi_ubit8_t *b, udi_ubit32_t *blocks)
{
	*blocks = le32(b);
	return le32(b + 4) == 0 && *blocks >> 31 == 0;
}

/* ---- the engine --------------------------------------------------------- */

static void leave(rdata_t *rd);

/* The step has ended. Callbacks can come before the call that asked for them
 * returns, so a loop runs the next steps and not a recursion. */
static void
wake(rdata_t *rd, udi_status_t st)
{
	next_t *next;

	rd->st = st;
	rd->ready = TRUE;
	if (rd->pumping)
		return;
	rd->pumping = TRUE;
	while (rd->ready) {
		rd->ready = FALSE;
		next = rd->next;
		rd->next = NULL;
		(*next)(rd, rd->st);
	}
	rd->pumping = FALSE;
	if (rd->unbind != NULL)
		leave(rd);
}

static void
arm(rdata_t *rd, next_t *next)
{
	udi_assert(rd->next == NULL);
	rd->next = next;
}

static void
ran(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	rd->result = result;
	wake(rd, st == UDI_OK ? UDI_OK : UDI_STAT_HW_PROBLEM);
}

static void
run(rdata_t *rd, int window, udi_index_t label, next_t *next)
{
	arm(rd, next);
	udi_pio_trans(ran, rd->gcb, rd->window[window], label, NULL, rd->mem);
}

static void
get(rdata_t *rd, int window, udi_ubit32_t offset, udi_ubit32_t words, next_t *next)
{
	rd->mem[M_OFFSET] = offset;
	rd->mem[M_COUNT] = words;
	run(rd, window, L_GET, next);
}

/* The words are in rd->mem[M_DATA] and up. */
static void
put(rdata_t *rd, int window, udi_ubit32_t offset, udi_ubit32_t words, next_t *next)
{
	rd->mem[M_OFFSET] = offset;
	rd->mem[M_COUNT] = words;
	run(rd, window, L_PUT, next);
}

static void
paused(udi_cb_t *gcb)
{
	wake(gcb->context, UDI_OK);
}

static void
pause(rdata_t *rd, udi_ubit32_t ms, next_t *next)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = ms * 1000000UL;
	arm(rd, next);
	udi_timer_start(paused, rd->gcb, t);
}

static udi_boolean_t
expired(rdata_t *rd, udi_ubit32_t ms)
{
	udi_time_t t = udi_time_since(rd->since);

	return t.seconds > ms / 1000 ||
	       (t.seconds == ms / 1000 && t.nanoseconds / 1000000UL >= ms % 1000);
}

static void
mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->window[rd->mapping] = h;
	wake(rd, UDI_OK);
}

static void
map(rdata_t *rd, int window, udi_ubit32_t regset, udi_ubit32_t offset,
    udi_ubit32_t size, next_t *next)
{
	udi_boolean_t mailbox = window == W_MAILBOX;

	rd->mapping = window;
	arm(rd, next);
	udi_pio_map(mapped, rd->gcb, regset, offset, size,
		    mailbox ? mailbox_list : window_list,
		    mailbox ? NELEM(mailbox_list) : NELEM(window_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

/* ---- commands ----------------------------------------------------------- */

static udi_status_t
status_of(udi_ubit32_t code)
{
	switch (code) {
	case RET_SUCCESS:
	case RET_BACKGROUND:
		return UDI_OK;
	case RET_INVALID_INPUT:
	case RET_INVALID_HANDLE:
	case RET_INVALID_ADDRESS:
	case RET_INVALID_LENGTH:
		return UDI_STAT_NOT_UNDERSTOOD;
	case RET_UNSUPPORTED:
	case RET_WRONG_MAILBOX:
		return UDI_STAT_NOT_SUPPORTED;
	case RET_RETRY:
	case RET_BUSY:
		return UDI_STAT_BUSY;
	case RET_POISON_LIMIT:
		return UDI_STAT_RESOURCE_UNAVAIL;
	default:
		return UDI_STAT_HW_PROBLEM;
	}
}

/* PIO moves words as numbers. The payload is a string of bytes. */
static void
words_from_bytes(rdata_t *rd)
{
	udi_ubit32_t i, *w = rd->mem + M_DATA;

	for (i = 0; i < rd->mem[M_COUNT]; i++)
		w[i] = le32((udi_ubit8_t *)(w + i));
}

static void
bytes_from_words(rdata_t *rd)
{
	udi_ubit32_t i, *w = rd->mem + M_DATA;

	for (i = 0; i < rd->mem[M_COUNT]; i++)
		put32((udi_ubit8_t *)(w + i), w[i]);
}

static void
fetched(rdata_t *rd, udi_status_t st)
{
	bytes_from_words(rd);
	(*rd->then)(rd, st);
}

static void check_command(rdata_t *rd, udi_status_t st);

static void
command_ran(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK && rd->mem[M_CTRL] == ALL_ONES)
		st = UDI_STAT_NOT_RESPONDING;
	else if (st == UDI_OK && rd->result == SENT_REFUSED)
		st = UDI_STAT_BUSY;
	else if (st == UDI_OK && rd->result == SENT_WAIT) {
		if (!expired(rd, COMMAND_MS)) {
			pause(rd, POLL_MS, check_command);
			return;
		}
		udi_debug_printf("udi_cxlmem: command %04x timed out\n",
				 (unsigned)rd->opcode);
		st = UDI_STAT_TIMEOUT;
	}
	if (st == UDI_OK) {
		rd->code = (udi_ubit16_t)(rd->mem[M_RETURN] & 0xFFFF);
		st = status_of(rd->code);
		if (rd->code == RET_MEDIA_DISABLED && rd->background)
			st = UDI_STAT_BUSY;
		if (st == UDI_STAT_HW_PROBLEM)
			udi_debug_printf("udi_cxlmem: command %04x failed, code %02x\n",
					 (unsigned)rd->opcode, (unsigned)rd->code);
	}
	if (st == UDI_OK) {
		rd->answer = rd->mem[M_LENGTH] & 0xFFFFF;
		if (rd->answer > rd->device_payload) {
			udi_debug_printf("udi_cxlmem: command %04x: an answer of %u "
					 "bytes\n", (unsigned)rd->opcode,
					 (unsigned)rd->answer);
			st = UDI_STAT_HW_PROBLEM;
		} else if (rd->answer > 0) {
			/* A list can be longer than what the driver reads. */
			rd->mem[M_COUNT] = rd->answer < rd->payload ?
					   (rd->answer + 3) / 4 : rd->payload / 4;
			run(rd, W_MAILBOX, L_FETCH, fetched);
			return;
		}
	}
	(*rd->then)(rd, st);
}

static void
check_command(rdata_t *rd, udi_status_t st)
{
	(void)st;
	run(rd, W_MAILBOX, L_CHECK, command_ran);
}

/* Give the device a command with the first len bytes of the payload. If it
 * succeeds, rd->answer bytes are there afterwards, or the first rd->payload of
 * them. */
static void
command(rdata_t *rd, udi_ubit32_t opcode, udi_ubit32_t len, next_t *then)
{
	udi_ubit32_t i;

	for (i = len; i % 4 != 0; i++)
		PAYLOAD(rd)[i] = 0;
	rd->mem[M_COUNT] = i / 4;
	words_from_bytes(rd);
	rd->mem[M_COMMAND] = opcode | len << 16;
	rd->opcode = opcode;
	rd->then = then;
	rd->answer = 0;
	rd->since = udi_time_current();
	run(rd, W_MAILBOX, L_SEND, command_ran);
}

/* The device's answer has less than it must have. */
static udi_boolean_t
is_short(rdata_t *rd, udi_ubit32_t len)
{
	if (rd->answer >= len)
		return FALSE;
	udi_debug_printf("udi_cxlmem: command %04x: only %u bytes\n",
			 (unsigned)rd->opcode, (unsigned)rd->answer);
	return TRUE;
}

/* ---- requests ----------------------------------------------------------- */

gio_children_t *
gio_children_of(void *rdata)
{
	return &((rdata_t *)rdata)->g;
}

gio_events_t *
gio_events_of(void *rdata)
{
	return &((rdata_t *)rdata)->events;
}

static void
finish(rdata_t *rd, udi_status_t st)
{
	gio_children_done(&rd->g, st);
	gio_events_settle(rd);
}

/* The bytes are in rd's memory, which nothing touches until the client has
 * them: the next request waits for this one. */
static void
reply(rdata_t *rd, const udi_ubit8_t *bytes, udi_ubit32_t size)
{
	gio_events_reply(rd, bytes, size, rd->path);
}

static udi_ubit32_t
buffer_size(rdata_t *rd)
{
	udi_buf_t *buf = rd->g.req->data_buf;

	return buf != NULL ? (udi_ubit32_t)buf->buf_size : 0;
}

/* For commands that only succeed or fail. */
static void
command_done(rdata_t *rd, udi_status_t st)
{
	finish(rd, st);
}

/* labels */

static void
label_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((gio_child_chan_t *)gcb->context)->rdata;

	rd->g.req->data_buf = buf;
	wake(rd, UDI_OK);
}

static void labels(rdata_t *rd);

static void
label_moved(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		finish(rd, st);
		return;
	}
	rd->done += rd->chunk;
	if (rd->events.unbind != NULL)
		finish(rd, UDI_STAT_TERMINATED);
	else if (rd->done == rd->size)
		finish(rd, UDI_OK);
	else
		labels(rd);
}

static void
got_label(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK && rd->answer != rd->chunk) {
		udi_debug_printf("udi_cxlmem: %u bytes of labels instead of %u\n",
				 (unsigned)rd->answer, (unsigned)rd->chunk);
		st = UDI_STAT_HW_PROBLEM;
	}
	if (st != UDI_OK) {
		finish(rd, st);
		return;
	}
	arm(rd, label_moved);
	udi_buf_write(label_copied, UDI_GCB(rd->g.req), PAYLOAD(rd), rd->chunk,
		      rd->g.req->data_buf, rd->done, rd->chunk, rd->path);
}

/* The next part of a READ or WRITE. */
static void
labels(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->g.req;
	udi_ubit32_t at = ((udi_gio_rw_params_t *)cb->tr_params)->offset_lo + rd->done;
	udi_boolean_t write = cb->op == UDI_GIO_OP_WRITE;
	udi_ubit32_t room = write ? rd->payload - 8 : rd->payload;

	rd->chunk = rd->size - rd->done;
	if (rd->chunk > room)
		rd->chunk = room;
	put32(PAYLOAD(rd), at);
	put32(PAYLOAD(rd) + 4, write ? 0 : rd->chunk);
	if (write) {
		udi_buf_read(cb->data_buf, rd->done, rd->chunk, PAYLOAD(rd) + 8);
		command(rd, CMD_SET_LSA, 8 + rd->chunk, label_moved);
	} else {
		command(rd, CMD_GET_LSA, 8, got_label);
	}
}

/* information */

static void
got_status(rdata_t *rd, udi_status_t st)
{
	udi_ubit8_t *b = rd->reply;
	udi_ubit32_t status = rd->is_switch ? 0 : rd->mem[M_DATA];

	if (st == UDI_OK && status == ALL_ONES)
		st = UDI_STAT_NOT_RESPONDING;
	if (st != UDI_OK) {
		finish(rd, st);
		return;
	}
	put64(b + CXLMEM_INFO_SERIAL, rd->serial_lo, rd->serial_hi);
	put_blocks(b + CXLMEM_INFO_TOTAL, rd->total);
	put_blocks(b + CXLMEM_INFO_VOLATILE, rd->volatile_part);
	put_blocks(b + CXLMEM_INFO_PERSISTENT, rd->persistent_part);
	put32(b + CXLMEM_INFO_LSA, rd->lsa);
	put32(b + CXLMEM_INFO_PAYLOAD, rd->payload);
	put32(b + CXLMEM_INFO_STATUS, status);
	put32(b + CXLMEM_INFO_DECODERS, rd->n_decoders);
	put32(b + CXLMEM_INFO_COMMITTED, rd->n_committed);
	udi_memcpy(b + CXLMEM_INFO_FIRMWARE, rd->firmware, sizeof rd->firmware);
	reply(rd, b, CXLMEM_INFO_SIZE);
}

/* An answer that goes to the client as it is */
static void
got_answer(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t size = buffer_size(rd);

	if (st == UDI_OK && is_short(rd, size))
		st = UDI_STAT_HW_PROBLEM;
	if (st != UDI_OK)
		finish(rd, st);
	else
		reply(rd, PAYLOAD(rd), size);
}

static void
got_port(rdata_t *rd, udi_status_t st)
{
	udi_ubit8_t *b = PAYLOAD(rd);
	udi_gio_rw_params_t *params = rd->g.req->tr_params;

	if (st == UDI_OK && (is_short(rd, 4 + CXLMEM_PORT_SIZE) || b[0] != 1 ||
			     b[4] != params->offset_lo))
		st = UDI_STAT_HW_PROBLEM;
	if (st != UDI_OK)
		finish(rd, st);
	else
		reply(rd, b + 4, CXLMEM_PORT_SIZE);
}

/* A list with a header of 32 bytes: count is the place of the number of
 * records there and more the flag that says that there are others. */
static void
reply_list(rdata_t *rd, udi_status_t st, udi_ubit32_t count, udi_ubit32_t record,
	   udi_ubit8_t more)
{
	udi_ubit8_t *b = PAYLOAD(rd);
	udi_ubit32_t n, room = buffer_size(rd);

	if (room > rd->payload)
		room = rd->payload;
	room = (room - 32) / record;
	if (st == UDI_OK) {
		if (is_short(rd, 32) || is_short(rd, 32 + le16(b + count) * record))
			st = UDI_STAT_HW_PROBLEM;
	}
	if (st != UDI_OK) {
		finish(rd, st);
		return;
	}
	n = le16(b + count);
	if (n > room) {
		n = room;
		b[count] = (udi_ubit8_t)(n & 0xFF);
		b[count + 1] = (udi_ubit8_t)(n >> 8);
		b[0] |= more;
	}
	reply(rd, b, 32 + n * record);
}

static void
got_events(rdata_t *rd, udi_status_t st)
{
	reply_list(rd, st, CXLMEM_EVENTS_COUNT, CXLMEM_EVENT_SIZE, 2);
}

static void
got_poison(rdata_t *rd, udi_status_t st)
{
	reply_list(rd, st, CXLMEM_POISON_COUNT, CXLMEM_POISON_SIZE, 1);
}

static void
events_cleared(rdata_t *rd, udi_status_t st)
{
	/* If the log has more, the next poll tells the client again. */
	if (st == UDI_OK)
		rd->seen_logs = 0;
	rd->stale = TRUE;
	finish(rd, st);
}

static void
sanitizing(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK && rd->code == RET_BACKGROUND)
		rd->background = TRUE;
	else if (st == UDI_OK)
		gio_events_send(&rd->events, CXLMEM_EVENT_BACKGROUND);
	finish(rd, st);
}

static void
got_background(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t lo = rd->mem[M_DATA], hi = rd->mem[M_DATA + 1];

	if (st == UDI_OK && lo == ALL_ONES && hi == ALL_ONES)
		st = UDI_STAT_NOT_RESPONDING;
	if (st != UDI_OK) {
		finish(rd, st);
		return;
	}
	put64(rd->reply, (lo & 0xFFFF) | BACKGROUND_PERCENT(lo) << 16, hi);
	reply(rd, rd->reply, CXLMEM_BACKGROUND_SIZE);
}

/* the error registers */

static void
errors_cleared(rdata_t *rd, udi_status_t st)
{
	rd->seen_errors = FALSE;
	rd->stale = TRUE;
	if (st != UDI_OK)
		finish(rd, st);
	else
		reply(rd, rd->reply, CXLMEM_ERRORS_SIZE);
}

static void
clear_uncorrectable(rdata_t *rd, udi_status_t st)
{
	rd->mem[M_DATA] = rd->uncorrectable;
	if (st == UDI_OK && rd->uncorrectable != 0)
		put(rd, W_COMPONENT, rd->ras + RAS_UNCORRECTABLE, 1, errors_cleared);
	else
		errors_cleared(rd, st);
}

static void
got_errors(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t *w = rd->mem + M_DATA, i;
	udi_ubit32_t all = w[RAS_UNCORRECTABLE / 4], corrected = w[RAS_CORRECTABLE / 4];
	udi_ubit32_t control = w[RAS_CONTROL / 4], first = RAS_FIRST(control);

	if (st == UDI_OK && control == ALL_ONES)
		st = UDI_STAT_NOT_RESPONDING;
	if (st != UDI_OK) {
		finish(rd, st);
		return;
	}
	if (first > 31 || !(all >> first & 1))
		first = 63;
	/* Clearing the first alone makes the device show the next one's log. */
	rd->uncorrectable = first == 63 ? all : 1UL << first;
	put32(rd->reply + CXLMEM_ERRORS_FATAL, all);
	put32(rd->reply + CXLMEM_ERRORS_CORRECTED, corrected);
	put32(rd->reply + CXLMEM_ERRORS_FIRST, first);
	for (i = 0; i < 16; i++)
		put32(rd->reply + CXLMEM_ERRORS_LOG + 4 * i, w[RAS_HEADER / 4 + i]);
	w[0] = corrected;
	if (corrected != 0)
		put(rd, W_COMPONENT, rd->ras + RAS_CORRECTABLE, 1, clear_uncorrectable);
	else
		clear_uncorrectable(rd, UDI_OK);
}

/* ---- decoders ----------------------------------------------------------- */

#define DECODER(rd, n)	((rd)->hdm + HDM_DECODER(n))

/* The number of ways: 1, 2, 4, 8, 16, or 3, 6, 12 from 8 on. 0: reserved. */
static udi_ubit32_t
ways_of(udi_ubit32_t iw)
{
	return iw <= 4 ? 1UL << iw : iw >= 8 && iw <= 10 ? 3UL << (iw - 8) : 0;
}

/* The first host and device addresses behind the decoders in use. */
static udi_ubit32_t
base_end(rdata_t *rd)
{
	decoder_t *d = rd->decoder + rd->n_committed - 1;

	return rd->n_committed == 0 ? 0 : d->base + d->size;
}

static udi_ubit32_t
dpa_end(rdata_t *rd)
{
	decoder_t *d = rd->decoder + rd->n_committed - 1;

	return rd->n_committed == 0 ? 0 : d->dpa + d->size / ways_of(d->iw);
}

static void
unmap_done(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK)
		rd->n_committed--;
	(*rd->unmapped)(rd, st);
}

static void
unmap_skip(rdata_t *rd, udi_status_t st)
{
	rd->mem[M_DATA] = rd->mem[M_DATA + 1] = 0;
	if (st == UDI_OK)
		put(rd, W_COMPONENT, DECODER(rd, rd->n_committed - 1) + HDM_SKIP, 2,
		    unmap_done);
	else
		unmap_done(rd, st);
}

static void read_released(rdata_t *rd, udi_status_t st);

static void
released(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK && (rd->mem[M_DATA] & HDM_COMMITTED)) {
		if (!expired(rd, COMMIT_MS)) {
			pause(rd, POLL_MS, read_released);
			return;
		}
		udi_debug_printf("udi_cxlmem: decoder %u does not let go\n",
				 (unsigned)(rd->n_committed - 1));
		st = UDI_STAT_HW_PROBLEM;
	}
	if (st != UDI_OK) {
		unmap_done(rd, st);
		return;
	}
	udi_memset(rd->mem + M_DATA, 0, 16);
	put(rd, W_COMPONENT, DECODER(rd, rd->n_committed - 1) + HDM_BASE, 4, unmap_skip);
}

static void
read_released(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK)
		get(rd, W_COMPONENT, DECODER(rd, rd->n_committed - 1) + HDM_CTRL, 1,
		    released);
	else
		unmap_done(rd, st);
}

/* Release the last decoder in use. */
static void
unmap(rdata_t *rd, next_t *next)
{
	rd->unmapped = next;
	rd->since = udi_time_current();
	rd->mem[M_DATA] = HDM_HOST_ONLY;
	put(rd, W_COMPONENT, DECODER(rd, rd->n_committed - 1) + HDM_CTRL, 1,
	    read_released);
}

static void
commit_undone(rdata_t *rd, udi_status_t st)
{
	(void)st;
	finish(rd, UDI_STAT_HW_PROBLEM);
}

/* The new decoder may or may not be on. Make sure that it is off. */
static void
withdraw(rdata_t *rd)
{
	rd->mem[M_DATA] = HDM_HOST_ONLY;
	put(rd, W_COMPONENT, DECODER(rd, rd->n_committed) + HDM_CTRL, 1, commit_undone);
}

static void read_committed(rdata_t *rd, udi_status_t st);

static void
committed(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t ctrl = rd->mem[M_DATA], n = rd->n_committed;

	if (st == UDI_OK && ctrl != ALL_ONES && (ctrl & HDM_COMMITTED) &&
	    !(ctrl & HDM_ERROR)) {
		rd->decoder[n] = rd->wanted;
		rd->n_committed++;
		finish(rd, UDI_OK);
		return;
	}
	if (st == UDI_OK && ctrl != ALL_ONES && !(ctrl & HDM_ERROR) &&
	    !expired(rd, COMMIT_MS)) {
		pause(rd, POLL_MS, read_committed);
		return;
	}
	udi_debug_printf("udi_cxlmem: decoder %u refused, control %08x\n", (unsigned)n,
			 (unsigned)ctrl);
	withdraw(rd);
}

static void
read_committed(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK)
		get(rd, W_COMPONENT, DECODER(rd, rd->n_committed) + HDM_CTRL, 1,
		    committed);
	else
		withdraw(rd);
}

static void
commit(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		finish(rd, st);
		return;
	}
	rd->since = udi_time_current();
	rd->mem[M_DATA] = rd->wanted.ig | (udi_ubit32_t)rd->wanted.iw << 4 |
			  HDM_COMMIT | HDM_HOST_ONLY;
	put(rd, W_COMPONENT, DECODER(rd, rd->n_committed) + HDM_CTRL, 1, read_committed);
}

static void
set_skip(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t skip = rd->wanted.dpa - dpa_end(rd);

	if (st != UDI_OK) {
		finish(rd, st);
		return;
	}
	rd->mem[M_DATA] = skip << 28;
	rd->mem[M_DATA + 1] = skip >> 4;
	put(rd, W_COMPONENT, DECODER(rd, rd->n_committed) + HDM_SKIP, 2, commit);
}

static void
set_range(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t *w = rd->mem + M_DATA;

	if (st != UDI_OK) {
		finish(rd, st);
		return;
	}
	w[0] = rd->wanted.base << 28;
	w[1] = rd->wanted.base >> 4;
	w[2] = rd->wanted.size << 28;
	w[3] = rd->wanted.size >> 4;
	put(rd, W_COMPONENT, DECODER(rd, rd->n_committed) + HDM_BASE, 4, set_skip);
}

static void
got_device_ctrl(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t *w = rd->mem + M_DATA;	/* DEVICE_CTRL to DEVICE_LOCK */

	if (st == UDI_OK && !(w[0] & CTRL_MEM_ENABLE)) {
		if (w[(DEVICE_LOCK - DEVICE_CTRL) / 4] & LOCK_CONFIG) {
			udi_debug_printf("udi_cxlmem: CXL.mem is locked off\n");
			finish(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		rd->enabled_mem = TRUE;
		w[0] = (w[0] | CTRL_MEM_ENABLE) & 0xFFFF;
		/* 16 bits: the status above it is cleared by writing ones */
		rd->mem[M_OFFSET] = rd->device_dvsec + DEVICE_CTRL;
		run(rd, W_CONFIG, L_PUT16, set_range);
		return;
	}
	set_range(rd, st);
}

static void
enable_mem(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK)
		get(rd, W_CONFIG, rd->device_dvsec + DEVICE_CTRL, 3, got_device_ctrl);
	else
		finish(rd, st);
}

/* The decoders come first: with CXL.mem on and decoders off the device answers
 * for the ranges in its DVSEC, whatever they are. */
static void
enable_hdm(rdata_t *rd)
{
	if (rd->hdm_control & HDM_ENABLE) {
		enable_mem(rd, UDI_OK);
		return;
	}
	rd->enabled_hdm = TRUE;
	rd->mem[M_DATA] = rd->hdm_control | HDM_ENABLE;
	put(rd, W_COMPONENT, rd->hdm + HDM_CONTROL, 1, enable_mem);
}

static udi_status_t
want(rdata_t *rd, const udi_ubit8_t *b)
{
	decoder_t *w = &rd->wanted;
	udi_ubit32_t ways = le32(b + CXLMEM_MAP_WAYS), bits, share, unit;

	unit = le32(b + CXLMEM_MAP_GRANULARITY);
	for (w->iw = 0; w->iw < 3 && 1UL << w->iw != ways; w->iw++)
		;
	for (w->ig = 0; w->ig < 6 && 256UL << w->ig != unit; w->ig++)
		;
	if (1UL << w->iw != ways || (ways > 1 && 256UL << w->ig != unit))
		return UDI_STAT_NOT_UNDERSTOOD;
	if (ways == 1)
		w->ig = 0;
	/* the address bits that choose between the devices, from 8 on */
	bits = (ways - 1) << w->ig;
	if (bits >> 7 != 0 || ((bits & 0x0F) && !(rd->hdm_caps & HDM_INTERLEAVE_LOW)) ||
	    ((bits & 0x70) && !(rd->hdm_caps & HDM_INTERLEAVE_HIGH)))
		return UDI_STAT_NOT_UNDERSTOOD;
	if (!to_blocks(le32(b + CXLMEM_MAP_BASE), le32(b + CXLMEM_MAP_BASE + 4), &w->base) ||
	    !to_blocks(le32(b + CXLMEM_MAP_BYTES), le32(b + CXLMEM_MAP_BYTES + 4),
		       &w->size) ||
	    !to_blocks(le32(b + CXLMEM_MAP_DPA), le32(b + CXLMEM_MAP_DPA + 4), &w->dpa))
		return UDI_STAT_NOT_UNDERSTOOD;
	share = w->size / ways;
	if (w->size == 0 || w->size % ways != 0 || w->base + w->size < w->base ||
	    w->base < base_end(rd) || w->dpa < dpa_end(rd) || w->dpa > rd->total ||
	    share > rd->total - w->dpa ||
	    (w->dpa < rd->volatile_part && share > rd->volatile_part - w->dpa))
		return UDI_STAT_NOT_UNDERSTOOD;
	return rd->n_committed < rd->n_decoders ? UDI_OK : UDI_STAT_RESOURCE_UNAVAIL;
}

static void
reply_decoder(rdata_t *rd, udi_ubit32_t n)
{
	udi_ubit8_t *b = rd->reply;
	decoder_t *d = rd->decoder + n;

	udi_memset(b, 0, CXLMEM_MAP_SIZE);
	if (n < rd->n_committed) {
		put_blocks(b + CXLMEM_MAP_BASE, d->base);
		put_blocks(b + CXLMEM_MAP_BYTES, d->size);
		put_blocks(b + CXLMEM_MAP_DPA, d->dpa);
		put32(b + CXLMEM_MAP_WAYS, ways_of(d->iw));
		put32(b + CXLMEM_MAP_GRANULARITY, 256UL << d->ig);
	}
	reply(rd, b, CXLMEM_MAP_SIZE);
}

/* ---- the client leaves -------------------------------------------------- */

static void
hdm_disabled(rdata_t *rd, udi_status_t st)
{
	(void)st;
	rd->enabled_mem = rd->enabled_hdm = FALSE;
	gio_events_stopped(rd);
}

/* In the reverse order. The decoders stay on if CXL.mem does. */
static void
mem_disabled(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK)
		rd->hdm_control |= HDM_ENABLE;
	if (st != UDI_OK || !rd->enabled_hdm) {
		hdm_disabled(rd, st);
		return;
	}
	rd->mem[M_DATA] = rd->hdm_control;
	put(rd, W_COMPONENT, rd->hdm + HDM_CONTROL, 1, hdm_disabled);
}

static void
disable_mem(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t *w = rd->mem + M_DATA;

	if (st != UDI_OK || w[0] == ALL_ONES) {
		mem_disabled(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	w[0] &= 0xFFFF & ~(udi_ubit32_t)CTRL_MEM_ENABLE;
	rd->mem[M_OFFSET] = rd->device_dvsec + DEVICE_CTRL;
	run(rd, W_CONFIG, L_PUT16, mem_disabled);
}

static void
quiet(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK && rd->n_committed > rd->n_fixed) {
		unmap(rd, quiet);
		return;
	}
	/* The next client has not heard of what is pending. */
	rd->seen_logs = 0;
	rd->seen_errors = FALSE;
	rd->stale = TRUE;
	if (rd->n_committed > rd->n_fixed) {
		/* It still answers for the range: leave everything on. */
		rd->n_fixed = rd->n_committed;
		rd->hdm_control |= HDM_ENABLE;
		rd->enabled_mem = rd->enabled_hdm = FALSE;
	}
	if (rd->enabled_mem)
		get(rd, W_CONFIG, rd->device_dvsec + DEVICE_CTRL, 1, disable_mem);
	else
		mem_disabled(rd, UDI_OK);
}

void
gio_events_quiet(void *rdata)
{
	quiet(rdata, UDI_OK);
}

/* ---- a request from the queue ------------------------------------------- */

static void
memory_request(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->g.req;
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t at = params->offset_lo, at_hi = params->offset_hi;
	udi_ubit32_t size = buffer_size(rd), lines, i;
	udi_ubit8_t *b = PAYLOAD(rd);
	udi_boolean_t is_line = at % CXLMEM_LINE == 0 && at_hi >> 28 == 0 &&
				(at_hi << 4 | at >> 28) < rd->total;
	udi_status_t st = UDI_STAT_NOT_UNDERSTOOD;

	switch (cb->op) {
	case UDI_GIO_OP_READ:
	case UDI_GIO_OP_WRITE:
		if (at_hi != 0 || at > rd->lsa || size > rd->lsa - at)
			break;
		if (size == 0) {
			st = UDI_OK;
			break;
		}
		rd->size = size;
		rd->done = 0;
		labels(rd);
		return;
	case CXLMEM_OP_EVENTS:
		if (at_hi != 0 || at > 3 || size < CXLMEM_EVENTS_HEADER + CXLMEM_EVENT_SIZE)
			break;
		b[0] = (udi_ubit8_t)at;
		command(rd, CMD_GET_EVENTS, 1, got_events);
		return;
	case CXLMEM_OP_EVENTS_CLEAR:
		if (at_hi != 0 || at > 3 || size == 0 || size % 2 != 0 ||
		    size / 2 > 255 || size > rd->payload - 6)
			break;
		udi_memset(b, 0, 6);
		b[0] = (udi_ubit8_t)at;
		b[2] = (udi_ubit8_t)(size / 2);
		udi_buf_read(cb->data_buf, 0, size, b + 6);
		command(rd, CMD_CLEAR_EVENTS, 6 + size, events_cleared);
		return;
	case CXLMEM_OP_ERRORS:
		if (size != CXLMEM_ERRORS_SIZE)
			break;
		if (rd->ras == 0) {
			st = UDI_STAT_NOT_SUPPORTED;
			break;
		}
		get(rd, W_COMPONENT, rd->ras, RAS_SIZE / 4, got_errors);
		return;
	case CXLMEM_OP_TIME_GET:
		if (size != CXLMEM_TIME_SIZE)
			break;
		command(rd, CMD_GET_TIME, 0, got_answer);
		return;
	case CXLMEM_OP_TIME_SET:
		if (size != CXLMEM_TIME_SIZE)
			break;
		udi_buf_read(cb->data_buf, 0, CXLMEM_TIME_SIZE, b);
		command(rd, CMD_SET_TIME, CXLMEM_TIME_SIZE, command_done);
		return;
	case CXLMEM_OP_POISON_LIST:
		if (!is_line || size < CXLMEM_POISON_HEADER + CXLMEM_POISON_SIZE)
			break;
		/* the lines up to the end of the memory: total * 2^22 - lines */
		lines = at_hi << 26 | at >> 6;
		put64(b, at, at_hi);
		put64(b + 8, (rd->total << 22) - lines,
		      (rd->total >> 10) - (at_hi >> 6) - (rd->total << 22 < lines));
		command(rd, CMD_POISON_LIST, 16, got_poison);
		return;
	case CXLMEM_OP_POISON_INJECT:
		if (!is_line || size != 0)
			break;
		put64(b, at, at_hi);
		command(rd, CMD_POISON_INJECT, 8, command_done);
		return;
	case CXLMEM_OP_POISON_CLEAR:
		if (!is_line || size != CXLMEM_LINE)
			break;
		put64(b, at, at_hi);
		udi_buf_read(cb->data_buf, 0, CXLMEM_LINE, b + 8);
		command(rd, CMD_POISON_CLEAR, 8 + CXLMEM_LINE, command_done);
		return;
	case CXLMEM_OP_SANITIZE:
		if (size != 0)
			break;
		if (rd->n_committed != 0 || rd->ranges) {
			st = UDI_STAT_INVALID_STATE;
			break;
		}
		if (rd->background) {
			st = UDI_STAT_BUSY;
			break;
		}
		command(rd, CMD_SANITIZE, 0, sanitizing);
		return;
	case CXLMEM_OP_BACKGROUND:
		if (size != CXLMEM_BACKGROUND_SIZE)
			break;
		run(rd, W_MAILBOX, L_BACKGROUND, got_background);
		return;
	case CXLMEM_OP_MAP:
		if (size != CXLMEM_MAP_SIZE)
			break;
		if (rd->n_decoders == 0) {
			st = UDI_STAT_NOT_SUPPORTED;
			break;
		}
		if (rd->background) {
			st = UDI_STAT_BUSY;
			break;
		}
		if (rd->ranges) {
			st = UDI_STAT_INVALID_STATE;
			break;
		}
		udi_buf_read(cb->data_buf, 0, size, rd->reply);
		st = want(rd, rd->reply);
		if (st != UDI_OK)
			break;
		enable_hdm(rd);
		return;
	case CXLMEM_OP_UNMAP:
		if (size != 0)
			break;
		if (rd->n_committed == rd->n_fixed) {
			st = UDI_STAT_INVALID_STATE;
			break;
		}
		unmap(rd, command_done);
		return;
	case CXLMEM_OP_DECODER:
		i = at;
		if (at_hi != 0 || i >= rd->n_decoders || size != CXLMEM_MAP_SIZE)
			break;
		reply_decoder(rd, i);
		return;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
		break;
	}
	finish(rd, st);
}

static void
switch_request(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->g.req;
	udi_gio_rw_params_t *params = cb->tr_params;

	switch (cb->op) {
	case CXLMEM_OP_SWITCH:
		if (buffer_size(rd) != CXLMEM_SWITCH_SIZE)
			break;
		command(rd, CMD_SWITCH, 0, got_answer);
		return;
	case CXLMEM_OP_PORT:
		if (buffer_size(rd) != CXLMEM_PORT_SIZE || params->offset_hi != 0 ||
		    params->offset_lo > 255)
			break;
		PAYLOAD(rd)[0] = 1;		/* one port, this one */
		PAYLOAD(rd)[1] = (udi_ubit8_t)params->offset_lo;
		command(rd, CMD_PORTS, 2, got_port);
		return;
	default:
		finish(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	finish(rd, UDI_STAT_NOT_UNDERSTOOD);
}

void
gio_children_start(void *rdata)
{
	rdata_t *rd = rdata;

	if (gio_events_refuse(&rd->events, &rd->g))
		return;
	if (rd->g.req->op != CXLMEM_OP_INFO) {
		if (rd->is_switch)
			switch_request(rd);
		else
			memory_request(rd);
	} else if (buffer_size(rd) != CXLMEM_INFO_SIZE) {
		finish(rd, UDI_STAT_NOT_UNDERSTOOD);
	} else if (rd->is_switch) {
		got_status(rd, UDI_OK);
	} else {
		get(rd, W_MEMORY, 0, 1, got_status);
	}
}

/* ---- polling ------------------------------------------------------------ */

static void start_timer(rdata_t *rd);

static void
poll_done(rdata_t *rd)
{
	rd->polling = FALSE;
	if (rd->stale) {
		rd->seen_logs = 0;
		rd->seen_errors = FALSE;
	}
	if (rd->unbind != NULL)
		leave(rd);
	else
		start_timer(rd);
}

static void
polled_background(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t lo = rd->poll_mem[M_DATA];

	(void)buf;
	(void)result;
	if (st == UDI_OK && lo != ALL_ONES && BACKGROUND_PERCENT(lo) >= 100) {
		rd->background = FALSE;
		gio_events_send(&rd->events, CXLMEM_EVENT_BACKGROUND);
	}
	poll_done(rd);
}

static void
poll_background(rdata_t *rd)
{
	if (rd->background)
		udi_pio_trans(polled_background, rd->poll_gcb, rd->window[W_MAILBOX],
			      L_BACKGROUND, NULL, rd->poll_mem);
	else
		poll_done(rd);
}

static void
polled_errors(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t *w = rd->poll_mem + M_DATA;
	udi_boolean_t errors = st == UDI_OK && w[0] != ALL_ONES && (w[0] | w[1]) != 0;

	(void)buf;
	(void)result;
	if (errors && !rd->seen_errors)
		gio_events_send(&rd->events, CXLMEM_EVENT_ERROR);
	rd->seen_errors = errors;
	poll_background(rd);
}

static void
polled_correctable(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)result;
	if (st != UDI_OK) {
		polled_errors(gcb, buf, st, 0);
		return;
	}
	rd->poll_mem[M_DATA + 1] = rd->poll_mem[M_DATA];
	rd->poll_mem[M_OFFSET] = rd->ras + RAS_UNCORRECTABLE;
	udi_pio_trans(polled_errors, gcb, rd->window[W_COMPONENT], L_GET, NULL,
		      rd->poll_mem);
}

static void
polled_logs(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t logs = rd->poll_mem[M_DATA];

	(void)buf;
	(void)result;
	if (st != UDI_OK || logs == ALL_ONES)
		logs = 0;
	logs &= 0xF;
	if (logs & ~rd->seen_logs)
		gio_events_send(&rd->events, CXLMEM_EVENT_LOG);
	rd->seen_logs = logs;
	if (rd->ras == 0) {
		poll_background(rd);
		return;
	}
	rd->poll_mem[M_OFFSET] = rd->ras + RAS_CORRECTABLE;
	udi_pio_trans(polled_correctable, gcb, rd->window[W_COMPONENT], L_GET, NULL,
		      rd->poll_mem);
}

static void
tick(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	if (!rd->child.bound) {
		start_timer(rd);
		return;
	}
	rd->polling = TRUE;
	rd->stale = FALSE;
	rd->poll_mem[M_OFFSET] = 0;
	rd->poll_mem[M_COUNT] = 1;
	udi_pio_trans(polled_logs, gcb, rd->window[W_STATUS], L_GET, NULL, rd->poll_mem);
}

static void
start_timer(rdata_t *rd)
{
	udi_time_t t;

	t.seconds = 1;
	t.nanoseconds = 0;
	rd->timer_on = TRUE;
	udi_timer_start(tick, rd->poll_gcb, t);
}

/* ---- bind, in this order, but for a few that come first ----------------- */

static next_t found_background, got_header, got_locator, caps_mapped, got_caps,
	      mailbox_mapped, read_status, identified_memory, identified_switch, read_component,
	      got_component, read_decoder;

static void
bound(rdata_t *rd, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

/* The last steps for a memory device. An error that is masked may leave no
 * trace in the registers that ERRORS and the poll read. */
static void
unmasked(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK)
		udi_debug_printf("udi_cxlmem: errors stay masked\n");
	/* A previous driver may have left a command running. */
	run(rd, W_MAILBOX, L_BACKGROUND, found_background);
}

static void
unmask_correctable(rdata_t *rd, udi_status_t st)
{
	rd->mem[M_DATA] = rd->correctable_mask & ~(udi_ubit32_t)RAS_CORRECTABLE_ALL;
	if (st == UDI_OK)
		put(rd, W_COMPONENT, rd->ras + RAS_CORRECTABLE_MASK, 1, unmasked);
	else
		unmasked(rd, st);
}

static void
got_masks(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t *w = rd->mem + M_DATA;

	if (st != UDI_OK || w[0] == ALL_ONES) {
		unmasked(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	rd->mask = w[0];
	rd->correctable_mask = w[(RAS_CORRECTABLE_MASK - RAS_MASK) / 4];
	rd->unmasked = TRUE;
	w[0] &= ~RAS_MASK_ALL;
	put(rd, W_COMPONENT, rd->ras + RAS_MASK, 1, unmask_correctable);
}

/* The management agent unbinds next, which releases everything. */
static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_debug_printf("udi_cxlmem: bind failed: %s\n", why);
	bound(rd, st == UDI_OK ? UDI_STAT_CANNOT_BIND : st);
}

/* CXL.mem on and decoders off: the memory is where the firmware's range
 * registers in the DVSEC say. Decoders would take it away from there. */
static void
got_enables(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t ctrl = rd->mem[M_DATA];

	if (st != UDI_OK || ctrl == ALL_ONES) {
		bind_fail(rd, "device control", st);
		return;
	}
	if ((ctrl & CTRL_MEM_ENABLE) && !(rd->hdm_control & HDM_ENABLE)) {
		udi_debug_printf("udi_cxlmem: mapped by range registers already\n");
		rd->ranges = TRUE;
	}
	if (rd->ras != 0)
		get(rd, W_COMPONENT, rd->ras + RAS_MASK, 4, got_masks);
	else
		unmasked(rd, UDI_OK);
}

static void
memory_ready(rdata_t *rd)
{
	get(rd, W_CONFIG, rd->device_dvsec + DEVICE_CTRL, 1, got_enables);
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
	for (i = 0; i < WINDOWS; i++)
		rd->window[i] = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

/* The capability at rd->cap */
static void
read_header(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK)
		get(rd, W_CONFIG, rd->cap, 4, got_header);
	else
		bind_fail(rd, "configuration space", st);
}

static void
got_class(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t class_code = rd->mem[M_DATA] >> 8;

	if (st == UDI_OK && class_code != CLASS_MEMORY && class_code != CLASS_SWITCH) {
		udi_debug_printf("udi_cxlmem: class %06x\n", (unsigned)class_code);
		bind_fail(rd, "neither a memory device nor a mailbox",
			  UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->is_switch = class_code == CLASS_SWITCH;
	rd->cap = EXT_CAPS;
	read_header(rd, st);
}

static void
config_mapped(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK)
		get(rd, W_CONFIG, CLASS_CODE, 1, got_class);
	else
		bind_fail(rd, "configuration space", st);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	if (rd->mem == NULL) {
		rd->mem = mem;
		udi_mem_alloc(got_mem, gcb, P_WORDS * 4, UDI_MEM_MOVABLE);
		return;
	}
	rd->poll_mem = mem;
	map(rd, W_CONFIG, UDI_PCI_CONFIG_SPACE, 0, 4096, config_mapped);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_mem_alloc(got_mem, gcb, M_WORDS * 4, UDI_MEM_MOVABLE);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->gcb == NULL) {
		rd->gcb = new_cb;
		udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	rd->poll_gcb = new_cb;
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

/* The next register block in the locator, or on to the blocks. */
static void
locate(rdata_t *rd)
{
	place_t *p = &rd->block[DEVICE];

	if (rd->locator != 0 && rd->locator + 8 <= rd->locator_end) {
		get(rd, W_CONFIG, rd->locator, 2, got_locator);
		return;
	}
	if (!p->found || p->offset > 0x100000UL) {
		bind_fail(rd, rd->locator == 0 ?
			  "no CXL register locator in extended configuration space" :
			  "no device registers", UDI_STAT_CANNOT_BIND);
		return;
	}
	map(rd, W_CAPS, UDI_PCI_BAR_0 + p->bar, p->offset, DEVICE_CAPS_SIZE, caps_mapped);
}

static void
got_locator(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t lo = rd->mem[M_DATA], hi = rd->mem[M_DATA + 1];
	place_t *p = NULL;

	if (st != UDI_OK) {
		bind_fail(rd, "register locator", st);
		return;
	}
	if (LOCATOR_ID(lo) == BLOCK_COMPONENT)
		p = &rd->block[COMPONENT];
	else if (LOCATOR_ID(lo) == BLOCK_DEVICE)
		p = &rd->block[DEVICE];
	if (p != NULL && !p->found && hi == 0 && LOCATOR_BAR(lo) <= 5) {
		p->found = TRUE;
		p->bar = LOCATOR_BAR(lo);
		p->offset = LOCATOR_OFFSET(lo);
	}
	rd->locator += 8;
	locate(rd);
}

static void
got_header(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t *w = rd->mem + M_DATA;

	if (st != UDI_OK) {
		bind_fail(rd, "configuration space", st);
		return;
	}
	if (w[0] == 0 || w[0] == ALL_ONES) {		/* no such space, or empty */
		locate(rd);
		return;
	}
	if (EXT_ID(w[0]) == EXT_ID_SERIAL) {
		rd->serial_lo = w[1];
		rd->serial_hi = w[2];
	}
	if (EXT_ID(w[0]) == EXT_ID_DVSEC && DVSEC_VENDOR(w[1]) == DVSEC_CXL) {
		if ((w[2] & 0xFFFF) == DVSEC_DEVICE &&
		    DVSEC_LENGTH(w[1]) >= DEVICE_LOCK + 4 &&
		    rd->cap + DVSEC_LENGTH(w[1]) <= 4096)
			rd->device_dvsec = rd->cap;
		if ((w[2] & 0xFFFF) == DVSEC_LOCATOR &&
		    rd->cap + DVSEC_LENGTH(w[1]) <= 4096) {
			rd->locator = rd->cap + LOCATOR_FIRST;
			rd->locator_end = rd->cap + DVSEC_LENGTH(w[1]);
		}
	}
	rd->cap = EXT_NEXT(w[0]);
	if (rd->cap >= EXT_CAPS && rd->cap <= 4096 - 16 && ++rd->hops < MAX_EXT_CAPS)
		read_header(rd, UDI_OK);
	else
		locate(rd);
}

static void
caps_mapped(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK)
		get(rd, W_CAPS, 0, DEVICE_CAPS_SIZE / 4, got_caps);
	else
		bind_fail(rd, "device registers", st);
}

static void
got_caps(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t *w = rd->mem + M_DATA, *c, i, n = DEVICE_CAPS(w[1]);
	udi_ubit32_t mailbox_size = 0;
	place_t *p;

	if (st != UDI_OK || EXT_ID(w[0]) != 0 || w[0] == ALL_ONES) {
		bind_fail(rd, "no device capabilities", st);
		return;
	}
	for (i = 1; i <= n && DEVICE_CAP(i) < DEVICE_CAPS_SIZE; i++) {
		c = w + DEVICE_CAP(i) / 4;
		p = NULL;
		if (EXT_ID(c[0]) == DEVICE_ID_STATUS && c[2] >= 8)
			p = &rd->status;
		else if (EXT_ID(c[0]) == DEVICE_ID_MEMORY && c[2] >= 8)
			p = &rd->memory;
		else if (EXT_ID(c[0]) == DEVICE_ID_MAILBOX && !rd->mailbox.found) {
			p = &rd->mailbox;
			mailbox_size = c[2];
		}
		if (p == NULL || c[1] % 8 != 0 || c[1] > 0x100000UL)
			continue;
		p->found = TRUE;
		p->bar = rd->block[DEVICE].bar;
		p->offset = rd->block[DEVICE].offset + c[1];
	}
	if (!rd->is_switch && rd->device_dvsec == 0) {
		bind_fail(rd, "no DVSEC for devices", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (!rd->mailbox.found || mailbox_size < MBOX_PAYLOAD + PAYLOAD_MIN ||
	    !rd->status.found || (!rd->is_switch && !rd->memory.found)) {
		bind_fail(rd, "device registers are missing", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (mailbox_size > MBOX_PAYLOAD + PAYLOAD_MAX)
		mailbox_size = MBOX_PAYLOAD + PAYLOAD_MAX;
	rd->payload = (mailbox_size - MBOX_PAYLOAD) & ~3UL;
	map(rd, W_MAILBOX, UDI_PCI_BAR_0 + rd->mailbox.bar, rd->mailbox.offset,
	    mailbox_size, mailbox_mapped);
}

static void
open_child(rdata_t *rd)
{
	rd->g.child = &rd->child;
	rd->g.n = 1;
	rd->g.only = GIO_CHILDREN_ANY;
	rd->g.size_lo = rd->lsa;
	rd->events.cb_idx = CB_GIO_EVENT;
	rd->g.open = TRUE;
	if (!rd->is_switch)
		start_timer(rd);
	bound(rd, UDI_OK);
}

static void
found_background(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t lo = rd->mem[M_DATA];

	if (st == UDI_OK && lo != ALL_ONES && (lo & 0xFFFF) != 0 &&
	    BACKGROUND_PERCENT(lo) < 100) {
		udi_debug_printf("udi_cxlmem: command %04x is running\n",
				 (unsigned)(lo & 0xFFFF));
		rd->background = TRUE;
	}
	open_child(rd);
}

static void
status_mapped(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		bind_fail(rd, "status registers", st);
		return;
	}
	if (rd->is_switch) {
		command(rd, CMD_IDENTIFY, 0, identified_switch);
		return;
	}
	rd->since = udi_time_current();
	map(rd, W_MEMORY, UDI_PCI_BAR_0 + rd->memory.bar, rd->memory.offset, 8,
	    read_status);
}

static void
got_mailbox_cap(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t shift = MBOX_PAYLOAD_SHIFT(rd->mem[M_DATA]);

	if (st != UDI_OK || rd->mem[M_DATA] == ALL_ONES || shift < 8 || shift > 20) {
		bind_fail(rd, "mailbox capabilities", st);
		return;
	}
	rd->device_payload = 1UL << shift;
	if (rd->payload > rd->device_payload)
		rd->payload = rd->device_payload;
	map(rd, W_STATUS, UDI_PCI_BAR_0 + rd->status.bar, rd->status.offset, 8,
	    status_mapped);
}

static void
mailbox_mapped(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK)
		run(rd, W_MAILBOX, L_CAPABILITY, got_mailbox_cap);
	else
		bind_fail(rd, "mailbox registers", st);
}

/* ... of a switch */
static void
identified_switch(rdata_t *rd, udi_status_t st)
{
	udi_ubit8_t *b = PAYLOAD(rd);

	if (st != UDI_OK || is_short(rd, IDENTIFY_SIZE)) {
		bind_fail(rd, "the switch does not identify itself", st);
		return;
	}
	rd->serial_lo = le32(b + IDENTIFY_SERIAL);
	rd->serial_hi = le32(b + IDENTIFY_SERIAL + 4);
	udi_debug_printf("udi_cxlmem: mailbox of switch %04x:%04x, serial %08x%08x\n",
			 (unsigned)le16(b), (unsigned)le16(b + 2),
			 (unsigned)rd->serial_hi, (unsigned)rd->serial_lo);
	open_child(rd);
}

/* ... of a memory device, which may still be starting */
static void
got_memory_status(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t status = rd->mem[M_DATA];

	if (st != UDI_OK || status == ALL_ONES || (status & (MEMORY_FATAL | MEMORY_HALTED))) {
		udi_debug_printf("udi_cxlmem: device status %08x\n", (unsigned)status);
		bind_fail(rd, "the device has failed", st);
	} else if (status & MEMORY_MAILBOX_READY) {
		command(rd, CMD_IDENTIFY_MEMORY, 0, identified_memory);
	} else if (!expired(rd, READY_MS)) {
		pause(rd, 100, read_status);
	} else {
		bind_fail(rd, "the mailbox does not become ready", UDI_STAT_TIMEOUT);
	}
}

static void
read_status(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK)
		get(rd, W_MEMORY, 0, 1, got_memory_status);
	else
		bind_fail(rd, "status registers", st);
}

static void
got_partitions(rdata_t *rd, udi_status_t st)
{
	udi_ubit8_t *b = PAYLOAD(rd);
	place_t *p = &rd->block[COMPONENT];
	udi_ubit32_t v = rd->volatile_part, n = rd->persistent_part;

	/* The device may have no movable boundary. Then it may lack the command,
	 * and need not answer while it is being erased. */
	if (!(st == UDI_STAT_NOT_SUPPORTED ||
	      (rd->code == RET_MEDIA_DISABLED && v + n == rd->total)) &&
	    (st != UDI_OK || is_short(rd, PARTITION_SIZE) ||
	     !get_blocks(b + PARTITION_VOLATILE, &v) ||
	     !get_blocks(b + PARTITION_PERSISTENT, &n))) {
		bind_fail(rd, "partitions", st);
		return;
	}
	if (v > rd->total || n > rd->total - v) {
		bind_fail(rd, "the partitions exceed the capacity", UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->volatile_part = v;
	rd->persistent_part = n;
	udi_debug_printf("udi_cxlmem: serial %08x%08x, %u MiB volatile, %u MiB "
			 "persistent, %u bytes of labels\n", (unsigned)rd->serial_hi,
			 (unsigned)rd->serial_lo, (unsigned)(v << 8), (unsigned)(n << 8),
			 (unsigned)rd->lsa);
	if (!p->found || p->offset > 0x100000UL) {
		udi_debug_printf("udi_cxlmem: no component registers\n");
		memory_ready(rd);
		return;
	}
	map(rd, W_COMPONENT, UDI_PCI_BAR_0 + p->bar, p->offset + COMPONENT_CACHEMEM,
	    COMPONENT_SIZE, read_component);
}

static void
identified_memory(rdata_t *rd, udi_status_t st)
{
	udi_ubit8_t *b = PAYLOAD(rd);

	if (st != UDI_OK || is_short(rd, MEMORY_SIZE) ||
	    !get_blocks(b + MEMORY_TOTAL, &rd->total) ||
	    !get_blocks(b + MEMORY_VOLATILE, &rd->volatile_part) ||
	    !get_blocks(b + MEMORY_PERSISTENT, &rd->persistent_part)) {
		bind_fail(rd, "the device does not identify itself", st);
		return;
	}
	rd->lsa = le32(b + MEMORY_LSA);
	udi_memcpy(rd->firmware, b + MEMORY_FIRMWARE, sizeof rd->firmware);
	command(rd, CMD_PARTITIONS, 0, got_partitions);
}

static void
read_component(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK)
		get(rd, W_COMPONENT, 0, 64, got_component);
	else
		bind_fail(rd, "component registers", st);
}

static void
got_hdm_caps(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t caps = rd->mem[M_DATA], n = HDM_COUNT(caps);

	rd->hdm_control = rd->mem[M_DATA + 1];
	if (st != UDI_OK || caps == ALL_ONES) {
		bind_fail(rd, "decoder capabilities", st);
		return;
	}
	n = n == 0 ? 1 : 2 * n;
	if (n > MAX_DECODERS)
		n = MAX_DECODERS;
	rd->hdm_caps = caps;
	if (rd->hdm + HDM_DECODER(n) <= COMPONENT_SIZE)
		rd->n_decoders = n;
	read_decoder(rd, UDI_OK);
}

static void
got_component(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t *w = rd->mem + M_DATA, i, at;

	if (st != UDI_OK || w[0] == ALL_ONES || CAP_ID(w[0]) != CAP_ID_CXL) {
		bind_fail(rd, "component registers", st);
		return;
	}
	for (i = 1; i <= CAP_ENTRIES(w[0]) && i < 64; i++) {
		at = CAP_POINTER(w[i]);
		if (at % 4 != 0)
			continue;
		if (CAP_ID(w[i]) == CAP_ID_RAS && at <= COMPONENT_SIZE - RAS_SIZE)
			rd->ras = at;
		if (CAP_ID(w[i]) == CAP_ID_HDM && at <= COMPONENT_SIZE - HDM_DECODER(1))
			rd->hdm = at;
	}
	if (rd->hdm != 0)
		get(rd, W_COMPONENT, rd->hdm + HDM_CAPABILITY, 2, got_hdm_caps);
	else
		memory_ready(rd);
}

/* What the firmware has set up stays as it is. */
static void
got_decoder(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t *w = rd->mem + M_DATA, ctrl = w[HDM_CTRL / 4], ways, skip;
	decoder_t *d = rd->decoder + rd->n_committed;

	if (st != UDI_OK) {
		bind_fail(rd, "decoders", st);
		return;
	}
	if (!(ctrl & HDM_COMMITTED)) {
		rd->n_fixed = rd->n_committed;
		memory_ready(rd);
		return;
	}
	d->ig = (udi_ubit8_t)(ctrl & 0xF);
	d->iw = (udi_ubit8_t)(ctrl >> 4 & 0xF);
	ways = ways_of(d->iw);
	/* sums that overflow, or memory that the device does not have */
	if (ctrl == ALL_ONES || ways == 0 || d->ig > 6 ||
	    !to_blocks(w[0] & 0xF0000000UL, w[1], &d->base) ||
	    !to_blocks(w[2] & 0xF0000000UL, w[3], &d->size) ||
	    !to_blocks(w[5] & 0xF0000000UL, w[6], &skip) ||
	    d->base + d->size < d->base || skip > rd->total - dpa_end(rd) ||
	    d->size / ways > rd->total - dpa_end(rd) - skip) {
		bind_fail(rd, "a decoder is set up in an unknown way",
			  UDI_STAT_CANNOT_BIND);
		return;
	}
	d->dpa = dpa_end(rd) + skip;
	udi_debug_printf("udi_cxlmem: decoder %u is in use already\n",
			 (unsigned)rd->n_committed);
	rd->n_committed++;
	read_decoder(rd, UDI_OK);
}

static void
read_decoder(rdata_t *rd, udi_status_t st)
{
	if (rd->n_committed < rd->n_decoders) {
		get(rd, W_COMPONENT, DECODER(rd, rd->n_committed), 7, got_decoder);
		return;
	}
	(void)st;
	rd->n_fixed = rd->n_committed;
	memory_ready(rd);
}

/* ---- unbind ------------------------------------------------------------- */

static void
masked(rdata_t *rd, udi_status_t st)
{
	(void)rd;
	(void)st;
}

static void
mask_correctable(rdata_t *rd, udi_status_t st)
{
	(void)st;
	rd->mem[M_DATA] = rd->correctable_mask;
	put(rd, W_COMPONENT, rd->ras + RAS_CORRECTABLE_MASK, 1, masked);
}

/* Called at every end while an unbind waits. The child is gone by now, and
 * with it everything that it had started. */
static void
leave(rdata_t *rd)
{
	if (rd->next != NULL || rd->pumping || rd->polling || rd->leaving)
		return;
	if (rd->unmasked) {
		rd->unmasked = FALSE;
		rd->mem[M_DATA] = rd->mask;
		put(rd, W_COMPONENT, rd->ras + RAS_MASK, 1, mask_correctable);
		return;			/* the end of that comes back here */
	}
	rd->leaving = TRUE;
	if (rd->timer_on)
		udi_timer_cancel(rd->poll_gcb);
	rd->timer_on = FALSE;
	udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;
	int i;

	for (i = 0; i < WINDOWS; i++)
		udi_pio_unmap(rd->window[i]);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->poll_mem != NULL)
		udi_mem_free(rd->poll_mem);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	if (rd->gcb != NULL)
		udi_cb_free(rd->gcb);
	if (rd->poll_gcb != NULL)
		udi_cb_free(rd->poll_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_cxlmem: unbound\n");
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));	/* never asked for */
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- management --------------------------------------------------------- */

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
		if (!rd->g.open)
			break;
		a = gio_children_string(a, "gio_type",
					rd->is_switch ? "cxlswitch" : "cxlmem");
		a = gio_children_string(a, "address_locator", "0");
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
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
	rd->g.open = FALSE;
	rd->unbind = cb;
	leave(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables -------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};
static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	GIO_EVENTS_OPS(OPS_GIO, META_GIO, op_flags),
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
