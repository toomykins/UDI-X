/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * A small driver for the group's three devices: the floppy controller
 * (Intel 82077AA data sheet) on an 8-bit DMA channel, the Sound Blaster 16
 * (Creative's hardware programming guide) on a 16-bit one, and the VGA's text
 * window. It exists to test the ISA bus and drivers/common/isadma.
 *
 * Commands for the two controllers are scripts: a list of bytes to write and
 * to read, each after the controller's handshake. One trans list runs them.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include "isadma.h"
#include "probe.h"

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
#define EVENT_CBS	2

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R5	UDI_PIO_R5
#define R7	UDI_PIO_R7
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B2, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B2, UDI_PIO_NZ }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B1, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B1, (reg) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }

/* ---- scripts ---------------------------------------------------------------- */

#define SAY(v)		((udi_ubit16_t)(0x100 | ((v) & 0xFF)))
#define HEAR		0x200		/* replaced by the byte */
#define RESET(v)	((udi_ubit16_t)(0x400 | (v)))	/* and wait 100 us */
#define SCRIPT		32
#define TRIES		1000

/* Wait until (status & mask) == want, ten microseconds at a time. */
#define POLL(status, mask, want, again, ready) \
	LABEL(again), \
	IN(R1, status), { UDI_PIO_AND_IMM + R1, B2, (mask) }, \
	IMM(R3, (want)), { UDI_PIO_XOR + R1, B2, R3 }, \
	SKIPNZ(R1), BR(ready), \
	{ UDI_PIO_DELAY, 0, 10 }, \
	{ UDI_PIO_ADD_IMM + R5, B2, 0xFFFF }, \
	SKIPZ(R5), BR(again), \
	ENDI(1)
#define TEST(bit) \
	IMM(R2, (bit)), { UDI_PIO_AND + R2, B2, R0 }

#define SCRIPT_LIST(reset, out, out_status, out_mask, out_want, \
		    in, in_status, in_mask, in_want) { \
	IMM(R7, 0), \
	LABEL(1), \
	IMM(R5, TRIES), \
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R7, B2, R0 }, \
	SKIPNZ(R0), ENDI(0), \
	TEST(HEAR), SKIPZ(R2), BR(4), \
	TEST(SAY(0)), SKIPZ(R2), BR(2), \
	OUT(R0, reset), { UDI_PIO_DELAY, 0, 100 }, BR(6), \
	POLL(out_status, out_mask, out_want, 2, 3), \
	LABEL(3), OUT(R0, out), BR(6), \
	POLL(in_status, in_mask, in_want, 4, 5), \
	LABEL(5), IN(R0, in), { UDI_PIO_STORE + UDI_PIO_MEM + R7, B2, R0 }, \
	LABEL(6), { UDI_PIO_ADD_IMM + R7, B2, 2 }, BR(1) }

/* Digital output, main status, FIFO. RQM and DIO are bits 7 and 6. */
static udi_pio_trans_t floppy_list[] =
	SCRIPT_LIST(2, 5, 4, 0xC0, 0x80, 5, 4, 0xC0, 0xC0);
/* DSP reset, write buffer (bit 7: full), read buffer (bit 7: data) */
static udi_pio_trans_t sound_list[] =
	SCRIPT_LIST(0x6, 0xC, 0xC, 0x80, 0, 0xA, 0xE, 0x80, 0x80);
static udi_pio_trans_t text_list[] = {
	/* scratch: count; from mem to the window, or back at label 1 */
	IMM(R2, 0), IMM(R3, 0), IMM(R7, 0),
	{ UDI_PIO_LOAD + UDI_PIO_SCRATCH + R7, B2, R0 },
	{ UDI_PIO_REP_OUT_IND, B1, UDI_PIO_REP_ARGS(UDI_PIO_MEM, R3, 1, R2, 1, R0) },
	ENDI(0),
	LABEL(1),
	IMM(R2, 0), IMM(R3, 0), IMM(R7, 0),
	{ UDI_PIO_LOAD + UDI_PIO_SCRATCH + R7, B2, R0 },
	{ UDI_PIO_REP_IN_IND, B1, UDI_PIO_REP_ARGS(UDI_PIO_MEM, R3, 1, R2, 1, R0) },
	ENDI(0)
};

#define INTR_LIST(ack) { \
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, \
	ENDI(0), \
	LABEL(1), LABEL(2), LABEL(3), \
	IN(R0, ack), \
	{ UDI_PIO_END, B2, R0 } }
/* The floppy controller's line falls with the result or sense command that
 * follows. This only reads its status. */
static udi_pio_trans_t floppy_intr[] = INTR_LIST(4);
static udi_pio_trans_t sound_intr[] = INTR_LIST(0xF);	/* 16-bit acknowledge */

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------ */

typedef struct {
	void		*rdata;
	udi_ubit32_t	child_ID;
} chan_t;

/* The steps of a floppy or sound request, and those at both ends */
enum { S_IDLE, S_INIT, S_HOMED, S_SENSED, S_OPEN, S_COMMAND, S_WAIT, S_CLOSE,
       S_RESULT, S_COPY, S_QUIET, S_SHUT };

typedef struct {
	udi_init_context_t init_context;
	udi_channel_event_cb_t *bound_cb;
	udi_cb_t	*bus_gcb;
	udi_cb_t	*gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;

	udi_ubit32_t	kind, irq, channel;
	udi_pio_handle_t regs, dma_regs, intr_regs;
	isadma_trans_t	dma_list[ISADMA_LIST];
	udi_ubit16_t	*script;
	udi_size_t	script_size;
	udi_dma_handle_t dmah[2];
	void		*buffer[2];
	udi_ubit32_t	bus[2];
	udi_buf_path_t	path;
	udi_boolean_t	have_path, attached, have_timer;
	udi_channel_t	intr_channel;
	udi_ubit8_t	n_event_cbs;
	udi_boolean_t	ready;

	int		step;
	int		which;		/* DMA buffer in use */
	udi_boolean_t	busy;		/* a trans list or a copy runs */
	udi_boolean_t	event;		/* an interrupt since the last wait */
	udi_boolean_t	timer_on;
	udi_status_t	status;
	udi_ubit32_t	left;
	udi_gio_xfer_cb_t *cur;
	udi_ubit32_t	len;
	udi_ubit8_t	info[INFO_WORDS * 4];
	udi_gio_bind_cb_t *child_unbind;
	udi_mgmt_cb_t	*unbind;
	udi_boolean_t	child_bound;
} rdata_t;

static void run(rdata_t *rd);
static void bind_next(rdata_t *rd);

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	udi_debug_printf("probe %04x: bind failed: %s\n", (unsigned)rd->kind, why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

/* ---- requests ------------------------------------------------------------------ */

static void
answer(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->cur;

	rd->cur = NULL;
	if (cb != NULL) {
		if (st == UDI_OK)
			udi_gio_xfer_ack(cb);
		else
			udi_gio_xfer_nak(cb, st);
	}
	if (rd->child_unbind != NULL) {
		udi_gio_bind_cb_t *u = rd->child_unbind;

		rd->child_unbind = NULL;
		udi_gio_unbind_ack(u);
	}
}

static void
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	rd->busy = FALSE;
	if (rd->step == S_CLOSE && rd->kind != PROBE_TEXT)
		rd->left = isadma_left(rd->channel, result);
	else if (st != UDI_OK || result != 0)
		rd->status = st != UDI_OK ? st : UDI_STAT_HW_PROBLEM;
	run(rd);
}

static void
trans(rdata_t *rd, udi_pio_handle_t handle, udi_index_t label)
{
	rd->busy = TRUE;
	udi_pio_trans(trans_done, rd->gcb, handle, label, NULL, rd->script);
}

static void
timed_out(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	udi_debug_printf("probe %04x: no interrupt\n", (unsigned)rd->kind);
	rd->status = UDI_STAT_TIMEOUT;
	run(rd);
}

/* Go on after the device's interrupt. */
static void
await(rdata_t *rd)
{
	udi_time_t t;

	if (rd->event) {
		run(rd);
		return;
	}
	t.seconds = 3;
	t.nanoseconds = 0;
	rd->timer_on = TRUE;
	udi_timer_start(timed_out, rd->timer_gcb, t);
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	rd->cur->data_buf = buf;
	rd->busy = FALSE;
	run(rd);
}

static void
copy(rdata_t *rd, const void *from, udi_ubit32_t len)
{
	rd->busy = TRUE;
	udi_buf_write(copied, UDI_GCB(rd->cur), from, len, rd->cur->data_buf, 0,
		      len, rd->path);
}

/* The transfer's command, for len bytes from buffer rd->which. */
static void
command(rdata_t *rd)
{
	udi_ubit16_t *s = rd->script;
	udi_ubit32_t n = rd->len / 2 - 1;
	int i = 0;

	if (rd->kind == PROBE_FLOPPY) {
		/* both heads, MFM; drive 0, C H R N, last sector, gap, all */
		s[i++] = rd->cur->op == UDI_GIO_OP_READ ? SAY(0xE6) : SAY(0xC5);
		s[i++] = SAY(0);
		s[i++] = SAY(0); s[i++] = SAY(0); s[i++] = SAY(1); s[i++] = SAY(2);
		s[i++] = SAY(18); s[i++] = SAY(27); s[i++] = SAY(0xFF);
	} else {
		/* 44100 Hz, one block of 16-bit signed mono, words - 1. In
		 * stereo, QEMU plays a single block twice as long as the
		 * card's manual says. */
		s[i++] = SAY(0xD1);
		s[i++] = SAY(0x41); s[i++] = SAY(44100 >> 8); s[i++] = SAY(44100 & 0xFF);
		s[i++] = SAY(0xB0); s[i++] = SAY(0x10);
		s[i++] = SAY(n & 0xFF); s[i++] = SAY(n >> 8);
	}
	s[i] = 0;
}

/* Reset the device, which also ends whatever it was doing. */
static void
reset_script(rdata_t *rd, udi_boolean_t start)
{
	udi_ubit16_t *s = rd->script;
	int i = 0, k;

	if (rd->kind == PROBE_SOUND) {
		s[i++] = RESET(1); s[i++] = RESET(0); s[i++] = HEAR;
	} else {
		s[i++] = RESET(0);
		if (start) {
			/* motor and DMA on, sense all four drives after the
			 * reset, step rate and DMA mode, go to cylinder 0 */
			s[i++] = RESET(0x1C);
			for (k = 0; k < 4; k++) {
				s[i++] = SAY(8); s[i++] = HEAR; s[i++] = HEAR;
			}
			s[i++] = SAY(3); s[i++] = SAY(0xAF); s[i++] = SAY(2);
			s[i++] = SAY(7); s[i++] = SAY(0);
		}
	}
	s[i] = 0;
}

static void shut(rdata_t *rd);

/* One step after the other. Whatever a step waits for calls this again. */
static void
run(rdata_t *rd)
{
	udi_ubit8_t mode;

	if (rd->busy || rd->timer_on)
		return;
	switch (rd->step) {
	case S_IDLE:
		if (rd->unbind != NULL) {
			if (rd->cur != NULL)
				answer(rd, UDI_STAT_TERMINATED);
			if (rd->kind == PROBE_TEXT || !rd->ready) {
				shut(rd);
				return;
			}
			rd->step = S_QUIET;
			reset_script(rd, FALSE);
			trans(rd, rd->regs, 0);
			return;
		}
		if (rd->cur == NULL)
			return;
		rd->status = UDI_OK;
		if (rd->cur->op == PROBE_INFO) {
			rd->step = S_COPY;
			copy(rd, rd->info, sizeof rd->info);
			return;
		}
		if (rd->kind == PROBE_TEXT) {
			*(udi_ubit16_t *)rd->gcb->scratch = (udi_ubit16_t)rd->len;
			rd->step = S_CLOSE;
			if (rd->cur->op == UDI_GIO_OP_WRITE)
				udi_buf_read(rd->cur->data_buf, 0, rd->len, rd->script);
			trans(rd, rd->regs, rd->cur->op == UDI_GIO_OP_WRITE ? 0 : 1);
			return;
		}
		rd->which ^= 1;
		mode = ISADMA_SINGLE | ISADMA_FROM_DEVICE;
		if (rd->cur->op == UDI_GIO_OP_WRITE) {
			udi_buf_read(rd->cur->data_buf, 0, rd->len, rd->buffer[rd->which]);
			mode = ISADMA_SINGLE | ISADMA_TO_DEVICE;
		}
		if (!isadma_setup(rd->gcb->scratch, rd->channel, rd->bus[rd->which],
				  rd->len, mode)) {
			answer(rd, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		udi_dma_mem_barrier(rd->dmah[rd->which]);
		rd->step = S_OPEN;
		trans(rd, rd->dma_regs, ISADMA_PROGRAM);
		return;
	case S_OPEN:
		rd->event = FALSE;
		rd->step = S_COMMAND;
		command(rd);
		trans(rd, rd->regs, 0);
		return;
	case S_COMMAND:
		rd->step = S_WAIT;
		if (rd->status == UDI_OK) {
			await(rd);
			return;
		}
		/* FALLTHROUGH */
	case S_WAIT:
		rd->step = S_CLOSE;
		trans(rd, rd->dma_regs, ISADMA_STOP);
		return;
	case S_CLOSE:
		/* QEMU's sound card starts its channel over at the end, so
		 * that the count is the full one again. */
		if (rd->kind == PROBE_FLOPPY && rd->left != 0 && rd->status == UDI_OK)
			rd->status = UDI_STAT_HW_PROBLEM;
		rd->step = S_RESULT;
		if (rd->kind == PROBE_FLOPPY && rd->status == UDI_OK) {
			int i;

			for (i = 0; i < 7; i++)
				rd->script[i] = HEAR;
			rd->script[i] = 0;
			trans(rd, rd->regs, 0);
			return;
		}
		/* FALLTHROUGH */
	case S_RESULT:
		/* The interrupt code of status register 0 is bits 7 and 6. */
		if (rd->kind == PROBE_FLOPPY && rd->status == UDI_OK &&
		    (rd->script[0] & 0xC0) != 0)
			rd->status = UDI_STAT_HW_PROBLEM;
		rd->step = S_COPY;
		if (rd->status == UDI_OK && rd->cur->op == UDI_GIO_OP_READ) {
			if (rd->dmah[0] != NULL)
				udi_dma_mem_barrier(rd->dmah[rd->which]);
			copy(rd, rd->kind == PROBE_TEXT ? (void *)rd->script :
			     rd->buffer[rd->which], rd->len);
			return;
		}
		/* FALLTHROUGH */
	case S_COPY:
		rd->step = S_IDLE;
		answer(rd, rd->status);
		if (rd->unbind != NULL)
			run(rd);
		return;

	/* ---- bind and unbind ---- */
	case S_INIT:			/* the reset script has run */
		if (rd->status != UDI_OK ||
		    (rd->kind == PROBE_SOUND && (rd->script[2] & 0xFF) != 0xAA)) {
			rd->step = S_IDLE;
			bind_fail(rd, "the device does not answer", UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->step = S_HOMED;
		if (rd->kind == PROBE_FLOPPY) {
			await(rd);
			return;
		}
		/* FALLTHROUGH */
	case S_HOMED:
		rd->step = S_SENSED;
		if (rd->kind == PROBE_FLOPPY) {
			rd->script[0] = SAY(8);
			rd->script[1] = rd->script[2] = HEAR;
			rd->script[3] = 0;
			trans(rd, rd->regs, 0);
			return;
		}
		/* FALLTHROUGH */
	case S_SENSED:
		rd->step = S_IDLE;
		if (rd->status != UDI_OK) {
			bind_fail(rd, "the drive does not find track 0", rd->status);
			return;
		}
		rd->ready = TRUE;
		{
			udi_channel_event_cb_t *cb = rd->bound_cb;

			rd->bound_cb = NULL;
			udi_channel_event_complete(cb, UDI_OK);
		}
		return;
	default:				/* S_QUIET */
		shut(rd);
		return;
	}
}

/* ---- interrupts ------------------------------------------------------------------ */

static void
channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)flags;
	udi_intr_event_rdy(cb);
	rd->event = TRUE;
	if (rd->timer_on) {
		udi_timer_cancel(rd->timer_gcb);
		rd->timer_on = FALSE;
		run(rd);
	}
}

/* ---- bind ------------------------------------------------------------------------ */

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->regs = rd->dma_regs = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	rd->intr_channel = UDI_NULL_CHANNEL;
	rd->irq = rd->channel = 0xFFFFFFFFUL;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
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
	rd->timer_gcb = new_cb;
	bind_next(rd);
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

static void
got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;

	(void)len;
	if (type != UDI_ATTR_UBIT32) {
		bind_fail(rd, "an attribute of the device is missing",
			  UDI_STAT_ATTR_MISMATCH);
		return;
	}
	bind_next(rd);
}

static void
got_script(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->script = mem;
	bind_next(rd);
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
got_buffer(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	   udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;
	int i = rd->buffer[0] != NULL;

	(void)gap;
	(void)must_swap;
	rd->buffer[i] = mem;
	rd->dmah[i] = h;
	if (mem == NULL || !single || sg->scgth_num_elements != 1) {
		bind_fail(rd, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->bus[i] = sg->scgth_elements.el32p[0].block_busaddr;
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
got_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	bind_next(rd);
}

static void
got_dma_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->dma_regs = h;
	bind_next(rd);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	rd->n_event_cbs++;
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
	a->preprocessing_handle = rd->intr_regs;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;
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
	rd->attached = TRUE;
	bind_next(rd);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->intr_channel = channel;
	udi_cb_alloc(got_attach, gcb, CB_INTR_ATTACH, rd->bus_gcb->channel);
}

static void
got_intr_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->intr_regs = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, rd);
}

/* Get the next thing that is still missing. */
static void
bind_next(rdata_t *rd)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = { ISADMA_CONSTRAINTS };
	udi_cb_t *gcb = rd->bus_gcb;
	udi_ubit16_t attr = UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, n;
	udi_boolean_t text = rd->kind == PROBE_TEXT, floppy = rd->kind == PROBE_FLOPPY;
	int i, k;

	if (rd->kind == 0) {
		udi_instance_attr_get(got_attr, gcb, "pci_device_id", 0,
				      &rd->kind, sizeof rd->kind);
	} else if (!text && rd->irq == 0xFFFFFFFFUL) {
		udi_instance_attr_get(got_attr, gcb, "%isa_irq0", 0, &rd->irq,
				      sizeof rd->irq);
	} else if (!text && rd->channel == 0xFFFFFFFFUL) {
		udi_instance_attr_get(got_attr, gcb, floppy ? "%isa_dma0" : "%isa_dma1",
				      0, &rd->channel, sizeof rd->channel);
	} else if (rd->script == NULL) {
		rd->script_size = text ? PROBE_SCREEN : SCRIPT * 2;
		udi_mem_alloc(got_script, gcb, rd->script_size, UDI_MEM_MOVABLE);
	} else if (!rd->have_path) {
		udi_buf_path_alloc(got_path, gcb);
	} else if (rd->regs == UDI_NULL_PIO_HANDLE) {
		if (text)
			udi_pio_map(got_regs, gcb, UDI_PCI_BAR_0, 0, PROBE_SCREEN,
				    text_list, NELEM(text_list), attr, 0, 0);
		else if (floppy)
			udi_pio_map(got_regs, gcb, UDI_PCI_BAR_0, 0, 6, floppy_list,
				    NELEM(floppy_list), attr, 0, 0);
		else
			udi_pio_map(got_regs, gcb, UDI_PCI_BAR_0, 0, 16, sound_list,
				    NELEM(sound_list), attr, 0, 0);
	} else if (text) {
		udi_channel_event_cb_t *cb = rd->bound_cb;

		for (i = 0; i < INFO_WORDS * 4; i++)
			rd->info[i] = i < 2 ? (udi_ubit8_t)(rd->kind >> 8 * i) : 0;
		rd->bound_cb = NULL;
		rd->ready = TRUE;
		udi_channel_event_complete(cb, UDI_OK);
	} else if (rd->dma_regs == UDI_NULL_PIO_HANDLE) {
		n = isadma_list(rd->dma_list, rd->channel);
		if (n == 0) {
			bind_fail(rd, "bad DMA channel", UDI_STAT_CANNOT_BIND);
			return;
		}
		udi_pio_map(got_dma_regs, gcb, ISADMA_REGSET, 0, ISADMA_LENGTH,
			    (udi_pio_trans_t *)rd->dma_list, n, attr, 0, 0);
	} else if (rd->buffer[0] == NULL && !rd->have_timer) {
		rd->have_timer = TRUE;		/* the constraints are next */
		udi_dma_constraints_attr_set(got_constraints, gcb, rd->constraints,
					     attrs, NELEM(attrs), 0);
	} else if (rd->buffer[1] == NULL) {
		udi_dma_mem_alloc(got_buffer, gcb, rd->constraints, UDI_DMA_IN |
				  UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN, 1,
				  PROBE_BUFFER, 0);
	} else if (!rd->attached) {
		if (floppy)
			udi_pio_map(got_intr_regs, gcb, UDI_PCI_BAR_0, 0, 6,
				    floppy_intr, NELEM(floppy_intr), attr, 0, 0);
		else
			udi_pio_map(got_intr_regs, gcb, UDI_PCI_BAR_0, 0, 16,
				    sound_intr, NELEM(sound_intr), attr, 0, 0);
	} else if (rd->n_event_cbs < EVENT_CBS) {
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, rd->intr_channel);
	} else {
		udi_ubit32_t word[INFO_WORDS];

		word[INFO_KIND] = rd->kind;
		word[INFO_IRQ] = rd->irq;
		word[INFO_CHANNEL] = rd->channel;
		word[INFO_BUFFER] = rd->bus[0];
		word[INFO_BUFFER2] = rd->bus[1];
		for (i = 0; i < INFO_WORDS; i++)
			for (k = 0; k < 4; k++)
				rd->info[4 * i + k] = (udi_ubit8_t)(word[i] >> 8 * k & 0xFF);
		rd->step = S_INIT;
		reset_script(rd, TRUE);
		trans(rd, rd->regs, 0);
	}
}

/* ---- unbind ---------------------------------------------------------------------- */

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
	udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

/* The device is quiet and its channel closed. */
static void
shut(rdata_t *rd)
{
	rd->step = S_SHUT;
	if (rd->attached)
		udi_cb_alloc(got_detach, rd->gcb, CB_INTR_DETACH, rd->bus_gcb->channel);
	else
		udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;
	int i;

	for (i = 0; i < 2; i++)
		if (rd->buffer[i] != NULL)
			udi_dma_free(rd->dmah[i]);
	if (rd->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_channel);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->dma_regs);
	udi_pio_unmap(rd->intr_regs);
	if (rd->script != NULL)
		udi_mem_free(rd->script);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	if (rd->gcb != NULL)
		udi_cb_free(rd->gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- udi_gio provider --------------------------------------------------------------- */

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (!rd->ready || rd->child_bound || rd->unbind != NULL) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	udi_gio_bind_ack(cb, rd->kind == PROBE_FLOPPY ? PROBE_CYLINDER :
			 rd->kind == PROBE_TEXT ? PROBE_SCREEN : 0, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->child_bound = FALSE;
	if (rd->cur == NULL) {
		udi_gio_unbind_ack(cb);
		return;
	}
	/* Close the DMA channel at once. answer() acknowledges this too. */
	rd->child_unbind = cb;
	if (rd->timer_on) {
		udi_timer_cancel(rd->timer_gcb);
		rd->timer_on = FALSE;
		rd->status = UDI_STAT_TERMINATED;
		run(rd);
	}
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t len = cb->data_buf != NULL ? (udi_ubit32_t)cb->data_buf->buf_size : 0;
	udi_ubit32_t max = PROBE_CYLINDER, unit = 512;
	udi_boolean_t ok;

	if (rd->kind == PROBE_SOUND) {
		max = PROBE_BUFFER;
		unit = 2;
	} else if (rd->kind == PROBE_TEXT) {
		max = PROBE_SCREEN;
		unit = 1;
	}
	if (cb->op == PROBE_INFO)
		ok = len == sizeof rd->info;
	else
		ok = (cb->op == UDI_GIO_OP_WRITE ||
		      (cb->op == UDI_GIO_OP_READ && rd->kind != PROBE_SOUND)) &&
		     params->offset_hi == 0 && params->offset_lo == 0 && len != 0 &&
		     len <= max && len % unit == 0;
	if (!ok || rd->cur != NULL || !rd->child_bound || rd->unbind != NULL) {
		udi_gio_xfer_nak(cb, ok ? UDI_STAT_BUSY : UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	rd->cur = cb;
	rd->len = len;
	run(rd);
}

/* ---- management ----------------------------------------------------------------------- */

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
		if (rd->ready)
			break;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:				/* the one child never changes */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	udi_strcpy(a[0].attr_name, "gio_type");
	udi_strcpy((char *)a[0].attr_value, "isaprobe");
	a[0].attr_length = 9;
	a[0].attr_type = UDI_ATTR_STRING;
	cb->attr_valid_length = 1;
	cb->child_ID = 0;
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
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};
static udi_intr_handler_ops_t intr_ops = { channel_event_ind, intr_event_ind };
static udi_gio_provider_ops_t gio_ops = {
	channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req,
	udi_gio_event_res_unused
};
static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 1, sizeof (rdata_t), 0, 0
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
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 1, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, ISADMA_SCRATCH },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
