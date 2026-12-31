/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * VMware SVGA II, PCI 15ad:0405, as a udi_x_display provider: one virtual
 * connector, 32 bits per pixel, no 3D. Tested with QEMU's vmware-svga.
 *
 * The device scans out from the start of its video memory (BAR 1), but it
 * promises to show a change only after an UPDATE command for that rectangle.
 * So the client can map the framebuffer and has to flush (NEEDS_FLUSH), or it
 * sends the pixels along. Commands go through a FIFO in BAR 2, which the
 * device empties whenever it likes. SYNC makes it do so at once. The driver
 * needs that only when the FIFO is full.
 *
 * All register access goes through one trans list, an interpreter for small
 * scripts in movable memory (after drivers/udi_bochs_display). The engine
 * runs one script at a time, and one job: the client request q[0], or the
 * check in settle_check(). There are no interrupts to use.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_X_DISPLAY_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_display.h>
#include <udi_x_display_edid.h>
#include "svga_hw.h"

/* udiprops.txt */
#define META_BUS	1
#define META_DISP	2
#define OPS_DEV		1
#define OPS_DISP	2
#define CB_BUS_BIND	1
#define CB_GCB		2

#define QLEN		8		/* requests, the running one included */
#define MAX_MODES	(UDI_X_DMT_N + 1)
#define MAX_SIDE	8192		/* pixels, whatever the device claims */
#define FIFO_MAP	65536UL		/* enough for 3000 updates */
#define FILL_BYTES	65536UL		/* per script */
#define SYNC_TRIES	1000		/* 1 ms apart */
#define SETTLE_MIN	10		/* ms between looks at the FIFO */
#define SETTLE_MAX	500

/* ---- the script interpreter ------------------------------------------------ */

/* Memory: the script's start, entries {op, offset, a, b}, then pixels. */
#define VM_MEMSIZE	16384
#define VM_HDR		16
#define VM_DATA		2048
#define VM_MAX_ENTRIES	((VM_DATA - VM_HDR) / 16 - 1)

#define OP_END		0
#define OP_WRITE	1	/* [offset] = a */
#define OP_READ		2	/* a = [offset] */
#define OP_COPY		3	/* b words from memory at a to offset on */
#define OP_FILL		4	/* b words of a to offset on */

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R6	UDI_PIO_R6
#define R7	UDI_PIO_R7
#define MINUS(n)	((udi_ubit16_t)(0x10000L - (n)))
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define LDM(ra, rd)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (ra), B4, (rd) }
#define STM(ra, rs)	{ UDI_PIO_STORE + UDI_PIO_MEM + (ra), B4, (rs) }
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define NEXT(n)		ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(n)

/* R7 = the next entry, R6 = &entry.a, then R0 op, R1 offset, R2 a, R3 b. */
static udi_pio_trans_t vm_list[] = {
	IMM(R6, 0),
	LDM(R6, R7),
	LABEL(8),
	MOV(R6, R7),
	LDM(R6, R0),
	ADDI(R6, 4), LDM(R6, R1),
	ADDI(R6, 4), LDM(R6, R2),
	ADDI(R6, 4), LDM(R6, R3),
	ADDI(R7, 16),
	ADDI(R6, MINUS(4)),
	SKIPNZ(R0), BR(20),
	NEXT(21), NEXT(22), NEXT(23), NEXT(24),
	ENDI(1),				/* no such op */
	LABEL(21),				/* WRITE */
	{ UDI_PIO_OUT_IND + R2, B4, R1 }, BR(8),
	LABEL(22),				/* READ */
	{ UDI_PIO_IN_IND + R2, B4, R1 }, STM(R6, R2), BR(8),
	LABEL(23),				/* COPY */
	{ UDI_PIO_REP_OUT_IND, B4,
	  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R2, 1, R1, 1, R3) },
	BR(8),
	LABEL(24),				/* FILL */
	{ UDI_PIO_REP_OUT_IND, B4,
	  UDI_PIO_REP_ARGS(UDI_PIO_DIRECT, R2, 0, R1, 1, R3) },
	BR(8),
	LABEL(20),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- region data ------------------------------------------------------------ */

struct rdata;
typedef void done_t(struct rdata *rd, udi_status_t st);

typedef struct rdata {
	udi_init_context_t init_context;
	udi_channel_event_cb_t *bound_cb;	/* while binding */
	udi_cb_t	*bus_gcb;		/* the bus bind cb, while bound */
	udi_mgmt_cb_t	*unbind;		/* UDI_DMGMT_UNBIND in progress */
	udi_cb_t	*gcb;			/* the engine's */
	udi_cb_t	*timer_gcb;		/* settle_check()'s */
	udi_ubit32_t	*mem;
	udi_pio_handle_t cfg, io, fb, fifo;

	/* the script being built or run */
	udi_ubit16_t	n;
	done_t		*done;

	/* the device */
	udi_ubit16_t	vendor, device;
	udi_ubit32_t	bar[3];
	udi_ubit32_t	fb_len;			/* mapped of BAR 1 */
	udi_ubit32_t	max_w, max_h;
	udi_x_display_mode_t modes[MAX_MODES];
	int		n_modes;

	/* the mode. The device keeps scanning out while the connector is off. */
	udi_boolean_t	on;			/* w, h and pitch are set */
	udi_boolean_t	lit;
	udi_boolean_t	black;			/* off_step() has drawn it */
	udi_ubit32_t	w, h, pitch;
	udi_ubit32_t	new_w, new_h, new_pitch; /* program() */
	done_t		*programmed;

	/* the FIFO */
	udi_ubit32_t	fifo_max;
	udi_ubit32_t	next;			/* our copy of FIFO_NEXT */
	udi_ubit32_t	cmd[UDI_X_DISPLAY_MAX_RECTS * SVGA_UPDATE_WORDS];
	udi_ubit16_t	n_cmd;			/* words to post */
	udi_ubit16_t	tries;
	udi_boolean_t	synced;
	done_t		*posted;

	/* settle_check() */
	udi_boolean_t	settling, timer_on, look;
	udi_ubit32_t	settle_stop;
	udi_ubit32_t	settle_ms;

	/* client requests, q[0] first */
	udi_boolean_t	busy;			/* the engine has a job */
	udi_cb_t	*q[QLEN];
	int		kind[QLEN];
	int		qn;
	udi_x_display_bind_cb_t *child_unbind;	/* waits for the engine */
	udi_ubit32_t	rect, row, col, at;	/* the flush, or at the fill */
} rdata_t;

/* ---- engine ------------------------------------------------------------------- */

static void
s_begin(rdata_t *rd)
{
	rd->n = 0;
}

static void
s_op(rdata_t *rd, udi_ubit32_t op, udi_ubit32_t off, udi_ubit32_t a, udi_ubit32_t b)
{
	udi_ubit32_t *w = rd->mem + VM_HDR / 4 + 4 * rd->n;

	udi_assert(rd->n <= VM_MAX_ENTRIES);
	w[0] = op;
	w[1] = off;
	w[2] = a;
	w[3] = b;
	rd->n++;
}

/* a device register takes two entries */
static void
s_set(rdata_t *rd, udi_ubit32_t reg, udi_ubit32_t v)
{
	s_op(rd, OP_WRITE, SVGA_INDEX, reg, 0);
	s_op(rd, OP_WRITE, SVGA_VALUE, v, 0);
}

static void
s_get(rdata_t *rd, udi_ubit32_t reg)
{
	s_op(rd, OP_WRITE, SVGA_INDEX, reg, 0);
	s_op(rd, OP_READ, SVGA_VALUE, 0, 0);
}

/* what entry i read */
static udi_ubit32_t
s_val(rdata_t *rd, int i)
{
	return rd->mem[VM_HDR / 4 + 4 * i + 2];
}

static void
ran(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	if (st == UDI_OK && result != 0)
		st = UDI_STAT_HW_PROBLEM;
	rd->done(rd, st);
}

/* Run the script on a handle, then call done. */
static void
run(rdata_t *rd, udi_pio_handle_t pio, done_t *done)
{
	s_op(rd, OP_END, 0, 0, 0);
	rd->mem[0] = VM_HDR;
	rd->done = done;
	udi_pio_trans(ran, rd->gcb, pio, 0, NULL, rd->mem);
}

/* ---- the FIFO ------------------------------------------------------------------ */

static void
cmd_update(rdata_t *rd, udi_ubit32_t x, udi_ubit32_t y, udi_ubit32_t w, udi_ubit32_t h)
{
	udi_ubit32_t *c = rd->cmd + rd->n_cmd;

	c[0] = SVGA_CMD_UPDATE;
	c[1] = x;
	c[2] = y;
	c[3] = w;
	c[4] = h;
	rd->n_cmd += SVGA_UPDATE_WORDS;
}

static void post_try(rdata_t *rd);

static void
post_waited(udi_cb_t *gcb)
{
	post_try(gcb->context);
}

static void
post_synced(rdata_t *rd, udi_status_t st)
{
	udi_time_t t;

	if (st != UDI_OK) {
		rd->posted(rd, st);
		return;
	}
	if (s_val(rd, 3) == 0 && rd->tries < 2) {
		post_try(rd);
		return;
	}
	t.seconds = 0;
	t.nanoseconds = 1000000;
	udi_timer_start(post_waited, rd->gcb, t);
}

static void
post_look(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t stop = s_val(rd, 0), size = rd->fifo_max - SVGA_FIFO_START, used;
	int i;

	if (st == UDI_OK && ((stop & 3) != 0 || stop < SVGA_FIFO_START || stop >= rd->fifo_max)) {
		udi_debug_printf("vmsvga: FIFO read offset %08x\n", (unsigned)stop);
		st = UDI_STAT_HW_PROBLEM;
	}
	if (st == UDI_OK && rd->child_unbind != NULL)
		st = UDI_STAT_TERMINATED;
	if (st != UDI_OK) {
		rd->posted(rd, st);
		return;
	}
	used = rd->next >= stop ? rd->next - stop : rd->next + size - stop;
	s_begin(rd);
	if (size - used > rd->n_cmd * 4UL) {	/* one word stays free */
		if (rd->synced)
			rd->settle_stop = stop;	/* that was not a refresh */
		/* The device only vouches for one word past NEXT, so each word
		 * is handed over by itself. It waits for the whole command. */
		for (i = 0; i < rd->n_cmd; i++) {
			s_op(rd, OP_WRITE, rd->next, rd->cmd[i], 0);
			rd->next += 4;
			if (rd->next == rd->fifo_max)
				rd->next = SVGA_FIFO_START;
			s_op(rd, OP_WRITE, SVGA_FIFO_NEXT, rd->next, 0);
		}
		run(rd, rd->fifo, rd->posted);
		return;
	}
	if (rd->tries++ == SYNC_TRIES) {
		udi_debug_printf("vmsvga: the FIFO stays full\n");
		rd->posted(rd, UDI_STAT_TIMEOUT);
		return;
	}
	rd->synced = TRUE;
	s_set(rd, SVGA_REG_SYNC, 1);
	s_get(rd, SVGA_REG_BUSY);
	run(rd, rd->io, post_synced);
}

static void
post_try(rdata_t *rd)
{
	s_begin(rd);
	s_op(rd, OP_READ, SVGA_FIFO_STOP, 0, 0);
	run(rd, rd->fifo, post_look);
}

/* Give the device the commands in cmd[]. */
static void
post(rdata_t *rd, done_t *posted)
{
	rd->posted = posted;
	rd->tries = 0;
	rd->synced = FALSE;
	post_try(rd);
}

/* An UPDATE of the whole screen. */
static void
post_all(rdata_t *rd, done_t *posted)
{
	rd->n_cmd = 0;
	cmd_update(rd, 0, 0, rd->w, rd->h);
	post(rd, posted);
}

/* The FIFO is stuck: dark until the next modeset, which starts it anew. */
static void
fifo_failed(rdata_t *rd)
{
	rd->lit = FALSE;
	rd->settling = FALSE;
}

/* ---- who runs next ------------------------------------------------------------- */

static void q_serve(rdata_t *rd);
static void q_terminate(rdata_t *rd, int from);
static void settle_check(rdata_t *rd);
static void settle_stop(rdata_t *rd);

/* Give the engine its next job, unless it has one. */
static void
kick(rdata_t *rd)
{
	udi_x_display_bind_cb_t *cb = rd->child_unbind;

	if (rd->busy)
		return;
	if (cb != NULL) {
		q_terminate(rd, 0);
		settle_stop(rd);
		rd->child_unbind = NULL;
		udi_x_display_unbind_ack(cb);
	} else if (rd->look) {
		rd->look = FALSE;
		rd->busy = TRUE;
		settle_check(rd);
	} else if (rd->qn > 0) {
		rd->busy = TRUE;
		q_serve(rd);
	}
}

/* The job is done. */
static void
idle(rdata_t *rd)
{
	rd->busy = FALSE;
	kick(rd);
}

/* ---- the first refresh after a modeset -------------------------------------------- */

/*
 * QEMU applies a new mode when it refreshes the display. That refresh drops
 * the UPDATEs it finds in the FIFO and redraws the screen, but from its own
 * copy of the picture if the screen had the same size before. What was drawn
 * until then would never show. So look, now and then, whether the device has
 * read the UPDATE that program() left in the FIFO, and send another one.
 * An empty FIFO says so too. The read offset alone could have gone round to
 * where it was.
 */
static void
settle_due(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	rd->look = TRUE;
	kick(rd);
}

static void
settle_wait(rdata_t *rd)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = rd->settle_ms * 1000000UL;
	rd->timer_on = TRUE;
	udi_timer_start(settle_due, rd->timer_gcb, t);
	rd->settle_ms = rd->settle_ms * 2 < SETTLE_MAX ? rd->settle_ms * 2 : SETTLE_MAX;
}

static void
settle_stop(rdata_t *rd)
{
	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = rd->look = rd->settling = FALSE;
}

static void
settle_posted(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK && st != UDI_STAT_TERMINATED)
		fifo_failed(rd);
	idle(rd);
}

static void
settle_looked(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t stop = s_val(rd, 0);

	if (st == UDI_OK && stop == rd->settle_stop && stop != rd->next) {
		settle_wait(rd);
		idle(rd);
		return;
	}
	rd->settling = FALSE;
	post_all(rd, settle_posted);
}

static void
settle_check(rdata_t *rd)
{
	if (!rd->settling) {
		idle(rd);
		return;
	}
	s_begin(rd);
	s_op(rd, OP_READ, SVGA_FIFO_STOP, 0, 0);
	run(rd, rd->fifo, settle_looked);
}

/* ---- setting a mode --------------------------------------------------------------- */

static void
program_posted(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK) {
		rd->settling = TRUE;
		rd->settle_ms = SETTLE_MIN;
		settle_wait(rd);
	}
	rd->programmed(rd, st);
}

static void
program_running(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		rd->programmed(rd, st);
		return;
	}
	rd->on = TRUE;
	rd->black = FALSE;
	rd->w = rd->new_w;
	rd->h = rd->new_h;
	rd->pitch = rd->new_pitch;
	rd->next = rd->settle_stop = SVGA_FIFO_START;
	post_all(rd, program_posted);
}

static void
program_fifo(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		rd->programmed(rd, st);
		return;
	}
	s_begin(rd);
	s_set(rd, SVGA_REG_CONFIG_DONE, 1);
	run(rd, rd->io, program_running);
}

/* What did the device make of the mode? The reads are entries 11, 13, ... */
static void
program_read(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t pitch = s_val(rd, 17);

	if (st == UDI_OK &&
	    (s_val(rd, 11) != rd->new_w || s_val(rd, 13) != rd->new_h ||
	     s_val(rd, 15) != 32 || pitch < rd->new_w * 4 || (pitch & 3) != 0 ||
	     pitch > rd->fb_len / rd->new_h || s_val(rd, 19) != 0 ||
	     s_val(rd, 21) != 0 || s_val(rd, 23) != 0xFF0000UL ||
	     s_val(rd, 25) != 0xFF00UL || s_val(rd, 27) != 0xFFUL)) {
		udi_debug_printf("vmsvga: %ux%u not taken: %ux%u, %u bits, "
				 "pitch %u, offset %u, red %x\n",
				 (unsigned)rd->new_w, (unsigned)rd->new_h,
				 (unsigned)s_val(rd, 11), (unsigned)s_val(rd, 13),
				 (unsigned)s_val(rd, 15), (unsigned)pitch,
				 (unsigned)s_val(rd, 19), (unsigned)s_val(rd, 23));
		st = UDI_STAT_NOT_SUPPORTED;
	}
	if (st != UDI_OK) {
		rd->programmed(rd, st);
		return;
	}
	rd->new_pitch = pitch;
	s_begin(rd);
	s_op(rd, OP_WRITE, SVGA_FIFO_MIN, SVGA_FIFO_START, 0);
	s_op(rd, OP_WRITE, SVGA_FIFO_MAX, rd->fifo_max, 0);
	s_op(rd, OP_WRITE, SVGA_FIFO_NEXT, SVGA_FIFO_START, 0);
	s_op(rd, OP_WRITE, SVGA_FIFO_STOP, SVGA_FIFO_START, 0);
	run(rd, rd->fifo, program_fifo);
}

/* Set a mode, with an empty FIFO: old commands could name pixels outside it. */
static void
program(rdata_t *rd, udi_ubit32_t w, udi_ubit32_t h, done_t *programmed)
{
	settle_stop(rd);
	rd->new_w = w;
	rd->new_h = h;
	rd->programmed = programmed;
	s_begin(rd);
	s_set(rd, SVGA_REG_CONFIG_DONE, 0);
	s_set(rd, SVGA_REG_WIDTH, w);
	s_set(rd, SVGA_REG_HEIGHT, h);
	s_set(rd, SVGA_REG_BPP, 32);
	s_set(rd, SVGA_REG_ENABLE, 1);
	s_get(rd, SVGA_REG_WIDTH);
	s_get(rd, SVGA_REG_HEIGHT);
	s_get(rd, SVGA_REG_BPP);
	s_get(rd, SVGA_REG_PITCH);
	s_get(rd, SVGA_REG_FB_OFFSET);
	s_get(rd, SVGA_REG_PSEUDOCOLOR);
	s_get(rd, SVGA_REG_RED_MASK);
	s_get(rd, SVGA_REG_GREEN_MASK);
	s_get(rd, SVGA_REG_BLUE_MASK);
	run(rd, rd->io, program_read);
}

/* ---- client requests: queue -------------------------------------------------------- */

enum { Q_CONN, Q_MODES, Q_MODESET, Q_FLIP, Q_FLUSH, Q_CTRL };

static void
answer(udi_cb_t *gcb, int kind, udi_status_t st)
{
	udi_x_display_flush_cb_t *f;

	switch (kind) {
	case Q_CONN:
		udi_x_display_connector_ack(UDI_MCB(gcb, udi_x_display_conn_cb_t), st);
		break;
	case Q_MODES:
		udi_x_display_modes_ack(UDI_MCB(gcb, udi_x_display_modes_cb_t), st);
		break;
	case Q_MODESET:
		udi_x_display_modeset_ack(UDI_MCB(gcb, udi_x_display_modeset_cb_t), st);
		break;
	case Q_FLIP:
		udi_x_display_flip_ack(UDI_MCB(gcb, udi_x_display_flip_cb_t), st);
		break;
	case Q_FLUSH:				/* the pixels are ours to free */
		f = UDI_MCB(gcb, udi_x_display_flush_cb_t);
		if (f->data_buf != NULL)
			udi_buf_free(f->data_buf);
		f->data_buf = NULL;
		udi_x_display_flush_ack(f, st);
		break;
	default:
		udi_x_display_ctrl_ack(UDI_MCB(gcb, udi_x_display_ctrl_cb_t), st);
		break;
	}
}

/* Turn a request away that is not, or no longer, in the queue. */
static void
refuse(udi_cb_t *gcb, int kind, udi_status_t st)
{
	if (kind == Q_CONN)
		UDI_MCB(gcb, udi_x_display_conn_cb_t)->edid_buf = NULL;
	else if (kind == Q_MODES)
		UDI_MCB(gcb, udi_x_display_modes_cb_t)->count = 0;
	answer(gcb, kind, st);
}

static void
q_terminate(rdata_t *rd, int from)
{
	while (rd->qn > from) {
		rd->qn--;
		refuse(rd->q[rd->qn], rd->kind[rd->qn], UDI_STAT_TERMINATED);
	}
}

static void
q_put(udi_cb_t *gcb, int kind)
{
	rdata_t *rd = gcb->context;

	if (rd->child_unbind != NULL) {
		refuse(gcb, kind, UDI_STAT_TERMINATED);
		return;
	}
	if (rd->qn == QLEN) {
		refuse(gcb, kind, UDI_STAT_BUSY);
		return;
	}
	rd->kind[rd->qn] = kind;
	rd->q[rd->qn++] = gcb;
	kick(rd);
}

/* Answer q[0], the job in progress. */
static void
finish(rdata_t *rd, udi_status_t st)
{
	udi_cb_t *gcb = rd->q[0];
	int i, kind = rd->kind[0];

	for (i = 1; i < rd->qn; i++) {
		rd->q[i - 1] = rd->q[i];
		rd->kind[i - 1] = rd->kind[i];
	}
	rd->qn--;
	answer(gcb, kind, st);
	idle(rd);
}

/* ---- connector and modes --------------------------------------------------------------- */

static int
mode_fits(rdata_t *rd, udi_ubit32_t w, udi_ubit32_t h)
{
	return w != 0 && (w & 7) == 0 && h != 0 && w <= rd->max_w && h <= rd->max_h &&
	       h <= rd->fb_len / (w * 4);
}

/* There is no EDID: the DMT modes that fit, 1024x768 or the next smaller one
 * first. */
static void
build_modes(rdata_t *rd)
{
	int i, first = -1;

	(void)udi_x_edid_valid;			/* the header's other half */
	(void)udi_x_edid_modes;
	for (i = 0; i < UDI_X_DMT_N; i++)
		if (mode_fits(rd, udi_x_dmt[i].hdisplay, udi_x_dmt[i].vdisplay) &&
		    udi_x_dmt[i].hdisplay <= 1024)
			first = i;
	if (first < 0)
		return;
	rd->modes[0] = udi_x_dmt[first];
	rd->modes[0].flags |= UDI_X_DISPLAY_MODE_PREFERRED;
	rd->n_modes = 1;
	for (i = 0; i < UDI_X_DMT_N; i++)
		if (mode_fits(rd, udi_x_dmt[i].hdisplay, udi_x_dmt[i].vdisplay))
			rd->n_modes = udi_x_mode_add(rd->modes, rd->n_modes, MAX_MODES,
						     &udi_x_dmt[i]);
}

static void
serve_connector(rdata_t *rd, udi_x_display_conn_cb_t *cb)
{
	cb->edid_buf = NULL;
	if (cb->connector != 0) {
		finish(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	cb->type = UDI_X_DISPLAY_CONN_VIRTUAL;
	cb->status = UDI_X_DISPLAY_CONNECTED;
	cb->flags = rd->lit ? UDI_X_DISPLAY_CONN_ACTIVE : 0;
	cb->pipe_mask = 1;
	cb->width_mm = cb->height_mm = 0;
	cb->n_modes = (udi_ubit16_t)rd->n_modes;
	cb->backlight_max = cb->backlight = 0;
	cb->epoch = 1;				/* the list never changes */
	cb->sink_id = 0;
	cb->link_status = UDI_X_DISPLAY_LINK_GOOD;
	cb->subpixel = UDI_X_DISPLAY_SUBPIXEL_UNKNOWN;
	cb->orientation = UDI_X_DISPLAY_ORIENT_NORMAL;
	finish(rd, UDI_OK);
}

static void
serve_modes(rdata_t *rd, udi_x_display_modes_cb_t *cb)
{
	int i;

	cb->count = 0;
	cb->total = (udi_ubit16_t)rd->n_modes;
	if (cb->connector != 0) {
		finish(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	for (i = cb->start; i < rd->n_modes && cb->count < UDI_X_DISPLAY_MODES_PER_CB; i++)
		cb->mode[cb->count++] = rd->modes[i];
	finish(rd, UDI_OK);
}

/* ---- modeset ------------------------------------------------------------------------------ */

static void
modeset_undone(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK)
		rd->on = rd->lit = FALSE;
	finish(rd, UDI_STAT_NOT_SUPPORTED);
}

static void
modeset_done(rdata_t *rd, udi_status_t st)
{
	udi_x_display_modeset_cb_t *cb = UDI_MCB(rd->q[0], udi_x_display_modeset_cb_t);

	if (st == UDI_OK) {
		rd->lit = TRUE;
		cb->pitch = rd->pitch;
		cb->pipe = 0;
	} else if (st == UDI_STAT_NOT_SUPPORTED) {
		/* the device said no: back to what it showed before */
		if (rd->on) {
			program(rd, rd->w, rd->h, modeset_undone);
			return;
		}
		s_begin(rd);
		s_set(rd, SVGA_REG_ENABLE, 0);
		run(rd, rd->io, modeset_undone);
		return;
	} else
		rd->on = rd->lit = FALSE;
	finish(rd, st);
}

static void
off_done(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK) {
		rd->black = TRUE;
		rd->lit = FALSE;
	} else if (st != UDI_STAT_TERMINATED)
		fifo_failed(rd);
	finish(rd, st);
}

/*
 * Off. Disabling the device would bring its VGA back, which then shows the
 * client's pixels as text. And it does not have to blank anything: QEMU
 * leaves the last picture on the screen. So draw a black one.
 */
static void
off_step(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t left = rd->pitch * rd->h - rd->at;

	if (st == UDI_OK && rd->child_unbind != NULL)
		st = UDI_STAT_TERMINATED;
	if (st != UDI_OK) {
		off_done(rd, st);
		return;
	}
	if (left == 0) {
		post_all(rd, off_done);
		return;
	}
	if (left > FILL_BYTES)
		left = FILL_BYTES;
	s_begin(rd);
	s_op(rd, OP_FILL, rd->at, 0, left / 4);
	rd->at += left;
	run(rd, rd->fb, off_step);
}

static void
serve_modeset(rdata_t *rd, udi_x_display_modeset_cb_t *cb)
{
	const udi_ubit32_t w = cb->mode.hdisplay, h = cb->mode.vdisplay;

	if (cb->connector != 0) {
		finish(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->flags & UDI_X_DISPLAY_MODESET_OFF) {
		if (!rd->on || rd->black) {
			finish(rd, UDI_OK);
			return;
		}
		rd->at = 0;
		off_step(rd, UDI_OK);
		return;
	}
	if (cb->format != UDI_X_DISPLAY_FMT_XRGB8888 || cb->width != w || cb->height != h ||
	    !mode_fits(rd, w, h)) {
		finish(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	/* the device decides where the picture starts, and its pitch */
	if (cb->fb_offset != 0 || (cb->pitch != 0 && cb->pitch != w * 4)) {
		finish(rd, UDI_STAT_INVALID_STATE);
		return;
	}
	program(rd, w, h, modeset_done);
}

/* ---- flush --------------------------------------------------------------------------------- */

static void
flush_done(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK && st != UDI_STAT_TERMINATED)
		fifo_failed(rd);
	finish(rd, st);
}

/*
 * Copy pixels into the framebuffer, as many as the script's memory holds: an
 * entry for each row, or part of a row. After the last one, send the UPDATEs.
 */
static void
flush_step(rdata_t *rd, udi_status_t st)
{
	udi_x_display_flush_cb_t *cb = UDI_MCB(rd->q[0], udi_x_display_flush_cb_t);
	udi_x_display_rect_t *r;
	udi_ubit32_t data = VM_DATA, n, i;
	udi_ubit8_t *b;

	if (st == UDI_OK && rd->child_unbind != NULL)
		st = UDI_STAT_TERMINATED;
	if (st != UDI_OK) {
		flush_done(rd, st);
		return;
	}
	s_begin(rd);
	while (cb->data_buf != NULL && rd->rect < cb->n_rects) {
		r = &cb->rect[rd->rect];
		n = r->w - rd->col;
		if (n > (VM_MEMSIZE - data) / 4)
			n = (VM_MEMSIZE - data) / 4;
		if (n == 0 || rd->n == VM_MAX_ENTRIES)
			break;
		udi_buf_read(cb->data_buf, rd->at, n * 4, (char *)rd->mem + data);
		/* The pixels are little-endian, and COPY takes numbers. */
		for (i = 0; i < n; i++) {
			b = (udi_ubit8_t *)rd->mem + data + i * 4;
			rd->mem[data / 4 + i] = b[0] | (udi_ubit32_t)b[1] << 8 |
				(udi_ubit32_t)b[2] << 16 | (udi_ubit32_t)b[3] << 24;
		}
		s_op(rd, OP_COPY, (r->y + rd->row) * rd->pitch + (r->x + rd->col) * 4UL,
		     data, n);
		data += n * 4;
		rd->at += n * 4;
		rd->col += n;
		if (rd->col < r->w)
			continue;
		rd->col = 0;
		if (++rd->row == r->h) {
			rd->row = 0;
			rd->rect++;
		}
	}
	if (rd->n != 0) {
		run(rd, rd->fb, flush_step);
		return;
	}
	rd->n_cmd = 0;
	for (i = 0; i < cb->n_rects; i++)
		cmd_update(rd, cb->rect[i].x, cb->rect[i].y, cb->rect[i].w, cb->rect[i].h);
	post(rd, flush_done);
}

static void
serve_flush(rdata_t *rd, udi_x_display_flush_cb_t *cb)
{
	udi_ubit32_t left = 0, n, i;
	udi_x_display_rect_t *r;

	if (cb->connector != 0 || cb->n_rects == 0 || cb->n_rects > UDI_X_DISPLAY_MAX_RECTS) {
		finish(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (!rd->lit) {
		finish(rd, UDI_STAT_INVALID_STATE);
		return;
	}
	if (cb->data_buf != NULL)
		left = cb->data_buf->buf_size;
	for (i = 0; i < cb->n_rects; i++) {
		r = &cb->rect[i];
		if (r->w == 0 || r->h == 0 || (udi_ubit32_t)r->x + r->w > rd->w ||
		    (udi_ubit32_t)r->y + r->h > rd->h) {
			finish(rd, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		n = (udi_ubit32_t)r->w * r->h * 4;
		if (cb->data_buf == NULL)
			continue;
		if (n > left) {
			finish(rd, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		left -= n;
	}
	rd->rect = rd->row = rd->col = rd->at = 0;
	flush_step(rd, UDI_OK);
}

static void
q_serve(rdata_t *rd)
{
	udi_cb_t *gcb = rd->q[0];

	switch (rd->kind[0]) {
	case Q_CONN:
		serve_connector(rd, UDI_MCB(gcb, udi_x_display_conn_cb_t));
		break;
	case Q_MODES:
		serve_modes(rd, UDI_MCB(gcb, udi_x_display_modes_cb_t));
		break;
	case Q_MODESET:
		serve_modeset(rd, UDI_MCB(gcb, udi_x_display_modeset_cb_t));
		break;
	case Q_FLUSH:
		serve_flush(rd, UDI_MCB(gcb, udi_x_display_flush_cb_t));
		break;
	case Q_FLIP:
		finish(rd, UDI_MCB(gcb, udi_x_display_flip_cb_t)->connector != 0 ?
		       UDI_STAT_NOT_UNDERSTOOD : UDI_STAT_NOT_SUPPORTED);
		break;
	default:
		/* no backlight and no vblank. DPMS would have to keep the
		 * picture somewhere while the screen is black. */
		finish(rd, UDI_MCB(gcb, udi_x_display_ctrl_cb_t)->connector != 0 ?
		       UDI_STAT_NOT_UNDERSTOOD : UDI_STAT_NOT_SUPPORTED);
		break;
	}
}

/* ---- udi_x_display provider ops --------------------------------------------------------------- */

static void
disp_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
disp_bind_req(udi_x_display_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->fw_buf != NULL)			/* it travels one way */
		udi_buf_free(cb->fw_buf);
	cb->fw_buf = NULL;
	if (cb->meta_version != UDI_X_DISPLAY_VERSION) {
		cb->meta_version = UDI_X_DISPLAY_VERSION;
		udi_x_display_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	cb->max_req = QLEN;
	cb->n_ind = 0;
	cb->instance_flags = 0;
	cb->caps = UDI_X_DISPLAY_CAP_FB_MAPPABLE | UDI_X_DISPLAY_CAP_NEEDS_FLUSH |
		   UDI_X_DISPLAY_CAP_FLUSH_DATA;
	cb->formats = UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_XRGB8888);
	cb->fb_offset = 0;
	cb->fb_size = rd->fb_len;
	cb->fb_region = UDI_X_REGION_NONE;
	cb->max_width = (udi_ubit16_t)rd->max_w;
	cb->max_height = (udi_ubit16_t)rd->max_h;
	cb->pitch_align = 32;			/* 8 pixels, see mode_fits() */
	cb->vendor_id = rd->vendor;
	cb->device_id = rd->device;
	cb->n_connectors = 1;
	cb->n_pipes = 1;
	cb->fb_regset = UDI_PCI_BAR_1;
	cb->fb_flags = UDI_X_DISPLAY_FB_WC;
	cb->n_planes = 1;
	cb->reserved = 0;
	udi_x_display_bind_ack(cb, UDI_OK);
}

/* The picture stays on the screen, for whoever comes next. */
static void
disp_unbind_req(udi_x_display_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	rd->child_unbind = cb;
	q_terminate(rd, rd->busy && rd->qn > 0 ? 1 : 0);
	kick(rd);
}

static void
disp_connector_req(udi_x_display_conn_cb_t *cb)
{
	q_put(UDI_GCB(cb), Q_CONN);
}

static void
disp_modes_req(udi_x_display_modes_cb_t *cb)
{
	q_put(UDI_GCB(cb), Q_MODES);
}

static void
disp_modeset_req(udi_x_display_modeset_cb_t *cb)
{
	q_put(UDI_GCB(cb), Q_MODESET);
}

static void
disp_flip_req(udi_x_display_flip_cb_t *cb)
{
	q_put(UDI_GCB(cb), Q_FLIP);
}

static void
disp_flush_req(udi_x_display_flush_cb_t *cb)
{
	q_put(UDI_GCB(cb), Q_FLUSH);
}

static void
disp_ctrl_req(udi_x_display_ctrl_cb_t *cb)
{
	q_put(UDI_GCB(cb), Q_CTRL);
}

static void
disp_event_res(udi_x_display_event_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));		/* none is ever sent */
}

/* ---- bind, in the order of the functions --------------------------------------------------------- */

static void
bind_end(rdata_t *rd, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees all. */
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
	rd->cfg = rd->io = rd->fb = rd->fifo = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
map(rdata_t *rd, udi_pio_map_call_t *then, udi_ubit32_t regset, udi_ubit32_t len,
    udi_ubit16_t attributes)
{
	udi_pio_map(then, rd->bus_gcb, regset, 0, len, vm_list, NELEM(vm_list),
		    (udi_ubit16_t)(UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER | attributes),
		    0, 0);
}

static void
got_fifo(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->fifo = h;
	bind_end(rd, UDI_OK);
}

static void
got_fb(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->fb = h;
	map(rd, got_fifo, UDI_PCI_BAR_2, rd->fifo_max, 0);
}

/* Can a memory BAR at this address have len bytes? A BAR is aligned to its
 * size, so this catches a size register that is far off. */
static int
bar_holds(udi_ubit32_t bar, udi_ubit32_t len)
{
	udi_ubit32_t size = 4096;

	while (size < len && size != 0x80000000UL)
		size <<= 1;
	return size >= len && ((bar & ~0xFUL) & (size - 1)) == 0;
}

static void
probed(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t id = s_val(rd, 3), vram = s_val(rd, 9), fb = s_val(rd, 11);
	udi_ubit32_t mem = s_val(rd, 13);

	if (st != UDI_OK) {
		bind_end(rd, st);
		return;
	}
	if (id != SVGA_ID_2) {
		udi_debug_printf("vmsvga: device ID %08x, not version 2\n", (unsigned)id);
		bind_end(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->max_w = s_val(rd, 5) < MAX_SIDE ? s_val(rd, 5) : MAX_SIDE;
	rd->max_h = s_val(rd, 7) < MAX_SIDE ? s_val(rd, 7) : MAX_SIDE;
	if (fb > vram)
		fb = vram;
	/* more than the largest mode is of no use */
	rd->fb_len = rd->max_w * rd->max_h * 4 < fb ? rd->max_w * rd->max_h * 4 : fb & ~3UL;
	rd->fifo_max = mem < FIFO_MAP ? mem & ~3UL : FIFO_MAP;
	build_modes(rd);
	udi_debug_printf("vmsvga: capabilities %08x, %u KiB of video memory, FIFO %u KiB, "
			 "max %ux%u, %d modes\n", (unsigned)s_val(rd, 15),
			 (unsigned)(fb >> 10), (unsigned)(mem >> 10), (unsigned)rd->max_w,
			 (unsigned)rd->max_h, rd->n_modes);
	if (rd->n_modes == 0 || rd->fifo_max < SVGA_FIFO_START + SVGA_FIFO_LEAST ||
	    !bar_holds(rd->bar[1], rd->fb_len) || !bar_holds(rd->bar[2], rd->fifo_max)) {
		udi_debug_printf("vmsvga: no mode fits, or no usable FIFO\n");
		bind_end(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	map(rd, got_fb, UDI_PCI_BAR_1, rd->fb_len, 0);
}

static void
got_io(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->io = h;
	s_begin(rd);
	s_set(rd, SVGA_REG_ID, SVGA_ID_2);	/* the FIFO needs this version */
	s_get(rd, SVGA_REG_ID);			/* 3 */
	s_get(rd, SVGA_REG_MAX_WIDTH);		/* 5 */
	s_get(rd, SVGA_REG_MAX_HEIGHT);		/* 7 */
	s_get(rd, SVGA_REG_VRAM_SIZE);		/* 9 */
	s_get(rd, SVGA_REG_FB_SIZE);		/* 11 */
	s_get(rd, SVGA_REG_MEM_SIZE);		/* 13 */
	s_get(rd, SVGA_REG_CAPS);		/* 15 */
	run(rd, rd->io, probed);
}

static void
got_ids(rdata_t *rd, udi_status_t st)
{
	int i;

	if (st != UDI_OK) {
		bind_end(rd, st);
		return;
	}
	rd->vendor = (udi_ubit16_t)s_val(rd, 0);
	rd->device = (udi_ubit16_t)(s_val(rd, 0) >> 16);
	for (i = 0; i < 3; i++)
		rd->bar[i] = s_val(rd, 1 + i);
	/* I/O, and two 32-bit memory ranges */
	if ((rd->bar[0] & 3) != 1 || rd->bar[0] < 16 || (rd->bar[1] & 7) != 0 ||
	    rd->bar[1] < 16 || (rd->bar[2] & 7) != 0 || rd->bar[2] < 16) {
		udi_debug_printf("vmsvga: BARs %08x %08x %08x\n", (unsigned)rd->bar[0],
				 (unsigned)rd->bar[1], (unsigned)rd->bar[2]);
		bind_end(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	map(rd, got_io, UDI_PCI_BAR_0, SVGA_IO_LEN, UDI_PIO_UNALIGNED);
}

static void
got_cfg(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->cfg = h;
	s_begin(rd);
	s_op(rd, OP_READ, 0x00, 0, 0);
	s_op(rd, OP_READ, 0x10, 0, 0);
	s_op(rd, OP_READ, 0x14, 0, 0);
	s_op(rd, OP_READ, 0x18, 0, 0);
	run(rd, rd->cfg, got_ids);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	map(rd, got_cfg, UDI_PCI_CONFIG_SPACE, 64, 0);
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
	udi_mem_alloc(got_mem, gcb, VM_MEMSIZE, UDI_MEM_MOVABLE);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	udi_dma_constraints_free(constraints);	/* no DMA */
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_end(rd, st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));		/* never sent */
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));		/* never sent */
}

/* ---- management ------------------------------------------------------------------------------------ */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		cb->attr_valid_length = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_DISP);
		break;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		break;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		break;
	}
}

/* The client is gone, and with it every request and timer. */
static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	if (rd->cfg != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->cfg);
	if (rd->io != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->io);
	if (rd->fb != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->fb);
	if (rd->fifo != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->fifo);
	rd->cfg = rd->io = rd->fb = rd->fifo = UDI_NULL_PIO_HANDLE;
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->gcb != NULL)
		udi_cb_free(rd->gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	rd->mem = NULL;
	rd->gcb = rd->timer_gcb = rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_cb_free(UDI_GCB(cb));
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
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
	udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init --------------------------------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};
static udi_x_display_provider_ops_t disp_ops = {
	disp_channel_event_ind, disp_bind_req, disp_unbind_req, disp_connector_req,
	disp_modes_req, disp_modeset_req, disp_flip_req, disp_flush_req, disp_ctrl_req,
	disp_event_res
};
static udi_ubit8_t op_flags[10] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 0, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_DEV, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_DISP, META_DISP, UDI_X_DISPLAY_PROVIDER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&disp_ops, op_flags },
	{ 0, 0, 0, 0, NULL, NULL }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ 0, 0, 0, 0, 0, NULL }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0, 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
