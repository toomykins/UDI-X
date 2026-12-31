/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_qxl/qxl.c -- UDI display driver for QEMU's QXL adapters, a
 * udi_x_display provider with one connector. qxl_hw.h describes the device,
 * PROVENANCE.md names the sources. One region, strict C90.
 *
 * QXL has no scanout registers. The guest creates a "primary surface" and
 * sends drawing commands, which a SPICE server in the host carries out on the
 * surface and passes on to its remote client. So the framebuffer of
 * udi_x_display is another part of the adapter's RAM, and a mode set, a flip
 * and a flush are commands that copy from there to the primary surface:
 *
 *	BAR 0:	primary surface | framebuffer | commands | RAM header
 *
 * Each batch of commands ends with an asynchronous UPDATE_AREA. When that is
 * done the pixels are on the surface, and the request is answered. The device
 * uses no memory of the guest, only its own.
 *
 * Structure: everything that takes time is a "step". A step builds a script,
 * a list of block copies between script memory and a BAR, and names the step
 * that follows. pump() runs the steps, one after the other, and picks the next
 * piece of work when there is none.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_X_DISPLAY_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_display.h>
#include "qxl_hw.h"

#define META_BUS	1
#define META_DISP	2

#define OPS_BUS		1
#define OPS_DISP	2
#define OPS_INTR	3

#define CB_BUS_BIND	1
#define CB_INTR_ATTACH	2
#define CB_INTR_EVENT	3
#define CB_INTR_DETACH	4
#define CB_GCB		5
#define CB_EVENT	6

#define EVENT_CBS	2
#define QUEUE		8		/* max_req */
#define MAX_SIZES	48
#define MAX_DIM		16384		/* so that BPP * w * h fits 32 bits */
#define MAX_PITCH	65536UL

/*
 * The commands' part of the RAM. The device looks at whole rows of a bitmap,
 * so the last row of a rectangle can extend past the framebuffer by less than
 * a pitch. That much has to follow.
 */
#define OBJ_AREA	MAX_PITCH
#define OBJ_SIZE	256UL		/* a drawing command and its image */
#define OBJ_IMAGE	DR_SIZE
#define OBJECTS		24		/* fewer than the 32 that the device
					   collects before it returns any */
#define OBJ_MONITORS	(OBJECTS * OBJ_SIZE)

/*
 * A SPICE server gives up on a stalled client after 30 s, and commands can
 * wait for that. The timer looks for lost interrupts once a second. But the
 * device keeps released commands to itself until it has 32 or is asked again,
 * so while the driver needs one it asks more often.
 */
#define WAIT_MAX	40000		/* ms */
#define WAIT_EVENT	1000
#define WAIT_RELEASE	20

/* ---- PIO -------------------------------------------------------------------- */

/*
 * The script memory: the first entry's offset, then entries of four words, then
 * data. An entry copies `count' units between the BAR, from `offset' on, and
 * the script memory at `data'.
 */
#define VM_SIZE		16384
#define VM_ENTRIES	126
#define VM_DATA		2048

#define OP_END		0
#define OP_OUT1		1
#define OP_OUT4		2
#define OP_IN4		3

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R6	UDI_PIO_R6
#define R7	UDI_PIO_R7
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define LDM(ra, rd)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (ra), B4, (rd) }
#define STM(ra, rs)	{ UDI_PIO_STORE + UDI_PIO_MEM + (ra), B4, (rs) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* op - 1: go to label n if that is 0 */
#define CASE(n)		ADDI(R0, 0xFFFF), SKIPNZ(R0), BR(n)
#define COPY(how, unit)	{ UDI_PIO_REP_##how##_IND, unit, \
			  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R2, 1, R1, 1, R3) }

static udi_pio_trans_t vm_list[] = {
	IMM(R6, 0),
	LDM(R6, R7),
	LABEL(8),
	{ UDI_PIO_STORE + UDI_PIO_DIRECT + R6, B4, R7 },	/* R6 = R7 */
	LDM(R6, R0),
	SKIPNZ(R0), BR(20),
	ADDI(R6, 4), LDM(R6, R1),
	ADDI(R6, 4), LDM(R6, R2),
	ADDI(R6, 4), LDM(R6, R3),
	ADDI(R7, 16),
	CASE(21), CASE(22), CASE(23),
	ENDI(1),
	LABEL(21), COPY(OUT, B1), BR(8),
	LABEL(22), COPY(OUT, B4), BR(8),
	LABEL(23), COPY(IN, B4), BR(8),
	LABEL(20), ENDI(0)
};

/* Configuration space, for the driver. */
#define L_IDENTIFY	1	/* words: revision, BARs 0, 2 and 3 */
#define L_INTX_ON	2
#define CFG_GET(w, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B4, (reg) }, \
			IMM(R6, 4 * (w)), STM(R6, R0)

static udi_pio_trans_t cfg_list[] = {
	LABEL(L_IDENTIFY),
	CFG_GET(0, CFG_REVISION),
	CFG_GET(1, CFG_BAR0),
	CFG_GET(2, CFG_BAR0 + 8),
	CFG_GET(3, CFG_BAR0 + 12),
	ENDI(0),
	LABEL(L_INTX_ON),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B2, CFG_COMMAND },
	{ UDI_PIO_AND_IMM + R0, B2, (udi_ubit16_t)(0xFFFF & ~CMD_INTX_OFF) },
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, B2, CFG_COMMAND },
	ENDI(0)
};

/*
 * Interrupt preprocessing. Whether QXL interrupts can be read in one BAR, and
 * it stops after a write to another, but a trans list reaches only one. Both
 * can be done in configuration space: the status register shows INTx, and the
 * command register switches it off. The driver switches it on again when it has
 * dealt with the cause. An interrupt is not ours while it is off.
 */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B2, CFG_STATUS },
	{ UDI_PIO_AND_IMM + R0, B2, STS_INTX },
	{ UDI_PIO_CSKIP + R0, B2, UDI_PIO_NZ }, BR(9),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B2, CFG_COMMAND },
	{ UDI_PIO_LOAD_IMM + R1, B2, CMD_INTX_OFF },
	{ UDI_PIO_AND + R1, B2, R0 },
	{ UDI_PIO_CSKIP + R1, B2, UDI_PIO_Z }, BR(9),
	{ UDI_PIO_OR_IMM + R0, B2, CMD_INTX_OFF },
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, B2, CFG_COMMAND },
	ENDI(0),
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state -------------------------------------------------------------------- */

struct rdata;
typedef void step_t(struct rdata *rd);

/*
 * What the primary surface shows. Pixels are always XRGB8888: SPICE has RGB565
 * surfaces, but its 16-bit bitmaps have five bits of green.
 */
#define BPP		4

typedef struct {
	udi_ubit32_t	off, pitch;	/* in the framebuffer */
	udi_ubit16_t	w, h;
} scan_t;

enum { Q_CONN, Q_MODES, Q_MODESET, Q_FLIP, Q_FLUSH, Q_CTRL };

typedef struct rdata {
	udi_init_context_t init_context;

	/* resources */
	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;		/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_ubit32_t	*mem;			/* script memory */
	udi_pio_handle_t cfg, rom, ram, io;
	udi_pio_handle_t intr_cfg;		/* until the interrupt is attached */
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_boolean_t	running, quiet;
	udi_mgmt_cb_t	*unbind;

	/* scripts and steps */
	udi_ubit16_t	n;
	udi_ubit32_t	used;
	step_t		*step;			/* when the script has ended */
	udi_boolean_t	busy, bad, pumping;
	udi_boolean_t	active;			/* in the middle of something */

	/* interrupts and time */
	udi_ubit32_t	wait;			/* INT_*: the device works */
	step_t		*then;			/* when it is done */
	udi_boolean_t	event, expired, late, timer_on;
	udi_ubit16_t	waited;			/* ms */
	udi_ubit32_t	seen;
	udi_boolean_t	muted;
	udi_ubit32_t	n_intr, n_late;

	/* the adapter; offsets are in BAR 0 */
	udi_ubit8_t	rev, slot, gen;
	udi_ubit32_t	bar0, modes_at;
	udi_ubit32_t	surf, surf_size;	/* the primary surface */
	udi_ubit32_t	fb, fb_size;
	udi_ubit32_t	objects;
	udi_ubit32_t	header;
	udi_boolean_t	ready;			/* reset, and its RAM is known */
	udi_boolean_t	native;			/* there is a primary surface */
	udi_ubit32_t	cmd_prod, release_cons, in_use, image_id;

	/* the connector */
	udi_ubit16_t	size[MAX_SIZES][2];
	udi_ubit16_t	n_sizes, max_w, max_h;
	udi_ubit16_t	want_w, want_h;		/* of the remote client, or 0 */
	udi_ubit32_t	epoch;
	udi_boolean_t	hurt;			/* the device said so */
	udi_boolean_t	monitors;		/* look at ROM_MONITORS */
	udi_ubit8_t	rom_size[MON_READ];	/* what was there last */

	/* scanout */
	scan_t		now, next;
	udi_boolean_t	lit, dark;		/* a mode is set; DPMS is off */
	udi_boolean_t	recovering;
	step_t		*programmed;
	udi_boolean_t	black;

	/* drawing */
	scan_t		d_scan;
	udi_x_display_rect_t d_rect[UDI_X_DISPLAY_MAX_RECTS];
	udi_ubit8_t	d_n;
	udi_boolean_t	d_black;
	step_t		*drawn;

	/* requests: q[0] is served first */
	udi_cb_t	*q[QUEUE];
	udi_ubit8_t	kind[QUEUE], qn;
	udi_boolean_t	serving;
	udi_x_display_bind_cb_t *child_bind, *child_unbind;
	udi_x_display_event_cb_t *event_cb;
	udi_boolean_t	event_out, hotplug;
	udi_ubit32_t	f_rect, f_row, f_col, f_at;	/* of a flush */
} rdata_t;

static void pump(rdata_t *rd);
static void trouble(rdata_t *rd, const char *why);
static void finish(rdata_t *rd, udi_status_t st);
static void new_size(rdata_t *rd);
static void draw_go(rdata_t *rd);
static void bind_done(rdata_t *rd);

/* ---- little-endian fields ------------------------------------------------------- */

static udi_ubit32_t
get16(const udi_ubit8_t *p)
{
	return p[0] | (udi_ubit32_t)p[1] << 8;
}

static udi_ubit32_t
get32(const udi_ubit8_t *p)
{
	return get16(p) | get16(p + 2) << 16;
}

static void
put16(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)(v & 0xFF);
	p[1] = (udi_ubit8_t)(v >> 8 & 0xFF);
}

static void
put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	put16(p, v);
	put16(p + 2, v >> 16);
}

/* The device's address of its RAM at `at': slot, generation and offset. */
static void
put_addr(rdata_t *rd, udi_ubit8_t *p, udi_ubit32_t at)
{
	put32(p, at);
	put32(p + 4, (udi_ubit32_t)rd->slot << 24 | (udi_ubit32_t)rd->gen << 16);
}

static void
put_rect(udi_ubit8_t *p, udi_ubit32_t x, udi_ubit32_t y, udi_ubit32_t w,
	 udi_ubit32_t h)
{
	put32(p + RECT_TOP, y);
	put32(p + RECT_LEFT, x);
	put32(p + RECT_BOTTOM, y + h);
	put32(p + RECT_RIGHT, x + w);
}

/* ---- scripts ---------------------------------------------------------------------- */

static void
begin(rdata_t *rd)
{
	rd->n = 0;
	rd->used = VM_DATA;
}

/* Add a copy of size bytes at `off' of the BAR. Returns their place in the
 * script memory: to fill in now, or to read in the next step. Data to write
 * starts as zeros. */
static udi_ubit8_t *
add(rdata_t *rd, udi_ubit32_t op, udi_ubit32_t off, udi_ubit32_t size)
{
	udi_ubit32_t *e = rd->mem + 4 + 4 * rd->n;
	udi_ubit8_t *p = (udi_ubit8_t *)rd->mem + rd->used;

	udi_assert(rd->n < VM_ENTRIES && size != 0 && size <= VM_SIZE - rd->used);
	udi_memset(p, 0, size);
	e[0] = op;
	e[1] = off;
	e[2] = rd->used;
	e[3] = op == OP_OUT1 ? size : size / 4;
	rd->n++;
	rd->used += (size + 3) & ~(udi_ubit32_t)3;
	return p;
}

/* The data of entry i. */
static const udi_ubit8_t *
got(rdata_t *rd, int i)
{
	return (udi_ubit8_t *)rd->mem + rd->mem[4 + 4 * i + 2];
}

/* The script memory holds bytes in the device's order, but PIO copies numbers.
 * On a big-endian processor, turn the bytes of each word around. */
static void
reorder(rdata_t *rd, udi_boolean_t in)
{
	static const udi_ubit16_t one = 1;
	udi_ubit32_t *e, i;
	udi_ubit8_t *p;

	if (*(const udi_ubit8_t *)&one == 1)
		return;
	for (e = rd->mem + 4; e[0] != OP_END; e += 4) {
		if (e[0] != (in ? OP_IN4 : OP_OUT4))
			continue;
		p = (udi_ubit8_t *)rd->mem + e[2];
		for (i = 0; i < e[3]; i++, p += 4)
			*(udi_ubit32_t *)p = get32(p);
	}
}

static void
ran(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	rd->busy = FALSE;
	rd->bad = st != UDI_OK || result != 0;
	pump(rd);
}

/* Run the script, then the step. The last thing that a step does. */
static void
run(rdata_t *rd, udi_pio_handle_t h, step_t *step)
{
	rd->mem[0] = 16;
	rd->mem[4 + 4 * rd->n] = OP_END;
	reorder(rd, FALSE);
	rd->busy = TRUE;
	rd->step = step;
	udi_pio_trans(ran, rd->io_gcb, h, 0, NULL, rd->mem);
}

static void
run_cfg(rdata_t *rd, udi_index_t label, step_t *step)
{
	rd->mem[4] = OP_END;			/* nothing to reorder */
	rd->busy = TRUE;
	rd->step = step;
	udi_pio_trans(ran, rd->io_gcb, rd->cfg, label, NULL, rd->mem);
}

/* ---- waiting for the device ---------------------------------------------------------- */

static void
tick(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	rd->expired = TRUE;
	pump(rd);
}

static void
start_timer(rdata_t *rd)
{
	udi_ubit32_t ms = rd->wait == INT_DISPLAY ? WAIT_RELEASE : WAIT_EVENT;
	udi_time_t t;

	rd->waited += (udi_ubit16_t)ms;
	t.seconds = ms / 1000;
	t.nanoseconds = ms % 1000 * 1000000;
	rd->timer_on = TRUE;
	udi_timer_start(tick, rd->timer_gcb, t);
}

static void
stop_timer(rdata_t *rd)
{
	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = rd->expired = FALSE;
}

/* Run a script of I/O port writes that makes the device raise one of `events'
 * later, then the step. */
static void
start(rdata_t *rd, udi_ubit32_t events, step_t *then)
{
	rd->wait = events;
	rd->then = then;
	rd->waited = 0;
	start_timer(rd);
	run(rd, rd->io, NULL);
}

/* One command without anything else. */
static void
command(rdata_t *rd, udi_ubit32_t port, udi_ubit32_t value, step_t *then)
{
	begin(rd);
	*add(rd, OP_OUT1, port, 1) = (udi_ubit8_t)value;
	start(rd, INT_IO_CMD, then);
}

/*
 * An interrupt, or the timer: look at the pending bits. The device sets them at
 * any time and there is no atomic way to clear them. So they are only cleared
 * when no command is running. A new window size can still come just then, so
 * the driver compares ROM_MONITORS after each time.
 *
 * An event that nobody waits for now stays pending. It is masked while the
 * device computes the interrupt line, and then unmasked: the line only changes
 * with the next event, and the device throws a new window size away while
 * INT_MONITORS is masked.
 */
static udi_ubit32_t
all_events(rdata_t *rd)
{
	return INT_DISPLAY | INT_IO_CMD | INT_ERROR |
	       (rd->rev >= REV_MONITORS ? INT_MONITORS : 0);
}

static void
act(rdata_t *rd)
{
	udi_ubit32_t p = rd->seen;
	udi_boolean_t late = rd->late;

	if (rd->wait == 0) {
		if (p & INT_ERROR)
			rd->hurt = TRUE;
	} else if (p & INT_ERROR) {
		trouble(rd, "the device reports an error");
	} else if (p & rd->wait) {
		if (late && rd->wait != INT_DISPLAY) {
			rd->n_late++;
			udi_debug_printf("udi_qxl: done, but no interrupt came\n");
		}
		stop_timer(rd);
		rd->wait = 0;
		rd->step = rd->then;
	} else if (late) {
		if (rd->waited >= WAIT_MAX) {
			trouble(rd, "the device does not answer");
			return;
		}
		start_timer(rd);
		/* Ask for released commands once more. */
		if (rd->wait == INT_DISPLAY)
			rd->step = rd->then;
	}
}

static void
unmuted(rdata_t *rd)
{
	run_cfg(rd, L_INTX_ON, act);
}

static void
irq_updated(rdata_t *rd)
{
	if (!rd->muted) {
		unmuted(rd);
		return;
	}
	begin(rd);
	put32(add(rd, OP_OUT4, rd->header + RAM_INT_MASK, 4), all_events(rd));
	run(rd, rd->ram, unmuted);
}

static void
dismissed(rdata_t *rd)
{
	begin(rd);
	(void)add(rd, OP_OUT1, IO_UPDATE_IRQ, 1);
	run(rd, rd->io, irq_updated);
}

static void
looked(rdata_t *rd)
{
	udi_ubit32_t p = get32(got(rd, 0)), mask = all_events(rd);

	begin(rd);
	rd->seen = p;
	rd->muted = FALSE;
	if (rd->wait != 0 && !(p & (rd->wait | INT_ERROR))) {
		rd->muted = (p & mask) != 0;
		mask &= ~p;
	} else {
		rd->monitors = rd->rev >= REV_MONITORS;
		(void)add(rd, OP_OUT4, rd->header + RAM_INT_PENDING, 4);
	}
	put32(add(rd, OP_OUT4, rd->header + RAM_INT_MASK, 4), mask);
	run(rd, rd->ram, dismissed);
}

static void
look(rdata_t *rd)
{
	rd->late = rd->expired && !rd->event;
	rd->event = FALSE;
	if (rd->expired && !rd->late)
		start_timer(rd);		/* give the interrupt's result a turn */
	rd->expired = FALSE;
	begin(rd);
	(void)add(rd, OP_IN4, rd->header + RAM_INT_PENDING, 4);
	run(rd, rd->ram, looked);
}

/* ---- released commands --------------------------------------------------------------- */

/*
 * The device returns commands as linked lists: a ring item is the first one's
 * identifier, and the start of each command holds the next one's.
 */
static void reclaim(rdata_t *rd);

static void
armed(rdata_t *rd)
{
	if (get32(got(rd, 1)) != rd->release_cons) {
		reclaim(rd);			/* something came meanwhile */
		return;
	}
	begin(rd);
	(void)add(rd, OP_OUT1, IO_NOTIFY_OOM, 1);
	if (rd->wait != 0) {			/* once more: the time runs on */
		run(rd, rd->io, NULL);
		return;
	}
	start(rd, INT_DISPLAY, reclaim);
}

static void
reclaimed(rdata_t *rd)
{
	const udi_ubit8_t *ring = got(rd, 0);
	udi_ubit32_t prod = get32(ring + RING_PROD), k, id;

	if (get32(ring + RING_NUM_ITEMS) != RELEASE_RING_SIZE ||
	    prod - rd->release_cons > RELEASE_RING_SIZE) {
		trouble(rd, "bad release ring");
		return;
	}
	begin(rd);				/* the old data stays */
	if (prod == rd->release_cons) {
		put32(add(rd, OP_OUT4, rd->header + RAM_RELEASE_RING +
			  RING_NOTIFY_ON_PROD, 4), prod + 1);
		(void)add(rd, OP_IN4, rd->header + RAM_RELEASE_RING + RING_PROD, 4);
		run(rd, rd->ram, armed);
		return;
	}
	for (; rd->release_cons != prod; rd->release_cons++) {
		id = get32(ring + RING_ITEMS + 8 * (rd->release_cons % RELEASE_RING_SIZE));
		/* Each command is returned once, so this ends. */
		for (; id != 0; id = get32(ring + RING_ITEMS + 8 * RELEASE_RING_SIZE + 8 * k)) {
			k = id - 1;
			if (k >= OBJECTS || !(rd->in_use & 1UL << k)) {
				trouble(rd, "bad release");
				return;
			}
			rd->in_use &= ~(1UL << k);
		}
	}
	/* The ring's data ends far behind this word. */
	rd->used = VM_SIZE - 4;
	put32(add(rd, OP_OUT4, rd->header + RAM_RELEASE_RING + RING_CONS, 4), prod);
	stop_timer(rd);
	rd->wait = 0;
	run(rd, rd->ram, draw_go);
}

static void
reclaim(rdata_t *rd)
{
	udi_ubit32_t k;

	begin(rd);
	(void)add(rd, OP_IN4, rd->header + RAM_RELEASE_RING, RING_ITEMS + 8 * RELEASE_RING_SIZE);
	/* These follow the ring's data in the script memory. */
	for (k = 0; k < OBJECTS; k++)
		(void)add(rd, OP_IN4, rd->objects + k * OBJ_SIZE + DR_RELEASE, 8);
	run(rd, rd->ram, reclaimed);
}

/* ---- drawing -------------------------------------------------------------------------- */

/* Fill in command k: rectangle r of the framebuffer, or of black. */
static void
build(rdata_t *rd, udi_ubit8_t *p, udi_ubit32_t k, const udi_x_display_rect_t *r)
{
	const scan_t *s = &rd->d_scan;
	udi_ubit8_t *im = p + OBJ_IMAGE;

	put32(p + DR_RELEASE, k + 1);
	p[DR_EFFECT] = EFFECT_OPAQUE;
	put_rect(p + DR_BBOX, r->x, r->y, r->w, r->h);
	udi_memset(p + DR_SURFACES_DEST, 0xFF, 12);
	if (rd->d_black) {
		p[DR_TYPE] = DRAW_FILL;
		put32(p + DR_FILL_BRUSH, BRUSH_SOLID);
		put16(p + DR_FILL_ROP, ROP_PUT);
		return;
	}
	p[DR_TYPE] = DRAW_COPY;
	put_addr(rd, p + DR_COPY_IMAGE, rd->objects + k * OBJ_SIZE + OBJ_IMAGE);
	put_rect(p + DR_COPY_AREA, 0, 0, r->w, r->h);
	put16(p + DR_COPY_ROP, ROP_PUT);

	put32(im + IM_ID, IMAGE_DONT_CACHE);
	put32(im + IM_ID + 4, ++rd->image_id);
	put32(im + IM_WIDTH, r->w);
	put32(im + IM_HEIGHT, r->h);
	im[IM_FORMAT] = BITMAP_32BIT;
	im[IM_FLAGS] = BITMAP_DIRECT | BITMAP_UNSTABLE | BITMAP_TOP_DOWN;
	put32(im + IM_X, r->w);
	put32(im + IM_Y, r->h);
	put32(im + IM_STRIDE, s->pitch);
	put_addr(rd, im + IM_DATA, rd->fb + s->off + r->y * s->pitch + r->x * BPP);
}

static void
submitted(rdata_t *rd)
{
	begin(rd);
	(void)add(rd, OP_OUT1, IO_NOTIFY_CMD, 1);
	(void)add(rd, OP_OUT1, IO_UPDATE_AREA_ASYNC, 1);
	start(rd, INT_IO_CMD, rd->drawn);
}

/* Send the commands of rd->d_*, once there is memory for them. */
static void
draw_go(rdata_t *rd)
{
	const udi_x_display_rect_t *r = rd->d_rect;
	udi_ubit32_t i, k, x0 = r->x, y0 = r->y, x1 = 0, y1 = 0;
	udi_ubit8_t *p;

	for (i = k = 0; k < OBJECTS; k++)
		i += !(rd->in_use & 1UL << k);
	if (i < rd->d_n) {
		reclaim(rd);
		return;
	}
	begin(rd);
	for (i = k = 0; i < rd->d_n; i++, r++) {
		while (rd->in_use & 1UL << k)
			k++;
		rd->in_use |= 1UL << k;
		build(rd, add(rd, OP_OUT4, rd->objects + k * OBJ_SIZE, OBJ_SIZE), k, r);
		p = add(rd, OP_OUT4, rd->header + RAM_CMD_RING + RING_ITEMS +
			rd->cmd_prod % CMD_RING_SIZE * 16, 16);
		put_addr(rd, p, rd->objects + k * OBJ_SIZE);
		put32(p + 8, CMD_DRAW);
		rd->cmd_prod++;
		x0 = r->x < x0 ? r->x : x0;
		y0 = r->y < y0 ? r->y : y0;
		x1 = (udi_ubit32_t)r->x + r->w > x1 ? (udi_ubit32_t)r->x + r->w : x1;
		y1 = (udi_ubit32_t)r->y + r->h > y1 ? (udi_ubit32_t)r->y + r->h : y1;
	}
	put_rect(add(rd, OP_OUT4, rd->header + RAM_UPDATE_AREA, RECT_SIZE + 4),
		 x0, y0, x1 - x0, y1 - y0);	/* and surface 0 */
	/* The device may read the ring from here on. */
	put32(add(rd, OP_OUT4, rd->header + RAM_CMD_RING + RING_PROD, 4), rd->cmd_prod);
	run(rd, rd->ram, submitted);
}

/* All of the screen from s, or black. */
static void
draw_all(rdata_t *rd, const scan_t *s, udi_boolean_t black, step_t *then)
{
	rd->d_scan = *s;
	rd->d_rect[0].x = rd->d_rect[0].y = 0;
	rd->d_rect[0].w = s->w;
	rd->d_rect[0].h = s->h;
	rd->d_n = 1;
	rd->d_black = black;
	rd->drawn = then;
	draw_go(rd);
}

/* ---- setting a mode --------------------------------------------------------------------- */

/*
 * program(): show rd->next (or black, with rd->black) from whatever state the
 * adapter is in, then run rd->programmed. The steps, in this order, are reset,
 * reset_now, was_reset, reset_done, slot_given, slot_added and slot_ready,
 * unless the adapter is ready, then destroy, create, create_given, created,
 * config_given, draw_next.
 */
static void
draw_next(rdata_t *rd)
{
	draw_all(rd, &rd->next, rd->black, rd->programmed);
}

static void
config_given(rdata_t *rd)
{
	command(rd, IO_MONITORS_CONFIG_ASYNC, 0, draw_next);
}

static void
created(rdata_t *rd)
{
	udi_ubit8_t *p;

	rd->native = TRUE;
	if (rd->rev < REV_MONITORS) {
		draw_next(rd);
		return;
	}
	/* The size of an earlier driver's screen would stay without this. */
	begin(rd);
	p = add(rd, OP_OUT4, rd->objects + OBJ_MONITORS, MC_SIZE);
	put16(p + MC_COUNT, 1);
	put16(p + MC_MAX, 1);
	put32(p + MC_HEAD_WIDTH, rd->next.w);
	put32(p + MC_HEAD_HEIGHT, rd->next.h);
	put_addr(rd, add(rd, OP_OUT4, rd->header + RAM_MONITORS_CONFIG, 8),
		 rd->objects + OBJ_MONITORS);
	run(rd, rd->ram, config_given);
}

static void
create_given(rdata_t *rd)
{
	command(rd, IO_CREATE_PRIMARY_ASYNC, 0, created);
}

static void
create(rdata_t *rd)
{
	udi_ubit8_t *p;

	rd->native = FALSE;
	begin(rd);
	p = add(rd, OP_OUT4, rd->header + RAM_CREATE_SURFACE, SURF_SIZE);
	put32(p + SURF_WIDTH, rd->next.w);
	put32(p + SURF_HEIGHT, rd->next.h);
	put32(p + SURF_STRIDE, rd->next.w * BPP);
	put32(p + SURF_FORMAT, SURF_FMT_XRGB8888);
	put_addr(rd, p + SURF_MEM, rd->surf);
	run(rd, rd->ram, create_given);
}

static void
slot_ready(rdata_t *rd)
{
	rd->gen = got(rd, 0)[0];
	rd->ready = TRUE;
	if (rd->bound_cb != NULL)
		bind_done(rd);
	else
		create(rd);
}

static void
slot_added(rdata_t *rd)
{
	begin(rd);
	(void)add(rd, OP_IN4, ROM_SLOT_GENERATION, 4);
	run(rd, rd->rom, slot_ready);
}

static void
slot_given(rdata_t *rd)
{
	if (get32(got(rd, 0)) != RAM_MAGIC_VALUE ||
	    get32(got(rd, 1)) != CMD_RING_SIZE ||
	    get32(got(rd, 2)) != RELEASE_RING_SIZE) {
		trouble(rd, "the RAM header is not that of a QXL adapter");
		return;
	}
	command(rd, IO_MEMSLOT_ADD_ASYNC, rd->slot, slot_added);
}

static void
reset_done(rdata_t *rd)
{
	udi_ubit8_t *p;

	udi_memcpy(rd->rom_size, got(rd, 0), MON_READ);
	/* The reset has emptied the rings and masked all interrupts. */
	rd->native = FALSE;
	rd->cmd_prod = rd->release_cons = rd->in_use = 0;
	begin(rd);
	(void)add(rd, OP_IN4, rd->header + RAM_MAGIC, 4);
	(void)add(rd, OP_IN4, rd->header + RAM_CMD_RING + RING_NUM_ITEMS, 4);
	(void)add(rd, OP_IN4, rd->header + RAM_RELEASE_RING + RING_NUM_ITEMS, 4);
	put32(add(rd, OP_OUT4, rd->header + RAM_INT_MASK, 4), all_events(rd));
	/* The slot ends where the header starts. */
	p = add(rd, OP_OUT4, rd->header + RAM_MEM_SLOT, 16);
	put32(p, rd->bar0);
	put32(p + 8, rd->bar0 + rd->header);
	run(rd, rd->ram, slot_given);
}

/* The reset puts back the ROM's first contents. So read the window's size
 * before, and after it what a new size will differ from. */
static void
read_size(rdata_t *rd, step_t *then)
{
	begin(rd);
	(void)add(rd, OP_IN4, ROM_MONITORS, MON_READ);
	run(rd, rd->rom, then);
}

static void
was_reset(rdata_t *rd)
{
	read_size(rd, reset_done);
}

static void
reset_now(rdata_t *rd)
{
	new_size(rd);
	begin(rd);
	(void)add(rd, OP_OUT1, IO_RESET, 1);
	run(rd, rd->io, was_reset);
}

static void
reset(rdata_t *rd)
{
	read_size(rd, reset_now);
}

static void
program(rdata_t *rd, udi_boolean_t black, step_t *then)
{
	rd->black = black;
	rd->programmed = then;
	if (!rd->ready)
		reset(rd);
	else if (rd->native)
		command(rd, IO_DESTROY_PRIMARY_ASYNC, 0, create);
	else
		create(rd);
}

/* ---- errors --------------------------------------------------------------------------------- */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_qxl: %s\n", why);
	rd->bound_cb = NULL;
	rd->active = FALSE;
	udi_channel_event_complete(cb, st);
}

static void
recovered(rdata_t *rd)
{
	udi_debug_printf("udi_qxl: the adapter works again\n");
	rd->recovering = FALSE;
	finish(rd, UDI_STAT_HW_PROBLEM);
}

/* The device is in an unknown state. Fail the request in progress, but first
 * reset the adapter and bring back the last good picture. */
static void
trouble(rdata_t *rd, const char *why)
{
	stop_timer(rd);
	rd->wait = 0;
	rd->step = NULL;
	rd->ready = rd->native = rd->hurt = FALSE;
	if (rd->bound_cb != NULL) {
		bind_fail(rd, why, UDI_STAT_HW_PROBLEM);
		return;
	}
	udi_debug_printf("udi_qxl: %s\n", why);
	if (rd->unbind != NULL || rd->recovering || !rd->lit) {
		/* The next mode set tries again. */
		rd->recovering = rd->lit = FALSE;
		finish(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	rd->recovering = TRUE;
	rd->next = rd->now;
	program(rd, rd->dark, recovered);
}

/* ---- the remote client's size ------------------------------------------------------------------ */

/* w x h fits both the primary surface and the framebuffer. */
static udi_boolean_t
fits(rdata_t *rd, udi_ubit32_t w, udi_ubit32_t h)
{
	return w != 0 && h != 0 && w <= MAX_DIM && h <= MAX_DIM &&
	       BPP * w * h <= rd->surf_size && BPP * w * h <= rd->fb_size;
}

static void
send_hotplug(rdata_t *rd)
{
	udi_x_display_event_cb_t *cb = rd->event_cb;

	if (!rd->hotplug || cb == NULL || rd->event_out || rd->child_bind == NULL ||
	    rd->child_unbind != NULL)
		return;
	rd->hotplug = FALSE;
	rd->event_out = TRUE;
	udi_memset(UDI_GCB(cb) + 1, 0, sizeof *cb - sizeof (udi_cb_t));
	cb->kind = UDI_X_DISPLAY_EV_HOTPLUG;
	cb->status = UDI_X_DISPLAY_CONNECTED;
	udi_x_display_event_ind(cb);
}

/* The script has read ROM_MONITORS. */
static void
new_size(rdata_t *rd)
{
	const udi_ubit8_t *p = got(rd, 0);
	udi_ubit32_t w = 0, h = 0;

	if (rd->rev < REV_MONITORS || udi_memcmp(p, rd->rom_size, MON_READ) == 0)
		return;
	udi_memcpy(rd->rom_size, p, MON_READ);
	if (get16(p + MON_COUNT) != 0) {
		w = get32(p + MON_RIGHT) - get32(p + MON_LEFT);
		h = get32(p + MON_BOTTOM) - get32(p + MON_TOP);
		if (!fits(rd, w, h) || w > rd->max_w || h > rd->max_h)
			w = h = 0;
	}
	if (w == rd->want_w && h == rd->want_h)
		return;
	rd->want_w = (udi_ubit16_t)w;
	rd->want_h = (udi_ubit16_t)h;
	rd->epoch++;
	rd->hotplug = TRUE;
	send_hotplug(rd);
}

static void
monitors_read(rdata_t *rd)
{
	new_size(rd);
	rd->active = FALSE;
}

/* ---- answers -------------------------------------------------------------------------------------- */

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
	case Q_FLUSH:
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

/* Once every request is answered and the event cb is back. */
static void
try_unbind_child(rdata_t *rd)
{
	udi_x_display_bind_cb_t *cb = rd->child_unbind;

	if (cb == NULL || rd->qn != 0 || rd->event_out)
		return;
	if (rd->event_cb != NULL)
		udi_cb_free(UDI_GCB(rd->event_cb));
	rd->event_cb = NULL;
	rd->child_bind = rd->child_unbind = NULL;
	udi_x_display_unbind_ack(cb);
}

/* The end of a piece of work, and of the request that it was for. */
static void
finish(rdata_t *rd, udi_status_t st)
{
	udi_cb_t *gcb = rd->q[0];
	int kind = rd->kind[0], i;

	rd->active = FALSE;
	if (!rd->serving)
		return;
	rd->serving = FALSE;
	rd->qn--;
	for (i = 0; i < rd->qn; i++) {
		rd->q[i] = rd->q[i + 1];
		rd->kind[i] = rd->kind[i + 1];
	}
	answer(gcb, kind, st);
	try_unbind_child(rd);
}

static void
finish_ok(rdata_t *rd)
{
	finish(rd, UDI_OK);
}

/* ---- requests ------------------------------------------------------------------------------------- */

static void
serve_connector(rdata_t *rd, udi_x_display_conn_cb_t *cb)
{
	cb->type = UDI_X_DISPLAY_CONN_VIRTUAL;
	cb->status = UDI_X_DISPLAY_CONNECTED;
	cb->flags = (udi_ubit8_t)((rd->lit && !rd->dark ? UDI_X_DISPLAY_CONN_ACTIVE : 0) |
				  (rd->rev >= REV_MONITORS ? UDI_X_DISPLAY_CONN_HPD : 0));
	cb->pipe_mask = 1;
	cb->width_mm = cb->height_mm = 0;
	cb->n_modes = (udi_ubit16_t)(rd->n_sizes + (rd->want_w != 0));
	cb->backlight_max = cb->backlight = 0;
	cb->epoch = rd->epoch;
	cb->sink_id = 0;
	cb->link_status = UDI_X_DISPLAY_LINK_GOOD;
	cb->subpixel = UDI_X_DISPLAY_SUBPIXEL_UNKNOWN;
	cb->orientation = UDI_X_DISPLAY_ORIENT_NORMAL;
	finish(rd, UDI_OK);
}

/* The adapter has sizes, not timings: these only have to make sense. */
static void
make_mode(udi_x_display_mode_t *m, udi_ubit32_t w, udi_ubit32_t h)
{
	udi_memset(m, 0, sizeof *m);
	m->hdisplay = (udi_ubit16_t)w;
	m->hsync_start = (udi_ubit16_t)(w + 16);
	m->hsync_end = (udi_ubit16_t)(w + 48);
	m->htotal = (udi_ubit16_t)(w + 160);
	m->vdisplay = (udi_ubit16_t)h;
	m->vsync_start = (udi_ubit16_t)(h + 3);
	m->vsync_end = (udi_ubit16_t)(h + 7);
	m->vtotal = (udi_ubit16_t)(h + 30);
}

/* The remote client's size comes first, then the adapter's list. The first one
 * is the preferred one. */
static void
serve_modes(rdata_t *rd, udi_x_display_modes_cb_t *cb)
{
	udi_ubit32_t extra = rd->want_w != 0, i;

	cb->total = (udi_ubit16_t)(rd->n_sizes + extra);
	for (i = cb->start; i < cb->total && cb->count < UDI_X_DISPLAY_MODES_PER_CB; i++) {
		if (i < extra)
			make_mode(&cb->mode[cb->count], rd->want_w, rd->want_h);
		else
			make_mode(&cb->mode[cb->count], rd->size[i - extra][0],
				  rd->size[i - extra][1]);
		if (i == 0)
			cb->mode[cb->count].flags = UDI_X_DISPLAY_MODE_PREFERRED;
		cb->count++;
	}
	finish(rd, UDI_OK);
}

/* s is a part of the framebuffer that the adapter can show. */
static udi_boolean_t
in_memory(rdata_t *rd, const scan_t *s)
{
	return s->pitch % 4 == 0 && s->pitch >= s->w * BPP &&
	       s->pitch <= MAX_PITCH && s->off % 4 == 0 && s->off <= rd->fb_size &&
	       (s->h - 1U) * s->pitch + s->w * BPP <= rd->fb_size - s->off;
}

static void
modeset_done(rdata_t *rd)
{
	udi_x_display_modeset_cb_t *cb = UDI_MCB(rd->q[0], udi_x_display_modeset_cb_t);

	rd->now = rd->next;
	rd->lit = TRUE;
	rd->dark = FALSE;
	cb->pitch = rd->now.pitch;
	cb->pipe = 0;
	finish(rd, UDI_OK);
}

static void
off_done(rdata_t *rd)
{
	rd->native = rd->lit = rd->dark = FALSE;
	finish(rd, UDI_OK);
}

static void
off_black(rdata_t *rd)
{
	command(rd, IO_DESTROY_PRIMARY_ASYNC, 0, off_done);
}

static void
serve_modeset(rdata_t *rd, udi_x_display_modeset_cb_t *cb)
{
	const udi_x_display_mode_t *m = &cb->mode;
	scan_t *s = &rd->next;

	if (cb->flags & UDI_X_DISPLAY_MODESET_OFF) {
		/* QEMU goes on showing the memory of a surface that is gone. */
		if (rd->lit)
			draw_all(rd, &rd->now, TRUE, off_black);
		else
			finish(rd, UDI_OK);
		return;
	}
	s->w = m->hdisplay;
	s->h = m->vdisplay;
	s->off = cb->fb_offset;
	s->pitch = cb->pitch;
	if (cb->format != UDI_X_DISPLAY_FMT_XRGB8888 || s->w == 0 || s->h == 0 || s->w != cb->width ||
	    s->h != cb->height || s->w > rd->max_w || s->h > rd->max_h ||
	    (m->flags & (UDI_X_DISPLAY_MODE_INTERLACE | UDI_X_DISPLAY_MODE_DBLSCAN)) ||
	    s->w * BPP * s->h > rd->surf_size) {
		finish(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (s->pitch == 0)
		s->pitch = s->w * BPP;
	if (!in_memory(rd, s)) {
		finish(rd, UDI_STAT_INVALID_STATE);
		return;
	}
	program(rd, FALSE, modeset_done);
}

static void
flipped(rdata_t *rd)
{
	udi_x_display_flip_cb_t *cb = UDI_MCB(rd->q[0], udi_x_display_flip_cb_t);

	rd->now = rd->next;
	/* no frames to count and no vertical blank */
	cb->frame_lo = cb->frame_hi = 0;
	cb->time.sec = cb->time.nsec = 0;
	cb->time_flags = UDI_X_DISPLAY_TIME_ESTIMATED;
	finish(rd, UDI_OK);
}

static void
serve_flip(rdata_t *rd, udi_x_display_flip_cb_t *cb)
{
	rd->next = rd->now;
	rd->next.off = cb->fb_offset;
	if (!rd->lit || !in_memory(rd, &rd->next))
		finish(rd, UDI_STAT_INVALID_STATE);
	else if (rd->dark)
		flipped(rd);
	else
		draw_all(rd, &rd->next, FALSE, flipped);
}

/* Copy as much of the flush data into the framebuffer as one script takes. */
static void
flush_copy(rdata_t *rd)
{
	udi_x_display_flush_cb_t *cb = UDI_MCB(rd->q[0], udi_x_display_flush_cb_t);
	const udi_x_display_rect_t *r;
	udi_ubit32_t at, row, n;

	begin(rd);
	while (rd->f_rect < cb->n_rects && rd->n < VM_ENTRIES && rd->used < VM_SIZE) {
		r = &cb->rect[rd->f_rect];
		row = r->w * BPP;
		n = row - rd->f_col;
		if (n > VM_SIZE - rd->used)
			n = VM_SIZE - rd->used;
		at = rd->fb + rd->now.off + (r->y + rd->f_row) * rd->now.pitch +
		     r->x * BPP + rd->f_col;
		udi_buf_read(cb->data_buf, rd->f_at, n,
			     add(rd, OP_OUT4, at, n));
		rd->f_at += n;
		if ((rd->f_col += n) < row)
			continue;
		rd->f_col = 0;
		if (++rd->f_row < r->h)
			continue;
		rd->f_row = 0;
		rd->f_rect++;
	}
	if (rd->n != 0)
		run(rd, rd->ram, flush_copy);
	else if (rd->dark)
		finish(rd, UDI_OK);
	else
		draw_go(rd);
}

static void
serve_flush(rdata_t *rd, udi_x_display_flush_cb_t *cb)
{
	const udi_x_display_rect_t *r;
	udi_ubit32_t need = 0, i;

	if (!rd->lit) {
		finish(rd, UDI_STAT_INVALID_STATE);
		return;
	}
	if (cb->n_rects == 0 || cb->n_rects > UDI_X_DISPLAY_MAX_RECTS) {
		finish(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	for (i = 0; i < cb->n_rects; i++) {
		r = &cb->rect[i];
		if (r->w == 0 || r->h == 0 || (udi_ubit32_t)r->x + r->w > rd->now.w ||
		    (udi_ubit32_t)r->y + r->h > rd->now.h) {
			finish(rd, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		need += (udi_ubit32_t)r->w * r->h * BPP;
		rd->d_rect[i] = *r;
	}
	if (cb->data_buf != NULL && cb->data_buf->buf_size < need) {
		finish(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	rd->d_scan = rd->now;
	rd->d_n = cb->n_rects;
	rd->d_black = FALSE;
	rd->drawn = finish_ok;
	rd->f_rect = cb->data_buf != NULL ? 0 : cb->n_rects;
	rd->f_row = rd->f_col = rd->f_at = 0;
	flush_copy(rd);
}

static void
dpms_done(rdata_t *rd)
{
	rd->dark = !rd->dark;
	finish(rd, UDI_OK);
}

static void
serve_ctrl(rdata_t *rd, udi_x_display_ctrl_cb_t *cb)
{
	if (cb->op != UDI_X_DISPLAY_CTRL_DPMS)
		finish(rd, UDI_STAT_NOT_SUPPORTED);
	else if (cb->value > 3)
		finish(rd, UDI_STAT_NOT_UNDERSTOOD);
	else if (!rd->lit)
		finish(rd, UDI_STAT_INVALID_STATE);
	else if ((cb->value != 0) == (rd->dark != 0))
		finish(rd, UDI_OK);
	else
		draw_all(rd, &rd->now, cb->value != 0, dpms_done);
}

static void
serve(rdata_t *rd)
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
	case Q_FLIP:
		serve_flip(rd, UDI_MCB(gcb, udi_x_display_flip_cb_t));
		break;
	case Q_FLUSH:
		serve_flush(rd, UDI_MCB(gcb, udi_x_display_flush_cb_t));
		break;
	default:
		serve_ctrl(rd, UDI_MCB(gcb, udi_x_display_ctrl_cb_t));
		break;
	}
}

/* ---- leaving -------------------------------------------------------------------------------------- */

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
	if (rd->intr_attached)
		udi_cb_alloc(got_detach, rd->io_gcb, CB_INTR_DETACH, rd->bus_gcb->channel);
	else
		udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
quiet_irq(rdata_t *rd)
{
	run_cfg(rd, L_INTX_ON, leave_bus);
}

static void
quiet_mask(rdata_t *rd)
{
	begin(rd);
	(void)add(rd, OP_OUT1, IO_UPDATE_IRQ, 1);
	run(rd, rd->io, quiet_irq);
}

/* The picture stays, for a console that comes next. The device only uses its
 * own memory, so it may. */
static void
leave(rdata_t *rd)
{
	rd->quiet = rd->active = TRUE;
	rd->running = FALSE;
	stop_timer(rd);
	if (rd->io == UDI_NULL_PIO_HANDLE) {
		leave_bus(rd);
		return;
	}
	begin(rd);
	(void)add(rd, OP_OUT4, rd->header + RAM_INT_MASK, 4);
	run(rd, rd->ram, quiet_mask);
}

/* ---- the pump ------------------------------------------------------------------------------------- */

/* Start the next piece of work. FALSE: there is none, or it has to wait. */
static udi_boolean_t
next(rdata_t *rd)
{
	if (rd->quiet)
		return FALSE;
	/* An interrupt during the bind has to wait until the script is free. */
	if ((rd->event || rd->expired) && rd->n_event_cbs == EVENT_CBS) {
		look(rd);
		return TRUE;
	}
	if (rd->wait != 0 || rd->active)
		return FALSE;
	if (rd->unbind != NULL) {
		leave(rd);
		return TRUE;
	}
	if (rd->hurt) {
		rd->active = TRUE;
		trouble(rd, "the device reports an error");
		return TRUE;
	}
	if (rd->monitors) {
		rd->active = TRUE;
		rd->monitors = FALSE;
		read_size(rd, monitors_read);
		return TRUE;
	}
	if (rd->qn != 0) {
		rd->active = rd->serving = TRUE;
		serve(rd);
		return TRUE;
	}
	return FALSE;
}

static void
pump(rdata_t *rd)
{
	step_t *step;

	if (rd->pumping)
		return;				/* the loop below goes on */
	rd->pumping = TRUE;
	while (!rd->busy) {
		step = rd->step;
		rd->step = NULL;
		if (rd->bad) {
			rd->bad = FALSE;
			if (rd->quiet)
				leave_bus(rd);
			else
				trouble(rd, "register access failed");
		} else if (step != NULL) {
			reorder(rd, TRUE);
			step(rd);
		} else if (!next(rd))
			break;
	}
	rd->pumping = FALSE;
}

/* ---- udi_x_display provider ------------------------------------------------------------------------ */

static void
disp_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->event_cb = UDI_MCB(new_cb, udi_x_display_event_cb_t);
	rd->event_out = rd->hotplug = FALSE;
	rd->child_bind = UDI_MCB(gcb, udi_x_display_bind_cb_t);
	udi_x_display_bind_ack(rd->child_bind, UDI_OK);
	pump(rd);
}

static void
disp_bind_req(udi_x_display_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_boolean_t same = cb->meta_version == UDI_X_DISPLAY_VERSION;

	/* No firmware table concerns this adapter. The buffer is ours to free. */
	if (cb->fw_buf != NULL)
		udi_buf_free(cb->fw_buf);
	cb->fw_buf = NULL;
	cb->meta_version = UDI_X_DISPLAY_VERSION;
	if (!same || rd->child_bind != NULL || !rd->running) {
		udi_x_display_bind_ack(cb, same ? UDI_STAT_CANNOT_BIND :
				       UDI_STAT_ATTR_MISMATCH);
		return;
	}
	cb->max_req = QUEUE;
	cb->n_ind = 1;
	cb->instance_flags = 0;
	cb->caps = UDI_X_DISPLAY_CAP_FB_MAPPABLE | UDI_X_DISPLAY_CAP_NEEDS_FLUSH |
		   UDI_X_DISPLAY_CAP_FLUSH_DATA | UDI_X_DISPLAY_CAP_FLIP |
		   (rd->rev >= REV_MONITORS ? UDI_X_DISPLAY_CAP_HOTPLUG : 0);
	cb->formats = UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_XRGB8888);
	cb->fb_offset = rd->fb;
	cb->fb_size = rd->fb_size;
	cb->fb_region = UDI_X_REGION_NONE;
	cb->max_width = rd->max_w;
	cb->max_height = rd->max_h;
	cb->pitch_align = 4;
	cb->vendor_id = 0x1b36;
	cb->device_id = 0x0100;
	cb->n_connectors = cb->n_pipes = cb->n_planes = 1;
	cb->fb_regset = UDI_PCI_BAR_0;
	cb->fb_flags = UDI_X_DISPLAY_FB_WC;
	cb->reserved = 0;
	udi_cb_alloc(got_event_cb, UDI_GCB(cb), CB_EVENT, UDI_GCB(cb)->channel);
}

static void
disp_unbind_req(udi_x_display_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	/* The request in progress is finished. The others have not started. */
	rd->child_unbind = cb;
	while (rd->qn > (rd->serving ? 1 : 0)) {
		rd->qn--;
		answer(rd->q[rd->qn], rd->kind[rd->qn], UDI_STAT_TERMINATED);
	}
	try_unbind_child(rd);
}

static void
request(udi_cb_t *gcb, udi_ubit8_t kind, udi_ubit8_t connector)
{
	rdata_t *rd = gcb->context;
	udi_status_t st = UDI_OK;

	/* fields of refusals as well */
	if (kind == Q_CONN)
		UDI_MCB(gcb, udi_x_display_conn_cb_t)->edid_buf = NULL;
	if (kind == Q_MODES)
		UDI_MCB(gcb, udi_x_display_modes_cb_t)->count = 0;
	if (rd->child_bind == NULL || rd->child_unbind != NULL)
		st = UDI_STAT_TERMINATED;
	else if (connector != 0)
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (rd->qn == QUEUE)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		answer(gcb, kind, st);
		return;
	}
	rd->q[rd->qn] = gcb;
	rd->kind[rd->qn++] = kind;
	pump(rd);
}

static void
disp_connector_req(udi_x_display_conn_cb_t *cb)
{
	request(UDI_GCB(cb), Q_CONN, cb->connector);
}

static void
disp_modes_req(udi_x_display_modes_cb_t *cb)
{
	request(UDI_GCB(cb), Q_MODES, cb->connector);
}

static void
disp_modeset_req(udi_x_display_modeset_cb_t *cb)
{
	request(UDI_GCB(cb), Q_MODESET, cb->connector);
}

static void
disp_flip_req(udi_x_display_flip_cb_t *cb)
{
	request(UDI_GCB(cb), Q_FLIP, cb->connector);
}

static void
disp_flush_req(udi_x_display_flush_cb_t *cb)
{
	request(UDI_GCB(cb), Q_FLUSH, cb->connector);
}

static void
disp_ctrl_req(udi_x_display_ctrl_cb_t *cb)
{
	request(UDI_GCB(cb), Q_CTRL, cb->connector);
}

static void
disp_event_res(udi_x_display_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	rd->event_out = FALSE;
	send_hotplug(rd);
	try_unbind_child(rd);
}

/* ---- interrupts ------------------------------------------------------------------------------------ */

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
	rd->event = TRUE;
	pump(rd);
}

/* ---- bind, in the order of the functions ------------------------------------------------------------ */

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->active = TRUE;
	rd->cfg = rd->rom = rd->ram = rd->io = rd->intr_cfg = UDI_NULL_PIO_HANDLE;
	rd->intr_channel = UDI_NULL_CHANNEL;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
modes_read(rdata_t *rd)
{
	const udi_ubit8_t *p = got(rd, 0);
	udi_ubit32_t n = get32(p), max = (ROM_SIZE - rd->modes_at - 4) / MODE_SIZE;
	udi_ubit32_t i, w, h, k;

	for (p += 4, i = 0; i < n && i < max && rd->n_sizes < MAX_SIZES; i++, p += MODE_SIZE) {
		w = get32(p + MODE_WIDTH);
		h = get32(p + MODE_HEIGHT);
		if (get32(p + MODE_BITS) != 32 || get32(p + MODE_ORIENTATION) != 0 ||
		    !fits(rd, w, h))
			continue;
		k = rd->n_sizes++;
		rd->max_w = w > rd->max_w ? (udi_ubit16_t)w : rd->max_w;
		rd->max_h = h > rd->max_h ? (udi_ubit16_t)h : rd->max_h;
		/* 1024x768 is a good size to start with */
		if (w == 1024 && h == 768 && k != 0) {
			rd->size[k][0] = rd->size[0][0];
			rd->size[k][1] = rd->size[0][1];
			k = 0;
		}
		rd->size[k][0] = (udi_ubit16_t)w;
		rd->size[k][1] = (udi_ubit16_t)h;
	}
	if (rd->n_sizes == 0) {
		bind_fail(rd, "the ROM has no usable mode", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_debug_printf("udi_qxl: revision %u, %u KiB framebuffer, %u modes up to %ux%u\n",
			 (unsigned)rd->rev, (unsigned)(rd->fb_size >> 10),
			 (unsigned)rd->n_sizes, (unsigned)rd->max_w, (unsigned)rd->max_h);
	/* This ends in bind_done(). */
	reset(rd);
}

static void
got_intr_event(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_event_cbs < EVENT_CBS) {
		udi_cb_alloc(got_intr_event, gcb, CB_INTR_EVENT, rd->intr_channel);
		return;
	}
	begin(rd);
	(void)add(rd, OP_IN4, rd->modes_at, ROM_SIZE - rd->modes_at);
	run(rd, rd->rom, modes_read);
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
	rd->intr_attached = TRUE;
	rd->intr_cfg = UDI_NULL_PIO_HANDLE;	/* the bridge's from now on */
	udi_cb_alloc(got_intr_event, rd->bus_gcb, CB_INTR_EVENT, rd->intr_channel);
}

static void
got_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = EVENT_CBS;
	a->preprocessing_handle = rd->intr_cfg;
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

	rd->intr_cfg = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, rd);
}

static void
io_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	((rdata_t *)gcb->context)->io = h;
	udi_pio_map(intr_mapped, gcb, UDI_PCI_CONFIG_SPACE, 0, 64, intr_list,
		    NELEM(intr_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
ram_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	((rdata_t *)gcb->context)->ram = h;
	udi_pio_map(io_mapped, gcb, UDI_PCI_BAR_3, 0, IO_SIZE, vm_list, NELEM(vm_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

/* What the ROM says about the RAM has to make sense before it is used. */
static void
rom_read(rdata_t *rd)
{
	const udi_ubit8_t *p = got(rd, 0);
	udi_ubit32_t pages = get32(p + ROM_NUM_PAGES);

	rd->modes_at = get32(p + ROM_MODES_OFFSET);
	rd->surf = get32(p + ROM_DRAW_AREA_OFFSET);
	rd->surf_size = get32(p + ROM_SURFACE0_SIZE);
	rd->fb = get32(p + ROM_PAGES_OFFSET);
	rd->header = get32(p + ROM_RAM_HEADER_OFFSET);
	rd->slot = p[ROM_SLOTS_START];
	if (get32(p + ROM_MAGIC) != ROM_MAGIC_VALUE ||
	    p[ROM_SLOTS_START] > p[ROM_SLOTS_END] || p[ROM_SLOT_GEN_BITS] != 8 ||
	    p[ROM_SLOT_ID_BITS] != 8 || rd->modes_at % 4 != 0 ||
	    rd->modes_at > ROM_SIZE - 4 - MODE_SIZE ||
	    rd->header > 0x40000000UL || rd->header % PAGE != 0 ||
	    rd->fb > rd->header || rd->fb % PAGE != 0 ||
	    pages > (rd->header - rd->fb) / PAGE || pages <= OBJ_AREA / PAGE ||
	    rd->surf > rd->fb || rd->surf % PAGE != 0 || rd->surf_size > rd->fb - rd->surf) {
		bind_fail(rd, "the ROM makes no sense", UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->fb_size = pages * PAGE - OBJ_AREA;
	rd->objects = rd->fb + rd->fb_size;
	udi_pio_map(ram_mapped, rd->bus_gcb, UDI_PCI_BAR_0, 0,
		    rd->header + RAM_HEADER_SIZE, vm_list, NELEM(vm_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
rom_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->rom = h;
	begin(rd);
	(void)add(rd, OP_IN4, 0, ROM_HEADER_READ);
	run(rd, rd->rom, rom_read);
}

static void
identified(rdata_t *rd)
{
	rd->rev = (udi_ubit8_t)(rd->mem[0] & 0xFF);
	rd->bar0 = rd->mem[1] & ~(udi_ubit32_t)0xF;
	if (rd->rev < REV_MIN) {
		bind_fail(rd, "the revision is too old", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (rd->bar0 == 0 || (rd->mem[1] & 1) || (rd->mem[2] & ~(udi_ubit32_t)0xF) == 0 ||
	    (rd->mem[3] & ~(udi_ubit32_t)0xF) == 0) {
		bind_fail(rd, "a BAR has no address", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_pio_map(rom_mapped, rd->bus_gcb, UDI_PCI_BAR_2, 0, ROM_SIZE, vm_list,
		    NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
cfg_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->cfg = h;
	run_cfg(rd, L_IDENTIFY, identified);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	((rdata_t *)gcb->context)->mem = mem;
	udi_pio_map(cfg_mapped, gcb, UDI_PCI_CONFIG_SPACE, 0, 64, cfg_list,
		    NELEM(cfg_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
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
	udi_mem_alloc(got_mem, gcb, VM_SIZE, UDI_MEM_MOVABLE);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	udi_dma_constraints_free(constraints);		/* no DMA */
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_fail(rd, "no bus", st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

/* The reset and the first command have worked. */
static void
bind_done(rdata_t *rd)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	rd->bound_cb = NULL;
	rd->running = TRUE;
	rd->active = FALSE;
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- unbind ------------------------------------------------------------------------------------------- */

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	leave_bus(rd);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	/* The environment closes only bind channels by itself. */
	if (rd->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_channel);
	udi_pio_unmap(rd->cfg);
	udi_pio_unmap(rd->rom);
	udi_pio_unmap(rd->ram);
	udi_pio_unmap(rd->io);
	udi_pio_unmap(rd->intr_cfg);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_qxl: unbound after %u interrupts, %u missed\n",
			 (unsigned)rd->n_intr, (unsigned)rd->n_late);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- management ---------------------------------------------------------------------------------------- */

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

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->running)
			break;
		cb->attr_valid_length = 0;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_DISP);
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
	pump(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------------------------------ */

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
static udi_x_display_provider_ops_t disp_ops = {
	disp_channel_event_ind, disp_bind_req, disp_unbind_req, disp_connector_req,
	disp_modes_req, disp_modeset_req, disp_flip_req, disp_flush_req, disp_ctrl_req,
	disp_event_res
};

static const udi_ubit8_t op_flags[10] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 0, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_DISP, META_DISP, UDI_X_DISPLAY_PROVIDER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&disp_ops, op_flags },
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ CB_EVENT, META_DISP, UDI_X_DISPLAY_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
