/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_lsi53c8xx/lsi53c8xx.c -- UDI driver for the Symbios/LSI 53C810
 * and 53C895A parallel SCSI host adapters, a udi_scsi HD. PROVENANCE.md names
 * the sources and the limits. One region, strict C90.
 *
 * The chip runs its own program (script.c). Per command it selects the target,
 * sends the CDB, follows the target's phases, lets it disconnect and takes it
 * back when it reselects. It stops with an interrupt when a command is over or
 * something needs a decision. So the chip is either
 *   STOPPED: this driver decides what it does next, in run(); or
 *   RUNNING: only ISTAT may be touched. If there is something to start, SIGP
 *            makes the program stop as soon as the bus is free.
 *
 * Each target runs one untagged command at a time, all targets at once. A
 * target's data goes through a DMA buffer that it has while a PD is bound.
 *
 * Commands have a deadline. The driver then takes the bus and sends the target
 * an ABORT message. If that does not work within ABORT_TICKS either, or if the
 * chip reports an error, it resets the chip and the bus, which costs all
 * targets their commands.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_SCSI_VERSION	0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_scsi.h>
#include "lsi53c8xx.h"

/* ---- indices (udiprops.txt) -------------------------------------------- */

#define META_BUS	1
#define META_SCSI	2

#define OPS_BUS		1
#define OPS_SCSI	2
#define OPS_INTR	3

#define CB_BUS_BIND	1
#define CB_INTR_ATTACH	2
#define CB_INTR_EVENT	3
#define CB_INTR_DETACH	4
#define CB_GCB		5

#define N_ATTR		10
#define EVENT_CBS	2

/* ---- limits ------------------------------------------------------------ */

#define DATA_SIZE	65536UL		/* per target, the largest transfer */
#define QUEUE		4		/* commands waiting per target */
#define TICK_MS		100
#define DEFAULT_TICKS	300		/* for a command without a timeout */
#define PROBE_TICKS	50
#define SENSE_TICKS	50
#define ABORT_TICKS	20
#define SETTLE_TICKS	4		/* bus reset to first selection: 250 ms */
#define PROBE_TRIES	3
#define MAX_MISMATCHES	1000		/* per command */

/* ---- SCSI -------------------------------------------------------------- */

#define ST_CHECK	0x02
#define ST_BUSY		0x08
#define MSG_ABORT	0x06
#define MSG_CLEAR_QUEUE	0x0E
#define MSG_RESET	0x0C		/* BUS DEVICE RESET */
#define MSG_RESTORE	0x03		/* RESTORE POINTERS */
#define MSG_REJECT	0x07
#define INQUIRY_LEN	36
#define MIN_SENSE	18

/* ---- PIO --------------------------------------------------------------- */

/* offsets in the trans memory */
#define M_ISTAT		0
#define M_SIST0		1
#define M_SIST1		2
#define M_DSTAT		3
#define M_DFIFO		4
#define M_SSTAT0	5
#define M_DSP		8		/* also written, by L_GO */
#define M_DSPS		12
#define M_DBC		16
#define M_ECHO		20
#define M_SIZE		24

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B1, UDI_PIO_NZ }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define IN1(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B1, (reg) }
#define OUT1(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B1, (reg) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B1, (v) }
/* register <- value; trans memory <- register */
#define SET1(reg, v)	IMM(R0, v), OUT1(R0, reg)
#define GET1(m, reg)	IN1(R1, reg), IMM(R6, m), \
			{ UDI_PIO_STORE + UDI_PIO_MEM + R6, B1, R1 }
#define GET4(m, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + R1, B4, (reg) }, IMM(R6, m), \
			{ UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, R1 }
#define PUT4(reg, m)	IMM(R6, m), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, R1 }, \
			{ UDI_PIO_OUT + UDI_PIO_DIRECT + R1, B4, (reg) }

/* A chip reset leaves all interrupts disabled. */
#define CHIP_RESET	SET1(R_ISTAT, ISTAT_SRST), DELAY(20), SET1(R_ISTAT, 0), \
			DELAY(20)

#define L_PROBE		1	/* chip reset, then see if registers work */
#define L_RESET		2	/* reset the chip and the bus, set up the chip */
#define L_GO		3	/* run the program from M_DSP */
#define L_WAKE		4	/* SIGP */
#define L_POLL		5	/* L_LOOK if an interrupt is pending, else 0 */
#define L_LOOK		6	/* why has the program stopped? */
#define L_QUIET		7

static udi_pio_trans_t reg_list[] = {
	LABEL(L_PROBE),
	CHIP_RESET,
	PUT4(R_SCRATCHA, M_ECHO),
	GET4(M_ECHO, R_SCRATCHA),
	ENDI(0),

	LABEL(L_RESET),
	CHIP_RESET,
	SET1(R_SCNTL0, SCNTL0_INIT),
	SET1(R_SCNTL3, SCNTL3_40MHZ),
	SET1(R_SCID, SCID_RRE | HOST_ID),
	SET1(R_RESPID, 1 << HOST_ID),
	SET1(R_SXFER, 0),		/* asynchronous, 8 bits wide */
	SET1(R_DMODE, 0),
	SET1(R_DCNTL, DCNTL_COM),
	SET1(R_STIME0, STIME0_SEL),
	SET1(R_STEST3, STEST3_TE),
	SET1(R_SCNTL1, SCNTL1_RST), DELAY(50), SET1(R_SCNTL1, 0), DELAY(50),
	GET1(M_SIST0, R_SIST0), GET1(M_SIST1, R_SIST1), DELAY(1),
	GET1(M_DSTAT, R_DSTAT),
	ENDI(0),

	LABEL(L_GO),
	/* All that stop the program. The rest would only disturb. */
	SET1(R_DIEN, DSTAT_MDPE | DSTAT_BF | DSTAT_ABRT | DSTAT_SIR | DSTAT_IID),
	SET1(R_SIEN0, SIST0_MA | SIST0_SGE | SIST0_UDC | SIST0_RST | SIST0_PAR),
	SET1(R_SIEN1, SIST1_STO),
	PUT4(R_DSP, M_DSP),
	ENDI(0),

	LABEL(L_WAKE),
	SET1(R_ISTAT, ISTAT_SIGP),
	ENDI(0),

	LABEL(L_POLL),
	IN1(R2, R_ISTAT), ANDI(R2, ISTAT_PENDING),
	SKIPNZ(R2), ENDI(0),
	LABEL(L_LOOK),
	GET1(M_ISTAT, R_ISTAT),
	GET1(M_SIST0, R_SIST0), GET1(M_SIST1, R_SIST1), DELAY(1),
	GET1(M_DSTAT, R_DSTAT),
	GET1(M_DFIFO, R_DFIFO), GET1(M_SSTAT0, R_SSTAT0),
	GET4(M_DSP, R_DSP), GET4(M_DSPS, R_DSPS), GET4(M_DBC, R_DBC),
	/* leftovers of an interrupted transfer */
	SET1(R_CTEST3, CTEST3_CLF), SET1(R_STEST3, STEST3_TE | STEST3_CSF),
	DELAY(1),
	SET1(R_CTEST3, 0), SET1(R_STEST3, STEST3_TE),
	ENDI(1),

	LABEL(L_QUIET),
	CHIP_RESET,
	ENDI(0)
};

/* Interrupt preprocessing. Only reading the status registers releases the
 * line, so their contents have to go into the 16-bit result: SIST0 below, and
 * above it DSTAT with the selection timeout in its reserved bit 1. */
#define RES_STO		0x02
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN1(R0, R_ISTAT), ANDI(R0, ISTAT_PENDING),
	SKIPNZ(R0), BR(9),
	IMM(R0, 0), IMM(R1, 0), IMM(R2, 0),
	IN1(R0, R_SIST0),
	IN1(R1, R_SIST1), { UDI_PIO_AND_IMM + R1, B2, SIST1_STO },
	{ UDI_PIO_SHIFT_RIGHT + R1, B2, 1 },
	DELAY(1),
	IN1(R2, R_DSTAT),
	{ UDI_PIO_AND_IMM + R2, B2, DSTAT_MDPE | DSTAT_BF | DSTAT_ABRT | DSTAT_SIR |
				    DSTAT_IID },
	{ UDI_PIO_OR + R1, B2, R2 },
	{ UDI_PIO_SHIFT_LEFT + R1, B2, 8 },
	{ UDI_PIO_AND_IMM + R0, B2, 0xFF },
	{ UDI_PIO_OR + R0, B2, R1 },
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;	/* the target */
} chan_t;

typedef struct {
	udi_ubit8_t	*va;
	udi_ubit32_t	bus;
	udi_dma_handle_t dmah;
} mem_t;

/* a target */
enum {
	T_IDLE,
	T_WAIT,			/* its command is ready to start */
	T_RUN,			/* the chip has it */
	T_ABORT,		/* wants an abort message */
	T_ABORTING,		/* the chip is sending it */
	T_BUSY			/* copying the result */
};
enum { K_NONE, K_PROBE, K_IO, K_SENSE };	/* kinds of command */

typedef struct {
	udi_ubit8_t	state, kind;
	udi_ubit8_t	tries;		/* of the probe */
	udi_ubit8_t	q_head, q_n;
	udi_boolean_t	present, bound;
	udi_scsi_io_cb_t *cur;		/* the PD's command */
	udi_scsi_io_cb_t *q[QUEUE];
	udi_ubit32_t	ticks;		/* to the deadline */
	udi_status_t	fail;		/* what the command will end with */

	/* The MOVE in the program is for `len' bytes after the first `done'
	 * ones. When it is over, an INT is in its place. */
	udi_ubit16_t	dir;		/* UDI_SCSI_DATA_IN, _OUT or 0 */
	udi_ubit32_t	bus, len, done, want;
	udi_boolean_t	bucket;		/* data in goes to the bucket now */
	udi_boolean_t	overrun;
	udi_ubit16_t	mismatches;

	mem_t		data;		/* while a PD is bound */
	udi_ubit16_t	max_sense;
	udi_scsi_bind_cb_t *unbind;	/* waits for T_IDLE */
	udi_scsi_ctl_cb_t *ctl;		/* the same */
	udi_ubit8_t	ctl_msg;	/* what it sends */
	udi_boolean_t	ctl_over;	/* idle() returns it with ctl_status */
	udi_status_t	ctl_status;
	udi_ubit8_t	inquiry[INQUIRY_LEN];
} target_t;

/* the trans list that is running */
enum { IO_NONE, IO_PROBE, IO_RESET, IO_GO, IO_WAKE, IO_LOOK, IO_QUIET };
enum { STOPPED, RUNNING, OFF };

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;	/* until the interrupt is attached */
	udi_ubit8_t	*mem;		/* for the trans lists */
	target_t	*tgt;
	udi_ubit8_t	n_targets;
	mem_t		chip;		/* the program and its data */
	lsi_script_t	script;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_boolean_t	ready;		/* the chip is set up */
	udi_ubit8_t	attr[4];

	int		io, state;
	udi_boolean_t	woken;		/* SIGP is set */
	udi_boolean_t	look, poll;
	udi_ubit16_t	pending;	/* the interrupt handler's results */
	udi_ubit32_t	next;		/* where the program has to go on */
	udi_ubit8_t	turn;		/* the target to look at first */

	udi_boolean_t	want_reset;
	udi_status_t	reset_status;	/* for the commands it kills */
	udi_ubit8_t	settle;		/* ticks after a reset */
	udi_scsi_ctl_cb_t *reset_ctl;	/* a PD asked for it */
	udi_boolean_t	timer_on;

	udi_ubit8_t	probes;		/* to be answered */
	udi_ubit8_t	enum_next;
	udi_enumerate_cb_t *enum_wait;	/* START, until probes is 0 */
	udi_enumerate_cb_t *enum_new;	/* no hot-plug: kept until unbind */

	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	n_intr, n_cmd, n_resets;
} rdata_t;

static void run(rdata_t *rd);
static void next_command(rdata_t *rd, target_t *t);
static void enumerate_next(rdata_t *rd, udi_enumerate_cb_t *cb);
static void leave_bus(rdata_t *rd);
static void bind_program(rdata_t *rd);

#define ID(rd, t)	((int)((t) - (rd)->tgt))

static udi_ubit8_t *
block(rdata_t *rd, target_t *t)
{
	return rd->chip.va + BLOCK_AT(ID(rd, t));
}

/* a place in a target's block, for the CPU */
static udi_ubit8_t *
place(rdata_t *rd, target_t *t, int what)
{
	return block(rd, t) + rd->script.at[what];
}

static void
copy_insn(udi_ubit8_t *to, const udi_ubit8_t *from)
{
	udi_memcpy(to, from, 8);
}

/* Does the chip know about the target's command? */
static udi_boolean_t
on_chip(const target_t *t)
{
	return t->state == T_RUN || t->state == T_ABORT || t->state == T_ABORTING;
}

/* ---- the end of a command ---------------------------------------------- */

static void
free_mem(mem_t *m)
{
	if (m->va != NULL)
		udi_dma_free(m->dmah);
	m->va = NULL;
}

static void
want_abort(target_t *t)
{
	t->state = T_ABORT;
	t->ticks = ABORT_TICKS;
}

/* The target has nothing to do: serve what waited for that. */
static void
idle(rdata_t *rd, target_t *t)
{
	udi_scsi_bind_cb_t *u = t->unbind;
	udi_scsi_ctl_cb_t *ctl = t->ctl;

	t->state = T_IDLE;
	t->kind = K_NONE;
	t->fail = UDI_OK;
	if (t->ctl_over && ctl != NULL) {
		t->ctl = NULL;
		udi_scsi_ctl_ack(ctl, t->ctl_status);
	}
	t->ctl_over = FALSE;
	if (t->ctl != NULL)
		want_abort(t);
	else if (u != NULL) {
		t->unbind = NULL;
		t->bound = FALSE;
		free_mem(&t->data);
		udi_scsi_unbind_ack(u);
	} else
		next_command(rd, t);
	run(rd);
}

static void
nak(rdata_t *rd, target_t *t, udi_status_t st, udi_ubit8_t scsi_status,
    udi_status_t sense_status)
{
	udi_scsi_io_cb_t *cb = t->cur;

	t->cur = NULL;
	udi_scsi_io_nak(cb, st, scsi_status, (udi_ubit8_t)sense_status, NULL);
	idle(rd, t);
}

static target_t *
target_of(udi_cb_t *gcb)
{
	chan_t *ch = gcb->context;

	return &((rdata_t *)ch->rdata)->tgt[ch->child_ID];
}

static void
data_written(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	target_t *t = target_of(gcb);
	udi_scsi_io_cb_t *cb = UDI_MCB(gcb, udi_scsi_io_cb_t);

	t->cur = NULL;
	cb->data_buf = buf;
	udi_scsi_io_ack(cb);
	idle(rd, t);
}

static void
sense_written(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	target_t *t = target_of(gcb);

	t->cur = NULL;
	udi_scsi_io_nak(UDI_MCB(gcb, udi_scsi_io_cb_t), UDI_SCSI_STAT_NONZERO_STATUS_BYTE,
			ST_CHECK, UDI_OK, buf);
	idle(rd, t);
}

static void
flush(target_t *t, udi_status_t st)
{
	udi_scsi_io_cb_t *cb;

	while (t->q_n > 0) {
		cb = t->q[t->q_head];
		t->q_head = (udi_ubit8_t)((t->q_head + 1) % QUEUE);
		t->q_n--;
		udi_scsi_io_nak(cb, st, 0, UDI_OK, NULL);
	}
}

/* ---- the start of a command -------------------------------------------- */

/* Write the MOVE for t->len bytes of data at t->done. */
static void
put_move(rdata_t *rd, target_t *t)
{
	udi_ubit8_t *insn = place(rd, t, t->dir == UDI_SCSI_DATA_IN ? S_IN : S_OUT);

	lsi_put32(insn, (t->dir == UDI_SCSI_DATA_IN ? OP_MOVE_IN : OP_MOVE_OUT) | t->len);
	lsi_put32(insn + 4, t->bus + t->done);
}

static void
put_bucket(rdata_t *rd, target_t *t)
{
	udi_ubit8_t *insn = place(rd, t, S_IN);

	t->bucket = TRUE;
	lsi_put32(insn, OP_MOVE_IN | BUCKET_SIZE);
	lsi_put32(insn + 4, rd->chip.bus);
}

/* Has the chip replaced the MOVE because it was finished? */
static udi_boolean_t
moved_all(rdata_t *rd, target_t *t, int what)
{
	return lsi_get32(place(rd, t, what)) == OP_INT;
}

/* Prepare a command whose CDB is in the target's block. run() starts it. */
static void
prepare(rdata_t *rd, target_t *t, udi_ubit8_t kind, udi_ubit8_t cdb_len,
	udi_ubit16_t dir, udi_ubit32_t bus, udi_ubit32_t len, udi_ubit32_t ticks)
{
	udi_ubit8_t *b = block(rd, t);

	lsi_put32(place(rd, t, S_COMMAND), OP_MOVE_COMMAND | cdb_len);
	/* IDENTIFY, LUN 0. Bit 6 lets the target disconnect. */
	b[B_IDENTIFY] = kind == K_IO && (t->cur->flags & UDI_SCSI_NO_DISCONNECT) ?
			0x80 : 0xC0;
	b[B_STATUS] = 0xFF;
	b[B_MSG_IN] = 0xFF;
	t->kind = kind;
	t->dir = len != 0 ? dir : 0;
	t->bus = bus;
	t->len = t->want = len;
	t->done = 0;
	t->bucket = t->overrun = FALSE;
	t->mismatches = 0;
	t->ticks = ticks;
	t->fail = UDI_OK;
	/* Unexpected data in goes to the bucket. QEMU's targets also show the
	 * data in phase while they work on a command without data. */
	put_bucket(rd, t);
	copy_insn(place(rd, t, S_OUT), place(rd, t, S_OVER_OUT));
	if (t->dir != 0)
		put_move(rd, t);
	t->bucket = t->dir != UDI_SCSI_DATA_IN;
	t->state = T_WAIT;
}

static void
prepare_probe(rdata_t *rd, target_t *t)
{
	udi_ubit8_t *b = block(rd, t);

	udi_memset(b + B_CDB, 0, 6);
	b[B_CDB] = 0x12;
	b[B_CDB + 4] = INQUIRY_LEN;
	prepare(rd, t, K_PROBE, 6, UDI_SCSI_DATA_IN,
		rd->chip.bus + BLOCK_AT(ID(rd, t)) + B_SMALL, INQUIRY_LEN, PROBE_TICKS);
}

/* The target keeps the sense data for the next command. */
static void
prepare_sense(rdata_t *rd, target_t *t)
{
	udi_ubit8_t *b = block(rd, t);
	udi_ubit8_t len = (udi_ubit8_t)(t->max_sense < MIN_SENSE ? MIN_SENSE :
					t->max_sense > 252 ? 252 : t->max_sense);

	udi_memset(b + B_CDB, 0, 6);
	b[B_CDB] = 0x03;
	b[B_CDB + 4] = len;
	prepare(rd, t, K_SENSE, 6, UDI_SCSI_DATA_IN,
		rd->chip.bus + BLOCK_AT(ID(rd, t)) + B_SMALL, len, SENSE_TICKS);
}

/* Take the PD's next command. */
static void
next_command(rdata_t *rd, target_t *t)
{
	udi_scsi_io_cb_t *cb;
	udi_ubit32_t len, ticks;
	udi_ubit16_t dir;

	if (t->state != T_IDLE || t->q_n == 0)
		return;
	cb = t->cur = t->q[t->q_head];
	t->q_head = (udi_ubit8_t)((t->q_head + 1) % QUEUE);
	t->q_n--;
	rd->n_cmd++;
	dir = cb->flags & (UDI_SCSI_DATA_IN | UDI_SCSI_DATA_OUT);
	len = dir != 0 && cb->data_buf != NULL ? (udi_ubit32_t)cb->data_buf->buf_size : 0;
	udi_memcpy(block(rd, t) + B_CDB, cb->cdb_ptr, cb->cdb_len);
	if (dir == UDI_SCSI_DATA_OUT && len != 0)
		udi_buf_read(cb->data_buf, 0, len, t->data.va);
	/* One tick more, as the current one has already begun. */
	ticks = cb->timeout == 0 ? DEFAULT_TICKS :
		cb->timeout / TICK_MS + (cb->timeout % TICK_MS != 0) + 1;
	prepare(rd, t, K_IO, cb->cdb_len, dir, t->data.bus, len, ticks);
}

/* ---- the result of a command ------------------------------------------- */

static void
probe_done(rdata_t *rd, target_t *t, udi_status_t st, udi_ubit32_t actual)
{
	udi_ubit8_t *b = block(rd, t);
	udi_enumerate_cb_t *e = rd->enum_wait;

	if (rd->unbind == NULL && t->tries < PROBE_TRIES &&
	    (st == UDI_SCSI_STAT_ABORTED_HD_BUS_RESET ||
	     st == UDI_SCSI_STAT_ABORTED_RMT_BUS_RESET ||
	     (st == UDI_OK && b[B_STATUS] != 0))) {
		t->tries++;
		prepare_probe(rd, t);
		run(rd);
		return;
	}
	udi_memcpy(t->inquiry, b + B_SMALL, INQUIRY_LEN);
	/* 5 bytes would be legal, but then the target has no name */
	t->present = st == UDI_OK && b[B_STATUS] == 0 && actual == INQUIRY_LEN &&
		     (t->inquiry[0] & 0xE0) == 0;	/* LUN 0 is there */
	if (!t->present && st != UDI_SCSI_STAT_SELECTION_TIMEOUT)
		udi_debug_printf("lsi53c8xx: target %d is unusable: result %x, status %02x, "
				 "%u bytes\n", ID(rd, t), (unsigned)st,
				 (unsigned)b[B_STATUS], (unsigned)actual);
	rd->probes--;
	if (rd->probes == 0 && e != NULL) {
		rd->enum_wait = NULL;
		enumerate_next(rd, e);
	}
	idle(rd, t);
}

/* The command is over, as far as the chip is concerned. */
static void
finish(rdata_t *rd, target_t *t, udi_status_t st)
{
	udi_ubit8_t *b = block(rd, t);
	udi_ubit8_t status = b[B_STATUS];
	udi_ubit32_t actual = t->done;

	lsi_script_expect(&rd->script, ID(rd, t), FALSE);
	t->state = T_BUSY;
	if (st == UDI_OK) {
		if (t->dir == UDI_SCSI_DATA_IN && !t->bucket &&
		    moved_all(rd, t, S_IN))
			actual += t->len;
		if (t->dir == UDI_SCSI_DATA_OUT && moved_all(rd, t, S_OUT))
			actual += t->len;
		if (t->bucket && moved_all(rd, t, S_IN))
			t->overrun = TRUE;
		/* A result that came just in time counts. */
		if (t->fail == UDI_STAT_TIMEOUT)
			t->fail = UDI_OK;
		if (t->overrun)
			st = UDI_STAT_DATA_OVERRUN;
		else if (t->dir == UDI_SCSI_DATA_OUT && status == 0 && actual < t->want)
			st = UDI_STAT_DATA_UNDERRUN;
	}
	if (t->fail != UDI_OK)
		st = t->fail;

	switch (t->kind) {
	case K_PROBE:
		probe_done(rd, t, st, actual);
		return;
	case K_SENSE:
		if (t->fail == UDI_OK || t->fail == UDI_STAT_TIMEOUT) {
			/* the command itself has failed with CHECK CONDITION */
			if (st == UDI_OK && status == 0 && actual >= MIN_SENSE) {
				/* never more than the PD has asked for */
				if (t->max_sense != 0 && actual > t->max_sense)
					actual = t->max_sense;
				udi_buf_write(sense_written, UDI_GCB(t->cur), b + B_SMALL,
					      actual, NULL, 0, 0, rd->path);
				return;
			}
			nak(rd, t, UDI_SCSI_STAT_NONZERO_STATUS_BYTE, ST_CHECK,
			    st != UDI_OK ? UDI_STAT_NOT_RESPONDING : UDI_STAT_HW_PROBLEM);
			return;
		}
		nak(rd, t, st, 0, UDI_OK);
		return;
	case K_IO:
		if (st != UDI_OK) {
			nak(rd, t, st, 0, UDI_OK);
			return;
		}
		if (status == ST_CHECK && t->unbind == NULL && t->ctl == NULL) {
			prepare_sense(rd, t);
			run(rd);
			return;
		}
		if (status != 0) {
			nak(rd, t, UDI_SCSI_STAT_NONZERO_STATUS_BYTE, status, UDI_OK);
			return;
		}
		if (t->dir == UDI_SCSI_DATA_IN) {
			/* This also cuts the buffer down to what has come. */
			udi_dma_mem_barrier(t->data.dmah);
			udi_buf_write(data_written, UDI_GCB(t->cur), t->data.va, actual,
				      t->cur->data_buf, 0, t->want, rd->path);
			return;
		}
		data_written(UDI_GCB(t->cur), t->cur->data_buf);
		return;
	default:				/* an abort without a command */
		idle(rd, t);
		return;
	}
}

/* The target has no command any more: the abort message is out, the target is
 * not there to take it, or the bus was reset. */
static void
aborted(rdata_t *rd, target_t *t, udi_status_t st, udi_boolean_t reset)
{
	/* A control request that came while another message was on its way still
	 * needs its own. idle() sends that. */
	if (reset || (t->ctl != NULL && block(rd, t)[B_ABORT + 1] == t->ctl_msg)) {
		t->ctl_over = TRUE;
		t->ctl_status = st;
	}
	if (t->kind != K_NONE && t->fail == UDI_OK)
		t->fail = UDI_SCSI_STAT_HD_ABORTED;
	finish(rd, t, UDI_SCSI_STAT_HD_ABORTED);
}

/* What the command will end with, unless that has been settled before: by a
 * timeout, for instance, which this is a consequence of. */
static void
blame(target_t *t, udi_status_t st)
{
	if (t->fail == UDI_OK)
		t->fail = st;
}

static void
request_reset(rdata_t *rd, udi_status_t others, const char *why)
{
	udi_debug_printf("lsi53c8xx: bus reset: %s\n", why);
	rd->want_reset = TRUE;
	rd->reset_status = others;
}

/* The bus has been reset: no target has a command any more. */
static void
reset_done(rdata_t *rd)
{
	int i;

	rd->state = OFF;
	rd->settle = SETTLE_TICKS;
	rd->woken = rd->look = rd->poll = FALSE;
	rd->pending = 0;
	rd->next = 0;
	rd->n_resets++;
	for (i = 0; i < rd->n_targets; i++) {
		target_t *t = &rd->tgt[i];

		if (!on_chip(t))
			continue;
		if (t->ctl != NULL)
			aborted(rd, t, UDI_OK, TRUE);
		else
			finish(rd, t, rd->reset_status);
	}
}

/* ---- the chip's messages ----------------------------------------------- */

static void
go_on(rdata_t *rd, target_t *t, int where)
{
	rd->next = lsi_script_at(&rd->script, where, t != NULL ? ID(rd, t) : 0);
}

/* The target went to another phase than the one that the program was in. That
 * is how a transfer ends early. Find out how much has been moved. */
static void
mismatch(rdata_t *rd, target_t *t, udi_ubit32_t at)
{
	udi_boolean_t in = at == rd->script.at[S_IN], out = at == rd->script.at[S_OUT];
	udi_ubit32_t left, *mem4 = (udi_ubit32_t *)(void *)rd->mem;
	udi_ubit32_t size = in && t->bucket ? BUCKET_SIZE : t->len;

	if ((t->state != T_RUN && t->state != T_ABORT) || ++t->mismatches > MAX_MISMATCHES) {
		blame(t, UDI_SCSI_STAT_DEVICE_PHASE_ERROR);
		request_reset(rd, UDI_SCSI_STAT_ABORTED_HD_BUS_RESET, "wrong phase");
		return;
	}
	go_on(rd, t, S_DISPATCH);
	if (!in && !out)
		return;
	left = mem4[M_DBC / 4] & 0xFFFFFFUL;
	if (out) {
		/* fetched from memory, but still in the chip */
		left += (rd->mem[M_DFIFO] - left) & 0x7F;
		if (rd->mem[M_SSTAT0] & SSTAT0_OLF)
			left++;
	}
	if (left > size) {
		blame(t, UDI_STAT_HW_PROBLEM);
		request_reset(rd, UDI_SCSI_STAT_ABORTED_HD_BUS_RESET, "bad byte count");
		return;
	}
	if (in && t->bucket) {
		if (left < size)
			t->overrun = TRUE;
		return;
	}
	t->done += t->len - left;
	t->len = left;
	if (left != 0)
		put_move(rd, t);
	else
		copy_insn(place(rd, t, in ? S_IN : S_OUT),
			  place(rd, t, in ? S_OVER_IN : S_OVER_OUT));
}

static void
message(rdata_t *rd, target_t *t)
{
	udi_ubit8_t msg = block(rd, t)[B_MSG_IN];

	/* Pointers can only be restored if they have not moved. */
	if (msg == MSG_REJECT ||
	    (msg == MSG_RESTORE && t->done == 0 && !t->overrun &&
	     !moved_all(rd, t, S_IN) && (t->dir != UDI_SCSI_DATA_OUT ||
					 !moved_all(rd, t, S_OUT)))) {
		go_on(rd, t, S_ACCEPT);
		return;
	}
	udi_debug_printf("lsi53c8xx: target %d: message %02x\n", ID(rd, t), (unsigned)msg);
	blame(t, UDI_SCSI_STAT_DEVICE_PHASE_ERROR);
	request_reset(rd, UDI_SCSI_STAT_ABORTED_HD_BUS_RESET, "unexpected message");
}

/* An INT instruction. */
static void
script_stop(rdata_t *rd, udi_ubit32_t dsps)
{
	udi_ubit32_t i = dsps >> 8;
	target_t *t = &rd->tgt[i < rd->n_targets ? i : 0];

	if (i >= rd->n_targets)
		dsps = 0;
	switch (dsps & 0xFF) {
	case A_WOKEN:
		rd->woken = FALSE;
		return;
	case A_LOST:
		/* Another target was faster. It has the bus: serve it. */
		if (t->state == T_ABORTING)
			t->state = T_ABORT;
		else if (t->state == T_RUN) {
			lsi_script_expect(&rd->script, (int)i, FALSE);
			t->state = T_WAIT;
		}
		go_on(rd, NULL, C_RESELECTED);
		return;
	case A_DONE:
		if (t->state != T_RUN && t->state != T_ABORT)
			break;
		finish(rd, t, UDI_OK);
		return;
	case A_ABORTED:
		if (t->state != T_ABORTING)
			break;
		aborted(rd, t, UDI_OK, FALSE);
		return;
	case A_MESSAGE:
		message(rd, t);
		return;
	case A_OVER_IN:
		t->done += t->len;
		t->len = 0;
		t->overrun = TRUE;
		put_bucket(rd, t);
		go_on(rd, t, S_DISPATCH);
		return;
	case A_OVER_OUT:
		/* Made-up data must not reach a disk. */
		blame(t, UDI_STAT_DATA_OVERRUN);
		block(rd, t)[B_ABORT + 1] = MSG_ABORT;
		t->state = T_ABORTING;
		t->ticks = ABORT_TICKS;
		go_on(rd, t, S_DROP);
		return;
	case A_SHORT_IN:
	case A_SHORT_OUT:
		mismatch(rd, t, rd->script.at[(dsps & 0xFF) == A_SHORT_IN ? S_IN : S_OUT]);
		return;
	case A_PHASE:
		blame(t, UDI_SCSI_STAT_DEVICE_PHASE_ERROR);
		break;
	default:				/* A_STRAY as well */
		break;
	}
	request_reset(rd, UDI_SCSI_STAT_ABORTED_HD_BUS_RESET, "unexpected stop");
}

/* L_LOOK has read the registers of the stopped chip. */
static void
looked(rdata_t *rd)
{
	udi_ubit32_t *mem4 = (udi_ubit32_t *)(void *)rd->mem;
	udi_ubit8_t sist0 = (udi_ubit8_t)(rd->mem[M_SIST0] | (rd->pending & 0xFF));
	udi_ubit8_t dstat = (udi_ubit8_t)(rd->mem[M_DSTAT] | rd->pending >> 8);
	udi_boolean_t sto = (rd->mem[M_SIST1] & SIST1_STO) || (rd->pending >> 8 & RES_STO);
	udi_ubit32_t at = mem4[M_DSP / 4] - 8 - rd->chip.bus;	/* the last instruction */
	target_t *t = NULL;

	rd->pending = 0;
	if (rd->state != RUNNING)
		return;				/* nothing new */
	rd->state = STOPPED;
	udi_dma_mem_barrier(rd->chip.dmah);
	if (at >= BLOCK_AT(0) && at < CHIP_MEM(rd->n_targets)) {
		t = &rd->tgt[(at - BLOCK_AT(0)) / BLOCK_SIZE];
		at = (at - BLOCK_AT(0)) % BLOCK_SIZE;
	}

	if (rd->mem[M_ISTAT] == 0xFF || (dstat & (DSTAT_MDPE | DSTAT_BF | DSTAT_IID))) {
		udi_debug_printf("lsi53c8xx: ISTAT %02x, DSTAT %02x, DSP %08x\n",
				 (unsigned)rd->mem[M_ISTAT], (unsigned)dstat,
				 (unsigned)mem4[M_DSP / 4]);
		request_reset(rd, UDI_STAT_HW_PROBLEM, "the chip reports an error");
	} else if (sist0 & SIST0_RST)
		request_reset(rd, UDI_SCSI_STAT_ABORTED_RMT_BUS_RESET, "another device did one");
	else if (sist0 & (SIST0_SGE | SIST0_PAR)) {
		if (t != NULL)
			blame(t, sist0 & SIST0_PAR ? UDI_SCSI_STAT_DEVICE_PARITY_ERROR :
			      UDI_STAT_HW_PROBLEM);
		request_reset(rd, UDI_SCSI_STAT_ABORTED_HD_BUS_RESET, "error on the bus");
	} else if (sto || (sist0 & SIST0_UDC)) {
		/* A timeout may show up as a disconnect too. */
		if (t != NULL && t->state == T_ABORTING)
			aborted(rd, t, UDI_SCSI_CTL_STAT_FAILED, FALSE);
		else if (t != NULL && on_chip(t))
			finish(rd, t, sto ? UDI_SCSI_STAT_SELECTION_TIMEOUT :
			       UDI_SCSI_STAT_UNEXPECTED_BUS_FREE);
		else
			request_reset(rd, UDI_SCSI_STAT_ABORTED_HD_BUS_RESET, "lost the bus");
	} else if ((sist0 & SIST0_MA) && !(dstat & DSTAT_SIR)) {
		if (t != NULL)
			mismatch(rd, t, at);
		else
			request_reset(rd, UDI_SCSI_STAT_ABORTED_HD_BUS_RESET, "wrong phase");
	} else if (dstat & DSTAT_SIR)
		script_stop(rd, mem4[M_DSPS / 4]);
	else
		request_reset(rd, UDI_SCSI_STAT_ABORTED_HD_BUS_RESET, "the chip has stopped");
}

/* ---- the engine -------------------------------------------------------- */

static void io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result);

static void
io(rdata_t *rd, int what, udi_index_t label)
{
	udi_assert(rd->io == IO_NONE);
	rd->io = what;
	udi_pio_trans(io_done, rd->io_gcb, rd->regs, label, NULL, rd->mem);
}

static void
go(rdata_t *rd, udi_ubit32_t dsp)
{
	int i;

	udi_dma_mem_barrier(rd->chip.dmah);
	for (i = 0; i < rd->n_targets; i++)
		if (rd->tgt[i].state == T_RUN && rd->tgt[i].dir == UDI_SCSI_DATA_OUT)
			udi_dma_mem_barrier(rd->tgt[i].data.dmah);
	((udi_ubit32_t *)(void *)rd->mem)[M_DSP / 4] = dsp;
	rd->next = 0;
	rd->state = RUNNING;
	io(rd, IO_GO, L_GO);
}

static void
tick(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	target_t *t;
	int i;

	rd->timer_on = FALSE;
	if (rd->settle > 0 && --rd->settle == 0) {
		udi_scsi_ctl_cb_t *ctl = rd->reset_ctl;

		rd->state = STOPPED;
		rd->reset_ctl = NULL;
		if (ctl != NULL)
			udi_scsi_ctl_ack(ctl, UDI_OK);
	}
	rd->poll = rd->state == RUNNING;	/* in case an interrupt got lost */
	for (i = 0; i < rd->n_targets; i++) {
		t = &rd->tgt[i];
		if ((t->state != T_WAIT && !on_chip(t)) || --t->ticks > 0)
			continue;
		if (t->state == T_WAIT) {	/* the bus was busy all the time */
			finish(rd, t, UDI_STAT_TIMEOUT);
			continue;
		}
		if (t->state == T_RUN) {
			udi_debug_printf("lsi53c8xx: target %d: command %02x timed out\n", i,
					 (unsigned)block(rd, t)[B_CDB]);
			t->fail = UDI_STAT_TIMEOUT;
			want_abort(t);
			continue;
		}
		t->ticks = ABORT_TICKS;
		if (!rd->want_reset)
			request_reset(rd, UDI_SCSI_STAT_ABORTED_HD_BUS_RESET,
				      "no reaction to an abort");
	}
	run(rd);
}

/* Unbinding: TRUE if the chip can be switched off. */
static udi_boolean_t
all_gone(rdata_t *rd)
{
	int i;
	udi_boolean_t gone = TRUE;

	for (i = 0; i < rd->n_targets; i++) {
		target_t *t = &rd->tgt[i];

		if (t->bound || t->state == T_BUSY)
			return FALSE;
		if (on_chip(t)) {		/* a probe */
			if (!rd->want_reset)
				request_reset(rd, UDI_SCSI_STAT_HD_ABORTED, "unbind");
			gone = FALSE;
		}
	}
	return gone;
}

/* Do the most urgent thing that is possible now. Each trans list, interrupt,
 * request and tick ends here. */
static void
run(rdata_t *rd)
{
	target_t *t, *found = NULL;
	udi_boolean_t active = FALSE, waiting = FALSE;
	udi_boolean_t gone = rd->unbind != NULL && rd->ready && all_gone(rd);
	int i;

	if (!rd->ready)
		return;
	for (i = 0; i < rd->n_targets; i++) {
		t = &rd->tgt[(rd->turn + i) % rd->n_targets];
		waiting = waiting || t->state == T_WAIT;
		active = active || on_chip(t);
		/* aborts first */
		if (t->state == T_ABORT && (found == NULL || found->state != T_ABORT))
			found = t;
		else if (t->state == T_WAIT && found == NULL)
			found = t;
	}
	if (!rd->timer_on && !gone && (rd->settle > 0 || active || waiting)) {
		udi_time_t delay;

		delay.seconds = 0;
		delay.nanoseconds = TICK_MS * 1000000UL;
		rd->timer_on = TRUE;
		udi_timer_start(tick, rd->timer_gcb, delay);
	}
	if (rd->io != IO_NONE)
		return;

	if (rd->want_reset) {
		rd->want_reset = FALSE;
		io(rd, IO_RESET, L_RESET);
	} else if (gone) {
		if (rd->timer_on)
			udi_timer_cancel(rd->timer_gcb);
		rd->timer_on = FALSE;
		rd->ready = FALSE;
		io(rd, IO_QUIET, L_QUIET);
	} else if (rd->state == OFF)
		return;
	else if (rd->look) {
		rd->look = rd->poll = FALSE;
		io(rd, IO_LOOK, L_LOOK);
	} else if (rd->state == RUNNING) {
		if (rd->poll) {
			rd->poll = FALSE;
			io(rd, IO_LOOK, L_POLL);
		} else if (found != NULL && !rd->woken) {
			rd->woken = TRUE;
			io(rd, IO_WAKE, L_WAKE);
		}
	} else if (rd->next != 0)
		go(rd, rd->next);
	else if (found != NULL) {
		i = ID(rd, found);
		rd->turn = (udi_ubit8_t)((i + 1) % rd->n_targets);
		if (found->state == T_ABORT) {
			udi_ubit8_t *b = block(rd, found);

			b[B_ABORT] = 0x80;	/* IDENTIFY, LUN 0 */
			b[B_ABORT + 1] = found->ctl != NULL ? found->ctl_msg : MSG_ABORT;
			found->state = T_ABORTING;
		} else {
			found->state = T_RUN;
			lsi_script_expect(&rd->script, i, TRUE);
		}
		go(rd, lsi_script_at(&rd->script, found->state == T_RUN ? S_START :
				     S_ABORT, i));
	} else if (active)
		go(rd, lsi_script_at(&rd->script, C_IDLE, 0));
	/* else the chip stays stopped until there is a command */
}

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("lsi53c8xx: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

/* The first reset at bind is over: look for targets once the bus is ready. */
static void
bind_done(rdata_t *rd)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;
	int i;

	rd->ready = TRUE;
	rd->bound_cb = NULL;
	for (i = 0; i < rd->n_targets; i++)
		if (i != HOST_ID) {
			prepare_probe(rd, &rd->tgt[i]);
			/* The first waits for all the others, half a second each. */
			rd->tgt[i].ticks = 10UL * MAX_TARGETS + PROBE_TICKS;
			rd->probes++;
		}
	udi_channel_event_complete(cb, UDI_OK);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	int was = rd->io;

	(void)buf;
	rd->io = IO_NONE;
	switch (was) {
	case IO_PROBE:
		if (st != UDI_OK ||
		    ((udi_ubit32_t *)(void *)rd->mem)[M_ECHO / 4] != 0x5AC30F96UL) {
			bind_fail(rd, "the registers do not work", UDI_STAT_CANNOT_BIND);
			return;
		}
		bind_program(rd);
		return;
	case IO_RESET:
		if (st != UDI_OK)
			udi_debug_printf("lsi53c8xx: reset failed: %x\n", (unsigned)st);
		reset_done(rd);
		if (rd->bound_cb != NULL)
			bind_done(rd);
		break;
	case IO_LOOK:
		if (st == UDI_OK && result != 0)
			looked(rd);
		break;
	case IO_QUIET:
		leave_bus(rd);
		return;
	default:
		break;
	}
	run(rd);
}

/* ---- interrupts -------------------------------------------------------- */

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t result = cb->intr_result;

	(void)flags;
	rd->n_intr++;
	udi_intr_event_rdy(cb);
	if (result == 0 || !rd->ready || rd->state == OFF)
		return;
	rd->pending |= result;
	rd->look = TRUE;
	run(rd);
}

/* ---- bind, in the order of the functions ------------------------------- */

static void got_id(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len);

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->state = OFF;
	rd->regs = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_instance_attr_get(got_id, UDI_GCB(cb), "pci_device_id", 0, rd->attr,
			      sizeof rd->attr);
}

static void
got_id(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;

	/* Only the 53C810 is narrow. */
	rd->n_targets = type == UDI_ATTR_UBIT32 && len == 4 &&
			UDI_ATTR32_GET(rd->attr) == 0x0001 ? 8 : MAX_TARGETS;
	udi_bus_bind_req(UDI_MCB(rd->bound_cb->params.parent_bound.bind_cb,
				 udi_bus_bind_cb_t));
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	((udi_ubit32_t *)(void *)rd->mem)[M_ECHO / 4] = 0x5AC30F96UL;
	io(rd, IO_PROBE, L_PROBE);
}

static void
got_targets(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->tgt = mem;
	udi_pio_map(regs_mapped, gcb, UDI_PCI_BAR_1, 0, REG_SIZE, reg_list,
		    NELEM(reg_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_mem_alloc(got_targets, gcb, rd->n_targets * sizeof (target_t), 0);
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
	udi_mem_alloc(got_mem, gcb, M_SIZE, UDI_MEM_MOVABLE);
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
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

/* One piece of DMA memory, or NULL and the memory is freed again. */
static udi_boolean_t
keep_mem(mem_t *m, udi_dma_handle_t h, void *va, udi_boolean_t single, udi_scgth_t *sg,
	 udi_ubit32_t size)
{
	if (va == NULL)
		return FALSE;
	if (!single || sg->scgth_num_elements != 1 || !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < size) {
		udi_dma_free(h);
		return FALSE;
	}
	m->va = va;
	m->dmah = h;
	m->bus = sg->scgth_elements.el32p[0].block_busaddr;
	return TRUE;
}

static void intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h);

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_pio_map(intr_mapped, gcb, UDI_PCI_BAR_1, 0, REG_SIZE, intr_list,
		    NELEM(intr_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_chip_mem(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	     udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;

	(void)gap;
	(void)must_swap;			/* it is accessed in bytes */
	if (!keep_mem(&rd->chip, h, mem, single, sg, CHIP_MEM(rd->n_targets)) ||
	    (rd->chip.bus & 3) != 0) {
		bind_fail(rd, "no DMA memory for the program", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->script.va = rd->chip.va;
	rd->script.bus = rd->chip.bus;
	rd->script.targets = rd->n_targets;
	if (!lsi_script_load(&rd->script)) {
		bind_fail(rd, "the program is too long", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_buf_path_alloc(got_path, gcb);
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
	udi_dma_mem_alloc(got_chip_mem, gcb, constraints, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, CHIP_MEM(rd->n_targets), 0);
}

static void
bind_program(rdata_t *rd)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 2 },
		{ UDI_DMA_ELEMENT_LENGTH_BITS, 24 }
	};

	udi_dma_constraints_attr_set(got_constraints, rd->bus_gcb, rd->constraints,
				     attrs, NELEM(attrs), 0);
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
intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->intr_regs = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, rd);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_event_cbs < EVENT_CBS) {
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, rd->intr_channel);
		return;
	}
	io(rd, IO_RESET, L_RESET);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_channel_close(rd->intr_channel);
		bind_fail(rd, "no interrupt", st);
		return;
	}
	rd->intr_attached = TRUE;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;	/* the bridge's now */
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT, rd->intr_channel);
}

/* ---- unbind ------------------------------------------------------------ */

static void
got_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

/* The chip is quiet, or was never set up. */
static void
leave_bus(rdata_t *rd)
{
	if (rd->intr_attached)
		udi_cb_alloc(got_detach, rd->io_gcb, CB_INTR_DETACH, rd->bus_gcb->channel);
	else
		udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	udi_channel_close(rd->intr_channel);
	leave_bus(rd);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	free_mem(&rd->chip);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->intr_regs);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->tgt != NULL)
		udi_mem_free(rd->tgt);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("lsi53c8xx: unbound after %u commands, %u interrupts, %u resets\n",
			 (unsigned)rd->n_cmd, (unsigned)rd->n_intr, (unsigned)rd->n_resets);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- udi_scsi HD ------------------------------------------------------- */

static void
scsi_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_data_mem(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	     udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	udi_scsi_bind_cb_t *cb = UDI_MCB(gcb, udi_scsi_bind_cb_t);
	target_t *t = target_of(gcb);

	(void)gap;
	(void)must_swap;
	if (!keep_mem(&t->data, h, mem, single, sg, DATA_SIZE)) {
		t->bound = FALSE;
		udi_scsi_bind_ack(cb, 0, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	cb->events = 0;				/* none is ever sent */
	udi_scsi_bind_ack(cb, 0, UDI_OK);
}

static void
scsi_bind_req(udi_scsi_bind_cb_t *cb, udi_ubit16_t bind_flags, udi_ubit16_t queue_depth,
	      udi_ubit16_t max_sense_len, udi_ubit16_t aen_buf_size)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	target_t *t = target_of(UDI_GCB(cb));

	(void)bind_flags;
	(void)queue_depth;
	(void)aen_buf_size;
	if (!rd->ready || rd->unbind != NULL || !t->present || t->bound) {
		udi_scsi_bind_ack(cb, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	t->bound = TRUE;
	t->max_sense = max_sense_len;
	udi_dma_mem_alloc(got_data_mem, UDI_GCB(cb), rd->constraints, UDI_DMA_IN |
			  UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN, 1, DATA_SIZE, 0);
}

/* End the target's current command with st, now or when the target agrees. */
static void
give_up(rdata_t *rd, target_t *t, udi_status_t st)
{
	switch (t->state) {
	case T_IDLE:
		idle(rd, t);
		return;
	case T_WAIT:
		t->fail = st;
		finish(rd, t, st);
		return;
	case T_RUN:
		want_abort(t);
		/* FALLTHROUGH */
	case T_ABORT:
	case T_ABORTING:
		t->fail = st;
		run(rd);
		return;
	default:				/* the result is on its way */
		return;
	}
}

static void
scsi_unbind_req(udi_scsi_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	target_t *t = target_of(UDI_GCB(cb));

	flush(t, UDI_STAT_TERMINATED);
	if (rd->reset_ctl != NULL && target_of(UDI_GCB(rd->reset_ctl)) == t) {
		udi_scsi_ctl_ack(rd->reset_ctl, UDI_STAT_TERMINATED);
		rd->reset_ctl = NULL;
	}
	t->unbind = cb;
	give_up(rd, t, UDI_STAT_TERMINATED);
}

static void
scsi_io_req(udi_scsi_io_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	target_t *t = target_of(UDI_GCB(cb));
	udi_ubit16_t dir = cb->flags & (UDI_SCSI_DATA_IN | UDI_SCSI_DATA_OUT);
	udi_status_t st = UDI_OK;

	if (!t->bound || t->unbind != NULL)
		st = UDI_STAT_TERMINATED;
	else if (cb->cdb_len == 0 || cb->cdb_len > 16 ||
		 dir == (UDI_SCSI_DATA_IN | UDI_SCSI_DATA_OUT))
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (dir != 0 && cb->data_buf != NULL && cb->data_buf->buf_size > DATA_SIZE)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (t->q_n == QUEUE)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_scsi_io_nak(cb, st, 0, UDI_OK, NULL);
		return;
	}
	t->q[(t->q_head + t->q_n) % QUEUE] = cb;
	t->q_n++;
	next_command(rd, t);
	run(rd);
}

static void
scsi_ctl_req(udi_scsi_ctl_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	target_t *t = target_of(UDI_GCB(cb));
	udi_status_t st = UDI_SCSI_STAT_HD_ABORTED;
	udi_ubit8_t msg;

	if (!t->bound || t->unbind != NULL) {
		udi_scsi_ctl_ack(cb, UDI_STAT_TERMINATED);
		return;
	}
	switch (cb->ctrl_func) {
	case UDI_SCSI_CTL_ABORT_TASK_SET:
		msg = MSG_ABORT;
		break;
	case UDI_SCSI_CTL_CLEAR_TASK_SET:
		msg = MSG_CLEAR_QUEUE;
		break;
	case UDI_SCSI_CTL_TGT_RESET:
		msg = MSG_RESET;
		st = UDI_SCSI_STAT_ABORTED_REQ_TGT_RESET;
		break;
	case UDI_SCSI_CTL_BUS_RESET:
		if (rd->reset_ctl != NULL) {
			udi_scsi_ctl_ack(cb, UDI_STAT_BUSY);
			return;
		}
		rd->reset_ctl = cb;
		request_reset(rd, UDI_SCSI_STAT_ABORTED_REQ_BUS_RESET, "requested");
		run(rd);
		return;
	default:
		udi_scsi_ctl_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (t->ctl != NULL) {
		udi_scsi_ctl_ack(cb, UDI_STAT_BUSY);
		return;
	}
	flush(t, st);
	t->ctl = cb;
	t->ctl_msg = msg;
	give_up(rd, t, st);
}

static void
scsi_event_res(udi_scsi_event_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- management -------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
attr32(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t v)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, v);
	a->attr_length = sizeof (udi_ubit32_t);
	a->attr_type = UDI_ATTR_UBIT32;
}

/* n characters of INQUIRY data, without trailing blanks */
static void
attr_str(udi_instance_attr_list_t *a, const char *name, const udi_ubit8_t *p,
	 udi_ubit8_t n)
{
	while (n > 0 && (p[n - 1] == ' ' || p[n - 1] == 0))
		n--;
	udi_strcpy(a->attr_name, name);
	udi_memcpy(a->attr_value, p, n);
	a->attr_value[n] = 0;
	a->attr_length = (udi_ubit8_t)(n + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
enumerate_next(rdata_t *rd, udi_enumerate_cb_t *cb)
{
	udi_instance_attr_list_t *a = cb->attr_list;
	udi_ubit8_t loc[2];
	target_t *t;
	int i;

	while (rd->enum_next < rd->n_targets && !rd->tgt[rd->enum_next].present)
		rd->enum_next++;
	if (rd->enum_next == rd->n_targets || rd->unbind != NULL) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	i = rd->enum_next++;
	t = &rd->tgt[i];
	attr32(a++, "scsi_bus", 0);
	attr32(a++, "scsi_target", (udi_ubit32_t)i);
	udi_strcpy(a->attr_name, "scsi_lun");
	udi_memset(a->attr_value, 0, 8);
	a->attr_length = 8;
	a->attr_type = UDI_ATTR_ARRAY8;
	a++;
	attr32(a++, "scsi_dev_type", t->inquiry[0] & 0x1F);
	attr32(a++, "scsi_dev_pqual", 0);
	attr_str(a++, "scsi_vendor_id", t->inquiry + 8, 8);
	attr_str(a++, "scsi_product_id", t->inquiry + 16, 16);
	attr_str(a++, "scsi_product_rev", t->inquiry + 32, 4);
	attr_str(a++, "identifier", t->inquiry + 8, 28);	/* all three */
	loc[0] = (udi_ubit8_t)(i < 10 ? '0' + i : 'a' + i - 10);
	attr_str(a++, "address_locator", loc, 1);
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = (udi_ubit32_t)i;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_SCSI);
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_next = 0;
		if (rd->tgt == NULL || rd->unbind != NULL)
			break;
		if (rd->probes > 0 && rd->enum_wait == NULL) {
			rd->enum_wait = cb;
			return;
		}
		enumerate_next(rd, cb);
		return;
	case UDI_ENUMERATE_NEXT:
		enumerate_next(rd, cb);
		return;
	case UDI_ENUMERATE_NEW:
		if (rd->enum_new != NULL)
			break;
		rd->enum_new = cb;
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		break;
	}
	udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
}

static void
enum_drop(udi_enumerate_cb_t **p)
{
	udi_enumerate_cb_t *cb = *p;

	*p = NULL;
	if (cb != NULL)
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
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
	enum_drop(&rd->enum_wait);
	enum_drop(&rd->enum_new);
	if (rd->ready)
		run(rd);			/* first the PDs, then the chip */
	else
		leave_bus(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------- */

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
static udi_scsi_hd_ops_t scsi_ops = {
	scsi_channel_event_ind, scsi_bind_req, scsi_unbind_req, scsi_io_req,
	scsi_ctl_req, scsi_event_res
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, N_ATTR, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_SCSI, META_SCSI, UDI_SCSI_HD_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&scsi_ops, op_flags },
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, op_flags },
	{ 0, 0, 0, 0, NULL, NULL }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0, 0, 0, 0, 0, NULL }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0, 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
