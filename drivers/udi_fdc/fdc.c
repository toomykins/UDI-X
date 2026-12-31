/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_fdc/fdc.c -- floppy disk controllers of the 82077AA kind, a
 * udi_x_blk (draft 0.91) provider with one child for each drive.
 *
 * One request at a time runs on the controller. go() carries it from step to
 * step. A step starts at most one thing that takes time (a trans list, a wait
 * for the interrupt, a pause, a copy), and its callback calls go() again.
 * Steps that several others need are subprocedures: call() and ret().
 *
 * On a PC the data goes through the 8237 (drivers/common/isadma) and a buffer
 * below 16 MiB. A controller without a DMA channel hands over each byte
 * through its FIFO. Sectors that are read are then taken by the interrupt
 * preprocessing list, as the interrupt line stays asserted until they are.
 *
 * PROVENANCE.md has the sources and the limits.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#ifndef UDI_X_BLK_VERSION
#define UDI_X_BLK_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_blk.h>
#include "isadma.h"
#include "fdc_reg.h"

#define META_BUS	1
#define META_BLK	2
#define OPS_BUS		1
#define OPS_BLK		2
#define OPS_INTR	3
#define CB_BUS_BIND	1
#define CB_INTR_ATTACH	2
#define CB_INTR_EVENT	3
#define CB_INTR_DETACH	4
#define CB_BLK_EVENT	5
#define CB_GCB		6

#define UNITS		2
#define SECTOR		512UL
#define QUEUE		4		/* requests per drive */
#define MAX_TRANSFER	128		/* blocks per request */
#define DMA_SECTORS	72		/* a cylinder of the largest format */
#define PIO_SECTORS	4		/* what an event's scratch space holds */
#define SPT_MIN		8
#define SPT_MAX		48
#define EVENT_CBS	4
#define TRIES		3

/* milliseconds */
#define T_SPIN_UP	500
#define T_SETTLE	15
#define T_MOTOR_OFF	3000
#define T_RESET		500
#define T_SEEK		2000
#define T_TRANSFER	3000

/* ---- trans lists ------------------------------------------------------------ */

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
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (udi_ubit16_t)(v) }
#define ADD(r, v)	{ UDI_PIO_ADD_IMM + (r), B2, (udi_ubit16_t)(v) }
#define COPY(to, from)	{ UDI_PIO_LOAD + UDI_PIO_DIRECT + (from), B2, (to) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B2, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B2, UDI_PIO_NZ }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B1, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B1, (reg) }
#define LOAD(at, r)	{ UDI_PIO_LOAD + UDI_PIO_SCRATCH + (at), B1, (r) }
#define STORE(at, r)	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + (at), B1, (r) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define END(r)		{ UDI_PIO_END, B2, (r) }
/* branch if (r & mask) == value; spoils s and t */
#define IF(r, mask, value, s, t, n) \
	COPY(s, r), { UDI_PIO_AND_IMM + (s), B2, (mask) }, IMM(t, value), \
	{ UDI_PIO_XOR + (s), B2, (t) }, SKIPNZ(s), BR(n)
/* wait us, count r down and go back to n unless it is 0 */
#define AGAIN(r, us, n)	DELAY(us), ADD(r, -1), SKIPZ(r), BR(n)

/*
 * Commands. The scratch space:
 */
#define S_DOR		0
#define S_NOUT		1	/* bytes of the command */
#define S_NRES		2	/* results to read at once, 0 or 1 */
#define S_COUNT		4	/* 16 bits: bytes of data, for L_WRITE */
#define S_OUT		6
#define S_RES		16
#define SCRATCH		24
/* labels. The lists end with the number of results, or one of these: */
#define L_COMMAND	0
#define L_DOR		1	/* set FD_DOR first */
#define L_WRITE		2	/* write with data from mem, up to the results */
#define E_DEAF		0x100	/* it takes no command */
#define E_MUTE		0x101	/* it gives no result */
#define E_STARVED	0x102	/* it does not take the data */

static udi_pio_trans_t command_list[] = {
	IMM(R2, 0),
	LABEL(9),
	IMM(R7, S_NOUT), LOAD(R7, R6),
	IMM(R7, S_OUT),
	LABEL(10),
	SKIPNZ(R6), BR(20),
	IMM(R5, 1000),
	LABEL(11),
	IN(R1, FD_MSR),
	IF(R1, MSR_RQM | MSR_DIO, MSR_RQM, R3, R4, 12),
	IF(R1, MSR_RQM | MSR_DIO, MSR_RQM | MSR_DIO, R3, R4, 19),
	AGAIN(R5, 10, 11), ENDI(E_DEAF),
	LABEL(12),
	LOAD(R7, R0), OUT(R0, FD_FIFO),
	ADD(R7, 1), ADD(R6, -1), BR(10),

	LABEL(19),			/* not a command that it knows */
	IMM(R6, 1), IMM(R2, 0), BR(21),
	LABEL(20),
	SKIPZ(R2), BR(40),
	IMM(R7, S_NRES), LOAD(R7, R6),
	LABEL(21),
	IMM(R7, S_RES),
	LABEL(22),
	SKIPNZ(R6), BR(29),
	IMM(R5, 2500),
	LABEL(23),
	IN(R1, FD_MSR),
	IF(R1, MSR_RQM | MSR_DIO, MSR_RQM | MSR_DIO, R3, R4, 24),
	AGAIN(R5, 10, 23), ENDI(E_MUTE),
	LABEL(24),
	IN(R0, FD_FIFO), STORE(R7, R0),
	ADD(R7, 1), ADD(R6, -1), BR(22),
	LABEL(29),
	ADD(R7, -S_RES), END(R7),

	LABEL(L_DOR),
	IMM(R2, 0),
	IMM(R7, S_DOR), LOAD(R7, R0), OUT(R0, FD_DOR), DELAY(20),
	BR(9),

	/* The controller's interrupt would stay asserted all the time that
	 * this takes. FD_DOR has its gate closed, for chips in PC/AT mode. */
	LABEL(L_WRITE),
	IMM(R2, 1),
	IMM(R7, S_DOR), LOAD(R7, R0), OUT(R0, FD_DOR), DELAY(5),
	BR(9),
	LABEL(40),
	IMM(R7, S_COUNT), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R7, B2, R6 },
	IMM(R7, 0),
	LABEL(41),
	SKIPNZ(R6), BR(45),
	/* The first bytes fill the FIFO. The next has to wait until the sector
	 * comes round, up to one revolution, and then they are due every 16 us. */
	IMM(R5, 62500),
	LABEL(42),
	IN(R1, FD_MSR),
	IF(R1, MSR_RQM | MSR_DIO, MSR_RQM, R3, R4, 43),
	IF(R1, MSR_RQM | MSR_DIO, MSR_RQM | MSR_DIO, R3, R4, 45),
	AGAIN(R5, 4, 42), ENDI(E_STARVED),
	LABEL(43),
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R7, B1, R0 }, OUT(R0, FD_FIFO),
	ADD(R7, 1), ADD(R6, -1), BR(41),
	LABEL(45),
	IMM(R6, 7), BR(21)
};

/* The register at offset 7: write scratch byte 0, or read. */
#define L_CCR		0
#define L_DIR		1
static udi_pio_trans_t rate_list[] = {
	IMM(R7, 0), LOAD(R7, R0), OUT(R0, 0), ENDI(0),
	LABEL(L_DIR),
	IN(R0, 0), END(R0)
};

/*
 * Interrupts. The list takes whatever the controller has: data and results,
 * or after a seek or reset nothing, and then SENSE INTERRUPT STATUS tells.
 * With the last control block (2) or without any (3) there is no place for
 * it. It is then thrown away, and the request ends with a timeout. An event's
 * scratch space, of which the first byte is the environment's:
 */
#define I_KIND		1
#define I_COUNT		2	/* 16 bits: bytes of data */
#define I_RES		4
#define I_NRES		14
#define I_DATA		16
#define KIND_SENSE	1	/* two results */
#define KIND_TRANSFER	2	/* data, results, or both */
#define PIO_BYTES	(PIO_SECTORS * 512)
#define BUDGET		(PIO_BYTES + 512)

static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R7, 0), STORE(R7, R0), ENDI(0),

	LABEL(1),
	IMM(R2, 1), BR(10),
	LABEL(2), LABEL(3),
	IMM(R2, 0),
	LABEL(10),
	IMM(R4, I_RES), IMM(R6, I_DATA), IMM(R5, BUDGET),
	IN(R1, FD_MSR),
	IF(R1, MSR_RQM | MSR_DIO | MSR_BUSY, MSR_RQM, R0, R3, 50),
	LABEL(11),
	IN(R1, FD_MSR),
	IF(R1, MSR_RQM | MSR_DIO, MSR_RQM | MSR_DIO, R0, R3, 13),
	/* Between two results it is busy for a moment. Data has pauses of a
	 * whole gap, and an interrupt after it. */
	COPY(R0, R4), ADD(R0, -I_RES), SKIPNZ(R0), BR(30),
	IF(R1, MSR_BUSY, 0, R0, R3, 30),
	AGAIN(R5, 5, 11), BR(30),
	LABEL(13),
	IN(R0, FD_FIFO),
	{ UDI_PIO_AND_IMM + R1, B2, MSR_NDMA }, SKIPNZ(R1), BR(15),
	SKIPNZ(R2), BR(17),
	COPY(R3, R6), ADD(R3, -(I_DATA + PIO_BYTES)), SKIPNZ(R3), BR(17),
	STORE(R6, R0), ADD(R6, 1), BR(17),
	LABEL(15),
	COPY(R3, R4), ADD(R3, -I_NRES), SKIPNZ(R3), BR(17),
	SKIPZ(R2), STORE(R4, R0),
	ADD(R4, 1),
	LABEL(17),
	ADD(R5, -1), SKIPZ(R5), BR(11),
	LABEL(30),
	ADD(R5, -BUDGET), SKIPNZ(R5), BR(60),
	SKIPNZ(R2), BR(61),
	ADD(R6, -I_DATA), IMM(R7, I_COUNT),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R7, B2, R6 },
	ADD(R4, -I_RES), IMM(R7, I_NRES), STORE(R7, R4),
	IMM(R0, KIND_TRANSFER), IMM(R7, I_KIND), STORE(R7, R0),
	ENDI(0),

	LABEL(50),
	IMM(R5, 4),				/* drives after a reset */
	LABEL(51),
	IMM(R0, CMD_SENSE_INT), OUT(R0, FD_FIFO),
	IMM(R7, 200),
	LABEL(52),
	IN(R1, FD_MSR),
	IF(R1, MSR_RQM | MSR_DIO, MSR_RQM | MSR_DIO, R0, R3, 53),
	AGAIN(R7, 5, 52), BR(56),
	LABEL(53),
	IN(R4, FD_FIFO),
	IF(R4, 0xFF, ST0_INVALID, R0, R3, 56),	/* nothing was pending */
	IMM(R7, 200),
	LABEL(54),
	IN(R1, FD_MSR),
	IF(R1, MSR_RQM | MSR_DIO, MSR_RQM | MSR_DIO, R0, R3, 55),
	AGAIN(R7, 5, 54), BR(56),
	LABEL(55),
	IN(R0, FD_FIFO), IMM(R6, 0),
	SKIPNZ(R2), BR(57),
	IMM(R7, I_RES), STORE(R7, R4), ADD(R7, 1), STORE(R7, R0),
	LABEL(57),
	{ UDI_PIO_AND_IMM + R4, B2, ST0_CODE }, ADD(R4, -ST0_POLL),
	SKIPZ(R4), BR(56),
	IMM(R7, 200),
	LABEL(58),
	IN(R1, FD_MSR),
	IF(R1, MSR_RQM | MSR_DIO | MSR_BUSY, MSR_RQM, R0, R3, 59),
	AGAIN(R7, 5, 58), BR(56),
	LABEL(59),
	ADD(R5, -1), SKIPZ(R5), BR(51),
	LABEL(56),
	SKIPZ(R6), BR(60),
	SKIPNZ(R2), BR(61),
	IMM(R0, KIND_SENSE), IMM(R7, I_KIND), STORE(R7, R0),
	ENDI(0),

	LABEL(60),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R7, 0), STORE(R7, R0), ENDI(0),
	LABEL(61),
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R7, 0), STORE(R7, R0), ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------ */

struct fdc;

typedef struct {
	struct fdc	*fdc;
	udi_ubit8_t	index;
	udi_boolean_t	present;
	/* the medium */
	udi_boolean_t	known;		/* the rest is as of the last look */
	udi_ubit8_t	medium;		/* MEDIUM_* */
	udi_boolean_t	protect;
	udi_ubit8_t	cyls, heads, spt, rate;
	udi_ubit32_t	gen;
	/* the drive */
	int		cyl;		/* -1: the head may be anywhere */
	udi_boolean_t	spinning;	/* at full speed */
	/* the child */
	udi_boolean_t	bound;
	udi_x_blk_info_cb_t *info_cb;	/* waits for a look at the drive */
	udi_boolean_t	binding;	/* it is the bind request */
	udi_x_blk_info_cb_t *unbind_cb;
	udi_x_blk_event_cb_t *event_cb;	/* NULL: with the client, or none */
	udi_boolean_t	event_out, event_due;
	udi_x_blk_io_cb_t *queue[QUEUE];
	unsigned	head, queued;
} unit_t;

enum { MEDIUM_NONE, MEDIUM_BAD, MEDIUM_GOOD };

typedef struct {			/* starts like udi_child_chan_context_t */
	struct fdc	*fdc;
	udi_ubit32_t	child_ID;
} chan_t;

#define STACK	8

typedef struct fdc {
	udi_init_context_t init_context;
	udi_channel_event_cb_t *bound_cb;
	udi_status_t	bind_status;
	udi_cb_t	*bus_gcb;
	udi_cb_t	*gcb, *timer_gcb, *motor_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints, constrained;
	char		bus_type[16];
	udi_ubit32_t	channel;
	udi_boolean_t	asked_channel, dma;
	udi_pio_handle_t regs, rate_regs, dma_regs, intr_regs;
	isadma_trans_t	dma_list[ISADMA_LIST];
	udi_dma_handle_t dmah;
	udi_ubit8_t	*data;
	udi_ubit32_t	data_bus;
	udi_buf_path_t	path;
	udi_boolean_t	have_path, attached, ready;
	udi_channel_t	intr_channel;
	unsigned	n_event_cbs;
	unit_t		unit[UNITS];
	unsigned	enumerated;

	/* the steps */
	int		step, stack[STACK];
	unsigned	depth;
	udi_boolean_t	running, busy;
	udi_boolean_t	in_command, closing;	/* the trans list that runs */
	udi_boolean_t	timer_on, waiting;	/* for an interrupt */
	udi_boolean_t	motor_timer_on, motor_off;
	udi_boolean_t	abort;		/* give the request back soon */
	udi_mgmt_cb_t	*unbind;

	/* the controller */
	udi_ubit8_t	dor;		/* as set last */
	udi_boolean_t	respecify;	/* SPECIFY is due */
	int		rate_set, perpendicular;	/* -1: unknown */
	udi_boolean_t	need_reset, dma_open;
	unsigned	patience;	/* ms for a command that ends by interrupt, else 0 */
	udi_boolean_t	pending;	/* it has not ended */
	udi_boolean_t	event;		/* it has */
	udi_ubit16_t	pio;		/* result of the last trans list */
	udi_ubit8_t	res[10];
	unsigned	nres;
	udi_ubit32_t	wanted;		/* bytes to read through the FIFO */
	udi_ubit32_t	taken;		/* and those that came */
	udi_boolean_t	checking;	/* into the second half of f->data */
	udi_ubit32_t	left;		/* bytes that the 8237 did not move */
	unsigned long	interrupts, errors, retries, checks;

	/* arguments and results of the subprocedures */
	unit_t		*u;
	udi_status_t	st;
	udi_ubit32_t	detail;
	unsigned	a_cyl, a_head, a_sector, a_count, a_rate, a_tries;
	udi_boolean_t	a_write, a_spin;
	unsigned	n_homes, n_rate, n_id, n_wraps, n_last, n_max;

	/* the request */
	udi_x_blk_io_cb_t *io;
	unsigned	last_unit;
	udi_ubit32_t	done, count;
	udi_ubit32_t	gen;
	udi_status_t	io_status;
	udi_buf_t	*buf;
} fdc_t;

/* Subprocedures are marked with their arguments. All return f->st. */
enum {
	S_IDLE, S_MOTOR, S_MOTOR_DONE,
	S_INIT, S_INIT_RESET, S_VERSION, S_UNIT, S_RECALIBRATED, S_STEPPED, S_HOME, S_READY,
	S_LOOKED, S_IO, S_PIECE, S_MOVED, S_FAILED, S_FAILED_LOOK, S_COPIED, S_FINISH,
	S_ABORTED, S_SHUT,
	/* reset the controller */
	P_RESET, RESET_LOW, RESET_HIGH, RESET_EVENT,
	/* select f->u with its motor on, and with a_spin at full speed */
	P_SELECT, SELECT_DONE, SELECT_SPIN,
	/* move f->u's head to track 0, or to a_cyl */
	P_HOME, HOME_START, HOME_AGAIN, HOME_EVENT,
	P_SEEK, SEEK_SELECTED, SEEK_EVENT, SEEK_SETTLED,
	/* set a_rate */
	P_RATE, RATE_SET, RATE_DONE,
	/* read the next sector header under a_head into f->res */
	P_ID, ID_START, ID_EVENT,
	/* move a_count sectors at a_cyl, a_head, a_sector to or from f->data */
	P_XFER, XFER_START, XFER_SELECTED, XFER_DIR, XFER_SEEKED, XFER_RATE, XFER_COMMAND, XFER_EVENT, XFER_CLOSED,
	XFER_RESET, XFER_CHECKED,
	/* the same, a_tries times */
	P_TRY, TRY_DONE,
	/* find the format of the disk in f->u */
	P_PROBE, PROBE_HOMED, PROBE_SENSED, PROBE_RATE, PROBE_ID, PROBE_MORE,
	PROBE_MORE_DONE, PROBE_LAST, PROBE_HEAD1, PROBE_80, PROBE_40, PROBE_GOOD,
	/* see if f->u has another disk, or none */
	P_LOOK, LOOK_RESET, LOOK_SELECTED, LOOK_DIR, LOOK_HOMED, LOOK_STEPPED, LOOK_AGAIN,
	LOOK_PROBED
};

/* FD_CCR's codes, the most likely one first */
#define RATE_500K	0
#define RATE_300K	1
#define RATE_250K	2
#define RATE_1M		3
static const udi_ubit8_t rates[] = { RATE_500K, RATE_250K, RATE_300K, RATE_1M };

static void go(fdc_t *f);
static void shut(fdc_t *f);

static void
call(fdc_t *f, int procedure, int next)
{
	udi_assert(f->depth < STACK);
	f->stack[f->depth++] = next;
	f->step = procedure;
}

static void
ret(fdc_t *f, udi_status_t st)
{
	f->st = st;
	f->step = f->stack[--f->depth];
}

/* ---- things that take time ---------------------------------------------------- */

static void
timer_done(udi_cb_t *gcb)
{
	fdc_t *f = gcb->context;

	f->timer_on = FALSE;
	f->waiting = FALSE;
	f->busy = FALSE;
	go(f);
}

static void
pause(fdc_t *f, unsigned ms)
{
	udi_time_t t;

	t.seconds = ms / 1000;
	t.nanoseconds = (udi_ubit32_t)(ms % 1000) * 1000000UL;
	f->busy = TRUE;
	f->timer_on = TRUE;
	udi_timer_start(timer_done, f->timer_gcb, t);
}

static void
stop_waiting(fdc_t *f)
{
	udi_timer_cancel(f->timer_gcb);
	f->timer_on = FALSE;
	f->waiting = FALSE;
	f->busy = FALSE;
}

static void
listed(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	fdc_t *f = gcb->context;
	const udi_ubit8_t *s = gcb->scratch;

	(void)buf;
	f->pio = st == UDI_OK ? result : E_DEAF;
	f->busy = FALSE;
	if (f->closing) {
		f->closing = FALSE;
		f->left = isadma_left(f->channel, result);
	}
	if (f->patience != 0) {
		/* This command ends with an interrupt, which may have come. */
		unsigned ms = f->patience;

		f->patience = 0;
		if (f->pio == 0 && !f->event && !f->abort) {
			f->in_command = FALSE;
			f->waiting = TRUE;
			pause(f, ms);
			return;
		}
	} else if (f->in_command && f->pio != 0 && f->pio <= 7) {
		udi_memcpy(f->res, s + S_RES, f->pio);
		f->nres = f->pio;
	}
	f->in_command = FALSE;
	go(f);
}

static void
run_list(fdc_t *f, udi_pio_handle_t handle, udi_index_t label)
{
	f->busy = TRUE;
	udi_pio_trans(listed, f->gcb, handle, label, NULL, f->dma ? NULL : f->data);
}

/* Give a command. If patience is not 0, the next step comes after the
 * interrupt, with f->event set, or after so many ms. Otherwise the list itself
 * reads the results. */
static void
command(fdc_t *f, udi_index_t label, const udi_ubit8_t *bytes, unsigned n, unsigned results,
	unsigned patience)
{
	udi_ubit8_t *s = f->gcb->scratch;

	s[S_DOR] = f->dor;
	s[S_NOUT] = (udi_ubit8_t)n;
	s[S_NRES] = (udi_ubit8_t)results;
	if (n != 0)
		udi_memcpy(s + S_OUT, bytes, n);
	f->event = FALSE;
	f->nres = 0;
	/* Only a read has data. What the controller offers otherwise is dropped. */
	f->wanted = !f->dma && n != 0 && (bytes[0] & 0x1F) == CMD_READ ?
		    (udi_ubit32_t)f->a_count * SECTOR : 0;
	f->taken = 0;
	f->patience = patience;
	f->pending = patience != 0;
	f->in_command = TRUE;
	run_list(f, f->regs, label);
}

/* The same for one of the short ones. */
static void
command2(fdc_t *f, unsigned a, unsigned b, unsigned results, unsigned patience)
{
	udi_ubit8_t bytes[2];

	bytes[0] = (udi_ubit8_t)a;
	bytes[1] = (udi_ubit8_t)b;
	command(f, L_COMMAND, bytes, 2, results, patience);
}

/* Whenever the controller is set up or FD_DOR written, the choice between DMA
 * and data through the FIFO is made again: QEMU keeps one bit for both. */
static unsigned
specify(fdc_t *f, udi_ubit8_t *bytes)
{
	bytes[0] = CMD_SPECIFY;
	bytes[1] = 0xAF;	/* 6 ms a step and head unload 240 ms at 500 kbit/s */
	bytes[2] = (udi_ubit8_t)(8 << 1 | !f->dma);	/* head load 16 ms */
	return 3;
}

static void
write_dor(fdc_t *f, udi_ubit8_t value)
{
	udi_ubit8_t bytes[3];

	f->dor = value;
	f->respecify = FALSE;
	command(f, L_DOR, bytes, value & DOR_RUN ? specify(f, bytes) : 0, 0, 0);
}

static void
motor_timer_done(udi_cb_t *gcb)
{
	fdc_t *f = gcb->context;

	f->motor_timer_on = FALSE;
	f->motor_off = TRUE;
	go(f);
}

static void
cancel_motor_timer(fdc_t *f)
{
	if (f->motor_timer_on) {
		udi_timer_cancel(f->motor_gcb);
		f->motor_timer_on = FALSE;
	}
	f->motor_off = FALSE;
}

/* ---- the client's view ---------------------------------------------------------- */

static udi_ubit32_t
blocks(const unit_t *u)
{
	return u->medium == MEDIUM_GOOD ? (udi_ubit32_t)u->cyls * u->heads * u->spt : 0;
}

static void
fill_info(const unit_t *u, udi_x_blk_info_cb_t *cb)
{
	cb->meta_version = UDI_X_BLK_VERSION;
	cb->max_req = QUEUE;
	cb->n_ind = 1;
	cb->instance_flags = 0;
	cb->flags = UDI_X_BLK_F_REMOVABLE | UDI_X_BLK_F_ROTATIONAL;
	if (u->medium == MEDIUM_NONE)
		cb->flags |= UDI_X_BLK_F_NO_MEDIUM;
	else if (u->protect)
		cb->flags |= UDI_X_BLK_F_READ_ONLY;
	cb->block_size = SECTOR;
	cb->blocks_lo = blocks(u);
	cb->blocks_hi = 0;
	cb->media_gen = u->gen;
	cb->max_transfer = MAX_TRANSFER;
	cb->opt_transfer = u->medium == MEDIUM_GOOD ? (udi_ubit32_t)u->heads * u->spt : 0;
	cb->max_discard = 0;
	cb->discard_gran = 0;
	cb->align_offset = 0;
	cb->phys_shift = 0;
	cb->reserved = 0;
	udi_memset(cb->ident, 0, sizeof cb->ident);
	udi_strcpy((char *)cb->ident, "Floppy disk drive 0");
	cb->ident[18] = (udi_ubit8_t)('0' + u->index);
}

static void
send_event(unit_t *u)
{
	udi_x_blk_event_cb_t *cb = u->event_cb;

	if (!u->event_due || cb == NULL || !u->bound || u->unbind_cb != NULL)
		return;
	u->event_due = FALSE;
	u->event_cb = NULL;
	u->event_out = TRUE;
	cb->event = UDI_X_BLK_EV_CHANGED;
	udi_memset(cb->reserved, 0, sizeof cb->reserved);
	cb->media_gen = u->gen;
	cb->when.sec = cb->when.nsec = 0;
	udi_x_blk_event_ind(cb);
}

/* What needs no look at the drive. */
static udi_status_t
check_form(const udi_x_blk_io_cb_t *io)
{
	switch (io->op) {
	case UDI_X_BLK_OP_READ:
		if (io->flags != 0 || io->count > MAX_TRANSFER)
			return UDI_STAT_NOT_UNDERSTOOD;
		break;
	case UDI_X_BLK_OP_WRITE:
		/* Every write is on the disk before the answer. */
		if ((io->flags & ~UDI_X_BLK_IO_FUA) != 0 || io->count > MAX_TRANSFER ||
		    io->data_buf == NULL || io->data_buf->buf_size != io->count * SECTOR)
			return UDI_STAT_NOT_UNDERSTOOD;
		break;
	case UDI_X_BLK_OP_FLUSH:
		if (io->flags != 0 || io->lba_lo != 0 || io->lba_hi != 0 || io->count != 0)
			return UDI_STAT_NOT_UNDERSTOOD;
		break;
	default:
		return UDI_STAT_NOT_SUPPORTED;
	}
	return UDI_OK;
}

static udi_status_t
check_medium(const unit_t *u, const udi_x_blk_io_cb_t *io)
{
	udi_ubit32_t n = blocks(u);

	if (u->medium == MEDIUM_NONE)
		return UDI_X_BLK_STAT_NO_MEDIUM;
	if (io->media_gen != 0 && io->media_gen != u->gen)
		return UDI_X_BLK_STAT_MEDIA_CHANGED;
	if (io->op == UDI_X_BLK_OP_FLUSH)
		return UDI_OK;
	if (u->medium == MEDIUM_BAD)
		return UDI_X_BLK_STAT_MEDIUM;
	if (io->count == 0 || io->lba_hi != 0 || io->lba_lo >= n || io->count > n - io->lba_lo)
		return UDI_X_BLK_STAT_RANGE;
	if (io->op == UDI_X_BLK_OP_WRITE && u->protect)
		return UDI_X_BLK_STAT_READ_ONLY;
	return UDI_OK;
}

static void
answer(udi_x_blk_io_cb_t *io, udi_status_t st, udi_ubit32_t done, udi_ubit32_t detail)
{
	io->done = done;
	io->detail = detail;
	udi_x_blk_io_ack(io, st);
}

static void
end_child(unit_t *u)
{
	udi_x_blk_info_cb_t *cb = u->unbind_cb;

	if (cb == NULL || u->event_out || u->info_cb != NULL || u->queued != 0 ||
	    (u->fdc->io != NULL && u->fdc->u == u))
		return;
	u->unbind_cb = NULL;
	if (u->event_cb != NULL) {
		udi_cb_free(UDI_GCB(u->event_cb));
		u->event_cb = NULL;
	}
	u->bound = FALSE;
	udi_x_blk_unbind_ack(cb);
}

/* The bind control block's look at the drive is over. */
static void
got_event_block(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	chan_t *c = gcb->context;
	unit_t *u = &c->fdc->unit[c->child_ID];
	udi_x_blk_info_cb_t *cb = UDI_MCB(gcb, udi_x_blk_info_cb_t);

	new_cb->context = c;
	u->event_cb = UDI_MCB(new_cb, udi_x_blk_event_cb_t);
	u->bound = TRUE;
	u->event_due = FALSE;
	u->binding = FALSE;
	fill_info(u, cb);
	udi_x_blk_bind_ack(cb, UDI_OK);
}

static void
answer_info(unit_t *u, udi_status_t st)
{
	udi_x_blk_info_cb_t *cb = u->info_cb;

	u->info_cb = NULL;
	if (u->binding && st == UDI_OK) {
		udi_cb_alloc(got_event_block, UDI_GCB(cb), CB_BLK_EVENT, UDI_GCB(cb)->channel);
		return;
	}
	fill_info(u, cb);
	if (u->binding) {
		u->binding = FALSE;
		udi_x_blk_bind_ack(cb, st);
	} else {
		udi_x_blk_info_ack(cb, st);
	}
}

/* ---- the steps ------------------------------------------------------------------ */

static void
got_piece(udi_cb_t *gcb, udi_buf_t *buf)
{
	fdc_t *f = ((chan_t *)gcb->context)->fdc;

	f->buf = buf;
	f->busy = FALSE;
	go(f);
}

/* The status for the results of a transfer. */
static udi_status_t
judge(fdc_t *f)
{
	unsigned st0 = f->res[0], st1 = f->res[1], st2 = f->res[2];
	udi_ubit32_t bytes = (udi_ubit32_t)f->a_count * SECTOR;
	udi_boolean_t whole = f->dma ? f->left == 0 : f->a_write || f->taken == bytes;

	f->detail = (udi_ubit32_t)st0 << 16 | (udi_ubit32_t)st1 << 8 | st2;
	if ((st0 & ST0_CODE) == 0)
		return whole ? UDI_OK : UDI_STAT_HW_PROBLEM;
	/* Without DMA nobody gives a terminal count. The command then ends at
	 * the last sector that it names, and calls that abnormal. */
	if (!f->dma && (st0 & ST0_CODE) == ST0_ABNORMAL && st1 == ST1_END && st2 == 0 && whole)
		return UDI_OK;
	if (st1 & ST1_PROTECTED)
		return UDI_X_BLK_STAT_READ_ONLY;
	if ((st1 & (ST1_CRC | ST1_NO_DATA | ST1_NO_MARK)) != 0 || st2 != 0)
		return UDI_X_BLK_STAT_MEDIUM;
	return UDI_STAT_HW_PROBLEM;
}

static void
start_transfer(fdc_t *f)
{
	unit_t *u = f->u;
	udi_ubit8_t b[9];
	unsigned last = f->a_sector + f->a_count - 1;

	b[0] = (udi_ubit8_t)((f->a_write ? CMD_WRITE : CMD_READ) | CMD_MFM);
	b[1] = (udi_ubit8_t)(u->index | f->a_head << 2);
	b[2] = (udi_ubit8_t)f->a_cyl;
	b[3] = (udi_ubit8_t)f->a_head;
	b[4] = (udi_ubit8_t)f->a_sector;
	b[5] = 2;				/* 512 bytes */
	b[6] = (udi_ubit8_t)last;
	if (f->a_count > 1 && last > u->spt) {
		/* On to the other head, until the 8237's terminal count. */
		b[6] = u->spt;
		b[0] |= CMD_MT;
	}
	b[7] = 0x1B;				/* gap */
	b[8] = 0xFF;
	if (f->dma || !f->a_write) {
		command(f, L_COMMAND, b, 9, 0, T_TRANSFER);
	} else {
		udi_ubit16_t n = (udi_ubit16_t)(f->a_count * SECTOR);

		/* The next P_SELECT opens the gate again. */
		f->dor = (udi_ubit8_t)(f->dor & ~DOR_GATE);
		udi_memcpy((udi_ubit8_t *)f->gcb->scratch + S_COUNT, &n, sizeof n);
		command(f, L_WRITE, b, 9, 0, 0);
	}
}

/* The next request, in turn for each drive. FALSE: there is none. */
static udi_boolean_t
next_request(fdc_t *f)
{
	unsigned i;

	for (i = 1; i <= UNITS; i++) {
		unit_t *u = &f->unit[(f->last_unit + i) % UNITS];

		if (u->info_cb == NULL && u->queued == 0)
			continue;
		f->last_unit = u->index;
		f->u = u;
		if (u->info_cb == NULL) {
			f->io = u->queue[u->head];
			u->head = (u->head + 1) % QUEUE;
			u->queued--;
		}
		return TRUE;
	}
	return FALSE;
}

/* Leave the controller in reset with the motors off, and give everything back. */
static void
shut(fdc_t *f)
{
	cancel_motor_timer(f);
	f->depth = 0;
	f->step = S_SHUT;
	if (f->regs != UDI_NULL_PIO_HANDLE)
		write_dor(f, 0);
}

static void
bind_fail(fdc_t *f, const char *why, udi_status_t st)
{
	udi_debug_printf("udi_fdc: %s\n", why);
	f->bind_status = st;
	shut(f);
	go(f);
}

static void
got_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

/* One step. FALSE: there is nothing to do. */
static udi_boolean_t
step(fdc_t *f)
{
	unit_t *u = f->u;
	udi_ubit8_t bytes[4];

	switch (f->step) {
	case S_IDLE:
		if (f->unbind != NULL) {
			shut(f);
			return TRUE;
		}
		if (next_request(f)) {
			cancel_motor_timer(f);
			call(f, P_LOOK, S_LOOKED);
			return TRUE;
		}
		if (f->motor_off) {
			f->motor_off = FALSE;
			f->step = S_MOTOR;
			return TRUE;
		}
		if (f->dor >= DOR_MOTOR && !f->motor_timer_on) {
			udi_time_t t;

			t.seconds = T_MOTOR_OFF / 1000;
			t.nanoseconds = 0;
			f->motor_timer_on = TRUE;
			udi_timer_start(motor_timer_done, f->motor_gcb, t);
		}
		return FALSE;
	case S_MOTOR:
		f->step = S_MOTOR_DONE;
		write_dor(f, DOR_RUN | DOR_GATE);
		return TRUE;
	case S_MOTOR_DONE:
		{
			unsigned i;

			for (i = 0; i < UNITS; i++)
				f->unit[i].spinning = FALSE;
		}
		f->step = S_IDLE;
		return TRUE;

	/* ---- bring-up ---- */
	case S_INIT:
		call(f, P_RESET, S_INIT_RESET);
		return TRUE;
	case S_INIT_RESET:
		if (f->st != UDI_OK) {
			bind_fail(f, "no interrupt after a reset, or no controller", f->st);
			return TRUE;
		}
		bytes[0] = CMD_VERSION;
		f->step = S_VERSION;
		command(f, L_COMMAND, bytes, 1, 1, 0);
		return TRUE;
	case S_VERSION:
		if (f->pio != 1) {
			bind_fail(f, "the controller does not answer", UDI_STAT_CANNOT_BIND);
			return TRUE;
		}
		udi_debug_printf("udi_fdc: controller version %02x, %s\n", f->res[0],
				 f->dma ? "DMA" : "data through the FIFO");
		f->u = &f->unit[0];
		f->step = S_UNIT;
		return TRUE;
	/* An empty connector: the controller counts steps that nobody makes, but
	 * the track 0 signal never comes. QEMU has the signal and does not count. */
	case S_UNIT:
		u->cyl = -1;
		f->a_spin = FALSE;
		call(f, P_HOME, S_RECALIBRATED);
		return TRUE;
	case S_RECALIBRATED:
		f->a_cyl = 2;
		if (f->st != UDI_OK)
			f->step = S_HOME;
		else
			call(f, P_SEEK, S_STEPPED);
		return TRUE;
	case S_STEPPED:
		if (f->st != UDI_OK)
			f->step = S_HOME;
		else
			call(f, P_HOME, S_HOME);
		return TRUE;
	case S_HOME:
		u->present = f->st == UDI_OK;
		udi_debug_printf("udi_fdc: drive %d %s\n", u->index, u->present ? "present" :
				 "absent");
		if (f->need_reset) {
			call(f, P_RESET, S_READY);
			return TRUE;
		}
		/* FALLTHROUGH */
	case S_READY:
		if (f->u->index + 1 < UNITS) {
			f->u++;
			f->step = S_UNIT;
			return TRUE;
		}
		f->step = S_IDLE;
		f->ready = TRUE;
		{
			udi_channel_event_cb_t *cb = f->bound_cb;

			f->bound_cb = NULL;
			udi_channel_event_complete(cb, UDI_OK);
		}
		return TRUE;

	/* ---- a request ---- */
	case S_LOOKED:
		if (f->io == NULL) {
			f->step = S_IDLE;
			answer_info(u, f->st);
			end_child(u);
			return TRUE;
		}
		f->io_status = f->st != UDI_OK ? f->st : check_medium(u, f->io);
		f->detail = 0;
		f->done = 0;
		f->gen = u->gen;
		f->buf = NULL;
		f->step = S_FINISH;
		if (f->io_status == UDI_OK && f->io->op != UDI_X_BLK_OP_FLUSH) {
			f->step = S_IO;
			if (f->io->op == UDI_X_BLK_OP_READ && f->io->data_buf != NULL) {
				udi_buf_free(f->io->data_buf);
				f->io->data_buf = NULL;
			}
		}
		return TRUE;
	case S_IO:
		if (f->done == f->io->count) {
			f->step = S_FINISH;
			return TRUE;
		}
		{
			udi_ubit32_t lba = f->io->lba_lo + f->done;
			unsigned track, max;

			f->a_cyl = (unsigned)(lba / ((unsigned)u->heads * u->spt));
			track = (unsigned)(lba / u->spt);
			f->a_head = track % u->heads;
			f->a_sector = (unsigned)(lba % u->spt) + 1;
			/* with DMA up to the end of the cylinder, else of the track */
			max = u->spt - f->a_sector + 1;
			if (f->dma && f->a_head + 1U < u->heads)
				max += u->spt;
			if (max > (f->dma ? DMA_SECTORS : PIO_SECTORS))
				max = f->dma ? DMA_SECTORS : PIO_SECTORS;
			if (max > f->io->count - f->done)
				max = (unsigned)(f->io->count - f->done);
			f->a_count = max;
		}
		f->a_rate = u->rate;
		f->a_tries = TRIES;
		f->a_write = f->io->op == UDI_X_BLK_OP_WRITE;
		if (f->a_write)
			udi_buf_read(f->io->data_buf, f->done * SECTOR, f->a_count * SECTOR,
				     f->data);
		call(f, P_TRY, S_PIECE);
		return TRUE;
	case S_PIECE:
		if (f->st != UDI_OK) {
			f->step = S_FAILED;
			return TRUE;
		}
		f->step = S_COPIED;
		if (!f->a_write) {
			f->busy = TRUE;
			udi_buf_write(got_piece, UDI_GCB(f->io), f->data, f->a_count * SECTOR,
				      f->buf, f->done * SECTOR, 0, f->path);
		}
		return TRUE;
	case S_COPIED:
		f->done += f->a_count;
		f->step = S_IO;
		return TRUE;
	case S_FAILED:
		/* Somebody may have taken the disk out. */
		f->io_status = f->st;
		f->errors++;
		udi_debug_printf("udi_fdc: drive %d: %s block %d failed: %06x\n", u->index,
				 f->a_write ? "write" : "read", (int)(f->io->lba_lo + f->done),
				 (unsigned)f->detail);
		call(f, P_LOOK, S_FAILED_LOOK);
		return TRUE;
	case S_FAILED_LOOK:
		if (f->st == UDI_OK && u->medium == MEDIUM_NONE)
			f->io_status = UDI_X_BLK_STAT_NO_MEDIUM;
		else if (f->st == UDI_OK && u->gen != f->gen)
			f->io_status = UDI_X_BLK_STAT_MEDIA_CHANGED;
		/* FALLTHROUGH */
	case S_FINISH:
		{
			udi_x_blk_io_cb_t *io = f->io;

			if (io->op == UDI_X_BLK_OP_READ && f->io_status == UDI_OK)
				io->data_buf = f->buf;
			else if (f->buf != NULL)
				udi_buf_free(f->buf);
			f->buf = NULL;
			f->io = NULL;
			f->step = S_IDLE;
			answer(io, f->io_status, f->done, f->io_status == UDI_OK ? 0 : f->detail);
			end_child(u);
		}
		return TRUE;
	/* The client goes away, and the controller is quiet again. */
	case S_ABORTED:
		if (f->io != NULL) {
			f->io_status = UDI_STAT_TERMINATED;
			f->step = S_FINISH;
			return TRUE;
		}
		f->step = S_IDLE;
		return TRUE;

	case S_SHUT:
		f->busy = TRUE;			/* for good */
		if (f->attached)
			udi_cb_alloc(got_detach, f->bus_gcb, CB_INTR_DETACH, f->bus_gcb->channel);
		else
			udi_bus_unbind_req(UDI_MCB(f->bus_gcb, udi_bus_bind_cb_t));
		return FALSE;

	/* ---- the controller's reset ---- */
	case P_RESET:
		f->step = RESET_LOW;
		if (f->dma_open) {
			f->dma_open = FALSE;
			run_list(f, f->dma_regs, ISADMA_STOP);
		}
		return TRUE;
	case RESET_LOW:
		/* The motors go on. */
		f->step = RESET_HIGH;
		write_dor(f, (udi_ubit8_t)(f->dor & ~DOR_RUN));
		return TRUE;
	case RESET_HIGH:
		f->need_reset = FALSE;
		f->rate_set = f->perpendicular = -1;
		{
			unsigned i;

			for (i = 0; i < UNITS; i++)
				f->unit[i].cyl = -1;
		}
		f->step = RESET_EVENT;
		f->dor |= DOR_RUN | DOR_GATE;
		f->respecify = TRUE;
		command(f, L_DOR, NULL, 0, 0, T_RESET);
		return TRUE;
	case RESET_EVENT:
		if (!f->event || (f->res[0] & ST0_CODE) != ST0_POLL) {
			f->need_reset = TRUE;
			ret(f, UDI_STAT_NOT_RESPONDING);
			return TRUE;
		}
		/* The FIFO, which gives the host 10 bytes' time to answer, no
		 * polling of the drives, seeks by command only. An 8272A refuses
		 * this and has neither FIFO nor implied seeks. */
		bytes[0] = CMD_CONFIGURE;
		bytes[1] = 0;
		bytes[2] = 0x19;
		bytes[3] = 0;
		ret(f, UDI_OK);
		command(f, L_COMMAND, bytes, 4, 0, 0);
		return TRUE;

	/* ---- drive and motor ---- */
	case P_SELECT:
		{
			udi_ubit8_t dor = (udi_ubit8_t)(DOR_RUN | DOR_GATE |
							DOR_MOTOR << u->index | u->index);
			unsigned i;

			f->step = SELECT_DONE;
			f->pio = 0;
			for (i = 0; i < UNITS; i++)
				if (i != u->index)
					f->unit[i].spinning = FALSE;
			if (f->dor != dor || f->respecify)
				write_dor(f, dor);
		}
		return TRUE;
	case SELECT_DONE:
		if (f->pio != 0) {
			f->need_reset = TRUE;
			ret(f, UDI_STAT_HW_PROBLEM);
			return TRUE;
		}
		f->step = SELECT_SPIN;
		if (f->a_spin && !u->spinning)
			pause(f, T_SPIN_UP);
		return TRUE;
	case SELECT_SPIN:
		if (f->a_spin)
			u->spinning = TRUE;
		ret(f, UDI_OK);
		return TRUE;

	/* ---- head movement ---- */
	case P_HOME:
		f->n_homes = 0;
		call(f, P_SELECT, HOME_START);
		return TRUE;
	case HOME_START:
		if (f->st != UDI_OK) {
			ret(f, f->st);
			return TRUE;
		}
		/* FALLTHROUGH */
	case HOME_AGAIN:
		f->step = HOME_EVENT;
		f->n_homes++;
		command2(f, CMD_RECALIBRATE, u->index, 0, T_SEEK);
		return TRUE;
	case HOME_EVENT:
		u->cyl = -1;
		if (!f->event) {
			f->need_reset = TRUE;
			ret(f, UDI_STAT_TIMEOUT);
		} else if ((f->res[0] & ST0_NO_TRACK0) != 0 && f->n_homes == 1) {
			f->step = HOME_AGAIN;	/* it gives up after 77 or 79 steps */
		} else if ((f->res[0] & ST0_NO_TRACK0) != 0 || !(f->res[0] & ST0_SEEK_END) ||
			   f->res[1] != 0) {
			ret(f, UDI_STAT_NOT_RESPONDING);
		} else {
			u->cyl = 0;
			f->step = SEEK_SETTLED;
			pause(f, T_SETTLE);
		}
		return TRUE;
	case P_SEEK:
		if (u->cyl < 0)
			call(f, P_HOME, SEEK_SELECTED);
		else
			call(f, P_SELECT, SEEK_SELECTED);
		return TRUE;
	case SEEK_SELECTED:
		if (f->st != UDI_OK || u->cyl == (int)f->a_cyl) {
			ret(f, f->st);
			return TRUE;
		}
		bytes[0] = CMD_SEEK;
		bytes[1] = u->index;
		bytes[2] = (udi_ubit8_t)f->a_cyl;
		f->step = SEEK_EVENT;
		command(f, L_COMMAND, bytes, 3, 0, T_SEEK);
		return TRUE;
	case SEEK_EVENT:
		u->cyl = -1;
		if (!f->event) {
			f->need_reset = TRUE;
			ret(f, UDI_STAT_TIMEOUT);
		} else if (!(f->res[0] & ST0_SEEK_END) || f->res[1] != f->a_cyl) {
			ret(f, UDI_STAT_NOT_RESPONDING);
		} else {
			u->cyl = (int)f->a_cyl;
			f->step = SEEK_SETTLED;
			pause(f, T_SETTLE);
		}
		return TRUE;
	case SEEK_SETTLED:
		ret(f, UDI_OK);
		return TRUE;

	/* ---- the data rate, and the recording that goes with 1 Mbit/s ---- */
	case P_RATE:
		f->step = RATE_SET;
		if (f->rate_set != (int)f->a_rate) {
			f->rate_set = (int)f->a_rate;
			*(udi_ubit8_t *)f->gcb->scratch = (udi_ubit8_t)f->a_rate;
			run_list(f, f->rate_regs, L_CCR);
		}
		return TRUE;
	case RATE_SET:
		{
			int mode = f->a_rate == RATE_1M ? 1 << u->index : 0;

			f->step = RATE_DONE;
			f->pio = 0;
			if (f->perpendicular != mode) {
				f->perpendicular = mode;
				command2(f, CMD_PERPENDICULAR, 0x80U | (unsigned)mode << 2, 0, 0);
			}
		}
		return TRUE;
	case RATE_DONE:
		/* An old controller knows neither, and one result says so. */
		if (f->pio > 1)
			f->need_reset = TRUE;
		ret(f, f->pio == 0 || (f->pio == 1 && f->a_rate != RATE_1M) ? UDI_OK :
		    UDI_STAT_HW_PROBLEM);
		return TRUE;

	/* ---- a sector header ---- */
	case P_ID:
		call(f, P_RATE, ID_START);
		return TRUE;
	case ID_START:
		if (f->st != UDI_OK) {
			ret(f, f->st);
			return TRUE;
		}
		f->step = ID_EVENT;
		command2(f, CMD_READ_ID | CMD_MFM, u->index | f->a_head << 2, 0, T_TRANSFER);
		return TRUE;
	case ID_EVENT:
		if (!f->event || f->nres != 7) {
			f->need_reset = TRUE;
			ret(f, UDI_STAT_TIMEOUT);
		} else {
			ret(f, (f->res[0] & ST0_CODE) == 0 ? UDI_OK : UDI_X_BLK_STAT_MEDIUM);
		}
		return TRUE;

	/* ---- sectors ---- */
	case P_XFER:
		if (f->need_reset) {
			call(f, P_RESET, XFER_START);
			return TRUE;
		}
		f->st = UDI_OK;
		/* FALLTHROUGH */
	case XFER_START:
		f->a_spin = TRUE;
		f->detail = 0;
		if (f->st != UDI_OK)
			ret(f, f->st);
		else
			call(f, P_SELECT, XFER_SELECTED);
		return TRUE;
	case XFER_SELECTED:
		if (f->st != UDI_OK) {
			ret(f, f->st);
			return TRUE;
		}
		/* The next step of the head takes the disk change signal away. If
		 * it is there now, the disk is not the one that the request is for. */
		f->step = XFER_DIR;
		f->pio = 0;
		if (u->known)
			run_list(f, f->rate_regs, L_DIR);
		return TRUE;
	case XFER_DIR:
		if (f->pio & DIR_CHANGED)
			ret(f, UDI_X_BLK_STAT_MEDIA_CHANGED);
		else
			call(f, P_SEEK, XFER_SEEKED);
		return TRUE;
	case XFER_SEEKED:
		if (f->st != UDI_OK)
			ret(f, f->st);
		else
			call(f, P_RATE, XFER_RATE);
		return TRUE;
	case XFER_RATE:
		if (f->st != UDI_OK) {
			ret(f, f->st);
			return TRUE;
		}
		f->step = XFER_COMMAND;
		if (f->dma) {
			udi_dma_mem_barrier(f->dmah);
			if (!isadma_setup(f->gcb->scratch, f->channel, f->data_bus,
					  f->a_count * SECTOR, ISADMA_SINGLE |
					  (f->a_write ? ISADMA_TO_DEVICE : ISADMA_FROM_DEVICE))) {
				ret(f, UDI_STAT_HW_PROBLEM);
				return TRUE;
			}
			f->dma_open = TRUE;
			run_list(f, f->dma_regs, ISADMA_PROGRAM);
		}
		return TRUE;
	case XFER_COMMAND:
		f->step = XFER_EVENT;
		start_transfer(f);
		return TRUE;
	case XFER_EVENT:
		f->step = XFER_CLOSED;
		if (f->dma_open) {
			/* The results stay in f->res. */
			f->dma_open = FALSE;
			f->closing = TRUE;
			run_list(f, f->dma_regs, ISADMA_STOP);
		}
		return TRUE;
	case XFER_CLOSED:
		if (f->nres != 7) {
			f->need_reset = TRUE;
			/* It took all the data and then said nothing. QEMU
			 * never does after a write without DMA. Only the disk
			 * can tell now. */
			if (!f->dma && f->a_write && f->pio == E_MUTE)
				call(f, P_RESET, XFER_RESET);
			else
				ret(f, UDI_STAT_TIMEOUT);
			return TRUE;
		}
		if (f->dma)
			udi_dma_mem_barrier(f->dmah);
		ret(f, judge(f));
		return TRUE;

	case XFER_RESET:
		if (f->st != UDI_OK) {
			ret(f, f->st);
			return TRUE;
		}
		f->checks++;
		f->checking = TRUE;
		f->a_write = FALSE;
		call(f, P_XFER, XFER_CHECKED);
		return TRUE;
	case XFER_CHECKED:
		f->checking = FALSE;
		f->a_write = TRUE;
		if (f->st == UDI_OK && udi_memcmp(f->data, f->data + PIO_BYTES,
						  f->a_count * SECTOR) != 0)
			f->st = UDI_STAT_HW_PROBLEM;
		ret(f, f->st);
		return TRUE;

	case P_TRY:
		call(f, P_XFER, TRY_DONE);
		return TRUE;
	case TRY_DONE:
		if (f->st == UDI_OK || f->st == UDI_X_BLK_STAT_READ_ONLY ||
		    f->st == UDI_X_BLK_STAT_MEDIA_CHANGED || --f->a_tries == 0) {
			ret(f, f->st);
			return TRUE;
		}
		if (u->known)		/* and not a guess at the format */
			f->retries++;
		u->cyl = -1;		/* start again from track 0 */
		f->step = P_TRY;
		return TRUE;

	/* ---- what kind of disk is it? ---- */
	case P_PROBE:
		u->known = FALSE;
		u->medium = MEDIUM_BAD;
		u->cyls = u->heads = u->spt = 0;
		f->a_spin = TRUE;
		f->a_write = FALSE;
		f->a_cyl = f->a_head = 0;
		f->a_sector = f->a_count = 1;
		call(f, P_SEEK, PROBE_HOMED);
		return TRUE;
	case PROBE_HOMED:
		if (f->st != UDI_OK) {
			ret(f, f->st);
			return TRUE;
		}
		f->step = PROBE_SENSED;
		command2(f, CMD_SENSE_DRIVE, u->index, 1, 0);
		return TRUE;
	case PROBE_SENSED:
		if (f->pio != 1) {
			f->need_reset = TRUE;
			ret(f, UDI_STAT_HW_PROBLEM);
			return TRUE;
		}
		u->protect = (f->res[0] & ST3_PROTECTED) != 0;
		f->n_rate = 0;
		f->step = PROBE_RATE;
		return TRUE;
	case PROBE_RATE:
		if (f->n_rate == NELEM(rates)) {
			/* Not formatted, or not in a way that this driver knows. */
			ret(f, UDI_OK);
			return TRUE;
		}
		f->a_rate = rates[f->n_rate++];
		call(f, P_ID, PROBE_ID);
		return TRUE;
	case PROBE_ID:
		if (f->need_reset) {
			ret(f, f->st);
			return TRUE;
		}
		if (f->st != UDI_OK) {
			f->step = PROBE_RATE;
			return TRUE;
		}
		if (f->res[6] != 2 || f->res[3] != 0) {
			ret(f, UDI_OK);		/* not sectors of 512 bytes */
			return TRUE;
		}
		/* Count the sectors that come by, for two revolutions and at
		 * most a good number of headers. */
		f->n_last = f->n_max = f->res[5];
		f->n_id = f->n_wraps = 0;
		f->step = PROBE_MORE;
		return TRUE;
	case PROBE_MORE:
		if (f->n_wraps == 2 || f->n_id == 4 * SPT_MAX) {
			u->rate = (udi_ubit8_t)f->a_rate;
			u->spt = (udi_ubit8_t)(f->n_max > 255 ? 0 : f->n_max);
			if (u->spt < SPT_MIN || u->spt > SPT_MAX) {
				ret(f, UDI_OK);
				return TRUE;
			}
			/* Is this really the last one? */
			f->a_sector = f->n_max + 1;
			f->a_tries = 1;
			call(f, P_TRY, PROBE_LAST);
			return TRUE;
		}
		f->n_id++;
		call(f, P_ID, PROBE_MORE_DONE);
		return TRUE;
	case PROBE_MORE_DONE:
		if (f->need_reset) {
			ret(f, f->st);
			return TRUE;
		}
		if (f->st == UDI_OK) {
			if (f->res[5] <= f->n_last)
				f->n_wraps++;
			f->n_last = f->res[5];
			if (f->n_last > f->n_max)
				f->n_max = f->n_last;
		}
		f->step = PROBE_MORE;
		return TRUE;
	case PROBE_LAST:
		if (f->st == UDI_OK) {		/* its header was missed */
			f->n_max++;
			f->step = PROBE_MORE;
			return TRUE;
		}
		if (f->need_reset) {
			ret(f, f->st);
			return TRUE;
		}
		f->a_sector = 1;
		f->a_head = 1;
		f->a_tries = 2;
		call(f, P_TRY, PROBE_HEAD1);
		return TRUE;
	case PROBE_HEAD1:
		if (f->need_reset) {
			ret(f, f->st);
			return TRUE;
		}
		u->heads = f->st == UDI_OK ? 2 : 1;
		f->a_head = 0;
		f->a_cyl = 79;
		f->a_tries = 2;
		call(f, P_TRY, PROBE_80);
		return TRUE;
	case PROBE_80:
		if (f->st == UDI_OK) {
			u->cyls = 80;
			f->step = PROBE_GOOD;
			return TRUE;
		}
		if (f->need_reset) {
			ret(f, f->st);
			return TRUE;
		}
		f->a_cyl = 39;
		f->a_tries = 2;
		call(f, P_TRY, PROBE_40);
		return TRUE;
	case PROBE_40:
		if (f->st != UDI_OK) {
			ret(f, f->need_reset ? f->st : UDI_OK);
			return TRUE;
		}
		u->cyls = 40;
		/* FALLTHROUGH */
	case PROBE_GOOD:
		u->medium = MEDIUM_GOOD;
		udi_debug_printf("udi_fdc: drive %d: %d cylinders, %d heads, %d sectors, "
				 "rate %d%s\n", u->index, u->cyls, u->heads, u->spt, u->rate,
				 u->protect ? ", write-protected" : "");
		ret(f, UDI_OK);
		return TRUE;

	/* ---- the disk change signal ---- */
	case P_LOOK:
		if (f->need_reset) {
			call(f, P_RESET, LOOK_RESET);
			return TRUE;
		}
		f->a_spin = FALSE;
		call(f, P_SELECT, LOOK_SELECTED);
		return TRUE;
	case LOOK_RESET:
		if (f->st != UDI_OK)
			ret(f, f->st);
		else
			f->step = P_LOOK;
		return TRUE;
	case LOOK_SELECTED:
		if (f->st != UDI_OK) {
			ret(f, f->st);
			return TRUE;
		}
		f->step = LOOK_DIR;
		run_list(f, f->rate_regs, L_DIR);
		return TRUE;
	case LOOK_DIR:
		if (!(f->pio & DIR_CHANGED)) {
			/* An empty drive has the signal. If it is gone, the last
			 * look ended early, after the head moved over a disk. */
			if (u->known && u->medium != MEDIUM_NONE) {
				ret(f, UDI_OK);
				return TRUE;
			}
			call(f, P_PROBE, LOOK_PROBED);
			return TRUE;
		}
		/* The signal goes away when the head moves over a disk. */
		if (u->medium != MEDIUM_NONE)
			u->known = FALSE;
		call(f, P_HOME, LOOK_HOMED);
		return TRUE;
	case LOOK_HOMED:
		f->a_cyl = 1;
		if (f->st != UDI_OK)
			ret(f, f->st);
		else
			call(f, P_SEEK, LOOK_STEPPED);
		return TRUE;
	case LOOK_STEPPED:
		if (f->st != UDI_OK) {
			ret(f, f->st);
			return TRUE;
		}
		f->step = LOOK_AGAIN;
		run_list(f, f->rate_regs, L_DIR);
		return TRUE;
	case LOOK_AGAIN:
		if (f->pio & DIR_CHANGED) {
			if (u->medium == MEDIUM_NONE && u->known) {
				ret(f, UDI_OK);
				return TRUE;
			}
			u->medium = MEDIUM_NONE;
			u->protect = FALSE;
			f->step = LOOK_PROBED;
			return TRUE;
		}
		call(f, P_PROBE, LOOK_PROBED);
		return TRUE;
	case LOOK_PROBED:
		/* It is another disk, or none, for all that anybody can tell. If
		 * the controller failed, the next look starts from here. */
		u->gen++;
		if (u->gen == 0)
			u->gen = 1;
		if (f->st == UDI_OK)
			u->known = TRUE;
		u->event_due = u->bound;
		if (u->medium == MEDIUM_NONE)
			udi_debug_printf("udi_fdc: drive %d: no disk\n", u->index);
		else if (u->medium == MEDIUM_BAD)
			udi_debug_printf("udi_fdc: drive %d: no known format\n", u->index);
		ret(f, f->st);
		send_event(u);
		return TRUE;
	default:
		udi_assert(0);
		return FALSE;
	}
}

static void
go(fdc_t *f)
{
	if (f->running)
		return;			/* the loop below goes on */
	f->running = TRUE;
	while (!f->busy) {
		if (f->abort) {
			f->abort = FALSE;
			f->checking = FALSE;
			f->depth = 0;
			call(f, P_RESET, S_ABORTED);
		}
		if (!step(f))
			break;
	}
	f->running = FALSE;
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
	fdc_t *f = UDI_GCB(cb)->context;
	const udi_ubit8_t *s = UDI_GCB(cb)->scratch;
	udi_ubit16_t n;
	unsigned nres = 0;

	(void)flags;
	f->interrupts++;
	if (s[I_KIND] == KIND_SENSE) {
		nres = 2;
	} else {
		udi_memcpy(&n, s + I_COUNT, sizeof n);
		nres = s[I_NRES];
		if (f->pending && f->wanted > f->taken) {
			udi_ubit32_t room = f->wanted - f->taken;

			if (n > room)
				n = (udi_ubit16_t)room;
			udi_memcpy(f->data + (f->checking ? PIO_BYTES : 0) + f->taken,
				   s + I_DATA, n);
			f->taken += n;
		}
	}
	if (nres != 0 && f->pending) {
		udi_memcpy(f->res, s + I_RES, nres);
		f->nres = nres;
		f->pending = FALSE;
		f->event = TRUE;
	}
	udi_intr_event_rdy(cb);
	if (f->event && f->waiting) {
		stop_waiting(f);
		go(f);
	}
}

/* ---- bind ------------------------------------------------------------------------ */

static void bind_next(fdc_t *f);

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	fdc_t *f = UDI_GCB(cb)->context;
	unsigned i;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	f->bound_cb = cb;
	f->regs = f->rate_regs = f->dma_regs = f->intr_regs = UDI_NULL_PIO_HANDLE;
	f->intr_channel = UDI_NULL_CHANNEL;
	for (i = 0; i < UNITS; i++) {
		f->unit[i].fdc = f;
		f->unit[i].index = (udi_ubit8_t)i;
	}
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	fdc_t *f = gcb->context;

	new_cb->context = f;
	if (f->gcb == NULL)
		f->gcb = new_cb;
	else if (f->timer_gcb == NULL)
		f->timer_gcb = new_cb;
	else
		f->motor_gcb = new_cb;
	bind_next(f);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints, udi_ubit8_t endianness,
	     udi_status_t st)
{
	fdc_t *f = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_channel_event_cb_t *bound = f->bound_cb;

		f->bound_cb = NULL;
		udi_cb_free(UDI_GCB(cb));
		udi_channel_event_complete(bound, st);
		return;
	}
	f->bus_gcb = UDI_GCB(cb);
	f->constraints = constraints;
	f->have_constraints = TRUE;
	bind_next(f);
}

static void
got_bus_type(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	fdc_t *f = gcb->context;

	(void)len;
	if (type != UDI_ATTR_STRING) {
		bind_fail(f, "no bus_type", UDI_STAT_ATTR_MISMATCH);
		return;
	}
	bind_next(f);
}

static void
got_channel(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	fdc_t *f = gcb->context;

	(void)len;
	/* Not every PC controller has one, and 16-bit channels do not work. */
	f->dma = type == UDI_ATTR_UBIT32;
	if (f->dma && f->channel > 3) {
		bind_fail(f, "not a DMA channel for bytes", UDI_STAT_ATTR_MISMATCH);
		return;
	}
	bind_next(f);
}

static void
got_constraints(udi_cb_t *gcb, udi_dma_constraints_t constraints, udi_status_t st)
{
	fdc_t *f = gcb->context;

	if (st != UDI_OK) {
		bind_fail(f, "DMA constraints refused", st);
		return;
	}
	f->constraints = constraints;
	f->constrained = TRUE;
	bind_next(f);
}

static void
got_dma_memory(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap, udi_boolean_t single,
	       udi_scgth_t *sg, udi_boolean_t must_swap)
{
	fdc_t *f = gcb->context;

	(void)gap;
	(void)must_swap;
	f->data = mem;
	f->dmah = h;
	if (mem == NULL || !single || sg->scgth_num_elements != 1) {
		bind_fail(f, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	f->data_bus = sg->scgth_elements.el32p[0].block_busaddr;
	bind_next(f);
}

static void
got_memory(udi_cb_t *gcb, void *mem)
{
	fdc_t *f = gcb->context;

	f->data = mem;
	bind_next(f);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	fdc_t *f = gcb->context;

	f->path = path;
	f->have_path = TRUE;
	bind_next(f);
}

static void
mapped(fdc_t *f, udi_pio_handle_t h)
{
	if (h == UDI_NULL_PIO_HANDLE)
		bind_fail(f, "registers not mapped", UDI_STAT_RESOURCE_UNAVAIL);
	else
		bind_next(f);
}

static void
got_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	fdc_t *f = gcb->context;

	f->regs = h;
	mapped(f, h);
}

static void
got_rate_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	fdc_t *f = gcb->context;

	f->rate_regs = h;
	mapped(f, h);
}

static void
got_dma_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	fdc_t *f = gcb->context;

	f->dma_regs = h;
	mapped(f, h);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	fdc_t *f = gcb->context;

	new_cb->context = f;
	f->n_event_cbs++;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	bind_next(f);
}

static void
got_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	fdc_t *f = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = f;
	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = f->intr_regs;
	f->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_intr_attach_req(a);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	fdc_t *f = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		bind_fail(f, "no interrupt line", st);
		return;
	}
	f->attached = TRUE;
	bind_next(f);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	fdc_t *f = gcb->context;

	f->intr_channel = channel;
	if (channel == UDI_NULL_CHANNEL) {
		bind_fail(f, "no interrupt channel", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	udi_cb_alloc(got_attach, gcb, CB_INTR_ATTACH, f->bus_gcb->channel);
}

static void
got_intr_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	fdc_t *f = gcb->context;

	f->intr_regs = h;
	if (h == UDI_NULL_PIO_HANDLE) {
		mapped(f, h);
		return;
	}
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, f);
}

/* Get the next thing that is still missing. */
static void
bind_next(fdc_t *f)
{
	static const udi_dma_constraints_attr_spec_t limits[] = { ISADMA_CONSTRAINTS };
	const udi_ubit16_t attr = UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER;
	udi_cb_t *gcb = f->bus_gcb;
	udi_boolean_t pc = udi_strcmp(f->bus_type, "pci") == 0;
	udi_ubit16_t n;

	if (f->bus_type[0] == '\0') {
		udi_instance_attr_get(got_bus_type, gcb, "bus_type", 0, f->bus_type,
				      sizeof f->bus_type);
	} else if (pc && !f->asked_channel) {
		f->asked_channel = TRUE;
		udi_instance_attr_get(got_channel, gcb, "%isa_dma0", 0, &f->channel,
				      sizeof f->channel);
	} else if (f->motor_gcb == NULL) {
		udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
	} else if (!f->have_path) {
		udi_buf_path_alloc(got_path, gcb);
	} else if (f->dma && f->dma_regs == UDI_NULL_PIO_HANDLE) {
		n = isadma_list(f->dma_list, f->channel);
		udi_pio_map(got_dma_regs, gcb, ISADMA_REGSET, 0, ISADMA_LENGTH,
			    (udi_pio_trans_t *)f->dma_list, n, attr, 0, 0);
	} else if (f->dma && !f->constrained) {
		udi_dma_constraints_attr_set(got_constraints, gcb, f->constraints, limits,
					     NELEM(limits), 0);
	} else if (f->data == NULL && f->dma) {
		udi_dma_mem_alloc(got_dma_memory, gcb, f->constraints,
				  UDI_DMA_IN | UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN, 1,
				  DMA_SECTORS * SECTOR, 0);
	} else if (f->data == NULL) {
		udi_mem_alloc(got_memory, gcb, 2 * PIO_BYTES, UDI_MEM_MOVABLE);
	} else if (f->rate_regs == UDI_NULL_PIO_HANDLE) {
		/* see udiprops.txt */
		udi_pio_map(got_rate_regs, gcb, pc ? 1 : 0, pc ? 0 : FD_DIR, 1, rate_list,
			    NELEM(rate_list), attr, 0, 0);
	} else if (f->regs == UDI_NULL_PIO_HANDLE) {
		udi_pio_map(got_regs, gcb, 0, 0, FD_FIFO + 1, command_list, NELEM(command_list),
			    attr, 0, 0);
	} else if (!f->attached) {
		udi_pio_map(got_intr_regs, gcb, 0, 0, FD_FIFO + 1, intr_list, NELEM(intr_list),
			    attr, 0, 0);
	} else if (f->n_event_cbs < EVENT_CBS) {
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, f->intr_channel);
	} else {
		f->step = S_INIT;
		go(f);
	}
}

/* ---- unbind ---------------------------------------------------------------------- */

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	fdc_t *f = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	f->attached = FALSE;
	udi_bus_unbind_req(UDI_MCB(f->bus_gcb, udi_bus_bind_cb_t));
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	fdc_t *f = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = f->unbind;
	udi_channel_event_cb_t *bound = f->bound_cb;

	if (f->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(f->intr_channel);
	udi_pio_unmap(f->regs);
	udi_pio_unmap(f->rate_regs);
	udi_pio_unmap(f->dma_regs);
	udi_pio_unmap(f->intr_regs);
	if (f->dma && f->data != NULL)
		udi_dma_free(f->dmah);
	else if (f->data != NULL)
		udi_mem_free(f->data);
	if (f->have_constraints)
		udi_dma_constraints_free(f->constraints);
	if (f->have_path)
		udi_buf_path_free(f->path);
	if (f->gcb != NULL)
		udi_cb_free(f->gcb);
	if (f->timer_gcb != NULL)
		udi_cb_free(f->timer_gcb);
	if (f->motor_gcb != NULL)
		udi_cb_free(f->motor_gcb);
	udi_cb_free(UDI_GCB(cb));
	f->bus_gcb = NULL;
	f->unbind = NULL;
	f->bound_cb = NULL;
	if (mgmt != NULL) {
		udi_debug_printf("udi_fdc: unbound: %d interrupts, %d writes checked, %d retries, "
				 "%d errors\n", (int)f->interrupts, (int)f->checks,
				 (int)f->retries, (int)f->errors);
		udi_devmgmt_ack(mgmt, 0, UDI_OK);
	} else {
		udi_channel_event_complete(bound, f->bind_status);
	}
}

/* ---- udi_x_blk provider ----------------------------------------------------------- */

static unit_t *
unit_of(udi_cb_t *gcb)
{
	chan_t *c = gcb->context;

	return &c->fdc->unit[c->child_ID];
}

static void
blk_bind_req(udi_x_blk_info_cb_t *cb)
{
	chan_t *c = UDI_GCB(cb)->context;
	fdc_t *f = c->fdc;
	unit_t *u = c->child_ID < UNITS ? &f->unit[c->child_ID] : NULL;

	if (cb->meta_version != UDI_X_BLK_VERSION) {
		cb->meta_version = UDI_X_BLK_VERSION;
		udi_x_blk_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (u == NULL || !u->present || u->bound || u->info_cb != NULL || f->unbind != NULL) {
		udi_x_blk_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	u->info_cb = cb;
	u->binding = TRUE;
	go(f);
}

/* The answer is what is in the drive now, so this is also how a client learns
 * of a disk that was put in. The drive has no interrupt for that. */
static void
blk_info_req(udi_x_blk_info_cb_t *cb)
{
	unit_t *u = unit_of(UDI_GCB(cb));

	u->info_cb = cb;
	go(u->fdc);
}

static void
blk_unbind_req(udi_x_blk_info_cb_t *cb)
{
	unit_t *u = unit_of(UDI_GCB(cb));
	fdc_t *f = u->fdc;

	u->unbind_cb = cb;
	while (u->queued != 0) {
		udi_x_blk_io_cb_t *io = u->queue[u->head];

		u->head = (u->head + 1) % QUEUE;
		u->queued--;
		answer(io, UDI_STAT_TERMINATED, 0, 0);
	}
	if (f->io != NULL && f->u == u) {
		f->abort = TRUE;
		if (f->timer_on)
			stop_waiting(f);
		go(f);			/* or when the trans list is done */
		return;
	}
	end_child(u);
}

static void
blk_io_req(udi_x_blk_io_cb_t *io)
{
	unit_t *u = unit_of(UDI_GCB(io));
	fdc_t *f = u->fdc;
	udi_status_t st = check_form(io);

	if (u->unbind_cb != NULL)
		st = UDI_STAT_TERMINATED;
	else if (st == UDI_OK && u->queued + (f->io != NULL && f->u == u) >= QUEUE)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		answer(io, st, 0, 0);
		return;
	}
	u->queue[(u->head + u->queued) % QUEUE] = io;
	u->queued++;
	go(f);
}

static void
blk_event_res(udi_x_blk_event_cb_t *cb)
{
	unit_t *u = unit_of(UDI_GCB(cb));

	u->event_out = FALSE;
	u->event_cb = cb;
	send_event(u);
	end_child(u);
}

/* ---- management ----------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
set_string(udi_instance_attr_list_t *a, const char *name, const char *value)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, value);
	a->attr_length = (udi_ubit8_t)(udi_strlen(value) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	fdc_t *f = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	char name[] = "Floppy disk drive 0", place[] = "0";

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		f->enumerated = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		while (f->enumerated < UNITS && !(f->ready && f->unit[f->enumerated].present))
			f->enumerated++;
		if (f->enumerated == UNITS) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* drives do not come and go */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	place[0] = name[18] = (char)('0' + f->enumerated);
	set_string(a++, "blk_kind", "disk");
	set_string(a++, "identifier", name);
	set_string(a++, "address_locator", place);
	cb->attr_valid_length = 3;
	cb->child_ID = f->enumerated++;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_BLK);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	fdc_t *f = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || f->bus_gcb == NULL || f->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The children are gone, so at most the motor is still running. */
	f->unbind = cb;
	go(f);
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
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack, intr_detach_ack
};
static udi_intr_handler_ops_t intr_ops = { channel_event_ind, intr_event_ind };
static udi_x_blk_provider_ops_t blk_ops = {
	channel_event_ind, blk_bind_req, blk_unbind_req, blk_info_req, blk_io_req, blk_event_res
};
static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 3, sizeof (fdc_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0, (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_BLK, META_BLK, UDI_X_BLK_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&blk_ops, op_flags },
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0, (udi_ops_vector_t *)&intr_ops,
	  op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, I_DATA + PIO_BYTES, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ CB_BLK_EVENT, META_BLK, UDI_X_BLK_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, SCRATCH },
	{ 0, 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
