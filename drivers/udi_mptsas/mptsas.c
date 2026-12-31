/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_mptsas/mptsas.c -- UDI driver for the LSI SAS1068, a Fusion-MPT
 * host adapter, as QEMU's mptsas1068 models it. One udi_scsi child for each
 * logical unit found at bind. See PROVENANCE.md. One region, strict C90.
 *
 * The IO controller (IOC) takes messages in two ways:
 *   - through the doorbell, a word at a time ("handshake"). That needs no
 *     memory. The four messages that start the IOC and the task management
 *     requests go this way.
 *   - as request frames in memory, whose addresses go into the request FIFO.
 *     All SCSI commands go this way.
 * An answer in the reply FIFO is the context of a command that succeeded, or
 * the address of a reply frame with details. The driver gives the IOC the
 * reply frames through the reply free FIFO and returns each after reading it.
 *
 * Every command has a time limit. When it has passed, the driver asks the IOC
 * to abort the command. If the command does not come back ABORT_MS later, or
 * the IOC reports a fault, the adapter is reset and started again. Memory is
 * reused only when the IOC has returned it or has been reset.
 *
 * Interrupts say when to read the reply FIFO. A timer reads it as well while
 * commands are out, so a lost interrupt costs time but no command.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_SCSI_VERSION	0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_scsi.h>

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

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- sizes ------------------------------------------------------------- */

#define PAGE		4096U
#define NCMD		16	/* commands with the IOC */
#define SLOT_SIZE	512U	/* for each: frame, sense data, chain */
#define  SLOT_SENSE	128U
#define  SENSE_SIZE	96U
#define  SLOT_CHAIN	256U
#define NREPLY		32	/* reply frames, one page */
#define REPLY_SIZE	128U
#define MAX_PAGES	16	/* per command: 64 KiB */
#define NPOOL		64	/* data pages */
#define PG_SLOTS	0	/* two pages */
#define PG_REPLY	2
#define PG_POOL		3
#define NPAGES		(PG_POOL + NPOOL)
#define NQUEUE		64	/* commands that wait for a slot */
#define UNIT_QUEUE	32	/* and those of one unit */
#define MAX_CHILDREN	16
#define MAX_LUNS	8	/* per target */
#define LUN_LIST	256U	/* bytes of REPORT LUNS data */
#define INQ_SIZE	36U
#define EVENT_CBS	2
#define N_ATTR		10

/* milliseconds */
#define TICK		100U
#define POLL		10U
#define CMD_MS		30000U	/* if the client gives no limit */
#define SCAN_MS		10000U
#define ABORT_MS	3000U	/* for a command to come back once aborted */
#define TM_MS		5000U	/* for the answer to a task management request */
#define TM_TRIES	5
#define SOFT_MS		5000U	/* message unit reset */
#define HARD_MS		30000U	/* diagnostic reset: the firmware boots */
#define REPLY_MS	15000U
#define ENABLE_MS	60000U	/* port enable includes SAS discovery */

/* ---- the IOC (MPI 1.5) ------------------------------------------------- */

#define R_DOORBELL	0x00
#define  DB_ACTIVE	0x08000000UL	/* a handshake is in progress */
#define  DB_STATE(v)	((v) >> 28)
#define  ST_READY	1
#define  ST_OPERATIONAL	2
#define  DB_RESET	0x40000000UL	/* message unit reset */
#define  DB_HANDSHAKE	0x42000000UL	/* and the number of words << 16 */
#define R_SEQUENCE	0x04
#define R_DIAG		0x08
#define  DIAG_RESET	0x04
#define R_INT_STATUS	0x30
#define  INT_DOORBELL	0x01
#define  INT_REPLY	0x08
#define  INT_UNREAD	0x80000000UL	/* the IOC has not read the doorbell */
#define R_INT_MASK	0x34
#define R_REQUEST	0x40
#define R_REPLY		0x44	/* write: free frames; read: replies */
#define REG_SIZE	0x80

#define F_SCSI_IO	0x00
#define F_TASK_MGMT	0x01
#define F_IOC_INIT	0x02
#define F_IOC_FACTS	0x03
#define F_PORT_FACTS	0x05
#define F_PORT_ENABLE	0x06

#define TM_ABORT_TASK		0x01
#define TM_ABORT_TASK_SET	0x02
#define TM_TARGET_RESET		0x03
#define TM_RESET_BUS		0x04
#define TM_LUN_RESET		0x05
#define TM_CLEAR_TASK_SET	0x06

#define IOC_SUCCESS		0x00
#define IOC_BUSY		0x02
#define IOC_NO_RESOURCES	0x06
#define IOC_RECOVERED		0x40
#define IOC_INVALID_BUS		0x41
#define IOC_INVALID_TARGET	0x42
#define IOC_NOT_THERE		0x43
#define IOC_OVERRUN		0x44
#define IOC_UNDERRUN		0x45
#define IOC_DATA_ERROR		0x46
#define IOC_PROTOCOL		0x47
#define IOC_TERMINATED		0x48	/* and by whom: */
#define IOC_BY_IOC		0x4B
#define IOC_BY_EXTERNAL		0x4C

#define STATE_SENSE_VALID	0x01
#define STATE_SENSE_FAILED	0x02
#define STATE_NO_STATUS		0x0C	/* none came, or terminated */

#define SGE_SIMPLE	0x10000000UL
#define SGE_CHAIN	0x30000000UL
#define SGE_TO_IOC	0x04000000UL
#define SGE_SEG_END	0x80000000UL	/* last element of this segment */
#define SGE_LIST_END	0xC1000000UL	/* and of the buffer and the list */
#define FRAME_SGL	48U
#define FRAME_SGES	10		/* in a frame of 128 bytes */
#define FRAME_DWORDS	32

/* ---- PIO --------------------------------------------------------------- */

/* words of the trans memory */
#define M_DB		0	/* out: doorbell, interrupt status */
#define M_INT		1
#define M_CMD		2	/* in, L_SEND: first doorbell word */
#define M_NMSG		3
#define M_MSG		4
#define  MSG_WORDS	13
#define M_ANSWER	17	/* out, L_RECV: native 16-bit units */
#define  ANSWER_HALVES	64
#define M_NFREE		49	/* in, L_RUN */
#define M_NPOST		50
#define M_END		51	/* out: byte offset behind the last reply */
#define M_FREE		52
#define M_POST		(M_FREE + NREPLY)
#define M_REPLY		(M_POST + NCMD)
#define M_WORDS		(M_REPLY + NREPLY)

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define R7	UDI_PIO_R7
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADD(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (udi_ubit16_t)(v) }
#define AND(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIP(r, cond)	{ UDI_PIO_CSKIP + (r), B4, (cond) }
#define BR_Z(r, n)	SKIP(r, UDI_PIO_NZ), BR(n)
#define BR_NZ(r, n)	SKIP(r, UDI_PIO_Z), BR(n)
#define BR_NEG(r, n)	SKIP(r, UDI_PIO_NNEG), BR(n)
#define BR_NNEG(r, n)	SKIP(r, UDI_PIO_NEG), BR(n)
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUTI(v, reg)	IMM(R0, v), OUT(R0, reg)
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* register r <-> the trans memory at the byte offset in register a */
#define LOAD(r, a)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (a), B4, (r) }
#define STORE(r, a)	{ UDI_PIO_STORE + UDI_PIO_MEM + (a), B4, (r) }
#define GETW(r, w)	IMM(R6, (w) * 4), LOAD(r, R6)
#define PUTW(w, r)	IMM(R6, (w) * 4), STORE(r, R6)

/* Handshake waits share one limit, R7 polls of 10 us each. */
#define HS_POLLS	5000
#define HS_FAIL		60
#define HS_WAIT(n)	ADD(R7, -1), BR_Z(R7, HS_FAIL), \
			{ UDI_PIO_DELAY, 0, 10 }, BR(n), LABEL((n) + 1)
/* until the IOC has something to say */
#define WAIT_IOC(n)	LABEL(n), IN(R5, R_INT_STATUS), AND(R5, INT_DOORBELL), \
			BR_NZ(R5, (n) + 1), HS_WAIT(n)
/* until the IOC has read the doorbell */
#define WAIT_READ(n)	LABEL(n), IN(R5, R_INT_STATUS), \
			BR_NNEG(R5, (n) + 1), HS_WAIT(n)

#define L_RUN		1
#define L_SEND		2
#define L_RECV		3
#define L_INT		4
#define L_STATE		5
#define L_SOFT		6
#define L_HARD		7

/* results of L_SEND */
#define SEND_ACTIVE	2	/* the doorbell was in use */
#define SEND_LOST	3	/* the handshake ended half way */

static udi_pio_trans_t reg_list[] = {
	/* The FIFOs: give back reply frames, post requests, then read replies.
	 * When there are no more, let the IOC interrupt again. */
	LABEL(L_RUN),
	GETW(R2, M_NFREE), IMM(R3, M_FREE * 4),
	LABEL(10), BR_Z(R2, 11),
	LOAD(R1, R3), OUT(R1, R_REPLY),
	ADD(R3, 4), ADD(R2, -1), BR(10),
	LABEL(11),
	GETW(R2, M_NPOST), IMM(R3, M_POST * 4),
	LABEL(12), BR_Z(R2, 13),
	LOAD(R1, R3), OUT(R1, R_REQUEST),
	ADD(R3, 4), ADD(R2, -1), BR(12),
	LABEL(13),
	IMM(R2, NREPLY), IMM(R3, M_REPLY * 4),
	LABEL(14),
	IN(R1, R_REPLY),
	ADD(R1, 1), BR_Z(R1, 15),		/* all ones: empty */
	ADD(R1, -1), STORE(R1, R3),
	ADD(R3, 4), ADD(R2, -1), BR_NZ(R2, 14),
	BR(16),
	LABEL(15),
	OUTI(INT_DOORBELL, R_INT_MASK),
	LABEL(16),
	PUTW(M_END, R3),
	IN(R1, R_DOORBELL), PUTW(M_DB, R1),
	ENDI(0),

	/* The host's half of a handshake. */
	LABEL(L_SEND),
	IMM(R7, HS_POLLS),
	IN(R5, R_DOORBELL), { UDI_PIO_SHIFT_LEFT + R5, B4, 4 }, BR_NEG(R5, 21),
	OUTI(0, R_INT_STATUS),
	GETW(R1, M_CMD), OUT(R1, R_DOORBELL),
	WAIT_IOC(30),
	OUTI(0, R_INT_STATUS),
	WAIT_READ(32),
	GETW(R2, M_NMSG), IMM(R3, M_MSG * 4),
	LABEL(20),
	IN(R5, R_DOORBELL), { UDI_PIO_SHIFT_LEFT + R5, B4, 4 }, BR_NNEG(R5, 22),
	LOAD(R1, R3), OUT(R1, R_DOORBELL),
	WAIT_READ(34),
	ADD(R3, 4), ADD(R2, -1), BR_NZ(R2, 20),
	ENDI(0),
	LABEL(21), ENDI(SEND_ACTIVE),
	LABEL(22), ENDI(SEND_LOST),
	LABEL(HS_FAIL), ENDI(1),

	/* The IOC's half: 16 bits at a time. The low byte of the second unit
	 * is the length of the message in 32-bit words. Units beyond the
	 * trans memory are read, as the IOC insists, and dropped. */
	LABEL(L_RECV),
	IMM(R7, HS_POLLS),
	IMM(R4, ANSWER_HALVES), IMM(R3, M_ANSWER * 4), IMM(R2, 2), IMM(R6, 0),
	LABEL(24),
	WAIT_IOC(36),
	IN(R1, R_DOORBELL),
	OUTI(0, R_INT_STATUS),
	BR_Z(R4, 25),
	{ UDI_PIO_STORE + UDI_PIO_MEM + R3, B2, R1 },
	ADD(R3, 2), ADD(R4, -1),
	LABEL(25),
	ADD(R2, -1), BR_NZ(R2, 24),
	BR_NZ(R6, 26),
	IMM(R6, M_ANSWER * 4 + 2),
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, B2, R2 },
	AND(R2, 0xFF), ADD(R2, -1), BR_Z(R2, 26), BR_NEG(R2, 26),
	{ UDI_PIO_SHIFT_LEFT + R2, B4, 1 },
	BR(24),
	LABEL(26),
	WAIT_IOC(38),
	OUTI(0, R_INT_STATUS),
	ENDI(0),

	/* Not the doorbell here: during a handshake reading it has effects. */
	LABEL(L_INT),
	IN(R1, R_INT_STATUS), PUTW(M_INT, R1),
	ENDI(0),

	LABEL(L_STATE),
	IN(R1, R_DOORBELL), PUTW(M_DB, R1),
	IN(R1, R_INT_STATUS), PUTW(M_INT, R1),
	ENDI(0),

	/* Both resets also mask the interrupts. */
	LABEL(L_SOFT),
	OUTI(INT_DOORBELL | INT_REPLY, R_INT_MASK),
	IMM(R1, DB_RESET >> 16), { UDI_PIO_SHIFT_LEFT + R1, B4, 16 },
	OUT(R1, R_DOORBELL),
	ENDI(0),

	/* Five keys unlock the diagnostic register. Any other value first
	 * makes sure that the sequence starts at the first one. */
	LABEL(L_HARD),
	OUTI(INT_DOORBELL | INT_REPLY, R_INT_MASK),
	OUTI(0xF, R_SEQUENCE),
	OUTI(0x4, R_SEQUENCE), OUTI(0xB, R_SEQUENCE), OUTI(0x2, R_SEQUENCE),
	OUTI(0x7, R_SEQUENCE), OUTI(0xD, R_SEQUENCE),
	IN(R1, R_DIAG),
	{ UDI_PIO_OR_IMM + R1, B4, DIAG_RESET }, OUT(R1, R_DIAG),
	ENDI(0)
};

/* Interrupt preprocessing. A reply is waiting, and nobody has masked it yet:
 * mask it, which releases the line. L_RUN unmasks it. Otherwise not ours. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_INT_STATUS), AND(R0, INT_REPLY), BR_Z(R0, 9),
	IN(R0, R_INT_MASK), AND(R0, INT_REPLY), BR_NZ(R0, 9),
	OUTI(INT_DOORBELL | INT_REPLY, R_INT_MASK),
	ENDI(1),
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

/* ---- state ------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

typedef struct {
	udi_dma_handle_t dmah;
	udi_ubit8_t	*va;
	udi_ubit32_t	bus;
} page_t;

/* a logical unit */
typedef struct {
	udi_ubit8_t	target;
	udi_ubit8_t	lun[8];
	udi_ubit8_t	inq[INQ_SIZE];
	udi_boolean_t	bound;
	udi_ubit16_t	depth;		/* commands it may have in slots */
	udi_ubit16_t	n_busy;		/* and has */
	udi_ubit16_t	max_sense;
	udi_scsi_ctl_cb_t *ctl;		/* waits for task management */
	udi_scsi_bind_cb_t *unbind;	/* waits for n_busy to be 0 */
	udi_boolean_t	flush;		/* abort its commands */
} child_t;

/* READY: built. SENT: the IOC has it. COPY: over, data on its way to the client */
enum { SLOT_FREE, SLOT_READY, SLOT_SENT, SLOT_COPY };
enum { AB_NONE, AB_WANTED, AB_ASKED };

typedef struct {
	udi_ubit8_t	state;
	udi_ubit8_t	abort;
	udi_ubit8_t	child;
	udi_ubit8_t	n_pages;
	udi_ubit8_t	page[MAX_PAGES];	/* in the pool */
	udi_ubit16_t	seq;
	udi_ubit8_t	scsi_status;
	udi_ubit8_t	sense_status;
	udi_scsi_io_cb_t *io;		/* NULL: ours, from the scan */
	udi_ubit32_t	context;
	udi_ubit32_t	len, actual, copied, chunk;
	udi_ubit32_t	left;		/* ms */
	udi_status_t	why;		/* status if it gets terminated */
} slot_t;

/* The IOC on its way to UP. */
enum {
	PH_OFF,		/* never started, or stopped for good */
	PH_RESET,	/* a reset is being written */
	PH_READY,	/* wait for the ready state */
	PH_SEND,	/* the handshakes of msgs[] */
	PH_ANSWER,	/* wait for the answer */
	PH_RECV,
	PH_OPER,	/* wait for the operational state */
	PH_UP,
	PH_DEAD
};
enum { IO_NONE, IO_PHASE, IO_RUN, IO_TM };
enum { MSG_IOC_FACTS, MSG_PORT_FACTS, MSG_IOC_INIT, MSG_PORT_ENABLE };
enum { TM_IDLE, TM_SENDING, TM_SENT };

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_ubit32_t	*mem;
	page_t		*pg;
	udi_ubit16_t	n_pg;
	slot_t		*slot;
	child_t		*child;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;

	int		phase, io;
	int		msg;
	udi_timestamp_t	wait_from;	/* start of this phase, */
	udi_ubit32_t	wait_ms;	/* and its limit */
	udi_boolean_t	hard;		/* the last reset was a hard one */
	udi_boolean_t	want_reset;
	udi_boolean_t	shared;		/* the IOC knows our memory */
	udi_boolean_t	hold;		/* go() has to wait */
	udi_boolean_t	event, poll;	/* reasons to look at the FIFO */
	udi_boolean_t	late;		/* the timer is why we look */
	udi_boolean_t	timer_on;

	udi_ubit16_t	n_targets;	/* facts */
	udi_ubit8_t	n_buses;
	udi_ubit16_t	n_cmd;

	udi_ubit8_t	free[NREPLY];	/* reply frames to give back */
	udi_ubit8_t	n_free;
	udi_ubit8_t	pool[NPOOL];	/* free data pages */
	udi_ubit8_t	n_pool;
	udi_scsi_io_cb_t *q[NQUEUE];
	udi_ubit8_t	q_n;

	/* the one task management request with the IOC */
	int		tm;
	udi_boolean_t	tm_wait;	/* till the next tick, then retry */
	udi_ubit8_t	tm_tries;
	udi_ubit8_t	tm_child;
	udi_boolean_t	tm_ctl;		/* for the child's ctl request */
	udi_ubit16_t	tm_seq;
	udi_ubit32_t	tm_context, tm_left;

	/* scan and enumeration */
	udi_boolean_t	scanned;
	udi_ubit16_t	scan_target;
	udi_ubit8_t	scan_lun, n_luns;	/* n_luns 0: REPORT LUNS */
	udi_ubit8_t	luns[MAX_LUNS][2];
	udi_ubit8_t	n_children;
	udi_ubit8_t	enum_pos;
	udi_enumerate_cb_t *enum_new;

	udi_mgmt_cb_t	*unbind;
	udi_boolean_t	stopping, releasing;
	udi_ubit32_t	n_intr, n_sent, n_reset, n_late;
} rdata_t;

#define NO_CHILD	0xFF

static void go(rdata_t *rd);
static void dispatch(rdata_t *rd);
static void scan_next(rdata_t *rd);
static void scan_done(rdata_t *rd, slot_t *s, udi_boolean_t there, udi_boolean_t ok);
static void send_msg(rdata_t *rd, int msg);
static void start_reset(rdata_t *rd, udi_boolean_t hard);
static void release(rdata_t *rd);

/* ---- bytes ------------------------------------------------------------- */

static udi_ubit32_t
le32(const udi_ubit8_t *b)
{
	return (udi_ubit32_t)b[0] | (udi_ubit32_t)b[1] << 8 |
	       (udi_ubit32_t)b[2] << 16 | (udi_ubit32_t)b[3] << 24;
}

static void
put32(udi_ubit8_t *b, udi_ubit32_t v)
{
	int i;

	for (i = 0; i < 4; i++, v >>= 8)
		b[i] = (udi_ubit8_t)(v & 0xFF);
}

/* ---- PIO and the timer ------------------------------------------------- */

static void io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		    udi_ubit16_t result);

static void
io(rdata_t *rd, int what, udi_index_t label)
{
	udi_assert(rd->io == IO_NONE);
	rd->io = what;
	/* may call back before it returns: nothing after this */
	udi_pio_trans(io_done, rd->io_gcb, rd->regs, label, NULL, rd->mem);
}

static void timer_fired(udi_cb_t *gcb);

static void
start_timer(rdata_t *rd, udi_ubit32_t ms)
{
	udi_time_t t;

	if (rd->timer_on)
		return;
	t.seconds = 0;
	t.nanoseconds = ms * 1000000UL;
	rd->timer_on = TRUE;
	udi_timer_start(timer_fired, rd->timer_gcb, t);
}

static void
stop_timer(rdata_t *rd)
{
	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = FALSE;
}

/* TRUE if this many ms use up the limit */
static udi_boolean_t
spend(udi_ubit32_t *left, udi_ubit32_t ms)
{
	*left = *left > ms ? *left - ms : 0;
	return *left == 0;
}

/* ---- slots ------------------------------------------------------------- */

static udi_ubit8_t *
slot_va(rdata_t *rd, slot_t *s, udi_ubit32_t *bus)
{
	udi_ubit32_t at = (udi_ubit32_t)(s - rd->slot) * SLOT_SIZE;
	page_t *p = &rd->pg[PG_SLOTS + at / PAGE];

	*bus = p->bus + at % PAGE;
	return p->va + at % PAGE;
}

static child_t *
child_of(rdata_t *rd, slot_t *s)
{
	return s->child == NO_CHILD ? NULL : &rd->child[s->child];
}

/* the last command or control request of a client that wants to leave */
static void
child_left(child_t *c)
{
	udi_scsi_bind_cb_t *cb = c->unbind;

	if (cb == NULL || c->n_busy > 0 || c->ctl != NULL)
		return;
	c->unbind = NULL;
	c->flush = FALSE;
	udi_scsi_unbind_ack(cb);
}

static void
slot_free(rdata_t *rd, slot_t *s)
{
	child_t *c = child_of(rd, s);

	while (s->n_pages > 0)
		rd->pool[rd->n_pool++] = s->page[--s->n_pages];
	s->state = SLOT_FREE;
	s->io = NULL;
	if (c != NULL)
		c->n_busy--;
}

/* Answer the client and free the slot. After these the caller, or whoever
 * holds go(), has to call dispatch() and go(). */
static void
finish_ok(rdata_t *rd, slot_t *s)
{
	udi_scsi_io_cb_t *cb = s->io;
	child_t *c = child_of(rd, s);

	slot_free(rd, s);
	udi_scsi_io_ack(cb);
	child_left(c);
}

static void
finish_bad(rdata_t *rd, slot_t *s, udi_status_t st, udi_buf_t *sense)
{
	udi_scsi_io_cb_t *cb = s->io;
	child_t *c = child_of(rd, s);
	udi_ubit8_t scsi = s->scsi_status, sense_status = s->sense_status;

	slot_free(rd, s);
	udi_scsi_io_nak(cb, st, scsi, sense_status, sense);
	child_left(c);
}

/* A command failed for a reason that has no SCSI status. */
static void
fail(rdata_t *rd, slot_t *s, udi_status_t st)
{
	if (s->io == NULL) {
		scan_done(rd, s, st != UDI_SCSI_STAT_NOT_PRESENT &&
			  st != UDI_SCSI_STAT_SELECTION_TIMEOUT, FALSE);
		return;
	}
	s->scsi_status = 0;
	s->sense_status = UDI_OK;
	finish_bad(rd, s, st, NULL);
}

static slot_t *
slot_of_io(udi_cb_t *gcb)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	int i;

	for (i = 0; i < NCMD - 1; i++)
		if (rd->slot[i].state != SLOT_FREE &&
		    rd->slot[i].io == UDI_MCB(gcb, udi_scsi_io_cb_t))
			break;
	return &rd->slot[i];
}

static void
sense_written(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	finish_bad(rd, slot_of_io(gcb), UDI_SCSI_STAT_NONZERO_STATUS_BYTE, buf);
	dispatch(rd);
	go(rd);
}

static void
data_trimmed(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	UDI_MCB(gcb, udi_scsi_io_cb_t)->data_buf = buf;
	finish_ok(rd, slot_of_io(gcb));
	dispatch(rd);
	go(rd);
}

static void data_copied(udi_cb_t *gcb, udi_buf_t *buf);

/* Data-in goes to the client's buffer page by page. A short transfer of either
 * direction shortens the buffer, which tells the client. */
static void
data_copy(rdata_t *rd, slot_t *s)
{
	udi_scsi_io_cb_t *cb = s->io;
	udi_ubit32_t left = s->actual - s->copied;

	if ((cb->flags & UDI_SCSI_DATA_IN) && left > 0) {
		s->chunk = left > PAGE ? PAGE : left;
		udi_buf_write(data_copied, UDI_GCB(cb),
			      rd->pg[PG_POOL + s->page[s->copied / PAGE]].va,
			      s->chunk, cb->data_buf, s->copied, s->chunk, rd->path);
	} else if (s->actual < s->len) {
		udi_buf_write(data_trimmed, UDI_GCB(cb), NULL, 0, cb->data_buf,
			      s->actual, s->len - s->actual, UDI_NULL_BUF_PATH);
	} else {
		finish_ok(rd, s);
		dispatch(rd);
		go(rd);
	}
}

static void
data_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	slot_t *s = slot_of_io(gcb);

	UDI_MCB(gcb, udi_scsi_io_cb_t)->data_buf = buf;
	s->copied += s->chunk;
	data_copy(((chan_t *)gcb->context)->rdata, s);
}

/* What the IOC says about a command. None of it is taken on trust. */
typedef struct {
	udi_ubit16_t	ioc;
	udi_ubit8_t	scsi, state;
	udi_ubit32_t	actual, n_sense;
} verdict_t;

static void
command_done(rdata_t *rd, slot_t *s, const verdict_t *v)
{
	udi_ubit32_t bus, n, max;
	udi_ubit8_t *va = slot_va(rd, s, &bus);
	child_t *c = child_of(rd, s);
	int i;

	s->state = SLOT_COPY;
	udi_dma_mem_barrier(rd->pg[PG_SLOTS + (s - rd->slot) * SLOT_SIZE / PAGE].dmah);
	for (i = 0; i < s->n_pages; i++)
		udi_dma_mem_barrier(rd->pg[PG_POOL + s->page[i]].dmah);

	switch (v->ioc) {
	case IOC_SUCCESS:
	case IOC_RECOVERED:
	case IOC_UNDERRUN:
		if (v->state & STATE_NO_STATUS)
			break;
		if (v->scsi != 0) {
			if (s->io == NULL) {
				scan_done(rd, s, TRUE, FALSE);
				return;
			}
			s->scsi_status = v->scsi;
			s->sense_status = v->state & STATE_SENSE_FAILED ?
				UDI_STAT_HW_PROBLEM : UDI_OK;
			n = v->state & STATE_SENSE_VALID ? v->n_sense : 0;
			max = c->max_sense < SENSE_SIZE ? c->max_sense : SENSE_SIZE;
			if (n > max)
				n = max;
			if (n == 0)
				finish_bad(rd, s, UDI_SCSI_STAT_NONZERO_STATUS_BYTE,
					   NULL);
			else
				udi_buf_write(sense_written, UDI_GCB(s->io),
					      va + SLOT_SENSE, n, NULL, 0, 0,
					      rd->path);
			return;
		}
		if (v->actual > s->len) {
			udi_debug_printf("udi_mptsas: %u bytes for a command "
					 "of %u\n", (unsigned)v->actual,
					 (unsigned)s->len);
			break;
		}
		s->actual = v->actual;
		s->copied = 0;
		if (s->io == NULL)
			scan_done(rd, s, TRUE, TRUE);
		else
			data_copy(rd, s);
		return;
	case IOC_INVALID_BUS:
	case IOC_INVALID_TARGET:
		fail(rd, s, UDI_SCSI_STAT_SELECTION_TIMEOUT);
		return;
	case IOC_NOT_THERE:
		fail(rd, s, UDI_SCSI_STAT_NOT_PRESENT);
		return;
	case IOC_OVERRUN:
		fail(rd, s, UDI_STAT_DATA_OVERRUN);
		return;
	case IOC_DATA_ERROR:
		fail(rd, s, UDI_SCSI_STAT_DEVICE_PARITY_ERROR);
		return;
	case IOC_PROTOCOL:
		fail(rd, s, UDI_SCSI_STAT_DEVICE_PHASE_ERROR);
		return;
	case IOC_TERMINATED:
	case IOC_BY_IOC:
	case IOC_BY_EXTERNAL:
		fail(rd, s, s->why != UDI_OK ? s->why : UDI_SCSI_STAT_HD_ABORTED);
		return;
	case IOC_BUSY:
	case IOC_NO_RESOURCES:
		fail(rd, s, UDI_STAT_BUSY);
		return;
	default:
		break;
	}
	udi_debug_printf("udi_mptsas: command failed: IOC status %04x, state "
			 "%02x\n", (unsigned)v->ioc, (unsigned)v->state);
	fail(rd, s, UDI_STAT_HW_PROBLEM);
}

/* The frame of a command: header, then the list of data pages. What does not
 * fit goes into the slot's chain segment. */
static void
build(rdata_t *rd, slot_t *s, udi_ubit8_t target, const udi_ubit8_t *lun,
      const udi_ubit8_t *cdb, udi_ubit8_t cdb_len, udi_ubit32_t control,
      udi_boolean_t out)
{
	udi_ubit32_t bus, left = s->len, n, flags;
	udi_ubit8_t *f = slot_va(rd, s, &bus), *e = f + FRAME_SGL;
	int i, first = s->n_pages;

	s->seq++;
	s->context = (udi_ubit32_t)s->seq << 8 | (udi_ubit32_t)(s - rd->slot);
	udi_memset(f, 0, SLOT_SIZE);
	f[0] = target;				/* bus 0 */
	f[3] = F_SCSI_IO;
	f[4] = cdb_len;
	f[5] = SENSE_SIZE;
	put32(f + 8, s->context);
	udi_memcpy(f + 12, lun, 8);
	put32(f + 20, control);
	udi_memcpy(f + 24, cdb, cdb_len);
	put32(f + 40, s->len);
	put32(f + 44, bus + SLOT_SENSE);

	if (s->n_pages == 0)
		put32(e, SGE_SIMPLE | SGE_LIST_END);
	if (s->n_pages > FRAME_SGES) {
		first = FRAME_SGES - 1;
		put32(e + 8 * first, SGE_CHAIN | (udi_ubit32_t)(s->n_pages - first) * 8);
		put32(e + 8 * first + 4, bus + SLOT_CHAIN);
		f[2] = (udi_ubit8_t)((FRAME_SGL + 8 * first) / 4);
	}
	for (i = 0; i < s->n_pages; i++, e += 8, left -= n) {
		if (i == first)
			e = f + SLOT_CHAIN;
		n = left > PAGE ? PAGE : left;
		flags = SGE_SIMPLE | (out ? SGE_TO_IOC : 0);
		if (i == s->n_pages - 1)
			flags |= SGE_LIST_END;
		else if (i == first - 1)
			flags |= SGE_SEG_END;
		put32(e, flags | n);
		put32(e + 4, rd->pg[PG_POOL + s->page[i]].bus);
		udi_dma_mem_barrier(rd->pg[PG_POOL + s->page[i]].dmah);
	}
	udi_dma_mem_barrier(rd->pg[PG_SLOTS + (s - rd->slot) * SLOT_SIZE / PAGE].dmah);
	s->abort = AB_NONE;
	s->why = UDI_OK;
	s->state = SLOT_READY;
}

/* A free slot with room for len bytes, or NULL */
static slot_t *
slot_take(rdata_t *rd, udi_ubit32_t len, udi_ubit8_t child)
{
	udi_ubit32_t need = (len + PAGE - 1) / PAGE;
	slot_t *s;
	int i;

	for (i = 0; i < rd->n_cmd && rd->slot[i].state != SLOT_FREE; i++)
		;
	if (i == rd->n_cmd || need > rd->n_pool)
		return NULL;
	s = &rd->slot[i];
	s->len = len;
	s->child = child;
	for (s->n_pages = 0; s->n_pages < need; )
		s->page[s->n_pages++] = rd->pool[--rd->n_pool];
	if (child != NO_CHILD)
		rd->child[child].n_busy++;
	return s;
}

static udi_ubit32_t
io_len(const udi_scsi_io_cb_t *cb)
{
	return (cb->flags & (UDI_SCSI_DATA_IN | UDI_SCSI_DATA_OUT)) &&
	       cb->data_buf != NULL ? (udi_ubit32_t)cb->data_buf->buf_size : 0;
}

static udi_ubit8_t
child_id(udi_cb_t *gcb)
{
	return (udi_ubit8_t)((chan_t *)gcb->context)->child_ID;
}

static udi_scsi_io_cb_t *
q_remove(rdata_t *rd, int i)
{
	udi_scsi_io_cb_t *cb = rd->q[i];

	for (rd->q_n--; i < rd->q_n; i++)
		rd->q[i] = rd->q[i + 1];
	return cb;
}

/* Move waiting commands into slots, first come first served among those whose
 * unit may have one more. */
static void
dispatch(rdata_t *rd)
{
	static const udi_ubit16_t attribute[] = {
		0, 0, 0x200, 0x100, 0x400, 0x500	/* by UDI_SCSI_..._TASK */
	};
	udi_scsi_io_cb_t *cb;
	udi_ubit32_t control, at, n;
	udi_ubit8_t id;
	child_t *c;
	slot_t *s;
	int i = 0, k;

	if (rd->phase != PH_UP || rd->want_reset)
		return;
	while (i < rd->q_n) {
		cb = rd->q[i];
		id = child_id(UDI_GCB(cb));
		c = &rd->child[id];
		if (c->n_busy >= c->depth || c->ctl != NULL) {
			i++;
			continue;
		}
		s = slot_take(rd, io_len(cb), id);
		if (s == NULL)
			return;
		(void)q_remove(rd, i);
		s->io = cb;
		/* The next tick may be due at once: do not count that one. */
		s->left = cb->timeout != 0 ? cb->timeout : CMD_MS;
		if (s->left <= 0xFFFFFFFFUL - TICK)
			s->left += TICK;
		control = cb->attribute < NELEM(attribute) ? attribute[cb->attribute] : 0;
		if (s->len > 0)
			control |= cb->flags & UDI_SCSI_DATA_OUT ? 0x01000000UL :
				0x02000000UL;
		if (cb->flags & UDI_SCSI_DATA_OUT)
			for (k = 0, at = 0; at < s->len; k++, at += n) {
				n = s->len - at > PAGE ? PAGE : s->len - at;
				udi_buf_read(cb->data_buf, at, n,
					     rd->pg[PG_POOL + s->page[k]].va);
			}
		build(rd, s, c->target, c->lun, cb->cdb_ptr, cb->cdb_len, control,
		      (cb->flags & UDI_SCSI_DATA_OUT) != 0);
	}
}

/* ---- the FIFOs --------------------------------------------------------- */

static void
run(rdata_t *rd)
{
	udi_ubit32_t n = 0, bus;
	slot_t *s;
	int i;

	for (i = 0; i < rd->n_free; i++)
		rd->mem[M_FREE + i] = rd->pg[PG_REPLY].bus + rd->free[i] * REPLY_SIZE;
	rd->mem[M_NFREE] = rd->n_free;
	rd->n_free = 0;
	for (i = 0; i < NCMD; i++) {
		s = &rd->slot[i];
		if (s->state != SLOT_READY)
			continue;
		(void)slot_va(rd, s, &bus);
		rd->mem[M_POST + n++] = bus;
		s->state = SLOT_SENT;
		rd->n_sent++;
	}
	rd->mem[M_NPOST] = n;
	rd->late = rd->poll && !rd->event;
	rd->event = rd->poll = FALSE;
	io(rd, IO_RUN, L_RUN);
}

static void tm_done(rdata_t *rd, udi_boolean_t ok);

static void
one_reply(rdata_t *rd, udi_ubit32_t word)
{
	udi_ubit32_t at, context;
	udi_ubit8_t *f = NULL, function = F_SCSI_IO;
	verdict_t v;
	slot_t *s;

	context = word;
	if (word & 0x80000000UL) {
		at = ((word << 1) & 0xFFFFFFFFUL) - rd->pg[PG_REPLY].bus;
		if (at >= NREPLY * REPLY_SIZE || at % REPLY_SIZE != 0 ||
		    rd->n_free == NREPLY) {
			udi_debug_printf("udi_mptsas: bad reply address %08x\n",
					 (unsigned)word);
			rd->want_reset = TRUE;
			return;
		}
		f = rd->pg[PG_REPLY].va + at;
		rd->free[rd->n_free++] = (udi_ubit8_t)(at / REPLY_SIZE);
		function = f[3];
		context = le32(f + 8);
	}
	if (function == F_TASK_MGMT) {
		if (rd->tm == TM_SENT && context == rd->tm_context)
			tm_done(rd, (f[14] | (f[15] & 0x7F) << 8) == IOC_SUCCESS &&
				(f[4] == 0 || f[4] == 8));
		return;
	}
	s = &rd->slot[(context & 0xFF) % NCMD];
	if (function != F_SCSI_IO || s->state != SLOT_SENT || s->context != context) {
		udi_debug_printf("udi_mptsas: unexpected reply, function %02x, "
				 "context %08x\n", (unsigned)function,
				 (unsigned)context);
		rd->want_reset = TRUE;
		return;
	}
	v.ioc = IOC_SUCCESS;
	v.scsi = v.state = 0;
	v.actual = s->len;
	v.n_sense = 0;
	if (f != NULL) {
		v.scsi = f[12];
		v.state = f[13];
		v.ioc = (udi_ubit16_t)(f[14] | (f[15] & 0x7F) << 8);
		v.actual = le32(f + 20);
		v.n_sense = le32(f + 24);
	}
	command_done(rd, s, &v);
}

static void
ran(rdata_t *rd)
{
	udi_ubit32_t n = (rd->mem[M_END] - M_REPLY * 4) / 4, i;
	udi_ubit32_t db = rd->mem[M_DB];

	udi_assert(n <= NREPLY);
	if (rd->late)
		rd->n_late += n;
	udi_dma_mem_barrier(rd->pg[PG_REPLY].dmah);
	/* The replies are in the trans memory: no other list till the end. */
	rd->hold = TRUE;
	for (i = 0; i < n && !rd->want_reset; i++)
		one_reply(rd, rd->mem[M_REPLY + i]);
	rd->hold = FALSE;
	if (n == NREPLY)
		rd->event = TRUE;	/* there may be more */
	if (db == 0xFFFFFFFFUL ||
	    (DB_STATE(db) != ST_OPERATIONAL && !(db & DB_ACTIVE))) {
		udi_debug_printf("udi_mptsas: IOC fault, doorbell %08x\n",
				 (unsigned)db);
		rd->want_reset = TRUE;
	}
	for (i = 0; i < NCMD; i++)
		if (rd->slot[i].state == SLOT_SENT) {
			start_timer(rd, TICK);
			break;
		}
	dispatch(rd);
	go(rd);
}

/* While commands or a task management request are with the IOC */
static void
tick(rdata_t *rd)
{
	slot_t *s;
	udi_boolean_t busy = rd->tm != TM_IDLE || rd->tm_wait;
	int i;

	for (i = 0; i < NCMD; i++) {
		s = &rd->slot[i];
		if (s->state != SLOT_SENT)
			continue;
		busy = TRUE;
		if (!spend(&s->left, TICK))
			continue;
		if (s->abort != AB_NONE) {
			udi_debug_printf("udi_mptsas: a command cannot be aborted\n");
			rd->want_reset = TRUE;
			break;
		}
		udi_debug_printf("udi_mptsas: command %02x timed out\n",
				 s->io != NULL ? (unsigned)s->io->cdb_ptr[0] : 0U);
		s->abort = AB_WANTED;
		s->why = UDI_STAT_TIMEOUT;
		s->left = ABORT_MS;
	}
	if (rd->tm == TM_SENT && spend(&rd->tm_left, TICK)) {
		udi_debug_printf("udi_mptsas: no answer to task management\n");
		rd->want_reset = TRUE;
	}
	rd->tm_wait = FALSE;
	rd->poll = TRUE;
	if (busy)
		start_timer(rd, TICK);
	go(rd);
}

/* ---- task management --------------------------------------------------- */

static udi_boolean_t
in_scope(rdata_t *rd, udi_ubit8_t id, const child_t *c, udi_ubit8_t func)
{
	return func == UDI_SCSI_CTL_BUS_RESET || &rd->child[id] == c ||
	       (func == UDI_SCSI_CTL_TGT_RESET && rd->child[id].target == c->target);
}

/* the status of commands that a control request ends */
static udi_status_t
ctl_why(udi_ubit8_t func)
{
	return func == UDI_SCSI_CTL_BUS_RESET ? UDI_SCSI_STAT_ABORTED_REQ_BUS_RESET :
	       func == UDI_SCSI_CTL_TGT_RESET ? UDI_SCSI_STAT_ABORTED_REQ_TGT_RESET :
	       UDI_STAT_ABORTED;
}

/* The commands in scope will come back terminated: with this status. */
static void
expect_end(rdata_t *rd, const child_t *c, udi_ubit8_t func, udi_status_t why)
{
	slot_t *s;
	int i;

	for (i = 0; i < NCMD; i++) {
		s = &rd->slot[i];
		if (s->state != SLOT_SENT || s->child == NO_CHILD ||
		    !in_scope(rd, s->child, c, func))
			continue;
		if (s->why == UDI_OK)
			s->why = why;
		s->abort = AB_ASKED;
		if (s->left > ABORT_MS)
			s->left = ABORT_MS;
	}
}

/* Send the most urgent request: a command to abort, a client that leaves, then
 * a client's control request. */
static void
tm_go(rdata_t *rd)
{
	static const udi_ubit8_t types[] = {
		0, TM_ABORT_TASK_SET, TM_CLEAR_TASK_SET, TM_LUN_RESET,
		TM_TARGET_RESET, TM_RESET_BUS		/* by UDI_SCSI_CTL_... */
	};
	udi_ubit32_t *m = &rd->mem[M_MSG];
	udi_ubit32_t task = 0;
	udi_ubit8_t type = 0;
	child_t *c = NULL;
	slot_t *s;
	int i;

	if (rd->tm != TM_IDLE || rd->tm_wait)
		return;
	rd->tm_ctl = FALSE;
	for (i = 0; i < NCMD && type == 0; i++) {
		s = &rd->slot[i];
		/* The scan's own commands are left to the reset. */
		if (s->state != SLOT_SENT || s->abort != AB_WANTED ||
		    s->child == NO_CHILD)
			continue;
		s->abort = AB_ASKED;
		c = child_of(rd, s);
		type = TM_ABORT_TASK;
		task = s->context;
	}
	for (i = 0; i < rd->n_children && type == 0; i++) {
		if (!rd->child[i].flush)
			continue;
		c = &rd->child[i];
		c->flush = FALSE;
		type = TM_ABORT_TASK_SET;
		expect_end(rd, c, UDI_SCSI_CTL_ABORT_TASK_SET, UDI_STAT_TERMINATED);
	}
	for (i = 0; i < rd->n_children && type == 0; i++) {
		if (rd->child[i].ctl == NULL)
			continue;
		c = &rd->child[i];
		rd->tm_ctl = TRUE;
		type = types[c->ctl->ctrl_func];
		expect_end(rd, c, c->ctl->ctrl_func, ctl_why(c->ctl->ctrl_func));
	}
	if (type == 0)
		return;
	rd->tm_child = (udi_ubit8_t)(c - rd->child);
	/* No word of this message may look like a doorbell function (40 to 42
	 * in the top byte), in case the IOC drops out of the handshake. */
	rd->tm_context = 0xFF | (udi_ubit32_t)++rd->tm_seq << 8;
	udi_memset(m, 0, MSG_WORDS * 4);
	m[0] = (udi_ubit32_t)F_TASK_MGMT << 24 | c->target;
	m[1] = (udi_ubit32_t)type << 8;
	m[2] = rd->tm_context;
	m[3] = le32(c->lun);
	m[4] = le32(c->lun + 4);
	m[12] = task;
	rd->mem[M_NMSG] = MSG_WORDS;
	rd->mem[M_CMD] = DB_HANDSHAKE | (udi_ubit32_t)MSG_WORDS << 16;
	rd->tm = TM_SENDING;
	io(rd, IO_TM, L_SEND);
}

/* The handshake is over. The answer comes through the reply FIFO. */
static void
tm_sent(rdata_t *rd, udi_ubit16_t result)
{
	child_t *c = &rd->child[rd->tm_child];
	int i;

	start_timer(rd, TICK);
	if (result == 0) {
		rd->tm = TM_SENT;
		rd->tm_tries = 0;
		rd->tm_left = TM_MS;
		go(rd);
		return;
	}
	/* A completion in the middle makes QEMU's IOC forget the handshake. */
	udi_debug_printf("udi_mptsas: task management handshake failed (%u)\n",
			 (unsigned)result);
	rd->tm = TM_IDLE;
	rd->tm_wait = TRUE;
	if (++rd->tm_tries == TM_TRIES)
		rd->want_reset = TRUE;
	for (i = 0; i < NCMD; i++)
		if (rd->slot[i].state == SLOT_SENT &&
		    rd->slot[i].abort == AB_ASKED && !rd->tm_ctl)
			rd->slot[i].abort = AB_WANTED;
	if (c->unbind != NULL)
		c->flush = TRUE;
	go(rd);
}

static void
tm_done(rdata_t *rd, udi_boolean_t ok)
{
	child_t *c = &rd->child[rd->tm_child];
	udi_scsi_ctl_cb_t *cb = c->ctl;

	rd->tm = TM_IDLE;
	rd->tm_tries = 0;
	if (!rd->tm_ctl || cb == NULL)
		return;
	c->ctl = NULL;
	udi_scsi_ctl_ack(cb, ok ? UDI_OK : UDI_SCSI_CTL_STAT_FAILED);
	child_left(c);
}

/* ---- the scheduler ----------------------------------------------------- */

static udi_boolean_t
in_use(const rdata_t *rd)
{
	int i;

	for (i = 0; i < NCMD; i++)
		if (rd->slot != NULL && rd->slot[i].state != SLOT_FREE)
			return TRUE;
	for (i = 0; i < rd->n_children; i++)
		if (rd->child[i].bound || rd->child[i].unbind != NULL ||
		    rd->child[i].ctl != NULL)
			return TRUE;
	return rd->q_n > 0;
}

/* Decide what the PIO engine does next. Called whenever something changed. */
static void
go(rdata_t *rd)
{
	int i;

	if (rd->io != IO_NONE || rd->hold)
		return;
	if (rd->phase == PH_OFF || rd->phase == PH_DEAD) {
		if (rd->unbind != NULL && !rd->releasing && !in_use(rd))
			release(rd);
		return;
	}
	if (rd->phase != PH_UP)
		return;
	if (rd->want_reset) {
		start_reset(rd, TRUE);
		return;
	}
	if (rd->unbind != NULL && rd->tm == TM_IDLE && !in_use(rd)) {
		rd->stopping = TRUE;
		start_reset(rd, FALSE);
		return;
	}
	for (i = 0; i < NCMD && rd->slot[i].state != SLOT_READY; i++)
		;
	if (i < NCMD || rd->n_free > 0 || rd->event || rd->poll)
		run(rd);
	else
		tm_go(rd);
}

/* ---- reset and start of the IOC ---------------------------------------- */

/* The IOC has no more commands: it was reset, or it is given up. */
static void
end_all(rdata_t *rd, udi_status_t st)
{
	slot_t *s;
	int i;

	rd->hold = TRUE;
	for (i = 0; i < NCMD; i++) {
		s = &rd->slot[i];
		if (s->state == SLOT_SENT)
			fail(rd, s, s->why != UDI_OK ? s->why : st);
	}
	if (rd->tm != TM_IDLE)
		tm_done(rd, FALSE);
	rd->tm_wait = FALSE;
	rd->tm_tries = 0;
	rd->hold = FALSE;
}

static void
bind_done(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees all. */
	if (st != UDI_OK)
		udi_debug_printf("udi_mptsas: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
give_up(rdata_t *rd, const char *why)
{
	child_t *c;
	udi_scsi_ctl_cb_t *ctl;
	int i;

	udi_debug_printf("udi_mptsas: out of service: %s\n", why);
	rd->phase = PH_DEAD;
	for (i = 0; i < NCMD; i++)
		if (rd->slot[i].state == SLOT_READY)
			rd->slot[i].state = SLOT_SENT;
	end_all(rd, UDI_STAT_HW_PROBLEM);
	rd->hold = TRUE;
	while (rd->q_n > 0)
		udi_scsi_io_nak(q_remove(rd, 0), UDI_STAT_HW_PROBLEM, 0, UDI_OK, NULL);
	for (i = 0; i < rd->n_children; i++) {
		c = &rd->child[i];
		if ((ctl = c->ctl) != NULL) {
			c->ctl = NULL;
			udi_scsi_ctl_ack(ctl, UDI_STAT_HW_PROBLEM);
		}
		child_left(c);
	}
	rd->hold = FALSE;
	if (rd->bound_cb != NULL)
		bind_done(rd, why, UDI_STAT_HW_PROBLEM);
	go(rd);
}

static void
set_wait(rdata_t *rd, udi_ubit32_t ms)
{
	rd->wait_from = udi_time_current();
	rd->wait_ms = ms;
}

/* A message unit reset stops the IOC's work and keeps its firmware running.
 * The hard one restarts the chip, which also ends a fault. */
static void
start_reset(rdata_t *rd, udi_boolean_t hard)
{
	stop_timer(rd);
	rd->phase = PH_RESET;
	rd->hard = hard;
	rd->want_reset = rd->event = rd->poll = FALSE;
	set_wait(rd, hard ? HARD_MS : SOFT_MS);
	if (hard) {
		rd->n_reset++;
		udi_debug_printf("udi_mptsas: adapter reset\n");
	}
	io(rd, IO_PHASE, hard ? L_HARD : L_SOFT);
}

/* Something went wrong on the way: one more try, after a hard reset. */
static void
start_failed(rdata_t *rd, const char *why)
{
	udi_debug_printf("udi_mptsas: %s\n", why);
	if (rd->hard)
		give_up(rd, why);
	else
		start_reset(rd, TRUE);
}

static void
wait_more(rdata_t *rd, const char *what)
{
	/* By the clock: 3000 timers of 10 ms can take much longer than 30 s. */
	udi_time_t t = udi_time_since(rd->wait_from);

	if (t.seconds * 1000 + t.nanoseconds / 1000000 >= rd->wait_ms)
		start_failed(rd, what);
	else
		start_timer(rd, POLL);
}

/* byte, 16-bit and 32-bit fields of the answer, which is in native halves */
static unsigned
a16(rdata_t *rd, unsigned at)
{
	return ((udi_ubit16_t *)&rd->mem[M_ANSWER])[at / 2];
}

static unsigned
a8(rdata_t *rd, unsigned at)
{
	return a16(rd, at) >> 8 * (at & 1) & 0xFF;
}

static void
send_msg(rdata_t *rd, int msg)
{
	/* function, 32-bit words */
	static const udi_ubit8_t msgs[][2] = {
		{ F_IOC_FACTS, 3 }, { F_PORT_FACTS, 3 }, { F_IOC_INIT, 11 },
		{ F_PORT_ENABLE, 3 }
	};
	udi_ubit32_t *m = &rd->mem[M_MSG];

	udi_memset(m, 0, MSG_WORDS * 4);
	m[0] = (udi_ubit32_t)msgs[msg][0] << 24;
	m[2] = 0x100 | (udi_ubit32_t)msg;		/* context */
	if (msg == MSG_IOC_INIT) {
		m[0] |= 4;				/* WhoInit: host driver */
		m[1] = (udi_ubit32_t)(rd->n_targets & 0xFF) << 8 |
		       (udi_ubit32_t)rd->n_buses << 16;
		m[3] = REPLY_SIZE;
		/* m[4], m[5]: all DMA addresses are below 4 GiB */
		m[10] = 0x0105;				/* MPI version 1.5 */
	}
	rd->mem[M_NMSG] = msgs[msg][1];
	rd->mem[M_CMD] = DB_HANDSHAKE | (udi_ubit32_t)msgs[msg][1] << 16;
	udi_memset(&rd->mem[M_ANSWER], 0, ANSWER_HALVES * 2);
	rd->msg = msg;
	rd->phase = PH_SEND;
	io(rd, IO_PHASE, L_SEND);
}

static udi_boolean_t
facts(rdata_t *rd)
{
	unsigned frame = a16(rd, 0x1A), replies = a16(rd, 0x18), credits = a16(rd, 0x24);

	if (!rd->scanned)
		udi_debug_printf("udi_mptsas: MPI %u.%u, firmware %u.%u.%u.%u, %u "
				 "targets\n", a8(rd, 1), a8(rd, 0), a8(rd, 0x3B),
				 a8(rd, 0x3A), a8(rd, 0x39), a8(rd, 0x38),
				 a8(rd, 0x2E) ? a8(rd, 0x2E) : 256);
	if (a8(rd, 1) != 1 || a8(rd, 0x26) == 0 || frame < FRAME_DWORDS ||
	    credits == 0 || replies < 4) {
		udi_debug_printf("udi_mptsas: %u ports, frames of %u words, %u "
				 "credits, %u replies\n", a8(rd, 0x26), frame,
				 credits, replies);
		return FALSE;
	}
	rd->n_targets = (udi_ubit16_t)(a8(rd, 0x2E) ? a8(rd, 0x2E) : 256);
	rd->n_buses = (udi_ubit8_t)(a8(rd, 0x2F) ? a8(rd, 0x2F) : 1);
	/* Every command and one task management request may need a reply
	 * frame, and the reply FIFO has to hold them all. */
	if (replies > NREPLY)
		replies = NREPLY;
	rd->n_free = (udi_ubit8_t)replies;
	rd->n_cmd = NCMD;
	if (rd->n_cmd > replies - 2)
		rd->n_cmd = (udi_ubit16_t)(replies - 2);
	if (rd->n_cmd > credits)
		rd->n_cmd = (udi_ubit16_t)credits;
	return TRUE;
}

static void
ioc_up(rdata_t *rd)
{
	int i;

	rd->phase = PH_UP;
	for (i = 0; i < rd->n_free; i++)
		rd->free[i] = (udi_ubit8_t)i;
	if (rd->scanned) {
		udi_debug_printf("udi_mptsas: running again\n");
		dispatch(rd);
		go(rd);
		return;
	}
	/* If the fault came with a reply, the scan's next command is built. */
	for (i = 0; i < NCMD; i++)
		if (rd->slot[i].state != SLOT_FREE) {
			go(rd);
			return;
		}
	scan_next(rd);
}

static void
answered(rdata_t *rd)
{
	static const udi_ubit8_t functions[] = {
		F_IOC_FACTS, F_PORT_FACTS, F_IOC_INIT, F_PORT_ENABLE
	};

	if (a8(rd, 3) != functions[rd->msg] ||
	    a16(rd, 8) != (0x100U | (unsigned)rd->msg) ||
	    (a16(rd, 0x0E) & 0x7FFF) != IOC_SUCCESS) {
		udi_debug_printf("udi_mptsas: message %d: function %02x, status "
				 "%04x\n", rd->msg, a8(rd, 3), a16(rd, 0x0E));
		start_failed(rd, "wrong answer");
		return;
	}
	switch (rd->msg) {
	case MSG_IOC_FACTS:
		if (!facts(rd))
			give_up(rd, "unusable IOC");
		else
			send_msg(rd, MSG_PORT_FACTS);
		return;
	case MSG_PORT_FACTS:
		/* SAS, and able to act as an initiator */
		if (a8(rd, 0x15) != 0x30 || !(a16(rd, 0x1A) & 0x08))
			give_up(rd, "no SAS initiator port");
		else
			send_msg(rd, MSG_IOC_INIT);
		return;
	case MSG_IOC_INIT:
		rd->shared = TRUE;
		rd->phase = PH_OPER;
		set_wait(rd, REPLY_MS);
		io(rd, IO_PHASE, L_STATE);
		return;
	default:
		ioc_up(rd);
	}
}

/* A step of the way to PH_UP has finished. */
static void
phase_done(rdata_t *rd, udi_ubit16_t result)
{
	udi_ubit32_t db = rd->mem[M_DB], ints = rd->mem[M_INT];

	switch (rd->phase) {
	case PH_RESET:
		rd->phase = PH_READY;
		if (rd->hard)		/* leave the chip alone for a moment */
			start_timer(rd, 5 * POLL);
		else
			io(rd, IO_PHASE, L_STATE);
		return;
	case PH_READY:
		if (!rd->hard && db == 0xFFFFFFFFUL) {
			give_up(rd, "no answer from the device");
			return;
		}
		if (DB_STATE(db) != ST_READY || (db & DB_ACTIVE) || (ints & INT_UNREAD)) {
			wait_more(rd, "IOC does not get ready");
			return;
		}
		rd->shared = FALSE;
		end_all(rd, UDI_SCSI_STAT_ABORTED_HD_BUS_RESET);
		if (rd->stopping) {
			rd->phase = PH_OFF;
			go(rd);
			return;
		}
		send_msg(rd, MSG_IOC_FACTS);
		return;
	case PH_SEND:
		if (result != 0) {
			start_failed(rd, "handshake failed");
			return;
		}
		rd->phase = PH_ANSWER;
		set_wait(rd, rd->msg == MSG_PORT_ENABLE ? ENABLE_MS : REPLY_MS);
		io(rd, IO_PHASE, L_INT);
		return;
	case PH_ANSWER:
		if (!(ints & INT_DOORBELL)) {
			wait_more(rd, "no answer to a message");
			return;
		}
		rd->phase = PH_RECV;
		io(rd, IO_PHASE, L_RECV);
		return;
	case PH_RECV:
		if (result != 0)
			start_failed(rd, "answer cut short");
		else
			answered(rd);
		return;
	default:				/* PH_OPER */
		if (DB_STATE(db) != ST_OPERATIONAL)
			wait_more(rd, "IOC does not start");
		else
			send_msg(rd, MSG_PORT_ENABLE);
	}
}

static void
timer_fired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	if (rd->phase == PH_UP)
		tick(rd);
	else if (rd->phase == PH_ANSWER)
		io(rd, IO_PHASE, L_INT);
	else if (rd->phase == PH_READY || rd->phase == PH_OPER)
		io(rd, IO_PHASE, L_STATE);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	int was = rd->io;

	(void)buf;
	rd->io = IO_NONE;
	if (st != UDI_OK) {
		/* The list broke off, so the trans memory still has what an
		 * earlier one left. Let it look like a device that is gone. */
		result = 0xFFFF;
		rd->mem[M_DB] = 0xFFFFFFFFUL;
		rd->mem[M_INT] = INT_UNREAD;
		rd->mem[M_END] = M_REPLY * 4;
	}
	if (was == IO_RUN)
		ran(rd);
	else if (was == IO_TM)
		tm_sent(rd, result);
	else
		phase_done(rd, result);
}

/* ---- the scan: REPORT LUNS to each target, INQUIRY to each unit -------- */

static void
scan_next(rdata_t *rd)
{
	static const udi_ubit8_t no_lun[8] = { 0 };
	udi_ubit8_t cdb[12], lun[8];
	slot_t *s;

	if (rd->scan_target == rd->n_targets || rd->n_children == MAX_CHILDREN) {
		if (rd->scan_target < rd->n_targets)
			udi_debug_printf("udi_mptsas: only the first %d units\n",
					 MAX_CHILDREN);
		rd->scanned = TRUE;
		bind_done(rd, NULL, UDI_OK);
		go(rd);
		return;
	}
	s = slot_take(rd, rd->n_luns == 0 ? LUN_LIST : INQ_SIZE, NO_CHILD);
	udi_assert(s != NULL);			/* nothing else is running */
	s->io = NULL;
	s->left = SCAN_MS;
	udi_memset(cdb, 0, sizeof cdb);
	if (rd->n_luns == 0) {
		cdb[0] = 0xA0;
		cdb[8] = LUN_LIST >> 8;
		cdb[9] = LUN_LIST & 0xFF;
		build(rd, s, (udi_ubit8_t)rd->scan_target, no_lun, cdb, 12,
		      0x02000000UL, FALSE);
	} else {
		udi_memset(lun, 0, sizeof lun);
		lun[0] = rd->luns[rd->scan_lun][0];
		lun[1] = rd->luns[rd->scan_lun][1];
		cdb[0] = 0x12;
		cdb[4] = INQ_SIZE;
		build(rd, s, (udi_ubit8_t)rd->scan_target, lun, cdb, 6,
		      0x02000000UL, FALSE);
	}
	go(rd);
}

/* From one_reply() or end_all(), which hold go(). */
static void
scan_done(rdata_t *rd, slot_t *s, udi_boolean_t there, udi_boolean_t ok)
{
	const udi_ubit8_t *d = rd->pg[PG_POOL + s->page[0]].va;
	udi_ubit32_t n, i;
	child_t *c;

	if (rd->n_luns == 0 && there) {
		/* Units at the first level only, which is all SAS has. If the
		 * target does not know the command, it has one unit. */
		n = 0;
		if (ok && s->actual >= 8) {
			n = (udi_ubit32_t)d[0] << 24 | (udi_ubit32_t)d[1] << 16 |
			    (udi_ubit32_t)d[2] << 8 | d[3];
			if (n > s->actual - 8)
				n = s->actual - 8;
		}
		/* n bytes of list from d[8] */
		for (i = 8; i <= n && rd->n_luns < MAX_LUNS; i += 8) {
			if ((d[i] & 0xC0) > 0x40 || (d[i + 2] | d[i + 3]) != 0)
				continue;
			rd->luns[rd->n_luns][0] = d[i];
			rd->luns[rd->n_luns++][1] = d[i + 1];
		}
		if (rd->n_luns == 0) {
			rd->luns[0][0] = rd->luns[0][1] = 0;
			rd->n_luns = 1;
		}
		rd->scan_lun = 0;
	} else if (rd->n_luns == 0) {
		rd->scan_target++;
	} else {
		/* peripheral qualifier 0: a device is connected */
		if (ok && s->actual >= INQ_SIZE && (d[0] & 0xE0) == 0) {
			c = &rd->child[rd->n_children++];
			udi_memset(c, 0, sizeof *c);
			c->target = (udi_ubit8_t)rd->scan_target;
			c->lun[0] = rd->luns[rd->scan_lun][0];
			c->lun[1] = rd->luns[rd->scan_lun][1];
			udi_memcpy(c->inq, d, INQ_SIZE);
		}
		if (++rd->scan_lun == rd->n_luns) {
			rd->n_luns = 0;
			rd->scan_target++;
		}
	}
	slot_free(rd, s);
	if (rd->phase == PH_UP)
		scan_next(rd);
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

	(void)flags;
	rd->n_intr++;
	udi_intr_event_rdy(cb);
	if (rd->phase != PH_UP)
		return;			/* the reset has masked it */
	rd->event = TRUE;
	go(rd);
}

/* ---- bind, in the order of the functions ------------------------------- */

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
got_page(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	 udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;
	page_t *p = &rd->pg[rd->n_pg];

	(void)gap;
	(void)must_swap;		/* every field is written as bytes */
	if (mem == NULL) {
		bind_done(rd, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	p->va = mem;
	p->dmah = h;
	rd->n_pg++;
	if (!single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < PAGE ||
	    (sg->scgth_elements.el32p[0].block_busaddr & 0x7F) != 0) {
		bind_done(rd, "unsuitable DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	p->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (rd->n_pg < NPAGES) {
		udi_dma_mem_alloc(got_page, gcb, rd->constraints, UDI_DMA_IN |
				  UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN, 1, PAGE, 0);
		return;
	}
	for (rd->n_pool = 0; rd->n_pool < NPOOL; rd->n_pool++)
		rd->pool[rd->n_pool] = rd->n_pool;
	udi_buf_path_alloc(got_path, gcb);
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
	udi_dma_mem_alloc(got_page, gcb, constraints, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, PAGE, 0);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	/* One size of address for frames, sense data and pages. */
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 7 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED }
	};
	rdata_t *rd = gcb->context;

	rd->regs = h;
	udi_dma_constraints_attr_set(got_constraints, gcb, rd->constraints, attrs,
				     NELEM(attrs), 0);
}

/* Four pieces, as each may be no larger than UDI_MIN_ALLOC_LIMIT. */
static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	if (rd->mem == NULL) {
		rd->mem = mem;
		udi_mem_alloc(got_mem, gcb, NPAGES * sizeof (page_t), UDI_MEM_MOVABLE);
	} else if (rd->pg == NULL) {
		rd->pg = mem;
		udi_mem_alloc(got_mem, gcb, NCMD * sizeof (slot_t), UDI_MEM_MOVABLE);
	} else if (rd->slot == NULL) {
		rd->slot = mem;
		udi_mem_alloc(got_mem, gcb, MAX_CHILDREN * sizeof (child_t),
			      UDI_MEM_MOVABLE);
	} else {
		rd->child = mem;
		udi_pio_map(regs_mapped, gcb, UDI_PCI_BAR_1, 0, REG_SIZE, reg_list,
			    NELEM(reg_list),
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
	}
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
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_done(rd, "no bus", st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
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
	/* The firmware may have used the IOC, so start from a known state. */
	start_reset(rd, FALSE);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		bind_done(rd, "no interrupt", st);
		return;
	}
	rd->intr_attached = TRUE;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;	/* the bridge's now */
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT, rd->intr_channel);
}

/* ---- unbind: go() calls release() when nothing is left to do ----------- */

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
release(rdata_t *rd)
{
	udi_enumerate_cb_t *e = rd->enum_new;

	rd->releasing = TRUE;
	stop_timer(rd);
	rd->enum_new = NULL;
	if (e != NULL)
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	if (rd->intr_attached)
		udi_cb_alloc(got_detach, rd->io_gcb, CB_INTR_DETACH,
			     rd->bus_gcb->channel);
	else
		leave_bus(rd);
}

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

	if (rd->shared)		/* no reset worked: it may still write there */
		udi_debug_printf("udi_mptsas: %u DMA pages lost\n",
				 (unsigned)rd->n_pg);
	else
		while (rd->n_pg > 0)
			udi_dma_free(rd->pg[--rd->n_pg].dmah);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	/* A region's end destroys its bind channels only. */
	if (rd->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_channel);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->intr_regs);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->pg != NULL)
		udi_mem_free(rd->pg);
	if (rd->slot != NULL)
		udi_mem_free(rd->slot);
	if (rd->child != NULL)
		udi_mem_free(rd->child);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_mptsas: unbound: %u commands, %u interrupts, %u late "
			 "replies, %u resets\n", (unsigned)rd->n_sent,
			 (unsigned)rd->n_intr, (unsigned)rd->n_late,
			 (unsigned)rd->n_reset);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- udi_scsi host driver ---------------------------------------------- */

static rdata_t *
rd_of(udi_cb_t *gcb)
{
	return ((chan_t *)gcb->context)->rdata;
}

/* End what this client has waiting for a slot. */
static void
q_flush(rdata_t *rd, udi_ubit8_t id, udi_status_t st)
{
	int i = 0;

	while (i < rd->q_n)
		if (child_id(UDI_GCB(rd->q[i])) == id)
			udi_scsi_io_nak(q_remove(rd, i), st, 0, UDI_OK, NULL);
		else
			i++;
}

/* udi_channel_op_abort() on a command */
static void
abort_io(rdata_t *rd, udi_cb_t *orig)
{
	udi_scsi_io_cb_t *cb = UDI_MCB(orig, udi_scsi_io_cb_t);
	slot_t *s;
	int i;

	for (i = 0; i < rd->q_n; i++)
		if (rd->q[i] == cb) {
			udi_scsi_io_nak(q_remove(rd, i), UDI_STAT_ABORTED, 0,
					UDI_OK, NULL);
			return;
		}
	for (i = 0; i < NCMD; i++) {
		s = &rd->slot[i];
		if (s->io != cb || s->abort != AB_NONE ||
		    (s->state != SLOT_READY && s->state != SLOT_SENT))
			continue;
		s->abort = AB_WANTED;
		s->why = UDI_STAT_ABORTED;
		s->left = ABORT_MS;
	}
}

static void
scsi_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = rd_of(UDI_GCB(cb));

	udi_cb_t *orig = cb->event == UDI_CHANNEL_OP_ABORTED ?
		cb->params.orig_cb : NULL;

	/* First the event: the environment still has the command on its list. */
	udi_channel_event_complete(cb, UDI_OK);
	if (orig != NULL)
		abort_io(rd, orig);
	go(rd);
}

/* One unit gets no more than three quarters of the slots, so that a slow disk
 * does not stop the others. */
static udi_ubit16_t
depth(rdata_t *rd, udi_ubit16_t wanted)
{
	udi_ubit16_t max = rd->n_cmd;

	if (rd->n_children > 1)
		max = (udi_ubit16_t)(max - max / 4);
	return wanted == 0 || wanted > max ? max : wanted;
}

static void
scsi_bind_req(udi_scsi_bind_cb_t *cb, udi_ubit16_t bind_flags,
	      udi_ubit16_t queue_depth, udi_ubit16_t max_sense_len,
	      udi_ubit16_t aen_buf_size)
{
	rdata_t *rd = rd_of(UDI_GCB(cb));
	udi_ubit8_t id = child_id(UDI_GCB(cb));
	child_t *c = &rd->child[id];

	(void)bind_flags;		/* one client per unit anyway */
	(void)aen_buf_size;
	if (id >= rd->n_children || c->bound || c->unbind != NULL ||
	    rd->phase == PH_OFF || rd->phase == PH_DEAD || rd->unbind != NULL) {
		udi_scsi_bind_ack(cb, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	c->bound = TRUE;
	c->depth = depth(rd, queue_depth);
	c->max_sense = max_sense_len;
	cb->events = 0;			/* none is ever sent */
	udi_scsi_bind_ack(cb, ABORT_MS, UDI_OK);
}

static void
scsi_unbind_req(udi_scsi_bind_cb_t *cb)
{
	rdata_t *rd = rd_of(UDI_GCB(cb));
	child_t *c = &rd->child[child_id(UDI_GCB(cb))];

	c->bound = FALSE;
	c->unbind = cb;
	c->flush = c->n_busy > 0;
	q_flush(rd, child_id(UDI_GCB(cb)), UDI_STAT_TERMINATED);
	child_left(c);
	go(rd);
}

static void
scsi_io_req(udi_scsi_io_cb_t *cb)
{
	rdata_t *rd = rd_of(UDI_GCB(cb));
	child_t *c = &rd->child[child_id(UDI_GCB(cb))];
	udi_status_t st = UDI_OK;
	int i, n = 0;

	for (i = 0; i < rd->q_n; i++)
		n += child_id(UDI_GCB(rd->q[i])) == child_id(UDI_GCB(cb));

	if (!c->bound)
		st = UDI_STAT_TERMINATED;
	else if (rd->phase == PH_DEAD)
		st = UDI_STAT_HW_PROBLEM;
	else if (cb->cdb_len == 0 || cb->cdb_len > 16 ||
		 (cb->flags & (UDI_SCSI_DATA_IN | UDI_SCSI_DATA_OUT)) ==
		 (UDI_SCSI_DATA_IN | UDI_SCSI_DATA_OUT))
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (cb->data_buf != NULL && cb->data_buf->buf_size > MAX_PAGES * PAGE)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (rd->q_n == NQUEUE || n == UNIT_QUEUE)
		st = UDI_STAT_RESOURCE_UNAVAIL;
	if (st != UDI_OK) {
		udi_scsi_io_nak(cb, st, 0, UDI_OK, NULL);
		return;
	}
	rd->q[rd->q_n++] = cb;
	dispatch(rd);
	go(rd);
}

static void
scsi_ctl_req(udi_scsi_ctl_cb_t *cb)
{
	rdata_t *rd = rd_of(UDI_GCB(cb));
	udi_ubit8_t id = child_id(UDI_GCB(cb));
	child_t *c = &rd->child[id];

	switch (cb->ctrl_func) {
	case UDI_SCSI_CTL_SET_QUEUE_DEPTH:
		c->depth = depth(rd, cb->queue_depth);
		udi_scsi_ctl_ack(cb, UDI_OK);
		dispatch(rd);
		go(rd);
		return;
	case UDI_SCSI_CTL_ABORT_TASK_SET:
	case UDI_SCSI_CTL_CLEAR_TASK_SET:
	case UDI_SCSI_CTL_LUN_RESET:
	case UDI_SCSI_CTL_TGT_RESET:
	case UDI_SCSI_CTL_BUS_RESET:
		break;
	default:
		udi_scsi_ctl_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (rd->phase == PH_DEAD || !c->bound || c->ctl != NULL) {
		udi_scsi_ctl_ack(cb, c->ctl != NULL ? UDI_STAT_BUSY :
				 UDI_STAT_HW_PROBLEM);
		return;
	}
	c->ctl = cb;
	q_flush(rd, id, ctl_why(cb->ctrl_func));
	go(rd);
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
attr32(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t val)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, val);
	a->attr_length = sizeof (udi_ubit32_t);
	a->attr_type = UDI_ATTR_UBIT32;
}

/* n characters without the trailing blanks of INQUIRY data */
static void
attr_str(udi_instance_attr_list_t *a, const char *name, const udi_ubit8_t *p,
	 udi_size_t n)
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
describe(rdata_t *rd, udi_enumerate_cb_t *cb, udi_ubit8_t id)
{
	const child_t *c = &rd->child[id];
	udi_instance_attr_list_t *a = cb->attr_list;
	char at[12];

	attr32(a++, "scsi_bus", 0);
	attr32(a++, "scsi_target", c->target);
	udi_strcpy(a->attr_name, "scsi_lun");
	udi_memcpy(a->attr_value, c->lun, 8);
	a->attr_length = 8;
	a->attr_type = UDI_ATTR_ARRAY8;
	a++;
	attr32(a++, "scsi_dev_type", c->inq[0] & 0x1F);
	attr32(a++, "scsi_dev_pqual", 0);
	attr_str(a++, "scsi_vendor_id", c->inq + 8, 8);
	attr_str(a++, "scsi_product_id", c->inq + 16, 16);
	attr_str(a++, "scsi_product_rev", c->inq + 32, 4);
	attr_str(a++, "identifier", c->inq + 8, 28);	/* all three */
	udi_snprintf(at, sizeof at, "%u.%u", (unsigned)c->target,
		     (unsigned)((c->lun[0] & 0x3F) << 8 | c->lun[1]));
	attr_str(a++, "address_locator", (const udi_ubit8_t *)at, udi_strlen(at));
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = id;
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (!rd->scanned || rd->enum_pos >= rd->n_children) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		describe(rd, cb, rd->enum_pos++);
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_SCSI);
		return;
	case UDI_ENUMERATE_NEW:
		if (rd->enum_new != NULL || rd->unbind != NULL)
			break;
		rd->enum_new = cb;	/* no hot plug: till the unbind */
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
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->bus_gcb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->unbind = cb;
	go(rd);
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
