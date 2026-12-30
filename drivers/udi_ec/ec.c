/*
 * drivers/udi_ec/ec.c -- ACPI Embedded Controller transport (UDI 1.01).
 *
 * A udi_bridge child (the EC's ports come from the bus, see below) and the
 * udi_x_ec provider (meta/ec/udi_x_ec.h) for one client: an AML
 * interpreter's EC OperationRegion handler, a board layer, or a
 * test mapper.  The protocol is ACPI 6.x chapter 12 ("ACPI Embedded
 * Controller Interface Specification"); EC_DESIGN.md explains the design
 * and, above all, the ownership rules.
 *
 * Register sets (mapped by the environment as a legacy device):
 *   EC_RS_DATA  (BAR 0)  EC_DATA, 1 byte   (ECDT/_CRS; 0x62 on the 901)
 *   EC_RS_SC    (BAR 1)  EC_SC,   1 byte   (command/status; 0x66)
 *   EC_RS_PM1   (BAR 2)  PM1a_CNT, 2 bytes (FADT; 0x804 on the 901), read
 *                        only: SCI_EN (bit 0) says who owns the EC.
 *
 * Ownership.  While SCI_EN = 0 (ACPI legacy mode) the firmware's SMM
 * handler drives the EC (and through it the fan).  This driver then
 * touches neither EC port: every request fails
 * UDI_X_EC_STAT_FIRMWARE_OWNS, the periodic check reads PM1a_CNT only,
 * and no interrupt is attached.  A client may set
 * UDI_X_EC_POL_FORCE_READ, and then RD_EC alone is allowed: never WR_EC,
 * burst or QR_EC (which would steal the firmware's events), and a command
 * is written only when the EC looks idle (IBF = OBF = 0).  That still
 * races the SMM handler between its bytes: see EC_DESIGN.md.  SCI_EN is
 * read before every byte, so a switch either way takes effect at once.
 * The driver never writes PM1a_CNT or SMI_CMD: switching to ACPI mode is
 * an OS decision (EC_DESIGN.md "switching owners").
 *
 * Policy.  At bind everything is off: reads while the OS owns the EC are
 * the only thing allowed.  UDI_X_EC_POL_WRITE allows WR_EC (OS owner
 * only); UDI_X_EC_POL_EVENTS allows QR_EC; UDI_X_EC_POL_RAW the raw
 * command op; UDI_X_EC_POL_BURST lets a client's burst flag through
 * (burst is off by default, REVIEW_SMALL E5).  Built with -DEC_READ_ONLY,
 * WR_EC and raw commands are not compiled in at all and POL_WRITE /
 * POL_RAW are never granted.
 *
 * The Global Lock (REVIEW_SMALL E1).  A client that found _GLK = 1 says
 * so at bind.  This driver has no lock service from its parent yet, so it
 * then answers UDI_X_EC_GLK_CLIENT: it never runs QR_EC on its own;
 * SCI_EVT becomes an event_ind of kind SCI_EVT and the client runs the
 * query (io op QUERY) while it holds the lock.  With _GLK = 0 it queries
 * on its own as before.
 *
 * Power: SUSPEND finishes the job in flight and holds everything (no
 * polling, no queries); RESUME re-reads SCI_EN and sends an OWNER event
 * flagged STATE_LOST.  The instance asks to suspend late and resume
 * early (UDI_X_INST_SUSPEND_LATE): the firmware writes EC flags on the
 * way down and up.
 *
 * Engine.  One job at a time: a client io_req (optionally bracketed by
 * BE_EC/BD_EC), an event query (QR_EC), or the periodic poll (PM1a_CNT,
 * and the status register for SCI_EVT).  A job is a run of byte
 * programs; each program is a list of steps; each step is one short
 * udi_pio_trans.  A wait step (IBF clear, OBF set) spins at most
 * EC_SPIN status reads, EC_SPIN_US apart, inside its trans; if the EC is
 * not ready it is retried from a timer every EC_RETRY_MS until
 * EC_TIMEOUT_MS, so the region never blocks for long.  With the EC's
 * SCI attached (GPE; only when the OS owns the EC at bind), an interrupt
 * cuts the retry wait short.
 *
 * The status register has no side effects (ACPI 12.2.1), so it is the
 * only register the interrupt preprocessing reads.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#define UDI_VERSION 0x101
#define UDI_PHYSIO_VERSION 0x101
#define UDI_PCI_VERSION 0x101
#ifndef UDI_X_EC_VERSION
#define UDI_X_EC_VERSION 0x091
#endif

#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_ec.h>

#define EC_META_BUS		1	/* udi_bridge: parent */
#define EC_META_EC		2	/* udi_x_ec: child (we provide) */

#define EC_OPS_BUS		1
#define EC_OPS_EC		2
#define EC_OPS_IRQ		3

#define EC_CB_BUS_BIND		1
#define EC_CB_INTR		2
#define EC_CB_INTR_EVENT	3
#define EC_CB_INTR_DETACH	4
#define EC_CB_EVENT		5
#define EC_CB_GCB		6

#define EC_RS_DATA		UDI_PCI_BAR_0
#define EC_RS_SC		UDI_PCI_BAR_1
#define EC_RS_PM1		UDI_PCI_BAR_2

/* ACPI 12.2.1: EC_SC read */
#define EC_OBF			0x01
#define EC_IBF			0x02
#define EC_CMD			0x08
#define EC_BURST		0x10
#define EC_SCI_EVT		0x20
#define EC_ABSENT		0xFF	/* every bit, IBF and OBF together, and
					   reserved bit 7: a floating bus (no
					   EC decodes 0x66), never an EC */
#define EC_SMI_EVT		0x40

/* ACPI 12.3: EC_SC write */
#define RD_EC			0x80
#define WR_EC			0x81
#define BE_EC			0x82
#define BD_EC			0x83
#define QR_EC			0x84
#define BURST_ACK		0x90

/* PM1_CNT (ACPI 4.8.x, fixed hardware) */
#define PM1_SCI_EN		0x0001

/* tunables */
#ifndef EC_SPIN
#define EC_SPIN			16	/* status reads per wait trans */
#endif
#ifndef EC_SPIN_US
#define EC_SPIN_US		5	/* between them */
#endif
#ifndef EC_RETRY_MS
#define EC_RETRY_MS		1
#endif
#ifndef EC_TIMEOUT_MS
#define EC_TIMEOUT_MS		500	/* per wait step: counted in
					   EC_RETRY_MS timer periods, so at
					   least this long (on the host mock,
					   about twice: timers round up) */
#endif
#ifndef EC_TICK_MS
#define EC_TICK_MS		100	/* owner and SCI_EVT poll */
#endif
#define EC_IOQ			16	/* queued io_reqs */
#define EC_N_EV			4	/* event cbs we own */
#define EC_N_INTR_EV		2	/* interrupt event cbs */
#define EC_N_ATTR		2	/* child enumeration attributes */

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- PIO -------------------------------------------------------------- */

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6

#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B2, (rs) }
#define LDM8(ra, rd)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (ra), B1, (rd) }
#define IN8(r, off)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B1, (off) }
#define OUT8(r, off)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B1, (off) }
#define AND(r, v)	{ UDI_PIO_AND_IMM + (r), B2, (v) }
#define OR(r, v)	{ UDI_PIO_OR_IMM + (r), B2, (v) }
#define DEC(r)		{ UDI_PIO_ADD_IMM + (r), B2, 0xFFFF }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B2, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B2, UDI_PIO_Z }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define END(r)		{ UDI_PIO_END, B2, (r) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }

/* trans results: the status byte (or data byte) and "condition met" */
#define TR_OK		0x100

/* start labels */
#define SC_CMD		1	/* wait (status & mem[1]) == 0, out mem[0] */
#define SC_WIBF		2	/* wait IBF == 0 */
#define SC_WOBF		3	/* wait OBF == 1 */
#define SC_STATUS	4	/* read status once */
#define DATA_OUT	1	/* out mem[0] */
#define DATA_IN		2	/* in the data byte */
#define PM1_READ	1	/* in PM1a_CNT */

/*
 * EC_SC.  Each wait label reads the status up to EC_SPIN times and ends
 * with the last status read, plus TR_OK if the condition was met (the
 * register R0 holds the status, R5 the spin counter, R6 the mem offset).
 */
static udi_pio_trans_t sc_list[] = {
	ENDI(0),
	LABEL(SC_CMD),
	IMM(R5, EC_SPIN),
	LABEL(10),
	IMM(R0, 0), IN8(R0, 0),
	IMM(R6, 1), LDM8(R6, R2),		/* R2 = mem[1]: busy mask */
	{ UDI_PIO_AND + R2, B2, R0 },
	SKIPNZ(R2), BR(11),
	DELAY(EC_SPIN_US), DEC(R5), SKIPZ(R5), BR(10),
	END(R0),
	LABEL(11),
	IMM(R6, 0), IMM(R2, 0), LDM8(R6, R2),
	OUT8(R2, 0),
	OR(R0, TR_OK), END(R0),

	LABEL(SC_WIBF),
	IMM(R5, EC_SPIN),
	LABEL(20),
	IMM(R0, 0), IN8(R0, 0),
	MOV(R1, R0), AND(R1, EC_IBF),
	SKIPNZ(R1), BR(21),
	DELAY(EC_SPIN_US), DEC(R5), SKIPZ(R5), BR(20),
	END(R0),
	LABEL(21),
	OR(R0, TR_OK), END(R0),

	LABEL(SC_WOBF),
	IMM(R5, EC_SPIN),
	LABEL(30),
	IMM(R0, 0), IN8(R0, 0),
	MOV(R1, R0), AND(R1, EC_OBF),
	SKIPZ(R1), BR(31),
	DELAY(EC_SPIN_US), DEC(R5), SKIPZ(R5), BR(30),
	END(R0),
	LABEL(31),
	OR(R0, TR_OK), END(R0),

	LABEL(SC_STATUS),
	IMM(R0, 0), IN8(R0, 0),
	OR(R0, TR_OK), END(R0)
};

/* EC_DATA */
static udi_pio_trans_t data_list[] = {
	ENDI(0),
	LABEL(DATA_OUT),
	IMM(R6, 0), IMM(R2, 0), LDM8(R6, R2),
	OUT8(R2, 0),
	ENDI(TR_OK),
	LABEL(DATA_IN),
	IMM(R0, 0), IN8(R0, 0),
	OR(R0, TR_OK), END(R0)
};

/* PM1a_CNT: read only, ever */
static udi_pio_trans_t pm1_list[] = {
	ENDI(0),
	LABEL(PM1_READ),
	IMM(R0, 0), { UDI_PIO_IN + UDI_PIO_DIRECT + R0, B2, 0 },
	END(R0)
};

/*
 * Interrupt preprocessing on EC_SC (the EC's SCI, a GPE).  Label 0 arms
 * and touches nothing.  Labels 1-3 read the status register (no side
 * effects) and claim when OBF or SCI_EVT is set; the status is the
 * intr_result.  An "IBF went clear" SCI goes unclaimed: the engine's
 * retry timer covers it.
 */
static udi_pio_trans_t isr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IMM(R0, 0), IN8(R0, 0),
	MOV(R1, R0), AND(R1, EC_OBF | EC_SCI_EVT),
	SKIPNZ(R1), BR(9),
	END(R0),
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

/* ---- byte programs ------------------------------------------------------ */

enum {
	S_END,
	S_PM1,		/* read SCI_EN; stop the job if not allowed */
	S_FLUSH,	/* OS owner: read status; OBF set -> S_DISCARD */
	S_DISCARD,	/* read a stale data byte (only after S_FLUSH) */
	S_CMD,		/* command byte when idle */
	S_WIBF,		/* wait IBF clear */
	S_WOBF,		/* wait OBF set */
	S_OUT_ADDR,
	S_OUT_VAL,
	S_IN,		/* data byte -> the program's result */
	S_STEV		/* status: SCI_EVT? */
};

static const udi_ubit8_t prog_rd[] = {
	S_PM1, S_FLUSH, S_DISCARD, S_CMD, S_WIBF, S_OUT_ADDR, S_WOBF, S_IN,
	S_END
};
#ifndef EC_READ_ONLY
static const udi_ubit8_t prog_wr[] = {
	S_PM1, S_FLUSH, S_DISCARD, S_CMD, S_WIBF, S_OUT_ADDR, S_WIBF,
	S_OUT_VAL, S_WIBF, S_END
};
#endif
static const udi_ubit8_t prog_be[] = {
	S_PM1, S_FLUSH, S_DISCARD, S_CMD, S_WOBF, S_IN, S_END
};
/* no S_PM1: leaving burst must happen whoever owns the EC now */
static const udi_ubit8_t prog_bd[] = { S_CMD, S_WIBF, S_END };
static const udi_ubit8_t prog_qr[] = {
	S_PM1, S_FLUSH, S_DISCARD, S_CMD, S_WOBF, S_IN, S_END
};
static const udi_ubit8_t prog_poll[] = { S_PM1, S_STEV, S_END };
#ifndef EC_READ_ONLY
/* raw command (REVIEW_SMALL E2): the command, then a program per data
 * byte written (IBF handshake) and per byte read back (OBF) */
static const udi_ubit8_t prog_cmd[] = {
	S_PM1, S_FLUSH, S_DISCARD, S_CMD, S_WIBF, S_END
};
static const udi_ubit8_t prog_cw[] = { S_OUT_VAL, S_WIBF, S_END };
static const udi_ubit8_t prog_cr[] = { S_WOBF, S_IN, S_END };
#endif

/* ---- state ------------------------------------------------------------ */

struct ec_rdata;

/* child-bind channel context: starts like udi_child_chan_context_t */
typedef struct {
	struct ec_rdata	*rd;
	udi_ubit32_t	child_ID;
} ec_chan_t;

enum { J_NONE, J_IO, J_QUERY, J_POLL };
/* where an io job is */
enum { IO_START, IO_BURST_ON, IO_BYTES, IO_BURST_OFF, IO_QUERY, IO_CMD,
       IO_CMD_W, IO_CMD_R, IO_ACK };
enum { C_NONE, C_BOUND, C_UNBINDING };
enum { T_RUN, T_DRAIN, T_DETACH, T_UNBIND, T_DONE };

typedef struct ec_rdata {
	udi_init_context_t init_context;

	/* parent (udi_bridge) */
	udi_cb_t	*bound_cb;	/* parent channel event (BOUND) */
	udi_bus_bind_cb_t *bus_bind;
	udi_cb_t	*eng_gcb;	/* trans + retry timer */
	udi_cb_t	*tick_gcb;	/* repeating poll timer */
	udi_ubit8_t	*mem;		/* [0] byte out, [1] busy mask */
	udi_pio_handle_t data, sc, pm1, isr;
	int		init_i;
	udi_boolean_t	bound;		/* parent bind complete */
	udi_channel_t	intr_chan;
	udi_boolean_t	intr_attached;
	udi_boolean_t	intr_closed;	/* bridge closed its end */
	int		n_intr_ev;
	udi_boolean_t	tick_on;

	/* ownership and policy */
	udi_ubit8_t	owner;		/* UDI_X_EC_OWNER_* */
	udi_ubit8_t	policy;		/* UDI_X_EC_POL_* granted */
	udi_boolean_t	glk_client;	/* _GLK = 1: the client queries */
	udi_boolean_t	sci_evt_sent;	/* an SCI_EVT event is out */
	udi_boolean_t	sci_evt_pending; /* ... waiting for an event cb */
	udi_ubit8_t	burst_min;	/* the client's _DSM value */
	udi_ubit8_t	cmd_r;		/* CMD: bytes read back so far */

	/* power */
	udi_boolean_t	suspended;
	udi_mgmt_cb_t	*suspend_mgmt;	/* acked once the engine is idle */
	udi_boolean_t	state_lost;	/* next event carries STATE_LOST */

	/* engine */
	int		job;		/* J_* */
	int		io_phase;	/* IO_* */
	const udi_ubit8_t *prog;
	int		pc;
	udi_ubit8_t	cmd;		/* command byte of the program */
	udi_ubit8_t	mask;		/* S_CMD busy mask */
	udi_ubit8_t	val;		/* S_IN result */
	udi_boolean_t	forced;		/* this program runs forced */
	udi_boolean_t	discard;	/* S_FLUSH saw OBF */
	udi_boolean_t	in_burst;
	udi_boolean_t	trans_busy;
	udi_boolean_t	timer_busy;
	udi_ubit32_t	waited_ms;
	udi_status_t	job_status;
	udi_x_ec_io_cb_t *cur;		/* the io being served */
	udi_x_ec_io_cb_t *ioq[EC_IOQ];
	int		q_head, q_len;
	udi_boolean_t	want_query;
	udi_boolean_t	want_poll;
	udi_ubit8_t	last_status;
	udi_boolean_t	absent;		/* EC_SC reads EC_ABSENT */

	/* the child */
	int		child;		/* C_* */
	udi_channel_t	child_chan;
	udi_x_ec_bind_cb_t *child_bind;
	udi_x_ec_bind_cb_t *child_unbind;
	udi_x_ec_event_cb_t *ev_free[EC_N_EV];
	int		n_ev, n_ev_free;
	udi_boolean_t	owner_ev_pending;
	udi_boolean_t	ev_dropped;

	/* counters (debug output only) */
	udi_ubit32_t	n_refused, n_timeouts, n_flushed, n_events;

	/* management */
	udi_mgmt_cb_t	*unbind_mgmt;
	int		teardown;	/* T_* */
	udi_enumerate_cb_t *enum_new;
	int		enum_pos;
} ec_rdata_t;

static void eng_kick(ec_rdata_t *rd);
static void eng_step(ec_rdata_t *rd);
static void teardown_step(ec_rdata_t *rd);
static void child_unbind_try(ec_rdata_t *rd);
static void ev_send_owner(ec_rdata_t *rd);

static udi_ubit8_t
caps(ec_rdata_t *rd)
{
	udi_ubit8_t c = UDI_X_EC_CAP_BURST | UDI_X_EC_CAP_EVENTS;

	if (rd->intr_attached)
		c |= UDI_X_EC_CAP_INTR;
#ifndef EC_READ_ONLY
	c |= UDI_X_EC_CAP_WRITE | UDI_X_EC_CAP_RAW;
#endif
	return c;
}

static const char *
owner_name(udi_ubit8_t o)
{
	return o == UDI_X_EC_OWNER_OS ? "OS (SCI_EN=1)" :
	       "firmware (SCI_EN=0)";
}

/* ---- events to the client ---------------------------------------------- */

static udi_x_ec_event_cb_t *
ev_take(ec_rdata_t *rd)
{
	if (rd->child != C_BOUND || rd->n_ev_free == 0)
		return NULL;
	return rd->ev_free[--rd->n_ev_free];
}

static void
ev_send(ec_rdata_t *rd, udi_x_ec_event_cb_t *e, udi_ubit8_t kind,
	udi_ubit8_t q)
{
	e->kind = kind;
	e->query = q;
	e->owner = rd->owner;
	e->flags = (udi_ubit8_t)((rd->ev_dropped ? UDI_X_EC_EV_DROPPED : 0) |
		(rd->state_lost ? UDI_X_EC_EV_STATE_LOST : 0));
	e->when.sec = e->when.nsec = 0;		/* no env clock yet */
	rd->ev_dropped = FALSE;
	rd->state_lost = FALSE;
	udi_x_ec_event_ind(e);
}

static void
ev_send_owner(ec_rdata_t *rd)
{
	udi_x_ec_event_cb_t *e;

	if (rd->child != C_BOUND)
		return;
	e = ev_take(rd);
	if (e == NULL) {
		if (rd->owner_ev_pending)
			rd->ev_dropped = TRUE;	/* an older change lost */
		rd->owner_ev_pending = TRUE;
		return;
	}
	rd->owner_ev_pending = FALSE;
	ev_send(rd, e, UDI_X_EC_EV_OWNER, 0);
}

static void
owner_set(ec_rdata_t *rd, udi_ubit8_t o)
{
	if (o == rd->owner)
		return;
	udi_debug_printf("udi_ec: owner now %s\n", owner_name(o));
	rd->owner = o;
	if (o != UDI_X_EC_OWNER_OS)
		rd->want_query = FALSE;	/* the firmware's, not ours */
	ev_send_owner(rd);
}

/* events are wanted and the EC is ours */
static udi_boolean_t
can_notice(ec_rdata_t *rd)
{
	return rd->owner == UDI_X_EC_OWNER_OS &&
	       (rd->policy & UDI_X_EC_POL_EVENTS) && rd->child == C_BOUND &&
	       rd->teardown == T_RUN && !rd->suspended;
}

/* ... and we run QR_EC ourselves (no Global Lock to respect) */
static udi_boolean_t
can_query(ec_rdata_t *rd)
{
	return can_notice(rd) && !rd->glk_client;
}

/* GLK_CLIENT: tell the client SCI_EVT is up, once per episode */
static void
sci_evt_notify(ec_rdata_t *rd)
{
	udi_x_ec_event_cb_t *e;

	if (rd->sci_evt_sent)
		return;
	e = ev_take(rd);
	if (e == NULL) {
		rd->sci_evt_pending = TRUE;
		return;
	}
	rd->sci_evt_pending = FALSE;
	rd->sci_evt_sent = TRUE;
	rd->n_events++;
	ev_send(rd, e, UDI_X_EC_EV_SCI_EVT, 0);
}

/* any status byte seen while we own the EC may carry SCI_EVT */
static void
saw_status(ec_rdata_t *rd, udi_ubit8_t st)
{
	rd->last_status = st;
	/*
	 * No EC answers (QEMU has none; or a dead or wedged one): not an
	 * SCI_EVT.  Said once; every command then fails at once with
	 * HW_PROBLEM, and the 100 ms poll keeps reading the status, so an
	 * EC that comes back is noticed.
	 */
	if (st == EC_ABSENT) {
		if (!rd->absent)
			udi_debug_printf("udi_ec: EC_SC reads 0xff: no EC "
					 "present; no queries, commands fail "
					 "until it answers\n");
		rd->absent = TRUE;
		rd->want_query = FALSE;
		return;
	}
	if (rd->absent) {
		udi_debug_printf("udi_ec: EC answers again (status "
				 "0x%02x)\n", (int)st);
		rd->absent = FALSE;
	}
	if (!(st & EC_SCI_EVT) || !can_notice(rd))
		return;
	if (rd->glk_client)
		sci_evt_notify(rd);
	else
		rd->want_query = TRUE;
}

/* ---- the engine ------------------------------------------------------ */

static void
prog_start(ec_rdata_t *rd, const udi_ubit8_t *prog, udi_ubit8_t cmd)
{
	rd->prog = prog;
	rd->pc = 0;
	rd->cmd = cmd;
	rd->discard = FALSE;
	rd->waited_ms = 0;
	eng_step(rd);
}

static void
io_ack(ec_rdata_t *rd, udi_x_ec_io_cb_t *cb, udi_status_t st)
{
	cb->owner = rd->owner;
	if (st != UDI_OK && st != UDI_X_EC_STAT_FIRMWARE_OWNS &&
	    st != UDI_X_EC_STAT_POLICY && !rd->absent)
		udi_debug_printf("udi_ec: %s 0x%02x+%d: status %d after %d "
				 "bytes\n", cb->op == UDI_X_EC_READ ? "read" :
				 "write", (int)cb->addr, (int)cb->count,
				 (int)st, (int)cb->done);
	udi_x_ec_io_ack(cb, st);
}

/* next byte program of the current io job, or its ack */
static void
io_next(ec_rdata_t *rd)
{
	udi_x_ec_io_cb_t *cb = rd->cur;

	for (;;) {
		switch (rd->io_phase) {
		case IO_START:
			if (cb->op == UDI_X_EC_QUERY) {
				rd->io_phase = IO_QUERY;
				continue;
			}
			if (cb->op == UDI_X_EC_CMD) {
				rd->io_phase = IO_CMD;
				continue;
			}
			/* burst only when the policy lets it through and
			   the run is as long as the EC's minimum */
			rd->io_phase = ((cb->flags & UDI_X_EC_IO_BURST) &&
					(rd->policy & UDI_X_EC_POL_BURST) &&
					cb->count >= rd->burst_min) ?
				       IO_BURST_ON : IO_BYTES;
			continue;
		case IO_QUERY:
			rd->io_phase = IO_ACK;
			prog_start(rd, prog_qr, QR_EC);
			return;
#ifndef EC_READ_ONLY
		case IO_CMD:
			rd->io_phase = IO_CMD_W;
			rd->cmd_r = 0;
			prog_start(rd, prog_cmd, cb->cmd);
			return;
		case IO_CMD_W:
			if (rd->job_status == UDI_OK && cb->done < cb->count) {
				prog_start(rd, prog_cw, cb->cmd);
				return;
			}
			rd->io_phase = IO_CMD_R;
			continue;
		case IO_CMD_R:
			if (rd->job_status == UDI_OK && rd->cmd_r < cb->rcount) {
				prog_start(rd, prog_cr, cb->cmd);
				return;
			}
			rd->io_phase = IO_ACK;
			continue;
#endif
		case IO_BURST_ON:
			rd->io_phase = IO_BYTES;
			prog_start(rd, prog_be, BE_EC);
			return;
		case IO_BYTES:
			if (rd->job_status == UDI_OK && cb->done < cb->count) {
#ifndef EC_READ_ONLY
				if (cb->op == UDI_X_EC_WRITE) {
					prog_start(rd, prog_wr, WR_EC);
					return;
				}
#endif
				prog_start(rd, prog_rd, RD_EC);
				return;
			}
			rd->io_phase = IO_BURST_OFF;
			continue;
		case IO_BURST_OFF:
			rd->io_phase = IO_ACK;
			if (rd->in_burst) {
				prog_start(rd, prog_bd, BD_EC);
				return;
			}
			continue;
		default:
			rd->cur = NULL;
			rd->job = J_NONE;
			io_ack(rd, cb, rd->job_status);
			if (rd->child == C_UNBINDING) {
				child_unbind_try(rd);
				if (rd->job != J_NONE)
					return;
			}
			eng_kick(rd);
			return;
		}
	}
}

/* a byte program finished (st: UDI_OK or why it stopped) */
static void
prog_done(ec_rdata_t *rd, udi_status_t st)
{
	udi_x_ec_io_cb_t *cb = rd->cur;
	const udi_ubit8_t *p = rd->prog;

	rd->prog = NULL;
	switch (rd->job) {
	case J_IO:
		if (p == prog_qr) {
			/* the client's query (GLK_CLIENT) */
			if (st == UDI_OK) {
				cb->data[0] = rd->val;
				cb->done = 1;
			}
			rd->sci_evt_sent = FALSE;
#ifndef EC_READ_ONLY
		} else if (p == prog_cmd) {
			/* the command byte is in */
		} else if (p == prog_cw) {
			if (st == UDI_OK)
				cb->done++;
		} else if (p == prog_cr) {
			if (st == UDI_OK) {
				cb->data[rd->cmd_r++] = rd->val;
				cb->done++;
			}
#endif
		} else if (p == prog_bd) {
			rd->in_burst = FALSE;	/* whatever the outcome */
		} else if (p == prog_be) {
			if (st == UDI_OK && rd->val != BURST_ACK) {
				udi_debug_printf("udi_ec: BE_EC answered "
						 "0x%02x\n", (int)rd->val);
				st = UDI_STAT_HW_PROBLEM;
			}
			/* even a bad answer may have started a burst */
			if (st == UDI_OK || st == UDI_STAT_HW_PROBLEM)
				rd->in_burst = TRUE;
		} else if (st == UDI_OK) {
			if (cb->op == UDI_X_EC_READ)
				cb->data[cb->done] = rd->val;
			cb->done++;
		}
		if (st != UDI_OK && rd->job_status == UDI_OK)
			rd->job_status = st;
		io_next(rd);
		return;
	case J_QUERY:
		rd->job = J_NONE;
		if (st == UDI_OK && rd->val != 0) {
			udi_x_ec_event_cb_t *e = ev_take(rd);

			rd->n_events++;
			if (e != NULL)
				ev_send(rd, e, UDI_X_EC_EV_QUERY, rd->val);
			else
				rd->ev_dropped = TRUE;	/* cannot happen:
							   a cb was free */
			rd->want_query = can_query(rd);	/* drain */
		}
		eng_kick(rd);
		return;
	case J_POLL:
	default:
		rd->job = J_NONE;
		if (rd->state_lost && !rd->owner_ev_pending)
			ev_send_owner(rd);	/* the first poll after RESUME */
		eng_kick(rd);
		return;
	}
}

/* may this program go on with the owner just read? */
static udi_status_t
allowed(ec_rdata_t *rd)
{
	rd->forced = FALSE;
	if (rd->teardown != T_RUN && rd->job != J_IO)
		return UDI_STAT_TERMINATED;
	if (rd->owner == UDI_X_EC_OWNER_OS) {
		if (rd->job == J_QUERY && !can_query(rd))
			return UDI_X_EC_STAT_POLICY;
		if (rd->job == J_IO && rd->prog == prog_qr &&
		    !(rd->policy & UDI_X_EC_POL_EVENTS))
			return UDI_X_EC_STAT_POLICY;
#ifndef EC_READ_ONLY
		if (rd->job == J_IO && rd->prog == prog_cmd &&
		    !(rd->policy & UDI_X_EC_POL_RAW))
			return UDI_X_EC_STAT_POLICY;
#endif
		return UDI_OK;
	}
	/* firmware owns the EC: a plain forced read, or nothing */
	if (rd->job == J_IO && rd->prog == prog_rd &&
	    (rd->policy & UDI_X_EC_POL_FORCE_READ) && !rd->in_burst) {
		rd->forced = TRUE;
		return UDI_OK;
	}
	return UDI_X_EC_STAT_FIRMWARE_OWNS;
}

static void eng_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			   udi_ubit16_t result);

static void
trans(ec_rdata_t *rd, udi_pio_handle_t h, udi_index_t label)
{
	rd->trans_busy = TRUE;
	udi_pio_trans(eng_trans_done, rd->eng_gcb, h, label, NULL, rd->mem);
}

/* issue the trans of the current step */
static void
eng_step(ec_rdata_t *rd)
{
	udi_x_ec_io_cb_t *cb = rd->cur;

	for (;;) {
		switch (rd->prog[rd->pc]) {
		case S_END:
			prog_done(rd, UDI_OK);
			return;
		case S_PM1:
			trans(rd, rd->pm1, PM1_READ);
			return;
		case S_FLUSH:
			if (rd->forced) {	/* never steal the SMM's byte */
				rd->pc++;
				continue;
			}
			trans(rd, rd->sc, SC_STATUS);
			return;
		case S_DISCARD:
			if (!rd->discard) {
				rd->pc++;
				continue;
			}
			trans(rd, rd->data, DATA_IN);
			return;
		case S_CMD:
			rd->mem[0] = rd->cmd;
			rd->mem[1] = (udi_ubit8_t)(rd->forced ?
						   EC_IBF | EC_OBF : EC_IBF);
			trans(rd, rd->sc, SC_CMD);
			return;
		case S_WIBF:
			trans(rd, rd->sc, SC_WIBF);
			return;
		case S_WOBF:
			trans(rd, rd->sc, SC_WOBF);
			return;
		case S_OUT_ADDR:
			rd->mem[0] = (udi_ubit8_t)(cb->addr + cb->done);
			trans(rd, rd->data, DATA_OUT);
			return;
		case S_OUT_VAL:
			rd->mem[0] = cb->data[cb->done];
			trans(rd, rd->data, DATA_OUT);
			return;
		case S_IN:
			trans(rd, rd->data, DATA_IN);
			return;
		case S_STEV:
			if (!can_notice(rd) || rd->want_query ||
			    (rd->glk_client && rd->sci_evt_sent)) {
				rd->pc++;
				continue;
			}
			trans(rd, rd->sc, SC_STATUS);
			return;
		default:
			prog_done(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
	}
}

static void
eng_retry(udi_cb_t *gcb)
{
	ec_rdata_t *rd = gcb->context;

	rd->timer_busy = FALSE;
	eng_step(rd);
}

/* a wait step's condition is not met yet */
static void
eng_wait(ec_rdata_t *rd)
{
	udi_time_t t;

	if (rd->waited_ms >= EC_TIMEOUT_MS) {
		rd->n_timeouts++;
		udi_debug_printf("udi_ec: timeout, step %d of cmd 0x%02x, "
				 "status 0x%02x\n", (int)rd->pc,
				 (int)rd->cmd, (int)rd->last_status);
		prog_done(rd, UDI_STAT_TIMEOUT);
		return;
	}
	rd->waited_ms += EC_RETRY_MS;
	t.seconds = 0;
	t.nanoseconds = EC_RETRY_MS * 1000000UL;
	rd->timer_busy = TRUE;
	udi_timer_start(eng_retry, rd->eng_gcb, t);
}

static void
eng_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	       udi_ubit16_t result)
{
	ec_rdata_t *rd = gcb->context;
	udi_ubit8_t step = rd->prog[rd->pc];
	udi_status_t why;

	(void)buf;
	rd->trans_busy = FALSE;
	if (st != UDI_OK) {
		prog_done(rd, st);
		return;
	}
	switch (step) {
	case S_PM1:
		owner_set(rd, (result & PM1_SCI_EN) ? UDI_X_EC_OWNER_OS :
			  UDI_X_EC_OWNER_FIRMWARE);
		why = allowed(rd);
		if (why != UDI_OK) {
			if (rd->job == J_IO)
				rd->n_refused++;
			prog_done(rd, why);
			return;
		}
		break;
	case S_FLUSH:
		saw_status(rd, (udi_ubit8_t)result);
		rd->discard = (result & EC_OBF) != 0;
		break;
	case S_DISCARD:
		rd->n_flushed++;
		break;
	case S_CMD:
	case S_WIBF:
	case S_WOBF:
		if (!rd->forced)
			saw_status(rd, (udi_ubit8_t)result);
		else
			rd->last_status = (udi_ubit8_t)result;
		if ((udi_ubit8_t)result == EC_ABSENT) {
			/* nothing to wait for (saw_status said so once) */
			rd->absent = TRUE;
			prog_done(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		if (!(result & TR_OK)) {
			eng_wait(rd);
			return;
		}
		rd->waited_ms = 0;
		break;
	case S_IN:
		rd->val = (udi_ubit8_t)result;
		break;
	case S_STEV:
		saw_status(rd, (udi_ubit8_t)result);
		break;
	default:
		break;
	}
	rd->pc++;
	eng_step(rd);
}

/* start the next job if idle */
static void
eng_kick(ec_rdata_t *rd)
{
	if (rd->job != J_NONE || !rd->bound)
		return;
	if (rd->suspend_mgmt != NULL && !rd->trans_busy && !rd->timer_busy) {
		udi_mgmt_cb_t *m = rd->suspend_mgmt;

		rd->suspend_mgmt = NULL;
		udi_devmgmt_ack(m, 0, UDI_OK);
	}
	if (rd->suspended)
		return;
	if (rd->want_query && !can_query(rd))
		rd->want_query = FALSE;
	if (rd->want_query && rd->n_ev_free > 0) {
		rd->want_query = FALSE;
		rd->job = J_QUERY;
		prog_start(rd, prog_qr, QR_EC);
		return;
	}
	if (rd->q_len > 0) {
		rd->cur = rd->ioq[rd->q_head];
		rd->q_head = (rd->q_head + 1) % EC_IOQ;
		rd->q_len--;
		rd->job = J_IO;
		rd->io_phase = IO_START;
		rd->job_status = UDI_OK;
		rd->cur->done = 0;
		io_next(rd);
		return;
	}
	if (rd->want_poll && rd->teardown == T_RUN) {
		rd->want_poll = FALSE;
		rd->job = J_POLL;
		prog_start(rd, prog_poll, 0);
		return;
	}
	if (rd->teardown == T_DRAIN)
		teardown_step(rd);
}

static void
ec_tick(void *context, udi_ubit32_t nmissed)
{
	ec_rdata_t *rd = context;

	(void)nmissed;
	rd->want_poll = TRUE;
	eng_kick(rd);
}

/* ---- interrupts (the EC's SCI) ------------------------------------------ */

static void
ec_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	ec_rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t r = cb->intr_result;

	(void)flags;
	if (rd->owner == UDI_X_EC_OWNER_OS) {
		saw_status(rd, (udi_ubit8_t)r);
		if (rd->timer_busy) {	/* the EC moved: do not wait */
			udi_timer_cancel(rd->eng_gcb);
			rd->timer_busy = FALSE;
			eng_step(rd);
		}
	}
	eng_kick(rd);
	udi_intr_event_rdy(cb);
}

static void
ec_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	ec_rdata_t *rd = UDI_GCB(cb)->context;
	udi_channel_t ch = UDI_GCB(cb)->channel;

	if (cb->event == UDI_CHANNEL_CLOSED) {
		udi_channel_event_complete(cb, UDI_OK);
		udi_channel_close(ch);
		rd->intr_chan = UDI_NULL_CHANNEL;
		rd->intr_closed = TRUE;
		if (rd->teardown == T_DETACH)
			teardown_step(rd);
		return;
	}
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- udi_x_ec provider (child channel) ------------------------------------ */

static void
ec_ec_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
ev_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ec_chan_t *ch = gcb->context;
	ec_rdata_t *rd = ch->rd;
	udi_x_ec_bind_cb_t *b = UDI_MCB(gcb, udi_x_ec_bind_cb_t);

	if (new_cb != NULL) {
		new_cb->context = ch;
		rd->ev_free[rd->n_ev_free++] = UDI_MCB(new_cb,
						       udi_x_ec_event_cb_t);
		rd->n_ev++;
	}
	if (rd->n_ev < EC_N_EV) {
		udi_cb_alloc(ev_got, gcb, EC_CB_EVENT, rd->child_chan);
		return;
	}
	rd->child_bind = NULL;
	rd->child = C_BOUND;
	rd->policy = 0;
	rd->owner_ev_pending = FALSE;
	rd->ev_dropped = FALSE;
	rd->state_lost = FALSE;
	rd->glk_client = b->glk != 0;
	rd->sci_evt_sent = rd->sci_evt_pending = FALSE;
	rd->burst_min = b->burst_min;
	b->meta_version = UDI_X_EC_VERSION;
	b->max_req = EC_IOQ;
	b->n_ind = EC_N_EV;
	b->instance_flags = UDI_X_INST_SHARED_HW | UDI_X_INST_SUSPEND_LATE;
	b->caps = caps(rd);
	b->owner = rd->owner;
	b->policy = rd->policy;
	b->max_io = UDI_X_EC_MAX_IO;
	b->glk = rd->glk_client ? UDI_X_EC_GLK_CLIENT : UDI_X_EC_GLK_NONE;
	b->owner_src = UDI_X_EC_OWNER_SRC_SCI_EN;
	b->reserved = 0;
	b->ec_uid = 0;
	udi_debug_printf("udi_ec: client bound; owner %s, read-only%s\n",
			 owner_name(rd->owner), rd->glk_client ?
			 ", _GLK: the client runs queries" : "");
	udi_x_ec_bind_ack(b, UDI_OK);
}

static void
ec_ec_bind_req(udi_x_ec_bind_cb_t *cb)
{
	ec_chan_t *ch = UDI_GCB(cb)->context;
	ec_rdata_t *rd = ch->rd;

	if (cb->meta_version != UDI_X_EC_VERSION) {
		cb->meta_version = UDI_X_EC_VERSION;
		udi_x_ec_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (rd->child != C_NONE || !rd->bound || rd->teardown != T_RUN ||
	    ch->child_ID != 0 || rd->child_bind != NULL) {
		udi_x_ec_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_chan = UDI_GCB(cb)->channel;
	rd->child_bind = cb;
	ev_got(UDI_GCB(cb), NULL);
}

/* the unbind completes once every event cb is back and no io is ours */
static void
child_unbind_try(ec_rdata_t *rd)
{
	udi_x_ec_bind_cb_t *cb = rd->child_unbind;

	if (cb == NULL || rd->n_ev_free < rd->n_ev || rd->q_len > 0 ||
	    rd->cur != NULL)
		return;
	rd->child_unbind = NULL;
	while (rd->n_ev_free > 0)
		udi_cb_free(UDI_GCB(rd->ev_free[--rd->n_ev_free]));
	rd->n_ev = 0;
	rd->child = C_NONE;
	rd->policy = 0;
	rd->want_query = FALSE;
	udi_x_ec_unbind_ack(cb);
	if (rd->teardown != T_RUN)
		teardown_step(rd);
}

static void
fail_queue(ec_rdata_t *rd, udi_status_t st)
{
	while (rd->q_len > 0) {
		udi_x_ec_io_cb_t *cb = rd->ioq[rd->q_head];

		rd->q_head = (rd->q_head + 1) % EC_IOQ;
		rd->q_len--;
		cb->done = 0;
		io_ack(rd, cb, st);
	}
}

static void
ec_ec_unbind_req(udi_x_ec_bind_cb_t *cb)
{
	ec_chan_t *ch = UDI_GCB(cb)->context;
	ec_rdata_t *rd = ch->rd;

	if (rd->child != C_BOUND) {
		udi_x_ec_unbind_ack(cb);
		return;
	}
	rd->child = C_UNBINDING;
	rd->child_unbind = cb;
	rd->policy = 0;
	fail_queue(rd, UDI_STAT_TERMINATED);
	child_unbind_try(rd);	/* else when the current io and the
				   event cbs are back */
}

static void
ec_ec_io_req(udi_x_ec_io_cb_t *cb)
{
	ec_chan_t *ch = UDI_GCB(cb)->context;
	ec_rdata_t *rd = ch->rd;

	cb->done = 0;
	cb->owner = rd->owner;
	if (rd->child != C_BOUND || rd->teardown != T_RUN) {
		udi_x_ec_io_ack(cb, UDI_STAT_TERMINATED);
		return;
	}
	if (cb->op > UDI_X_EC_CMD) {
		udi_x_ec_io_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (cb->op == UDI_X_EC_QUERY) {
		if (!rd->glk_client || rd->owner != UDI_X_EC_OWNER_OS ||
		    !(rd->policy & UDI_X_EC_POL_EVENTS)) {
			rd->n_refused++;
			udi_x_ec_io_ack(cb, rd->owner != UDI_X_EC_OWNER_OS ?
				UDI_X_EC_STAT_FIRMWARE_OWNS :
				UDI_X_EC_STAT_POLICY);
			return;
		}
		cb->count = 1;
		goto queue;
	}
	if (cb->op == UDI_X_EC_CMD) {
		if ((cb->cmd >= RD_EC && cb->cmd <= QR_EC) ||
		    (udi_ubit32_t)cb->count + cb->rcount > UDI_X_EC_MAX_IO ||
		    cb->flags != 0) {
			udi_x_ec_io_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
#ifdef EC_READ_ONLY
		rd->n_refused++;
		udi_x_ec_io_ack(cb, UDI_X_EC_STAT_POLICY);
		return;
#else
		if (rd->owner != UDI_X_EC_OWNER_OS ||
		    !(rd->policy & UDI_X_EC_POL_RAW)) {
			rd->n_refused++;
			udi_x_ec_io_ack(cb, rd->owner != UDI_X_EC_OWNER_OS ?
				UDI_X_EC_STAT_FIRMWARE_OWNS :
				UDI_X_EC_STAT_POLICY);
			return;
		}
		goto queue;
#endif
	}
	if (cb->count == 0 || cb->count > UDI_X_EC_MAX_IO ||
	    (udi_ubit32_t)cb->addr + cb->count > 0x100 ||
	    (cb->flags & ~UDI_X_EC_IO_BURST) != 0) {
		udi_x_ec_io_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	/*
	 * The cheap refusals, before anything is queued.  The owner is
	 * the last one read; S_PM1 checks it again before every byte.
	 */
	if (cb->op == UDI_X_EC_WRITE) {
#ifdef EC_READ_ONLY
		rd->n_refused++;
		udi_x_ec_io_ack(cb, UDI_X_EC_STAT_POLICY);
		return;
#else
		if (rd->owner != UDI_X_EC_OWNER_OS) {
			rd->n_refused++;
			udi_x_ec_io_ack(cb, UDI_X_EC_STAT_FIRMWARE_OWNS);
			return;
		}
		if (!(rd->policy & UDI_X_EC_POL_WRITE)) {
			rd->n_refused++;
			udi_x_ec_io_ack(cb, UDI_X_EC_STAT_POLICY);
			return;
		}
#endif
	}
	if (rd->owner != UDI_X_EC_OWNER_OS &&
	    (!(rd->policy & UDI_X_EC_POL_FORCE_READ) ||
	     (cb->flags & UDI_X_EC_IO_BURST))) {
		rd->n_refused++;
		udi_x_ec_io_ack(cb, UDI_X_EC_STAT_FIRMWARE_OWNS);
		return;
	}
queue:
	if (rd->q_len == EC_IOQ) {
		udi_x_ec_io_ack(cb, UDI_STAT_BUSY);
		return;
	}
	rd->ioq[(rd->q_head + rd->q_len) % EC_IOQ] = cb;
	rd->q_len++;
	eng_kick(rd);
}

static void
ec_ec_policy_req(udi_x_ec_policy_cb_t *cb)
{
	ec_chan_t *ch = UDI_GCB(cb)->context;
	ec_rdata_t *rd = ch->rd;
	udi_ubit8_t want = cb->policy, can;

	can = UDI_X_EC_POL_FORCE_READ | UDI_X_EC_POL_EVENTS |
	      UDI_X_EC_POL_BURST;
#ifndef EC_READ_ONLY
	can |= UDI_X_EC_POL_WRITE | UDI_X_EC_POL_RAW;
#endif
	cb->owner = rd->owner;
	cb->reserved[0] = cb->reserved[1] = 0;
	if (rd->child != C_BOUND || rd->teardown != T_RUN) {
		cb->policy = rd->policy;
		udi_x_ec_policy_ack(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	rd->policy = want & can;
	cb->policy = rd->policy;
	udi_debug_printf("udi_ec: policy%s%s%s%s%s%s (owner %s)\n",
			 rd->policy == 0 ? " read-only" : "",
			 rd->policy & UDI_X_EC_POL_WRITE ? " WRITE" : "",
			 rd->policy & UDI_X_EC_POL_FORCE_READ ?
			 " FORCE_READ" : "",
			 rd->policy & UDI_X_EC_POL_EVENTS ? " EVENTS" : "",
			 rd->policy & UDI_X_EC_POL_RAW ? " RAW" : "",
			 rd->policy & UDI_X_EC_POL_BURST ? " BURST" : "",
			 owner_name(rd->owner));
	udi_x_ec_policy_ack(cb, (want & ~can) ? UDI_STAT_NOT_SUPPORTED :
			    UDI_OK);
	if (can_notice(rd)) {
		rd->want_poll = TRUE;	/* an event may be waiting already */
		eng_kick(rd);
	}
}

static void
ec_ec_event_res(udi_x_ec_event_cb_t *cb)
{
	ec_chan_t *ch = UDI_GCB(cb)->context;
	ec_rdata_t *rd = ch->rd;

	if (rd->n_ev_free < EC_N_EV)
		rd->ev_free[rd->n_ev_free++] = cb;
	else
		udi_cb_free(UDI_GCB(cb));	/* not ours */
	if (rd->child == C_UNBINDING) {
		child_unbind_try(rd);
		return;
	}
	if (rd->owner_ev_pending) {
		ev_send_owner(rd);
		return;
	}
	if (rd->sci_evt_pending && can_notice(rd)) {
		sci_evt_notify(rd);
		return;
	}
	eng_kick(rd);		/* a query may have waited for this cb */
}

/* ---- teardown ----------------------------------------------------------- *
 *
 * UDI_DMGMT_UNBIND: the client is gone (children unbind first).  Stop
 * the poll timer, let the job in progress finish (a burst is always
 * closed with BD_EC), detach the interrupt, unmap, unbind from the
 * bridge, free everything, ack.
 */
static void intr_detach_got(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
teardown_step(ec_rdata_t *rd)
{
	udi_mgmt_cb_t *m;

	switch (rd->teardown) {
	case T_DRAIN:
		if (rd->job != J_NONE || rd->trans_busy || rd->timer_busy ||
		    rd->child != C_NONE)
			return;
		rd->teardown = T_DETACH;
		if (rd->intr_attached) {
			udi_cb_alloc(intr_detach_got, rd->eng_gcb,
				     EC_CB_INTR_DETACH,
				     UDI_GCB(rd->bus_bind)->channel);
			return;
		}
		/* FALLTHROUGH */
	case T_DETACH:
		if (rd->intr_attached || (rd->intr_chan != UDI_NULL_CHANNEL &&
					  !rd->intr_closed))
			return;
		rd->teardown = T_UNBIND;
		udi_pio_unmap(rd->data);
		udi_pio_unmap(rd->sc);
		udi_pio_unmap(rd->pm1);
		if (!UDI_HANDLE_IS_NULL(rd->isr, udi_pio_handle_t))
			udi_pio_unmap(rd->isr);	/* never attached */
		udi_mem_free(rd->mem);
		rd->mem = NULL;
		udi_cb_free(rd->eng_gcb);
		rd->eng_gcb = NULL;
		udi_cb_free(rd->tick_gcb);
		rd->tick_gcb = NULL;
		rd->bound = FALSE;
		udi_bus_unbind_req(rd->bus_bind);
		return;
	case T_UNBIND:
		return;			/* bus_unbind_ack continues */
	case T_DONE:
		if (rd->bus_bind != NULL) {
			udi_cb_free(UDI_GCB(rd->bus_bind));
			rd->bus_bind = NULL;
		}
		udi_debug_printf("udi_ec: unbound (%d refused, %d "
				 "timeouts, %d stale bytes, %d events)\n",
				 (int)rd->n_refused, (int)rd->n_timeouts,
				 (int)rd->n_flushed, (int)rd->n_events);
		m = rd->unbind_mgmt;
		rd->unbind_mgmt = NULL;
		if (m != NULL)
			udi_devmgmt_ack(m, 0, UDI_OK);
		return;
	default:
		return;
	}
}

static void
intr_detach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	(void)gcb;
	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
ec_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	ec_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	teardown_step(rd);
}

static void
ec_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	ec_rdata_t *rd = UDI_GCB(cb)->context;

	rd->teardown = T_DONE;
	teardown_step(rd);
}

/* ---- bind to the bridge ------------------------------------------------ */

static void bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_mem_got(udi_cb_t *gcb, void *mem);
static void bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h);
static void bind_owner_got(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			   udi_ubit16_t result);
static void bind_intr_channel(udi_cb_t *gcb, udi_channel_t ch);
static void bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_finish(ec_rdata_t *rd);

static void
ec_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	ec_rdata_t *rd = UDI_GCB(cb)->context;

	switch (cb->event) {
	case UDI_CHANNEL_BOUND:
		rd->bound_cb = UDI_GCB(cb);
		rd->owner = UDI_X_EC_OWNER_FIRMWARE;	/* until read */
		udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb,
					 udi_bus_bind_cb_t));
		break;
	default:
		udi_channel_event_complete(cb, UDI_OK);
		break;
	}
}

static void
bind_fail(ec_rdata_t *rd, udi_status_t st)
{
	udi_cb_t *b = rd->bound_cb;

	rd->bound_cb = NULL;
	udi_channel_event_complete(UDI_MCB(b, udi_channel_event_cb_t), st);
}

static void
ec_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		udi_ubit8_t endianness, udi_status_t st)
{
	ec_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	udi_dma_constraints_free(constraints);	/* no DMA */
	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	rd->bus_bind = cb;
	rd->init_i = 0;
	udi_cb_alloc(bind_gcb_got, UDI_GCB(cb), EC_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ec_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->eng_gcb == NULL) {
		rd->eng_gcb = new_cb;
		udi_cb_alloc(bind_gcb_got, gcb, EC_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	rd->tick_gcb = new_cb;
	udi_mem_alloc(bind_mem_got, gcb, 4, 0);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	ec_rdata_t *rd = gcb->context;

	rd->mem = mem;
	rd->init_i = 0;
	udi_pio_map(bind_pio_got, gcb, EC_RS_DATA, 0, 1, data_list,
		    NELEM(data_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	ec_rdata_t *rd = gcb->context;

	switch (rd->init_i++) {
	case 0:
		rd->data = h;
		udi_pio_map(bind_pio_got, gcb, EC_RS_SC, 0, 1, sc_list,
			    NELEM(sc_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
		return;
	case 1:
		rd->sc = h;
		udi_pio_map(bind_pio_got, gcb, EC_RS_SC, 0, 1, isr_list,
			    NELEM(isr_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
		return;
	case 2:
		rd->isr = h;
		udi_pio_map(bind_pio_got, gcb, EC_RS_PM1, 0, 2, pm1_list,
			    NELEM(pm1_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
		return;
	default:
		rd->pm1 = h;
		/* who owns the EC?  (PM1a_CNT only: no EC port yet) */
		udi_pio_trans(bind_owner_got, gcb, rd->pm1, PM1_READ, NULL,
			      rd->mem);
		return;
	}
}

static void
bind_owner_got(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	       udi_ubit16_t result)
{
	ec_rdata_t *rd = gcb->context;

	(void)buf;
	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	rd->owner = (result & PM1_SCI_EN) ? UDI_X_EC_OWNER_OS :
		    UDI_X_EC_OWNER_FIRMWARE;
	udi_debug_printf("udi_ec: PM1a_CNT 0x%04x: EC owned by %s\n",
			 (unsigned)result, owner_name(rd->owner));
	if (rd->owner != UDI_X_EC_OWNER_OS) {
		/* no SCI in legacy mode, and no status polls by an ISR */
		bind_finish(rd);
		return;
	}
	udi_channel_spawn(bind_intr_channel, gcb, gcb->channel, 0,
			  EC_OPS_IRQ, rd);
}

static void
bind_intr_channel(udi_cb_t *gcb, udi_channel_t ch)
{
	ec_rdata_t *rd = gcb->context;

	rd->intr_chan = ch;
	udi_cb_alloc(bind_intr_attach, gcb, EC_CB_INTR, gcb->channel);
}

static void
bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ec_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = EC_N_INTR_EV;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
ec_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	ec_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_debug_printf("udi_ec: no interrupt (%d): polled\n",
				 (int)st);
		udi_channel_close(rd->intr_chan);
		rd->intr_chan = UDI_NULL_CHANNEL;
		bind_finish(rd);
		return;
	}
	/* the preprocessing handle is the environment's now (UDI 1.01) */
	rd->isr = UDI_NULL_PIO_HANDLE;
	rd->intr_attached = TRUE;
	rd->n_intr_ev = 0;
	udi_cb_alloc(bind_event_cb, UDI_GCB(rd->bus_bind), EC_CB_INTR_EVENT,
		     rd->intr_chan);
}

static void
bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ec_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_intr_ev < EC_N_INTR_EV) {
		udi_cb_alloc(bind_event_cb, gcb, EC_CB_INTR_EVENT,
			     rd->intr_chan);
		return;
	}
	bind_finish(rd);
}

static void
bind_finish(ec_rdata_t *rd)
{
	udi_time_t t;
	udi_cb_t *b = rd->bound_cb;

	t.seconds = EC_TICK_MS / 1000;
	t.nanoseconds = (EC_TICK_MS % 1000) * 1000000UL;
	rd->tick_on = TRUE;
	udi_timer_start_repeating(ec_tick, rd->tick_gcb, t);
	rd->bound = TRUE;
	rd->bound_cb = NULL;
	udi_debug_printf("udi_ec: bound (%s, read-only)\n",
			 rd->intr_attached ? "SCI attached" : "polled");
	udi_channel_event_complete(UDI_MCB(b, udi_channel_event_cb_t),
				   UDI_OK);
}

/* ---- enumeration: one child, the EC's register space -------------------- */

static void
attrstr(udi_instance_attr_list_t *a, const char *name, const char *v)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, v);
	a->attr_length = (udi_ubit8_t)(udi_strlen(v) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
ec_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	ec_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (rd->enum_pos == 0 && rd->bound && rd->teardown == T_RUN) {
			rd->enum_pos = 1;
			attrstr(a++, "identifier", "PNP0C09");
			attrstr(a++, "address_locator", "0");
			cb->attr_valid_length = (udi_ubit8_t)(a -
							      cb->attr_list);
			cb->child_ID = 0;
			udi_enumerate_ack(cb, UDI_ENUMERATE_OK, EC_OPS_EC);
			return;
		}
		rd->enum_pos = 1;
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:
		/* the one child never changes: park it */
		if (rd->enum_new != NULL) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
			return;
		}
		rd->enum_new = cb;
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

/* ---- management ------------------------------------------------------------ */

static void
ec_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
ec_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	ec_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	switch (op) {
	case UDI_DMGMT_SUSPEND:
		if (!rd->bound || rd->suspended || rd->teardown != T_RUN) {
			udi_devmgmt_ack(cb, 0, UDI_OK);
			return;
		}
		udi_debug_printf("udi_ec: suspend\n");
		rd->suspended = TRUE;
		if (rd->tick_on) {
			udi_timer_cancel(rd->tick_gcb);
			rd->tick_on = FALSE;
		}
		rd->want_poll = FALSE;
		rd->want_query = FALSE;
		rd->suspend_mgmt = cb;
		eng_kick(rd);
		return;
	case UDI_DMGMT_RESUME:
		if (rd->suspended) {
			udi_time_t t;

			udi_debug_printf("udi_ec: resume\n");
			rd->suspended = FALSE;
			/* SCI_EN may be back to 0: read it, tell the client */
			rd->state_lost = rd->child == C_BOUND;
			rd->sci_evt_sent = FALSE;
			t.seconds = EC_TICK_MS / 1000;
			t.nanoseconds = (EC_TICK_MS % 1000) * 1000000UL;
			rd->tick_on = TRUE;
			udi_timer_start_repeating(ec_tick, rd->tick_gcb, t);
			rd->want_poll = TRUE;
		}
		udi_devmgmt_ack(cb, 0, UDI_OK);
		eng_kick(rd);
		return;
	case UDI_DMGMT_UNBIND:
		break;
	default:
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	if (rd->teardown != T_RUN || !rd->bound) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->suspended = FALSE;
	udi_debug_printf("udi_ec: unbind\n");
	if (rd->enum_new != NULL) {
		udi_enumerate_cb_t *e = rd->enum_new;

		rd->enum_new = NULL;
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	}
	rd->unbind_mgmt = cb;
	rd->teardown = T_DRAIN;
	if (rd->tick_on) {
		udi_timer_cancel(rd->tick_gcb);
		rd->tick_on = FALSE;
	}
	rd->want_poll = FALSE;
	rd->want_query = FALSE;
	fail_queue(rd, UDI_STAT_TERMINATED);
	teardown_step(rd);
}

static void
ec_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t ec_mgmt_ops = {
	ec_usage_ind,
	ec_enumerate_req,
	ec_devmgmt_req,
	ec_final_cleanup_req
};

static udi_bus_device_ops_t ec_bus_dev_ops = {
	ec_bus_channel_event_ind,
	ec_bus_bind_ack,
	ec_bus_unbind_ack,
	ec_intr_attach_ack,
	ec_intr_detach_ack
};

static udi_intr_handler_ops_t ec_intr_ops = {
	ec_intr_channel_event_ind,
	ec_intr_event_ind
};

static udi_x_ec_provider_ops_t ec_ec_ops = {
	ec_ec_channel_event_ind,
	ec_ec_bind_req,
	ec_ec_unbind_req,
	ec_ec_io_req,
	ec_ec_policy_req,
	ec_ec_event_res
};

static udi_ubit8_t ec_flags[8] = { 0 };

static udi_primary_init_t ec_primary_init = {
	&ec_mgmt_ops,
	ec_flags,
	0,			/* mgmt scratch */
	EC_N_ATTR,		/* enumeration attr list length */
	sizeof (ec_rdata_t),
	0,			/* child data */
	0			/* per-parent paths */
};

static udi_ops_init_t ec_ops_init_list[] = {
	{ EC_OPS_BUS, EC_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&ec_bus_dev_ops, ec_flags },
	{ EC_OPS_EC, EC_META_EC, UDI_X_EC_PROVIDER_OPS_NUM,
	  sizeof (ec_chan_t), (udi_ops_vector_t *)&ec_ec_ops, ec_flags },
	{ EC_OPS_IRQ, EC_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&ec_intr_ops, ec_flags },
	{ 0 }
};

static udi_cb_init_t ec_cb_init_list[] = {
	{ EC_CB_BUS_BIND, EC_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ EC_CB_INTR, EC_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ EC_CB_INTR_EVENT, EC_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ EC_CB_INTR_DETACH, EC_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,
	  NULL },
	{ EC_CB_EVENT, EC_META_EC, UDI_X_EC_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};

static udi_gcb_init_t ec_gcb_init_list[] = {
	{ EC_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&ec_primary_init,
	NULL,			/* secondary regions */
	ec_ops_init_list,
	ec_cb_init_list,
	ec_gcb_init_list,
	NULL			/* cb_select_list */
};
