/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_ufs/ufs.c -- UDI driver for a Universal Flash Storage host
 * controller on PCI (UFSHCI 2.0 or later), a udi_scsi host adapter (HD).
 * PROVENANCE.md names the sources of the layouts in ufs_hw.h. One region,
 * strict C90.
 *
 * Bring-up is a chain of phases: controller off, on, link startup, request
 * lists. Then the driver talks to the UFS device itself: NOP, device
 * initialization flag, geometry, and a unit descriptor and an INQUIRY for each
 * logical unit. Units that answer become children. A controller reset goes
 * through the same chain, without the search for units.
 *
 * Up to SLOTS commands are with the controller at a time, for any units. Each
 * slot has its own bounce buffer of MAX_XFER bytes. More commands wait in the
 * driver. CDBs go to the unit as they are, writes included. Access policy
 * belongs to the peripheral driver. The driver only checks that the buffer
 * fits the length in the CDB.
 *
 * Every command has a deadline. When it passes, the driver sends an ABORT TASK
 * to the device. If that fails, it resets the controller, which ends all
 * commands. An abort by the client starts in the same way but never leads to a
 * reset.
 *
 * QEMU has no task management, and its controller goes on with its commands
 * when it is switched off. The doorbell register tells the truth in both
 * cases. So a slot whose bit is still set after its client got an answer is
 * LOST: nothing uses its memory until the bit clears.
 *
 * While commands are outstanding a timer looks at the doorbell as well, so a
 * lost interrupt costs one tick at most.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_SCSI_VERSION	0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_scsi.h>
#include "ufs_hw.h"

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

#define UNITS		32	/* the most a UFS device has */
#define SLOTS		8
#define QUEUE		48	/* commands waiting for a slot */
#define CTL_QUEUE	8
#define MAX_XFER	65536UL
#define SG_MAX		16
#define SENSE_MAX	18	/* all that a UFS response has room for */
#define INQ_LEN		36
#define TM_TAG		32	/* not a slot's number */

/* all in ms */
#define TICK		100
#define POLL		2	/* between looks at a register */
#define PHASE_LIMIT	1000	/* for each phase of the bring-up */
#define SETUP_LIMIT	1500	/* for each of the driver's own commands */
#define INIT_LIMIT	1500	/* until the device clears its flag */
#define TM_LIMIT	1000
#define ABORT_DELAY	1	/* see scsi_channel_event_ind() */
#define DEF_TIMEOUT	30000	/* if the client gives none */
#define LOST_LIMIT	30000	/* how long the timer runs for a lost slot */
#define SLOT_LIMIT	5000	/* how long a reset waits for a free slot */
#define DRAIN_LIMIT	10000	/* how long unbind waits for lost slots */
#define DRAIN_POLL	20

#define ATTEMPTS	3	/* bring-ups in a row */
#define LINK_TRIES	3
#define EVENT_CBS	2

/* DMA memory: a page of lists, the command descriptors, then data */
#define PAGE		4096UL
#define UCD_SIZE	1024
#define UCDS_PER_PAGE	((int)(PAGE / UCD_SIZE))
#define UCD_PAGES	(SLOTS / UCDS_PER_PAGE)
enum { D_LISTS, D_UCD, D_DATA = D_UCD + UCD_PAGES };
#define DMA_BLOCKS	(D_DATA + SLOTS)
#define UTMRL		1024	/* in the page of lists */

/* a command descriptor: request, response, segment list */
#define UCD_RSP		(UPIU_DATA + QUERY_DATA)
#define UCD_PRDT	(2 * UCD_RSP)
typedef char ucd_fits[UCD_PRDT + SG_MAX * PRD_SIZE <= UCD_SIZE ? 1 : -1];

/* ---- PIO ---------------------------------------------------------------- */

/* words of the trans memory: arguments, then what L_STAT reads */
enum { M_ARG, M_IE = 4, M_HCE, M_HCS, M_IS, M_DB, M_TMDB, M_UIC, M_CAP, M_VER,
       M_WORDS };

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
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* register <- word m of the memory, and back */
#define GET(r, m)	IMM(R6, (m) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define PUT(r, m)	IMM(R6, (m) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }

#define L_STAT		1
#define L_ENABLE	2	/* interrupts off, R_HCE <- argument */
#define L_LINK		3
#define L_LISTS		4	/* four addresses, then interrupts on */
#define L_BELL		5	/* the only one that does not end in L_STAT */
#define L_TM		6
#define L_CLEAR		7

static udi_pio_trans_t reg_list[] = {
	LABEL(L_ENABLE),
	IMM(R0, 0), OUT(R0, R_IE),
	GET(R1, M_ARG), OUT(R1, R_HCE),
	BR(L_STAT),
	LABEL(L_LINK),
	IMM(R0, IS_UCCS), OUT(R0, R_IS),
	IMM(R0, 0), OUT(R0, R_UCMDARG1), OUT(R0, R_UCMDARG2), OUT(R0, R_UCMDARG3),
	IMM(R0, UIC_LINK_STARTUP), OUT(R0, R_UICCMD),
	BR(L_STAT),
	LABEL(L_LISTS),
	IMM(R0, 0), OUT(R0, R_UTRIACR),
	GET(R1, M_ARG), OUT(R1, R_UTRLBA),
	GET(R1, M_ARG + 1), OUT(R1, R_UTRLBAU),
	GET(R1, M_ARG + 2), OUT(R1, R_UTMRLBA),
	GET(R1, M_ARG + 3), OUT(R1, R_UTMRLBAU),
	IMM(R0, 1), OUT(R0, R_UTRLRSR), OUT(R0, R_UTMRLRSR),
	IN(R1, R_IS), OUT(R1, R_IS),
	GET(R1, M_IE), OUT(R1, R_IE),
	BR(L_STAT),
	LABEL(L_TM),
	IMM(R0, 1), OUT(R0, R_UTMRLDBR),
	BR(L_STAT),
	LABEL(L_CLEAR),
	GET(R1, M_ARG), OUT(R1, R_UTRLCLR),
	/* FALLTHROUGH */
	LABEL(L_STAT),
	IN(R1, R_CAP), PUT(R1, M_CAP),
	IN(R1, R_VER), PUT(R1, M_VER),
	IN(R1, R_HCE), PUT(R1, M_HCE),
	IN(R1, R_HCS), PUT(R1, M_HCS),
	IN(R1, R_IS), PUT(R1, M_IS),
	IN(R1, R_UCMDARG2), PUT(R1, M_UIC),
	IN(R1, R_UTMRLDBR), PUT(R1, M_TMDB),
	IN(R1, R_UTRLDBR), PUT(R1, M_DB),
	ENDI(0),
	LABEL(L_BELL),
	GET(R1, M_ARG), OUT(R1, R_UTRLDBR),
	ENDI(0)
};

/* Interrupt preprocessing: clear what is pending and enabled. Nothing, or all
 * ones from a controller that is gone: not ours. The result has 16 bits, so
 * the two errors above them are reported as IS_DFES, which is handled the
 * same. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_IS), IN(R1, R_IE),
	{ UDI_PIO_AND + R0, B4, R1 },
	SKIPNZ(R0), BR(9),
	{ UDI_PIO_STORE + UDI_PIO_DIRECT + R1, B4, R0 },
	{ UDI_PIO_ADD_IMM + R1, B4, 1 },
	SKIPNZ(R1), BR(9),
	OUT(R0, R_IS),
	{ UDI_PIO_STORE + UDI_PIO_DIRECT + R1, B4, R0 },
	{ UDI_PIO_SHIFT_RIGHT + R1, B4, 16 },
	SKIPNZ(R1), BR(8),
	{ UDI_PIO_OR_IMM + R0, B4, (udi_ubit16_t)IS_DFES },
	LABEL(8),
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define IE_BITS (IS_UTRCS | IS_UTMRCS | IS_DFES | IS_UTPES | IS_HCFES | IS_SBFES)

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state -------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;	/* the logical unit */
} chan_t;

/* a logical unit */
typedef struct {
	udi_boolean_t	used;
	udi_boolean_t	bound;
	udi_ubit8_t	inq[INQ_LEN];
	udi_ubit16_t	max_sense;
	udi_ubit32_t	block;		/* bytes */
	udi_scsi_bind_cb_t *unbind;	/* waits for the unit's commands */
} kid_t;

typedef struct { udi_ubit32_t bus, len; } seg_t;

/* what does not fit into the region data */
typedef struct {
	kid_t		kid[UNITS];
	seg_t		seg[SLOTS][SG_MAX];	/* of the bounce buffers */
} aux_t;

/* READY: the doorbell is not rung yet. DONE: scan() has seen the bit clear.
 * COPYING: in udi_buf_write(). LOST: nobody waits for it, but the controller
 * has not let go of it. */
enum { S_FREE, S_READY, S_RUNNING, S_DONE, S_COPYING, S_LOST };
/* how far a running command that must end has come. HELD: abort_timer() goes
 * on with it. GIVEN_UP: the abort failed, so it may as well finish. */
enum { K_NONE, K_HELD, K_WANTED, K_SENT, K_GIVEN_UP };

typedef struct {
	udi_ubit8_t	state, kill;
	udi_ubit8_t	scsi_status;
	udi_boolean_t	late;		/* past its deadline */
	udi_boolean_t	ctl;		/* the control request waits for it */
	udi_boolean_t	out;		/* sends data to the unit */
	udi_status_t	why;		/* for the client if it is killed */
	kid_t		*kid;		/* NULL: the driver's own */
	udi_scsi_io_cb_t *cb;
	udi_ubit32_t	seq;
	udi_ubit32_t	left;		/* ms */
	udi_ubit32_t	len;		/* bytes to transfer */
	udi_ubit8_t	*ucd, *data;
	udi_ubit32_t	ucd_bus;
} slot_t;

/* a command that waits for a slot */
typedef struct {
	udi_scsi_io_cb_t *cb;
	udi_ubit32_t	len;		/* bytes to transfer */
	udi_boolean_t	aborted;	/* abort_timer() returns it */
} waiting_t;

/* the trans list that is running */
enum { IO_NONE, IO_BAR, IO_PHASE, IO_BELL, IO_STAT, IO_DRAIN };

enum { P_DOWN, P_OFF, P_ON, P_LINK, P_LISTS, P_UP };

/* the driver's own commands, in order */
enum { ST_NOP, ST_SET_INIT, ST_GET_INIT, ST_GEOMETRY, ST_UNIT, ST_INQUIRY,
       ST_READY };

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb, *abort_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t regs;		/* first the configuration space */
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_ubit32_t	*mem;
	aux_t		*aux;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;

	udi_ubit8_t	n_dma;
	udi_dma_handle_t dmah[DMA_BLOCKS];
	udi_ubit8_t	*lists;
	udi_ubit32_t	lists_bus;

	udi_ubit8_t	io;
	udi_ubit8_t	hold;		/* > 0: advance() does nothing */
	udi_ubit8_t	phase, step;
	udi_ubit8_t	attempts, link_tries;
	udi_ubit8_t	unit, units;	/* of the search */
	udi_boolean_t	searched;
	udi_boolean_t	touched;	/* the controller must be off at the end */
	udi_boolean_t	dead;		/* and will not work again */
	udi_boolean_t	want_reset, want_stat;
	udi_ubit32_t	clear;		/* slots to clear with R_UTRLCLR */
	udi_ubit32_t	phase_left;	/* ms, also for ST_GET_INIT */
	udi_ubit32_t	timer_ms;	/* 0: off */
	udi_boolean_t	abort_timer_on;

	slot_t		slot[SLOTS];
	udi_ubit8_t	n_slots;
	udi_ubit8_t	n_running;	/* READY to DONE */
	udi_ubit32_t	seq;
	waiting_t	q[QUEUE];
	udi_ubit8_t	q_n;

	udi_boolean_t	tm_on;
	udi_ubit8_t	tm_slot;	/* to abort; SLOTS: a unit reset */
	udi_ubit32_t	tm_seq, tm_left;

	udi_scsi_ctl_cb_t *ctl_q[CTL_QUEUE];	/* the first one runs */
	udi_ubit8_t	ctl_n;
	udi_boolean_t	ctl_on;
	udi_boolean_t	ctl_tm;		/* its unit reset is not over */

	udi_ubit8_t	enum_pos;
	udi_enumerate_cb_t *enum_new;	/* parked: nothing new comes */

	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	drain_left;	/* ms; 0: the controller has nothing */
	udi_boolean_t	leaving;	/* the slots are free, the rest follows */
	udi_ubit32_t	n_intr, n_cmd, n_abort, n_reset, n_lost;
} rdata_t;

/* the size every environment can allocate */
typedef char rdata_fits[sizeof (rdata_t) <= 4000 ? 1 : -1];
typedef char aux_fits[sizeof (aux_t) <= 4000 ? 1 : -1];

static void advance(rdata_t *rd);
static void teardown(rdata_t *rd);
static void bind_fail(rdata_t *rd, const char *why, udi_status_t st);
static void bar_read(rdata_t *rd, udi_status_t st);
static void setup_done(rdata_t *rd, slot_t *s, udi_boolean_t ok);

/* ---- shared memory ------------------------------------------------------ */

static udi_ubit32_t
be16(const udi_ubit8_t *b)
{
	return (udi_ubit32_t)b[0] << 8 | b[1];
}

static udi_ubit32_t
be32(const udi_ubit8_t *b)
{
	return be16(b) << 16 | be16(b + 2);
}

static void
put_be32(udi_ubit8_t *b, udi_ubit32_t v)
{
	b[0] = (udi_ubit8_t)(v >> 24 & 0xFF);
	b[1] = (udi_ubit8_t)(v >> 16 & 0xFF);
	b[2] = (udi_ubit8_t)(v >> 8 & 0xFF);
	b[3] = (udi_ubit8_t)(v & 0xFF);
}

static void
put_le16(udi_ubit8_t *b, unsigned int v)
{
	b[0] = (udi_ubit8_t)(v & 0xFF);
	b[1] = (udi_ubit8_t)(v >> 8 & 0xFF);
}

static void
put_le32(udi_ubit8_t *b, udi_ubit32_t v)
{
	put_le16(b, (unsigned int)(v & 0xFFFF));
	put_le16(b + 2, (unsigned int)(v >> 16 & 0xFFFF));
}

static udi_ubit32_t
bit(const rdata_t *rd, const slot_t *s)
{
	return (udi_ubit32_t)1 << (s - rd->slot);
}

static void
slot_barrier(rdata_t *rd, const slot_t *s)
{
	int i = (int)(s - rd->slot);

	udi_dma_mem_barrier(rd->dmah[D_LISTS]);
	udi_dma_mem_barrier(rd->dmah[D_UCD + i / UCDS_PER_PAGE]);
	udi_dma_mem_barrier(rd->dmah[D_DATA + i]);
}

/* ---- the engine: one trans list at a time ------------------------------- */

static void io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		    udi_ubit16_t result);

/* It may be over before this returns: nothing after it. */
static void
io(rdata_t *rd, int what, udi_index_t label)
{
	udi_assert(rd->io == IO_NONE);
	rd->io = (udi_ubit8_t)what;
	udi_pio_trans(io_done, rd->io_gcb, rd->regs, label, NULL, rd->mem);
}

static void tick(udi_cb_t *gcb);

static void
stop_timer(rdata_t *rd)
{
	if (rd->timer_ms != 0)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_ms = 0;
}

/* tick() comes after ms at the latest. */
static void
start_timer(rdata_t *rd, udi_ubit32_t ms)
{
	udi_time_t t;

	if (rd->timer_ms != 0 && rd->timer_ms <= ms)
		return;
	stop_timer(rd);
	t.seconds = 0;
	t.nanoseconds = ms * 1000000UL;
	rd->timer_ms = ms;
	udi_timer_start(tick, rd->timer_gcb, t);
}

/* Switch the controller off. The phases that follow bring it up again. */
static void
restart(rdata_t *rd)
{
	rd->want_reset = rd->want_stat = FALSE;
	rd->tm_on = rd->ctl_tm = FALSE;
	rd->clear = 0;
	rd->touched = TRUE;
	rd->phase = P_OFF;
	rd->phase_left = PHASE_LIMIT;
	rd->link_tries = LINK_TRIES;
	stop_timer(rd);
	rd->mem[M_ARG] = 0;
	io(rd, IO_PHASE, L_ENABLE);
}

/* Ask the device to abort one command, or with s NULL to reset a unit. */
static void
task_management(rdata_t *rd, slot_t *s, udi_ubit32_t lun)
{
	udi_ubit8_t *d = rd->lists + UTMRL, *u = d + UTMRD_REQ;

	udi_memset(d, 0, UTMRD_SIZE);
	put_le32(d + UTRD_DW0, DW0_INT);
	put_le32(d + UTRD_OCS, OCS_NONE);
	u[UPIU_TYPE] = UPIU_TASK_REQ;
	u[UPIU_LUN] = (udi_ubit8_t)lun;
	u[UPIU_TAG] = TM_TAG;
	u[UPIU_FUNCTION] = s != NULL ? TM_ABORT_TASK : TM_LUN_RESET;
	put_be32(u + UPIU_ARG, lun);
	put_be32(u + UPIU_ARG + 4, s != NULL ? (udi_ubit32_t)(s - rd->slot) : 0);
	udi_dma_mem_barrier(rd->dmah[D_LISTS]);
	rd->tm_on = TRUE;
	rd->tm_slot = (udi_ubit8_t)(s != NULL ? s - rd->slot : SLOTS);
	rd->tm_seq = s != NULL ? s->seq : 0;
	rd->tm_left = TM_LIMIT;
	rd->n_abort++;
	start_timer(rd, TICK);
	io(rd, IO_STAT, L_TM);
}

/* Send what waits for the controller. */
static void
run(rdata_t *rd)
{
	udi_ubit32_t ring = 0;
	slot_t *s, *o;

	if (rd->io != IO_NONE || rd->phase != P_UP || rd->dead)
		return;
	if (rd->want_reset) {
		restart(rd);
		return;
	}
	for (s = rd->slot; s < rd->slot + SLOTS; s++)
		if (s->state == S_READY) {
			s->state = S_RUNNING;
			ring |= bit(rd, s);
		}
	if (ring != 0) {
		rd->mem[M_ARG] = ring;
		io(rd, IO_BELL, L_BELL);
		return;
	}
	if (rd->clear != 0) {
		rd->mem[M_ARG] = ~rd->clear;
		rd->clear = 0;
		io(rd, IO_STAT, L_CLEAR);
		return;
	}
	if (rd->want_stat) {
		rd->want_stat = FALSE;
		io(rd, IO_STAT, L_STAT);
		return;
	}
	if (rd->tm_on)
		return;
	for (s = NULL, o = rd->slot; o < rd->slot + SLOTS; o++)
		if (o->state == S_RUNNING && o->kill == K_WANTED &&
		    (s == NULL || rd->seq - o->seq > rd->seq - s->seq))
			s = o;
	if (s != NULL) {
		s->kill = K_SENT;
		task_management(rd, s, s->kid != NULL ?
				(udi_ubit32_t)(s->kid - rd->aux->kid) : 0);
	} else if (rd->ctl_tm)
		task_management(rd, NULL,
				((chan_t *)UDI_GCB(rd->ctl_q[0])->context)->child_ID);
}

/* ---- the end of a command ----------------------------------------------- */

static kid_t *
kid_of(rdata_t *rd, udi_cb_t *gcb)
{
	udi_ubit32_t lun = ((chan_t *)gcb->context)->child_ID;

	return lun < UNITS && rd->aux->kid[lun].used ? &rd->aux->kid[lun] : NULL;
}

/* Something of kid k is over. Was it the last thing its unbind waits for? */
static void
kid_check(rdata_t *rd, kid_t *k)
{
	udi_scsi_bind_cb_t *u = k->unbind;
	int i;

	if (u == NULL)
		return;
	for (i = 0; i < SLOTS; i++)
		if (rd->slot[i].kid == k)
			return;
	for (i = 0; i < rd->ctl_n; i++)
		if (kid_of(rd, UDI_GCB(rd->ctl_q[i])) == k)
			return;
	k->unbind = NULL;
	udi_scsi_unbind_ack(u);
}

/* Answer the first control request. */
static void
ctl_answer(rdata_t *rd, udi_status_t st)
{
	udi_scsi_ctl_cb_t *cb = rd->ctl_q[0];
	kid_t *k = kid_of(rd, UDI_GCB(cb));
	int i;

	for (i = 1; i < rd->ctl_n; i++)
		rd->ctl_q[i - 1] = rd->ctl_q[i];
	rd->ctl_n--;
	rd->ctl_on = rd->ctl_tm = FALSE;
	for (i = 0; i < SLOTS; i++)
		rd->slot[i].ctl = FALSE;
	udi_scsi_ctl_ack(cb, st);
	if (k != NULL)
		kid_check(rd, k);
}

/* Is everything over that the control request waits for? */
static void
ctl_check(rdata_t *rd)
{
	int i;

	if (!rd->ctl_on || rd->ctl_tm || rd->want_reset || rd->phase != P_UP ||
	    rd->step != ST_READY)
		return;
	for (i = 0; i < SLOTS; i++)
		if (rd->slot[i].ctl)
			return;
	ctl_answer(rd, UDI_OK);
}

/* The slot's client has its answer. state: S_FREE or S_LOST */
static void
slot_over(rdata_t *rd, slot_t *s, int state)
{
	kid_t *k = s->kid;

	s->state = (udi_ubit8_t)state;
	s->cb = NULL;
	s->kid = NULL;
	s->ctl = FALSE;
	if (state == S_LOST) {
		s->left = LOST_LIMIT;
		rd->n_lost++;
		start_timer(rd, TICK);
	}
	if (k != NULL)
		kid_check(rd, k);
	ctl_check(rd);
	advance(rd);
}

static void
slot_nak(rdata_t *rd, slot_t *s, int state, udi_status_t st,
	 udi_ubit8_t scsi_status, udi_buf_t *sense)
{
	udi_scsi_io_nak(s->cb, st, scsi_status, UDI_OK, sense);
	slot_over(rd, s, state);
}

static slot_t *
copying_slot(rdata_t *rd, udi_cb_t *gcb)
{
	int i;

	for (i = 0; i < SLOTS - 1; i++)
		if (rd->slot[i].state == S_COPYING && UDI_GCB(rd->slot[i].cb) == gcb)
			break;
	return &rd->slot[i];
}

static void
sense_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	slot_t *s = copying_slot(rd, gcb);

	slot_nak(rd, s, S_FREE, UDI_SCSI_STAT_NONZERO_STATUS_BYTE, s->scsi_status,
		 buf);
}

static void
data_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	slot_t *s = copying_slot(rd, gcb);

	s->cb->data_buf = buf;
	udi_scsi_io_ack(s->cb);
	slot_over(rd, s, S_FREE);
}

static udi_status_t
ocs_status(unsigned int ocs)
{
	switch (ocs) {
	case OCS_LENGTH:
		return UDI_STAT_DATA_ERROR;
	case OCS_PEER:
		return UDI_SCSI_STAT_LINK_FAILURE;
	case OCS_ABORTED:
		return UDI_SCSI_STAT_HD_ABORTED;
	default:
		return UDI_STAT_HW_PROBLEM;
	}
}

/* The controller has let go of a command that somebody waits for. */
static void
finished(rdata_t *rd, slot_t *s)
{
	const udi_ubit8_t *r = s->ucd + UCD_RSP;
	udi_scsi_io_cb_t *cb = s->cb;
	udi_ubit32_t residual, got, n, max;
	unsigned int ocs;
	udi_boolean_t ok;

	rd->n_running--;
	slot_barrier(rd, s);
	ocs = rd->lists[(s - rd->slot) * UTRD_SIZE + UTRD_OCS] & 0xF;
	if (s->kid != NULL && (ocs == OCS_FATAL || ocs == OCS_DEV_FATAL))
		rd->want_reset = TRUE;
	/* The answer has the type of the request plus 0x20, and its tag. */
	ok = ocs == OCS_OK && r[UPIU_TAG] == s - rd->slot &&
	     (r[UPIU_TYPE] & 0x3F) == s->ucd[UPIU_TYPE] + 0x20;
	if (s->kid == NULL) {
		setup_done(rd, s, ok && r[UPIU_RESULT] == 0 && r[UPIU_STATUS] == 0);
		return;
	}
	s->state = S_COPYING;
	if (!ok) {
		slot_nak(rd, s, S_FREE, s->why != UDI_OK ? s->why : ocs_status(ocs), 0,
			 NULL);
		return;
	}
	s->scsi_status = r[UPIU_STATUS];
	if (s->scsi_status != 0) {
		/* QEMU 8.2 swaps the bytes of the data segment length, so only
		 * the length of the sense data itself is used. */
		n = be16(r + RSP_SENSE_LEN);
		max = s->kid->max_sense != 0 && s->kid->max_sense < SENSE_MAX ?
		      s->kid->max_sense : SENSE_MAX;
		if (n > max)
			n = max;
		if (be16(r + UPIU_SEG_LEN) == 0 || n == 0) {
			slot_nak(rd, s, S_FREE, UDI_SCSI_STAT_NONZERO_STATUS_BYTE,
				 s->scsi_status, NULL);
			return;
		}
		/* may call back before it returns: nothing after this */
		udi_buf_write(sense_copied, UDI_GCB(cb), r + RSP_SENSE, n, NULL, 0, 0,
			      rd->path);
		return;
	}
	residual = r[UPIU_FLAGS] & UPIU_UNDERFLOW ? be32(r + RSP_RESIDUAL) : 0;
	if (r[UPIU_RESULT] != 0 || residual > s->len) {
		slot_nak(rd, s, S_FREE, UDI_STAT_HW_PROBLEM, 0, NULL);
		return;
	}
	if (r[UPIU_FLAGS] & UPIU_OVERFLOW) {
		slot_nak(rd, s, S_FREE, UDI_STAT_DATA_OVERRUN, 0, NULL);
		return;
	}
	if (s->out && residual != 0) {
		slot_nak(rd, s, S_FREE, UDI_STAT_DATA_UNDERRUN, 0, NULL);
		return;
	}
	if (!(cb->flags & UDI_SCSI_DATA_IN) || cb->data_buf == NULL) {
		udi_scsi_io_ack(cb);
		slot_over(rd, s, S_FREE);
		return;
	}
	/* replaces the whole buffer, so a short transfer shortens it */
	got = s->len - residual;
	udi_buf_write(data_copied, UDI_GCB(cb), got != 0 ? s->data : NULL, got,
		      cb->data_buf, 0, cb->data_buf->buf_size, rd->path);
}

/* The client gets its answer, but the controller keeps the slot. */
static void
lose(rdata_t *rd, slot_t *s)
{
	rd->n_running--;
	slot_nak(rd, s, S_LOST, s->why, 0, NULL);
}

/* End everything the controller has: it is off. db: the doorbell now */
static void
end_all(rdata_t *rd, udi_ubit32_t db, udi_status_t why)
{
	slot_t *s;
	int state;

	rd->hold++;
	for (s = rd->slot; s < rd->slot + SLOTS; s++) {
		if (s->state != S_READY && s->state != S_RUNNING)
			continue;
		state = s->state == S_RUNNING && (db & bit(rd, s)) ? S_LOST : S_FREE;
		rd->n_running--;
		if (s->kid == NULL)
			slot_over(rd, s, state);
		else
			slot_nak(rd, s, state, s->why != UDI_OK ? s->why : why, 0, NULL);
	}
	rd->hold--;
}

/* ---- the start of a command --------------------------------------------- */

static slot_t *
free_slot(rdata_t *rd)
{
	int i;

	for (i = 0; i < rd->n_slots; i++)
		if (rd->slot[i].state == S_FREE)
			return &rd->slot[i];
	return NULL;
}

/* An empty request of the given type in slot s */
static udi_ubit8_t *
request(rdata_t *rd, slot_t *s, udi_ubit8_t type, udi_ubit8_t lun)
{
	udi_memset(s->ucd, 0, UCD_PRDT);
	s->ucd[UPIU_TYPE] = type;
	s->ucd[UPIU_LUN] = lun;
	s->ucd[UPIU_TAG] = (udi_ubit8_t)(s - rd->slot);
	s->cb = NULL;
	s->kid = NULL;
	s->len = 0;
	s->out = FALSE;
	return s->ucd;
}

static void
command(slot_t *s, const udi_ubit8_t *cdb, udi_ubit32_t len, udi_boolean_t out)
{
	s->len = len;
	s->out = out && len != 0;
	if (len != 0)
		s->ucd[UPIU_FLAGS] = out ? UPIU_WRITE : UPIU_READ;
	put_be32(s->ucd + CMD_LENGTH, len);
	udi_memcpy(s->ucd + CMD_CDB, cdb, 16);
}

/* Data for the unit is in the slot already. */
static void
submit(rdata_t *rd, slot_t *s, udi_ubit32_t ms)
{
	udi_ubit8_t *d = rd->lists + (s - rd->slot) * UTRD_SIZE;
	const seg_t *seg = rd->aux->seg[s - rd->slot];
	udi_ubit8_t *prd = s->ucd + UCD_PRDT;
	udi_ubit32_t left, n, f = DW0_UFS | DW0_INT;
	unsigned int entries = 0;

	/* JESD223 wants byte counts that are multiples of four. The driver gives
	 * the exact number, because QEMU, the only controller in udiprops.txt,
	 * takes it and calculates the residual from it. */
	for (left = s->len; left > 0; left -= n, seg++, prd += PRD_SIZE, entries++) {
		n = left < seg->len ? left : seg->len;
		udi_memset(prd, 0, PRD_SIZE);
		put_le32(prd, seg->bus);
		put_le32(prd + PRD_COUNT, n - 1);
	}
	if (s->len != 0)
		f |= s->out ? DW0_OUT : DW0_IN;
	udi_memset(d, 0, UTRD_SIZE);
	put_le32(d + UTRD_DW0, f);
	put_le32(d + UTRD_OCS, OCS_NONE);
	put_le32(d + UTRD_UCD, s->ucd_bus);
	put_le16(d + UTRD_RSP_LEN, (UPIU_DATA + QUERY_DATA) / 4);
	put_le16(d + UTRD_RSP_OFF, UCD_RSP / 4);
	put_le16(d + UTRD_PRDT_LEN, entries);
	put_le16(d + UTRD_PRDT_OFF, UCD_PRDT / 4);
	slot_barrier(rd, s);

	s->state = S_READY;
	s->kill = K_NONE;
	s->late = s->ctl = FALSE;
	s->why = UDI_OK;
	s->seq = ++rd->seq;
	if (ms == 0)
		ms = DEF_TIMEOUT;
	s->left = ms < 0xFFFFFFFFUL - TICK ? ms + TICK : ms;
	rd->n_running++;
	rd->n_cmd++;
	start_timer(rd, TICK);
}

/* Remove entry i from the queue. */
static udi_scsi_io_cb_t *
dequeue(rdata_t *rd, unsigned int i)
{
	udi_scsi_io_cb_t *cb = rd->q[i].cb;

	for (rd->q_n--; i < rd->q_n; i++)
		rd->q[i] = rd->q[i + 1];
	return cb;
}

/* Fail the queued commands of kid k, or of all. */
static void
flush(rdata_t *rd, const kid_t *k, udi_status_t st)
{
	unsigned int i = 0;

	while (i < rd->q_n)
		if (k == NULL || kid_of(rd, UDI_GCB(rd->q[i].cb)) == k)
			udi_scsi_io_nak(dequeue(rd, i), st, 0, UDI_OK, NULL);
		else
			i++;
}

/* End what the controller has of kid k, or of all: with aborts, or as part of
 * a reset that will be sent. */
static void
end_running(rdata_t *rd, const kid_t *k, udi_status_t why, udi_boolean_t by_abort,
	    udi_boolean_t ctl)
{
	slot_t *s;

	for (s = rd->slot; s < rd->slot + SLOTS; s++) {
		if (s->kid == NULL || (k != NULL && s->kid != k))
			continue;
		s->ctl |= ctl;
		if (s->state != S_READY && s->state != S_RUNNING)
			continue;
		if (s->why == UDI_OK)
			s->why = why;
		if (by_abort && s->kill == K_NONE)
			s->kill = K_WANTED;
	}
}

/* Start the first control request. */
static void
ctl_start(rdata_t *rd)
{
	udi_scsi_ctl_cb_t *cb = rd->ctl_q[0];
	kid_t *k = kid_of(rd, UDI_GCB(cb));
	udi_status_t why;

	rd->ctl_on = TRUE;
	rd->hold++;
	switch (cb->ctrl_func) {
	case UDI_SCSI_CTL_ABORT_TASK_SET:
	case UDI_SCSI_CTL_CLEAR_TASK_SET:	/* there is no other initiator */
		flush(rd, k, UDI_STAT_ABORTED);
		end_running(rd, k, UDI_STAT_ABORTED, TRUE, TRUE);
		break;
	case UDI_SCSI_CTL_LUN_RESET:
		rd->ctl_tm = TRUE;		/* the rest if that works */
		break;
	default:		/* TGT_RESET, BUS_RESET: one device has all units */
		why = cb->ctrl_func == UDI_SCSI_CTL_TGT_RESET ?
		      UDI_SCSI_STAT_ABORTED_REQ_TGT_RESET :
		      UDI_SCSI_STAT_ABORTED_REQ_BUS_RESET;
		flush(rd, NULL, why);
		end_running(rd, NULL, why, FALSE, TRUE);
		rd->want_reset = TRUE;
	}
	ctl_check(rd);
	rd->hold--;
}

/* Fill the free slots. */
static void
dispatch(rdata_t *rd)
{
	udi_ubit8_t cdb[16], *u;
	udi_scsi_io_cb_t *cb;
	udi_boolean_t held, out;
	udi_ubit32_t len;
	kid_t *k;
	slot_t *s;

	while (rd->q_n > 0 && !rd->want_reset && (s = free_slot(rd)) != NULL) {
		held = rd->q[0].aborted;
		len = rd->q[0].len;
		cb = dequeue(rd, 0);
		k = kid_of(rd, UDI_GCB(cb));
		/* checked by scsi_io_req() */
		udi_memset(cdb, 0, sizeof cdb);
		udi_memcpy(cdb, cb->cdb_ptr, cb->cdb_len);
		out = (cb->flags & UDI_SCSI_DATA_OUT) != 0;
		u = request(rd, s, UPIU_COMMAND, (udi_ubit8_t)(k - rd->aux->kid));
		if (len != 0 && out)
			udi_buf_read(cb->data_buf, 0, len, s->data);
		command(s, cdb, len, out);
		if (cb->attribute == UDI_SCSI_ORDERED_TASK)
			u[UPIU_FLAGS] |= UPIU_ORDERED;
		else if (cb->attribute == UDI_SCSI_HEAD_OF_Q_TASK)
			u[UPIU_FLAGS] |= UPIU_HEAD;
		s->cb = cb;
		s->kid = k;
		submit(rd, s, cb->timeout);
		if (held) {
			s->why = UDI_STAT_ABORTED;
			s->kill = K_HELD;
		}
	}
}

/* ---- the driver's own commands ------------------------------------------ */

/* The controller or the device does not work. Try again from the start, or
 * give up. */
static void
bring_up_failed(rdata_t *rd, const char *why)
{
	if (rd->want_reset || rd->dead)
		return;
	if (rd->attempts > 1) {
		rd->attempts--;
		udi_debug_printf("udi_ufs: %s, trying again\n", why);
		if (rd->io == IO_NONE && rd->hold == 0)
			restart(rd);
		else
			rd->want_reset = TRUE;
		return;
	}
	rd->dead = TRUE;
	rd->phase = P_DOWN;
	stop_timer(rd);
	end_all(rd, rd->mem[M_DB], UDI_STAT_HW_PROBLEM);
	if (rd->bound_cb != NULL) {
		bind_fail(rd, why, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_debug_printf("udi_ufs: out of service: %s\n", why);
	advance(rd);
}

/* The controller reports an error. */
static void
broken(rdata_t *rd, const char *why)
{
	if (rd->step != ST_READY) {
		bring_up_failed(rd, why);
		return;
	}
	udi_debug_printf("udi_ufs: %s\n", why);
	rd->want_reset = TRUE;
}

static void
query(udi_ubit8_t *u, int function, int opcode, int idn, unsigned int index,
      unsigned int length)
{
	u[UPIU_FUNCTION] = (udi_ubit8_t)function;
	u[Q_OPCODE] = (udi_ubit8_t)opcode;
	u[Q_IDN] = (udi_ubit8_t)idn;
	u[Q_INDEX] = (udi_ubit8_t)index;
	u[Q_LENGTH] = (udi_ubit8_t)(length >> 8);
	u[Q_LENGTH + 1] = (udi_ubit8_t)(length & 0xFF);
}

/* Send the command for rd->step. setup_done() has the answer. */
static void
setup(rdata_t *rd)
{
	udi_ubit8_t cdb[16], *u;
	slot_t *s;

	for (s = rd->slot; s < rd->slot + SLOTS; s++)
		if (s->state == S_READY || s->state == S_RUNNING)
			return;			/* one at a time */
	if (rd->step == ST_GET_INIT && rd->timer_ms == POLL)
		return;				/* tick() goes on */
	s = free_slot(rd);
	if (s == NULL) {
		start_timer(rd, TICK);		/* tick() limits this */
		return;
	}
	if (rd->step == ST_INQUIRY) {
		udi_memset(cdb, 0, sizeof cdb);
		cdb[0] = 0x12;
		cdb[4] = INQ_LEN;
		(void)request(rd, s, UPIU_COMMAND, rd->unit);
		command(s, cdb, INQ_LEN, FALSE);
	} else if (rd->step == ST_NOP)
		(void)request(rd, s, UPIU_NOP_OUT, 0);
	else {
		u = request(rd, s, UPIU_QUERY_REQ, 0);
		if (rd->step == ST_SET_INIT)
			query(u, QUERY_WRITE, Q_SET_FLAG, IDN_DEVICE_INIT, 0, 0);
		else if (rd->step == ST_GET_INIT)
			query(u, QUERY_READ, Q_READ_FLAG, IDN_DEVICE_INIT, 0, 0);
		else if (rd->step == ST_GEOMETRY)
			query(u, QUERY_READ, Q_READ_DESC, IDN_GEOMETRY, 0, QUERY_DATA - 1);
		else
			query(u, QUERY_READ, Q_READ_DESC, IDN_UNIT, rd->unit,
			      QUERY_DATA - 1);
	}
	submit(rd, s, SETUP_LIMIT);
}

/* The descriptor in an answer, if it has the bytes that are needed. */
static const udi_ubit8_t *
descriptor(const slot_t *s, unsigned int idn, unsigned int needed)
{
	const udi_ubit8_t *r = s->ucd + UCD_RSP, *d = r + UPIU_DATA;

	return be16(r + Q_LENGTH) >= needed && d[DESC_LENGTH] >= needed &&
	       d[DESC_IDN] == idn ? d : NULL;
}

/* The bring-up is over. */
static void
ready(rdata_t *rd)
{
	udi_channel_event_cb_t *b = rd->bound_cb;

	rd->step = ST_READY;
	rd->attempts = ATTEMPTS;
	if (rd->searched) {
		rd->n_reset++;
		udi_debug_printf("udi_ufs: controller reset\n");
	}
	rd->searched = TRUE;
	rd->bound_cb = NULL;
	ctl_check(rd);
	if (b != NULL)
		udi_channel_event_complete(b, UDI_OK);
}

/* An answer to one of the driver's own commands. */
static void
setup_done(rdata_t *rd, slot_t *s, udi_boolean_t ok)
{
	const udi_ubit8_t *r = s->ucd + UCD_RSP, *d;
	kid_t *k = &rd->aux->kid[rd->unit];
	udi_boolean_t next = FALSE;

	switch (rd->step) {
	case ST_NOP:
	case ST_SET_INIT:
		if (ok) {
			rd->step++;
			rd->phase_left = INIT_LIMIT;
		}
		break;
	case ST_GET_INIT:
		if (!ok)
			break;
		if ((r[Q_VALUE + 3] & 1) == 0)
			rd->step = ST_GEOMETRY;
		else if (rd->phase_left <= POLL)
			ok = FALSE;
		else {
			rd->phase_left -= POLL;
			start_timer(rd, POLL);
		}
		break;
	case ST_GEOMETRY:
		d = descriptor(s, IDN_GEOMETRY, GEOMETRY_LUNS + 1);
		if (!ok || d == NULL) {
			ok = FALSE;
			break;
		}
		rd->units = d[GEOMETRY_LUNS] == 0 ? 8 : UNITS;
		rd->unit = 0;
		rd->step = ST_UNIT;
		break;
	case ST_UNIT:
		/* A device may refuse to describe a unit that it does not have,
		 * as QEMU does, or say that it is not enabled. */
		d = descriptor(s, IDN_UNIT, UNIT_NEEDED);
		if (ok && d != NULL && d[UNIT_ENABLE] != 0) {
			if (d[UNIT_BLOCK] >= 9 && d[UNIT_BLOCK] <= 16) {
				k->block = (udi_ubit32_t)1 << d[UNIT_BLOCK];
				rd->step = ST_INQUIRY;
				break;
			}
			udi_debug_printf("udi_ufs: unit %d ignored: bad block size\n",
					 (int)rd->unit);
		}
		ok = next = TRUE;
		break;
	default:				/* ST_INQUIRY */
		if (ok && !(r[UPIU_FLAGS] & (UPIU_UNDERFLOW | UPIU_OVERFLOW)) &&
		    (s->data[0] & 0xE0) == 0) {
			udi_memcpy(k->inq, s->data, INQ_LEN);
			k->used = TRUE;
			udi_debug_printf("udi_ufs: unit %d: device type %d, blocks of "
					 "%u bytes\n", (int)rd->unit,
					 (int)(k->inq[0] & 0x1F), (unsigned)k->block);
		} else
			udi_debug_printf("udi_ufs: unit %d ignored: INQUIRY failed\n",
					 (int)rd->unit);
		ok = next = TRUE;
	}
	if (next) {
		rd->unit++;
		rd->step = ST_UNIT;
	}
	rd->hold++;
	slot_over(rd, s, S_FREE);
	rd->hold--;
	if (!ok)
		bring_up_failed(rd, "the device does not answer as it should");
	else if (rd->step == ST_GEOMETRY ? rd->searched :
		 rd->step == ST_UNIT && rd->unit == rd->units)
		ready(rd);
}

/* Do whatever can be done now. Every event ends here. */
static void
advance(rdata_t *rd)
{
	if (rd->hold != 0)
		return;
	if (rd->unbind != NULL) {
		teardown(rd);
		return;
	}
	rd->hold++;
	if (rd->dead) {
		flush(rd, NULL, UDI_STAT_HW_PROBLEM);
		while (rd->ctl_n > 0)
			ctl_answer(rd, UDI_SCSI_CTL_STAT_FAILED);
	} else if (rd->phase == P_UP && !rd->want_reset) {
		if (rd->step != ST_READY)
			setup(rd);
		else {
			while (rd->ctl_n > 0 && !rd->ctl_on)
				ctl_start(rd);
			dispatch(rd);
		}
	}
	rd->hold--;
	run(rd);
}

/* ---- what the controller says ------------------------------------------- */

/* The answer to a task management request, or none. */
static void
tm_done(rdata_t *rd)
{
	const udi_ubit8_t *d = rd->lists + UTMRL, *r = d + UTMRD_RSP;
	slot_t *s = rd->tm_slot < SLOTS ? &rd->slot[rd->tm_slot] : NULL;
	udi_boolean_t ok;
	kid_t *k;

	udi_dma_mem_barrier(rd->dmah[D_LISTS]);
	/* QEMU ignores the request, and the descriptor stays as it is. */
	ok = (d[UTRD_OCS] & 0xF) == OCS_OK && r[UPIU_TYPE] == UPIU_TASK_RSP &&
	     (r[UPIU_ARG + 3] == TM_COMPLETE || r[UPIU_ARG + 3] == TM_SUCCEEDED);
	rd->tm_on = FALSE;
	if (s == NULL) {
		if (!rd->ctl_tm)
			return;
		if (!ok) {
			ctl_answer(rd, UDI_SCSI_CTL_STAT_FAILED);
			return;
		}
		rd->ctl_tm = FALSE;
		k = kid_of(rd, UDI_GCB(rd->ctl_q[0]));
		flush(rd, k, UDI_SCSI_STAT_ABORTED_REQ_TGT_RESET);
		end_running(rd, k, UDI_SCSI_STAT_ABORTED_REQ_TGT_RESET, FALSE, TRUE);
		for (s = rd->slot; s < rd->slot + SLOTS; s++)
			if (s->state == S_RUNNING && s->kid == k)
				rd->clear |= bit(rd, s);
		ctl_check(rd);
		return;
	}
	if (s->state != S_RUNNING || s->seq != rd->tm_seq)
		return;				/* it was quicker */
	if (ok)
		/* the device forgot it, now the controller has to */
		rd->clear |= bit(rd, s);
	else if (s->late)
		rd->want_reset = TRUE;
	else if (s->out)
		/* The data may still get to the unit, so the client has to know
		 * how it ends. The deadline still counts. */
		s->kill = K_GIVEN_UP;
	else
		lose(rd, s);
}

/* Look at what L_STAT has read. */
static void
scan(rdata_t *rd)
{
	udi_ubit32_t db = rd->mem[M_DB];
	udi_boolean_t tm = rd->tm_on && (rd->mem[M_TMDB] & 1) == 0;
	slot_t *s;

	if ((rd->mem[M_HCE] & 1) == 0 || rd->mem[M_HCE] == 0xFFFFFFFFUL) {
		broken(rd, "the controller went off");
		return;
	}
	rd->hold++;
	for (s = rd->slot; s < rd->slot + SLOTS; s++)
		if (db & bit(rd, s))
			;
		else if (s->state == S_LOST)
			s->state = S_FREE;
		else if (s->state == S_RUNNING)
			s->state = S_DONE;
	for (s = rd->slot; s < rd->slot + SLOTS; s++)
		if (s->state == S_DONE)
			finished(rd, s);
	if (tm)
		tm_done(rd);
	rd->hold--;
}

/* The next step of the bring-up, or wait for it. */
static void
phase_next(rdata_t *rd)
{
	udi_ubit32_t *m = rd->mem;
	udi_ubit32_t hcs = m[M_HCS], link = HCS_DP | HCS_UTRLRDY | HCS_UTMRLRDY;
	slot_t *s;

	if (m[M_HCE] == 0xFFFFFFFFUL) {
		rd->attempts = 1;
		bring_up_failed(rd, "the controller is gone");
		return;
	}
	switch (rd->phase) {
	case P_OFF:
		if (m[M_HCE] & 1)
			break;
		end_all(rd, m[M_DB], UDI_SCSI_STAT_ABORTED_HD_BUS_RESET);
		/* what a driver before this one left behind, only in QEMU */
		for (s = rd->slot; s < rd->slot + SLOTS; s++)
			if (s->state == S_FREE && (m[M_DB] & bit(rd, s)))
				s->state = S_LOST;
		if (m[M_VER] < 0x0200) {
			rd->attempts = 1;
			bring_up_failed(rd, "it is older than version 2.0");
			return;
		}
		rd->n_slots = (udi_ubit8_t)CAP_NUTRS(m[M_CAP]);
		if (rd->n_slots > SLOTS)
			rd->n_slots = SLOTS;
		if (!rd->searched)
			udi_debug_printf("udi_ufs: version %x.%x, %d request slots\n",
					 (unsigned)(m[M_VER] >> 8 & 0xFF),
					 (unsigned)(m[M_VER] >> 4 & 0xF),
					 (int)CAP_NUTRS(m[M_CAP]));
		rd->phase = P_ON;
		rd->phase_left = PHASE_LIMIT;
		m[M_ARG] = 1;
		io(rd, IO_PHASE, L_ENABLE);
		return;
	case P_ON:
		if (!(m[M_HCE] & 1) || !(hcs & HCS_UCRDY))
			break;
		rd->phase = P_LINK;
		rd->phase_left = PHASE_LIMIT;
		io(rd, IO_PHASE, L_LINK);
		return;
	case P_LINK:
		if (!(m[M_IS] & IS_UCCS))
			break;
		if ((m[M_UIC] & 0xFF) != 0) {
			if (--rd->link_tries == 0) {
				bring_up_failed(rd, "link startup failed");
				return;
			}
			io(rd, IO_PHASE, L_LINK);
			return;
		}
		if ((hcs & link) != link)
			break;
		rd->phase = P_LISTS;
		m[M_ARG] = rd->lists_bus;
		m[M_ARG + 1] = 0;
		m[M_ARG + 2] = rd->lists_bus + UTMRL;
		m[M_ARG + 3] = 0;
		m[M_IE] = IE_BITS;
		io(rd, IO_PHASE, L_LISTS);
		return;
	default:				/* P_LISTS */
		rd->phase = P_UP;
		rd->step = ST_NOP;
		rd->phase_left = SLOT_LIMIT;
		start_timer(rd, TICK);
		advance(rd);
		return;
	}
	if (rd->phase_left <= POLL) {
		bring_up_failed(rd, "the controller does not start");
		return;
	}
	rd->phase_left -= POLL;
	start_timer(rd, POLL);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	int was = rd->io;

	(void)buf;
	(void)result;
	rd->io = IO_NONE;
	if (st != UDI_OK)
		rd->mem[M_HCE] = 0xFFFFFFFFUL;	/* cannot be reached */
	if (was == IO_DRAIN) {
		if (rd->mem[M_HCE] == 0xFFFFFFFFUL)
			rd->mem[M_DB] = 0;
		end_all(rd, rd->mem[M_DB], UDI_STAT_TERMINATED);
		if (rd->mem[M_DB] == 0)
			rd->drain_left = 0;
		else if (rd->drain_left > DRAIN_POLL) {
			rd->drain_left -= DRAIN_POLL;
			start_timer(rd, DRAIN_POLL);
		} else {
			rd->drain_left = 0;
			udi_debug_printf("udi_ufs: switched off, but it keeps slots "
					 "%08x\n", (unsigned)rd->mem[M_DB]);
		}
	}
	if (rd->unbind != NULL) {
		teardown(rd);
		return;
	}
	switch (was) {
	case IO_BAR:
		bar_read(rd, st);
		return;
	case IO_PHASE:
		phase_next(rd);
		return;
	case IO_STAT:
		scan(rd);
		break;
	default:				/* IO_BELL */
		break;
	}
	advance(rd);
}

/* ---- deadlines ---------------------------------------------------------- */

static void
tick(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t ms = rd->timer_ms;
	udi_boolean_t busy = rd->tm_on;
	slot_t *s;

	rd->timer_ms = 0;
	if (rd->unbind != NULL) {
		teardown(rd);
		return;
	}
	if (rd->dead)
		return;
	if (rd->phase != P_UP) {
		if (rd->io == IO_NONE)
			io(rd, IO_PHASE, L_STAT);
		return;
	}
	rd->want_stat = TRUE;
	for (s = rd->slot; s < rd->slot + SLOTS; s++) {
		if (s->state == S_LOST && s->left > ms) {
			s->left -= ms;
			busy = TRUE;
		}
		if (s->state != S_READY && s->state != S_RUNNING)
			continue;
		busy = TRUE;
		if (s->left > ms) {
			s->left -= ms;
			continue;
		}
		if (s->kid == NULL) {
			bring_up_failed(rd, "the device does not answer");
			return;
		}
		if (s->late) {
			rd->want_reset = TRUE;	/* its abort did not help */
			continue;
		}
		udi_debug_printf("udi_ufs: unit %d: command timed out\n",
				 (int)(s->kid - rd->aux->kid));
		s->late = TRUE;
		s->left = 2 * TM_LIMIT;
		if (s->why == UDI_OK)
			s->why = UDI_STAT_TIMEOUT;
		if (s->kill != K_SENT)
			s->kill = K_WANTED;
	}
	if (rd->tm_on) {
		if (rd->tm_left > ms)
			rd->tm_left -= ms;
		else
			rd->want_reset = TRUE;
	}
	if (rd->step != ST_READY && free_slot(rd) == NULL) {
		if (rd->phase_left <= ms) {
			rd->attempts = 1;
			bring_up_failed(rd, "it keeps all request slots");
			return;
		}
		rd->phase_left -= ms;
		busy = TRUE;
	}
	/* Nothing can start while all slots are lost, and the queue has no
	 * deadlines. The reset finds out whether they are lost for good. */
	if (rd->q_n != 0 && rd->n_running == 0 && !busy && free_slot(rd) == NULL)
		rd->want_reset = TRUE;
	if (busy || rd->q_n != 0)
		start_timer(rd, TICK);
	advance(rd);
}

/* ---- interrupts --------------------------------------------------------- */

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit32_t is = cb->intr_result;

	(void)flags;
	rd->n_intr++;
	udi_intr_event_rdy(cb);
	if (rd->phase != P_UP || rd->dead)
		return;
	if (is & (IS_DFES | IS_UTPES))
		broken(rd, "fatal error interrupt");
	rd->want_stat = TRUE;
	advance(rd);
}

/* ---- bind, in the order of the functions -------------------------------- */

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
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_ufs: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

/* configuration space: the first BAR */
static udi_pio_trans_t bar_list[] = {
	IN(R1, 0x10), PUT(R1, 0),
	ENDI(0)
};

static void
config_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	io(rd, IO_BAR, 0);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_pio_map(config_mapped, gcb, UDI_PCI_CONFIG_SPACE, 0, 256, bar_list,
		    NELEM(bar_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_aux(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->aux = mem;
	udi_mem_alloc(got_mem, gcb, M_WORDS * 4, UDI_MEM_MOVABLE);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->io_gcb == NULL)
		rd->io_gcb = new_cb;
	else if (rd->timer_gcb == NULL)
		rd->timer_gcb = new_cb;
	else
		rd->abort_gcb = new_cb;
	if (rd->abort_gcb == NULL)
		udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
	else
		udi_mem_alloc(got_aux, gcb, sizeof (aux_t), 0);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		/* the unbind that follows does not know of these */
		udi_dma_constraints_free(constraints);
		udi_cb_free(UDI_GCB(cb));
		bind_fail(rd, "no bus", st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
got_block(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	  udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap);
static void got_path(udi_cb_t *gcb, udi_buf_path_t path);

/* The next piece of DMA memory. */
static void
alloc_block(rdata_t *rd)
{
	if (rd->n_dma == DMA_BLOCKS) {
		udi_buf_path_alloc(got_path, rd->bus_gcb);
		return;
	}
	udi_dma_mem_alloc(got_block, rd->bus_gcb, rd->constraints, UDI_DMA_IN |
			  UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN, 1,
			  rd->n_dma < D_DATA ? PAGE : MAX_XFER, 0);
}

static void
got_block(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	  udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;
	int n = rd->n_dma, i;
	udi_scgth_element_32_t *e;
	udi_ubit32_t total = 0;
	slot_t *s;
	seg_t *seg;

	(void)gap;
	(void)single;
	(void)must_swap;	/* everything is read and written in bytes */
	if (mem == NULL) {
		bind_fail(rd, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->dmah[rd->n_dma++] = h;
	e = sg->scgth_elements.el32p;
	if (!(sg->scgth_format & UDI_SCGTH_32) || sg->scgth_num_elements == 0 ||
	    sg->scgth_num_elements > (n < D_DATA ? 1 : SG_MAX) ||
	    (n < D_DATA && (e[0].block_length < PAGE ||
			    e[0].block_busaddr % PAGE != 0))) {
		bind_fail(rd, "DMA memory in pieces", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	if (n == D_LISTS) {
		rd->lists = mem;
		rd->lists_bus = e[0].block_busaddr;
		udi_memset(mem, 0, PAGE);
	} else if (n < D_DATA) {
		for (i = 0; i < UCDS_PER_PAGE; i++) {
			s = &rd->slot[(n - D_UCD) * UCDS_PER_PAGE + i];
			s->ucd = (udi_ubit8_t *)mem + i * UCD_SIZE;
			s->ucd_bus = e[0].block_busaddr + (udi_ubit32_t)i * UCD_SIZE;
		}
	} else {
		rd->slot[n - D_DATA].data = mem;
		seg = rd->aux->seg[n - D_DATA];
		for (i = 0; i < sg->scgth_num_elements; i++) {
			seg[i].bus = e[i].block_busaddr;
			seg[i].len = e[i].block_length;
			total += e[i].block_length;
			/* the controller takes 256 KiB of whole words each */
			if (((seg[i].bus | seg[i].len) & 3) != 0 ||
			    seg[i].len > 0x40000UL || seg[i].len == 0) {
				bind_fail(rd, "odd DMA memory",
					  UDI_STAT_RESOURCE_UNAVAIL);
				return;
			}
		}
		if (total < MAX_XFER) {
			bind_fail(rd, "short DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
			return;
		}
	}
	alloc_block(rd);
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
	alloc_block(rd);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 12 },
		{ UDI_DMA_ELEMENT_LENGTH_BITS, 12 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, SG_MAX },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED }
	};
	rdata_t *rd = gcb->context;

	rd->regs = h;
	udi_dma_constraints_attr_set(got_constraints, rd->bus_gcb, rd->constraints,
				     attrs, NELEM(attrs), 0);
}

static void
bar_read(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK || (rd->mem[0] & 1) != 0) {
		bind_fail(rd, "no memory BAR", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_pio_unmap(rd->regs);
	rd->regs = UDI_NULL_PIO_HANDLE;
	udi_pio_map(regs_mapped, rd->bus_gcb, UDI_PCI_BAR_0, 0, REG_SIZE, reg_list,
		    NELEM(reg_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h);

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_pio_map(intr_mapped, gcb, UDI_PCI_BAR_0, 0, REG_SIZE, intr_list,
		    NELEM(intr_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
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
	if (++rd->n_event_cbs < EVENT_CBS)
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, rd->intr_channel);
	else {
		rd->attempts = ATTEMPTS;
		restart(rd);		/* ready() completes the bind */
	}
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

/* ---- unbind ------------------------------------------------------------- */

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
	udi_channel_close(rd->intr_channel);
	leave_bus(rd);
}

/* Called whenever something ends while an unbind waits. The controller goes
 * off first. A real one has nothing left then, but QEMU's goes on with what it
 * has, and that must not write to memory that was freed. */
static void
teardown(rdata_t *rd)
{
	int i;

	if (rd->io != IO_NONE || rd->hold != 0 || rd->leaving)
		return;
	if (rd->touched) {
		stop_timer(rd);
		if (rd->abort_timer_on)
			udi_timer_cancel(rd->abort_gcb);
		rd->abort_timer_on = rd->touched = rd->tm_on = FALSE;
		rd->phase = P_DOWN;
		rd->drain_left = DRAIN_LIMIT;
		rd->mem[M_ARG] = 0;
		io(rd, IO_DRAIN, L_ENABLE);
		return;
	}
	if (rd->drain_left != 0) {
		if (rd->timer_ms == 0)
			io(rd, IO_DRAIN, L_STAT);
		return;
	}
	for (i = 0; i < SLOTS; i++)
		if (rd->slot[i].state != S_FREE && rd->slot[i].state != S_LOST)
			return;
	rd->leaving = TRUE;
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

	while (rd->n_dma > 0)
		udi_dma_free(rd->dmah[--rd->n_dma]);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->intr_regs);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->aux != NULL)
		udi_mem_free(rd->aux);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	if (rd->abort_gcb != NULL)
		udi_cb_free(rd->abort_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_ufs: unbound: %u commands, %u aborts, %u resets, ",
			 (unsigned)rd->n_cmd, (unsigned)rd->n_abort,
			 (unsigned)rd->n_reset);
	udi_debug_printf("%u lost slots, %u interrupts\n", (unsigned)rd->n_lost,
			 (unsigned)rd->n_intr);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- udi_scsi host adapter ops ------------------------------------------ */

/* Return the commands that their client gave up. */
static void
abort_timer(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	unsigned int i = 0;
	slot_t *s;

	rd->abort_timer_on = FALSE;
	rd->hold++;
	while (i < rd->q_n)
		if (rd->q[i].aborted)
			udi_scsi_io_nak(dequeue(rd, i), UDI_STAT_ABORTED, 0, UDI_OK,
					NULL);
		else
			i++;
	for (s = rd->slot; s < rd->slot + SLOTS; s++)
		if ((s->state == S_READY || s->state == S_RUNNING) &&
		    s->kill == K_HELD)
			s->kill = K_WANTED;
	rd->hold--;
	advance(rd);
}

/* The abort of a command starts a moment after its event. The environment has
 * to take the event back first: env/common/udi_mei.c would otherwise look for
 * it in the wrong region when the command is answered. */
static void
scsi_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_cb_t *orig = cb->params.orig_cb;
	udi_time_t t;
	unsigned int i;
	slot_t *s;

	if (cb->event == UDI_CHANNEL_OP_ABORTED && rd->abort_gcb != NULL) {
		for (i = 0; i < rd->q_n; i++)
			if (UDI_GCB(rd->q[i].cb) == orig)
				rd->q[i].aborted = TRUE;
		for (s = rd->slot; s < rd->slot + SLOTS; s++)
			if ((s->state == S_READY || s->state == S_RUNNING) &&
			    s->cb != NULL && UDI_GCB(s->cb) == orig &&
			    s->kill == K_NONE) {
				s->kill = K_HELD;
				if (s->why == UDI_OK)
					s->why = UDI_STAT_ABORTED;
			}
		if (!rd->abort_timer_on && rd->unbind == NULL) {
			t.seconds = 0;
			t.nanoseconds = ABORT_DELAY * 1000000UL;
			rd->abort_timer_on = TRUE;
			udi_timer_start(abort_timer, rd->abort_gcb, t);
		}
	}
	udi_channel_event_complete(cb, UDI_OK);
}

static void
scsi_bind_req(udi_scsi_bind_cb_t *cb, udi_ubit16_t bind_flags,
	      udi_ubit16_t queue_depth, udi_ubit16_t max_sense_len,
	      udi_ubit16_t aen_buf_size)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	kid_t *k = kid_of(rd, UDI_GCB(cb));

	(void)bind_flags;		/* a unit has one client anyway */
	(void)queue_depth;
	(void)aen_buf_size;
	if (k == NULL || k->bound || rd->dead || rd->unbind != NULL) {
		udi_scsi_bind_ack(cb, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	k->bound = TRUE;
	k->max_sense = max_sense_len;
	cb->events = 0;			/* none is ever sent */
	udi_scsi_bind_ack(cb, 0, UDI_OK);
}

/* Commands that wait fail now, those with the controller are aborted. */
static void
scsi_unbind_req(udi_scsi_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	kid_t *k = kid_of(rd, UDI_GCB(cb));

	if (k == NULL) {
		udi_scsi_unbind_ack(cb);
		return;
	}
	k->bound = FALSE;
	k->unbind = cb;
	rd->hold++;
	flush(rd, k, UDI_STAT_TERMINATED);
	end_running(rd, k, UDI_STAT_TERMINATED, TRUE, FALSE);
	kid_check(rd, k);
	rd->hold--;
	advance(rd);
}

enum { T_NONE, T_IN, T_OUT, T_UNKNOWN };

static udi_ubit32_t
times(udi_ubit32_t n, udi_ubit32_t bytes)
{
	return n > 0xFFFFFFFFUL / bytes ? 0xFFFFFFFFUL : n * bytes;
}

/* Which way does this CDB move data, and how much at most? The answers follow
 * SPC and SBC. They matter: QEMU's controller moves the whole buffer whatever
 * the CDB says, believes the CDB about the direction, and QEMU crashes if there
 * is no buffer for a command that has data. */
static int
transfer(const udi_ubit8_t *c, udi_ubit32_t block, udi_ubit32_t *len)
{
	*len = 0;
	switch (c[0]) {
	case 0x00: case 0x01:			/* TEST UNIT READY, REZERO */
	case 0x16: case 0x17:			/* RESERVE, RELEASE */
	case 0x1B: case 0x1E:			/* START STOP, PREVENT REMOVAL */
	case 0x2B: case 0x34: case 0x90:	/* SEEK, PRE-FETCH */
	case 0x35: case 0x91:			/* SYNCHRONIZE CACHE */
	case 0x56: case 0x57:			/* RESERVE, RELEASE (10) */
		return T_NONE;
	case 0x08: case 0x0A:			/* READ, WRITE (6) */
		*len = times(c[4] != 0 ? c[4] : 256, block);
		return c[0] == 0x08 ? T_IN : T_OUT;
	case 0x28: case 0x2A: case 0x2E:	/* READ, WRITE, AND VERIFY (10) */
		*len = times(be16(c + 7), block);
		return c[0] == 0x28 ? T_IN : T_OUT;
	case 0xA8: case 0xAA: case 0xAE:	/* (12) */
		*len = times(be32(c + 6), block);
		return c[0] == 0xA8 ? T_IN : T_OUT;
	case 0x88: case 0x8A: case 0x8E:	/* (16) */
		*len = times(be32(c + 10), block);
		return c[0] == 0x88 ? T_IN : T_OUT;
	case 0x2F: case 0xAF: case 0x8F:	/* VERIFY: BYTCHK 0, 1 or 3 */
		if ((c[1] & 0x02) == 0)
			return T_NONE;
		*len = c[1] & 0x04 ? 1 : c[0] == 0x2F ? be16(c + 7) :
		       be32(c + (c[0] == 0xAF ? 6 : 10));
		*len = times(*len, block);
		return T_OUT;
	case 0x41: case 0x93:			/* WRITE SAME: NDOB */
		if (c[1] & 0x01)
			return T_NONE;
		*len = block;
		return T_OUT;
	case 0x03: case 0x1A:			/* REQUEST SENSE, MODE SENSE (6) */
		*len = c[4];
		return T_IN;
	case 0x15:				/* MODE SELECT (6) */
		*len = c[4];
		return T_OUT;
	case 0x12: case 0x1C:			/* INQUIRY, RECEIVE DIAGNOSTIC */
		*len = be16(c + 3);
		return T_IN;
	case 0x1D:				/* SEND DIAGNOSTIC */
		*len = be16(c + 3);
		return T_OUT;
	case 0x25:				/* READ CAPACITY (10) */
		*len = 8;
		return T_IN;
	case 0x37: case 0x43: case 0x46:	/* DEFECT DATA, TOC, CONFIGURATION */
	case 0x4A: case 0x4D: case 0x51:	/* EVENT STATUS, LOG SENSE, DISC */
	case 0x5A: case 0x5E:			/* MODE SENSE, RESERVE IN (10) */
		*len = be16(c + 7);
		return T_IN;
	case 0x42: case 0x4C: case 0x55:	/* UNMAP, LOG and MODE SELECT (10) */
		*len = be16(c + 7);
		return T_OUT;
	case 0x3B: case 0x3C:			/* WRITE, READ BUFFER */
		*len = be32(c + 5) & 0xFFFFFFUL;
		return c[0] == 0x3C ? T_IN : T_OUT;
	case 0x5F:				/* PERSISTENT RESERVE OUT */
		*len = be32(c + 5);
		return T_OUT;
	case 0x9E:				/* SERVICE ACTION IN (16) */
		*len = be32(c + 10);
		return T_IN;
	case 0xA0: case 0xA3:			/* REPORT LUNS, MAINTENANCE IN */
		*len = be32(c + 6);
		return T_IN;
	case 0xA2: case 0xB5:			/* SECURITY PROTOCOL: INC_512 */
		*len = times(be32(c + 6), c[4] & 0x80 ? 512 : 1);
		return c[0] == 0xA2 ? T_IN : T_OUT;
	case 0xAD: case 0xBD:			/* DISC STRUCTURE, MECHANISM */
		*len = be16(c + 8);
		return T_IN;
	default:
		return T_UNKNOWN;
	}
}

static int
cdb_length(udi_ubit8_t opcode)
{
	switch (opcode >> 5) {
	case 1:
	case 2:
		return 10;
	case 4:
		return 16;
	case 5:
		return 12;
	default:
		return 6;
	}
}

/* Can the controller have this command? *len: the bytes to transfer */
static udi_status_t
check(const udi_scsi_io_cb_t *cb, const kid_t *k, udi_ubit32_t *len)
{
	udi_ubit16_t dir = cb->flags & (UDI_SCSI_DATA_IN | UDI_SCSI_DATA_OUT);
	udi_size_t room = dir != 0 && cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_ubit8_t c[16];
	int way;

	if (cb->cdb_len < 6 || cb->cdb_len > 16 ||
	    cb->cdb_len < cdb_length(cb->cdb_ptr[0]) ||
	    dir == (UDI_SCSI_DATA_IN | UDI_SCSI_DATA_OUT))
		return UDI_STAT_NOT_UNDERSTOOD;
	udi_memset(c, 0, sizeof c);
	udi_memcpy(c, cb->cdb_ptr, cb->cdb_len);
	way = transfer(c, k->block, len);
	/* FORMAT UNIT with a parameter list has no length in the CDB */
	if (way == T_UNKNOWN)
		return room != 0 || (c[0] == 0x04 && (c[1] & 0x10)) ?
		       UDI_STAT_NOT_SUPPORTED : UDI_OK;
	if (*len == 0)
		return UDI_OK;
	if (*len > MAX_XFER)
		return UDI_STAT_NOT_SUPPORTED;
	if (dir != (way == T_IN ? UDI_SCSI_DATA_IN : UDI_SCSI_DATA_OUT) || room < *len)
		return UDI_STAT_NOT_UNDERSTOOD;
	return UDI_OK;
}

static void
scsi_io_req(udi_scsi_io_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	kid_t *k = kid_of(rd, UDI_GCB(cb));
	udi_ubit32_t len = 0;
	udi_status_t st;

	if (k == NULL)
		st = UDI_SCSI_STAT_NOT_PRESENT;
	else if (!k->bound || rd->unbind != NULL)
		st = UDI_STAT_TERMINATED;
	else if (rd->dead)
		st = UDI_STAT_HW_PROBLEM;
	else {
		st = check(cb, k, &len);
		if (st == UDI_OK && rd->q_n == QUEUE)
			st = UDI_STAT_BUSY;
	}
	if (st != UDI_OK) {
		udi_scsi_io_nak(cb, st, 0, UDI_OK, NULL);
		return;
	}
	rd->q[rd->q_n].cb = cb;
	rd->q[rd->q_n].len = len;
	rd->q[rd->q_n++].aborted = FALSE;
	advance(rd);
	/* A command that waits for a lost slot needs the timer. */
	if (rd->q_n != 0 && !rd->dead && rd->unbind == NULL)
		start_timer(rd, TICK);
}

static void
scsi_ctl_req(udi_scsi_ctl_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	kid_t *k = kid_of(rd, UDI_GCB(cb));
	udi_status_t st = UDI_OK;

	switch (cb->ctrl_func) {
	case UDI_SCSI_CTL_ABORT_TASK_SET:
	case UDI_SCSI_CTL_CLEAR_TASK_SET:
	case UDI_SCSI_CTL_LUN_RESET:
	case UDI_SCSI_CTL_TGT_RESET:
	case UDI_SCSI_CTL_BUS_RESET:
		break;
	default:			/* CLEAR_ACA, SET_QUEUE_DEPTH */
		st = UDI_STAT_NOT_SUPPORTED;
	}
	if (k == NULL || !k->bound)
		st = UDI_SCSI_STAT_NOT_PRESENT;
	else if (rd->dead || rd->unbind != NULL)
		st = UDI_SCSI_CTL_STAT_FAILED;
	else if (rd->ctl_n == CTL_QUEUE)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_scsi_ctl_ack(cb, st);
		return;
	}
	rd->ctl_q[rd->ctl_n++] = cb;
	advance(rd);
}

static void
scsi_event_res(udi_scsi_event_cb_t *cb)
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
attr32(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t v)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, v);
	a->attr_length = sizeof (udi_ubit32_t);
	a->attr_type = UDI_ATTR_UBIT32;
}

/* n characters of INQUIRY data without trailing blanks */
static void
attr_text(udi_instance_attr_list_t *a, const char *name, const udi_ubit8_t *p,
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

#define N_ATTR	10

static void
report(rdata_t *rd, unsigned int lun, udi_enumerate_cb_t *cb)
{
	udi_instance_attr_list_t *a = cb->attr_list;
	const udi_ubit8_t *inq = rd->aux->kid[lun].inq;

	attr32(a++, "scsi_bus", 0);
	attr32(a++, "scsi_target", 0);
	udi_strcpy(a->attr_name, "scsi_lun");
	udi_memset(a->attr_value, 0, 8);
	a->attr_value[1] = (udi_ubit8_t)lun;	/* peripheral device addressing */
	a->attr_length = 8;
	a->attr_type = UDI_ATTR_ARRAY8;
	a++;
	attr32(a++, "scsi_dev_type", inq[0] & 0x1F);
	attr32(a++, "scsi_dev_pqual", 0);
	attr_text(a++, "scsi_vendor_id", inq + 8, 8);
	attr_text(a++, "scsi_product_id", inq + 16, 16);
	attr_text(a++, "scsi_product_rev", inq + 32, 4);
	attr_text(a++, "identifier", inq + 8, 28);	/* all three */
	udi_strcpy(a->attr_name, "address_locator");
	a->attr_length = (udi_ubit8_t)(1 + udi_snprintf((char *)a->attr_value, 8,
							"%d", (int)lun));
	a->attr_type = UDI_ATTR_STRING;
	cb->attr_valid_length = N_ATTR;
	cb->child_ID = lun;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_SCSI);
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
		while (rd->aux != NULL && !rd->dead && rd->enum_pos < UNITS)
			if (rd->aux->kid[rd->enum_pos++].used) {
				report(rd, rd->enum_pos - 1U, cb);
				return;
			}
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:
		if (rd->enum_new != NULL || rd->unbind != NULL)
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
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_enumerate_cb_t *e = rd->enum_new;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->bus_gcb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->enum_new = NULL;
	if (e != NULL)
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	rd->hold++;
	rd->unbind = cb;
	flush(rd, NULL, UDI_STAT_TERMINATED);
	while (rd->ctl_n > 0)
		ctl_answer(rd, UDI_STAT_TERMINATED);
	end_running(rd, NULL, UDI_STAT_TERMINATED, FALSE, FALSE);
	rd->hold--;
	teardown(rd);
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
