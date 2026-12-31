/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_pvscsi/pvscsi.c -- UDI driver for VMware's paravirtual SCSI
 * adapter, a udi_scsi host adapter (HD). PROVENANCE.md names the sources of
 * the register and descriptor layouts. One region, strict C90.
 *
 * The adapter has one page of request descriptors, one of completions, one
 * of hot-plug messages and one with the ring indices. Up to SLOTS commands
 * are with the adapter at a time, for any targets. Each slot has its own
 * bounce buffer of MAX_XFER bytes. More commands wait in the driver.
 *
 * Targets 0 to TARGETS-1 get an INQUIRY at bind. Those that answer become
 * children. The adapter only has LUN 0. A hot-plug message adds or removes a
 * child later, if the adapter offers messages.
 *
 * CDBs go to the target as they are, writes included. Access policy belongs
 * to the peripheral driver.
 *
 * Every command has a deadline. When it passes, the driver aborts the
 * command. If that does not bring it back within GRACE ms, it resets the
 * adapter, which ends all commands, and sets up the rings again. Aborts by
 * the client, its control requests and its unbind work the same way: each
 * marks the commands with the status they are to end with, and has the reset
 * as last resort. So a slot's memory is never reused, nor freed, while the
 * adapter could still write to it.
 *
 * While commands are outstanding a timer looks at the completion ring as
 * well, so a lost interrupt costs two ticks at most.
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

/* ---- the adapter ----------------------------------------------------------- */

#define R_COMMAND	0x0000
#define R_COMMAND_DATA	0x0004
#define R_COMMAND_STATUS 0x0008
#define R_INTR_STATUS	0x100C	/* write 1 to clear */
#define R_INTR_MASK	0x2010	/* 1: enabled */
#define R_KICK_NON_RW	0x3014
#define R_KICK_RW	0x4018
#define REG_SIZE	0x5000

#define CMD_ADAPTER_RESET	1
#define CMD_SETUP_RINGS		3
#define CMD_RESET_BUS		4
#define CMD_RESET_DEVICE	5
#define CMD_ABORT		6
#define CMD_SETUP_MSG_RING	8
#define CMD_FAILED		0xFFFFFFFFUL	/* in R_COMMAND_STATUS */

#define INTR_CMPL	0x3
#define INTR_MSG	0xC
#define INTR_ALL	(INTR_CMPL | INTR_MSG)

/* words that follow CMD_SETUP_RINGS and CMD_SETUP_MSG_RING */
#define RINGS_WORDS	(2 + 2 + 2 * 32 + 2 * 32)
#define MSG_WORDS	(2 + 2 * 16)

/* the ring state page */
#define RS_REQ_PROD	0
#define RS_CMP_PROD	12
#define RS_CMP_CONS	16
#define RS_MSG_PROD	128
#define RS_MSG_CONS	132

/* request descriptor */
#define REQ_SIZE	128
#define REQ_CONTEXT	0	/* 64 bits, like the next three */
#define REQ_DATA	8
#define REQ_DATA_LEN	16
#define REQ_SENSE	24
#define REQ_SENSE_LEN	32
#define REQ_FLAGS	36
#define REQ_CDB		40
#define REQ_CDB_LEN	56
#define REQ_TAG		65
#define REQ_TARGET	67
#define  F_SG_LIST	0x01
#define  F_DIR_NONE	0x04
#define  F_DIR_IN	0x08
#define  F_DIR_OUT	0x10

/* completion descriptor */
#define CMP_SIZE	32
#define CMP_CONTEXT	0
#define CMP_DATA_LEN	8
#define CMP_SENSE_LEN	16
#define CMP_HOST	20	/* adapter status, 16 bits */
#define CMP_SCSI	22	/* SCSI status, 16 bits */

/* adapter status */
#define HOST_OK			0x00
#define HOST_LINKED_OK		0x0A
#define HOST_LINKED_FLAG_OK	0x0B
#define HOST_UNDERRUN		0x0C
#define HOST_NO_SELECTION	0x11
#define HOST_DATARUN		0x12	/* over- or underrun */
#define HOST_BUS_FREE		0x13
#define HOST_PHASE		0x14
#define HOST_SENSE_FAILED	0x1B
#define HOST_NO_RESPONSE	0x21
#define HOST_SENT_RESET		0x22
#define HOST_GOT_RESET		0x23
#define HOST_BUS_RESET		0x25
#define HOST_ABORTED		0x26
#define HOST_PARITY		0x34

/* hot-plug message */
#define MSG_SIZE	128
#define MSG_TYPE	0
#define MSG_BUS		4
#define MSG_TARGET	8
#define MSG_LUN		12	/* 8 bytes, the number in the second */
#define  MSG_ADDED	0
#define  MSG_REMOVED	1

#define PAGE		4096UL
#define REQ_ENTRIES	(PAGE / REQ_SIZE)
#define CMP_ENTRIES	(PAGE / CMP_SIZE)
#define MSG_ENTRIES	(PAGE / MSG_SIZE)

/* ---- the driver ------------------------------------------------------------- */

#define TARGETS		64
#define KIDS		16	/* children at a time */
#define SLOTS		8	/* fewer than any ring has entries */
#define QUEUE		48	/* commands waiting for a slot */
#define CTL_QUEUE	8
#define MAX_XFER	65536UL
#define SG_MAX		16
#define SENSE_MAX	128
#define SENSE_DEFAULT	18
#define INQ_LEN		36
#define PROBE_TRIES	3

#define TICK		100	/* ms */
#define GRACE		1000	/* ms from an abort or reset to the next step */
#define ABORT_DELAY	1	/* ms, see scsi_channel_event_ind() */
#define DEF_TIMEOUT	30000	/* ms, if the client gives none */
#define PROBE_TIMEOUT	5000

#define EVENT_CBS	2

/* DMA memory: the four ring pages, the slots' control page, then data */
enum { D_STATE, D_REQ, D_CMP, D_MSG, D_CTL, D_DATA };
#define DMA_BLOCKS	(D_DATA + SLOTS)

/* a slot's part of the control page: sense data, then the segment list */
#define CTL_SIZE	512
#define CTL_SG		256
#define SG_SIZE		16	/* 64-bit address, length, flags */

/* ---- PIO -------------------------------------------------------------------- */

/* words of the trans memory */
#define M_CMD		0
#define M_COUNT		1	/* data words of the command */
#define M_STATUS	2	/* out */
#define M_DATA		3
#define M_WORDS		(M_DATA + RINGS_WORDS)

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* register <- memory at R6, and back */
#define LDM(r)		{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STM(r)		{ UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
#define PUT_STATUS	IN(R1, R_COMMAND_STATUS), IMM(R6, M_STATUS * 4), STM(R1)

#define L_COMMAND	1	/* M_CMD with M_COUNT words */
#define L_KICK_RW	2
#define L_KICK		3
#define L_RESET		4	/* interrupts off, adapter reset */
#define L_UNMASK	5

static udi_pio_trans_t reg_list[] = {
	LABEL(L_COMMAND),
	IMM(R6, M_CMD * 4), LDM(R1), OUT(R1, R_COMMAND),
	IMM(R6, M_COUNT * 4), LDM(R2),
	IMM(R6, M_DATA * 4),
	LABEL(10),
	SKIPNZ(R2), BR(11),
	LDM(R1), OUT(R1, R_COMMAND_DATA),
	ADDI(R6, 4), ADDI(R2, 0xFFFF),			/* -1 */
	BR(10),
	LABEL(11),
	PUT_STATUS,
	ENDI(0),
	LABEL(L_KICK_RW),
	IMM(R0, 0), OUT(R0, R_KICK_RW),
	ENDI(0),
	LABEL(L_KICK),
	IMM(R0, 0), OUT(R0, R_KICK_NON_RW),
	ENDI(0),
	LABEL(L_RESET),
	IMM(R0, 0), OUT(R0, R_INTR_MASK),
	IMM(R0, CMD_ADAPTER_RESET), OUT(R0, R_COMMAND),
	IMM(R0, INTR_ALL), OUT(R0, R_INTR_STATUS),
	PUT_STATUS,
	ENDI(0),
	LABEL(L_UNMASK),
	IMM(R0, INTR_ALL), OUT(R0, R_INTR_STATUS), OUT(R0, R_INTR_MASK),
	ENDI(0)
};

/* Interrupt preprocessing: clear what is pending. Nothing, or all ones from
 * an adapter that is gone: not ours. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_INTR_STATUS),
	SKIPNZ(R0), BR(9),
	{ UDI_PIO_STORE + UDI_PIO_DIRECT + R1, B4, R0 },
	ADDI(R1, 1),
	SKIPNZ(R1), BR(9),
	OUT(R0, R_INTR_STATUS),
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

/* configuration space: the first two BARs */
static udi_pio_trans_t bar_list[] = {
	IN(R1, 0x10), IMM(R6, 0), STM(R1),
	IN(R1, 0x14), IMM(R6, 4), STM(R1),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

/* a target, from its INQUIRY data to the release of the child */
typedef struct {
	udi_boolean_t	used;
	udi_boolean_t	reported;	/* the management agent knows it */
	udi_boolean_t	bound;
	udi_boolean_t	gone;		/* the target was removed */
	udi_boolean_t	removed;	/* and the agent was told */
	udi_boolean_t	released;
	udi_ubit8_t	target;
	udi_ubit8_t	inq[INQ_LEN];
	udi_ubit16_t	max_sense;
	udi_ubit32_t	id;		/* child_ID, never used twice */
	udi_scsi_bind_cb_t *unbind;	/* waits for the kid's commands */
} kid_t;

/* COPYING: over for the adapter, in udi_buf_write() */
enum { S_FREE, S_RUNNING, S_COPYING };
/* how far a running command that must end has come. HELD: abort_timer() goes
 * on with it */
enum { K_NONE, K_HELD, K_WANTED, K_SENT };

typedef struct {
	udi_ubit8_t	state, kill;
	udi_ubit8_t	target;
	udi_ubit8_t	scsi_status;
	udi_boolean_t	ctl;		/* the control request waits for it */
	udi_status_t	why;		/* for the client if it is killed */
	kid_t		*kid;		/* NULL: the driver's own INQUIRY */
	udi_scsi_io_cb_t *cb;
	udi_ubit32_t	seq;
	udi_ubit32_t	context;	/* what the adapter calls it */
	udi_ubit32_t	left;		/* ms */
	udi_ubit32_t	len;
	udi_ubit8_t	*ctl_mem, *data;
	udi_ubit32_t	ctl_bus, data_bus, first_len;
} slot_t;

/* a command that waits for a slot */
typedef struct {
	udi_scsi_io_cb_t *cb;
	udi_boolean_t	aborted;	/* abort_timer() returns it */
} waiting_t;

/* the trans list that is running, and what follows it */
enum { IO_NONE, IO_BARS, IO_KICK, IO_ABORT, IO_CTL, IO_QUIET,
       /* a reset, in this order */
       IO_RESET, IO_RINGS, IO_MSG_ASK, IO_MSG_RING, IO_UNMASK };

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb, *abort_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t regs;		/* first the configuration space */
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_ubit32_t	bar;
	udi_ubit32_t	*mem;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;

	udi_ubit8_t	n_dma;
	udi_dma_handle_t dmah[DMA_BLOCKS];
	udi_ubit8_t	*ring[D_CTL];
	udi_ubit32_t	ring_bus[D_CTL];
	udi_ubit32_t	req_prod, cmp_cons, msg_cons, seq;

	int		io;
	udi_boolean_t	touched;	/* the adapter needs a last reset */
	udi_boolean_t	up;		/* the rings work */
	udi_boolean_t	dead;		/* and will not again */
	udi_boolean_t	want_reset;
	udi_boolean_t	kick, kick_rw;
	udi_boolean_t	msgs;		/* there is a message ring */
	udi_boolean_t	timer_on, abort_timer_on;
	udi_boolean_t	seen;		/* completions at the last tick */

	slot_t		slot[SLOTS];
	udi_ubit8_t	n_running;
	waiting_t	q[QUEUE];
	udi_ubit8_t	q_n;

	udi_scsi_ctl_cb_t *ctl_q[CTL_QUEUE];	/* the first one runs */
	udi_ubit8_t	ctl_n;
	udi_boolean_t	ctl_on;
	udi_ubit8_t	ctl_cmd;	/* adapter command to send for it */
	udi_ubit32_t	ctl_left;	/* ms */

	udi_ubit8_t	probe[TARGETS];	/* tries left; 0: nothing to do */
	udi_ubit32_t	next_id;
	kid_t		kid[KIDS];
	udi_ubit8_t	enum_pos;
	udi_boolean_t	enum_scan;
	udi_enumerate_cb_t *enum_new;	/* parked until there is news */

	udi_mgmt_cb_t	*unbind;
	udi_boolean_t	leaving;	/* the slots are free, the rest follows */
	udi_ubit32_t	n_intr, n_cmd, n_abort, n_reset, n_late;
} rdata_t;

/* the size every environment can allocate */
typedef char rdata_fits[sizeof (rdata_t) <= 4000 ? 1 : -1];

static void advance(rdata_t *rd);
static void teardown(rdata_t *rd);
static void bind_fail(rdata_t *rd, const char *why, udi_status_t st);
static void bars_read(rdata_t *rd, udi_status_t st);
static void enum_notify(rdata_t *rd);

/* ---- shared memory ------------------------------------------------------------ */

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

static udi_ubit32_t
be16(const udi_ubit8_t *b)
{
	return (udi_ubit32_t)b[0] << 8 | b[1];
}

static void
put32(udi_ubit8_t *b, udi_ubit32_t v)
{
	b[0] = (udi_ubit8_t)(v & 0xFF);
	b[1] = (udi_ubit8_t)(v >> 8 & 0xFF);
	b[2] = (udi_ubit8_t)(v >> 16 & 0xFF);
	b[3] = (udi_ubit8_t)(v >> 24 & 0xFF);
}

/* A ring index goes in and out as one word: the adapter may look at any time.
 * The union puts its bytes in order on any processor. */
typedef union {
	udi_ubit8_t	b[4];
	udi_ubit32_t	w;
} index_t;

static udi_ubit32_t
get_index(rdata_t *rd, unsigned int at)
{
	index_t u;

	udi_dma_mem_barrier(rd->dmah[D_STATE]);
	u.w = *(volatile udi_ubit32_t *)(void *)(rd->ring[D_STATE] + at);
	udi_dma_mem_barrier(rd->dmah[D_STATE]);
	return le32(u.b);
}

static void
set_index(rdata_t *rd, unsigned int at, udi_ubit32_t v)
{
	index_t u;

	put32(u.b, v);
	udi_dma_mem_barrier(rd->dmah[D_STATE]);
	*(volatile udi_ubit32_t *)(void *)(rd->ring[D_STATE] + at) = u.w;
	udi_dma_mem_barrier(rd->dmah[D_STATE]);
}

/* ---- the engine: one trans list at a time ---------------------------------------- */

static void io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		    udi_ubit16_t result);

/* It may be over before this returns: nothing after it. */
static void
io(rdata_t *rd, int what, udi_index_t label)
{
	udi_assert(rd->io == IO_NONE);
	rd->io = what;
	udi_pio_trans(io_done, rd->io_gcb, rd->regs, label, NULL, rd->mem);
}

static void
command(rdata_t *rd, int what, udi_ubit32_t cmd, udi_ubit32_t words)
{
	rd->mem[M_CMD] = cmd;
	rd->mem[M_COUNT] = words;
	io(rd, what, L_COMMAND);
}

static void
start_reset(rdata_t *rd)
{
	rd->up = FALSE;
	rd->want_reset = FALSE;
	rd->touched = TRUE;
	io(rd, IO_RESET, L_RESET);
}

/* Send what waits for the adapter. New requests go first: an abort can only
 * find a command that the adapter has taken. */
static void
run(rdata_t *rd)
{
	udi_ubit32_t *data = rd->mem + M_DATA;
	slot_t *s;
	int i;

	if (rd->io != IO_NONE || !rd->up)
		return;
	if (rd->want_reset) {
		start_reset(rd);
		return;
	}
	if (rd->kick_rw) {
		rd->kick_rw = FALSE;
		io(rd, IO_KICK, L_KICK_RW);
		return;
	}
	if (rd->kick) {
		rd->kick = FALSE;
		io(rd, IO_KICK, L_KICK);
		return;
	}
	/* The oldest first: QEMU waits for the I/O of a command that it aborts,
	 * and with that for what is before it in the queue of a slow disk. */
	for (s = NULL, i = 0; i < SLOTS; i++) {
		slot_t *o = &rd->slot[i];

		if (o->state == S_RUNNING && o->kill == K_WANTED &&
		    (s == NULL || rd->seq - o->seq > rd->seq - s->seq))
			s = o;
	}
	if (s != NULL) {
		s->kill = K_SENT;
		s->left = GRACE;
		rd->n_abort++;
		data[0] = s->context;
		data[1] = 0;
		data[2] = s->target;
		data[3] = 0;
		command(rd, IO_ABORT, CMD_ABORT, 4);
		return;
	}
	if (rd->ctl_cmd != 0) {
		udi_ubit32_t cmd = rd->ctl_cmd;
		chan_t *ch = UDI_GCB(rd->ctl_q[0])->context;

		rd->ctl_cmd = 0;
		if (cmd == CMD_RESET_BUS) {
			command(rd, IO_CTL, cmd, 0);
			return;
		}
		data[0] = data[1] = data[2] = 0;	/* and LUN 0 */
		for (i = 0; i < KIDS; i++)
			if (rd->kid[i].used && rd->kid[i].id == ch->child_ID)
				data[0] = rd->kid[i].target;
		command(rd, IO_CTL, cmd, 3);
	}
}

/* ---- the timer --------------------------------------------------------------------- */

static void tick(udi_cb_t *gcb);

static void
start_timer(rdata_t *rd)
{
	udi_time_t t;

	if (rd->timer_on)
		return;
	t.seconds = 0;
	t.nanoseconds = TICK * 1000000UL;
	rd->timer_on = TRUE;
	udi_timer_start(tick, rd->timer_gcb, t);
}

static void
stop_timers(rdata_t *rd)
{
	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	if (rd->abort_timer_on)
		udi_timer_cancel(rd->abort_gcb);
	rd->timer_on = rd->abort_timer_on = FALSE;
}

/* ---- the end of a command -------------------------------------------------------------- */

static kid_t *
kid_of(rdata_t *rd, udi_cb_t *gcb)
{
	chan_t *ch = gcb->context;
	int i;

	for (i = 0; i < KIDS; i++)
		if (rd->kid[i].used && rd->kid[i].id == ch->child_ID)
			return &rd->kid[i];
	return NULL;
}

static void
kid_free(kid_t *k)
{
	if (k->released && !k->bound && k->unbind == NULL)
		k->used = FALSE;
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
		if (rd->slot[i].state != S_FREE && rd->slot[i].kid == k)
			return;
	for (i = 0; i < rd->ctl_n; i++)
		if (kid_of(rd, UDI_GCB(rd->ctl_q[i])) == k)
			return;
	k->unbind = NULL;
	kid_free(k);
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
	rd->ctl_on = FALSE;
	rd->ctl_cmd = 0;
	for (i = 0; i < SLOTS; i++)
		rd->slot[i].ctl = FALSE;
	udi_scsi_ctl_ack(cb, st);
	if (k != NULL)
		kid_check(rd, k);
}

static void
ctl_check(rdata_t *rd)
{
	int i;

	if (!rd->ctl_on || rd->ctl_cmd != 0 || rd->io == IO_CTL)
		return;
	for (i = 0; i < SLOTS; i++)
		if (rd->slot[i].state != S_FREE && rd->slot[i].ctl)
			return;
	ctl_answer(rd, UDI_OK);
}

/* The slot's client has its answer. */
static void
slot_free(rdata_t *rd, slot_t *s)
{
	kid_t *k = s->kid;

	s->state = S_FREE;
	s->cb = NULL;
	s->kid = NULL;
	if (k != NULL)
		kid_check(rd, k);
	ctl_check(rd);
	advance(rd);
}

static void
slot_nak(rdata_t *rd, slot_t *s, udi_status_t st, udi_ubit8_t scsi_status,
	 udi_status_t sense_status, udi_buf_t *sense)
{
	udi_scsi_io_nak(s->cb, st, scsi_status, (udi_ubit8_t)sense_status, sense);
	slot_free(rd, s);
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

	slot_nak(rd, s, UDI_SCSI_STAT_NONZERO_STATUS_BYTE, s->scsi_status, UDI_OK,
		 buf);
}

static void
data_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	slot_t *s = copying_slot(rd, gcb);

	s->cb->data_buf = buf;
	udi_scsi_io_ack(s->cb);
	slot_free(rd, s);
}

static udi_status_t
host_status(udi_ubit32_t host)
{
	switch (host) {
	case HOST_NO_SELECTION:
		return UDI_SCSI_STAT_SELECTION_TIMEOUT;
	case HOST_NO_RESPONSE:
		return UDI_STAT_NOT_RESPONDING;
	case HOST_BUS_FREE:
		return UDI_SCSI_STAT_UNEXPECTED_BUS_FREE;
	case HOST_PHASE:
		return UDI_SCSI_STAT_DEVICE_PHASE_ERROR;
	case HOST_PARITY:
		return UDI_SCSI_STAT_DEVICE_PARITY_ERROR;
	case HOST_ABORTED:
		return UDI_SCSI_STAT_HD_ABORTED;
	case HOST_SENT_RESET:
	case HOST_GOT_RESET:
	case HOST_BUS_RESET:
		return UDI_SCSI_STAT_ABORTED_RMT_BUS_RESET;
	default:
		return UDI_STAT_HW_PROBLEM;
	}
}

/* QEMU says that a transfer was short but not how short: the byte count of
 * its completion is always 0. Commands that return a parameter list have the
 * length in its header, and the most they send in the CDB. 0 if this is none
 * of them, or it makes no sense. The buffer was cleared before, and has room
 * for the header. */
static udi_ubit32_t
told_length(const udi_ubit8_t *cdb, const udi_ubit8_t *d, udi_ubit32_t len)
{
	udi_ubit32_t n, max;

	switch (cdb[0]) {
	case 0x03:			/* REQUEST SENSE */
		n = 8 + (udi_ubit32_t)d[7];
		max = cdb[4];
		break;
	case 0x12:			/* INQUIRY: a page or the standard data */
		n = cdb[1] & 1 ? 4 + be16(d + 2) : 5 + (udi_ubit32_t)d[4];
		max = be16(cdb + 3);
		break;
	case 0x1A:			/* MODE SENSE(6) */
		n = 1 + (udi_ubit32_t)d[0];
		max = cdb[4];
		break;
	case 0x25:			/* READ CAPACITY(10) */
		n = max = 8;
		break;
	case 0x43:			/* READ TOC/PMA/ATIP */
	case 0x4A:			/* GET EVENT STATUS NOTIFICATION */
	case 0x51:			/* READ DISC INFORMATION */
	case 0x5A:			/* MODE SENSE(10) */
		n = 2 + be16(d);
		max = be16(cdb + 7);
		break;
	case 0x46:			/* GET CONFIGURATION */
		n = be16(d) == 0 ? 4 + be16(d + 2) : 0;
		max = be16(cdb + 7);
		break;
	case 0x9E:			/* READ CAPACITY(16) */
		n = (cdb[1] & 0x1F) == 0x10 ? 32 : 0;
		max = be16(cdb + 10) != 0 ? 32 : be16(cdb + 12);
		break;
	case 0xA0:			/* REPORT LUNS */
		n = be16(d) == 0 ? 8 + be16(d + 2) : 0;
		max = be16(cdb + 6) != 0 ? n : be16(cdb + 8);
		break;
	default:
		n = max = 0;
	}
	if (n > max)
		n = max;
	return n < len ? n : 0;
}

static void probe_done(rdata_t *rd, slot_t *s, udi_status_t st,
		       udi_ubit8_t scsi_status);

/* The adapter has answered: c is a copy of its completion. */
static void
finished(rdata_t *rd, slot_t *s, const udi_ubit8_t *c)
{
	udi_ubit32_t host = le16(c + CMP_HOST);
	udi_ubit32_t got = le32(c + CMP_DATA_LEN);
	udi_ubit32_t n = le32(c + CMP_SENSE_LEN), max;
	udi_scsi_io_cb_t *cb = s->cb;
	udi_status_t st;

	rd->n_running--;
	s->scsi_status = c[CMP_SCSI];
	udi_dma_mem_barrier(rd->dmah[D_CTL]);
	udi_dma_mem_barrier(rd->dmah[D_DATA + (s - rd->slot)]);
	switch (host) {
	case HOST_OK:
	case HOST_LINKED_OK:
	case HOST_LINKED_FLAG_OK:
	case HOST_UNDERRUN:
	case HOST_DATARUN:
	case HOST_SENSE_FAILED:
		st = UDI_OK;
		break;
	default:
		st = s->why != UDI_OK ? s->why : host_status(host);
	}
	if (s->kid == NULL) {
		probe_done(rd, s, st, s->scsi_status);
		return;
	}
	s->state = S_COPYING;
	if (st != UDI_OK) {
		slot_nak(rd, s, st, 0, UDI_OK, NULL);
		return;
	}
	if (s->scsi_status != 0 || host == HOST_SENSE_FAILED) {
		max = s->kid->max_sense != 0 ? s->kid->max_sense : SENSE_DEFAULT;
		if (max > SENSE_MAX)
			max = SENSE_MAX;
		if (n > max)
			n = max;
		if (n == 0 || host == HOST_SENSE_FAILED) {
			slot_nak(rd, s, UDI_SCSI_STAT_NONZERO_STATUS_BYTE,
				 s->scsi_status, host == HOST_SENSE_FAILED ?
				 UDI_STAT_HW_PROBLEM : UDI_OK, NULL);
			return;
		}
		/* may call back before it returns: nothing after this */
		udi_buf_write(sense_copied, UDI_GCB(cb), s->ctl_mem, n, NULL, 0,
			      0, rd->path);
		return;
	}
	if (le32(c + CMP_DATA_LEN + 4) != 0 || got > s->len)
		got = 0;
	if (got == 0 && (host == HOST_DATARUN || host == HOST_UNDERRUN)) {
		if (cb->flags & UDI_SCSI_DATA_IN)
			got = told_length(cb->cdb_ptr, s->data, s->len);
		if (got == 0) {
			slot_nak(rd, s, UDI_STAT_DATA_OVERRUN, 0, UDI_OK, NULL);
			return;
		}
	} else if (host == HOST_DATARUN && got == s->len) {
		slot_nak(rd, s, UDI_STAT_DATA_OVERRUN, 0, UDI_OK, NULL);
		return;
	}
	if (got == 0)
		got = s->len;
	if (cb->flags & UDI_SCSI_DATA_OUT && got < s->len) {
		slot_nak(rd, s, UDI_STAT_DATA_UNDERRUN, 0, UDI_OK, NULL);
		return;
	}
	if (!(cb->flags & UDI_SCSI_DATA_IN) || s->len == 0) {
		udi_scsi_io_ack(cb);
		slot_free(rd, s);
		return;
	}
	/* replaces the whole buffer, so a short transfer shortens it */
	udi_buf_write(data_copied, UDI_GCB(cb), s->data, got, cb->data_buf, 0,
		      s->len, rd->path);
}

/* Take what is on the completion ring. */
static udi_ubit32_t
harvest(rdata_t *rd)
{
	udi_ubit8_t c[CMP_SIZE];
	udi_ubit32_t n, waiting, context;
	slot_t *s;

	/* A finished command can start others and get here again. So the
	 * consumer index moves before anything is finished. */
	for (n = 0; n < CMP_ENTRIES; n++) {
		waiting = get_index(rd, RS_CMP_PROD) - rd->cmp_cons;
		if (waiting == 0)
			break;
		if (waiting > SLOTS) {
			/* more than there can be */
			udi_debug_printf("udi_pvscsi: bad completion index\n");
			rd->want_reset = TRUE;
			break;
		}
		udi_dma_mem_barrier(rd->dmah[D_CMP]);
		udi_memcpy(c, rd->ring[D_CMP] +
			   (rd->cmp_cons & (CMP_ENTRIES - 1)) * CMP_SIZE, CMP_SIZE);
		set_index(rd, RS_CMP_CONS, ++rd->cmp_cons);
		context = le32(c + CMP_CONTEXT);
		s = &rd->slot[context % SLOTS];
		if (s->state != S_RUNNING || s->context != context ||
		    le32(c + CMP_CONTEXT + 4) != 0) {
			udi_debug_printf("udi_pvscsi: unknown completion %08x\n",
					 (unsigned)context);
			continue;
		}
		finished(rd, s, c);
	}
	return n;
}

/* ---- the start of a command ----------------------------------------------------------- */

static slot_t *
free_slot(rdata_t *rd)
{
	int i;

	for (i = 0; i < SLOTS; i++)
		if (rd->slot[i].state == S_FREE)
			return &rd->slot[i];
	return NULL;
}

static udi_boolean_t
is_rw(udi_ubit8_t op)
{
	switch (op) {
	case 0x08: case 0x28: case 0xA8: case 0x88:	/* READ */
	case 0x0A: case 0x2A: case 0xAA: case 0x8A:	/* WRITE */
		return TRUE;
	default:
		return FALSE;
	}
}

static udi_ubit8_t
tag_message(udi_ubit8_t attribute)
{
	switch (attribute) {
	case UDI_SCSI_ORDERED_TASK:
		return 0x22;
	case UDI_SCSI_HEAD_OF_Q_TASK:
		return 0x21;
	default:
		return 0x20;
	}
}

/* flags: the UDI_SCSI_DATA_ ones. OUT data is in the slot already. */
static void
submit(rdata_t *rd, slot_t *s, udi_ubit8_t target, const udi_ubit8_t *cdb,
       udi_ubit8_t cdb_len, udi_ubit16_t flags, udi_ubit32_t len, udi_ubit32_t ms)
{
	udi_ubit8_t *d = rd->ring[D_REQ] +
			 (rd->req_prod & (REQ_ENTRIES - 1)) * REQ_SIZE;
	udi_ubit32_t f = F_DIR_NONE;

	s->state = S_RUNNING;
	s->kill = K_NONE;
	s->why = UDI_OK;
	s->ctl = FALSE;
	s->target = target;
	s->len = len;
	if (ms == 0)
		ms = DEF_TIMEOUT;
	s->left = ms < 0xFFFFFFFFUL - TICK ? ms + TICK : ms;
	/* never 0, which the adapter does not allow */
	s->seq = ++rd->seq;
	s->context = (s->seq & 0xFFFFFFUL) * SLOTS + SLOTS +
		     (udi_ubit32_t)(s - rd->slot);

	udi_memset(s->ctl_mem, 0, SENSE_MAX);
	udi_memset(d, 0, REQ_SIZE);
	put32(d + REQ_CONTEXT, s->context);
	if (len != 0) {
		f = flags & UDI_SCSI_DATA_OUT ? F_DIR_OUT : F_DIR_IN;
		if (f == F_DIR_IN)
			udi_memset(s->data, 0, len < 8 ? 8 : len);
		put32(d + REQ_DATA, s->data_bus);
		if (len > s->first_len) {
			f |= F_SG_LIST;
			put32(d + REQ_DATA, s->ctl_bus + CTL_SG);
		}
		put32(d + REQ_DATA_LEN, len);
	}
	put32(d + REQ_SENSE, s->ctl_bus);
	put32(d + REQ_SENSE_LEN, SENSE_MAX);
	put32(d + REQ_FLAGS, f);
	udi_memcpy(d + REQ_CDB, cdb, cdb_len);
	d[REQ_CDB_LEN] = cdb_len;
	d[REQ_TAG] = tag_message(s->cb != NULL ? s->cb->attribute : 0);
	d[REQ_TARGET] = target;
	udi_dma_mem_barrier(rd->dmah[D_CTL]);
	udi_dma_mem_barrier(rd->dmah[D_DATA + (s - rd->slot)]);
	udi_dma_mem_barrier(rd->dmah[D_REQ]);
	set_index(rd, RS_REQ_PROD, ++rd->req_prod);

	if (is_rw(cdb[0]))
		rd->kick_rw = TRUE;
	else
		rd->kick = TRUE;
	rd->n_running++;
	rd->n_cmd++;
	start_timer(rd);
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

/* End what the adapter has of kid k, or of all: with an abort, or as part of
 * a reset that will be sent. */
static void
end_running(rdata_t *rd, const kid_t *k, udi_status_t why, udi_boolean_t by_abort,
	    udi_boolean_t ctl)
{
	slot_t *s;

	for (s = rd->slot; s < rd->slot + SLOTS; s++) {
		if (s->state == S_FREE || (k != NULL && s->kid != k))
			continue;
		s->ctl |= ctl;
		if (s->state != S_RUNNING)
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

	rd->ctl_on = TRUE;
	rd->ctl_left = GRACE + TICK;
	start_timer(rd);
	switch (cb->ctrl_func) {
	case UDI_SCSI_CTL_ABORT_TASK_SET:
	case UDI_SCSI_CTL_CLEAR_TASK_SET:	/* there is no other initiator */
		flush(rd, k, UDI_STAT_ABORTED);
		end_running(rd, k, UDI_STAT_ABORTED, TRUE, TRUE);
		break;
	case UDI_SCSI_CTL_LUN_RESET:		/* the only LUN */
	case UDI_SCSI_CTL_TGT_RESET:
		flush(rd, k, UDI_SCSI_STAT_ABORTED_REQ_TGT_RESET);
		end_running(rd, k, UDI_SCSI_STAT_ABORTED_REQ_TGT_RESET, FALSE, TRUE);
		rd->ctl_cmd = CMD_RESET_DEVICE;
		break;
	default:				/* BUS_RESET */
		flush(rd, NULL, UDI_SCSI_STAT_ABORTED_REQ_BUS_RESET);
		end_running(rd, NULL, UDI_SCSI_STAT_ABORTED_REQ_BUS_RESET, FALSE, TRUE);
		rd->ctl_cmd = CMD_RESET_BUS;
	}
	ctl_check(rd);
}

/* Fill the free slots: clients first, then the driver's own INQUIRYs. */
static void
dispatch(rdata_t *rd)
{
	udi_ubit8_t inquiry[6];
	udi_scsi_io_cb_t *cb;
	udi_ubit32_t len;
	udi_boolean_t held;
	unsigned int t;
	slot_t *s;

	while (rd->q_n > 0 && (s = free_slot(rd)) != NULL) {
		held = rd->q[0].aborted;
		cb = dequeue(rd, 0);
		s->cb = cb;
		s->kid = kid_of(rd, UDI_GCB(cb));
		len = cb->data_buf != NULL && (cb->flags &
			(UDI_SCSI_DATA_IN | UDI_SCSI_DATA_OUT)) ?
			(udi_ubit32_t)cb->data_buf->buf_size : 0;
		if (len != 0 && (cb->flags & UDI_SCSI_DATA_OUT))
			udi_buf_read(cb->data_buf, 0, len, s->data);
		submit(rd, s, s->kid->target, cb->cdb_ptr, cb->cdb_len, cb->flags,
		       len, cb->timeout);
		if (held) {
			s->why = UDI_STAT_ABORTED;
			s->kill = K_HELD;
		}
	}
	for (t = 0; t < TARGETS; t++) {
		if (rd->probe[t] == 0)
			continue;
		for (s = rd->slot; s < rd->slot + SLOTS; s++)
			if (s->state != S_FREE && s->kid == NULL && s->target == t)
				break;
		if (s < rd->slot + SLOTS)
			continue;		/* under way */
		if ((s = free_slot(rd)) == NULL)
			return;
		rd->probe[t]--;
		udi_memset(inquiry, 0, sizeof inquiry);
		inquiry[0] = 0x12;
		inquiry[4] = INQ_LEN;
		s->cb = NULL;
		s->kid = NULL;
		submit(rd, s, (udi_ubit8_t)t, inquiry, sizeof inquiry,
		       UDI_SCSI_DATA_IN, INQ_LEN, PROBE_TIMEOUT);
	}
}

/* Do whatever can be done now. Every event ends here. */
static void
advance(rdata_t *rd)
{
	udi_channel_event_cb_t *b;
	int i;

	if (rd->unbind != NULL) {
		teardown(rd);
		return;
	}
	if (rd->dead) {
		flush(rd, NULL, UDI_STAT_HW_PROBLEM);
		while (rd->ctl_n > 0)
			ctl_answer(rd, UDI_SCSI_CTL_STAT_FAILED);
		return;
	}
	if (!rd->up)
		return;
	while (rd->ctl_n > 0 && !rd->ctl_on)
		ctl_start(rd);
	dispatch(rd);
	if (rd->bound_cb != NULL) {
		for (i = 0; i < TARGETS && rd->probe[i] == 0; i++)
			;
		if (i == TARGETS && rd->n_running == 0) {
			b = rd->bound_cb;
			rd->bound_cb = NULL;
			udi_channel_event_complete(b, UDI_OK);
		}
	}
	run(rd);
}

/* The adapter does not work and has no commands any more. */
static void
fatal(rdata_t *rd, const char *why)
{
	rd->dead = TRUE;
	stop_timers(rd);
	if (rd->bound_cb != NULL) {
		bind_fail(rd, why, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_debug_printf("udi_pvscsi: out of service: %s\n", why);
	advance(rd);
}

/* ---- targets ------------------------------------------------------------------------------ */

static kid_t *
kid_at(rdata_t *rd, udi_ubit32_t target)
{
	int i;

	for (i = 0; i < KIDS; i++)
		if (rd->kid[i].used && !rd->kid[i].gone &&
		    rd->kid[i].target == target)
			return &rd->kid[i];
	return NULL;
}

static void
probe_done(rdata_t *rd, slot_t *s, udi_status_t st, udi_ubit8_t scsi_status)
{
	udi_ubit8_t target = s->target;
	kid_t *k;

	if (s->why == UDI_SCSI_STAT_NOT_PRESENT)
		;		/* removed meanwhile, see messages() */
	else if (st == UDI_SCSI_STAT_SELECTION_TIMEOUT)
		rd->probe[target] = 0;
	else if (st != UDI_OK || scsi_status != 0) {
		if (rd->probe[target] == 0)
			udi_debug_printf("udi_pvscsi: target %d: INQUIRY failed "
					 "(%04x/%02x)\n", (int)target,
					 (unsigned)st, (unsigned)scsi_status);
	} else {
		rd->probe[target] = 0;
		for (k = rd->kid; k < rd->kid + KIDS && k->used; k++)
			;
		/* peripheral qualifier 0: a device is connected */
		if ((s->data[0] & 0xE0) != 0 || kid_at(rd, target) != NULL)
			;
		else if (k == rd->kid + KIDS)
			udi_debug_printf("udi_pvscsi: target %d ignored: too many\n",
					 (int)target);
		else {
			udi_memset(k, 0, sizeof *k);
			k->used = TRUE;
			k->target = target;
			k->id = rd->next_id++;
			udi_memcpy(k->inq, s->data, INQ_LEN);
			udi_debug_printf("udi_pvscsi: target %d: device type %d\n",
					 (int)target, (int)(k->inq[0] & 0x1F));
		}
	}
	slot_free(rd, s);
	enum_notify(rd);
}

/* A target was unplugged. */
static void
kid_gone(rdata_t *rd, kid_t *k)
{
	udi_debug_printf("udi_pvscsi: target %d removed\n", (int)k->target);
	if (!k->reported) {
		k->used = FALSE;	/* nobody knows it */
		return;
	}
	k->gone = TRUE;
	flush(rd, k, UDI_SCSI_STAT_NOT_PRESENT);
	end_running(rd, k, UDI_SCSI_STAT_NOT_PRESENT, TRUE, FALSE);
	enum_notify(rd);
}

/* Take the hot-plug messages. */
static void
messages(rdata_t *rd)
{
	udi_ubit32_t n, waiting, type, target;
	udi_ubit8_t m[MSG_SIZE];
	slot_t *s;
	kid_t *k;

	for (n = 0; rd->msgs && n < MSG_ENTRIES; n++) {
		waiting = get_index(rd, RS_MSG_PROD) - rd->msg_cons;
		if (waiting == 0)
			return;
		if (waiting > MSG_ENTRIES) {
			udi_debug_printf("udi_pvscsi: bad message index\n");
			rd->want_reset = TRUE;
			return;
		}
		udi_dma_mem_barrier(rd->dmah[D_MSG]);
		udi_memcpy(m, rd->ring[D_MSG] +
			   (rd->msg_cons & (MSG_ENTRIES - 1)) * MSG_SIZE, MSG_SIZE);
		set_index(rd, RS_MSG_CONS, ++rd->msg_cons);
		type = le32(m + MSG_TYPE);
		target = le32(m + MSG_TARGET);
		if (type > MSG_REMOVED || le32(m + MSG_BUS) != 0 ||
		    target >= TARGETS || m[MSG_LUN + 1] != 0) {
			udi_debug_printf("udi_pvscsi: message %u ignored\n",
					 (unsigned)type);
			continue;
		}
		k = kid_at(rd, target);
		if (type == MSG_ADDED)
			rd->probe[target] = PROBE_TRIES;
		else {
			rd->probe[target] = 0;
			/* an INQUIRY that is under way counts for nothing */
			for (s = rd->slot; s < rd->slot + SLOTS; s++)
				if (s->state == S_RUNNING && s->kid == NULL &&
				    s->target == target)
					s->why = UDI_SCSI_STAT_NOT_PRESENT;
			if (k != NULL)
				kid_gone(rd, k);
		}
	}
}

/* ---- deadlines ------------------------------------------------------------------------------- */

static void
tick(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	slot_t *s;

	rd->timer_on = FALSE;
	if (!rd->up) {
		if (rd->dead)
			return;
		/* a reset is under way: it ends everything */
		start_timer(rd);
		return;
	}
	/* What is on the ring for the second time has lost its interrupt. */
	if (get_index(rd, RS_CMP_PROD) == rd->cmp_cons)
		rd->seen = FALSE;
	else if (!rd->seen)
		rd->seen = TRUE;
	else {
		rd->seen = FALSE;
		(void)harvest(rd);
		if (rd->n_late++ == 0)
			udi_debug_printf("udi_pvscsi: finished without an interrupt\n");
	}
	for (s = rd->slot; s < rd->slot + SLOTS; s++) {
		if (s->state != S_RUNNING)
			continue;
		if (s->left > TICK) {
			s->left -= TICK;
			continue;
		}
		if (s->kill == K_SENT) {
			rd->want_reset = TRUE;
			continue;
		}
		if (s->why == UDI_OK) {
			udi_debug_printf("udi_pvscsi: target %d: command timed out\n",
					 (int)s->target);
			s->why = UDI_STAT_TIMEOUT;
		}
		s->kill = K_WANTED;
		s->left = GRACE;
	}
	if (rd->ctl_on) {
		if (rd->ctl_left > TICK)
			rd->ctl_left -= TICK;
		else
			rd->want_reset = TRUE;
	}
	if (rd->n_running != 0 || rd->ctl_on)
		start_timer(rd);
	advance(rd);
}

/* ---- adapter reset and ring setup -------------------------------------------------------------- */

/* The adapter was reset. What it still had ends now. */
static void
end_all(rdata_t *rd, udi_status_t why)
{
	slot_t *s;

	(void)harvest(rd);
	rd->want_reset = FALSE;
	for (s = rd->slot; s < rd->slot + SLOTS; s++) {
		if (s->state != S_RUNNING)
			continue;
		rd->n_running--;
		if (s->kid == NULL) {
			probe_done(rd, s, UDI_STAT_TIMEOUT, 0);
			continue;
		}
		slot_nak(rd, s, s->why != UDI_OK ? s->why : why, 0, UDI_OK, NULL);
	}
}

/* 64-bit page number */
static void
put_page(udi_ubit32_t *w, udi_ubit32_t bus)
{
	w[0] = bus / PAGE;
	w[1] = 0;
}

static void
setup_rings(rdata_t *rd)
{
	udi_ubit32_t *data = rd->mem + M_DATA;

	udi_memset(rd->ring[D_STATE], 0, PAGE);
	udi_dma_mem_barrier(rd->dmah[D_STATE]);
	rd->req_prod = rd->cmp_cons = rd->msg_cons = 0;
	rd->kick = rd->kick_rw = rd->msgs = FALSE;
	udi_memset(data, 0, RINGS_WORDS * 4);
	data[0] = data[1] = 1;			/* page each */
	put_page(data + 2, rd->ring_bus[D_STATE]);
	put_page(data + 4, rd->ring_bus[D_REQ]);
	put_page(data + 4 + 2 * 32, rd->ring_bus[D_CMP]);
	command(rd, IO_RINGS, CMD_SETUP_RINGS, RINGS_WORDS);
}

static void
rings_up(rdata_t *rd)
{
	unsigned int t;

	rd->up = TRUE;
	if (rd->bound_cb == NULL) {
		rd->n_reset++;
		udi_debug_printf("udi_pvscsi: adapter reset\n");
		rd->ctl_left = GRACE + TICK;	/* for one that is not sent yet */
		messages(rd);	/* that came before the interrupts were on */
	} else
		for (t = 0; t < TARGETS; t++)
			rd->probe[t] = PROBE_TRIES;
	advance(rd);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t *data = rd->mem + M_DATA;
	udi_boolean_t ok = st == UDI_OK && rd->mem[M_STATUS] != CMD_FAILED;
	int was = rd->io;

	(void)buf;
	(void)result;
	rd->io = IO_NONE;
	if (rd->unbind != NULL && was != IO_QUIET) {
		teardown(rd);
		return;
	}
	switch (was) {
	case IO_BARS:
		bars_read(rd, st);
		return;
	case IO_CTL:
		if (!ok && rd->ctl_on) {
			ctl_answer(rd, UDI_SCSI_CTL_STAT_FAILED);
			break;
		}
		/* FALLTHROUGH */
	case IO_ABORT:
		/* The status of an abort says nothing: the command may have
		 * ended by itself. Usually it is on the ring by now. */
		(void)harvest(rd);
		ctl_check(rd);
		break;
	case IO_RESET:
		if (rd->bound_cb != NULL && rd->n_cmd != 0) {
			/* a reset during the first scan */
			end_all(rd, UDI_STAT_TIMEOUT);
			fatal(rd, "no answers");
			return;
		}
		if (rd->n_cmd != 0) {
			messages(rd);	/* before the ring is cleared */
			end_all(rd, UDI_SCSI_STAT_ABORTED_HD_BUS_RESET);
		}
		if (!ok)
			fatal(rd, "the adapter does not reset");
		else
			setup_rings(rd);
		return;
	case IO_RINGS:
		if (!ok)
			fatal(rd, "the adapter refused the rings");
		else			/* does it know this command? */
			command(rd, IO_MSG_ASK, CMD_SETUP_MSG_RING, 0);
		return;
	case IO_MSG_ASK:
		if (ok) {
			udi_memset(data, 0, MSG_WORDS * 4);
			data[0] = 1;		/* page */
			put_page(data + 2, rd->ring_bus[D_MSG]);
			command(rd, IO_MSG_RING, CMD_SETUP_MSG_RING, MSG_WORDS);
			return;
		}
		/* FALLTHROUGH */
	case IO_MSG_RING:
		rd->msgs = ok;
		if (!ok && rd->bound_cb != NULL)
			udi_debug_printf("udi_pvscsi: no hot-plug messages\n");
		io(rd, IO_UNMASK, L_UNMASK);
		return;
	case IO_UNMASK:
		rings_up(rd);
		return;
	case IO_QUIET:
		if (rd->n_cmd != 0)
			end_all(rd, UDI_STAT_TERMINATED);
		teardown(rd);
		return;
	default:				/* IO_KICK */
		break;
	}
	advance(rd);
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
	rd->seen = FALSE;
	udi_intr_event_rdy(cb);
	if (!rd->up)
		return;
	/* First, so that the commands of a target that was removed end with
	 * that reason. */
	messages(rd);
	(void)harvest(rd);
	advance(rd);
}

/* ---- bind, in the order of the functions -------------------------------------------------------------- */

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
	udi_debug_printf("udi_pvscsi: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
config_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	io(rd, IO_BARS, 0);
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
	if (rd->abort_gcb == NULL) {
		udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	udi_mem_alloc(got_mem, gcb, M_WORDS * 4, UDI_MEM_MOVABLE);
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
	udi_ubit8_t *list;
	slot_t *s;

	(void)gap;
	(void)single;
	(void)must_swap;	/* everything goes through put32() and le32() */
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
	if (n < D_CTL) {
		rd->ring[n] = mem;
		rd->ring_bus[n] = e[0].block_busaddr;
	} else if (n == D_CTL) {
		for (i = 0; i < SLOTS; i++) {
			rd->slot[i].ctl_mem = (udi_ubit8_t *)mem + i * CTL_SIZE;
			rd->slot[i].ctl_bus = e[0].block_busaddr +
					      (udi_ubit32_t)i * CTL_SIZE;
		}
	} else {
		s = &rd->slot[n - D_DATA];
		s->data = mem;
		s->data_bus = e[0].block_busaddr;
		s->first_len = e[0].block_length;
		/* The list never changes. The length of each command says how
		 * much of it counts. */
		list = s->ctl_mem + CTL_SG;
		for (i = 0; i < sg->scgth_num_elements; i++, list += SG_SIZE) {
			udi_memset(list, 0, SG_SIZE);
			put32(list, e[i].block_busaddr);
			put32(list + 8, e[i].block_length);
			total += e[i].block_length;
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

/* The registers are in the first memory BAR. QEMU has them in BAR 0. */
static void
bars_read(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK || ((rd->mem[0] & 1) && (rd->mem[1] & 1))) {
		bind_fail(rd, "no memory BAR", UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->bar = rd->mem[0] & 1 ? UDI_PCI_BAR_1 : UDI_PCI_BAR_0;
	udi_pio_unmap(rd->regs);
	rd->regs = UDI_NULL_PIO_HANDLE;
	udi_pio_map(regs_mapped, rd->bus_gcb, rd->bar, 0, REG_SIZE, reg_list,
		    NELEM(reg_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h);

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_pio_map(intr_mapped, gcb, rd->bar, 0, REG_SIZE, intr_list,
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
	else
		start_reset(rd);	/* the rings and the scan follow */
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		/* the handle is still ours, and unbind frees it */
		udi_channel_close(rd->intr_channel);
		bind_fail(rd, "no interrupt", st);
		return;
	}
	rd->intr_regs = UDI_NULL_PIO_HANDLE;	/* the bridge's now */
	rd->intr_attached = TRUE;
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT, rd->intr_channel);
}

/* ---- unbind ---------------------------------------------------------------------------------------------- */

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

/* Called whenever something ends while an unbind waits: once more after the
 * last reset, with touched FALSE. */
static void
teardown(rdata_t *rd)
{
	int i;

	if (rd->io != IO_NONE || rd->leaving)
		return;
	if (rd->touched) {
		stop_timers(rd);
		rd->up = rd->touched = FALSE;
		io(rd, IO_QUIET, L_RESET);
		return;
	}
	for (i = 0; i < SLOTS; i++)
		if (rd->slot[i].state != S_FREE)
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
	udi_debug_printf("udi_pvscsi: unbound: %u commands, %u aborts, %u resets, ",
			 (unsigned)rd->n_cmd, (unsigned)rd->n_abort,
			 (unsigned)rd->n_reset);
	udi_debug_printf("%u interrupts\n", (unsigned)rd->n_intr);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- udi_scsi host adapter ops ------------------------------------------------------------------------------- */

/* Return the commands that their client gave up. */
static void
abort_timer(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	unsigned int i = 0;
	slot_t *s;

	rd->abort_timer_on = FALSE;
	while (i < rd->q_n)
		if (rd->q[i].aborted)
			udi_scsi_io_nak(dequeue(rd, i), UDI_STAT_ABORTED, 0, UDI_OK,
					NULL);
		else
			i++;
	for (s = rd->slot; s < rd->slot + SLOTS; s++)
		if (s->state == S_RUNNING && s->kill == K_HELD)
			s->kill = K_WANTED;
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
			if (s->state == S_RUNNING && s->cb != NULL &&
			    UDI_GCB(s->cb) == orig && s->kill == K_NONE) {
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

	(void)bind_flags;		/* a kid has one client anyway */
	(void)queue_depth;
	(void)aen_buf_size;
	if (k == NULL || k->bound || k->gone || rd->dead || rd->unbind != NULL) {
		udi_scsi_bind_ack(cb, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	k->bound = TRUE;
	k->max_sense = max_sense_len;
	cb->events = 0;			/* none is ever sent */
	udi_scsi_bind_ack(cb, 0, UDI_OK);
}

/* Commands that wait fail now, those with the adapter are aborted. */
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
	flush(rd, k, UDI_STAT_TERMINATED);
	end_running(rd, k, UDI_STAT_TERMINATED, TRUE, FALSE);
	kid_check(rd, k);
	advance(rd);
}

/* Does this opcode send data to the target? The adapter wants to know the
 * direction. QEMU never completes a command with the wrong one, not even when
 * it is aborted, so such a command must not get there. These are the opcodes
 * of SCSI-2, SPC, SBC and MMC that QEMU knows to send data. It takes all
 * others for ones that return data. */
static udi_boolean_t
is_out(const udi_ubit8_t *cdb)
{
	switch (cdb[0]) {
	case 0x04:				/* FORMAT UNIT */
	case 0x07:				/* REASSIGN BLOCKS */
	case 0x0A: case 0x2A: case 0xAA: case 0x8A:	/* WRITE */
	case 0x2E: case 0xAE: case 0x8E:	/* WRITE AND VERIFY */
	case 0x2F: case 0xAF: case 0x8F:	/* VERIFY */
	case 0x41: case 0x93:			/* WRITE SAME */
	case 0x3F:				/* WRITE LONG */
	case 0x42:				/* UNMAP */
	case 0x15: case 0x55:			/* MODE SELECT */
	case 0x18: case 0x39: case 0x3A:	/* COPY, COMPARE */
	case 0x1B: case 0x24:			/* SCAN, SET WINDOW */
	case 0x30: case 0x31: case 0x32:	/* SEARCH DATA */
	case 0xB0: case 0xB1: case 0xB2:
	case 0x38: case 0x3D: case 0x40:	/* MEDIUM SCAN, UPDATE BLOCK,
						 * CHANGE DEFINITION */
	case 0x1D:				/* SEND DIAGNOSTIC */
	case 0x3B:				/* WRITE BUFFER */
	case 0x4C:				/* LOG SELECT */
	case 0x5D:				/* SEND CUE SHEET */
	case 0x5F:				/* PERSISTENT RESERVE OUT */
	case 0xA4:				/* MAINTENANCE OUT */
	case 0xB6:				/* SET STREAMING */
	case 0xBF:				/* SEND DISC STRUCTURE */
		return TRUE;
	case 0x85: case 0xA1:			/* ATA PASS-THROUGH: T_DIR */
		return (cdb[2] & 0x08) == 0;
	default:
		return FALSE;
	}
}

/* The length that the opcode's group stands for. Two groups have none. */
static udi_ubit8_t
cdb_length(udi_ubit8_t op)
{
	static const udi_ubit8_t length[8] = { 6, 10, 10, 6, 16, 12, 6, 6 };

	return length[op >> 5];
}

/* Does this command read or write blocks? QEMU would wait forever for the
 * buffer of one that has none, and its abort would stop the whole machine. */
static udi_boolean_t
needs_buffer(const udi_ubit8_t *cdb)
{
	switch (cdb[0]) {
	case 0x08: case 0x0A:			/* 0 stands for 256 */
		return TRUE;
	case 0x28: case 0x2A: case 0x2E:
		return be16(cdb + 7) != 0;
	case 0xA8: case 0xAA: case 0xAE:
		return (be16(cdb + 6) | be16(cdb + 8)) != 0;
	case 0x88: case 0x8A: case 0x8E:
		return (be16(cdb + 10) | be16(cdb + 12)) != 0;
	default:
		return FALSE;
	}
}

static void
scsi_io_req(udi_scsi_io_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	kid_t *k = kid_of(rd, UDI_GCB(cb));
	udi_ubit16_t dir = cb->flags & (UDI_SCSI_DATA_IN | UDI_SCSI_DATA_OUT);
	udi_size_t len = dir != 0 && cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_status_t st = UDI_OK;

	if (k == NULL || k->gone)
		st = UDI_SCSI_STAT_NOT_PRESENT;
	else if (!k->bound)
		st = UDI_STAT_TERMINATED;
	else if (rd->dead)
		st = UDI_STAT_HW_PROBLEM;
	else if (cb->cdb_len < 6 || cb->cdb_len > 16 ||
		 cb->cdb_len < cdb_length(cb->cdb_ptr[0]) ||
		 (dir != 0 && dir != (is_out(cb->cdb_ptr) ? UDI_SCSI_DATA_OUT :
				      UDI_SCSI_DATA_IN)) ||
		 (len == 0 && needs_buffer(cb->cdb_ptr)))
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (len > MAX_XFER)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (rd->q_n == QUEUE)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_scsi_io_nak(cb, st, 0, UDI_OK, NULL);
		return;
	}
	rd->q[rd->q_n].cb = cb;
	rd->q[rd->q_n++].aborted = FALSE;
	advance(rd);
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
	if (k == NULL || k->gone || !k->bound)
		st = UDI_SCSI_STAT_NOT_PRESENT;
	else if (rd->dead)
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

/* ---- management ------------------------------------------------------------------------------------------------- */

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
report(kid_t *k, udi_enumerate_cb_t *cb)
{
	udi_instance_attr_list_t *a = cb->attr_list;

	k->reported = TRUE;
	attr32(a++, "scsi_bus", 0);
	attr32(a++, "scsi_target", k->target);
	udi_strcpy(a->attr_name, "scsi_lun");
	udi_memset(a->attr_value, 0, 8);
	a->attr_length = 8;
	a->attr_type = UDI_ATTR_ARRAY8;
	a++;
	attr32(a++, "scsi_dev_type", k->inq[0] & 0x1F);
	attr32(a++, "scsi_dev_pqual", 0);
	attr_text(a++, "scsi_vendor_id", k->inq + 8, 8);
	attr_text(a++, "scsi_product_id", k->inq + 16, 16);
	attr_text(a++, "scsi_product_rev", k->inq + 32, 4);
	attr_text(a++, "identifier", k->inq + 8, 28);	/* all three */
	udi_strcpy(a->attr_name, "address_locator");
	a->attr_length = (udi_ubit8_t)(1 + udi_snprintf((char *)a->attr_value, 8,
							"%d", (int)k->target));
	a->attr_type = UDI_ATTR_STRING;
	cb->attr_valid_length = N_ATTR;
	cb->child_ID = k->id;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_SCSI);
}

/* Answer the parked request if a target has come or gone. */
static void
enum_notify(rdata_t *rd)
{
	udi_enumerate_cb_t *cb = rd->enum_new;
	kid_t *k;

	if (cb == NULL)
		return;
	for (k = rd->kid; k < rd->kid + KIDS; k++) {
		if (!k->used || (k->gone ? !k->reported || k->removed : k->reported))
			continue;
		rd->enum_new = NULL;
		if (k->gone) {
			k->removed = TRUE;
			cb->child_ID = k->id;
			cb->attr_valid_length = 0;
			udi_enumerate_ack(cb, UDI_ENUMERATE_REMOVED, 0);
		} else
			report(k, cb);
		return;
	}
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	kid_t *k;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		rd->enum_scan = TRUE;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		/* This also follows the answer to a NEW: then only what was
		 * not reported yet. */
		for (k = rd->kid + (rd->enum_scan ? rd->enum_pos : 0);
		     k < rd->kid + KIDS; k++)
			if (k->used && !k->gone && (rd->enum_scan || !k->reported)) {
				rd->enum_pos = (udi_ubit8_t)(k - rd->kid + 1);
				report(k, cb);
				return;
			}
		rd->enum_scan = FALSE;
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:
		if (rd->enum_new != NULL || rd->unbind != NULL)
			break;
		rd->enum_new = cb;
		enum_notify(rd);
		return;
	case UDI_ENUMERATE_RELEASE:
		for (k = rd->kid; k < rd->kid + KIDS; k++)
			if (k->used && k->id == cb->child_ID) {
				k->released = TRUE;
				kid_free(k);
			}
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
	flush(rd, NULL, UDI_STAT_TERMINATED);
	while (rd->ctl_n > 0)
		ctl_answer(rd, UDI_STAT_TERMINATED);
	end_running(rd, NULL, UDI_STAT_TERMINATED, FALSE, FALSE);
	rd->unbind = cb;
	teardown(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables --------------------------------------------------------------------------------------------------- */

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
