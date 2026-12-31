/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_applesmc/applesmc.c -- UDI driver for the System Management
 * Controller (SMC) of Intel Macs, a udi_gio provider (applesmc_gio.h). See
 * PROVENANCE.md. One region, strict C90.
 *
 * Every command has the same form: the command byte, four bytes that name a
 * key or an index, the length, then the answer byte by byte. The status
 * register paces each step. There is no interrupt.
 *
 * One trans list does one step. It looks at the status for at most 80 us and
 * returns it if the SMC is not ready. The driver then looks again at each tick
 * of its timer, so a slow SMC never holds the processor.
 *
 * An SMC that has nothing more to say drops its busy flag. For a step that
 * needs the flag this means a refusal, and the error register has the reason,
 * or the end of a short value. As the flag might also come late, only two
 * ticks without it count.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include "applesmc_gio.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2

#define CB_BUS_BIND	1
#define CB_GCB		2

/* ---- registers, bytes in register set 0 -------------------------------------- */

#define R_DATA		0x00
#define R_COMMAND	0x04	/* write */
#define R_STATUS	0x04	/* read */
#define  ST_READY	0x01	/* a data byte waits */
#define  ST_CLOSED	0x02	/* takes no input */
#define  ST_BUSY	0x04	/* a command is in progress */
#define R_ERROR		0x1E
#define  E_COMMAND_2	0x81	/* data for an unknown command */
#define  E_COMMAND	0x82	/* unknown command */
#define  E_NO_KEY	0x84
#define  E_WRITE_ONLY	0x85
#define  E_INDEX	0xB8
#define REG_SIZE	0x20

#define CMD_READ	0x10	/* 0x11 writes a value: not used, see PROVENANCE.md */
#define CMD_INDEX	0x12
#define CMD_INFO	0x13

#define KEY_REVISION	APPLESMC_KEY('R', 'E', 'V', ' ')
#define REVISION_SIZE	6

/* ---- timing ------------------------------------------------------------------- */

#define TICK_MS		5
#define TICK_LIMIT	100	/* ticks without progress: half a second */
#define SETTLE_LIMIT	50	/* for the end of somebody else's command */
#define QUIET_LIMIT	2	/* ticks in which the SMC is idle */
#define MAX_EXTRA	256	/* more bytes than this are not a value */

/* ---- PIO ---------------------------------------------------------------------- */

#define L_STATUS	0	/* the start of the list */
#define L_ERROR		1
#define L_COMMAND	2	/* write the byte in mem when input is open */
#define L_ARGUMENT	3	/* the same for the data port and a busy SMC */
#define L_DATA		4	/* fetch a byte */
#define L_MORE		5	/* fetch one that should not be there */

/* The result: a status, or a byte with this bit once the step is done. */
#define DONE		0x100

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3

#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BRANCH(n)	{ UDI_PIO_BRANCH, 0, (n) }
#define LOAD(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define IN(r, reg)	LOAD(r, 0), { UDI_PIO_IN + UDI_PIO_DIRECT + (r), B1, (reg) }
#define RETURN(r)	{ UDI_PIO_END, B2, (r) }

#define SPIN_US		8
#define SPINS		10

/* Go on at ready once (status & mask) == want. After R0 looks return the
 * status instead. */
#define WAIT_FOR(loop, ready, mask, want) \
	LABEL(loop), \
	IN(R1, R_STATUS), \
	{ UDI_PIO_STORE + UDI_PIO_DIRECT + R2, B2, R1 }, \
	{ UDI_PIO_AND_IMM + R2, B2, (mask) }, \
	{ UDI_PIO_ADD_IMM + R2, B2, (udi_ubit16_t)(0x10000UL - (want)) }, \
	{ UDI_PIO_CSKIP + R2, B2, UDI_PIO_NZ }, \
	BRANCH(ready), \
	{ UDI_PIO_ADD_IMM + R0, B2, 0xFFFF }, \
	{ UDI_PIO_CSKIP + R0, B2, UDI_PIO_NZ }, \
	RETURN(R1), \
	{ UDI_PIO_DELAY, 0, SPIN_US }, \
	BRANCH(loop), \
	LABEL(ready)

#define SEND(reg) \
	LOAD(R3, 0), \
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R3, B1, R1 }, \
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R1, B1, (reg) }, \
	{ UDI_PIO_END_IMM, B2, DONE }

static udi_pio_trans_t reg_list[] = {
	IN(R1, R_STATUS),
	RETURN(R1),

	LABEL(L_ERROR),
	IN(R1, R_ERROR),
	RETURN(R1),

	LABEL(L_COMMAND),
	LOAD(R0, SPINS),
	WAIT_FOR(10, 11, ST_CLOSED, 0),
	SEND(R_COMMAND),

	/* A real SMC needs a second look for the busy flag once input is open,
	 * even if the first one showed both. R0 counts the looks of both waits. */
	LABEL(L_ARGUMENT),
	LOAD(R0, SPINS),
	WAIT_FOR(12, 13, ST_CLOSED, 0),
	WAIT_FOR(16, 17, ST_CLOSED | ST_BUSY, ST_BUSY),
	SEND(R_DATA),

	/* The status may still be that of the last byte, so wait before the look.
	 * A byte left over counts even if the SMC is no longer busy. */
	LABEL(L_MORE),
	LOAD(R0, 1),
	{ UDI_PIO_DELAY, 0, SPIN_US },
	WAIT_FOR(18, 19, ST_READY, ST_READY),
	BRANCH(20),

	LABEL(L_DATA),
	LOAD(R0, SPINS),
	WAIT_FOR(14, 15, ST_READY | ST_BUSY, ST_READY | ST_BUSY),
	LABEL(20),
	IN(R1, R_DATA),
	{ UDI_PIO_OR_IMM + R1, B2, DONE },
	RETURN(R1)
};

/* ---- state --------------------------------------------------------------------- */

/* What the engine does next. The names of the first three are for the case that
 * something has left a command unfinished. */
enum {
	IDLE,
	SETTLE,			/* let it end */
	RESET,			/* or cut it off with a new command */
	RESET_WAIT,
	COMMAND,
	ARGUMENT,		/* four bytes and the length */
	DATA,
	MORE,			/* nothing should follow */
	REASON
};

#define ARGUMENTS	5

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

typedef struct {
	udi_init_context_t init_context;

	/* resources */
	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_bus_bind_cb_t *bus_cb;		/* NULL: not bound */
	udi_cb_t	*io_gcb;		/* trans lists or the timer */
	udi_pio_handle_t regs;
	udi_ubit8_t	*mem;			/* the byte to write */

	/* the engine */
	udi_ubit8_t	phase;
	udi_boolean_t	pending;	/* io_gcb is in use */
	udi_boolean_t	looping;
	udi_boolean_t	wait;		/* for a tick before the next step */
	udi_ubit8_t	ticks, quiet;	/* since the last progress */
	udi_ubit8_t	command;
	udi_ubit8_t	argument[ARGUMENTS];
	udi_ubit8_t	pos;		/* in argument or data */
	udi_ubit8_t	want;		/* bytes asked for */
	udi_ubit16_t	extra;
	udi_ubit8_t	data[APPLESMC_MAX_DATA];

	/* the client */
	udi_boolean_t	running;
	udi_boolean_t	child_bound;
	udi_gio_xfer_cb_t *cur;		/* NULL: the engine's client has gone */
	udi_boolean_t	copying;	/* cur is in udi_buf_write() */
	udi_gio_xfer_cb_t *q[APPLESMC_QUEUE];
	udi_ubit8_t	q_head, q_n;
	udi_gio_bind_cb_t *child_unbind;	/* waits for copying */
	udi_mgmt_cb_t	*unbind;		/* waits for the engine */
} rdata_t;

static void run(rdata_t *rd);
static void bind_done(rdata_t *rd, udi_status_t st);

/* ---- requests -------------------------------------------------------------------- */

static udi_gio_xfer_cb_t *
dequeue(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->q[rd->q_head];

	rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % APPLESMC_QUEUE);
	rd->q_n--;
	return cb;
}

static void
submit(rdata_t *rd, unsigned command, udi_ubit32_t key, unsigned want)
{
	rd->command = (udi_ubit8_t)command;
	rd->argument[0] = (udi_ubit8_t)(key >> 24);
	rd->argument[1] = (udi_ubit8_t)(key >> 16);
	rd->argument[2] = (udi_ubit8_t)(key >> 8);
	rd->argument[3] = (udi_ubit8_t)key;
	rd->argument[4] = (udi_ubit8_t)want;
	rd->want = (udi_ubit8_t)want;
	rd->pos = 0;
	rd->extra = 0;
	rd->ticks = rd->quiet = 0;
	rd->phase = SETTLE;
}

/* Start the next request. The caller calls run(). */
static void
next(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb;
	applesmc_gio_params_t *params;

	if (rd->phase != IDLE || rd->copying || rd->q_n == 0)
		return;
	cb = rd->cur = dequeue(rd);
	params = cb->tr_params;
	submit(rd, cb->op == APPLESMC_OP_READ ? CMD_READ :
	       cb->op == APPLESMC_OP_INDEX ? CMD_INDEX : CMD_INFO,
	       params->key, (unsigned)cb->data_buf->buf_size);
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);
	udi_gio_bind_cb_t *leaving = rd->child_unbind;

	rd->copying = FALSE;
	rd->cur = NULL;
	cb->data_buf = buf;
	if (leaving == NULL) {
		udi_gio_xfer_ack(cb);
	} else {
		udi_gio_xfer_nak(cb, UDI_STAT_TERMINATED);
		rd->child_unbind = NULL;
		udi_gio_unbind_ack(leaving);
	}
	next(rd);
	run(rd);
}

/* The command has ended with pos bytes in data. */
static void
finish(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->cur;
	const udi_ubit8_t *b = rd->data;

	rd->phase = IDLE;
	if (rd->bound_cb != NULL) {
		/* Every SMC has a revision. Nothing else here can tell one from
		 * another device at the same ports. */
		if (st != UDI_OK || rd->pos != REVISION_SIZE) {
			udi_debug_printf("udi_applesmc: no SMC: status %x\n", (unsigned)st);
			bind_done(rd, UDI_STAT_CANNOT_BIND);
			return;
		}
		udi_debug_printf("udi_applesmc: SMC revision %x.%02x%x%x\n",
				 (unsigned)b[0], (unsigned)b[1], (unsigned)b[2],
				 (unsigned)(b[4] << 8 | b[5]));
		rd->running = TRUE;
		bind_done(rd, UDI_OK);
		return;
	}
	if (cb != NULL && st == UDI_OK) {
		rd->copying = TRUE;
		udi_buf_write(copied, UDI_GCB(cb), rd->data, rd->pos, cb->data_buf, 0,
			      cb->data_buf->buf_size, UDI_NULL_BUF_PATH);
		return;
	}
	rd->cur = NULL;
	if (cb != NULL)
		udi_gio_xfer_nak(cb, st);
	next(rd);
}

/* ---- the engine -------------------------------------------------------------------- */

static void
enter(rdata_t *rd, unsigned phase)
{
	rd->phase = (udi_ubit8_t)phase;
	rd->ticks = rd->quiet = 0;
}

/* The SMC is not ready for this step. */
static void
not_ready(rdata_t *rd, unsigned status)
{
	udi_boolean_t idle = !(status & (ST_READY | ST_CLOSED | ST_BUSY));

	rd->quiet = (udi_ubit8_t)(idle ? rd->quiet + 1 : 0);
	if ((rd->phase == ARGUMENT || rd->phase == DATA) && rd->quiet > QUIET_LIMIT) {
		if (rd->phase == DATA && rd->pos > 0)
			finish(rd, UDI_OK);	/* a short value */
		else
			enter(rd, REASON);
		return;
	}
	if (++rd->ticks > (rd->phase == SETTLE ? SETTLE_LIMIT : TICK_LIMIT)) {
		if (rd->phase == SETTLE) {
			udi_debug_printf("udi_applesmc: ending a foreign command\n");
			enter(rd, RESET);
			return;
		}
		udi_debug_printf("udi_applesmc: timeout, status %02x\n", status);
		finish(rd, UDI_STAT_TIMEOUT);
		return;
	}
	rd->wait = TRUE;
}

static udi_status_t
reason(unsigned error)
{
	switch (error) {
	case E_COMMAND:
	case E_COMMAND_2:
	case E_WRITE_ONLY:
		return UDI_STAT_NOT_SUPPORTED;
	case E_NO_KEY:
	case E_INDEX:
		return UDI_STAT_RESOURCE_UNAVAIL;
	}
	udi_debug_printf("udi_applesmc: error %02x\n", error);
	return UDI_STAT_HW_PROBLEM;
}

/* A trans list has ended. */
static void
step(rdata_t *rd, udi_ubit16_t result)
{
	udi_boolean_t done = (result & DONE) != 0;
	unsigned byte = result & 0xFF;

	if (rd->phase == REASON) {
		finish(rd, reason(byte));
		return;
	}
	if (!done && byte == 0xFF) {		/* no device drives the bus */
		finish(rd, UDI_STAT_NOT_RESPONDING);
		return;
	}
	switch (rd->phase) {
	case SETTLE:
	case RESET_WAIT:
		if (byte & ST_BUSY)
			not_ready(rd, byte);
		else
			enter(rd, COMMAND);
		return;
	case MORE:
		if (done) {
			if (++rd->extra > MAX_EXTRA)
				finish(rd, UDI_STAT_HW_PROBLEM);
		} else if (byte & ST_BUSY)
			not_ready(rd, byte);
		else
			finish(rd, rd->extra == 0 ? UDI_OK : UDI_STAT_DATA_OVERRUN);
		return;
	}
	if (!done) {
		not_ready(rd, byte);
		return;
	}
	rd->ticks = rd->quiet = 0;
	switch (rd->phase) {
	case RESET:
		enter(rd, RESET_WAIT);
		break;
	case COMMAND:
		enter(rd, ARGUMENT);
		break;
	case ARGUMENT:
		if (++rd->pos == ARGUMENTS) {
			rd->pos = 0;
			enter(rd, DATA);
		}
		break;
	case DATA:
		rd->data[rd->pos] = (udi_ubit8_t)byte;
		if (++rd->pos == rd->want)
			enter(rd, MORE);
		break;
	}
}

static void
stepped(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;				/* the list has none */
	rd->pending = FALSE;
	if (st != UDI_OK)
		finish(rd, UDI_STAT_HW_PROBLEM);
	else
		step(rd, result);
	run(rd);
}

static void
tick(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->pending = FALSE;
	run(rd);
}

/*
 * Go on until the engine waits or has nothing to do. Lists usually call back at
 * once, so this loop keeps them off the stack. Callers must return right after
 * it, because an unbind can end in here.
 */
static void
run(rdata_t *rd)
{
	udi_index_t label;
	udi_time_t t;

	if (rd->looping)
		return;
	rd->looping = TRUE;
	while (rd->phase != IDLE && !rd->pending) {
		rd->pending = TRUE;
		if (rd->wait) {
			rd->wait = FALSE;
			t.seconds = 0;
			t.nanoseconds = TICK_MS * 1000000UL;
			udi_timer_start(tick, rd->io_gcb, t);
			break;
		}
		switch (rd->phase) {
		case RESET:
			*rd->mem = CMD_READ;
			label = L_COMMAND;
			break;
		case COMMAND:
			*rd->mem = rd->command;
			label = L_COMMAND;
			break;
		case ARGUMENT:
			*rd->mem = rd->argument[rd->pos];
			label = L_ARGUMENT;
			break;
		case DATA:
			label = L_DATA;
			break;
		case MORE:
			label = L_MORE;
			break;
		case REASON:
			label = L_ERROR;
			break;
		default:
			label = L_STATUS;
		}
		udi_pio_trans(stepped, rd->io_gcb, rd->regs, label, NULL, rd->mem);
	}
	rd->looping = FALSE;
	if (rd->unbind != NULL && rd->phase == IDLE && !rd->copying)
		udi_bus_unbind_req(rd->bus_cb);
}

/* ---- udi_gio provider ---------------------------------------------------------------- */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (!rd->running || rd->child_bound || rd->child_unbind != NULL ||
	    rd->unbind != NULL) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	udi_gio_bind_ack(cb, 0, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_gio_xfer_cb_t *cur = rd->cur;

	rd->child_bound = FALSE;
	while (rd->q_n > 0)
		udi_gio_xfer_nak(dequeue(rd), UDI_STAT_TERMINATED);
	if (rd->copying) {
		rd->child_unbind = cb;		/* copied() goes on */
		return;
	}
	/* The SMC ends its command alone. Nobody gets the answer. */
	rd->cur = NULL;
	if (cur != NULL)
		udi_gio_xfer_nak(cur, UDI_STAT_TERMINATED);
	udi_gio_unbind_ack(cb);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_size_t size = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_status_t st = UDI_OK;
	udi_boolean_t fits;

	switch (cb->op) {
	case APPLESMC_OP_READ:
		fits = size >= 1 && size <= APPLESMC_MAX_DATA;
		break;
	case APPLESMC_OP_INDEX:
		fits = size == APPLESMC_INDEX_SIZE;
		break;
	case APPLESMC_OP_INFO:
		fits = size == APPLESMC_INFO_SIZE;
		break;
	default:
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (!fits)
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (!rd->child_bound)
		st = UDI_STAT_TERMINATED;
	else if (rd->q_n == APPLESMC_QUEUE)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % APPLESMC_QUEUE] = cb;
	rd->q_n++;
	next(rd);
	run(rd);
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

static void
bind_done(rdata_t *rd, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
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
	rd->regs = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	submit(rd, CMD_READ, KEY_REVISION, REVISION_SIZE);
	run(rd);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_pio_map(regs_mapped, gcb, UDI_PCI_BAR_0, 0, REG_SIZE, reg_list,
		    sizeof reg_list / sizeof reg_list[0],
		    UDI_PIO_NEVERSWAP | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->io_gcb = new_cb;
	udi_mem_alloc(got_mem, gcb, 1, UDI_MEM_MOVABLE);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;			/* the registers are bytes */
	udi_dma_constraints_free(constraints);	/* no DMA */
	if (st != UDI_OK) {
		udi_debug_printf("udi_applesmc: no bus: status %x\n", (unsigned)st);
		udi_cb_free(UDI_GCB(cb));	/* the unbind will not see it */
		bind_done(rd, st);
		return;
	}
	rd->bus_cb = cb;
	udi_cb_alloc(got_gcb, UDI_GCB(cb), CB_GCB, UDI_NULL_CHANNEL);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	udi_pio_unmap(rd->regs);
	udi_mem_free(rd->mem);
	udi_cb_free(rd->io_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_cb = NULL;
	rd->unbind = NULL;
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* The driver uses no interrupt. */
static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- management --------------------------------------------------------------------------- */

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
		if (!rd->running)
			break;
		udi_strcpy(a[0].attr_name, "gio_type");
		udi_strcpy((char *)a[0].attr_value, "applesmc");
		a[0].attr_length = 9;
		a[0].attr_type = UDI_ATTR_STRING;
		udi_strcpy(a[1].attr_name, "address_locator");
		udi_strcpy((char *)a[1].attr_value, "0");
		a[1].attr_length = 2;
		a[1].attr_type = UDI_ATTR_STRING;
		cb->attr_valid_length = 2;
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
	if (op != UDI_DMGMT_UNBIND || rd->bus_cb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->running = FALSE;
	rd->unbind = cb;
	run(rd);			/* now, or when the SMC is done */
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ---------------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};
static udi_gio_provider_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req,
	udi_gio_event_res_unused
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_GIO, META_GIO, UDI_GIO_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&gio_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
