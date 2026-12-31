/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/common/esp/esp.c -- udi_scsi host adapter driver for the NCR 53C9x
 * family ("ESP"), without what depends on the board: a front end (esp.h)
 * supplies the register layout, the DMA engine and the bus addresses. One
 * region, strict C90.
 *
 * The chip works through a command one bus phase at a time and interrupts
 * after each. The driver follows the phase that the target asks for:
 *
 *   select, with IDENTIFY and the CDB by DMA -> data, a window at a time ->
 *   status and message -> accept -> bus free
 *
 * One command is on the bus at a time, in the order of arrival. IDENTIFY does
 * not grant the right to disconnect, so nobody reselects the driver. All
 * transfers are asynchronous, as nothing is negotiated.
 *
 * Data goes through one DMA window. A command of any length takes several
 * transfers, between which the target waits. A target that has more data than
 * the client's buffer gets rid of it in the upper half of the window. One
 * that wants more than the client gave gets none: that would write garbage.
 *
 * The DMA engine is either part of the chip's register set or has its own list,
 * which runs before and after each transfer. A board without DMA has a list
 * that moves the bytes. It gives up when the target makes a break, and a timer
 * calls it again (pump).
 *
 * CDBs go to the target as they are. After CHECK CONDITION the driver fetches
 * the sense data.
 *
 * Every command has a deadline. Whatever goes wrong ends in recover(): reset
 * the chip and the bus, fail the command, wait, go on with the next one. The
 * other targets then report a unit attention, which their clients see. If the
 * reset brings no interrupt either, the adapter is out of service.
 *
 * run() is the engine. Every asynchronous call sets busy and what comes next.
 * Its callback only clears busy and calls run(), which takes one step after
 * the other. So steps never nest, whether callbacks are immediate or not.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_SCSI_VERSION	0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_scsi.h>
#include "esp.h"

/* The register names and memory block words. No trans list is made here. */
#include "esp_pio.h"

/* ---- indices (the manifest of the driver package) --------------------------- */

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

/* ---- limits ------------------------------------------------------------------- */

#define TARGETS		7		/* the driver is number 7 */
#define LUNS		8
#define UNITS		(TARGETS * LUNS)
#define QUEUE		32		/* waiting commands, all units */
#define EVENTS		4		/* interrupt event control blocks */

/* the bounce buffer, and the half of it where unwanted data goes */
#define WINDOW		((udi_ubit32_t)esp_front.window)
#define SINK		(WINDOW / 2)
#define NO_DMA		(esp_front.dma == NULL)

/* milliseconds */
#define T_RESET		1000		/* for the interrupt after a bus reset */
#define T_SETTLE	250		/* SCSI-2: reset to selection */
#define T_SCAN		5000
#define T_SENSE		5000
#define T_DEFAULT	30000		/* if the client sets no timeout */
#define T_GRACE		500		/* for a command whose client leaves */
#define T_POLL		1		/* between two looks at a slow target, */
#define T_POLL_MAX	16		/* doubled up to this */

/* bus phases, ESP_S_PHASE */
#define PH_DATA_OUT	0
#define PH_DATA_IN	1
#define PH_STATUS	3

/* SCSI */
#define SC_REQUEST_SENSE 0x03
#define SC_INQUIRY	0x12
#define ST_CHECK	0x02
#define IDENTIFY	0x80		/* plus the LUN; bit 6: may disconnect */
#define INQUIRY_LEN	36
#define SENSE_LEN	18		/* if the client does not say */
#define SENSE_MAX	252

/* ---- state ---------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;	/* unit number: target * LUNS + LUN */
} chan_t;

typedef struct {
	udi_ubit8_t	present, bound;
	udi_ubit8_t	type;		/* INQUIRY byte 0 */
	udi_ubit8_t	id[28];		/* vendor, product, revision */
	udi_ubit16_t	sense_len;
	udi_scsi_bind_cb_t *unbind;	/* waits for the command on the bus */
} unit_t;

enum state {
	S_DOWN,				/* the chip is being set up */
	S_RESET,			/* the bus reset has to interrupt */
	S_SETTLE,
	S_IDLE,
	S_SELECT, S_DATA, S_STATUS, S_ACCEPT,	/* an interrupt has to come */
	S_DEAD				/* out of service */
};

enum job { J_NONE, J_SCAN, J_IO, J_SENSE };

typedef struct esp {
	udi_init_context_t init_context;

	/* bind */
	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb, *poll_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t regs;
	udi_pio_handle_t engine;	/* if the front end has the list */
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_ubit32_t	*mem;		/* ESP_M_* */
	udi_dma_handle_t dmah;
	udi_boolean_t	have_dma;
	udi_ubit8_t	*window;
	udi_ubit32_t	window_bus;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_mgmt_cb_t	*unbind;
	udi_boolean_t	closing;	/* and past the point of no return */

	/* the engine */
	udi_boolean_t	in_run, busy;
	void		(*then)(struct esp *);
	enum state	state;
	udi_boolean_t	timer_on, expired;
	udi_boolean_t	poll_on, poll;
	udi_ubit8_t	poll_ms;
	udi_intr_event_cb_t *ev[EVENTS];
	udi_ubit8_t	ev_head, ev_n;
	udi_ubit8_t	phase;
	udi_ubit8_t	xfer_label;	/* of the transfer being started */

	/* the command on the bus */
	enum job	job;
	udi_ubit8_t	unit;
	udi_scsi_io_cb_t *io;		/* of J_IO, and of the sense data after it */
	udi_boolean_t	in;		/* direction, if len is not 0 */
	udi_ubit32_t	len, done;
	udi_ubit32_t	at, chunk;	/* the DMA transfer: window offset, length */
	udi_boolean_t	surplus;	/* the target had more */
	udi_boolean_t	odd;		/* the chunk's last byte is in ESP_M_ODD */
	udi_ubit8_t	status;
	udi_status_t	why;		/* recover(): fail it with this */

	/* scan and enumeration */
	udi_ubit8_t	scan;		/* the unit to look at next; UNITS: done */
	udi_ubit8_t	enum_at;
	udi_enumerate_cb_t *enum_wait;	/* until the scan is over */
	udi_enumerate_cb_t *enum_new;	/* parked: no hot-plug */
	unit_t		units[UNITS];
	udi_ubit8_t	n_bound;

	udi_scsi_io_cb_t *q[QUEUE];
	udi_ubit8_t	q_head, q_n;

	udi_ubit32_t	n_cmd, n_err, n_intr, n_reset;
} esp_t;

static void run(esp_t *e);
static void teardown(esp_t *e);
static void enum_answer(esp_t *e, udi_enumerate_cb_t *cb);

static udi_ubit8_t
unit_of(udi_scsi_io_cb_t *io)
{
	return (udi_ubit8_t)((chan_t *)UDI_GCB(io)->context)->child_ID;
}

static udi_ubit32_t
min32(udi_ubit32_t a, udi_ubit32_t b)
{
	return a < b ? a : b;
}

/* ---- asynchronous calls: at most one at a time ------------------------------------- */

static void out_of_service(esp_t *e);

static void
pio_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	esp_t *e = gcb->context;

	(void)buf;
	if ((st != UDI_OK || result != 0) && !e->closing) {
		if (st != UDI_OK)
			udi_debug_printf("udi_esp: register access failed (%x)\n",
					 (unsigned)st);
		else
			udi_debug_printf("udi_esp: unknown DMA engine (%x)\n",
					 (unsigned)result);
		e->then = out_of_service;
	}
	e->busy = FALSE;
	run(e);
}

static void
trans(esp_t *e, udi_pio_handle_t h, udi_index_t label, void (*then)(esp_t *))
{
	udi_assert(!e->busy && e->then == NULL);
	e->busy = TRUE;
	e->then = then;
	udi_pio_trans(pio_done, e->io_gcb, h, label, NULL, e->mem);
}

static void
pio(esp_t *e, udi_index_t label, void (*then)(esp_t *))
{
	trans(e, e->regs, label, then);
}

/* Run an entry point of the engine list, if there is one. */
static void
engine(esp_t *e, udi_index_t label, void (*then)(esp_t *))
{
	if (esp_front.engine != NULL)
		trans(e, e->engine, label, then);
	else
		then(e);
}

static void
synced(udi_cb_t *gcb)
{
	esp_t *e = gcb->context;

	e->busy = FALSE;
	run(e);
}

/* Hand the chunk in the window over: UDI_DMA_OUT to the engine, IN to us. */
static void
sync(esp_t *e, udi_ubit8_t dir, void (*then)(esp_t *))
{
	udi_assert(!e->busy && e->then == NULL);
	e->then = then;
	if (NO_DMA)
		return;
	e->busy = TRUE;
	udi_dma_sync(synced, e->io_gcb, e->dmah, e->at, e->chunk, dir);
}

static void
expired(udi_cb_t *gcb)
{
	esp_t *e = gcb->context;

	e->timer_on = FALSE;
	e->expired = TRUE;
	run(e);
}

static void
stop_timer(esp_t *e)
{
	if (e->timer_on)
		udi_timer_cancel(e->timer_gcb);
	e->timer_on = e->expired = FALSE;
}

static void
start_timer(esp_t *e, udi_ubit32_t ms)
{
	udi_time_t t;

	stop_timer(e);
	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	e->timer_on = TRUE;
	udi_timer_start(expired, e->timer_gcb, t);
}

static void
poll_now(udi_cb_t *gcb)
{
	esp_t *e = gcb->context;

	e->poll_on = FALSE;
	e->poll = TRUE;
	run(e);
}

static void
stop_poll(esp_t *e)
{
	if (e->poll_on)
		udi_timer_cancel(e->poll_gcb);
	e->poll_on = e->poll = FALSE;
}

/* ---- the end of a command -------------------------------------------------------- */

/* The client has its command back. */
static void
io_over(esp_t *e)
{
	unit_t *u = &e->units[e->unit];
	udi_scsi_bind_cb_t *cb = u->unbind;

	e->io = NULL;
	e->job = J_NONE;
	if (cb != NULL) {
		u->unbind = NULL;
		udi_scsi_unbind_ack(cb);
	}
}

static void
io_nak(esp_t *e, udi_status_t st, udi_ubit8_t scsi_status, udi_status_t sense_st,
       udi_buf_t *sense)
{
	e->n_err++;
	udi_scsi_io_nak(e->io, st, scsi_status, (udi_ubit8_t)sense_st, sense);
	io_over(e);
}

/* Unlike other callbacks these two run on the client's control block. */
static void
trimmed(udi_cb_t *gcb, udi_buf_t *buf)
{
	esp_t *e = ((chan_t *)gcb->context)->rdata;

	e->io->data_buf = buf;
	udi_scsi_io_ack(e->io);
	io_over(e);
	e->busy = FALSE;
	run(e);
}

static void
sense_ready(udi_cb_t *gcb, udi_buf_t *buf)
{
	esp_t *e = ((chan_t *)gcb->context)->rdata;

	io_nak(e, UDI_SCSI_STAT_NONZERO_STATUS_BYTE, ST_CHECK, UDI_OK, buf);
	e->busy = FALSE;
	run(e);
}

/* The next unit to look at. An empty target has no other LUNs. */
static void
scan_next(esp_t *e, udi_boolean_t target_there)
{
	udi_enumerate_cb_t *cb = e->enum_wait;

	e->job = J_NONE;
	e->scan = (udi_ubit8_t)(target_there ? e->scan + 1 :
				(e->scan / LUNS + 1) * LUNS);
	if (e->scan < UNITS || cb == NULL)
		return;
	e->enum_wait = NULL;
	enum_answer(e, cb);
}

/* The command did not get as far as a status byte. */
static void
job_failed(esp_t *e, udi_status_t st)
{
	switch (e->job) {
	case J_SCAN:
		if (st != UDI_SCSI_STAT_SELECTION_TIMEOUT)
			udi_debug_printf("udi_esp: target %d ignored (%x)\n",
					 e->scan / LUNS, (unsigned)st);
		scan_next(e, FALSE);
		break;
	case J_IO:
		io_nak(e, st, 0, UDI_OK, NULL);
		break;
	case J_SENSE:
		io_nak(e, UDI_SCSI_STAT_NONZERO_STATUS_BYTE, ST_CHECK, st, NULL);
		break;
	default:
		break;
	}
}

static void sense_job(esp_t *e);

static void
scan_result(esp_t *e)
{
	unit_t *u = &e->units[e->scan];

	/* The upper three bits: is there a device behind this LUN? */
	if (e->status == 0 && e->done == INQUIRY_LEN && !(e->window[0] & 0xE0)) {
		u->present = TRUE;
		u->type = e->window[0];
		udi_memcpy(u->id, e->window + 8, sizeof u->id);
	}
	scan_next(e, TRUE);
}

/* The bus is free again and e->status is valid. */
static void
job_over(esp_t *e)
{
	udi_ubit32_t lost = e->len - e->done;

	stop_timer(e);
	e->state = S_IDLE;
	switch (e->job) {
	case J_SCAN:
		scan_result(e);
		return;
	case J_SENSE:
		if (e->status != 0 || e->done == 0) {
			job_failed(e, UDI_STAT_DATA_UNDERRUN);
			return;
		}
		e->busy = TRUE;
		udi_buf_write(sense_ready, UDI_GCB(e->io), e->window, e->done,
			      NULL, 0, 0, e->path);
		return;
	default:
		break;
	}
	if (e->status == ST_CHECK)
		sense_job(e);
	else if (e->status != 0)
		io_nak(e, UDI_SCSI_STAT_NONZERO_STATUS_BYTE, e->status, UDI_OK, NULL);
	else if (e->surplus)
		io_nak(e, UDI_STAT_DATA_OVERRUN, 0, UDI_OK, NULL);
	else if (lost != 0 && !e->in)
		io_nak(e, UDI_STAT_DATA_UNDERRUN, 0, UDI_OK, NULL);
	else if (lost != 0) {
		/* the buffer's size says how much there was */
		e->busy = TRUE;
		udi_buf_write(trimmed, UDI_GCB(e->io), NULL, 0, e->io->data_buf,
			      e->done, lost, UDI_NULL_BUF_PATH);
	} else {
		udi_scsi_io_ack(e->io);
		io_over(e);
	}
}

/* ---- resets ------------------------------------------------------------------------ */

static void
bind_over(esp_t *e, udi_status_t st)
{
	udi_channel_event_cb_t *cb = e->bound_cb;

	/* After a failure the management agent unbinds, which releases all. */
	e->bound_cb = NULL;
	if (cb != NULL)
		udi_channel_event_complete(cb, st);
}

static void
flush(esp_t *e, udi_status_t st)
{
	udi_scsi_io_cb_t *io;

	while (e->q_n > 0) {
		io = e->q[e->q_head];
		e->q_head = (udi_ubit8_t)((e->q_head + 1) % QUEUE);
		e->q_n--;
		e->n_err++;
		udi_scsi_io_nak(io, st, 0, UDI_OK, NULL);
	}
}

static void
out_of_service(esp_t *e)
{
	udi_debug_printf("udi_esp: %s is out of service\n", esp_front.name);
	stop_timer(e);
	stop_poll(e);
	e->state = S_DEAD;
	job_failed(e, UDI_STAT_HW_PROBLEM);
	flush(e, UDI_STAT_HW_PROBLEM);
	if (e->scan < UNITS) {
		e->scan = UNITS - 1;
		scan_next(e, FALSE);
	}
	bind_over(e, UDI_STAT_HW_PROBLEM);
}

static void
bus_reset_sent(esp_t *e)
{
	e->n_reset++;
	e->state = S_RESET;
	start_timer(e, T_RESET);
	/* The command cannot touch the window any more. */
	job_failed(e, e->why);
}

static void
chip_ready(esp_t *e)
{
	if (e->mem[ESP_M_CFG1] != (ESP_CFG1_PARITY | ESP_OWN_ID)) {
		udi_debug_printf("udi_esp: no 53C9x here (%02x)\n",
				 (unsigned)e->mem[ESP_M_CFG1]);
		out_of_service(e);
		return;
	}
	if (e->bound_cb != NULL)
		udi_debug_printf("udi_esp: %s, chip ID %02x\n", esp_front.name,
				 (unsigned)e->mem[ESP_M_ID]);
	e->mem[ESP_M_CMD] = ESP_C_BUSRESET;
	pio(e, ESP_L_COMMAND, bus_reset_sent);
}

static void
chip_init(esp_t *e)
{
	pio(e, ESP_L_INIT, chip_ready);
}

static void
recover(esp_t *e, udi_status_t why)
{
	stop_timer(e);
	stop_poll(e);
	e->why = why;
	e->state = S_DOWN;
	engine(e, ESP_E_RESET, chip_init);
}

/* ---- transfers ------------------------------------------------------------------------ */

/* The data port has 16-bit words with the first byte in the upper half. So the
 * window has such words in the order of this CPU while ESP_E_MOVE works, and
 * bytes otherwise. This turns the chunk from one into the other, both ways. */
static void
words(esp_t *e)
{
	udi_ubit8_t *p = e->window + e->at, first;
	udi_ubit32_t n;

	for (n = e->chunk / 2; n > 0; n--, p += 2) {
		first = p[0];
		*(udi_ubit16_t *)(void *)p = (udi_ubit16_t)(first << 8 | p[1]);
	}
}

static void pump(esp_t *e);

/* The target may have made a break. */
static void
moved(esp_t *e)
{
	udi_time_t t;

	if (e->mem[ESP_M_MORE] == 0)
		return;			/* the interrupt goes on */
	t.seconds = 0;
	t.nanoseconds = e->poll_ms * 1000000UL;
	if (e->poll_ms < T_POLL_MAX)
		e->poll_ms *= 2;
	e->poll_on = TRUE;
	udi_timer_start(poll_now, e->poll_gcb, t);
}

static void
pump(esp_t *e)
{
	trans(e, e->engine, ESP_E_MOVE, moved);
}

static void
transfer_command(esp_t *e)
{
	pio(e, e->xfer_label, NO_DMA ? pump : NULL);
}

static void
transfer_go(esp_t *e)
{
	if (!NO_DMA)
		udi_dma_mem_barrier(e->dmah);
	engine(e, ESP_E_START, transfer_command);
}

/* DMA of `chunk' bytes at `at' in the window, for chip command cmd. */
static void
transfer(esp_t *e, enum state state, udi_index_t label, udi_ubit8_t cmd,
	 udi_boolean_t in, udi_ubit32_t at, udi_ubit32_t chunk)
{
	e->state = state;
	e->xfer_label = label;
	e->at = at;
	e->chunk = chunk;
	e->mem[ESP_M_CMD] = cmd | ESP_C_DMA;
	e->mem[ESP_M_COUNT] = chunk;
	e->mem[ESP_M_ADDR] = e->window_bus + at;
	e->mem[ESP_M_IN] = in ? 1 : 0;
	e->mem[ESP_M_LEFT] = e->mem[ESP_M_DMA] = 0;
	e->poll_ms = T_POLL;
	if (NO_DMA && !in)
		words(e);
	sync(e, in ? UDI_DMA_IN : UDI_DMA_OUT, transfer_go);
}

/* The target is in a data phase. */
static void
data(esp_t *e, udi_boolean_t in)
{
	udi_ubit32_t at = e->io != NULL && e->job == J_IO ? 0 : e->done;
	udi_ubit32_t n = e->in == in ? min32(e->len - e->done, WINDOW - at) : 0;

	if (n == 0 && !in) {
		udi_debug_printf("udi_esp: unit %02x wants more than %u bytes\n",
				 e->unit, (unsigned)e->done);
		recover(e, UDI_STAT_DATA_OVERRUN);
		return;
	}
	if (n == 0) {
		e->surplus = TRUE;
		at = WINDOW - SINK;
		n = SINK;
	} else if (NO_DMA && (at & 1)) {
		/* INQUIRY or sense data in pieces of an odd length. The port
		 * cannot continue there. */
		recover(e, UDI_SCSI_STAT_DEVICE_PHASE_ERROR);
		return;
	} else if (!in)
		udi_buf_read(e->io->data_buf, e->done, n, e->window + at);
	transfer(e, S_DATA, ESP_L_XFER, ESP_C_XFER, in, at, n);
}

/* Do what the target asks for. */
static void
follow_phase(esp_t *e)
{
	switch (e->phase) {
	case PH_DATA_IN:
	case PH_DATA_OUT:
		data(e, e->phase == PH_DATA_IN);
		return;
	case PH_STATUS:
		e->state = S_STATUS;
		pio(e, ESP_L_COMPLETE, NULL);
		return;
	default:
		/* COMMAND: it did not like the length. A message: it wants to
		 * negotiate, or else to disconnect, which it must not. */
		udi_debug_printf("udi_esp: unit %02x: unexpected phase %d\n",
				 e->unit, e->phase);
		recover(e, UDI_SCSI_STAT_DEVICE_PHASE_ERROR);
	}
}

/* Runs on the client's control block too. */
static void
data_stored(udi_cb_t *gcb, udi_buf_t *buf)
{
	esp_t *e = ((chan_t *)gcb->context)->rdata;

	e->io->data_buf = buf;
	e->done += e->chunk;
	e->busy = FALSE;
	run(e);
}

static void
data_arrived(esp_t *e)
{
	if (e->odd)
		e->window[e->at + e->chunk - 1] = (udi_ubit8_t)(e->mem[ESP_M_ODD] & 0xFF);
	if (e->job != J_IO) {
		e->done += e->chunk;
		follow_phase(e);
		return;
	}
	e->busy = TRUE;
	e->then = follow_phase;
	udi_buf_write(data_stored, UDI_GCB(e->io), e->window + e->at, e->chunk,
		      e->io->data_buf, e->done, e->chunk, e->path);
}

/*
 * The chip is ready for the next phase. What did the data transfer do? The
 * chip and the DMA engine both count. Going out, the engine is ahead by what
 * the chip has in its FIFO. QEMU 8.2 clears the chip's counter even if there
 * was less data. So believe the one that has more left.
 *
 * Coming in, the last byte of an odd number can stay in the FIFO for good. It
 * follows those that the engine moved. Sources differ on whether the chip has
 * counted it. Without DMA the engine list has counted what it stored, and that
 * is all there is.
 */
static void
transfer_over(esp_t *e)
{
	udi_ubit32_t tc = e->mem[ESP_M_TC], fifo = e->mem[ESP_M_FIFO];
	udi_ubit32_t left = e->mem[ESP_M_LEFT];
	udi_boolean_t in = e->mem[ESP_M_IN] != 0, ok = TRUE;

	if (e->mem[ESP_M_DMA] != 0) {
		udi_debug_printf("udi_esp: DMA error (%x)\n",
				 (unsigned)e->mem[ESP_M_DMA]);
		recover(e, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (e->state != S_DATA) {	/* the CDB: the phase tells all */
		follow_phase(e);
		return;
	}
	e->odd = in && fifo == 1;
	if (e->odd) {
		ok = left > 0 && (tc == left || tc + 1 == left);
		if (ok)
			left--;
	} else {
		ok = !in || fifo == 0;
		if (left < tc + fifo && !(in && NO_DMA))
			left = tc + fifo;
	}
	if (!ok || left > e->chunk) {
		udi_debug_printf("udi_esp: %u of %u bytes left, %u in the FIFO\n",
				 (unsigned)left, (unsigned)e->chunk, (unsigned)fifo);
		recover(e, UDI_STAT_HW_PROBLEM);
		return;
	}
	e->chunk -= left;
	if (e->surplus) {
		follow_phase(e);
		return;
	}
	if (!in)
		e->done += e->chunk;
	else if (e->chunk != 0) {
		if (NO_DMA)
			words(e);
		sync(e, UDI_DMA_IN, data_arrived);
		return;
	}
	follow_phase(e);
}

static void
status_read(esp_t *e)
{
	/* The only message that belongs here is COMMAND COMPLETE, 0. */
	if (e->mem[ESP_M_FIFO] != 2 || (e->mem[ESP_M_MESSAGE] & 0xFF) != 0) {
		udi_debug_printf("udi_esp: unit %02x: no status (%u, %02x)\n",
				 e->unit, (unsigned)e->mem[ESP_M_FIFO],
				 (unsigned)e->mem[ESP_M_MESSAGE]);
		recover(e, UDI_SCSI_STAT_DEVICE_PHASE_ERROR);
		return;
	}
	e->status = (udi_ubit8_t)(e->mem[ESP_M_STATUS] & 0xFF);
	e->state = S_ACCEPT;
	e->mem[ESP_M_CMD] = ESP_C_ACCEPT;
	pio(e, ESP_L_COMMAND, NULL);
}

/* ---- starting commands ---------------------------------------------------------------- */

static void
start(esp_t *e, enum job job, udi_ubit8_t unit, const udi_ubit8_t *cdb,
      udi_ubit8_t cdb_len, udi_boolean_t in, udi_ubit32_t len, udi_ubit32_t ms)
{
	e->job = job;
	e->unit = unit;
	e->in = in;
	e->len = len;
	e->done = 0;
	e->surplus = FALSE;
	e->n_cmd++;
	e->mem[ESP_M_TARGET] = unit / LUNS;
	e->window[0] = (udi_ubit8_t)(IDENTIFY | unit % LUNS);
	udi_memcpy(e->window + 1, cdb, cdb_len);
	/* A client that wants to leave does not wait long for sense data. */
	start_timer(e, e->units[unit].unbind != NULL ? min32(ms, T_GRACE) : ms);
	transfer(e, S_SELECT, ESP_L_SELECT, ESP_C_SELECT, FALSE, 0,
		 (udi_ubit32_t)cdb_len + 1);
}

static void
scan_job(esp_t *e)
{
	udi_ubit8_t cdb[6];

	udi_memset(cdb, 0, sizeof cdb);
	cdb[0] = SC_INQUIRY;
	cdb[4] = INQUIRY_LEN;
	start(e, J_SCAN, e->scan, cdb, sizeof cdb, TRUE, INQUIRY_LEN, T_SCAN);
}

static void
sense_job(esp_t *e)
{
	udi_ubit16_t n = e->units[e->unit].sense_len;
	udi_ubit8_t cdb[6];

	n = n == 0 ? SENSE_LEN : n > SENSE_MAX ? SENSE_MAX : n;
	udi_memset(cdb, 0, sizeof cdb);
	cdb[0] = SC_REQUEST_SENSE;
	cdb[4] = (udi_ubit8_t)n;
	start(e, J_SENSE, e->unit, cdb, sizeof cdb, TRUE, n, T_SENSE);
}

/* The target knows from the group code how many bytes to ask for. */
static udi_boolean_t
cdb_ok(const udi_ubit8_t *cdb, udi_ubit8_t len)
{
	static const udi_ubit8_t want[8] = { 6, 10, 10, 0, 16, 12, 0, 0 };
	udi_ubit8_t n;

	if (len == 0 || len > 16)
		return FALSE;
	n = want[cdb[0] >> 5];		/* 0: reserved or vendor specific */
	return n == 0 || n == len;
}

static void
io_job(esp_t *e)
{
	udi_scsi_io_cb_t *io = e->q[e->q_head];
	udi_ubit16_t dir = io->flags & (UDI_SCSI_DATA_IN | UDI_SCSI_DATA_OUT);
	udi_ubit32_t len = dir != 0 && io->data_buf != NULL ?
		(udi_ubit32_t)io->data_buf->buf_size : 0;

	e->q_head = (udi_ubit8_t)((e->q_head + 1) % QUEUE);
	e->q_n--;
	e->io = io;
	e->unit = unit_of(io);
	if (!cdb_ok(io->cdb_ptr, io->cdb_len) ||
	    dir == (UDI_SCSI_DATA_IN | UDI_SCSI_DATA_OUT)) {
		io_nak(e, UDI_STAT_NOT_UNDERSTOOD, 0, UDI_OK, NULL);
		return;
	}
	start(e, J_IO, e->unit, io->cdb_ptr, io->cdb_len, dir == UDI_SCSI_DATA_IN,
	      len, io->timeout != 0 ? io->timeout : T_DEFAULT);
}

/* ---- the engine --------------------------------------------------------------------------- */

static void
transfer_result(esp_t *e)
{
	pio(e, ESP_L_RESULT, transfer_over);
}

static void
interrupt(esp_t *e, udi_ubit16_t result)
{
	udi_ubit8_t stat = (udi_ubit8_t)(result >> 8), intr = (udi_ubit8_t)result;

	e->n_intr++;
	stop_poll(e);
	if (e->state == S_RESET) {
		if (!(intr & ESP_I_RESET))
			return;		/* from before the reset */
		e->state = S_SETTLE;
		start_timer(e, T_SETTLE);
		bind_over(e, UDI_OK);	/* the interrupt works */
		return;
	}
	if (e->state == S_DOWN || e->state == S_SETTLE || e->state == S_DEAD)
		return;
	if (intr & ESP_I_RESET) {
		udi_debug_printf("udi_esp: somebody reset the bus\n");
		recover(e, UDI_SCSI_STAT_ABORTED_RMT_BUS_RESET);
		return;
	}
	if (e->state == S_IDLE) {
		udi_debug_printf("udi_esp: stray interrupt (%04x)\n", result);
		return;
	}
	if ((intr & ESP_I_ILLEGAL) || (stat & (ESP_S_GROSS | ESP_S_PARITY))) {
		udi_debug_printf("udi_esp: unit %02x: chip error (%04x)\n",
				 e->unit, result);
		recover(e, stat & ESP_S_PARITY ? UDI_SCSI_STAT_DEVICE_PARITY_ERROR :
			UDI_STAT_HW_PROBLEM);
		return;
	}
	if (intr & ESP_I_DISC) {
		if (e->state == S_ACCEPT)
			job_over(e);
		else if (e->state == S_SELECT) {	/* nobody there */
			stop_timer(e);
			e->state = S_IDLE;
			job_failed(e, UDI_SCSI_STAT_SELECTION_TIMEOUT);
		} else
			recover(e, UDI_SCSI_STAT_UNEXPECTED_BUS_FREE);
		return;
	}
	if ((e->state == S_SELECT || e->state == S_DATA) && (intr & ESP_I_SERVICE)) {
		e->phase = stat & ESP_S_PHASE;
		engine(e, ESP_E_END, transfer_result);
	} else if (e->state == S_STATUS && (intr & ESP_I_DONE))
		pio(e, ESP_L_STATUS, status_read);
	else {
		udi_debug_printf("udi_esp: unit %02x: interrupt %04x in state %d\n",
				 e->unit, result, (int)e->state);
		recover(e, UDI_SCSI_STAT_DEVICE_PHASE_ERROR);
	}
}

static void
deadline(esp_t *e)
{
	switch (e->state) {
	case S_RESET:
		udi_debug_printf("udi_esp: no interrupt after a bus reset\n");
		out_of_service(e);
		return;
	case S_SETTLE:
		e->state = S_IDLE;
		return;
	case S_SELECT:
	case S_DATA:
	case S_STATUS:
	case S_ACCEPT:
		if (e->units[e->unit].unbind != NULL) {
			recover(e, UDI_STAT_TERMINATED);
			return;
		}
		udi_debug_printf("udi_esp: unit %02x: timeout in state %d\n",
				 e->unit, (int)e->state);
		recover(e, UDI_STAT_TIMEOUT);
		return;
	default:
		return;
	}
}

/* One step, if there is one to take. */
static udi_boolean_t
step(esp_t *e)
{
	void (*then)(esp_t *) = e->then;
	udi_intr_event_cb_t *cb;
	udi_ubit16_t result;

	if (then != NULL) {
		e->then = NULL;
		then(e);
		return TRUE;
	}
	if (e->closing)
		return FALSE;
	if (e->unbind != NULL && e->io == NULL && e->n_bound == 0) {
		teardown(e);
		return TRUE;
	}
	if (e->ev_n > 0) {
		cb = e->ev[e->ev_head];
		e->ev_head = (udi_ubit8_t)((e->ev_head + 1) % EVENTS);
		e->ev_n--;
		result = cb->intr_result;
		udi_intr_event_rdy(cb);
		interrupt(e, result);
		return TRUE;
	}
	if (e->expired) {
		e->expired = FALSE;
		deadline(e);
		return TRUE;
	}
	if (e->poll) {
		e->poll = FALSE;
		pump(e);
		return TRUE;
	}
	if (e->state != S_IDLE || e->unbind != NULL)
		return FALSE;
	if (e->scan < UNITS)
		scan_job(e);
	else if (e->q_n > 0)
		io_job(e);
	else
		return FALSE;
	return TRUE;
}

static void
run(esp_t *e)
{
	if (e->in_run)
		return;
	e->in_run = TRUE;
	while (!e->busy && step(e))
		;
	e->in_run = FALSE;
}

/* ---- udi_scsi host adapter ------------------------------------------------------------------ */

static void
scsi_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
scsi_bind_req(udi_scsi_bind_cb_t *cb, udi_ubit16_t bind_flags,
	      udi_ubit16_t queue_depth, udi_ubit16_t max_sense_len,
	      udi_ubit16_t aen_buf_size)
{
	chan_t *ch = UDI_GCB(cb)->context;
	esp_t *e = ch->rdata;
	unit_t *u;

	(void)bind_flags; (void)queue_depth; (void)aen_buf_size;
	cb->events = 0;			/* none is ever sent */
	if (ch->child_ID >= UNITS || e->unbind != NULL || e->state == S_DEAD) {
		udi_scsi_bind_ack(cb, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	u = &e->units[ch->child_ID];
	if (!u->present || u->bound) {
		udi_scsi_bind_ack(cb, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	u->bound = TRUE;
	u->sense_len = max_sense_len;
	e->n_bound++;
	udi_scsi_bind_ack(cb, 0, UDI_OK);
}

/* Waiting commands end now. One on the bus may still finish for a moment, as
 * stopping it means a bus reset, which every device notices. */
static void
scsi_unbind_req(udi_scsi_bind_cb_t *cb)
{
	chan_t *ch = UDI_GCB(cb)->context;
	esp_t *e = ch->rdata;
	unit_t *u = &e->units[ch->child_ID];
	udi_scsi_io_cb_t *io;
	udi_ubit8_t n, k = 0;

	if (!u->bound) {
		/* A client whose bind was refused may send this too. */
		udi_scsi_unbind_ack(cb);
		return;
	}
	u->bound = FALSE;
	e->n_bound--;
	for (n = 0; n < e->q_n; n++) {
		io = e->q[(e->q_head + n) % QUEUE];
		if (unit_of(io) == ch->child_ID) {
			e->n_err++;
			udi_scsi_io_nak(io, UDI_STAT_TERMINATED, 0, UDI_OK, NULL);
		} else
			e->q[(e->q_head + k++) % QUEUE] = io;
	}
	e->q_n = k;
	if (e->io != NULL && e->unit == ch->child_ID) {
		u->unbind = cb;			/* io_over() goes on */
		if (e->timer_on)
			start_timer(e, T_GRACE);
		return;
	}
	udi_scsi_unbind_ack(cb);
	run(e);
}

static void
scsi_io_req(udi_scsi_io_cb_t *cb)
{
	chan_t *ch = UDI_GCB(cb)->context;
	esp_t *e = ch->rdata;
	udi_status_t st = UDI_OK;

	if (!e->units[ch->child_ID].bound)
		st = UDI_STAT_TERMINATED;
	else if (e->state == S_DEAD)
		st = UDI_STAT_HW_PROBLEM;
	else if (e->q_n == QUEUE)
		st = UDI_STAT_RESOURCE_UNAVAIL;
	if (st != UDI_OK) {
		udi_scsi_io_nak(cb, st, 0, UDI_OK, NULL);
		return;
	}
	e->q[(e->q_head + e->q_n) % QUEUE] = cb;
	e->q_n++;
	run(e);
}

static void
scsi_ctl_req(udi_scsi_ctl_cb_t *cb)
{
	udi_scsi_ctl_ack(cb, UDI_STAT_NOT_SUPPORTED);
}

static void
scsi_event_res(udi_scsi_event_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- enumeration ------------------------------------------------------------------------------ */

static void
attr32(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t v)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, v);
	a->attr_length = sizeof (udi_ubit32_t);
	a->attr_type = UDI_ATTR_UBIT32;
}

/* n characters of INQUIRY data, without the trailing blanks */
static void
attr_str(udi_instance_attr_list_t *a, const char *name, const udi_ubit8_t *s,
	 udi_ubit8_t n)
{
	while (n > 0 && (s[n - 1] == ' ' || s[n - 1] == 0))
		n--;
	udi_strcpy(a->attr_name, name);
	udi_memcpy(a->attr_value, s, n);
	a->attr_value[n] = 0;
	a->attr_length = (udi_ubit8_t)(n + 1);
	a->attr_type = UDI_ATTR_STRING;
}

/* The first unit from enum_at on. */
static void
enum_answer(esp_t *e, udi_enumerate_cb_t *cb)
{
	udi_instance_attr_list_t *a = cb->attr_list;
	udi_ubit8_t n = e->enum_at, where[2];
	unit_t *u;

	while (n < UNITS && !e->units[n].present)
		n++;
	if (n == UNITS || e->state == S_DEAD || e->unbind != NULL) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	e->enum_at = (udi_ubit8_t)(n + 1);
	u = &e->units[n];
	attr32(a++, "scsi_bus", 0);
	attr32(a++, "scsi_target", n / LUNS);
	udi_strcpy(a->attr_name, "scsi_lun");
	udi_memset(a->attr_value, 0, 8);
	a->attr_value[1] = n % LUNS;
	a->attr_length = 8;
	a->attr_type = UDI_ATTR_ARRAY8;
	a++;
	attr32(a++, "scsi_dev_type", u->type & 0x1F);
	attr32(a++, "scsi_dev_pqual", 0);
	attr_str(a++, "scsi_vendor_id", u->id, 8);
	attr_str(a++, "scsi_product_id", u->id + 8, 16);
	attr_str(a++, "scsi_product_rev", u->id + 24, 4);
	attr_str(a++, "identifier", u->id, sizeof u->id);
	where[0] = (udi_ubit8_t)('0' + n / LUNS);
	where[1] = (udi_ubit8_t)('0' + n % LUNS);
	attr_str(a++, "address_locator", where, 2);
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = n;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_SCSI);
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	esp_t *e = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		e->enum_at = 0;
		if (e->scan < UNITS && e->state != S_DEAD && e->unbind == NULL &&
		    e->enum_wait == NULL)
			e->enum_wait = cb;
		else
			enum_answer(e, cb);
		return;
	case UDI_ENUMERATE_NEXT:
		enum_answer(e, cb);
		return;
	case UDI_ENUMERATE_NEW:
		if (e->enum_new != NULL)
			break;
		e->enum_new = cb;
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		break;
	}
	udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
}

/* ---- interrupts ---------------------------------------------------------------------------------- */

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	esp_t *e = UDI_GCB(cb)->context;

	(void)flags;
	/* no more control blocks than places in ev[] */
	e->ev[(e->ev_head + e->ev_n) % EVENTS] = cb;
	e->ev_n++;
	run(e);
}

/* ---- bind, in the order of the functions ------------------------------------------------------------ */

static void
bind_fail(esp_t *e, const char *why, udi_status_t st)
{
	udi_debug_printf("udi_esp: bind failed: %s\n", why);
	bind_over(e, st);
}

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	esp_t *e = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	e->bound_cb = cb;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb);
static void got_mem(udi_cb_t *gcb, void *mem);
static void got_regs(udi_cb_t *gcb, udi_pio_handle_t h);
static void got_intr_regs(udi_cb_t *gcb, udi_pio_handle_t h);
static void got_engine(udi_cb_t *gcb, udi_pio_handle_t h);
static void got_path(udi_cb_t *gcb, udi_buf_path_t path);
static void got_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st);
static void got_window(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
		       udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap);
static void got_intr_channel(udi_cb_t *gcb, udi_channel_t channel);
static void got_attach(udi_cb_t *gcb, udi_cb_t *new_cb);
static void got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	esp_t *e = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		bind_fail(e, "no bus", st);
		return;
	}
	e->bus_gcb = UDI_GCB(cb);
	e->constraints = constraints;
	e->have_constraints = TRUE;
	udi_cb_alloc(got_gcb, e->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	esp_t *e = gcb->context;

	new_cb->context = e;
	if (e->io_gcb == NULL) {
		e->io_gcb = new_cb;
		udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	if (e->timer_gcb == NULL) {
		e->timer_gcb = new_cb;
		udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	e->poll_gcb = new_cb;
	udi_mem_alloc(got_mem, gcb, ESP_M_WORDS * 4 + (NO_DMA ? WINDOW : 0),
		      UDI_MEM_MOVABLE);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	((esp_t *)gcb->context)->mem = mem;
	udi_pio_map(got_regs, gcb, esp_front.regset, 0, esp_front.reg_len,
		    esp_front.regs, esp_front.n_regs, esp_front.pio_attr, 0, 0);
}

static void
got_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	((esp_t *)gcb->context)->regs = h;
	udi_pio_map(got_intr_regs, gcb, esp_front.regset, 0, esp_front.reg_len,
		    esp_front.intr, esp_front.n_intr, esp_front.pio_attr, 0, 0);
}

static void
got_intr_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	((esp_t *)gcb->context)->intr_regs = h;
	if (esp_front.engine != NULL)
		udi_pio_map(got_engine, gcb, esp_front.engine_regset, 0,
			    esp_front.engine_len, esp_front.engine,
			    esp_front.n_engine, esp_front.engine_attr, 0, 0);
	else
		udi_buf_path_alloc(got_path, gcb);
}

static void
got_engine(udi_cb_t *gcb, udi_pio_handle_t h)
{
	((esp_t *)gcb->context)->engine = h;
	udi_buf_path_alloc(got_path, gcb);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	esp_t *e = gcb->context;

	e->path = path;
	e->have_path = TRUE;
	if (NO_DMA) {
		e->window_bus = ESP_M_WORDS * 4;
		e->window = (udi_ubit8_t *)(e->mem + ESP_M_WORDS);
		udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0,
				  OPS_INTR, e);
		return;
	}
	udi_dma_constraints_attr_set(got_constraints, gcb, e->constraints,
				     esp_front.dma, esp_front.n_dma, 0);
}

static void
got_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st)
{
	esp_t *e = gcb->context;

	if (st != UDI_OK) {
		bind_fail(e, "DMA constraints refused", st);
		return;
	}
	e->constraints = c;
	udi_dma_mem_alloc(got_window, gcb, c, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, WINDOW, 0);
}

static void
got_window(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	   udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	esp_t *e = gcb->context;

	(void)gap;
	(void)must_swap;			/* only bytes go in there */
	if (mem == NULL) {
		bind_fail(e, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	e->window = mem;
	e->dmah = h;
	e->have_dma = TRUE;
	if (!single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < WINDOW) {
		bind_fail(e, "DMA memory in pieces", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	e->window_bus = sg->scgth_elements.el32p[0].block_busaddr;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, e);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	esp_t *e = gcb->context;

	e->intr_channel = channel;
	udi_cb_alloc(got_attach, gcb, CB_INTR_ATTACH, e->bus_gcb->channel);
}

static void
got_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	esp_t *e = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = e;
	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = e->intr_regs;
	e->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_intr_attach_req(a);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	esp_t *e = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		bind_fail(e, "no interrupt", st);
		return;
	}
	e->intr_attached = TRUE;
	udi_cb_alloc(got_event_cb, e->bus_gcb, CB_INTR_EVENT, e->intr_channel);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	esp_t *e = gcb->context;

	new_cb->context = e;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++e->n_event_cbs < EVENTS) {
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, e->intr_channel);
		return;
	}
	/* The bind completes with the interrupt that the bus reset brings. */
	recover(e, UDI_OK);
}

/* ---- unbind ----------------------------------------------------------------------------------------------- */

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	esp_t *e = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = e->unbind;

	if (e->have_dma)
		udi_dma_free(e->dmah);
	if (e->have_path)
		udi_buf_path_free(e->path);
	udi_pio_unmap(e->regs);
	udi_pio_unmap(e->intr_regs);
	udi_pio_unmap(e->engine);
	if (e->mem != NULL)
		udi_mem_free(e->mem);
	if (e->have_constraints)
		udi_dma_constraints_free(e->constraints);
	if (e->io_gcb != NULL)
		udi_cb_free(e->io_gcb);
	if (e->timer_gcb != NULL)
		udi_cb_free(e->timer_gcb);
	if (e->poll_gcb != NULL)
		udi_cb_free(e->poll_gcb);
	udi_cb_free(UDI_GCB(cb));
	e->bus_gcb = NULL;
	e->unbind = NULL;
	udi_debug_printf("udi_esp: unbound: %u commands, %u failed, %u interrupts, "
			 "%u resets\n", (unsigned)e->n_cmd, (unsigned)e->n_err,
			 (unsigned)e->n_intr, (unsigned)e->n_reset);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

static void
leave_bus(esp_t *e)
{
	if (!UDI_HANDLE_IS_NULL(e->intr_channel, udi_channel_t))
		udi_channel_close(e->intr_channel);
	udi_bus_unbind_req(UDI_MCB(e->bus_gcb, udi_bus_bind_cb_t));
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	esp_t *e = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	e->intr_attached = FALSE;
	/* Those that wait in ev[] are still ours. */
	for (; e->ev_n > 0; e->ev_n--) {
		udi_cb_free(UDI_GCB(e->ev[e->ev_head]));
		e->ev_head = (udi_ubit8_t)((e->ev_head + 1) % EVENTS);
	}
	leave_bus(e);
}

static void
got_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
quiet(esp_t *e)
{
	if (e->intr_attached)
		udi_cb_alloc(got_detach, e->io_gcb, CB_INTR_DETACH, e->bus_gcb->channel);
	else
		leave_bus(e);
}

static void
chip_quiet(esp_t *e)
{
	pio(e, ESP_L_QUIET, quiet);
}

/* No client is left. A scan may still be going on: the chip is reset. */
static void
teardown(esp_t *e)
{
	e->closing = TRUE;
	stop_timer(e);
	stop_poll(e);
	if (e->intr_attached)
		engine(e, ESP_E_OFF, chip_quiet);
	else
		quiet(e);
}

/* ---- management --------------------------------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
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
	esp_t *e = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || e->bus_gcb == NULL || e->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	e->unbind = cb;
	enum_drop(&e->enum_wait);
	enum_drop(&e->enum_new);
	run(e);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ----------------------------------------------------------------------------------------------- */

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
	&mgmt_ops, op_flags, 0, N_ATTR, sizeof (esp_t), 0, 0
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
