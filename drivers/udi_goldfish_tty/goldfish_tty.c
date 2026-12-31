/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_goldfish_tty/goldfish_tty.c -- the console of Google's Goldfish
 * virtual platform, as a udi_x_serial provider of KIND_VIRTUAL. Parent: the
 * platform bus. PROVENANCE.md has the sources.
 *
 * The device is a byte stream each way without a line. It copies bytes between
 * a buffer in memory and the host while the command register is written, so a
 * command is over when the next register access is. One register list, "service",
 * does all: it sends what is queued, takes what has arrived and turns the
 * interrupt on or off. One runs at a time.
 *
 * Bytes are only taken when the client has a control block for them. Otherwise
 * they stay in the device with its interrupt off, and its host holds the rest
 * back. So nothing is dropped, and the driver needs no flow control.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_X_SERIAL_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_serial.h>

#define META_BUS	1
#define META_SERIAL	2

#define OPS_BUS		1
#define OPS_SERIAL	2
#define OPS_INTR	3

#define CB_BUS		1		/* parent_bind_ops */
#define CB_GENERIC	2
#define CB_RX		3
#define CB_ATTACH	4
#define CB_DETACH	5
#define CB_INTR		6

#define N_INTR		2		/* interrupt events */
#define N_RX		4		/* receive control blocks */
#define N_TX		16		/* requests taken at once */
#define N_CTRL		UDI_X_SERIAL_CTRL_MAX
#define POLL_MS		20		/* without an interrupt */

/* The DMA memory: a part for each direction. */
#define RX_SIZE		(N_RX * UDI_X_SERIAL_DATA_MAX)
#define TX_SIZE		(N_TX * UDI_X_SERIAL_DATA_MAX)
#define TX_AT		RX_SIZE

/* ---- registers --------------------------------------------------------------- */

#define BYTES_READY	0x04		/* received and not taken */
#define CMD		0x08
#define DATA_PTR	0x10		/* bus address; clears the upper half */
#define DATA_LEN	0x14
#define DATA_PTR_HIGH	0x18
#define VERSION		0x20
#define WINDOW		0x24

#define CMD_INT_DISABLE	0
#define CMD_INT_ENABLE	1		/* while BYTES_READY is not 0 */
#define CMD_WRITE	2
#define CMD_READ	3

/* The register list's memory, in 32-bit words. */
enum {
	M_TX_BUS, M_TX_LEN,		/* to send, 0: nothing */
	M_RX_BUS, M_RX_MAX,		/* to take at most */
	M_INT,				/* CMD_INT_* */
	M_GOT,				/* taken */
	M_LEFT,				/* still in the device */
	M_VERSION,
	M_WORDS
};

#define L_SERVICE	1
#define L_PROBE		2

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))
#define B1		UDI_PIO_1BYTE
#define B2		UDI_PIO_2BYTE
#define B4		UDI_PIO_4BYTE
#define R0		UDI_PIO_R0
#define R1		UDI_PIO_R1
#define R2		UDI_PIO_R2
#define R3		UDI_PIO_R3
#define R6		UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define MOV(r, s)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (r), B4, (s) }
#define SUB(r, s)	{ UDI_PIO_SUB + (r), B4, (s) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPNNEG(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NNEG }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define LDM(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STM(r, w)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
/* Command c for R1 bytes at the bus address in word w */
#define TRANSFER(c, w) \
	LDM(R3, w), OUT(R3, DATA_PTR), \
	IMM(R3, 0), OUT(R3, DATA_PTR_HIGH), \
	OUT(R1, DATA_LEN), \
	IMM(R3, c), OUT(R3, CMD)
/* R0 = BYTES_READY. A negative number is no device. */
#define READY		IN(R0, BYTES_READY), SKIPNNEG(R0), ENDI(1)

static udi_pio_trans_t regs[] = {
	LABEL(L_SERVICE),
	READY,
	LDM(R1, M_TX_LEN), SKIPNZ(R1), BR(10),
	TRANSFER(CMD_WRITE, M_TX_BUS),
	LABEL(10),
	READY,
	LDM(R1, M_RX_MAX),
	MOV(R2, R0), SUB(R2, R1),
	SKIPNNEG(R2), MOV(R1, R0),	/* the smaller one */
	STM(R1, M_GOT),
	SKIPNZ(R1), BR(11),
	TRANSFER(CMD_READ, M_RX_BUS),
	LABEL(11),
	LDM(R3, M_INT), OUT(R3, CMD),
	READY, STM(R0, M_LEFT),
	ENDI(0),

	LABEL(L_PROBE),
	IN(R0, VERSION), STM(R0, M_VERSION),
	IMM(R3, CMD_INT_DISABLE), OUT(R3, CMD),
	READY,
	ENDI(0)
};

/* Entry 0 runs once at the attachment. The interrupt stays off until the
 * next service. No register shows whether it was on, so on a shared line
 * another device's interrupt is claimed as well if bytes wait here. */
static udi_pio_trans_t intr[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, BYTES_READY),
	SKIPNZ(R0), BR(9),
	SKIPNNEG(R0), BR(9),		/* no device: another's interrupt */
	IMM(R3, CMD_INT_DISABLE), OUT(R3, CMD),
	ENDI(0),
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

/* ---- state --------------------------------------------------------------------- */

enum child { C_NONE, C_BINDING, C_BOUND, C_UNBINDING };

typedef struct {
	udi_init_context_t init;

	/* parent */
	udi_channel_event_cb_t *binding;	/* until the bind completes */
	udi_bus_bind_cb_t *bus;			/* NULL: not bound to it */
	udi_pio_handle_t regs;
	udi_pio_handle_t intr;			/* until the bus takes it over */
	udi_ubit32_t	*mem;
	udi_cb_t	*io, *timer;
	udi_channel_t	intr_channel;
	udi_boolean_t	attached, ticking;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_dma_handle_t dma;
	udi_ubit8_t	*data;			/* the DMA memory, NULL: none */
	udi_ubit32_t	data_bus;
	udi_ubit8_t	attr[8];
	int		step;			/* of the attributes, later events */
	udi_ubit32_t	n_irq;
	udi_boolean_t	big_endian;

	/* the service */
	udi_boolean_t	running;		/* the bind is complete */
	udi_boolean_t	busy, probing;
	udi_boolean_t	gone;
	udi_boolean_t	int_on;			/* it is certainly on */
	udi_boolean_t	int_maybe;		/* the last service turned it on */
	udi_boolean_t	int_came;		/* during this one */
	udi_boolean_t	look;			/* bytes may wait */
	udi_boolean_t	discard;		/* this one is a FLUSH's */

	/* the client */
	enum child	child;
	udi_x_serial_bind_cb_t *client;		/* its unbind_req */

	/* receive: bytes taken that no control block was free for */
	unsigned	rx_n, rx_off;
	udi_x_serial_data_cb_t *rx_cb[N_RX];	/* those that are here */
	unsigned	n_rx_cb, n_rx;		/* and of all that exist */
	udi_boolean_t	say_gone, say_lost;

	/* transmit */
	udi_x_serial_data_cb_t *tx[N_TX];
	unsigned	tx_head, tx_n;
	unsigned	tx_flight;		/* the first ones, in this service */
	udi_ubit32_t	tx_in, tx_out;		/* requests so far */

	/* DRAIN and FLUSH */
	udi_x_serial_ctrl_cb_t *ctrl[N_CTRL];
	udi_ubit32_t	until[N_CTRL];		/* DRAIN: tx_out */
	unsigned	n_ctrl;
	udi_boolean_t	flushing;		/* flush_left is known */
	udi_ubit32_t	flush_left;

	udi_ubit32_t	st_rx, st_tx;		/* bytes since the client bound */

	/* management */
	udi_boolean_t	suspended;
	udi_mgmt_cb_t	*suspending, *unbinding;
	udi_boolean_t	listed;
} tty_t;

static void kick(tty_t *t);
static void teardown(tty_t *t);
static void probed(tty_t *t, udi_boolean_t ok);

/* ---- requests and indications --------------------------------------------------- */

static void
tx_answer(tty_t *t, udi_status_t st)
{
	udi_x_serial_data_cb_t *cb = t->tx[t->tx_head];

	t->tx_head = (t->tx_head + 1) % N_TX;
	t->tx_n--;
	t->tx_out++;
	if (st == UDI_OK)
		t->st_tx += cb->count;
	else
		cb->count = 0;
	udi_x_serial_tx_ack(cb, st);
}

/* Those that no service has yet. They are the last, but answered in order. */
static void
tx_drop(tty_t *t, udi_status_t st)
{
	udi_x_serial_data_cb_t *cb;
	unsigned i, n = t->tx_n - t->tx_flight;

	t->tx_n = t->tx_flight;
	t->tx_out += n;
	for (i = 0; i < n; i++) {
		cb = t->tx[(t->tx_head + t->tx_flight + i) % N_TX];
		cb->count = 0;
		udi_x_serial_tx_ack(cb, st);
	}
}

static void
ctrl_answer(tty_t *t, unsigned i, udi_status_t st)
{
	udi_x_serial_ctrl_cb_t *cb = t->ctrl[i];

	t->n_ctrl--;
	for (; i < t->n_ctrl; i++) {
		t->ctrl[i] = t->ctrl[i + 1];
		t->until[i] = t->until[i + 1];
	}
	cb->modem = 0;			/* no such lines */
	udi_x_serial_ctrl_ack(cb, st);
}

/* Answer each DRAIN, or only those whose requests are over. */
static void
drains(tty_t *t, udi_boolean_t all, udi_status_t st)
{
	unsigned i = 0;

	while (i < t->n_ctrl) {
		if (t->ctrl[i]->op == UDI_X_SERIAL_CTRL_DRAIN &&
		    (all || t->tx_out - t->until[i] < 0x80000000UL))	/* they wrap */
			ctrl_answer(t, i, st);
		else
			i++;
	}
}

/* The first FLUSH, or n_ctrl */
static unsigned
flush_of(const tty_t *t)
{
	unsigned i = 0;

	while (i < t->n_ctrl && t->ctrl[i]->op != UDI_X_SERIAL_CTRL_FLUSH)
		i++;
	return i;
}

/* Hand on what has been received, and that the device is gone. */
static void
deliver(tty_t *t)
{
	udi_x_serial_data_cb_t *cb;
	unsigned n;

	while (t->child == C_BOUND && !t->suspended && t->n_rx_cb > 0 &&
	       (t->rx_n > 0 || t->say_gone)) {
		cb = t->rx_cb[--t->n_rx_cb];
		n = t->rx_n < UDI_X_SERIAL_DATA_MAX ? t->rx_n : UDI_X_SERIAL_DATA_MAX;
		cb->flags = 0;
		if (n == 0) {
			cb->flags = UDI_X_SERIAL_RX_GONE;
			t->say_gone = FALSE;
		}
		if (t->say_lost)
			cb->flags |= UDI_X_SERIAL_RX_STATE_LOST;
		t->say_lost = FALSE;
		udi_memcpy(cb->data, t->data + t->rx_off, n);
		t->rx_off += n;
		t->rx_n -= n;
		t->st_rx += n;
		cb->count = (udi_ubit8_t)n;
		cb->modem = cb->modem_delta = 0;
		cb->reserved[0] = cb->reserved[1] = cb->reserved[2] = 0;
		cb->time.sec = cb->time.nsec = 0;	/* unknown */
		udi_x_serial_rx_ind(cb);
	}
}

/* ---- the service ------------------------------------------------------------------ */

static void
fail(tty_t *t)
{
	udi_debug_printf("goldfish-tty: the device has gone away\n");
	t->gone = t->say_gone = TRUE;
	t->int_on = FALSE;
	t->tx_flight = 0;
	tx_drop(t, UDI_STAT_NOT_RESPONDING);
	while (t->n_ctrl > 0)
		ctrl_answer(t, 0, UDI_STAT_NOT_RESPONDING);
}

static void
serviced(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	tty_t *t = gcb->context;
	udi_ubit32_t got, left;

	(void)buf;
	t->busy = FALSE;
	if (t->probing) {
		t->probing = FALSE;
		probed(t, st == UDI_OK && result == 0);
		return;
	}
	if (st != UDI_OK || result != 0) {
		fail(t);
		deliver(t);
		kick(t);
		return;
	}
	got = t->mem[M_GOT];			/* not more than M_RX_MAX */
	left = t->mem[M_LEFT];
	t->int_maybe = t->mem[M_INT] == CMD_INT_ENABLE;
	t->int_on = t->int_maybe && !t->int_came;
	t->look = left > 0 || t->int_came;
	if (t->discard) {
		if (flush_of(t) < t->n_ctrl) {	/* its client may have gone */
			if (!t->flushing)
				t->flush_left = got + left;
			t->flushing = t->flush_left > got && left > 0;
			t->flush_left -= got;
			if (!t->flushing)
				ctrl_answer(t, flush_of(t), UDI_OK);
		}
	} else if (got > 0) {
		udi_dma_mem_barrier(t->dma);
		t->rx_n = (unsigned)got;
		t->rx_off = 0;
	}
	for (; t->tx_flight > 0; t->tx_flight--)
		tx_answer(t, UDI_OK);
	deliver(t);
	kick(t);
}

/* Copy the requests that wait. They all fit. */
static udi_ubit32_t
collect(tty_t *t)
{
	const udi_x_serial_data_cb_t *cb;
	udi_ubit32_t n = 0;

	for (; t->tx_flight < t->tx_n; t->tx_flight++) {
		cb = t->tx[(t->tx_head + t->tx_flight) % N_TX];
		udi_memcpy(t->data + TX_AT + n, cb->data, cb->count);
		n += cb->count;
	}
	return n;
}

/* Start a service if there is something to do. Otherwise go on with what waits
 * for that. */
static void
kick(tty_t *t)
{
	udi_boolean_t active = !t->suspended && !t->gone;
	udi_boolean_t open = active && t->child == C_BOUND;
	udi_boolean_t flush = active && flush_of(t) < t->n_ctrl;
	udi_boolean_t want;
	udi_mgmt_cb_t *m = t->suspending;
	udi_ubit32_t max = 0;

	if (t->busy || !t->running)
		return;
	if (!t->suspended)		/* also while more requests come */
		drains(t, FALSE, UDI_OK);
	if (flush) {
		t->rx_n = 0;
		max = t->flushing && t->flush_left < RX_SIZE ? t->flush_left : RX_SIZE;
	} else if (open && t->rx_n == 0) {
		max = (udi_ubit32_t)t->n_rx_cb * UDI_X_SERIAL_DATA_MAX;
	}
	want = open && t->attached && max > 0;
	/* An interrupt turns it off, maybe before the last service turned it on.
	 * So only a service can make sure that it is off. */
	if (!t->gone && (flush || (want ? !t->int_on : t->int_maybe) ||
			 (active && t->tx_n > 0) || (t->look && max > 0))) {
		t->discard = flush;
		t->int_came = FALSE;
		t->mem[M_TX_LEN] = active ? collect(t) : 0;
		t->mem[M_TX_BUS] = t->data_bus + TX_AT;
		t->mem[M_RX_BUS] = t->data_bus;
		t->mem[M_RX_MAX] = max;
		t->mem[M_INT] = want ? CMD_INT_ENABLE : CMD_INT_DISABLE;
		udi_dma_mem_barrier(t->dma);
		t->busy = TRUE;
		udi_pio_trans(serviced, t->io, t->regs, L_SERVICE, NULL, t->mem);
		return;
	}
	if (m != NULL) {
		t->suspending = NULL;
		udi_devmgmt_ack(m, 0, UDI_OK);
	}
	if (t->child == C_UNBINDING && t->n_rx_cb == t->n_rx) {
		udi_x_serial_bind_cb_t *cb = t->client;

		while (t->n_rx_cb > 0)
			udi_cb_free(UDI_GCB(t->rx_cb[--t->n_rx_cb]));
		t->n_rx = 0;
		t->client = NULL;
		t->child = C_NONE;
		udi_x_serial_unbind_ack(cb);
	}
	teardown(t);
}

/* ---- interrupts and the timer --------------------------------------------------------- */

static void
channel_event(udi_channel_event_cb_t *cb)
{
	/* An op_abort is not acted on: a request ends soon anyway. */
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_event(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	tty_t *t = UDI_GCB(cb)->context;

	(void)flags;
	udi_intr_event_rdy(cb);
	t->int_on = FALSE;		/* the register list saw to that, */
	t->int_came = TRUE;		/* maybe after the one that runs */
	t->look = TRUE;
	kick(t);
}

static void
tick(void *context, udi_ubit32_t missed)
{
	tty_t *t = context;

	(void)missed;
	t->look = TRUE;
	kick(t);
}

/* ---- udi_x_serial provider --------------------------------------------------------------- */

static void
rx_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	tty_t *t = gcb->context;
	udi_x_serial_bind_cb_t *cb = UDI_MCB(gcb, udi_x_serial_bind_cb_t);

	new_cb->context = t;
	t->rx_cb[t->n_rx_cb++] = UDI_MCB(new_cb, udi_x_serial_data_cb_t);
	if (++t->n_rx < N_RX) {
		udi_cb_alloc(rx_cb_got, gcb, CB_RX, gcb->channel);
		return;
	}
	t->st_rx = t->st_tx = 0;
	t->say_gone = t->gone;
	t->say_lost = FALSE;
	t->child = C_BOUND;
	cb->max_req = N_TX;
	cb->n_ind = N_RX;
	cb->instance_flags = 0;
	cb->kind = UDI_X_SERIAL_KIND_VIRTUAL;
	cb->type = UDI_X_SERIAL_TYPE_OTHER;
	cb->caps = 0;
	cb->fifo_size = TX_SIZE;
	cb->max_xfer = UDI_X_SERIAL_DATA_MAX;
	cb->max_baud = cb->min_baud = 0;	/* no line */
	udi_x_serial_bind_ack(cb, UDI_OK);
	t->look = TRUE;
	deliver(t);
	kick(t);
}

static void
serial_bind(udi_x_serial_bind_cb_t *cb)
{
	tty_t *t = UDI_GCB(cb)->context;

	if (cb->meta_version != UDI_X_SERIAL_VERSION) {
		cb->meta_version = UDI_X_SERIAL_VERSION;
		udi_x_serial_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (t->child != C_NONE || !t->running || t->unbinding != NULL) {
		udi_x_serial_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	t->child = C_BINDING;
	udi_cb_alloc(rx_cb_got, UDI_GCB(cb), CB_RX, UDI_GCB(cb)->channel);
}

static void
serial_unbind(udi_x_serial_bind_cb_t *cb)
{
	tty_t *t = UDI_GCB(cb)->context;

	if (t->child != C_BOUND) {
		udi_x_serial_unbind_ack(cb);
		return;
	}
	t->child = C_UNBINDING;
	t->client = cb;
	tx_drop(t, UDI_STAT_TERMINATED);
	while (t->n_ctrl > 0)
		ctrl_answer(t, 0, UDI_STAT_TERMINATED);
	t->flushing = FALSE;
	kick(t);
}

static void
serial_ctrl(udi_x_serial_ctrl_cb_t *cb)
{
	tty_t *t = UDI_GCB(cb)->context;
	udi_status_t st = UDI_OK;

	if (t->child != C_BOUND)
		st = UDI_STAT_INVALID_STATE;
	else if (t->gone)
		st = UDI_STAT_NOT_RESPONDING;
	else if (cb->op != UDI_X_SERIAL_CTRL_FLUSH && cb->op != UDI_X_SERIAL_CTRL_DRAIN)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (cb->op == UDI_X_SERIAL_CTRL_FLUSH &&
		 (cb->arg & ~(udi_ubit32_t)(UDI_X_SERIAL_FLUSH_RX | UDI_X_SERIAL_FLUSH_TX)))
		st = UDI_STAT_INVALID_STATE;
	else if (t->n_ctrl == N_CTRL)
		st = UDI_STAT_BUSY;
	else if (cb->op == UDI_X_SERIAL_CTRL_FLUSH && (cb->arg & UDI_X_SERIAL_FLUSH_TX)) {
		tx_drop(t, UDI_STAT_ABORTED);
		drains(t, TRUE, UDI_STAT_ABORTED);
	}
	if (st != UDI_OK ||
	    (cb->op == UDI_X_SERIAL_CTRL_FLUSH && !(cb->arg & UDI_X_SERIAL_FLUSH_RX))) {
		cb->modem = 0;
		udi_x_serial_ctrl_ack(cb, st);
		return;
	}
	t->until[t->n_ctrl] = t->tx_in;
	t->ctrl[t->n_ctrl++] = cb;
	kick(t);
}

static void
serial_tx(udi_x_serial_data_cb_t *cb)
{
	tty_t *t = UDI_GCB(cb)->context;
	udi_status_t st = UDI_OK;

	if (t->child != C_BOUND || cb->count > UDI_X_SERIAL_DATA_MAX)
		st = UDI_STAT_INVALID_STATE;
	else if (t->gone)
		st = UDI_STAT_NOT_RESPONDING;
	else if (t->tx_n == N_TX)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		cb->count = 0;
		udi_x_serial_tx_ack(cb, st);
		return;
	}
	t->tx[(t->tx_head + t->tx_n) % N_TX] = cb;
	t->tx_n++;
	t->tx_in++;
	kick(t);
}

static void
serial_rx_back(udi_x_serial_data_cb_t *cb)
{
	tty_t *t = UDI_GCB(cb)->context;

	t->rx_cb[t->n_rx_cb++] = cb;
	deliver(t);
	kick(t);
}

static void
serial_info(udi_x_serial_info_cb_t *cb)
{
	tty_t *t = UDI_GCB(cb)->context;

	cb->rx_bytes = t->st_rx;
	cb->tx_bytes = t->st_tx;
	/* There are no line errors, and nothing is ever dropped. */
	cb->overruns = cb->sw_overruns = 0;
	cb->parity_errs = cb->framing_errs = cb->breaks = 0;
	cb->cts = cb->dsr = cb->rng = cb->dcd = 0;
	udi_x_serial_info_ack(cb, t->child != C_BOUND ? UDI_STAT_INVALID_STATE :
			      t->gone ? UDI_STAT_NOT_RESPONDING : UDI_OK);
}

/* ---- bind, from the last step to the first ------------------------------------------------- */

static void
bind_end(tty_t *t, udi_status_t st)
{
	udi_channel_event_cb_t *cb = t->binding;

	/* After a failure the management agent unbinds, which frees the rest. */
	t->binding = NULL;
	t->running = st == UDI_OK;
	udi_channel_event_complete(cb, st);
}

static void
bound(tty_t *t)
{
	udi_time_t every;

	if (!t->attached) {
		udi_debug_printf("goldfish-tty: no interrupt, polling every %u ms\n",
				 (unsigned)POLL_MS);
		every.seconds = 0;
		every.nanoseconds = POLL_MS * 1000000UL;
		t->ticking = TRUE;
		udi_timer_start_repeating(tick, t->timer, every);
	}
	bind_end(t, UDI_OK);
}

static void
intr_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	tty_t *t = gcb->context;

	new_cb->context = t;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++t->step < N_INTR)
		udi_cb_alloc(intr_cb_got, gcb, CB_INTR, t->intr_channel);
	else
		bound(t);
}

static void
intr_attached(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	tty_t *t = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		bound(t);
		return;
	}
	t->attached = TRUE;
	t->intr = UDI_NULL_PIO_HANDLE;		/* the bus unmaps it */
	t->step = 0;
	udi_cb_alloc(intr_cb_got, UDI_GCB(t->bus), CB_INTR, t->intr_channel);
}

static void
attach_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	tty_t *t = gcb->context;
	udi_intr_attach_cb_t *cb = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = t;
	cb->interrupt_idx = 0;
	cb->min_event_pend = N_INTR;
	cb->preprocessing_handle = t->intr;
	udi_intr_attach_req(cb);
}

static void
intr_channel_got(udi_cb_t *gcb, udi_channel_t channel)
{
	tty_t *t = gcb->context;

	t->intr_channel = channel;
	udi_cb_alloc(attach_cb_got, gcb, CB_ATTACH, gcb->channel);
}

static void
data_got(udi_cb_t *gcb, udi_dma_handle_t handle, void *mem, udi_size_t gap,
	 udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	tty_t *t = gcb->context;

	(void)gap;
	(void)must_swap;			/* only bytes */
	if (mem == NULL) {
		bind_end(t, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	t->dma = handle;
	t->data = mem;
	if (!single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < RX_SIZE + TX_SIZE) {
		bind_end(t, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	t->data_bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (t->n_irq > 0)
		udi_channel_spawn(intr_channel_got, gcb, gcb->channel, 0, OPS_INTR, t);
	else
		bound(t);
}

static void
constraints_got(udi_cb_t *gcb, udi_dma_constraints_t constraints, udi_status_t st)
{
	tty_t *t = gcb->context;

	if (st != UDI_OK) {
		bind_end(t, st);
		return;
	}
	t->constraints = constraints;
	udi_dma_mem_alloc(data_got, gcb, constraints,
			  UDI_DMA_IN | UDI_DMA_OUT | UDI_DMA_NEVERSWAP, 1,
			  RX_SIZE + TX_SIZE, 0);
}

static void
probed(tty_t *t, udi_boolean_t ok)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED }
	};
	udi_ubit32_t version = t->mem[M_VERSION];

	/* Version 0 wants virtual addresses of the CPU, which no driver here has. */
	if (!ok || version != 1) {
		udi_debug_printf("goldfish-tty: version %u is not supported\n",
				 (unsigned)version);
		bind_end(t, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_dma_constraints_attr_set(constraints_got, UDI_GCB(t->bus), t->constraints,
				     attrs, NELEM(attrs), 0);
}

static void
cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	tty_t *t = gcb->context;

	new_cb->context = t;
	if (t->io == NULL) {
		t->io = new_cb;
		udi_cb_alloc(cb_got, gcb, CB_GENERIC, UDI_NULL_CHANNEL);
		return;
	}
	t->timer = new_cb;
	t->busy = t->probing = TRUE;
	udi_pio_trans(serviced, t->io, t->regs, L_PROBE, NULL, t->mem);
}

static void
mem_got(udi_cb_t *gcb, void *mem)
{
	tty_t *t = gcb->context;

	t->mem = mem;
	udi_cb_alloc(cb_got, gcb, CB_GENERIC, UDI_NULL_CHANNEL);
}

static udi_ubit16_t
order(const tty_t *t)
{
	return (udi_ubit16_t)(UDI_PIO_STRICTORDER |
			      (t->big_endian ? UDI_PIO_BIG_ENDIAN : UDI_PIO_LITTLE_ENDIAN));
}

static void
intr_mapped(udi_cb_t *gcb, udi_pio_handle_t handle)
{
	tty_t *t = gcb->context;

	if (handle == UDI_NULL_PIO_HANDLE) {
		bind_end(t, UDI_STAT_CANNOT_BIND);
		return;
	}
	t->intr = handle;
	udi_mem_alloc(mem_got, gcb, M_WORDS * sizeof (udi_ubit32_t), UDI_MEM_MOVABLE);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t handle)
{
	tty_t *t = gcb->context;

	if (handle == UDI_NULL_PIO_HANDLE) {
		bind_end(t, UDI_STAT_CANNOT_BIND);
		return;
	}
	t->regs = handle;
	udi_pio_map(intr_mapped, gcb, 0, 0, WINDOW, intr, NELEM(intr), order(t), 0, 0);
}

static const char *const attrs[] = {
	"plat_reg0_size", "plat_nirq", "plat_big_endian"
};

static void
attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	tty_t *t = gcb->context;
	udi_ubit32_t v = type == UDI_ATTR_UBIT32 && len == 4 ? UDI_ATTR32_GET(t->attr) : 0;

	switch (t->step) {
	case 0:
		if (v < WINDOW) {
			udi_debug_printf("goldfish-tty: %u bytes of registers, not %u\n",
					 (unsigned)v, (unsigned)WINDOW);
			bind_end(t, UDI_STAT_CANNOT_BIND);
			return;
		}
		break;
	case 1:
		t->n_irq = v;
		break;
	default:
		t->big_endian = type == UDI_ATTR_BOOLEAN && len >= 1 && t->attr[0] != 0;
		udi_pio_map(regs_mapped, gcb, 0, 0, WINDOW, regs, NELEM(regs), order(t), 0, 0);
		return;
	}
	t->step++;
	udi_instance_attr_get(attr_got, gcb, attrs[t->step], 0, t->attr, sizeof t->attr);
}

static void
bus_bound(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	  udi_ubit8_t endianness, udi_status_t st)
{
	tty_t *t = UDI_GCB(cb)->context;

	(void)endianness;			/* the bus's, not the device's */
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_end(t, st);
		return;
	}
	t->bus = cb;
	t->constraints = constraints;
	t->have_constraints = TRUE;
	t->step = 0;
	udi_instance_attr_get(attr_got, UDI_GCB(cb), attrs[0], 0, t->attr, sizeof t->attr);
}

static void
bus_channel_event(udi_channel_event_cb_t *cb)
{
	tty_t *t = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	t->binding = cb;
	t->regs = t->intr = UDI_NULL_PIO_HANDLE;
	t->intr_channel = UDI_NULL_CHANNEL;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

/* ---- unbind, power and enumeration ------------------------------------------------------------ */

static void
bus_unbound(udi_bus_bind_cb_t *cb)
{
	tty_t *t = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = t->unbinding;

	if (t->data != NULL)
		udi_dma_free(t->dma);
	if (t->have_constraints)
		udi_dma_constraints_free(t->constraints);
	/* The environment closes only bind channels by itself. */
	if (t->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(t->intr_channel);
	udi_pio_unmap(t->regs);
	udi_pio_unmap(t->intr);
	if (t->mem != NULL)
		udi_mem_free(t->mem);
	if (t->io != NULL)
		udi_cb_free(t->io);
	if (t->timer != NULL)
		udi_cb_free(t->timer);
	udi_cb_free(UDI_GCB(cb));
	t->unbinding = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
intr_detached(udi_intr_detach_cb_t *cb)
{
	tty_t *t = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	t->attached = FALSE;
	udi_bus_unbind_req(t->bus);
}

static void
detach_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *cb = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	cb->interrupt_idx = 0;
	udi_intr_detach_req(cb);
}

/* After UDI_DMGMT_UNBIND, once the client is gone and no service runs. The last
 * one turned the interrupt off. */
static void
teardown(tty_t *t)
{
	if (t->unbinding == NULL || t->child != C_NONE || t->busy)
		return;
	t->running = FALSE;
	if (t->ticking)
		udi_timer_cancel(t->timer);
	t->ticking = FALSE;
	if (t->attached)
		udi_cb_alloc(detach_cb_got, t->io, CB_DETACH, UDI_GCB(t->bus)->channel);
	else
		udi_bus_unbind_req(t->bus);
}

static void
management(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent)
{
	tty_t *t = UDI_GCB(cb)->context;

	(void)parent;
	if (op == UDI_DMGMT_UNBIND && t->bus != NULL && t->unbinding == NULL) {
		t->suspended = FALSE;
		t->unbinding = cb;
		if (t->running)
			kick(t);
		else
			teardown(t);
		return;
	}
	if (op == UDI_DMGMT_SUSPEND && t->running && !t->suspended) {
		/* The requests wait, and the interrupt goes off. */
		t->suspended = TRUE;
		t->suspending = cb;
		kick(t);
		return;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
	if (op == UDI_DMGMT_RESUME && t->suspended) {
		t->suspended = FALSE;
		t->look = TRUE;
		/* If the device was reset, it has lost what it had received. */
		t->say_lost = t->child == C_BOUND;
		deliver(t);
		kick(t);
	}
}

static void
usage(udi_usage_cb_t *cb, udi_ubit8_t level)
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
enumerate(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	tty_t *t = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		t->listed = FALSE;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (t->listed || !t->running) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		t->listed = TRUE;
		set_string(&cb->attr_list[0], "identifier", "goldfish-tty");
		set_string(&cb->attr_list[1], "address_locator", "0");
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_SERIAL);
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

static void
cleanup(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- tables -------------------------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = { usage, enumerate, management, cleanup };
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event, bus_bound, bus_unbound, intr_attached, intr_detached
};
static udi_x_serial_provider_ops_t serial_ops = {
	channel_event, serial_bind, serial_unbind, serial_ctrl, serial_tx,
	serial_rx_back, serial_info
};
static udi_intr_handler_ops_t intr_ops = { channel_event, intr_event };

static udi_ubit8_t op_flags[8];
static udi_primary_init_t primary = {
	&mgmt_ops, op_flags, 0, 2, sizeof (tty_t), 0, 0
};
static udi_ops_init_t ops_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_SERIAL, META_SERIAL, UDI_X_SERIAL_PROVIDER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&serial_ops, op_flags },
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_list[] = {
	{ CB_BUS, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_GENERIC, 0, 0, 0, 0, NULL },
	{ CB_RX, META_SERIAL, UDI_X_SERIAL_DATA_CB_NUM, 0, 0, NULL },
	{ CB_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};
udi_init_t udi_init_info = { &primary, NULL, ops_list, cb_list, NULL, NULL };
