/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_adb/adb.c -- UDI driver for the 6522 VIAs of Macintosh
 * computers and what is behind them: the Apple Desktop Bus with keyboards and
 * mice, the clock, and power control or parameter RAM.
 *
 * Parent:   the platform bus. Register set 0 is the VIA, interrupt 0 that of
 *           the VIA. With a PMU, interrupt 1 is the PMU's own.
 * Children: 0, a udi_gio provider, "power" or "nvram"
 *           1, the clock, a udi_x_rtc provider
 *           2 and up, each keyboard and mouse, udi_x_input providers
 *
 * All that happens sets a flag and calls adb_run(), which does one step after
 * the other. adb.h describes the parts. PROVENANCE.md names the hardware
 * documents and the limits.
 */
#include "adb.h"
#include "../udi_syscon_power/syscon_power_gio.h"

#define A_META_BUS	1
#define A_META_IN	2
#define A_META_RTC	3
#define A_META_GIO	4

#define A_OPS_BUS	1
#define A_OPS_IN	2
#define A_OPS_RTC	3
#define A_OPS_GIO	4
#define A_OPS_IRQ	5

#define A_CB_BUS	1	/* parent_bind_ops names it */
#define A_CB_GCB	2
#define A_CB_EVENT	3
#define A_CB_INTR	4
#define A_CB_INTR_EVENT	5
#define A_CB_DETACH	6

#define N_INTR_EV	4	/* interrupt event cbs for each interrupt */

#define T_RESET		20	/* ms for the devices after a bus reset */
#define RAM_PIECE	8	/* bytes of parameter RAM in one go */
#define T_POWER		1000	/* for the machine to stop */
#define SET_SLACK	2	/* s that may pass until the clock is read back */

#define LEDS		(UDI_X_INPUT_LED_NUM_LOCK | UDI_X_INPUT_LED_CAPS_LOCK | \
			 UDI_X_INPUT_LED_SCROLL_LOCK)

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- register access -------------------------------------------------------- */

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
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define AND(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define OR(r, v)	{ UDI_PIO_OR_IMM + (r), B4, (v) }
#define ANDR(r, s)	{ UDI_PIO_AND + (r), B4, (s) }
#define ORR(r, s)	{ UDI_PIO_OR + (r), B4, (s) }
#define COPY(r, s)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (r), B4, (s) }
#define LEFT(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define RIGHT(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define MINUS1(r)	{ UDI_PIO_ADD_IMM + (r), B4, 0xFFFF }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define END(r)		{ UDI_PIO_END, B2, (r) }
#define GET(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B1, (reg) }, \
			AND(r, 0xFF)
#define PUT(reg, r)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B1, (reg) }
/* the byte at mem[at], zero-extended */
#define LOAD(r, at)	IMM(r, 0), IMM(R6, at), \
			{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, B1, (r) }

/* where the fields of adb_mem_t are */
#define M_GUARD		0
#define M_ACR		1
#define M_WRITE		2
#define M_SR		3
#define M_KEEP		4
#define M_SET		5
#define M_READ		6
#define M_DIRB_KEEP	8
#define M_DIRB_SET	9
#define M_B_SET		10
#define M_IER_OFF	11
#define M_RTC_N		12
#define M_RTC		13
#define M_RTC_READ	16
typedef char adb_mem_is_packed[sizeof (adb_mem_t) == 20 ? 1 : -1];

/* lines of port B that lists name themselves */
#define PMU_TACK	0x08
#define PMU_TREQ	0x10
#define RTC_LINES	0x07		/* enable (low), clock, data */
#define VIA2_POWER	0x04

static udi_pio_trans_t io_list[] = {
	/* L_STEP */
	GET(R0, VIA_B),
	LOAD(R1, M_GUARD),
	SKIPNZ(R1), BR(20),
	ANDR(R1, R0),
	SKIPZ(R1), BR(20),
	END(R0),
	LABEL(20),
	LOAD(R1, M_ACR),
	SKIPNZ(R1), BR(21),
	GET(R2, VIA_ACR), AND(R2, 0xFF & ~ACR_SR), ORR(R2, R1),
	PUT(VIA_ACR, R2),
	LABEL(21),
	LOAD(R1, M_WRITE),
	SKIPNZ(R1), BR(22),
	LOAD(R1, M_SR), PUT(VIA_SR, R1),
	LABEL(22),
	IMM(R3, 0),
	LOAD(R1, M_READ), AND(R1, STEP_READ_FIRST),
	SKIPNZ(R1), BR(23),
	GET(R3, VIA_SR),
	LABEL(23),
	LOAD(R1, M_KEEP), ANDR(R0, R1),
	LOAD(R1, M_SET), ORR(R0, R1),
	PUT(VIA_B, R0),
	LOAD(R1, M_READ), AND(R1, STEP_READ_LAST),
	SKIPNZ(R1), BR(24),
	GET(R3, VIA_SR),
	LABEL(24),
	GET(R0, VIA_B),
	LEFT(R3, 8), ORR(R0, R3),
	END(R0),

	/* The levels of the outputs come before the outputs. */
	LABEL(L_INIT),
	LOAD(R0, M_IER_OFF), PUT(VIA_IER, R0),
	GET(R0, VIA_B), LOAD(R1, M_B_SET), ORR(R0, R1), PUT(VIA_B, R0),
	GET(R0, VIA_DIRB), LOAD(R1, M_DIRB_KEEP), ANDR(R0, R1),
	LOAD(R1, M_DIRB_SET), ORR(R0, R1), PUT(VIA_DIRB, R0),
	IMM(R0, IER_SET | INT_SR), PUT(VIA_IER, R0),
	GET(R0, VIA_B),
	END(R0),

	LABEL(L_OFF),
	IMM(R0, INT_SR), PUT(VIA_IER, R0), PUT(VIA_IFR, R0),
	GET(R0, VIA_IER),
	ENDI(0),

	/*
	 * PMU: a byte is through. Wait for TACK low, let TREQ go, wait for
	 * TACK high. Either takes the PMU some microseconds. If it takes
	 * longer the lines in the result say so, and this can run again.
	 */
	LABEL(L_PMU_ACK),
	GET(R0, VIA_B), AND(R0, PMU_TREQ),
	SKIPZ(R0), BR(32),
	IMM(R5, 50),
	LABEL(30),
	GET(R0, VIA_B), AND(R0, PMU_TACK),
	SKIPNZ(R0), BR(31),
	DELAY(5), MINUS1(R5),
	SKIPZ(R5), BR(30),
	GET(R0, VIA_B),
	END(R0),
	LABEL(31),
	GET(R0, VIA_B), OR(R0, PMU_TREQ), PUT(VIA_B, R0),
	LABEL(32),
	IMM(R5, 50),
	LABEL(33),
	GET(R0, VIA_B), AND(R0, PMU_TACK),
	SKIPZ(R0), BR(34),
	DELAY(5), MINUS1(R5),
	SKIPZ(R5), BR(33),
	LABEL(34),
	GET(R0, VIA_B),
	END(R0),

	/*
	 * Quadra: mem[M_RTC_N] bytes to the clock chip, high bit first. It
	 * takes a bit when the clock line rises, and puts out one when that
	 * falls. R2 is port B with the clock and data low.
	 */
	LABEL(L_RTC),
	GET(R0, VIA_DIRB), OR(R0, 0x01), PUT(VIA_DIRB, R0),
	GET(R2, VIA_B), AND(R2, 0xFB), PUT(VIA_B, R2), DELAY(2),
	AND(R2, 0xFF & ~RTC_LINES),
	LOAD(R4, M_RTC_N),
	IMM(R7, M_RTC),
	LABEL(40),
	IMM(R1, 0), { UDI_PIO_LOAD + UDI_PIO_MEM + R7, B1, R1 },
	{ UDI_PIO_ADD_IMM + R7, B4, 1 },
	IMM(R5, 8),
	LABEL(41),
	COPY(R0, R1), RIGHT(R0, 7), AND(R0, 0x01), ORR(R0, R2),
	PUT(VIA_B, R0), DELAY(2),
	OR(R0, 0x02), PUT(VIA_B, R0), DELAY(2),
	LEFT(R1, 1), MINUS1(R5),
	SKIPZ(R5), BR(41),
	MINUS1(R4),
	SKIPZ(R4), BR(40),
	IMM(R3, 0),
	LOAD(R1, M_RTC_READ),
	SKIPNZ(R1), BR(43),
	GET(R0, VIA_DIRB), AND(R0, 0xFE), PUT(VIA_DIRB, R0),
	IMM(R5, 8),
	LABEL(42),
	PUT(VIA_B, R2), DELAY(2),
	GET(R0, VIA_B), AND(R0, 0x01),
	LEFT(R3, 1), ORR(R3, R0),
	COPY(R0, R2), OR(R0, 0x02), PUT(VIA_B, R0), DELAY(2),
	MINUS1(R5),
	SKIPZ(R5), BR(42),
	GET(R0, VIA_DIRB), OR(R0, 0x01), PUT(VIA_DIRB, R0),
	LABEL(43),
	OR(R2, 0x06), PUT(VIA_B, R2),
	GET(R0, VIA_B),
	LEFT(R3, 8), ORR(R0, R3),
	END(R0),

	/* Quadra, VIA2: the line is an input, pulled up, while the machine
	 * is on. Low switches it off. */
	LABEL(L_POWER_OFF),
	GET(R0, VIA_B), AND(R0, 0xFF & ~VIA2_POWER), PUT(VIA_B, R0),
	GET(R1, VIA_DIRB), OR(R1, VIA2_POWER), PUT(VIA_DIRB, R1),
	PUT(VIA_B, R0),
	END(R0)
};

/*
 * Interrupt preprocessing for the shift register. Label 1 returns port B, and
 * the byte above it if one came in. With the last event cb (2, 3) the
 * interrupt goes off and stays in the flag register, for the bridge starts at 0
 * when it has event cbs again, which turns it on.
 */
#define FLAG(f)		IMM(R1, 0), IMM(R2, (f)), \
			{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R2 }
#define UNLESS_OURS(n)	GET(R0, VIA_IFR), GET(R1, VIA_IER), ANDR(R0, R1), \
			AND(R0, INT_SR), \
			SKIPNZ(R0), BR(n)
static udi_pio_trans_t isr_list[] = {
	IMM(R0, IER_SET | INT_SR), PUT(VIA_IER, R0),
	FLAG(UDI_INTR_NO_EVENT),
	ENDI(0),

	LABEL(1),
	UNLESS_OURS(9),
	PUT(VIA_IFR, R0),
	GET(R0, VIA_B),
	GET(R3, VIA_ACR), AND(R3, 0x10),
	SKIPZ(R3), BR(4),
	GET(R3, VIA_SR),
	LEFT(R3, 8), ORR(R0, R3),
	LABEL(4),
	END(R0),

	LABEL(2), LABEL(3),
	UNLESS_OURS(9),
	IMM(R0, INT_SR), PUT(VIA_IER, R0),
	FLAG(UDI_INTR_NO_EVENT),
	ENDI(0),

	LABEL(9),
	FLAG(UDI_INTR_UNCLAIMED),
	ENDI(0)
};

/*
 * The PMU's own interrupt. Only a command to the PMU ends it, so nothing can be
 * done here, and the bus has to deliver it as an edge. It is lost while there
 * is no event cb, but then the driver is about to look anyway.
 */
static udi_pio_trans_t pmu_isr_list[] = {
	FLAG(UDI_INTR_NO_EVENT),
	ENDI(0),
	LABEL(1), LABEL(2),
	ENDI(0),
	LABEL(3),
	FLAG(UDI_INTR_NO_EVENT),
	ENDI(0)
};

/* ---- the loop --------------------------------------------------------------------- */

static udi_boolean_t next_request(adb_rdata_t *rd);
static void teardown(adb_rdata_t *rd);

static void
nothing(adb_rdata_t *rd)
{
	(void)rd;
}

static void
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result);

static void
start_trans(adb_rdata_t *rd, unsigned label, void (*then)(adb_rdata_t *rd))
{
	rd->io_busy = TRUE;
	rd->io_then = then;
	udi_pio_trans(trans_done, rd->io_gcb, rd->pio, (udi_index_t)label, NULL,
		      rd->mem);
}

static void
start_init(adb_rdata_t *rd, unsigned b_set, void (*then)(adb_rdata_t *rd))
{
	rd->mem->dirb_keep = rd->ctl->dirb_keep;
	rd->mem->dirb_set = rd->ctl->dirb_set;
	rd->mem->b_set = (udi_ubit8_t)b_set;
	rd->mem->ier_off = rd->ctl->ier_off;
	rd->touched = TRUE;
	start_trans(rd, L_INIT, then);
}

void
adb_trans(adb_rdata_t *rd, unsigned label)
{
	start_trans(rd, label, NULL);
}

/* sr < 0: no byte. The lines in low go low, those in high go high. */
void
adb_step(adb_rdata_t *rd, unsigned guard, unsigned acr, int sr, unsigned low,
	 unsigned high, unsigned read)
{
	adb_step_t *s = &rd->mem->step;

	s->guard = (udi_ubit8_t)guard;
	s->acr = (udi_ubit8_t)acr;
	s->write = sr >= 0;
	s->sr = (udi_ubit8_t)(sr >= 0 ? sr : 0);
	s->keep = (udi_ubit8_t)~low;
	s->set = (udi_ubit8_t)high;
	s->read = (udi_ubit8_t)read;
	start_trans(rd, L_STEP, NULL);
}

static udi_time_t
ms_time(unsigned ms)
{
	udi_time_t t;

	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	return t;
}

static void
timer_done(udi_cb_t *gcb)
{
	adb_rdata_t *rd = gcb->context;

	rd->tmo_busy = FALSE;
	rd->tmo_done = TRUE;
	adb_run(rd);
}

void
adb_wait_end(adb_rdata_t *rd)
{
	if (rd->tmo_busy)
		udi_timer_cancel(rd->tmo_gcb);
	rd->tmo_busy = rd->tmo_done = FALSE;
}

void
adb_wait_once(adb_rdata_t *rd, unsigned ms)
{
	adb_wait_end(rd);
	rd->kicked = TRUE;
	rd->tmo_ms = ms;
	rd->tmo_busy = TRUE;
	udi_timer_start(timer_done, rd->tmo_gcb, ms_time(ms));
}

void
adb_wait(adb_rdata_t *rd, unsigned ms)
{
	adb_wait_once(rd, ms);
	rd->kicked = FALSE;
}

static void
pause_done(udi_cb_t *gcb)
{
	adb_rdata_t *rd = gcb->context;

	rd->pausing = FALSE;
	rd->pause_then(rd);
	adb_run(rd);
}

/* No new request for a while. The controller may still say something. */
static void
pause(adb_rdata_t *rd, unsigned ms, void (*then)(adb_rdata_t *rd))
{
	rd->pausing = TRUE;
	rd->pause_then = then;
	udi_timer_start(pause_done, rd->pause_gcb, ms_time(ms));
}

static void
timed_out(adb_rdata_t *rd)
{
	if (rd->kicked) {
		rd->ctl->timeout(rd);
		return;
	}
	/* If an interrupt was lost it comes again now. */
	adb_wait_once(rd, rd->tmo_ms);
	start_init(rd, 0, nothing);
}

void
adb_complete(adb_rdata_t *rd, udi_status_t st)
{
	adb_done_t *done = rd->req.done;

	adb_wait_end(rd);
	rd->req.op = REQ_NONE;
	rd->req.done = NULL;
	if (st == UDI_STAT_TIMEOUT)
		rd->resync = rd->retry = TRUE;
	if (done != NULL)
		done(rd, st);
}

static void
access_failed(adb_rdata_t *rd)
{
	void (*then)(adb_rdata_t *rd) = rd->io_then;

	rd->io_then = NULL;
	if (rd->down) {
		then(rd);		/* goes on without the VIA */
		return;
	}
	udi_debug_printf("adb: a register access failed (%d)\n",
			 (int)rd->io_status);
	rd->state = 0;
	rd->resync = rd->retry = TRUE;
	adb_complete(rd, UDI_STAT_HW_PROBLEM);
}

/* The next step, if there is one. A register access ends the round, unless it
 * is over at once. */
static udi_boolean_t
one_step(adb_rdata_t *rd)
{
	void (*then)(adb_rdata_t *rd);
	udi_ubit16_t v;

	if (rd->io_busy)
		return FALSE;
	if (rd->io_done) {
		rd->io_done = FALSE;
		if (rd->io_status != UDI_OK) {
			access_failed(rd);
			return TRUE;
		}
		then = rd->io_then;
		rd->io_then = NULL;
		if (then != NULL)
			then(rd);
		else
			rd->ctl->access(rd, rd->io_result & 0xFFU,
					(unsigned)rd->io_result >> 8);
		return TRUE;
	}
	if (rd->down)
		return FALSE;
	if (rd->event) {
		rd->event = FALSE;
		v = rd->event_result;
		rd->ctl->event(rd, v & 0xFFU, (unsigned)v >> 8);
		return TRUE;
	}
	if (rd->tmo_done) {
		rd->tmo_done = FALSE;
		timed_out(rd);
		return TRUE;
	}
	if (rd->ctl->more != NULL && rd->ctl->more(rd))
		return TRUE;
	return rd->state == 0 && rd->req.op == REQ_NONE && next_request(rd);
}

void
adb_run(adb_rdata_t *rd)
{
	if (rd->running)
		return;
	rd->running = TRUE;
	while (one_step(rd))
		;
	rd->running = FALSE;
}

static void
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	adb_rdata_t *rd = gcb->context;

	(void)buf;
	rd->io_busy = FALSE;
	rd->io_done = TRUE;
	rd->io_status = st;
	rd->io_result = result;
	adb_run(rd);
}

/* ---- requests to the controller ------------------------------------------------------ */

static void
sync_begin(adb_rdata_t *rd)
{
	rd->ctl->begin(rd);
}

/* Only next_request() and what it calls may do this. */
static void
request(adb_rdata_t *rd, int op, udi_ubit32_t value, adb_done_t *done)
{
	rd->req.op = op;
	rd->req.value = value;
	rd->req.done = done;
	rd->n_reply = 0;
	if (op == REQ_SYNC && rd->ctl->n_intr != 0)
		start_init(rd, rd->ctl->b_set, sync_begin);
	else
		rd->ctl->begin(rd);
}

static void
adb_request(adb_rdata_t *rd, unsigned cmd, int n, unsigned b0, unsigned b1,
	    adb_done_t *done)
{
	rd->req.cmd = (udi_ubit8_t)cmd;
	rd->req.n = (udi_ubit8_t)n;
	rd->req.data[0] = (udi_ubit8_t)b0;
	rd->req.data[1] = (udi_ubit8_t)b1;
	request(rd, REQ_ADB, 0, done);
}

/* Register 3 has the address and the handler. 0xFE instead of a handler moves
 * the device unless it collided with another when it last answered. 0x60 keeps
 * its service requests on. */
static void
move(adb_rdata_t *rd, unsigned from, unsigned to, unsigned handler,
     adb_done_t *done)
{
	adb_request(rd, ADB_LISTEN(from, 3), 2, 0x60 | to, handler, done);
}

/* ---- events ----------------------------------------------------------------------------- */

/*
 * Tell the client what it does not know yet. Without a free cb the changes
 * wait, and the next batch says DROPPED as intermediate states may be gone.
 */
static void
report(adb_dev_t *d)
{
	udi_x_input_event_cb_t *cb;

	while (d->child == C_BOUND) {
		d->held = FALSE;
		if (!d->state_lost && !adb_state_pending(&d->state))
			return;
		if (d->n_ev_free == 0) {
			d->held = d->dropped = TRUE;
			return;
		}
		cb = d->ev_free[--d->n_ev_free];
		cb->count = (udi_ubit8_t)adb_state_events(&d->state, cb->ev);
		cb->flags = (udi_ubit8_t)
			((d->dropped ? UDI_X_INPUT_DROPPED : 0) |
			 (d->state_lost ? UDI_X_INPUT_STATE_LOST : 0));
		cb->frame_seq = d->frame;
		if (adb_state_pending(&d->state))
			cb->flags |= UDI_X_INPUT_MORE;
		else
			d->frame++;
		cb->ev_time.sec = cb->ev_time.nsec = 0;
		d->dropped = d->state_lost = FALSE;
		udi_x_input_event_ind(cb);
	}
}

void
adb_input(adb_rdata_t *rd, unsigned cmd, const udi_ubit8_t *data, int n)
{
	adb_dev_t *d;
	int i;

	for (i = 0; i < rd->n_dev && rd->dev[i].addr != ADB_ADDR(cmd); i++)
		;
	if (i == rd->n_dev || !ADB_IS_POLL(cmd) || n < 2 || rd->suspended ||
	    rd->setup != 0)
		return;
	d = &rd->dev[i];
	if (d->state.mouse) {
		adb_state_motion(&d->state, data);
	} else if ((data[0] & 0x7F) == 0x7F) {
		/* the power key alone: 7F 7F and FF FF */
		if (data[0] == data[1])
			adb_state_power_key(&d->state, data[0] == 0x7F);
	} else {
		/* One key may go down and up in the same two bytes. */
		adb_state_key(&d->state, data[0]);
		report(d);
		adb_state_key(&d->state, data[1]);
	}
	report(d);
}

/* ---- setting up the bus ------------------------------------------------------------------- */

enum {
	S_NONE,
	S_SYNC,
	S_QUIET,	/* no polling meanwhile */
	S_RESET,	/* all devices back to their first addresses */
	S_TALK,		/* does anybody answer at rd->scan? */
	S_MOVE,		/* then one of them may go elsewhere */
	S_MOVED,	/* did it? */
	S_BACK,		/* the last one returns */
	S_IS_BACK,
	S_HANDLER,	/* keyboards tell left from right, if they can */
	S_LEDS,
	S_POLL,
	S_END
};

#define FIRST_FREE	8	/* no device has these addresses after a reset */
#define LAST_ADDR	15

static void bind_done(adb_rdata_t *rd);
static void bind_fail(adb_rdata_t *rd, udi_status_t st);

static void
setup_end(adb_rdata_t *rd, udi_status_t st)
{
	udi_mgmt_cb_t *m = rd->power_mgmt;

	rd->setup = S_NONE;
	if (st != UDI_OK)
		udi_debug_printf("adb: %s cannot be set up (%d)\n",
				 rd->ctl->name, (int)st);
	if (rd->bound_ev != NULL) {
		if (st == UDI_OK)
			bind_done(rd);
		else
			bind_fail(rd, st);
		return;
	}
	/* RESUME. If it failed the next request tries again. */
	rd->resync = st != UDI_OK;
	rd->retry = FALSE;
	rd->power_mgmt = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
}

/* A keyboard or mouse that came from rd->scan is now at addr. */
static void
found(adb_rdata_t *rd, unsigned addr)
{
	adb_dev_t *d;
	int i;

	if (rd->scan == ADB_KEYBOARD || rd->scan == ADB_MOUSE) {
		for (i = 0; i < rd->n_dev; i++)
			if (rd->dev[i].orig == rd->scan &&
			    rd->dev[i].rank == rd->rank)
				break;
		/* The children stay those of the bind. */
		if (i < rd->n_dev || (rd->bound_ev != NULL && i < N_DEV)) {
			d = &rd->dev[i];
			d->addr = (udi_ubit8_t)addr;
			d->orig = (udi_ubit8_t)rd->scan;
			d->rank = (udi_ubit8_t)rd->rank;
			d->state.mouse = rd->scan == ADB_MOUSE;
			if (i == rd->n_dev)
				rd->n_dev++;
		}
	}
	rd->rank++;
}

static void
scan_next(adb_rdata_t *rd)
{
	rd->moved = 0;
	rd->rank = 0;
	rd->setup = ++rd->scan < FIRST_FREE ? S_TALK : S_HANDLER;
	rd->dev_i = 0;
}

static void
setup_done(adb_rdata_t *rd, udi_status_t st)
{
	udi_boolean_t there = st == UDI_OK && rd->n_reply >= 2;

	if (rd->setup == S_RESET && st == UDI_STAT_NOT_RESPONDING) {
		/* A PMU says nothing if there is no bus. */
		udi_debug_printf("adb: %s without ADB\n", rd->ctl->name);
		rd->no_bus = TRUE;
		rd->setup = S_END;
		return;
	}
	if (st != UDI_OK) {
		setup_end(rd, st);
		return;
	}
	switch (rd->setup) {
	case S_SYNC:
		rd->resync = FALSE;
		rd->setup = rd->ctl->adb ? S_QUIET : S_END;
		return;
	case S_QUIET:
		rd->poll_mask = 0;
		rd->setup = S_RESET;
		return;
	case S_RESET:
		rd->scan = 0;
		rd->next_free = FIRST_FREE;
		scan_next(rd);
		pause(rd, T_RESET, nothing);
		return;
	case S_TALK:
		/* Each of several devices at an address goes to its own, until
		 * nobody is left. The last one can come back. */
		if (!there)
			rd->setup = rd->moved != 0 ? S_BACK : S_TALK;
		else if (rd->next_free <= LAST_ADDR)
			rd->setup = S_MOVE;
		if (rd->setup != S_TALK)
			return;
		/* or there are more than addresses */
		if (rd->moved != 0)
			found(rd, rd->moved);
		if (there)
			found(rd, rd->scan);
		scan_next(rd);
		return;
	case S_MOVE:
		rd->setup = S_MOVED;
		return;
	case S_MOVED:
		if (!there) {
			/* It stays where it is, and so do any behind it. */
			if (rd->moved != 0)
				found(rd, rd->moved);
			found(rd, rd->scan);
			scan_next(rd);
			return;
		}
		if (rd->moved != 0)
			found(rd, rd->moved);
		rd->moved = rd->next_free++;
		rd->setup = S_TALK;
		return;
	case S_BACK:
		rd->setup = S_IS_BACK;
		return;
	case S_IS_BACK:
		found(rd, there ? rd->scan : rd->moved);
		if (there && rd->moved == rd->next_free - 1)
			rd->next_free--;
		scan_next(rd);
		return;
	case S_HANDLER:
		rd->setup = S_LEDS;
		return;
	case S_LEDS:
		rd->dev_i++;
		rd->setup = S_HANDLER;
		return;
	case S_POLL:
		rd->setup = S_END;
		return;
	default:
		return;
	}
}

static void
setup_step(adb_rdata_t *rd)
{
	const adb_dev_t *d;
	udi_ubit32_t mask = 0;
	int i;

	if (rd->setup == S_HANDLER)
		while (rd->dev_i < rd->n_dev && (rd->dev[rd->dev_i].state.mouse ||
						 rd->dev[rd->dev_i].addr == 0))
			rd->dev_i++;
	if (rd->setup == S_HANDLER && rd->dev_i == rd->n_dev)
		rd->setup = S_POLL;
	d = &rd->dev[rd->dev_i];
	switch (rd->setup) {
	case S_SYNC:
		request(rd, REQ_SYNC, 0, setup_done);
		return;
	case S_QUIET:
		request(rd, REQ_POLL_OFF, 0, setup_done);
		return;
	case S_RESET:
		for (i = 0; i < rd->n_dev; i++)
			rd->dev[i].addr = 0;
		adb_request(rd, ADB_RESET, 0, 0, 0, setup_done);
		return;
	case S_TALK:
	case S_IS_BACK:
		adb_request(rd, ADB_TALK(rd->scan, 3), 0, 0, 0, setup_done);
		return;
	case S_MOVED:
		adb_request(rd, ADB_TALK(rd->next_free, 3), 0, 0, 0, setup_done);
		return;
	case S_MOVE:
		move(rd, rd->scan, rd->next_free, 0xFE, setup_done);
		return;
	case S_BACK:
		move(rd, rd->moved, rd->scan, 0xFE, setup_done);
		return;
	case S_HANDLER:
		move(rd, d->addr, d->addr, 3, setup_done);
		return;
	case S_LEDS:
		adb_request(rd, ADB_LISTEN(d->addr, 2), 2, 0xFF,
			    0xFFU & ~(unsigned)d->leds, setup_done);
		return;
	case S_POLL:
		for (i = 0; i < rd->n_dev; i++)
			if (rd->dev[i].addr != 0)
				mask |= 1UL << rd->dev[i].addr;
		rd->poll_mask = mask;
		request(rd, mask != 0 ? REQ_POLL_ON : REQ_POLL_OFF, mask,
			setup_done);
		return;
	default:
		setup_end(rd, UDI_OK);
		return;
	}
}

/* ---- the clock ------------------------------------------------------------------------------ */

static void
clock_answer(adb_rdata_t *rd, udi_status_t st)
{
	udi_x_rtc_time_cb_t *cb = rd->clock_q[0];
	udi_x_rtc_bind_cb_t *unbind = rd->clock_unbind;
	int i;

	rd->clock_busy = rd->written = FALSE;
	rd->clock_n--;
	for (i = 0; i < rd->clock_n; i++)
		rd->clock_q[i] = rd->clock_q[i + 1];
	udi_x_rtc_time_ack(cb, st);
	if (unbind != NULL) {
		rd->clock_unbind = NULL;
		udi_x_rtc_unbind_ack(unbind);
	}
}

static void
clock_done(adb_rdata_t *rd, udi_status_t st)
{
	udi_x_rtc_time_cb_t *cb = rd->clock_q[0];

	if (st != UDI_OK) {
		clock_answer(rd, st);
		return;
	}
	if (cb->op == UDI_X_RTC_GET_TIME) {
		adb_date_of(rd->value, &cb->time);
		cb->flags = cb->time.year < ADB_MIN_YEAR ? UDI_X_RTC_F_INVALID : 0;
	} else if (rd->clock_unbind != NULL && !rd->written) {
		st = UDI_STAT_TERMINATED;	/* nobody waits for the check */
	} else if (!rd->written) {
		rd->written = TRUE;
		rd->clock_busy = FALSE;		/* the reading is next */
		return;
	} else if (rd->value - rd->set_to > SET_SLACK) {
		udi_debug_printf("adb: the clock did not take the time\n");
		st = UDI_STAT_HW_PROBLEM;
	}
	clock_answer(rd, st);
}

static void
clock_next(adb_rdata_t *rd)
{
	udi_x_rtc_time_cb_t *cb = rd->clock_q[0];

	rd->clock_busy = TRUE;
	if (cb->op == UDI_X_RTC_GET_TIME || rd->written) {
		request(rd, REQ_CLOCK_GET, 0, clock_done);
	} else {
		(void)adb_seconds_of(&cb->time, &rd->set_to);	/* it is valid */
		request(rd, REQ_CLOCK_SET, rd->set_to, clock_done);
	}
}

/* ---- power control and parameter RAM --------------------------------------------------------- */

static void
still_on(adb_rdata_t *rd)
{
	gio_children_done(&rd->gio, UDI_STAT_NOT_RESPONDING);
}

static void
power_done(adb_rdata_t *rd, udi_status_t st)
{
	/* A controller that is silent may be going down as well. */
	if (st == UDI_OK || st == UDI_STAT_TIMEOUT)
		pause(rd, T_POWER, still_on);
	else
		gio_children_done(&rd->gio, st);
}

static void
ram_done(adb_rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->gio.req;
	udi_boolean_t write = cb->op == UDI_GIO_OP_WRITE;

	if (st == UDI_OK && rd->gio_check &&
	    rd->reply[0] != rd->ram[rd->gio_done]) {
		udi_debug_printf("adb: the parameter RAM does not keep what is "
				 "written\n");
		st = UDI_STAT_DATA_ERROR;
	}
	if (st != UDI_OK) {
		gio_children_done(&rd->gio, st);
		return;
	}
	if (!write)
		rd->ram[rd->gio_done] = rd->reply[0];
	if (write && !rd->gio_check) {
		rd->gio_check = TRUE;
	} else {
		rd->gio_check = FALSE;
		rd->gio_done++;
	}
	if (rd->gio_done < rd->gio_n) {
		rd->gio_waits = TRUE;
		/* A byte takes a fraction of a millisecond in one access. Others
		 * want the processor too. */
		if (rd->gio_done % RAM_PIECE == 0 && !rd->gio_check)
			pause(rd, 1, nothing);
	} else if (write)
		gio_children_done(&rd->gio, UDI_OK);
	else
		gio_children_reply(&rd->gio, rd->ram, rd->gio_n, rd->path);
}

static void
gio_next(adb_rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->gio.req;

	rd->gio_waits = FALSE;
	if (rd->ctl->gio_size == 0) {
		request(rd, cb->op == POWER_GIO_OP_OFF ? REQ_OFF : REQ_RESET, 0,
			power_done);
		return;
	}
	rd->req.data[0] = rd->ram[rd->gio_done];
	request(rd, cb->op == UDI_GIO_OP_WRITE && !rd->gio_check ?
		REQ_RAM_WRITE : REQ_RAM_READ, rd->gio_at + rd->gio_done,
		ram_done);
}

gio_children_t *
gio_children_of(void *rdata)
{
	return &((adb_rdata_t *)rdata)->gio;
}

void
gio_children_start(void *rdata)
{
	adb_rdata_t *rd = rdata;
	udi_gio_xfer_cb_t *cb = rd->gio.req;
	const udi_gio_rw_params_t *p = cb->tr_params;
	udi_ubit32_t size = rd->ctl->gio_size;
	udi_size_t n = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_status_t st = UDI_OK;

	if (size != 0) {
		if (cb->op != UDI_GIO_OP_READ && cb->op != UDI_GIO_OP_WRITE)
			st = UDI_STAT_NOT_SUPPORTED;
		else if (p->offset_hi != 0 || p->offset_lo > size ||
			 n > size - p->offset_lo)
			st = UDI_STAT_NOT_UNDERSTOOD;
	} else if (cb->op != POWER_GIO_OP_OFF &&
		   (cb->op != POWER_GIO_OP_RESET || !rd->ctl->adb)) {
		st = UDI_STAT_NOT_SUPPORTED;
	} else if (p->offset_lo != 0 || p->offset_hi != 0 || n != 0) {
		st = UDI_STAT_NOT_UNDERSTOOD;
	}
	if (st != UDI_OK || (size != 0 && n == 0)) {
		gio_children_done(&rd->gio, st);
		return;
	}
	if (size != 0) {
		rd->gio_at = p->offset_lo;
		rd->gio_n = (udi_ubit32_t)n;
		if (cb->op == UDI_GIO_OP_WRITE)
			udi_buf_read(cb->data_buf, 0, n, rd->ram);
	}
	rd->gio_done = 0;
	rd->gio_check = FALSE;
	rd->gio_waits = TRUE;
	adb_run(rd);
}

/* The common code keeps an unbind until the request that it has begun ends. If
 * that only waits its turn, adb_run() ends it now. */
static void
a_gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	adb_rdata_t *rd = ((gio_child_chan_t *)UDI_GCB(cb)->context)->rdata;

	gio_children_ops.gio_unbind_req_op(cb);
	adb_run(rd);
}

static void
a_gio_bind_req(udi_gio_bind_cb_t *cb)
{
	gio_children_ops.gio_bind_req_op(cb);
}

static void
a_gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	gio_children_ops.gio_xfer_req_op(cb);
}

/* ---- LEDs, and the polling of a Quadra ----------------------------------------------------------- */

static void
led_answer(adb_dev_t *d, udi_status_t st)
{
	udi_x_input_ctrl_cb_t *cb = d->ledq[d->led_head];

	d->led_head = (d->led_head + 1) % N_LED;
	d->led_len--;
	udi_x_input_ctrl_ack(cb, st);
}

static void
leds_done(adb_rdata_t *rd, udi_status_t st)
{
	adb_dev_t *d = &rd->dev[rd->led_dev];

	/* An unbind has answered the request meanwhile. */
	if (d->led_busy)
		led_answer(d, st);
	d->led_busy = FALSE;
}

static void
leds_next(adb_rdata_t *rd, int i)
{
	adb_dev_t *d = &rd->dev[i];

	/* also if the keyboard misses it: it gets them at the RESUME */
	d->leds = d->ledq[d->led_head]->arg & LEDS;
	if (d->addr == 0) {
		led_answer(d, UDI_STAT_NOT_RESPONDING);
		return;
	}
	d->led_busy = TRUE;
	rd->led_dev = i;
	adb_request(rd, ADB_LISTEN(d->addr, 2), 2, 0xFF,
		    0xFFU & ~(unsigned)d->leds, leds_done);
}

static void
polled(adb_rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK)
		adb_input(rd, rd->req.cmd, rd->reply, rd->n_reply);
	else
		rd->last_talk = rd->req.cmd;	/* not again and again */
}

/* The transceiver polls one device. Go on to the next if that one asks, and also
 * after another Talk command, which it would repeat instead. */
static udi_boolean_t
poll_next(adb_rdata_t *rd)
{
	int i;

	if (!rd->ctl->host_polls || rd->poll_mask == 0 ||
	    (!rd->srq && ADB_IS_POLL(rd->last_talk)))
		return FALSE;
	rd->srq = FALSE;
	for (i = 0; i < rd->n_dev; i++) {
		rd->poll_dev = (rd->poll_dev + 1) % rd->n_dev;
		if (rd->dev[rd->poll_dev].addr != 0)
			break;
	}
	adb_request(rd, ADB_TALK(rd->dev[rd->poll_dev].addr, 0), 0, 0, 0, polled);
	return TRUE;
}

/* ---- what is next --------------------------------------------------------------------------------- */

#define TURN_CLOCK	0
#define TURN_GIO	1
#define TURN_POLL	2
#define TURN_DEV	3

static udi_boolean_t
waiting(const adb_rdata_t *rd)
{
	int i;

	for (i = 0; i < rd->n_dev; i++)
		if (rd->dev[i].led_len > 0)
			return TRUE;
	return rd->clock_n > 0 || rd->gio_waits;
}

/* The controller does not answer. */
static void
refuse_all(adb_rdata_t *rd, udi_status_t st)
{
	int i, n = rd->clock_n;

	while (n-- > 0)
		clock_answer(rd, st);
	if (rd->gio_waits) {
		rd->gio_waits = FALSE;
		gio_children_done(&rd->gio, st);
	}
	for (i = 0; i < rd->n_dev; i++)
		for (n = rd->dev[i].led_len; n > 0; n--)
			led_answer(&rd->dev[i], st);
}

static void
polls_again(adb_rdata_t *rd, udi_status_t st)
{
	(void)st;
	rd->retry = FALSE;
}

static void
sync_done(adb_rdata_t *rd, udi_status_t st)
{
	rd->resync = st != UDI_OK;
	rd->retry = FALSE;
	if (st != UDI_OK) {
		udi_debug_printf("adb: %s does not answer (%d)\n", rd->ctl->name,
				 (int)st);
		refuse_all(rd, st);
	}
}

static void
suspend_done(adb_rdata_t *rd, udi_status_t st)
{
	udi_mgmt_cb_t *m = rd->power_mgmt;

	(void)st;
	rd->suspended = TRUE;
	rd->power_mgmt = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
quiet_done(adb_rdata_t *rd, udi_status_t st)
{
	(void)st;
	rd->quiet = TRUE;
}

/* Begin a request if there is one. TRUE: something was done. */
static udi_boolean_t
next_request(adb_rdata_t *rd)
{
	int i, turn;

	if (rd->leaving) {
		if (rd->pausing)
			udi_timer_cancel(rd->pause_gcb);
		rd->pausing = FALSE;
		if (rd->up && !rd->quiet && rd->ctl->adb && !rd->no_bus &&
		    !rd->resync && !rd->suspended) {
			request(rd, REQ_POLL_OFF, 0, quiet_done);
			return TRUE;
		}
		rd->down = TRUE;
		teardown(rd);
		return TRUE;
	}
	if (rd->pausing)
		return FALSE;
	if (rd->gio_waits && rd->gio_child[0].unbind != NULL) {
		/* also while suspended */
		rd->gio_waits = FALSE;
		gio_children_done(&rd->gio, UDI_STAT_TERMINATED);
		return TRUE;
	}
	if (rd->setup != S_NONE) {
		setup_step(rd);
		return TRUE;
	}
	if (rd->power_mgmt != NULL) {
		if (rd->ctl->adb && !rd->no_bus && !rd->resync)
			request(rd, REQ_POLL_OFF, 0, suspend_done);
		else
			suspend_done(rd, UDI_OK);
		return TRUE;
	}
	if (!rd->up || rd->suspended)
		return FALSE;
	if (rd->resync) {
		if (!rd->retry && !waiting(rd))
			return FALSE;
		rd->poll_lost = rd->poll_mask != 0;
		request(rd, REQ_SYNC, 0, sync_done);
		return TRUE;
	}
	if (rd->poll_lost) {
		rd->poll_lost = FALSE;
		request(rd, REQ_POLL_ON, rd->poll_mask, polls_again);
		return TRUE;
	}
	for (i = 0; i < TURN_DEV + rd->n_dev; i++) {
		turn = rd->turn++ % (TURN_DEV + rd->n_dev);
		rd->turn %= TURN_DEV + rd->n_dev;
		if (turn == TURN_CLOCK && rd->clock_n > 0) {
			clock_next(rd);
			return TRUE;
		}
		if (turn == TURN_GIO && rd->gio_waits) {
			gio_next(rd);
			return TRUE;
		}
		if (turn == TURN_POLL && poll_next(rd))
			return TRUE;
		if (turn >= TURN_DEV && rd->dev[turn - TURN_DEV].led_len > 0) {
			leds_next(rd, turn - TURN_DEV);
			return TRUE;
		}
	}
	return FALSE;
}

/* ---- udi_x_input provider ---------------------------------------------------------------------- */

static void
a_child_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* the device of an input child's channel */
static adb_dev_t *
dev_of(udi_cb_t *gcb)
{
	const adb_chan_t *ch = gcb->context;

	return &((adb_rdata_t *)ch->rdata)->dev[ch->child_ID - CHILD_DEV];
}

static void
ev_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	adb_dev_t *d = dev_of(gcb);
	udi_x_input_bind_cb_t *b = UDI_MCB(gcb, udi_x_input_bind_cb_t);
	udi_boolean_t mouse = d->state.mouse;

	new_cb->context = gcb->context;
	d->ev_free[d->n_ev_free++] = UDI_MCB(new_cb, udi_x_input_event_cb_t);
	if (++d->n_ev < N_EV) {
		udi_cb_alloc(ev_got, gcb, A_CB_EVENT, d->chan);
		return;
	}
	b->meta_version = UDI_X_INPUT_VERSION;
	b->max_req = (udi_ubit8_t)(mouse ? 0 : N_LED);
	b->n_ind = N_EV;
	b->instance_flags = 0;
	b->kinds = (udi_ubit8_t)(mouse ? UDI_X_INPUT_KIND_POINTER :
				 UDI_X_INPUT_KIND_KEYBOARD);
	b->n_buttons = (udi_ubit8_t)(mouse ? 2 : 0);
	b->leds = (udi_ubit8_t)(mouse ? 0 : LEDS);
	b->max_contacts = 0;
	b->vendor_id = b->product_id = b->version = 0;
	b->bus_type = UDI_X_INPUT_BUS_OTHER;
	b->props = (udi_ubit16_t)(mouse ? UDI_X_INPUT_PROP_POINTER : 0);
	b->n_desc = 0;
	adb_state_new_client(&d->state);
	d->held = d->dropped = d->state_lost = FALSE;
	d->frame = 0;
	d->child = C_BOUND;
	udi_x_input_bind_ack(b, UDI_OK);
	report(d);		/* keys that are down already */
}

static void
a_in_bind_req(udi_x_input_bind_cb_t *cb)
{
	const adb_chan_t *ch = UDI_GCB(cb)->context;
	const adb_rdata_t *rd = ch->rdata;
	adb_dev_t *d = dev_of(UDI_GCB(cb));

	if (cb->meta_version != UDI_X_INPUT_VERSION) {
		cb->meta_version = UDI_X_INPUT_VERSION;
		udi_x_input_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (!rd->up || ch->child_ID - CHILD_DEV >= (udi_ubit32_t)rd->n_dev ||
	    d->child != C_NONE) {
		udi_x_input_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	d->child = C_BINDING;
	d->chan = UDI_GCB(cb)->channel;
	d->n_ev = d->n_ev_free = 0;
	udi_cb_alloc(ev_got, UDI_GCB(cb), A_CB_EVENT, d->chan);
}

/* once all event cbs are back */
static void
child_gone(adb_dev_t *d)
{
	udi_x_input_bind_cb_t *cb = d->unbind_cb;

	if (d->n_ev_free < d->n_ev)
		return;
	while (d->n_ev_free > 0)
		udi_cb_free(UDI_GCB(d->ev_free[--d->n_ev_free]));
	d->n_ev = 0;
	d->unbind_cb = NULL;
	d->child = C_NONE;
	udi_x_input_unbind_ack(cb);
}

static void
a_in_unbind_req(udi_x_input_bind_cb_t *cb)
{
	adb_dev_t *d = dev_of(UDI_GCB(cb));

	if (d->child != C_BOUND) {
		udi_x_input_unbind_ack(cb);
		return;
	}
	d->child = C_UNBINDING;
	d->unbind_cb = cb;
	/* a command under way goes on, and nobody waits for it */
	d->led_busy = FALSE;
	while (d->led_len > 0)
		led_answer(d, UDI_STAT_TERMINATED);
	child_gone(d);
}

static void
a_in_event_res(udi_x_input_event_cb_t *cb)
{
	adb_dev_t *d = dev_of(UDI_GCB(cb));

	d->ev_free[d->n_ev_free++] = cb;
	if (d->child == C_UNBINDING)
		child_gone(d);
	else if (d->held)
		report(d);
}

static void
a_in_ctrl_req(udi_x_input_ctrl_cb_t *cb)
{
	const adb_chan_t *ch = UDI_GCB(cb)->context;
	adb_dev_t *d = dev_of(UDI_GCB(cb));

	if (cb->op != UDI_X_INPUT_CTRL_SET_LEDS || d->state.mouse)
		udi_x_input_ctrl_ack(cb, UDI_STAT_NOT_SUPPORTED);
	else if (d->child != C_BOUND)
		udi_x_input_ctrl_ack(cb, UDI_STAT_INVALID_STATE);
	else if (d->led_len == N_LED)
		udi_x_input_ctrl_ack(cb, UDI_STAT_BUSY);
	else {
		d->ledq[(d->led_head + d->led_len++) % N_LED] = cb;
		adb_run(ch->rdata);
	}
}

/* ---- udi_x_rtc provider --------------------------------------------------------------------------- */

static void
a_rtc_bind_req(udi_x_rtc_bind_cb_t *cb)
{
	adb_rdata_t *rd = ((adb_chan_t *)UDI_GCB(cb)->context)->rdata;

	if (cb->meta_version != UDI_X_RTC_VERSION) {
		cb->meta_version = UDI_X_RTC_VERSION;
		udi_x_rtc_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (!rd->up || !rd->ctl->clock || rd->clock_bound) {
		udi_x_rtc_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->clock_bound = TRUE;
	cb->max_req = N_CLOCK;
	cb->n_ind = 0;
	cb->instance_flags = 0;
	cb->caps = 0;
	cb->alarm_res = 0;
	cb->min_year = ADB_MIN_YEAR;
	cb->max_year = ADB_MAX_YEAR;
	cb->resolution_ms = 1000;
	cb->alarm_max_ahead = 0;
	cb->set_phase_ns = 0;
	udi_x_rtc_bind_ack(cb, UDI_OK);
}

static void
a_rtc_unbind_req(udi_x_rtc_bind_cb_t *cb)
{
	adb_rdata_t *rd = ((adb_chan_t *)UDI_GCB(cb)->context)->rdata;
	int keep = rd->clock_busy;		/* the first goes on */

	rd->clock_bound = FALSE;
	/* A time that is set but not read back yet: a suspended driver would not
	 * get to that. */
	if (!keep)
		rd->written = FALSE;
	while (rd->clock_n > keep)
		udi_x_rtc_time_ack(rd->clock_q[--rd->clock_n],
				   UDI_STAT_TERMINATED);
	if (rd->clock_n > 0)
		rd->clock_unbind = cb;
	else
		udi_x_rtc_unbind_ack(cb);
}

static void
a_rtc_time_req(udi_x_rtc_time_cb_t *cb)
{
	adb_rdata_t *rd = ((adb_chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_ubit32_t seconds;
	udi_status_t st = UDI_OK;

	cb->flags = 0;
	cb->reserved = 0;
	cb->tz_min = UDI_X_RTC_TZ_NONE;
	cb->sampled.sec = cb->sampled.nsec = 0;
	if (cb->op != UDI_X_RTC_GET_TIME && cb->op != UDI_X_RTC_SET_TIME)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (!rd->clock_bound)
		st = UDI_STAT_TERMINATED;
	else if (cb->op == UDI_X_RTC_SET_TIME &&
		 !adb_seconds_of(&cb->time, &seconds))
		st = UDI_STAT_INVALID_STATE;
	else if (rd->clock_n == N_CLOCK)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_x_rtc_time_ack(cb, st);
		return;
	}
	rd->clock_q[rd->clock_n++] = cb;
	adb_run(rd);
}

/* There are no events. */
static void
a_rtc_event_res(udi_x_rtc_event_cb_t *cb)
{
	(void)cb;
}

/* ---- interrupts ------------------------------------------------------------------------------------ */

static void
a_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	adb_rdata_t *rd = UDI_GCB(cb)->context;
	udi_boolean_t pmu = UDI_GCB(cb)->channel == rd->intr_chan[1];
	udi_ubit16_t v = cb->intr_result;

	(void)flags;
	udi_intr_event_rdy(cb);
	if (rd->down || !rd->touched)
		return;
	if (pmu) {
		rd->attention = TRUE;
	} else {
		rd->event = TRUE;
		rd->event_result = v;
	}
	adb_run(rd);
}

static void
a_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- bind -------------------------------------------------------------------------------------------- */

static void
a_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	adb_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_ev = UDI_GCB(cb);
	rd->bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb,
			      udi_bus_bind_cb_t);
	rd->pio = rd->isr[0] = rd->isr[1] = UDI_NULL_PIO_HANDLE;
	rd->intr_chan[0] = rd->intr_chan[1] = UDI_NULL_CHANNEL;
	udi_bus_bind_req(rd->bind_cb);
}

static void a_bus_unbind_ack(udi_bus_bind_cb_t *cb);

/* Give everything back, then fail the bind. */
static void
bind_fail(adb_rdata_t *rd, udi_status_t st)
{
	rd->bind_status = st;
	rd->leaving = TRUE;
	if (rd->running)
		return;			/* the loop goes on with that */
	rd->down = TRUE;
	teardown(rd);
}

static void attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type,
		     udi_size_t len);
static void mem_got(udi_cb_t *gcb, void *mem);
static void path_got(udi_cb_t *gcb, udi_buf_path_t path);
static void gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void pio_got(udi_cb_t *gcb, udi_pio_handle_t h);
static void isr_got(udi_cb_t *gcb, udi_pio_handle_t h);
static void intr_chan_got(udi_cb_t *gcb, udi_channel_t ch);
static void attach_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void intr_ev_got(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
a_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	       udi_ubit8_t endianness, udi_status_t st)
{
	adb_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	udi_dma_constraints_free(constraints);
	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	rd->on_bus = TRUE;
	udi_instance_attr_get(attr_got, UDI_GCB(cb), "compatible", 0, rd->attr,
			      sizeof rd->attr);
}

static void
attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	static const adb_ctl_t *const ctls[] = {
		&adb_cuda, &adb_pmu, &adb_macii, &adb_via2
	};
	adb_rdata_t *rd = gcb->context;
	udi_ubit32_t size = type == UDI_ATTR_UBIT32 && len == 4 ?
		UDI_ATTR32_GET(rd->attr) : 0;
	unsigned i;

	if (rd->ctl == NULL) {
		for (i = 0; i < NELEM(ctls); i++)
			if (type == UDI_ATTR_STRING && len > 0 &&
			    udi_strcmp((const char *)rd->attr,
				       ctls[i]->compatible) == 0)
				rd->ctl = ctls[i];
		if (rd->ctl == NULL) {
			bind_fail(rd, UDI_STAT_CANNOT_BIND);
			return;
		}
		udi_instance_attr_get(attr_got, gcb, "plat_reg0_size", 0,
				      rd->attr, sizeof rd->attr);
		return;
	}
	if (size != 0 && size < VIA_LEN) {
		udi_debug_printf("adb: %u bytes of registers are too few\n",
				 (unsigned)size);
		bind_fail(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_mem_alloc(mem_got, gcb, sizeof (adb_mem_t), UDI_MEM_MOVABLE);
}

static void
mem_got(udi_cb_t *gcb, void *mem)
{
	adb_rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_buf_path_alloc(path_got, gcb);
}

static void
path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	adb_rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_cb_alloc(gcb_got, gcb, A_CB_GCB, UDI_NULL_CHANNEL);
}

#define MAP(got, gcb, list) \
	udi_pio_map(got, gcb, 0, 0, VIA_LEN, list, NELEM(list), \
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0)

/* three of them */
static void
gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	adb_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->io_gcb == NULL)
		rd->io_gcb = new_cb;
	else if (rd->tmo_gcb == NULL)
		rd->tmo_gcb = new_cb;
	else
		rd->pause_gcb = new_cb;
	if (rd->pause_gcb == NULL)
		udi_cb_alloc(gcb_got, gcb, A_CB_GCB, UDI_NULL_CHANNEL);
	else
		MAP(pio_got, gcb, io_list);
}

static void
begin_setup(adb_rdata_t *rd)
{
	rd->setup = S_SYNC;
	adb_run(rd);
}

/* interrupt rd->n_attached is next */
static void
next_intr(adb_rdata_t *rd)
{
	if (rd->n_attached == rd->ctl->n_intr)
		begin_setup(rd);
	else if (rd->n_attached == 0)
		MAP(isr_got, rd->bound_ev, isr_list);
	else
		MAP(isr_got, rd->bound_ev, pmu_isr_list);
}

static void
pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	adb_rdata_t *rd = gcb->context;

	rd->pio = h;
	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t))
		bind_fail(rd, UDI_STAT_RESOURCE_UNAVAIL);
	else
		next_intr(rd);
}

static void
isr_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	adb_rdata_t *rd = gcb->context;

	rd->isr[rd->n_attached] = h;
	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	udi_channel_spawn(intr_chan_got, gcb, gcb->channel,
			  (udi_index_t)rd->n_attached, A_OPS_IRQ, rd);
}

static void
intr_chan_got(udi_cb_t *gcb, udi_channel_t ch)
{
	adb_rdata_t *rd = gcb->context;

	rd->intr_chan[rd->n_attached] = ch;
	udi_cb_alloc(attach_got, gcb, A_CB_INTR, UDI_GCB(rd->bind_cb)->channel);
}

static void
attach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	adb_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = (udi_index_t)rd->n_attached;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr[rd->n_attached];
	udi_intr_attach_req(a);
}

static void
a_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	adb_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_debug_printf("adb: no interrupt %d (%d)\n", rd->n_attached,
				 (int)st);
		bind_fail(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	/* the bridge unmaps it at the detach */
	rd->isr[rd->n_attached] = UDI_NULL_PIO_HANDLE;
	rd->n_intr_ev = 0;
	rd->n_attached++;
	udi_cb_alloc(intr_ev_got, rd->bound_ev, A_CB_INTR_EVENT,
		     rd->intr_chan[rd->n_attached - 1]);
}

static void
intr_ev_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	adb_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_intr_ev < N_INTR_EV)
		udi_cb_alloc(intr_ev_got, gcb, A_CB_INTR_EVENT,
			     rd->intr_chan[rd->n_attached - 1]);
	else
		next_intr(rd);
}

static void
bind_done(adb_rdata_t *rd)
{
	udi_cb_t *ev = rd->bound_ev;
	int i, mice = 0;

	for (i = 0; i < rd->n_dev; i++)
		mice += rd->dev[i].state.mouse;
	udi_debug_printf("adb: %s, keyboards: %d, mice: %d\n", rd->ctl->name,
			 rd->n_dev - mice, mice);
	rd->bound_ev = NULL;
	rd->up = TRUE;
	rd->gio.child = rd->gio_child;
	rd->gio.n = 1;
	rd->gio.size_lo = rd->ctl->gio_size;
	rd->gio.only = GIO_CHILDREN_ANY;
	rd->gio.open = TRUE;
	udi_channel_event_complete(UDI_MCB(ev, udi_channel_event_cb_t), UDI_OK);
}

/* ---- unbind, and the end of a failed bind ----------------------------------------------------------------- */

static void
detach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	adb_rdata_t *rd = gcb->context;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = rd;
	d->interrupt_idx = (udi_index_t)(rd->n_attached - 1);
	udi_intr_detach_req(d);
}

static void
a_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	adb_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->n_attached--;
	/* An event cb on its way may have turned the interrupt on again. */
	rd->touched = rd->ctl->n_intr != 0;
	teardown(rd);
}

/*
 * The last steps. Each that takes time calls this again: the interrupt off,
 * the detaches, off for good, and all is freed.
 */
static void
teardown(adb_rdata_t *rd)
{
	udi_cb_t **gcbs[3];
	int i;

	if (rd->touched) {
		rd->touched = FALSE;
		start_trans(rd, L_OFF, teardown);
		return;
	}
	if (rd->n_attached > 0) {
		udi_cb_alloc(detach_got, rd->tmo_gcb, A_CB_DETACH,
			     UDI_GCB(rd->bind_cb)->channel);
		return;
	}
	for (i = 0; i < 2; i++) {
		if (rd->intr_chan[i] != UDI_NULL_CHANNEL)
			udi_channel_close(rd->intr_chan[i]);
		rd->intr_chan[i] = UDI_NULL_CHANNEL;
		udi_pio_unmap(rd->isr[i]);
		rd->isr[i] = UDI_NULL_PIO_HANDLE;
	}
	udi_pio_unmap(rd->pio);
	rd->pio = UDI_NULL_PIO_HANDLE;
	gcbs[0] = &rd->io_gcb;
	gcbs[1] = &rd->tmo_gcb;
	gcbs[2] = &rd->pause_gcb;
	for (i = 0; i < 3; i++) {
		if (*gcbs[i] != NULL)
			udi_cb_free(*gcbs[i]);
		*gcbs[i] = NULL;
	}
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	rd->mem = NULL;
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	rd->have_path = FALSE;
	rd->up = FALSE;
	rd->gio.open = FALSE;
	if (rd->on_bus)
		udi_bus_unbind_req(rd->bind_cb);
	else
		a_bus_unbind_ack(rd->bind_cb);	/* it refused the bind */
}

static void
a_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	adb_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind_mgmt;
	udi_cb_t *ev = rd->bound_ev;

	udi_cb_free(UDI_GCB(cb));
	rd->bind_cb = NULL;
	rd->on_bus = FALSE;
	rd->unbind_mgmt = NULL;
	rd->bound_ev = NULL;
	if (ev != NULL)
		udi_channel_event_complete(UDI_MCB(ev, udi_channel_event_cb_t),
					   rd->bind_status);
	else if (m != NULL)
		udi_devmgmt_ack(m, 0, UDI_OK);
}

/* ---- management ----------------------------------------------------------------------------------------------- */

static void
a_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
a_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	adb_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	udi_index_t ops;
	char where[2];

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_next = CHILD_GIO;
		break;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the children never change */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	if (rd->enum_next == CHILD_CLOCK && !rd->ctl->clock)
		rd->enum_next++;
	if (!rd->up || rd->enum_next >= CHILD_DEV + (udi_ubit32_t)rd->n_dev) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	cb->child_ID = rd->enum_next++;
	where[0] = (char)('0' + cb->child_ID);
	where[1] = '\0';
	a = gio_children_string(a, "address_locator", where);
	if (cb->child_ID >= CHILD_DEV) {
		udi_boolean_t mouse = rd->dev[cb->child_ID - CHILD_DEV].state.mouse;

		ops = A_OPS_IN;
		a = gio_children_string(a, "identifier", mouse ? "adb-mouse" :
					"adb-keyboard");
		a = gio_children_ubit32(a, "input_kinds", mouse ?
					UDI_X_INPUT_KIND_POINTER :
					UDI_X_INPUT_KIND_KEYBOARD);
	} else {
		a = gio_children_string(a, "identifier", rd->ctl->compatible);
		ops = A_OPS_RTC;
		if (cb->child_ID == CHILD_GIO) {
			ops = A_OPS_GIO;
			a = gio_children_string(a, "gio_type", rd->ctl->gio_type);
		}
	}
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, ops);
}

/* The devices may have lost their supply, and their state with it. */
static void
resume(adb_rdata_t *rd)
{
	adb_dev_t *d;
	int i;

	rd->suspended = FALSE;
	for (i = 0; i < rd->n_dev; i++) {
		d = &rd->dev[i];
		adb_state_reset(&d->state);
		d->state_lost = d->child == C_BOUND;
		report(d);
	}
	begin_setup(rd);
}

static void
a_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	adb_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (rd->up && rd->power_mgmt == NULL)
		switch (op) {
		case UDI_DMGMT_SUSPEND:
			if (rd->suspended)
				break;
			rd->power_mgmt = cb;
			adb_run(rd);
			return;
		case UDI_DMGMT_RESUME:
			if (!rd->suspended)
				break;
			rd->power_mgmt = cb;
			resume(rd);
			return;
		case UDI_DMGMT_UNBIND:
			rd->unbind_mgmt = cb;
			rd->leaving = TRUE;
			adb_run(rd);
			return;
		default:
			break;
		}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
a_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------------------------------------ */

static udi_mgmt_ops_t a_mgmt_ops = {
	a_usage_ind, a_enumerate_req, a_devmgmt_req, a_final_cleanup_req
};
static udi_bus_device_ops_t a_bus_ops = {
	a_bus_channel_event_ind, a_bus_bind_ack, a_bus_unbind_ack,
	a_intr_attach_ack, a_intr_detach_ack
};
static udi_intr_handler_ops_t a_intr_ops = {
	a_intr_channel_event_ind, a_intr_event_ind
};
static udi_x_input_provider_ops_t a_in_ops = {
	a_child_channel_event_ind, a_in_bind_req, a_in_unbind_req,
	a_in_ctrl_req, a_in_event_res
};
static udi_x_rtc_provider_ops_t a_rtc_ops = {
	a_child_channel_event_ind, a_rtc_bind_req, a_rtc_unbind_req,
	a_rtc_time_req, a_rtc_event_res
};

static udi_gio_provider_ops_t a_gio_ops = {
	a_child_channel_event_ind, a_gio_bind_req, a_gio_unbind_req,
	a_gio_xfer_req, udi_gio_event_res_unused
};

static const udi_ubit8_t a_flags[8] = { 0 };

static udi_primary_init_t a_primary_init = {
	&a_mgmt_ops, a_flags, 0,
	3,			/* enumeration attributes */
	sizeof (adb_rdata_t), 0, 0
};
static udi_ops_init_t a_ops_init_list[] = {
	{ A_OPS_BUS, A_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&a_bus_ops, a_flags },
	{ A_OPS_IN, A_META_IN, UDI_X_INPUT_PROVIDER_OPS_NUM, sizeof (adb_chan_t),
	  (udi_ops_vector_t *)&a_in_ops, a_flags },
	{ A_OPS_RTC, A_META_RTC, UDI_X_RTC_PROVIDER_OPS_NUM, sizeof (adb_chan_t),
	  (udi_ops_vector_t *)&a_rtc_ops, a_flags },
	{ A_OPS_GIO, A_META_GIO, UDI_GIO_PROVIDER_OPS_NUM, sizeof (gio_child_chan_t),
	  (udi_ops_vector_t *)&a_gio_ops, a_flags },
	{ A_OPS_IRQ, A_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&a_intr_ops, a_flags },
	{ 0 }
};
static udi_cb_init_t a_cb_init_list[] = {
	{ A_CB_BUS, A_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ A_CB_GCB, 0, 0, 0, 0, NULL },
	{ A_CB_EVENT, A_META_IN, UDI_X_INPUT_EVENT_CB_NUM, 0, 0, NULL },
	{ A_CB_INTR, A_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ A_CB_INTR_EVENT, A_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ A_CB_DETACH, A_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&a_primary_init, NULL, a_ops_init_list, a_cb_init_list, NULL, NULL
};
