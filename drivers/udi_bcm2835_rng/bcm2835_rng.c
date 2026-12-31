/*
 * drivers/udi_bcm2835_rng/bcm2835_rng.c -- UDI driver for the BCM2835
 * (Raspberry Pi 1) hardware random number generator, a udi_gio
 * provider: a GIO READ of n bytes returns n bytes from the generator;
 * the offset means nothing (the device is unsized: bind_ack reports
 * size 0); WRITE and every other operation are refused.  GIO is UDI
 * 1.01's own byte-transfer metalanguage, so any OS's GIO client reads it with no new
 * metalanguage, as drivers/udi_viorng does.
 *
 * Parent: the platform bus (meta/platform/udi_x_platform.h, 0.9 draft)
 *         through udi_bridge: a device-tree node "brcm,bcm2835-rng";
 *         register set 0 is its first `reg' entry (bus 0x7e104000, ARM
 *         physical 0x20104000, 0x10 bytes).  The node's interrupt is not
 *         used: the generator is polled.
 * Child:  one, through udi_gio.
 *
 * Registers (32-bit, see PROVENANCE.md for where each fact comes from):
 *   0x0 RNG_CTRL    bit 0: generator enable
 *   0x4 RNG_STATUS  bits 31:24 words ready in RNG_DATA; bits 19:0 the
 *                   warm-up count: writing N makes the generator throw
 *                   away its first N numbers after enable
 *   0x8 RNG_DATA    the next 32-bit word
 * (the interrupt mask register of later versions of this block lies at
 * 0x10, outside the BCM2835 node's 0x10-byte region: not touched.)
 *
 * Bind: warm-up count 0x40000 into RNG_STATUS, then enable.  A READ is
 * served in batches: read RNG_STATUS; if words are ready read that many
 * (at most a batch, at most what the request still needs) and copy them
 * into the request's buffer; if none are (warm-up, or drained), poll
 * again from a UDI timer with a growing interval (1 ms .. 16 ms): the
 * driver never spins.  No data for R_TIMEOUT_MS: the request fails
 * UDI_STAT_TIMEOUT.  RNG_STATUS reading all ones R_DEAD_MAX times in a
 * row (the device is gone or the bus faults): UDI_STAT_NOT_RESPONDING.
 * A word equal to the one before it is thrown away (a continuous test
 * in the spirit of FIPS 140-2 4.9.2): R_REPEAT_MAX in a row (a stuck
 * generator, or all ones from a dead bus): UDI_STAT_HW_PROBLEM.
 *
 * Unbind: queued requests are refused UDI_STAT_ABORTED, a waiting one
 * too (its timer cancelled); the generator is disabled (RNG_CTRL 0) and
 * everything allocated at bind is freed before udi_bus_unbind_req.
 *
 * Strict ISO C90, one region.  Written from the facts in PROVENANCE.md;
 * no code was taken from any other driver.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHORS ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED.  IN NO EVENT SHALL THE AUTHORS BE LIABLE FOR ANY DIRECT,
 * INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
 * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
 * IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>

#define R_META_BUS	1	/* udi_bridge: parent (the platform bus) */
#define R_META_GIO	2	/* udi_gio: child (we provide) */

#define R_OPS_BUS	1
#define R_OPS_GIO	2

#define R_CB_BIND	1
#define R_CB_GCB	2

/* registers */
#define RNG_CTRL	0x0
#define RNG_STATUS	0x4
#define RNG_DATA	0x8
#define RNG_REGS_LEN	0xC	/* what we map of register set 0 */

#define CTRL_RBGEN	0x1u
#define STATUS_WORDS(s)	((s) >> 24)
#define STATUS_WARMUP(s) ((s) & 0xFFFFFu)
#define WARMUP_COUNT	0x40000u	/* 0x4 << 16 in the trans list */

/* policy */
#define R_QLEN		4	/* GIO requests waiting */
#define R_BATCH		32	/* words per trans */
#define R_POLL_MIN_MS	1
#define R_POLL_MAX_MS	16
#define R_TIMEOUT_MS	5000	/* no data at all for this long: fail */
#define R_DEAD_MAX	8	/* all-ones status reads in a row */
#define R_REPEAT_MAX	16	/* repeated words in a row */

/* trans memory (udi_mem_alloc'd), 32-bit words */
#define M_STATUS	0
#define M_CTRL		4
#define M_N		8
#define M_DATA		16
#define R_MEMSIZE	(M_DATA + 4 * R_BATCH)

/* log messages (udiprops.txt) */
#define MSG_DEAD	201
#define MSG_STUCK	202
#define MSG_TIMEOUT	203

/* ---- PIO -------------------------------------------------------------- */

#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define MINUS(n)	((udi_ubit16_t)(0x10000L - (n)))
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), UDI_PIO_2BYTE, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ENDI(v)		{ UDI_PIO_END_IMM, UDI_PIO_2BYTE, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* r = mem[off] / mem[off] = r (32 bits), through R6 */
#define LDM(r, off)	IMM(R6, (off)), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STM(r, off)	IMM(R6, (off)), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }

/*
 * Entry labels:
 *   1  init: RNG_STATUS = warm-up count, RNG_CTRL = enable; read both
 *      back to M_CTRL, M_STATUS
 *   2  status: RNG_STATUS to M_STATUS
 *   3  data: M_N words of RNG_DATA to M_DATA...
 *   4  stop: RNG_CTRL = 0
 */
static udi_pio_trans_t rng_list[] = {
	LABEL(1),
	IMM(R0, WARMUP_COUNT >> 16),
	{ UDI_PIO_SHIFT_LEFT + R0, B4, 16 },
	OUT(R0, RNG_STATUS),
	IMM(R0, CTRL_RBGEN),
	OUT(R0, RNG_CTRL),
	IN(R1, RNG_CTRL), STM(R1, M_CTRL),
	IN(R1, RNG_STATUS), STM(R1, M_STATUS),
	ENDI(0),

	LABEL(2),
	IN(R1, RNG_STATUS), STM(R1, M_STATUS),
	ENDI(0),

	LABEL(3),
	LDM(R5, M_N),
	IMM(R0, M_DATA),
	LABEL(10),
	SKIPNZ(R5), BR(11),
	IN(R1, RNG_DATA),
	{ UDI_PIO_STORE + UDI_PIO_MEM + R0, B4, R1 },
	{ UDI_PIO_ADD_IMM + R0, B4, 4 },
	{ UDI_PIO_ADD_IMM + R5, B4, MINUS(1) },
	BR(10),
	LABEL(11),
	ENDI(0),

	LABEL(4),
	IMM(R0, 0),
	OUT(R0, RNG_CTRL),
	ENDI(0)
};

#define L_INIT		1
#define L_STATUS	2
#define L_DATA		3
#define L_STOP		4

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state -------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} r_chan_t;

typedef struct {
	udi_init_context_t init_context;

	/* parent */
	udi_cb_t	*active_cb;	/* the channel event of the bind */
	udi_bus_bind_cb_t *bind_cb;
	udi_pio_handle_t pio;
	udi_ubit8_t	*mem;
	udi_cb_t	*io_gcb;	/* PIO and buffer operations */
	udi_cb_t	*tim_gcb;	/* the poll timer */
	udi_cb_t	*log_gcb;	/* udi_log_write */
	udi_buf_path_t	buf_path;
	udi_ubit8_t	attr[8];
	int		init_i;
	udi_boolean_t	bound;
	udi_boolean_t	log_busy;

	/* child */
	udi_boolean_t	child_bound;
	udi_gio_bind_cb_t *unbind_wait;	/* waits for cur */
	udi_mgmt_cb_t	*unbind_mgmt;	/* UDI_DMGMT_UNBIND in progress */

	/* requests */
	udi_gio_xfer_cb_t *q[R_QLEN];
	udi_ubit8_t	q_head, q_n;
	udi_gio_xfer_cb_t *cur;
	udi_ubit32_t	done, len;	/* bytes of cur */
	udi_ubit32_t	got;		/* bytes being copied */
	udi_boolean_t	busy;		/* a trans or buffer op on io_gcb */
	udi_boolean_t	timer_on;
	udi_ubit32_t	poll_ms, waited_ms;
	udi_ubit8_t	dead, repeats;
	udi_ubit32_t	last;		/* the word before */
	udi_boolean_t	have_last;

	/* statistics (udi_debug_printf at unbind) */
	udi_ubit32_t	n_bytes, n_words, n_repeats, n_waits, n_err;
} r_rdata_t;

static void next_xfer(r_rdata_t *rd);
static void fill(r_rdata_t *rd);
static void teardown(r_rdata_t *rd);

static udi_ubit32_t
mem32(r_rdata_t *rd, udi_size_t off)
{
	udi_ubit32_t v;

	udi_memcpy(&v, rd->mem + off, 4);
	return v;
}

static void
log_done(udi_cb_t *gcb, udi_status_t st)
{
	r_rdata_t *rd = gcb->context;

	(void)st;
	rd->log_busy = FALSE;
	if (rd->log_gcb == NULL)
		udi_cb_free(gcb);	/* torn down while it was out */
}

/* one message of the catalog in udiprops.txt, if the log cb is free */
static void
log_msg(r_rdata_t *rd, udi_status_t st, udi_ubit32_t msgnum)
{
	if (rd->log_gcb == NULL || rd->log_busy)
		return;
	rd->log_busy = TRUE;
	udi_log_write(log_done, rd->log_gcb, UDI_TREVENT_LOG, UDI_LOG_ERROR,
		      R_META_GIO, st, msgnum);
}

/* ---- requests ------------------------------------------------------------ */

static void
cur_done(r_rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->cur;
	udi_gio_bind_cb_t *u = rd->unbind_wait;

	rd->cur = NULL;
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else {
		rd->n_err++;
		udi_gio_xfer_nak(cb, st);
	}
	if (u != NULL) {
		rd->unbind_wait = NULL;
		udi_gio_unbind_ack(u);
	}
	if (rd->unbind_mgmt != NULL) {
		teardown(rd);
		return;
	}
	next_xfer(rd);
}

static void
tick(udi_cb_t *gcb)
{
	r_rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	fill(rd);
}

/* nothing ready: poll again later */
static void
wait_data(r_rdata_t *rd)
{
	udi_time_t t;

	rd->waited_ms += rd->poll_ms;
	if (rd->waited_ms > R_TIMEOUT_MS) {
		log_msg(rd, UDI_STAT_TIMEOUT, MSG_TIMEOUT);
		cur_done(rd, UDI_STAT_TIMEOUT);
		return;
	}
	rd->n_waits++;
	t.seconds = 0;
	t.nanoseconds = rd->poll_ms * 1000000UL;
	if (rd->poll_ms < R_POLL_MAX_MS)
		rd->poll_ms *= 2;
	rd->timer_on = TRUE;
	udi_timer_start(tick, rd->tim_gcb, t);
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	r_rdata_t *rd = gcb->context;

	rd->busy = FALSE;
	rd->cur->data_buf = buf;
	rd->done += rd->got;
	rd->n_bytes += rd->got;
	if (rd->unbind_wait != NULL || rd->unbind_mgmt != NULL)
		cur_done(rd, UDI_STAT_ABORTED);
	else if (rd->done < rd->len)
		fill(rd);
	else
		cur_done(rd, UDI_OK);
}

static void
data_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	  udi_ubit16_t result)
{
	r_rdata_t *rd = gcb->context;
	udi_ubit32_t n = mem32(rd, M_N), i, k = 0, w;

	(void)buf;
	(void)result;
	rd->busy = FALSE;
	if (st != UDI_OK) {
		cur_done(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (rd->unbind_wait != NULL || rd->unbind_mgmt != NULL) {
		cur_done(rd, UDI_STAT_ABORTED);
		return;
	}
	/* the continuous test: keep the words that differ from the one
	   before, packed at M_DATA */
	for (i = 0; i < n; i++) {
		w = mem32(rd, M_DATA + 4 * i);
		rd->n_words++;
		if (rd->have_last && w == rd->last) {
			rd->n_repeats++;
			if (++rd->repeats >= R_REPEAT_MAX) {
				rd->have_last = FALSE;
				log_msg(rd, UDI_STAT_HW_PROBLEM, MSG_STUCK);
				cur_done(rd, UDI_STAT_HW_PROBLEM);
				return;
			}
			continue;
		}
		rd->repeats = 0;
		rd->last = w;
		rd->have_last = TRUE;
		udi_memcpy(rd->mem + M_DATA + 4 * k, &w, 4);
		k++;
	}
	k *= 4;
	if (k > rd->len - rd->done)
		k = rd->len - rd->done;
	if (k == 0) {
		wait_data(rd);
		return;
	}
	rd->got = k;
	rd->busy = TRUE;
	/* may call back before it returns: nothing after this */
	udi_buf_write(copied, rd->io_gcb, rd->mem + M_DATA, k,
		      rd->cur->data_buf, rd->done, k, rd->buf_path);
}

static void
status_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	    udi_ubit16_t result)
{
	r_rdata_t *rd = gcb->context;
	udi_ubit32_t s = mem32(rd, M_STATUS), n, want;

	(void)buf;
	(void)result;
	rd->busy = FALSE;
	if (st != UDI_OK) {
		cur_done(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (rd->unbind_wait != NULL || rd->unbind_mgmt != NULL) {
		cur_done(rd, UDI_STAT_ABORTED);
		return;
	}
	if (s == 0xFFFFFFFFu) {
		if (++rd->dead >= R_DEAD_MAX) {
			log_msg(rd, UDI_STAT_NOT_RESPONDING, MSG_DEAD);
			cur_done(rd, UDI_STAT_NOT_RESPONDING);
		} else
			wait_data(rd);
		return;
	}
	rd->dead = 0;
	n = STATUS_WORDS(s);
	if (n == 0) {
		wait_data(rd);
		return;
	}
	rd->poll_ms = R_POLL_MIN_MS;
	rd->waited_ms = 0;
	want = (rd->len - rd->done + 3) / 4;
	if (n > want)
		n = want;
	if (n > R_BATCH)
		n = R_BATCH;
	udi_memcpy(rd->mem + M_N, &n, 4);
	rd->busy = TRUE;
	udi_pio_trans(data_done, rd->io_gcb, rd->pio, L_DATA, NULL, rd->mem);
}

/* one more batch for cur */
static void
fill(r_rdata_t *rd)
{
	if (rd->unbind_wait != NULL || rd->unbind_mgmt != NULL) {
		cur_done(rd, UDI_STAT_ABORTED);
		return;
	}
	rd->busy = TRUE;
	udi_pio_trans(status_done, rd->io_gcb, rd->pio, L_STATUS, NULL,
		      rd->mem);
}

static void
next_xfer(r_rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb;

	if (rd->cur != NULL || rd->q_n == 0)
		return;
	cb = rd->q[rd->q_head];
	rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % R_QLEN);
	rd->q_n--;
	rd->cur = cb;
	rd->done = 0;
	rd->dead = 0;
	rd->repeats = 0;
	rd->poll_ms = R_POLL_MIN_MS;
	rd->waited_ms = 0;
	rd->len = cb->data_buf != NULL ?
		(udi_ubit32_t)cb->data_buf->buf_size : 0;
	if (rd->len == 0) {
		cur_done(rd, UDI_OK);
		return;
	}
	fill(rd);
}

/* ---- udi_gio provider ops ------------------------------------------------ */

static void
r_gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
r_gio_bind_req(udi_gio_bind_cb_t *cb)
{
	r_chan_t *ch = UDI_GCB(cb)->context;
	r_rdata_t *rd = ch->rdata;

	if (!rd->bound || rd->child_bound || rd->unbind_mgmt != NULL ||
	    ch->child_ID != 0) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	udi_gio_bind_ack(cb, 0, 0, UDI_OK);	/* unsized */
}

static void
r_gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	r_chan_t *ch = UDI_GCB(cb)->context;
	r_rdata_t *rd = ch->rdata;

	while (rd->q_n > 0) {
		udi_gio_xfer_cb_t *x = rd->q[rd->q_head];

		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % R_QLEN);
		rd->q_n--;
		udi_gio_xfer_nak(x, UDI_STAT_ABORTED);
	}
	rd->child_bound = FALSE;
	if (rd->cur != NULL) {
		rd->unbind_wait = cb;
		if (rd->timer_on && !rd->busy) {
			/* waiting for data: stop now */
			rd->timer_on = FALSE;
			udi_timer_cancel(rd->tim_gcb);
			cur_done(rd, UDI_STAT_ABORTED);
		}
		return;
	}
	udi_gio_unbind_ack(cb);
}

static void
r_gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	r_chan_t *ch = UDI_GCB(cb)->context;
	r_rdata_t *rd = ch->rdata;

	if (cb->op != UDI_GIO_OP_READ) {
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (!rd->child_bound || rd->unbind_wait != NULL ||
	    rd->unbind_mgmt != NULL) {
		udi_gio_xfer_nak(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	if (rd->q_n == R_QLEN) {
		udi_gio_xfer_nak(cb, UDI_STAT_BUSY);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % R_QLEN] = cb;
	rd->q_n++;
	next_xfer(rd);
}

/* ---- binding to the platform bus ----------------------------------------- */

static void
bind_done(r_rdata_t *rd, udi_status_t st)
{
	udi_cb_t *a = rd->active_cb;

	rd->active_cb = NULL;
	udi_channel_event_complete(UDI_MCB(a, udi_channel_event_cb_t), st);
}

static void
r_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	r_rdata_t *rd = UDI_GCB(cb)->context;

	switch (cb->event) {
	case UDI_CHANNEL_BOUND:
		rd->active_cb = UDI_GCB(cb);
		rd->bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb,
				      udi_bus_bind_cb_t);
		udi_bus_bind_req(rd->bind_cb);
		return;
	default:
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
}

static void
init_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	  udi_ubit16_t result)
{
	r_rdata_t *rd = gcb->context;
	udi_ubit32_t c = mem32(rd, M_CTRL), s = mem32(rd, M_STATUS);

	(void)buf;
	(void)result;
	/* a dead device still binds: its reads fail NOT_RESPONDING */
	udi_debug_printf("bcm2835_rng: enabled (ctrl 0x%x, status 0x%x: %u "
			 "words ready, warm-up %u)%s\n", c, s,
			 STATUS_WORDS(s), STATUS_WARMUP(s),
			 st != UDI_OK || s == 0xFFFFFFFFu ?
			 " -- not responding" : "");
	rd->bound = TRUE;
	bind_done(rd, UDI_OK);
}

static void
bind_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	r_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	udi_pio_trans(init_done, rd->io_gcb, rd->pio, L_INIT, NULL, rd->mem);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	r_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	switch (rd->init_i++) {
	case 0:
		rd->io_gcb = new_cb;
		break;
	case 1:
		rd->tim_gcb = new_cb;
		break;
	default:
		rd->log_gcb = new_cb;
		udi_buf_path_alloc(bind_path_got, gcb);
		return;
	}
	udi_cb_alloc(bind_gcb_got, gcb, R_CB_GCB, UDI_GCB(rd->bind_cb)->channel);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	r_rdata_t *rd = gcb->context;

	rd->mem = mem;
	rd->init_i = 0;
	udi_cb_alloc(bind_gcb_got, gcb, R_CB_GCB, UDI_GCB(rd->bind_cb)->channel);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	r_rdata_t *rd = gcb->context;

	rd->pio = h;
	udi_mem_alloc(bind_mem_got, gcb, R_MEMSIZE, 0);
}

static void
bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	r_rdata_t *rd = gcb->context;

	/* register set 0 must hold the three registers (absent: trust
	   the bus, which bounds udi_pio_map anyway) */
	if (type == UDI_ATTR_UBIT32 && len == 4 &&
	    UDI_ATTR32_GET(rd->attr) < RNG_REGS_LEN) {
		udi_debug_printf("bcm2835_rng: register set 0 is %u bytes\n",
				 UDI_ATTR32_GET(rd->attr));
		bind_done(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_pio_map(bind_pio_got, gcb, 0, 0, RNG_REGS_LEN, rng_list,
		    NELEM(rng_list), UDI_PIO_LITTLE_ENDIAN |
		    UDI_PIO_STRICTORDER, 0, 0);
}

static void
r_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	       udi_ubit8_t endianness, udi_status_t st)
{
	r_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	udi_dma_constraints_free(constraints);
	if (st != UDI_OK) {
		bind_done(rd, st);
		return;
	}
	udi_instance_attr_get(bind_attr_got, UDI_GCB(cb), "plat_reg0_size",
			      0, rd->attr, sizeof (rd->attr));
}

static void
r_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	r_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind_mgmt;

	rd->unbind_mgmt = NULL;
	udi_cb_free(UDI_GCB(cb));
	if (m != NULL)
		udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
r_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));	/* never asked for */
}

static void
r_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- management ----------------------------------------------------------- */

static void
stopped(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	r_rdata_t *rd = gcb->context;
	udi_bus_bind_cb_t *b = rd->bind_cb;

	(void)buf;
	(void)st;
	(void)result;
	udi_debug_printf("bcm2835_rng: disabled; %u bytes from %u words "
			 "(%u repeated), %u waits, %u failed requests\n",
			 rd->n_bytes, rd->n_words, rd->n_repeats, rd->n_waits,
			 rd->n_err);
	udi_cb_free(rd->io_gcb);
	udi_cb_free(rd->tim_gcb);
	rd->io_gcb = rd->tim_gcb = NULL;
	if (!rd->log_busy)
		udi_cb_free(rd->log_gcb);	/* else the env still has it */
	rd->log_gcb = NULL;
	udi_mem_free(rd->mem);
	rd->mem = NULL;
	udi_pio_unmap(rd->pio);
	rd->pio = UDI_NULL_PIO_HANDLE;
	udi_buf_path_free(rd->buf_path);
	rd->buf_path = UDI_NULL_BUF_PATH;
	rd->bound = FALSE;
	rd->bind_cb = NULL;
	udi_bus_unbind_req(b);
}

/* UDI_DMGMT_UNBIND with no request left: disable, free, unbind */
static void
teardown(r_rdata_t *rd)
{
	if (rd->timer_on) {
		rd->timer_on = FALSE;
		udi_timer_cancel(rd->tim_gcb);
	}
	udi_pio_trans(stopped, rd->io_gcb, rd->pio, L_STOP, NULL, rd->mem);
}

static void
r_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	r_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->unbind_mgmt != NULL ||
	    !rd->bound) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->unbind_mgmt = cb;
	/* the child is normally unbound first; if not, refuse its work */
	while (rd->q_n > 0) {
		udi_gio_xfer_cb_t *x = rd->q[rd->q_head];

		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % R_QLEN);
		rd->q_n--;
		udi_gio_xfer_nak(x, UDI_STAT_ABORTED);
	}
	if (rd->cur != NULL) {
		if (rd->timer_on && !rd->busy) {
			rd->timer_on = FALSE;
			udi_timer_cancel(rd->tim_gcb);
			cur_done(rd, UDI_STAT_ABORTED);	/* -> teardown */
		}
		return;		/* else teardown at cur_done */
	}
	teardown(rd);
}

static void
attrstr(udi_instance_attr_list_t *a, const char *name, const char *s)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, s);
	a->attr_length = (udi_ubit8_t)(udi_strlen(s) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
r_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	r_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->bound) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		attrstr(a++, "gio_type", "entropy");
		attrstr(a++, "address_locator", "0");
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, R_OPS_GIO);
		return;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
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
r_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
r_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------ */

static udi_mgmt_ops_t r_mgmt_ops = {
	r_usage_ind,
	r_enumerate_req,
	r_devmgmt_req,
	r_final_cleanup_req
};

static udi_bus_device_ops_t r_bus_ops = {
	r_bus_channel_event_ind,
	r_bus_bind_ack,
	r_bus_unbind_ack,
	r_intr_attach_ack,
	r_intr_detach_ack
};

static udi_gio_provider_ops_t r_gio_ops = {
	r_gio_channel_event_ind,
	r_gio_bind_req,
	r_gio_unbind_req,
	r_gio_xfer_req,
	udi_gio_event_res_unused
};

static udi_ubit8_t r_flags[8] = { 0 };

static udi_primary_init_t r_primary_init = {
	&r_mgmt_ops,
	r_flags,
	0,
	2,			/* enumeration attr list length */
	sizeof (r_rdata_t),
	0,
	0
};

static udi_ops_init_t r_ops_init_list[] = {
	{ R_OPS_BUS, R_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&r_bus_ops, r_flags },
	{ R_OPS_GIO, R_META_GIO, UDI_GIO_PROVIDER_OPS_NUM,
	  sizeof (r_chan_t), (udi_ops_vector_t *)&r_gio_ops, r_flags },
	{ 0 }
};

static udi_cb_init_t r_cb_init_list[] = {
	{ R_CB_BIND, R_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ R_CB_GCB, 0, 0, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&r_primary_init,
	NULL,
	r_ops_init_list,
	r_cb_init_list,
	NULL,
	NULL
};
