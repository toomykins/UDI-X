/*
 * drivers/udi_bcm2835_wdt/bcm2835_wdt.c -- UDI driver for the watchdog,
 * system reset and power-off (halt) of the BCM2835 (Raspberry Pi 1)
 * power-management block, a udi_gio provider with custom operations
 * (bcm2835_wdt_gio.h, 0.9 draft): START(timeout), PING, STOP, STATUS
 * (time left, the last reset's reason from PM_RSTS), RESET(partition)
 * and HALT.  Why GIO custom operations and not a new metalanguage:
 * PROVENANCE.md "Interface".
 *
 * Parent: the platform bus (meta/platform/udi_x_platform.h, 0.9 draft)
 *         through udi_bridge: the device-tree node "brcm,bcm2835-pm" /
 *         "brcm,bcm2835-pm-wdt"; register set 0 is its first `reg'
 *         entry (bus 0x7e100000, ARM physical 0x20100000), of which this
 *         driver maps 0x28 bytes.  The node's power-domain and reset
 *         provider roles (#power-domain-cells, #reset-cells) are not
 *         served: PROVENANCE.md, open decisions.
 * Child:  one, through udi_gio.
 *
 * Registers (32-bit; every write carries the password 0x5a in bits
 * 31:24, writes without it are ignored; sources in PROVENANCE.md):
 *   0x1c PM_RSTC  bits 5:4 WRCFG: 2 (0x20) = a full reset when the
 *                 watchdog counter reaches zero; 0x102 is its reset
 *                 value, written to disarm
 *   0x20 PM_RSTS  reset status; bits 0,2,4,6,8,10 hold a 6-bit
 *                 partition number the Raspberry Pi firmware reads at
 *                 boot (63 = halt); bit 12 power-on reset, bit 5 a
 *                 watchdog / software full reset (believed, see
 *                 PROVENANCE.md)
 *   0x24 PM_WDOG  bits 19:0 the watchdog counter, in 1/65536 s ticks
 *
 * Every operation first reads the three registers (all ones from any:
 * the block does not respond, UDI_STAT_NOT_RESPONDING, nothing is
 * written), then writes what the operation needs.  No timer, no
 * interrupt: the client pings.  Unbinding the client, or the driver,
 * stops a running watchdog first (PROVENANCE.md, open decisions).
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

#include "bcm2835_wdt_gio.h"

#define W_META_BUS	1	/* udi_bridge: parent (the platform bus) */
#define W_META_GIO	2	/* udi_gio: child (we provide) */

#define W_OPS_BUS	1
#define W_OPS_GIO	2

#define W_CB_BIND	1
#define W_CB_GCB	2

/* registers */
#define PM_RSTC		0x1c
#define PM_RSTS		0x20
#define PM_WDOG		0x24
#define PM_REGS_LEN	0x28	/* what we map of register set 0 */

#define PM_PASSWORD	0x5a000000u
#define RSTC_WRCFG	0x00000030u
#define RSTC_FULL_RESET	0x00000020u
#define RSTC_DISARM	0x00000102u	/* the register's reset value */
#define RSTS_PARTITION	0x00000555u	/* bits 0,2,...,10 */
#define RSTS_HAD_POR	0x00001000u
#define RSTS_HAD_WRF	0x00000020u
#define WDOG_TICKS	0x000FFFFFu
#define RESET_TICKS	10u		/* about 150 us */
#define HALT_PARTITION	63u

#define W_QLEN		4

/* trans memory (udi_mem_alloc'd), 32-bit words */
#define M_RSTC		0	/* read */
#define M_RSTS		4
#define M_WDOG		8
#define M_W_RSTC	12	/* to write */
#define M_W_RSTS	16
#define M_W_WDOG	20
#define M_OUT		32	/* STATUS answer */
#define W_MEMSIZE	(M_OUT + BCMWDT_STATUS_SIZE)

/* log messages (udiprops.txt); a reset reason r is message 300 + r */
#define MSG_DEAD	201
#define MSG_RESET	202
#define MSG_HALT	203
#define MSG_REASON	300

/* ---- PIO -------------------------------------------------------------- */

#define B4	UDI_PIO_4BYTE
#define R1	UDI_PIO_R1
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), UDI_PIO_2BYTE, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define ENDI(v)		{ UDI_PIO_END_IMM, UDI_PIO_2BYTE, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* r = mem[off] / mem[off] = r (32 bits), through R6 */
#define LDM(r, off)	IMM(R6, (off)), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STM(r, off)	IMM(R6, (off)), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
/* register = mem[off] */
#define WRM(reg, off)	LDM(R1, off), OUT(R1, reg)

/*
 * Entry labels:
 *   1  read: PM_RSTC, PM_RSTS, PM_WDOG to M_RSTC, M_RSTS, M_WDOG
 *   2  arm: PM_WDOG = M_W_WDOG, then PM_RSTC = M_W_RSTC
 *   3  disarm: PM_RSTC = M_W_RSTC
 *   4  reset: PM_RSTS = M_W_RSTS, PM_WDOG = M_W_WDOG, PM_RSTC = M_W_RSTC
 */
static udi_pio_trans_t pm_list[] = {
	LABEL(1),
	IN(R1, PM_RSTC), STM(R1, M_RSTC),
	IN(R1, PM_RSTS), STM(R1, M_RSTS),
	IN(R1, PM_WDOG), STM(R1, M_WDOG),
	ENDI(0),

	LABEL(2),
	WRM(PM_WDOG, M_W_WDOG),
	WRM(PM_RSTC, M_W_RSTC),
	ENDI(0),

	LABEL(3),
	WRM(PM_RSTC, M_W_RSTC),
	ENDI(0),

	LABEL(4),
	WRM(PM_RSTS, M_W_RSTS),
	WRM(PM_WDOG, M_W_WDOG),
	WRM(PM_RSTC, M_W_RSTC),
	ENDI(0)
};

#define L_READ		1
#define L_ARM		2
#define L_DISARM	3
#define L_RESET		4

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state -------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} w_chan_t;

typedef struct {
	udi_init_context_t init_context;

	/* parent */
	udi_cb_t	*active_cb;	/* the channel event of the bind */
	udi_bus_bind_cb_t *bind_cb;
	udi_pio_handle_t pio;
	udi_ubit8_t	*mem;
	udi_cb_t	*io_gcb;	/* PIO and buffer operations */
	udi_cb_t	*log_gcb;	/* udi_log_write */
	udi_ubit8_t	attr[8];
	int		init_i;
	udi_boolean_t	bound;
	udi_boolean_t	log_busy;

	/* what bind found */
	udi_ubit32_t	boot_rsts;
	udi_ubit32_t	reason;

	/* the watchdog */
	udi_boolean_t	running;
	udi_ubit32_t	timeout_ms, ticks;

	/* child */
	udi_boolean_t	child_bound;
	udi_boolean_t	stop_tried;	/* the stop before an unbind */
	udi_gio_bind_cb_t *unbind_wait;
	udi_mgmt_cb_t	*unbind_mgmt;

	/* the operation on io_gcb */
	udi_boolean_t	active;
	udi_gio_xfer_cb_t *cur;		/* NULL: an internal STOP */
	udi_ubit8_t	op;
	udi_ubit32_t	arg;

	udi_gio_xfer_cb_t *q[W_QLEN];
	udi_ubit8_t	q_head, q_n;
} w_rdata_t;

static void idle(w_rdata_t *rd);

static udi_ubit32_t
mem32(w_rdata_t *rd, udi_size_t off)
{
	udi_ubit32_t v;

	udi_memcpy(&v, rd->mem + off, 4);
	return v;
}

static void
set32(w_rdata_t *rd, udi_size_t off, udi_ubit32_t v)
{
	udi_memcpy(rd->mem + off, &v, 4);
}

/* little-endian on the wire, whatever the CPU */
static void
put_le32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

static udi_ubit32_t
get_le32(const udi_ubit8_t *p)
{
	return (udi_ubit32_t)p[0] | (udi_ubit32_t)p[1] << 8 |
		(udi_ubit32_t)p[2] << 16 | (udi_ubit32_t)p[3] << 24;
}

/* partition number <-> PM_RSTS bits 0,2,4,6,8,10 */
static udi_ubit32_t
part_bits(udi_ubit32_t p)
{
	udi_ubit32_t b = 0;
	int i;

	for (i = 0; i < 6; i++)
		if (p & (1u << i))
			b |= 1u << (2 * i);
	return b;
}

static udi_ubit32_t
part_of(udi_ubit32_t rsts)
{
	udi_ubit32_t p = 0;
	int i;

	for (i = 0; i < 6; i++)
		if (rsts & (1u << (2 * i)))
			p |= 1u << i;
	return p;
}

static udi_ubit32_t
reason_of(udi_ubit32_t rsts)
{
	if (rsts & RSTS_HAD_POR)
		return BCMWDT_REASON_POWER_ON;
	if (part_of(rsts) == HALT_PARTITION)
		return BCMWDT_REASON_HALTED;
	if (rsts & RSTS_HAD_WRF)
		return BCMWDT_REASON_WATCHDOG;
	return BCMWDT_REASON_UNKNOWN;
}

static udi_ubit32_t
ticks_ms(udi_ubit32_t t)
{
	return (t & WDOG_TICKS) * 1000u / 65536u;	/* < 2^30 */
}

static void
log_done(udi_cb_t *gcb, udi_status_t st)
{
	w_rdata_t *rd = gcb->context;

	(void)st;
	rd->log_busy = FALSE;
	if (rd->log_gcb == NULL)
		udi_cb_free(gcb);	/* torn down while it was out */
}

/* one message of the catalog in udiprops.txt, if the log cb is free */
static void
log_msg(w_rdata_t *rd, udi_ubit8_t sev, udi_status_t st, udi_ubit32_t msgnum)
{
	if (rd->log_gcb == NULL || rd->log_busy)
		return;
	rd->log_busy = TRUE;
	udi_log_write(log_done, rd->log_gcb, UDI_TREVENT_LOG, sev,
		      W_META_GIO, st, msgnum);
}

/* ---- operations ------------------------------------------------------------ */

static void
finish(w_rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->cur;

	rd->cur = NULL;
	rd->active = FALSE;
	if (cb != NULL) {
		if (st == UDI_OK)
			udi_gio_xfer_ack(cb);
		else
			udi_gio_xfer_nak(cb, st);
	}
	idle(rd);
}

static void
written(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	w_rdata_t *rd = gcb->context;

	(void)buf;
	(void)result;
	if (st != UDI_OK) {
		finish(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	switch (rd->op) {
	case BCMWDT_OP_START:
		rd->running = TRUE;
		rd->timeout_ms = rd->arg;
		break;
	case BCMWDT_OP_STOP:
		rd->running = FALSE;
		break;
	default:
		break;
	}
	finish(rd, UDI_OK);
}

static void
status_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	w_rdata_t *rd = gcb->context;

	rd->cur->data_buf = buf;
	finish(rd, UDI_OK);
}

/* arm with rd->ticks: PM_WDOG first, then WRCFG = full reset */
static void
arm(w_rdata_t *rd, udi_ubit32_t rstc)
{
	set32(rd, M_W_WDOG, PM_PASSWORD | (rd->ticks & WDOG_TICKS));
	set32(rd, M_W_RSTC, PM_PASSWORD | (rstc & 0x00FFFFFFu & ~RSTC_WRCFG) |
	      RSTC_FULL_RESET);
	udi_pio_trans(written, rd->io_gcb, rd->pio, L_ARM, NULL, rd->mem);
}

static void
got_regs(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	w_rdata_t *rd = gcb->context;
	udi_ubit32_t rstc = mem32(rd, M_RSTC), rsts = mem32(rd, M_RSTS);
	udi_ubit32_t wdog = mem32(rd, M_WDOG), armed, p;
	udi_ubit8_t *o;

	(void)buf;
	(void)result;
	if (st != UDI_OK) {
		finish(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (rstc == 0xFFFFFFFFu || rsts == 0xFFFFFFFFu ||
	    wdog == 0xFFFFFFFFu) {
		log_msg(rd, UDI_LOG_ERROR, UDI_STAT_NOT_RESPONDING, MSG_DEAD);
		finish(rd, UDI_STAT_NOT_RESPONDING);
		return;
	}
	armed = (rstc & RSTC_WRCFG) == RSTC_FULL_RESET;
	switch (rd->op) {
	case BCMWDT_OP_START:
		rd->ticks = (rd->arg << 16) / 1000u;	/* arg < 2^14 */
		arm(rd, rstc);
		return;
	case BCMWDT_OP_PING:
		if (!rd->running) {
			finish(rd, UDI_STAT_INVALID_STATE);
			return;
		}
		arm(rd, rstc);
		return;
	case BCMWDT_OP_STOP:
		set32(rd, M_W_RSTC, PM_PASSWORD | RSTC_DISARM);
		udi_pio_trans(written, rd->io_gcb, rd->pio, L_DISARM, NULL,
			      rd->mem);
		return;
	case BCMWDT_OP_STATUS:
		o = rd->mem + M_OUT;
		put_le32(o + BCMWDT_ST_FLAGS, (rd->running ?
			 BCMWDT_F_RUNNING : 0) | (armed ? BCMWDT_F_ARMED : 0));
		put_le32(o + BCMWDT_ST_TIMEOUT_MS, rd->timeout_ms);
		put_le32(o + BCMWDT_ST_LEFT_MS, armed ? ticks_ms(wdog) : 0);
		put_le32(o + BCMWDT_ST_BOOT_RSTS, rd->boot_rsts);
		put_le32(o + BCMWDT_ST_REASON, rd->reason);
		put_le32(o + BCMWDT_ST_PARTITION, part_of(rd->boot_rsts));
		put_le32(o + BCMWDT_ST_RSTS, rsts);
		put_le32(o + BCMWDT_ST_MAX_MS, BCMWDT_MAX_TIMEOUT_MS);
		/* may call back before it returns: nothing after this */
		udi_buf_write(status_copied, rd->io_gcb, o,
			      BCMWDT_STATUS_SIZE, rd->cur->data_buf, 0,
			      BCMWDT_STATUS_SIZE, UDI_NULL_BUF_PATH);
		return;
	case BCMWDT_OP_RESET:
	case BCMWDT_OP_HALT:
		p = rd->op == BCMWDT_OP_HALT ? HALT_PARTITION : rd->arg;
		set32(rd, M_W_RSTS, PM_PASSWORD | (rsts & 0x00FFFFFFu &
		      ~RSTS_PARTITION) | part_bits(p));
		set32(rd, M_W_WDOG, PM_PASSWORD | RESET_TICKS);
		set32(rd, M_W_RSTC, PM_PASSWORD | (rstc & 0x00FFFFFFu &
		      ~RSTC_WRCFG) | RSTC_FULL_RESET);
		/* said before it happens: there may be no after */
		log_msg(rd, UDI_LOG_INFORMATION, UDI_OK,
			rd->op == BCMWDT_OP_HALT ? MSG_HALT : MSG_RESET);
		udi_pio_trans(written, rd->io_gcb, rd->pio, L_RESET, NULL,
			      rd->mem);
		return;
	default:
		finish(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
}

static void
start_op(w_rdata_t *rd, udi_gio_xfer_cb_t *cb, udi_ubit8_t op,
	 udi_ubit32_t arg)
{
	rd->active = TRUE;
	rd->cur = cb;
	rd->op = op;
	rd->arg = arg;
	udi_pio_trans(got_regs, rd->io_gcb, rd->pio, L_READ, NULL, rd->mem);
}

static void teardown(w_rdata_t *rd);

/* the engine is free: unbind work first, then the next request */
static void
idle(w_rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb;
	udi_size_t len;
	udi_ubit8_t a[4];
	udi_ubit32_t arg;

	if (rd->active)
		return;
	if (rd->unbind_wait != NULL || rd->unbind_mgmt != NULL) {
		if (rd->running && !rd->stop_tried) {
			rd->stop_tried = TRUE;
			start_op(rd, NULL, BCMWDT_OP_STOP, 0);
			return;
		}
		if (rd->unbind_wait != NULL) {
			udi_gio_bind_cb_t *u = rd->unbind_wait;

			rd->unbind_wait = NULL;
			udi_gio_unbind_ack(u);
		}
		if (rd->unbind_mgmt != NULL)
			teardown(rd);
		return;
	}
	while (rd->q_n > 0) {
		cb = rd->q[rd->q_head];
		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % W_QLEN);
		rd->q_n--;
		arg = 0;
		len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
		switch (cb->op) {
		case BCMWDT_OP_START:
			if (len < 4)
				break;
			udi_buf_read(cb->data_buf, 0, 4, a);
			arg = get_le32(a);
			if (arg == 0 || arg > BCMWDT_MAX_TIMEOUT_MS)
				break;
			start_op(rd, cb, cb->op, arg);
			return;
		case BCMWDT_OP_RESET:
			if (len >= 4) {
				udi_buf_read(cb->data_buf, 0, 4, a);
				arg = get_le32(a);
			}
			if (arg >= HALT_PARTITION)
				break;
			start_op(rd, cb, cb->op, arg);
			return;
		case BCMWDT_OP_STATUS:
			if (len < BCMWDT_STATUS_SIZE)
				break;
			start_op(rd, cb, cb->op, 0);
			return;
		default:	/* PING, STOP, HALT: no data */
			start_op(rd, cb, cb->op, 0);
			return;
		}
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_UNDERSTOOD);
	}
}

/* ---- udi_gio provider ops ------------------------------------------------ */

static void
w_gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
w_gio_bind_req(udi_gio_bind_cb_t *cb)
{
	w_chan_t *ch = UDI_GCB(cb)->context;
	w_rdata_t *rd = ch->rdata;

	if (!rd->bound || rd->child_bound || rd->unbind_mgmt != NULL ||
	    ch->child_ID != 0) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	rd->stop_tried = FALSE;
	udi_gio_bind_ack(cb, 0, 0, UDI_OK);	/* unsized */
}

static void
refuse_queued(w_rdata_t *rd)
{
	while (rd->q_n > 0) {
		udi_gio_xfer_cb_t *x = rd->q[rd->q_head];

		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % W_QLEN);
		rd->q_n--;
		udi_gio_xfer_nak(x, UDI_STAT_ABORTED);
	}
}

static void
w_gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	w_chan_t *ch = UDI_GCB(cb)->context;
	w_rdata_t *rd = ch->rdata;

	refuse_queued(rd);
	rd->child_bound = FALSE;
	rd->unbind_wait = cb;
	idle(rd);		/* now, or when the operation ends */
}

static int
op_known(udi_ubit8_t op)
{
	switch (op) {
	case BCMWDT_OP_START:
	case BCMWDT_OP_PING:
	case BCMWDT_OP_STOP:
	case BCMWDT_OP_STATUS:
	case BCMWDT_OP_RESET:
	case BCMWDT_OP_HALT:
		return 1;
	default:
		return 0;
	}
}

static void
w_gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	w_chan_t *ch = UDI_GCB(cb)->context;
	w_rdata_t *rd = ch->rdata;

	if (!op_known(cb->op)) {
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (!rd->child_bound || rd->unbind_wait != NULL ||
	    rd->unbind_mgmt != NULL) {
		udi_gio_xfer_nak(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	if (rd->q_n == W_QLEN) {
		udi_gio_xfer_nak(cb, UDI_STAT_BUSY);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % W_QLEN] = cb;
	rd->q_n++;
	idle(rd);
}

/* ---- binding to the platform bus ----------------------------------------- */

static void
bind_done(w_rdata_t *rd, udi_status_t st)
{
	udi_cb_t *a = rd->active_cb;

	rd->active_cb = NULL;
	udi_channel_event_complete(UDI_MCB(a, udi_channel_event_cb_t), st);
}

static void
w_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	w_rdata_t *rd = UDI_GCB(cb)->context;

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
bind_regs(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	w_rdata_t *rd = gcb->context;
	udi_ubit32_t rstc = mem32(rd, M_RSTC), wdog = mem32(rd, M_WDOG);

	(void)buf;
	(void)result;
	rd->boot_rsts = mem32(rd, M_RSTS);
	if (st != UDI_OK || rd->boot_rsts == 0xFFFFFFFFu ||
	    rstc == 0xFFFFFFFFu) {
		/* a dead block still binds: its operations fail
		   NOT_RESPONDING */
		rd->boot_rsts = 0;
		rd->reason = BCMWDT_REASON_UNKNOWN;
		log_msg(rd, UDI_LOG_ERROR, UDI_STAT_NOT_RESPONDING, MSG_DEAD);
	} else {
		rd->reason = reason_of(rd->boot_rsts);
		/* armed before us (a boot loader): keep it, ping it with
		   what is left */
		if ((rstc & RSTC_WRCFG) == RSTC_FULL_RESET) {
			rd->running = TRUE;
			rd->ticks = wdog & WDOG_TICKS;
			rd->timeout_ms = ticks_ms(wdog);
		}
		log_msg(rd, UDI_LOG_INFORMATION, UDI_OK,
			MSG_REASON + rd->reason);
	}
	udi_debug_printf("bcm2835_wdt: PM_RSTC 0x%x PM_RSTS 0x%x PM_WDOG "
			 "0x%x: last reset %u, partition %u%s\n", rstc,
			 rd->boot_rsts, wdog, rd->reason,
			 part_of(rd->boot_rsts),
			 rd->running ? ", watchdog already armed" : "");
	rd->bound = TRUE;
	bind_done(rd, UDI_OK);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	w_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->init_i++ == 0) {
		rd->io_gcb = new_cb;
		udi_cb_alloc(bind_gcb_got, gcb, W_CB_GCB,
			     UDI_GCB(rd->bind_cb)->channel);
		return;
	}
	rd->log_gcb = new_cb;
	udi_pio_trans(bind_regs, rd->io_gcb, rd->pio, L_READ, NULL, rd->mem);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	w_rdata_t *rd = gcb->context;

	rd->mem = mem;
	rd->init_i = 0;
	udi_cb_alloc(bind_gcb_got, gcb, W_CB_GCB, UDI_GCB(rd->bind_cb)->channel);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	w_rdata_t *rd = gcb->context;

	rd->pio = h;
	udi_mem_alloc(bind_mem_got, gcb, W_MEMSIZE, 0);
}

static void
bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	w_rdata_t *rd = gcb->context;

	if (type == UDI_ATTR_UBIT32 && len == 4 &&
	    UDI_ATTR32_GET(rd->attr) < PM_REGS_LEN) {
		udi_debug_printf("bcm2835_wdt: register set 0 is %u bytes\n",
				 UDI_ATTR32_GET(rd->attr));
		bind_done(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_pio_map(bind_pio_got, gcb, 0, 0, PM_REGS_LEN, pm_list,
		    NELEM(pm_list), UDI_PIO_LITTLE_ENDIAN |
		    UDI_PIO_STRICTORDER, 0, 0);
}

static void
w_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	       udi_ubit8_t endianness, udi_status_t st)
{
	w_rdata_t *rd = UDI_GCB(cb)->context;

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
w_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	w_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind_mgmt;

	rd->unbind_mgmt = NULL;
	udi_cb_free(UDI_GCB(cb));
	if (m != NULL)
		udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
w_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));	/* never asked for */
}

static void
w_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- management ----------------------------------------------------------- */

/* UDI_DMGMT_UNBIND, the watchdog stopped: free everything, unbind */
static void
teardown(w_rdata_t *rd)
{
	udi_bus_bind_cb_t *b = rd->bind_cb;

	udi_cb_free(rd->io_gcb);
	rd->io_gcb = NULL;
	if (!rd->log_busy)
		udi_cb_free(rd->log_gcb);	/* else at log_done */
	rd->log_gcb = NULL;
	udi_mem_free(rd->mem);
	rd->mem = NULL;
	udi_pio_unmap(rd->pio);
	rd->pio = UDI_NULL_PIO_HANDLE;
	rd->bound = FALSE;
	rd->bind_cb = NULL;
	udi_bus_unbind_req(b);
}

static void
w_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	w_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->unbind_mgmt != NULL ||
	    !rd->bound) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->unbind_mgmt = cb;
	rd->stop_tried = FALSE;
	refuse_queued(rd);
	idle(rd);		/* now, or when the operation ends */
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
w_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	w_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->bound) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		attrstr(a++, "gio_type", "watchdog");
		attrstr(a++, "address_locator", "0");
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, W_OPS_GIO);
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
w_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
w_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------ */

static udi_mgmt_ops_t w_mgmt_ops = {
	w_usage_ind,
	w_enumerate_req,
	w_devmgmt_req,
	w_final_cleanup_req
};

static udi_bus_device_ops_t w_bus_ops = {
	w_bus_channel_event_ind,
	w_bus_bind_ack,
	w_bus_unbind_ack,
	w_intr_attach_ack,
	w_intr_detach_ack
};

static udi_gio_provider_ops_t w_gio_ops = {
	w_gio_channel_event_ind,
	w_gio_bind_req,
	w_gio_unbind_req,
	w_gio_xfer_req,
	udi_gio_event_res_unused
};

static udi_ubit8_t w_flags[8] = { 0 };

static udi_primary_init_t w_primary_init = {
	&w_mgmt_ops,
	w_flags,
	0,
	2,			/* enumeration attr list length */
	sizeof (w_rdata_t),
	0,
	0
};

static udi_ops_init_t w_ops_init_list[] = {
	{ W_OPS_BUS, W_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&w_bus_ops, w_flags },
	{ W_OPS_GIO, W_META_GIO, UDI_GIO_PROVIDER_OPS_NUM,
	  sizeof (w_chan_t), (udi_ops_vector_t *)&w_gio_ops, w_flags },
	{ 0 }
};

static udi_cb_init_t w_cb_init_list[] = {
	{ W_CB_BIND, W_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ W_CB_GCB, 0, 0, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&w_primary_init,
	NULL,
	w_ops_init_list,
	w_cb_init_list,
	NULL,
	NULL
};
