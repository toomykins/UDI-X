/*
 * drivers/udi_sunxi_wdt/sxiwdt.c -- UDI driver for the watchdog of the
 * Allwinner A31 / H3 family ("allwinner,sun6i-a31-wdt"; the H3's wdt0 at
 * 0x01c20ca0 is this block) and of the A10 family
 * ("allwinner,sun4i-a10-wdt"; also in the A20 and the R40): a udi_x_wdt
 * provider (meta/wdt/udi_x_wdt.h, 0x091 DRAFT).  On the H3 this watchdog
 * is also how the system reboots (Linux's and OpenBSD's restart handler),
 * which RESET_NOW offers.
 *
 * Parent: the platform bus (udi_bridge metalanguage, meta/platform
 *         udi_x_platform.h 0.9 draft): register set 0 is the node's
 *         `reg' entry 0 (H3: 0x01c20ca0, 0x20 bytes; A10 and R40:
 *         0x01c20c90, 0x10 bytes), 32-bit registers.
 *         Its interrupt (H3: GIC SPI 25) is not used: the driver runs
 *         the watchdog in "reset the whole system" mode, never in the
 *         "interrupt only" mode.
 * Child:  one, through udi_x_wdt.
 *
 * Resources: the counter runs from the
 * 24 MHz oscillator (DT `clocks = <&osc24M>', divided to the 0.5 s
 * steps inside the block); there is no CCU bus gate and no reset line
 * for it (it sits in the timer block's register page).  Nothing to turn
 * on: plat_resources_ready is enough.
 *
 * Registers (sun6i layout, from the Allwinner A31/H3 user manuals,
 * cross-checked with QEMU hw/watchdog/allwinner-wdt.c, OpenBSD
 * sxidog.c, NetBSD sunxi_wdt.c and Linux sunxi_wdt.c; no code was taken
 * from any of them):
 *   0x00 IRQ_EN    bit 0: interrupt on expiry (unused, left as found)
 *   0x04 IRQ_STA   bit 0: expired (write 1 to clear)
 *   0x10 CTRL      bits 12:1 key 0xA57, bit 0 restart: writing
 *                  (0xA57 << 1) | 1 reloads the counter
 *   0x14 CFG       bits 1:0 01 = reset the whole system, 10 = interrupt
 *                  only
 *   0x18 MODE      bit 0 enable, bits 7:4 interval: 0 = 0.5 s, 1..6 =
 *                  1..6 s, 7 = 8 s, 8 = 10 s, 9 = 12 s, 10 = 14 s,
 *                  11 = 16 s (12..15 reserved)
 * and the sun4i layout, from the A10 user manual and the same sources:
 *   0x00 CTRL      bit 0 restart (the key is written too, as OpenBSD
 *                  does: the block ignores it)
 *   0x04 MODE      bit 0 enable, bit 1 reset the whole system on expiry,
 *                  bits 6:3 interval, coded as above
 *
 * START writes CFG = 01, MODE = interval | enable and restarts the
 * counter (sun4i: there is no CFG, MODE has the reset bit as well); STOP
 * clears MODE's enable bit; PING writes the restart key;
 * SET_TIMEOUT writes the interval (keeping enable) and restarts the
 * counter.  RESET_NOW is START with the 0.5 s interval: the block resets
 * the SoC within 0.5 s.  Every trans ends by reading MODE and CFG back,
 * so every ack reports the hardware's state, and a write that did not
 * take is a UDI_STAT_HW_PROBLEM.
 *
 * Not available on this block: the time left (no readable counter) and
 * the boot status (no reset-cause register); the bind ack says so.
 * Unbind leaves the watchdog as it is (udi_x_wdt.h).  SUSPEND stops a
 * running watchdog and holds requests; RESUME starts it again with the
 * same interval and a fresh count (udi_x_wdt.h "Power").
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
#define UDI_PCI_VERSION		0x101
#ifndef UDI_X_WDT_VERSION
#define UDI_X_WDT_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_wdt.h>

#define SW_META_BUS		1	/* udi_bridge (platform bus): parent */
#define SW_META_WDT		2	/* udi_x_wdt: child (we provide) */

#define SW_OPS_BUS		1
#define SW_OPS_WDT		2

#define SW_CB_GCB		1

#define SW_REGSET		0	/* reg[0] */
#define SW_MAPLEN		0x20
#define SW_QUEUE		8	/* ctrl requests waiting */
#define SW_MEMSIZE		32

/* registers */
#define R_IRQ_EN		0x00
#define R_IRQ_STA		0x04
#define R_CTRL			0x10
#define R_CFG			0x14
#define R_MODE			0x18

#define CTRL_RESTART		0x14AF	/* (0xA57 << 1) | 1 */
#define CFG_SYSTEM		0x1	/* expiry resets the whole system */
#define CFG_MASK		0x3
#define MODE_EN			0x1	/* in both layouts */
#define MODE_INTV_MASK		0xF	/* the interval field, shifted down */

/* sun4i layout */
#define R_A10_CTRL		0x00
#define R_A10_MODE		0x04
#define A10_MODE_RST		0x2	/* expiry resets the whole system */

/* trans memory (udi_ubit32_t words) */
#define M_MODE			0	/* read back */
#define M_CFG			1
#define M_IRQ_EN		2
#define M_WCFG			3	/* to write */
#define M_WMODE			4

/* ---- PIO -------------------------------------------------------------- */

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R1	UDI_PIO_R1
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define RD(off, w)	{ UDI_PIO_IN + UDI_PIO_DIRECT + R1, B4, (off) }, \
			IMM(R6, (w) * 4), \
			{ UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, R1 }
#define WR(off, w)	IMM(R6, (w) * 4), \
			{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, R1 }, \
			{ UDI_PIO_OUT + UDI_PIO_DIRECT + R1, B4, (off) }
#define RESTART(ctrl)	IMM(R1, CTRL_RESTART), \
			{ UDI_PIO_OUT + UDI_PIO_DIRECT + R1, B4, (ctrl) }

/*
 * Entry points; each ends in label 9, which reads MODE, CFG and IRQ_EN
 * back into the trans memory.
 *   1  read only
 *   2  start: CFG = M_WCFG, MODE = M_WMODE, restart
 *   3  MODE = M_WMODE, restart (new interval)
 *   4  restart (ping)
 *   5  MODE = M_WMODE (stop)
 */
static udi_pio_trans_t sw_list[] = {
	LABEL(2),
	WR(R_CFG, M_WCFG),
	LABEL(3),
	WR(R_MODE, M_WMODE),
	LABEL(4),
	RESTART(R_CTRL),
	BR(9),
	LABEL(5),
	WR(R_MODE, M_WMODE),
	LABEL(1),
	LABEL(9),
	RD(R_MODE, M_MODE), RD(R_CFG, M_CFG), RD(R_IRQ_EN, M_IRQ_EN),
	ENDI(0)
};

/* The same entry points.  M_CFG and M_IRQ_EN keep the 0 they started with. */
static udi_pio_trans_t sw_a10_list[] = {
	LABEL(2),
	LABEL(3),
	WR(R_A10_MODE, M_WMODE),
	LABEL(4),
	RESTART(R_A10_CTRL),
	BR(9),
	LABEL(5),
	WR(R_A10_MODE, M_WMODE),
	LABEL(1),
	LABEL(9),
	RD(R_A10_MODE, M_MODE),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

typedef struct {
	const char	*compatible;	/* NULL: every other listed device */
	const char	*identifier;	/* of the child */
	udi_pio_trans_t	*list;
	udi_ubit16_t	list_len;
	udi_ubit8_t	map_len;
	udi_ubit8_t	intv_shift;	/* of the interval in MODE */
	udi_ubit8_t	mode_start;	/* MODE bits of a running watchdog */
	udi_ubit8_t	cfg_start;	/* CFG field of one; 0: no CFG */
} sw_layout_t;

static const sw_layout_t sw_layouts[] = {
	{ "allwinner,sun4i-a10-wdt", "sun4i-wdt", sw_a10_list,
	  NELEM(sw_a10_list), 0x08, 3, MODE_EN | A10_MODE_RST, 0 },
	{ NULL, "sun6i-wdt", sw_list, NELEM(sw_list), SW_MAPLEN, 4, MODE_EN,
	  CFG_SYSTEM }
};

#define L_READ		1
#define L_START		2
#define L_INTERVAL	3
#define L_PING		4
#define L_MODE		5

/* the interval codes' timeouts (ms) */
static const udi_ubit16_t sw_intv_ms[] = {
	500, 1000, 2000, 3000, 4000, 5000, 6000, 8000, 10000, 12000, 14000,
	16000
};
#define SW_NINTV	((int)NELEM(sw_intv_ms))
#define SW_MIN_MS	500
#define SW_MAX_MS	16000

/* ---- state -------------------------------------------------------------- */

struct sw_rdata;

/* child-bind channel context: starts like udi_child_chan_context_t */
typedef struct {
	struct sw_rdata	*rd;
	udi_ubit32_t	child_ID;
} sw_chan_t;

enum { C_NONE, C_BOUND, C_UNBINDING };
enum { E_IDLE, E_PROBE, E_REQ, E_PM };

typedef struct sw_rdata {
	udi_init_context_t init_context;

	/* parent */
	udi_cb_t	*active_cb;	/* channel event (BOUND) */
	udi_bus_bind_cb_t *bind_cb;
	const sw_layout_t *hw;
	char		compatible[UDI_MAX_ATTR_SIZE];
	udi_pio_handle_t pio;
	udi_ubit32_t	*mem;		/* trans memory */
	udi_cb_t	*io_gcb;	/* udi_pio_trans */
	udi_boolean_t	bound;

	/* hardware, as last read */
	udi_ubit32_t	mode, cfg;

	/* engine */
	int		eng;		/* E_* */
	udi_boolean_t	check;		/* the read-back must match the write */
	udi_x_wdt_ctrl_cb_t *cur;
	udi_x_wdt_ctrl_cb_t *q[SW_QUEUE];
	int		q_head, q_len;

	/* child */
	int		child;		/* C_* */
	udi_x_wdt_bind_cb_t *child_unbind;

	/* power (META_CATALOGUE.md 1.8; udi_x_wdt.h "Power") */
	udi_mgmt_cb_t	*pm_cb;		/* SUSPEND/RESUME waiting for the
					   engine */
	udi_ubit8_t	pm_op;
	udi_boolean_t	suspended;	/* requests are held */
	udi_boolean_t	pm_rearm;	/* it was running at SUSPEND */

	/* management */
	udi_mgmt_cb_t	*unbind_mgmt;
	int		enum_pos;
} sw_rdata_t;

static void eng_kick(sw_rdata_t *rd);
static void child_unbind_try(sw_rdata_t *rd);
static void teardown_try(sw_rdata_t *rd);

/* ---- helpers ---------------------------------------------------------- */

/* the shortest interval code whose timeout is >= ms (ms in range) */
static int
intv_for(udi_ubit32_t ms)
{
	int i;

	for (i = 0; i < SW_NINTV - 1 && sw_intv_ms[i] < ms; i++)
		;
	return i;
}

/* the bits of the interval in MODE */
static udi_ubit32_t
intv_mask(const sw_rdata_t *rd)
{
	return (udi_ubit32_t)MODE_INTV_MASK << rd->hw->intv_shift;
}

static udi_ubit32_t
mode_timeout_ms(const sw_rdata_t *rd)
{
	int i = (int)(rd->mode >> rd->hw->intv_shift & MODE_INTV_MASK);

	return i < SW_NINTV ? sw_intv_ms[i] : 0;
}

static udi_ubit8_t
run_flags(sw_rdata_t *rd)
{
	return (rd->mode & MODE_EN) ? UDI_X_WDT_F_RUNNING : 0;
}

/* ---- the engine ---------------------------------------------------------- */

static void trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		       udi_ubit16_t result);
static void pm_done(sw_rdata_t *rd, udi_boolean_t ok);

static void
run(sw_rdata_t *rd, udi_index_t label)
{
	udi_pio_trans(trans_done, rd->io_gcb, rd->pio, label, NULL, rd->mem);
}

static void
req_done(sw_rdata_t *rd, udi_status_t st)
{
	udi_x_wdt_ctrl_cb_t *cb = rd->cur;

	rd->cur = NULL;
	rd->eng = E_IDLE;
	cb->flags = run_flags(rd);
	cb->boot_status = UDI_X_WDT_BOOT_UNKNOWN;
	cb->reserved = 0;
	cb->time_left_ms = 0;
	if (cb->op == UDI_X_WDT_RESET_NOW && st == UDI_OK)
		cb->timeout_ms = sw_intv_ms[0];
	else
		cb->timeout_ms = mode_timeout_ms(rd);
	udi_x_wdt_ctrl_ack(cb, st);
	eng_kick(rd);
}

/*
 * SUSPEND: a running watchdog is stopped (its clock may stop with the
 * system, or it may not: either way it must not fire while the client
 * cannot ping), and requests are held.  RESUME: it is started again with
 * the interval it had and a fresh count; held requests then run.
 */
static void
pm_start(sw_rdata_t *rd)
{
	rd->eng = E_PM;
	rd->check = TRUE;
	if (rd->pm_op == UDI_DMGMT_SUSPEND) {
		rd->suspended = TRUE;
		rd->pm_rearm = (rd->mode & MODE_EN) != 0;
		rd->mem[M_WMODE] = rd->mode & ~(udi_ubit32_t)MODE_EN;
		run(rd, rd->pm_rearm ? L_MODE : L_READ);
		return;
	}
	/* RESUME */
	rd->mem[M_WMODE] = rd->mode | MODE_EN;
	run(rd, rd->pm_rearm ? L_INTERVAL : L_READ);
}

static void
pm_done(sw_rdata_t *rd, udi_boolean_t ok)
{
	udi_mgmt_cb_t *cb = rd->pm_cb;

	if (ok && rd->pm_op == UDI_DMGMT_SUSPEND && rd->pm_rearm)
		ok = !(rd->mode & MODE_EN);
	else if (ok && rd->pm_op == UDI_DMGMT_RESUME && rd->pm_rearm)
		ok = (rd->mode & MODE_EN) != 0;
	if (rd->pm_op == UDI_DMGMT_RESUME) {
		rd->suspended = FALSE;
		rd->pm_rearm = FALSE;
	}
	if (!ok)
		udi_debug_printf("sxiwdt: %s: MODE 0x%x after the write\n",
				 rd->pm_op == UDI_DMGMT_SUSPEND ? "suspend" :
				 "resume", (unsigned)rd->mode);
	rd->pm_cb = NULL;
	rd->eng = E_IDLE;
	udi_devmgmt_ack(cb, 0, ok ? UDI_OK : UDI_STAT_HW_PROBLEM);
	eng_kick(rd);
}

static void
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	   udi_ubit16_t result)
{
	sw_rdata_t *rd = gcb->context;
	udi_boolean_t ok = st == UDI_OK;

	(void)buf;
	(void)result;
	rd->mode = rd->mem[M_MODE];
	rd->cfg = rd->mem[M_CFG];
	switch (rd->eng) {
	case E_PROBE:
		udi_debug_printf("sxiwdt: MODE 0x%x CFG 0x%x IRQ_EN 0x%x: %s"
				 "\n", (unsigned)rd->mode, (unsigned)rd->cfg,
				 (unsigned)rd->mem[M_IRQ_EN],
				 (rd->mode & MODE_EN) ? "left running" :
				 "stopped");
		rd->eng = E_IDLE;
		udi_channel_event_complete(UDI_MCB(rd->active_cb,
					   udi_channel_event_cb_t), UDI_OK);
		rd->active_cb = NULL;
		rd->bound = TRUE;
		eng_kick(rd);
		return;
	case E_REQ:
		if (ok && rd->check)
			ok = ((rd->mode ^ rd->mem[M_WMODE]) &
			      (rd->hw->mode_start | intv_mask(rd))) == 0;
		if (ok && rd->check && (rd->cur->op == UDI_X_WDT_START ||
		    rd->cur->op == UDI_X_WDT_RESET_NOW))
			ok = (rd->cfg & CFG_MASK) == rd->hw->cfg_start;
		if (!ok)
			udi_debug_printf("sxiwdt: op %u: MODE 0x%x CFG 0x%x "
					 "after the write\n",
					 (unsigned)rd->cur->op,
					 (unsigned)rd->mode,
					 (unsigned)rd->cfg);
		req_done(rd, ok ? UDI_OK : UDI_STAT_HW_PROBLEM);
		return;
	case E_PM:
		pm_done(rd, ok);
		return;
	default:
		eng_kick(rd);
		return;
	}
}

/* run one request: every op is one trans */
static void
req_start(sw_rdata_t *rd, udi_x_wdt_ctrl_cb_t *cb)
{
	udi_ubit32_t ms = cb->timeout_ms;
	udi_ubit32_t intv;

	rd->check = TRUE;
	switch (cb->op) {
	case UDI_X_WDT_START:
	case UDI_X_WDT_RESET_NOW:
		if (cb->op == UDI_X_WDT_RESET_NOW)
			intv = 0;
		else if (ms != 0)
			intv = (udi_ubit32_t)intv_for(ms);
		else if (mode_timeout_ms(rd) != 0)
			intv = rd->mode >> rd->hw->intv_shift & MODE_INTV_MASK;
		else
			intv = SW_NINTV - 1;
		rd->mem[M_WCFG] = (rd->cfg & ~(udi_ubit32_t)CFG_MASK) |
			rd->hw->cfg_start;
		rd->mem[M_WMODE] = (rd->mode & ~intv_mask(rd)) |
			intv << rd->hw->intv_shift | rd->hw->mode_start;
		run(rd, L_START);
		return;
	case UDI_X_WDT_SET_TIMEOUT:
		rd->mem[M_WMODE] = (rd->mode & ~intv_mask(rd)) |
			(udi_ubit32_t)intv_for(ms) << rd->hw->intv_shift;
		run(rd, L_INTERVAL);
		return;
	case UDI_X_WDT_STOP:
		rd->mem[M_WMODE] = rd->mode & ~(udi_ubit32_t)MODE_EN;
		run(rd, L_MODE);
		return;
	case UDI_X_WDT_PING:
		rd->check = FALSE;
		run(rd, L_PING);
		return;
	default:		/* GET_STATUS */
		rd->check = FALSE;
		run(rd, L_READ);
		return;
	}
}

/* start the next request if the engine is free */
static void
eng_kick(sw_rdata_t *rd)
{
	udi_x_wdt_ctrl_cb_t *cb;

	if (rd->eng != E_IDLE)
		return;
	if (rd->pm_cb != NULL) {
		pm_start(rd);
		return;
	}
	if (rd->q_len > 0 && !rd->suspended) {
		cb = rd->q[rd->q_head];
		rd->q_head = (rd->q_head + 1) % SW_QUEUE;
		rd->q_len--;
		rd->cur = cb;
		rd->eng = E_REQ;
		req_start(rd, cb);
		return;
	}
	if (rd->child == C_UNBINDING)
		child_unbind_try(rd);
	if (rd->unbind_mgmt != NULL)
		teardown_try(rd);
}

/* ---- udi_x_wdt provider ops (child channel) -------------------------------- */

static void
sw_x_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
sw_x_bind_req(udi_x_wdt_bind_cb_t *cb)
{
	sw_chan_t *ch = UDI_GCB(cb)->context;
	sw_rdata_t *rd = ch->rd;

	if (cb->meta_version != UDI_X_WDT_VERSION) {
		cb->meta_version = UDI_X_WDT_VERSION;
		udi_x_wdt_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (rd->child != C_NONE || !rd->bound || rd->unbind_mgmt != NULL) {
		udi_x_wdt_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child = C_BOUND;
	cb->max_req = SW_QUEUE;
	cb->n_ind = 0;
	cb->instance_flags = 0;
	cb->caps = UDI_X_WDT_CAP_STOP | UDI_X_WDT_CAP_RESET_NOW |
		UDI_X_WDT_CAP_SET_TIMEOUT;
	cb->flags = run_flags(rd);
	cb->boot_status = UDI_X_WDT_BOOT_UNKNOWN;
	cb->min_timeout_ms = SW_MIN_MS;
	cb->max_timeout_ms = SW_MAX_MS;
	cb->step_ms = 0;		/* 0.5, 1..6, 8, 10, ... 16 s */
	cb->timeout_ms = mode_timeout_ms(rd);
	udi_x_wdt_bind_ack(cb, UDI_OK);
}

/* the client's unbind completes when no request is left */
static void
child_unbind_try(sw_rdata_t *rd)
{
	udi_x_wdt_bind_cb_t *cb = rd->child_unbind;

	if (cb == NULL || rd->cur != NULL || rd->q_len > 0)
		return;
	rd->child_unbind = NULL;
	rd->child = C_NONE;
	udi_x_wdt_unbind_ack(cb);
	if (rd->unbind_mgmt != NULL)
		teardown_try(rd);
}

static void
sw_x_unbind_req(udi_x_wdt_bind_cb_t *cb)
{
	sw_chan_t *ch = UDI_GCB(cb)->context;
	sw_rdata_t *rd = ch->rd;

	if (rd->child != C_BOUND) {
		udi_x_wdt_unbind_ack(cb);
		return;
	}
	/* the watchdog stays as it is (udi_x_wdt.h); requests not started
	 * yet complete TERMINATED, the one running finishes
	 * (META_CATALOGUE.md 1.5) */
	rd->child = C_UNBINDING;
	rd->child_unbind = cb;
	while (rd->q_len > 0) {
		udi_x_wdt_ctrl_cb_t *q = rd->q[rd->q_head];

		rd->q_head = (rd->q_head + 1) % SW_QUEUE;
		rd->q_len--;
		q->flags = run_flags(rd);
		q->boot_status = UDI_X_WDT_BOOT_UNKNOWN;
		q->reserved = 0;
		q->timeout_ms = mode_timeout_ms(rd);
		q->time_left_ms = 0;
		udi_x_wdt_ctrl_ack(q, UDI_STAT_TERMINATED);
	}
	child_unbind_try(rd);
}

static void
sw_x_ctrl_req(udi_x_wdt_ctrl_cb_t *cb)
{
	sw_chan_t *ch = UDI_GCB(cb)->context;
	sw_rdata_t *rd = ch->rd;
	udi_status_t st = UDI_OK;

	cb->flags = 0;
	cb->boot_status = UDI_X_WDT_BOOT_UNKNOWN;
	cb->time_left_ms = 0;
	if (rd->child != C_BOUND)
		st = UDI_STAT_INVALID_STATE;
	else switch (cb->op) {
	case UDI_X_WDT_SET_TIMEOUT:
		if (cb->timeout_ms == 0 || cb->timeout_ms > SW_MAX_MS)
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	case UDI_X_WDT_START:
		if (cb->timeout_ms > SW_MAX_MS)
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	case UDI_X_WDT_STOP:
	case UDI_X_WDT_PING:
	case UDI_X_WDT_GET_STATUS:
	case UDI_X_WDT_RESET_NOW:
		break;
	default:
		st = UDI_STAT_NOT_SUPPORTED;	/* unknown op (1.3) */
		break;
	}
	if (st == UDI_OK && rd->q_len == SW_QUEUE)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		cb->flags = run_flags(rd);
		cb->timeout_ms = mode_timeout_ms(rd);
		udi_x_wdt_ctrl_ack(cb, st);
		return;
	}
	rd->q[(rd->q_head + rd->q_len) % SW_QUEUE] = cb;
	rd->q_len++;
	eng_kick(rd);
}

/* ---- parent (platform bus) ----------------------------------------------- */

static void
bind_fail(sw_rdata_t *rd, udi_status_t st)
{
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), st);
	rd->active_cb = NULL;
}

static void
sw_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	sw_rdata_t *rd = UDI_GCB(cb)->context;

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
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sw_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->io_gcb = new_cb;
	rd->eng = E_PROBE;
	run(rd, L_READ);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	sw_rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_cb_alloc(bind_gcb_got, gcb, SW_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	sw_rdata_t *rd = gcb->context;

	rd->pio = h;
	udi_mem_alloc(bind_mem_got, gcb, SW_MEMSIZE, UDI_MEM_MOVABLE);
}

static void
bind_compat_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	sw_rdata_t *rd = gcb->context;
	const sw_layout_t *hw = sw_layouts;

	while (hw->compatible != NULL &&
	       (type != UDI_ATTR_STRING || len == 0 ||
		udi_strcmp(rd->compatible, hw->compatible) != 0))
		hw++;
	rd->hw = hw;
	udi_pio_map(bind_pio_got, gcb, SW_REGSET, 0, hw->map_len, hw->list,
		    hw->list_len, UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER,
		    0, 0);
}

static void
sw_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		udi_ubit8_t endianness, udi_status_t st)
{
	sw_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	udi_dma_constraints_free(constraints);
	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	udi_instance_attr_get(bind_compat_got, UDI_GCB(cb), "compatible", 0,
			      rd->compatible, sizeof rd->compatible);
}

static void
sw_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	sw_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind_mgmt;

	rd->unbind_mgmt = NULL;
	udi_cb_free(UDI_GCB(cb));
	if (m != NULL)
		udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
sw_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));	/* never attached: no interrupts */
}

static void
sw_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- management -------------------------------------------------------------- */

static void
teardown_try(sw_rdata_t *rd)
{
	if (rd->unbind_mgmt == NULL || rd->eng != E_IDLE ||
	    rd->child != C_NONE || rd->bind_cb == NULL)
		return;
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	rd->io_gcb = NULL;
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	rd->mem = NULL;
	udi_pio_unmap(rd->pio);
	rd->pio = UDI_NULL_PIO_HANDLE;
	rd->bound = FALSE;
	udi_bus_unbind_req(rd->bind_cb);
	rd->bind_cb = NULL;
}

static void
sw_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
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
sw_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	sw_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (rd->enum_pos == 0 && rd->bound) {
			rd->enum_pos = 1;
			attrstr(a++, "identifier", rd->hw->identifier);
			attrstr(a++, "address_locator", "0");
			cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
			cb->child_ID = 0;
			udi_enumerate_ack(cb, UDI_ENUMERATE_OK, SW_OPS_WDT);
			return;
		}
		rd->enum_pos = 1;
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
sw_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	sw_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if ((op == UDI_DMGMT_SUSPEND || op == UDI_DMGMT_RESUME) &&
	    rd->bound && rd->unbind_mgmt == NULL && rd->pm_cb == NULL &&
	    (op == UDI_DMGMT_SUSPEND) != rd->suspended) {
		rd->pm_cb = cb;
		rd->pm_op = op;
		eng_kick(rd);	/* after the request running now */
		return;
	}
	if (op != UDI_DMGMT_UNBIND || rd->unbind_mgmt != NULL ||
	    rd->bind_cb == NULL || !rd->bound) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->unbind_mgmt = cb;
	teardown_try(rd);
}

static void
sw_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------ */

static udi_mgmt_ops_t sw_mgmt_ops = {
	sw_usage_ind,
	sw_enumerate_req,
	sw_devmgmt_req,
	sw_final_cleanup_req
};

static udi_bus_device_ops_t sw_bus_ops = {
	sw_bus_channel_event_ind,
	sw_bus_bind_ack,
	sw_bus_unbind_ack,
	sw_intr_attach_ack,
	sw_intr_detach_ack
};

static udi_x_wdt_provider_ops_t sw_x_ops = {
	sw_x_channel_event_ind,
	sw_x_bind_req,
	sw_x_unbind_req,
	sw_x_ctrl_req
};

static udi_ubit8_t sw_flags[8] = { 0 };

static udi_primary_init_t sw_primary_init = {
	&sw_mgmt_ops,
	sw_flags,
	0,			/* mgmt scratch */
	2,			/* enumeration attr list length */
	sizeof (sw_rdata_t),
	0,
	0
};

static udi_ops_init_t sw_ops_init_list[] = {
	{ SW_OPS_BUS, SW_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&sw_bus_ops, sw_flags },
	{ SW_OPS_WDT, SW_META_WDT, UDI_X_WDT_PROVIDER_OPS_NUM,
	  sizeof (sw_chan_t), (udi_ops_vector_t *)&sw_x_ops, sw_flags },
	{ 0 }
};

static udi_cb_init_t sw_cb_init_list[] = {
	{ SW_CB_GCB, 0, 0, 0, 0, NULL },	/* generic cb (PIO) */
	{ 0 }
};

udi_init_t udi_init_info = {
	&sw_primary_init,
	NULL,
	sw_ops_init_list,
	sw_cb_init_list,
	NULL,
	NULL
};
