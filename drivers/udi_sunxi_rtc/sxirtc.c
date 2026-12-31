/*
 * drivers/udi_sunxi_rtc/sxirtc.c -- UDI driver for the real-time clock of
 * the Allwinner A31 / H3 family ("allwinner,sun6i-a31-rtc",
 * "allwinner,sun8i-h3-rtc") and of the A10 ("allwinner,sun4i-a10-rtc"):
 * a udi_x_rtc provider (meta/rtc/udi_x_rtc.h).
 *
 * Parent: the platform bus (udi_bridge metalanguage, meta/platform
 *         udi_x_platform.h 0.9 draft): register set 0 is the node's
 *         `reg' entry 0 (H3: 0x01f00000, 1 KiB; A10: 0x01c20d00,
 *         32 bytes), 32-bit registers.
 *         The two interrupts (alarm 0, alarm 1) are not used.
 * Child:  one, through udi_x_rtc.
 *
 * Resources: none from the CCU.  The RTC
 * block runs from its own low-speed oscillator (LOSC: the external
 * 32.768 kHz crystal, DT `clocks = <&osc32k>', or the internal RC
 * oscillator); it has no bus clock gate and no reset line in the CCU.
 * The driver never writes LOSC_CTRL: the oscillator selection, the auto
 * switch and the LOSC output gate stay as firmware left them (OpenBSD
 * and Linux switch to the external crystal; here that is the OS's or the
 * firmware's call).  The bind reports which one is selected.
 *
 * Registers (sun6i layout, from the Allwinner A31/H3 user manuals and
 * cross-checked with QEMU hw/rtc/allwinner-rtc.c, OpenBSD sxirtc.c,
 * NetBSD sunxi_rtc.c and Linux rtc-sun6i.c; no code was taken from any
 * of them):
 *   0x00 LOSC_CTRL  bit 0 external 32k selected, bit 4 external LOSC
 *                   enabled, bit 7 RTC_YMD_ACC, bit 8 RTC_HMS_ACC,
 *                   bit 9 ALM_DHMS_ACC: "a write to that register is
 *                   still being carried into the 32k domain"
 *   0x10 YY_MM_DD   bits 4:0 day, 11:8 month, 21:16 year since the base
 *                   year, 22 leap year (set by software)
 *   0x14 HH_MM_SS   bits 5:0 s, 13:8 min, 20:16 hour, 31:29 weekday
 *                   (0 = Monday)
 * The A10 has the same registers and fields, but YY_MM_DD is at 0x04 and
 * HH_MM_SS at 0x08.  The node's `compatible' selects the layout.
 *
 * The base year is a software convention: the hardware counts 0..63 and
 * takes the leap flag from bit 22.  Linux (rtc-sun6i) and QEMU's sun6i
 * model use 1970 (range 1970..2033), OpenBSD 2010, NetBSD 2000.  This
 * driver uses SXIRTC_BASE_YEAR, 1970 by default, so that it agrees with
 * Linux on the same board and with QEMU.  A year field of 0 (the reset
 * value, i.e. 1970) is reported as UDI_X_RTC_F_INVALID, as OpenBSD
 * does; so the usable range is 1971..2033 and SET_TIME refuses 1970.
 * For the A10 everyone uses 2010, so its range is 2011..2073.
 *
 * Reading: YY_MM_DD, HH_MM_SS, then both again in one PIO trans; the two
 * pairs must agree (a carry between the two registers would give a
 * date from one second and a time from another), else read again.
 * Writing: wait for the three ACC bits clear, write HH_MM_SS, wait for
 * HMS_ACC clear, write YY_MM_DD, wait for YMD_ACC clear.  Each wait is
 * a bounded poll inside the trans (SXIRTC_SPIN reads); if the bit is
 * still set the driver retries after SXIRTC_RETRY_MS on a timer, up to
 * SXIRTC_RETRIES times (about 50 ms, as Linux allows), then fails the
 * request with UDI_STAT_HW_PROBLEM.  Nothing blocks.
 *
 * No alarm: the H3 has a seconds counter (alarm 0) and a weekly
 * match (alarm 1), not the daily "fields may be ANY" alarm udi_x_rtc
 * defines, and QEMU models neither.  GET/SET_ALARM answer
 * UDI_STAT_NOT_SUPPORTED and the bind ack does not claim CAP_ALARM.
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
#ifndef UDI_X_RTC_VERSION
#define UDI_X_RTC_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_rtc.h>

#define SR_META_BUS		1	/* udi_bridge (platform bus): parent */
#define SR_META_RTC		2	/* udi_x_rtc: child (we provide) */

#define SR_OPS_BUS		1
#define SR_OPS_RTC		2

#define SR_CB_GCB		1

#define SR_REGSET		0	/* reg[0] */
#define SR_MAPLEN		0x20	/* LOSC_CTRL .. HH_MM_SS */
#define SR_QUEUE		8	/* time requests waiting */
#define SR_MEMSIZE		32

#ifndef SXIRTC_BASE_YEAR
#define SXIRTC_BASE_YEAR	1970
#endif
#define SXIRTC_A10_BASE_YEAR	2010
#define SXIRTC_YEARS		63	/* the largest year field */
#define SXIRTC_READS		8	/* torn read retries */
#define SXIRTC_SPIN		64	/* ACC polls per trans */
#define SXIRTC_RETRIES		50	/* timer retries of a busy wait */
#define SXIRTC_RETRY_MS		1

/* registers */
#define R_LOSC_CTRL		0x00
#define R_YMD			0x10	/* sun6i layout */
#define R_HMS			0x14
#define R_A10_YMD		0x04	/* sun4i layout */
#define R_A10_HMS		0x08

#define LOSC_EXT_SEL		0x0001
#define LOSC_EXT_EN		0x0010
#define LOSC_YMD_ACC		0x0080
#define LOSC_HMS_ACC		0x0100
#define LOSC_ALM_ACC		0x0200
#define LOSC_ACC_ALL		(LOSC_YMD_ACC | LOSC_HMS_ACC | LOSC_ALM_ACC)

#define YMD_LEAP		0x00400000UL

/* trans memory (udi_ubit32_t words) */
#define M_YMD			0
#define M_HMS			1
#define M_YMD2			2
#define M_HMS2			3
#define M_LOSC			4
#define M_WYMD			5	/* SET_TIME: values to write */
#define M_WHMS			6

/* trans results */
#define TR_OK			0
#define TR_BUSY			1

/* ---- PIO -------------------------------------------------------------- */

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R1	UDI_PIO_R1
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define MINUS(n)	((udi_ubit16_t)(0x10000L - (n)))
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B2, UDI_PIO_Z }	/* low 16 bits */
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* mem word w = register off */
#define RD(off, w)	{ UDI_PIO_IN + UDI_PIO_DIRECT + R1, B4, (off) }, \
			IMM(R6, (w) * 4), \
			{ UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, R1 }
/* register off = mem word w */
#define WR(off, w)	IMM(R6, (w) * 4), \
			{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, R1 }, \
			{ UDI_PIO_OUT + UDI_PIO_DIRECT + R1, B4, (off) }
/*
 * Poll LOSC_CTRL until (value & mask) == 0; after SXIRTC_SPIN reads end
 * the trans with TR_BUSY.  l is this wait's label, l + 1 its exit.
 */
#define ACC_WAIT(l, mask) \
			IMM(R5, SXIRTC_SPIN), \
			LABEL(l), \
			{ UDI_PIO_IN + UDI_PIO_DIRECT + R1, B4, R_LOSC_CTRL }, \
			{ UDI_PIO_AND_IMM + R1, B2, (mask) }, \
			SKIPZ(R1), BR((l) + 2), \
			BR((l) + 1), \
			LABEL((l) + 2), \
			{ UDI_PIO_ADD_IMM + R5, B2, MINUS(1) }, \
			SKIPZ(R5), BR(l), \
			ENDI(TR_BUSY), \
			LABEL((l) + 1)

/*
 * Labels 1..9 are entry points, 10 and up internal.
 *   1  read: YMD, HMS, YMD, HMS into M_YMD..M_HMS2
 *   2  read LOSC_CTRL into M_LOSC (bind)
 *   3  wait for every ACC bit clear (before a write)
 *   4  write HH_MM_SS from M_WHMS, wait for HMS_ACC clear
 *   5  wait for HMS_ACC clear (retry of 4's wait)
 *   6  write YY_MM_DD from M_WYMD, wait for YMD_ACC clear
 *   7  wait for YMD_ACC clear (retry of 6's wait)
 */
#define SR_LIST(ymd, hms) { \
	LABEL(1), \
	RD(ymd, M_YMD), RD(hms, M_HMS), \
	RD(ymd, M_YMD2), RD(hms, M_HMS2), \
	ENDI(TR_OK), \
	LABEL(2), \
	RD(R_LOSC_CTRL, M_LOSC), \
	ENDI(TR_OK), \
	LABEL(3), \
	ACC_WAIT(10, LOSC_ACC_ALL), \
	ENDI(TR_OK), \
	LABEL(4), \
	WR(hms, M_WHMS), \
	LABEL(5), \
	ACC_WAIT(20, LOSC_HMS_ACC), \
	ENDI(TR_OK), \
	LABEL(6), \
	WR(ymd, M_WYMD), \
	LABEL(7), \
	ACC_WAIT(30, LOSC_YMD_ACC), \
	ENDI(TR_OK) \
}
static udi_pio_trans_t sr_list[] = SR_LIST(R_YMD, R_HMS);
static udi_pio_trans_t sr_a10_list[] = SR_LIST(R_A10_YMD, R_A10_HMS);

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

#define L_READ		1
#define L_LOSC		2
#define L_WAIT_ALL	3
#define L_WRITE_HMS	4
#define L_WAIT_HMS	5
#define L_WRITE_YMD	6
#define L_WAIT_YMD	7

/* ---- layouts ------------------------------------------------------------ */

typedef struct {
	const char	*compatible;	/* NULL: every other listed device */
	const char	*identifier;	/* of the child */
	udi_pio_trans_t	*list;
	int		base_year;
} sr_layout_t;

static const sr_layout_t sr_layouts[] = {
	{ "allwinner,sun4i-a10-rtc", "sun4i-rtc", sr_a10_list,
	  SXIRTC_A10_BASE_YEAR },
	{ NULL, "sun6i-rtc", sr_list, SXIRTC_BASE_YEAR }
};

/* ---- state -------------------------------------------------------------- */

struct sr_rdata;

/* child-bind channel context: starts like udi_child_chan_context_t */
typedef struct {
	struct sr_rdata	*rd;
	udi_ubit32_t	child_ID;
} sr_chan_t;

enum { C_NONE, C_BOUND, C_UNBINDING };

/* what the engine is doing */
enum { E_IDLE, E_PROBE, E_REQ };

/* SET_TIME steps (the label to run, and to rerun after a busy wait) */
enum { S_WAIT_ALL, S_HMS, S_YMD };

typedef struct sr_rdata {
	udi_init_context_t init_context;

	/* parent */
	udi_cb_t	*active_cb;	/* channel event (BOUND) */
	udi_bus_bind_cb_t *bind_cb;
	const sr_layout_t *hw;
	char		compatible[UDI_MAX_ATTR_SIZE];
	udi_pio_handle_t pio;
	udi_ubit32_t	*mem;		/* trans memory */
	udi_cb_t	*io_gcb;	/* udi_pio_trans */
	udi_cb_t	*delay_gcb;	/* one-shot retry timer */
	int		init_i;
	udi_boolean_t	bound;		/* parent bind complete */
	udi_ubit32_t	losc;		/* LOSC_CTRL at bind */

	/* engine */
	int		eng;		/* E_* */
	int		step;		/* S_* of a SET_TIME */
	int		tries;
	udi_boolean_t	delaying;
	udi_index_t	again;		/* label to rerun after the delay */
	udi_x_rtc_time_cb_t *cur;
	udi_x_rtc_time_cb_t *q[SR_QUEUE];
	int		q_head, q_len;

	/* child */
	int		child;		/* C_* */
	udi_x_rtc_bind_cb_t *child_unbind;

	/* management */
	udi_mgmt_cb_t	*unbind_mgmt;
	int		enum_pos;
} sr_rdata_t;

static void eng_kick(sr_rdata_t *rd);
static void child_unbind_try(sr_rdata_t *rd);
static void teardown_try(sr_rdata_t *rd);

/* ---- calendar ------------------------------------------------------------ */

static int
is_leap(int y)
{
	return (y % 4 == 0 && y % 100 != 0) || y % 400 == 0;
}

static int
days_in(int y, int m)
{
	static const udi_ubit8_t d[12] =
		{ 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };

	return m == 2 && is_leap(y) ? 29 : d[m - 1];
}

/* 0 = Sunday (Sakamoto's method) */
static int
weekday(int y, int m, int d)
{
	static const udi_ubit8_t t[12] =
		{ 0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4 };

	if (m < 3)
		y--;
	return (y + y / 4 - y / 100 + y / 400 + t[m - 1] + d) % 7;
}

/*
 * Decode a YMD/HMS pair.  FALSE when the hardware holds no valid time:
 * a field out of range, or the year field 0 (the reset value).  The
 * fields are filled either way (the client sees what is there).
 */
static udi_boolean_t
decode(int base_year, udi_ubit32_t ymd, udi_ubit32_t hms, udi_x_rtc_time_t *t)
{
	int yf = (int)((ymd >> 16) & 0x3F), hw_wday = (int)((hms >> 29) & 7);
	udi_boolean_t ok;

	t->year = (udi_ubit16_t)(base_year + yf);
	t->month = (udi_ubit8_t)((ymd >> 8) & 0x0F);
	t->day = (udi_ubit8_t)(ymd & 0x1F);
	t->hour = (udi_ubit8_t)((hms >> 16) & 0x1F);
	t->min = (udi_ubit8_t)((hms >> 8) & 0x3F);
	t->sec = (udi_ubit8_t)(hms & 0x3F);
	ok = yf != 0 && t->month >= 1 && t->month <= 12 && t->day >= 1 &&
		t->day <= days_in(t->year, t->month) && t->hour <= 23 &&
		t->min <= 59 && t->sec <= 59 && hw_wday <= 6;
	/* the hardware's weekday counts from Monday; udi_x_rtc's from
	   Sunday.  An impossible one is replaced by the computed one. */
	if (hw_wday <= 6)
		t->wday = (udi_ubit8_t)((hw_wday + 1) % 7);
	else if (t->month >= 1 && t->month <= 12)
		t->wday = (udi_ubit8_t)weekday(t->year, t->month, t->day);
	else
		t->wday = 0;
	t->msec = 0;			/* whole seconds (resolution_ms) */
	return ok;
}

static udi_boolean_t
time_valid(int base_year, const udi_x_rtc_time_t *t)
{
	return t->year > base_year && t->year <= base_year + SXIRTC_YEARS &&
		t->month >= 1 && t->month <= 12 && t->day >= 1 &&
		t->day <= days_in(t->year, t->month) && t->hour <= 23 &&
		t->min <= 59 && t->sec <= 59 &&
		(t->wday <= 6 || t->wday == UDI_X_RTC_ANY);
}

/* the register values for a valid time; wday is set (from the date when
 * the client gave ANY) */
static void
encode(int base_year, udi_x_rtc_time_t *t, udi_ubit32_t *ymd,
       udi_ubit32_t *hms)
{
	if (t->wday == UDI_X_RTC_ANY)
		t->wday = (udi_ubit8_t)weekday(t->year, t->month, t->day);
	*ymd = (udi_ubit32_t)t->day | (udi_ubit32_t)t->month << 8 |
		(udi_ubit32_t)(t->year - base_year) << 16 |
		(is_leap(t->year) ? YMD_LEAP : 0);
	*hms = (udi_ubit32_t)t->sec | (udi_ubit32_t)t->min << 8 |
		(udi_ubit32_t)t->hour << 16 |
		(udi_ubit32_t)((t->wday + 6) % 7) << 29;
}

/* ---- the engine ---------------------------------------------------------- */

static void trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		       udi_ubit16_t result);

static void
run(sr_rdata_t *rd, udi_index_t label)
{
	udi_pio_trans(trans_done, rd->io_gcb, rd->pio, label, NULL, rd->mem);
}

static void
delay_done(udi_cb_t *gcb)
{
	sr_rdata_t *rd = gcb->context;

	rd->delaying = FALSE;
	if (rd->eng == E_IDLE) {
		eng_kick(rd);
		return;
	}
	run(rd, rd->again);
}

/* rerun `label' after SXIRTC_RETRY_MS; FALSE when out of tries */
static udi_boolean_t
retry(sr_rdata_t *rd, udi_index_t label, int max)
{
	udi_time_t t;

	if (++rd->tries > max)
		return FALSE;
	t.seconds = 0;
	t.nanoseconds = SXIRTC_RETRY_MS * 1000000UL;
	rd->again = label;
	rd->delaying = TRUE;
	udi_timer_start(delay_done, rd->delay_gcb, t);
	return TRUE;
}

static void
req_done(sr_rdata_t *rd, udi_status_t st)
{
	udi_x_rtc_time_cb_t *cb = rd->cur;

	rd->cur = NULL;
	rd->eng = E_IDLE;
	udi_x_rtc_time_ack(cb, st);
	eng_kick(rd);
}

static void
req_step(sr_rdata_t *rd, udi_ubit16_t result)
{
	udi_x_rtc_time_cb_t *cb = rd->cur;
	udi_x_rtc_time_t t;
	udi_boolean_t valid;

	if (cb->op == UDI_X_RTC_GET_TIME) {
		if (result != TR_OK || rd->mem[M_YMD] != rd->mem[M_YMD2] ||
		    rd->mem[M_HMS] != rd->mem[M_HMS2]) {
			/* crossed a carry: read again at once */
			if (++rd->tries <= SXIRTC_READS) {
				run(rd, L_READ);
				return;
			}
			req_done(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		valid = decode(rd->hw->base_year, rd->mem[M_YMD],
			       rd->mem[M_HMS], &t);
		cb->time = t;
		cb->flags = valid ? 0 : UDI_X_RTC_F_INVALID;
		cb->tz_min = UDI_X_RTC_TZ_NONE;
		cb->sampled.sec = cb->sampled.nsec = 0;	/* no env clock */
		req_done(rd, UDI_OK);
		return;
	}
	/* SET_TIME */
	if (result == TR_BUSY) {
		static const udi_index_t wait_of[] =
			{ L_WAIT_ALL, L_WAIT_HMS, L_WAIT_YMD };

		if (!retry(rd, wait_of[rd->step], SXIRTC_RETRIES)) {
			udi_debug_printf("sxirtc: LOSC_CTRL busy bits stuck "
					 "(step %d)\n", rd->step);
			req_done(rd, UDI_STAT_HW_PROBLEM);
		}
		return;
	}
	switch (rd->step) {
	case S_WAIT_ALL:
		rd->step = S_HMS;
		rd->tries = 0;
		run(rd, L_WRITE_HMS);
		return;
	case S_HMS:
		rd->step = S_YMD;
		rd->tries = 0;
		run(rd, L_WRITE_YMD);
		return;
	default:
		req_done(rd, UDI_OK);
		return;
	}
}

static void
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	   udi_ubit16_t result)
{
	sr_rdata_t *rd = gcb->context;

	(void)buf;
	if (st != UDI_OK)
		result = TR_BUSY;
	switch (rd->eng) {
	case E_PROBE:
		rd->losc = rd->mem[M_LOSC];
		udi_debug_printf("sxirtc: LOSC_CTRL 0x%08x: %s 32 kHz "
				 "oscillator; base year %d\n",
				 (unsigned)rd->losc, (rd->losc & LOSC_EXT_SEL) ?
				 "external" : "internal", rd->hw->base_year);
		rd->eng = E_IDLE;
		udi_channel_event_complete(UDI_MCB(rd->active_cb,
					   udi_channel_event_cb_t), UDI_OK);
		rd->active_cb = NULL;
		rd->bound = TRUE;
		eng_kick(rd);
		return;
	case E_REQ:
		req_step(rd, result);
		return;
	default:
		eng_kick(rd);
		return;
	}
}

/* start the next piece of work if the engine is free */
static void
eng_kick(sr_rdata_t *rd)
{
	udi_x_rtc_time_cb_t *cb;

	if (rd->eng != E_IDLE || rd->delaying)
		return;
	if (rd->q_len > 0) {
		cb = rd->q[rd->q_head];
		rd->q_head = (rd->q_head + 1) % SR_QUEUE;
		rd->q_len--;
		rd->cur = cb;
		rd->eng = E_REQ;
		rd->tries = 0;
		if (cb->op == UDI_X_RTC_GET_TIME) {
			run(rd, L_READ);
			return;
		}
		encode(rd->hw->base_year, &cb->time, &rd->mem[M_WYMD],
		       &rd->mem[M_WHMS]);
		rd->step = S_WAIT_ALL;
		run(rd, L_WAIT_ALL);
		return;
	}
	if (rd->child == C_UNBINDING)
		child_unbind_try(rd);
	if (rd->unbind_mgmt != NULL)
		teardown_try(rd);
}

/* ---- udi_x_rtc provider ops (child channel) -------------------------------- */

static void
sr_x_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
sr_x_bind_req(udi_x_rtc_bind_cb_t *cb)
{
	sr_chan_t *ch = UDI_GCB(cb)->context;
	sr_rdata_t *rd = ch->rd;

	if (cb->meta_version != UDI_X_RTC_VERSION_CURRENT) {
		cb->meta_version = UDI_X_RTC_VERSION_CURRENT;
		udi_x_rtc_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (rd->child != C_NONE || !rd->bound || rd->unbind_mgmt != NULL) {
		udi_x_rtc_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child = C_BOUND;
	cb->max_req = SR_QUEUE;
	cb->n_ind = 0;			/* no events: no alarm */
	cb->instance_flags = 0;
	cb->caps = UDI_X_RTC_CAP_CENTURY | UDI_X_RTC_CAP_WDAY;
	cb->alarm_res = 0;
	cb->min_year = (udi_ubit16_t)(rd->hw->base_year + 1);
	cb->max_year = (udi_ubit16_t)(rd->hw->base_year + SXIRTC_YEARS);
	cb->resolution_ms = 1000;
	cb->alarm_max_ahead = 0;
	cb->set_phase_ns = 0;
	udi_x_rtc_bind_ack(cb, UDI_OK);
}

/* the client's unbind completes when no request is left */
static void
child_unbind_try(sr_rdata_t *rd)
{
	udi_x_rtc_bind_cb_t *cb = rd->child_unbind;

	if (cb == NULL || rd->cur != NULL || rd->q_len > 0)
		return;
	rd->child_unbind = NULL;
	rd->child = C_NONE;
	udi_x_rtc_unbind_ack(cb);
	if (rd->unbind_mgmt != NULL)
		teardown_try(rd);
}

static void
sr_x_unbind_req(udi_x_rtc_bind_cb_t *cb)
{
	sr_chan_t *ch = UDI_GCB(cb)->context;
	sr_rdata_t *rd = ch->rd;

	if (rd->child != C_BOUND) {
		udi_x_rtc_unbind_ack(cb);
		return;
	}
	rd->child = C_UNBINDING;
	rd->child_unbind = cb;
	child_unbind_try(rd);
}

static void
sr_x_time_req(udi_x_rtc_time_cb_t *cb)
{
	sr_chan_t *ch = UDI_GCB(cb)->context;
	sr_rdata_t *rd = ch->rd;

	cb->flags = 0;
	cb->reserved = 0;
	cb->tz_min = UDI_X_RTC_TZ_NONE;
	cb->sampled.sec = cb->sampled.nsec = 0;
	if (rd->child != C_BOUND) {
		udi_x_rtc_time_ack(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	switch (cb->op) {
	case UDI_X_RTC_GET_TIME:
		break;
	case UDI_X_RTC_SET_TIME:
		if (!time_valid(rd->hw->base_year, &cb->time)) {
			udi_x_rtc_time_ack(cb, UDI_STAT_INVALID_STATE);
			return;
		}
		break;
	default:		/* no alarm (see the top of this file) */
		udi_x_rtc_time_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (rd->q_len == SR_QUEUE) {
		udi_x_rtc_time_ack(cb, UDI_STAT_BUSY);
		return;
	}
	rd->q[(rd->q_head + rd->q_len) % SR_QUEUE] = cb;
	rd->q_len++;
	eng_kick(rd);
}

static void
sr_x_event_res(udi_x_rtc_event_cb_t *cb)
{
	/* never sent an event_ind; nothing to take back */
	(void)cb;
}

/* ---- parent (platform bus) ----------------------------------------------- */

static void
bind_fail(sr_rdata_t *rd, udi_status_t st)
{
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), st);
	rd->active_cb = NULL;
}

static void bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
sr_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	sr_rdata_t *rd = UDI_GCB(cb)->context;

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
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	sr_rdata_t *rd = gcb->context;

	rd->mem = mem;
	rd->init_i = 0;
	udi_cb_alloc(bind_gcb_got, gcb, SR_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	sr_rdata_t *rd = gcb->context;

	rd->pio = h;
	udi_mem_alloc(bind_mem_got, gcb, SR_MEMSIZE, UDI_MEM_MOVABLE);
}

static void
bind_compat_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	sr_rdata_t *rd = gcb->context;
	const sr_layout_t *hw = sr_layouts;

	while (hw->compatible != NULL &&
	       (type != UDI_ATTR_STRING || len == 0 ||
		udi_strcmp(rd->compatible, hw->compatible) != 0))
		hw++;
	rd->hw = hw;
	/* both lists have the same length */
	udi_pio_map(bind_pio_got, gcb, SR_REGSET, 0, SR_MAPLEN, hw->list,
		    NELEM(sr_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
sr_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		udi_ubit8_t endianness, udi_status_t st)
{
	sr_rdata_t *rd = UDI_GCB(cb)->context;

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
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sr_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->init_i++ == 0) {
		rd->io_gcb = new_cb;
		udi_cb_alloc(bind_gcb_got, gcb, SR_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	rd->delay_gcb = new_cb;
	rd->eng = E_PROBE;
	run(rd, L_LOSC);
}

static void
sr_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	sr_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind_mgmt;

	rd->unbind_mgmt = NULL;
	udi_cb_free(UDI_GCB(cb));
	if (m != NULL)
		udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
sr_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));	/* never attached: no interrupts */
}

static void
sr_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- management -------------------------------------------------------------- */

/* UDI_DMGMT_UNBIND: once the engine is idle and the child gone, free
 * what we allocated and unbind from the bus */
static void
teardown_try(sr_rdata_t *rd)
{
	if (rd->unbind_mgmt == NULL || rd->eng != E_IDLE || rd->delaying ||
	    rd->child != C_NONE || rd->bind_cb == NULL)
		return;
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->delay_gcb != NULL)
		udi_cb_free(rd->delay_gcb);
	rd->io_gcb = rd->delay_gcb = NULL;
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
sr_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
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

static void
attrstr(udi_instance_attr_list_t *a, const char *name, const char *s)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, s);
	a->attr_length = (udi_ubit8_t)(udi_strlen(s) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
sr_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	sr_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (rd->enum_pos == 0 && rd->bound) {
			rd->enum_pos = 1;
			attr32(a++, "rtc_losc_external",
			       (rd->losc & LOSC_EXT_SEL) != 0);
			attrstr(a++, "identifier", rd->hw->identifier);
			attrstr(a++, "address_locator", "0");
			cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
			cb->child_ID = 0;
			udi_enumerate_ack(cb, UDI_ENUMERATE_OK, SR_OPS_RTC);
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
sr_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	sr_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->unbind_mgmt != NULL ||
	    rd->bind_cb == NULL || !rd->bound) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->unbind_mgmt = cb;
	teardown_try(rd);
}

static void
sr_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------ */

static udi_mgmt_ops_t sr_mgmt_ops = {
	sr_usage_ind,
	sr_enumerate_req,
	sr_devmgmt_req,
	sr_final_cleanup_req
};

static udi_bus_device_ops_t sr_bus_ops = {
	sr_bus_channel_event_ind,
	sr_bus_bind_ack,
	sr_bus_unbind_ack,
	sr_intr_attach_ack,
	sr_intr_detach_ack
};

static udi_x_rtc_provider_ops_t sr_x_ops = {
	sr_x_channel_event_ind,
	sr_x_bind_req,
	sr_x_unbind_req,
	sr_x_time_req,
	sr_x_event_res
};

static udi_ubit8_t sr_flags[8] = { 0 };

static udi_primary_init_t sr_primary_init = {
	&sr_mgmt_ops,
	sr_flags,
	0,			/* mgmt scratch */
	3,			/* enumeration attr list length */
	sizeof (sr_rdata_t),
	0,
	0
};

static udi_ops_init_t sr_ops_init_list[] = {
	{ SR_OPS_BUS, SR_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&sr_bus_ops, sr_flags },
	{ SR_OPS_RTC, SR_META_RTC, UDI_X_RTC_PROVIDER_OPS_NUM,
	  sizeof (sr_chan_t), (udi_ops_vector_t *)&sr_x_ops, sr_flags },
	{ 0 }
};

static udi_cb_init_t sr_cb_init_list[] = {
	{ SR_CB_GCB, 0, 0, 0, 0, NULL },	/* generic cb (timers, PIO) */
	{ 0 }
};

udi_init_t udi_init_info = {
	&sr_primary_init,
	NULL,
	sr_ops_init_list,
	sr_cb_init_list,
	NULL,
	NULL
};
