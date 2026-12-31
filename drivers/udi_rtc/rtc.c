/*
 * drivers/udi_rtc/rtc.c -- UDI driver for the PC real-time clock
 * (Motorola MC146818A and the compatible RTC in every PC chipset, e.g.
 * the ICH7's): a udi_x_rtc provider (meta/rtc/udi_x_rtc.h).
 *
 * Parent: the bus bridge (udi_bridge), PIO only.  The device has no PCI
 *         function: it binds by the fake identity the reference bridges
 *         give the PC CMOS (0x434d:0x4f44, as driver/udi_cmos does),
 *         and its register set UDI_PCI_BAR_1 is the index/data port pair
 *         0x70/0x71.  How an OS maps that is the OS's business.
 * Child:  one, through udi_x_rtc.
 *
 * Written from the MC146818A datasheet (Motorola): the register map
 * (time, alarm, registers A-D), the update cycle and the UIP bit (UIP
 * rises 244 us before an update; while it is clear the time registers
 * may be read), the SET bit procedure for writing the time, the DM
 * (binary/BCD) and 24/12 bits and the 12-hour PM bit, the alarm "don't
 * care" codes (top two bits set), the AF flag (set on a match whether or
 * not AIE is), register C read-to-clear and VRT in register D.  No code
 * was taken from any other driver.
 *
 * The century, day-alarm and month-alarm registers are where the ACPI
 * FADT says (CENTURY, DAY_ALRM, MON_ALRM), never guessed: the bus or
 * ACPI layer passes them as the instance attributes rtc_century_index,
 * rtc_day_alarm_index and rtc_month_alarm_index (ubit32, 0 = none), and
 * an env without ACPI may set rtc_century_index=0x32 (the IBM PC/AT
 * convention) explicitly.  Without them the driver has no century
 * register: it maps the 2-digit year into 1970..2069 and never writes
 * CMOS 0x32, which on a machine whose FADT says "no century" (the
 * EeePC 901) is a firmware byte.  The build-time defaults
 * RTC_CENTURY_INDEX, RTC_DAY_ALARM_INDEX and RTC_MONTH_ALARM_INDEX (0)
 * apply when the attribute is absent.
 *
 * Reading: wait for UIP clear, read every time byte, then do the same
 * again; the two snapshots must agree (the second read guards against
 * a read that crossed into an update, e.g. when the host was preempted
 * inside the 244 us window).  The format (BCD or binary, 12 or 24 hour)
 * is the one register B says; the driver never changes it, as the
 * firmware and other systems on the machine expect theirs.
 *
 * The alarm is one-shot and absolute (udi_x_rtc 0.91): the chip's alarm
 * bytes (and the day/month alarm registers when the FADT has them) are
 * set to the target, AF is polled from register C every RTC_POLL_MS
 * while it is armed, and on AF the driver reads the clock and fires only
 * once the full date has been reached (a daily match on an earlier day
 * is ignored).  AIE stays clear, so the driver never raises IRQ 8 and
 * needs no interrupt attachment (the original host has none for legacy
 * devices); the alarm therefore cannot wake the machine, and SET_WAKE
 * answers NOT_SUPPORTED (CAP_ALARM_WAKE clear).
 *
 * Power: SUSPEND lets the PIO access in flight finish, stops the poll
 * and holds requests; RESUME re-reads register B (firmware may have
 * changed the format) and the time, fires an armed alarm whose target
 * passed while suspended, else re-writes its bytes, before any held
 * request runs.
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

#define RTC_META_BUS		1	/* udi_bridge: parent */
#define RTC_META_RTC		2	/* udi_x_rtc: child (we provide) */

#define RTC_OPS_BUS		1
#define RTC_OPS_RTC		2

#define RTC_CB_GCB		1
#define RTC_CB_EVENT		2

#define RTC_REGSET		UDI_PCI_BAR_1	/* ports 0x70/0x71 */
#define RTC_QUEUE		8	/* time requests waiting */
#define RTC_RETRIES		20	/* UIP timeouts / torn reads */
#define RTC_RETRY_MS		1
#define RTC_POLL_MS		250	/* AF poll while an alarm is armed */
#define RTC_MEMSIZE		32

/* registers */
#define R_SEC		0x00
#define R_SEC_ALM	0x01
#define R_MIN		0x02
#define R_MIN_ALM	0x03
#define R_HOUR		0x04
#define R_HOUR_ALM	0x05
#define R_WDAY		0x06
#define R_DAY		0x07
#define R_MONTH		0x08
#define R_YEAR		0x09
#define R_A		0x0A
#define R_B		0x0B
#define R_C		0x0C
#define R_D		0x0D
#ifndef RTC_CENTURY_INDEX
#define RTC_CENTURY_INDEX	0	/* FADT CENTURY: none */
#endif
#ifndef RTC_DAY_ALARM_INDEX
#define RTC_DAY_ALARM_INDEX	0	/* FADT DAY_ALRM: none */
#endif
#ifndef RTC_MONTH_ALARM_INDEX
#define RTC_MONTH_ALARM_INDEX	0	/* FADT MON_ALRM: none */
#endif

#define A_UIP		0x80
#define B_SET		0x80
#define B_AIE		0x20
#define B_DM		0x04	/* 1 = binary */
#define B_24H		0x02	/* 1 = 24 hour */
#define C_AF		0x20
#define D_VRT		0x80
#define HOUR_PM		0x80
#define DONT_CARE	0xC0	/* alarm byte: top two bits set */

/* snapshot layout in the trans memory (each read: S_N bytes) */
#define S_SEC		0
#define S_MIN		1
#define S_HOUR		2
#define S_WDAY		3
#define S_DAY		4
#define S_MONTH		5
#define S_YEAR		6
#define S_CENT		7
#define S_B		8
#define S_D		9
#define S_N		10
#define S_COPY2		16	/* second snapshot */
/* CMOS indexes of the optional registers (0 = none), set at bind */
#define S_CIDX		26	/* century */
#define S_DIDX		27	/* day-of-month alarm */
#define S_MIDX		28	/* month alarm */
/* time write (label 2): S_SEC..S_CENT from mem, S_B = B (SET clear) */
/* alarm write (label 4): S_SEC, S_MIN, S_HOUR, S_DAY, S_MONTH */

/* trans results */
#define TR_OK		0
#define TR_UIP_TIMEOUT	1

/* ---- PIO -------------------------------------------------------------- */

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define MINUS(n)	((udi_ubit16_t)(0x10000L - (n)))
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B1, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* port 0 = index, port 1 = data */
#define SELECT(idx)	IMM(R0, (idx)), { UDI_PIO_OUT + UDI_PIO_DIRECT + R0, B1, 0 }
/* mem[off] = CMOS[idx] */
#define RD(idx, off)	SELECT(idx), \
			{ UDI_PIO_IN + UDI_PIO_DIRECT + R1, B1, 1 }, \
			IMM(R6, (off)), \
			{ UDI_PIO_STORE + UDI_PIO_MEM + R6, B1, R1 }
/* CMOS[idx] = mem[off] */
#define WR(idx, off)	IMM(R6, (off)), \
			{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, B1, R1 }, \
			SELECT(idx), \
			{ UDI_PIO_OUT + UDI_PIO_DIRECT + R1, B1, 1 }
/* mem[off] = CMOS[mem[ioff]], skipped when mem[ioff] is 0 (no such
 * register); labels l and l + 1 */
#define RDX(ioff, off, l) IMM(R6, (ioff)), \
			{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, B1, R0 }, \
			SKIPZ(R0), BR(l), BR((l) + 1), \
			LABEL(l), \
			{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, B1, 0 }, \
			{ UDI_PIO_IN + UDI_PIO_DIRECT + R1, B1, 1 }, \
			IMM(R6, (off)), \
			{ UDI_PIO_STORE + UDI_PIO_MEM + R6, B1, R1 }, \
			LABEL((l) + 1)
/* CMOS[mem[ioff]] = mem[off], skipped when mem[ioff] is 0 */
#define WRX(ioff, off, l) IMM(R6, (ioff)), \
			{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, B1, R0 }, \
			SKIPZ(R0), BR(l), BR((l) + 1), \
			LABEL(l), \
			IMM(R6, (off)), \
			{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, B1, R1 }, \
			{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, B1, 0 }, \
			{ UDI_PIO_OUT + UDI_PIO_DIRECT + R1, B1, 1 }, \
			LABEL((l) + 1)
/*
 * Wait for UIP clear; on timeout end the trans with TR_UIP_TIMEOUT.
 * UIP stays up 244 us + the update (1984 us at 32.768 kHz): with ISA
 * cycles of ~1 us and two per loop, 4000 loops cover it.
 */
#define UIP_WAIT(l, lt)	IMM(R5, 4000), \
			LABEL(l), \
			SELECT(R_A), \
			{ UDI_PIO_IN + UDI_PIO_DIRECT + R1, B1, 1 }, \
			{ UDI_PIO_AND_IMM + R1, B1, A_UIP }, \
			SKIPZ(R1), BR(lt), \
			BR((l) + 1), \
			LABEL(lt), \
			{ UDI_PIO_ADD_IMM + R5, B2, MINUS(1) }, \
			SKIPZ(R5), BR(l), \
			ENDI(TR_UIP_TIMEOUT), \
			LABEL((l) + 1)
#define SNAP(base, l)	RD(R_SEC, (base) + S_SEC), \
			RD(R_MIN, (base) + S_MIN), \
			RD(R_HOUR, (base) + S_HOUR), \
			RD(R_WDAY, (base) + S_WDAY), \
			RD(R_DAY, (base) + S_DAY), \
			RD(R_MONTH, (base) + S_MONTH), \
			RD(R_YEAR, (base) + S_YEAR), \
			RDX(S_CIDX, (base) + S_CENT, l), \
			RD(R_B, (base) + S_B), \
			RD(R_D, (base) + S_D)

/*
 * Labels 1..7 are entry points, 10 and up internal.
 *   1  read: two snapshots, each after UIP clear
 *   2  write the time: B|SET, the bytes, B (SET clear as given)
 *   4  write the alarm bytes, then read C (clears a stale AF)
 *   5  read C; ends with its value
 */
static udi_pio_trans_t rtc_list[] = {
	LABEL(1),
	UIP_WAIT(10, 12),
	SNAP(0, 14),
	UIP_WAIT(20, 22),
	SNAP(S_COPY2, 24),
	ENDI(TR_OK),

	LABEL(2),
	IMM(R6, S_B), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B1, R1 },
	{ UDI_PIO_OR_IMM + R1, B1, B_SET },
	SELECT(R_B), { UDI_PIO_OUT + UDI_PIO_DIRECT + R1, B1, 1 },
	WR(R_SEC, S_SEC), WR(R_MIN, S_MIN), WR(R_HOUR, S_HOUR),
	WR(R_WDAY, S_WDAY), WR(R_DAY, S_DAY), WR(R_MONTH, S_MONTH),
	WR(R_YEAR, S_YEAR), WRX(S_CIDX, S_CENT, 30),
	WR(R_B, S_B),
	ENDI(TR_OK),

	LABEL(4),
	WR(R_SEC_ALM, S_SEC), WR(R_MIN_ALM, S_MIN), WR(R_HOUR_ALM, S_HOUR),
	WRX(S_DIDX, S_DAY, 40), WRX(S_MIDX, S_MONTH, 42),
	SELECT(R_C), { UDI_PIO_IN + UDI_PIO_DIRECT + R1, B1, 1 },
	ENDI(TR_OK),

	LABEL(5),
	SELECT(R_C), { UDI_PIO_IN + UDI_PIO_DIRECT + R1, B1, 1 },
	{ UDI_PIO_END, B2, R1 }
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

#define L_READ		1
#define L_WRITE		2
#define L_ALM_WRITE	4
#define L_POLL		5

/* ---- state -------------------------------------------------------------- */

struct rtc_rdata;

/* child-bind channel context: starts like udi_child_chan_context_t */
typedef struct {
	struct rtc_rdata *rd;
	udi_ubit32_t	child_ID;
} rtc_chan_t;

enum { C_NONE, C_BOUND, C_UNBINDING };

/* what the engine is doing */
enum {
	E_IDLE,
	E_PROBE,	/* bind: one read, to learn the format and century */
	E_REQ,		/* a time request (cur) */
	E_POLL,		/* AF poll */
	E_RESYNC	/* after RESUME: re-read B, re-write the alarm */
};

typedef struct rtc_rdata {
	udi_init_context_t init_context;

	/* parent */
	udi_cb_t	*active_cb;	/* channel event (BOUND) */
	udi_bus_bind_cb_t *bind_cb;
	udi_pio_handle_t pio;
	udi_ubit8_t	*mem;		/* trans memory */
	udi_cb_t	*io_gcb;	/* udi_pio_trans */
	udi_cb_t	*delay_gcb;	/* one-shot retry timer */
	udi_cb_t	*poll_gcb;	/* repeating AF poll timer */
	int		init_i;
	udi_boolean_t	bound;		/* parent bind complete */
	udi_ubit8_t	attr[4];	/* udi_instance_attr_get buffer */

	/* hardware */
	udi_ubit8_t	reg_b;		/* last read */
	udi_ubit8_t	cidx, didx, midx;	/* FADT CMOS indexes, 0 none */
	udi_boolean_t	have_century;
	udi_boolean_t	alarm_on;
	udi_x_rtc_time_t alarm_t;	/* the armed one-shot target */
	udi_boolean_t	poll_running;
	udi_boolean_t	poll_due;	/* a tick came while busy */

	/* power */
	udi_boolean_t	suspended;
	udi_boolean_t	resync_due;	/* RESUME came: E_RESYNC first */
	udi_mgmt_cb_t	*suspend_mgmt;	/* acked once the engine is idle */

	/* engine */
	int		eng;		/* E_* */
	int		step;		/* within a request */
	int		tries;
	udi_boolean_t	delaying;
	udi_x_rtc_time_cb_t *cur;
	udi_x_rtc_time_cb_t *q[RTC_QUEUE];
	int		q_head, q_len;

	/* child */
	int		child;		/* C_* */
	udi_x_rtc_bind_cb_t *child_unbind;
	udi_x_rtc_event_cb_t *ev_cb;
	udi_boolean_t	ev_out;		/* ev_cb is with the client */
	udi_boolean_t	fired;		/* alarm fired, event not yet sent */
	udi_x_rtc_time_t fired_t;	/* ... the time it was seen */
	udi_boolean_t	fired_valid;
	udi_boolean_t	alarm_pending;	/* read the time after AF */

	/* management */
	udi_mgmt_cb_t	*unbind_mgmt;
	int		enum_pos;
} rtc_rdata_t;

static void eng_kick(rtc_rdata_t *rd);
static void poll_start(rtc_rdata_t *rd);
static void poll_stop(rtc_rdata_t *rd);
static void poll_tick(void *context, udi_ubit32_t nmissed);
static void trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		       udi_ubit16_t result);
static void child_unbind_try(rtc_rdata_t *rd);
static void teardown_try(rtc_rdata_t *rd);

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

/* ---- format --------------------------------------------------------------- */

/* decode a time byte; -1 if not valid in the format */
static int
dec(rtc_rdata_t *rd, udi_ubit8_t v)
{
	if (rd->reg_b & B_DM)
		return v;
	if ((v & 0x0F) > 9 || (v >> 4) > 9)
		return -1;
	return (v >> 4) * 10 + (v & 0x0F);
}

static udi_ubit8_t
enc(rtc_rdata_t *rd, int v)
{
	if (rd->reg_b & B_DM)
		return (udi_ubit8_t)v;
	return (udi_ubit8_t)(((v / 10) << 4) | (v % 10));
}

/* hour byte -> 0..23, -1 if invalid */
static int
dec_hour(rtc_rdata_t *rd, udi_ubit8_t v)
{
	int h;

	if (rd->reg_b & B_24H)
		return dec(rd, v);
	h = dec(rd, (udi_ubit8_t)(v & ~HOUR_PM));
	if (h < 1 || h > 12)
		return -1;
	if (h == 12)
		h = 0;
	return (v & HOUR_PM) ? h + 12 : h;
}

static udi_ubit8_t
enc_hour(rtc_rdata_t *rd, int h)
{
	int h12;

	if (rd->reg_b & B_24H)
		return enc(rd, h);
	h12 = h % 12;
	if (h12 == 0)
		h12 = 12;
	return (udi_ubit8_t)(enc(rd, h12) | (h >= 12 ? HOUR_PM : 0));
}

/* the century from its CMOS byte (BCD by convention, or as DM says) */
static int
dec_century(rtc_rdata_t *rd, udi_ubit8_t v)
{
	int c = dec(rd, v);

	if (c != 19 && c != 20 && (v == 0x19 || v == 0x20))
		c = (v >> 4) * 10 + (v & 0x0F);
	return (c == 19 || c == 20) ? c : -1;
}

static int
min_year(rtc_rdata_t *rd)
{
	return rd->have_century ? 1900 : 1970;
}

static int
max_year(rtc_rdata_t *rd)
{
	return rd->have_century ? 2099 : 2069;
}

/* days since 1970-01-01 (proleptic Gregorian) */
static long
days_of(int y, int m, int d)
{
	long era, yoe, doy, doe;

	y -= m <= 2;
	era = y / 400;			/* y >= 1900 here */
	yoe = y - era * 400;
	doy = (153L * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
	doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
	return era * 146097L + doe - 719468L;
}

/* seconds from a to b (b - a) */
static long
secs_between(const udi_x_rtc_time_t *a, const udi_x_rtc_time_t *b)
{
	long d = days_of(b->year, b->month, b->day) -
		 days_of(a->year, a->month, a->day);

	return d * 86400L + (b->hour - a->hour) * 3600L +
	       (b->min - a->min) * 60L + (b->sec - a->sec);
}

/*
 * How far ahead the chip can hold an alarm: hour/min/sec match daily;
 * a day-of-month register makes it unique for 28 days, a month register
 * as well for a year (365 days: a leap day target is still unique).
 */
static udi_ubit32_t
alarm_max_ahead(rtc_rdata_t *rd)
{
	if (rd->didx == 0)
		return 86400UL;
	if (rd->midx == 0)
		return 28UL * 86400UL;
	return 365UL * 86400UL;
}

/* snapshot at mem[base] -> t; FALSE if a field is invalid */
static udi_boolean_t
snap_decode(rtc_rdata_t *rd, const udi_ubit8_t *s, udi_x_rtc_time_t *t)
{
	int sec, min, hour, day, mon, yy, c, y;

	rd->reg_b = s[S_B];
	sec = dec(rd, s[S_SEC]);
	min = dec(rd, s[S_MIN]);
	hour = dec_hour(rd, s[S_HOUR]);
	day = dec(rd, s[S_DAY]);
	mon = dec(rd, s[S_MONTH]);
	yy = dec(rd, s[S_YEAR]);
	c = rd->have_century ? dec_century(rd, s[S_CENT]) : -1;
	if (sec < 0 || sec > 59 || min < 0 || min > 59 || hour < 0 ||
	    hour > 23 || mon < 1 || mon > 12 || yy < 0 || yy > 99)
		return FALSE;
	if (c > 0)
		y = c * 100 + yy;
	else
		y = yy < 70 ? 2000 + yy : 1900 + yy;
	if (day < 1 || day > days_in(y, mon))
		return FALSE;
	t->year = (udi_ubit16_t)y;
	t->month = (udi_ubit8_t)mon;
	t->day = (udi_ubit8_t)day;
	t->hour = (udi_ubit8_t)hour;
	t->min = (udi_ubit8_t)min;
	t->sec = (udi_ubit8_t)sec;
	t->wday = (udi_ubit8_t)weekday(y, mon, day);
	t->msec = 0;
	return TRUE;
}

static void
put_time(rtc_rdata_t *rd, const udi_x_rtc_time_t *t)
{
	udi_ubit8_t *m = rd->mem;

	m[S_SEC] = enc(rd, t->sec);
	m[S_MIN] = enc(rd, t->min);
	m[S_HOUR] = enc_hour(rd, t->hour);
	/* the chip counts 1..7 from Sunday */
	m[S_WDAY] = (udi_ubit8_t)(weekday(t->year, t->month, t->day) + 1);
	m[S_DAY] = enc(rd, t->day);
	m[S_MONTH] = enc(rd, t->month);
	m[S_YEAR] = enc(rd, t->year % 100);
	/* the century byte is BCD by the IBM convention */
	m[S_CENT] = rd->have_century ?
		(udi_ubit8_t)(((t->year / 1000) << 4) | ((t->year / 100) % 10)) :
		m[S_CENT];
	m[S_B] = (udi_ubit8_t)(rd->reg_b & ~B_SET);
}

static udi_boolean_t
time_valid(rtc_rdata_t *rd, const udi_x_rtc_time_t *t)
{
	return t->year >= min_year(rd) && t->year <= max_year(rd) &&
	       t->month >= 1 && t->month <= 12 && t->day >= 1 &&
	       t->day <= days_in(t->year, t->month) && t->hour <= 23 &&
	       t->min <= 59 && t->sec <= 59 &&
	       (t->wday <= 6 || t->wday == UDI_X_RTC_ANY);
}

/* ---- the engine: one trans at a time on io_gcb ---------------------------- */

static void
run(rtc_rdata_t *rd, udi_index_t label)
{
	udi_pio_trans(trans_done, rd->io_gcb, rd->pio, label, NULL, rd->mem);
}

static void
delay_done(udi_cb_t *gcb)
{
	rtc_rdata_t *rd = gcb->context;

	rd->delaying = FALSE;
	switch (rd->eng) {
	case E_PROBE:
	case E_REQ:
	case E_RESYNC:
		run(rd, L_READ);
		break;
	case E_POLL:
		/* the time read after AF (a plain AF poll never retries) */
		run(rd, rd->alarm_pending ? L_READ : L_POLL);
		break;
	default:
		eng_kick(rd);
		break;
	}
}

/* retry a read after RTC_RETRY_MS; FALSE when out of tries */
static udi_boolean_t
retry(rtc_rdata_t *rd)
{
	udi_time_t t;

	if (++rd->tries > RTC_RETRIES)
		return FALSE;
	t.seconds = 0;
	t.nanoseconds = RTC_RETRY_MS * 1000000UL;
	rd->delaying = TRUE;
	udi_timer_start(delay_done, rd->delay_gcb, t);
	return TRUE;
}

static void
req_done(rtc_rdata_t *rd, udi_status_t st)
{
	udi_x_rtc_time_cb_t *cb = rd->cur;

	rd->cur = NULL;
	rd->eng = E_IDLE;
	udi_x_rtc_time_ack(cb, st);
	eng_kick(rd);
}

/* send the fired alarm's event if the cb is home */
static void
event_flush(rtc_rdata_t *rd)
{
	udi_x_rtc_event_cb_t *e = rd->ev_cb;

	if (!rd->fired || rd->child != C_BOUND || e == NULL || rd->ev_out)
		return;
	rd->fired = FALSE;
	e->kind = UDI_X_RTC_EV_ALARM;
	e->flags = rd->fired_valid ? 0 : UDI_X_RTC_F_INVALID;
	e->reserved = 0;
	e->time = rd->fired_t;
	e->reserved2 = 0;
	e->when.sec = e->when.nsec = 0;	/* no env clock yet */
	rd->ev_out = TRUE;
	udi_x_rtc_event_ind(e);
}

/*
 * A read finished (label 1): both snapshots taken.  Returns TRUE with
 * *t filled when they agree and decode.
 */
static udi_boolean_t
read_result(rtc_rdata_t *rd, udi_x_rtc_time_t *t, udi_boolean_t *valid)
{
	const udi_ubit8_t *a = rd->mem, *b = rd->mem + S_COPY2;
	int i;

	for (i = 0; i < S_N; i++)
		if (a[i] != b[i])
			return FALSE;	/* crossed an update: read again */
	if (!snap_decode(rd, a, t))
		return FALSE;
	*valid = (a[S_D] & D_VRT) != 0;
	return TRUE;
}

/* the armed target into the alarm bytes (mem) for label 4 */
static void
put_alarm(rtc_rdata_t *rd)
{
	udi_ubit8_t *m = rd->mem;

	m[S_SEC] = enc(rd, rd->alarm_t.sec);
	m[S_MIN] = enc(rd, rd->alarm_t.min);
	m[S_HOUR] = enc_hour(rd, rd->alarm_t.hour);
	m[S_DAY] = enc(rd, rd->alarm_t.day);
	m[S_MONTH] = enc(rd, rd->alarm_t.month);
}

static void
time_ack_fill(udi_x_rtc_time_cb_t *cb)
{
	cb->reserved = 0;
	cb->tz_min = UDI_X_RTC_TZ_NONE;
	cb->sampled.sec = cb->sampled.nsec = 0;	/* no env clock yet */
}

static void
req_step(rtc_rdata_t *rd, udi_ubit16_t result)
{
	udi_x_rtc_time_cb_t *cb = rd->cur;
	udi_x_rtc_time_t t;
	udi_boolean_t ok, valid = TRUE;
	long ahead;

	switch (cb->op) {
	case UDI_X_RTC_GET_TIME:
		ok = result == TR_OK && read_result(rd, &t, &valid);
		if (!ok) {
			if (!retry(rd))
				req_done(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		cb->time = t;
		cb->flags = valid ? 0 : UDI_X_RTC_F_INVALID;
		req_done(rd, UDI_OK);
		return;
	case UDI_X_RTC_SET_TIME:
		if (rd->step == 0) {
			/* the read gives register B now: encode in the
			   format the chip has now (validated in time_req) */
			if (result != TR_OK) {
				if (!retry(rd))
					req_done(rd, UDI_STAT_HW_PROBLEM);
				return;
			}
			rd->reg_b = rd->mem[S_B];
			rd->step = 1;
			put_time(rd, &cb->time);
			run(rd, L_WRITE);
			return;
		}
		cb->time.wday = (udi_ubit8_t)weekday(cb->time.year,
			cb->time.month, cb->time.day);
		req_done(rd, UDI_OK);
		return;
	case UDI_X_RTC_SET_ALARM:
		if (rd->step == 0) {
			/* now, to check the target is ahead and in reach */
			ok = result == TR_OK && read_result(rd, &t, &valid);
			if (!ok) {
				if (!retry(rd))
					req_done(rd, UDI_STAT_HW_PROBLEM);
				return;
			}
			ahead = secs_between(&t, &cb->time);
			if (ahead <= 0 ||
			    (udi_ubit32_t)ahead > alarm_max_ahead(rd)) {
				req_done(rd, UDI_STAT_INVALID_STATE);
				return;
			}
			rd->step = 1;
			rd->alarm_t = cb->time;
			rd->alarm_t.wday = (udi_ubit8_t)weekday(cb->time.year,
				cb->time.month, cb->time.day);
			rd->alarm_t.msec = 0;
			put_alarm(rd);
			run(rd, L_ALM_WRITE);
			return;
		}
		if (result != TR_OK) {
			/* the alarm bytes may be half written (a PIO
			   error): not armed */
			req_done(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		rd->alarm_on = TRUE;
		rd->fired = FALSE;
		poll_start(rd);
		req_done(rd, UDI_OK);
		return;
	default:
		req_done(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
}

static void
poll_start(rtc_rdata_t *rd)
{
	udi_time_t t;

	if (rd->poll_running || rd->suspended)
		return;
	t.seconds = 0;
	t.nanoseconds = RTC_POLL_MS * 1000000UL;
	rd->poll_running = TRUE;
	udi_timer_start_repeating(poll_tick, rd->poll_gcb, t);
}

static void
poll_stop(rtc_rdata_t *rd)
{
	if (!rd->poll_running)
		return;
	rd->poll_running = FALSE;
	udi_timer_cancel(rd->poll_gcb);
}

static void
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	   udi_ubit16_t result)
{
	rtc_rdata_t *rd = gcb->context;
	udi_x_rtc_time_t t;
	udi_boolean_t valid = TRUE;

	(void)buf;
	if (st != UDI_OK)
		result = TR_UIP_TIMEOUT;
	switch (rd->eng) {
	case E_PROBE:
		if (result != TR_OK || !read_result(rd, &t, &valid)) {
			/* give up on the time being valid: the client
			   still gets a clock it can set */
			if (retry(rd))
				return;
			rd->reg_b = rd->mem[S_B];
			valid = FALSE;
		}
		udi_debug_printf("rtc: %s, %s hour, century register %s, "
				 "day/month alarm 0x%x/0x%x, %s\n",
				 (rd->reg_b & B_DM) ? "binary" : "BCD",
				 (rd->reg_b & B_24H) ? "24" : "12",
				 rd->have_century ? "used" : "none",
				 rd->didx, rd->midx,
				 valid ? "time valid" : "time NOT valid");
		rd->eng = E_IDLE;
		udi_channel_event_complete(UDI_MCB(rd->active_cb,
					   udi_channel_event_cb_t), UDI_OK);
		rd->active_cb = NULL;
		rd->bound = TRUE;
		eng_kick(rd);
		return;
	case E_RESYNC:
		if (rd->step == 0) {
			/* register B as the firmware left it */
			if (result != TR_OK) {
				if (retry(rd))
					return;
			}
			rd->reg_b = rd->mem[S_B];
			/* an alarm due while suspended fires now: the
			   rewrite below would clear its AF (register C)
			   and it would match again only a day (or month,
			   year) later */
			if (rd->alarm_on && result == TR_OK &&
			    read_result(rd, &t, &valid) &&
			    secs_between(&rd->alarm_t, &t) >= 0) {
				rd->alarm_on = FALSE;
				rd->fired = TRUE;
				rd->fired_t = t;
				rd->fired_valid = valid;
				rd->eng = E_IDLE;
				event_flush(rd);
				eng_kick(rd);
				return;
			}
			if (rd->alarm_on) {
				rd->step = 1;
				put_alarm(rd);
				run(rd, L_ALM_WRITE);
				return;
			}
		}
		rd->eng = E_IDLE;
		if (rd->alarm_on)
			poll_start(rd);
		eng_kick(rd);
		return;
	case E_REQ:
		req_step(rd, result);
		return;
	case E_POLL:
		if (rd->alarm_pending) {
			/* AF was set: the time decides whether this is the
			   target day or a daily match before it */
			if (result != TR_OK || !read_result(rd, &t, &valid)) {
				if (retry(rd))
					return;
				rd->alarm_pending = FALSE;
				rd->eng = E_IDLE;
				eng_kick(rd);
				return;
			}
			rd->alarm_pending = FALSE;
			rd->eng = E_IDLE;
			if (rd->alarm_on && secs_between(&rd->alarm_t, &t) >= 0) {
				rd->alarm_on = FALSE;
				poll_stop(rd);
				rd->fired = TRUE;
				rd->fired_t = t;
				rd->fired_valid = valid;
				event_flush(rd);
			}
			eng_kick(rd);
			return;
		}
		if (rd->alarm_on && (result & C_AF)) {
			rd->alarm_pending = TRUE;
			rd->tries = 0;
			run(rd, L_READ);
			return;
		}
		rd->eng = E_IDLE;
		eng_kick(rd);
		return;
	default:
		eng_kick(rd);
		return;
	}
}

/* requests that need no hardware access, answered in queue order */
static udi_boolean_t
req_immediate(rtc_rdata_t *rd, udi_x_rtc_time_cb_t *cb)
{
	switch (cb->op) {
	case UDI_X_RTC_GET_ALARM:
		cb->flags = (udi_ubit8_t)((rd->alarm_on ?
			UDI_X_RTC_F_ALARM_ON : 0) |
			(rd->fired ? UDI_X_RTC_F_ALARM_PENDING : 0));
		if (rd->alarm_on)
			cb->time = rd->alarm_t;
		else
			udi_memset(&cb->time, 0, sizeof cb->time);
		req_done(rd, UDI_OK);
		return TRUE;
	case UDI_X_RTC_ALARM_OFF:
		/* the alarm bytes stay; AF is no longer looked at */
		rd->alarm_on = FALSE;
		rd->fired = FALSE;
		poll_stop(rd);
		req_done(rd, UDI_OK);
		return TRUE;
	case UDI_X_RTC_GET_TIME:
	case UDI_X_RTC_SET_TIME:
	case UDI_X_RTC_SET_ALARM:
		return FALSE;
	default:	/* SET_WAKE, offsets: no capability */
		req_done(rd, UDI_STAT_NOT_SUPPORTED);
		return TRUE;
	}
}

/* start the next piece of work if the engine is free */
static void
eng_kick(rtc_rdata_t *rd)
{
	udi_x_rtc_time_cb_t *cb;

	if (rd->eng != E_IDLE || rd->delaying)
		return;
	if (rd->suspend_mgmt != NULL) {
		udi_mgmt_cb_t *m = rd->suspend_mgmt;

		rd->suspend_mgmt = NULL;
		udi_devmgmt_ack(m, 0, UDI_OK);
	}
	if (rd->suspended)
		return;
	if (rd->resync_due) {
		rd->resync_due = FALSE;
		rd->eng = E_RESYNC;
		rd->step = 0;
		rd->tries = 0;
		run(rd, L_READ);
		return;
	}
	if (rd->q_len > 0) {
		cb = rd->q[rd->q_head];
		rd->q_head = (rd->q_head + 1) % RTC_QUEUE;
		rd->q_len--;
		rd->cur = cb;
		rd->eng = E_REQ;
		rd->step = 0;
		rd->tries = 0;
		time_ack_fill(cb);
		if (req_immediate(rd, cb))
			return;
		run(rd, L_READ);
		return;
	}
	if (rd->poll_due && rd->alarm_on) {
		rd->poll_due = FALSE;
		rd->eng = E_POLL;
		run(rd, L_POLL);
		return;
	}
	rd->poll_due = FALSE;
	if (rd->child == C_UNBINDING)
		child_unbind_try(rd);
	if (rd->unbind_mgmt != NULL)
		teardown_try(rd);
}

static void
poll_tick(void *context, udi_ubit32_t nmissed)
{
	rtc_rdata_t *rd = context;

	(void)nmissed;
	rd->poll_due = TRUE;
	eng_kick(rd);
}

/* ---- udi_x_rtc provider ops (child channel) -------------------------------- */

static void
rtc_x_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
event_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rtc_chan_t *ch = gcb->context;
	rtc_rdata_t *rd = ch->rd;
	udi_x_rtc_bind_cb_t *b = UDI_MCB(gcb, udi_x_rtc_bind_cb_t);

	new_cb->context = ch;
	rd->ev_cb = UDI_MCB(new_cb, udi_x_rtc_event_cb_t);
	rd->ev_out = FALSE;
	rd->fired = FALSE;
	rd->child = C_BOUND;
	b->meta_version = UDI_X_RTC_VERSION;
	b->max_req = RTC_QUEUE;
	b->n_ind = 1;
	b->instance_flags = 0;
	b->caps = UDI_X_RTC_CAP_ALARM | UDI_X_RTC_CAP_ALARM_IRQ |
		UDI_X_RTC_CAP_WDAY |
		(rd->have_century ? UDI_X_RTC_CAP_CENTURY : 0);
	b->alarm_res = 1;
	b->min_year = (udi_ubit16_t)min_year(rd);
	b->max_year = (udi_ubit16_t)max_year(rd);
	b->resolution_ms = 1000;
	b->alarm_max_ahead = alarm_max_ahead(rd);
	/* the divider restarts when SET clears: the first update comes
	   half a second later, so write at the half second */
	b->set_phase_ns = 500000000UL;
	udi_x_rtc_bind_ack(b, UDI_OK);
}

static void
rtc_x_bind_req(udi_x_rtc_bind_cb_t *cb)
{
	rtc_chan_t *ch = UDI_GCB(cb)->context;
	rtc_rdata_t *rd = ch->rd;

	if (cb->meta_version != UDI_X_RTC_VERSION) {
		cb->meta_version = UDI_X_RTC_VERSION;
		udi_x_rtc_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (rd->child != C_NONE || !rd->bound || rd->unbind_mgmt != NULL) {
		udi_x_rtc_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_cb_alloc(event_cb_got, UDI_GCB(cb), RTC_CB_EVENT,
		     UDI_GCB(cb)->channel);
}

/* the client's unbind completes when no request is left and the event
 * cb is back */
static void
child_unbind_try(rtc_rdata_t *rd)
{
	udi_x_rtc_bind_cb_t *cb = rd->child_unbind;

	if (cb == NULL || rd->cur != NULL || rd->q_len > 0 || rd->ev_out)
		return;
	rd->child_unbind = NULL;
	if (rd->ev_cb != NULL) {
		udi_cb_free(UDI_GCB(rd->ev_cb));
		rd->ev_cb = NULL;
	}
	rd->fired = FALSE;
	/* a SET_ALARM that finished after the unbind began must not stay
	   armed for the next client */
	rd->alarm_on = FALSE;
	poll_stop(rd);
	rd->child = C_NONE;
	udi_x_rtc_unbind_ack(cb);
	if (rd->unbind_mgmt != NULL)
		teardown_try(rd);
}

/* complete every queued (not started) request with st */
static void
q_fail(rtc_rdata_t *rd, udi_status_t st)
{
	udi_x_rtc_time_cb_t *cb;

	while (rd->q_len > 0) {
		cb = rd->q[rd->q_head];
		rd->q_head = (rd->q_head + 1) % RTC_QUEUE;
		rd->q_len--;
		time_ack_fill(cb);
		udi_x_rtc_time_ack(cb, st);
	}
}

static void
rtc_x_unbind_req(udi_x_rtc_bind_cb_t *cb)
{
	rtc_chan_t *ch = UDI_GCB(cb)->context;
	rtc_rdata_t *rd = ch->rd;

	if (rd->child != C_BOUND) {
		udi_x_rtc_unbind_ack(cb);
		return;
	}
	rd->child = C_UNBINDING;
	rd->child_unbind = cb;
	rd->alarm_on = FALSE;
	poll_stop(rd);
	/* META_CATALOGUE.md 1.5: queued requests end TERMINATED; the one
	   on the hardware finishes */
	q_fail(rd, UDI_STAT_TERMINATED);
	child_unbind_try(rd);
}

static void
rtc_x_time_req(udi_x_rtc_time_cb_t *cb)
{
	rtc_chan_t *ch = UDI_GCB(cb)->context;
	rtc_rdata_t *rd = ch->rd;

	cb->flags = 0;
	if (rd->child != C_BOUND) {
		time_ack_fill(cb);
		udi_x_rtc_time_ack(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	switch (cb->op) {
	case UDI_X_RTC_SET_TIME:
		if (!time_valid(rd, &cb->time)) {
			time_ack_fill(cb);
			udi_x_rtc_time_ack(cb, UDI_STAT_INVALID_STATE);
			return;
		}
		break;
	case UDI_X_RTC_SET_ALARM:
		cb->time.wday = UDI_X_RTC_ANY;	/* ignored */
		if (!time_valid(rd, &cb->time)) {
			time_ack_fill(cb);
			udi_x_rtc_time_ack(cb, UDI_STAT_INVALID_STATE);
			return;
		}
		break;
	default:
		break;
	}
	if (rd->q_len == RTC_QUEUE) {
		time_ack_fill(cb);
		udi_x_rtc_time_ack(cb, UDI_STAT_BUSY);
		return;
	}
	rd->q[(rd->q_head + rd->q_len) % RTC_QUEUE] = cb;
	rd->q_len++;
	eng_kick(rd);
}

static void
rtc_x_event_res(udi_x_rtc_event_cb_t *cb)
{
	rtc_chan_t *ch = UDI_GCB(cb)->context;
	rtc_rdata_t *rd = ch->rd;

	rd->ev_out = FALSE;
	if (rd->child == C_UNBINDING) {
		child_unbind_try(rd);
		return;
	}
	event_flush(rd);
}

/* ---- parent (bridge) ------------------------------------------------------- */

static void
bind_fail(rtc_rdata_t *rd, udi_status_t st)
{
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), st);
	rd->active_cb = NULL;
}

static void bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type,
			  udi_size_t len);
static const char *const attr_names[3];

static void
rtc_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rtc_rdata_t *rd = UDI_GCB(cb)->context;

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
	rtc_rdata_t *rd = gcb->context;

	rd->mem = mem;
	rd->init_i = 0;
	udi_cb_alloc(bind_gcb_got, gcb, RTC_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rtc_rdata_t *rd = gcb->context;

	rd->pio = h;
	udi_mem_alloc(bind_mem_got, gcb, RTC_MEMSIZE, UDI_MEM_MOVABLE);
}

static void
rtc_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		 udi_ubit8_t endianness, udi_status_t st)
{
	rtc_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	udi_dma_constraints_free(constraints);
	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	udi_pio_map(bind_pio_got, UDI_GCB(cb), RTC_REGSET, 0, 2, rtc_list,
		    NELEM(rtc_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER,
		    0, 0);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rtc_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	switch (rd->init_i++) {
	case 0:
		rd->io_gcb = new_cb;
		break;
	case 1:
		rd->delay_gcb = new_cb;
		break;
	default:
		rd->poll_gcb = new_cb;
		rd->init_i = 0;
		udi_instance_attr_get(bind_attr_got, gcb, attr_names[0], 0,
				      rd->attr, sizeof rd->attr);
		return;
	}
	udi_cb_alloc(bind_gcb_got, gcb, RTC_CB_GCB, UDI_NULL_CHANNEL);
}

/* the FADT's CMOS indexes (ACPI 5.2.9: CENTURY, DAY_ALRM, MON_ALRM) */
static const char *const attr_names[3] = {
	"rtc_century_index", "rtc_day_alarm_index", "rtc_month_alarm_index"
};
static const udi_ubit8_t attr_dflt[3] = {
	RTC_CENTURY_INDEX, RTC_DAY_ALARM_INDEX, RTC_MONTH_ALARM_INDEX
};

/*
 * One index: an attribute (ubit32) if present, else the build default.
 * A usable index is a CMOS byte past the clock registers (0x0E..0x7F);
 * a day alarm may also be register D (0x0D: the ICH keeps the date
 * alarm in its low six bits, and the EeePC 901's FADT says 0x0D).
 */
static udi_ubit8_t
attr_index(rtc_rdata_t *rd, int i, udi_instance_attr_type_t type,
	   udi_size_t len)
{
	udi_ubit32_t v = attr_dflt[i];

	if (type == UDI_ATTR_UBIT32 && len == sizeof (udi_ubit32_t))
		v = UDI_ATTR32_GET(rd->attr);
	if (v > 0x7F || (v != 0 && v < (i == 1 ? R_D : R_D + 1)))
		v = 0;
	return (udi_ubit8_t)v;
}

static void
bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rtc_rdata_t *rd = gcb->context;
	int i = rd->init_i++;
	udi_ubit8_t v = attr_index(rd, i, type, len);

	if (i == 0)
		rd->cidx = v;
	else if (i == 1)
		rd->didx = v;
	else
		rd->midx = v;
	if (rd->init_i < 3) {
		udi_instance_attr_get(bind_attr_got, gcb, attr_names[rd->init_i],
				      0, rd->attr, sizeof rd->attr);
		return;
	}
	if (rd->didx == 0)
		rd->midx = 0;	/* a month alarm alone is no use */
	rd->mem[S_CIDX] = rd->cidx;
	rd->mem[S_DIDX] = rd->didx;
	rd->mem[S_MIDX] = rd->midx;
	rd->have_century = rd->cidx != 0;
	/* probe: learn the format */
	rd->eng = E_PROBE;
	rd->tries = 0;
	run(rd, L_READ);
}

static void
rtc_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rtc_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind_mgmt;

	rd->unbind_mgmt = NULL;
	if (m != NULL)
		udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
rtc_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));	/* never attached: no interrupts */
}

static void
rtc_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- management -------------------------------------------------------------- */

/* UDI_DMGMT_UNBIND: once the engine is idle and the child gone, free
 * what we allocated and unbind from the bridge */
static void
teardown_try(rtc_rdata_t *rd)
{
	if (rd->unbind_mgmt == NULL || rd->eng != E_IDLE || rd->delaying ||
	    rd->child != C_NONE || rd->bind_cb == NULL)
		return;
	poll_stop(rd);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->delay_gcb != NULL)
		udi_cb_free(rd->delay_gcb);
	if (rd->poll_gcb != NULL)
		udi_cb_free(rd->poll_gcb);
	rd->io_gcb = rd->delay_gcb = rd->poll_gcb = NULL;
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
rtc_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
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
rtc_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rtc_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (rd->enum_pos == 0 && rd->bound) {
			rd->enum_pos = 1;
			attr32(a++, "rtc_century", rd->have_century);
			attrstr(a++, "identifier", "mc146818");
			attrstr(a++, "address_locator", "0");
			cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
			cb->child_ID = 0;
			udi_enumerate_ack(cb, UDI_ENUMERATE_OK, RTC_OPS_RTC);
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
rtc_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rtc_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	switch (op) {
	case UDI_DMGMT_SUSPEND:
		/* hold requests; ack once the access in flight is done */
		if (!rd->bound || rd->suspended) {
			udi_devmgmt_ack(cb, 0, UDI_OK);
			return;
		}
		rd->suspended = TRUE;
		poll_stop(rd);
		rd->poll_due = FALSE;
		rd->suspend_mgmt = cb;
		eng_kick(rd);
		return;
	case UDI_DMGMT_RESUME:
		if (rd->suspended) {
			rd->suspended = FALSE;
			rd->resync_due = TRUE;
		}
		udi_devmgmt_ack(cb, 0, UDI_OK);
		eng_kick(rd);
		return;
	case UDI_DMGMT_UNBIND:
		break;
	default:
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	if (rd->unbind_mgmt != NULL || rd->bind_cb == NULL || !rd->bound) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->unbind_mgmt = cb;
	rd->suspended = FALSE;
	rd->resync_due = FALSE;
	rd->alarm_on = FALSE;
	poll_stop(rd);
	teardown_try(rd);
}

static void
rtc_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------ */

static udi_mgmt_ops_t rtc_mgmt_ops = {
	rtc_usage_ind,
	rtc_enumerate_req,
	rtc_devmgmt_req,
	rtc_final_cleanup_req
};

static udi_bus_device_ops_t rtc_bus_ops = {
	rtc_bus_channel_event_ind,
	rtc_bus_bind_ack,
	rtc_bus_unbind_ack,
	rtc_intr_attach_ack,
	rtc_intr_detach_ack
};

static udi_x_rtc_provider_ops_t rtc_x_ops = {
	rtc_x_channel_event_ind,
	rtc_x_bind_req,
	rtc_x_unbind_req,
	rtc_x_time_req,
	rtc_x_event_res
};

static udi_ubit8_t rtc_flags[8] = { 0 };

static udi_primary_init_t rtc_primary_init = {
	&rtc_mgmt_ops,
	rtc_flags,
	0,			/* mgmt scratch */
	3,			/* enumeration attr list length */
	sizeof (rtc_rdata_t),
	0,
	0
};

static udi_ops_init_t rtc_ops_init_list[] = {
	{ RTC_OPS_BUS, RTC_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&rtc_bus_ops, rtc_flags },
	{ RTC_OPS_RTC, RTC_META_RTC, UDI_X_RTC_PROVIDER_OPS_NUM,
	  sizeof (rtc_chan_t), (udi_ops_vector_t *)&rtc_x_ops, rtc_flags },
	{ 0 }
};

static udi_cb_init_t rtc_cb_init_list[] = {
	{ RTC_CB_GCB, 0, 0, 0, 0, NULL },	/* generic cb (timers, PIO) */
	{ RTC_CB_EVENT, RTC_META_RTC, UDI_X_RTC_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&rtc_primary_init,
	NULL,
	rtc_ops_init_list,
	rtc_cb_init_list,
	NULL,
	NULL
};
