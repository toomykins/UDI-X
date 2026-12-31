/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_m48t59/m48t59.c -- UDI driver for 8 KiB battery-backed RAMs:
 * ST's M48T59 and M48T08 (Mostek's MK48T59 and MK48T08), whose last bytes are
 * a clock, and Dallas' DS1225Y, which is RAM only. See PROVENANCE.md.
 *
 * Parent: the platform bus. Register set 0 is the chip itself, or with a size
 *	   of 4 the address and data ports through which a PReP machine
 *	   reaches it: address low, address high, unused, data.
 * Children: 0, the clock, a udi_x_rtc provider without alarm.
 *	   1, the RAM below the clock, a sized udi_gio provider with
 *	   UDI_GIO_OP_READ and UDI_GIO_OP_WRITE and gio_type "nvram".
 *
 * All accesses are single bytes, from trans lists that run one at a time. The
 * two children take turns. A RAM transfer runs in pieces of CHUNK bytes with a
 * timer between them, so that the clock, an unbind and the rest of the system
 * do not wait for 8 KiB over a slow bus.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_RTC_VERSION	0x091
#define UDI_X_PLATFORM_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_platform.h>
#include <udi_x_rtc.h>

#define META_BUS	1
#define META_RTC	2
#define META_GIO	3

#define OPS_BUS		1
#define OPS_RTC		2
#define OPS_GIO		3

#define CB_BUS_BIND	1
#define CB_GCB		2

#define CHILD_CLOCK	0
#define CHILD_RAM	1

#define CHIP_SIZE	0x2000
#define PORTS_SIZE	4
#define QUEUE		8	/* requests of each child */
#define CHUNK		512	/* bytes of RAM in one trans */
#define PAUSE_US	100	/* between two of them, or a tick if that is longer */
#define READS		8	/* of a clock that changes meanwhile */
#define SET_SLACK	5	/* seconds a new time may have advanced */

/* The clock. The M48T59 has more registers below, for its alarm and watchdog. */
#define R_CONTROL	0x1FF8
#define R_SEC		0x1FF9
#define R_MIN		0x1FFA
#define R_HOUR		0x1FFB
#define R_WDAY		0x1FFC
#define R_DATE		0x1FFD
#define R_MONTH		0x1FFE
#define R_YEAR		0x1FFF
#define CONTROL_WRITE	0x80	/* the registers do not follow the clock */
#define CONTROL_READ	0x40	/* they hold still */
#define CALIBRATION	0x3F
#define SEC_STOP	0x80	/* the oscillator is off */

/* The trans memory, in udi_ubit32_t */
enum {
	M_SEC, M_MIN, M_HOUR, M_WDAY, M_DATE, M_MONTH, M_YEAR,
	M_SEC_AGAIN,
	M_HELD, M_RELEASED,		/* the control register */
	M_ADDRESS, M_POSITION, M_COUNT,
	M_WORDS
};

/* ---- PIO --------------------------------------------------------------------- */

#define L_CLOCK_READ	1
#define L_CLOCK_WRITE	2
#define L_RAM_READ	3
#define L_RAM_WRITE	4
#define TR_OK		0
#define TR_MISMATCH	1	/* the RAM did not keep a byte */

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0	/* the byte */
#define R1	UDI_PIO_R1	/* the byte read back */
#define R2	UDI_PIO_R2	/* used by GET and PUT */
#define R3	UDI_PIO_R3	/* calibration, or bytes left */
#define R4	UDI_PIO_R4	/* position in the buffer */
#define R6	UDI_PIO_R6	/* trans memory address */
#define R7	UDI_PIO_R7	/* chip address */
#define MINUS(n)	((udi_ubit16_t)(0x10000L - (n)))
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define LDM(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STM(r, w)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r, size)	{ UDI_PIO_CSKIP + (r), (size), UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }

/* r = the byte at chip address R7, and the reverse */
#define GET_MAPPED(r)	{ UDI_PIO_IN_IND + (r), B1, R7 }
#define PUT_MAPPED(r)	{ UDI_PIO_OUT_IND + (r), B1, R7 }
#define SELECT \
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R7, B1, 0 }, \
	{ UDI_PIO_STORE + UDI_PIO_DIRECT + R2, B4, R7 }, \
	{ UDI_PIO_SHIFT_RIGHT + R2, B4, 8 }, \
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R2, B1, 1 }
#define GET_PORTS(r)	SELECT, { UDI_PIO_IN + UDI_PIO_DIRECT + (r), B1, 3 }
#define PUT_PORTS(r)	SELECT, { UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B1, 3 }

/* Between a chip register and a word of the trans memory */
#define SAVE(GET, reg, w)	IMM(R7, (reg)), IMM(R0, 0), GET(R0), STM(R0, (w))
#define FILL(PUT, reg, w)	IMM(R7, (reg)), LDM(R0, (w)), PUT(R0)
/* Hold or release the clock's registers, and keep the calibration. */
#define HOLD(GET, PUT, bit) \
	IMM(R7, R_CONTROL), IMM(R3, 0), GET(R3), \
	{ UDI_PIO_AND_IMM + R3, B2, CALIBRATION }, \
	IMM(R0, (bit)), { UDI_PIO_OR + R0, B2, R3 }, PUT(R0)
#define RELEASE(PUT)	IMM(R7, R_CONTROL), PUT(R3)
#define RAM_SETUP	LDM(R7, M_ADDRESS), LDM(R4, M_POSITION), LDM(R3, M_COUNT)
#define RAM_NEXT(l) \
	ADDI(R7, 1), ADDI(R4, 1), ADDI(R3, MINUS(1)), SKIPZ(R3, B4), BR(l), \
	ENDI(TR_OK)

/*
 * The seconds are read twice: QEMU's model does not hold them, and if they
 * are the same both times, nothing was carried in between.
 *
 * The chip takes the new time when it is released, in any order. The model
 * takes each register at once, and its clock goes on in between. It corrects a
 * day that the month does not have, and moves the time when the stop bit
 * changes. So the day goes through 1. The seconds go through 0, or the minute
 * could be carried before the last register is written.
 */
#define CHIP_LIST(GET, PUT) { \
	LABEL(L_CLOCK_READ), \
	HOLD(GET, PUT, CONTROL_READ), \
	SAVE(GET, R_CONTROL, M_HELD), \
	SAVE(GET, R_SEC, M_SEC), SAVE(GET, R_MIN, M_MIN), \
	SAVE(GET, R_HOUR, M_HOUR), SAVE(GET, R_WDAY, M_WDAY), \
	SAVE(GET, R_DATE, M_DATE), SAVE(GET, R_MONTH, M_MONTH), \
	SAVE(GET, R_YEAR, M_YEAR), SAVE(GET, R_SEC, M_SEC_AGAIN), \
	RELEASE(PUT), \
	SAVE(GET, R_CONTROL, M_RELEASED), \
	ENDI(TR_OK), \
	LABEL(L_CLOCK_WRITE), \
	HOLD(GET, PUT, CONTROL_WRITE), \
	IMM(R7, R_SEC), IMM(R0, 0), PUT(R0), FILL(PUT, R_MIN, M_MIN), \
	FILL(PUT, R_HOUR, M_HOUR), \
	IMM(R7, R_DATE), IMM(R0, 1), PUT(R0), \
	FILL(PUT, R_YEAR, M_YEAR), FILL(PUT, R_MONTH, M_MONTH), \
	FILL(PUT, R_DATE, M_DATE), FILL(PUT, R_WDAY, M_WDAY), \
	FILL(PUT, R_SEC, M_SEC), \
	RELEASE(PUT), \
	ENDI(TR_OK), \
	LABEL(L_RAM_READ), \
	RAM_SETUP, \
	LABEL(10), \
	GET(R0), \
	{ UDI_PIO_STORE + UDI_PIO_BUF + R4, B1, R0 }, \
	RAM_NEXT(10), \
	LABEL(L_RAM_WRITE), \
	RAM_SETUP, \
	LABEL(11), \
	{ UDI_PIO_LOAD + UDI_PIO_BUF + R4, B1, R0 }, \
	PUT(R0), GET(R1), \
	{ UDI_PIO_XOR + R1, B1, R0 }, \
	SKIPZ(R1, B1), ENDI(TR_MISMATCH), \
	RAM_NEXT(11) \
}
static udi_pio_trans_t mapped_list[] = CHIP_LIST(GET_MAPPED, PUT_MAPPED);
static udi_pio_trans_t ports_list[] = CHIP_LIST(GET_PORTS, PUT_PORTS);

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- chips -------------------------------------------------------------------- */

/*
 * The clock has two digits for the year, and no rule says what they count
 * from. Sun's firmware counts from 1968. Elsewhere they are the last two
 * digits of the year, here of one from 1970 to 2069.
 */
typedef struct {
	const char	*compatible;
	udi_ubit32_t	ram;		/* bytes before the first register */
	udi_boolean_t	clock;
	unsigned	zero_year;	/* that a year register of 0 means */
	unsigned	min_year;	/* a year before is in the next century */
} chip_t;

static const chip_t chips[] = {
	{ "st,m48t59",		0x1FF0, TRUE, 1900, 1970 },
	{ "mk48t59",		0x1FF0, TRUE, 1968, 1968 },
	{ "st,m48t08",		0x1FF8, TRUE, 1900, 1970 },
	{ "mk48t08",		0x1FF8, TRUE, 1968, 1968 },
	{ "dallas,ds1225y",	CHIP_SIZE, FALSE, 0, 0 }
};

/* ---- state --------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

/* the trans list that runs */
enum { IDLE, PROBE, CLOCK, RAM };

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_bus_bind_cb_t *bus_cb;		/* NULL: not bound */
	udi_mgmt_cb_t	*unbind;
	char		compatible[UDI_MAX_ATTR_SIZE];
	udi_ubit8_t	reg_size[4];
	const chip_t	*chip;
	udi_pio_handle_t regs;
	udi_ubit32_t	*mem;		/* trans memory */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_boolean_t	running;
	int		busy;
	udi_index_t	enum_next;	/* the next child to report */

	udi_boolean_t	clock_bound;
	udi_x_rtc_bind_cb_t *clock_unbind;
	udi_x_rtc_time_cb_t *clock_q[QUEUE];	/* [0] runs */
	unsigned	clock_n;
	unsigned	reads;		/* tries of the current request */
	udi_boolean_t	written;	/* SET_TIME: reading it back */

	udi_boolean_t	ram_bound;
	udi_gio_bind_cb_t *ram_unbind;
	udi_gio_xfer_cb_t *ram_q[QUEUE];
	unsigned	ram_n;
	udi_ubit32_t	done, count;	/* bytes of ram_q[0], and in this trans */
	udi_boolean_t	ram_turn;	/* the clock ran last */
	udi_boolean_t	pausing;	/* the timer runs, before the next piece */
} rdata_t;

static void next(rdata_t *rd);

/* ---- calendar ------------------------------------------------------------------- */

static unsigned
leap(unsigned y)
{
	return y % 4 == 0 && (y % 100 != 0 || y % 400 == 0);
}

static unsigned
days_in(unsigned y, unsigned m)
{
	static const udi_ubit8_t days[12] =
		{ 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };

	return days[m - 1] + (m == 2 && leap(y));
}

/* Days since Saturday 1 January 1600, for a valid date from then on */
static udi_ubit32_t
day_number(const udi_x_rtc_time_t *t)
{
	udi_ubit32_t y = t->year - 1600U, days;
	unsigned m;

	days = y * 365 + (y + 3) / 4 - (y + 99) / 100 + (y + 399) / 400;
	for (m = 1; m < t->month; m++)
		days += days_in(t->year, m);
	return days + t->day - 1;
}

static udi_ubit8_t
weekday(const udi_x_rtc_time_t *t)
{
	return (udi_ubit8_t)((day_number(t) + 6) % 7);
}

static udi_ubit32_t
second_of_day(const udi_x_rtc_time_t *t)
{
	return ((udi_ubit32_t)t->hour * 60 + t->min) * 60 + t->sec;
}

/* now is t, or at most SET_SLACK seconds later */
static udi_boolean_t
just_after(const udi_x_rtc_time_t *now, const udi_x_rtc_time_t *t)
{
	udi_ubit32_t days = day_number(now) - day_number(t);

	/* unsigned: a time before t is far off as well */
	return days <= 1 &&
		days * 86400UL + second_of_day(now) - second_of_day(t) <= SET_SLACK;
}

static udi_boolean_t
in_range(const udi_x_rtc_time_t *t)
{
	return t->month >= 1 && t->month <= 12 && t->day >= 1 &&
		t->day <= days_in(t->year, t->month) && t->hour <= 23 &&
		t->min <= 59 && t->sec <= 59;
}

/* A byte in BCD. A digit above 9 gives 0xFF, which no field takes. */
static udi_ubit8_t
from_bcd(udi_ubit32_t v)
{
	return (udi_ubit8_t)((v & 0x0F) > 9 || (v & 0xF0) > 0x90 ? 0xFF :
			     (v >> 4) * 10 + (v & 0x0F));
}

static udi_ubit32_t
to_bcd(unsigned v)
{
	return (udi_ubit32_t)(v / 10 << 4 | v % 10);
}

/* FALSE if the registers hold no time, or the clock stands still. */
static udi_boolean_t
decode(rdata_t *rd, udi_x_rtc_time_t *t)
{
	const udi_ubit32_t *mem = rd->mem;
	unsigned year = from_bcd(mem[M_YEAR] & 0xFF);
	udi_boolean_t ok = year != 0xFF && !(mem[M_SEC] & SEC_STOP);

	year = year == 0xFF ? rd->chip->min_year : year + rd->chip->zero_year;
	if (year < rd->chip->min_year)
		year += 100;
	t->year = (udi_ubit16_t)year;
	t->month = from_bcd(mem[M_MONTH] & 0x1F);
	t->day = from_bcd(mem[M_DATE] & 0x3F);
	t->hour = from_bcd(mem[M_HOUR] & 0x3F);
	t->min = from_bcd(mem[M_MIN] & 0x7F);
	t->sec = from_bcd(mem[M_SEC] & 0x7F);
	t->msec = 0;
	ok = ok && in_range(t);
	/* The chip only counts to seven. Which day is 1 is up to who set it. */
	t->wday = ok ? weekday(t) : 0;
	return ok;
}

/* The control register keeps the read bit and releases it. An address where no
 * chip is gives the same value twice. Plain RAM would pass. */
static udi_boolean_t
answers(const rdata_t *rd)
{
	return (rd->mem[M_HELD] & CONTROL_READ) != 0 &&
		(rd->mem[M_RELEASED] & CONTROL_READ) == 0;
}

/* ---- the trans lists, one at a time ---------------------------------------------- */

static void trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		       udi_ubit16_t result);

static void
run(rdata_t *rd, int busy, udi_index_t label, udi_buf_t *buf)
{
	rd->busy = busy;
	udi_pio_trans(trans_done, rd->io_gcb, rd->regs, label, buf, rd->mem);
}

static void
clock_answer(rdata_t *rd, udi_status_t st)
{
	udi_x_rtc_time_cb_t *cb = rd->clock_q[0];
	unsigned i;

	rd->clock_n--;
	for (i = 0; i < rd->clock_n; i++)
		rd->clock_q[i] = rd->clock_q[i + 1];
	udi_x_rtc_time_ack(cb, st);
	next(rd);
}

static void
clock_start(rdata_t *rd)
{
	const udi_x_rtc_time_t *t = &rd->clock_q[0]->time;
	udi_ubit32_t *mem = rd->mem;

	rd->reads = 0;
	rd->written = FALSE;
	if (rd->clock_q[0]->op == UDI_X_RTC_GET_TIME) {
		run(rd, CLOCK, L_CLOCK_READ, NULL);
		return;
	}
	mem[M_YEAR] = to_bcd((t->year - rd->chip->zero_year) % 100);
	mem[M_MONTH] = to_bcd(t->month);
	mem[M_DATE] = to_bcd(t->day);
	mem[M_HOUR] = to_bcd(t->hour);
	mem[M_MIN] = to_bcd(t->min);
	mem[M_SEC] = to_bcd(t->sec);
	/* 1 is Sunday. The century and frequency test bits stay off. */
	mem[M_WDAY] = weekday(t) + 1U;
	run(rd, CLOCK, L_CLOCK_WRITE, NULL);
}

static void
clock_done(rdata_t *rd, udi_status_t st)
{
	udi_x_rtc_time_cb_t *cb = rd->clock_q[0];
	udi_x_rtc_time_t now;
	udi_boolean_t valid;

	if (st != UDI_OK) {
		clock_answer(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (cb->op == UDI_X_RTC_SET_TIME && !rd->written) {
		rd->written = TRUE;
		run(rd, CLOCK, L_CLOCK_READ, NULL);
		return;
	}
	if (!answers(rd)) {
		clock_answer(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (rd->mem[M_SEC] != rd->mem[M_SEC_AGAIN]) {
		if (++rd->reads < READS)
			run(rd, CLOCK, L_CLOCK_READ, NULL);
		else
			clock_answer(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	valid = decode(rd, &now);
	if (cb->op == UDI_X_RTC_SET_TIME) {
		if (!valid || !just_after(&now, &cb->time)) {
			udi_debug_printf("udi_m48t59: the clock did not take the time\n");
			st = UDI_STAT_HW_PROBLEM;
		}
	} else {
		cb->time = now;
		cb->flags = valid ? 0 : UDI_X_RTC_F_INVALID;
	}
	clock_answer(rd, st);
}

static void
ram_answer(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->ram_q[0];
	unsigned i;

	rd->done = 0;
	rd->ram_n--;
	for (i = 0; i < rd->ram_n; i++)
		rd->ram_q[i] = rd->ram_q[i + 1];
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
	next(rd);
}

/* The next piece of the first request */
static void
ram_start(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->ram_q[0];
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t left;

	left = cb->data_buf != NULL ? (udi_ubit32_t)cb->data_buf->buf_size - rd->done : 0;
	if (left == 0 || rd->ram_unbind != NULL) {
		ram_answer(rd, left == 0 ? UDI_OK : UDI_STAT_TERMINATED);
		return;
	}
	rd->count = left < CHUNK ? left : CHUNK;
	rd->mem[M_ADDRESS] = params->offset_lo + rd->done;
	rd->mem[M_POSITION] = rd->done;
	rd->mem[M_COUNT] = rd->count;
	run(rd, RAM, cb->op == UDI_GIO_OP_READ ? L_RAM_READ : L_RAM_WRITE, cb->data_buf);
}

static void
pause_over(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->pausing = FALSE;
	next(rd);
}

static void
ram_done(rdata_t *rd, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	udi_time_t t;

	rd->ram_q[0]->data_buf = buf;
	if (st != UDI_OK) {
		ram_answer(rd, UDI_STAT_HW_PROBLEM);
	} else if (result != TR_OK) {
		/* No chip is there, or it protects itself: its supply is low. */
		udi_debug_printf("udi_m48t59: the RAM does not keep what is written\n");
		ram_answer(rd, UDI_STAT_DATA_ERROR);
	} else {
		rd->done += rd->count;
		if (rd->done < buf->buf_size && rd->ram_unbind == NULL) {
			t.seconds = 0;
			t.nanoseconds = PAUSE_US * 1000UL;
			rd->pausing = TRUE;
			udi_timer_start(pause_over, rd->timer_gcb, t);
		}
		next(rd);
	}
}

/* Go on with an unbind once the requests are answered. */
static void
settle(rdata_t *rd)
{
	udi_x_rtc_bind_cb_t *clock = rd->clock_unbind;
	udi_gio_bind_cb_t *ram = rd->ram_unbind;

	if (clock != NULL && rd->clock_n == 0) {
		rd->clock_unbind = NULL;
		udi_x_rtc_unbind_ack(clock);
	}
	if (ram != NULL && rd->ram_n == 0) {
		rd->ram_unbind = NULL;
		udi_gio_unbind_ack(ram);
	}
	if (rd->unbind != NULL && rd->bus_cb != NULL && rd->clock_n == 0 && rd->ram_n == 0) {
		udi_bus_bind_cb_t *cb = rd->bus_cb;

		rd->bus_cb = NULL;
		udi_bus_unbind_req(cb);
	}
}

static void
next(rdata_t *rd)
{
	udi_boolean_t ram = rd->ram_n != 0 && !rd->pausing;

	if (rd->busy != IDLE)
		return;
	if (rd->clock_n != 0 && (!ram || !rd->ram_turn)) {
		rd->ram_turn = TRUE;
		clock_start(rd);
	} else if (ram) {
		rd->ram_turn = FALSE;
		ram_start(rd);
	} else {
		settle(rd);
	}
}

/* ---- udi_x_rtc provider ------------------------------------------------------------ */

static void
child_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
rtc_bind_req(udi_x_rtc_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (cb->meta_version != UDI_X_RTC_VERSION_CURRENT) {
		cb->meta_version = UDI_X_RTC_VERSION_CURRENT;
		udi_x_rtc_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (!rd->running || !rd->chip->clock || rd->clock_bound) {
		udi_x_rtc_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->clock_bound = TRUE;
	cb->max_req = QUEUE;
	cb->n_ind = 0;
	cb->instance_flags = 0;
	cb->caps = 0;
	cb->alarm_res = 0;
	cb->min_year = (udi_ubit16_t)rd->chip->min_year;
	cb->max_year = (udi_ubit16_t)(rd->chip->min_year + 99);
	cb->resolution_ms = 1000;
	cb->alarm_max_ahead = 0;
	cb->set_phase_ns = 0;
	udi_x_rtc_bind_ack(cb, UDI_OK);
}

static void
rtc_unbind_req(udi_x_rtc_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	unsigned keep = rd->busy == CLOCK;	/* the first ends in its own time */

	rd->clock_bound = FALSE;
	rd->clock_unbind = cb;
	while (rd->clock_n > keep)
		udi_x_rtc_time_ack(rd->clock_q[--rd->clock_n], UDI_STAT_TERMINATED);
	next(rd);
	if (rd->clock_unbind != NULL && rd->clock_n == 0)
		settle(rd);
}

static void
rtc_time_req(udi_x_rtc_time_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	const udi_x_rtc_time_t *t = &cb->time;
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
		 (t->year < rd->chip->min_year || t->year > rd->chip->min_year + 99 ||
		  !in_range(t) || (t->wday > 6 && t->wday != UDI_X_RTC_ANY)))
		st = UDI_STAT_INVALID_STATE;
	else if (rd->clock_n == QUEUE)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_x_rtc_time_ack(cb, st);
		return;
	}
	rd->clock_q[rd->clock_n++] = cb;
	next(rd);
}

/* There are no events. */
static void
rtc_event_res(udi_x_rtc_event_cb_t *cb)
{
	(void)cb;
}

/* ---- udi_gio provider ---------------------------------------------------------------- */

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (!rd->running || rd->ram_bound) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->ram_bound = TRUE;
	udi_gio_bind_ack(cb, rd->chip->ram, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	unsigned keep = rd->busy == RAM;	/* ends after this piece */

	if (rd->pausing) {
		udi_timer_cancel(rd->timer_gcb);
		rd->pausing = FALSE;
	}
	rd->ram_bound = FALSE;
	rd->ram_unbind = cb;
	while (rd->ram_n > keep)
		udi_gio_xfer_nak(rd->ram_q[--rd->ram_n], UDI_STAT_TERMINATED);
	if (rd->ram_n == 0)
		rd->done = 0;
	next(rd);
	if (rd->ram_unbind != NULL && rd->ram_n == 0)
		settle(rd);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t length = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_status_t st = UDI_OK;

	if (cb->op != UDI_GIO_OP_READ && cb->op != UDI_GIO_OP_WRITE)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (params->offset_hi != 0 || params->offset_lo > rd->chip->ram ||
		 length > rd->chip->ram - params->offset_lo)
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (!rd->ram_bound)
		st = UDI_STAT_TERMINATED;
	else if (rd->ram_n == QUEUE)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	rd->ram_q[rd->ram_n++] = cb;
	next(rd);
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

static void
bind_done(rdata_t *rd, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	rd->bound_cb = NULL;
	rd->running = st == UDI_OK;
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
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	int was = rd->busy;
	udi_x_rtc_time_t t;

	rd->busy = IDLE;
	switch (was) {
	case CLOCK:
		clock_done(rd, st);
		return;
	case RAM:
		ram_done(rd, buf, st, result);
		return;
	default:
		break;
	}
	/* PROBE */
	if (st != UDI_OK || !answers(rd)) {
		udi_debug_printf("udi_m48t59: no clock answers\n");
		bind_done(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (!decode(rd, &t))
		udi_debug_printf("udi_m48t59: the clock is stopped or was never set\n");
	bind_done(rd, UDI_OK);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	/* A write would be the only way to see whether plain RAM is there. */
	if (rd->chip->clock)
		run(rd, PROBE, L_CLOCK_READ, NULL);
	else
		bind_done(rd, UDI_OK);
}

static void
got_reg_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t size;

	size = type == UDI_ATTR_UBIT32 && length == 4 ? UDI_ATTR32_GET(rd->reg_size) : 0;
	if (size >= CHIP_SIZE) {
		udi_pio_map(regs_mapped, gcb, 0, 0, CHIP_SIZE, mapped_list, NELEM(mapped_list),
			    UDI_PIO_NEVERSWAP | UDI_PIO_STRICTORDER, 0, 0);
	} else if (size == PORTS_SIZE && rd->chip->clock) {
		udi_pio_map(regs_mapped, gcb, 0, 0, PORTS_SIZE, ports_list, NELEM(ports_list),
			    UDI_PIO_NEVERSWAP | UDI_PIO_STRICTORDER, 0, 0);
	} else {
		udi_debug_printf("udi_m48t59: register set 0 has %u bytes\n", (unsigned)size);
		bind_done(rd, UDI_STAT_CANNOT_BIND);
	}
}

static void
got_compatible(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	unsigned i = 0;

	while (i < NELEM(chips) &&
	       (type != UDI_ATTR_STRING || length == 0 ||
		udi_strcmp(rd->compatible, chips[i].compatible) != 0))
		i++;
	if (i == NELEM(chips)) {
		bind_done(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->chip = &chips[i];
	udi_instance_attr_get(got_reg_size, gcb, "plat_reg0_size", 0, rd->reg_size,
			      sizeof rd->reg_size);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->io_gcb == NULL) {
		rd->io_gcb = new_cb;
		udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	rd->timer_gcb = new_cb;
	udi_instance_attr_get(got_compatible, gcb, UDI_X_PLAT_A_COMPATIBLE, 0,
			      rd->compatible, sizeof rd->compatible);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;			/* the registers are bytes */
	if (st != UDI_OK) {
		bind_done(rd, st);
		return;
	}
	udi_dma_constraints_free(constraints);
	rd->bus_cb = cb;
	udi_mem_alloc(got_mem, UDI_GCB(cb), M_WORDS * sizeof (udi_ubit32_t),
		      UDI_MEM_MOVABLE);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	udi_pio_unmap(rd->regs);
	rd->regs = UDI_NULL_PIO_HANDLE;
	udi_mem_free(rd->mem);
	rd->mem = NULL;
	udi_cb_free(rd->io_gcb);
	udi_cb_free(rd->timer_gcb);
	rd->io_gcb = rd->timer_gcb = NULL;
	udi_cb_free(UDI_GCB(cb));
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

/* ---- management ------------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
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
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_next = rd->running && rd->chip->clock ? CHILD_CLOCK : CHILD_RAM;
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
	if (!rd->running || rd->enum_next > CHILD_RAM) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	cb->child_ID = rd->enum_next++;
	set_string(a++, "identifier", rd->chip->compatible);
	set_string(a++, "address_locator", cb->child_ID == CHILD_CLOCK ? "0" : "1");
	if (cb->child_ID == CHILD_RAM)
		set_string(a++, "gio_type", "nvram");
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK,
			  cb->child_ID == CHILD_CLOCK ? OPS_RTC : OPS_GIO);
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
	next(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables -------------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};
static udi_x_rtc_provider_ops_t rtc_ops = {
	child_channel_event_ind, rtc_bind_req, rtc_unbind_req, rtc_time_req,
	rtc_event_res
};
static udi_gio_provider_ops_t gio_ops = {
	child_channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req,
	udi_gio_event_res_unused
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 3, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_RTC, META_RTC, UDI_X_RTC_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&rtc_ops, op_flags },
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
