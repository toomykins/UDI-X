/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_ds1307 above udi_i2cbus and udi_mv64xxx_i2c, against QEMU's DS1338 and
 * M41T80. The test reads their registers with an I2C master of its own.
 *
 * With "-rtc clock=vm" the clocks follow the virtual time, and the checks are
 * exact. But a setting goes wrong then, as qemu_timedate_diff() uses the host's
 * clock all the same: with each register written the time moves by the
 * difference of the two. Cases that set a clock therefore use clock=host. Real
 * time passes in them, and near() allows for it.
 */
#include <string.h>
#include <udi.h>
#include "boards/cubieboard.h"
#include "boards/orangepi-pc.h"
#include "checks/sunxi_i2c.h"
#include "mk_gio.h"
#include "mk_rtc.h"

#define RTC	0x68
#define CONTROL	7

static struct mk_rtc_result request(enum mk_rtc_op op, const struct mk_rtc_time *t)
{
	struct mk_rtc_result r = { 0 };

	if (mk_rtc_start(op, t) || !QT_WAIT(mk_rtc_done(&r), 1000))
		qt_fatal("request %d is not completed", op);
	return r;
}

static bool is(const struct mk_rtc_result *r, struct mk_rtc_time t)
{
	qt_log("%u-%02u-%02u %02u:%02u:%02u, day %u of the week%s", r->time.year, r->time.month, r->time.day,
	       r->time.hour, r->time.min, r->time.sec, r->time.wday, r->invalid ? ", invalid" : "");
	return r->ok && r->time.year == t.year && r->time.month == t.month && r->time.day == t.day &&
	       r->time.hour == t.hour && r->time.min == t.min && r->time.sec == t.sec && r->time.wday == t.wday;
}

static bool reads(struct mk_rtc_time t)
{
	struct mk_rtc_result r = request(MK_RTC_GET, NULL);

	return is(&r, t) && !r.invalid;
}

/* The same, or up to 40 seconds later. The times in this test begin their
 * minute with less than 20. */
static bool near(const struct mk_rtc_result *r, struct mk_rtc_time t)
{
	if (r->time.sec >= t.sec && r->time.sec <= t.sec + 40)
		t.sec = r->time.sec;
	return is(r, t) && !r->invalid;
}

static bool reads_near(struct mk_rtc_time t)
{
	struct mk_rtc_result r = request(MK_RTC_GET, NULL);

	return near(&r, t);
}

/* The control register too: whether OSF or the oscillator say "invalid". */
static bool reads_injected(unsigned value, unsigned count, struct mk_rtc_time t, bool invalid)
{
	struct mk_rtc_result r;

	qt_inject("twi", 0, TWI_DATA, value, count);
	r = request(MK_RTC_GET, NULL);
	return is(&r, t) && r.invalid == invalid && !qt_injections_left();
}

static const char *hex(const uint8_t *b, unsigned n)
{
	static char s[64];
	unsigned i;

	for (i = 0; i < n; i++)
		snprintf(s + 3 * i, 4, "%02x ", b[i]);
	return s;
}

/* ---- DS1338 ------------------------------------------------------------------- */

static void ds1338(void)
{
	struct mk_rtc_time t = { 2027, 12, qt_fault("other-day") ? 30 : 31, 23, 59, 58, 5 };

	qt_check(qt_bound("ds1307") == 1 && mk_rtc_ready(), "the driver and its client are bound");
	qt_check(reads(t), "the time is the one QEMU started with");
	qt_run(3000000);
	qt_check(reads((struct mk_rtc_time){ 2028, 1, 1, 0, 0, 1, 6 }), "three seconds later it is the next year");
}

struct setting {
	struct mk_rtc_time t;
	uint8_t regs[7];	/* second, minute, hour, weekday from 1, day, month, year */
};

/* Whether the registers have this content, or a later second. The model keeps
 * the difference to the weekday of the old date, so that one is not checked. */
static bool registers(const uint8_t *regs, const uint8_t *want)
{
	return regs[0] >= want[0] && regs[0] < 0x60 && !memcmp(regs + 1, want + 1, 2) && !memcmp(regs + 4, want + 4, 3);
}

static void set(void)
{
	/* The third makes the model compute with February 31st, so that it only
	 * takes it the second time. */
	static const struct setting set[] = {
		{ { 2027, 1, 31, 0, 0, 0, 0 }, { 0x00, 0x00, 0x00, 0x01, 0x31, 0x01, 0x27 } },
		{ { 2027, 2, 28, 23, 58, 17, 0 }, { 0x17, 0x58, 0x23, 0x01, 0x28, 0x02, 0x27 } },
		{ { 2028, 12, 31, 12, 34, 16, 0 }, { 0x16, 0x34, 0x12, 0x01, 0x31, 0x12, 0x28 } },
		{ { 2028, 2, 29, 19, 8, 9, 2 }, { 0x09, 0x08, 0x19, 0x03, 0x29, 0x02, 0x28 } },
		{ { 2000, 1, 1, 0, 0, 0, 6 }, { 0x00, 0x00, 0x00, 0x07, 0x01, 0x01, 0x00 } },
		{ { 2099, 12, 31, 23, 59, 8, 4 }, { 0x08, 0x59, 0x23, 0x05, 0x31, 0x12, 0x99 } },
		{ { 2031, 8, 22, 23, 15, 10, 5 }, { 0x10, 0x15, 0x23, 0x06, 0x22, 0x08, 0x31 } },
	};
	const struct mk_rtc_time bad[] = {
		{ 2027, 2, 29, 0, 0, 0, 1 }, { 2027, 0, 1, 0, 0, 0, 1 }, { 2027, 13, 1, 0, 0, 0, 1 },
		{ 2027, 4, 31, 0, 0, 0, 1 }, { 2027, 1, 0, 0, 0, 0, 1 }, { 2027, 1, 1, 24, 0, 0, 5 },
		{ 2027, 1, 1, 0, 60, 0, 5 }, { 2027, 1, 1, 0, 0, 60, 5 }, { 1999, 12, 31, 0, 0, 0, 5 },
		{ 2100, 1, 1, 0, 0, 0, 5 },
	};
	/* Read the control register, then address, register number, time and
	 * control. */
	uint8_t want[13] = { 0xd0, CONTROL, 0xd1, 0xd0, 0 }, regs[8], other = 1, control;
	static uint8_t sent[65536];
	unsigned i, n, refused = 0;
	struct mk_rtc_result r;

	for (i = 0; i < sizeof set / sizeof *set; i++) {
		n = twi_sent(sent, sizeof sent);
		r = request(MK_RTC_SET, &set[i].t);
		if (qt_fault("changed-register"))
			twi_own_write(RTC, 1, &other, 1);
		memcpy(want + 5, set[i].regs, 7);
		qt_check(twi_sent(sent, sizeof sent) >= n + sizeof want && !memcmp(sent + n, want, sizeof want),
			 "sent on the bus: %s", hex(sent + n, sizeof want));
		twi_own_read(RTC, 0, regs, 7);
		qt_check(r.ok && registers(regs, set[i].regs), "%u-%02u-%02u is in the registers as %s", set[i].t.year,
			 set[i].t.month, set[i].t.day, hex(regs, 7));
		qt_check(reads_near(set[i].t), "and read back");
	}
	for (i = 0; i < sizeof bad / sizeof *bad; i++) {
		r = request(MK_RTC_SET, &bad[i]);
		refused += !r.ok && r.status == UDI_STAT_INVALID_STATE;
	}
	qt_check(refused == i && reads_near(set[6].t), "%u impossible times are refused", refused);
	r = request(MK_RTC_SET_ALARM, &set[0].t);
	qt_check(!r.ok && r.status == UDI_STAT_NOT_SUPPORTED, "so is an alarm");

	/* OSF is to be cleared, and the square wave's bits are to stay. */
	qt_inject("twi", 0, TWI_DATA, 0xb3, 1);
	r = request(MK_RTC_SET, &set[0].t);
	twi_own_read(RTC, CONTROL, &control, 1);
	qt_check(r.ok && control == 0x93 && !qt_injections_left(), "a setting clears OSF only: control register 0x%02x",
		 control);
	r = request(MK_RTC_SET, &set[0].t);
	twi_own_read(RTC, CONTROL, &control, 1);
	qt_check(r.ok && control == 0x93 && reads_near(set[0].t), "and leaves the others");
	/* The model takes 12-hour values, but returns the others. */
	twi_own_write(RTC, 0, (const uint8_t[]){ 0x07, 0x15, 0x71, 0x01, 0x22, 0x08, 0x31 }, 7);
	qt_check(reads_near((struct mk_rtc_time){ 2031, 8, 22, 23, 15, 7, 5 }), "a time that somebody else has set");
}

/* What the model cannot show: bits that the test puts into the driver's reads. */
static void states(void)
{
	struct mk_rtc_time want = { 2027, 1, 31, 10, 20, 30, 0 };
	struct mk_rtc_result r;

	qt_check(reads(want), "the clock is right");
	want.sec = 31;
	qt_check(reads_injected(0xb1, 1, want, true), "with a halted oscillator the time is invalid");
	want.hour = 0, want.min = want.sec = 52;
	qt_check(reads_injected(0x52, 3, want, false), "12 AM is midnight");
	want.hour = 11, want.min = want.sec = 51;
	qt_check(reads_injected(0x51, 3, want, false), "11 AM is 11 o'clock");
	want = (struct mk_rtc_time){ 2021, 1, 21, 21, 21, 21, 4 };
	qt_check(reads_injected(0x21, 8, want, true), "after a stop of the oscillator the time is invalid");
	qt_check(reads_injected(0x01, 8, (struct mk_rtc_time){ 2001, 1, 1, 1, 1, 1, 1 }, false), "without one it is valid");
	qt_inject("twi", 0, TWI_DATA, 0xff, 8);
	r = request(MK_RTC_GET, NULL);
	qt_check(r.ok && r.invalid, "registers full of ones are invalid");
}

/* The DS1307 has no OSF. QEMU has no DS1307, but the DS1338 can do the rest. */
static void ds1307(void)
{
	static const struct setting set = { { 2027, 1, 31, 10, 20, 10, 0 },
					    { 0x10, 0x20, 0x10, 0x01, 0x31, 0x01, 0x27 } };
	uint8_t regs[8], control = 0x13, other = 1;
	struct mk_rtc_result r;

	twi_own_write(RTC, CONTROL, &control, 1);
	r = request(MK_RTC_SET, &set.t);
	if (qt_fault("changed-register"))
		twi_own_write(RTC, 1, &other, 1);
	twi_own_read(RTC, 0, regs, 8);
	qt_check(r.ok && registers(regs, set.regs) && regs[7] == control, "set, and the control register is left alone: %s",
		 hex(regs, 8));
	qt_check(reads_near(set.t), "and read back");
	qt_check(reads_injected(0x21, 7, (struct mk_rtc_time){ 2021, 1, 21, 21, 21, 21, 4 }, false), "seven registers are read");
	qt_check(reads_injected(0x80, 1, (struct mk_rtc_time){ 2027, 1, 31, 10, 20, 0, 0 }, true),
		 "with a halted oscillator the time is invalid");
}

/* ---- M41T80 ----------------------------------------------------------------------- */

/* QEMU's model is one second late, and ignores all writes. */
static void m41t80(void)
{
	/* START, address, first register, seven of them. Then they are read. */
	static const uint8_t want[12] = { 0xd0, 0x01, 0x30, 0x20, 0x10, 0x01, 0x31, 0x01, 0x27, 0xd0, 0x01, 0xd1 };
	const struct mk_rtc_time t = { 2027, 1, 31, 10, 20, 30, 0 };
	struct mk_rtc_time start = { 2026, 7, qt_fault("other-day") ? 4 : 5, 0, 0, 0, 0 };
	static uint8_t sent[4096];
	struct mk_rtc_result r;
	uint8_t regs[7];
	unsigned before, n;

	qt_check(qt_bound("ds1307") == 1 && mk_rtc_ready(), "the driver and its client are bound");
	/* It started with 23:59:59, minus one. */
	qt_run(2000000);
	qt_check(reads(start), "two seconds after the start a day has begun");
	twi_own_read(RTC, 1, regs, 7);
	qt_check(!memcmp(regs, "\0\0\0\0\x05\x07\x26", 7), "the registers are %s", hex(regs, 7));

	before = twi_sent(sent, sizeof sent);
	r = request(MK_RTC_SET, &t);
	n = twi_sent(sent, sizeof sent) - before;
	qt_check(!r.ok && r.status == UDI_STAT_HW_PROBLEM, "a setting that has no effect is an error (status %u)", r.status);
	qt_check(n == 3 * sizeof want && !memcmp(sent + before, want, sizeof want) &&
		 !memcmp(sent + before + 2 * sizeof want, want, sizeof want), "it was sent three times: %s",
		 hex(sent + before, sizeof want));
	qt_check(reads(start), "the time is as before");
	start.hour = 5, start.min = start.sec = 45;
	qt_check(reads_injected(0x45, 3, start, false), "the century bits are not part of the hour");
	start.hour = start.min = 0;
	qt_check(reads_injected(0xc5, 1, start, true), "with a halted oscillator the time is invalid");
}

/* ---- a memory in place of the clock ---------------------------------------------- */

/*
 * QEMU's EEPROM at the address of the clock. It has the same way of addressing,
 * but keeps what is written to it. So it shows what the models of the clocks do
 * not: any register content, and what a setting leaves in every register.
 */
struct content {
	uint8_t regs[8];	/* seconds to year, control */
	struct mk_rtc_time t;
	bool invalid;
};

static void contents(const struct content *c, unsigned n, unsigned first)
{
	struct mk_rtc_result r;

	for (; n--; c++) {
		twi_own_write(RTC, first, c->regs, 8);
		r = request(MK_RTC_GET, NULL);
		qt_check(c->t.year ? is(&r, c->t) && r.invalid == c->invalid : r.ok && r.invalid, "registers %sare %s",
			 hex(c->regs, 8), c->t.year ? c->invalid ? "this time, but it is not to be trusted" : "this time" : "no time");
	}
}

/* Set the clock with this in all registers, and compare them all. */
static void leaves(uint8_t before, const struct mk_rtc_time *t, const uint8_t *regs, unsigned first, unsigned n)
{
	uint8_t want[32], got[32];
	struct mk_rtc_result r;

	memset(want, before, sizeof want);
	twi_own_write(RTC, 0, want, sizeof want);
	memcpy(want + first, regs, n);
	want[first + 1] ^= qt_fault("changed-register");
	r = request(MK_RTC_SET, t);
	twi_own_read(RTC, 0, got, sizeof got);
	qt_check(r.ok && !memcmp(got, want, sizeof want), "a setting over %02x writes %sfrom register %u on, and nothing else",
		 before, hex(got + first, n), first);
	qt_check(reads(*t), "and is read back");
}

static const struct mk_rtc_time evening = { 2031, 8, 22, 23, 15, 7, 5 };

static void memory_ds1338(void)
{
	static const struct content c[] = {
		{ { 0x07, 0x15, 0x71, 0x01, 0x22, 0x08, 0x31, 0x00 }, { 2031, 8, 22, 23, 15, 7, 5 }, false },	/* 11 PM */
		{ { 0x07, 0x15, 0x72, 0x01, 0x22, 0x08, 0x31, 0x93 }, { 2031, 8, 22, 12, 15, 7, 5 }, false },	/* 12 PM */
		{ { 0x07, 0x15, 0x52, 0x01, 0x22, 0x08, 0x31, 0x93 }, { 2031, 8, 22, 0, 15, 7, 5 }, false },	/* 12 AM */
		{ { 0x07, 0x15, 0x61, 0x01, 0x22, 0x08, 0x31, 0x93 }, { 2031, 8, 22, 13, 15, 7, 5 }, false },	/* 1 PM */
		{ { 0x07, 0x15, 0x23, 0x01, 0x22, 0x08, 0x31, 0x20 }, { 2031, 8, 22, 23, 15, 7, 5 }, true },	/* OSF */
		{ { 0x87, 0x15, 0x23, 0x01, 0x22, 0x08, 0x31, 0x00 }, { 2031, 8, 22, 23, 15, 7, 5 }, true },	/* CH */
		{ { 0x59, 0x59, 0x23, 0x01, 0x29, 0x02, 0x28, 0x00 }, { 2028, 2, 29, 23, 59, 59, 2 }, false },
		{ { 0x07, 0x15, 0x60, 0x01, 0x22, 0x08, 0x31, 0x00 }, { 0 }, true },	/* 0 PM */
		{ { 0x07, 0x15, 0x73, 0x01, 0x22, 0x08, 0x31, 0x00 }, { 0 }, true },	/* 13 PM */
		{ { 0x07, 0x15, 0x24, 0x01, 0x22, 0x08, 0x31, 0x00 }, { 0 }, true },
		{ { 0x07, 0x60, 0x23, 0x01, 0x22, 0x08, 0x31, 0x00 }, { 0 }, true },
		{ { 0x0a, 0x15, 0x23, 0x01, 0x22, 0x08, 0x31, 0x00 }, { 0 }, true },
		{ { 0x07, 0x15, 0x23, 0x01, 0x29, 0x02, 0x27, 0x00 }, { 0 }, true },
		{ { 0x07, 0x15, 0x23, 0x01, 0x22, 0x13, 0x31, 0x00 }, { 0 }, true },
		{ { 0x07, 0x15, 0x23, 0x01, 0x22, 0x08, 0xa1, 0x00 }, { 0 }, true },
		{ { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }, { 0 }, true },
	};

	contents(c, sizeof c / sizeof *c, 0);
	leaves(0xff, &evening, (const uint8_t[]){ 0x07, 0x15, 0x23, 0x06, 0x22, 0x08, 0x31, 0xdf }, 0, 8);
	leaves(0x00, &evening, (const uint8_t[]){ 0x07, 0x15, 0x23, 0x06, 0x22, 0x08, 0x31, 0x00 }, 0, 8);
}

static void memory_m41t80(void)
{
	static const struct content c[] = {
		{ { 0x07, 0x15, 0x23, 0x01, 0x22, 0x08, 0x31, 0x20 }, { 2031, 8, 22, 23, 15, 7, 5 }, false },
		{ { 0x07, 0x15, 0xe3, 0x01, 0x22, 0x08, 0x31, 0x20 }, { 2031, 8, 22, 23, 15, 7, 5 }, false },	/* CEB, CB */
		{ { 0x87, 0x15, 0x23, 0x01, 0x22, 0x08, 0x31, 0x20 }, { 2031, 8, 22, 23, 15, 7, 5 }, true },	/* ST */
		{ { 0x07, 0x15, 0x24, 0x01, 0x22, 0x08, 0x31, 0x20 }, { 0 }, true },
		{ { 0x07, 0x15, 0x23, 0x01, 0x31, 0x04, 0x31, 0x20 }, { 0 }, true },
	};

	contents(c, sizeof c / sizeof *c, 1);
	leaves(0xff, &evening, (const uint8_t[]){ 0x07, 0x15, 0x23, 0x06, 0x22, 0x08, 0x31 }, 1, 7);
}

/* ---- errors --------------------------------------------------------------------------- */

static void errors(void)
{
	struct mk_rtc_time t = { 2026, 7, 4, 17, 6, 5, 6 }, other = { 2027, 3, 4, 5, 6, 7, 4 };
	struct mk_rtc_result r;
	uint64_t since;

	/* The second that is described has an address that nobody has. */
	qt_check(qt_bound("ds1307") == 1 && mk_rtc_ready(), "one of two clocks is bound");
	qt_inject("twi", 0, TWI_STAT, TWI_ERROR, 2);
	qt_check(reads_near(t) && !qt_injections_left(), "two failed transfers are repeated");
	/* The code below the driver repeats these twice by itself. */
	qt_inject("twi", 0, TWI_STAT, TWI_LOST, 8);
	qt_check(reads_near(t) && !qt_injections_left(), "so are eight that another master interrupts");
	qt_inject("twi", 0, TWI_STAT, TWI_ERROR, 3);
	r = request(MK_RTC_GET, NULL);
	qt_check(!r.ok && r.status == UDI_STAT_HW_PROBLEM && !qt_injections_left(), "three are an error (status %u)",
		 r.status);
	qt_check(reads_near(t), "the next request is good");
	qt_inject("twi", 0, TWI_STAT, TWI_ERROR, 1);
	r = request(MK_RTC_SET, &other);
	qt_check(r.ok && reads_near(other), "a setting survives a bus error");

	qt_hold_interrupts(true);
	since = qt_now();
	r = request(MK_RTC_GET, NULL);
	qt_check(!r.ok && r.status == UDI_STAT_HW_PROBLEM && qt_now() - since < 400000000,
		 "a dead bus is reported after %u ms", (unsigned)((qt_now() - since) / 1000000));
	qt_check(!mk_rtc_start(MK_RTC_SET, &t), "another request");
	qt_run(1000);
	qt_check(!mk_rtc_done(&r), "it is outstanding");
	qt_unbind_start("ds1307");
	qt_check(QT_WAIT(qt_unbound(), 200) && mk_rtc_done(&r) && r.status == UDI_STAT_TERMINATED,
		 "unbinding ends it (status %u)", r.status);
	qt_hold_interrupts(false);
	qt_rescan();
	r = request(MK_RTC_GET, NULL);
	qt_check(qt_bound("ds1307") == 1 && r.ok && r.time.year == other.year && r.time.day == other.day &&
		 r.time.hour == other.hour && r.time.min == other.min, "bound again, the clock has its time");
	qt_unbind("mv64xxx_i2c");
}

/* ---- as on many boards: a clock and an EEPROM ------------------------------------------- */

static uint8_t rom[4096];

static void prepare_rom(void)
{
	qt_pattern(rom, sizeof rom, 3);
	qt_save("rom.img", rom, sizeof rom);
}

static void shared(void)
{
	struct mk_rtc_time t = { 2026, 7, 4, 17, 6, 5, 6 }, other = { 2027, 3, 4, 5, 6, 7, 4 };
	static uint8_t in[4096], image[4096];
	unsigned status, i, ok = 0;
	struct mk_rtc_result r;

	qt_check(qt_bound("i2cbus") == 1 && qt_bound("ds1307") == 1 && qt_bound("at24") == 1, "both are bound");
	qt_check(reads_near(t), "the time is right");
	for (i = 0; i < 8; i++) {
		if (mk_gio_start(0, 0, UDI_GIO_OP_READ, 0, in, sizeof in))
			qt_fatal("the EEPROM takes no request");
		other.min = i / 2;
		r = request(i & 1 ? MK_RTC_GET : MK_RTC_SET, &other);
		ok += r.ok && (!(i & 1) || near(&r, other)) && QT_WAIT(mk_gio_done(0, 0, &status, NULL), 1000) &&
		      status == UDI_OK && !memcmp(in, rom, sizeof in);
		qt_run(10);
	}
	qt_check(ok == 8, "%u times both are used at once", ok);
	qt_pattern(in, 100, 9);
	memcpy(rom + 1000, in, 100);
	qt_check(!mk_gio_start(0, 0, UDI_GIO_OP_WRITE, 1000, in, 100) && request(MK_RTC_SET, &other).ok &&
		 QT_WAIT(mk_gio_done(0, 0, &status, NULL), 1000) && status == UDI_OK && reads_near(other),
		 "the EEPROM is written while the clock is set");
	qt_qemu_finish();
	qt_load("rom.img", 0, image, sizeof image);
	qt_check(!memcmp(image, rom, sizeof image), "the EEPROM's file is right");
}

/* ---- cases -------------------------------------------------------------------------------- */

static const struct qt_device
	ds1338_h3 = TWI(TWI_H3, 44, A31_I2C, I2C_SLAVE(0, "dallas,ds1338@68")),
	ds1338_a10 = TWI(TWI_A10, 7, A10_I2C, I2C_SLAVE(0, "dallas,ds1338@68")),
	ds1307_h3 = TWI(TWI_H3, 44, A31_I2C, I2C_SLAVE(0, "dallas,ds1307@68")),
	m41t80_h3 = TWI(TWI_H3, 44, A31_I2C, I2C_SLAVE(0, "st,m41t80@68")),
	two_h3 = TWI(TWI_H3, 44, A31_I2C, I2C_SLAVE(0, "dallas,ds1338@69"), I2C_SLAVE(1, "dallas,ds1338@68")),
	shared_a10 = TWI(TWI_A10, 7, A10_I2C, I2C_SLAVE(0, "atmel,24c32@50"), I2C_SLAVE(1, "dallas,ds1338@68"));

#define CLOCK(model, base, clock) \
	"-device", model ",bus=i2c,address=0x68", "-rtc", "base=" base ",clock=" clock
#define BASE "2026-07-04T17:06:05"
#define MEMORY	"-device", "at24c-eeprom,bus=i2c,address=0x68,rom-size=256"
const struct qt_case qt_cases[] = {
	{ .name = "ds1338-h3", .board = &orangepi_pc, .devices = QT_DEVICES(&ds1338_h3), .run = ds1338,
	  .args = QT_LIST(CLOCK("ds1338", "2027-12-31T23:59:58", "vm")) },
	{ .name = "ds1338-a10", .board = &cubieboard, .devices = QT_DEVICES(&ds1338_a10), .run = ds1338,
	  .args = QT_LIST(CLOCK("ds1338", "2027-12-31T23:59:58", "vm")) },
	{ .name = "set-h3", .board = &orangepi_pc, .devices = QT_DEVICES(&ds1338_h3), .run = set,
	  .args = QT_LIST(CLOCK("ds1338", BASE, "host"), TWI_TRACE), TWI_TRACED },
	{ .name = "set-a10", .board = &cubieboard, .devices = QT_DEVICES(&ds1338_a10), .run = set,
	  .args = QT_LIST(CLOCK("ds1338", BASE, "host"), TWI_TRACE), TWI_TRACED },
	{ .name = "states", .board = &orangepi_pc, .devices = QT_DEVICES(&ds1338_h3), .run = states,
	  .args = QT_LIST(CLOCK("ds1338", "2027-01-31T10:20:30", "vm")) },
	{ .name = "ds1307", .board = &orangepi_pc, .devices = QT_DEVICES(&ds1307_h3), .run = ds1307,
	  .args = QT_LIST(CLOCK("ds1338", BASE, "host")) },
	{ .name = "m41t80", .board = &orangepi_pc, .devices = QT_DEVICES(&m41t80_h3), .run = m41t80,
	  .args = QT_LIST(CLOCK("m41t80", "2026-07-04T23:59:59", "vm"), TWI_TRACE), TWI_TRACED },
	{ .name = "memory-ds1338", .board = &orangepi_pc, .devices = QT_DEVICES(&ds1338_h3), .run = memory_ds1338,
	  .args = QT_LIST(MEMORY) },
	{ .name = "memory-m41t80", .board = &orangepi_pc, .devices = QT_DEVICES(&m41t80_h3), .run = memory_m41t80,
	  .args = QT_LIST(MEMORY) },
	{ .name = "errors", .board = &orangepi_pc, .devices = QT_DEVICES(&two_h3), .run = errors,
	  .args = QT_LIST(CLOCK("ds1338", BASE, "host")) },
	{ .name = "shared", .board = &cubieboard, .devices = QT_DEVICES(&shared_a10), .prepare = prepare_rom, .run = shared,
	  .args = QT_LIST(CLOCK("ds1338", BASE, "host"), "-drive", "if=none,id=rom,format=raw,file={dir}/rom.img",
			  "-device", "at24c-eeprom,bus=i2c,address=0x50,rom-size=4096,drive=rom") },
	{0}
};
