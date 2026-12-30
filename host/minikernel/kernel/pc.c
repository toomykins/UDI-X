/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* PC legacy device boot (-append mk=pc): the PS/2 keyboard and mouse behind
 * udi_i8042 and the CMOS clock behind udi_rtc. The host (run_qmp.py) starts
 * the clock at BASE, injects each input report after our serial marker, and
 * compares every "RTC read" line with QEMU's own view of the clock before it
 * injects the next press. */
#include "mk.h"
#include "mk_udi.h"
#include "mk_input.h"
#include "mk_rtc.h"

#define COUNT(a)	(sizeof(a) / sizeof((a)[0]))
#define TIMEOUT		15000	/* ms */
#define BOOT_SECS	60	/* from power on to the first read, at most */
#define LATE_SECS	8	/* a time may be seen this late on a busy host */
#define KBD_IRQ		1
#define MOUSE_IRQ	12

struct report {
	unsigned keyboard, page, usage, flags;
	int value;
};

/* Keep BASE in step with run_qmp.py. */
static const struct mk_rtc_time base = {2031, 7, 19, 12, 34, 5, 6};

static unsigned id[2];		/* indexed by mk_input.keyboard */
static int passes;

/* ---- PS/2 input -------------------------------------------------------- */

static int
attach(void)
{
	mk_u64 until = mk_ticks + TIMEOUT;
	struct mk_input e;
	int rc = 0;

	while (mk_ticks < until && rc >= 0) {
		mk_udi_run(1);
		while ((rc = mk_input_read(&e)) > 0) {
			if (e.type != MK_ATTACH || id[e.keyboard]) {
				mk_printf("FAIL: PC unexpected device %u (type %d, keyboard %u)\n",
					  e.id, e.type, e.keyboard);
				return 0;
			}
			id[e.keyboard] = e.id;
		}
		if (id[0] && id[1] && mk_rtc_ready()) {
			mk_printf("PASS: PC keyboard, mouse and RTC bound to their clients\n");
			passes++;
			return 1;
		}
	}
	mk_printf("FAIL: PC attach: keyboard %u mouse %u RTC %d\n", id[1], id[0], mk_rtc_ready());
	return 0;
}

static int
expect(const char *action, unsigned round, const struct report *want, unsigned n)
{
	mk_u64 until = mk_ticks + TIMEOUT;
	unsigned i, seen = 0;
	struct mk_input e;
	int rc;

	mk_printf("PC %s %u\n", action, round);
	while (mk_ticks < until) {
		mk_udi_run(1);
		while ((rc = mk_input_read(&e)) > 0) {
			for (i = 0; i < n; i++)
				if (!(seen & 1U << i) && e.type == MK_REPORT &&
				    e.keyboard == want[i].keyboard && e.id == id[e.keyboard] &&
				    e.page == want[i].page && e.usage == want[i].usage &&
				    e.flags == want[i].flags && e.value == want[i].value)
					break;
			if (i == n) {
				mk_printf("FAIL: PC %s %u: unexpected event type %d device %u "
					  "usage %u:%u flags %u value %d\n", action, round,
					  e.type, e.id, e.page, e.usage, e.flags, e.value);
				return 0;
			}
			seen |= 1U << i;
		}
		if (rc < 0) {
			mk_printf("FAIL: PC %s %u: events lost\n", action, round);
			return 0;
		}
		if (seen == (1U << n) - 1) {
			mk_printf("PASS: PC %s %u verified:", action, round);
			for (i = 0; i < n; i++)
				mk_printf(" %u:%u=%d", want[i].page, want[i].usage, want[i].value);
			mk_printf("\n");
			passes++;
			return 1;
		}
	}
	mk_printf("FAIL: PC %s %u: timeout, %u reports expected, seen mask %u\n",
		  action, round, n, seen);
	return 0;
}

/* HID pages: 7 keyboard, 9 buttons, 1 generic desktop (0x30 X, 0x31 Y). */
static int
input_round(unsigned round)
{
	int sign = round ? -1 : 1;
	const struct report press[] = {
		{1, 7, 4 + round, 0, 1},
		{0, 9, 1, 0, 1},
		{0, 1, 0x30, MK_INPUT_REL, 17 * sign},
		{0, 1, 0x31, MK_INPUT_REL, -9 * sign},
	};
	const struct report release[] = {
		{1, 7, 4 + round, 0, 0},
		{0, 9, 1, 0, 0},
	};

	return expect("PRESS", round, press, COUNT(press)) &&
	       expect("RELEASE", round, release, COUNT(release));
}

/* The controller raises its line once for every byte. */
static int
irq_check(int line, const char *what, mk_u64 before, unsigned bytes)
{
	mk_u64 count = mk_irq_count(line) - before;

	if (count < bytes) {
		mk_printf("FAIL: PC %s IRQ %d: %lu interrupts, expected at least %u\n",
			  what, line, count, bytes);
		return 0;
	}
	mk_printf("PASS: PC %s IRQ %d delivered %lu interrupts for %u bytes\n",
		  what, line, count, bytes);
	passes++;
	return 1;
}

/* ---- real-time clock --------------------------------------------------- */

static void
print_time(const struct mk_rtc_time *t)
{
	mk_printf("%u-%02u-%02uT%02u:%02u:%02u", t->year, t->month, t->day,
		  t->hour, t->min, t->sec);
}

static int
same_day(const struct mk_rtc_time *a, const struct mk_rtc_time *b)
{
	return a->year == b->year && a->month == b->month && a->day == b->day &&
	       a->wday == b->wday;
}

static unsigned
day_secs(const struct mk_rtc_time *t)
{
	return t->hour * 3600 + t->min * 60 + t->sec;
}

/* t is on the same day as from and 0 to max seconds after it. */
static int
within(const struct mk_rtc_time *t, const struct mk_rtc_time *from, unsigned max)
{
	return same_day(t, from) && day_secs(t) >= day_secs(from) &&
	       day_secs(t) - day_secs(from) <= max;
}

static int
bad_time(const char *what, const struct mk_rtc_time *t)
{
	mk_printf("FAIL: RTC %s: unexpected time ", what);
	print_time(t);
	mk_printf(" weekday %u\n", t->wday);
	return 0;
}

static int
request(enum mk_rtc_op op, const struct mk_rtc_time *t, struct mk_rtc_result *r)
{
	mk_u64 until = mk_ticks + TIMEOUT;

	if (mk_rtc_start(op, t) != 0) {
		mk_printf("FAIL: RTC request %d: client not ready\n", op);
		return 0;
	}
	while (!mk_rtc_done(r)) {
		if (mk_ticks >= until) {
			mk_printf("FAIL: RTC request %d: timeout\n", op);
			return 0;
		}
		mk_udi_run(1);
	}
	if (!r->ok || r->invalid) {
		mk_printf("FAIL: RTC request %d: status %u, time %s\n", op, r->status,
			  r->invalid ? "not valid" : "valid");
		return 0;
	}
	return 1;
}

static int
rtc_base(struct mk_rtc_time *now)
{
	struct mk_rtc_result r;

	if (!request(MK_RTC_GET, 0, &r))
		return 0;
	if (!within(&r.time, &base, BOOT_SECS))
		return bad_time("first read", &r.time);
	*now = r.time;
	mk_printf("RTC read 0 ");
	print_time(now);
	mk_printf("\nPASS: RTC started from the configured time\n");
	passes++;
	return 1;
}

/* The ACPI PM timer of the PIIX4 (00:01.3): 24 bits at 3.579545 MHz. Unlike
 * mk_ticks it loses nothing when the host stalls the guest. */
#define PM_BDF		(1U << 3 | 3)
#define PM_MASK		0xFFFFFFU

static unsigned
pm_ms(mk_u32 from, mk_u32 to)
{
	return (unsigned)((mk_u64)((to - from) & PM_MASK) * 1000 / 3579545);
}

/* Time two or three seconds, from one change of the clock to a later one.
 * A change lies between the start of the last read that showed the old second
 * and the end of the first that showed the new one, so a stall only widens
 * the bounds. Wide bounds are measured again; wrong ones fail. */
static int
rtc_rate(const struct mk_rtc_time *from)
{
	mk_u64 until = mk_ticks + TIMEOUT, ticks = 0;
	unsigned prev = 0, first = 0, secs, min, max;
	mk_u32 port, lo, hi, prev_lo = 0, first_lo = 0, first_hi = 0;
	int reads = 0, started = 0;
	struct mk_rtc_result r;

	if (mk_pci_read(PM_BDF, 0, 4) != 0x71138086U ||
	    !(port = mk_pci_read(PM_BDF, 0x40, 4) & 0xFFC0U)) {
		mk_printf("FAIL: no PIIX4 PM timer to measure the RTC with\n");
		return 0;
	}
	port += 8;
	for (; mk_ticks < until; mk_udi_run(10)) {
		lo = mk_inl((mk_u16)port);
		if (!request(MK_RTC_GET, 0, &r))
			return 0;
		hi = mk_inl((mk_u16)port);
		secs = day_secs(&r.time);
		if (!within(&r.time, from, 600) || (reads && secs < prev))
			return bad_time("rate", &r.time);
		if (reads++ && secs != prev) {
			/* The PM timer wraps after 4.6 s. */
			if (started && secs - first >= 2 && secs - first <= 3) {
				min = pm_ms(first_hi, prev_lo);
				max = pm_ms(first_lo, hi);
				if (max - min <= 500) {
					int ok = min <= (secs - first) * 1000 + 10 &&
						 max + 10 >= (secs - first) * 1000;

					mk_printf("%s: RTC advanced %u s in %u-%u ms by the PM timer "
						  "(%lu ticks)\n", ok ? "PASS" : "FAIL", secs - first,
						  min, max, mk_ticks - ticks);
					passes += ok;
					return ok;
				}
			}
			if (!started || secs - first >= 2) {
				started = 1;
				first = secs;
				first_lo = prev_lo;
				first_hi = hi;
				ticks = mk_ticks;
			}
		}
		prev = secs;
		prev_lo = lo;
	}
	mk_printf("FAIL: RTC rate: no measurement\n");
	return 0;
}

/* Set the clock just before a leap day and read it across midnight. */
static int
rtc_leap_day(void)
{
	static const struct mk_rtc_time before = {2028, 2, 28, 23, 59, 57, 1};
	static const struct mk_rtc_time after = {2028, 2, 29, 0, 0, 0, 2};
	mk_u64 until;
	struct mk_rtc_result r;
	int seen = 0;

	if (!request(MK_RTC_SET, &before, &r))
		return 0;
	until = mk_ticks + TIMEOUT;
	while (mk_ticks < until) {
		if (!request(MK_RTC_GET, 0, &r))
			return 0;
		if (within(&r.time, &before, 2)) {
			seen = 1;
		} else if (seen && within(&r.time, &after, LATE_SECS)) {
			mk_printf("RTC read 1 ");
			print_time(&r.time);
			mk_printf("\nPASS: RTC set, and rolled over to 29 February\n");
			passes++;
			return 1;
		} else {
			return bad_time("leap day", &r.time);
		}
		mk_udi_run(10);
	}
	mk_printf("FAIL: RTC set: no rollover\n");
	return 0;
}

/* An alarm across the end of a year fires once, and not before its time. */
static int
rtc_alarm(void)
{
	static const struct mk_rtc_time eve = {2027, 12, 31, 23, 59, 57, 5};
	static const struct mk_rtc_time target = {2028, 1, 1, 0, 0, 1, 6};
	struct mk_rtc_result r, event;
	mk_u64 until, start;

	if (mk_rtc_events(&event)) {
		mk_printf("FAIL: RTC event before any alarm was set\n");
		return 0;
	}
	if (!request(MK_RTC_SET, &eve, &r))
		return 0;
	start = mk_ticks;
	if (!request(MK_RTC_SET_ALARM, &target, &r) || !request(MK_RTC_GET_ALARM, 0, &r))
		return 0;
	if (!r.armed || !within(&r.time, &target, 0))
		return bad_time("armed alarm", &r.time);
	until = mk_ticks + TIMEOUT;
	while (!mk_rtc_events(&event)) {
		if (mk_ticks >= until) {
			mk_printf("FAIL: RTC alarm: timeout\n");
			return 0;
		}
		mk_udi_run(1);
	}
	start = mk_ticks - start;
	if (!event.ok || event.invalid || !within(&event.time, &target, LATE_SECS))
		return bad_time("alarm event", &event.time);
	if (!request(MK_RTC_GET_ALARM, 0, &r))
		return 0;
	mk_udi_run(1500);
	if (r.armed || mk_rtc_events(&event) != 1) {
		mk_printf("FAIL: RTC alarm: still armed or fired again\n");
		return 0;
	}
	mk_printf("PASS: RTC alarm fired once at ");
	print_time(&event.time);
	mk_printf(" after %lu ticks\n", start);
	passes++;
	return 1;
}

/* ------------------------------------------------------------------------- */

static int
run(void)
{
	mk_u64 kbd, mouse;
	struct mk_rtc_time now;
	struct mk_input e;

	if (!attach())
		return 0;
	mk_udi_report();
	kbd = mk_irq_count(KBD_IRQ);
	mouse = mk_irq_count(MOUSE_IRQ);
	if (!rtc_base(&now) || !input_round(0) || !rtc_rate(&now) ||
	    !rtc_leap_day() || !input_round(1) || !rtc_alarm())
		return 0;

	/* Nothing may follow the last release. */
	mk_udi_run(50);
	if (mk_input_read(&e)) {
		mk_printf("FAIL: PC trailing input event\n");
		return 0;
	}
	/* Scan code set 2: 1 byte down, 2 up. IntelliMouse packets: 4 bytes. */
	return irq_check(KBD_IRQ, "keyboard", kbd, 2 * (1 + 2)) &&
	       irq_check(MOUSE_IRQ, "mouse", mouse, 2 * (4 + 4));
}

int
mk_pc_tests(void)
{
	int failed = !run();

	mk_printf("MK PC RESULT: %d passed, %d failed\n", passes, failed);
	return failed;
}
