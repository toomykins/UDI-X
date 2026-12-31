/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_sifive_wdt on sifive_e. The model counts in virtual time and tells QMP when
 * it expires. */
#include <udi.h>
#define UDI_X_WDT_VERSION 0x091
#include <udi_x_wdt.h>
#include "sifive.h"
#include "mk_wdt.h"

#define CFG	0x00
#define COUNT	0x08
#define FEED	0x18
#define KEY	0x1c
#define CMP	0x20
#define CAUSE	0x144
#define RUNNING	0x1100u		/* CFG: count always, and reset */
#define LFCLK	32768u

struct answer { unsigned status, running, timeout_ms, boot_status; int left_ms; };

static struct answer request(unsigned op, unsigned ms)
{
	struct mk_wdt_result r;

	if (mk_wdt(0, op, ms, &r) >= MK_WDT_TIMEOUT)
		qt_fatal("request %u is not completed", op);
	return (struct answer){ .status = r.status, .running = !!(r.flags & UDI_X_WDT_F_RUNNING), .timeout_ms = r.timeout_ms,
				.boot_status = r.boot_status,
				.left_ms = r.flags & UDI_X_WDT_F_TIME_LEFT ? (int)r.left_ms : -1 };
}

/* The driver and its client are bound. The client leaves the watchdog as it is
 * when it goes, or else it would send a STOP first. */
static bool bound(struct mk_wdt_info *info)
{
	mk_wdt_keep(0, 1);
	return qt_bound("sfwdt") == 1 && mk_wdt_units() == 1 && mk_wdt_info(0, info);
}

static bool running(const struct mk_wdt_info *info) { return info->flags & UDI_X_WDT_F_RUNNING; }

static void on_expiry(const char *action)
{
	qt_qmp("{\"execute\": \"set-action\", \"arguments\": {\"watchdog\": \"%s\"}}", action);
}

/* What the hardware does with one of its writes from outside the driver. */
static void locked_write(unsigned offset, uint32_t value)
{
	POKE(KEY, 0x51f15e);
	POKE(offset, value);
}

/* The next expiry comes so long after the given time. */
static void expires(uint64_t since, unsigned ms)
{
	bool fired = QT_WAIT(qt_qmp_event("WATCHDOG"), ms + 1000);
	unsigned us = (unsigned)((qt_now() - since) / 1000);

	qt_check(fired && us >= ms * 1000 && us <= ms * 1000 + 11000, "it expires after %u.%03u ms", us / 1000, us % 1000);
}

/* Where a chip would have been reset, the model expires again with every write.
 * QEMU holds back events that come within a second of the last. */
static void settle(void)
{
	request(UDI_X_WDT_STOP, 0);
	qt_run(2200000);
	while (qt_qmp_event("WATCHDOG"))
		;
}

void wdt_run(void)
{
	/* Ticks of 1/32768 s, rounded up and divided until 16 bits are enough.
	 * The model drops the fraction of a tick whenever it looks at its
	 * counter. In qtest's exact time it then stays one tick short for ever,
	 * unless the time is a multiple of 64 ticks. So only those are waited
	 * for. */
	static const struct { unsigned ask, get, scale, cmp; bool wait; } timeouts[] = {
		{ 1, 10, 0, 328, false }, { 41, 41, 0, 1344, true }, { 500, 500, 0, 16384, true },
		{ 1875, 1875, 0, 61440, true }, { 1999, 1999, 0, 65504, false }, { 2000, 2000, 1, 32768, true },
		{ 30000, 30000, 4, 61440, true }, { 30001, 30001, 4, 61443, false },
		{ 3600000, 3600000, 11, 57600, false }, { 65535000, 65535000, 15, 65535, false },
	};
	struct mk_wdt_info info;
	struct answer s;
	uint64_t start;
	unsigned i;

	if (!qt_check(bound(&info), "the driver and its client are bound"))
		return;
	qt_check(info.min_ms == 10 && info.max_ms == 65535000 && !running(&info), "stopped, %u to %u ms", info.min_ms,
		 info.max_ms);
	qt_check(info.boot_status == UDI_X_WDT_BOOT_POWER_ON, "the last reset was a power-on");
	s = request(UDI_X_WDT_GET_STATUS, 0);
	qt_check(s.status == UDI_OK && !s.running && !s.timeout_ms, "no time is known");
	on_expiry("none");

	for (i = 0; i < sizeof timeouts / sizeof *timeouts; i++) {
		start = qt_now();
		s = request(UDI_X_WDT_START, timeouts[i].ask);
		qt_check(s.status == UDI_OK && s.running && s.timeout_ms == timeouts[i].get &&
			 REG(CFG) == (RUNNING | timeouts[i].scale) && REG(CMP) == timeouts[i].cmp,
			 "START %u ms: %u ms, CFG %x, comparator %u", timeouts[i].ask, s.timeout_ms, REG(CFG), REG(CMP));
		if (!timeouts[i].wait)
			continue;
		expires(start, timeouts[i].get);
		qt_check(qt_line_level(1) && !qt_interrupts(NULL), "with an interrupt, which nobody takes");
		settle();
	}
	qt_check(request(UDI_X_WDT_START, 65535001).status == UDI_STAT_NOT_UNDERSTOOD &&
		 request(UDI_X_WDT_SET_TIMEOUT, 65535001).status == UDI_STAT_NOT_UNDERSTOOD &&
		 request(UDI_X_WDT_SET_TIMEOUT, 0).status == UDI_STAT_NOT_UNDERSTOOD &&
		 request(6, 0).status == UDI_STAT_NOT_SUPPORTED && REG(CMP) == 65535, "impossible requests are refused");

	request(UDI_X_WDT_START, 2000);
	for (i = 0; i < 5; i++) {
		qt_run(1500000);
		s = request(UDI_X_WDT_GET_STATUS, 0);
		if (i == 0)
			qt_check(s.left_ms >= 480 && s.left_ms <= 500, "%d ms are left", s.left_ms);
		if (!qt_fault("no-ping"))
			request(UDI_X_WDT_PING, 0);
	}
	qt_check(!qt_qmp_event("WATCHDOG"), "it does not expire while it is pinged");
	start = qt_now();
	s = request(UDI_X_WDT_SET_TIMEOUT, 750);
	qt_check(s.status == UDI_OK && s.running && s.timeout_ms == 750, "a new time while it runs");
	expires(start, 750);
	settle();

	request(UDI_X_WDT_START, 1000);
	s = request(UDI_X_WDT_STOP, 0);
	qt_check(s.status == UDI_OK && !s.running && !(REG(CFG) & 0x3f00), "STOP");
	qt_run(3000000);
	qt_check(!qt_qmp_event("WATCHDOG"), "a stopped watchdog does not expire");
	s = request(UDI_X_WDT_SET_TIMEOUT, 3000);
	qt_check(s.status == UDI_OK && !s.running && s.timeout_ms == 3000 && !(REG(CFG) & 0x3f00), "a new time does not start it");

	/* By the rules of udi_x_wdt it goes on without a client. The next
	 * driver finds it running. */
	s = request(UDI_X_WDT_START, 0);
	qt_check(s.status == UDI_OK && s.timeout_ms == 3000, "START keeps the time");
	qt_unbind("sfwdt");
	qt_inject(DEVICE->name, 0, CAUSE, 0x200, 1);
	qt_rescan();
	i = bound(&info);
	s = request(UDI_X_WDT_GET_STATUS, 0);
	qt_check(i && running(&info) && s.running && s.timeout_ms == 3000 && s.left_ms > 2900, "after a new bind it still runs");
	qt_check(info.boot_status == UDI_X_WDT_BOOT_WATCHDOG && s.boot_status == UDI_X_WDT_BOOT_WATCHDOG,
		 "the driver tells that the last reset was a watchdog's");
	start = qt_now();
	request(UDI_X_WDT_PING, 0);
	qt_unbind("sfwdt");
	expires(start, 3000);
}

/* Told that the clock runs at 32000 Hz, the driver takes 320 ticks for 10 ms,
 * which are 9.8 in fact. */
void wdt_reset(void)
{
	struct answer s;
	uint64_t start = qt_now();
	bool fired;
	unsigned us;
	struct mk_wdt_info info;

	qt_check(bound(&info) && info.max_ms == 67107840, "the clock's rate changes the limit");
	s = request(UDI_X_WDT_RESET_NOW, 0);
	qt_check(s.status == UDI_OK && s.timeout_ms == 10 && REG(CMP) == 320, "RESET_NOW sets the shortest time");
	fired = QT_WAIT(qt_qmp_event("RESET"), 1000);
	us = (unsigned)((qt_now() - start) / 1000);
	qt_check(fired && us >= 9765 && us < 11000, "the machine is reset after %u us", us);
	qt_check(!(REG(CFG) & RUNNING), "and the watchdog has stopped");
}

void wdt_errors(void)
{
	struct mk_wdt_result r;
	struct mk_wdt_info info;
	struct answer s;

	qt_check(bound(&info), "the driver and its client are bound");
	on_expiry("none");
	s = request(UDI_X_WDT_START, 0);
	qt_check(s.status == UDI_OK && s.timeout_ms == 60000 && s.running, "START without a time takes a minute");
	qt_inject(DEVICE->name, 0, CMP, 7, 1);
	qt_check(request(UDI_X_WDT_SET_TIMEOUT, 5000).status == UDI_STAT_HW_PROBLEM, "a time that does not stay is noticed");
	qt_inject(DEVICE->name, 0, CFG, 0, 1);
	qt_check(request(UDI_X_WDT_START, 5000).status == UDI_STAT_HW_PROBLEM, "so is a watchdog that does not start");
	qt_inject(DEVICE->name, 0, CFG, 0xffffffff, 1);
	qt_check(request(UDI_X_WDT_GET_STATUS, 0).status == UDI_STAT_HW_PROBLEM, "or that is gone");
	request(UDI_X_WDT_STOP, 0);
	qt_unbind("sfwdt");

	/* The reset leaves these bits undefined, or somebody uses the watchdog
	 * as a timer: then it is not running as such. */
	locked_write(CMP, 40000);
	locked_write(CFG, 0x1203);
	qt_inject(DEVICE->name, 0, CAUSE, 0x100, 1);
	qt_rescan();
	qt_check(bound(&info) && !running(&info) && info.boot_status == UDI_X_WDT_BOOT_OTHER,
		 "a periodic timer is not a running watchdog");
	s = request(UDI_X_WDT_GET_STATUS, 0);
	qt_check(s.status == UDI_OK && !s.running && REG(CFG) == 0x1203 && REG(CMP) == 40000, "and is left alone");
	s = request(UDI_X_WDT_START, 200);
	qt_check(s.status == UDI_OK && REG(CFG) == RUNNING, "until somebody starts the watchdog");
	request(UDI_X_WDT_STOP, 0);

	/* Requests when the driver goes away. */
	mk_wdt_start(0, 1, UDI_X_WDT_START, 60000);
	qt_poll();
	qt_unbind("sfwdt");
	qt_check(mk_wdt_done(0, 1, &r) && (r.status == UDI_OK || r.status == UDI_STAT_TERMINATED), "unbind answers a request: %u",
		 r.status);
	qt_inject(DEVICE->name, 0, CFG, 0xffffffff, 1);
	qt_rescan();
	qt_check(!qt_bound("sfwdt") && !qt_injections_left(), "registers that read as ones are refused");
	locked_write(CFG, 0);
}

/* Asleep, nobody can feed the watchdog. */
void wdt_suspend(void)
{
	struct mk_wdt_result r;
	struct mk_wdt_info info;
	struct answer s;
	unsigned i, sent = 0, busy = 0, terminated = 0;
	uint64_t start;

	if (!qt_check(bound(&info), "the driver and its client are bound"))
		return;
	on_expiry("none");
	qt_check(mk_wdt_power(0, 0) == UDI_OK && mk_wdt_power(0, 1) == UDI_OK && !(REG(CFG) & 0x3f00),
		 "suspend and resume do not start a watchdog that is off");
	s = request(UDI_X_WDT_START, 2000);
	qt_check(s.status == UDI_OK && REG(CFG) == (RUNNING | 1), "it runs, with 2 s");
	qt_run(1500000);
	qt_check(mk_wdt_power(0, 0) == UDI_OK && !(REG(CFG) & 0x3f00), "suspend stops it");
	mk_wdt_start(0, 1, UDI_X_WDT_GET_STATUS, 0);
	qt_run(5000000);
	qt_check(!qt_qmp_event("WATCHDOG") && !mk_wdt_done(0, 1, &r), "it does not expire, and a request waits");
	/* The chip may have lost its registers. */
	locked_write(CMP, 7);
	start = qt_now();
	qt_check(mk_wdt_power(0, 1) == UDI_OK && REG(CFG) == (RUNNING | 1) && REG(CMP) == 32768, "resume starts it again");
	qt_check(QT_WAIT(mk_wdt_done(0, 1, &r), 10) && r.status == UDI_OK && r.timeout_ms == 2000 &&
		 r.flags == (UDI_X_WDT_F_RUNNING | UDI_X_WDT_F_TIME_LEFT) && r.left_ms > 1900 && r.left_ms <= 2000,
		 "and the request is answered: %u ms are left", r.left_ms);
	expires(start, 2000);
	settle();

	qt_inject(DEVICE->name, 0, CFG, 0xffffffff, 1);
	qt_check(mk_wdt_power(0, 0) != UDI_OK && !qt_injections_left() && request(UDI_X_WDT_GET_STATUS, 0).status == UDI_OK,
		 "a suspend that fails is reported, and the driver works on");
	mk_wdt_power(0, 0);
	for (i = 0; i < MK_WDT_SLOTS; i++)
		sent += !mk_wdt_start(0, (int)i, UDI_X_WDT_START, 1000);
	while (qt_poll())
		;
	for (i = 0; i < MK_WDT_SLOTS; i++)
		busy += mk_wdt_done(0, (int)i, &r) && r.status == UDI_STAT_BUSY;
	qt_unbind("sfwdt");
	for (i = 0; i < MK_WDT_SLOTS; i++)
		terminated += mk_wdt_done(0, (int)i, &r) && r.status == UDI_STAT_TERMINATED;
	qt_check(sent == MK_WDT_SLOTS && busy == MK_WDT_SLOTS - 8 && terminated == 8 && !(REG(CFG) & 0x3f00),
		 "unbind while suspended: %u requests are terminated, %u were too many", terminated, busy);
}

/* Boards described wrongly. */
#define AON(name_, size_, clock) { .name = name_, .compatible = { "sifive,aon0" }, \
	.regs = { { .base = FE310_AON, .size = size_, .widths = 4 } }, .attrs = { QT_U32("plat_clock_frequency", clock) } }
const struct qt_device aon_fast = AON("aon", 0x1000, 32000), aon_cut = AON("cut", 0x100, LFCLK), aon_slow = AON("slow", 0x1000, 999);

void wdt_choice(void)
{
	struct mk_wdt_info info;

	qt_check(bound(&info), "too few registers and a clock of 999 Hz are refused");
	qt_check(request(UDI_X_WDT_START, 60000).status == UDI_OK && request(UDI_X_WDT_STOP, 0).status == UDI_OK,
		 "the right one works");
}
