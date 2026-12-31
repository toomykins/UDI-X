/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_m48t59 against the four battery-backed RAMs of QEMU: the M48T59 of sun4u
 * (sysbus-m48t59), the M48T08 of a SPARCstation 5 (sysbus-m48t08), the M48T59
 * behind I/O ports of a PReP machine (isa-m48t59) and the DS1225Y of a MIPS
 * Magnum (ds1225y). QEMU puts data that this test knows into each of them.
 */
#include <string.h>
#include <time.h>
#include <udi.h>
#include "qtest.h"
#include "mk_rtc.h"
#include "mk_gio.h"

#define MAC		"52:54:00:c1:0c:59"
#define PROM_ENV	"udi-test=battery backed"

#define CONTROL		0x1ff8
#define SECONDS		0x1ff9
#define MONTH		0x1ffe
#define YEAR		0x1fff

/* ---- boards ------------------------------------------------------------------ */

#define SUN4U_CONFIG	0x1fe01000000
#define SUN4U_NVRAM	0x1fe02002000		/* I/O address 0x2000 of PCI bus A */
#define SS5_NVRAM	0x71200000
#define PREP_PORTS	0x80000074		/* I/O port 0x74 */
#define JAZZ_NVRAM	0x80009000

/* As the firmware does: open the bridge to bus A for I/O 0x2000 to 0x3fff. */
static void open_bus_a(void)
{
	const uint64_t bridge = SUN4U_CONFIG + (9 << 8);

	qt_write(bridge + 0x30, 4, QT_LITTLE, 0);
	qt_write(bridge + 0x1c, 2, QT_LITTLE, 0x3020);
	qt_write(bridge + 0x04, 2, QT_LITTLE, 3);
}

static const struct qt_board sun4u = { .name = "sun4u", .qemu = "sparc64", .machine = "sun4u", .setup = open_bus_a };
static const struct qt_board ss5 = { .name = "SS-5", .qemu = "sparc", .machine = "SS-5" };
static const struct qt_board prep = { .name = "40p", .qemu = "ppc", .machine = "40p" };
static const struct qt_board magnum = { .name = "magnum", .qemu = "mips64el", .machine = "magnum" };

#define DEVICE(variable, compat, address, length) \
	static const struct qt_device variable = { \
		.name = "nvram", .compatible = { compat }, \
		.regs = { { .base = address, .size = length, .widths = 1 } } }
DEVICE(sun4u_nvram, "mk48t59", SUN4U_NVRAM, 0x2000);
DEVICE(ss5_nvram, "mk48t08", SS5_NVRAM, 0x2000);
DEVICE(prep_nvram, "st,m48t59", PREP_PORTS, 4);
DEVICE(jazz_nvram, "dallas,ds1225y", JAZZ_NVRAM, 0x2000);
DEVICE(no_chip, "st,m48t59", 0x80000300, 4);		/* nothing decodes these ports */
DEVICE(half_chip, "mk48t08", SS5_NVRAM, 0x1000);

/* ---- the chip, past the driver -------------------------------------------------- */

static bool behind_ports(void) { return qt_case->board == &prep; }
static uint64_t base(void) { return qt_case->devices[0]->regs[0].base; }

static uint8_t peek(unsigned at)
{
	if (!behind_ports())
		return (uint8_t)qt_read(base() + at, 1, QT_BIG);
	qt_write(PREP_PORTS, 1, QT_BIG, at & 0xff);
	qt_write(PREP_PORTS + 1, 1, QT_BIG, at >> 8);
	return (uint8_t)qt_read(PREP_PORTS + 3, 1, QT_BIG);
}

static void poke(unsigned at, uint8_t value)
{
	if (!behind_ports()) {
		qt_write(base() + at, 1, QT_BIG, value);
		return;
	}
	qt_write(PREP_PORTS, 1, QT_BIG, at & 0xff);
	qt_write(PREP_PORTS + 1, 1, QT_BIG, at >> 8);
	qt_write(PREP_PORTS + 3, 1, QT_BIG, value);
}

/* ---- the clock --------------------------------------------------------------------- */

static struct mk_rtc_result request(enum mk_rtc_op op, const struct mk_rtc_time *t)
{
	struct mk_rtc_result r = { 0 };

	if (mk_rtc_start(op, t) || !QT_WAIT(mk_rtc_done(&r), 1000))
		qt_fatal("clock request %d is not completed", op);
	return r;
}

/* When a time is set, the model counts from the clock of the host. So does the
 * test then (clock=host), and allows for this many seconds. */
#define SLACK	40

static bool reads(struct mk_rtc_time t, unsigned slack)
{
	struct mk_rtc_result r = request(MK_RTC_GET, NULL);

	qt_log("%u-%02u-%02u %02u:%02u:%02u, day %u of the week%s", r.time.year, r.time.month, r.time.day,
	       r.time.hour, r.time.min, r.time.sec, r.time.wday, r.invalid ? ", invalid" : "");
	return r.ok && !r.invalid && r.time.year == t.year && r.time.month == t.month && r.time.day == t.day &&
	       r.time.hour == t.hour && r.time.min == t.min && r.time.sec >= t.sec && r.time.sec <= t.sec + slack &&
	       r.time.wday == t.wday;
}

static unsigned bcd(unsigned v) { return v / 10 << 4 | v % 10; }

/* The registers from the seconds on hold t. The weekday is the model's own. */
static bool holds(const struct mk_rtc_time *t, unsigned year_register)
{
	unsigned sec = peek(SECONDS);

	return sec >= bcd(t->sec) && sec <= bcd(t->sec + SLACK) &&
	       peek(0x1ffa) == bcd(t->min) && peek(0x1ffb) == bcd(t->hour) &&
	       peek(0x1ffd) == bcd(t->day) && peek(MONTH) == bcd(t->month) && peek(YEAR) == bcd(year_register);
}

/* The model's clock goes on between the writes to its registers. For three
 * seconds of the host's clock, set the last second of a year, so that some of
 * the carries fall in between. */
static void last_second(void)
{
	const struct mk_rtc_time t = { 2027, 12, 31, 23, 59, 59, 5 };
	const time_t end = time(NULL) + 4;
	unsigned n = 0, bad = 0;

	while (time(NULL) < end) {
		bad += !request(MK_RTC_SET, &t).ok;
		n++;
	}
	qt_check(!bad, "the last second of a year is set %u times, %u of them wrong", n, bad);
}

static void times(void)
{
	const unsigned first = behind_ports() ? 1970 : 1968;
	/* No second is above 59 - SLACK. The 31st and the leap day show whether
	 * the day survives the month that was there before. */
	const struct mk_rtc_time set[] = {
		{ 2027, 1, 31, 0, 0, 0, 0 }, { 2028, 2, 29, 12, 34, 16, 2 }, { 2026, 12, 31, 9, 8, 7, 4 },
		{ first, 2, 28, 1, 2, 3, behind_ports() ? 6 : 3 },
		{ first + 99, 12, 31, 23, 59, 10, behind_ports() ? 2 : 6 },
	};
	const struct mk_rtc_time bad[] = {
		{ 2027, 2, 29, 0, 0, 0, 1 }, { 2027, 13, 1, 0, 0, 0, 1 }, { 2027, 1, 1, 24, 0, 0, 5 },
		{ 2027, 0, 1, 0, 0, 0, 1 }, { 2027, 1, 0, 0, 0, 0, 1 }, { 2027, 1, 1, 0, 60, 0, 1 },
		{ first - 1, 12, 31, 0, 0, 0, 5 }, { first + 100, 1, 1, 0, 0, 0, 0 },
	};
	const struct mk_rtc_time start = { 2026, 7, qt_fault("other-day") ? 5 : 4, 17, 6, 5, 6 };
	struct mk_rtc_result r;
	unsigned i, refused = 0;

	qt_check(reads(start, SLACK), "the time is the one QEMU started with");
	for (i = 0; i < sizeof set / sizeof *set; i++) {
		unsigned year = behind_ports() ? set[i].year % 100 : set[i].year - 1968;

		r = request(MK_RTC_SET, &set[i]);
		qt_check(r.ok && holds(&set[i], year), "%u-%u-%u is in the registers, the year as %02x", set[i].year,
			 set[i].month, set[i].day, peek(YEAR));
		qt_check(reads(set[i], SLACK), "and read back");
	}
	qt_check(!(peek(CONTROL) & 0x40), "the registers are not held");

	request(MK_RTC_SET, &set[2]);
	for (i = 0; i < sizeof bad / sizeof *bad; i++)
		refused += request(MK_RTC_SET, &bad[i]).status == UDI_STAT_INVALID_STATE;
	qt_check(refused == i && reads(set[2], SLACK), "%u impossible times are refused", refused);
	qt_check(request(MK_RTC_SET_ALARM, &set[0]).status == UDI_STAT_NOT_SUPPORTED, "so is an alarm");

	last_second();
	/* The model keeps the lower five bits, and always sets the highest of them. */
	poke(CONTROL, 0x0a);
	r = request(MK_RTC_SET, &set[1]);
	qt_check(r.ok && (peek(CONTROL) & 0x1f) == 0x1a && reads(set[1], SLACK) && (peek(CONTROL) & 0x1f) == 0x1a,
		 "the calibration is kept");

	poke(SECONDS, 0x80);
	r = request(MK_RTC_GET, NULL);
	qt_check(r.ok && r.invalid, "a stopped clock is marked invalid");
	r = request(MK_RTC_SET, &set[1]);
	qt_check(r.ok && !(peek(SECONDS) & 0x80) && reads(set[1], SLACK), "setting it starts it");
}

/* Two seconds before a carry. Nothing is set here, so the clock can follow the
 * virtual time (clock=vm) and is exact. */
#define CENTURY	"1999-12-31T23:59:58"
#define LEAP	"2028-02-28T23:59:58"
static void ticks(void)
{
	const bool leap = !strncmp(qt_case->args[1], "base=" LEAP, 5 + strlen(LEAP));
	struct mk_rtc_time before = { 1999, 12, 31, 23, 59, 58, 5 }, after = { 2000, 1, 1, 0, 0, 0, 6 };

	if (leap) {
		before = (struct mk_rtc_time){ 2028, 2, 28, 23, 59, 58, 1 };
		after = (struct mk_rtc_time){ 2028, 2, 29, 0, 0, 0, 2 };
	}
	if (qt_fault("late"))
		qt_run(1000000);
	qt_check(reads(before, 0), "2 seconds before midnight");
	qt_run(1000000);
	before.sec++;
	qt_check(reads(before, 0), "1 second before");
	qt_run(1000000);
	qt_check(reads(after, 0), "midnight");
	qt_run(3000000);
	after.sec = 3;
	qt_check(reads(after, 0), "and 3 seconds after");
}

/* The model cannot do this. The injected value replaces what a register gives,
 * which needs an address for each. */
static void clock_errors(void)
{
	const struct mk_rtc_time t = { 2027, 1, 1, 10, 20, 10, 5 };
	struct mk_rtc_result r = request(MK_RTC_SET, &t);

	qt_check(r.ok, "the clock is set");
	qt_inject("nvram", 0, SECONDS, 0x59, 1);
	qt_check(reads(t, SLACK) && !qt_injections_left(), "seconds that change during a read are read again");
	qt_inject("nvram", 0, MONTH, 0x1a, 1);
	r = request(MK_RTC_GET, NULL);
	qt_check(r.ok && r.invalid && !qt_injections_left(), "a month that is not BCD is invalid");
	qt_inject("nvram", 0, YEAR, 0x99, 1);
	r = request(MK_RTC_SET, &t);
	qt_check(!r.ok && r.status == UDI_STAT_HW_PROBLEM && !qt_injections_left(),
		 "a clock that does not take the time is an error");
	qt_check(reads(t, SLACK), "and the next request works");
	qt_inject("nvram", 0, CONTROL, 0xff, 4);
	r = request(MK_RTC_GET, NULL);
	qt_inject("nvram", 0, CONTROL, 0, 0);
	qt_check(!r.ok && r.status == UDI_STAT_HW_PROBLEM, "so is one whose control register does not answer");
	qt_check(reads(t, SLACK), "and again the next request works");
}

/* ---- the RAM ------------------------------------------------------------------------- */

static uint8_t shadow[0x2000], data[0x2000];

/* Read all of it through the driver, and compare with the chip itself. */
static bool same(unsigned size)
{
	unsigned i, differ = 0;

	memset(data, 0x5a, sizeof data);
	if (mk_gio(0, UDI_GIO_OP_READ, 0, data, size, 1000) != UDI_OK)
		return false;
	for (i = 0; i < size; i++)
		differ += data[i] != peek(i);
	return !differ;
}

static bool contains(const char *text, unsigned size)
{
	return memmem(data, size, text, strlen(text)) != NULL;
}

static void ram(unsigned size)
{
	static const struct { unsigned at, length; } write[] = { { 0x101, 1 }, { 0x1ff, 2 }, { 0x3fd, 1027 }, { 0, 256 } };
	uint8_t value[1027], after = peek(size < 0x2000 ? size : 0);
	unsigned i, k, status;

	qt_check(mk_gio_units() == 1 && mk_gio_size(0) == size, "the RAM has 0x%lx bytes", mk_gio_size(0));
	qt_check(same(size), "all of them are read");
	memcpy(shadow, data, size);
	for (i = 0; i < sizeof write / sizeof *write; i++) {
		qt_pattern(value, write[i].length, i + 1);
		memcpy(shadow + write[i].at, value, write[i].length);
		status = mk_gio(0, UDI_GIO_OP_WRITE, write[i].at, value, write[i].length, 1000);
		for (k = 0; k < size && peek(k) == shadow[k]; k++)
			;
		qt_check(status == UDI_OK && k == size, "%u bytes written at 0x%x, and no others", write[i].length,
			 write[i].at);
	}
	qt_pattern(value, 5, 77);
	memcpy(shadow + size - 5, value, 5);
	status = mk_gio(0, UDI_GIO_OP_WRITE, size - 5, value, 5, 1000);
	qt_check(status == UDI_OK && peek(size - 1) == value[4] && peek(size - 5) == value[0], "the last 5 bytes");
	if (qt_fault("changed-byte"))
		poke(0x234, (uint8_t)~peek(0x234));
	status = mk_gio(0, UDI_GIO_OP_READ, 0x201, data, 0x133, 1000);
	qt_check(status == UDI_OK && !memcmp(data, shadow + 0x201, 0x133), "part of it is read");

	status = mk_gio(0, UDI_GIO_OP_WRITE, size, value, 1, 1000);
	qt_check(status == UDI_STAT_NOT_UNDERSTOOD, "a write after the end is refused");
	status = mk_gio(0, UDI_GIO_OP_WRITE, size - 1, value, 2, 1000);
	qt_check(status == UDI_STAT_NOT_UNDERSTOOD && peek(size - 1) == value[4], "so is one across it");
	status = mk_gio(0, UDI_GIO_OP_READ, 1ul << 32, data, 1, 1000);
	qt_check(status == UDI_STAT_NOT_UNDERSTOOD, "and a read far behind it");
	qt_check(size == 0x2000 || peek(size) == after, "the registers there did not change");
	status = mk_gio(0, UDI_GIO_OP_DIAG_ENABLE, 0, NULL, 0, 1000);
	qt_check(status == UDI_STAT_NOT_SUPPORTED, "another operation is refused");
}

static void write_protected(void)
{
	uint8_t value[300];

	qt_pattern(value, sizeof value, 9);
	qt_inject("nvram", 0, 0x704, (uint8_t)~value[4], 1);
	qt_check(mk_gio(0, UDI_GIO_OP_WRITE, 0x700, value, sizeof value, 1000) == UDI_STAT_DATA_ERROR,
		 "RAM that keeps its old data is an error");
	qt_check(mk_gio(0, UDI_GIO_OP_WRITE, 0x700, value, sizeof value, 1000) == UDI_OK, "the next write works");
}

/* ---- both --------------------------------------------------------------------------------- */

static uint8_t many[6][0x1ff0];

static unsigned start_reads(unsigned n)
{
	unsigned i, started = 0;

	for (i = 0; i < n; i++)
		started += !mk_gio_start(0, (int)i, UDI_GIO_OP_READ, 0, many[i], sizeof many[i]);
	return started;
}

/* The clock answers while the RAM is being read. */
static void turns(void)
{
	struct mk_rtc_result r = { 0 };
	unsigned status, i, good = 0, ram_first = 0;
	unsigned long actual;

	qt_check(start_reads(2) == 2 && !mk_rtc_start(MK_RTC_GET, NULL), "two long reads and one of the clock");
	while (!mk_rtc_done(&r) && qt_poll())
		;
	for (i = 0; i < 2; i++)
		if (mk_gio_done(0, (int)i, &status, &actual))
			ram_first++;
	qt_check(r.ok && !ram_first, "the clock answers first");
	for (i = 0; i < 2; i++)
		good += QT_WAIT(mk_gio_done(0, (int)i, &status, &actual), 1000) && status == UDI_OK &&
			actual == sizeof many[i] && !memcmp(many[i], data, sizeof many[i]);
	qt_check(good == 2, "both reads are complete");
}

/* Unbind with requests outstanding, and bind again. */
static void unbind(unsigned size, bool has_clock)
{
	unsigned i, status = ~0u, ended = 0, read = 0, first;
	unsigned long actual;

	qt_check(same(size), "the RAM is read once more");
	if (has_clock)
		turns();
	qt_check(start_reads(6) == 6, "six reads are started");
	qt_run(QT_WAIT(mk_gio_done(0, 0, &status, &actual), 1000) ? 200 : 0);
	first = status == UDI_OK;
	qt_unbind("udi_m48t59");
	for (i = 1; i < 6; i++)
		if (mk_gio_done(0, (int)i, &status, &actual)) {
			ended += status == UDI_STAT_TERMINATED;
			read += status == UDI_OK;
		}
	qt_check(first && ended == 5 && !read, "the first is complete, unbinding ends the other %u", ended);
	qt_check(!qt_bound("udi_m48t59") && !mk_gio_units(), "nothing is bound");

	if (has_clock) {
		struct mk_rtc_result r = { 0 };

		qt_rescan();
		qt_check(start_reads(1) == 1 && !mk_rtc_start(MK_RTC_GET, NULL), "a read is started, and one of the clock");
		/* The clock's gets to the driver after its client's unbind. */
		qt_unbind("udi_m48t59");
		qt_check(mk_rtc_done(&r) && r.status == UDI_STAT_TERMINATED &&
			 mk_gio_done(0, 0, &status, &actual) && status == UDI_STAT_TERMINATED, "unbinding ends the read, and refuses the late request of the clock");
	}
	qt_rescan();
	qt_check(qt_bound("udi_m48t59") == 1 && QT_WAIT(mk_gio_units() == 1, 1000) && same(size),
		 "bound again, it finds the same data");
}

static void bound(void)
{
	qt_check(qt_bound("udi_m48t59") == 1 && mk_rtc_ready(), "the driver and the clock's client are bound");
	times();
}

/* The identity at the end of a Sun's RAM: format, machine, MAC address, date,
 * serial number and the exclusive or of these. */
static void sun(unsigned size)
{
	static const uint8_t mac[6] = { 0x52, 0x54, 0x00, 0xc1, 0x0c, 0x59 };
	uint8_t sum = 0;
	unsigned i;

	bound();
	clock_errors();
	qt_check(same(size) && contains(PROM_ENV, size), "the RAM has the firmware variable of the command line");
	for (i = 0; i < 16; i++)
		sum ^= data[0x1fd8 + i];
	qt_check(data[0x1fd8] == 1 && !memcmp(data + 0x1fda, mac, 6) && !sum, "and the MAC address, with its checksum");
	ram(size);
	write_protected();
	unbind(size, true);
}
static void run_sun4u(void) { sun(0x1ff0); }
static void run_ss5(void) { sun(0x1ff8); }

static void run_prep(void)
{
	uint8_t value[0x40];
	unsigned i;

	/* QEMU fills this one only on a machine with default devices. */
	qt_pattern(value, sizeof value, 40);
	for (i = 0; i < sizeof value; i++)
		poke(0x5e0 + i, value[i]);
	bound();
	qt_check(same(0x1ff0) && !memcmp(data + 0x5e0, value, sizeof value), "the RAM has what the test put there");
	ram(0x1ff0);
	unbind(0x1ff0, true);
}

/* QEMU loads this chip from a file and writes every change to it. */
static uint8_t image[0x2000];

static void make_image(void)
{
	qt_pattern(image, sizeof image, 1225);
	qt_save("nvram", image, sizeof image);
	if (qt_fault("changed-file"))
		qt_patch("nvram", 0x1234, "?", 1);
}

static void run_jazz(void)
{
	qt_check(qt_bound("udi_m48t59") == 1 && !mk_rtc_ready(), "the driver is bound, without a clock");
	qt_check(same(0x2000) && !memcmp(data, image, sizeof image), "the RAM has the data of the file");
	ram(0x2000);
	write_protected();
	qt_check(same(0x2000), "the RAM is read again");
	qt_load("nvram", 0, image, sizeof image);
	qt_check(!memcmp(data, image, sizeof image), "the file has what was written");
	unbind(0x2000, false);
}

static void refused(void)
{
	qt_check(!qt_bound("udi_m48t59") && !mk_rtc_ready() && !mk_gio_units(), "the driver does not bind");
}

#define HOST_RTC	"-rtc", "base=2026-07-04T17:06:05,clock=host"
const struct qt_case qt_cases[] = {
	{ .name = "sun4u", .board = &sun4u, .devices = QT_DEVICES(&sun4u_nvram), .run = run_sun4u,
	  .args = QT_LIST(HOST_RTC, "-prom-env", PROM_ENV, "-nic", "user,mac=" MAC) },
	{ .name = "sun4u-ticks", .board = &sun4u, .devices = QT_DEVICES(&sun4u_nvram), .run = ticks,
	  .args = QT_LIST("-rtc", "base=" CENTURY ",clock=vm") },
	{ .name = "sparcstation", .board = &ss5, .devices = QT_DEVICES(&ss5_nvram), .run = run_ss5,
	  .args = QT_LIST(HOST_RTC, "-prom-env", PROM_ENV, "-nic", "user,mac=" MAC) },
	{ .name = "sparcstation-ticks", .board = &ss5, .devices = QT_DEVICES(&ss5_nvram), .run = ticks,
	  .args = QT_LIST("-rtc", "base=" LEAP ",clock=vm") },
	{ .name = "prep", .board = &prep, .devices = QT_DEVICES(&prep_nvram), .run = run_prep,
	  .args = QT_LIST(HOST_RTC, "-device", "isa-m48t59") },
	{ .name = "prep-ticks", .board = &prep, .devices = QT_DEVICES(&prep_nvram), .run = ticks,
	  .args = QT_LIST("-rtc", "base=" CENTURY ",clock=vm", "-device", "isa-m48t59") },
	{ .name = "jazz", .board = &magnum, .devices = QT_DEVICES(&jazz_nvram), .run = run_jazz, .prepare = make_image,
	  .args = QT_LIST("-global", "ds1225y.filename={dir}/nvram") },
	{ .name = "no-chip", .board = &prep, .devices = QT_DEVICES(&no_chip), .run = refused,
	  .guest_errors = "no device has these ports" },
	{ .name = "half-chip", .board = &ss5, .devices = QT_DEVICES(&half_chip), .run = refused },
	{0}
};
