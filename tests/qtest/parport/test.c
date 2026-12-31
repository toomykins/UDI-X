/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_parport on the memory-mapped port of an HP B160L, a big-endian PA-RISC
 * workstation. QEMU connects it to input 8 of the LASI chip, that of the
 * network controller. On the real machine it is input 7.
 */
#include <string.h>
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include "qtest.h"
#include "parport_gio.h"
#include "mk_gio.h"

#define LPT		0xffd02800
#define DATA		0
#define STATUS		1
#define CONTROL		2
#define STROBE		0x01
#define INTR		0x10
#define IDLE		0xcc		/* bits 6 and 7 read as ones */
#define BURST		16
#define MAX		4000

/* the status register: ready, and with one line wrong */
#define READY		0xd8
#define NO_PAPER	0xf8
#define OFFLINE		0xc8
#define FAULT		0xd0
#define BUSY		0x58
#define EVER		0xffffffffu

static const struct qt_board b160l = {
	.name = "B160L", .qemu = "hppa", .machine = "B160L",
	.intercept = { .path = "/machine/unattached/device[1]" },	/* LASI */
};
static const struct qt_device lpt = {
	.name = "lpt", .compatible = { "hp,lasi-lpt" },
	.regs = { { .base = LPT, .size = 8, .widths = 1 } }, .irqs = { QT_LINE(8) },
};
static const struct qt_device lpt_polled = {
	.name = "lpt", .compatible = { "hp,lasi-lpt" },
	.regs = { { .base = LPT, .size = 8, .widths = 1 } },
};

static uint8_t text[MAX], got[MAX];
static unsigned sent;			/* what the driver should have counted */

static unsigned reg(unsigned offset) { return (unsigned)qt_read(LPT + offset, 1, QT_BIG); }
static void set(unsigned offset, unsigned v) { qt_write(LPT + offset, 1, QT_BIG, v); }

static bool status_is(uint32_t lines, const char *when)
{
	uint8_t s[PARPORT_STATUS_SIZE] = { 0 };
	unsigned st = mk_gio(0, PARPORT_OP_STATUS, 0, s, sizeof s, 1000);
	unsigned count = s[4] | s[5] << 8 | s[6] << 16;

	return qt_check(st == UDI_OK && s[0] == lines && count == sent, "%s: lines %x, %u bytes sent", when, s[0],
			count);
}

static unsigned print(unsigned size) { return mk_gio(0, UDI_GIO_OP_WRITE, 0, text, size, 60000); }

static bool done(int slot, unsigned want)
{
	unsigned st = 0;

	return QT_WAIT(mk_gio_done(0, slot, &st, NULL), 60000) && st == want;
}

static bool bound(void)
{
	return qt_check(qt_bound("udi_parport") == 1 && mk_gio_units() == 1 && reg(CONTROL) == IDLE,
			"the driver and its client are bound");
}

/* QEMU has written the first size bytes of text, at this place, last. */
static void printed(unsigned at, unsigned size)
{
	qt_qemu_finish();
	qt_load("printer", at, got, size);
	qt_check(!memcmp(got, text, size), "the printer got these %u bytes", size);
}

static void print_text(void)
{
	static const unsigned sizes[] = { 1, 15, 16, 17, 100, 3000 };
	unsigned long irqs;
	unsigned i, bursts;
	uint64_t start;

	if (!bound() || !status_is(0, "at first"))
		return;
	for (i = 0; i < sizeof sizes / sizeof sizes[0]; i++) {
		qt_pattern(text, sizes[i], i + 1);
		irqs = qt_interrupts("lpt");
		start = qt_now();
		bursts = (sizes[i] + BURST - 1) / BURST;
		qt_check(print(sizes[i]) == UDI_OK, "%u bytes are printed", sizes[i]);
		irqs = qt_interrupts("lpt") - irqs;
		/* The timer would need 100 ms for each burst. */
		qt_check(irqs == bursts && qt_now() - start < bursts * 5000000ull, "%lu interrupts for %u bursts", irqs,
			 bursts);
		if (qt_fault("wrong-bit"))
			text[sizes[i] - 1] ^= 0x10;
		printed(sent, sizes[i]);
		sent += sizes[i];
	}
	status_is(0, "at the end");
	qt_unbind("udi_parport");
	qt_check(reg(CONTROL) == IDLE, "the port is idle");
}

/* The register says why nothing goes on. Two writes are waiting: the first is
 * told, and the second would print in the wrong place. */
static void error(unsigned status, uint32_t lines, unsigned want, unsigned from_ms, unsigned to_ms, const char *what)
{
	uint64_t start = qt_now();
	unsigned st = 0, ms;

	qt_inject("lpt", 0, STATUS, status, EVER);
	qt_check(!mk_gio_start(0, 1, UDI_GIO_OP_WRITE, 0, text, 20) && !mk_gio_start(0, 2, UDI_GIO_OP_WRITE, 0, text, 20),
		 "%s: two writes", what);
	qt_run(300000);
	status_is(lines, what);
	QT_WAIT(mk_gio_done(0, 1, &st, NULL), 60000);
	ms = (unsigned)((qt_now() - start) / 1000000);
	qt_check(st == want && ms >= from_ms && ms <= to_ms, "%s: status %u after %u ms", what, st, ms);
	qt_check(done(2, want), "%s: the write behind it fails too", what);
	qt_run(1000);
	qt_check(reg(CONTROL) == IDLE, "%s: the interrupt is off", what);
	qt_inject("lpt", 0, STATUS, 0, 0);
}

static void errors(void)
{
	uint8_t s[PARPORT_STATUS_SIZE] = { 0 };
	unsigned n;

	if (!bound())
		return;
	qt_pattern(text, 200, 7);
	error(qt_fault("paper") ? READY : NO_PAPER, PARPORT_ST_PAPER_OUT, UDI_STAT_HW_PROBLEM, 1000, 1200, "out of paper");
	error(OFFLINE, PARPORT_ST_OFFLINE, UDI_STAT_HW_PROBLEM, 1000, 1200, "off line");
	error(FAULT, PARPORT_ST_FAULT, UDI_STAT_HW_PROBLEM, 1000, 1200, "fault");
	error(BUSY, PARPORT_ST_BUSY, UDI_STAT_TIMEOUT, 30000, 30200, "busy");

	/* A short fault, less than a second, is waited for. */
	qt_inject("lpt", 0, STATUS, NO_PAPER, EVER);
	qt_check(!mk_gio_start(0, 1, UDI_GIO_OP_WRITE, 0, text, 200), "a write without paper");
	qt_run(500000);
	qt_inject("lpt", 0, STATUS, 0, 0);
	qt_check(done(1, UDI_OK), "it goes on when there is paper again");
	printed(0, 200);
	sent = 200;
	status_is(0, "after the errors");

	/* Paper runs out in the middle: the counter tells where. */
	qt_check(!mk_gio_start(0, 1, UDI_GIO_OP_WRITE, 0, text, 200) && QT_WAIT(qt_interrupts("lpt") > 15, 1000),
		 "a write is on its way");
	qt_inject("lpt", 0, STATUS, NO_PAPER, EVER);
	qt_check(done(1, UDI_STAT_HW_PROBLEM), "it ends without paper");
	qt_inject("lpt", 0, STATUS, 0, 0);
	qt_check(mk_gio(0, PARPORT_OP_STATUS, 0, s, sizeof s, 1000) == UDI_OK, "STATUS is answered");
	n = (s[4] | s[5] << 8) - sent;
	if (qt_check(n > 0 && n < 200, "%u of 200 bytes were sent", n))
		printed(sent, n);
}

/* No interrupt gets through. The driver finds out and polls. */
static void lost(void)
{
	uint64_t start;
	unsigned long irqs = 0;
	unsigned i, ms;

	if (!bound())
		return;
	/* One now and then is no reason to give up on them. */
	qt_pattern(text, 20, 12);
	for (i = 0; i < 5; i++) {
		qt_hold_interrupts(true);
		qt_check(print(10) == UDI_OK, "10 bytes without an interrupt");
		printed(20 * i, 10);
		qt_hold_interrupts(false);
		irqs = qt_interrupts("lpt");
		qt_check(print(10) == UDI_OK && qt_interrupts("lpt") == irqs + 1, "10 bytes with one");
		printed(20 * i + 10, 10);
	}

	start = qt_now();
	qt_pattern(text, 1600, 8);
	qt_hold_interrupts(true);
	qt_check(print(1600) == UDI_OK, "1600 bytes without interrupts");
	ms = (unsigned)((qt_now() - start) / 1000000);
	qt_check(ms >= 400 && ms < 1000, "that took %u ms, not 100 for each of the 100 bursts", ms);
	printed(100, 1600);
	qt_check(reg(CONTROL) == IDLE, "the port is idle");
	qt_hold_interrupts(false);
}

static void polled(void)
{
	if (!bound())
		return;
	qt_pattern(text, 1000, 9);
	qt_check(print(1000) == UDI_OK && !qt_interrupts(NULL), "1000 bytes from a port without an interrupt");
	printed(0, 1000);
	qt_unbind("udi_parport");
}

/* Unbind while the printer is busy. The model is, as long as the strobe is
 * active, and prints what is on the data lines. */
static void unbind(void)
{
	int i;

	if (!bound())
		return;
	set(DATA, 0x5a);
	set(CONTROL, IDLE | STROBE);
	for (i = 1; i <= 3; i++)
		qt_check(!mk_gio_start(0, i, UDI_GIO_OP_WRITE, 0, text, 100), "write %d", i);
	qt_run(150000);
	qt_check(reg(CONTROL) == (IDLE | STROBE | INTR), "the driver waits for the interrupt");
	qt_unbind("udi_parport");
	for (i = 1; i <= 3; i++)
		qt_check(done(i, UDI_STAT_TERMINATED), "write %d is terminated", i);
	qt_check(reg(CONTROL) == IDLE, "the port is idle");
	text[0] = 0x5a;
	printed(0, 1);

	/* Nothing answers, or something without the control register. Afterwards
	 * the port is back. */
	for (i = DATA; i <= CONTROL; i += CONTROL - DATA) {
		qt_inject("lpt", 0, i, 0xff, EVER);
		qt_rescan();
		qt_check(qt_bound("udi_parport") == 0 && mk_gio_units() == 0, "a port without register %d is refused", i);
		qt_inject("lpt", 0, i, 0, 0);
	}
	qt_rescan();
	bound();
	qt_pattern(text, 50, 10);
	qt_check(print(50) == UDI_OK, "50 bytes after binding again");
	printed(1, 50);
}

/* Interrupts that the driver does not expect, and one that never comes. The
 * model raises its line at the end of a strobe during which the interrupt was
 * enabled. */
static void stray(void)
{
	unsigned long irqs;
	uint64_t start;

	if (!bound())
		return;
	irqs = qt_interrupts("lpt");
	set(CONTROL, IDLE | STROBE | INTR);
	set(CONTROL, IDLE);
	qt_run(1000);
	qt_check(qt_unclaimed() > 0 && qt_interrupts("lpt") == irqs, "not claimed while the port's is disabled");
	reg(STATUS);				/* takes it back */
	qt_run(1000);
	qt_unclaimed();

	set(CONTROL, IDLE | STROBE | INTR);
	set(CONTROL, IDLE | INTR);
	qt_run(1000);
	irqs = qt_interrupts("lpt") - irqs;
	qt_check(irqs == 1 && reg(CONTROL) == IDLE, "claimed %lu time(s) while enabled, then control %02x", irqs,
		 reg(CONTROL));
	qt_pattern(text, 100, 11);
	qt_check(print(100) == UDI_OK, "100 bytes after that");
	printed(2, 100);			/* after the two strobes */
	sent = 100;

	/* The printer gets ready between the driver's last look (it takes eight)
	 * and the enabling of the interrupt, which thus never comes. */
	qt_inject("lpt", 0, STATUS, BUSY, 8);
	start = qt_now();
	qt_check(print(10) == UDI_OK && qt_now() - start < 50000000, "10 bytes, without waiting for the 100 ms timer");
	printed(102, 10);
	sent += 10;
	status_is(0, "at the end");
}

#define CASE(title, function, device) \
	{ .name = title, .board = &b160l, .devices = QT_DEVICES(device), .run = function, \
	  .args = QT_LIST("-parallel", "file:{dir}/printer") }
const struct qt_case qt_cases[] = {
	CASE("print", print_text, &lpt), CASE("errors", errors, &lpt), CASE("lost-interrupts", lost, &lpt),
	CASE("polled", polled, &lpt_polled), CASE("unbind", unbind, &lpt), CASE("stray-interrupts", stray, &lpt), {0}
};
