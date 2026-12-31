/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_uartlite, with the test at the other end of the line. */
#include <string.h>
#define UDI_X_SERIAL_VERSION 0x091
#include <udi.h>
#include <udi_x_serial.h>
#include "xilinx.h"
#include "mk_serial.h"

/* Registers */
#define STATUS	0x08
#define VALID	0x01
#define EMPTY	0x04
#define FULL	0x08
#define ENABLED	0x10
#define OVERRUN	0x20
#define FRAME	0x40
#define PARITY	0x80
#define CTRL	0x0c

#define BAUD	115200

#define NONE	UDI_X_SERIAL_PARITY_NONE
#define STOP_1	UDI_X_SERIAL_STOP_1
#define XON	0x11
#define XOFF	0x13
#define ALL	0xffffffff

static const char *uart;		/* the device's name */

static udi_status_t answer(unsigned slot, unsigned ms)
{
	enum mk_serial_status status;

	if (!QT_WAIT(mk_serial_ctrl_done(slot, &status), ms))
		qt_fatal("control request %u is not answered", slot);
	return mk_serial_reply(slot)->status;
}

static udi_status_t control(unsigned op, unsigned long argument)
{
	return mk_serial_ctrl(0, op, argument) ? UDI_STAT_BUSY : answer(0, 20000);
}

static udi_status_t set_line(struct mk_serial_line line)
{
	return mk_serial_set_line(0, &line) ? UDI_STAT_BUSY : answer(0, 1000);
}

static struct mk_serial_counters counters(void)
{
	struct mk_serial_counters c;

	if (mk_serial_get_counters() || !QT_WAIT(mk_serial_counters_done(&c), 1000))
		qt_fatal("no counters");
	return c;
}

/* Give a register a value for good, or its own again. */
static void hold(uint32_t reg, uint32_t value)
{
	qt_inject(uart, 0, reg, value, ~0u);
}

static void release(void)
{
	qt_inject(uart, 0, 0, 0, 0);
}

/* The transmitter never has room. */
static void stuck(bool on)
{
	if (on)
		hold(STATUS, FULL | ENABLED);
	else
		release();
}

static size_t take(uint8_t *to, size_t size, unsigned ms)
{
	size_t n = 0;

	QT_WAIT((n += mk_serial_read(to + n, size - n)) == size, ms);
	return n;
}

static bool bound(const char *when)
{
	return qt_check(qt_bound("uartlite") == 1 && QT_WAIT(mk_serial_ready(), 1000), "%s: the driver and its client are bound",
			when);
}

/* A few bytes each way. */
static bool talks(void)
{
	uint8_t got[5] = "";

	mk_serial_write("hello", 5);
	if (qt_receive("line", got, 5, 200) != 5 || memcmp(got, "hello", 5))
		return false;
	qt_send("line", "world", 5);
	return take(got, 5, 200) == 5 && !memcmp(got, "world", 5);
}

static void data(void)
{
	static const size_t sizes[] = { 1, 7, 8, 9, 64, 65, 1024, 4096 };
	uint8_t want[4096], got[4096];
	struct mk_serial_counters before = counters(), after;
	size_t i, n, k, total = 0;
	uint64_t start, spent = 0;
	unsigned long interrupts = qt_interrupts(uart);

	for (i = 0; i < sizeof sizes / sizeof *sizes; i++) {
		size_t size = sizes[i];

		total += size;
		qt_pattern(want, size, (uint32_t)i);
		start = qt_now();
		for (n = 0; QT_WAIT((n += mk_serial_write(want + n, size - n)) == size, 100) == 0 && n < size;)
			;
		n = qt_receive("line", got, size, 1000);
		spent += qt_now() - start;
		if (qt_fault("changed-output"))
			got[size / 2] ^= 4;
		qt_check(n == size && !memcmp(got, want, size), "%zu bytes out", size);

		qt_pattern(want, size, 100 + (uint32_t)i);
		if (qt_fault("changed-input"))
			want[size / 2] ^= 4;
		start = qt_now();
		for (k = n = 0; k < size && n == k; ) {
			size_t part = size - k < 512 ? size - k : 512;

			qt_send("line", want + k, part);
			k += part;
			n += take(got + n, k - n, 1000);
		}
		spent += qt_now() - start;
		if (qt_fault("changed-input"))
			want[size / 2] ^= 4;
		qt_check(n == size && !memcmp(got, want, size), "%zu bytes in", size);
	}
	after = counters();
	qt_check(after.tx - before.tx == total && after.rx - before.rx == total && !after.errors,
		 "the driver counted %lu bytes out, %lu in and no error", after.tx - before.tx, after.rx - before.rx);
	/* The driver also polls every 20 ms. Neither direction may rely on that. */
	interrupts = qt_interrupts(uart) - interrupts;
	qt_check(interrupts >= total / 64 && spent < 60000000, "%lu interrupts, and it took %u us", interrupts,
		 (unsigned)(spent / 1000));
}

/* The client has a buffer of 8 KiB, the driver one of 1 KiB and the UART 8
 * bytes here and 16 in hardware. What is more waits in the socket. */
static void slow_client(void)
{
	static uint8_t want[12000], got[12000];
	struct mk_serial_counters before = counters(), after;
	unsigned held;
	size_t n;
	uint8_t c = 0;

	qt_pattern(want, sizeof want, 7);
	qt_send("line", want, sizeof want);
	qt_run(500000);
	held = mk_serial_held();
	n = take(got, sizeof got, 5000);
	after = counters();
	qt_check(held > 0 && n == sizeof got && !memcmp(got, want, n) && after.errors == before.errors,
		 "a client that does not read keeps %u buffers and loses nothing of %zu bytes", held, n);

	/* The same with XON and XOFF, and levels of 600 and 100 bytes. The far
	 * end stops when it is told to. */
	qt_check(set_line((struct mk_serial_line){ BAUD, 8, NONE, STOP_1, UDI_X_SERIAL_FLOW_XON_IN, 600, 100 }) == UDI_OK,
		 "switch XON/XOFF on for input");
	for (n = 0; n < sizeof want && !qt_available("line"); n += 100) {
		qt_send("line", want + n, 100);
		qt_run(2000);
	}
	held = (unsigned)n;
	qt_check(qt_receive("line", &c, 1, 100) == 1 && c == XOFF && held > 8192 + 500 && held < 8192 + 1024,
		 "XOFF after %u bytes", held);
	qt_check(!qt_available("line") && take(got, held, 1000) == held && !memcmp(got, want, held), "they are all there");
	qt_check(qt_receive("line", &c, 1, 100) == 1 && c == XON && !qt_available("line"), "XON when they are read");
}

static void stopped(void)
{
	uint8_t want[600], got[600];

	qt_check(set_line((struct mk_serial_line){ BAUD, 8, NONE, STOP_1, UDI_X_SERIAL_FLOW_XON_OUT, 0, 0 }) == UDI_OK,
		 "switch XON/XOFF on for output");
	qt_pattern(want, sizeof want, 9);
	qt_send("line", "a\x13" "b", 3);
	qt_check(take(got, 2, 100) == 2 && got[0] == 'a' && got[1] == 'b', "XOFF is not passed on");
	mk_serial_write(want, sizeof want);
	qt_run(100000);
	qt_check(!qt_available("line") && mk_serial_tx()->waiting, "it stops the output");
	qt_check(control(UDI_X_SERIAL_CTRL_DRAIN, 50) == UDI_STAT_TIMEOUT, "DRAIN times out");
	qt_send("line", "\x11", 1);
	qt_check(qt_receive("line", got, sizeof got, 1000) == sizeof got && !memcmp(got, want, sizeof got) &&
		 !mk_serial_read(got, 1), "XON starts it again");
	qt_check(set_line((struct mk_serial_line){ BAUD, 8, NONE, STOP_1, 0, 0, 0 }) == UDI_OK, "no more XON/XOFF");
	qt_send("line", "\x13", 1);
	qt_check(take(got, 1, 100) == 1 && got[0] == XOFF && talks(), "XOFF is data now");
}

static void requests(void)
{
	static const struct { struct mk_serial_line line; udi_status_t status; } bad[] = {
		{ { 0, 8, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 230400, 8, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { BAUD, 7, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { BAUD, 9, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_NOT_SUPPORTED },
		{ { BAUD, 8, UDI_X_SERIAL_PARITY_EVEN, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { BAUD, 8, NONE, UDI_X_SERIAL_STOP_2, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { BAUD, 8, NONE, STOP_1, UDI_X_SERIAL_FLOW_RTS_CTS, 0, 0 }, UDI_STAT_NOT_SUPPORTED },
		{ { BAUD, 8, NONE, STOP_1, 0, 2000, 0 }, UDI_STAT_INVALID_STATE },
		{ { BAUD, 8, NONE, STOP_1, 0, 100, 200 }, UDI_STAT_INVALID_STATE },
	};
	unsigned i, right = 0;

	for (i = 0; i < sizeof bad / sizeof *bad; i++)
		right += set_line(bad[i].line) == bad[i].status;
	qt_check(right == i, "%u of %u impossible settings are refused", right, i);
	qt_check(control(UDI_X_SERIAL_CTRL_SET_MODEM, 0) == UDI_STAT_NOT_SUPPORTED &&
		 control(UDI_X_SERIAL_CTRL_BREAK, 100) == UDI_STAT_NOT_SUPPORTED &&
		 control(200, 0) == UDI_STAT_NOT_SUPPORTED &&
		 control(UDI_X_SERIAL_CTRL_FLUSH, 4) == UDI_STAT_INVALID_STATE, "so are four other requests");
	qt_check(set_line((struct mk_serial_line){ 114000, 8, NONE, STOP_1, 0, 0, 0 }) == UDI_OK &&
		 mk_serial_reply(0)->baud == BAUD, "a rate 1%% off becomes the real one");
	qt_check(control(UDI_X_SERIAL_CTRL_DRAIN, 0) == UDI_OK && talks(), "and the UART works on");
}

/* The hardware clears the error bits when STATUS is read. The model has none. */
static void errors(void)
{
	static const struct { uint32_t bit; unsigned flag; const char *name; } kinds[] = {
		{ OVERRUN, UDI_X_SERIAL_RX_OVERRUN, "an overrun" }, { FRAME, UDI_X_SERIAL_RX_FRAMING, "a framing error" },
		{ PARITY, UDI_X_SERIAL_RX_PARITY, "a parity error" },
	};
	unsigned i, flags = 0;
	uint8_t c;

	qt_check(!mk_serial_rx_flags() && !counters().errors, "no receive error so far");
	for (i = 0; i < 3; i++) {
		/* The first read is that of the interrupt preprocessing. */
		qt_inject(uart, 0, STATUS, VALID | EMPTY | ENABLED | kinds[i].bit, 1);
		qt_send("line", "e", 1);
		flags |= kinds[i].flag | UDI_X_SERIAL_RX_ERR_IMPRECISE;
		qt_check(take(&c, 1, 100) == 1 && c == 'e' && !qt_injections_left() && mk_serial_rx_flags() == flags &&
			 counters().errors == i + 1, "%s is reported and counted", kinds[i].name);
	}
	/* Without interrupts the service reads it. */
	qt_hold_interrupts(true);
	qt_inject(uart, 0, STATUS, VALID | EMPTY | ENABLED | OVERRUN, 1);
	qt_send("line", "f", 1);
	qt_check(take(&c, 1, 100) == 1 && c == 'f' && !qt_injections_left() && counters().errors == 4,
		 "also when no interrupt comes");
	qt_hold_interrupts(false);
	qt_check(talks() && counters().errors == 4, "and the line works on");
}

/* The transmitter never has room, or bytes wait in the receiver. */
static void flush(void)
{
	static const uint8_t bytes[1000];
	const struct mk_serial_tx *tx = mk_serial_tx();
	unsigned waiting, aborted = tx->aborted;
	uint8_t c;

	stuck(true);
	mk_serial_write(bytes, sizeof bytes);
	qt_run(100000);
	waiting = tx->waiting;
	mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_DRAIN, 0);
	qt_run(50000);
	qt_check(waiting > 4 && control(UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_TX) == UDI_OK && !tx->waiting &&
		 tx->aborted == aborted + waiting && answer(1, 10) == UDI_STAT_ABORTED,
		 "FLUSH aborts %u requests and a DRAIN", tx->aborted - aborted);
	stuck(false);

	qt_hold_interrupts(true);
	qt_send("line", "lost", 4);
	qt_check(QT_WAIT(REG(STATUS) & VALID, 10), "bytes wait in the receiver");
	qt_check(control(UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_RX) == UDI_OK && !(REG(STATUS) & VALID),
		 "FLUSH clears the receiver");
	qt_hold_interrupts(false);
	qt_run(50000);
	qt_check(!mk_serial_read(&c, 1) && talks(), "and what it held does not arrive");
}

static void foreign_interrupt(void)
{
	uint8_t c;

	qt_unclaimed();
	/* neither a byte nor an empty transmitter, as this read shows it */
	qt_inject(uart, 0, STATUS, ENABLED, 1);
	qt_send("line", "y", 1);
	qt_check(QT_WAIT(mk_serial_read(&c, 1), 100) && c == 'y' && !qt_injections_left() &&
		 qt_unclaimed() == 1, "an interrupt of another device is not claimed, and nothing is lost");
}

static void unbind_and_loss(void)
{
	static const uint8_t bytes[1000];
	const struct mk_serial_tx *tx = mk_serial_tx();
	unsigned waiting, terminated = tx->terminated, failed = tx->failed;

	/* Unbind with a full transmitter. */
	stuck(true);
	mk_serial_write(bytes, sizeof bytes);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_DRAIN, 0);
	qt_run(100000);
	waiting = tx->waiting;
	qt_unbind("uartlite");
	qt_check(waiting > 4 && !tx->waiting && tx->terminated == terminated + waiting && tx->failed == failed,
		 "unbinding returned %u requests", tx->terminated - terminated);
	qt_check(answer(0, 0) == UDI_STAT_TERMINATED && answer(1, 0) == UDI_STAT_TERMINATED, "and two DRAINs");
	stuck(false);

	qt_check(!(REG(CTRL) & ENABLED), "the interrupt is off");

	/* The device goes away, and comes back. */
	qt_rescan();
	if (!bound("after a rescan"))
		return;
	qt_check(talks(), "the line works");
	hold(STATUS, ALL);
	qt_check(QT_WAIT(mk_serial_rx_flags() & UDI_X_SERIAL_RX_GONE, 100), "registers of all ones: the device is gone");
	mk_serial_write(bytes, 10);
	qt_run(1000);
	qt_check(tx->failed == failed + 1 && control(UDI_X_SERIAL_CTRL_DRAIN, 0) == UDI_STAT_NOT_RESPONDING,
		 "every later request fails at once");
	qt_unbind("uartlite");
	qt_rescan();
	qt_check(!qt_bound("uartlite"), "the driver refuses such a device");
	hold(STATUS, EMPTY | FULL);
	qt_rescan();
	qt_check(!qt_bound("uartlite"), "and one with a FIFO both full and empty");
	release();
	qt_rescan();
	if (bound("the UART is back"))
		qt_check(talks(), "the line works");
}

static void start(void)
{
	uart = DEVICE->name;
}

void uart_run(void)
{
	const struct mk_serial_info *info = mk_serial_info();

	start();
	if (!bound("at first"))
		return;
	qt_check(info->kind == UDI_X_SERIAL_KIND_UART && info->fifo == 16 && info->min_baud == BAUD &&
		 info->max_baud == BAUD && info->caps == UDI_X_SERIAL_CAP_XON_XOFF, "a UART with FIFOs of %u, %lu baud",
		 info->fifo, info->max_baud);
	data();
	slow_client();
	stopped();
	requests();
	errors();
	flush();
	foreign_interrupt();
	unbind_and_loss();
}

static bool pulse(void)
{
	return intc_edge(S3A_UARTLITE_IRQ);
}

#define NAMES	.compatible = { "xlnx,xps-uartlite-1.00.a" }
#define REGS(n)	{ .base = S3A_UARTLITE, .size = (n), .widths = 4 }
#define RATE	QT_U32("uartlite_baud", BAUD)
#define BIG	QT_BOOL("plat_big_endian", 1)
const struct qt_device uartlite_be = {
	.name = "uart0", NAMES, .regs = { REGS(0x10000) }, .irqs = { QT_ASSERTED(pulse) }, .attrs = { RATE, BIG },
};
const struct qt_device uartlite_le = {
	.name = "uart0", NAMES, .regs = { REGS(0x10000) }, .irqs = { QT_ASSERTED(pulse) }, .attrs = { RATE },
};

/* A platform that has no interrupt for it. */
const struct qt_device uart_bare = { .name = "uart0", NAMES, .regs = { REGS(0x10) }, .attrs = { RATE, BIG } };

void uart_polled(void)
{
	uint8_t want[300], got[300];
	size_t n;

	start();
	if (!bound("without an interrupt"))
		return;
	qt_pattern(want, sizeof want, 3);
	mk_serial_write(want, sizeof want);
	qt_check(qt_receive("line", got, sizeof got, 2000) == sizeof got && !memcmp(got, want, sizeof got), "output");
	qt_send("line", want, sizeof want);
	n = take(got, sizeof got, 2000);
	qt_check(n == sizeof got && !memcmp(got, want, sizeof got) && !qt_interrupts(NULL), "input, by polling");
	qt_check(!(REG(CTRL) & ENABLED), "the UART's interrupt stays off");
	qt_unbind("uartlite");
}

/* Four descriptions that the driver cannot use, before the right one. */
const struct qt_device uart_swapped = { .name = "swapped", NAMES, .regs = { REGS(0x10) }, .attrs = { RATE } };
const struct qt_device uart_rateless = { .name = "rateless", NAMES, .regs = { REGS(0x10) }, .attrs = { BIG } };
const struct qt_device uart_cut = { .name = "cut", NAMES, .regs = { REGS(0xc) }, .attrs = { RATE, BIG } };
const struct qt_device uart_seven = {
	.name = "four-bits", NAMES, .regs = { REGS(0x10) }, .attrs = { RATE, BIG, QT_U32("uartlite_data_bits", 4) },
};

void uart_choice(void)
{
	start();
	if (bound("of five descriptions one is good"))
		qt_check(talks(), "the line works");
}
