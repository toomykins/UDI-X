/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_cmsdk_uart, with the test at the other end of the line. */
#include <string.h>
#define UDI_X_SERIAL_VERSION 0x091
#include <udi.h>
#include <udi_x_serial.h>
#include "cmsdk.h"
#include "mk_serial.h"

/* Registers */
#define STATE	0x04
#define  TXFULL	1
#define  RXFULL	2
#define  RXOVER	8
#define CTRL	0x08		/* 1, 2: enable; 4, 8: with an interrupt */
#define INTSTATUS	0x0c
#define DIV	0x10
#define PID0	0xfe0

#define NONE	UDI_X_SERIAL_PARITY_NONE
#define STOP_1	UDI_X_SERIAL_STOP_1
#define XON	0x11
#define XOFF	0x13
#define ALL	0xffffffff

static const char *uart;		/* the device's name */
static unsigned hz;			/* and its clock */
static bool polled;			/* it has no interrupt */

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
		hold(STATE, TXFULL);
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
	return qt_check(qt_bound("cmsdk_uart") == 1 && QT_WAIT(mk_serial_ready(), 1000), "%s: the driver and its client are bound",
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

/* The client has a buffer of 8 KiB, the driver one of 1 KiB and the UART one
 * byte. What is more waits in the socket. */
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
	qt_check(set_line((struct mk_serial_line){ 115200, 8, NONE, STOP_1, UDI_X_SERIAL_FLOW_XON_IN, 600, 100 }) == UDI_OK,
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

	qt_check(set_line((struct mk_serial_line){ 115200, 8, NONE, STOP_1, UDI_X_SERIAL_FLOW_XON_OUT, 0, 0 }) == UDI_OK,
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
	qt_check(set_line((struct mk_serial_line){ 115200, 8, NONE, STOP_1, 0, 0, 0 }) == UDI_OK, "no more XON/XOFF");
	qt_send("line", "\x13", 1);
	qt_check(take(got, 1, 100) == 1 && got[0] == XOFF && talks(), "XOFF is data now");
}

static void requests(void)
{
	static const struct { struct mk_serial_line line; udi_status_t status; } bad[] = {
		{ { 0, 8, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 10, 8, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 40000000, 8, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 115200, 7, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 115200, 8, NONE, UDI_X_SERIAL_STOP_2, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 115200, 9, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_NOT_SUPPORTED },
		{ { 115200, 8, UDI_X_SERIAL_PARITY_EVEN, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 115200, 8, NONE, STOP_1, UDI_X_SERIAL_FLOW_RTS_CTS, 0, 0 }, UDI_STAT_NOT_SUPPORTED },
		{ { 115200, 8, NONE, STOP_1, 0, 2000, 0 }, UDI_STAT_INVALID_STATE },
		{ { 115200, 8, NONE, STOP_1, 0, 100, 200 }, UDI_STAT_INVALID_STATE },
	};
	unsigned i, right = 0;

	for (i = 0; i < sizeof bad / sizeof *bad; i++)
		right += set_line(bad[i].line) == bad[i].status;
	qt_check(right == i, "%u of %u impossible settings are refused", right, i);
	qt_check(control(UDI_X_SERIAL_CTRL_SET_MODEM, 0) == UDI_STAT_NOT_SUPPORTED &&
		 control(UDI_X_SERIAL_CTRL_BREAK, 100) == UDI_STAT_NOT_SUPPORTED &&
		 control(200, 0) == UDI_STAT_NOT_SUPPORTED &&
		 control(UDI_X_SERIAL_CTRL_FLUSH, 4) == UDI_STAT_INVALID_STATE, "so are four other requests");
	qt_check(control(UDI_X_SERIAL_CTRL_DRAIN, 0) == UDI_OK && talks(), "and the UART works on");
}

/* The model has no baud rate, but it keeps what the registers were given. */
static void registers(void)
{
	static const unsigned rates[] = { 115200, 57600, 1000000, 300, 9600 };
	struct mk_serial_line line = { 0, 8, NONE, STOP_1, 0, 0, 0 };
	unsigned clock = qt_fault("wrong-clock") ? hz / 25 * 26 : hz, i, div;
	unsigned on = polled ? 3 : 0xf;

	for (i = 0; i < sizeof rates / sizeof *rates; i++) {
		line.baud = rates[i];
		div = (unsigned)((double)clock / rates[i] + 0.5);
		qt_check(set_line(line) == UDI_OK && REG(DIV) == div && REG(CTRL) == on && mk_serial_reply(0)->baud == hz / div,
			 "%u baud: divisor %u, %lu baud", rates[i], REG(DIV), mk_serial_reply(0)->baud);
	}
	/* While a byte waits in the transmitter it still needs the old rate. */
	line.baud = 115200;
	stuck(true);
	mk_serial_set_line(0, &line);
	qt_run(300000);
	qt_check(REG(DIV) == (unsigned)((double)hz / 9600 + 0.5), "SET_LINE waits while the transmitter is busy");
	stuck(false);
	qt_check(answer(0, 1000) == UDI_OK && REG(DIV) == (unsigned)((double)hz / 115200 + 0.5), "and no longer");

	/* At the lowest rate two characters take longer than half a second. */
	line.baud = hz / 0xfffff + 1;
	qt_check(set_line(line) == UDI_OK, "%lu baud", mk_serial_reply(0)->baud);
	div = REG(DIV);
	line.baud = 115200;
	stuck(true);
	mk_serial_set_line(0, &line);
	qt_run(20000000000ull / (hz / div) / 1000);
	qt_check(div > 0xf0000 && REG(DIV) == div, "SET_LINE waits for two slow characters");
	stuck(false);
	qt_check(answer(0, 1000) == UDI_OK && REG(DIV) == (unsigned)((double)hz / 115200 + 0.5), "and then goes on");

	stuck(true);
	line.baud = 57600;
	mk_serial_set_line(0, &line);
	qt_run(50000);
	qt_check(!mk_serial_unbind() && QT_WAIT(!mk_serial_ready(), 100) && answer(0, 10) == UDI_STAT_TERMINATED &&
		 REG(DIV) == (unsigned)((double)hz / 115200 + 0.5) && REG(CTRL) == 1,
		 "the client unbinds: the last byte goes out as it was meant to, and the rest is off");
	stuck(false);
	qt_check(!mk_serial_bind() && QT_WAIT(mk_serial_ready(), 1000) && REG(CTRL) == on && talks(), "another client binds");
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
	/* right after a tick, so that the next one is too late */
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 30);
	answer(0, 1000);
	qt_send("line", "L", 1);
	qt_check(QT_WAIT(REG(STATE) & RXFULL, 10), "a byte waits in the receiver");
	qt_check(control(UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_RX) == UDI_OK && !(REG(STATE) & RXFULL),
		 "FLUSH clears the receiver");
	qt_hold_interrupts(false);
	qt_run(50000);
	qt_check(!mk_serial_read(&c, 1) && talks(), "and it does not arrive");
}

static void foreign_interrupt(void)
{
	bool combined = !DEVICE->irqs[1].kind;
	uint8_t c;

	qt_check(!mk_serial_rx_flags() && !counters().errors, "no receive error so far");
	qt_unclaimed();
	/* The receiver's line is not for the transmitter's interrupt. */
	qt_inject(uart, 0, INTSTATUS, combined ? 0 : 1, 1);
	qt_send("line", "y", 1);
	qt_check(QT_WAIT(mk_serial_read(&c, 1), 100) && c == 'y' && qt_unclaimed() == 1,
		 "an interrupt of another %s is not claimed", combined ? "device" : "line");
	qt_inject(uart, 0, INTSTATUS, ALL, 1);
	qt_send("line", "z", 1);
	qt_check(QT_WAIT(mk_serial_read(&c, 1), 100) && c == 'z' && qt_unclaimed() == 1, "nor one of an absent device");
}

/* The model never loses a byte, so its overrun bit is made up. */
static void overrun(void)
{
	struct mk_serial_counters before = counters();
	uint8_t c = 0;

	hold(STATE, RXOVER);
	qt_send("line", "o", 1);
	qt_run(1000);
	release();
	qt_check(QT_WAIT(mk_serial_read(&c, 1), 100) && c == 'o' && counters().errors > before.errors &&
		 (mk_serial_rx_flags() & (UDI_X_SERIAL_RX_OVERRUN | UDI_X_SERIAL_RX_ERR_IMPRECISE)) ==
		 (UDI_X_SERIAL_RX_OVERRUN | UDI_X_SERIAL_RX_ERR_IMPRECISE), "an overrun is reported and counted");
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
	qt_unbind("cmsdk_uart");
	qt_check(waiting > 4 && !tx->waiting && tx->terminated == terminated + waiting && tx->failed == failed,
		 "unbinding returned %u requests", tx->terminated - terminated);
	qt_check(answer(0, 0) == UDI_STAT_TERMINATED && answer(1, 0) == UDI_STAT_TERMINATED, "and two DRAINs");
	stuck(false);

	/* The device goes away, and comes back. */
	qt_rescan();
	if (!bound("after a rescan"))
		return;
	qt_check(talks(), "the line works");
	hold(STATE, ALL);
	qt_check(QT_WAIT(mk_serial_rx_flags() & UDI_X_SERIAL_RX_GONE, 100), "registers of all ones: the device is gone");
	mk_serial_write(bytes, 10);
	qt_run(1000);
	qt_check(tx->failed == failed + 1 && control(UDI_X_SERIAL_CTRL_DRAIN, 0) == UDI_STAT_NOT_RESPONDING,
		 "every later request fails at once");
	qt_unbind("cmsdk_uart");
	hold(PID0, ALL);
	qt_rescan();
	qt_check(!qt_bound("cmsdk_uart"), "the driver refuses such a device");
	hold(PID0, 0x22);
	qt_rescan();
	qt_check(!qt_bound("cmsdk_uart"), "and one that its ID registers call a timer");
	release();
	qt_rescan();
	if (bound("the UART is back"))
		qt_check(talks(), "the line works");
}

static void start(void)
{
	uart = DEVICE->name;
	hz = DEVICE->attrs[0].value;
	polled = !DEVICE->irqs[0].kind;
}

void uart_run(void)
{
	const struct mk_serial_info *info = mk_serial_info();

	start();
	if (!bound("at first"))
		return;
	qt_check(info->kind == UDI_X_SERIAL_KIND_UART && info->fifo == 1 && info->min_baud == hz / 0xfffff + 1 &&
		 info->max_baud == hz / 16 && info->caps == UDI_X_SERIAL_CAP_XON_XOFF,
		 "a UART without FIFOs (%u), %lu to %lu baud", info->fifo, info->min_baud, info->max_baud);
	data();
	slow_client();
	stopped();
	requests();
	registers();
	flush();
	foreign_interrupt();
	unbind_and_loss();
	overrun();
}

/* Without an interrupt the driver may take one byte in 20 ms. */
void uart_polled(void)
{
	uint8_t want[50], got[50];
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
	registers();
	qt_unbind("cmsdk_uart");
}

/* Of five descriptions the driver can use the last one only. */
void uart_choice(void)
{
	start();
	uart = "an385_uart0";
	if (bound("of five descriptions one is good"))
		qt_check(talks(), "the line works");
}

#define NAMED(name_, compatible_, base_, ...) const struct qt_device name_ = {		\
	.name = #name_, .compatible = { compatible_ },					\
	.regs = { { .base = (base_), .size = 0x1000, .widths = 4 } }, __VA_ARGS__ }
#define UART(name_, base_, ...) NAMED(name_, "arm,mps2-uart", base_, __VA_ARGS__)
#define CLOCK(hz)	.attrs = { QT_U32("plat_clock_frequency", hz) }

UART(an385_uart0, AN385_UART0, .irqs = { QT_LINE(0), QT_LINE(1), QT_LINE(12) }, CLOCK(AN385_SYSCLK));
/* As in Zephyr's device trees, which begin with the transmitter's interrupt */
NAMED(an385_uart3, "arm,cmsdk-uart", AN385_UART3, .irqs = { QT_LINE(19), QT_LINE(18) }, CLOCK(AN385_SYSCLK));
UART(an511_uart3, AN511_UART3, .irqs = { QT_LINE(46) }, CLOCK(AN511_SYSCLK));
UART(an505_uart0, AN505_UART0, .irqs = { QT_LINE(42) }, CLOCK(AN505_SYSCLK));
UART(an505_uart2, AN505_UART2, .irqs = { QT_LINE(44) }, CLOCK(AN505_SYSCLK));
UART(an547_uart5, AN547_UART5, .irqs = { QT_LINE(127) }, CLOCK(AN547_PERIPHCLK));
UART(uart_bare, AN385_UART0, CLOCK(AN385_SYSCLK));
UART(uart_slow, AN385_UART0, CLOCK(100000));
UART(uart_clockless, AN385_UART0);
UART(uart_other, AN385_TIMER0, CLOCK(AN385_SYSCLK));
const struct qt_device uart_cut = {
	.name = "cut", .compatible = { "arm,cmsdk-uart" }, .regs = { { .base = AN385_UART0, .size = 0xfd0, .widths = 4 } },
	CLOCK(AN385_SYSCLK),
};
