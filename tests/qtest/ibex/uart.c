/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_opentitan_uart and udi_shakti_uart, with the test at the other end of the
 * line. */
#include <string.h>
#define UDI_X_SERIAL_VERSION 0x091
#include <udi.h>
#include <udi_x_serial.h>
#include "ibex.h"
#include "mk_serial.h"

/* OpenTitan's registers, from its documentation. */
#define INTR_STATE	0x00
#define INTR_ENABLE	0x04
#define INTR_TEST	0x08
#define CTRL		0x10
#define STATUS		0x14
#define FIFO_CTRL	0x20
#define OVRD		0x28

/* SHAKTI's, from "Shakti SoC Device Registers" */
#define S_BAUD		0x00
#define S_STATUS	0x0c	/* 0: transmitter empty, 1: full, 2: a byte is there */
#define S_CONTROL	0x14
#define S_IEN		0x18

#define NONE	UDI_X_SERIAL_PARITY_NONE
#define ODD	UDI_X_SERIAL_PARITY_ODD
#define EVEN	UDI_X_SERIAL_PARITY_EVEN
#define STOP_1	UDI_X_SERIAL_STOP_1
#define STOP_2	UDI_X_SERIAL_STOP_2
#define XON	0x11
#define XOFF	0x13
#define ALL	0xffffffff

/* What the two have in common, and what each does its own way. */
static const struct kind {
	const char *driver;
	unsigned fifo, caps;
	uint32_t status;		/* the register */
	uint32_t full, sending;		/* its value: no room, and not idle */
} opentitan_kind = {
	"otuart", 32, UDI_X_SERIAL_CAP_XON_XOFF | UDI_X_SERIAL_CAP_BREAK, STATUS, 0x21, 0x20,
}, shakti_kind = {
	"shuart", 16, UDI_X_SERIAL_CAP_XON_XOFF, S_STATUS, 0x02, 0x02,
};
static const struct kind *kind;
static const char *uart;		/* the device's name */
static unsigned hz;			/* and its clock */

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

static udi_status_t plain(unsigned long baud)
{
	return set_line((struct mk_serial_line){ baud, 8, NONE, STOP_1, 0, 0, 0 });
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

/* The transmitter never has room. An interrupt that says it is empty would not
 * fit to that. */
static void stuck(bool on)
{
	qt_hold_interrupts(on);
	if (on)
		hold(kind->status, kind->full);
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
	return qt_check(qt_bound(kind->driver) == 1 && QT_WAIT(mk_serial_ready(), 1000),
			"%s: the driver and its client are bound", when);
}

/* A few bytes each way. */
static bool talks(void)
{
	uint8_t got[5] = "";

	mk_serial_write("hello", 5);
	if (qt_receive("line", got, 5, 200) != 5 || memcmp(got, "hello", 5))
		return false;
	qt_send("line", "world", 5);
	return take(got, 5, 400) == 5 && !memcmp(got, "world", 5);
}

/* The driver also polls every 20 ms. Output may not rely on that. */
static bool fast(void)
{
	uint8_t want[512], got[512];
	uint64_t start = qt_now();
	unsigned us;

	qt_pattern(want, sizeof want, 50);
	mk_serial_write(want, sizeof want);
	if (qt_receive("line", got, sizeof got, 1000) != sizeof got || memcmp(got, want, sizeof got))
		qt_log("wrong data");
	us = (unsigned)((qt_now() - start) / 1000);
	return qt_check(us < 60000 && qt_interrupts(uart) >= sizeof got / 64, "%lu interrupts, and 512 bytes took %u us",
			qt_interrupts(uart), us);
}

static void data(void)
{
	static const size_t sizes[] = { 1, 15, 16, 17, 33, 64, 65, 1024, 4096 };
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
		n = 0;
		QT_WAIT((n += mk_serial_write(want + n, size - n)) == size, 10000);
		n = qt_receive("line", got, size, 10000);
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
			n += take(got + n, k - n, 10000);
		}
		spent += qt_now() - start;
		if (qt_fault("changed-input"))
			want[size / 2] ^= 4;
		qt_check(n == size && !memcmp(got, want, size), "%zu bytes in", size);
	}
	after = counters();
	qt_check(after.tx - before.tx == total && after.rx - before.rx == total && !after.errors,
		 "the driver counted %lu bytes out, %lu in and no error", after.tx - before.tx, after.rx - before.rx);
	/* The driver also polls every 20 ms. With interrupts neither direction may
	 * rely on that. */
	interrupts = qt_interrupts(uart) - interrupts;
	if (DEVICE->irqs[0].kind != QT_IRQ_NONE)
		qt_check(interrupts >= total / 64 && spent < 1000000000, "%lu interrupts, and it took %u us", interrupts,
			 (unsigned)(spent / 1000));
}

/* The client has a buffer of 8 KiB, the driver one of 1 KiB and the UART a few
 * bytes. What is more waits in the socket. */
static void slow_client(void)
{
	static uint8_t want[12000], got[12000];
	struct mk_serial_counters before = counters(), after;
	unsigned held;
	size_t n;
	uint8_t c = 0;

	qt_pattern(want, sizeof want, 7);
	qt_send("line", want, sizeof want);
	QT_WAIT(mk_serial_held(), 20000);
	qt_run(1000000);
	held = mk_serial_held();
	n = take(got, sizeof got, 20000);
	after = counters();
	qt_check(held > 0 && n == sizeof got && !memcmp(got, want, n) && after.errors == before.errors,
		 "a client that does not read keeps %u buffers and loses nothing of %zu bytes", held, n);

	/* The same with XON and XOFF, and levels of 600 and 100 bytes. The far
	 * end stops when it is told to. */
	qt_check(set_line((struct mk_serial_line){ 115200, 8, NONE, STOP_1, UDI_X_SERIAL_FLOW_XON_IN, 600, 100 }) == UDI_OK,
		 "switch XON/XOFF on for input");
	for (n = 0; n < sizeof want && !qt_available("line"); n += 100) {
		qt_send("line", want + n, 100);
		qt_run(100000);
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
	qt_check(qt_receive("line", got, sizeof got, 2000) == sizeof got && !memcmp(got, want, sizeof got) &&
		 !mk_serial_read(got, 1), "XON starts it again");
	qt_check(plain(115200) == UDI_OK, "no more XON/XOFF");
	qt_send("line", "\x13", 1);
	qt_check(take(got, 1, 100) == 1 && got[0] == XOFF && talks(), "XOFF is data now");
}

static const struct { struct mk_serial_line line; udi_status_t status; } bad[] = {
	{ { 0, 8, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
	{ { 40, 8, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
	{ { 4000000, 8, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
	{ { 115200, 8, UDI_X_SERIAL_PARITY_MARK, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
	{ { 115200, 9, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_NOT_SUPPORTED },
	{ { 115200, 8, NONE, STOP_1, UDI_X_SERIAL_FLOW_RTS_CTS, 0, 0 }, UDI_STAT_NOT_SUPPORTED },
	{ { 115200, 8, NONE, STOP_1, 0, 2000, 0 }, UDI_STAT_INVALID_STATE },
	{ { 115200, 8, NONE, STOP_1, 0, 100, 200 }, UDI_STAT_INVALID_STATE },
	/* OpenTitan only */
	{ { 115200, 7, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
	{ { 115200, 8, NONE, STOP_2, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
};

static void requests(void)
{
	unsigned i, right = 0, n = sizeof bad / sizeof *bad - (kind == &opentitan_kind ? 0 : 2);

	for (i = 0; i < n; i++)
		right += set_line(bad[i].line) == bad[i].status;
	qt_check(right == n, "%u of %u impossible settings are refused", right, n);
	qt_check(control(UDI_X_SERIAL_CTRL_SET_MODEM, 0) == UDI_STAT_NOT_SUPPORTED &&
		 control(UDI_X_SERIAL_CTRL_BREAK, 0) ==
			(kind == &opentitan_kind ? UDI_STAT_INVALID_STATE : UDI_STAT_NOT_SUPPORTED) &&
		 control(200, 0) == UDI_STAT_NOT_SUPPORTED &&
		 control(UDI_X_SERIAL_CTRL_FLUSH, 4) == UDI_STAT_INVALID_STATE, "so are four other requests");
	qt_check(control(UDI_X_SERIAL_CTRL_DRAIN, 0) == UDI_OK && talks(), "and the UART works on");
}

/* The registers keep what they were given. OpenTitan has one for the line, whose
 * upper half is the rate, SHAKTI two. */
static uint32_t line_registers(void)
{
	return kind == &opentitan_kind ? REG(CTRL) :
		(uint32_t)qt_read(SHAKTI_UART + S_BAUD, 2, QT_LITTLE) << 16 | (uint32_t)qt_read(SHAKTI_UART + S_CONTROL, 2, QT_LITTLE);
}

static uint32_t interrupts_on(void)
{
	return kind == &opentitan_kind ? REG(INTR_ENABLE) : (uint32_t)qt_read(SHAKTI_UART + S_IEN, 1, QT_LITTLE);
}

/* From the definitions of the registers, with floating point. */
static uint32_t line_expected(struct mk_serial_line l)
{
	double clock = qt_fault("wrong-clock") ? hz * 1.04 : hz;

	if (kind == &opentitan_kind)
		return (uint32_t)(l.baud * 1048576.0 / clock + 0.5) << 16 | 3 |
			(l.parity == NONE ? 0 : l.parity == ODD ? 0xc0 : 0x40);
	return (uint32_t)(clock / 16 / l.baud + 0.5) << 16 | l.data_bits << 5 | l.parity << 3 | l.stop_bits << 1;
}

static void registers(void)
{
	static const struct mk_serial_line lines[] = {
		{ 115200, 8, NONE, STOP_1, 0, 0, 0 }, { 57600, 8, ODD, STOP_1, 0, 0, 0 },
		{ 781250, 8, EVEN, STOP_1, 0, 0, 0 }, { 9600, 8, NONE, STOP_1, 0, 0, 0 },
		{ 19200, 7, EVEN, STOP_2, 0, 0, 0 }, { 38400, 5, NONE, UDI_X_SERIAL_STOP_1_5, 0, 0, 0 },
	};
	unsigned i, on = DEVICE->irqs[0].kind == QT_IRQ_NONE ? 0 : kind == &opentitan_kind ? 2 : 4;
	unsigned n = sizeof lines / sizeof *lines - (kind == &opentitan_kind ? 2 : 0);

	for (i = 0; i < n; i++) {
		uint32_t want = line_expected(lines[i]), got;
		unsigned long rate = 0;

		if (set_line(lines[i]) == UDI_OK)
			rate = mk_serial_reply(0)->baud;
		got = line_registers();
		qt_check(got == want && rate > lines[i].baud - lines[i].baud / 32 && rate < lines[i].baud + lines[i].baud / 32,
			 "%lu baud, %u data bits, parity %u, stop bits %u: registers %#x, real rate %lu", lines[i].baud,
			 lines[i].data_bits, lines[i].parity, lines[i].stop_bits, got, rate);
	}
	plain(9600);
	/* While bytes wait in the FIFO they still need the old rate. */
	hold(kind->status, kind->sending);
	mk_serial_set_line(0, &lines[0]);
	qt_run(300000);
	qt_check(line_registers() == line_expected(lines[3]), "SET_LINE waits while the transmitter is busy");
	release();
	qt_check(answer(0, 1000) == UDI_OK && line_registers() == line_expected(lines[0]), "and no longer");
	qt_check(QT_WAIT(interrupts_on() == on, 50), "the receive interrupt is on, the transmit interrupt off");

	hold(kind->status, kind->sending);
	mk_serial_set_line(0, &lines[1]);
	qt_run(50000);
	qt_check(!mk_serial_unbind() && QT_WAIT(!mk_serial_ready(), 100) && answer(0, 10) == UDI_STAT_TERMINATED &&
		 line_registers() >> 16 == line_expected(lines[0]) >> 16,
		 "the client unbinds, and what is in the FIFO goes out as it was meant to");
	release();
	qt_check(!interrupts_on() && (kind == &shakti_kind || !(REG(CTRL) & 2)), "the interrupts%s are off",
		 kind == &shakti_kind ? "" : " and the receiver");
	qt_check(!mk_serial_bind() && QT_WAIT(mk_serial_ready(), 1000) && talks(), "another client binds");
	plain(115200);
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
	qt_run(50000);
	qt_check(!qt_available("line"), "nothing of them goes out");

	/* The driver must not see the byte before the FLUSH. */
	hold(kind->status, kind == &opentitan_kind ? 0x2c : 0x01);
	qt_send("line", "x", 1);
	qt_run(50000);
	qt_hold_interrupts(true);
	release();
	qt_check(control(UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_RX) == UDI_OK, "FLUSH clears the receiver");
	qt_hold_interrupts(false);
	qt_run(50000);
	qt_check(!mk_serial_read(&c, 1) && talks(), "and what it held does not arrive");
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
	qt_unbind(kind->driver);
	qt_check(waiting > 4 && !tx->waiting && tx->terminated == terminated + waiting && tx->failed == failed,
		 "unbinding returned %u requests", tx->terminated - terminated);
	qt_check(answer(0, 0) == UDI_STAT_TERMINATED && answer(1, 0) == UDI_STAT_TERMINATED, "and two DRAINs");
	stuck(false);

	/* The device goes away, and comes back. */
	qt_rescan();
	if (!bound("after a rescan"))
		return;
	qt_check(talks(), "the line works");
	hold(kind->status, ALL);
	qt_check(QT_WAIT(mk_serial_rx_flags() & UDI_X_SERIAL_RX_GONE, 100), "registers of all ones: the device is gone");
	mk_serial_write(bytes, 10);
	qt_run(1000);
	qt_check(tx->failed == failed + 1 && control(UDI_X_SERIAL_CTRL_DRAIN, 0) == UDI_STAT_NOT_RESPONDING,
		 "every later request fails at once");
	qt_unbind(kind->driver);
	qt_rescan();
	qt_check(!qt_bound(kind->driver), "the driver refuses such a device");
	/* RX_THRESHOLD and FIFO_CTRL */
	hold(0x20, 0x40);
	qt_rescan();
	qt_check(!qt_bound(kind->driver), "and one whose register does not keep a value");
	release();
	qt_rescan();
	if (bound("the UART is back"))
		qt_check(talks(), "the line works");
}

static void start(const struct kind *k)
{
	kind = k;
	uart = DEVICE->name;
	hz = DEVICE->attrs[0].value;
}

static void all(void)
{
	const struct mk_serial_info *info = mk_serial_info();

	if (!bound("at first"))
		return;
	qt_check(info->kind == UDI_X_SERIAL_KIND_UART && info->fifo == kind->fifo && info->caps == kind->caps &&
		 info->max_baud == hz / 16 && info->min_baud == (kind == &opentitan_kind ? hz / 65536 : hz / 16 / 65535) + 1,
		 "a UART with FIFOs of %u, %lu to %lu baud", info->fifo, info->min_baud, info->max_baud);
	qt_check(plain(115200) == UDI_OK, "115200 baud");
	if (DEVICE->irqs[0].kind != QT_IRQ_NONE && !fast())
		return;
	data();
	if (DEVICE->irqs[0].kind != QT_IRQ_NONE)
		slow_client();
	stopped();
	requests();
	registers();
	flush();
}

void uart_opentitan(void)
{
	start(&opentitan_kind);
	all();
	unbind_and_loss();
}

/* ---- OpenTitan ------------------------------------------------------------- */

/* The model has no line that could be bad. INTR_TEST is the hardware's own way
 * to set the bits of its events. */
static void line_errors(void)
{
	struct mk_serial_counters c;
	uint8_t byte;

	qt_check(talks() && !mk_serial_rx_flags() && !counters().errors, "no receive error so far");
	POKE(INTR_TEST, 0xb8);
	qt_check(QT_WAIT(!REG(INTR_STATE), 100), "overflow, frame, break and parity error");
	qt_run(1000);
	c = counters();
	qt_check(mk_serial_rx_flags() == (UDI_X_SERIAL_RX_OVERRUN | UDI_X_SERIAL_RX_PARITY | UDI_X_SERIAL_RX_FRAMING |
					  UDI_X_SERIAL_RX_BREAK | UDI_X_SERIAL_RX_ERR_IMPRECISE) && c.breaks == 1,
		 "each is reported and counted once: %lu errors, %lu breaks", c.errors, c.breaks);
	qt_run(100000);
	qt_check(counters().errors == c.errors && !mk_serial_read(&byte, 1) && talks(), "and the line works on");
}

static void breaks(void)
{
	const struct mk_serial_tx *tx = mk_serial_tx();
	uint64_t start = qt_now();
	unsigned ms;
	uint8_t got[4];

	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, 200);
	qt_check(QT_WAIT(REG(OVRD) == 1, 100), "a break: the output is low");
	mk_serial_write("wait", 4);
	qt_run(100000);
	qt_check(REG(OVRD) == 1 && tx->waiting == 1 && !qt_available("line"), "data waits meanwhile");
	qt_check(answer(0, 1000) == UDI_OK && !REG(OVRD), "the break ends");
	ms = (unsigned)((qt_now() - start) / 1000000);
	qt_check(ms >= 200 && ms < 300, "after %u ms", ms);
	qt_check(qt_receive("line", got, 4, 200) == 4 && !memcmp(got, "wait", 4), "and the data goes out");

	hold(STATUS, 0x20);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, 200);
	qt_run(50000);
	qt_check(!REG(OVRD) && control(UDI_X_SERIAL_CTRL_BREAK, 200) == UDI_STAT_BUSY, "a break waits for the FIFO");
	mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_TX);
	qt_check(answer(1, 100) == UDI_OK && answer(0, 0) == UDI_STAT_ABORTED, "and FLUSH aborts it");
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, 200);
	qt_check(answer(0, 3000) == UDI_STAT_TIMEOUT && !REG(OVRD), "it does not wait for ever");
	release();

	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, 10000);
	qt_check(QT_WAIT(REG(OVRD) == 1, 100) && !mk_serial_unbind() && answer(0, 100) == UDI_STAT_TERMINATED &&
		 QT_WAIT(!REG(OVRD), 10), "the client unbinds during a break, which ends it");
	qt_check(!mk_serial_bind() && QT_WAIT(mk_serial_ready(), 1000) && talks(), "another client binds");
}

static void foreign_interrupt(void)
{
	uint8_t c;

	qt_unclaimed();
	qt_inject(uart, 0, INTR_STATE, 0, 1);
	qt_send("line", "y", 1);
	qt_check(QT_WAIT(mk_serial_read(&c, 1), 100) && c == 'y' && qt_unclaimed() == 1,
		 "an interrupt of another device is not claimed");
	/* Lost ones cost time only. */
	qt_hold_interrupts(true);
	qt_check(talks(), "without interrupts the UART is polled");
	qt_hold_interrupts(false);
}

void uart_errors(void)
{
	start(&opentitan_kind);
	if (!bound("at first"))
		return;
	line_errors();
	breaks();
	foreign_interrupt();
	qt_unbind(kind->driver);
}

/* A platform that has no interrupt for it. */
#define OT_UART	{ .base = OPENTITAN_UART, .size = 0x400, .widths = 4 }
const struct qt_device uart_bare = {
	.name = "bare", .compatible = { "lowrisc,opentitan-uart" }, .regs = { OT_UART },
	.attrs = { QT_U32("plat_clock_frequency", OPENTITAN_UART_CLOCK) },
};

void uart_polled(void)
{
	uint8_t want[300], got[300];
	size_t n;

	start(&opentitan_kind);
	if (!bound("without an interrupt"))
		return;
	qt_pattern(want, sizeof want, 3);
	mk_serial_write(want, sizeof want);
	qt_check(qt_receive("line", got, sizeof got, 2000) == sizeof got && !memcmp(got, want, sizeof got), "output");
	qt_send("line", want, sizeof want);
	n = take(got, sizeof got, 10000);
	qt_check(n == sizeof got && !memcmp(got, want, sizeof got) && !qt_interrupts(NULL), "input, by polling");
	qt_check(!REG(INTR_ENABLE), "the UART's interrupts stay off");
	qt_unbind(kind->driver);
}

/* Three descriptions that the driver cannot use, before the right one. */
const struct qt_device uart_clockless = { .name = "clockless", .compatible = { "lowrisc,opentitan-uart" }, .regs = { OT_UART } };
const struct qt_device uart_slow = {
	.name = "slow", .compatible = { "lowrisc,opentitan-uart" }, .regs = { OT_UART },
	.attrs = { QT_U32("plat_clock_frequency", 70000) },
};
const struct qt_device uart_cut = {
	.name = "cut", .compatible = { "lowrisc,opentitan-uart" }, .regs = { { .base = OPENTITAN_UART, .size = 0x30, .widths = 4 } },
	.attrs = { QT_U32("plat_clock_frequency", OPENTITAN_UART_CLOCK) },
};

void uart_choice(void)
{
	start(&opentitan_kind);
	if (bound("of four descriptions one is good"))
		qt_check(talks(), "the line works");
}

/* ---- SHAKTI ----------------------------------------------------------------- */

/* The model has neither the interrupt nor the bit that says that everything is
 * sent. This is the hardware as its manual describes it, made by the test. */
static bool wire(void)
{
	return qt_read(SHAKTI_UART + S_IEN, 1, QT_LITTLE) & (qt_read(SHAKTI_UART + S_STATUS, 1, QT_LITTLE) | 1);
}

static void empty_bit(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	(void)width;
	if (offset == S_STATUS && !write)
		bytes[0] |= 1;
}

const struct qt_device shakti_wired = {
	.name = "wired", .compatible = { "shakti,uart" },
	.regs = { { .base = SHAKTI_UART, .size = 0x100, .widths = 1 | 2 | 4, .extra = empty_bit } },
	.irqs = { QT_ASSERTED(wire) }, .attrs = { QT_U32("plat_clock_frequency", SHAKTI_CLOCK) },
};

/* The register can be written in the model. The errors stay set. */
static void shakti_errors(void)
{
	struct mk_serial_counters c;

	qt_check(!mk_serial_rx_flags() && !counters().errors, "no receive error so far");
	qt_write(SHAKTI_UART + S_STATUS, 1, QT_LITTLE, 0xf0);
	qt_run(200000);
	c = counters();
	qt_check(mk_serial_rx_flags() == (UDI_X_SERIAL_RX_OVERRUN | UDI_X_SERIAL_RX_PARITY | UDI_X_SERIAL_RX_FRAMING |
					  UDI_X_SERIAL_RX_BREAK | UDI_X_SERIAL_RX_ERR_IMPRECISE) && c.breaks == 1,
		 "error bits that stay are counted once: %lu errors, %lu breaks", c.errors, c.breaks);
	qt_write(SHAKTI_UART + S_STATUS, 1, QT_LITTLE, 0);
	qt_run(50000);
	qt_write(SHAKTI_UART + S_STATUS, 1, QT_LITTLE, 0x80);
	qt_run(50000);
	qt_check(counters().breaks == 2, "and again when they come again");
	qt_write(SHAKTI_UART + S_STATUS, 1, QT_LITTLE, 0);
	qt_run(50000);
	qt_check(talks(), "the line works on");
}

void uart_shakti(void)
{
	start(&shakti_kind);
	all();
	shakti_errors();
	if (DEVICE->irqs[0].kind != QT_IRQ_NONE) {
		uint8_t c;

		qt_unclaimed();
		qt_inject(uart, 0, S_IEN, 0, 1);
		qt_send("line", "y", 1);
		qt_check(QT_WAIT(mk_serial_read(&c, 1), 100) && c == 'y' && qt_unclaimed() == 1,
			 "an interrupt of another device is not claimed");
	}
	unbind_and_loss();
}
