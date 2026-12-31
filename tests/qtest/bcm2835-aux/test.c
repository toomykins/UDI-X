/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_bcm2835_aux on two boards, with the test at the other end of the line. */
#include <stdio.h>
#include <string.h>
#define UDI_X_SERIAL_VERSION 0x091
#include <udi.h>
#include <udi_x_serial.h>
#include "boards/raspi0.h"
#include "boards/raspi2b.h"
#include "mk_serial.h"

/* Registers, from "BCM2835 ARM Peripherals" 2.2. */
#define IIR	0x08
#define LSR	0x14

#define NONE	UDI_X_SERIAL_PARITY_NONE
#define STOP_1	UDI_X_SERIAL_STOP_1
#define XON	0x11
#define XOFF	0x13
#define ALL	0xffffffff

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

/* Give the line status register a value, or its own again. */
static void line_status(uint32_t value)
{
	qt_inject("uart1", 0, LSR, value, value ? ~0u : 0);
}

/* The transmitter never has room. The model would still say with an endless
 * interrupt that its FIFO is empty, so there is none. */
static void stuck(bool on)
{
	qt_hold_interrupts(on);
	line_status(on ? 0x40 : 0);
}

static size_t take(uint8_t *to, size_t size, unsigned ms)
{
	size_t n = 0;

	QT_WAIT((n += mk_serial_read(to + n, size - n)) == size, ms);
	return n;
}

static bool bound(const char *when)
{
	return qt_check(qt_bound("bcmaux") == 1 && QT_WAIT(mk_serial_ready(), 1000), "%s: the driver and its client are bound",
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
	unsigned long interrupts = qt_interrupts("uart1");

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
	interrupts = qt_interrupts("uart1") - interrupts;
	qt_check(interrupts >= total / 64 && spent < 60000000, "%lu interrupts, and it took %u us", interrupts,
		 (unsigned)(spent / 1000));
}

/* The client has a buffer of 8 KiB, the driver one of 1 KiB and the UART 8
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
		{ { 300, 8, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 40000000, 8, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 24000000, 8, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },	/* 30% off */
		{ { 9600, 6, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 9, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_NOT_SUPPORTED },
		{ { 9600, 8, UDI_X_SERIAL_PARITY_EVEN, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, NONE, UDI_X_SERIAL_STOP_2, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, NONE, STOP_1, UDI_X_SERIAL_FLOW_RTS_CTS, 0, 0 }, UDI_STAT_NOT_SUPPORTED },
		{ { 9600, 8, NONE, STOP_1, 0, 2000, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, NONE, STOP_1, 0, 100, 200 }, UDI_STAT_INVALID_STATE },
	};
	unsigned i, right = 0;

	for (i = 0; i < sizeof bad / sizeof *bad; i++)
		right += set_line(bad[i].line) == bad[i].status;
	qt_check(right == i, "%u of %u impossible settings are refused", right, i);
	qt_check(control(UDI_X_SERIAL_CTRL_SET_MODEM, 0) == UDI_STAT_NOT_SUPPORTED &&
		 control(UDI_X_SERIAL_CTRL_SEND_XCHAR, 'x') == UDI_STAT_NOT_SUPPORTED &&
		 control(200, 0) == UDI_STAT_NOT_SUPPORTED && control(UDI_X_SERIAL_CTRL_BREAK, 0) == UDI_STAT_INVALID_STATE &&
		 control(UDI_X_SERIAL_CTRL_BREAK, 10001) == UDI_STAT_INVALID_STATE &&
		 control(UDI_X_SERIAL_CTRL_FLUSH, 4) == UDI_STAT_INVALID_STATE, "so are six other requests");
	qt_check(control(UDI_X_SERIAL_CTRL_DRAIN, 0) == UDI_OK && talks(), "and the UART works on");
}

/* The transmitter never has room, or bytes hide in the receiver. */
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
	line_status(0x60);
	qt_send("line", "lost", 4);
	qt_run(10000);
	qt_check(control(UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_RX) == UDI_OK, "FLUSH clears the receiver");
	line_status(0);
	qt_hold_interrupts(false);
	qt_run(50000);
	qt_check(!mk_serial_read(&c, 1) && talks(), "and what it held does not arrive");
}

static void odd_status(void)
{
	uint8_t c;

	qt_check(!mk_serial_rx_flags(), "no receive error so far");
	qt_inject("uart1", 0, LSR, 0x63, 1);
	qt_send("line", "x", 1);
	qt_check(QT_WAIT(mk_serial_read(&c, 1), 100) && c == 'x' && counters().errors == 1 &&
		 mk_serial_rx_flags() == (UDI_X_SERIAL_RX_OVERRUN | UDI_X_SERIAL_RX_ERR_IMPRECISE),
		 "an overrun is reported and counted");

	/* The line is shared with two SPI masters. */
	qt_unclaimed();
	qt_inject("uart1", 0, IIR, 0xc1, 1);
	qt_send("line", "y", 1);
	qt_check(QT_WAIT(mk_serial_read(&c, 1), 100) && c == 'y' && qt_unclaimed() == 1,
		 "an interrupt of another device is not claimed");
}

static void unbind_and_loss(void)
{
	static const uint8_t bytes[1000];
	const struct mk_serial_tx *tx = mk_serial_tx();
	unsigned waiting, terminated = tx->terminated, failed = tx->failed;

	/* Unbind with a full transmitter. */
	stuck(true);
	mk_serial_write(bytes, sizeof bytes);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, 100);
	mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_DRAIN, 0);
	qt_run(100000);
	waiting = tx->waiting;
	qt_unbind("bcmaux");
	qt_check(waiting > 4 && !tx->waiting && tx->terminated == terminated + waiting && !tx->failed,
		 "unbinding returned %u requests", tx->terminated - terminated);
	qt_check(answer(0, 0) == UDI_STAT_TERMINATED && answer(1, 0) == UDI_STAT_TERMINATED, "a BREAK and a DRAIN");
	stuck(false);

	/* The device goes away, and comes back. */
	qt_rescan();
	if (!bound("after a rescan"))
		return;
	qt_check(talks(), "the line works");
	line_status(ALL);
	qt_send("line", "z", 1);
	qt_check(QT_WAIT(mk_serial_rx_flags() & UDI_X_SERIAL_RX_GONE, 100), "registers of all ones: the device is gone");
	mk_serial_write(bytes, 10);
	qt_run(1000);
	qt_check(tx->failed == failed + 1 && control(UDI_X_SERIAL_CTRL_DRAIN, 0) == UDI_STAT_NOT_RESPONDING,
		 "every later request fails at once");
	qt_unbind("bcmaux");
	qt_rescan();
	qt_check(!qt_bound("bcmaux"), "the driver refuses such a device");
	line_status(0);
	qt_inject("uart1", 0, IIR, 0, ~0u);
	qt_rescan();
	qt_check(!qt_bound("bcmaux"), "and one that is no mini UART");
	qt_inject("uart1", 0, IIR, 0, 0);
	qt_rescan();
	if (bound("the UART is back"))
		qt_check(talks(), "the line works");
}

static void run(void)
{
	const struct mk_serial_info *info = mk_serial_info();

	if (!bound("at first"))
		return;
	qt_check(info->kind == UDI_X_SERIAL_KIND_UART && info->fifo == 8 && info->min_baud == 477 &&
		 info->max_baud == 31250000 && info->caps == (UDI_X_SERIAL_CAP_XON_XOFF | UDI_X_SERIAL_CAP_BREAK),
		 "a UART with FIFOs of %u, %lu to %lu baud", info->fifo, info->min_baud, info->max_baud);
	data();
	slow_client();
	stopped();
	requests();
	flush();
	odd_status();
	unbind_and_loss();
}

/* ---- the registers that the model ignores -------------------------------- */

/* QEMU's trace has every write to the block, from the first one on. */
static struct { unsigned offset, value; } writes[20000];

static unsigned traced(void)
{
	FILE *log = fopen(qt_path("guest-errors.log"), "r");
	unsigned long long address, value;
	unsigned n = 0;
	char line[300], *at;

	qt_qemu_finish();
	while (log && fgets(line, sizeof line, log))
		if (strstr(line, "bcm2835-aux") && (at = strstr(line, " addr ")) &&
		    sscanf(at, " addr %llx value %llx", &address, &value) == 2 && n < 20000) {
			writes[n].offset = (unsigned)(address - RASPI0_AUX);
			writes[n++].value = (unsigned)value;
		}
	if (log)
		fclose(log);
	return n;
}

static unsigned last(unsigned offset)
{
	unsigned i = traced();

	while (i-- > 0)
		if (writes[i].offset == offset)
			return writes[i].value;
	return ~0u;
}

/* The last time that both directions were stopped, what came next? */
static bool programmed(unsigned lcr, unsigned divisor, unsigned rts, unsigned directions)
{
	unsigned n = traced(), i = n;

	while (i-- > 0)
		if (writes[i].offset == 0x60 && !writes[i].value)
			break;
	if (i >= n || n - i < 6)
		return false;
	i++;
	if (writes[i].offset != 0x4c || writes[i].value != lcr || writes[i + 1].offset != 0x68 ||
	    writes[i + 1].value != divisor)
		return false;
	i += 2;
	if (writes[i].offset == 0x48)		/* clears a FIFO */
		i++;
	return i + 1 < n && writes[i].offset == 0x50 && writes[i].value == rts && writes[i + 1].offset == 0x60 &&
		writes[i + 1].value == directions;
}

/* The client has left since write number from. The FIFO may still be sending,
 * so nothing may have stopped the transmitter or changed its rate. */
static bool closed(unsigned from)
{
	unsigned n = traced(), i;

	for (i = from; i < n; i++)
		if (writes[i].offset == 0x68 || (writes[i].offset == 0x60 && !(writes[i].value & 2)))
			return false;
	return from < n && last(0x44) == 0 && last(0x4c) == 3 && last(0x50) == 0 && last(0x60) == 2;
}

static void registers(void)
{
	static const struct mk_serial_line lines[] = {
		{ 115200, 8, NONE, STOP_1, 0, 0, 0 }, { 57600, 7, NONE, STOP_1, 0, 0, 0 },
		{ 3125000, 8, NONE, STOP_1, 0, 0, 0 }, { 480, 8, NONE, STOP_1, 0, 0, 0 },
		{ 9600, 8, NONE, STOP_1, 0, 0, 0 },
	};
	unsigned clock = qt_fault("wrong-clock") ? 260000000 : 250000000, i, divisor, from;
	uint64_t start;

	if (!bound("at first"))
		return;
	traced();
	qt_check(writes[0].offset == 4 && writes[0].value == 1, "the driver first enables the UART");
	qt_check(programmed(3, 3254, 2, 3), "the line starts at 9600 8N1 with RTS");
	for (i = 0; i < sizeof lines / sizeof *lines; i++) {
		divisor = (unsigned)((clock / 8.0 / lines[i].baud) + 0.5) - 1;
		qt_check(set_line(lines[i]) == UDI_OK && programmed(lines[i].data_bits == 8 ? 3 : 0, divisor, 2, 3) &&
			 mk_serial_reply(0)->baud == (250000000 / 8 + (divisor + 1) / 2) / (divisor + 1),
			 "%lu baud, %u bits: divisor %u, %lu baud", lines[i].baud, lines[i].data_bits, last(0x68),
			 mk_serial_reply(0)->baud);
	}
	qt_run(10000);
	qt_check(last(0x44) == 0x0d, "the receive interrupt is on, the transmit interrupt off");

	start = qt_now();
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, 100);
	qt_run(50000);
	qt_check(last(0x4c) == 0x43, "a break begins");
	mk_serial_write("after", 5);
	qt_run(20000);
	qt_check(!qt_available("line"), "nothing is sent during it");
	qt_check(answer(0, 1000) == UDI_OK && last(0x4c) == 3 && qt_now() - start >= 100000000 &&
		 qt_now() - start < 125000000, "it ends after %u us", (unsigned)((qt_now() - start) / 1000));
	qt_check(qt_receive("line", (uint8_t[5]){ 0 }, 5, 100) == 5, "then the output goes on");

	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, 5000);
	qt_run(50000);
	from = traced();
	qt_check(last(0x4c) == 0x43 && !mk_serial_unbind() && QT_WAIT(!mk_serial_ready(), 100) &&
		 answer(0, 10) == UDI_STAT_TERMINATED, "the client unbinds during a break");
	qt_check(closed(from), "the break ends, RTS, receiver and interrupts are off, the transmitter goes on");
	qt_check(!mk_serial_bind() && QT_WAIT(mk_serial_ready(), 1000) && programmed(3, 3254, 2, 3) && talks(),
		 "another client binds");

	/* The transmitter is busy, so SET_LINE has to wait, and the client leaves. */
	line_status(0x20);
	from = traced();
	mk_serial_set_line(0, &lines[1]);
	qt_run(50000);
	qt_check(!mk_serial_unbind() && QT_WAIT(!mk_serial_ready(), 100) && answer(0, 10) == UDI_STAT_TERMINATED &&
		 closed(from), "what is in the FIFO goes out as the last client had it");
	line_status(0);
	qt_check(!mk_serial_bind() && QT_WAIT(mk_serial_ready(), 1000) && talks(), "and one more");

	/* The SPI masters are on: their enable bits must stay. */
	qt_unbind("bcmaux");
	qt_inject("uart1", 1, 4, 6, 1);
	qt_rescan();
	qt_check(last(4) == 7 && qt_bound("bcmaux") == 1, "the enable bits of the SPI masters stay");
}

/* A platform that enables the UART itself, and has no interrupt for it. */
static const struct qt_device bare = {
	.name = "uart1", .compatible = { "brcm,bcm2835-aux-uart" },
	.regs = { { .base = RASPI0_AUX + 0x40, .size = 0x40, .widths = 4 } },
	.attrs = { QT_U32("plat_clock_frequency", 250000000) },
};
static void polled(void)
{
	uint8_t want[300], got[300];

	if (!bound("without an interrupt"))
		return;
	qt_pattern(want, sizeof want, 3);
	mk_serial_write(want, sizeof want);
	qt_check(qt_receive("line", got, sizeof got, 1000) == sizeof got && !memcmp(got, want, sizeof got), "output");
	qt_send("line", want, sizeof want);
	qt_check(take(got, sizeof got, 1000) == sizeof got && !memcmp(got, want, sizeof got) && !qt_interrupts(NULL),
		 "input, by polling");
	/* The SPI masters may have a handler on the line. */
	qt_check(qt_read(RASPI0_AUX + 0x44, 4, QT_LITTLE) == 0xc0, "the UART's interrupts stay off");
	qt_unbind("bcmaux");
}

/* Three descriptions that the driver cannot use, before the right one. */
#define UART	{ .base = RASPI0_AUX + 0x40, .size = 0x40, .widths = 4 }
static const struct qt_device slow = {
	.name = "slow", .compatible = { "brcm,bcm2835-aux-uart" }, .regs = { UART },
	.attrs = { QT_U32("plat_clock_frequency", 70000) },
};
static const struct qt_device clockless = {
	.name = "clockless", .compatible = { "brcm,bcm2835-aux-uart" }, .regs = { UART },
};
static const struct qt_device cut = {
	.name = "cut", .compatible = { "brcm,bcm2835-aux-uart" },
	.regs = { { .base = RASPI0_AUX + 0x40, .size = 0x20, .widths = 4 } },
	.attrs = { QT_U32("plat_clock_frequency", 250000000) },
};

static void choice(void)
{
	if (bound("of four descriptions one is good"))
		qt_check(talks(), "the line works");
}

#define SERIAL	"-chardev", "socket,id=line,fd={link:line}", "-serial", "null", "-serial", "chardev:line"
#define CASE(name_, board_, device_, run_, ...) { .name = name_, .board = &board_, .devices = QT_DEVICES(&device_), \
	.links = { "line" }, .run = run_, .intercept = { "/machine/soc/peripherals/aux", "sysbus-irq" }, \
	.args = QT_LIST(SERIAL, ##__VA_ARGS__)

const struct qt_case qt_cases[] = {
	CASE("raspi0", raspi0, raspi0_uart1, run) },
	CASE("raspi2b", raspi2b, raspi2b_uart1, run) },
	CASE("registers", raspi0, raspi0_uart1, registers, "-trace", "memory_region_ops_write"),
		.guest_errors = "the log holds the trace of register writes" },
	CASE("polled", raspi0, bare, polled) },
	{ .name = "choice", .board = &raspi0, .devices = QT_DEVICES(&slow, &clockless, &cut, &raspi0_uart1),
	  .links = { "line" }, .run = choice, .intercept = { "/machine/soc/peripherals/aux", "sysbus-irq" },
	  .args = QT_LIST(SERIAL) },
	{0}
};
