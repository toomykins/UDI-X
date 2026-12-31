/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_mcf_uart on two ColdFire boards, with the test at the other end of the
 * line. */
#include <stdio.h>
#include <string.h>
#define UDI_X_SERIAL_VERSION 0x091
#include <udi.h>
#include <udi_x_serial.h>
#include "boards/coldfire.h"
#include "mk_serial.h"

/* Registers, from the MCF5206 User's Manual. */
#define UMR	0x00
#define USR	0x04
#define UCSR	0x04
#define UCR	0x08
#define UTB	0x0c
#define UIPCR	0x10
#define UACR	0x10
#define UISR	0x14
#define UIMR	0x14
#define UBG1	0x18
#define UBG2	0x1c
#define UOP1	0x38
#define UOP0	0x3c

#define RXRDY	0x01		/* USR */
#define FFULL	0x02
#define TXRDY	0x04
#define TXEMP	0x08
#define OE	0x10
#define PE	0x20
#define FE	0x40
#define RB	0x80
#define IDLE_TX	(TXRDY | TXEMP)

#define NONE	UDI_X_SERIAL_PARITY_NONE
#define ODD	UDI_X_SERIAL_PARITY_ODD
#define EVEN	UDI_X_SERIAL_PARITY_EVEN
#define MARK	UDI_X_SERIAL_PARITY_MARK
#define SPACE	UDI_X_SERIAL_PARITY_SPACE
#define STOP_1	UDI_X_SERIAL_STOP_1
#define STOP_15	UDI_X_SERIAL_STOP_1_5
#define STOP_2	UDI_X_SERIAL_STOP_2
#define RTS_CTS	UDI_X_SERIAL_FLOW_RTS_CTS

#define CLIENT	8192		/* what the test client buffers */
#define LOTS	12000		/* more than all buffers hold */

static const struct mk_serial_line normal = { 115200, 8, NONE, STOP_1, 0, 0, 0 };
static const struct mk_serial_line rts_cts = { 115200, 8, NONE, STOP_1, RTS_CTS, 0, 0 };
static uint8_t want[LOTS], got[LOTS];

static uint64_t base(void)
{
	return qt_case->devices[0]->regs[0].base;
}

static unsigned reg(unsigned offset)
{
	return (unsigned)qt_read(base() + offset, 1, QT_BIG);
}

/* The model's pointer stays at UMR2 after the driver has written both. */
static unsigned umr1(void)
{
	unsigned v;

	qt_write(base() + UCR, 1, QT_BIG, 0x10);
	v = reg(UMR);
	qt_write(base() + UMR, 1, QT_BIG, v);
	return v;
}

static void inject(unsigned offset, uint32_t value, unsigned count)
{
	qt_inject(qt_case->devices[0]->name, 0, offset, value, count);
}

static udi_status_t answer(unsigned slot, unsigned ms)
{
	enum mk_serial_status status;

	if (!QT_WAIT(mk_serial_ctrl_done(slot, &status), ms))
		qt_fatal("control request %u is not answered", slot);
	return mk_serial_reply(slot)->status;
}

static bool answered(unsigned slot)
{
	enum mk_serial_status status;

	return mk_serial_ctrl_done(slot, &status);
}

static udi_status_t control(unsigned op, unsigned long argument)
{
	return mk_serial_ctrl(0, op, argument) ? UDI_STAT_BUSY : answer(0, 20000);
}

static udi_status_t set(const struct mk_serial_line *line)
{
	return mk_serial_set_line(0, line) ? UDI_STAT_BUSY : answer(0, 1000);
}

static struct mk_serial_counters counters(void)
{
	struct mk_serial_counters c;

	if (mk_serial_get_counters() || !QT_WAIT(mk_serial_counters_done(&c), 1000))
		qt_fatal("no counters");
	return c;
}

/* What the driver delivers until it has nothing more for 50 ms. */
static size_t read_all(uint8_t *to, size_t size)
{
	size_t n = 0, more;

	do {
		more = 0;
		QT_WAIT((more = mk_serial_read(to + n, size - n)) != 0, 50);
		n += more;
	} while (more);
	return n;
}

static void write_all(const uint8_t *from, size_t size)
{
	size_t n = 0;

	if (!QT_WAIT((n += mk_serial_write(from + n, size - n)) == size, 1000))
		qt_fatal("the driver took %zu bytes of %zu", n, size);
}

static bool sends(const char *text)
{
	uint8_t in[16];
	size_t n = strlen(text);

	return qt_receive("line", in, n, 100) == n && !memcmp(in, text, n);
}

static void data(void)
{
	static const size_t sizes[] = { 1, 2, 31, 32, 33, 64, 65, 1024, 4096 };
	struct mk_serial_counters before = counters(), after;
	size_t i, n, k, total = 0;
	uint64_t start, spent = 0;
	unsigned long interrupts = qt_interrupts(NULL);

	for (i = 0; i < sizeof sizes / sizeof *sizes; i++) {
		size_t size = sizes[i];

		total += size;
		qt_pattern(want, size, (uint32_t)i);
		start = qt_now();
		write_all(want, size);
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
			QT_WAIT((n += mk_serial_read(got + n, size - n)) == k, 1000);
		}
		spent += qt_now() - start;
		if (qt_fault("changed-input"))
			want[size / 2] ^= 4;
		qt_check(n == size && !memcmp(got, want, size), "%zu bytes in", size);
	}
	after = counters();
	qt_check(after.tx - before.tx == total && after.rx - before.rx == total && after.errors == before.errors,
		 "the driver counted %lu bytes out, %lu in and no error", after.tx - before.tx, after.rx - before.rx);
	/* The driver also polls every 20 ms. Neither direction may rely on that. */
	interrupts = qt_interrupts(NULL) - interrupts;
	qt_check(interrupts >= total / 32, "%lu interrupts", interrupts);
	qt_check(spent < 100000000, "it took %u us", (unsigned)(spent / 1000));
	qt_check(control(UDI_X_SERIAL_CTRL_DRAIN, 1000) == UDI_OK, "DRAIN succeeds");
	interrupts = qt_interrupts(NULL);
	qt_run(10000);
	qt_check(qt_interrupts(NULL) == interrupts, "an idle line gives no interrupts");
}

static void seven_bits(void)
{
	static const struct mk_serial_line line = { 9600, 7, EVEN, STOP_1, 0, 0, 0 };
	const uint8_t sent[] = { 0xe1, 0x62, 0xff }, data[] = { 0x61, 0x62, 0x7f };
	uint8_t out[4];

	qt_check(set(&line) == UDI_OK && umr1() == 0x02 && reg(UMR) == 7, "7 bits and even parity");
	write_all(sent, 3);
	qt_check(qt_receive("line", out, 3, 100) == 3 && !memcmp(out, data, 3), "7 bits go out");
	qt_check(set(&normal) == UDI_OK, "8 bits again");
}

/* The bytes all wait in the device when the driver looks. */
static void burst(const char *bytes, uint8_t *in)
{
	size_t n = strlen(bytes);
	uint8_t tick;

	/* Right after a tick, which takes this one, nobody looks for 20 ms. */
	qt_hold_interrupts(true);
	qt_send("line", "x", 1);
	if (!QT_WAIT(mk_serial_read(&tick, 1), 100))
		qt_fatal("no tick");
	qt_send("line", bytes, n);
	qt_run(2000);
	qt_hold_interrupts(false);
	qt_check(read_all(in, 8) == n && !memcmp(in, bytes, n), "%s arrives", bytes);
}

/* Receive errors that a socket cannot cause are put into the status register. */
static void errors(void)
{
	static const struct { uint32_t bit; uint8_t byte; unsigned flag; const char *name; } kinds[] = {
		{ PE, 'p', UDI_X_SERIAL_RX_PARITY, "parity" },
		{ FE, 'f', UDI_X_SERIAL_RX_FRAMING, "framing" },
		{ RB, 0, UDI_X_SERIAL_RX_BREAK, "break" },
	};
	struct mk_serial_counters before = counters(), after;
	unsigned i, seen = mk_serial_rx_flags();
	uint8_t byte;

	qt_check(!(seen & ~(unsigned)UDI_X_SERIAL_RX_MODEM), "no receive error so far");
	for (i = 0; i < 3; i++) {
		inject(USR, IDLE_TX | RXRDY | kinds[i].bit, 1);
		qt_send("line", &kinds[i].byte, 1);
		seen |= kinds[i].flag;
		qt_check(QT_WAIT(mk_serial_read(&byte, 1), 100) && byte == kinds[i].byte && !qt_injections_left() &&
			 mk_serial_rx_flags() == seen, "%s: flags 0x%x", kinds[i].name, mk_serial_rx_flags());
	}
	/* The FIFO was full as a character was lost. Three come before the gap. */
	qt_hold_interrupts(true);
	qt_send("line", "x", 1);
	qt_check(QT_WAIT(mk_serial_read(&byte, 1), 100), "polled");
	qt_send("line", "123", 3);
	qt_run(2000);
	inject(USR, IDLE_TX | RXRDY | FFULL | OE, 1);
	qt_hold_interrupts(false);
	qt_check(read_all(got, 8) == 3 && !memcmp(got, "123", 3) && !qt_injections_left() &&
		 mk_serial_rx_flags() == seen, "the 3 characters before an overrun are good");
	seen |= UDI_X_SERIAL_RX_OVERRUN;
	qt_send("line", "4", 1);
	qt_check(QT_WAIT(mk_serial_read(&byte, 1), 100) && byte == '4' && mk_serial_rx_flags() == seen,
		 "the one after it has the flag");
	inject(USR, IDLE_TX | OE, 1);
	qt_check(QT_WAIT(!qt_injections_left(), 100) && !read_all(&byte, 1), "an overrun alone delivers nothing");
	after = counters();
	qt_check(after.errors - before.errors == 5 && after.breaks == 1, "%lu errors are counted",
		 after.errors - before.errors);
	burst("abc", got);
	/* The model takes a break from the socket as a zero character without RB,
	 * and sets DB, which the driver leaves masked. */
	qt_qmp("{\"execute\": \"chardev-send-break\", \"arguments\": {\"id\": \"line\"}}");
	qt_check(QT_WAIT(mk_serial_read(&byte, 1), 100) && byte == 0 && (reg(UISR) & 4),
		 "a break of the socket's");
	burst("def", got);
}

/* More input than all buffers hold, while the client reads nothing. */
static void flood(void)
{
	struct mk_serial_counters before, after;
	uint8_t more[500];
	size_t n, kept;

	qt_pattern(want, LOTS, 7);
	qt_check(set(&rts_cts) == UDI_OK && umr1() == 0x93 && reg(UMR) == 0x17, "RTS/CTS flow control");
	before = counters();
	qt_send("line", want, LOTS);
	qt_run(1000000);
	after = counters();
	n = after.rx - before.rx;
	qt_check(n > CLIENT && n <= CLIENT + 4 * 64 + 768 && (reg(USR) & FFULL) && mk_serial_held() == 4 &&
		 control(UDI_X_SERIAL_CTRL_GET_MODEM, 0) == UDI_OK && mk_serial_reply(0)->modem == UDI_X_SERIAL_CTS,
		 "the driver leaves the FIFO full after %zu, and says that RTS is off", n);
	n = read_all(got, LOTS);
	after = counters();
	qt_check(n == LOTS && !memcmp(got, want, LOTS) && after.errors == before.errors,
		 "then all %zu bytes arrive", n);

	qt_check(set(&normal) == UDI_OK, "no flow control");
	before = after;
	qt_send("line", want, LOTS);
	qt_run(1000000);
	after = counters();
	kept = after.rx - before.rx;
	qt_check(kept >= CLIENT + 1024 && kept < LOTS && after.sw_overruns - before.sw_overruns == LOTS - kept,
		 "%zu bytes are kept, %lu are counted as lost", kept, after.sw_overruns - before.sw_overruns);
	/* The driver's buffer is full. With RTS/CTS what follows waits in the
	 * device, but for what the FIFO holds as SET_LINE empties it. */
	qt_check(set(&rts_cts) == UDI_OK && !(mk_serial_rx_flags() & UDI_X_SERIAL_RX_SW_OVERRUN),
		 "RTS/CTS flow control with a full buffer");
	qt_pattern(more, sizeof more, 11);
	qt_send("line", more, sizeof more);
	qt_run(100000);
	n = read_all(got, LOTS);
	before = counters();
	qt_check(n == kept + sizeof more && !memcmp(got, want, kept) && !memcmp(got + kept, more, sizeof more) &&
		 before.sw_overruns == after.sw_overruns, "the first %zu bytes arrive, and all of the %zu after the gap",
		 kept, n - kept);
	qt_check(mk_serial_rx_flags() & UDI_X_SERIAL_RX_SW_OVERRUN, "the gap is reported");
	qt_check(set(&normal) == UDI_OK, "no flow control again");
}

/* SET_LINE resets the receiver. What it holds then is not lost. */
static void set_line_keeps_input(void)
{
	uint8_t tick;

	qt_hold_interrupts(true);
	qt_send("line", "x", 1);
	qt_check(QT_WAIT(mk_serial_read(&tick, 1), 100), "polled");
	qt_send("line", "keep", 4);
	qt_run(2000);
	qt_check(reg(USR) & FFULL, "4 characters wait in the device");
	qt_check(set(&normal) == UDI_OK && read_all(got, 8) == 4 && !memcmp(got, "keep", 4),
		 "SET_LINE does not lose them");
	qt_hold_interrupts(false);
}

/* The transmitter takes n characters at the next look and no more. The model
 * always has room, the hardware for two characters at most. */
static void takes(unsigned n)
{
	inject(USR, TXRDY, n + 1);	/* the driver's first look is for input */
	qt_inject_also(qt_case->devices[0]->name, 0, USR, 0, ~0u);
}

static void trickle(void)
{
	static const unsigned steps[] = { 1, 2, 1, 3, 5, 31, 40, 40 };
	const struct mk_serial_tx *tx = mk_serial_tx();
	unsigned long bytes = tx->bytes;
	unsigned i, k, right = 0, sent = 0;

	want[0] = 'x';
	want[1] = 'y';
	qt_pattern(want + 2, 100, 12);
	/* Only the tick looks, so that each step is one look. */
	qt_hold_interrupts(true);
	inject(USR, 0, ~0u);
	mk_serial_write(want + 2, 100);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_SEND_XCHAR, 'x');
	mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_SEND_XCHAR, 'y');
	qt_check(answer(0, 100) == UDI_OK && answer(1, 100) == UDI_OK && !qt_available("line"),
		 "100 bytes and two SEND_XCHAR wait");
	for (i = 0; i < sizeof steps / sizeof *steps; i++) {
		k = steps[i] < 32 ? steps[i] : 32;	/* the driver's limit */
		k = k < 102 - sent ? k : 102 - sent;
		takes(steps[i]);
		right += qt_receive("line", got, 64, 25) == k && !memcmp(got, want + sent, k);
		sent += k;
	}
	qt_check(right == i && sent == 102 && !tx->waiting && tx->bytes - bytes == 100,
		 "%u of %u times what the transmitter takes goes out, in order and once", right, i);
	inject(USR, 0, 0);
	qt_hold_interrupts(false);
}

static void xon_xoff(void)
{
	static const struct mk_serial_line line = {
		115200, 8, NONE, STOP_1, UDI_X_SERIAL_FLOW_XON_XOFF, 512, 100
	};
	size_t n, k;
	unsigned waiting;
	uint8_t c;

	qt_check(set(&line) == UDI_OK, "XON/XOFF flow control");
	qt_send("line", qt_fault("no-xoff") ? "a\x14" "b" : "a\x13" "b", 3);
	n = read_all(got, 8);
	qt_check(n == 2 && got[0] == 'a' && got[1] == 'b', "XOFF is not delivered");
	write_all((const uint8_t *)"held", 4);
	qt_run(100000);
	waiting = mk_serial_tx()->waiting;
	qt_check(waiting == 1 && !qt_available("line"), "it stops the transmitter");
	qt_check(!mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_SEND_XCHAR, '!') && answer(0, 100) == UDI_OK && sends("!"),
		 "SEND_XCHAR passes it");
	qt_send("line", "\x11", 1);
	qt_check(sends("held") && !read_all(got, 1), "XON starts it again");

	/* The pattern without the two characters. */
	qt_pattern(want, LOTS, 8);
	for (n = 0; n < LOTS; n++)
		want[n] |= 0x80;
	for (k = 0; k < LOTS && !qt_available("line"); k += 100) {
		qt_send("line", want + k, 100);
		qt_run(20000);
	}
	qt_check(k < LOTS && qt_receive("line", &c, 1, 100) == 1 && c == 0x13, "XOFF is sent after %zu bytes", k);
	/* The transmitter is full, and then takes three characters. */
	qt_hold_interrupts(true);
	inject(USR, 0, ~0u);
	mk_serial_write((const uint8_t *)"0123456789", 10);
	n = read_all(got, LOTS);
	qt_check(n == k && !memcmp(got, want, k), "they all arrive");
	takes(3);
	n = qt_receive("line", got, 8, 25);
	qt_check(n == 3 && !memcmp(got, "\x11" "01", 3), "then XON is sent, before what waits");
	inject(USR, 0, 0);
	qt_hold_interrupts(false);
	qt_check(sends("23456789") && !qt_available("line"), "and the rest once");
	qt_check(set(&normal) == UDI_OK, "no flow control");
}

/* CTS changes. The model has no pin, so UIPCR says it once. */
static void modem(void)
{
	unsigned flags = mk_serial_rx_flags();

	qt_check(!(mk_serial_info()->caps & UDI_X_SERIAL_CAP_MODEM) && !(flags & UDI_X_SERIAL_RX_MODEM) &&
		 control(UDI_X_SERIAL_CTRL_GET_MODEM, 0) == UDI_OK &&
		 mk_serial_reply(0)->modem == (UDI_X_SERIAL_CTS | UDI_X_SERIAL_RTS), "CTS and RTS are on");
	inject(UIPCR, 0x11, ~0u);
	qt_run(50000);
	qt_check((mk_serial_rx_flags() & UDI_X_SERIAL_RX_MODEM) &&
		 control(UDI_X_SERIAL_CTRL_GET_MODEM, 0) == UDI_OK && mk_serial_reply(0)->modem == UDI_X_SERIAL_RTS,
		 "a change of CTS is reported");
	inject(UIPCR, 0, 0);
	qt_run(50000);
	qt_check(control(UDI_X_SERIAL_CTRL_SET_MODEM, 0) == UDI_OK &&
		 control(UDI_X_SERIAL_CTRL_GET_MODEM, 0) == UDI_OK && mk_serial_reply(0)->modem == UDI_X_SERIAL_CTS,
		 "SET_MODEM turns RTS off");
	qt_check(control(UDI_X_SERIAL_CTRL_SET_MODEM, 3) == UDI_OK &&
		 mk_serial_reply(0)->modem == (UDI_X_SERIAL_CTS | UDI_X_SERIAL_RTS), "and on");
}

/* TxRDY without TxEMP: a character is still on the wire. The model never shows
 * this. */
static void busy(void)
{
	static const struct mk_serial_line line = { 9600, 8, EVEN, STOP_1, 0, 0, 0 };
	unsigned before = umr1();

	inject(USR, TXRDY, ~0u);
	write_all((const uint8_t *)"z", 1);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	mk_serial_set_line(1, &line);
	qt_run(200000);
	qt_check(sends("z") && !answered(0) && !answered(1) && umr1() == before,
		 "DRAIN waits for the end of the last character");
	inject(USR, 0, 0);
	qt_check(answer(0, 100) == UDI_OK && answer(1, 100) == UDI_OK && umr1() == 0x03,
		 "then it ends, and SET_LINE after it");
	/* SET_LINE alone. A transmitter that CTS holds back never ends. */
	inject(USR, TXRDY, ~0u);
	write_all((const uint8_t *)"z", 1);
	mk_serial_set_line(0, &normal);
	qt_run(200000);
	qt_check(!answered(0) && umr1() == 0x03, "SET_LINE waits for it too");
	qt_check(answer(0, 400) == UDI_OK && umr1() == 0x13, "but not for ever");
	/* BREAK has a limit as well, and starts none then. */
	qt_check(!mk_serial_write((const uint8_t *)"z", 0) && mk_serial_write((const uint8_t *)"z", 1) == 1 &&
		 control(UDI_X_SERIAL_CTRL_BREAK, 10) == UDI_STAT_TIMEOUT, "BREAK gives up");
	inject(USR, 0, 0);
	qt_check(sends("zz"), "all was sent");
}

/* Neither TxRDY nor TxEMP. UISR still has TxRDY, so the interrupt would come
 * for ever: the driver does not get it. */
static void stuck(void)
{
	const struct mk_serial_tx *tx = mk_serial_tx();
	static const uint8_t bytes[1000];
	unsigned waiting;
	uint64_t start;

	qt_hold_interrupts(true);
	inject(USR, 0, ~0u);
	mk_serial_write(bytes, sizeof bytes);
	qt_run(100000);
	waiting = tx->waiting;
	qt_check(waiting == 16 && !tx->aborted, "%u requests wait for the transmitter", waiting);
	qt_check(!mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_SEND_XCHAR, 'x') &&
		 !mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_SEND_XCHAR, 'y') && answer(0, 100) == UDI_OK &&
		 answer(1, 100) == UDI_OK && !qt_available("line"), "two SEND_XCHAR are accepted");
	start = qt_now();
	qt_check(control(UDI_X_SERIAL_CTRL_DRAIN, 50) == UDI_STAT_TIMEOUT && qt_now() - start >= 50000000,
		 "DRAIN times out after %u us", (unsigned)((qt_now() - start) / 1000));
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	qt_run(100000);
	qt_check(!mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_TX | UDI_X_SERIAL_FLUSH_RX) &&
		 answer(1, 100) == UDI_OK && answer(0, 100) == UDI_STAT_ABORTED &&
		 !tx->waiting && tx->aborted == waiting, "FLUSH returns %u requests and ends another DRAIN",
		 tx->aborted);
	inject(USR, 0, 0);
	qt_hold_interrupts(false);
	write_all((const uint8_t *)"on", 2);
	qt_check(sends("xyon") && control(UDI_X_SERIAL_CTRL_DRAIN, 1000) == UDI_OK,
		 "the transmitter sends both and works again");
}

static void breaks(void)
{
	uint64_t start = qt_now();

	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, 100);
	qt_run(20000);
	write_all((const uint8_t *)"after", 5);
	qt_run(70000);
	qt_check(!answered(0) && !qt_available("line"), "nothing is sent during a break");
	qt_check(answer(0, 100) == UDI_OK && qt_now() - start >= 100000000 && qt_now() - start < 125000000,
		 "it ends after %u us", (unsigned)((qt_now() - start) / 1000));
	qt_check(sends("after"), "then the output goes on");
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, 5000);
	qt_run(50000);
	start = qt_now();
	qt_check(!mk_serial_abort(0) && answer(0, 100) == UDI_STAT_ABORTED && qt_now() - start < 10000000,
		 "a break can be aborted");
	qt_check(control(UDI_X_SERIAL_CTRL_BREAK, 0) == UDI_STAT_INVALID_STATE &&
		 control(UDI_X_SERIAL_CTRL_BREAK, 10001) == UDI_STAT_INVALID_STATE, "impossible lengths are refused");
	inject(USR, TXRDY, ~0u);
	write_all((const uint8_t *)"z", 1);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	qt_run(50000);
	qt_check(!mk_serial_abort(0) && answer(0, 100) == UDI_STAT_ABORTED, "a DRAIN can be aborted");
	inject(USR, 0, 0);
	qt_check(sends("z"), "and the output is not");
}

static void unbind(void)
{
	const struct mk_serial_tx *tx = mk_serial_tx();
	static const uint8_t bytes[1000];
	unsigned waiting;

	qt_check(!mk_serial_unbind() && QT_WAIT(!mk_serial_ready(), 1000), "the client unbinds");
	qt_run(1000);
	qt_send("line", "?", 1);
	qt_run(50000);
	qt_check(!(reg(USR) & RXRDY) && !(reg(UISR) & 2) && (reg(USR) & TXRDY), "the receiver is off");
	/* A character that nobody has taken stays in the device. */
	qt_write(base() + UCR, 1, QT_BIG, 1);
	qt_check(QT_WAIT(reg(USR) & RXRDY, 100), "a character for nobody");
	qt_check(!mk_serial_bind() && QT_WAIT(mk_serial_ready(), 1000), "the client binds again");
	qt_check(!read_all(got, 8), "it does not get that character");
	qt_send("line", "again", 5);
	qt_check(read_all(got, 8) == 5 && !memcmp(got, "again", 5), "it receives");

	qt_hold_interrupts(true);
	inject(USR, 0, ~0u);
	mk_serial_write(bytes, sizeof bytes);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	mk_serial_set_line(1, &normal);
	qt_run(100000);
	waiting = tx->waiting;
	qt_unbind("mcfuart");
	qt_check(waiting == 16 && !tx->waiting && tx->terminated == waiting && !tx->failed &&
		 answer(0, 0) == UDI_STAT_TERMINATED && answer(1, 0) == UDI_STAT_TERMINATED,
		 "unbinding returned %u requests, a DRAIN and a SET_LINE", tx->terminated);
	inject(USR, 0, 0);
	qt_hold_interrupts(false);
}

static bool bound(void)
{
	return qt_check(qt_bound("mcfuart") == 1 && mk_serial_ready(), "the driver and its client are bound");
}

static void full(void)
{
	const struct mk_serial_info *info = mk_serial_info();
	unsigned clock = qt_case->devices[0]->attrs[0].value;

	if (!bound())
		return;
	qt_check(info->kind == UDI_X_SERIAL_KIND_UART && info->fifo == 1 &&
		 info->max_baud == (clock + 32) / 64 && info->min_baud * 32.0 * 65535 > clock &&
		 (info->min_baud - 2) * 32.0 * 65535 < clock &&
		 (info->caps & UDI_X_SERIAL_CAP_RTS_CTS) && (info->caps & UDI_X_SERIAL_CAP_BREAK),
		 "a UART from %lu to %lu baud", info->min_baud, info->max_baud);
	qt_check(set(&normal) == UDI_OK, "115200 baud");
	modem();
	data();
	errors();
	seven_bits();
	flood();
	set_line_keeps_input();
	trickle();
	xon_xoff();
	busy();
	stuck();
	breaks();
	unbind();
}

static void quick(void)
{
	if (!bound())
		return;
	qt_check(set(&normal) == UDI_OK, "115200 baud");
	data();
	qt_unbind("mcfuart");
}

/* ---- the writes ----------------------------------------------------------- */

/* The model ignores the clock registers, breaks and RTS. QEMU's trace has every
 * write to the UART, from the first one on. */
static struct { unsigned offset, value; } writes[20000];

static unsigned traced(void)
{
	FILE *log = fopen(qt_path("guest-errors.log"), "r");
	unsigned long long address, value;
	unsigned n = 0;
	char line[300], *at;

	qt_qemu_finish();
	while (log && fgets(line, sizeof line, log))
		if (strstr(line, "memory_region_ops_write") && (at = strstr(line, " addr ")) &&
		    sscanf(at, " addr %llx value %llx", &address, &value) == 2 && n < 20000 &&
		    address >= base() && address < base() + 0x40) {
			writes[n].offset = (unsigned)(address - base());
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

static bool wrote(unsigned from, unsigned offset, unsigned value)
{
	unsigned n = traced(), i;

	for (i = from; i < n; i++)
		if (writes[i].offset == offset && writes[i].value == value)
			return true;
	return false;
}

/* Everything of a change of the line, in the order that the manual asks for. */
static bool programmed(unsigned from, unsigned mr1, unsigned mr2, unsigned divisor)
{
	const struct { unsigned offset, value; } order[] = {
		{ UIMR, 0 }, { UCR, 0x20 }, { UCR, 0x30 }, { UCR, 0x40 }, { UCR, 0x10 }, { UMR, mr1 }, { UMR, mr2 },
		{ UCSR, 0xdd }, { UBG1, divisor >> 8 }, { UBG2, divisor & 0xff }, { UACR, 1 }, { UCR, 0x05 },
		{ UCR, 0x70 }, { UIMR, 0x82 }, { UOP1, 1 },
	};
	const unsigned count = sizeof order / sizeof *order;
	unsigned n = traced(), i, k;

	for (i = from; i + count <= n; i++) {
		for (k = 0; k < count; k++)
			if (writes[i + k].offset != order[k].offset || writes[i + k].value != order[k].value)
				break;
		if (k == count)
			return true;
	}
	return false;
}

/* The client has gone. The transmitter may still be sending: nothing has stopped
 * it or changed its clock. */
static bool closed(unsigned from)
{
	unsigned n = traced(), i;

	for (i = from; i < n; i++)
		if (writes[i].offset == UBG1 || writes[i].offset == UBG2 ||
		    (writes[i].offset == UCR && (writes[i].value == 0x30 || (writes[i].value & 8))))
			return false;
	return from < n && last(UIMR) == 0 && wrote(from, UCR, 0x20) && wrote(from, UCR, 0x70) &&
		wrote(from, UOP0, 1) && !wrote(from, UOP1, 1);
}

static void registers(void)
{
	unsigned really = qt_case->devices[0]->attrs[0].value;
	unsigned clock = qt_fault("wrong-clock") ? really / 2 : really;
	const struct { struct mk_serial_line line; unsigned mr1, mr2; } good[] = {
		{ { 9600, 8, NONE, STOP_1, 0, 0, 0 }, 0x13, 0x07 },
		{ { 57600, 7, EVEN, STOP_1, 0, 0, 0 }, 0x02, 0x07 },
		{ { 38400, 7, ODD, STOP_2, 0, 0, 0 }, 0x06, 0x0f },
		{ { 300, 6, MARK, STOP_1, 0, 0, 0 }, 0x0d, 0x07 },
		{ { 50, 5, SPACE, STOP_1, 0, 0, 0 }, 0x08, 0x00 },
		{ { 19200, 5, NONE, STOP_15, 0, 0, 0 }, 0x10, 0x07 },
		{ { really / 96, 8, ODD, STOP_2, RTS_CTS, 0, 0 }, 0x87, 0x1f },
		{ { 115200, 8, NONE, STOP_1, 0, 0, 0 }, 0x13, 0x07 },
	};
	const struct { struct mk_serial_line line; udi_status_t status; } bad[] = {
		{ { 0, 8, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { really / 32, 8, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { really / 32 / 65536 - 2, 8, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 4, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, 9, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, NONE, STOP_15, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, NONE, STOP_1, 0, 100, 100 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, NONE, STOP_1, 0, 1025, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 9, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_NOT_SUPPORTED },
		{ { 9600, 8, NONE, STOP_1, UDI_X_SERIAL_FLOW_DTR_DSR, 0, 0 }, UDI_STAT_NOT_SUPPORTED },
	};
	unsigned i, from, divisor, refused = 0;
	unsigned long baud;

	if (!bound())
		return;
	traced();
	qt_check(writes[0].offset == UIMR && !writes[0].value, "the driver first masks the interrupts");
	qt_check(programmed(0, 0x13, 0x07, (unsigned)(really / 32.0 / 9600 + 0.5)),
		 "the line starts at 9600 8N1 with RTS");
	for (i = 0; i < sizeof good / sizeof *good; i++) {
		baud = good[i].line.baud;
		divisor = (unsigned)(clock / 32.0 / (double)baud + 0.5);
		from = traced();
		qt_check(set(&good[i].line) == UDI_OK && programmed(from, good[i].mr1, good[i].mr2, divisor) &&
			 mk_serial_reply(0)->baud == (unsigned long)(really / 32.0 / divisor + 0.5),
			 "%lu baud: UMR 0x%02x 0x%02x, divisor %u, really %lu baud", baud, umr1(), reg(UMR),
			 last(UBG1) << 8 | last(UBG2), mk_serial_reply(0)->baud);
	}
	qt_run(50000);
	from = traced();
	for (i = 0; i < sizeof bad / sizeof *bad; i++)
		refused += set(&bad[i].line) == bad[i].status;
	qt_check(refused == i && !wrote(from, UCR, 0x20) && !wrote(from, UCSR, 0xdd),
		 "%u of %u impossible settings are refused and change nothing", refused, i);
	qt_check(control(UDI_X_SERIAL_CTRL_SET_MODEM, 0) == UDI_OK && !QT_WAIT(false, 1) && last(UOP0) == 1 &&
		 !wrote(from, UOP1, 1) && control(UDI_X_SERIAL_CTRL_SET_MODEM, 3) == UDI_OK && !QT_WAIT(false, 1) &&
		 wrote(from, UOP1, 1), "SET_MODEM turns RTS off and on");

	from = traced();
	qt_send("line", "i", 1);
	qt_check(QT_WAIT(mk_serial_read(got, 1), 10) && wrote(from, UIMR, 0) && last(UIMR) == 0x82,
		 "an interrupt is masked until the driver has seen to it");

	from = traced();
	inject(USR, IDLE_TX | OE, 1);
	qt_run(50000);
	qt_check(wrote(from, UCR, 0x40), "an overrun is reset");

	from = traced();
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, 100);
	qt_run(50000);
	qt_check(wrote(from, UCR, 0x60) && !wrote(from, UCR, 0x70), "a break begins");
	qt_check(answer(0, 100) == UDI_OK && wrote(from, UCR, 0x70), "and ends");

	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, 5000);
	qt_run(50000);
	from = traced();
	qt_check(!mk_serial_unbind() && QT_WAIT(!mk_serial_ready(), 100) && answer(0, 10) == UDI_STAT_TERMINATED &&
		 closed(from), "the client leaves during a break: it ends, RTS, the receiver and the interrupts go off");
	from = traced();
	qt_check(!mk_serial_bind() && QT_WAIT(mk_serial_ready(), 1000) && !QT_WAIT(false, 10) &&
		 programmed(from, 0x13, 0x07, (unsigned)(really / 32.0 / 9600 + 0.5)), "another client gets 9600 8N1");

	inject(USR, TXRDY, ~0u);
	write_all((const uint8_t *)"z", 1);
	mk_serial_set_line(0, &normal);
	qt_run(50000);
	from = traced();
	qt_check(!mk_serial_unbind() && QT_WAIT(!mk_serial_ready(), 100) && answer(0, 10) == UDI_STAT_TERMINATED &&
		 closed(from), "what is on the wire as a client leaves goes out as that client had it");
	inject(USR, 0, 0);
	qt_check(sends("z"), "it was sent");
}

/* The device disappears. Later it is not there, not a UART, or described so that
 * the driver cannot work with it. The host reads the description at each scan. */
static struct qt_device fickle = MCF_UART("uart0", 0xfc060000, MCF5208_CLOCK);

static bool absent(void)
{
	qt_rescan();
	QT_WAIT(false, 100);
	return !qt_bound("mcfuart") && !mk_serial_ready();
}

static void gone(void)
{
	static const struct { unsigned offset; uint32_t value; const char *what; } wrong[] = {
		{ UISR, 0xff, "nothing on the bus, all ones" },
		{ UMR, 0, "nothing on the bus, zeroes" },
	};
	const struct mk_serial_tx *tx = mk_serial_tx();
	unsigned i;

	if (!bound())
		return;
	qt_hold_interrupts(true);
	qt_check(control(UDI_X_SERIAL_CTRL_DRAIN, 0) == UDI_OK, "nothing to drain");
	inject(USR, 0, ~0u);
	mk_serial_write(want, 200);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	qt_run(50000);
	inject(USR, 0, 0);
	inject(UISR, 0xff, 1);
	qt_check(answer(0, 100) == UDI_STAT_NOT_RESPONDING && tx->failed == 4 && !tx->waiting &&
		 (mk_serial_rx_flags() & UDI_X_SERIAL_RX_GONE), "a lost device ends %u requests and a DRAIN", tx->failed);
	mk_serial_write(want, 10);
	qt_check(QT_WAIT(tx->failed == 5, 100) && control(UDI_X_SERIAL_CTRL_FLUSH, 3) == UDI_STAT_NOT_RESPONDING,
		 "later requests fail");
	for (i = 0; i < 2; i++) {
		inject(wrong[i].offset, wrong[i].value, ~0u);
		qt_check(absent(), "not bound: %s", wrong[i].what);
		inject(wrong[i].offset, 0, 0);
	}
	qt_hold_interrupts(false);
	fickle.attrs[0].value = 100000;
	qt_check(absent(), "not bound: a clock too slow for 9600 baud");
	fickle.attrs[0].name = "clock";
	qt_check(absent(), "not bound: no clock");
	fickle.attrs[0].name = "plat_clock_frequency";
	fickle.attrs[0].value = MCF5208_CLOCK;
	fickle.regs[0].size = 0x20;
	qt_check(absent(), "not bound: a window without the last register");
	fickle.regs[0].size = 0x40;
	fickle.attrs[1] = (struct qt_attr)QT_U32("plat_reg_io_width", 4);
	qt_check(absent(), "not bound: registers of 32 bits");
	fickle.attrs[1] = (struct qt_attr){0};
	fickle.compatible[0] = "fsl,mcf-fec";
	qt_check(absent(), "not bound: another device");
	fickle.compatible[0] = "fsl,mcf-uart";
	qt_rescan();
	if (!qt_check(QT_WAIT(mk_serial_ready(), 100), "it binds again"))
		return;
	write_all((const uint8_t *)"back", 4);
	qt_check(sends("back"), "and sends");
}

static bool suspend(void)
{
	return qt_fault("no-suspend") || mk_serial_power(0) == UDI_OK;
}

/* SUSPEND holds everything. The device loses its registers meanwhile. */
static void suspends(void)
{
	static const struct mk_serial_line line = { 9600, 7, EVEN, STOP_1, 0, 0, 0 };
	const struct mk_serial_tx *tx = mk_serial_tx();
	unsigned long interrupts;
	bool ok;

	if (!bound())
		return;
	qt_check(set(&line) == UDI_OK && umr1() == 0x02 && reg(UMR) == 7, "7 bits and even parity");
	write_all((const uint8_t *)"on", 2);
	qt_check(sends("on") && control(UDI_X_SERIAL_CTRL_DRAIN, 1000) == UDI_OK, "it sends");

	qt_check(suspend(), "SUSPEND");
	qt_write(base() + UIMR, 1, QT_BIG, 0);
	qt_write(base() + UCR, 1, QT_BIG, 0x20);
	qt_write(base() + UCR, 1, QT_BIG, 0x30);
	qt_write(base() + UCR, 1, QT_BIG, 0x10);
	qt_write(base() + UMR, 1, QT_BIG, 0);
	qt_write(base() + UMR, 1, QT_BIG, 0);
	interrupts = qt_interrupts(NULL);
	mk_serial_write((const uint8_t *)"later", 5);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	qt_send("line", "in", 2);
	qt_run(200000);
	qt_check(!qt_available("line") && tx->waiting == 1 && !answered(0) && !mk_serial_read(got, 1) && !umr1() &&
		 !reg(UMR) && qt_interrupts(NULL) == interrupts, "nothing happens while it is suspended");
	ok = !(mk_serial_rx_flags() & UDI_X_SERIAL_RX_STATE_LOST);
	qt_check(mk_serial_power(1) == UDI_OK && umr1() == 0x02 && reg(UMR) == 7, "RESUME writes the registers");
	qt_check(sends("later") && answer(0, 100) == UDI_OK && !tx->waiting, "what waited is sent");
	qt_check(read_all(got, 8) == 2 && !memcmp(got, "in", 2) && qt_interrupts(NULL) > interrupts, "it receives");
	qt_check(ok && (mk_serial_rx_flags() & UDI_X_SERIAL_RX_STATE_LOST), "the client is told");

	/* A break whose time ends meanwhile, and a request behind it. */
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, 100);
	mk_serial_set_line(1, &normal);
	qt_run(50000);
	ok = suspend();
	qt_run(200000);
	ok &= !answered(0) && !answered(1);
	qt_check(ok && mk_serial_power(1) == UDI_OK && answer(0, 100) == UDI_OK && answer(1, 1000) == UDI_OK &&
		 umr1() == 0x13, "a break ends after RESUME, and SET_LINE follows");
	write_all((const uint8_t *)"\xff", 1);
	qt_check(sends("\xff"), "it sends 8 bits");

	ok = suspend();
	mk_serial_write((const uint8_t *)"never", 5);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	qt_run(50000);
	qt_unbind("mcfuart");
	qt_check(ok && !tx->waiting && tx->terminated == 1 && answer(0, 0) == UDI_STAT_TERMINATED &&
		 !qt_available("line"), "unbinding while suspended returns both requests");
	qt_send("line", "?", 1);
	qt_run(50000);
	qt_check(!(reg(USR) & RXRDY), "and the receiver is off");
}

/* Without an interrupt the driver polls every 20 ms. */
static const struct qt_device polled_uart = {
	.name = "polled", .compatible = { "fsl,mcf-uart" },
	.regs = { { .base = 0xfc060000, .size = 0x40, .widths = 1 } },
	.attrs = { QT_U32("plat_clock_frequency", MCF5208_CLOCK) },
};
static void polled(void)
{
	if (!bound())
		return;
	qt_pattern(want, 100, 9);
	write_all(want, 100);
	qt_check(qt_receive("line", got, 100, 1000) == 100 && !memcmp(got, want, 100), "100 bytes out");
	qt_send("line", want, 100);
	qt_check(QT_WAIT(counters().rx == 100, 5000) && read_all(got, 101) == 100 && !memcmp(got, want, 100),
		 "100 bytes in");
	qt_check(!qt_interrupts(NULL), "no interrupts");
}

#define LINE	"-chardev", "socket,id=line,fd={link:line}"
#define UNUSED	"-serial", "null"
#define USED	"-serial", "chardev:line"
#define CASE(NAME, BOARD, N, DEVICE, RUN, ...)						\
	.name = (NAME), .board = &(BOARD), .devices = QT_DEVICES(&(DEVICE)),		\
	.intercept = { "/machine/unattached/device[" #N "]", "sysbus-irq" },		\
	.links = { "line" }, .args = QT_LIST(LINE, __VA_ARGS__), .run = (RUN)
#define TRACED	"-trace", "memory_region_ops_write"
#define TRACE	.guest_errors = "the log holds the trace of register writes"
#define UOP1_2	.guest_errors = "the model has UART2's UOP1 at the wrong address"

const struct qt_case qt_cases[] = {
	{ CASE("mcf5208-uart0", mcf5208evb, 2, mcf5208_uart[0], full, USED) },
	{ CASE("mcf5208-uart1", mcf5208evb, 3, mcf5208_uart[1], quick, UNUSED, USED) },
	{ CASE("mcf5208-uart2", mcf5208evb, 4, mcf5208_uart[2], quick, UNUSED, UNUSED, USED) },
	{ CASE("an5206-uart1", an5206, 2, mcf5206_uart[0], full, USED) },
	{ CASE("an5206-uart2", an5206, 3, mcf5206_uart[1], quick, UNUSED, USED), UOP1_2 },
	{ CASE("registers", mcf5208evb, 2, mcf5208_uart[0], registers, USED, TRACED), TRACE },
	{ CASE("an5206-registers", an5206, 2, mcf5206_uart[0], registers, USED, TRACED), TRACE },
	{ CASE("gone", mcf5208evb, 2, fickle, gone, USED) },
	{ CASE("suspend", mcf5208evb, 2, mcf5208_uart[0], suspends, USED) },
	{ CASE("an5206-suspend", an5206, 2, mcf5206_uart[0], suspends, USED) },
	{ CASE("polled", mcf5208evb, 2, polled_uart, polled, USED) },
	{0}
};
