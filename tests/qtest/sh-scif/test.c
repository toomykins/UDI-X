/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_sh_sci on the SCIF of two SH-4 boards, with the test at the other end of
 * the line. */
#include <stdio.h>
#include <string.h>
#define UDI_X_SERIAL_VERSION 0x091
#include <udi.h>
#include <udi_x_serial.h>
#include "boards/r2d.h"
#include "mk_serial.h"

/* Registers, from the SH7751 manual. */
#define SCSMR	0x00
#define SCBRR	0x04
#define SCSCR	0x08
#define SCFTDR	0x0c
#define SCFSR	0x10
#define SCFRDR	0x14
#define SCFCR	0x18
#define SCFDR	0x1c
#define SCSPTR	0x20
#define SCLSR	0x24

#define TIE	0x80		/* SCSCR */
#define RIE	0x40
#define TE	0x20
#define RE	0x10
#define ON	(RIE | TE | RE)
#define ER	0x80		/* SCFSR */
#define TEND	0x40
#define TDFE	0x20
#define BRK	0x10
#define FER	0x08
#define PER	0x04
#define RDF	0x02
#define DR	0x01
#define IDLE_TX	(TEND | TDFE)
#define RTRG	0x80		/* SCFCR */
#define MCE	0x08
#define TFRST	0x04
#define RFRST	0x02
#define ORER	0x01		/* SCLSR */
#define IDLE	0xc3		/* SCSPTR: RTS off, TxD high */
#define RTS_ON	0x83
#define CTS_OFF	0x10

#define NONE	UDI_X_SERIAL_PARITY_NONE
#define ODD	UDI_X_SERIAL_PARITY_ODD
#define EVEN	UDI_X_SERIAL_PARITY_EVEN
#define MARK	UDI_X_SERIAL_PARITY_MARK
#define STOP_1	UDI_X_SERIAL_STOP_1
#define STOP_15	UDI_X_SERIAL_STOP_1_5
#define STOP_2	UDI_X_SERIAL_STOP_2
#define RTS_CTS	UDI_X_SERIAL_FLOW_RTS_CTS

#define FIFO	16
#define CLIENT	8192		/* what the test client buffers */
#define LOTS	12000		/* more than all buffers hold */

static const struct mk_serial_line normal = { 115200, 8, NONE, STOP_1, 0, 0, 0 };
/* The limit is no multiple of the 16 characters that arrive at a time, so the
 * driver has to take a part of the FIFO to fill its buffer up to it. */
#define LIMIT	761
static const struct mk_serial_line rts_cts = { 115200, 8, NONE, STOP_1, RTS_CTS, LIMIT, 0 };
static uint8_t want[LOTS], got[LOTS];

static enum qt_order order(void)
{
	return qt_case->board == &r2d_eb ? QT_BIG : QT_LITTLE;
}

static unsigned reg(unsigned offset)
{
	return (unsigned)qt_read(SH4_SCIF + offset, 2, order());
}

static void put(unsigned offset, unsigned value)
{
	qt_write(SH4_SCIF + offset, 2, order(), value);
}

static void inject(unsigned offset, uint32_t value, unsigned count)
{
	qt_inject(qt_case->devices[0]->name, 0, offset, value, count);
}

static void inject_also(unsigned offset, uint32_t value, unsigned count)
{
	qt_inject_also(qt_case->devices[0]->name, 0, offset, value, count);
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

/* The model drops what the FIFO has no room for and does not say so, so the far
 * end sends 16 characters at a time. */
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
			size_t part = size - k < FIFO ? size - k : FIFO;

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
	qt_check(interrupts >= total / 16, "%lu interrupts", interrupts);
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

	qt_check(set(&line) == UDI_OK && reg(SCSMR) == 0x60, "7 bits and even parity");
	write_all(sent, 3);
	qt_check(qt_receive("line", out, 3, 100) == 3 && !memcmp(out, data, 3), "7 bits go out");
	qt_check(set(&normal) == UDI_OK && reg(SCSMR) == 0, "8 bits again");
}

/* Right after a tick nobody looks at the device for 20 ms. */
static void quiet(void)
{
	uint8_t tick;

	qt_hold_interrupts(true);
	qt_send("line", "x", 1);
	if (!QT_WAIT(mk_serial_read(&tick, 1), 100))
		qt_fatal("no tick");
}

/* These arrive in the FIFO before the driver looks. */
static void waiting(const char *bytes, size_t n)
{
	qt_send("line", bytes, n);
	qt_check(QT_WAIT(reg(SCFDR) == n, 10), "%zu characters wait in the FIFO", n);
}

/* What the model never does: one of its errors is raised, until the driver has
 * cleared it. */
enum { ERI = 1, BRI, SPURIOUS };
static unsigned raised;
static bool line_error(void)
{
	return raised == SPURIOUS || (raised == ERI && qt_injections_left() && (reg(SCSCR) & RIE));
}
static bool line_break(void) { return raised == BRI && qt_injections_left() && (reg(SCSCR) & RIE); }

/* Receive errors that the model does not have are put into the registers. */
static void errors(void)
{
	static const struct { uint32_t bit; const char *data; unsigned flag; const char *name; } kinds[] = {
		{ PER, "apb", UDI_X_SERIAL_RX_PARITY, "parity" },
		{ FER, "afb", UDI_X_SERIAL_RX_FRAMING, "framing" },
	};
	struct mk_serial_counters before = counters(), after;
	unsigned long interrupts;
	unsigned i, seen = mk_serial_rx_flags();

	qt_check(!(seen & ~(unsigned)UDI_X_SERIAL_RX_MODEM), "no receive error so far");
	for (i = 0; i < 2; i++) {
		quiet();
		waiting(kinds[i].data, 3);
		inject(SCFSR, IDLE_TX | ER | kinds[i].bit, 1);
		qt_inject_skip(1);
		seen |= kinds[i].flag;
		qt_check(QT_WAIT(mk_serial_read(got, 1), 100) && got[0] == 'a' && read_all(got, 8) == 2 &&
			 !memcmp(got, kinds[i].data + 1, 2) && !qt_injections_left() && mk_serial_rx_flags() == seen,
			 "%s: flags 0x%x", kinds[i].name, mk_serial_rx_flags());
	}
	after = counters();
	qt_check(after.errors - before.errors == 2 && after.rx - before.rx == 8, "%lu errors are counted",
		 after.errors - before.errors);

	/* A zero with a framing error, then BRK. */
	quiet();
	waiting("b\0", 2);
	inject(SCFSR, IDLE_TX | ER | FER, 1);
	qt_inject_skip(1);
	inject_also(SCFSR, IDLE_TX | ER | BRK, 1);
	seen |= UDI_X_SERIAL_RX_BREAK;
	qt_check(read_all(got, 8) == 2 && !memcmp(got, "b\0", 2) && !qt_injections_left() &&
		 mk_serial_rx_flags() == seen, "a break is reported with its zero");
	after = counters();
	qt_check(after.errors - before.errors == 3 && after.breaks - before.breaks == 1, "once");

	/* Three come before what was lost. */
	quiet();
	waiting("123", 3);
	inject(SCLSR, ORER, 1);
	qt_check(read_all(got, 8) == 3 && !memcmp(got, "123", 3) && !qt_injections_left() &&
		 mk_serial_rx_flags() == seen, "the 3 characters before an overrun are good");
	seen |= UDI_X_SERIAL_RX_OVERRUN;
	qt_hold_interrupts(false);
	qt_send("line", "4", 1);
	qt_check(QT_WAIT(mk_serial_read(got, 1), 100) && got[0] == '4' && mk_serial_rx_flags() == seen,
		 "the one after it has the flag");

	/* The two interrupts for errors: one read is the preprocessing's, the
	 * other the driver's. */
	QT_WAIT(false, 30);
	before = counters();
	interrupts = qt_interrupts(NULL);
	raised = BRI;
	inject(SCFSR, IDLE_TX | BRK, 2);
	qt_check(QT_WAIT(mk_serial_read(got, 1), 1) && !got[0] && counters().breaks - before.breaks == 1 &&
		 qt_interrupts(NULL) > interrupts, "BRI reports a break whose zero came before");
	interrupts = qt_interrupts(NULL);
	inject(SCLSR, ORER, 2);
	qt_check(QT_WAIT(!qt_injections_left(), 1) && counters().errors - before.errors == 2 &&
		 qt_interrupts(NULL) > interrupts && !read_all(got, 1), "BRI for an overrun delivers nothing");
	interrupts = qt_interrupts(NULL);
	raised = ERI;
	inject(SCFSR, IDLE_TX | ER, 2);
	qt_check(QT_WAIT(!qt_injections_left(), 1) && qt_interrupts(NULL) > interrupts &&
		 counters().errors - before.errors == 2, "ERI alone adds nothing");
	/* Another device on the same line. */
	interrupts = qt_interrupts(NULL);
	raised = SPURIOUS;
	qt_run(100);
	raised = 0;
	qt_check(qt_unclaimed() > 0 && qt_interrupts(NULL) == interrupts && reg(SCSCR) == ON,
		 "an interrupt of another device is not claimed");
	/* The model takes a break from the socket as a zero, without BRK. */
	qt_qmp("{\"execute\": \"chardev-send-break\", \"arguments\": {\"id\": \"line\"}}");
	qt_run(50000);
	read_all(got, 8);
	qt_send("line", "def", 3);
	qt_check(read_all(got, 8) == 3 && !memcmp(got, "def", 3), "it receives after all that");
}

/* Send as a far end that hears RTS from the FIFO: 16 more only once it is empty.
 * How much it could send. */
static size_t feed(const uint8_t *from, size_t size)
{
	unsigned long start = counters().rx;
	size_t n, k;

	for (n = 0; n < size; n += k) {
		if (!QT_WAIT(!reg(SCFDR), 50))
			break;
		k = size - n < FIFO ? size - n : FIFO;
		qt_send("line", from + n, k);
		if (!QT_WAIT(reg(SCFDR) >= k || counters().rx - start >= n + k, 1000))
			qt_fatal("the port does not receive");
	}
	return n;
}

/* More input than all buffers hold, while the client reads nothing. */
static void flood(void)
{
	struct mk_serial_counters before, after;
	size_t n, k, sent;

	qt_pattern(want, LOTS, 7);
	qt_check(set(&rts_cts) == UDI_OK && reg(SCFCR) == (RTRG | MCE), "RTS/CTS flow control");
	before = counters();
	sent = feed(want, LOTS);
	after = counters();
	n = after.rx - before.rx;
	qt_check(sent < LOTS && n > CLIENT && n <= CLIENT + 4 * 64 + LIMIT && n % FIFO == LIMIT % FIFO && n < sent && reg(SCFDR) == sent - n &&
		 !(reg(SCSCR) & RIE) && mk_serial_held() == 4 && control(UDI_X_SERIAL_CTRL_GET_MODEM, 0) == UDI_OK &&
		 mk_serial_reply(0)->modem == UDI_X_SERIAL_CTS,
		 "the driver leaves %u in the FIFO after %zu, and says that RTS is off", reg(SCFDR), n);
	for (n = 0; n < sent && (k = read_all(got + n, LOTS - n)) != 0; )
		n += k;
	k = sent;
	sent += feed(want + sent, LOTS - sent);
	n += read_all(got + n, LOTS - n);
	after = counters();
	qt_check(sent == LOTS && n == LOTS && !memcmp(got, want, LOTS) && after.errors == before.errors,
		 "then these %zu and the other %zu bytes arrive", k, sent - k);

	qt_check(set(&normal) == UDI_OK, "no flow control");
	before = after;
	qt_check(feed(want, LOTS) == LOTS, "the FIFO is always emptied");
	qt_run(50000);
	after = counters();
	k = after.rx - before.rx;
	qt_check(k >= CLIENT + 1024 && k < LOTS && after.sw_overruns - before.sw_overruns == LOTS - k,
		 "%zu bytes are kept, %lu are counted as lost", k, after.sw_overruns - before.sw_overruns);
	n = read_all(got, LOTS);
	qt_check(n == k && !memcmp(got, want, k) && !(mk_serial_rx_flags() & UDI_X_SERIAL_RX_SW_OVERRUN),
		 "those arrive");
	qt_send("line", "after", 5);
	qt_check(read_all(got, 8) == 5 && !memcmp(got, "after", 5) &&
		 (mk_serial_rx_flags() & UDI_X_SERIAL_RX_SW_OVERRUN), "and the gap is reported with the next one");
}

/* Characters come right after the driver has found the FIFO empty, and clearing
 * the flags takes their interrupt away. The next tick is far. */
static void just_missed(void)
{
	uint64_t start;

	quiet();
	qt_hold_interrupts(false);
	inject(SCFDR, 0, 1);
	start = qt_now();
	qt_send("line", "late", 4);
	qt_check(QT_WAIT(mk_serial_read(got, 8) == 4, 100) && !memcmp(got, "late", 4) && !qt_injections_left() &&
		 qt_now() - start < 5000000, "characters that come as the flags are cleared do not wait: %u us",
		 (unsigned)((qt_now() - start) / 1000));
}

/* SET_LINE resets the receiver. What it holds then is not lost. */
static void set_line_keeps_input(void)
{
	quiet();
	waiting("keep", 4);
	qt_check(set(&normal) == UDI_OK && read_all(got, 8) == 4 && !memcmp(got, "keep", 4),
		 "SET_LINE does not lose them");
	qt_hold_interrupts(false);
}

/* The transmitter takes n characters at the next look and no more. The model
 * always has room for 16. Of the three reads the first two are for input. */
static void takes(unsigned n)
{
	inject(SCFDR, (FIFO - n) << 8, 3);
	inject_also(SCFDR, FIFO << 8, ~0u);
}

static void full_fifo(void)
{
	inject(SCFDR, FIFO << 8, ~0u);
}

static void normal_fifo(void)
{
	inject(SCFDR, 0, 0);
}

static void trickle(void)
{
	static const unsigned steps[] = { 1, 2, 1, 3, 5, 8, 15, 16, 16, 16, 16, 16 };
	const struct mk_serial_tx *tx = mk_serial_tx();
	unsigned long bytes = tx->bytes;
	unsigned i, k, right = 0, sent = 0;

	want[0] = 'x';
	want[1] = 'y';
	qt_pattern(want + 2, 100, 12);
	/* Only the tick looks, so that each step is one look. */
	qt_hold_interrupts(true);
	full_fifo();
	mk_serial_write(want + 2, 100);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_SEND_XCHAR, 'x');
	mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_SEND_XCHAR, 'y');
	qt_check(answer(0, 100) == UDI_OK && answer(1, 100) == UDI_OK && !qt_available("line"),
		 "100 bytes and two SEND_XCHAR wait");
	for (i = 0; i < sizeof steps / sizeof *steps; i++) {
		k = steps[i] < 102 - sent ? steps[i] : 102 - sent;
		takes(steps[i]);
		right += qt_receive("line", got, 64, 25) == k && !memcmp(got, want + sent, k);
		sent += k;
	}
	qt_check(right == i && sent == 102 && !tx->waiting && tx->bytes - bytes == 100,
		 "%u of %u times what the transmitter takes goes out, in order and once", right, i);
	normal_fifo();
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
	for (k = 0; k < LOTS && !qt_available("line"); k += FIFO) {
		qt_send("line", want + k, FIFO);
		qt_run(5000);
	}
	qt_check(k < LOTS && qt_receive("line", &c, 1, 100) == 1 && c == 0x13, "XOFF is sent after %zu bytes", k);
	/* The transmitter is full, and then takes three characters. */
	qt_hold_interrupts(true);
	full_fifo();
	mk_serial_write((const uint8_t *)"0123456789", 10);
	n = read_all(got, LOTS);
	qt_check(n == k && !memcmp(got, want, k), "they all arrive");
	takes(3);
	n = qt_receive("line", got, 8, 25);
	qt_check(n == 3 && !memcmp(got, "\x11" "01", 3), "then XON is sent, before what waits");
	normal_fifo();
	qt_hold_interrupts(false);
	qt_check(sends("23456789") && !qt_available("line"), "and the rest once");
	qt_check(set(&normal) == UDI_OK, "no flow control");
}

/* CTS changes. The model has no pin. */
static void modem(void)
{
	unsigned flags = mk_serial_rx_flags();

	qt_check(!(mk_serial_info()->caps & UDI_X_SERIAL_CAP_MODEM) && !(flags & UDI_X_SERIAL_RX_MODEM) &&
		 control(UDI_X_SERIAL_CTRL_GET_MODEM, 0) == UDI_OK &&
		 mk_serial_reply(0)->modem == (UDI_X_SERIAL_CTS | UDI_X_SERIAL_RTS), "CTS and RTS are on");
	inject(SCSPTR, RTS_ON | CTS_OFF, ~0u);
	qt_run(50000);
	qt_check((mk_serial_rx_flags() & UDI_X_SERIAL_RX_MODEM) &&
		 control(UDI_X_SERIAL_CTRL_GET_MODEM, 0) == UDI_OK && mk_serial_reply(0)->modem == UDI_X_SERIAL_RTS,
		 "a change of CTS is reported");
	inject(SCSPTR, 0, 0);
	qt_run(50000);
	qt_check(control(UDI_X_SERIAL_CTRL_SET_MODEM, 0) == UDI_OK &&
		 control(UDI_X_SERIAL_CTRL_GET_MODEM, 0) == UDI_OK && mk_serial_reply(0)->modem == UDI_X_SERIAL_CTS &&
		 (reg(SCSPTR) & 0xc0) == 0xc0, "SET_MODEM turns RTS off");
	qt_check(control(UDI_X_SERIAL_CTRL_SET_MODEM, 3) == UDI_OK &&
		 mk_serial_reply(0)->modem == (UDI_X_SERIAL_CTS | UDI_X_SERIAL_RTS) &&
		 (reg(SCSPTR) & 0xc0) == 0x80, "and on");
}

/* TDFE without TEND: a character is still on the wire. The model never shows
 * this for long. */
static void busy(void)
{
	static const struct mk_serial_line line = { 9600, 8, EVEN, STOP_1, 0, 0, 0 };
	unsigned before = reg(SCSMR);

	inject(SCFSR, TDFE, ~0u);
	write_all((const uint8_t *)"z", 1);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	mk_serial_set_line(1, &line);
	qt_run(200000);
	qt_check(sends("z") && !answered(0) && !answered(1) && reg(SCSMR) == before,
		 "DRAIN waits for the end of the last character");
	inject(SCFSR, 0, 0);
	qt_check(answer(0, 100) == UDI_OK && answer(1, 100) == UDI_OK && reg(SCSMR) == 0x20,
		 "then it ends, and SET_LINE after it");
	/* SET_LINE alone. A transmitter that CTS holds back never ends. */
	inject(SCFSR, TDFE, ~0u);
	write_all((const uint8_t *)"z", 1);
	mk_serial_set_line(0, &normal);
	qt_run(200000);
	qt_check(!answered(0) && reg(SCSMR) == 0x20, "SET_LINE waits for it too");
	qt_check(answer(0, 400) == UDI_OK && reg(SCSMR) == 0, "but not for ever");
	/* BREAK has a limit as well, and starts none then. */
	qt_check(!mk_serial_write((const uint8_t *)"z", 0) && mk_serial_write((const uint8_t *)"z", 1) == 1 &&
		 control(UDI_X_SERIAL_CTRL_BREAK, 10) == UDI_STAT_TIMEOUT, "BREAK gives up");
	inject(SCFSR, 0, 0);
	qt_check(sends("zz"), "all was sent");
}

/* The FIFO stays full. TDFE is still set, so the interrupt would come for ever:
 * the driver does not get it. */
static void stuck(void)
{
	const struct mk_serial_tx *tx = mk_serial_tx();
	static const uint8_t bytes[1000];
	unsigned waiting;
	uint64_t start;

	qt_hold_interrupts(true);
	full_fifo();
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
	normal_fifo();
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
	qt_check(!answered(0) && !qt_available("line") && reg(SCSCR) == (RIE | RE) && reg(SCSPTR) == 0x82,
		 "nothing is sent during a break");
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
	inject(SCFSR, TDFE, ~0u);
	write_all((const uint8_t *)"z", 1);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	qt_run(50000);
	qt_check(!mk_serial_abort(0) && answer(0, 100) == UDI_STAT_ABORTED, "a DRAIN can be aborted");
	inject(SCFSR, 0, 0);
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
	qt_check(!reg(SCFDR) && reg(SCSCR) == TE && reg(SCSPTR) == IDLE, "the receiver and RTS are off");
	/* A character that nobody has taken stays in the device. */
	put(SCSCR, TE | RE);
	qt_check(QT_WAIT(reg(SCFDR) == 1, 100), "a character for nobody");
	qt_check(!mk_serial_bind() && QT_WAIT(mk_serial_ready(), 1000), "the client binds again");
	qt_check(!read_all(got, 8), "it does not get that character");
	qt_send("line", "again", 5);
	qt_check(read_all(got, 8) == 5 && !memcmp(got, "again", 5), "it receives");

	qt_hold_interrupts(true);
	full_fifo();
	mk_serial_write(bytes, sizeof bytes);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	mk_serial_set_line(1, &normal);
	qt_run(100000);
	waiting = tx->waiting;
	qt_unbind("shsci");
	qt_check(waiting == 16 && !tx->waiting && tx->terminated == waiting && !tx->failed &&
		 answer(0, 0) == UDI_STAT_TERMINATED && answer(1, 0) == UDI_STAT_TERMINATED,
		 "unbinding returned %u requests, a DRAIN and a SET_LINE", tx->terminated);
	normal_fifo();
	qt_hold_interrupts(false);
}

static bool bound(void)
{
	return qt_check(qt_bound("shsci") == 1 && mk_serial_ready(), "the driver and its client are bound");
}

static void full(void)
{
	const struct mk_serial_info *info = mk_serial_info();

	if (!bound())
		return;
	qt_check(info->kind == UDI_X_SERIAL_KIND_UART && info->fifo == FIFO && info->max_baud == SH4_PCLK / 32 &&
		 info->min_baud == 1200 && (info->caps & UDI_X_SERIAL_CAP_RTS_CTS) &&
		 (info->caps & UDI_X_SERIAL_CAP_BREAK), "a UART from %lu to %lu baud", info->min_baud, info->max_baud);
	qt_check(set(&normal) == UDI_OK, "115200 baud");
	modem();
	data();
	errors();
	seven_bits();
	just_missed();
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
	qt_unbind("shsci");
}

/* ---- the writes ----------------------------------------------------------- */

/* The model ignores the clock, the order and the pins. QEMU's trace has every
 * write to the SCIF, from the first one on. */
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
		    (address & 0x1fffffc0) == (SH4_SCIF & 0x1fffffff)) {
			writes[n].offset = (unsigned)(address & 0x3f);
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

/* A change of the line, in the order that the manual asks for. */
static bool programmed(unsigned from, unsigned smr, unsigned brr, unsigned fcr)
{
	const struct { unsigned offset, value; } order[] = {
		{ SCSCR, 0 }, { SCFCR, TFRST | RFRST }, { SCFSR, 0x60 }, { SCLSR, 0 }, { SCSPTR, RTS_ON },
		{ SCSMR, smr }, { SCBRR, brr }, { SCFCR, fcr }, { SCSCR, ON },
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
 * it, reset its FIFO or changed its clock. */
static bool closed(unsigned from, bool was_break)
{
	unsigned n = traced(), i;

	for (i = from; i < n; i++)
		if (writes[i].offset == SCBRR || writes[i].offset == SCSMR ||
		    (!was_break && ((writes[i].offset == SCSCR && !(writes[i].value & TE)) ||
				    (writes[i].offset == SCFCR && (writes[i].value & TFRST)))))
			return false;
	return from < n && last(SCSCR) == TE && last(SCFCR) == RTRG && last(SCSPTR) == IDLE &&
		(!was_break || wrote(from, SCFCR, RTRG | TFRST));
}

static void registers(void)
{
	unsigned clock = qt_fault("wrong-clock") ? SH4_PCLK / 2 : SH4_PCLK;
	const struct { struct mk_serial_line line; unsigned smr, n; } good[] = {
		{ { 9600, 8, NONE, STOP_1, 0, 0, 0 }, 0x00, 0 },
		{ { 57600, 7, EVEN, STOP_1, 0, 0, 0 }, 0x60, 0 },
		{ { 38400, 7, ODD, STOP_2, 0, 0, 0 }, 0x78, 0 },
		{ { 1200, 8, EVEN, STOP_2, 0, 0, 0 }, 0x28, 2 },
		{ { 2400, 8, NONE, STOP_1, 0, 0, 0 }, 0x00, 1 },
		{ { SH4_PCLK / 32, 8, ODD, STOP_1, RTS_CTS, 0, 0 }, 0x30, 0 },
		{ { 115200, 8, NONE, STOP_1, 0, 0, 0 }, 0x00, 0 },
	};
	const struct { struct mk_serial_line line; udi_status_t status; } bad[] = {
		{ { 0, 8, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { SH4_PCLK / 16, 8, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 1199, 8, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 4, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, 9, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, NONE, STOP_15, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, NONE, STOP_1, 0, 100, 100 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, NONE, STOP_1, 0, 1025, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 5, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_NOT_SUPPORTED },
		{ { 9600, 6, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_NOT_SUPPORTED },
		{ { 9600, 9, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_NOT_SUPPORTED },
		{ { 9600, 8, MARK, STOP_1, 0, 0, 0 }, UDI_STAT_NOT_SUPPORTED },
		{ { 9600, 8, NONE, STOP_1, UDI_X_SERIAL_FLOW_DTR_DSR, 0, 0 }, UDI_STAT_NOT_SUPPORTED },
	};
	unsigned i, from, brr, refused = 0;
	unsigned long baud;

	if (!bound())
		return;
	traced();
	qt_check(writes[0].offset == SCSCR && !writes[0].value, "the driver first turns everything off");
	qt_check(programmed(0, 0, 194, RTRG), "the line starts at 9600 8N1 with RTS");
	for (i = 0; i < sizeof good / sizeof *good; i++) {
		baud = good[i].line.baud;
		brr = (unsigned)(clock / 32.0 / (1 << 2 * good[i].n) / (double)baud + 0.5) - 1;
		from = traced();
		qt_check(set(&good[i].line) == UDI_OK &&
			 programmed(from, good[i].smr | good[i].n, brr, RTRG | (good[i].line.flow ? MCE : 0)) &&
			 mk_serial_reply(0)->baud == (unsigned long)(SH4_PCLK / 32.0 / (1 << 2 * good[i].n) / (brr + 1) + 0.5),
			 "%lu baud: SCSMR2 0x%02x, SCBRR2 %u, really %lu baud", baud, reg(SCSMR), last(SCBRR),
			 mk_serial_reply(0)->baud);
	}
	qt_run(50000);
	from = traced();
	for (i = 0; i < sizeof bad / sizeof *bad; i++)
		refused += set(&bad[i].line) == bad[i].status;
	qt_check(refused == i && !wrote(from, SCSCR, 0) && last(SCBRR) == 15,
		 "%u of %u impossible settings are refused and change nothing", refused, i);
	qt_check(control(UDI_X_SERIAL_CTRL_SET_MODEM, 0) == UDI_OK && !QT_WAIT(false, 1) && last(SCSPTR) == IDLE &&
		 control(UDI_X_SERIAL_CTRL_SET_MODEM, 3) == UDI_OK && !QT_WAIT(false, 1) && last(SCSPTR) == RTS_ON,
		 "SET_MODEM turns RTS off and on");

	QT_WAIT(false, 30);
	from = traced();
	qt_send("line", "i", 1);
	qt_check(QT_WAIT(mk_serial_read(got, 1), 10) && wrote(from, SCSCR, TE | RE) && last(SCSCR) == ON,
		 "an interrupt is masked until the driver has seen to it");
	write_all((const uint8_t *)"o", 1);
	QT_WAIT(false, 1);
	qt_check(sends("o") && wrote(from, SCSCR, ON | TIE) && last(SCSCR) == ON && wrote(from, SCFSR, 0x93),
		 "TIE is only set after output, and TEND and TDFE are cleared");

	QT_WAIT(false, 30);
	from = traced();
	qt_hold_interrupts(true);
	inject(SCLSR, ORER, 1);
	qt_run(50000);
	qt_check(!qt_injections_left() && wrote(from, SCLSR, 0), "an overrun is reset");
	qt_hold_interrupts(false);

	from = traced();
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, 100);
	qt_run(50000);
	qt_check(last(SCSPTR) == (RTS_ON & ~1u) && last(SCSCR) == (RIE | RE) && !wrote(from, SCFCR, RTRG | TFRST),
		 "a break begins");
	qt_check(answer(0, 100) == UDI_OK && last(SCSPTR) == RTS_ON && last(SCSCR) == ON &&
		 wrote(from, SCFCR, RTRG | TFRST) && last(SCFCR) == RTRG, "and ends");

	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, 5000);
	qt_run(50000);
	from = traced();
	qt_check(!mk_serial_unbind() && QT_WAIT(!mk_serial_ready(), 100) && answer(0, 10) == UDI_STAT_TERMINATED &&
		 closed(from, true), "the client leaves during a break: it ends, RTS, the receiver and the interrupts go off");
	from = traced();
	qt_check(!mk_serial_bind() && QT_WAIT(mk_serial_ready(), 1000) && !QT_WAIT(false, 10) &&
		 programmed(from, 0, 194, RTRG), "another client gets 9600 8N1");

	inject(SCFSR, TDFE, ~0u);
	write_all((const uint8_t *)"z", 1);
	mk_serial_set_line(0, &normal);
	qt_run(50000);
	from = traced();
	qt_check(!mk_serial_unbind() && QT_WAIT(!mk_serial_ready(), 100) && answer(0, 10) == UDI_STAT_TERMINATED &&
		 closed(from, false), "what is on the wire as a client leaves goes out as that client had it");
	inject(SCFSR, 0, 0);
	qt_check(sends("z"), "it was sent");
}

/* ---- other devices ---------------------------------------------------------- */

/* The model's TXI is the level of TIE. It never raises ERI and BRI. */
static bool txi(void)
{
	return reg(SCSCR) & TIE;
}

/* As the host sees RXI while it intercepts TXI. */
static bool rxi(void)
{
	return (reg(SCSCR) & RIE) && (reg(SCFSR) & (RDF | DR));
}

/* ERI, RXI, TXI and BRI, as device trees have them. */
#define SCIF(NAME, RXI, TXI, ...) {							\
	.name = (NAME), .compatible = { "renesas,scif" },				\
	.regs = { { .base = SH4_SCIF, .size = 0x28, .widths = 3 } },			\
	.irqs = { QT_ASSERTED(line_error), RXI, TXI, QT_ASSERTED(line_break) },		\
	.attrs = { SH4_CLOCK, __VA_ARGS__ },						\
}
static const struct qt_device scif = SCIF("scif", QT_LINE(0), QT_ASSERTED(txi), {0});
static const struct qt_device scif_eb = SCIF("scif", QT_LINE(0), QT_ASSERTED(txi), SH4_BIG);
static const struct qt_device scif_txi = SCIF("scif", QT_ASSERTED(rxi), QT_LINE(0), {0});
static struct qt_device fickle = SCIF("scif", QT_LINE(0), QT_ASSERTED(txi), {0});

/* One line for all four, as on some chips. */
static bool any(void)
{
	return qt_line_level(0) || txi() || line_error() || line_break();
}
static const struct qt_device combined = {
	.name = "scif", .compatible = { "renesas,scif" },
	.regs = { { .base = SH4_SCIF, .size = 0x28, .widths = 3 } },
	.irqs = { QT_ASSERTED(any) }, .attrs = { SH4_CLOCK },
};
/* Without an interrupt the driver polls every 20 ms. */
static const struct qt_device polled_port = {
	.name = "scif", .compatible = { "renesas,scif" },
	.regs = { { .base = SH4_SCIF, .size = 0x28, .widths = 3 } }, .attrs = { SH4_CLOCK },
};

static bool absent(void)
{
	qt_rescan();
	QT_WAIT(false, 200);
	return !qt_bound("shsci") && !mk_serial_ready();
}

static bool kept_sending;
static void look(void)
{
	kept_sending = !mk_serial_ready() && reg(SCSCR) == TE;
}

/* The device disappears. Later it is not there, or described so that the driver
 * cannot work with it. The host reads the description at each scan. */
static void gone(void)
{
	const struct mk_serial_tx *tx = mk_serial_tx();
	uint64_t start;

	if (!bound())
		return;
	qt_hold_interrupts(true);
	qt_check(control(UDI_X_SERIAL_CTRL_DRAIN, 0) == UDI_OK, "nothing to drain");
	full_fifo();
	mk_serial_write(want, 200);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	qt_run(50000);
	normal_fifo();
	inject(SCSCR, 0xffff, 1);
	qt_check(answer(0, 100) == UDI_STAT_NOT_RESPONDING && tx->failed == 4 && !tx->waiting &&
		 (mk_serial_rx_flags() & UDI_X_SERIAL_RX_GONE), "a lost device ends %u requests and a DRAIN", tx->failed);
	mk_serial_write(want, 10);
	qt_check(QT_WAIT(tx->failed == 5, 100) && control(UDI_X_SERIAL_CTRL_FLUSH, 3) == UDI_STAT_NOT_RESPONDING,
		 "later requests fail");
	inject(SCFCR, 0xffff, ~0u);
	qt_check(absent(), "not bound: nothing on the bus, all ones");
	inject(SCSMR, 0, ~0u);
	qt_check(absent(), "not bound: nothing on the bus, zeroes");
	inject(SCSMR, 0, 0);
	qt_hold_interrupts(false);
	fickle.attrs[0].value = 100000;
	qt_check(absent(), "not bound: a clock too slow for 9600 baud");
	fickle.attrs[0].name = "clock";
	qt_check(absent(), "not bound: no clock");
	fickle.attrs[0].name = "plat_clock_frequency";
	fickle.attrs[0].value = SH4_PCLK;
	fickle.regs[0].size = 0x24;
	qt_check(absent(), "not bound: a window without the last register");
	fickle.regs[0].size = 0x28;
	fickle.attrs[1] = (struct qt_attr)QT_U32("plat_reg_io_width", 4);
	qt_check(absent(), "not bound: registers of 32 bits");
	fickle.attrs[1] = (struct qt_attr)SH4_BIG;
	qt_check(absent(), "not bound: the other byte order");
	fickle.attrs[1] = (struct qt_attr){0};
	fickle.compatible[0] = "renesas,sci";
	qt_check(absent(), "not bound: the SCI, which has no FIFOs");
	fickle.compatible[0] = "renesas,scif";
	/* Firmware is still sending. */
	put(SCSCR, TE);
	inject(SCFSR, TDFE, ~0u);
	start = qt_now();
	qt_after(10000, look);
	qt_rescan();		/* this waits for the bind */
	qt_check(kept_sending, "the driver waits for output that is on its way");
	qt_check(QT_WAIT(mk_serial_ready(), 100) && qt_now() - start >= 20000000 && qt_now() - start < 40000000,
		 "but not for ever, and binds after %u us", (unsigned)((qt_now() - start) / 1000));
	inject(SCFSR, 0, 0);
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
	qt_check(set(&line) == UDI_OK && reg(SCSMR) == 0x60, "7 bits and even parity");
	write_all((const uint8_t *)"on", 2);
	qt_check(sends("on") && control(UDI_X_SERIAL_CTRL_DRAIN, 1000) == UDI_OK, "it sends");

	qt_check(suspend(), "SUSPEND");
	put(SCSCR, 0);
	put(SCFCR, 0);
	put(SCSMR, 0);
	put(SCSPTR, 0);
	interrupts = qt_interrupts(NULL);
	mk_serial_write((const uint8_t *)"later", 5);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	qt_send("line", "in", 2);
	qt_run(200000);
	qt_check(!qt_available("line") && tx->waiting == 1 && !answered(0) && !mk_serial_read(got, 1) && !reg(SCSMR) &&
		 !reg(SCSCR) && qt_interrupts(NULL) == interrupts, "nothing happens while it is suspended");
	ok = !(mk_serial_rx_flags() & UDI_X_SERIAL_RX_STATE_LOST);
	qt_check(mk_serial_power(1) == UDI_OK && reg(SCSMR) == 0x60 && reg(SCFCR) == RTRG &&
		 reg(SCSPTR) == RTS_ON, "RESUME writes the registers");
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
		 reg(SCSMR) == 0, "a break ends after RESUME, and SET_LINE follows");
	write_all((const uint8_t *)"\xff", 1);
	qt_check(sends("\xff"), "it sends 8 bits");

	ok = suspend();
	mk_serial_write((const uint8_t *)"never", 5);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	qt_run(50000);
	qt_unbind("shsci");
	qt_check(ok && !tx->waiting && tx->terminated == 1 && answer(0, 0) == UDI_STAT_TERMINATED &&
		 !qt_available("line"), "unbinding while suspended returns both requests");
	qt_send("line", "?", 1);
	qt_run(50000);
	qt_check(!reg(SCFDR) && reg(SCSCR) == TE, "and the receiver is off");
}

static void polled(void)
{
	if (!bound())
		return;
	qt_pattern(want, 100, 9);
	write_all(want, 100);
	qt_check(qt_receive("line", got, 100, 1000) == 100 && !memcmp(got, want, 100), "100 bytes out");
	qt_check(feed(want, 100) == 100 && QT_WAIT(counters().rx == 100, 1000) && read_all(got, 101) == 100 && !memcmp(got, want, 100),
		 "100 bytes in");
	qt_check(!qt_interrupts(NULL), "no interrupts");
}

/* serial_hd(0) is the SCI. */
#define LINE	"-chardev", "socket,id=line,fd={link:line}", "-serial", "null", "-serial", "chardev:line"
#define CASE(NAME, BOARD, DEVICE, OUTPUT, RUN, ...)					\
	.name = (NAME), .board = &(BOARD), .devices = QT_DEVICES(&(DEVICE)),		\
	.intercept = { SH4_SCIF_PATH, (OUTPUT) },					\
	.links = { "line" }, .args = QT_LIST(LINE, ##__VA_ARGS__), .run = (RUN)
#define TRACED	"-trace", "memory_region_ops_write"
#define TRACE	.guest_errors = "the log holds the trace of register writes"

const struct qt_case qt_cases[] = {
	{ CASE("r2d", r2d, scif, "rxi", full) },
	{ CASE("r2d-eb", r2d_eb, scif_eb, "rxi", full) },
	{ CASE("shix", shix, scif, "rxi", quick), .prepare = shix_flash },
	{ CASE("txi", r2d, scif_txi, "txi", quick) },
	{ CASE("combined", r2d, combined, "rxi", full) },
	{ CASE("registers", r2d, scif, "rxi", registers, TRACED), TRACE },
	{ CASE("gone", r2d, fickle, "rxi", gone) },
	{ CASE("suspend", r2d, scif, "rxi", suspends) },
	{ CASE("polled", r2d, polled_port, "rxi", polled) },
	{0}
};
