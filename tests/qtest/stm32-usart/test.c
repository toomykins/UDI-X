/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_stm32_usart on three boards, with the test at the other end of the line. */
#include <string.h>
#define UDI_X_SERIAL_VERSION 0x091
#include <udi.h>
#include <udi_x_serial.h>
#include "boards/stm32.h"
#include "mk_serial.h"

/* Registers, from RM0090. */
#define SR	0x00
#define DR	0x04
#define BRR	0x08
#define CR1	0x0c
#define CR2	0x10
#define CR3	0x14

#define PE	0x01
#define FE	0x02
#define NF	0x04
#define ORE	0x08
#define RXNE	0x20
#define IDLE_TX	0xc0		/* TXE and TC */
#define ENABLES	0x01f0		/* the interrupts, in CR1 */

#define NONE	UDI_X_SERIAL_PARITY_NONE
#define ODD	UDI_X_SERIAL_PARITY_ODD
#define EVEN	UDI_X_SERIAL_PARITY_EVEN
#define STOP_1	UDI_X_SERIAL_STOP_1
#define STOP_2	UDI_X_SERIAL_STOP_2
#define RTS_CTS	UDI_X_SERIAL_FLOW_RTS_CTS

#define CLIENT	8192		/* what the test client buffers */
#define LOTS	12000		/* more than all buffers hold */

static const struct mk_serial_line normal = { 115200, 8, NONE, STOP_1, 0, 0, 0 };
static const struct mk_serial_line rts_cts = { 115200, 8, NONE, STOP_1, RTS_CTS, 0, 0 };
static uint8_t want[LOTS], got[LOTS];

static uint32_t reg(unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[0]->regs[0].base + offset, 4, QT_LITTLE);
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

/* The divisor is clock / baud, rounded. */
static void lines(unsigned clock)
{
	static const struct { struct mk_serial_line line; uint32_t cr1, cr2, cr3; } good[] = {
		{ { 9600, 8, NONE, STOP_1, 0, 0, 0 }, 0, 0, 0 },
		{ { 57600, 7, EVEN, STOP_1, 0, 0, 0 }, 0x0400, 0, 0 },
		{ { 38400, 7, ODD, STOP_2, 0, 0, 0 }, 0x0600, 0x2000, 0 },
		{ { 230400, 8, EVEN, STOP_1, 0, 0, 0 }, 0x1400, 0, 0 },
		{ { 1500000, 8, ODD, STOP_2, RTS_CTS, 0, 0 }, 0x1600, 0x2000, 0x300 },
		{ { 115200, 8, NONE, STOP_1, 0, 0, 0 }, 0, 0, 0 },
	};
	const struct { struct mk_serial_line line; udi_status_t status; } bad[] = {
		{ { 0, 8, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { clock / 16 + 1, 8, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { clock / 65536, 8, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 7, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 6, EVEN, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, UDI_X_SERIAL_PARITY_MARK, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, NONE, UDI_X_SERIAL_STOP_1_5, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, NONE, STOP_1, 0, 100, 100 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, NONE, STOP_1, 0, 1025, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 9, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_NOT_SUPPORTED },
		{ { 9600, 8, NONE, STOP_1, UDI_X_SERIAL_FLOW_DTR_DSR, 0, 0 }, UDI_STAT_NOT_SUPPORTED },
	};
	unsigned i, divisor = 0, refused = 0;
	unsigned long baud;

	for (i = 0; i < sizeof good / sizeof *good; i++) {
		baud = good[i].line.baud;
		divisor = (unsigned)((2ull * clock + baud) / (2 * baud));
		qt_check(set(&good[i].line) == UDI_OK && reg(BRR) == divisor &&
			 (reg(CR1) & ~ENABLES) == (0x200c | good[i].cr1) && reg(CR2) == good[i].cr2 &&
			 reg(CR3) == good[i].cr3 && mk_serial_reply(0)->baud == (clock + divisor / 2) / divisor,
			 "%lu baud: BRR %u, CR1 0x%x, CR2 0x%x, CR3 0x%x, really %lu baud", baud, reg(BRR), reg(CR1),
			 reg(CR2), reg(CR3), mk_serial_reply(0)->baud);
	}
	for (i = 0; i < sizeof bad / sizeof *bad; i++)
		refused += set(&bad[i].line) == bad[i].status;
	qt_check(refused == i && reg(BRR) == divisor && reg(CR1) == 0x202c && !reg(CR2) && !reg(CR3),
		 "%u of %u impossible settings are refused and change nothing", refused, i);
	qt_check(control(UDI_X_SERIAL_CTRL_BREAK, 100) == UDI_STAT_NOT_SUPPORTED &&
		 control(UDI_X_SERIAL_CTRL_SET_MODEM, 3) == UDI_STAT_NOT_SUPPORTED &&
		 control(UDI_X_SERIAL_CTRL_GET_MODEM, 0) == UDI_STAT_NOT_SUPPORTED &&
		 !(mk_serial_info()->caps & (UDI_X_SERIAL_CAP_BREAK | UDI_X_SERIAL_CAP_MODEM)),
		 "BREAK and the modem lines are not supported");
}

static void data(void)
{
	static const size_t sizes[] = { 1, 2, 31, 32, 33, 64, 65, 1024, 4096 };
	const char *link = qt_case->links[0];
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
		n = qt_receive(link, got, size, 1000);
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

			qt_send(link, want + k, part);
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
	qt_check(control(UDI_X_SERIAL_CTRL_DRAIN, 1000) == UDI_OK && !(reg(CR1) & 0xc0),
		 "DRAIN succeeds and the transmit interrupt is off");
}

/* The eighth bit of the frame is then the parity, which is not data. The model
 * does not compute it. */
static void seven_bits(void)
{
	static const struct mk_serial_line line = { 9600, 7, EVEN, STOP_1, 0, 0, 0 };
	const uint8_t sent[] = { 0xe1, 0x62, 0xff }, data[] = { 0x61, 0x62, 0x7f };
	uint8_t in[4], out[4];

	qt_check(set(&line) == UDI_OK, "7 bits and even parity");
	write_all(sent, 3);
	qt_check(qt_receive(qt_case->links[0], out, 3, 100) == 3 && !memcmp(out, data, 3), "7 bits go out");
	qt_send(qt_case->links[0], sent, 3);
	qt_check(read_all(in, sizeof in) == 3 && !memcmp(in, data, 3), "7 bits come in, without the parity");
	qt_check(set(&normal) == UDI_OK, "8 bits again");
}

/* Receive errors that a socket cannot cause are put into the status register.
 * The interrupt handler reads it first, then the driver. */
static void errors(void)
{
	static const struct { uint32_t bit; uint8_t byte; unsigned flag; const char *name; } kinds[] = {
		{ NF, 'n', 0, "noise" },	/* sampled two to one, and there is no flag for it */
		{ PE, 'p', UDI_X_SERIAL_RX_PARITY, "parity" },
		{ FE, 'f', UDI_X_SERIAL_RX_FRAMING, "framing" },
		{ FE, 0, UDI_X_SERIAL_RX_BREAK, "break" },
	};
	const char *link = qt_case->links[0];
	struct mk_serial_counters before = counters(), after;
	unsigned i, seen = mk_serial_rx_flags();
	uint8_t byte;

	qt_check(!seen, "no receive error so far");
	for (i = 0; i < 4; i++) {
		inject(SR, IDLE_TX | RXNE | kinds[i].bit, 2);
		qt_send(link, &kinds[i].byte, 1);
		seen |= kinds[i].flag;
		qt_check(QT_WAIT(mk_serial_read(&byte, 1), 100) && byte == kinds[i].byte && !qt_injections_left() &&
			 mk_serial_rx_flags() == seen, "%s: flags 0x%x", kinds[i].name, mk_serial_rx_flags());
	}
	/* The byte in DR is good. The one after it follows the gap. */
	inject(SR, IDLE_TX | RXNE | ORE, 2);
	qt_send(link, "1", 1);
	qt_check(QT_WAIT(mk_serial_read(&byte, 1), 100) && byte == '1' && !qt_injections_left() &&
		 mk_serial_rx_flags() == seen, "the byte before an overrun is good");
	seen |= UDI_X_SERIAL_RX_OVERRUN;
	qt_send(link, "2", 1);
	qt_check(QT_WAIT(mk_serial_read(&byte, 1), 100) && byte == '2' && mk_serial_rx_flags() == seen,
		 "the byte after it has the flag");
	/* ORE without RXNE: DR holds nothing new. */
	inject(SR, IDLE_TX | ORE, 1);
	qt_check(QT_WAIT(!qt_injections_left(), 100) && !read_all(&byte, 1), "an overrun alone delivers no byte");
	after = counters();
	qt_check(after.errors - before.errors == 5 && after.breaks == 1, "%lu errors are counted",
		 after.errors - before.errors);
	/* PE may come before RXNE, and a write to DR clears it. Here the service
	 * that sends a byte sees it twice, before and after its look at the
	 * receiver, and the byte in question follows. */
	before = after;
	inject(SR, IDLE_TX | PE, 2);
	write_all((const uint8_t *)"t", 1);
	qt_check(qt_receive(link, &byte, 1, 100) == 1 && byte == 't' && !qt_injections_left(),
		 "a byte is sent while PE is set");
	qt_send(link, "p", 1);
	qt_check(QT_WAIT(mk_serial_read(&byte, 1), 100) && byte == 'p' && counters().errors - before.errors == 1,
		 "the parity error is still reported with its byte");
	qt_send(link, "q", 1);
	qt_check(QT_WAIT(mk_serial_read(&byte, 1), 100) && byte == 'q' && counters().errors - before.errors == 1,
		 "and not with the next one");
}

/* More input than all buffers hold, while the client reads nothing. */
static void flood(void)
{
	const char *link = qt_case->links[0];
	struct mk_serial_counters before, after;
	uint8_t more[500];
	size_t n, kept;

	qt_pattern(want, LOTS, 7);
	qt_check(set(&rts_cts) == UDI_OK, "RTS/CTS flow control");
	before = counters();
	qt_send(link, want, LOTS);
	qt_run(1000000);
	after = counters();
	n = after.rx - before.rx;
	qt_check(n > CLIENT && n <= CLIENT + 4 * 64 + 768 && (reg(SR) & RXNE) && !(reg(CR1) & 0x20) &&
		 mk_serial_held() == 4, "the driver leaves the next byte in the device after %zu", n);
	n = read_all(got, LOTS);
	after = counters();
	qt_check(n == LOTS && !memcmp(got, want, LOTS) && after.errors == before.errors,
		 "then all %zu bytes arrive", n);

	qt_check(set(&normal) == UDI_OK, "no flow control");
	before = after;
	qt_send(link, want, LOTS);
	qt_run(1000000);
	after = counters();
	kept = after.rx - before.rx;
	qt_check(kept >= CLIENT + 1024 && kept < LOTS && after.sw_overruns - before.sw_overruns == LOTS - kept,
		 "%zu bytes are kept, %lu are counted as lost", kept, after.sw_overruns - before.sw_overruns);
	/* The driver's buffer is full to the last byte. With RTS/CTS what follows
	 * has to wait in the device, from the first byte on. It is there before
	 * the driver looks, which without interrupts is at its next tick, just
	 * after the one that takes the first byte here. */
	qt_hold_interrupts(true);
	qt_send(link, "x", 1);
	before = after;
	qt_check(QT_WAIT((after = counters()).sw_overruns == before.sw_overruns + 1, 100), "one more is lost");
	qt_pattern(more, sizeof more, 11);
	qt_send(link, more, sizeof more);
	qt_check(QT_WAIT(reg(SR) & RXNE, 5) && set(&rts_cts) == UDI_OK &&
		 !(mk_serial_rx_flags() & UDI_X_SERIAL_RX_SW_OVERRUN), "RTS/CTS flow control with a full buffer");
	qt_hold_interrupts(false);
	qt_run(100000);
	n = read_all(got, LOTS);
	before = counters();
	qt_check(n == kept + sizeof more && !memcmp(got, want, kept) && !memcmp(got + kept, more, sizeof more) &&
		 before.sw_overruns == after.sw_overruns, "the first %zu bytes arrive, and all of the %zu after the gap",
		 kept, n - kept);
	qt_check(mk_serial_rx_flags() & UDI_X_SERIAL_RX_SW_OVERRUN, "the gap is reported");
	qt_check(set(&normal) == UDI_OK, "no flow control again");
}

static void xon_xoff(void)
{
	static const struct mk_serial_line line = {
		115200, 8, NONE, STOP_1, UDI_X_SERIAL_FLOW_XON_XOFF, 512, 100
	};
	const char *link = qt_case->links[0];
	size_t n, k;
	unsigned waiting;
	uint8_t c;

	qt_check(set(&line) == UDI_OK, "XON/XOFF flow control");
	qt_send(link, qt_fault("no-xoff") ? "a\x14" "b" : "a\x13" "b", 3);
	n = read_all(got, 8);
	qt_check(n == 2 && got[0] == 'a' && got[1] == 'b', "XOFF is not delivered");
	write_all((const uint8_t *)"held", 4);
	qt_run(100000);
	waiting = mk_serial_tx()->waiting;
	qt_check(waiting == 1 && !qt_available(link), "it stops the transmitter");
	qt_check(!mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_SEND_XCHAR, '!') && answer(0, 100) == UDI_OK &&
		 qt_receive(link, &c, 1, 100) == 1 && c == '!', "SEND_XCHAR passes it");
	qt_send(link, "\x11", 1);
	qt_check(qt_receive(link, got, 4, 100) == 4 && !memcmp(got, "held", 4) && !read_all(got, 1),
		 "XON starts it again");

	/* The pattern without the two characters. */
	qt_pattern(want, LOTS, 8);
	for (n = 0; n < LOTS; n++)
		want[n] |= 0x80;
	for (k = 0; k < LOTS && !qt_available(link); k += 100) {
		qt_send(link, want + k, 100);
		qt_run(20000);
	}
	qt_check(k < LOTS && qt_receive(link, &c, 1, 100) == 1 && c == 0x13, "XOFF is sent after %zu bytes", k);
	n = read_all(got, LOTS);
	qt_check(n == k && !memcmp(got, want, k), "they all arrive");
	qt_check(qt_receive(link, &c, 1, 100) == 1 && c == 0x11 && !qt_available(link), "then XON is sent");
	qt_check(set(&normal) == UDI_OK, "no flow control");
}

/* TXE without TC: a byte is still on the wire. The model never shows this. */
static void busy(void)
{
	static const struct mk_serial_line line = { 9600, 8, EVEN, STOP_1, 0, 0, 0 };
	enum mk_serial_status status;
	uint8_t c;
	uint32_t before = reg(BRR);

	inject(SR, 0x80, ~0u);
	write_all((const uint8_t *)"z", 1);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	mk_serial_set_line(1, &line);
	qt_run(200000);
	qt_check(qt_receive(qt_case->links[0], &c, 1, 0) == 1 && !mk_serial_ctrl_done(0, &status) &&
		 !mk_serial_ctrl_done(1, &status) && reg(BRR) == before, "DRAIN waits for the end of the last byte");
	inject(SR, 0, 0);
	qt_check(answer(0, 100) == UDI_OK && answer(1, 100) == UDI_OK && reg(BRR) != before,
		 "then it ends, and SET_LINE after it");
	/* SET_LINE alone. A transmitter that CTS holds back never ends. */
	before = reg(BRR);
	inject(SR, 0x80, ~0u);
	write_all((const uint8_t *)"z", 1);
	mk_serial_set_line(0, &normal);
	qt_run(200000);
	qt_check(!mk_serial_ctrl_done(0, &status) && reg(BRR) == before, "SET_LINE waits for it too");
	qt_check(answer(0, 400) == UDI_OK && reg(BRR) != before, "but not for ever");
	inject(SR, 0, 0);
	qt_check(qt_receive(qt_case->links[0], &c, 1, 100) == 1, "the byte was sent");
}

/* Neither TXE nor TC. The interrupt handler would refuse the real interrupts,
 * so it does not get them. */
static void stuck(void)
{
	const struct mk_serial_tx *tx = mk_serial_tx();
	static const uint8_t bytes[1000];
	unsigned waiting;
	uint64_t start;

	qt_hold_interrupts(true);
	inject(SR, 0, ~0u);
	mk_serial_write(bytes, sizeof bytes);
	qt_run(100000);
	waiting = tx->waiting;
	qt_check(waiting == 16 && !tx->aborted, "%u requests wait for the transmitter", waiting);
	qt_check(!mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_SEND_XCHAR, 'x') &&
		 !mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_SEND_XCHAR, 'y') && answer(0, 100) == UDI_OK &&
		 answer(1, 100) == UDI_OK && !qt_available(qt_case->links[0]), "two SEND_XCHAR are accepted");
	start = qt_now();
	qt_check(control(UDI_X_SERIAL_CTRL_DRAIN, 50) == UDI_STAT_TIMEOUT && qt_now() - start >= 50000000,
		 "DRAIN times out after %u us", (unsigned)((qt_now() - start) / 1000));
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	qt_run(100000);
	qt_check(!mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_TX | UDI_X_SERIAL_FLUSH_RX) &&
		 answer(1, 100) == UDI_OK && answer(0, 100) == UDI_STAT_ABORTED &&
		 !tx->waiting && tx->aborted == waiting, "FLUSH returns %u requests and ends another DRAIN",
		 tx->aborted);
	inject(SR, 0, 0);
	qt_hold_interrupts(false);
	write_all((const uint8_t *)"on", 2);
	qt_check(qt_receive(qt_case->links[0], got, 4, 100) == 4 && !memcmp(got, "xyon", 4) &&
		 control(UDI_X_SERIAL_CTRL_DRAIN, 1000) == UDI_OK, "the transmitter sends both and works again");
}

static void unbind(void)
{
	const struct mk_serial_tx *tx = mk_serial_tx();
	static const uint8_t bytes[1000];
	unsigned waiting;

	qt_check(!mk_serial_unbind() && QT_WAIT(reg(CR1) == 0x2008, 1000),
		 "the client unbinds, and the receiver is off");
	qt_run(1000);
	/* A byte that came as the receiver was turned off stays in DR. */
	qt_write(qt_case->devices[0]->regs[0].base + CR1, 4, QT_LITTLE, 0x200c);
	qt_send(qt_case->links[0], "?", 1);
	qt_check(QT_WAIT(reg(SR) & RXNE, 100), "a byte for nobody is left in the device");
	qt_write(qt_case->devices[0]->regs[0].base + CR1, 4, QT_LITTLE, 0x2008);
	qt_check(!mk_serial_bind() && QT_WAIT(mk_serial_ready(), 1000) && QT_WAIT(reg(CR1) == 0x202c, 100),
		 "the client binds again");
	qt_check(!read_all(got, 8), "it does not get that byte");
	qt_send(qt_case->links[0], "again", 5);
	qt_check(read_all(got, 8) == 5 && !memcmp(got, "again", 5), "it receives");

	qt_hold_interrupts(true);
	inject(SR, 0, ~0u);
	mk_serial_write(bytes, sizeof bytes);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	mk_serial_set_line(1, &normal);
	qt_run(100000);
	waiting = tx->waiting;
	qt_unbind("stm32usart");
	qt_check(waiting == 16 && !tx->waiting && tx->terminated == waiting && !tx->failed &&
		 answer(0, 0) == UDI_STAT_TERMINATED && answer(1, 0) == UDI_STAT_TERMINATED,
		 "unbinding returned %u requests, a DRAIN and a SET_LINE", tx->terminated);
	qt_check(reg(CR1) == 0x2008, "the interrupts and the receiver are off");
	inject(SR, 0, 0);
	qt_hold_interrupts(false);
}

static bool bound(void)
{
	return qt_check(qt_bound("stm32usart") == 1 && mk_serial_ready(), "the driver and its client are bound");
}

static void full(void)
{
	const struct mk_serial_info *info = mk_serial_info();
	unsigned clock = qt_case->devices[0]->attrs[0].value;

	if (!bound())
		return;
	qt_check(info->kind == UDI_X_SERIAL_KIND_UART && info->fifo == 1 && info->max_baud == clock / 16 &&
		 info->min_baud == clock / 65535 + 1 && (info->caps & UDI_X_SERIAL_CAP_RTS_CTS),
		 "a UART from %lu to %lu baud", info->min_baud, info->max_baud);
	lines(clock);
	data();
	errors();
	seven_bits();
	flood();
	xon_xoff();
	busy();
	stuck();
	unbind();
}

static void quick(void)
{
	if (!bound())
		return;
	qt_check(set(&normal) == UDI_OK, "115200 baud");
	data();
	qt_unbind("stm32usart");
}

/* The device disappears. Later it is not there, not a USART, or described so that
 * the driver cannot work with it. The host reads the description at each scan. */
static struct qt_device fickle = STM32_USART("usart1", 0x40011000, 37, 84000000);

static bool absent(void)
{
	qt_rescan();
	QT_WAIT(false, 100);
	return !qt_bound("stm32usart") && !mk_serial_ready();
}

static void gone(void)
{
	static const struct { unsigned offset; uint32_t value; const char *what; } wrong[] = {
		{ SR, 0xffffffff, "nothing on the bus" },
		{ SR, 0, "a later USART after a reset" },
		{ BRR, 0xffff, "no divisor register" },
	};
	const struct mk_serial_tx *tx = mk_serial_tx();
	unsigned i;

	if (!bound())
		return;
	qt_hold_interrupts(true);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	qt_check(answer(0, 100) == UDI_OK, "nothing to drain");
	inject(SR, 0, ~0u);
	mk_serial_write(want, 200);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	qt_run(50000);
	inject(SR, 0xffffffff, 1);
	qt_check(answer(0, 100) == UDI_STAT_NOT_RESPONDING && tx->failed == 4 && !tx->waiting &&
		 (mk_serial_rx_flags() & UDI_X_SERIAL_RX_GONE), "a lost device ends %u requests and a DRAIN", tx->failed);
	mk_serial_write(want, 10);
	qt_check(QT_WAIT(tx->failed == 5, 100) && control(UDI_X_SERIAL_CTRL_FLUSH, 3) == UDI_STAT_NOT_RESPONDING,
		 "later requests fail");
	for (i = 0; i < 3; i++) {
		inject(wrong[i].offset, wrong[i].value, ~0u);
		qt_check(absent(), "not bound: %s", wrong[i].what);
	}
	inject(SR, 0, 0);
	qt_hold_interrupts(false);
	fickle.attrs[0].value = 100000;
	qt_check(absent(), "not bound: a clock too slow for 9600 baud");
	fickle.attrs[0].value = 84000000;
	fickle.regs[0].size = 0x18;
	qt_check(absent(), "not bound: a window without the last register");
	fickle.regs[0].size = 0x400;
	fickle.compatible[0] = "st,stm32f7-uart";
	qt_check(absent(), "not bound: a later USART by its name");
	fickle.compatible[0] = "st,stm32-uart";
	inject(CR3, 0, ~0u);
	qt_rescan();
	qt_check(QT_WAIT(mk_serial_ready(), 100) && !(mk_serial_info()->caps & UDI_X_SERIAL_CAP_RTS_CTS) &&
		 set(&rts_cts) == UDI_STAT_NOT_SUPPORTED, "a UART without RTS and CTS refuses that flow control");
	inject(CR3, 0, 0);
	qt_rescan();
	if (!qt_check(QT_WAIT(mk_serial_ready(), 100), "it binds again"))
		return;
	write_all((const uint8_t *)"back", 4);
	qt_check(qt_receive(qt_case->links[0], got, 4, 100) == 4 && !memcmp(got, "back", 4), "and sends");
}

/* Without an interrupt the driver polls every 20 ms. */
static const struct qt_device polled_usart = {
	.name = "polled", .compatible = { "st,stm32-uart" },
	.regs = { { .base = 0x40011000, .size = 0x400, .widths = 4 } },
	.attrs = { QT_U32("plat_clock_frequency", 84000000) },
};
static void polled(void)
{
	if (!bound())
		return;
	qt_pattern(want, 100, 9);
	write_all(want, 100);
	qt_check(qt_receive(qt_case->links[0], got, 100, 1000) == 100 && !memcmp(got, want, 100), "100 bytes out");
	qt_send(qt_case->links[0], want, 100);
	qt_check(QT_WAIT(counters().rx == 100, 5000) && read_all(got, 101) == 100 && !memcmp(got, want, 100),
		 "100 bytes in");
	qt_check(!qt_interrupts(NULL), "no interrupts");
}

#define LINE	"-chardev", "socket,id=line,fd={link:line}"
#define UNUSED	"-serial", "null"
#define USED	"-serial", "chardev:line"
#define CASE(NAME, BOARD, DEVICE, RUN, ...) {						\
	.name = (NAME), .board = &(BOARD), .devices = QT_DEVICES(&(DEVICE)),		\
	.links = { "line" }, .args = QT_LIST(LINE, __VA_ARGS__), .run = (RUN) }

const struct qt_case qt_cases[] = {
	CASE("f405-usart1", netduinoplus2, stm32f405_usart[0], full, USED),
	CASE("f405-usart2", netduinoplus2, stm32f405_usart[1], quick, UNUSED, USED),
	CASE("f405-usart3", netduinoplus2, stm32f405_usart[2], quick, UNUSED, UNUSED, USED),
	CASE("f405-uart4", netduinoplus2, stm32f405_usart[3], quick, UNUSED, UNUSED, UNUSED, USED),
	CASE("f405-uart5", netduinoplus2, stm32f405_usart[4], quick, UNUSED, UNUSED, UNUSED, UNUSED, USED),
	CASE("f405-usart6", netduinoplus2, stm32f405_usart[5], quick, UNUSED, UNUSED, UNUSED, UNUSED, UNUSED, USED),
	CASE("f405-uart7", netduinoplus2, stm32f405_usart[6], quick, UNUSED, UNUSED, UNUSED, UNUSED, UNUSED, UNUSED,
	     USED),
	CASE("f205-usart1", netduino2, stm32f205_usart[0], full, USED),
	CASE("f205-usart6", netduino2, stm32f205_usart[5], quick, UNUSED, UNUSED, UNUSED, UNUSED, UNUSED, USED),
	CASE("f100-usart1", stm32vldiscovery, stm32f100_usart[0], full, USED),
	CASE("f100-usart2", stm32vldiscovery, stm32f100_usart[1], quick, UNUSED, USED),
	CASE("f100-usart3", stm32vldiscovery, stm32f100_usart[2], quick, UNUSED, UNUSED, USED),
	CASE("gone", netduinoplus2, fickle, gone, USED),
	CASE("polled", netduinoplus2, polled_usart, polled, USED),
	{0}
};
