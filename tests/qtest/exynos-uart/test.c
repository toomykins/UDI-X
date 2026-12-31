/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_samsung_uart on the four UARTs of an Exynos 4210, on two boards, with
 * the test at the other end of the line. */
#include <string.h>
#define UDI_X_SERIAL_VERSION 0x091
#include <udi.h>
#include <udi_x_serial.h>
#include "qtest.h"
#include "mk_serial.h"

#define ULCON	0x00
#define UCON	0x04
#define  RXON	0x001
#define  SBREAK	0x010
#define UFCON	0x08
#define UMCON	0x0c
#define  RTS	0x01
#define  AFC	0x10
#define UTRSTAT	0x10
#define  IDLE	0x06	/* all sent, nothing received */
#define UERSTAT	0x14
#define  OVERRUN 1
#define  PARITY	2
#define  FRAMING 4
#define UFSTAT	0x18
#define  TXFULL	0x01000000
#define UMSTAT	0x1c
#define UBRDIV	0x28
#define UFRACVAL 0x2c
#define UINTM	0x38

#define NONE	UDI_X_SERIAL_PARITY_NONE
#define ODD	UDI_X_SERIAL_PARITY_ODD
#define EVEN	UDI_X_SERIAL_PARITY_EVEN
#define MARK	UDI_X_SERIAL_PARITY_MARK
#define SPACE	UDI_X_SERIAL_PARITY_SPACE
#define STOP_1	UDI_X_SERIAL_STOP_1
#define STOP_2	UDI_X_SERIAL_STOP_2
#define RTS_CTS	UDI_X_SERIAL_FLOW_RTS_CTS
#define XON_XOFF UDI_X_SERIAL_FLOW_XON_XOFF

/* ---- the boards ----------------------------------------------------------- */

/* Addresses and interrupts as in the device tree of the SoC. The model works
 * with a clock of 24 MHz whatever the clock controller says. */
#define CLOCK	24000000
#define UART(n)											\
	static const struct qt_device uart##n = {						\
		.name = "uart" #n, .compatible = { "samsung,exynos4210-uart" },			\
		.regs = { { .base = 0x13800000 + (n) * 0x10000, .size = 0x100, .widths = 1 | 4 } },	\
		.irqs = { QT_LINE(52 + (n)) }, .attrs = { QT_U32("plat_clock_frequency", CLOCK) } }
UART(0);
UART(1);
UART(2);
UART(3);

/* The inputs of the external interrupt controller are shared interrupts (SPI). */
#define BOARD(machine_, target)									\
	{ .name = (machine_), .qemu = (target), .machine = (machine_),				\
	  .intercept = { .path = "/machine/soc/ext-gic" } }
static const struct qt_board smdkc210 = BOARD("smdkc210", "arm"), nuri = BOARD("nuri", "arm"),
	nuri_aarch64 = BOARD("nuri", "aarch64");

/* ---- helpers ----------------------------------------------------------------- */

static uint32_t reg(unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[0]->regs[0].base + offset, 4, QT_LITTLE);
}

static unsigned fifo_size(void)
{
	return qt_case->devices[0] == &uart0 ? 256 : qt_case->devices[0] == &uart1 ? 64 : 16;
}

static const char *device(void) { return qt_case->devices[0]->name; }
static const char *line(void) { return qt_case->links[0]; }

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

static udi_status_t set_line(const struct mk_serial_line *l)
{
	return mk_serial_set_line(0, l) ? UDI_STAT_BUSY : answer(0, 20000);
}

static struct mk_serial_counters counters(void)
{
	struct mk_serial_counters c;

	if (mk_serial_get_counters() || !QT_WAIT(mk_serial_counters_done(&c), 1000))
		qt_fatal("no counters");
	return c;
}

/* Read until so many bytes arrived or the time is up. */
static size_t take(uint8_t *to, size_t size, unsigned ms)
{
	size_t n = 0;

	QT_WAIT((n += mk_serial_read(to + n, size - n)) == size, ms);
	return n;
}

static bool put(const void *from, size_t size)
{
	const uint8_t *p = from;
	size_t n = 0;

	return QT_WAIT((n += mk_serial_write(p + n, size - n)) == size, 5000);
}

static unsigned waiting(void) { return reg(UFSTAT) & 0xff; }

/*
 * Send what fits. The model takes a FIFO that is filled to the last entry for
 * an empty one and forgets all of it, so one entry stays free.
 */
static size_t feed(const uint8_t *from, size_t size)
{
	size_t room = fifo_size() - 1 - waiting();

	if (room > size)
		room = size;
	if (room)
		qt_send(line(), from, room);
	QT_WAIT(!waiting(), 1);
	return room;
}

static unsigned errors_seen(void) { return mk_serial_rx_flags() & ~(unsigned)UDI_X_SERIAL_RX_MODEM; }

/* ---- checks ------------------------------------------------------------------ */

/*
 * The registers must give the rate. As a second opinion the model works out
 * the length of a character from them, and interrupts for a lone character
 * after one of these. It counts no parity bit, and knows 3 of the 4 bits of
 * the fraction, so that only some rates are good for this.
 */
static void lines(void)
{
	static const struct { struct mk_serial_line line; unsigned mode, bits; } good[] = {
		{ { 9600, 8, NONE, STOP_1, 0, 0, 0 }, 0x03, 10 }, { { 57600, 7, EVEN, STOP_1, 0, 0, 0 }, 0x2a, 9 },
		{ { 38400, 6, ODD, STOP_1, 0, 0, 0 }, 0x21, 8 }, { { 19200, 8, MARK, STOP_2, 0, 0, 0 }, 0x37, 11 },
		{ { 1200, 5, SPACE, STOP_1, 0, 0, 0 }, 0x38, 7 }, { { 750000, 8, EVEN, STOP_1, 0, 0, 0 }, 0x2b, 0 },
		{ { 230400, 8, ODD, STOP_2, 0, 0, 0 }, 0x27, 0 }, { { 1500000, 8, NONE, STOP_1, 0, 0, 0 }, 0x03, 0 },
		{ { 23, 8, NONE, STOP_1, 0, 0, 0 }, 0x03, 0 }, { { 115200, 8, NONE, STOP_1, 0, 0, 0 }, 0x03, 10 },
	};
	static const struct mk_serial_line bad[] = {
		{ 0, 8, NONE, STOP_1, 0, 0, 0 }, { 3000000, 8, NONE, STOP_1, 0, 0, 0 },
		{ 1000000, 8, NONE, STOP_1, 0, 0, 0 }, { 22, 8, NONE, STOP_1, 0, 0, 0 },
		{ 9600, 9, NONE, STOP_1, 0, 0, 0 }, { 9600, 4, NONE, STOP_1, 0, 0, 0 },
		{ 9600, 8, 5, STOP_1, 0, 0, 0 }, { 9600, 5, NONE, UDI_X_SERIAL_STOP_1_5, 0, 0, 0 },
		{ 9600, 8, NONE, STOP_1, 0x10, 0, 0 }, { 9600, 8, NONE, STOP_1, XON_XOFF, 100, 200 },
	};
	unsigned i, refused = 0;
	uint8_t byte;

	for (i = 0; i < sizeof good / sizeof *good; i++) {
		double want = (double)good[i].line.baud, rate;
		udi_status_t status = set_line(&good[i].line);

		rate = (double)CLOCK / (16 * (reg(UBRDIV) + 1) + reg(UFRACVAL));
		qt_check(status == UDI_OK && rate > want * 0.98 && rate < want * 1.02 && reg(ULCON) == good[i].mode &&
			 mk_serial_reply(0)->baud == (unsigned long)(rate + 0.5),
			 "%.0f baud: divisor %u and %u/16 gives %.0f, mode 0x%x", want, reg(UBRDIV) + 1, reg(UFRACVAL),
			 rate, reg(ULCON));
		if (good[i].bits) {
			double us = 1e6 * good[i].bits / want;
			unsigned long before = qt_interrupts(NULL), early;

			if (qt_fault("other-rate"))
				us *= 1.1;
			qt_send(line(), "t", 1);
			qt_run((uint64_t)(us * 0.97));
			early = qt_interrupts(NULL) - before;
			qt_run((uint64_t)(us * 0.06) + 1);
			qt_check(!early && qt_interrupts(NULL) == before + 1 && take(&byte, 1, 100) == 1 && byte == 't',
				 "a lone character interrupts after %.0f us", us);
		}
	}
	for (i = 0; i < sizeof bad / sizeof *bad; i++)
		refused += set_line(&bad[i]) != UDI_OK;
	qt_check(refused == i && reg(UBRDIV) == 12 && reg(UFRACVAL) == 0 && reg(ULCON) == 3,
		 "%u impossible settings are refused and change nothing", refused);
}

static void data(void)
{
	static const size_t sizes[] = { 1, 15, 16, 17, 64, 65, 1024, 4096 };
	uint8_t want[4096], got[4096];
	struct mk_serial_counters before = counters(), after;
	size_t i, n, k, total = 0;
	uint64_t start, slowest_in = 0, slowest_out = 0;
	unsigned long interrupts = qt_interrupts(NULL);

	for (i = 0; i < sizeof sizes / sizeof *sizes; i++) {
		size_t size = sizes[i];

		total += size;
		qt_pattern(want, size, (uint32_t)i);
		start = qt_now();
		put(want, size);
		n = qt_receive(line(), got, size, 1000);
		if (qt_now() - start > slowest_out)
			slowest_out = qt_now() - start;
		if (qt_fault("changed-output"))
			got[size / 2] ^= 4;
		qt_check(n == size && !memcmp(got, want, size), "%zu bytes out", size);

		qt_pattern(want, size, 100 + (uint32_t)i);
		if (qt_fault("changed-input"))
			want[size / 2] ^= 4;
		for (k = n = 0; k < size && n == k; ) {
			/* above, at and below the interrupt's trigger level */
			size_t part = size - k < fifo_size() - 1 ? size - k : fifo_size() - 1;

			start = qt_now();
			qt_send(line(), want + k, part);
			k += part;
			QT_WAIT((n += mk_serial_read(got + n, size - n)) == k, 1000);
			if (qt_now() - start > slowest_in)
				slowest_in = qt_now() - start;
		}
		if (qt_fault("changed-input"))
			want[size / 2] ^= 4;
		qt_check(n == size && !memcmp(got, want, size), "%zu bytes in", size);
	}
	after = counters();
	qt_check(after.tx - before.tx == total && after.rx - before.rx == total && after.errors == before.errors,
		 "the driver counted %lu bytes out, %lu in and no error", after.tx - before.tx, after.rx - before.rx);
	/* The driver also polls every 20 ms. Neither direction may rely on that. */
	interrupts = qt_interrupts(NULL) - interrupts;
	qt_check(interrupts >= total / fifo_size(), "%lu interrupts", interrupts);
	qt_check(slowest_in < 2000000 && slowest_out < 10000000, "a full FIFO in took up to %u us, 4096 bytes out %u us",
		 (unsigned)(slowest_in / 1000), (unsigned)(slowest_out / 1000));
}

/* A batch that finds the FIFO full goes with the next transmit interrupt, not
 * with the driver's 20 ms poll. A service reads the status five times. */
static void full(void)
{
	static const struct mk_serial_line odd = { 115200, 7, ODD, STOP_1, 0, 0, 0 },
		plain = { 115200, 8, NONE, STOP_1, 0, 0, 0 };
	enum mk_serial_status status;
	uint8_t bytes[8], got[8];
	unsigned i, n = 0;
	uint64_t start = qt_now();

	for (i = 0; i < 8; i++) {
		bytes[i] = (uint8_t)('a' + i);
		qt_inject(device(), 0, UFSTAT, TXFULL, 5);
		put(bytes + i, 1);
		n += QT_WAIT(qt_receive(line(), got + i, 1, 100) == 1, 100) && !qt_injections_left();
	}
	qt_check(n == 8 && !memcmp(got, bytes, 8) && qt_now() - start < 20000000,
		 "%u bytes that found the FIFO full took %u us", n, (unsigned)((qt_now() - start) / 1000));

	/* A character that is still going out must not get another format. */
	qt_inject(device(), 0, UTRSTAT, 0, ~0u);
	put("z", 1);
	mk_serial_set_line(0, &odd);
	mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_DRAIN, 0);
	qt_run(200000);
	qt_check(!mk_serial_ctrl_done(0, &status) && reg(ULCON) == 0x03, "new settings wait for the transmitter");
	qt_inject(device(), 0, UTRSTAT, IDLE, ~0u);
	qt_check(answer(0, 45) == UDI_OK && reg(ULCON) == 0x22 && answer(1, 45) == UDI_OK,
		 "and are made when it is idle");
	qt_inject(device(), 0, UTRSTAT, 0, ~0u);
	put("z", 1);
	qt_check(control(UDI_X_SERIAL_CTRL_DRAIN, 100) == UDI_STAT_TIMEOUT, "DRAIN waits for the last character");
	qt_inject(device(), 0, UTRSTAT, 0, 0);
	qt_check(set_line(&plain) == UDI_OK && qt_receive(line(), got, 2, 100) == 2 && !memcmp(got, "zz", 2),
		 "and it is sent");
}

static void errors(void)
{
	static const struct { char byte; uint32_t status; unsigned flag; const char *name; } kinds[] = {
		{ 'f', FRAMING, UDI_X_SERIAL_RX_FRAMING, "framing error" },
		{ 'p', PARITY, UDI_X_SERIAL_RX_PARITY, "parity error" },
	};
	unsigned i, seen = 0;
	uint8_t got[8];
	uint64_t start, held;
	bool done;
	enum mk_serial_status status;

	qt_check(!errors_seen(), "no receive error so far");

	/* The model has breaks. The character is a zero. */
	if (qt_fault("no-break"))
		qt_send(line(), "", 1);
	else
		qt_qmp("{\"execute\":\"chardev-send-break\",\"arguments\":{\"id\":\"line\"}}");
	seen = UDI_X_SERIAL_RX_BREAK;
	qt_check(take(got, 1, 1000) == 1 && !got[0] && errors_seen() == seen && counters().breaks == 1,
		 "a break from the far end is reported");
	qt_send(line(), "c", 1);
	qt_check(take(got, 1, 1000) == 1 && got[0] == 'c' && counters().errors == 1, "the next character is good");

	/* It never reports the others, so they are put into the register. */
	for (i = 0; i < 2; i++) {
		qt_inject(device(), 0, UERSTAT, kinds[i].status, 1);
		qt_send(line(), &kinds[i].byte, 1);
		seen |= kinds[i].flag;
		qt_check(take(got, 1, 1000) == 1 && got[0] == (uint8_t)kinds[i].byte && !qt_injections_left() &&
			 errors_seen() == seen, "a %s is reported", kinds[i].name);
	}
	qt_inject(device(), 0, UERSTAT, OVERRUN, 1);
	qt_send(line(), "o", 1);
	qt_check(take(got, 1, 1000) == 1 && got[0] == 'o' && errors_seen() == seen, "characters lost in an overrun");
	qt_send(line(), "n", 1);
	seen |= UDI_X_SERIAL_RX_OVERRUN;
	qt_check(take(got, 1, 1000) == 1 && got[0] == 'n' && errors_seen() == seen, "are reported with the next");
	qt_check(counters().errors == 4 && counters().breaks == 1, "all four are counted");

	start = qt_now();
	qt_check(!mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, 100) && QT_WAIT(reg(UCON) & SBREAK, 50), "a break begins");
	done = QT_WAIT(mk_serial_ctrl_done(0, &status), 1000);
	held = (qt_now() - start) / 1000;
	qt_check(done && status == MK_SERIAL_OK && !(reg(UCON) & SBREAK) && held >= 100000 && held < 125000,
		 "it ends after %u us", (unsigned)held);

	/* The controller clears the bit after one frame. The model does not, so
	 * it is done here. Nothing but a new request may set it again. */
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, 100);
	qt_check(QT_WAIT(reg(UCON) & SBREAK, 50) && !mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_SEND_XCHAR, 'x') &&
		 answer(1, 10) == UDI_OK, "a priority character during a break");
	qt_write(qt_case->devices[0]->regs[0].base + UCON, 4, QT_LITTLE, reg(UCON) & ~(uint32_t)SBREAK);
	qt_check(!mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_SET_MODEM, 0) && answer(1, 10) == UDI_OK &&
		 QT_WAIT(!reg(UMCON), 10), "RTS goes off during it");
	qt_run(50000);
	qt_check(!(reg(UCON) & SBREAK) && !qt_available(line()), "the character waits, and no second break is sent");
	qt_check(answer(0, 1000) == UDI_OK && qt_receive(line(), got, 1, 100) == 1 && got[0] == 'x',
		 "the character is sent at the end");
	qt_check(control(UDI_X_SERIAL_CTRL_SET_MODEM, UDI_X_SERIAL_RTS | UDI_X_SERIAL_DTR) == UDI_OK &&
		 QT_WAIT(reg(UMCON) == RTS, 10), "RTS goes on");
}

/* The client takes back single requests: udi_channel_op_abort(). */
static void aborts(void)
{
	static const struct mk_serial_line xon = { 115200, 8, NONE, STOP_1, XON_XOFF, 0, 0 },
		plain = { 115200, 8, NONE, STOP_1, 0, 0, 0 };
	const struct mk_serial_tx *tx = mk_serial_tx();
	unsigned aborted = tx->aborted;
	enum mk_serial_status status;
	uint8_t got[16];

	qt_check(set_line(&xon) == UDI_OK, "XON and XOFF");
	qt_send(line(), "\x13", 1);
	qt_run(25000);
	qt_check(put("kept", 4) && put("taken back", 10) && !mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0) &&
		 !mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_BREAK, 100) && (qt_run(25000), tx->waiting) == 2,
		 "two requests, a DRAIN and a BREAK wait");
	qt_check(!mk_serial_abort_write() && QT_WAIT(tx->aborted == aborted + 1, 10) && tx->waiting == 1,
		 "the second request is taken back");
	qt_check(!mk_serial_abort(1) && answer(1, 10) == UDI_STAT_ABORTED && !mk_serial_ctrl_done(0, &status),
		 "so is the BREAK");
	qt_check(!mk_serial_abort(0) && answer(0, 10) == UDI_STAT_ABORTED && tx->waiting == 1, "and the DRAIN");
	qt_send(line(), "\x11", 1);
	qt_check(qt_receive(line(), got, sizeof got, 50) == 4 && !memcmp(got, "kept", 4) && !tx->waiting &&
		 tx->aborted == aborted + 1, "the first request is sent, and nothing else");
	qt_check(!mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, 10000) && QT_WAIT(reg(UCON) & SBREAK, 50) &&
		 !mk_serial_abort(0) && answer(0, 10) == UDI_STAT_ABORTED && !(reg(UCON) & SBREAK),
		 "a break of 10 s is cut short");
	qt_check(set_line(&plain) == UDI_OK && put("next", 4) && qt_receive(line(), got, 4, 100) == 4 &&
		 !memcmp(got, "next", 4), "and data flows again");
}

/* The model has no CTS input. */
static void modem(void)
{
	qt_check(control(UDI_X_SERIAL_CTRL_GET_MODEM, 0) == UDI_OK && mk_serial_reply(0)->modem == UDI_X_SERIAL_RTS,
		 "RTS is on, CTS off, and there is no DTR");
	mk_serial_rx_flags();
	qt_inject(device(), 0, UMSTAT, 0x11, ~0u);
	qt_check(QT_WAIT(mk_serial_rx_flags() & UDI_X_SERIAL_RX_MODEM, 45) &&
		 control(UDI_X_SERIAL_CTRL_GET_MODEM, 0) == UDI_OK &&
		 mk_serial_reply(0)->modem == (UDI_X_SERIAL_RTS | UDI_X_SERIAL_CTS), "CTS is seen");
	qt_inject(device(), 0, UMSTAT, 0, 0);
	qt_run(45000);
	qt_check(control(UDI_X_SERIAL_CTRL_GET_MODEM, 0) == UDI_OK && mk_serial_reply(0)->modem == UDI_X_SERIAL_RTS,
		 "and seen to go");
}

static void flow(void)
{
	static const struct mk_serial_line rts = { 115200, 8, NONE, STOP_1, RTS_CTS, 0, 0 },
		slower = { 57600, 8, NONE, STOP_1, RTS_CTS, 0, 0 },
		xon = { 115200, 8, NONE, STOP_1, XON_XOFF, 0, 0 }, plain = { 115200, 8, NONE, STOP_1, 0, 0, 0 };
	static uint8_t want[16384], got[16384];
	const struct mk_serial_tx *tx = mk_serial_tx();
	size_t i, sent, n;
	uint8_t c = 0;
	unsigned aborted = tx->aborted, idle;

	/* Nobody reads: the client's and the driver's buffers and the FIFO fill. */
	for (i = 0; i < sizeof want; i++)
		want[i] = (uint8_t)(0x20 + i % 95 + i / 95 % 32);
	qt_check(set_line(&rts) == UDI_OK && (reg(UMCON) & AFC), "the controller does RTS and CTS");
	for (sent = 0, idle = 0; sent < sizeof want && idle < 30; sent += n) {
		n = feed(want + sent, sizeof want - sent);
		idle = n ? 0 : idle + 1;
	}
	qt_check(sent < sizeof want && waiting() == fifo_size() - 1 && (reg(UINTM) & 1) &&
		 control(UDI_X_SERIAL_CTRL_GET_MODEM, 0) == UDI_OK && !(mk_serial_reply(0)->modem & UDI_X_SERIAL_RTS),
		 "the driver stops reading after %zu bytes", sent);
	qt_check(set_line(&slower) == UDI_OK && reg(UBRDIV) == 25 && waiting() == fifo_size() - 1,
		 "a new rate leaves the characters in the FIFO");
	for (n = take(got, sent, 2000); sent < sizeof want && n == sent; n += take(got + n, sent - n, 1000))
		sent += feed(want + sent, sizeof want - sent);
	qt_check(n == sizeof got && !memcmp(got, want, sizeof got) && !counters().sw_overruns,
		 "it reads on and loses none of %zu bytes", n);
	qt_check(control(UDI_X_SERIAL_CTRL_GET_MODEM, 0) == UDI_OK &&
		 (mk_serial_reply(0)->modem & UDI_X_SERIAL_RTS), "RTS is on again");

	/* FLUSH drops what the driver and the FIFO hold, not what the client has. */
	for (sent = 0, idle = 0; sent < sizeof want && idle < 30; sent += n) {
		n = feed(want + sent, sizeof want - sent);
		idle = n ? 0 : idle + 1;
	}
	n = waiting();
	qt_check(n == fifo_size() - 1 && control(UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_RX) == UDI_OK &&
		 QT_WAIT(!waiting(), 10), "FLUSH empties the FIFO");
	n = take(got, sent, 100);
	qt_check(n <= sent - 768 - (fifo_size() - 1) && !memcmp(got, want, n) &&
		 (qt_send(line(), "new", 3), take(got, 3, 1000)) == 3 && !memcmp(got, "new", 3),
		 "and the driver's buffer: %zu of %zu bytes, then new ones", n, sent);

	qt_check(set_line(&xon) == UDI_OK && reg(UMCON) == RTS, "XON and XOFF");
	for (sent = 0; sent < sizeof want && !qt_available(line()); )
		sent += feed(want + sent, sizeof want - sent);
	qt_check(qt_receive(line(), &c, 1, 100) == 1 && c == 0x13, "XOFF comes after %zu bytes", sent);
	qt_check(take(got, sent, 1000) == sent && !memcmp(got, want, sent) &&
		 qt_receive(line(), &c, 1, 100) == 1 && c == 0x11 && !counters().sw_overruns,
		 "XON when they are read, and none is lost");

	qt_send(line(), "\x13", 1);
	qt_run(30000);
	put(want, 300);
	qt_run(100000);
	qt_check(!qt_available(line()) && tx->waiting, "XOFF from the far end holds the output");
	qt_check(control(UDI_X_SERIAL_CTRL_SEND_XCHAR, 0) == UDI_OK && qt_receive(line(), &c, 1, 100) == 1 && !c,
		 "a priority character passes, even a zero");
	qt_send(line(), "\x11", 1);
	qt_check(qt_receive(line(), got, 300, 1000) == 300 && !memcmp(got, want, 300) && !mk_serial_read(&c, 1),
		 "XON releases it, and neither is delivered");

	/* DRAIN waits for held output until FLUSH, which does not queue behind it. */
	qt_send(line(), "\x13", 1);
	qt_run(30000);
	put(want, 300);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	qt_run(100000);
	mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_TX);
	qt_check(answer(1, 1000) == UDI_OK && answer(0, 1000) == UDI_STAT_ABORTED && !tx->waiting &&
		 tx->aborted == aborted + 5, "FLUSH returns the output and ends DRAIN");
	qt_check(set_line(&plain) == UDI_OK && control(UDI_X_SERIAL_CTRL_DRAIN, 1000) == UDI_OK,
		 "without flow control DRAIN ends");
}

/* The client leaves and comes back. */
static void rebind(void)
{
	uint8_t got[8];

	/* A long break must not hold up the client. */
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, 10000);
	qt_check(QT_WAIT(reg(UCON) & SBREAK, 50), "another break begins");
	mk_serial_unbind();
	qt_check(answer(0, 50) == UDI_STAT_TERMINATED && !(reg(UCON) & SBREAK), "unbinding the client ends it");
	qt_check(QT_WAIT(!(reg(UCON) & RXON), 1000) && reg(UINTM) == 0xf && !reg(UMCON),
		 "without a client the receiver, RTS and interrupts are off");
	qt_run(50000);
	qt_send(line(), "lost", 4);
	qt_run(50000);
	qt_check(waiting() == 4 && !mk_serial_bind() && QT_WAIT(mk_serial_ready(), 1000) &&
		 QT_WAIT(reg(UCON) & RXON, 100), "the client binds again");
	qt_send(line(), "kept", 4);
	qt_check(take(got, 4, 1000) == 4 && !memcmp(got, "kept", 4) && !mk_serial_read(got, 1),
		 "it gets what comes after that only");
	put("back", 4);
	qt_check(qt_receive(line(), got, 4, 1000) == 4 && !memcmp(got, "back", 4), "and sends");
}

/* The status stays at "transmitter full, receiver empty". */
static void unbind(void)
{
	const struct mk_serial_tx *tx = mk_serial_tx();
	static const uint8_t bytes[1000];
	unsigned queued, before = tx->terminated;
	unsigned long interrupts;

	qt_inject(device(), 0, UFSTAT, TXFULL, ~0u);
	mk_serial_write(bytes, sizeof bytes);
	qt_run(100000);
	queued = tx->waiting;
	qt_check(queued == 16, "%u requests wait for the transmitter", queued);
	interrupts = qt_interrupts(NULL);
	qt_run(1000000);
	interrupts = qt_interrupts(NULL) - interrupts;
	qt_check(interrupts <= 500, "it interrupts %lu times in a second", interrupts);
	qt_check(control(UDI_X_SERIAL_CTRL_DRAIN, 50) == UDI_STAT_TIMEOUT, "DRAIN times out");
	qt_unbind("samsunguart");
	qt_check(!tx->waiting && tx->terminated == before + queued && !tx->failed, "unbinding returned %u requests",
		 tx->terminated - before);
	qt_check(reg(UINTM) == 0xf, "its interrupts are masked");
}

static void run(void)
{
	const struct mk_serial_info *info = mk_serial_info();

	if (!qt_check(qt_bound("samsunguart") == 1 && mk_serial_ready(), "the driver and its client are bound"))
		return;
	qt_check(info->kind == UDI_X_SERIAL_KIND_UART && info->max_baud == CLOCK / 16 && info->min_baud == 23 &&
		 info->caps == (UDI_X_SERIAL_CAP_RTS_CTS | UDI_X_SERIAL_CAP_XON_XOFF | UDI_X_SERIAL_CAP_BREAK |
				UDI_X_SERIAL_CAP_ERR_PRECISE), "a UART for %lu to %lu baud", info->min_baud,
		 info->max_baud);
	lines();
	data();
	full();
	errors();
	aborts();
	modem();
	flow();
	rebind();
	unbind();
}

/* A device that is no longer there reads as all ones. */
static void gone(void)
{
	const struct mk_serial_tx *tx = mk_serial_tx();
	static const uint8_t bytes[200];

	qt_check(mk_serial_ready(), "the driver is bound");
	qt_inject(device(), 0, UFSTAT, 0xffffffff, ~0u);
	mk_serial_write(bytes, sizeof bytes);
	qt_check(QT_WAIT(mk_serial_rx_flags() & UDI_X_SERIAL_RX_GONE, 100) && tx->failed == 4 && !tx->waiting,
		 "it is reported gone, with %u failed requests", tx->failed);
	qt_check(control(UDI_X_SERIAL_CTRL_DRAIN, 0) == UDI_STAT_NOT_RESPONDING, "later requests fail as well");
	qt_unbind("samsunguart");
}

/* What the driver must refuse to bind to. */
#define NOT_BOUND(device_, base_, size_, ...)							\
	static const struct qt_device device_ = {						\
		.name = #device_, .compatible = { "samsung,exynos4210-uart" },			\
		.regs = { { .base = (base_), .size = (size_), .widths = 1 | 4 } }, .irqs = { QT_LINE(53) },	\
		.attrs = { __VA_ARGS__ } }
NOT_BOUND(no_uart, 0x12510000, 0x100, QT_U32("plat_clock_frequency", CLOCK));	/* an SD controller */
NOT_BOUND(no_clock, 0x13810000, 0x100);
NOT_BOUND(small_window, 0x13810000, 0x30, QT_U32("plat_clock_frequency", CLOCK));
NOT_BOUND(wide, 0x13810000, 0x100, QT_U32("plat_clock_frequency", CLOCK), QT_U32("plat_reg_io_width", 4));

static void refuse(void)
{
	uint8_t byte = 0;

	qt_check(qt_bound("samsunguart") == 1 && mk_serial_ready() && put("y", 1) &&
		 qt_receive(line(), &byte, 1, 100) == 1 && byte == 'y',
		 "of five devices only the one that is a UART, has a clock and usable registers is bound");
}

#define SOCKET	"-chardev", "socket,id=line,fd={link:line}"
#define OTHER	"-serial", "null"
#define UART0	QT_LIST(SOCKET, "-serial", "chardev:line")
#define UART1	QT_LIST(SOCKET, OTHER, "-serial", "chardev:line")
#define UART2	QT_LIST(SOCKET, OTHER, OTHER, "-serial", "chardev:line")
#define UART3	QT_LIST(SOCKET, OTHER, OTHER, OTHER, "-serial", "chardev:line")

const struct qt_case qt_cases[] = {
	{ .name = "smdkc210-uart0", .board = &smdkc210, .devices = QT_DEVICES(&uart0), .links = { "line" },
	  .args = UART0, .run = run },
	{ .name = "smdkc210-uart1", .board = &smdkc210, .devices = QT_DEVICES(&uart1), .links = { "line" },
	  .args = UART1, .run = run },
	{ .name = "nuri-uart2", .board = &nuri, .devices = QT_DEVICES(&uart2), .links = { "line" },
	  .args = UART2, .run = run },
	{ .name = "nuri-uart3", .board = &nuri_aarch64, .devices = QT_DEVICES(&uart3), .links = { "line" },
	  .args = UART3, .run = run },
	{ .name = "gone", .board = &smdkc210, .devices = QT_DEVICES(&uart0), .run = gone },
	{ .name = "refuse", .board = &smdkc210,
	  .devices = QT_DEVICES(&no_uart, &no_clock, &small_window, &wide, &uart0), .links = { "line" },
	  .args = UART0, .run = refuse },
	{0}
};
