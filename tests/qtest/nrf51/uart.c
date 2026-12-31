/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_nrf51_uart. The cases up to uart_choice() use QEMU's model, with the test
 * at the other end of the line. That model sends at once, never loses a byte and
 * has no RTS and CTS.
 *
 * uart_line() needs a UART that takes its time. For it this file has a model of
 * its own, written from chapter 29 of the reference manual, in front of a piece of
 * RAM that keeps the plain registers. It counts what the manual forbids in
 * chip.wrong.
 */
#include <string.h>
#define UDI_X_SERIAL_VERSION 0x091
#include <udi.h>
#include <udi_x_serial.h>
#include "nrf51.h"
#include "mk_serial.h"

#define STARTRX		0x000
#define STOPRX		0x004
#define STARTTX		0x008
#define STOPTX		0x00c
#define RXDRDY		0x108
#define TXDRDY		0x11c
#define ERROR		0x124
#define INTEN		0x300
#define ERRORSRC	0x480
#define ENABLE		0x500
#define PSELRTS		0x508
#define PSELTXD		0x50c
#define PSELCTS		0x510
#define PSELRXD		0x514
#define RXD		0x518
#define TXD		0x51c
#define BAUDRATE	0x524
#define CONFIG		0x56c

#define NONE	UDI_X_SERIAL_PARITY_NONE
#define ODD	UDI_X_SERIAL_PARITY_ODD
#define EVEN	UDI_X_SERIAL_PARITY_EVEN
#define STOP_1	UDI_X_SERIAL_STOP_1
#define STOP_2	UDI_X_SERIAL_STOP_2
#define RTS_CTS	UDI_X_SERIAL_FLOW_RTS_CTS

#define RING	1024		/* what the driver buffers */
#define CLIENT	8192		/* and the test client */
#define LOTS	12000
#define NAME	"nrf51uart"

static const struct mk_serial_line normal = { 115200, 8, NONE, STOP_1, 0, 0, 0 };
static uint8_t want[LOTS], got[LOTS];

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

/* What the driver delivers until it has nothing more for so many ms. */
static unsigned quiet = 50;
static size_t read_all(uint8_t *to, size_t size)
{
	size_t n = 0, more;

	do {
		more = 0;
		QT_WAIT((more = mk_serial_read(to + n, size - n)) != 0, quiet);
		n += more;
	} while (more);
	return n;
}
static void write_all(const void *from, size_t size)
{
	size_t n = 0;

	if (!QT_WAIT((n += mk_serial_write((const uint8_t *)from + n, size - n)) == size, 60000))
		qt_fatal("the driver took %zu bytes of %zu", n, size);
}
static bool bound(void)
{
	return qt_check(qt_bound(NAME) == 1 && mk_serial_ready(), "driver and client are bound");
}

/* ---- QEMU's model ------------------------------------------------------------ */

/* The values are from table 275 of the manual. */
static void lines(void)
{
	static const struct { unsigned long baud; uint32_t value; } rates[] = {
		{ 1200, 0x4f000 }, { 2400, 0x9d000 }, { 4800, 0x13b000 }, { 9600, 0x275000 },
		{ 14400, 0x3b0000 }, { 19200, 0x4ea000 }, { 28800, 0x75f000 }, { 38400, 0x9d5000 },
		{ 57600, 0xebf000 }, { 76800, 0x13a9000 }, { 230400, 0x3afb000 }, { 250000, 0x4000000 },
		{ 460800, 0x75f7000 }, { 921600, 0xebedfa4 }, { 1000000, 0x10000000 }, { 115200, 0x1d7e000 },
	};
	static const struct { struct mk_serial_line line; udi_status_t status; } bad[] = {
		{ { 0, 8, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9601, 8, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 2000000, 8, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 7, EVEN, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, ODD, STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, NONE, STOP_2, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, NONE, STOP_1, 0, 100, 100 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, NONE, STOP_1, 0, RING + 1, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 9, NONE, STOP_1, 0, 0, 0 }, UDI_STAT_NOT_SUPPORTED },
		{ { 9600, 8, NONE, STOP_1, RTS_CTS, 0, 0 }, UDI_STAT_NOT_SUPPORTED },	/* it has no such pins */
	};
	struct mk_serial_line line = normal;
	unsigned i, good = 0, refused = 0;

	qt_check(REG(BAUDRATE) == 0x275000 && REG(CONFIG) == 0 && REG(INTEN) == 0x204,
		 "at first it is 9600 baud");
	for (i = 0; i < sizeof rates / sizeof *rates; i++) {
		line.baud = rates[i].baud;
		line.parity = i % 2 ? NONE : EVEN;
		good += set(&line) == UDI_OK && REG(BAUDRATE) == rates[i].value && REG(CONFIG) == (i % 2 ? 0 : 0xe) &&
			mk_serial_reply(0)->baud == rates[i].baud;
	}
	qt_check(good == i, "%u of %u rates, with and without parity", good, i);
	for (i = 0; i < sizeof bad / sizeof *bad; i++)
		refused += set(&bad[i].line) == bad[i].status;
	qt_check(refused == i && REG(BAUDRATE) == 0x1d7e000 && !REG(CONFIG),
		 "%u of %u impossible settings are refused and change nothing", refused, i);
	qt_check(control(UDI_X_SERIAL_CTRL_BREAK, 100) == UDI_STAT_NOT_SUPPORTED &&
		 control(UDI_X_SERIAL_CTRL_SET_MODEM, 3) == UDI_STAT_NOT_SUPPORTED &&
		 mk_serial_info()->caps == UDI_X_SERIAL_CAP_XON_XOFF, "BREAK and the modem lines are not supported");
}

static void data(void)
{
	static const size_t sizes[] = { 1, 2, 5, 6, 7, 31, 32, 33, 64, 65, 1024, 4096 };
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
	/* The driver also polls every 20 ms. Nothing may rely on that. */
	interrupts = qt_interrupts(NULL) - interrupts;
	qt_check(interrupts >= sizeof sizes / sizeof *sizes && spent < 100000000, "%lu interrupts, and it took %u us",
		 interrupts, (unsigned)(spent / 1000));
	qt_check(control(UDI_X_SERIAL_CTRL_DRAIN, 1000) == UDI_OK && REG(INTEN) == 0x204,
		 "DRAIN succeeds and the transmit interrupt is off");
}

/* A client that reads nothing. The model keeps what the driver leaves, and the
 * socket the rest. */
static void flood(void)
{
	struct mk_serial_counters before = counters(), after;
	size_t n;

	qt_pattern(want, LOTS, 7);
	qt_send("line", want, LOTS);
	qt_run(1000000);
	after = counters();
	n = after.rx - before.rx;
	qt_check(n >= CLIENT + RING && n < LOTS && REG(INTEN) == 0x200 && mk_serial_held() == 4,
		 "when all buffers are full, with %zu bytes, the receive interrupt is off", n);
	n = read_all(got, LOTS);
	after = counters();
	qt_check(n == LOTS && !memcmp(got, want, LOTS) && after.errors == before.errors && REG(INTEN) == 0x204,
		 "then all %zu bytes arrive", n);
}

static void xon_xoff(void)
{
	static const struct mk_serial_line line = { 115200, 8, NONE, STOP_1, UDI_X_SERIAL_FLOW_XON_XOFF, 512, 100 };
	size_t n, k;
	unsigned waiting;
	uint8_t c;

	qt_check(set(&line) == UDI_OK, "XON/XOFF flow control");
	qt_send("line", qt_fault("no-xoff") ? "a\x14" "b" : "a\x13" "b", 3);
	n = read_all(got, 8);
	qt_check(n == 2 && got[0] == 'a' && got[1] == 'b', "XOFF is not delivered");
	write_all("held", 4);
	qt_run(100000);
	waiting = mk_serial_tx()->waiting;
	qt_check(waiting == 1 && !qt_available("line"), "it stops the transmitter");
	qt_send("line", "\x11", 1);
	qt_check(qt_receive("line", got, 4, 100) == 4 && !memcmp(got, "held", 4) && !read_all(got, 1),
		 "XON starts it again");
	qt_pattern(want, LOTS, 8);
	for (n = 0; n < LOTS; n++)
		want[n] |= 0x80;	/* neither of the two */
	for (k = 0; k < LOTS && !qt_available("line"); k += 100) {
		qt_send("line", want + k, 100);
		qt_run(20000);
	}
	qt_check(k < LOTS && qt_receive("line", &c, 1, 100) == 1 && c == 0x13, "XOFF is sent after %zu bytes", k);
	n = read_all(got, LOTS);
	qt_check(n == k && !memcmp(got, want, k), "they all arrive");
	qt_check(qt_receive("line", &c, 1, 100) == 1 && c == 0x11 && !qt_available("line"), "then XON is sent");
	qt_check(set(&normal) == UDI_OK, "no flow control");
}

/* A byte that never leaves. The interrupt handler would refuse the real
 * interrupts, so it does not get them. */
static void stuck(void)
{
	static const struct mk_serial_line line = { 9600, 8, EVEN, STOP_1, 0, 0, 0 };
	const struct mk_serial_tx *tx = mk_serial_tx();
	static const uint8_t bytes[1000];
	enum mk_serial_status status;
	unsigned waiting;
	uint64_t start;

	qt_hold_interrupts(true);
	qt_inject("uart", 0, TXDRDY, 0, ~0u);
	mk_serial_write(bytes, sizeof bytes);
	qt_run(100000);
	waiting = tx->waiting;
	qt_check(waiting == 16 && qt_receive("line", got, 8, 0) == 1, "%u requests wait after one byte", waiting);
	start = qt_now();
	qt_check(control(UDI_X_SERIAL_CTRL_DRAIN, 50) == UDI_STAT_TIMEOUT && qt_now() - start >= 50000000,
		 "DRAIN times out after %u us", (unsigned)((qt_now() - start) / 1000));
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	qt_run(100000);
	qt_check(!mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_TX | UDI_X_SERIAL_FLUSH_RX) &&
		 answer(1, 100) == UDI_OK && answer(0, 100) == UDI_STAT_ABORTED && !tx->waiting && tx->aborted == waiting,
		 "FLUSH returns %u requests and ends another DRAIN", tx->aborted);
	mk_serial_set_line(0, &line);
	qt_run(200000);
	qt_check(!mk_serial_ctrl_done(0, &status) && REG(BAUDRATE) == 0x1d7e000, "SET_LINE waits for the byte too");
	qt_check(answer(0, 400) == UDI_OK && REG(BAUDRATE) == 0x275000 && REG(CONFIG) == 0xe, "but not for ever");
	qt_inject("uart", 0, TXDRDY, 0, 0);
	qt_hold_interrupts(false);
	qt_check(set(&normal) == UDI_OK, "115200 baud");
	write_all("on", 2);
	qt_check(qt_receive("line", got, 3, 100) == 2 && !memcmp(got, "on", 2) &&
		 control(UDI_X_SERIAL_CTRL_DRAIN, 1000) == UDI_OK, "the transmitter works again");
}

static void unbind(void)
{
	const struct mk_serial_tx *tx = mk_serial_tx();
	static const uint8_t bytes[1000];
	unsigned waiting;

	qt_check(!mk_serial_unbind() && QT_WAIT(!mk_serial_ready() && !REG(INTEN) && REG(STOPRX) == 0, 1000),
		 "the client unbinds, and the interrupts are off");
	qt_run(1000);
	/* The bytes for nobody */
	POKE(STARTRX, 1);
	qt_send("line", "lost", 4);
	qt_check(QT_WAIT(REG(RXDRDY), 100), "four bytes are left in the device");
	POKE(STOPRX, 1);
	qt_check(!mk_serial_bind() && QT_WAIT(mk_serial_ready() && REG(INTEN) == 0x204, 1000), "the client binds again");
	qt_check(!read_all(got, 8), "it does not get them");
	qt_send("line", "again", 5);
	qt_check(read_all(got, 8) == 5 && !memcmp(got, "again", 5), "it receives");

	qt_hold_interrupts(true);
	qt_inject("uart", 0, TXDRDY, 0, ~0u);
	mk_serial_write(bytes, sizeof bytes);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	mk_serial_set_line(1, &normal);
	qt_run(100000);
	waiting = tx->waiting;
	qt_unbind(NAME);
	qt_check(waiting == 16 && !tx->waiting && tx->terminated == waiting && !tx->failed &&
		 answer(0, 0) == UDI_STAT_TERMINATED && answer(1, 0) == UDI_STAT_TERMINATED,
		 "unbinding returned %u requests, a DRAIN and a SET_LINE", tx->terminated);
	qt_check(!REG(INTEN), "the interrupts are off");
	qt_inject("uart", 0, TXDRDY, 0, 0);
	qt_hold_interrupts(false);
}

void uart_run(void)
{
	const struct mk_serial_info *info = mk_serial_info();

	if (!bound())
		return;
	qt_check(info->kind == UDI_X_SERIAL_KIND_UART && info->fifo == 1 && info->max_baud == 1000000 &&
		 info->min_baud == 1200, "a UART from %lu to %lu baud", info->min_baud, info->max_baud);
	lines();
	data();
	flood();
	xon_xoff();
	stuck();
	unbind();
}

/* Without an interrupt the driver polls every 20 ms. */
const struct qt_device uart_deaf = {
	.name = "uart", .compatible = { "nordic,nrf-uart" }, .regs = NRF51_REGS(NRF51_UART),
	.attrs = { QT_U32("nrf51_pin_txd", 24), QT_U32("nrf51_pin_rxd", 25) },
};
void uart_polled(void)
{
	if (!bound())
		return;
	qt_pattern(want, 100, 9);
	write_all(want, 100);
	qt_check(qt_receive("line", got, 100, 1000) == 100 && !memcmp(got, want, 100), "100 bytes out");
	qt_send("line", want, 100);
	qt_check(QT_WAIT(counters().rx == 100, 5000) && read_all(got, 101) == 100 && !memcmp(got, want, 100), "100 bytes in");
	qt_check(!qt_interrupts(NULL) && !REG(INTEN), "no interrupts");
}

/* The device disappears, is not a UART, or is described wrongly. The host reads
 * the description at each scan. */
struct qt_device uart_fickle = {
	.name = "uart", .compatible = { "nordic,nrf-uart" },
	.regs = NRF51_REGS(NRF51_UART), .irqs = NRF51_IRQ(NRF51_UART),
	.attrs = { QT_U32("nrf51_pin_txd", 24), QT_U32("nrf51_pin_rxd", 25), QT_U32("nrf51_pin_rts", 32) },
};

static bool absent(void)
{
	qt_rescan();
	qt_run(100000);
	return !qt_bound(NAME) && !mk_serial_ready();
}

void uart_choice(void)
{
	const struct mk_serial_tx *tx = mk_serial_tx();
	struct qt_attr *pin = uart_fickle.attrs;

	qt_check(absent(), "not bound: there is no pin 32");
	pin[2].value = 24;
	qt_check(absent(), "not bound: one pin for two signals");
	memset(pin + 1, 0, 2 * sizeof *pin);
	qt_check(absent(), "not bound: only a pin to send");
	memset(pin, 0, sizeof *pin);
	qt_check(absent(), "not bound: no pins, and none from firmware");
	qt_inject("uart", 0, PSELTXD, 24, 1);
	qt_inject_also("uart", 0, PSELRXD, 25, 1);
	qt_rescan();
	qt_check(QT_WAIT(mk_serial_ready(), 100) && !qt_injections_left() &&
		 mk_serial_info()->caps == UDI_X_SERIAL_CAP_XON_XOFF, "the firmware's pins are taken");
	pin[0] = (struct qt_attr)QT_U32("nrf51_pin_txd", 24);
	pin[1] = (struct qt_attr)QT_U32("nrf51_pin_rxd", 25);
	uart_fickle.regs[0].size = 0x56c;
	qt_check(absent(), "not bound: a window without the last register");
	uart_fickle.regs[0].size = 0x1000;
	uart_fickle.compatible[0] = "nordic,nrf-uarte";
	qt_check(absent(), "not bound: the later UART with DMA, by its name");
	uart_fickle.compatible[0] = "nordic,nrf-uart";
	qt_inject("uart", 0, ENABLE, 0xffffffff, ~0u);
	qt_check(absent(), "not bound: nothing on the bus");
	qt_inject("uart", 0, ENABLE, 5, ~0u);
	qt_check(absent(), "not bound: something else is enabled");
	qt_inject("uart", 0, BAUDRATE, 0, ~0u);
	qt_check(absent(), "not bound: no baud rate");
	qt_inject("uart", 0, ENABLE, 0, 0);
	qt_rescan();
	if (!qt_check(QT_WAIT(mk_serial_ready(), 100), "it binds again"))
		return;
	write_all("back", 4);
	qt_check(qt_receive("line", got, 4, 100) == 4 && !memcmp(got, "back", 4), "and sends");

	qt_hold_interrupts(true);
	qt_inject("uart", 0, TXDRDY, 0, ~0u);
	mk_serial_write(want, 200);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	qt_run(50000);
	qt_inject("uart", 0, ENABLE, 0xffffffff, 1);
	qt_check(answer(0, 100) == UDI_STAT_NOT_RESPONDING && tx->failed == 4 && !tx->waiting &&
		 (mk_serial_rx_flags() & UDI_X_SERIAL_RX_GONE), "a lost device ends %u requests and a DRAIN", tx->failed);
	mk_serial_write(want, 10);
	qt_check(QT_WAIT(tx->failed == 5, 100) && control(UDI_X_SERIAL_CTRL_FLUSH, 3) == UDI_STAT_NOT_RESPONDING,
		 "later requests fail");
	qt_hold_interrupts(false);
	qt_unbind(NAME);
}

/* ---- the test's own model ----------------------------------------------------- */

#define FIFO	6
#define RAM	0x20000000u

static struct {
	bool on, sender, receiver;
	uint32_t enabled, rate, config;	/* INTEN, BAUDRATE and CONFIG */
	/* sending */
	bool full;			/* TXD has a byte, */
	uint8_t byte;
	uint64_t end;			/* gone by then. 0: it waits for CTS */
	bool stop;			/* CTS, as the far end sets it */
	uint8_t out[LOTS];
	unsigned n_out;
	/* receiving: what the far end sends, and with it a value for ERRORSRC */
	uint8_t in[LOTS], bad[LOTS];
	unsigned n_in, at, late;
	uint64_t next;
	uint8_t fifo[FIFO];
	unsigned n_fifo;
	bool rts;			/* the far end may send */
	bool in_rxd;			/* the first of them is in RXD */
	bool received, sent, error;	/* events */
	uint32_t source;
	unsigned wrong, lost, stops;
} chip;

/* How long a byte takes */
static uint64_t byte_time(void)
{
	/* 2^32 / 16 MHz */
	return (chip.config & 0xe ? 11 : 10) * 268435456000ull / chip.rate;
}

static void lose(uint32_t source)
{
	chip.source |= source;
	chip.error = true;
}

static void step(void)
{
	uint64_t now = qt_now();
	bool flow = chip.config & 1;

	if (chip.full && !chip.end && !(flow && chip.stop))
		chip.end = now + byte_time();
	if (chip.full && chip.end && now >= chip.end) {
		chip.out[chip.n_out++ % LOTS] = chip.byte;
		chip.full = false;
		chip.sent = true;
	}
	while (chip.at < chip.n_in && now >= chip.next) {
		/* The far end sees RTS after two more bytes. */
		if (!flow || chip.rts || qt_fault("ignored-rts"))
			chip.late = 0;
		else if (chip.late++ >= 2)
			break;
		if (!chip.receiver || chip.n_fifo == FIFO) {
			chip.lost++;
			lose(chip.receiver ? 1 : 0);
		} else {
			chip.fifo[chip.n_fifo++] = chip.in[chip.at];
		}
		if (chip.bad[chip.at])
			lose(chip.bad[chip.at]);
		chip.at++;
		chip.next += byte_time();
		if (chip.next < now && chip.at == chip.n_in)
			chip.next = now;
		if (chip.n_fifo >= FIFO - 4) {
			chip.stops += chip.rts;
			chip.rts = false;
		}
	}
	if (chip.n_fifo && !chip.in_rxd)
		chip.in_rxd = chip.received = true;
}

/* The far end sends. */
static void feed(const void *bytes, unsigned size)
{
	memcpy(chip.in, bytes, size);
	memset(chip.bad, 0, sizeof chip.bad);
	chip.n_in = size;
	chip.at = 0;
	chip.next = qt_now() + byte_time();
}

static bool asserted(void)
{
	step();
	return (chip.received && chip.enabled & 0x4) || (chip.sent && chip.enabled & 0x80) ||
	       (chip.error && chip.enabled & 0x200);
}

static void written(uint32_t offset, uint32_t v)
{
	switch (offset) {
	case STARTRX:
		chip.receiver = chip.rts = chip.on && v == 1;
		break;
	case STOPRX: chip.receiver &= v != 1; break;
	case STARTTX: chip.sender = chip.on && v == 1; break;
	case STOPTX: chip.sender &= v != 1; break;
	case RXDRDY: chip.received = v; break;
	case TXDRDY: chip.sent = v; break;
	case ERROR: chip.error = v; break;
	case ERRORSRC: chip.source &= ~v; break;
	case ENABLE:
		chip.on = v == 4;
		if (!chip.on) {
			chip.wrong += chip.full;	/* cut off */
			chip.sender = chip.receiver = chip.full = chip.in_rxd = false;
			chip.n_fifo = 0;
		}
		break;
	case PSELRTS: case PSELTXD: case PSELCTS: case PSELRXD:
		chip.wrong += chip.on;
		break;
	case INTEN: chip.enabled = v; break;
	case BAUDRATE: case CONFIG:
		chip.wrong += chip.full;
		if (offset == BAUDRATE)
			chip.rate = v;
		else
			chip.config = v;
		break;
	case TXD:
		chip.wrong += !chip.sender || chip.full;
		chip.full = true;
		chip.byte = (uint8_t)v;
		chip.end = 0;
		step();
		break;
	}
}

static void access(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	uint32_t v;

	memcpy(&v, bytes, 4);
	(void)width;
	step();
	if (write) {
		written(offset, v);
		return;
	}
	switch (offset) {
	case RXDRDY: v = chip.received; break;
	case TXDRDY: v = chip.sent; break;
	case ERROR: v = chip.error; break;
	case ERRORSRC: v = chip.source; break;
	case RXD:
		/* Once for each event, which is cleared before */
		chip.wrong += !chip.in_rxd || chip.received;
		v = chip.fifo[0];
		if (chip.in_rxd) {
			memmove(chip.fifo, chip.fifo + 1, FIFO - 1);
			chip.n_fifo--;
		}
		chip.in_rxd = false;
		chip.rts |= chip.receiver && !chip.n_fifo;
		step();
		break;
	}
	memcpy(bytes, &v, 4);
}

const struct qt_device uart_soft = {
	.name = "uart", .compatible = { "nordic,nrf-uart" },
	.regs = { { .base = RAM, .size = 0x1000, .widths = 4, .extra = access } },
	.irqs = { QT_ASSERTED(asserted) },
	.attrs = { QT_U32("nrf51_pin_txd", 24), QT_U32("nrf51_pin_rxd", 25), QT_U32("nrf51_pin_rts", 3),
		   QT_U32("nrf51_pin_cts", 4) },
};

/* The firmware's last byte, at 9600 baud, is on its way when the driver comes. */
static void firmware(void)
{
	chip.on = chip.sender = chip.full = true;
	chip.byte = '\n';
	chip.rate = 0x275000;
	POKE(ENABLE, 4);
}
const struct qt_board uart_firmware_board = {
	.name = "firmware", .qemu = "arm", .machine = "microbit", .setup = firmware,
};

static bool sent(const void *bytes, unsigned size, unsigned ms)
{
	bool good = QT_WAIT(chip.n_out >= size, ms) && !memcmp(chip.out, bytes, size);

	qt_run(5000);
	good = good && chip.n_out == size;
	chip.n_out = 0;
	return good;
}
/* It was used as it should be. */
static bool proper(void)
{
	if (chip.wrong)
		qt_log("%u things are wrong", chip.wrong);
	return !chip.wrong;
}

void uart_line(void)
{
	static const struct mk_serial_line speeds[] = {
		{ 1200, 8, NONE, STOP_1, 0, 0, 0 }, { 9600, 8, EVEN, STOP_1, 0, 0, 0 }, { 115200, 8, NONE, STOP_1, 0, 0, 0 },
		{ 1000000, 8, NONE, STOP_1, 0, 0, 0 },
	};
	static const struct { uint8_t source; unsigned flag; const char *name; } errors[] = {
		{ 2, UDI_X_SERIAL_RX_PARITY, "parity" }, { 4, UDI_X_SERIAL_RX_FRAMING, "framing" },
		{ 12, UDI_X_SERIAL_RX_BREAK, "break" },
	};
	static const struct mk_serial_line rts_cts = { 115200, 8, NONE, STOP_1, RTS_CTS, 0, 0 },
		fast_rts_cts = { 1000000, 8, NONE, STOP_1, RTS_CTS, 0, 0 },
		slow = { 1200, 8, NONE, STOP_1, 0, 0, 0 };
	const struct mk_serial_tx *tx = mk_serial_tx();
	struct mk_serial_counters before, after;
	unsigned i, n, seen;
	uint64_t start, bits;

	quiet = 5;		/* time is slow here */
	if (!bound())
		return;
	qt_check(sent("\n", 1, 0) && proper(), "the firmware's last byte was not cut off");
	qt_check(REG(PSELTXD) == 24 && REG(PSELRXD) == 25 && REG(PSELRTS) == 3 && REG(PSELCTS) == 4 &&
		 (mk_serial_info()->caps & UDI_X_SERIAL_CAP_RTS_CTS), "it has its pins, and RTS/CTS");

	qt_pattern(want, LOTS, 0x4e);
	for (i = 0; i < 4; i++) {
		set(&speeds[i]);
		n = i == 0 ? 5 : i == 1 ? 40 : 200;
		start = qt_now();
		write_all(want, n);
		qt_check(control(UDI_X_SERIAL_CTRL_DRAIN, 0) == UDI_OK && chip.n_out == n, "DRAIN ends after the last byte");
		bits = ((qt_now() - start) * speeds[i].baud / n + 500000000) / 1000000000;
		qt_check(sent(want, n, 0) && proper() && bits >= (speeds[i].parity ? 11 : 10) &&
			 (i == 3 || bits <= 13), "%u bytes at %lu baud, in the time of %u bits each", n, speeds[i].baud,
			 (unsigned)bits);
	}
	set(&normal);
	before = counters();
	feed(want, 2000);
	n = (unsigned)read_all(got, LOTS);
	after = counters();
	qt_check(n == 2000 && !memcmp(got, want, n) && !chip.lost && after.errors == before.errors && proper(),
		 "%u bytes in, and none is lost", n);

	/* RTS: nobody reads. */
	qt_check(set(&fast_rts_cts) == UDI_OK && REG(CONFIG) == 1, "RTS/CTS");
	feed(want, LOTS);
	qt_run(150000);			/* all would take 120 ms */
	n = chip.at;
	qt_check(n >= CLIENT + RING * 3 / 4 && n < LOTS && !chip.lost && !chip.rts && REG(INTEN) == 0x200,
		 "RTS stops the far end after %u bytes", n);
	n = (unsigned)read_all(got, LOTS);
	qt_check(n == LOTS && !memcmp(got, want, n) && !chip.lost && chip.stops && counters().errors == after.errors && proper(),
		 "all %u arrive, and none is lost", n);
	/* CTS */
	set(&rts_cts);
	write_all(want, 100);
	qt_run(3000);
	chip.stop = true;
	qt_run(10000);
	n = chip.n_out;
	qt_check(n > 10 && n < 50 && tx->waiting == 2 && control(UDI_X_SERIAL_CTRL_DRAIN, 40) == UDI_STAT_TIMEOUT &&
		 chip.n_out == n, "CTS stops the driver after %u bytes", n);
	chip.stop = false;
	qt_check(sent(want, 100, 100) && proper(), "and lets it go on");
	set(&normal);

	/* No flow control, and nobody reads. */
	before = counters();
	chip.lost = 0;
	set(&speeds[3]);
	feed(want, LOTS);
	qt_run(150000);
	n = (unsigned)read_all(got, LOTS);
	after = counters();
	seen = mk_serial_rx_flags();
	qt_check(n >= CLIENT + RING && n + chip.lost == LOTS && !memcmp(got, want, n) && after.errors > before.errors &&
		 (seen & UDI_X_SERIAL_RX_ERR_IMPRECISE), "without flow control %u bytes arrive, %u do not", n, chip.lost);
	feed("next", 4);
	n = (unsigned)read_all(got, LOTS);
	qt_check(n == 4 && !memcmp(got, "next", 4) && (mk_serial_rx_flags() & UDI_X_SERIAL_RX_OVERRUN),
		 "the gap is reported as an overrun");

	for (i = 0; i < 3; i++) {
		before = counters();
		seen = mk_serial_rx_flags();
		feed("abc", 3);
		chip.bad[1] = errors[i].source;
		n = (unsigned)read_all(got, LOTS);
		after = counters();
		qt_check(n == 3 && !memcmp(got, "abc", 3) && after.errors == before.errors + 1 && !(seen & errors[i].flag) &&
			 mk_serial_rx_flags() == (seen | errors[i].flag) && !chip.source,
			 "%s: reported once, and all bytes are there", errors[i].name);
	}

	/* One byte takes 8 ms now. */
	set(&slow);
	write_all("1", 1);
	mk_serial_set_line(0, &normal);
	qt_check(answer(0, 100) == UDI_OK && sent("1", 1, 0) && REG(BAUDRATE) == 0x1d7e000 && proper(),
		 "a new rate waits for the end of the last byte");
	set(&slow);
	write_all("2", 1);
	QT_WAIT(tx->ok && !tx->waiting, 5);
	mk_serial_unbind();
	QT_WAIT(!mk_serial_ready(), 2);
	qt_check(QT_WAIT(!mk_serial_bind(), 2) && !chip.n_out && QT_WAIT(mk_serial_ready(), 100) && sent("2", 1, 0) && proper(),
		 "nor does a new client cut it off");
	qt_unbind(NAME);
	qt_check(!REG(INTEN) && !chip.receiver && proper(), "after unbinding the receiver is off");
}
