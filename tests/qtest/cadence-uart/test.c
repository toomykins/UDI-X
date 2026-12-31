/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_cadence_uart on both UARTs of a Zynq-7000 and a Zynq UltraScale+
 * board, with the test at the other end of the line. */
#include <string.h>
#define UDI_X_SERIAL_VERSION 0x091
#include <udi.h>
#include <udi_x_serial.h>
#include "qtest.h"
#include "mk_serial.h"

#define CR	0x00
#define  RXEN	0x004
#define  RXDIS	0x008
#define  STTBRK	0x080
#define  STPBRK	0x100
#define MR	0x04
#define IMR	0x10
#define ISR	0x14
#define  FRAME	0x40
#define  PARE	0x80
#define BRGR	0x18
#define MCR	0x24
#define MSR	0x28
#define SR	0x2c
#define  RXFULL	0x04
#define BDIV	0x34
#define RXBS	0x48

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

/* The addresses and interrupts are those of the devices' own device trees. The
 * clock is what the model of the clock controller gives at reset: a 33.33 MHz
 * crystal * 26 / 63. */
#define ZYNQ_CLOCK	13756613
#define ZYNQ_UART(n, address, spi)								\
	static const struct qt_device zynq_uart##n = {						\
		.name = "uart" #n, .compatible = { "xlnx,xuartps", "cdns,uart-r1p8" },		\
		.regs = { { .base = (address), .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(spi) }, \
		.attrs = { QT_U32("plat_clock_frequency", ZYNQ_CLOCK) } }
ZYNQ_UART(0, 0xe0000000, 27);
ZYNQ_UART(1, 0xe0001000, 50);

/* The model leaves the clock input open and uses 50 MHz. */
#define ZCU102_CLOCK	50000000
#define ZCU102_UART(n, address, spi)								\
	static const struct qt_device zcu102_uart##n = {					\
		.name = "uart" #n, .compatible = { "xlnx,zynqmp-uart", "cdns,uart-r1p12" },	\
		.regs = { { .base = (address), .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(spi) }, \
		.attrs = { QT_U32("plat_clock_frequency", ZCU102_CLOCK) } }
ZCU102_UART(0, 0xff000000, 21);
ZCU102_UART(1, 0xff010000, 22);

/* The inputs of the interrupt controllers are shared interrupts (SPI). */
#define ZYNQ(target)										\
	{ .name = "xilinx-zynq-a9", .qemu = (target), .machine = "xilinx-zynq-a9",		\
	  .intercept = { .path = "/machine/unattached/device[3]" } }
static const struct qt_board zynq = ZYNQ("arm"), zynq_aarch64 = ZYNQ("aarch64");
static const struct qt_board zcu102 = {
	.name = "xlnx-zcu102", .qemu = "aarch64", .machine = "xlnx-zcu102", .args = QT_LIST("-audio", "none"),
	.intercept = { .path = "/machine/soc/gic" },
};

/* ---- helpers ----------------------------------------------------------------- */

static uint32_t reg(unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[0]->regs[0].base + offset, 4, QT_LITTLE);
}

static bool r1p12(void) { return qt_case->board == &zcu102; }
static unsigned clock_hz(void) { return qt_case->devices[0]->attrs[0].value; }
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

/* ---- checks ------------------------------------------------------------------ */

/*
 * The registers must give the rate. As a second opinion the model works out
 * the length of a character from them, and interrupts for a lone character
 * after four of these. Its characters always have two stop bits.
 */
static void lines(void)
{
	static const struct { struct mk_serial_line line; unsigned mode, bits; } good[] = {
		{ { 9600, 8, NONE, STOP_1, 0, 0, 0 }, 0x20, 11 }, { { 57600, 7, EVEN, STOP_1, 0, 0, 0 }, 0x04, 11 },
		{ { 230400, 6, ODD, STOP_1, 0, 0, 0 }, 0x0e, 10 }, { { 19200, 8, MARK, STOP_1, 0, 0, 0 }, 0x18, 0 },
		{ { 38400, 8, SPACE, STOP_1, 0, 0, 0 }, 0x10, 0 }, { { 1000000, 8, EVEN, STOP_1, 0, 0, 0 }, 0x00, 0 },
		{ { 4800, 8, ODD, STOP_2, 0, 0, 0 }, 0x88, 12 }, { { 115200, 8, NONE, STOP_1, 0, 0, 0 }, 0x20, 11 },
	};
	static const struct mk_serial_line bad[] = {
		{ 0, 8, NONE, STOP_1, 0, 0, 0 }, { 50000000, 8, NONE, STOP_1, 0, 0, 0 },
		{ 9600, 9, NONE, STOP_1, 0, 0, 0 }, { 9600, 5, NONE, STOP_1, 0, 0, 0 },
		{ 9600, 8, 5, STOP_1, 0, 0, 0 }, { 9600, 8, NONE, UDI_X_SERIAL_STOP_1_5, 0, 0, 0 },
		{ 9600, 8, NONE, STOP_1, 0x10, 0, 0 }, { 9600, 8, NONE, STOP_1, XON_XOFF, 100, 200 },
	};
	static const struct mk_serial_line slowest = { 1, 8, NONE, STOP_1, 0, 0, 0 };
	unsigned i, refused = 0;
	uint8_t byte;

	for (i = 0; i < sizeof good / sizeof *good; i++) {
		double want = (double)good[i].line.baud, rate;
		udi_status_t status = set_line(&good[i].line);

		rate = (double)clock_hz() / reg(BRGR) / (reg(BDIV) + 1);
		qt_check(status == UDI_OK && rate > want * 0.98 && rate < want * 1.02 && reg(MR) == good[i].mode &&
			 mk_serial_reply(0)->baud == (unsigned long)(rate + 0.5),
			 "%.0f baud: divisors %u * %u give %.0f, mode 0x%x", want, reg(BRGR), reg(BDIV) + 1, rate,
			 reg(MR));
		if (good[i].bits) {
			double us = 4e6 * good[i].bits / want;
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
	/* r1p12's faster clock needs the prescaler of 8 for this one. */
	if (r1p12()) {
		qt_check(set_line(&slowest) == UDI_OK && reg(MR) == 0x21 &&
			 reg(BRGR) * (reg(BDIV) + 1) == clock_hz() / 8, "1 baud with the clock / 8");
		set_line(&good[i - 1].line);
	}
	for (i = 0; i < sizeof bad / sizeof *bad; i++)
		refused += set_line(&bad[i]) != UDI_OK;
	qt_check(refused == i && clock_hz() / reg(BRGR) / (reg(BDIV) + 1) / 1000 == 115 && reg(MR) == 0x20,
		 "%u impossible settings are refused and change nothing", refused);
}

static void data(void)
{
	static const size_t sizes[] = { 1, 15, 16, 17, 64, 65, 1024, 4096 };
	uint8_t want[4096], got[4096];
	struct mk_serial_counters before = counters(), after;
	size_t i, n, k, total = 0;
	uint64_t start, spent_in = 0, spent_out = 0;
	unsigned long interrupts = qt_interrupts(NULL);

	for (i = 0; i < sizeof sizes / sizeof *sizes; i++) {
		size_t size = sizes[i];

		total += size;
		qt_pattern(want, size, (uint32_t)i);
		start = qt_now();
		put(want, size);
		n = qt_receive(line(), got, size, 1000);
		spent_out += qt_now() - start;
		if (qt_fault("changed-output"))
			got[size / 2] ^= 4;
		qt_check(n == size && !memcmp(got, want, size), "%zu bytes out", size);

		qt_pattern(want, size, 100 + (uint32_t)i);
		if (qt_fault("changed-input"))
			want[size / 2] ^= 4;
		start = qt_now();
		for (k = n = 0; k < size && n == k; ) {
			size_t part = size - k < 512 ? size - k : 512;

			qt_send(line(), want + k, part);
			k += part;
			QT_WAIT((n += mk_serial_read(got + n, size - n)) == k, 1000);
		}
		spent_in += qt_now() - start;
		if (qt_fault("changed-input"))
			want[size / 2] ^= 4;
		qt_check(n == size && !memcmp(got, want, size), "%zu bytes in", size);
	}
	after = counters();
	qt_check(after.tx - before.tx == total && after.rx - before.rx == total && after.errors == before.errors,
		 "the driver counted %lu bytes out, %lu in and no error", after.tx - before.tx, after.rx - before.rx);
	/* The driver also polls every 20 ms. Neither direction may rely on that. */
	interrupts = qt_interrupts(NULL) - interrupts;
	qt_check(interrupts >= total / 64, "%lu interrupts", interrupts);
	qt_check(spent_in < 20000000 && spent_out < 20000000, "input took %u us and output %u us",
		 (unsigned)(spent_in / 1000), (unsigned)(spent_out / 1000));
}

/* A batch that finds the FIFO full goes with the next transmit interrupt, not
 * with the driver's 20 ms poll. A service reads the status five times. */
static void full(void)
{
	uint8_t bytes[8], got[8];
	unsigned i, n = 0;
	uint64_t start = qt_now();

	for (i = 0; i < 8; i++) {
		bytes[i] = (uint8_t)('a' + i);
		qt_inject(qt_case->devices[0]->name, 0, SR, 0x12, 5);
		put(bytes + i, 1);
		n += QT_WAIT(qt_receive(line(), got + i, 1, 100) == 1, 100) && !qt_injections_left();
	}
	qt_check(n == 8 && !memcmp(got, bytes, 8) && qt_now() - start < 20000000,
		 "%u bytes that found the FIFO full took %u us", n, (unsigned)((qt_now() - start) / 1000));
}

/*
 * The model never reports a framing or parity error, so these are put into
 * the status registers. With interrupts held back the driver's 20 ms poll
 * reads the status once for the character.
 */
static void errors(void)
{
	static const struct { char byte; uint32_t isr, rxbs; unsigned flag; const char *name; } kinds[] = {
		{ 'f', FRAME, 2, UDI_X_SERIAL_RX_FRAMING, "framing error" },
		{ 'p', PARE, 1, UDI_X_SERIAL_RX_PARITY, "parity error" },
		{ 0, FRAME, 6, UDI_X_SERIAL_RX_BREAK, "break" },
	};
	const char *device = qt_case->devices[0]->name;
	const unsigned imprecise = r1p12() ? 0 : UDI_X_SERIAL_RX_ERR_IMPRECISE;
	unsigned i, seen = 0, full;
	uint8_t bytes[80], got[80];
	uint64_t start, held;
	bool done;
	enum mk_serial_status status;

	qt_check(!(mk_serial_rx_flags() & ~(unsigned)UDI_X_SERIAL_RX_MODEM), "no receive error so far");
	qt_hold_interrupts(true);
	for (i = 0; i < 3; i++) {
		/* r1p12 looks at the character's status only after an error, which
		 * may be latched before the character can be read. */
		qt_inject(device, 0, ISR, kinds[i].isr, 1);
		if (r1p12()) {
			qt_check(QT_WAIT(!qt_injections_left(), 50), "the error is latched first");
			qt_inject(device, 0, RXBS, kinds[i].rxbs, 1);
		}
		qt_send(line(), &kinds[i].byte, 1);
		seen |= kinds[i].flag | imprecise;
		qt_check(take(got, 1, 1000) == 1 && got[0] == (uint8_t)kinds[i].byte && !qt_injections_left() &&
			 (mk_serial_rx_flags() & ~(unsigned)UDI_X_SERIAL_RX_MODEM) == seen, "a %s is reported",
			 kinds[i].name);
	}
	qt_check(counters().errors == 3 && counters().breaks == 1, "they are counted");

	/* An overrun is real: a break needs room in a full FIFO. */
	qt_pattern(bytes, sizeof bytes, 7);
	for (full = 0; full < 64 && !(reg(SR) & RXFULL); full++)
		qt_send(line(), bytes + full, 1);
	qt_qmp("{\"execute\":\"chardev-send-break\",\"arguments\":{\"id\":\"line\"}}");
	qt_check(reg(ISR) & 0x20, "a break after %u characters overruns the FIFO", full);
	qt_hold_interrupts(false);
	qt_check(take(got, full, 1000) == full && !memcmp(got, bytes, full), "the characters before it are intact");
	qt_send(line(), "n", 1);
	qt_check(take(got, 1, 1000) == 1 && got[0] == 'n' && (mk_serial_rx_flags() & UDI_X_SERIAL_RX_OVERRUN) &&
		 counters().errors == 4, "the overrun is counted and reported with the next");

	start = qt_now();
	qt_check(!mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, 100) &&
		 QT_WAIT((reg(CR) & (STTBRK | STPBRK)) == STTBRK, 50), "a break begins");
	done = QT_WAIT(mk_serial_ctrl_done(0, &status), 1000);
	held = (qt_now() - start) / 1000;
	qt_check(done && status == MK_SERIAL_OK && (reg(CR) & (STTBRK | STPBRK)) == STPBRK && held >= 100000 &&
		 held < 125000, "it ends after %u us", (unsigned)held);

	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, 100);
	qt_check(QT_WAIT(reg(CR) & STTBRK, 50) && !mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_SEND_XCHAR, 'x') &&
		 answer(1, 10) == UDI_OK, "a priority character during a break");
	qt_run(50000);
	qt_check((reg(CR) & (STTBRK | STPBRK)) == STTBRK && !qt_available(line()), "waits for its end");
	qt_check(answer(0, 1000) == UDI_OK && qt_receive(line(), got, 1, 100) == 1 && got[0] == 'x', "and is sent then");
}

/* Modem lines are plain registers in the model. */
static void modem(void)
{
	const struct qt_device *d = qt_case->devices[0];

	qt_check(reg(MCR) == 3, "DTR and RTS are on");
	qt_check(control(UDI_X_SERIAL_CTRL_SET_MODEM, UDI_X_SERIAL_RTS) == UDI_OK && QT_WAIT(reg(MCR) == 2, 10),
		 "DTR goes off");
	control(UDI_X_SERIAL_CTRL_SET_MODEM, UDI_X_SERIAL_RTS | UDI_X_SERIAL_DTR);
	qt_write(d->regs[0].base + MSR, 4, QT_LITTLE, 0x90);
	qt_run(45000);
	qt_check(control(UDI_X_SERIAL_CTRL_GET_MODEM, 0) == UDI_OK && mk_serial_reply(0)->modem == 0x93 &&
		 (mk_serial_rx_flags() & UDI_X_SERIAL_RX_MODEM), "CTS and DCD are seen");
	qt_write(d->regs[0].base + MSR, 4, QT_LITTLE, 0);
}

static void flow(void)
{
	static const struct mk_serial_line rts = { 115200, 8, NONE, STOP_1, RTS_CTS, 0, 0 },
		xon = { 115200, 8, NONE, STOP_1, XON_XOFF, 0, 0 }, plain = { 115200, 8, NONE, STOP_1, 0, 0, 0 };
	static uint8_t want[16384], got[16384];
	const struct mk_serial_tx *tx = mk_serial_tx();
	size_t i, sent;
	uint8_t c = 0;
	unsigned aborted = tx->aborted;

	/* Nobody reads: the client's and the driver's buffers and the FIFO fill. */
	for (i = 0; i < sizeof want; i++)
		want[i] = (uint8_t)(0x20 + i % 95 + i / 95 % 32);
	qt_check(set_line(&rts) == UDI_OK && reg(MCR) == 0x23, "the controller does RTS and CTS");
	qt_send(line(), want, sizeof want);
	qt_run(200000);
	qt_check((reg(SR) & RXFULL) && control(UDI_X_SERIAL_CTRL_GET_MODEM, 0) == UDI_OK &&
		 !(mk_serial_reply(0)->modem & UDI_X_SERIAL_RTS), "the driver stops reading");
	qt_check(take(got, sizeof got, 2000) == sizeof got && !memcmp(got, want, sizeof got) &&
		 !counters().sw_overruns, "it reads on and loses none of %zu bytes", sizeof got);
	qt_check(control(UDI_X_SERIAL_CTRL_GET_MODEM, 0) == UDI_OK &&
		 (mk_serial_reply(0)->modem & UDI_X_SERIAL_RTS), "RTS is on again");

	qt_check(set_line(&xon) == UDI_OK && reg(MCR) == 3, "XON and XOFF");
	for (sent = 0; sent < sizeof want && !qt_available(line()); sent += 64) {
		qt_send(line(), want + sent, 64);
		qt_run(1000);
	}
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
	qt_check(QT_WAIT(reg(CR) & STTBRK, 50), "another break begins");
	mk_serial_unbind();
	qt_check(answer(0, 50) == UDI_STAT_TERMINATED && (reg(CR) & (STTBRK | STPBRK)) == STPBRK,
		 "unbinding the client ends it");
	qt_check(QT_WAIT(reg(CR) & RXDIS, 1000) && !reg(IMR) && !reg(MCR),
		 "without a client the receiver, modem lines and interrupts are off");
	qt_run(50000);
	qt_send(line(), "lost", 4);
	qt_check(!mk_serial_bind() && QT_WAIT(mk_serial_ready(), 1000) && QT_WAIT(reg(CR) & RXEN, 100),
		 "the client binds again");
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
	unsigned waiting, before = tx->terminated;
	unsigned long interrupts;

	qt_inject(qt_case->devices[0]->name, 0, SR, 0x12, ~0u);
	mk_serial_write(bytes, sizeof bytes);
	qt_run(100000);
	waiting = tx->waiting;
	qt_check(waiting == 16, "%u requests wait for the transmitter", waiting);
	interrupts = qt_interrupts(NULL);
	qt_run(1000000);
	interrupts = qt_interrupts(NULL) - interrupts;
	qt_check(interrupts <= 500, "it interrupts %lu times in a second", interrupts);
	qt_check(control(UDI_X_SERIAL_CTRL_DRAIN, 50) == UDI_STAT_TIMEOUT, "DRAIN times out");
	qt_unbind("cdnsuart");
	qt_check(!tx->waiting && tx->terminated == before + waiting && !tx->failed, "unbinding returned %u requests",
		 tx->terminated - before);
	qt_check(!reg(IMR), "its interrupts are masked");
}

static void run(void)
{
	const struct mk_serial_info *info = mk_serial_info();

	if (!qt_check(qt_bound("cdnsuart") == 1 && mk_serial_ready(), "the driver and its client are bound"))
		return;
	qt_check(info->kind == UDI_X_SERIAL_KIND_UART && info->fifo == 64 && info->max_baud == clock_hz() / 5 &&
		 !(info->caps & UDI_X_SERIAL_CAP_ERR_PRECISE) == !r1p12(), "a UART with FIFOs of %u", info->fifo);
	lines();
	data();
	full();
	errors();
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
	qt_inject(qt_case->devices[0]->name, 0, SR, 0xffffffff, ~0u);
	mk_serial_write(bytes, sizeof bytes);
	qt_check(QT_WAIT(mk_serial_rx_flags() & UDI_X_SERIAL_RX_GONE, 100) && tx->failed == 4 && !tx->waiting,
		 "it is reported gone, with %u failed requests", tx->failed);
	qt_check(control(UDI_X_SERIAL_CTRL_DRAIN, 0) == UDI_STAT_NOT_RESPONDING, "later requests fail as well");
	qt_unbind("cdnsuart");
}

/* What the driver must refuse to bind to. */
static const struct qt_device no_uart = {	/* the SD controller next door */
	.name = "none", .compatible = { "cdns,uart-r1p8" },
	.regs = { { .base = 0xe0100000, .size = 0x100, .widths = 4 } }, .irqs = { QT_LINE(24) },
	.attrs = { QT_U32("plat_clock_frequency", 50000000) },
}, no_clock = {
	.name = "clockless", .compatible = { "cdns,uart-r1p8" },
	.regs = { { .base = 0xe0001000, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(50) },
}, small_window = {
	.name = "small", .compatible = { "cdns,uart-r1p8" },
	.regs = { { .base = 0xe0001000, .size = 0x40, .widths = 4 } }, .irqs = { QT_LINE(50) },
	.attrs = { QT_U32("plat_clock_frequency", 50000000) },
};

static void refuse(void)
{
	uint8_t byte = 0;

	qt_check(qt_bound("cdnsuart") == 1 && mk_serial_ready() && put("y", 1) &&
		 qt_receive(line(), &byte, 1, 100) == 1 && byte == 'y',
		 "of four devices only the one that is a UART, has a clock and all registers is bound");
}

#define SOCKET	"-chardev", "socket,id=line,fd={link:line}"
#define FIRST	QT_LIST(SOCKET, "-serial", "chardev:line")
#define SECOND	QT_LIST(SOCKET, "-serial", "null", "-serial", "chardev:line")

const struct qt_case qt_cases[] = {
	{ .name = "zynq-uart0", .board = &zynq, .devices = QT_DEVICES(&zynq_uart0), .links = { "line" },
	  .args = FIRST, .run = run },
	{ .name = "zynq-uart1", .board = &zynq_aarch64, .devices = QT_DEVICES(&zynq_uart1), .links = { "line" },
	  .args = SECOND, .run = run },
	{ .name = "zcu102-uart0", .board = &zcu102, .devices = QT_DEVICES(&zcu102_uart0), .links = { "line" },
	  .args = FIRST, .run = run },
	{ .name = "zcu102-uart1", .board = &zcu102, .devices = QT_DEVICES(&zcu102_uart1), .links = { "line" },
	  .args = SECOND, .run = run },
	{ .name = "gone", .board = &zynq, .devices = QT_DEVICES(&zynq_uart0), .run = gone },
	{ .name = "refuse", .board = &zynq, .devices = QT_DEVICES(&no_uart, &no_clock, &small_window, &zynq_uart0),
	  .links = { "line" }, .args = FIRST, .run = refuse },
	{0}
};
