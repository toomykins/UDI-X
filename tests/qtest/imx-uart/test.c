/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_imx_uart on five i.MX boards, with the test at the other end of the line. */
#include <string.h>
#define UDI_X_SERIAL_VERSION 0x091
#include <udi.h>
#include <udi_x_serial.h>
#include "qtest.h"
#include "mk_serial.h"

#define URXD	0x00
#define UCR1	0x80
#define UCR2	0x84
#define UCR3	0x88
#define UFCR	0x90
#define USR1	0x94
#define USR2	0x98
#define UBMR	0xa8
#define UBRC	0xac	/* where this model shows what was written to UBIR */
#define UTS	0xb4

#define UCR1_INTERRUPTS	0x2220
#define UCR1_SNDBRK	0x10
#define UCR2_IRTS	0x4000
#define UCR2_CTS	0x1000
#define UCR2_FORMAT	0x01e0
#define UCR2_RXEN	0x2
#define UCR3_DSR	0x400
#define USR1_IDLE	0x2040	/* RTS_B not asserted, nothing received */
#define USR2_IDLE	0x4008	/* all sent, nothing received */
#define USR2_RDR	0x1
#define UTS_TXFULL	0x10

#define NONE	UDI_X_SERIAL_PARITY_NONE
#define ODD	UDI_X_SERIAL_PARITY_ODD
#define EVEN	UDI_X_SERIAL_PARITY_EVEN
#define STOP_1	UDI_X_SERIAL_STOP_1
#define STOP_2	UDI_X_SERIAL_STOP_2
#define FOREVER	(~0u)

/* ---- boards ------------------------------------------------------------------ */

/* Addresses and interrupts are those of the device trees. The clocks are usual
 * values: these models have no baud rate. */
#define UART(id, irq, addr, len, hz, ...)					\
	static const struct qt_device id = {					\
		.name = #id, .compatible = { __VA_ARGS__ },			\
		.regs = { { .base = (addr), .size = (len), .widths = 4 } },	\
		.irqs = { QT_LINE(irq) }, .attrs = { QT_U32("plat_clock_frequency", hz) } }

#define BOARD(id, machine_, gic)						\
	static const struct qt_board id = {					\
		.name = machine_, .qemu = "arm", .machine = machine_,		\
		.intercept = { .path = "/machine/soc/" gic } }

BOARD(sabrelite, "sabrelite", "a9mpcore/gic");
UART(mx6_uart1, 26, 0x02020000, 0x4000, 80000000, "fsl,imx6q-uart", "fsl,imx21-uart");
UART(mx6_uart5, 30, 0x021f4000, 0x4000, 80000000, "fsl,imx6q-uart", "fsl,imx21-uart");
/* The host reads this description again at each scan. */
static struct qt_device fickle = {
	.name = "fickle", .compatible = { "fsl,imx6q-uart", "fsl,imx21-uart" },
	.regs = { { .base = 0x02020000, .size = 0x4000, .widths = 4 } },
	.irqs = { QT_LINE(26) }, .attrs = { QT_U32("plat_clock_frequency", 80000000) },
};
static const struct qt_device mx6_polled = {
	.name = "polled", .compatible = { "fsl,imx6q-uart", "fsl,imx21-uart" },
	.regs = { { .base = 0x02020000, .size = 0x4000, .widths = 4 } },
	.attrs = { QT_U32("plat_clock_frequency", 80000000) },
};
/* A line shared with another device, which asserts it when the test says so. */
static bool shared_line(void);
static const struct qt_device mx6_shared = {
	.name = "shared", .compatible = { "fsl,imx6q-uart", "fsl,imx21-uart" },
	.regs = { { .base = 0x02020000, .size = 0x4000, .widths = 4 } },
	.irqs = { QT_ASSERTED(shared_line) }, .attrs = { QT_U32("plat_clock_frequency", 80000000) },
};

BOARD(mcimx7d, "mcimx7d-sabre", "a7mpcore/gic");
UART(mx7_uart1, 26, 0x30860000, 0x10000, 24000000, "fsl,imx7d-uart", "fsl,imx6q-uart");
UART(mx7_uart7, 126, 0x30a90000, 0x10000, 24000000, "fsl,imx7d-uart", "fsl,imx6q-uart");

BOARD(mcimx6ul, "mcimx6ul-evk", "a7mpcore/gic");
UART(mx6ul_uart1, 26, 0x02020000, 0x4000, 80000000, "fsl,imx6ul-uart", "fsl,imx6q-uart");
UART(mx6ul_uart8, 40, 0x02024000, 0x4000, 80000000, "fsl,imx6ul-uart", "fsl,imx6q-uart");

BOARD(kzm, "kzm", "avic");
UART(mx31_uart1, 45, 0x43f90000, 0x4000, 66500000, "fsl,imx31-uart", "fsl,imx21-uart");
UART(mx31_uart2, 32, 0x43f94000, 0x4000, 66500000, "fsl,imx31-uart", "fsl,imx21-uart");

BOARD(imx25, "imx25-pdk", "avic");
UART(mx25_uart1, 45, 0x43f90000, 0x4000, 66500000, "fsl,imx25-uart", "fsl,imx21-uart");
UART(mx25_uart5, 40, 0x5002c000, 0x4000, 66500000, "fsl,imx25-uart", "fsl,imx21-uart");

/* ---- helpers ------------------------------------------------------------------- */

static uint32_t reg(unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[0]->regs[0].base + offset, 4, QT_LITTLE);
}

/* The next count reads of a register by the driver. */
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

static udi_status_t set_line(const struct mk_serial_line *line)
{
	return mk_serial_set_line(0, line) ? UDI_STAT_BUSY : answer(0, 1000);
}

static udi_status_t set_flow(unsigned flow, unsigned high, unsigned low)
{
	const struct mk_serial_line line = { 115200, 8, NONE, STOP_1, flow, high, low };

	return set_line(&line);
}

static struct mk_serial_counters counters(void)
{
	struct mk_serial_counters c;

	if (mk_serial_get_counters() || !QT_WAIT(mk_serial_counters_done(&c), 1000))
		qt_fatal("no counters");
	return c;
}

static size_t take(uint8_t *to, size_t size, unsigned ms)
{
	size_t n = 0;

	QT_WAIT((n += mk_serial_read(to + n, size - n)) == size, ms);
	return n;
}

static bool sends(const char *text)
{
	return mk_serial_write(text, strlen(text)) == strlen(text);
}

/* Exactly this arrives at the far end. */
static bool arrives(const char *text)
{
	char got[64];
	size_t size = strlen(text), n = qt_receive(qt_case->links[0], got, size, 100);

	qt_run(1000);
	return n == size && !memcmp(got, text, size) && !qt_available(qt_case->links[0]);
}

/* ---- checks ---------------------------------------------------------------------- */

static bool bound(void)
{
	const struct mk_serial_info *info = mk_serial_info();
	unsigned long clock = qt_case->devices[0]->attrs[0].value;

	if (!qt_check(qt_bound("imxuart") >= 1 && mk_serial_ready(), "the driver and its client are bound"))
		return false;
	qt_check(info->kind == UDI_X_SERIAL_KIND_UART && info->fifo == 32 && info->max_baud == clock / 16,
		 "a UART with FIFOs of %u and up to %lu baud", info->fifo, info->max_baud);
	return true;
}

/* rate = clock / divider * (UBIR + 1) / (UBMR + 1) / 16 */
static double rate(void)
{
	static const unsigned dividers[] = { 6, 5, 4, 3, 2, 1, 7 };
	unsigned field = reg(UFCR) >> 7 & 7;

	return field > 6 ? 0 : (double)qt_case->devices[0]->attrs[0].value / dividers[field] / 16 *
		(reg(UBRC) + 1) / (reg(UBMR) + 1);
}

static void lines(void)
{
	unsigned long clock = qt_case->devices[0]->attrs[0].value;
	const struct { struct mk_serial_line line; unsigned format; } good[] = {
		{ { 9600, 7, EVEN, STOP_1, 0, 0, 0 }, 0x100 },
		{ { 57600, 8, ODD, STOP_1, 0, 0, 0 }, 0x1a0 },
		{ { clock / 16, 8, NONE, STOP_2, 0, 0, 0 }, 0x060 },
		{ { 1234567, 7, ODD, STOP_2, 0, 0, 0 }, 0x1c0 },
		{ { mk_serial_info()->min_baud, 8, NONE, STOP_1, 0, 0, 0 }, 0x020 },
		{ { 50, 8, EVEN, STOP_1, 0, 0, 0 }, 0x120 },
		{ { 115200, 8, NONE, STOP_1, 0, 0, 0 }, 0x020 },
	};
	const struct mk_serial_line bad[] = {
		{ 0, 8, NONE, STOP_1, 0, 0, 0 }, { clock / 16 + 1, 8, NONE, STOP_1, 0, 0, 0 },
		{ mk_serial_info()->min_baud / 2, 8, NONE, STOP_1, 0, 0, 0 },
		{ 9600, 6, NONE, STOP_1, 0, 0, 0 }, { 9600, 9, NONE, STOP_1, 0, 0, 0 },
		{ 9600, 8, UDI_X_SERIAL_PARITY_MARK, STOP_1, 0, 0, 0 },
		{ 9600, 8, NONE, UDI_X_SERIAL_STOP_1_5, 0, 0, 0 },
		{ 9600, 8, NONE, STOP_1, UDI_X_SERIAL_FLOW_DTR_DSR, 0, 0 },
	};
	unsigned i, refused = 0;
	double got = 0, wanted, told;

	for (i = 0; i < sizeof good / sizeof *good; i++) {
		udi_status_t status = set_line(&good[i].line);

		wanted = (double)good[i].line.baud;
		told = (double)mk_serial_reply(0)->baud;
		got = rate();
		qt_check(status == UDI_OK && (reg(UCR2) & UCR2_FORMAT) == good[i].format &&
			 got > wanted * 0.9999 && got < wanted * 1.0001 && told > got - 0.51 && told < got + 0.51,
			 "%.0f baud: UBIR %u, UBMR %u, UFCR 0x%x give %.3f, format 0x%x", wanted, reg(UBRC),
			 reg(UBMR), reg(UFCR), got, reg(UCR2) & UCR2_FORMAT);
	}
	for (i = 0; i < sizeof bad / sizeof *bad; i++)
		refused += set_line(&bad[i]) == UDI_STAT_INVALID_STATE;
	qt_check(refused == i && rate() == got && (reg(UCR2) & UCR2_FORMAT) == 0x20,
		 "%u of %u impossible settings are refused and change nothing", refused, i);
}

static void data(size_t largest)
{
	static const size_t sizes[] = { 1, 31, 32, 33, 64, 65, 1024, 4096 };
	const char *link = qt_case->links[0];
	uint8_t want[4096], got[4096];
	struct mk_serial_counters before = counters(), after;
	size_t i, n, k, total = 0;
	uint64_t start, spent = 0;
	unsigned long interrupts = qt_interrupts(qt_case->devices[0]->name);

	for (i = 0; i < sizeof sizes / sizeof *sizes && sizes[i] <= largest; i++) {
		size_t size = sizes[i];

		total += size;
		qt_pattern(want, size, (uint32_t)i);
		for (n = 0; QT_WAIT((n += mk_serial_write(want + n, size - n)) == size, 100) == 0 && n < size;)
			;
		n = qt_receive(link, got, size, 1000);
		if (qt_fault("changed-output"))
			got[size / 2] ^= 4;
		qt_check(n == size && !memcmp(got, want, size), "%zu bytes out", size);

		qt_pattern(want, size, 100 + (uint32_t)i);
		if (qt_fault("changed-input"))
			want[size / 2] ^= 4;
		start = qt_now();
		/* A socket has no baud rate, so do not outrun the driver's buffer. */
		for (k = n = 0; k < size && n == k; n += take(got + n, k - n, 2000)) {
			size_t part = size - k < 512 ? size - k : 512;

			qt_send(link, want + k, part);
			k += part;
		}
		spent += qt_now() - start;
		if (qt_fault("changed-input"))
			want[size / 2] ^= 4;
		qt_check(n == size && !memcmp(got, want, size), "%zu bytes in", size);
	}
	after = counters();
	qt_check(after.tx - before.tx == total && after.rx - before.rx == total && after.errors == before.errors,
		 "the driver counted %lu bytes out, %lu in and no error", after.tx - before.tx, after.rx - before.rx);
	interrupts = qt_interrupts(qt_case->devices[0]->name) - interrupts;
	/* The driver takes at most 64 characters at a time. It also polls every
	 * 20 ms. Neither direction may rely on that. */
	qt_check(interrupts >= total / 64, "%lu interrupts", interrupts);
	qt_check(spent < total * 1000000, "%zu bytes of input took %u us", total, (unsigned)(spent / 1000));
}

/* QEMU delivers a break. Receive errors that a socket cannot cause are put
 * into the registers. */
static void errors(void)
{
	static const struct { uint32_t bits; unsigned flag; const char *name; } kinds[] = {
		{ 0x5000, UDI_X_SERIAL_RX_FRAMING, "a framing error" },
		{ 0x4400, UDI_X_SERIAL_RX_PARITY, "a parity error" },
		/* The last FIFO entry is marked whether or not more was lost. */
		{ 0x6000, 0, "a full FIFO without loss" },
	};
	const unsigned others = ~(unsigned)UDI_X_SERIAL_RX_MODEM;
	unsigned i, seen = 0;
	uint8_t bytes[2] = { 1, 1 };

	qt_check(!(mk_serial_rx_flags() & others), "no receive error so far");
	for (i = 0; i < sizeof kinds / sizeof *kinds; i++) {
		inject(URXD, 0x8000 | kinds[i].bits | 'e', 1);
		qt_send(qt_case->links[0], "x", 1);
		seen |= kinds[i].flag;
		qt_check(take(bytes, 1, 1000) == 1 && bytes[0] == 'e' && !qt_injections_left() &&
			 (mk_serial_rx_flags() & others) == seen, "%s is reported as such", kinds[i].name);
	}
	qt_qmp("{\"execute\":\"chardev-send-break\",\"arguments\":{\"id\":\"line\"}}");
	seen |= UDI_X_SERIAL_RX_BREAK;
	qt_check(take(bytes, 1, 1000) == 1 && bytes[0] == 0 && (mk_serial_rx_flags() & others) == seen,
		 "a break from QEMU is reported");
	inject(USR2, USR2_IDLE | 2, 1);
	qt_check(QT_WAIT(!qt_injections_left(), 100) && (mk_serial_rx_flags() & others) == seen,
		 "an overrun is seen");
	qt_send(qt_case->links[0], "yz", 2);
	seen |= UDI_X_SERIAL_RX_OVERRUN;
	qt_check(take(bytes, 2, 1000) == 2 && !memcmp(bytes, "yz", 2) && (mk_serial_rx_flags() & others) == seen,
		 "and reported with the next byte");
	qt_check(counters().errors == 4 && counters().breaks == 1, "%lu errors are counted", counters().errors);
}

static void send_break(void)
{
	uint64_t start = qt_now(), held;
	enum mk_serial_status status;
	bool done;

	qt_check(!mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, 100) && QT_WAIT(reg(UCR1) & UCR1_SNDBRK, 50),
		 "a break begins");
	qt_check(sends("after") && qt_receive(qt_case->links[0], (char[1]){ 0 }, 1, 50) == 0,
		 "data waits for its end");
	/* A flow character has to wait as well, without keeping the driver busy. */
	qt_check(!mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_SEND_XCHAR, 'X') && answer(1, 10) == UDI_OK &&
		 (reg(UCR1) & UCR1_SNDBRK), "a priority character is taken meanwhile");
	done = QT_WAIT(mk_serial_ctrl_done(0, &status), 1000);
	held = (qt_now() - start) / 1000;
	qt_check(done && status == MK_SERIAL_OK && !(reg(UCR1) & UCR1_SNDBRK) && held >= 100000 && held < 125000,
		 "it ends after %u us", (unsigned)held);
	qt_check(arrives("Xafter"), "then both are sent, the priority character first");
}

/* The client takes back single requests: udi_channel_op_abort(). */
static void aborts(void)
{
	const struct mk_serial_tx *tx = mk_serial_tx();
	unsigned aborted = tx->aborted;
	enum mk_serial_status status;

	set_flow(UDI_X_SERIAL_FLOW_XON_XOFF, 0, 0);
	qt_send(qt_case->links[0], "\x13", 1);
	qt_run(25000);
	qt_check(sends("kept") && sends("taken back") && !mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0) &&
		 !mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_BREAK, 100) && (qt_run(25000), tx->waiting) == 2,
		 "two requests, a DRAIN and a BREAK wait");
	qt_check(!mk_serial_abort_write() && QT_WAIT(tx->aborted == aborted + 1, 10) && tx->waiting == 1,
		 "the second request is taken back");
	qt_check(!mk_serial_abort(1) && answer(1, 10) == UDI_STAT_ABORTED && !mk_serial_ctrl_done(0, &status),
		 "so is the BREAK");
	qt_check(!mk_serial_abort(0) && answer(0, 10) == UDI_STAT_ABORTED && tx->waiting == 1, "and the DRAIN");
	qt_send(qt_case->links[0], "\x11", 1);
	qt_check(arrives("kept") && !tx->waiting && tx->aborted == aborted + 1, "the first request is sent");
	qt_check(!mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, 10000) && QT_WAIT(reg(UCR1) & UCR1_SNDBRK, 50) &&
		 !mk_serial_abort(0) && answer(0, 10) == UDI_STAT_ABORTED && !(reg(UCR1) & UCR1_SNDBRK),
		 "a break of 10 s is cut short");
	qt_check(set_flow(UDI_X_SERIAL_FLOW_NONE, 0, 0) == UDI_OK && sends("next") && arrives("next"),
		 "and data flows again");
}

static void modem(void)
{
	qt_check(control(UDI_X_SERIAL_CTRL_SET_MODEM, 0) == UDI_OK && QT_WAIT(!(reg(UCR2) & UCR2_CTS), 10) &&
		 (reg(UCR3) & UCR3_DSR) && mk_serial_reply(0)->modem == UDI_X_SERIAL_CTS, "DTR and RTS off");
	qt_check(control(UDI_X_SERIAL_CTRL_SET_MODEM, UDI_X_SERIAL_DTR) == UDI_OK &&
		 QT_WAIT(!(reg(UCR3) & UCR3_DSR), 10) && !(reg(UCR2) & UCR2_CTS), "DTR on");
	qt_check(control(UDI_X_SERIAL_CTRL_SET_MODEM, UDI_X_SERIAL_DTR | UDI_X_SERIAL_RTS) == UDI_OK &&
		 QT_WAIT(reg(UCR2) & UCR2_CTS, 10) && !(reg(UCR3) & UCR3_DSR), "RTS on");
}

/* Fill the client and the driver. The client takes about 8192 bytes and keeps
 * the driver's 4 receive blocks of up to 64. So of CLIENT + n bytes, n to
 * n + 256 stay in the driver, which has room for 1024. */
#define CLIENT	(8192 + 4 * 64)
static uint8_t sent[CLIENT + 1024], back[sizeof sent];

/* The far end holds the transmitter with XOFF, and requests wait for it. */
static void stall(void)
{
	static const uint8_t bytes[1000];

	set_flow(UDI_X_SERIAL_FLOW_XON_XOFF, 0, 0);
	qt_send(qt_case->links[0], "\x13", 1);
	qt_run(25000);
	qt_check(mk_serial_write(bytes, sizeof bytes) == sizeof bytes && (qt_run(50000), mk_serial_tx()->waiting) == 16 &&
		 !qt_available(qt_case->links[0]), "16 requests wait for the transmitter");
}

static bool overfill(size_t size)
{
	size_t i;

	for (i = 0; i < size; i++)
		sent[i] = (uint8_t)('a' + (i ^ i >> 5) % 26);
	qt_send(qt_case->links[0], sent, size);
	return QT_WAIT(counters().rx == size, 20000);
}

static void flow(void)
{
	size_t n;

	/* The model asserts RTS_B always. Take it away. */
	qt_check(set_flow(UDI_X_SERIAL_FLOW_RTS_CTS, 700, 100) == UDI_OK && !(reg(UCR2) & UCR2_IRTS),
		 "with RTS/CTS the transmitter obeys the far end");
	inject(USR1, USR1_IDLE, FOREVER);
	qt_run(25000);
	qt_check(control(UDI_X_SERIAL_CTRL_GET_MODEM, 0) == UDI_OK && !(mk_serial_reply(0)->modem & UDI_X_SERIAL_CTS) &&
		 (mk_serial_rx_flags() & UDI_X_SERIAL_RX_MODEM), "it withdraws CTS");
	qt_check(sends("one") && !qt_receive(qt_case->links[0], (char[1]){ 0 }, 1, 100), "nothing is sent");
	inject(USR1, 0, 0);
	qt_check(arrives("one"), "until CTS is back");

	/* A character that comes in just before the unbind stays in the FIFO. The
	 * driver has just polled, and does so again in 20 ms. */
	qt_hold_interrupts(true);
	inject(UTS, 0, 1);
	QT_WAIT(!qt_injections_left(), 25);
	qt_send(qt_case->links[0], "o", 1);
	n = QT_WAIT(reg(USR2) & USR2_RDR, 5);
	qt_check(n && !mk_serial_unbind() && QT_WAIT(!mk_serial_ready() && !(reg(UCR2) & UCR2_RXEN), 5) &&
		 (reg(USR2) & USR2_RDR), "the client unbinds with a character in the FIFO");
	qt_hold_interrupts(false);
	qt_check(!mk_serial_bind() && QT_WAIT(mk_serial_ready(), 100) && take(back, 1, 50) == 0 &&
		 !(reg(USR2) & USR2_RDR), "the next one does not get it");
	qt_send(qt_case->links[0], "new", 3);
	qt_check(take(back, 3, 1000) == 3 && !memcmp(back, "new", 3), "but it gets what comes later");

	/* The counters restart with a new binding. */
	qt_check(!mk_serial_unbind() && QT_WAIT(!mk_serial_ready() && !(reg(UCR2) & (UCR2_RXEN | UCR2_CTS)), 100) &&
		 (reg(UCR3) & UCR3_DSR) && !(reg(UCR1) & UCR1_INTERRUPTS),
		 "the client unbinds: DTR, RTS, receiver and interrupts are off");
	qt_run(1000);
	qt_check(!mk_serial_bind() && QT_WAIT(mk_serial_ready(), 100), "and binds again");

	qt_check(set_flow(UDI_X_SERIAL_FLOW_RTS_CTS, 700, 100) == UDI_OK && overfill(CLIENT) &&
		 (reg(UCR2) & UCR2_CTS), "RTS stays on with %u of 700 bytes in the driver at most", CLIENT - 8192);
	qt_send(qt_case->links[0], sent, 700);
	qt_check(QT_WAIT(!(reg(UCR2) & UCR2_CTS), 1000), "and goes off with 700 more");
	n = take(back, CLIENT + 700, 1000);
	qt_check(n == CLIENT + 700 && !memcmp(back, sent, CLIENT) && !memcmp(back + CLIENT, sent, 700) &&
		 QT_WAIT(reg(UCR2) & UCR2_CTS, 10), "all %zu bytes are there and RTS is on again", n);

	qt_check(!mk_serial_unbind() && QT_WAIT(!mk_serial_ready(), 100) && (qt_run(1000), !mk_serial_bind()) &&
		 QT_WAIT(mk_serial_ready(), 100) && set_flow(UDI_X_SERIAL_FLOW_XON_XOFF, 0, 0) == UDI_OK &&
		 (reg(UCR2) & UCR2_IRTS), "XON/XOFF");
	qt_check(overfill(CLIENT + 768) && arrives("\x13"), "the driver sends XOFF");
	n = take(back, CLIENT + 768, 1000);
	qt_check(n == CLIENT + 768 && !memcmp(back, sent, n) && arrives("\x11"), "and XON after %zu bytes", n);

	qt_send(qt_case->links[0], "\x13", 1);
	qt_run(5000);
	qt_check(sends("two") && !qt_receive(qt_case->links[0], (char[1]){ 0 }, 1, 100), "XOFF from the far end holds");
	qt_check(control(UDI_X_SERIAL_CTRL_SEND_XCHAR, '!') == UDI_OK && arrives("!"),
		 "a priority character is sent all the same");
	qt_send(qt_case->links[0], qt_fault("no-xon") ? "o" : "\x11", 1);
	qt_check(arrives("two") && take(back, 1, 10) == 0, "XON releases the rest, and neither is delivered");
	qt_check(set_flow(UDI_X_SERIAL_FLOW_NONE, 0, 0) == UDI_OK, "no flow control");
}

static void flush(void)
{
	const struct mk_serial_tx *tx = mk_serial_tx();
	unsigned aborted = tx->aborted, ucr1, ucr2, ucr3, ufcr, ubmr, ubir;
	enum mk_serial_status status;
	size_t n;

	/* The model's FIFO is never full. Say so three times. */
	inject(UTS, UTS_TXFULL, 3);
	qt_check(sends("zero") && arrives("zero") && !qt_injections_left(), "data waits while the FIFO is full");
	stall();
	ucr2 = reg(UCR2);
	ucr3 = reg(UCR3);
	ufcr = reg(UFCR);
	ubmr = reg(UBMR);
	ubir = reg(UBRC);
	qt_check(!mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0) && (qt_run(50000), tx->waiting) == 16 &&
		 !mk_serial_ctrl_done(0, &status), "and so does a DRAIN");
	qt_send(qt_case->links[0], "0123456789", 10);
	qt_check(!mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_TX) && answer(1, 10) == UDI_OK &&
		 answer(0, 10) == UDI_STAT_ABORTED && !tx->waiting && tx->aborted == aborted + 16,
		 "FLUSH returns all of them");
	n = take(back, 10, 1000);
	qt_check(n == 10 && !memcmp(back, "0123456789", 10), "and leaves the %zu bytes of input alone", n);
	ucr1 = reg(UCR1);
	qt_check(ucr2 == reg(UCR2) && ucr3 == reg(UCR3) && ufcr == reg(UFCR) && ubmr == reg(UBMR) &&
		 ubir == reg(UBRC) && (ucr1 & 0x221) == 0x221, "the line is as before");
	qt_send(qt_case->links[0], "\x11", 1);
	/* A reset is needed only for characters in the FIFO, which the model never
	 * has. Say so for one service, and see that a wrong rate is gone too. */
	qt_write(qt_case->devices[0]->regs[0].base + UBMR, 4, QT_LITTLE, 1);
	qt_run(25000);
	qt_check(reg(UBMR) == 1, "no reset so far");
	inject(USR2, 0, 3);
	qt_check(control(UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_TX) == UDI_OK && QT_WAIT(reg(UBMR) == ubmr, 100) &&
		 !qt_injections_left(), "characters in the FIFO are flushed with a reset");
	qt_check(ucr2 == reg(UCR2) && ucr3 == reg(UCR3) && ufcr == reg(UFCR) && ubir == reg(UBRC) &&
		 (reg(UCR1) & 0x221) == 0x221, "which restores the line");
	qt_check(sends("three") && arrives("three"), "the next data is sent");

	qt_check(!mk_serial_unbind() && QT_WAIT(!mk_serial_ready(), 100) && (qt_run(1000), !mk_serial_bind()) &&
		 QT_WAIT(mk_serial_ready(), 100) && overfill(CLIENT + 500), "at least 500 bytes of input wait in the driver");
	qt_check(control(UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_RX) == UDI_OK, "FLUSH discards them");
	n = take(back, CLIENT + 500, 100);
	qt_check(n >= 8192 - 64 && n <= CLIENT && !memcmp(back, sent, n), "the %zu that the client has are intact", n);
	qt_send(qt_case->links[0], "four", 4);
	qt_check(take(back, 4, 1000) == 4 && !memcmp(back, "four", 4), "and so is the next input");
}

static void unbind(void)
{
	const struct mk_serial_tx *tx = mk_serial_tx();
	unsigned waiting, before = tx->terminated;

	qt_check(control(UDI_X_SERIAL_CTRL_DRAIN, 1000) == UDI_OK, "DRAIN has nothing to wait for");
	stall();
	waiting = tx->waiting;
	qt_check(control(UDI_X_SERIAL_CTRL_DRAIN, 50) == UDI_STAT_TIMEOUT, "DRAIN times out");
	mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_DRAIN, 0);
	qt_run(1000);
	qt_unbind("imxuart");
	qt_check(!tx->waiting && tx->terminated == before + waiting && !tx->failed, "unbinding returned %u requests",
		 tx->terminated - before);
	qt_check(answer(1, 10) == UDI_STAT_TERMINATED, "and the DRAIN");
	qt_check(!(reg(UCR1) & UCR1_INTERRUPTS) && !(reg(UCR2) & (UCR2_RXEN | 8)), "its interrupts are off");
}

static void full(void)
{
	if (!bound())
		return;
	lines();
	data(4096);
	errors();
	send_break();
	aborts();
	modem();
	flow();
	flush();
	unbind();
}

static void port(void)
{
	if (!bound())
		return;
	data(1024);
	unbind();
}

static unsigned foreign;	/* times that the other device interrupts */

static bool shared_line(void)
{
	if (foreign) {
		foreign--;
		return true;
	}
	/* USR1's TRDY and RRDY have the places of their enables in UCR1. */
	return reg(USR1) & reg(UCR1) & 0x2200;
}

static void shared(void)
{
	unsigned refused;

	if (!bound())
		return;
	foreign = 5;
	qt_run(1000);
	refused = (unsigned)qt_unclaimed();
	qt_check(!foreign && refused == 5, "%u interrupts of another device are refused", refused);
	data(1024);
	unbind();
}

/* Without an interrupt the driver polls every 20 ms. */
static void polled(void)
{
	uint8_t want[100], got[100];

	if (!bound())
		return;
	qt_pattern(want, sizeof want, 9);
	qt_check(mk_serial_write(want, sizeof want) == sizeof want &&
		 qt_receive(qt_case->links[0], got, sizeof got, 1000) == sizeof got && !memcmp(got, want, sizeof got),
		 "100 bytes out");
	qt_send(qt_case->links[0], want, sizeof want);
	qt_check(take(got, sizeof got, 5000) == sizeof got && !memcmp(got, want, sizeof got), "100 bytes in");
	qt_check(!qt_interrupts(NULL), "no interrupts");
}

static bool absent(void)
{
	qt_rescan();
	qt_run(100000);
	return !qt_bound("imxuart") && !mk_serial_ready();
}

/* The device disappears. Later it is not there, not a UART, or described so
 * that the driver cannot work with it. */
static void gone(void)
{
	static const struct { unsigned offset; uint32_t value; const char *what; } wrong[] = {
		{ USR2, 0xffffffff, "nothing on the bus" },
		{ UCR2, 0, "a reset that never ends" },
		{ USR2, 0x4000, "a transmitter that is busy after the reset" },
		{ UFCR, 0x801, "no FIFO control register" },
		{ UBMR, 0, "no divisor register" },
	};
	const struct mk_serial_tx *tx = mk_serial_tx();
	unsigned i;

	if (!bound())
		return;
	stall();
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	qt_run(1000);
	inject(USR2, qt_fault("still-there") ? USR2_IDLE : ~0u, 1);
	qt_run(50000);
	qt_check(!tx->waiting && tx->failed == 16 && answer(0, 10) == UDI_STAT_NOT_RESPONDING &&
		 (mk_serial_rx_flags() & UDI_X_SERIAL_RX_GONE), "a lost device ends %u requests and a DRAIN", tx->failed);
	qt_check(sends("x") && (qt_run(1000), tx->failed) == 17 &&
		 control(UDI_X_SERIAL_CTRL_FLUSH, 3) == UDI_STAT_NOT_RESPONDING &&
		 control(UDI_X_SERIAL_CTRL_SET_MODEM, 0) == UDI_STAT_NOT_RESPONDING, "later requests fail");
	for (i = 0; i < sizeof wrong / sizeof *wrong; i++) {
		inject(wrong[i].offset, wrong[i].value, FOREVER);
		qt_check(absent(), "not bound: %s", wrong[i].what);
	}
	inject(USR2, 0, 0);
	fickle.regs[0].base = 0x00900000;
	qt_check(absent(), "not bound: memory");
	fickle.regs[0].base = 0x02020000;
	fickle.regs[0].size = 0xb4;
	qt_check(absent(), "not bound: a window without the last register");
	fickle.regs[0].size = 0x4000;
	fickle.attrs[0].value = 0;
	qt_check(absent(), "not bound: no clock");
	fickle.attrs[0].value = 80000000;
	fickle.compatible[0] = "fsl,imx1-uart";
	qt_check(absent(), "not bound: an i.MX1");
	fickle.compatible[0] = "fsl,imx6q-uart";
	/* A clock too slow for the 9600 baud after bind */
	fickle.attrs[0].value = 100000;
	qt_rescan();
	qt_check(QT_WAIT(mk_serial_ready(), 100) && mk_serial_info()->max_baud == 6250 && rate() == 6250,
		 "with a slow clock the line starts at the fastest rate");
	fickle.attrs[0].value = 80000000;
	qt_rescan();
	qt_check(QT_WAIT(mk_serial_ready(), 100) && sends("back") && arrives("back"), "it binds again and sends");
}

/* ---- cases --------------------------------------------------------------------------- */

#define LINE	"-chardev", "socket,id=line,fd={link:line}"
#define ON	"-serial", "chardev:line"
#define SKIP	"-serial", "null"
#define SKIP4	SKIP, SKIP, SKIP, SKIP

#define CASE(name_, board_, run_, devices_, ...)				\
	{ .name = name_, .board = &board_, .run = run_, .devices = devices_,	\
	  .links = { "line" }, .args = QT_LIST(LINE, __VA_ARGS__) }

const struct qt_case qt_cases[] = {
	CASE("sabrelite", sabrelite, full, QT_DEVICES(&mx6_uart1), ON),
	CASE("sabrelite-uart5", sabrelite, port, QT_DEVICES(&mx6_uart5), SKIP4, ON),
	CASE("mcimx7d", mcimx7d, full, QT_DEVICES(&mx7_uart1), ON),
	CASE("mcimx7d-uart7", mcimx7d, port, QT_DEVICES(&mx7_uart7), SKIP4, SKIP, SKIP, ON),
	CASE("mcimx6ul", mcimx6ul, full, QT_DEVICES(&mx6ul_uart1), ON),
	CASE("mcimx6ul-uart8", mcimx6ul, port, QT_DEVICES(&mx6ul_uart8), SKIP4, SKIP, SKIP, SKIP, ON),
	CASE("kzm", kzm, full, QT_DEVICES(&mx31_uart1), ON),
	CASE("kzm-uart2", kzm, port, QT_DEVICES(&mx31_uart2), SKIP, ON),
	CASE("imx25", imx25, full, QT_DEVICES(&mx25_uart1), ON),
	CASE("imx25-uart5", imx25, port, QT_DEVICES(&mx25_uart5), SKIP4, ON),
	CASE("shared", sabrelite, shared, QT_DEVICES(&mx6_shared), ON),
	CASE("polled", sabrelite, polled, QT_DEVICES(&mx6_polled), ON),
	CASE("gone", sabrelite, gone, QT_DEVICES(&fickle), ON),
	{0}
};
