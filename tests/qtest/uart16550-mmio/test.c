/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_uart16550 on memory-mapped UARTs with every register stride, width and
 * byte order that QEMU's boards have. */
#include <string.h>
#define UDI_X_SERIAL_VERSION 0x091
#include <udi.h>
#include <udi_x_serial.h>
#include "boards/microchip-icicle-kit.h"
#include "qt_serial.h"
#include "qtest.h"

/* Registers, by number (PC16550D datasheet). */
enum { DLL = 0, IER, DLM = 1, LCR = 3, MCR, LSR };
#define DLAB	0x80

#define NONE	UDI_X_SERIAL_PARITY_NONE
#define ODD	UDI_X_SERIAL_PARITY_ODD
#define EVEN	UDI_X_SERIAL_PARITY_EVEN
#define STOP_1	UDI_X_SERIAL_STOP_1
#define STOP_2	UDI_X_SERIAL_STOP_2

#define UART(id, base_, size_, irq, type, shift, width, clock, ...) { \
	.name = id, .compatible = { type }, .regs = { { .base = base_, .size = size_, .widths = width } }, \
	.irqs = { irq }, .attrs = { QT_U32("plat_clock_frequency", clock), QT_U32("plat_reg_shift", shift), \
		QT_U32("plat_reg_io_width", width), ##__VA_ARGS__ } }

/* An attribute of the device, or 0 */
static uint32_t attr(const struct qt_device *d, const char *name)
{
	unsigned i;

	for (i = 0; d->attrs[i].name; i++)
		if (!strcmp(d->attrs[i].name, name))
			return d->attrs[i].value;
	return 0;
}

static enum qt_order order(const struct qt_device *d)
{
	return attr(d, "plat_big_endian") ? QT_BIG : QT_LITTLE;
}

static uint64_t at(const struct qt_device *d, unsigned n)
{
	return d->regs[0].base + ((uint64_t)n << attr(d, "plat_reg_shift"));
}

static unsigned reg(const struct qt_device *d, unsigned n)
{
	return (unsigned)qt_read(at(d, n), attr(d, "plat_reg_io_width"), order(d));
}

static void set_reg(const struct qt_device *d, unsigned n, unsigned value)
{
	qt_write(at(d, n), attr(d, "plat_reg_io_width"), order(d), value);
}

static unsigned divisor(const struct qt_device *d)
{
	unsigned lcr = reg(d, LCR), value;

	set_reg(d, LCR, lcr | DLAB);
	value = reg(d, DLL) | reg(d, DLM) << 8;
	set_reg(d, LCR, lcr);
	return value;
}

/* The next driver reads of the line status give this. */
static void line_status(const struct qt_device *d, uint32_t value, unsigned count)
{
	qt_inject(d->name, 0, LSR << attr(d, "plat_reg_shift"), value, count);
}

static udi_status_t answer(int port, unsigned ms)
{
	if (!QT_WAIT(qt_serial_reply(port, 0), ms))
		qt_fatal("a control request is not answered");
	return qt_serial_reply(port, 0)->status;
}

static struct mk_serial_counters counters(int port)
{
	if (qt_serial_ask_counters(port) || !QT_WAIT(qt_serial_counters(port), 1000))
		qt_fatal("no counters");
	return *qt_serial_counters(port);
}

static void lines(const struct qt_device *d, int port)
{
	static const struct { struct mk_serial_line line; unsigned lcr; } good[] = {
		{ { 9600, 8, NONE, STOP_1, 0, 0, 0 }, 0x03 }, { { 57600, 7, EVEN, STOP_1, 0, 0, 0 }, 0x1a },
		{ { 1200, 5, ODD, STOP_1, 0, 0, 0 }, 0x08 }, { { 19200, 8, ODD, STOP_2, 0, 0, 0 }, 0x0f },
		{ { 115200, 8, NONE, STOP_1, 0, 0, 0 }, 0x03 },
	};
	static const struct mk_serial_line bad[] = {
		{ 0, 8, NONE, STOP_1, 0, 0, 0 }, { 50000000, 8, NONE, STOP_1, 0, 0, 0 },
		{ 9600, 9, NONE, STOP_1, 0, 0, 0 }, { 9600, 8, 5, STOP_1, 0, 0, 0 },
	};
	uint32_t clock = attr(d, "plat_clock_frequency");
	unsigned i, want = 0, right = 0, refused = 0;

	for (i = 0; i < sizeof good / sizeof *good; i++) {
		want = (unsigned)((clock / 8 / good[i].line.baud + 1) / 2);
		right += !qt_serial_set_line(port, 0, &good[i].line) && answer(port, 1000) == UDI_OK &&
			divisor(d) == want && reg(d, LCR) == good[i].lcr;
	}
	qt_check(right == i, "%s: %u of %u line settings reach the registers", d->name, right, i);
	for (i = 0; i < sizeof bad / sizeof *bad; i++)
		refused += !qt_serial_set_line(port, 0, &bad[i]) && answer(port, 1000) != UDI_OK;
	qt_check(refused == i && divisor(d) == want && reg(d, LCR) == 3,
		 "%s: %u impossible ones are refused and change nothing", d->name, refused);
}

#define SIZE	6000u
/* All ports at once, each with its own data */
static void data(const int *port, unsigned ports)
{
	static uint8_t out[QT_MAX_LINKS][SIZE], in[QT_MAX_LINKS][SIZE], got[SIZE];
	struct mk_serial_counters before[QT_MAX_LINKS], after;
	unsigned long irqs[QT_MAX_LINKS];
	size_t sent[QT_MAX_LINKS] = { 0 }, taken[QT_MAX_LINKS] = { 0 }, k = 0;
	static uint8_t received[QT_MAX_LINKS][SIZE];
	unsigned i, busy;
	uint64_t start, spent;

	for (i = 0; i < ports; i++) {
		before[i] = counters(port[i]);
		irqs[i] = qt_interrupts(qt_case->devices[i]->name);
		qt_pattern(out[i], SIZE, 10 + i);
		qt_pattern(in[i], SIZE, 20 + i);
	}
	start = qt_now();
	/* A socket has no baud rate, so do not outrun the driver's buffer. */
	do {
		for (i = 0; i < ports && k < SIZE; i++) {
			if (qt_fault("changed-input") && k == 0)
				in[i][100] ^= 4;
			qt_send(qt_case->links[i], in[i] + k, 500);
			if (qt_fault("changed-input") && k == 0)
				in[i][100] ^= 4;
		}
		k += k < SIZE ? 500 : 0;
		QT_WAIT(({
			for (i = busy = 0; i < ports; i++) {
				sent[i] += qt_serial_write(port[i], out[i] + sent[i], SIZE - sent[i]);
				taken[i] += qt_serial_read(port[i], received[i] + taken[i], SIZE - taken[i]);
				busy += taken[i] < k;
			}
			!busy;
		}), 1000);
	} while (!busy && k < SIZE);
	spent = qt_now() - start;
	for (i = 0; i < ports; i++) {
		const struct qt_device *d = qt_case->devices[i];
		size_t n;

		QT_WAIT((sent[i] += qt_serial_write(port[i], out[i] + sent[i], SIZE - sent[i])) == SIZE, 2000);
		n = qt_receive(qt_case->links[i], got, SIZE, 2000);
		if (qt_fault("changed-output"))
			got[4321] ^= 1;
		qt_check(n == SIZE && !memcmp(got, out[i], SIZE), "%s: %zu bytes out", d->name, n);
		qt_check(taken[i] == SIZE && !memcmp(received[i], in[i], SIZE), "%s: %zu bytes in", d->name, taken[i]);
		QT_WAIT(!qt_serial_tx(port[i])->waiting, 1000);
		after = counters(port[i]);
		qt_check(after.tx - before[i].tx == SIZE && after.rx - before[i].rx == SIZE &&
			 after.errors == before[i].errors, "%s: the driver counted them, and no error", d->name);
		irqs[i] = qt_interrupts(d->name) - irqs[i];
		qt_check(irqs[i] >= SIZE / 16, "%s: %lu interrupts", d->name, irqs[i]);
	}
	/* The driver also polls. That would take longer. */
	qt_check(spent < 100000000, "the input took %u us", (unsigned)(spent / 1000));
}

/* Receive errors that a socket cannot cause are put into the line status. */
static void errors(const struct qt_device *d, int port, const char *link)
{
	static const struct { uint32_t bit; unsigned flag; } kinds[] = {
		{ 0x08, UDI_X_SERIAL_RX_FRAMING }, { 0x04, UDI_X_SERIAL_RX_PARITY },
		{ 0x10, UDI_X_SERIAL_RX_BREAK }, { 0x02, UDI_X_SERIAL_RX_OVERRUN },
	};
	struct mk_serial_counters before = counters(port), after;
	unsigned i, good = 0, flags;
	uint64_t start;
	uint8_t byte;

	flags = qt_serial_flags(port) & ~(unsigned)UDI_X_SERIAL_RX_MODEM;
	qt_check(!flags, "%s: no receive error so far", d->name);
	for (i = 0; i < 4; i++) {
		line_status(d, 0x61 | kinds[i].bit, 1);
		qt_send(link, "x", 1);
		good += QT_WAIT(qt_serial_read(port, &byte, 1), 1000) && !qt_injections_left() &&
			(qt_serial_flags(port) & ~(unsigned)UDI_X_SERIAL_RX_MODEM) == kinds[i].flag;
	}
	after = counters(port);
	qt_check(good == 4 && after.errors - before.errors == 4 && after.breaks - before.breaks == 1,
		 "%s: %u of 4 kinds of error are reported, %lu counted", d->name, good, after.errors - before.errors);
	start = qt_now();
	qt_check(!qt_serial_ctrl(port, 0, UDI_X_SERIAL_CTRL_BREAK, 100) && QT_WAIT(reg(d, LCR) & 0x40, 50) &&
		 answer(port, 1000) == UDI_OK && !(reg(d, LCR) & 0x40) && qt_now() - start >= 100000000 &&
		 qt_now() - start < 140000000, "%s: a break of 100 ms took %u us", d->name,
		 (unsigned)((qt_now() - start) / 1000));
}

/* What the PolarFire UART has besides a 16550: it must stay as it was. */
#define EXTRA_FROM	0x20u
#define EXTRA_TO	0x54u		/* QEMU has no more */
static uint32_t extra(uint32_t offset) { return offset * 0x01020408u ^ 0x5a5a1234u; }
static void set_extra(void)
{
	uint32_t i;

	for (i = EXTRA_FROM; i < EXTRA_TO; i += 4)
		qt_write(0x20000000 + i, 4, QT_LITTLE, extra(i));
}

static void run(void)
{
	int port[QT_MAX_LINKS];
	unsigned i, ports, waiting, terminated;
	uint32_t k, same = 0;
	static const uint8_t bytes[2000];

	for (ports = 0; qt_case->devices[ports]; ports++)
		;
	if (!qt_check(qt_bound("udi_uart") == ports, "%u UARTs are bound", ports))
		return;
	for (i = 0; i < ports; i++) {
		port[i] = qt_serial(qt_case->devices[i]->name, "0");
		if (!qt_check(port[i] >= 0 && qt_serial_bound(port[i]) && qt_serial_info(port[i])->fifo == 16,
			      "%s: a port with FIFOs of 16", qt_case->devices[i]->name))
			return;
	}
	for (i = 0; i < ports; i++)
		lines(qt_case->devices[i], port[i]);
	data(port, ports);
	for (i = 0; i < ports; i++)
		errors(qt_case->devices[i], port[i], qt_case->links[i]);
	if (qt_case->board->setup == set_extra) {
		if (qt_fault("other-writer"))
			qt_write(0x20000000 + 0x30, 4, QT_LITTLE, 0);
		for (k = EXTRA_FROM; k < EXTRA_TO; k += 4)
			same += qt_read(0x20000000 + k, 4, QT_LITTLE) == extra(k);
		qt_check(same == (EXTRA_TO - EXTRA_FROM) / 4, "%u other registers are untouched", same);
	}
	/* The first port has not sent everything. */
	qt_hold_interrupts(true);
	qt_serial_write(port[0], bytes, sizeof bytes);
	qt_poll();
	waiting = qt_serial_tx(port[0])->waiting;
	qt_unbind("udi_uart");
	qt_hold_interrupts(false);
	terminated = qt_serial_tx(port[0])->terminated;
	qt_check(waiting && !qt_serial_tx(port[0])->waiting && terminated == waiting,
		 "the unbind ends %u of %u requests", terminated, waiting);
	for (i = 0; i < ports; i++)
		qt_check(!reg(qt_case->devices[i], IER), "%s: its interrupts are off", qt_case->devices[i]->name);
}

/* ---- the boards --------------------------------------------------------------------- */

static const struct qt_board ppce500 = {
	.name = "ppce500", .qemu = "ppc", .machine = "ppce500", .args = QT_LIST("-m", "128M"),
	.intercept = { .path = "/machine/pic" },
};
static const struct qt_device ppc0 = UART("serial0", 0xfe0004500, 0x100, QT_LINE(42), "ns16550", 0, 1, 400000000);
static const struct qt_device ppc1 = UART("serial1", 0xfe0004600, 0x100, QT_LINE(42), "ns16550", 0, 1, 400000000);

static const struct qt_board ast2600 = {
	.name = "ast2600-evb", .qemu = "arm", .machine = "ast2600-evb", .intercept = { .path = "/machine/soc/a7mpcore/gic" },
};
static const struct qt_device ast2600_uart5 = UART("uart5", 0x1e784000, 0x20, QT_LINE(8), "ns16550a", 2, 4, 24000000);
static const struct qt_device ast2600_uart1 = UART("uart1", 0x1e783000, 0x20, QT_LINE(47), "ns16550a", 2, 4, 24000000);

static const struct qt_board ast2500 = {
	.name = "ast2500-evb", .qemu = "arm", .machine = "ast2500-evb", .intercept = { .path = "/machine/soc/vic" },
};
static const struct qt_device ast2500_uart5 = UART("uart5", 0x1e784000, 0x20, QT_LINE(10), "ns16550a", 2, 4, 24000000);

static const struct qt_board icicle = {
	.name = "microchip-icicle-kit", .qemu = "riscv64", .machine = "microchip-icicle-kit",
	.args = QT_LIST("-m", "1537M"), .intercept = { .path = "/machine/unattached/device[8]" }, .setup = set_extra,
};
static const struct qt_device mmuart0 = UART("mmuart0", 0x20000000, 0x400, QT_LINE(90), "ns16550a", 2, 4, 150000000);
static const struct qt_device mmuart1 = UART("mmuart1", 0x20100000, 0x400, QT_LINE(91), "ns16550a", 2, 4, 150000000);

static const struct qt_board orangepi = {
	.name = "orangepi-pc", .qemu = "arm", .machine = "orangepi-pc", .args = QT_LIST("-m", "1G"),
	.intercept = { .path = "/machine/soc/gic" },
};
static const struct qt_device h3_uart0 = UART("uart0", 0x01c28000, 0x400, QT_LINE(0), "snps,dw-apb-uart", 2, 4, 24000000);

static const struct qt_board loongarch = {
	.name = "loongarch-virt", .qemu = "loongarch64", .machine = "virt",
	.intercept = { .path = "/machine/unattached/device[3]" },	/* the PCH PIC */
};
static const struct qt_device loongarch_uart = UART("serial", 0x1fe001e0, 8, QT_LINE(2), "ns16550a", 0, 1, 100000000);

/* The next three have interrupt controllers that the host cannot intercept. */
#define ITS_LINE(n) .intercept = { .path = "/machine/unattached/device[" #n "]", .output = "sysbus-irq" }
static const struct qt_board or1k = { .name = "or1k-virt", .qemu = "or1k", .machine = "virt", ITS_LINE(1) };
static const struct qt_device or1k_uart = UART("serial", 0x90000000, 8, QT_LINE(0), "ns16550a", 0, 1, 20000000);

static const struct qt_board ml605 = {
	.name = "petalogix-ml605", .qemu = "microblaze", .machine = "petalogix-ml605", ITS_LINE(3),
};
static const struct qt_device ml605_uart = UART("serial", 0x83e01000, 0x20, QT_LINE(0), "ns16550a", 2, 4, 100000000);

/* The UART on the board's CBUS, with registers of the CPU's byte order */
static const struct qt_board malta = { .name = "malta", .qemu = "mips", .machine = "malta", ITS_LINE(2) };
static const struct qt_device malta_uart = UART("cbus-uart", 0x1f000900, 0x40, QT_LINE(0), "ns16550a", 3, 4, 3686400,
						QT_BOOL("plat_big_endian", 1));

#define LINK(n)		"-chardev", "socket,id=" #n ",fd={link:" #n "}", "-serial", "chardev:" #n
#define ONE(id, on, device) { .name = id, .board = &on, .devices = QT_DEVICES(&device), .links = { "a" }, \
	.args = QT_LIST(LINK(a)), .run = run }
#define TWO(id, on, one, other) { .name = id, .board = &on, .devices = QT_DEVICES(&one, &other), \
	.links = { "a", "b" }, .args = QT_LIST(LINK(a), LINK(b)), .run = run }
const struct qt_case qt_cases[] = {
	ONE("ppce500", ppce500, ppc0),
	/* The UARTs share an interrupt. In QEMU the second one can clear what the
	 * first has set, so there is one in each run. */
	{ .name = "ppce500-serial1", .board = &ppce500, .devices = QT_DEVICES(&ppc1), .links = { "a" },
	  .args = QT_LIST("-serial", "null", LINK(a)), .run = run },
	TWO("ast2600-evb", ast2600, ast2600_uart5, ast2600_uart1),
	ONE("ast2500-evb", ast2500, ast2500_uart5),
	TWO("icicle", icicle, mmuart0, mmuart1),
	ONE("orangepi-pc", orangepi, h3_uart0),
	ONE("loongarch", loongarch, loongarch_uart),
	ONE("or1k", or1k, or1k_uart),
	ONE("petalogix-ml605", ml605, ml605_uart),
	/* Its other serial ports are on the ISA bus and come first. */
	{ .name = "malta", .board = &malta, .devices = QT_DEVICES(&malta_uart), .links = { "a" },
	  .args = QT_LIST("-serial", "null", "-serial", "null", LINK(a)), .run = run },
	{0}
};
