/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_pl011 on seven boards, with the test at the other end of the line. */
#include <string.h>
#define UDI_X_SERIAL_VERSION 0x091
#include <udi.h>
#include <udi_x_serial.h>
#include "boards/arm-virt.h"
#include "boards/integratorcp.h"
#include "boards/lm3s6965evb.h"
#include "boards/raspi0.h"
#include "mk_serial.h"

/* Registers, from the PL011 manual (ARM DDI 0183). */
#define DR	0x00
#define FR	0x18
#define IBRD	0x24
#define FBRD	0x28
#define LCRH	0x2c
#define CR	0x30
#define IMSC	0x38

#define NONE	UDI_X_SERIAL_PARITY_NONE
#define ODD	UDI_X_SERIAL_PARITY_ODD
#define EVEN	UDI_X_SERIAL_PARITY_EVEN
#define STOP_1	UDI_X_SERIAL_STOP_1
#define STOP_2	UDI_X_SERIAL_STOP_2

static uint32_t reg(unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[0]->regs[0].base + offset, 4, QT_LITTLE);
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

static struct mk_serial_counters counters(void)
{
	struct mk_serial_counters c;

	if (mk_serial_get_counters() || !QT_WAIT(mk_serial_counters_done(&c), 1000))
		qt_fatal("no counters");
	return c;
}

/* The divisor is clock / (16 * baud) in 1/64, rounded. */
static void lines(unsigned clock)
{
	static const struct { struct mk_serial_line line; unsigned lcrh; } good[] = {
		{ { 9600, 8, NONE, STOP_1, 0, 0, 0 }, 0x70 },
		{ { 57600, 7, EVEN, STOP_1, 0, 0, 0 }, 0x56 },
		{ { 230400, 5, ODD, STOP_1, 0, 0, 0 }, 0x12 },
		{ { 115200, 8, ODD, STOP_2, 0, 0, 0 }, 0x7a },
		{ { 115200, 8, NONE, STOP_1, 0, 0, 0 }, 0x70 },
	};
	static const struct mk_serial_line bad[] = {
		{ 0, 8, NONE, STOP_1, 0, 0, 0 }, { 50000000, 8, NONE, STOP_1, 0, 0, 0 },
		{ 9600, 9, NONE, STOP_1, 0, 0, 0 }, { 9600, 8, 5, STOP_1, 0, 0, 0 },
	};
	unsigned i, divisor = 0, refused = 0;

	for (i = 0; i < sizeof good / sizeof *good; i++) {
		divisor = (unsigned)((clock * 8ull / good[i].line.baud + 1) / 2);
		qt_check(!mk_serial_set_line(0, &good[i].line) && answer(0, 1000) == UDI_OK &&
			 (reg(IBRD) << 6 | reg(FBRD)) == divisor && reg(LCRH) == good[i].lcrh,
			 "%lu baud: divisor %u+%u/64, line control 0x%x", good[i].line.baud, reg(IBRD), reg(FBRD),
			 reg(LCRH));
	}
	for (i = 0; i < sizeof bad / sizeof *bad; i++)
		refused += !mk_serial_set_line(0, &bad[i]) && answer(0, 1000) != UDI_OK;
	qt_check(refused == i && (reg(IBRD) << 6 | reg(FBRD)) == divisor && reg(LCRH) == 0x70,
		 "%u impossible settings are refused and change nothing", refused);
}

static void data(void)
{
	static const size_t sizes[] = { 1, 15, 16, 17, 64, 65, 1024, 4096 };
	const char *link = qt_case->links[0];
	uint8_t want[4096], got[4096];
	struct mk_serial_counters before = counters(), after;
	size_t i, n, k, total = 0;
	uint64_t start, spent = 0;
	unsigned long interrupts = qt_interrupts(NULL);

	for (i = 0; i < sizeof sizes / sizeof *sizes; i++) {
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
		/* A socket has no baud rate, so do not outrun the driver's buffer. */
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
	qt_check(interrupts >= total / 64, "%lu interrupts", interrupts);
	qt_check(spent < 40000000, "the input took %u us", (unsigned)(spent / 1000));
}

/* Receive errors that a socket cannot cause are put into the data register. */
static void errors(void)
{
	static const struct { uint32_t bit; unsigned flag; const char *name; } kinds[] = {
		{ 0x100, UDI_X_SERIAL_RX_FRAMING, "framing" }, { 0x200, UDI_X_SERIAL_RX_PARITY, "parity" },
		{ 0x400, UDI_X_SERIAL_RX_BREAK, "break" }, { 0x800, UDI_X_SERIAL_RX_OVERRUN, "overrun" },
	};
	const unsigned others = ~(unsigned)UDI_X_SERIAL_RX_MODEM;
	unsigned i, seen = 0;
	uint8_t byte;
	uint64_t start, held;
	bool done;
	enum mk_serial_status status;

	qt_check(!(mk_serial_rx_flags() & others), "no receive error so far");
	for (i = 0; i < 4; i++) {
		qt_inject(qt_case->devices[0]->name, 0, DR, kinds[i].bit | 'e', 1);
		qt_send(qt_case->links[0], "x", 1);
		seen |= kinds[i].flag;
		qt_check(QT_WAIT(mk_serial_read(&byte, 1), 1000) && !qt_injections_left() &&
			 (mk_serial_rx_flags() & others) == seen, "a %s error is reported", kinds[i].name);
	}
	qt_check(counters().errors == 4 && counters().breaks == 1, "the errors are counted");

	start = qt_now();
	qt_check(!mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, 100) && QT_WAIT(reg(LCRH) & 1, 50), "a break begins");
	done = QT_WAIT(mk_serial_ctrl_done(0, &status), 1000);
	held = (qt_now() - start) / 1000;
	qt_check(done && status == MK_SERIAL_OK && !(reg(LCRH) & 1) && held >= 100000 && held < 125000,
		 "it ends after %u us", (unsigned)held);
}

/* The flags stay at "transmitter full, receiver empty". */
static void unbind(void)
{
	const struct mk_serial_tx *tx = mk_serial_tx();
	static const uint8_t bytes[1000];
	unsigned waiting;

	qt_inject(qt_case->devices[0]->name, 0, FR, 0x30, ~0u);
	mk_serial_write(bytes, sizeof bytes);
	qt_run(100000);
	waiting = tx->waiting;
	qt_check(waiting > 4 && !tx->terminated, "%u requests wait for the transmitter", waiting);
	qt_check(control(UDI_X_SERIAL_CTRL_DRAIN, 50) == UDI_STAT_TIMEOUT, "DRAIN times out");
	qt_unbind("pl011");
	qt_check(!tx->waiting && tx->terminated == waiting && !tx->failed, "unbinding returned %u requests",
		 tx->terminated);
	qt_check(!reg(IMSC), "its interrupts are masked");
}

static void run(void)
{
	const struct mk_serial_info *info = mk_serial_info();
	bool luminary = qt_case->board == &lm3s6965evb;

	if (!qt_check(qt_bound("pl011") == 1 && mk_serial_ready(), "the driver and its client are bound"))
		return;
	qt_check(reg(0xfe0) == 0x11 && reg(0xfe4) == (luminary ? 0 : 0x10) && reg(0xfe8) == (luminary ? 0x18 : 0x14),
		 "ID registers of %s", luminary ? "a Stellaris chip" : "Arm");
	qt_check(info->kind == UDI_X_SERIAL_KIND_UART && info->fifo == 16, "a UART with FIFOs of %u", info->fifo);
	lines(qt_case->devices[0]->attrs[0].value);
	data();
	errors();
	unbind();
}

#define PL011(id, address, line, clock) { .name = id, .compatible = { "arm,pl011", "arm,primecell" }, \
	.regs = { { .base = address, .size = 0x1000, .widths = 7 } }, .irqs = { QT_LINE(line) }, \
	.attrs = { QT_U32("plat_clock_frequency", clock) } }
static const struct qt_device integrator_uart0 = PL011("uart0", 0x16000000, 1, 14745600);
/* The Luminary variant, with other ID registers */
static const struct qt_device lm3s_uart0 = PL011("uart0", 0x4000c000, 5, 50000000);
static const struct qt_device versatile_uart0 = PL011("uart0", 0x101f1000, 12, 24000000);
static const struct qt_device vexpress_uart0 = PL011("uart0", 0x10009000, 5, 24000000);
static const struct qt_device versal_uart0 = PL011("uart0", 0xff000000, 18, 100000000);

static const struct qt_board versatilepb = {
	.name = "versatilepb", .qemu = "arm", .machine = "versatilepb", .args = QT_LIST("-audio", "none"),
	.intercept = { .path = "/machine/unattached/device[2]" },	/* the primary PL190 */
};
static const struct qt_board vexpress_a9 = {
	.name = "vexpress-a9", .qemu = "arm", .machine = "vexpress-a9", .args = QT_LIST("-audio", "none"),
	.intercept = { .path = "/machine/unattached/device[1]/gic" },
};
static const struct qt_board versal = {
	.name = "versal", .qemu = "aarch64", .machine = "xlnx-versal-virt",
	.intercept = { .path = "/machine/xlnx-versal/apu-gic" },
};

#define CASE(id, on, device) { .name = id, .board = &on, .devices = QT_DEVICES(&device), .links = { "line" }, \
	.args = QT_LIST("-chardev", "socket,id=line,fd={link:line}", "-serial", "chardev:line"), .run = run }

const struct qt_case qt_cases[] = {
	CASE("integratorcp", integratorcp, integrator_uart0),
	CASE("lm3s6965evb", lm3s6965evb, lm3s_uart0),
	CASE("versatilepb", versatilepb, versatile_uart0),
	CASE("vexpress-a9", vexpress_a9, vexpress_uart0),
	CASE("versal", versal, versal_uart0),
	{ .name = "virt", .board = &arm_virt, .devices = QT_DEVICES(&arm_virt_uart), .links = { "line" },
	  .args = QT_LIST("-chardev", "socket,id=line,fd={link:line}", "-serial", "chardev:line"), .run = run },
	{ .name = "raspi0", .board = &raspi0, .devices = QT_DEVICES(&raspi0_uart0), .links = { "line" },
	  .intercept = { "/machine/soc/peripherals/uart0", "sysbus-irq" },
	  .args = QT_LIST("-chardev", "socket,id=line,fd={link:line}", "-serial", "chardev:line"), .run = run },
	{0}
};
