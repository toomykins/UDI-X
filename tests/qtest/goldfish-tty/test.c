/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_goldfish_tty on QEMU's m68k virt board, with the test at the far end. */
#include <string.h>
#define UDI_X_SERIAL_VERSION 0x091
#include <udi.h>
#include <udi_x_serial.h>
#include "qtest.h"
#include "mk_serial.h"

#define BYTES_READY	0x04
#define VERSION		0x20

#define DRIVER		"udi_goldfish_tty"
#define BASE		0xff008000
#define FIFO		128		/* the model's */
#define CLIENT		8192		/* what the test client buffers */
#define LOTS		12000		/* more than all buffers hold */
#define REQUESTS	16		/* the driver's max_req */

static uint8_t want[LOTS], got[LOTS + 1];

static uint32_t ready(void) { return (uint32_t)qt_read(BASE + BYTES_READY, 4, QT_BIG); }

static udi_status_t answer(unsigned slot, unsigned ms)
{
	enum mk_serial_status status;

	if (!QT_WAIT(mk_serial_ctrl_done(slot, &status), ms))
		qt_fatal("control request %u is not answered", slot);
	return mk_serial_reply(slot)->status;
}

static udi_status_t control(unsigned op, unsigned long argument)
{
	return mk_serial_ctrl(0, op, argument) ? UDI_STAT_BUSY : answer(0, 1000);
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

static bool bound(void)
{
	return qt_check(qt_bound(DRIVER) == 1 && mk_serial_ready(), "the driver and its client are bound");
}

static bool power(bool resume)
{
	qt_power_start(DRIVER, resume);
	return QT_WAIT(qt_powered(), 1000);
}

static void data(void)
{
	static const size_t sizes[] = { 1, 2, 63, 64, 65, 127, 128, 129, 1024, 1025, 4096 };
	struct mk_serial_counters before = counters(), after;
	size_t i, n, k, total = 0;
	unsigned long interrupts = qt_interrupts(NULL);
	uint64_t start = qt_now();

	for (i = 0; i < sizeof sizes / sizeof *sizes; i++) {
		size_t size = sizes[i];

		total += size;
		qt_pattern(want, size, (uint32_t)i);
		write_all(want, size);
		n = qt_receive("line", got, size, 1000);
		if (qt_fault("changed-output"))
			got[size / 2] ^= 4;
		qt_check(n == size && !memcmp(got, want, size) && !qt_available("line"), "%zu bytes out", size);

		qt_pattern(want, size, 100 + (uint32_t)i);
		qt_send("line", want, size);
		n = 0;
		QT_WAIT((n += mk_serial_read(got + n, sizeof got - n)) >= size, 1000);
		if (qt_fault("changed-input"))
			got[size / 2] ^= 4;
		k = read_all(got + n, sizeof got - n);
		start += k ? 0 : 50000000;		/* that read_all waited */
		qt_check(n == size && !k && !memcmp(got, want, size), "%zu bytes in", size);
	}
	after = counters();
	qt_check(after.tx - before.tx == total && after.rx - before.rx == total && !after.errors,
		 "the driver counted %lu bytes out, %lu in and no error", after.tx - before.tx, after.rx - before.rx);
	interrupts = qt_interrupts(NULL) - interrupts;
	qt_check(interrupts >= i && qt_now() - start < 200000000, "%lu interrupts, and %u us", interrupts,
		 (unsigned)((qt_now() - start) / 1000));
	qt_check(control(UDI_X_SERIAL_CTRL_DRAIN, 1000) == UDI_OK, "DRAIN succeeds");
}

static void refused(void)
{
	static const uint8_t ops[] = {
		UDI_X_SERIAL_CTRL_SET_LINE, UDI_X_SERIAL_CTRL_SET_MODEM, UDI_X_SERIAL_CTRL_GET_MODEM,
		UDI_X_SERIAL_CTRL_BREAK, UDI_X_SERIAL_CTRL_SET_RS485, UDI_X_SERIAL_CTRL_SEND_XCHAR,
		UDI_X_SERIAL_CTRL_SET_WAKE, UDI_X_SERIAL_CTRL_CONSOLE_HANDOFF, 200
	};
	const struct mk_serial_info *info = mk_serial_info();
	unsigned i, n = 0;

	qt_check(info->kind == UDI_X_SERIAL_KIND_VIRTUAL && !info->caps && !info->max_baud && info->max_req == REQUESTS,
		 "a virtual port without a line");
	for (i = 0; i < sizeof ops; i++)
		n += control(ops[i], 1) == UDI_STAT_NOT_SUPPORTED;
	qt_check(n == i && !qt_available("line"), "%u of %u requests about a line are refused", n, i);
	qt_check(control(UDI_X_SERIAL_CTRL_FLUSH, 4) == UDI_STAT_INVALID_STATE, "so is an unknown FLUSH");
}

/* More input than all buffers hold, while the client reads nothing. */
static void flood(void)
{
	struct mk_serial_counters before = counters(), after;
	unsigned long interrupts;
	size_t n;

	qt_pattern(want, LOTS, 7);
	qt_send("line", want, LOTS);
	qt_run(1000000);
	after = counters();
	n = after.rx - before.rx;
	interrupts = qt_interrupts(NULL);
	qt_check(n >= CLIENT && n <= CLIENT + 4 * 64 && ready() == FIFO && mk_serial_held() == 4,
		 "the client has %zu bytes, and the device is full", n);
	qt_run(100000);
	qt_check(qt_interrupts(NULL) == interrupts, "its interrupt is off");
	n = read_all(got, sizeof got);
	qt_check(n == LOTS && !memcmp(got, want, LOTS), "then all %zu bytes arrive", n);
	qt_check(!mk_serial_rx_flags(), "no loss was reported");

	/* FLUSH discards what is in the device, and not what comes later. */
	qt_send("line", want, LOTS);
	qt_run(1000000);
	qt_check(ready() == FIFO, "the device is full again");
	qt_check(control(UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_RX) == UDI_OK, "FLUSH");
	n = read_all(got, sizeof got);
	qt_check(n < LOTS && n >= CLIENT && !memcmp(got, want, CLIENT) && !memcmp(got + n - 256, want + LOTS - 256, 256) &&
		 LOTS - n >= FIFO, "discards %zu bytes", LOTS - n);
}

static void suspend(void)
{
	const struct mk_serial_tx *tx = mk_serial_tx();
	enum mk_serial_status status;
	unsigned long interrupts;
	unsigned aborted = tx->aborted, i;

	qt_check(power(false), "suspend");
	interrupts = qt_interrupts(NULL);
	qt_pattern(want, 1024, 20);
	qt_check(mk_serial_write(want, 1024) == 1024, "16 requests");
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_RX);
	qt_send("line", "old", 3);
	qt_run(100000);
	qt_check(tx->waiting == 16 && !qt_available("line") && !mk_serial_ctrl_done(0, &status) &&
		 !mk_serial_ctrl_done(1, &status) && ready() == 3 && qt_interrupts(NULL) == interrupts,
		 "everything waits, without interrupts");
	qt_check(!mk_serial_abort_write(), "abort the last one");
	qt_check(power(true) && answer(0, 100) == UDI_OK && answer(1, 100) == UDI_OK, "resume, DRAIN and FLUSH end");
	qt_check(qt_receive("line", got, 1024, 100) == 1024 && !memcmp(got, want, 1024) && !tx->waiting &&
		 tx->aborted == aborted, "all is sent, the last one too");
	qt_check(!read_all(got, 8), "what had come before is discarded");
	qt_send("line", "new", 3);
	qt_check(read_all(got, 8) == 3 && !memcmp(got, "new", 3) && mk_serial_rx_flags() == UDI_X_SERIAL_RX_STATE_LOST,
		 "new bytes arrive, and say that some may be lost");

	power(false);
	mk_serial_write(want, 1024);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	i = control(UDI_X_SERIAL_CTRL_FLUSH, 0);	/* slot 0 is in use */
	qt_check(i == UDI_STAT_BUSY && !mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_TX) &&
		 answer(1, 100) == UDI_OK && answer(0, 100) == UDI_STAT_ABORTED && !tx->waiting &&
		 tx->aborted == aborted + 16, "FLUSH ends 16 requests and a DRAIN");
	power(true);
	qt_run(10000);
	qt_check(!qt_available("line"), "nothing of them is sent");
}

/* The interrupt handler alone, before the driver runs. */
int qt_run_isrs(void);
static void silenced(void)
{
	qt_hold_interrupts(true);
	qt_send("line", "i", 1);
	qt_run(1000);
	qt_check(ready() == 1 && qt_line_level(0), "a byte raises the line");
	qt_hold_interrupts(false);
	qt_check(qt_run_isrs() && ready() == 1 && !qt_line_level(0), "the interrupt handler lowers it");
	qt_check(read_all(got, 8) == 1 && got[0] == 'i', "the byte arrives");
}

/* The device's line is shared. */
static void shared(void)
{
	unsigned long interrupts = qt_interrupts(NULL);

	qt_inject("tty", 0, BYTES_READY, 0, 1);
	qt_send("line", "s", 1);
	qt_check(read_all(got, 8) == 1 && got[0] == 's' && qt_unclaimed() == 1 && qt_interrupts(NULL) > interrupts,
		 "an interrupt while no byte is ready is refused");
	qt_inject("tty", 0, BYTES_READY, 0xffffffff, 1);
	qt_send("line", "t", 1);
	qt_check(read_all(got, 8) == 1 && got[0] == 't' && qt_unclaimed() == 1,
		 "so is one while the device does not answer");
}

static void unbind(void)
{
	const struct mk_serial_tx *tx = mk_serial_tx();
	unsigned terminated = tx->terminated;
	uint8_t c;

	qt_check(!mk_serial_unbind() && QT_WAIT(!mk_serial_ready(), 1000), "the client unbinds");
	qt_run(1000);
	qt_send("line", "typed", 5);
	qt_run(10000);
	qt_check(ready() == 5, "what arrives for nobody stays in the device");
	qt_check(!mk_serial_bind() && QT_WAIT(mk_serial_ready(), 1000) && read_all(got, 8) == 5 && !memcmp(got, "typed", 5),
		 "the next client gets it");
	write_all((const uint8_t *)"!", 1);
	qt_check(qt_receive("line", &c, 1, 100) == 1 && c == '!', "and sends");

	power(false);
	mk_serial_write(want, 1024);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_RX);
	qt_run(1000);
	qt_check(tx->waiting == 16, "16 requests, a DRAIN and a FLUSH wait");
	qt_unbind(DRIVER);
	qt_check(!tx->waiting && tx->terminated == terminated + 16 && !tx->failed &&
		 answer(0, 0) == UDI_STAT_TERMINATED && answer(1, 0) == UDI_STAT_TERMINATED && !qt_available("line"),
		 "unbinding returns them");
	qt_send("line", "late", 4);
	qt_run(10000);
	qt_check(ready() == 4 && !qt_line_level(0), "the interrupt is off");
}

static void full(void)
{
	if (!bound())
		return;
	refused();
	data();
	flood();
	suspend();
	silenced();
	shared();
	unbind();
}

static struct qt_device fickle = {
	.name = "tty", .compatible = { "google,goldfish-tty" },
	.regs = { { .base = BASE, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(0) },
	.attrs = { QT_BOOL("plat_big_endian", 1) },
};

static bool absent(unsigned offset, uint32_t value)
{
	bool done;

	qt_inject("tty", 0, offset, value, ~0u);
	qt_rescan();
	QT_WAIT(false, 100);
	done = !qt_bound(DRIVER) && !mk_serial_ready();
	qt_inject("tty", 0, offset, 0, 0);
	return done;
}

static void gone(void)
{
	const struct mk_serial_tx *tx = mk_serial_tx();

	if (!bound())
		return;
	power(false);
	mk_serial_write(want, 640);
	mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	qt_inject("tty", 0, BYTES_READY, 0xffffffff, 1);
	power(true);
	qt_check(answer(0, 100) == UDI_STAT_NOT_RESPONDING && tx->failed == 10 && !tx->waiting && !tx->ok &&
		 QT_WAIT(mk_serial_rx_flags() & UDI_X_SERIAL_RX_GONE, 100) && !qt_available("line"),
		 "a lost device ends 10 requests and a DRAIN");
	mk_serial_write(want, 10);
	qt_check(QT_WAIT(tx->failed == 11, 100) && control(UDI_X_SERIAL_CTRL_FLUSH, 3) == UDI_STAT_NOT_RESPONDING,
		 "later requests fail");

	qt_check(absent(VERSION, 0xffffffff), "not bound: nothing on the bus");
	qt_check(absent(VERSION, 0), "not bound: the first version, which wants virtual addresses");
	qt_check(absent(VERSION, 0x01000000), "not bound: the wrong byte order");
	qt_check(absent(BYTES_READY, 0xffffffff), "not bound: an impossible count");
	fickle.regs[0].size = 0x20;
	qt_check(absent(VERSION, 1), "not bound: a window without the last register");
	fickle.regs[0].size = 0x24;
	qt_rescan();
	if (!qt_check(QT_WAIT(mk_serial_ready(), 100), "it binds again"))
		return;
	write_all((const uint8_t *)"back", 4);
	qt_check(qt_receive("line", got, 4, 100) == 4 && !memcmp(got, "back", 4), "and sends");
}

/* Without an interrupt the driver polls every 20 ms. */
static void polled(void)
{
	size_t n = 0;

	if (!bound())
		return;
	qt_pattern(want, 2000, 9);
	write_all(want, 2000);
	qt_check(qt_receive("line", got, 2000, 1000) == 2000 && !memcmp(got, want, 2000), "2000 bytes out");
	qt_send("line", want, 2000);
	QT_WAIT((n += mk_serial_read(got + n, sizeof got - n)) >= 2000, 5000);
	qt_check(n == 2000 && !memcmp(got, want, 2000), "2000 bytes in");
	qt_check(!qt_interrupts(NULL), "no interrupts");
	qt_unbind(DRIVER);
}

static const struct qt_device tty = {
	.name = "tty", .compatible = { "google,goldfish-tty" },
	.regs = { { .base = BASE, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(0) },
	.attrs = { QT_BOOL("plat_big_endian", 1) },
};
static const struct qt_device polled_tty = {
	.name = "tty", .compatible = { "google,goldfish-tty" },
	.regs = { { .base = BASE, .size = 0x1000, .widths = 4 } },
	.attrs = { QT_BOOL("plat_big_endian", 1) },
};

static const struct qt_board m68k_virt = {
	.name = "m68k-virt", .qemu = "m68k", .machine = "virt",
	.ram_base = 0, .ram_size = 128 << 20,
	.intercept = { .path = "/machine/unattached/device[10]", .output = "sysbus-irq" },
};

#define CASE(case_name, device, function) { \
	.name = case_name, .board = &m68k_virt, .devices = QT_DEVICES(&device), .run = function, \
	.links = { "line" }, .args = QT_LIST("-chardev", "socket,id=line,fd={link:line}", "-serial", "chardev:line") }
const struct qt_case qt_cases[] = {
	CASE("virt", tty, full),
	CASE("gone", fickle, gone),
	CASE("polled", polled_tty, polled),
	{0}
};
