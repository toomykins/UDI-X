/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_z8530 on the serial controllers of six boards, with the test at the
 * other end of both lines, and on the one that has a Sun's keyboard and mouse.
 * Most registers can only be written: what the chip got is in the model's
 * trace, which does not say which of two chips it was. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define UDI_X_SERIAL_VERSION 0x091
#define UDI_X_INPUT_VERSION 0x091
#include <udi.h>
#include <udi_x_serial.h>
#include <udi_x_input.h>
#include "qtest.h"
#include "qt_serial.h"
#include "qt_input.h"

#define NONE	UDI_X_SERIAL_PARITY_NONE
#define ODD	UDI_X_SERIAL_PARITY_ODD
#define EVEN	UDI_X_SERIAL_PARITY_EVEN
#define STOP_1	UDI_X_SERIAL_STOP_1
#define STOP_1_5 UDI_X_SERIAL_STOP_1_5
#define STOP_2	UDI_X_SERIAL_STOP_2
#define RTS_CTS	UDI_X_SERIAL_FLOW_RTS_CTS
#define XON_XOFF UDI_X_SERIAL_FLOW_XON_XOFF

/* ---- the boards ----------------------------------------------------------- */

#define CHIP(address, bytes)	.regs = { { .base = (address), .size = (bytes), .widths = 1 } }
#define CLOCK(hz)		QT_U32("plat_clock_frequency", (hz))

/* Both chips of a Sun have the same clock. The keyboard's node has the
 * property "keyboard". The interrupt controller combines the lines of a chip. */
static const struct qt_device sun_serial = {
	.name = "serial", .compatible = { "zs" }, CHIP(0x71100000, 8), .irqs = { QT_LINE(15) },
	.attrs = { CLOCK(4915200) },
}, sun_keyboard = {
	.name = "keyboard", .compatible = { "zs" }, CHIP(0x71000000, 8), .irqs = { QT_LINE(14) },
	.attrs = { CLOCK(4915200), QT_BOOL("keyboard", 1) },
};
#define SUN(m)	{ .name = (m), .qemu = "sparc", .machine = (m), .ram_size = 64 << 20,	\
		  .intercept = { .path = "/machine/unattached/device[4]" } }
static const struct qt_board ss5 = SUN("SS-5"), lx = SUN("LX");

/* A Macintosh has it in the mac-io chip, a PCI device. The firmware would give
 * that its address. */
#define MACIO	0x88000000	/* in the window of both host bridges */
static void mac99_setup(void)
{
	/* UniNorth selects device 12 by bit 12, and the lower three bits of the
	 * offset by the address of the data. */
	qt_write(0xf2800000, 4, QT_LITTLE, 1 << 12 | 0x10);
	qt_write(0xf2c00000, 4, QT_LITTLE, MACIO);
	qt_write(0xf2800000, 4, QT_LITTLE, 1 << 12);
	qt_write(0xf2c00004, 2, QT_LITTLE, 2);
}
static void g3beige_setup(void)
{
	qt_write(0xfec00000, 4, QT_LITTLE, 0x80008010);
	qt_write(0xfee00000, 4, QT_LITTLE, MACIO);
	qt_write(0xfec00000, 4, QT_LITTLE, 0x80008004);
	qt_write(0xfee00000, 2, QT_LITTLE, 2);
}
/* An interrupt for channel A and one for B. */
static const struct qt_device mac99_escc = {
	.name = "escc", .compatible = { "escc", "CHRP,es0" }, CHIP(MACIO + 0x13000, 0x40),
	.irqs = { QT_LINE(0x25), QT_LINE(0x24) }, .attrs = { CLOCK(3686400) },
}, g3beige_escc = {
	.name = "escc", .compatible = { "escc", "CHRP,es0" }, CHIP(MACIO + 0x13000, 0x40),
	.irqs = { QT_LINE(0x0f), QT_LINE(0x10) }, .attrs = { CLOCK(3686400) },
};
static const struct qt_board mac99 = {
	.name = "mac99", .qemu = "ppc", .machine = "mac99", .args = QT_LIST("-audiodev", "none,id=silent"),
	.intercept = { .path = "/machine/unattached/device[8]/pic" }, .setup = mac99_setup,
}, g3beige = {
	.name = "g3beige", .qemu = "ppc", .machine = "g3beige", .args = QT_LIST("-audiodev", "none,id=silent"),
	.intercept = { .path = "/machine/unattached/device[3]/pic" }, .setup = g3beige_setup,
};

/* These two have no device tree. The Quadra's leaves the clock to the driver.
 * NeXT has one interrupt, and the model puts channel A on the line of the DMA
 * controller. */
static const struct qt_device q800_scc = {
	.name = "scc", .compatible = { "apple,quadra-scc" }, CHIP(0x5000c020, 8), .irqs = { QT_LINE(3) },
}, next_scc = {
	.name = "scc", .compatible = { "next,scc" }, CHIP(0x02118000, 4), .irqs = { QT_LINE(7), QT_LINE(11) },
	.attrs = { CLOCK(3686400) },
};
static const struct qt_board q800 = {
	.name = "q800", .qemu = "m68k", .machine = "q800,audiodev=silent", .args = QT_LIST("-audiodev", "none,id=silent"),
	.intercept = { .path = "/machine/glue" },
}, next_cube = {
	.name = "next-cube", .qemu = "m68k", .machine = "next-cube",
	.intercept = { .path = "/machine/unattached/device[1]" },
};

/* What differs for the test. Channel A comes first. */
static const struct chip {
	const char *compatible;
	unsigned control[2], clock;
	bool cts_low, dsr, rtxc;	/* rtxc: the clock is at RTxC, not PCLK */
} chips[] = {
	{ "zs", { 4, 0 }, 4915200, false, true, false }, { "escc", { 0x20, 0 }, 3686400, true, false, true },
	{ "apple,quadra-scc", { 2, 0 }, 3686400, true, false, true },
	{ "next,scc", { 1, 0 }, 3686400, false, false, false },
};
static const struct chip *chip;
static int port[2];

static void find_chip(void)
{
	unsigned i;

	for (i = 0; i < sizeof chips / sizeof *chips; i++)
		if (!strcmp(chips[i].compatible, qt_case->devices[0]->compatible[0]))
			chip = &chips[i];
}
static const char *const names[] = { "a", "b" };

/* ---- the trace ------------------------------------------------------------ */

static struct {
	long at;
	unsigned wr[2][16];			/* the last value of each register */
	int speed[2], bits[2], stop[2];
	char parity[2];
	unsigned masked;			/* writes of 0 to WR1 */
	unsigned commands, command[256];	/* bytes for the keyboard */
} seen;

static void look(void)
{
	char line[256], channel, parity;
	unsigned n, value;
	int speed, bits, stop;
	const char *p;
	FILE *f;

	qt_qemu_finish();
	f = fopen(qt_path("guest-errors.log"), "r");
	if (!f)
		qt_fatal("no trace");
	fseek(f, seen.at, SEEK_SET);
	while (fgets(line, sizeof line, f)) {
		if ((p = strstr(line, "Write channel ")) &&
		    sscanf(p, "Write channel %c, reg[%u] = %x", &channel, &n, &value) == 3 && n < 16) {
			seen.wr[channel == 'b'][n] = value;
			seen.masked += n == 1 && !value;
		} else if ((p = strstr(line, "channel ")) &&
			 sscanf(p, "channel %c: speed=%d parity=%c data=%d stop=%d", &channel, &speed, &parity, &bits,
				&stop) == 5) {
			n = channel == 'b';
			seen.speed[n] = speed;
			seen.parity[n] = parity;
			seen.bits[n] = bits;
			seen.stop[n] = stop;
		} else if ((p = strstr(line, "Command ")) && seen.commands < 256)
			seen.command[seen.commands++] = (unsigned)atoi(p + 8);
	}
	seen.at = ftell(f);
	fclose(f);
}

static unsigned wr(int ch, unsigned n)
{
	look();
	return seen.wr[ch][n];
}

/* The time constant can be read back. */
static unsigned constant(int ch)
{
	uint64_t address = qt_case->devices[0]->regs[0].base + chip->control[ch];
	unsigned low;

	qt_write(address, 1, QT_BIG, 12);
	low = (unsigned)qt_read(address, 1, QT_BIG);
	qt_write(address, 1, QT_BIG, 13);
	return low | (unsigned)qt_read(address, 1, QT_BIG) << 8;
}

/* ---- helpers ----------------------------------------------------------------- */

static const struct mk_serial_reply *answer(int ch, unsigned slot, unsigned ms)
{
	if (!QT_WAIT(qt_serial_reply(port[ch], slot), ms))
		qt_fatal("a control request on channel %s is not answered", names[ch]);
	return qt_serial_reply(port[ch], slot);
}

static udi_status_t control(int ch, unsigned op, unsigned long argument)
{
	return qt_serial_ctrl(port[ch], 0, op, argument) ? UDI_STAT_BUSY : answer(ch, 0, 20000)->status;
}

static udi_status_t set_line(int ch, const struct mk_serial_line *l)
{
	return qt_serial_set_line(port[ch], 0, l) ? UDI_STAT_BUSY : answer(ch, 0, 20000)->status;
}

static unsigned modem(int ch)
{
	control(ch, UDI_X_SERIAL_CTRL_GET_MODEM, 0);
	return qt_serial_reply(port[ch], 0)->modem;
}

static struct mk_serial_counters counters(int ch)
{
	if (qt_serial_ask_counters(port[ch]) || !QT_WAIT(qt_serial_counters(port[ch]), 1000))
		qt_fatal("no counters");
	return *qt_serial_counters(port[ch]);
}

/* Read until so many bytes arrived or the time is up. */
static size_t take(int ch, void *to, size_t size, unsigned ms)
{
	uint8_t *p = to;
	size_t n = 0;

	QT_WAIT((n += qt_serial_read(port[ch], p + n, size - n)) == size, ms);
	return n;
}

static bool put(int ch, const void *from, size_t size)
{
	const uint8_t *p = from;
	size_t n = 0;

	return QT_WAIT((n += qt_serial_write(port[ch], p + n, size - n)) == size, 5000);
}

static bool line_works(int ch)
{
	char got[8];

	put(ch, "ping", 4);
	if (qt_receive(names[ch], got, 4, 100) != 4 || memcmp(got, "ping", 4))
		return false;
	qt_send(names[ch], "pong", 4);
	return take(ch, got, 4, 100) == 4 && !memcmp(got, "pong", 4) && !qt_serial_read(port[ch], got, 1);
}

static const char *device(void) { return qt_case->devices[0]->name; }

static void inject(int ch, uint32_t value, unsigned count)
{
	qt_inject(device(), 0, chip->control[ch], value, count);
}

static bool ready(void)
{
	port[0] = qt_serial(device(), "a");
	port[1] = qt_serial(device(), "b");
	return qt_check(qt_serial_bound(port[0]) && qt_serial_bound(port[1]), "both channels are bound");
}

/* ---- a serial line --------------------------------------------------------------- */

static const struct mk_serial_line plain = { 9600, 8, NONE, STOP_1, 0, 0, 0 };

/* The model works out the settings from the registers. It knows no 1.5 stop
 * bits, and rounds the rate down. */
static void lines(void)
{
	static const struct { struct mk_serial_line line; char parity; int stop; } good[] = {
		{ { 300, 8, NONE, STOP_1, 0, 0, 0 }, 'N', 1 }, { { 1200, 7, EVEN, STOP_1, 0, 0, 0 }, 'E', 1 },
		{ { 19200, 8, ODD, STOP_2, 0, 0, 0 }, 'O', 2 }, { { 38400, 6, NONE, STOP_2, 0, 0, 0 }, 'N', 2 },
		{ { 50, 5, EVEN, STOP_1_5, 0, 0, 0 }, 'E', 1 }, { { 9600, 8, NONE, STOP_1, 0, 0, 0 }, 'N', 1 },
	};
	static const struct mk_serial_line bad[] = {
		{ 0, 8, NONE, STOP_1, 0, 0, 0 }, { 1000000, 8, NONE, STOP_1, 0, 0, 0 },
		{ 1, 8, NONE, STOP_1, 0, 0, 0 }, { 60000, 8, NONE, STOP_1, 0, 0, 0 },
		{ 9600, 9, NONE, STOP_1, 0, 0, 0 }, { 9600, 4, NONE, STOP_1, 0, 0, 0 },
		{ 9600, 8, UDI_X_SERIAL_PARITY_MARK, STOP_1, 0, 0, 0 }, { 9600, 8, NONE, STOP_1_5, 0, 0, 0 },
		{ 9600, 8, NONE, STOP_1, 0x10, 0, 0 }, { 9600, 8, NONE, STOP_1, XON_XOFF, 100, 200 },
	};
	const unsigned n = sizeof good / sizeof *good;
	const struct mk_serial_info *info = qt_serial_info(port[0]);
	struct mk_serial_line line;
	unsigned i, refused = 0, tc;
	int ch;

	qt_check(info->kind == UDI_X_SERIAL_KIND_UART && info->max_baud == chip->clock / 64 && info->min_baud <= 50,
		 "%lu to %lu baud", info->min_baud, info->max_baud);
	/* The channels get different ones. */
	for (i = 0; i < 2 * n; i++) {
		unsigned k = (i / 2 + (i % 2 ? 1 : 0)) % n;
		double want = (double)good[k].line.baud, rate;
		udi_status_t status;

		ch = i % 2;
		line = good[k].line;
		if (qt_fault("other-rate") && i == 0)
			line.baud = 600;
		status = set_line(ch, &line);
		tc = constant(ch);
		look();
		rate = chip->clock / 32.0 / (tc + 2);
		qt_check(status == UDI_OK && rate > want * 0.98 && rate < want * 1.02 &&
			 qt_serial_reply(port[ch], 0)->baud == (unsigned long)(rate + 0.5) &&
			 seen.speed[ch] == (int)(chip->clock / 2 / (tc + 2) / 16) && seen.parity[ch] == good[k].parity &&
			 seen.bits[ch] == (int)good[k].line.data_bits && seen.stop[ch] == good[k].stop,
			 "channel %s at %.0f baud: constant %u, the model has %d %d%c%d", names[ch], want, tc,
			 seen.speed[ch], seen.bits[ch], seen.parity[ch], seen.stop[ch]);
	}
	/* What the model does not look at. */
	set_line(0, &good[4].line);
	set_line(1, &good[3].line);
	qt_check(wr(0, 4) == 0x4b && wr(1, 4) == 0x4c && wr(0, 3) == 0x01 && wr(1, 3) == 0x81 && wr(0, 5) == 0x8a &&
		 wr(1, 5) == 0xca && wr(0, 11) == 0x50 && wr(0, 14) == (chip->rtxc ? 1 : 3) && wr(0, 1) == 0x11 && wr(1, 1) == 0x11,
		 "5 and 6 bits in and out, 1.5 and 2 stop bits, DTR and RTS, the clocks and the interrupts");
	line = plain;
	line.baud = chip->clock / 64;
	qt_check(set_line(0, &line) == UDI_OK && constant(0) == 0, "the highest rate");
	for (ch = 0; ch < 2; ch++)
		set_line(ch, &plain);
	for (i = 0; i < sizeof bad / sizeof *bad; i++)
		refused += set_line(0, &bad[i]) != UDI_OK;
	look();
	qt_check(refused == i && seen.speed[0] == seen.speed[1] && wr(0, 4) == 0x44 && constant(0) == constant(1),
		 "%u impossible settings are refused and change nothing", refused);
}

/* All sizes through both channels at the same time. */
static void data(void)
{
	static const size_t sizes[] = { 1, 2, 31, 32, 33, 64, 65, 1000 };
	static uint8_t want[2][1000], got[2][1000];
	struct mk_serial_counters before[2] = { counters(0), counters(1) }, after;
	size_t i, k, n[2], total = 0;
	uint64_t start, spent_in = 0, spent_out = 0;
	unsigned long interrupts = qt_interrupts(device());
	int ch;

	look();
	seen.masked = 0;
	for (i = 0; i < sizeof sizes / sizeof *sizes; i++) {
		size_t size = sizes[i];

		total += size;
		start = qt_now();
		for (ch = 0; ch < 2; ch++) {
			qt_pattern(want[ch], size, 10 * (uint32_t)i + (uint32_t)ch);
			n[ch] = 0;
		}
		QT_WAIT((n[0] += qt_serial_write(port[0], want[0] + n[0], size - n[0])) +
			(n[1] += qt_serial_write(port[1], want[1] + n[1], size - n[1])) == 2 * size, 5000);
		for (ch = 0; ch < 2; ch++)
			n[ch] = qt_receive(names[ch], got[ch], size, 1000);
		spent_out += qt_now() - start;
		if (qt_fault("changed-output"))
			got[1][size / 2] ^= 4;
		qt_check(n[0] == size && n[1] == size && !memcmp(got[0], want[0], size) && !memcmp(got[1], want[1], size),
			 "%zu bytes out of each", size);

		for (ch = 0; ch < 2; ch++) {
			qt_pattern(want[ch], size, 1000 + 10 * (uint32_t)i + (uint32_t)ch);
			n[ch] = 0;
		}
		start = qt_now();
		for (k = 0; k < size && n[0] == k && n[1] == k; ) {
			size_t part = size - k < 512 ? size - k : 512;

			for (ch = 0; ch < 2; ch++) {
				uint8_t wire[512];

				memcpy(wire, want[ch] + k, part);
				if (qt_fault("changed-input") && !k)
					wire[part / 2] ^= 4;
				qt_send(names[ch], wire, part);
			}
			k += part;
			for (ch = 0; ch < 2; ch++)
				QT_WAIT((n[ch] += qt_serial_read(port[ch], got[ch] + n[ch], size - n[ch])) == k, 1000);
		}
		spent_in += qt_now() - start;
		qt_check(n[0] == size && n[1] == size && !memcmp(got[0], want[0], size) && !memcmp(got[1], want[1], size),
			 "%zu bytes into each", size);
	}
	for (ch = 0; ch < 2; ch++) {
		after = counters(ch);
		qt_check(after.tx - before[ch].tx == total && after.rx - before[ch].rx == total &&
			 after.errors == before[ch].errors, "channel %s counted %lu bytes out, %lu in and no error", names[ch],
			 after.tx - before[ch].tx, after.rx - before[ch].rx);
	}
	/* The driver also polls every 20 ms. Neither direction may rely on that,
	 * which would take a second. Each access to the chip takes 2 us. */
	interrupts = qt_interrupts(device()) - interrupts;
	look();
	qt_check(interrupts >= total / 16 && seen.masked == 2 * interrupts,
		 "%lu interrupts, and each masks both channels until it is served", interrupts);
	qt_check(spent_in < 40000000 && spent_out < 40000000, "input took %u us and output %u us",
		 (unsigned)(spent_in / 1000), (unsigned)(spent_out / 1000));
}

/* Fewer bits per character: the rest is cut off in both directions, as five
 * bits need zeroes above them. */
static void narrow(void)
{
	static const struct mk_serial_line five = { 9600, 5, NONE, STOP_1, 0, 0, 0 };
	uint8_t got[2] = { 0 };

	set_line(1, &five);
	put(1, "\xff\x4a", 2);
	qt_check(qt_receive("b", got, 2, 100) == 2 && got[0] == 0x1f && got[1] == 0x0a, "five bits out");
	qt_send("b", "\xe5\x5f", 2);
	qt_check(take(1, got, 2, 100) == 2 && got[0] == 0x05 && got[1] == 0x1f, "five bits in");
	set_line(1, &plain);

	/* A character is still on its way: neither buffer nor shifter is empty. */
	inject(1, 0, ~0u);
	qt_check(!qt_serial_set_line(port[1], 1, &five) &&
		 control(1, UDI_X_SERIAL_CTRL_SET_MODEM, UDI_X_SERIAL_DTR) == UDI_OK &&
		 QT_WAIT(!(wr(1, 5) & 2), 10) && wr(1, 5) == 0xe8 && !qt_serial_reply(port[1], 1),
		 "new settings wait for the last character, also if RTS changes");
	inject(1, 0, 0);
	qt_check(answer(1, 1, 100)->status == UDI_OK && wr(1, 5) == 0x88, "and are used after it");
	control(1, UDI_X_SERIAL_CTRL_SET_MODEM, UDI_X_SERIAL_DTR | UDI_X_SERIAL_RTS);
	set_line(1, &plain);
}

/*
 * The model never reports an error, so it is put into the status. One value
 * serves for all reads of a service: RR3 on channel A, RR0 twice, with a
 * character available, and RR1. The interrupt handler also reads RR3.
 */
static void errors(void)
{
	static const struct { uint32_t status; unsigned flag; const char *name; } kinds[] = {
		{ 0x45, UDI_X_SERIAL_RX_FRAMING, "framing error" }, { 0x15, UDI_X_SERIAL_RX_PARITY, "parity error" },
		{ 0x25, UDI_X_SERIAL_RX_OVERRUN, "overrun" },
	};
	const unsigned all = UDI_X_SERIAL_RX_FRAMING | UDI_X_SERIAL_RX_PARITY | UDI_X_SERIAL_RX_OVERRUN |
			     UDI_X_SERIAL_RX_BREAK | UDI_X_SERIAL_RX_SW_OVERRUN;
	struct mk_serial_counters before;
	unsigned i, flags;
	uint8_t c;
	int ch;

	for (ch = 0; ch < 2; ch++) {
		before = counters(ch);
		qt_check(!(qt_serial_flags(port[ch]) & all) && !before.errors, "channel %s: no error so far", names[ch]);
		for (i = 0; i < 3; i++) {
			inject(ch, kinds[i].status, ch ? 3 : 5);
			c = 0;
			qt_send(names[ch], "e", 1);
			take(ch, &c, 1, 15);
			flags = qt_serial_flags(port[ch]);
			qt_check(c == 'e' && !qt_injections_left() && (flags & all) == kinds[i].flag,
				 "a character with a%s %s: 0x%x", kinds[i].name[0] == 'o' ? "n" : "", kinds[i].name, flags);
			qt_run(25000);
			look();
		}
		qt_check(counters(ch).errors == 3 && line_works(ch) && !(qt_serial_flags(port[ch]) & all),
			 "they are counted, and the line works");
	}

	/* The model has no end of a break. */
	qt_send("b", "x", 1);
	qt_run(1000);
	qt_qmp("{\"execute\":\"chardev-send-break\",\"arguments\":{\"id\":\"line-b\"}}");
	c = 1;
	qt_check(take(1, &c, 1, 15) == 1 && c == 'x' && take(1, &c, 1, 15) == 1 && !c &&
		 (qt_serial_flags(port[1]) & all) == UDI_X_SERIAL_RX_BREAK && counters(1).breaks == 1,
		 "a break interrupts and is reported once");
	qt_run(100000);
	qt_check(counters(1).breaks == 1 && line_works(1) && line_works(0), "both lines work while it lasts");
}

static void breaks(void)
{
	uint64_t start = qt_now(), held;
	uint8_t c = 0;

	qt_check(!qt_serial_ctrl(port[0], 0, UDI_X_SERIAL_CTRL_BREAK, 100) && QT_WAIT(wr(0, 5) == 0xfa, 50),
		 "a break begins");
	answer(0, 0, 1000);
	held = (qt_now() - start) / 1000;
	qt_check(qt_serial_reply(port[0], 0)->status == UDI_OK && wr(0, 5) == 0xea && held >= 100000 && held < 125000,
		 "it ends after %u us", (unsigned)held);

	qt_serial_ctrl(port[0], 0, UDI_X_SERIAL_CTRL_BREAK, 100);
	qt_check(QT_WAIT(wr(0, 5) == 0xfa, 50) && !qt_serial_ctrl(port[0], 1, UDI_X_SERIAL_CTRL_SEND_XCHAR, 'x') &&
		 answer(0, 1, 10)->status == UDI_OK && line_works(1), "a priority character during a break");
	qt_run(50000);
	qt_check(wr(0, 5) == 0xfa && !qt_available("a"), "waits for its end");
	qt_check(answer(0, 0, 1000)->status == UDI_OK && qt_receive("a", &c, 1, 100) == 1 && c == 'x', "and is sent then");

	qt_serial_ctrl(port[0], 0, UDI_X_SERIAL_CTRL_BREAK, 5000);
	QT_WAIT(wr(0, 5) == 0xfa, 50);
	start = qt_now();
	qt_check(!qt_serial_abort(port[0], 0) && answer(0, 0, 100)->status == UDI_STAT_ABORTED && wr(0, 5) == 0xea,
		 "an aborted break ends at once, after %u us", (unsigned)((qt_now() - start) / 1000));
}

static void modem_lines(void)
{
	/* RR0 with all inputs asserted, and with none. */
	const uint32_t on = chip->cts_low ? 0x1c : 0x3c, off = chip->cts_low ? 0x24 : 0x04;
	const unsigned want = UDI_X_SERIAL_CTS | UDI_X_SERIAL_DCD | (chip->dsr ? UDI_X_SERIAL_DSR : 0);

	qt_check(wr(1, 5) == 0xea, "DTR and RTS are on");
	qt_check(control(1, UDI_X_SERIAL_CTRL_SET_MODEM, UDI_X_SERIAL_RTS) == UDI_OK && QT_WAIT(wr(1, 5) == 0x6a, 10),
		 "DTR goes off");
	qt_check(control(1, UDI_X_SERIAL_CTRL_SET_MODEM, UDI_X_SERIAL_DTR) == UDI_OK && QT_WAIT(wr(1, 5) == 0xe8, 10) &&
		 wr(0, 5) == 0xea, "DTR comes back and RTS goes off, on this channel only");
	inject(1, off, ~0u);
	qt_run(45000);
	qt_serial_flags(port[1]);
	qt_check(modem(1) == UDI_X_SERIAL_DTR, "no input is asserted");
	inject(1, on, ~0u);
	qt_run(45000);
	qt_check(modem(1) == (UDI_X_SERIAL_DTR | want) && (qt_serial_flags(port[1]) & UDI_X_SERIAL_RX_MODEM),
		 "all are: 0x%x", modem(1));
	inject(1, 0, 0);
	control(1, UDI_X_SERIAL_CTRL_SET_MODEM, UDI_X_SERIAL_RTS | UDI_X_SERIAL_DTR);
	qt_run(45000);
}

static void flow(void)
{
	static const struct mk_serial_line rts = { 9600, 8, NONE, STOP_1, RTS_CTS, 200, 50 },
		xon = { 9600, 8, NONE, STOP_1, XON_XOFF, 200, 50 };
	static uint8_t want[4096], got[4096];
	const struct mk_serial_tx *tx = qt_serial_tx(port[1]);
	const uint32_t cts_on = chip->cts_low ? 0x04 : 0x24, cts_off = chip->cts_low ? 0x24 : 0x04;
	size_t i, sent;
	unsigned aborted;
	uint8_t c = 0;

	for (i = 0; i < sizeof want; i++)
		want[i] = (uint8_t)(0x20 + i % 95 + i / 95 % 32);

	/* CTS off holds the output, and the interrupt at its change is lost. */
	set_line(1, &rts);
	inject(1, cts_off, ~0u);
	qt_run(45000);
	put(1, want, 100);
	qt_run(100000);
	qt_check(!qt_available("b") && tx->waiting, "without CTS the output waits");
	inject(1, cts_on, 60);
	qt_check(qt_receive("b", got, 1, 100) == 1, "and goes on with it");
	inject(1, 0, 0);
	set_line(1, &plain);
	qt_check(qt_receive("b", got + 1, 99, 1000) == 99 && !memcmp(got, want, 100), "nothing is lost");

	/* Nobody reads: the client's and the driver's buffers fill. The far end
	 * stops when RTS goes off. */
	set_line(1, &rts);
	for (sent = 0; sent < sizeof want && (wr(1, 5) & 2); sent += 64) {
		qt_send("b", want + sent, 64);
		qt_run(1000);
	}
	qt_check(sent < sizeof want && !(modem(1) & UDI_X_SERIAL_RTS), "RTS goes off after %zu bytes", sent);
	qt_check(take(1, got, sent, 1000) == sent && !memcmp(got, want, sent) && !counters(1).sw_overruns &&
		 QT_WAIT(wr(1, 5) & 2, 100), "RTS is on again when they are read, and none is lost");

	qt_check(set_line(1, &xon) == UDI_OK, "XON and XOFF");
	for (sent = 0; sent < sizeof want && !qt_available("b"); sent += 64) {
		qt_send("b", want + sent, 64);
		qt_run(1000);
	}
	qt_check(qt_receive("b", &c, 1, 100) == 1 && c == 0x13, "XOFF comes after %zu bytes", sent);
	qt_check(take(1, got, sent, 1000) == sent && !memcmp(got, want, sent) && qt_receive("b", &c, 1, 100) == 1 &&
		 c == 0x11 && !counters(1).sw_overruns, "XON when they are read, and none is lost");

	qt_send("b", "\x13", 1);
	qt_run(30000);
	put(1, want, 300);
	qt_run(100000);
	qt_check(!qt_available("b") && tx->waiting && line_works(0), "XOFF from the far end holds the output");
	qt_check(control(1, UDI_X_SERIAL_CTRL_SEND_XCHAR, 0) == UDI_OK && qt_receive("b", &c, 1, 100) == 1 && !c,
		 "a priority character passes, even a zero");
	qt_send("b", "\x11", 1);
	qt_check(qt_receive("b", got, 300, 1000) == 300 && !memcmp(got, want, 300) && !qt_serial_read(port[1], &c, 1),
		 "XON releases it, and neither is delivered");

	/* DRAIN waits for held output until FLUSH, which does not queue behind it. */
	qt_send("b", "\x13", 1);
	qt_run(30000);
	put(1, want, 300);
	aborted = tx->aborted;
	qt_check(control(1, UDI_X_SERIAL_CTRL_DRAIN, 50) == UDI_STAT_TIMEOUT, "DRAIN times out");
	qt_serial_ctrl(port[1], 0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	qt_run(100000);
	qt_check(!qt_serial_reply(port[1], 0) && tx->waiting, "or waits");
	qt_serial_ctrl(port[1], 1, UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_TX);
	qt_check(answer(1, 1, 1000)->status == UDI_OK && answer(1, 0, 1000)->status == UDI_STAT_ABORTED && !tx->waiting &&
		 tx->aborted > aborted, "FLUSH returns the output and ends DRAIN");

	/* The driver acts on an abort after 1 ms. By then the request is back and
	 * in use again, which the abort was not for. */
	put(1, want, 300);
	qt_serial_ctrl(port[1], 0, UDI_X_SERIAL_CTRL_DRAIN, 0);
	qt_run(5000);
	qt_check(!qt_serial_reply(port[1], 0) && !qt_serial_abort(port[1], 0), "DRAIN is aborted");
	qt_serial_ctrl(port[1], 1, UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_TX);
	qt_run(100);
	qt_check(qt_serial_reply(port[1], 0) && qt_serial_write(port[1], want, 300) == 300 &&
		 !qt_serial_ctrl(port[1], 0, UDI_X_SERIAL_CTRL_DRAIN, 0), "but FLUSH ends it first, and a new one begins");
	qt_run(50000);
	qt_check(!qt_serial_reply(port[1], 0), "which goes on");
	qt_check(!qt_serial_abort(port[1], 0) && answer(1, 0, 10)->status == UDI_STAT_ABORTED && tx->waiting,
		 "until it is aborted itself");
	control(1, UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_TX);
	qt_check(set_line(1, &plain) == UDI_OK && control(1, UDI_X_SERIAL_CTRL_DRAIN, 1000) == UDI_OK && line_works(1),
		 "without flow control DRAIN ends");
}

/* The client of one channel leaves and comes back while the other works. */
static void rebind(void)
{
	static uint8_t want[2000], got[2000];
	uint8_t c;

	qt_serial_ctrl(port[0], 0, UDI_X_SERIAL_CTRL_BREAK, 10000);
	QT_WAIT(wr(0, 5) == 0xfa, 50);
	qt_pattern(want, sizeof want, 77);
	put(1, want, sizeof want);
	qt_serial_unbind(port[0]);
	qt_check(answer(0, 0, 50)->status == UDI_STAT_TERMINATED && QT_WAIT(!qt_serial_bound(port[0]), 100) &&
		 wr(0, 5) == 0x68 && wr(0, 1) == 0 && wr(0, 15) == 0 && wr(0, 3) == 0xc0,
		 "unbinding ends a break and turns the receiver, modem lines and interrupts off");
	qt_check(qt_receive("b", got, sizeof got, 1000) == sizeof got && !memcmp(got, want, sizeof got) && line_works(1),
		 "the other channel goes on");
	qt_check(!qt_serial_bind(port[0]) && QT_WAIT(qt_serial_bound(port[0]), 1000) && QT_WAIT(wr(0, 3) == 0xc1, 100),
		 "the client binds again");
	qt_check(line_works(0) && !qt_serial_read(port[0], &c, 1), "and the line works");
}

/* The status stays at "transmitter full, receiver empty" on one channel, still
 * with the model's break, which would interrupt if the driver did not see it. */
static void unbind(void)
{
	const struct mk_serial_tx *tx = qt_serial_tx(port[1]);
	static const uint8_t bytes[1000];
	unsigned waiting, before = tx->terminated;
	unsigned long interrupts;

	inject(1, 0x80, ~0u);
	qt_serial_write(port[1], bytes, sizeof bytes);
	qt_serial_ctrl(port[0], 0, UDI_X_SERIAL_CTRL_BREAK, 5000);
	qt_run(50000);
	interrupts = qt_interrupts(NULL);
	qt_run(200000);
	interrupts = qt_interrupts(NULL) - interrupts;
	waiting = tx->waiting;
	qt_check(waiting == 1000 / qt_serial_info(port[1])->max_xfer + 1 && interrupts < 100,
		 "%u requests wait for the transmitter, with %lu interrupts", waiting, interrupts);
	qt_unbind("z8530");
	qt_check(!tx->waiting && tx->terminated == before + waiting && !tx->failed &&
		 qt_serial_reply(port[0], 0) && qt_serial_reply(port[0], 0)->status == UDI_STAT_TERMINATED,
		 "unbinding returned them, and the break on the other channel");
	inject(1, 0, 0);
	qt_check(!wr(0, 1) && !wr(1, 1) && !wr(0, 3) && !wr(1, 3) && !(wr(0, 9) & 8) && !(wr(0, 5) & 0x92) &&
		 !(wr(1, 5) & 0x92), "receivers, modem lines and interrupts are off");
	qt_rescan();
	qt_check(QT_WAIT(qt_serial_bound(port[0]) && qt_serial_bound(port[1]), 1000) && line_works(0) && line_works(1),
		 "bound again, both lines work");

	/* SUSPEND holds a break, and there is no RESUME. */
	qt_serial_ctrl(port[0], 0, UDI_X_SERIAL_CTRL_BREAK, 5000);
	qt_check(QT_WAIT(wr(0, 5) == 0xfa, 50) && qt_serial_power(port[0], 0) == UDI_OK, "suspended during a break");
	qt_unbind("z8530");
	qt_check(qt_serial_reply(port[0], 0) && qt_serial_reply(port[0], 0)->status == UDI_STAT_TERMINATED &&
		 !(wr(0, 5) & 0x92) && !(wr(1, 5) & 0x92), "unbinding ends it and turns the modem lines off");
	qt_rescan();
	qt_check(QT_WAIT(qt_serial_bound(port[0]) && qt_serial_bound(port[1]), 1000) && line_works(0) && line_works(1),
		 "and both lines work after that");
}

static void run(void)
{
	if (!ready())
		return;
	lines();
	data();
	narrow();
	modem_lines();
	flow();
	breaks();
	errors();
	rebind();
	unbind();
}

/* ---- keyboard and mouse ---------------------------------------------------------- */

static void send(const char *events)
{
	qt_qmp("{\"execute\": \"input-send-event\", \"arguments\": {\"events\": [%s]}}", events);
}

static void key(const char *name, bool down)
{
	char event[160];

	snprintf(event, sizeof event, "{\"type\": \"key\", \"data\": {\"down\": %s, "
		 "\"key\": {\"type\": \"qcode\", \"data\": \"%s\"}}}", down ? "true" : "false", name);
	send(event);
}

static void button(const char *name, bool down)
{
	char event[160];

	snprintf(event, sizeof event, "{\"type\": \"btn\", \"data\": {\"down\": %s, \"button\": \"%s\"}}",
		 down ? "true" : "false", name);
	send(event);
}

static void move(int x, int y)
{
	char events[256];

	snprintf(events, sizeof events, "{\"type\": \"rel\", \"data\": {\"axis\": \"x\", \"value\": %d}}, "
		 "{\"type\": \"rel\", \"data\": {\"axis\": \"y\", \"value\": %d}}", x, y);
	send(events);
}

/* The next event is a key or button at this level. */
static bool next_is(enum qt_input_device from, unsigned usage, int value)
{
	struct qt_input e;

	return QT_WAIT(qt_input_read(from, &e), 15) && e.page == (from == QT_KEYBOARD ? 7 : 9) && e.usage == usage &&
	       e.value == value && e.flags == 0;
}

static bool nothing_more(enum qt_input_device from)
{
	struct qt_input e;

	return !QT_WAIT(qt_input_read(from, &e), 50);
}

static bool press(const char *name, unsigned usage)
{
	bool ok;

	key(name, true);
	ok = next_is(QT_KEYBOARD, usage, 1);
	key(name, false);
	return next_is(QT_KEYBOARD, usage, 0) && ok;
}

/* HID usages by the names of the keys. The keys on the
 * left of a Sun keyboard have the names there that they have on it, but for
 * Props (Menu), Front (Select) and Open (Execute). */
static const struct { const char *name; unsigned usage; } keys[] = {
	{ "a", 0x04 }, { "b", 0x05 }, { "c", 0x06 }, { "d", 0x07 }, { "e", 0x08 }, { "f", 0x09 }, { "g", 0x0a },
	{ "h", 0x0b }, { "i", 0x0c }, { "j", 0x0d }, { "k", 0x0e }, { "l", 0x0f }, { "m", 0x10 }, { "n", 0x11 },
	{ "o", 0x12 }, { "p", 0x13 }, { "q", 0x14 }, { "r", 0x15 }, { "s", 0x16 }, { "t", 0x17 }, { "u", 0x18 },
	{ "v", 0x19 }, { "w", 0x1a }, { "x", 0x1b }, { "y", 0x1c }, { "z", 0x1d }, { "1", 0x1e }, { "2", 0x1f },
	{ "3", 0x20 }, { "4", 0x21 }, { "5", 0x22 }, { "6", 0x23 }, { "7", 0x24 }, { "8", 0x25 }, { "9", 0x26 },
	{ "0", 0x27 }, { "ret", 0x28 }, { "esc", 0x29 }, { "backspace", 0x2a }, { "tab", 0x2b }, { "spc", 0x2c },
	{ "minus", 0x2d }, { "equal", 0x2e }, { "bracket_left", 0x2f }, { "bracket_right", 0x30 },
	{ "backslash", 0x31 }, { "semicolon", 0x33 }, { "apostrophe", 0x34 }, { "grave_accent", 0x35 },
	{ "comma", 0x36 }, { "dot", 0x37 }, { "slash", 0x38 }, { "f1", 0x3a }, { "f2", 0x3b }, { "f3", 0x3c },
	{ "f4", 0x3d }, { "f5", 0x3e }, { "f6", 0x3f }, { "f7", 0x40 }, { "f8", 0x41 }, { "f9", 0x42 },
	{ "f10", 0x43 }, { "f11", 0x44 }, { "f12", 0x45 }, { "print", 0x46 }, { "scroll_lock", 0x47 },
	{ "pause", 0x48 }, { "insert", 0x49 }, { "home", 0x4a }, { "pgup", 0x4b }, { "delete", 0x4c },
	{ "end", 0x4d }, { "pgdn", 0x4e }, { "right", 0x4f }, { "left", 0x50 }, { "down", 0x51 }, { "up", 0x52 },
	{ "kp_divide", 0x54 }, { "kp_multiply", 0x55 }, { "kp_subtract", 0x56 }, { "kp_add", 0x57 },
	{ "kp_enter", 0x58 }, { "kp_1", 0x59 }, { "kp_2", 0x5a }, { "kp_3", 0x5b }, { "kp_4", 0x5c },
	{ "kp_5", 0x5d }, { "kp_6", 0x5e }, { "kp_7", 0x5f }, { "kp_8", 0x60 }, { "kp_9", 0x61 }, { "kp_0", 0x62 },
	{ "kp_decimal", 0x63 }, { "less", 0x64 }, { "compose", 0x65 }, { "open", 0x74 }, { "help", 0x75 },
	{ "props", 0x76 }, { "front", 0x77 }, { "stop", 0x78 }, { "again", 0x79 }, { "undo", 0x7a }, { "cut", 0x7b },
	{ "copy", 0x7c }, { "paste", 0x7d }, { "find", 0x7e }, { "ctrl", 0xe0 }, { "shift", 0xe1 }, { "alt", 0xe2 }, { "meta_l", 0xe3 },
	{ "shift_r", 0xe5 }, { "alt_r", 0xe6 }, { "meta_r", 0xe7 },
};
#define N_KEYS (sizeof keys / sizeof *keys)

static bool input_ready(void)
{
	return qt_check(QT_WAIT(qt_input_info(QT_KEYBOARD) && qt_input_info(QT_MOUSE), 1000),
			"a keyboard and a mouse are bound");
}

static void type(void)
{
	unsigned long interrupts = qt_interrupts("keyboard");
	unsigned i, good = 0, batches;
	struct qt_input e;
	bool ok;

	for (i = 0; i < N_KEYS; i++) {
		if (press(qt_fault("other-key") && !strcmp(keys[i].name, "k") ? "j" : keys[i].name, keys[i].usage))
			good++;
		else {
			qt_check(false, "key %s is usage 0x%x", keys[i].name, keys[i].usage);
			while (qt_input_read(QT_KEYBOARD, &e))
				qt_log("  usage 0x%x = %d", e.usage, e.value);
		}
	}
	interrupts = qt_interrupts("keyboard") - interrupts;
	qt_check(good == N_KEYS && interrupts >= 2 * N_KEYS,
		 "%u of %u keys report the usage of their name, down and up, with %lu interrupts", good, (unsigned)N_KEYS,
		 interrupts);

	/* The model has no codes for these. */
	for (i = good = 0; i < 3; i++) {
		static const struct { uint8_t code; unsigned usage; } audio[] = { { 0x2d, 0x7f }, { 0x04, 0x80 }, { 0x02, 0x81 } };

		qt_inject("keyboard", 0, 6, audio[i].code, 1);
		key("a", true);
		good += next_is(QT_KEYBOARD, audio[i].usage, 1);
		qt_inject("keyboard", 0, 6, audio[i].code | 0x80, 1);
		key("a", false);
		good += next_is(QT_KEYBOARD, audio[i].usage, 0);
	}
	qt_check(good == 6, "so do the codes for Mute and the volume");

	/* The model's Caps Lock and Num Lock stay down until the second press. */
	key("caps_lock", true);
	key("num_lock", true);
	ok = next_is(QT_KEYBOARD, 0x39, 1) && next_is(QT_KEYBOARD, 0x53, 1);
	key("caps_lock", false);
	key("num_lock", false);
	ok &= nothing_more(QT_KEYBOARD);
	key("caps_lock", true);
	key("caps_lock", false);
	key("num_lock", true);
	key("num_lock", false);
	qt_check(ok && next_is(QT_KEYBOARD, 0x39, 0) && next_is(QT_KEYBOARD, 0x53, 0), "Caps Lock and Num Lock");

	for (i = 0, ok = true; i < 10; i++) {
		key(keys[i].name, true);
		ok &= next_is(QT_KEYBOARD, keys[i].usage, 1);
	}
	for (i = 0; i < 20; i++)
		key("j", true);
	ok &= nothing_more(QT_KEYBOARD);
	for (i = 10; i-- > 0; ) {
		key(keys[i].name, false);
		ok &= next_is(QT_KEYBOARD, keys[i].usage, 0);
	}
	qt_check(ok && nothing_more(QT_KEYBOARD), "ten keys at once, and repeats of one are not reported");

	/* More changes than the driver has event control blocks, while the client
	 * keeps them. */
	qt_check(!qt_input_flags(QT_KEYBOARD), "nothing was lost so far");
	qt_input_hold(QT_KEYBOARD, 1);
	for (i = 0; i < 26; i++) {
		key(keys[i].name, true);
		qt_run(1000);
	}
	for (i = 0; i < 25; i++)
		key(keys[i].name, false);
	qt_run(5000);
	batches = qt_input_held(QT_KEYBOARD);
	for (good = 0; qt_input_read(QT_KEYBOARD, &e); good++)
		;
	qt_input_hold(QT_KEYBOARD, 0);
	qt_run(20000);
	while (qt_input_read(QT_KEYBOARD, &e))
		good += e.value ? 1 : 100;
	qt_check(batches == 8 && good == 8 + 800 + 1 && qt_input_flags(QT_KEYBOARD) == UDI_X_INPUT_DROPPED,
		 "a client that keeps the events gets %u, and later only what is different then", batches);
	key("z", false);
	qt_check(next_is(QT_KEYBOARD, 0x1d, 0) && nothing_more(QT_KEYBOARD), "no key is stuck");
}

struct motion { int x, y; bool ok; };

/* The sum of all motion that arrives. */
static struct motion motion(void)
{
	struct motion m = { .ok = true };
	struct qt_input e;

	while (QT_WAIT(qt_input_read(QT_MOUSE, &e), 15)) {
		m.ok &= e.page == 1 && e.flags == UDI_X_INPUT_REL && e.value && (e.usage == 0x30 || e.usage == 0x31);
		*(e.usage == 0x30 ? &m.x : &m.y) += e.value;
	}
	return m;
}

static void mouse(void)
{
	/* The model sends at most 127 in a packet and keeps the rest. */
	static const struct { int x, y; } moves[] = {
		{ 1, 0 }, { 0, 1 }, { -1, 0 }, { 0, -1 }, { 5, -3 }, { -6, 10 }, { 127, 127 }, { -127, -127 },
	};
	static const struct { const char *name; unsigned usage; } buttons[] = {
		{ "left", 1 }, { "right", 2 }, { "middle", 3 },
	};
	struct motion m;
	unsigned i, good = 0;

	for (i = 0; i < sizeof moves / sizeof *moves; i++) {
		move(moves[i].x + (qt_fault("other-motion") && i == 4), moves[i].y);
		m = motion();
		if (m.ok && m.x == moves[i].x && m.y == moves[i].y)
			good++;
		else
			qt_check(false, "motion by %d, %d arrives as %d, %d", moves[i].x, moves[i].y, m.x, m.y);
	}
	qt_check(good == i, "%u motions arrive as they were made", good);
	for (i = good = 0; i < 3; i++) {
		button(buttons[i].name, true);
		good += next_is(QT_MOUSE, buttons[i].usage, 1);
	}
	for (i = 0; i < 3; i++) {
		button(buttons[i].name, false);
		good += next_is(QT_MOUSE, buttons[i].usage, 0);
	}
	qt_check(good == 6 && nothing_more(QT_MOUSE), "three buttons, down together");

	qt_input_hold(QT_MOUSE, 1);
	for (i = 0; i < 50; i++) {
		move(3, -2);
		qt_run(1000);
	}
	i = qt_input_held(QT_MOUSE);
	qt_input_hold(QT_MOUSE, 0);
	m = motion();
	qt_check(i == 8 && m.ok && m.x == 150 && m.y == -100 && qt_input_flags(QT_MOUSE) == UDI_X_INPUT_DROPPED,
		 "50 motions for a client that keeps the events add up to %d, %d", m.x, m.y);

	/* A packet without its end, then a pause. */
	qt_inject("keyboard", 0, 2, 0x80, 2);
	move(1, 1);
	qt_run(200000);
	(void)motion();
	move(4, 4);
	m = motion();
	qt_check(m.x == 4 && m.y == 4, "after a broken packet the next one counts");

	/* At another rate the bytes are broken, or look like a break. */
	look();
	i = (unsigned)constant(1);
	qt_inject("keyboard", 0, 0, 0x45, 3);
	move(1, 1);
	qt_run(200000);
	(void)motion();
	good = constant(1);
	qt_check(i == 4915200 / 32 / 4800 - 2 && good == 4915200 / 32 / 9600 - 2,
		 "a framing error: the driver tries 9600 baud in place of 4800");
	move(6, 7);
	m = motion();
	qt_check(m.x == 6 && m.y == 7, "and the mouse works");
}

static unsigned long input_control(enum qt_input_device to, unsigned op, unsigned argument)
{
	unsigned long status;

	if (qt_input_control(to, op, argument) || !QT_WAIT(qt_input_controlled(to, &status), 2000))
		qt_fatal("a request is not answered");
	return status;
}

/* The keyboard has Num Lock in bit 0, Compose in 1, Scroll Lock in 2 and Caps
 * Lock in 3. */
static unsigned sun_leds(unsigned hid)
{
	return (hid & UDI_X_INPUT_LED_NUM_LOCK ? 1 : 0) | (hid & UDI_X_INPUT_LED_COMPOSE ? 2 : 0) |
	       (hid & UDI_X_INPUT_LED_SCROLL_LOCK ? 4 : 0) | (hid & UDI_X_INPUT_LED_CAPS_LOCK ? 8 : 0);
}

static bool commands_are(unsigned n, const unsigned *want)
{
	bool ok;

	look();
	ok = seen.commands == n && (!n || !memcmp(seen.command, want, n * sizeof *want));
	seen.commands = 0;
	return ok;
}

static void leds(void)
{
	unsigned i, good = 0;
	unsigned long status;
	bool ok;

	look();
	seen.commands = 0;
	for (i = 1; i <= 16; i++) {
		unsigned want = i % 16, ask = want == 1 && qt_fault("other-led") ? 2 : want;

		good += input_control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, ask) == UDI_OK &&
			commands_are(2, (unsigned[]){ 14, sun_leds(want) });
	}
	qt_check(good == 16, "%u of 16 settings of the LEDs reach the keyboard", good);
	qt_check(input_control(QT_KEYBOARD, UDI_X_INPUT_CTRL_GET_STATE, 0) == UDI_STAT_NOT_SUPPORTED &&
		 input_control(QT_MOUSE, UDI_X_INPUT_CTRL_SET_LEDS, 1) == UDI_STAT_NOT_SUPPORTED && commands_are(0, NULL),
		 "other requests, and LEDs of a mouse, are refused");

	/* The transmitter is full: one is on its way and eight wait. */
	qt_inject("keyboard", 0, 4, 0, ~0u);
	for (i = 0; i < 10; i++)
		qt_input_control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, i);
	ok = QT_WAIT(qt_input_controlled(QT_KEYBOARD, &status), 100) && status == UDI_STAT_BUSY &&
	     !QT_WAIT(qt_input_controlled(QT_KEYBOARD, &status), 100) && commands_are(0, NULL);
	qt_inject("keyboard", 0, 4, 0, 0);
	for (i = good = 0; i < 9 && QT_WAIT(qt_input_controlled(QT_KEYBOARD, &status), 1000); i++)
		good += status == UDI_OK;
	look();
	qt_check(ok && good == 9 && seen.commands == 18 && seen.command[17] == sun_leds(8),
		 "nine requests at once are done in order, a tenth is refused");
	qt_inject("keyboard", 0, 4, 0, ~0u);
	status = input_control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, 5);
	qt_inject("keyboard", 0, 4, 0, 0);
	qt_check(status == UDI_STAT_TIMEOUT && input_control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, 6) == UDI_OK,
		 "a transmitter that is stuck: timeout, then it works again");

	/* FF and a type in place of a key's codes, as after plugging it in. */
	key("shift", true);
	ok = next_is(QT_KEYBOARD, 0xe1, 1);
	look();
	seen.commands = 0;
	qt_inject("keyboard", 0, 6, 0xff, 1);
	key("s", true);
	qt_run(1000);
	qt_inject("keyboard", 0, 6, 0x05, 1);
	key("s", false);
	qt_check(ok && next_is(QT_KEYBOARD, 0xe1, 0) && qt_input_flags(QT_KEYBOARD) == UDI_X_INPUT_STATE_LOST &&
		 commands_are(3, (unsigned[]){ 14, sun_leds(6), 11 }),
		 "a keyboard that restarts: the keys are released, the client is told, and it gets its LEDs back");
	qt_check(press("t", 0x17), "and it works");
}

/* Unbind with a client that keeps events, with a key down, and with LED
 * requests that wait. */
static void input_unbind(void)
{
	unsigned i, terminated = 0, ended = 0;
	unsigned long status, interrupts;
	struct qt_input e;

	key("a", true);
	qt_check(next_is(QT_KEYBOARD, 4, 1), "a key is down");
	qt_input_hold(QT_KEYBOARD, 1);
	key("b", true);
	qt_input_hold(QT_MOUSE, 1);
	move(1, 1);
	qt_run(2000);
	qt_inject("keyboard", 0, 4, 0, ~0u);
	for (i = 0; i < 5; i++)
		qt_input_control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, i);
	qt_run(20000);
	qt_check(!qt_input_controlled(QT_KEYBOARD, &status) && qt_input_held(QT_KEYBOARD) == 1 &&
		 qt_input_held(QT_MOUSE) == 1, "five LED requests and two events are under way");
	qt_unbind("z8530");
	while (qt_input_controlled(QT_KEYBOARD, &status)) {
		ended++;
		terminated += status == UDI_STAT_TERMINATED;
	}
	qt_check(ended == 5 && terminated == 5, "unbinding returns %u of 5 requests as terminated", terminated);
	qt_inject("keyboard", 0, 4, 0, 0);
	interrupts = qt_interrupts(NULL);
	key("a", false);
	key("b", false);
	move(9, 9);
	qt_run(20000);
	qt_check(qt_interrupts(NULL) == interrupts, "the chip stays quiet");
	qt_rescan();
	if (!input_ready())
		return;
	qt_run(50000);
	while (qt_input_read(QT_KEYBOARD, &e) || qt_input_read(QT_MOUSE, &e))
		;
	qt_check(press("d", 7) && nothing_more(QT_KEYBOARD), "bound again, the keyboard works");
	move(7, 8);
	qt_check(motion().x == 7, "and the mouse");
}

static void input(void)
{
	const struct qt_input_info *k, *m;

	if (!input_ready())
		return;
	k = qt_input_info(QT_KEYBOARD);
	m = qt_input_info(QT_MOUSE);
	qt_check(k->kinds == UDI_X_INPUT_KIND_KEYBOARD && k->leds == 15 && m->kinds == UDI_X_INPUT_KIND_POINTER &&
		 m->buttons == 3 && !m->leds, "a keyboard with four LEDs and a mouse with three buttons");
	qt_run(50000);
	qt_check(commands_are(4, (unsigned[]){ 1, 14, 0, 11 }), "the keyboard was reset, and its LEDs and click are off");
	qt_check(constant(0) == 4915200 / 32 / 1200 - 2, "it runs at 1200 baud");
	type();
	mouse();
	leds();
	input_unbind();
}

/* Both chips of the board at the same time. */
static void both(void)
{
	static uint8_t want[4000], got[4000];
	size_t n = 0, sent = 0;
	unsigned i = 0, good = 0;

	if (!ready() || !input_ready())
		return;
	qt_check(qt_bound("z8530") == 2, "two instances");
	qt_pattern(want, sizeof want, 5);
	while (n < sizeof want && i < 40) {
		sent += qt_serial_write(port[i % 2], want + sent, 100);
		n += qt_receive(names[i % 2], got + n, 100, 100);
		good += press(keys[i].name, keys[i].usage);
		move((int)i + 1, 0);
		good += motion().x == (int)i + 1;
		i++;
	}
	qt_check(sent == sizeof want && n == sent && !memcmp(got, want, n) && good == 80,
		 "%zu bytes, 40 keys and 40 motions", n);
	/* One for each of the 40 bursts, unless the driver's 20 ms timer falls into
	 * it and serves the transmitter first. */
	qt_check(qt_interrupts("serial") >= 30 && qt_interrupts("keyboard") >= 120, "%lu and %lu interrupts",
		 qt_interrupts("serial"), qt_interrupts("keyboard"));
}

/* ---- SUSPEND and RESUME ----------------------------------------------------------- */

static void suspend(void)
{
	static const struct mk_serial_line odd = { 1200, 7, ODD, STOP_2, 0, 0, 0 };
	unsigned long interrupts;
	unsigned long status;
	uint8_t got[8];
	unsigned tc;
	bool ok;

	if (!ready() || !input_ready())
		return;
	set_line(0, &odd);
	tc = constant(0);
	qt_check(line_works(0) && line_works(1), "both lines work");
	key("shift", true);
	qt_check(next_is(QT_KEYBOARD, 0xe1, 1), "a key is down");
	qt_serial_flags(port[0]);
	qt_input_flags(QT_KEYBOARD);
	ok = qt_fault("no-suspend") || qt_serial_power(port[0], 0) == UDI_OK;
	ok &= qt_input_power(QT_KEYBOARD, 0) == UDI_OK;
	qt_check(ok && !wr(0, 1) && !wr(1, 1) && !(wr(0, 3) & 1) && !(wr(1, 3) & 1),
		 "SUSPEND turns the receivers and interrupts off");
	interrupts = qt_interrupts(NULL);
	put(0, "wait", 4);
	key("shift", false);
	qt_input_control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, 1);
	qt_run(500000);
	qt_check(!qt_available("a") && nothing_more(QT_KEYBOARD) && !qt_input_controlled(QT_KEYBOARD, &status) &&
		 qt_interrupts(NULL) == interrupts, "output, keys and a request for the LEDs wait, without interrupts");
	seen.commands = 0;
	/* As if the power had been off. */
	qt_write(sun_serial.regs[0].base + 4, 1, QT_BIG, 12);
	qt_write(sun_serial.regs[0].base + 4, 1, QT_BIG, 0);
	qt_check(qt_serial_power(port[0], 1) == UDI_OK && qt_receive("a", got, 4, 100) == 4 && !memcmp(got, "wait", 4),
		 "RESUME: the output goes on");
	qt_check(constant(0) == tc && wr(0, 4) == 0x4d && line_works(0) && line_works(1) &&
		 (qt_serial_flags(port[0]) & UDI_X_SERIAL_RX_STATE_LOST), "with the same settings, and the client is told");
	qt_check(qt_input_power(QT_KEYBOARD, 1) == UDI_OK, "RESUME of the keyboard");
	qt_check(next_is(QT_KEYBOARD, 0xe1, 0) && qt_input_flags(QT_KEYBOARD) == UDI_X_INPUT_STATE_LOST,
		 "the keys are released");
	qt_check(QT_WAIT(qt_input_controlled(QT_KEYBOARD, &status), 1000) && status == UDI_OK && press("q", 0x14),
		 "the LEDs are set, and the keyboard works");

	/* Unbind while suspended, with output that waits. */
	qt_serial_power(port[0], 0);
	qt_input_power(QT_KEYBOARD, 0);
	put(0, "lost", 4);
	qt_input_control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, 2);
	qt_run(5000);
	qt_unbind("z8530");
	qt_check(!qt_available("a") && qt_serial_tx(port[0])->terminated == 1 &&
		 qt_input_controlled(QT_KEYBOARD, &status) && status == UDI_STAT_TERMINATED,
		 "unbinding while suspended returns both");
	qt_rescan();
	qt_check(QT_WAIT(qt_serial_bound(port[0]) && qt_input_info(QT_KEYBOARD), 1000) && line_works(0),
		 "bound again, it works");

	/* The chip does not come back from its sleep. */
	qt_serial_flags(port[0]);
	qt_serial_power(port[0], 0);
	put(0, "lost", 4);
	inject(0, 0xff, ~0u);
	qt_serial_power(port[0], 1);
	qt_run(50000);
	status = qt_serial_flags(port[0]);
	qt_check(status == UDI_X_SERIAL_RX_GONE && qt_serial_tx(port[0])->failed == 1 && !qt_available("a"),
		 "a chip that RESUME does not find is reported gone, as the last thing: 0x%lx", status);
	qt_unbind("z8530");
}

/* ---- hardware that is not there ------------------------------------------------------ */

/* A device that is no longer there reads as all ones. */
static void gone(void)
{
	static const uint8_t bytes[200];
	const struct mk_serial_tx *tx;
	unsigned long status;

	if (!ready() || !input_ready())
		return;
	tx = qt_serial_tx(port[1]);
	inject(0, 0xff, ~0u);
	qt_serial_write(port[1], bytes, sizeof bytes);
	qt_check(QT_WAIT(qt_serial_flags(port[1]) & UDI_X_SERIAL_RX_GONE, 100) && tx->failed == 4 && !tx->waiting &&
		 QT_WAIT(qt_serial_flags(port[0]) & UDI_X_SERIAL_RX_GONE, 100),
		 "both channels are reported gone, with %u failed requests", tx->failed);
	qt_check(control(0, UDI_X_SERIAL_CTRL_DRAIN, 0) == UDI_STAT_NOT_RESPONDING, "later requests fail as well");
	qt_inject("keyboard", 0, 4, 0xff, ~0u);
	key("a", true);
	qt_run(50000);
	qt_check(qt_input_flags(QT_KEYBOARD) & qt_input_flags(QT_MOUSE) & UDI_X_INPUT_GONE &&
		 !qt_input_control(QT_KEYBOARD, UDI_X_INPUT_CTRL_SET_LEDS, 1) &&
		 QT_WAIT(qt_input_controlled(QT_KEYBOARD, &status), 100) && status == UDI_STAT_NOT_RESPONDING,
		 "so are the keyboard and the mouse");
	qt_unclaimed();			/* nobody can turn its interrupt off */
	qt_hold_interrupts(true);
	qt_unbind("z8530");
}

/* What the driver must not bind to. */
static const struct qt_device no_chip = {	/* the floppy controller */
	.name = "none", .compatible = { "zs" }, CHIP(0x71400000, 8), .irqs = { QT_LINE(22) },
	.attrs = { CLOCK(4915200) },
}, small_window = {
	.name = "small", .compatible = { "zs" }, CHIP(0x71000000, 4), .irqs = { QT_LINE(14) },
	.attrs = { CLOCK(4915200) },
}, slow_clock = {
	.name = "slow", .compatible = { "zs" }, CHIP(0x71000000, 8), .irqs = { QT_LINE(14) },
	.attrs = { CLOCK(32768) },
}, odd_clock = {				/* 9600 baud would be 3.7 % off */
	.name = "odd", .compatible = { "zs" }, CHIP(0x71000000, 8), .irqs = { QT_LINE(14) },
	.attrs = { CLOCK(3550000) },
}, no_interrupt = {
	.name = "polled", .compatible = { "zs" }, CHIP(0x71100000, 8),
};

static void refuse(void)
{
	if (!ready())
		return;
	qt_check(qt_bound("z8530") == 1, "of five devices only the one that is a Z8530, has a usable clock and all "
		 "registers is bound");
	qt_check(line_works(0) && line_works(1) && !qt_interrupts(NULL), "it works without an interrupt and a known clock");
}

/* ---- the cases ------------------------------------------------------------------------ */

#define LINES	"-chardev", "socket,id=line-a,fd={link:a}", "-chardev", "socket,id=line-b,fd={link:b}", \
		"-serial", "chardev:line-a", "-serial", "chardev:line-b"
#define TRACE	"-trace", "escc_mem_writeb_ctrl", "-trace", "escc_update_parameters", "-trace", "escc_kbd_command"
#define CASE(n, b, function, ...)						\
	{ .name = (n), .board = &(b), .devices = QT_DEVICES(__VA_ARGS__),	\
	  .links = { "a", "b" }, .args = QT_LIST(LINES, TRACE), .prepare = find_chip, .run = (function), \
	  .guest_errors = "the trace of the registers, which the test reads" }

const struct qt_case qt_cases[] = {
	CASE("ss5", ss5, run, &sun_serial),
	CASE("lx", lx, run, &sun_serial),
	CASE("mac99", mac99, run, &mac99_escc),
	CASE("g3beige", g3beige, run, &g3beige_escc),
	CASE("q800", q800, run, &q800_scc),
	CASE("next-cube", next_cube, run, &next_scc),
	CASE("keyboard", ss5, input, &sun_keyboard),
	CASE("both", lx, both, &sun_serial, &sun_keyboard),
	CASE("suspend", ss5, suspend, &sun_serial, &sun_keyboard),
	CASE("gone", ss5, gone, &sun_serial, &sun_keyboard),
	CASE("refuse", ss5, refuse, &no_interrupt, &no_chip, &small_window, &slow_clock, &odd_clock),
	{0}
};
