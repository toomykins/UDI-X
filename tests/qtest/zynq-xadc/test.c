/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_zynq_xadc on xilinx-zynq-a9. QEMU's converter measures nothing: its 128
 * registers keep what is written to them. The test writes them through the same
 * link as the driver, and works out itself what they mean. */
#include <string.h>
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include "boards/xilinx-zynq-a9.h"
#include "mk_gio.h"
#include "../../../drivers/common/hwmon/hwmon_gio.h"

#define CFG	0x00
#define INTSTS	0x04
#define INTMASK	0x08
#define MSTS	0x0c
#define CMDFIFO	0x10
#define RDFIFO	0x14
#define MCTL	0x18

#define CHANNELS 7
#define ANSWER	0x100		/* the interrupt */

static uint32_t reg(unsigned offset) { return (uint32_t)qt_read(ZYNQ_XADC + offset, 4, QT_LITTLE); }
static void poke(unsigned offset, uint32_t value) { qt_write(ZYNQ_XADC + offset, 4, QT_LITTLE, value); }

/* ---- the converter's registers, past the driver ------------------------------------ */

static uint32_t drain(void)
{
	uint32_t word = 0;

	while (!(reg(MSTS) & 0x100))
		word = reg(RDFIFO);
	return word;
}
static void set(unsigned r, unsigned value) { poke(CMDFIFO, 2u << 26 | r << 16 | value); drain(); }
static unsigned get(unsigned r)
{
	poke(CMDFIFO, 1u << 26 | r << 16);
	poke(CMDFIFO, 0);
	return drain();
}

/* The registers of each channel: value, upper and lower limit */
static const struct { unsigned value, high, low; } at[CHANNELS] = {
	{ 0x00, 0x50, 0 }, { 0x01, 0x51, 0x55 }, { 0x02, 0x52, 0x56 }, { 0x06, 0x58, 0x5c },
	{ 0x0d, 0x59, 0x5d }, { 0x0e, 0x5a, 0x5e }, { 0x0f, 0x5b, 0x5f },
};

/* What 16 bits mean, rounded to 0.001 degrees or V. The lower 4 are noise. A step
 * is 0.7 mV, so the checks leave no room for an error of one. */
static int meaning(unsigned channel, unsigned raw)
{
	double steps = raw >> 4;

	return channel ? (int)(steps * 3000 / 4096 + 0.5) : (int)(steps * 503975 / 4096 + 0.5) - 273150;
}

/* ---- requests ------------------------------------------------------------------------ */

static unsigned request(unsigned op, uint32_t channel, uint32_t limit, void *buf, unsigned long len)
{
	return mk_gio(0, op, (unsigned long)limit << 32 | channel, buf, len, 100);
}

struct reading { int value; uint32_t flags; unsigned status; };
static struct reading take(unsigned channel)
{
	int32_t w[2] = { 0x55555555, 0x55555555 };
	struct reading r;

	r.status = request(HWMON_GIO_OP_READ, channel, 0, w, 8);
	r.value = w[0];
	r.flags = (uint32_t)w[1];
	return r;
}
static unsigned limit(unsigned channel, uint32_t which, int *value) { return request(HWMON_GIO_OP_LIMIT, channel, which, value, 4); }
static unsigned set_limit(unsigned channel, uint32_t which, int value) { return request(HWMON_GIO_OP_SET_LIMIT, channel, which, &value, 4); }

static bool begin(void)
{
	return qt_check(qt_bound("zynq_xadc") == 1 && mk_gio_units() == 1 && mk_gio_size(0) == CHANNELS,
			"the driver and its client are bound, with %lu channels", mk_gio_size(0));
}

/* ---- cases ------------------------------------------------------------------------------ */

static void values(void)
{
	/* 41.7 degrees, 1.00, 1.80, 1.00, 1.00, 1.81 and 1.35 V, and then odd ones */
	static const unsigned raw[][CHANNELS] = {
		{ 0x9ff3, 0x5550, 0x9990, 0x5561, 0x554f, 0x9a80, 0x7333 },
		{ 0x8ab0, 0x0000, 0x0010, 0x8000, 0xffe0, 0xffef, 0x1230 },
		{ 0x0010, 0x7ff0, 0x4000, 0x000f, 0xaaa0, 0x5550, 0x0ff0 },
		{ 0xffe0, 0x0450, 0xc3d0, 0x9870, 0x3210, 0xfed0, 0x7650 },
	};
	unsigned i, c, right = 0, kinds = 0;
	unsigned long interrupts;
	uint64_t began;
	struct reading r;
	uint32_t w;

	if (!begin())
		return;
	/* 200 MHz / 4, the FIFO's level, both edges, the gap */
	qt_check(reg(CFG) == 0x80023114 && !reg(MCTL) && reg(INTMASK) == 0x3ff, "the link is on: %08x", reg(CFG));
	for (c = 0; c < CHANNELS; c++)
		kinds += request(HWMON_GIO_OP_CHANNEL, c, 0, &w, 4) == UDI_OK && w == (c ? 0x304u : 0x201u);
	qt_check(kinds == CHANNELS, "a temperature and %u voltages with their limits", kinds - 1);

	interrupts = qt_interrupts("xadc");
	began = qt_now();
	for (i = 0; i < sizeof raw / sizeof *raw; i++) {
		for (c = 0; c < CHANNELS; c++)
			set(at[c].value, raw[i][c] ^ (qt_fault("other-value") && i == 1 && c == 3 ? 0x10 : 0));
		for (c = CHANNELS; c-- > 0; ) {
			r = take(c);
			if (r.status == UDI_OK && !r.flags && r.value == meaning(c, raw[i][c]))
				right++;
			else
				qt_log("channel %u: status %u, %d instead of %d, flags %u", c, r.status, r.value,
				       meaning(c, raw[i][c]), r.flags);
			if (!i)
				qt_log("channel %u: %d", c, r.value);
		}
	}
	qt_check(right == i * CHANNELS, "%u of %u measurements are right", right, i * CHANNELS);
	qt_check(qt_interrupts("xadc") - interrupts == i * CHANNELS && qt_now() == began, "an interrupt for each, and no waiting");
	set(0x00, 0x9ff3);
	set(0x01, 0x5550);
	qt_check(take(0).value == 41711 && take(1).value == 1000, "among them 41.711 degrees and 1.000 V");

	set(0x00, 0);
	set(0x01, 0xfff0);
	qt_check(take(0).flags == HWMON_FAULT && take(1).flags == HWMON_RANGE, "0 K is a fault, and the last step is out of range");
	qt_check(reg(MSTS) & 0x100 && reg(INTMASK) == 0x3ff, "nothing is left in the link, and its interrupts are off");
	qt_unbind("zynq_xadc");
	qt_check(reg(CFG) == 0x1814 && reg(MCTL) == 0x10 && reg(INTMASK) == 0x3ff, "unbind puts the link back: %08x", reg(CFG));
}

static void limits(void)
{
	unsigned c, i, n = 0, raw;
	int v, want;

	if (!begin())
		return;
	for (raw = 0; raw < 128; raw++)
		set(raw, 0x4000 + raw * 0x10);
	for (c = 0; c < CHANNELS; c++) {
		n += limit(c, HWMON_LIMIT_HIGH, &v) == UDI_OK && v == meaning(c, 0x4000 + at[c].high * 0x10);
		if (c)
			n += limit(c, HWMON_LIMIT_LOW, &v) == UDI_OK && v == meaning(c, 0x4000 + at[c].low * 0x10);
	}
	qt_check(n == 13, "%u of 13 limits are read from the right registers", n);
	for (n = 0, i = 0; i < 13; i++) {
		unsigned r;

		c = (i + 1) / 2;
		want = c ? 700 + (int)i * 131 : 85000;
		n += set_limit(c, i & 1 ? HWMON_LIMIT_LOW : HWMON_LIMIT_HIGH, want) == UDI_OK;
		r = i & 1 ? at[c].low : at[c].high;
		if (qt_fault("other-limit") && i == 5)
			set(r, 0x1230);
		n += (unsigned)(meaning(c, get(r)) - want + 62) <= 124u && !(get(r) & 15);
		n += limit(c, i & 1 ? HWMON_LIMIT_LOW : HWMON_LIMIT_HIGH, &v) == UDI_OK && v == meaning(c, get(r));
	}
	qt_check(n == 39, "%u of 39: they are set to the nearest step and read back", n);
	for (n = 0, raw = 0; raw < 128; raw++) {
		for (c = 0, i = 0; c < CHANNELS; c++)
			i |= raw == at[c].high || (c && raw == at[c].low);
		n += i || get(raw) == 0x4000 + raw * 0x10;
	}
	qt_check(n == 128, "and nothing else in the converter has changed");
	n = set_limit(0, HWMON_LIMIT_HIGH, -273150) == UDI_OK && get(0x50) == 0;
	n += set_limit(0, HWMON_LIMIT_HIGH, -273151) == UDI_STAT_NOT_UNDERSTOOD;
	n += set_limit(0, HWMON_LIMIT_HIGH, 230702) == UDI_OK && get(0x50) == 0xfff0;
	n += set_limit(0, HWMON_LIMIT_HIGH, 230825) == UDI_STAT_NOT_UNDERSTOOD;
	n += set_limit(1, HWMON_LIMIT_HIGH, 0) == UDI_OK && get(0x51) == 0;
	n += set_limit(1, HWMON_LIMIT_HIGH, 2999) == UDI_OK && get(0x51) == 0xfff0;
	n += set_limit(1, HWMON_LIMIT_HIGH, 3000) == UDI_STAT_NOT_UNDERSTOOD;
	n += set_limit(1, HWMON_LIMIT_HIGH, -1) == UDI_STAT_NOT_UNDERSTOOD && get(0x51) == 0xfff0;
	qt_check(n == 8, "%u of 8 at the ends of what can be stored", n);
}

/* ---- errors ---------------------------------------------------------------------------------- */

/* Before the first use the case has to set(0x01, 0x5550). This does not, as set()
 * empties the FIFO, which is the driver's work here. */
static bool works(void)
{
	struct reading r = take(1);

	return r.status == UDI_OK && !r.flags && r.value == 1000 && take(1).value == 1000;
}

static void errors(void)
{
	static const struct { uint32_t op, channel, high, len; unsigned status; } bad[] = {
		{ HWMON_GIO_OP_READ, 7, 0, 8, UDI_STAT_NOT_UNDERSTOOD }, { HWMON_GIO_OP_READ, 0, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ HWMON_GIO_OP_READ, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD }, { HWMON_GIO_OP_READ, 0, 1, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ HWMON_GIO_OP_READ, 0xffffffff, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ HWMON_GIO_OP_CHANNEL, 7, 0, 4, UDI_STAT_NOT_UNDERSTOOD }, { HWMON_GIO_OP_CHANNEL, 1, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ HWMON_GIO_OP_LIMIT, 0, HWMON_LIMIT_LOW, 4, UDI_STAT_NOT_UNDERSTOOD }, { HWMON_GIO_OP_LIMIT, 1, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ HWMON_GIO_OP_LIMIT, 1, 0x300, 4, UDI_STAT_NOT_UNDERSTOOD }, { HWMON_GIO_OP_SET_LIMIT, 1, 0x100, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ HWMON_GIO_OP_SET_LIMIT, 0, HWMON_LIMIT_LOW, 4, UDI_STAT_NOT_UNDERSTOOD }, { UDI_GIO_OP_READ, 0, 0, 8, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_CUSTOM + 9, 0, 0, 0, UDI_STAT_NOT_SUPPORTED },
	};
	unsigned i, n = 0, status;
	unsigned long interrupts;
	uint64_t began;
	uint32_t w[4][2] = { { 0 } };
	int v;

	if (!begin())
		return;
	set(0x01, 0x5550);
	set(0x02, 0x9990);
	interrupts = qt_interrupts("xadc");
	for (i = 0; i < sizeof bad / sizeof *bad; i++)
		n += request(bad[i].op, bad[i].channel, bad[i].high, w, bad[i].len) == bad[i].status;
	qt_check(n == i && qt_interrupts("xadc") == interrupts && works(), "%u of %u bad requests are refused without the converter", n, i);

	/* Words of somebody else in the FIFO, up to all it holds */
	for (n = 0, i = 1; i <= 15; i++) {
		for (v = 0; v < (int)i; v++)
			poke(CMDFIFO, 1u << 26 | 0x02 << 16);
		n += (reg(MSTS) >> 12 & 15) == i && works();
	}
	qt_check(n == 15, "1 to 15 old words are not taken for an answer, %u of 15", n);
	for (i = 0; i < 20; i++)
		poke(CMDFIFO, 1u << 26 | 0x02 << 16);
	qt_check((reg(MSTS) & 0xf200) == 0xf200, "the FIFO is full: %08x", reg(MSTS));
	qt_check(works(), "nor are those of one that had no room for more");

	qt_hold_interrupts(true);
	began = qt_now();
	qt_check(take(1).status == UDI_OK && qt_now() - began >= 1000000 && qt_now() - began < 2100000,
		 "without the interrupt the driver finds the answer after %llu us", (unsigned long long)(qt_now() - began) / 1000);
	qt_hold_interrupts(false);

	/* A slow link: the words come late, or never. An interrupt that says
	 * otherwise does not help. */
	qt_inject("xadc", 0, MSTS, 0x2000, 5);
	qt_inject_skip(2);				/* CHECK and the FIFO being empty */
	began = qt_now();
	v = (int)take(1).status;
	qt_check(v == UDI_OK && !qt_injections_left() && qt_now() - began >= 4000000, "a slow one after %llu us",
		 (unsigned long long)(qt_now() - began) / 1000);
	qt_inject("xadc", 0, MSTS, 0x2000, 1000);
	qt_inject_skip(2);
	began = qt_now();
	n = take(1).status;
	qt_inject("xadc", 0, MSTS, 0, 0);
	qt_check(n == UDI_STAT_HW_PROBLEM && qt_now() - began < 20000000 && works(), "one that never comes fails after %llu us, and the next works",
		 (unsigned long long)(qt_now() - began) / 1000);
	qt_inject("xadc", 0, MSTS, 0x1000, 1000);
	n = take(1).status;
	qt_inject("xadc", 0, MSTS, 0, 0);
	qt_check(n == UDI_STAT_HW_PROBLEM && works(), "a FIFO that is never empty is given up");
	qt_inject("xadc", 0, MSTS, 0xffffffff, 1);
	n = take(1).status;
	qt_check(n == UDI_STAT_HW_PROBLEM && works(), "a link that is gone, and comes back");
	poke(MCTL, 0x10);
	n = take(1).status;
	qt_check(n == UDI_STAT_HW_PROBLEM && works(), "one that somebody has reset is started again");
	qt_inject("xadc", 0, RDFIFO, 0x1230, 1);
	qt_inject_skip(2);
	n = set_limit(2, HWMON_LIMIT_HIGH, 1900);
	qt_check(n == UDI_STAT_HW_PROBLEM && set_limit(2, HWMON_LIMIT_HIGH, 1900) == UDI_OK, "a limit that reads back wrong");

	/* unbind with a queue, whose first request waits */
	qt_hold_interrupts(true);
	for (i = 0; i < 4; i++)
		mk_gio_start(0, (int)i, HWMON_GIO_OP_READ, 1, w[i], 8);
	qt_run(100);
	qt_check(!mk_gio_done(0, 0, &status, NULL), "a request waits for its answer");
	qt_unbind("zynq_xadc");
	for (i = n = 0; i < 4; i++)
		n += mk_gio_done(0, (int)i, &status, NULL) && status == UDI_STAT_TERMINATED;
	qt_check(n == 4 && reg(MCTL) == 0x10 && reg(INTMASK) == 0x3ff, "unbind ends %u of 4 requests and stops the link", n);
	qt_hold_interrupts(false);
}

/* ---- wrong devices, and others that work ------------------------------------------------------- */

#define XADC(hz) {									\
	.name = "xadc", .compatible = { "xlnx,zynq-xadc-1.00.a" },			\
	.regs = { { .base = ZYNQ_XADC, .size = 0x20, .widths = 4 } }, .irqs = { QT_LINE(7) }, \
	.attrs = { QT_U32("plat_clock_frequency", hz) } }
static const struct qt_device xadc = XADC(200000000);
static struct qt_device fickle = XADC(200000000);

static bool absent(void)
{
	qt_rescan();
	QT_WAIT(false, 10);
	return !qt_bound("zynq_xadc") && !mk_gio_units();
}
static bool present(uint32_t cfg)
{
	qt_rescan();
	return QT_WAIT(mk_gio_units() == 1, 10) && reg(CFG) == cfg && works();
}

static void choice(void)
{
	static const struct { uint32_t hz, cfg; } rates[] = {
		{ 100000000, 0x80023014 }, { 100000002, 0x80023114 }, { 10000000, 0x80023014 }, { 200000004, 0x80023214 },
		{ 800000000, 0x80023314 }, { 0, 0x80023314 },
	};
	unsigned i, n = 0;
	uint64_t began;

	if (!begin())
		return;
	set(0x01, 0x5550);
	for (i = 0; i < sizeof rates / sizeof *rates; i++) {
		fickle.attrs[0].value = rates[i].hz;
		n += present(rates[i].cfg);
	}
	qt_check(n == i, "%u of %u clocks get a divider that keeps the link at 50 MHz", n, i);
	fickle.attrs[0].value = 800000032;
	qt_check(absent(), "not bound: a clock that no divider makes slow enough");
	fickle.attrs[0].name = "clock";
	qt_check(present(0x80023314), "without a clock the link is slow");
	fickle.irqs[0] = (struct qt_irq){0};
	qt_rescan();
	began = qt_now();
	qt_check(QT_WAIT(mk_gio_units() == 1, 10) && works() && qt_now() - began >= 2000000, "without an interrupt the driver looks each millisecond");
	fickle.regs[0].size = 0x18;
	qt_check(absent(), "not bound: too few registers");
	fickle.regs[0].size = 0x20;
	qt_inject("xadc", 0, MSTS, 0xffffffff, ~0u);
	qt_check(absent(), "not bound: nothing on the bus");
	qt_inject("xadc", 0, CFG, 0, ~0u);
	qt_check(absent(), "not bound: settings that do not stay");
	qt_inject("xadc", 0, CFG, 0, 0);
	qt_check(present(0x80023314), "it binds again");
}

/* ---- another device on the interrupt line -------------------------------------------- */

static bool foreign;
static bool shared_line(void) { return foreign || qt_line_level(7); }
static const struct qt_device sharing = {
	.name = "xadc", .compatible = { "xlnx,zynq-xadc-1.00.a" },
	.regs = { { .base = ZYNQ_XADC, .size = 0x20, .widths = 4 } }, .irqs = { QT_ASSERTED(shared_line) },
	.attrs = { QT_U32("plat_clock_frequency", 200000000) },
};

static void other(void)
{
	unsigned long before;

	if (!begin())
		return;
	set(0x01, 0x5550);
	qt_check(works() && !qt_unclaimed(), "the converter's own interrupts are claimed");
	before = qt_interrupts("xadc");
	foreign = true;
	qt_poll();
	qt_check(qt_unclaimed() && qt_interrupts("xadc") == before, "those of another device are not");
	foreign = false;
	qt_check(works(), "and the driver still works");
}

const struct qt_case qt_cases[] = {
	{ .name = "values", .board = &xilinx_zynq_a9, .devices = QT_DEVICES(&xadc), .run = values },
	{ .name = "values-aarch64", .board = &xilinx_zynq_a9_a64, .devices = QT_DEVICES(&xadc), .run = values },
	{ .name = "limits", .board = &xilinx_zynq_a9, .devices = QT_DEVICES(&xadc), .run = limits },
	{ .name = "errors", .board = &xilinx_zynq_a9, .devices = QT_DEVICES(&xadc), .run = errors },
	{ .name = "choice", .board = &xilinx_zynq_a9, .devices = QT_DEVICES(&fickle), .run = choice },
	{ .name = "shared", .board = &xilinx_zynq_a9, .devices = QT_DEVICES(&sharing), .run = other },
	{0}
};
