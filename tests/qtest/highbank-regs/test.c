/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_highbank_regs against "highbank-regs" of QEMU's highbank and midway
 * boards. No clock of the model depends on the registers, so what counts are
 * the registers: the test works out the rates by hand and sees every write in
 * QEMU's trace. QMP events tell what the power register does.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <udi.h>
#define UDI_X_CLK_VERSION 0x091
#include <udi_x_clk.h>
#include "../udi_syscon_power/syscon_power_gio.h"
#include "boards/highbank.h"
#include "highbank_clocks.h"
#include "mk_gio.h"
#include "qt_clk.h"
#include "qtest.h"

static struct qt_device sregs = {
	.name = "sregs", .compatible = { "calxeda,hb-sregs" },
	.regs = { { .base = HIGHBANK_SREGS, .size = 0x1000, .widths = 4 } },
	.attrs = { QT_U32("plat_clock_frequency", 33333000) },
};

#define A9PLL	0x100
#define A9DIV	0x104
#define DDRPLL	0x108
#define EMMCPLL	0x10c
#define EMMCDIV	0x114
#define POWER	0xf00
#define LOCKED	0x30000000u
#define EMMC_ON	0x05f40121u	/* of the model: 33.333 MHz * 96 / 16 */

static uint32_t get(unsigned off) { return (uint32_t)qt_read(HIGHBANK_SREGS + off, 4, QT_LITTLE); }
static void set(unsigned off, uint32_t v) { qt_write(HIGHBANK_SREGS + off, 4, QT_LITTLE, v); }

/* ---- QEMU's trace --------------------------------------------------------- */

static struct { unsigned off; uint32_t value; } writes[16];	/* since forget() */
static unsigned n_writes;
static unsigned complaints;	/* about the power register, which has no storage */
static long position;

static void trace(void)
{
	char line[256];
	const char *addr, *value;
	unsigned long a;
	FILE *f;

	qt_qemu_finish();
	f = fopen(qt_path("guest-errors.log"), "r");
	if (!f || fseek(f, position, SEEK_SET))
		qt_fatal("QEMU's log cannot be read");
	while (fgets(line, sizeof line, f)) {
		if (!strcmp(line, "highbank: bad write offset 0xf00\n")) {
			complaints++;
			continue;
		}
		addr = strstr(line, " addr 0x");
		value = strstr(line, " value 0x");
		if (strncmp(line, "memory_region_ops_write ", 24) || !addr || !value)
			qt_fatal("QEMU: %s", line);
		a = strtoul(addr + 6, NULL, 16);
		if (a < HIGHBANK_SREGS || a >= HIGHBANK_SREGS + 0x1000)
			continue;
		if (n_writes < 16) {
			writes[n_writes].off = (unsigned)(a - HIGHBANK_SREGS);
			writes[n_writes].value = (uint32_t)strtoul(value + 7, NULL, 16);
		}
		n_writes++;
	}
	position = ftell(f);
	fclose(f);
}

static void forget(void) { trace(); n_writes = 0; }

/* The writes since the last look were these, to one register. */
static bool wrote(unsigned off, unsigned n, const uint32_t *value)
{
	unsigned i, good = 0;

	trace();
	for (i = 0; i < n_writes && i < 16; i++) {
		good += i < n && writes[i].off == off && writes[i].value == value[i];
		if (i >= n || writes[i].off != off || writes[i].value != value[i])
			qt_log("write %u: %03x = %08x", i, writes[i].off, writes[i].value);
	}
	i = n_writes;
	n_writes = 0;
	return good == n && i == n;
}
#define WROTE(off, ...) wrote(off, sizeof((uint32_t[]){ __VA_ARGS__ }) / 4, (uint32_t[]){ __VA_ARGS__ })
#define NOTHING() wrote(0, 0, NULL)

/* ---- the consumers --------------------------------------------------------- */

static struct qt_res_answer finish(unsigned slot)
{
	struct qt_res_answer a = { 0 };

	if (!QT_WAIT(qt_res_done(QT_CLK, slot, &a), 1000))
		qt_fatal("a call of slot %u is not completed", slot);
	return a;
}

static unsigned attach(unsigned slot, const struct qt_res_spec *spec, unsigned count)
{
	if (qt_res_attach(QT_CLK, slot, spec, count))
		qt_fatal("slot %u is not bound", slot);
	return finish(slot).status;
}

/* All clocks, as index 10 + number. */
static unsigned attach_all(unsigned slot)
{
	struct qt_res_spec spec[HB_NCLKS];
	unsigned i;

	for (i = 0; i < HB_NCLKS; i++)
		spec[i] = (struct qt_res_spec){ 10 + i, 1, i };
	return attach(slot, spec, HB_NCLKS);
}

static struct qt_res_answer ask(unsigned slot, unsigned op, unsigned clock, unsigned rate)
{
	if (qt_res_start(QT_CLK, slot, op, 10 + clock, rate))
		qt_fatal("slot %u is not bound", slot);
	return finish(slot);
}

static bool answers(struct qt_res_answer a, unsigned status, unsigned state, unsigned rate)
{
	bool ok = a.status == status && (status || (a.state == state && a.rate == rate));

	if (!ok)
		qt_log("status %u, state %u, %u Hz", a.status, a.state, a.rate);
	return ok;
}

static bool bound(const char *when)
{
	return qt_check(qt_bound("highbank_regs") == 1 && mk_gio_units() == 1 && qt_res_bound(QT_CLK, 0) &&
			qt_res_bound(QT_CLK, 1) && qt_res_bound(QT_CLK, 2) && qt_res_bound(QT_CLK, 3),
			"driver, four consumers and a power client are bound %s", when);
}

/* ---- rates ------------------------------------------------------------------- */

static void rates(void)
{
	static const struct {
		const char *what;
		uint32_t reg[5];	/* A9PLL, A9DIV, DDRPLL, EMMCPLL, EMMCDIV */
		unsigned hz[HB_NCLKS];	/* DDRPLL, A9PLL, A9PERIPH, A9BUS, EMMCPLL, EMMC */
	} trees[] = {
		/* 33.333 * 96 / 8, / 4, of that / 4 and / 3, 33.333 * 96 / 16, / 2 */
		{ "as the model starts", { 0x05f20121, 2, 0x05f30121, 0x05f40121, 0 },
		  { 399996000, 799992000, 199998000, 266664000, 199998000, 99999000 } },
		/* 33.333 * 128 / 4, * 80 / 2, / 8 and / 5, * 96 / 32, / 10 */
		{ "other factors", { 0x04f10121, 7, 0x07f20121, 0x05f50121, 0xffffffe4 },
		  { 1066656000, 1333320000, 166665000, 266664000, 99999000, 9999900 } },
		/* * 2 / 1, bypass, / 4 and / 2, bypass, / 64 */
		{ "PLLs in bypass", { 0x05f20123, 0, 0x00100121, 0x05f40123, 0x1f },
		  { 66666000, 33333000, 8333250, 16666500, 33333000, 520828 } },
		/* * 128 / 1 = 4.27 GHz and * 256 / 2 fit just and not; * 97 / 128 */
		{ "large and small", { 0x07f00121, 0, 0x0ff10121, 0x06070121, 0 },
		  { 4266624000u, 4266624000u, 1066656000, 2133312000, 25260164, 12630082 } },
		{ "too large", { 0x08000121, 0, 0x0ff00121, 0x08000121, 0 }, { 0, 0, 0, 0, 0, 0 } },
	};
	static const unsigned reg[5] = { A9PLL, A9DIV, DDRPLL, EMMCPLL, EMMCDIV };
	unsigned i, k, good;

	if (!bound("at first"))
		return;
	qt_check(NOTHING(), "binding writes nothing");
	qt_check(attach_all(0) == UDI_OK, "a consumer gets all clocks");
	for (i = 0; i < sizeof trees / sizeof *trees; i++) {
		for (k = 0; k < 5; k++)
			if (i)
				set(reg[k], trees[i].reg[k] ^ (qt_fault("other-pll") && k == 3 ? 0x00100000 : 0));
			else if ((get(reg[k]) & ~LOCKED) != trees[i].reg[k])
				qt_fatal("the model has another reset value: %x", get(reg[k]));
		forget();
		for (k = good = 0; k < HB_NCLKS; k++)
			good += answers(ask(0, UDI_X_CLK_OP_GET_RATE, k, 0), UDI_OK, 1, trees[i].hz[k]);
		qt_check(good == HB_NCLKS, "%s: %u of 6 rates", trees[i].what, good);
	}
	qt_check(NOTHING(), "asking writes nothing");
	qt_unbind("highbank_regs");
	qt_check(NOTHING(), "nor does unbinding");
}

/* ---- changes ------------------------------------------------------------------- */

#define SET UDI_X_CLK_OP_SET_RATE
#define ROUND UDI_X_CLK_OP_ROUND_RATE
#define ON UDI_X_CLK_OP_ENABLE
#define OFF UDI_X_CLK_OP_DISABLE
#define GET UDI_X_CLK_OP_GET_RATE

static void changes(void)
{
	static const struct { unsigned wanted, rate; } pll[] = {
		{ 0xffffffff, 2116645500 },	/* * 127 / 2 */
		{ 2133000000, 2116645500 },
		{ 1066656000, 1066656000 },	/* * 64 / 2 */
		{ 1066655999, 1058322750 },	/* * 127 / 4: 126 / 4 is less, 63 / 2 not allowed */
		{ 200000000, 199998000 },	/* * 96 / 16 */
		{ 135415312, 135415312 },	/* * 65 / 16 = 135415312.5 */
		{ 135415311, 133332000 },	/* * 64 / 16 */
		{ 50000000, 49999500 },		/* * 96 / 64 */
		{ 33333000, 33333000 },		/* * 64 / 64 */
	}, emmc[] = {
		{ 0xffffffff, 99999000 }, { 99999000, 99999000 }, { 99998999, 49999500 }, { 50000000, 49999500 },
		{ 49999500, 49999500 }, { 49999499, 33333000 }, { 26000000, 24999750 },
		{ 3125000, 3124968 }, { 3124968, 3124968 },	/* 3124968.75 */
		{ 3124967, 0 }, { 400000, 0 }, { 0, 0 },
	};
	unsigned i, good;

	if (!bound("at first"))
		return;
	attach_all(0);
	attach_all(1);
	forget();
	for (i = good = 0; i < sizeof pll / sizeof *pll; i++)
		good += answers(ask(0, ROUND, HB_CLK_EMMCPLL, pll[i].wanted), UDI_OK, 1, pll[i].rate);
	qt_check(good == i, "%u of %u PLL rates are rounded down", good, i);
	for (i = good = 0; i < sizeof emmc / sizeof *emmc; i++)
		good += answers(ask(0, ROUND, HB_CLK_EMMC, emmc[i].wanted), emmc[i].rate ? UDI_OK : UDI_STAT_RESOURCE_UNAVAIL,
				1, emmc[i].rate);
	qt_check(good == i, "%u of %u SD/MMC rates, too", good, i);
	qt_check(answers(ask(0, ROUND, HB_CLK_EMMCPLL, 33332999), UDI_STAT_RESOURCE_UNAVAIL, 0, 0) &&
		 answers(ask(0, SET, HB_CLK_EMMCPLL, 0), UDI_STAT_RESOURCE_UNAVAIL, 0, 0), "or refused if too low");
	qt_check(NOTHING(), "all without a write");

	set(EMMCDIV, 0x100);
	forget();
	qt_check(answers(ask(0, SET, HB_CLK_EMMC, 26000000), UDI_OK, 1, 24999750) && WROTE(EMMCDIV, 0x103),
		 "25 MHz for the SD/MMC controller, other bits are kept");
	qt_check(answers(ask(0, SET, HB_CLK_EMMC, 26000000), UDI_OK, 1, 24999750) && NOTHING(), "once is enough");

	/* 66 * 33.333 / 4: another factor, so the PLL has to lock again. */
	qt_check(answers(ask(0, SET, HB_CLK_EMMCPLL, qt_fault("other-rate") ? 600000000 : 550000000), UDI_OK, 1, 549994500) &&
		 WROTE(EMMCPLL, 0x05f40123, 0x05f40127, 0x04120127, 0x04120123, 0x04120121),
		 "550 MHz for the PLL: bypass, reset, factors, start, use");
	qt_check(answers(ask(0, GET, HB_CLK_EMMC, 0), UDI_OK, 1, 68749312), "the SD/MMC clock follows");
	qt_check(answers(ask(0, SET, HB_CLK_EMMCPLL, 275000000), UDI_OK, 1, 274997250) &&
		 WROTE(EMMCPLL, 0x04120123, 0x04130123, 0x04130121), "half of it needs no lock");
	qt_check(answers(ask(0, SET, HB_CLK_EMMCPLL, 275000000), UDI_OK, 1, 274997250) && NOTHING(), "nor the same any write");

	/* holds */
	qt_check(answers(ask(0, OFF, HB_CLK_EMMC, 0), UDI_OK, 1, 34374656) && NOTHING(),
		 "who holds nothing cannot turn a clock off");
	qt_check(answers(ask(0, ON, HB_CLK_EMMC, 0), UDI_OK, 1, 34374656) && NOTHING(), "the PLL was on already");
	qt_check(answers(ask(1, SET, HB_CLK_EMMC, 1000000), UDI_STAT_INVALID_STATE, 0, 0) &&
		 answers(ask(1, SET, HB_CLK_EMMCPLL, 100000000), UDI_STAT_INVALID_STATE, 0, 0) && NOTHING(),
		 "nobody else may change it now, nor its source");
	qt_check(answers(ask(1, ON, HB_CLK_EMMCPLL, 0), UDI_OK, 1, 274997250) &&
		 answers(ask(0, OFF, HB_CLK_EMMC, 0), UDI_OK, 1, 34374656) && NOTHING(), "the PLL stays on for the second one");
	qt_check(answers(ask(1, OFF, HB_CLK_EMMCPLL, 0), UDI_OK, 0, 274997250) && WROTE(EMMCPLL, 0x04130120, 0x04130124),
		 "and goes off with it");
	qt_check(answers(ask(1, GET, HB_CLK_EMMC, 0), UDI_OK, 0, 34374656), "so the SD/MMC clock is off, too");
	qt_check(answers(ask(0, SET, HB_CLK_EMMCPLL, 200000000), UDI_OK, 0, 199998000) && WROTE(EMMCPLL, 0x05f40124),
		 "a new rate leaves it off");
	qt_check(answers(ask(0, ON, HB_CLK_EMMC, 0), UDI_OK, 1, 24999750) && WROTE(EMMCPLL, 0x05f40120, 0x05f40121),
		 "and on again");

	/* the clocks that keep the machine running */
	for (i = good = 0; i < HB_CLK_EMMCPLL; i++)
		good += ask(0, ON, i, 0).status == UDI_OK && ask(0, OFF, i, 0).status == UDI_OK &&
			ask(0, ON, i, 0).status == UDI_OK && ask(1, SET, i, 100000000).status == UDI_STAT_NOT_SUPPORTED &&
			ask(1, ROUND, i, 100000000).status == UDI_STAT_NOT_SUPPORTED;
	qt_check(good == 4 && NOTHING(), "CPU and memory clocks can be held but not changed");
	qt_check(ask(0, UDI_X_CLK_OP_GET_PHASE, 5, 0).status == UDI_STAT_NOT_SUPPORTED &&
		 ask(0, 99, 5, 0).status == UDI_STAT_NOT_SUPPORTED && ask(0, GET, 6, 0).status == UDI_STAT_NOT_UNDERSTOOD &&
		 ask(2, GET, 5, 0).status == UDI_STAT_NOT_UNDERSTOOD && NOTHING(), "requests that make no sense are refused");

	/* leaving */
	if (qt_res_detach(QT_CLK, 0))
		qt_fatal("slot 0 is not bound");
	finish(0);
	qt_check(WROTE(EMMCPLL, 0x05f40120, 0x05f40124), "a consumer that detaches lets go");
	qt_check(ask(0, GET, 5, 0).status == UDI_STAT_NOT_UNDERSTOOD && attach_all(0) == UDI_OK, "and may come back");
	ask(1, ON, HB_CLK_EMMC, 0);
	forget();
	for (i = 0; i < 2; i++)
		if (qt_res_start(QT_CLK, i, i ? GET : ON, 10 + HB_CLK_EMMCPLL, 0))
			qt_fatal("not accepted");
	qt_unbind("highbank_regs");
	qt_check(WROTE(EMMCPLL, 0x05f40120, 0x05f40124), "unbinding with two requests under way lets go of all");
	qt_rescan();
	bound("again");
	qt_unbind("highbank_regs");
	qt_check(NOTHING(), "without another write");
}

/* ---- errors ---------------------------------------------------------------------- */

static void grants(void)
{
	static const struct qt_res_spec bad[][2] = {
		{ { 1, 1, HB_NCLKS }, { 2, 1, 0 } }, { { 1, 1, 0 }, { 1, 1, 1 } }, { { 1, 0, 0 }, { 2, 1, 0 } },
		{ { 1, 1, 0 }, { 2, 2, 0 } }, { { 255, 1, 0 }, { 2, 1, 0 } },
	};
	struct qt_res_spec nine[9] = { { 0 } };
	unsigned i, good;

	for (i = good = 0; i < 5; i++)
		good += attach(3, bad[i], 2) == UDI_STAT_NOT_UNDERSTOOD;
	good += attach(3, nine, 9) == UDI_STAT_NOT_UNDERSTOOD;
	qt_check(good == 6, "%u of 6 malformed grants are refused", good);
	qt_check(attach_all(3) == UDI_OK && attach_all(3) == UDI_STAT_INVALID_STATE, "one grant at a time");
}

static void errors(void)
{
	uint64_t begin;

	if (!bound("at first"))
		return;
	grants();
	attach_all(0);
	forget();

	/* the PLL is late: the first read is that before all writes */
	begin = qt_now();
	qt_inject("sregs", 0, EMMCPLL, EMMC_ON, 4);
	qt_check(answers(ask(0, SET, HB_CLK_EMMCPLL, 550000000), UDI_OK, 1, 549994500) && qt_now() - begin >= 3000000 &&
		 get(EMMCPLL) == (0x04120121 | LOCKED), "a PLL that locks late is waited for");
	forget();

	/* It never locks: eleven looks, then the read for the answer. */
	begin = qt_now();
	qt_inject("sregs", 0, EMMCPLL, 0x04120121, 1);
	qt_inject_also("sregs", 0, EMMCPLL, 0x05f40123, qt_fault("late-lock") ? 5 : 11);
	qt_check(answers(ask(0, SET, HB_CLK_EMMCPLL, 200000000), UDI_STAT_HW_PROBLEM, 0, 0) && !qt_injections_left() &&
		 qt_now() - begin >= 10000000, "one that does not lock is an error after %u ms",
		 (unsigned)((qt_now() - begin) / 1000000));
	qt_check(WROTE(EMMCPLL, 0x04120123, 0x04120127, 0x05f40127, 0x05f40123) &&
		 answers(ask(0, GET, HB_CLK_EMMCPLL, 0), UDI_OK, 1, 33333000), "its output stays the reference");
	/* The factors are right now, but that does not make it lock. */
	qt_inject("sregs", 0, EMMCPLL, 0x05f40123, 12);
	qt_check(answers(ask(0, SET, HB_CLK_EMMCPLL, 200000000), UDI_STAT_HW_PROBLEM, 0, 0) && !qt_injections_left() &&
		 WROTE(EMMCPLL, 0x05f40123, 0x05f40127, 0x05f40127, 0x05f40123), "a second try waits for the lock, too");
	qt_check(answers(ask(0, SET, HB_CLK_EMMCPLL, 200000000), UDI_OK, 1, 199998000) && WROTE(EMMCPLL, 0x05f40123, 0x05f40123, 0x05f40121),
		 "until the next try");

	/* the same when it is turned on */
	ask(0, ON, HB_CLK_EMMC, 0);
	ask(0, OFF, HB_CLK_EMMC, 0);
	forget();
	qt_inject("sregs", 0, EMMCPLL, 0x05f40124, 1);
	qt_inject_also("sregs", 0, EMMCPLL, 0x05f40120, 11);
	qt_check(answers(ask(0, ON, HB_CLK_EMMC, 0), UDI_STAT_HW_PROBLEM, 0, 0) && WROTE(EMMCPLL, 0x05f40120),
		 "it is not used without a lock");
	qt_inject("sregs", 0, EMMCPLL, 0x05f40120, 12);
	qt_check(answers(ask(0, ON, HB_CLK_EMMC, 0), UDI_STAT_HW_PROBLEM, 0, 0) && !qt_injections_left() && NOTHING(),
		 "nor at a second try");
	qt_check(answers(ask(0, OFF, HB_CLK_EMMC, 0), UDI_OK, 0, 99999000) && NOTHING(), "and not held");
	qt_unbind("highbank_regs");

	/* bind */
	qt_inject("sregs", 0, A9PLL, 0xffffffff, 1);
	qt_rescan();
	qt_check(!qt_bound("highbank_regs") && !qt_injections_left(), "registers that are not there are refused");
	sregs.regs[0].size = 0x800;
	qt_rescan();
	qt_check(!qt_bound("highbank_regs"), "so are too few");
	sregs.regs[0].size = 0x1000;
	sregs.attrs[0].value = 33;
	qt_rescan();
	qt_check(!qt_bound("highbank_regs"), "and a reference of 33 Hz");
	sregs.attrs[0].value = 25000000;
	qt_rescan();
	attach_all(0);
	qt_check(answers(ask(0, GET, HB_CLK_DDRPLL, 0), UDI_OK, 1, 300000000), "with 25 MHz the rates are others");
	qt_unbind("highbank_regs");
}

/* ---- power ------------------------------------------------------------------------- */

static unsigned request(unsigned op, uint64_t offset, void *data, unsigned size, unsigned ms)
{
	return mk_gio(0, op, offset, data, size, ms);
}

/* The next event of the kind is there and has the reason. No other one is. */
static bool event(const char *name, const char *reason)
{
	const char *other = strcmp(name, "RESET") ? "RESET" : "SHUTDOWN";
	char text[100];
	const char *line;
	bool ok;

	snprintf(text, sizeof text, "\"reason\": \"%s\"", reason);
	qt_qemu_finish();
	qt_qmp("{\"execute\": \"query-status\"}");
	line = qt_qmp_event(name);
	ok = line && strstr(line, text) && strstr(line, "\"guest\": true");
	if (!ok)
		qt_log("%s: %s", name, line ? line : "no event");
	return ok && !qt_qmp_event(name) && !qt_qmp_event(other);
}

static bool no_event(void)
{
	qt_qemu_finish();
	qt_qmp("{\"execute\": \"query-status\"}");
	return !qt_qmp_event("SHUTDOWN") && !qt_qmp_event("RESET");
}

/* One request, and what it did before the driver gave up. */
static void ends(unsigned op, const char *what, uint32_t word, const char *name, const char *reason)
{
	uint64_t begin = qt_now();
	unsigned status;

	forget();
	if (qt_fault("other-operation"))
		op = op == POWER_GIO_OP_OFF ? POWER_GIO_OP_RESET : POWER_GIO_OP_OFF;
	if (mk_gio_start(0, 0, op, 0, NULL, 0))
		qt_fatal("not accepted");
	qt_run(1000);
	qt_check(event(name, reason) && WROTE(POWER, word), "%s: %s, %s", what, name, reason);
	qt_check(!mk_gio_done(0, 0, &status, NULL), "no answer yet");
	qt_check(QT_WAIT(mk_gio_done(0, 0, &status, NULL), 1100) && status == UDI_STAT_NOT_RESPONDING &&
		 qt_now() - begin >= 1000000000 && WROTE(POWER, 0xffffffff),
		 "as the machine goes on, the request is withdrawn after %u ms", (unsigned)((qt_now() - begin) / 1000000));
}

static void power(void)
{
	unsigned status, busy, n = 0;
	uint8_t b[4] = { 0 };

	if (!bound("at first"))
		return;
	qt_check(no_event() && NOTHING(), "binding does nothing");
	ends(POWER_GIO_OP_RESET, "reset", 2, "RESET", "guest-reset");
	ends(POWER_GIO_OP_OFF, "off", 3, "SHUTDOWN", "guest-shutdown");

	n += request(POWER_GIO_OP_FAIL, 0, NULL, 0, 10) == UDI_STAT_NOT_SUPPORTED;
	n += request(POWER_GIO_OP_OFF, 1, NULL, 0, 10) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(POWER_GIO_OP_RESET, 1ull << 32, NULL, 0, 10) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(POWER_GIO_OP_OFF, 0, b, 4, 10) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(UDI_GIO_OP_READ, 0, b, 4, 10) == UDI_STAT_NOT_SUPPORTED;
	qt_check(n == 5 && no_event() && NOTHING(), "%u of 5 malformed requests are refused and do nothing", n);

	qt_check(!mk_gio_start(0, 0, POWER_GIO_OP_RESET, 0, NULL, 0) && !mk_gio_start(0, 1, POWER_GIO_OP_OFF, 0, NULL, 0) &&
		 QT_WAIT(mk_gio_done(0, 1, &busy, NULL), 10) && busy == UDI_STAT_BUSY && event("RESET", "guest-reset") &&
		 WROTE(POWER, 2), "a second request is refused and does nothing");
	/* The clocks still answer. */
	attach_all(0);
	qt_check(answers(ask(0, GET, HB_CLK_A9PLL, 0), UDI_OK, 1, 799992000), "the clocks do not wait for it");
	qt_unbind("highbank_regs");
	qt_check(mk_gio_done(0, 0, &status, NULL) && status == UDI_STAT_TERMINATED && WROTE(POWER, 0xffffffff),
		 "unbinding withdraws and ends the first");
	qt_run(1100000);
	qt_rescan();
	if (bound("again")) {
		/* Unbind while the write is on its way, or before it is made. */
		mk_gio_start(0, 0, POWER_GIO_OP_RESET, 0, NULL, 0);
		qt_unbind("highbank_regs");
		qt_check(mk_gio_done(0, 0, &status, NULL) && status == UDI_STAT_TERMINATED,
			 "an unbind right after a request ends it");
	}
	trace();
	qt_check(complaints == 6 || complaints == 8, "the model complains %u times that the register has no storage", complaints);
}

#define TRACE .args = QT_LIST("-trace", "memory_region_ops_write", "-action", "shutdown=pause,panic=none"), \
	.guest_errors = "the log holds the trace of register writes. The test looks for others"

const struct qt_case qt_cases[] = {
	{ .name = "rates", .board = &highbank, .devices = QT_DEVICES(&sregs), TRACE, .run = rates },
	{ .name = "rates-midway", .board = &midway, .devices = QT_DEVICES(&sregs), TRACE, .run = rates },
	{ .name = "changes", .board = &highbank, .devices = QT_DEVICES(&sregs), TRACE, .run = changes },
	{ .name = "errors", .board = &highbank, .devices = QT_DEVICES(&sregs), TRACE, .run = errors },
	{ .name = "power", .board = &highbank, .devices = QT_DEVICES(&sregs), TRACE, .run = power },
	{ .name = "power-midway", .board = &midway, .devices = QT_DEVICES(&sregs), TRACE, .run = power },
	{0}
};
