/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_versatile_sysreg on the system registers of six boards. What the driver
 * writes is read back from the registers, and QMP events tell of a reset or the
 * end. The machine pauses at its end, and the driver runs outside of it. So the
 * driver's answer to a machine that goes on is seen too.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <udi.h>
#include "boards/integratorcp.h"
#include "mk_gio.h"
#include "../udi_versatile_sysreg/sysreg_gio.h"

#define SYS		0x10000000u	/* on all boards but the Integrator */
#define SECOND		1000000000ull

static uint32_t reg(uint32_t address) { return (uint32_t)qt_read(address, 4, QT_LITTLE); }
static void set_reg(uint32_t address, uint32_t value) { qt_write(address, 4, QT_LITTLE, value); }

/* ---- requests ----------------------------------------------------------------- */

static unsigned request(int unit, unsigned op, uint32_t lo, uint32_t hi, void *data, unsigned size)
{
	return mk_gio(unit, op, (unsigned long)hi << 32 | lo, data, size, 2000);
}

static bool info(int unit, uint32_t features, uint32_t id, uint32_t processor, uint32_t leds, uint32_t switches)
{
	uint32_t w[5] = {0}, want[5] = { features, id, processor, leds, switches };

	if (request(unit, SYSREG_GIO_OP_INFO, 0, 0, w, sizeof w) == UDI_OK && !memcmp(w, want, sizeof w))
		return true;
	qt_log("INFO: 0x%x 0x%x 0x%x %u %u", w[0], w[1], w[2], w[3], w[4]);
	return false;
}

static bool state_is(int unit, uint32_t leds, uint32_t switches, uint32_t card)
{
	uint32_t w[3] = { ~0u, ~0u, ~0u };

	if (request(unit, SYSREG_GIO_OP_STATE, 0, 0, w, sizeof w) == UDI_OK && w[0] == leds && w[1] == switches &&
	    w[2] == card)
		return true;
	qt_log("STATE: 0x%x 0x%x 0x%x", w[0], w[1], w[2]);
	return false;
}

static unsigned leds(int unit, uint32_t mask, uint32_t on)
{
	return request(unit, SYSREG_GIO_OP_SET_LEDS, mask, qt_fault("other-leds") ? on ^ mask : on, NULL, 0);
}

/* A value, or 0 and *status. */
static unsigned status;
static uint32_t value(int unit, uint32_t what, uint32_t site, uint32_t n)
{
	uint32_t v = 0;

	status = request(unit, SYSREG_GIO_OP_VALUE, SYSREG_GIO_ID(what, site, n), 0, &v, 4);
	return status == UDI_OK ? v : 0;
}

static unsigned set_value(int unit, uint32_t what, uint32_t site, uint32_t n, uint32_t v)
{
	return request(unit, SYSREG_GIO_OP_SET_VALUE, SYSREG_GIO_ID(what, site, n), v, NULL, 0);
}

static unsigned set_clock(int unit, uint32_t site, uint32_t n, uint32_t hz)
{
	return set_value(unit, SYSREG_GIO_CLOCK, site, n, qt_fault("other-clock") ? hz / 2 : hz);
}

/* ---- what all blocks with flags and a counter do ---------------------------------- */

static void flags(int unit, uint32_t base)
{
	uint32_t bank, w[2], got;
	bool ok = true;

	for (bank = 0; bank < 2; bank++) {
		uint32_t at = base + 0x30 + 8 * bank, seed = bank ? 0x5a5a1234 : 0xc0dec0de;

		set_reg(at + 4, 0xffffffff);
		w[0] = 0xffffffff;
		w[1] = seed;
		ok &= request(unit, SYSREG_GIO_OP_SET_FLAGS, bank, 0, w, 8) == UDI_OK && reg(at) == seed;
		w[0] = 0x00ff00ff;
		w[1] = 0x000f0001;
		ok &= request(unit, SYSREG_GIO_OP_SET_FLAGS, bank, 0, w, 8) == UDI_OK &&
		      reg(at) == ((seed & 0xff00ff00) | 0x000f0001);
		set_reg(at, 0x80);
		ok &= request(unit, SYSREG_GIO_OP_FLAGS, bank, 0, &got, 4) == UDI_OK && got == reg(at) && (got & 0x80);
	}
	qt_check(ok, "two banks of flags");
	w[0] = 1;
	w[1] = 2;
	qt_check(request(unit, SYSREG_GIO_OP_SET_FLAGS, 0, 0, w, 8) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(unit, SYSREG_GIO_OP_SET_FLAGS, 2, 0, w, 8) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(unit, SYSREG_GIO_OP_FLAGS, 2, 0, w, 4) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(unit, SYSREG_GIO_OP_FLAGS, 0, 0, w, 8) == UDI_STAT_NOT_UNDERSTOOD, "and no third");
}

static void counter(int unit)
{
	uint32_t a[2] = {0}, b[2] = {0}, ticks;
	uint64_t began;

	request(unit, SYSREG_GIO_OP_COUNTER, 0, 0, a, 8);
	began = qt_now();
	qt_run(250000);
	request(unit, SYSREG_GIO_OP_COUNTER, 0, 0, b, 8);
	ticks = b[0] - a[0];
	qt_check(a[1] == 24000000 && ticks >= 6000000 && ticks <= (qt_now() - began) / 1000 * 24 + 240,
		 "the counter went on by %u in 250 ms", ticks);
}

static void refusals(int unit, bool can_value)
{
	uint32_t w[8] = {0};
	unsigned n = 0;

	n += request(unit, SYSREG_GIO_OP_INFO, 1, 0, w, 20) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(unit, SYSREG_GIO_OP_INFO, 0, 0, w, 24) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(unit, SYSREG_GIO_OP_STATE, 0, 1, w, 12) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(unit, SYSREG_GIO_OP_STATE, 0, 0, w, 8) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(unit, UDI_GIO_OP_READ, 0, 0, w, 4) == UDI_STAT_NOT_SUPPORTED;
	n += request(unit, UDI_GIO_OP_CUSTOM + 10, 0, 0, NULL, 0) == UDI_STAT_NOT_SUPPORTED;
	if (can_value) {
		n += request(unit, SYSREG_GIO_OP_RESET, 1, 0, NULL, 0) == UDI_STAT_NOT_UNDERSTOOD;
		n += request(unit, SYSREG_GIO_OP_RESET, 0, 0, w, 4) == UDI_STAT_NOT_UNDERSTOOD;
		n += request(unit, SYSREG_GIO_OP_COUNTER, 1, 0, w, 8) == UDI_STAT_NOT_UNDERSTOOD;
		value(unit, SYSREG_GIO_CLOCK, 3, 0);
		n += status == UDI_STAT_NOT_UNDERSTOOD;
		value(unit, 5, 0, 0);
		n += status == UDI_STAT_NOT_UNDERSTOOD;
		n += request(unit, SYSREG_GIO_OP_VALUE, SYSREG_GIO_ID(1, 0, 0), 1, w, 4) == UDI_STAT_NOT_UNDERSTOOD;
	}
	qt_check(n == (can_value ? 12 : 6), "%u wrong requests are refused", n);
}

/* ---- the end of the machine ------------------------------------------------------- */

static bool event(const char *name, const char *reason)
{
	char text[100];
	const char *line;
	bool ok;

	snprintf(text, sizeof text, "\"reason\": \"%s\"", reason);
	qt_qemu_finish();
	qt_qmp("{\"execute\": \"query-status\"}");
	line = qt_qmp_event(name);
	ok = line && strstr(line, text) && strstr(line, "\"guest\": true");
	return ok && !qt_qmp_event("RESET") && !qt_qmp_event("SHUTDOWN");
}

static bool no_event(void)
{
	qt_qemu_finish();
	qt_qmp("{\"execute\": \"query-status\"}");
	return !qt_qmp_event("RESET") && !qt_qmp_event("SHUTDOWN");
}

static void ends(int unit, unsigned op, const char *name, const char *reason)
{
	uint64_t began = qt_now();

	if (qt_fault("other-end"))
		op = op == SYSREG_GIO_OP_RESET ? SYSREG_GIO_OP_OFF : SYSREG_GIO_OP_RESET;
	mk_gio_start(unit, 0, op, 0, NULL, 0);
	qt_run(5000);
	if (name)
		qt_check(event(name, reason), "%s, %s", name, reason);
	else
		qt_check(no_event(), "the model does not know this board's reset");
	qt_check(!mk_gio_done(unit, 0, &status, NULL) && QT_WAIT(mk_gio_done(unit, 0, &status, NULL), 1100) &&
		 status == UDI_STAT_NOT_RESPONDING && qt_now() - began >= SECOND, "%s: the machine goes on, says the driver",
		 op == SYSREG_GIO_OP_RESET ? "reset" : "off");
}

/* A reset that comes to nothing, eleven requests behind it, and then an unbind.
 * It waits until the driver is sure of the first. */
static void unbind(int unit, bool resets)
{
	static uint32_t w[MK_GIO_SLOTS][3];
	unsigned i, n, terminated = 0, busy = 0;

	if (resets)
		mk_gio_start(unit, 0, SYSREG_GIO_OP_RESET, 0, NULL, 0);
	for (i = resets; i < MK_GIO_SLOTS; i++)
		mk_gio_start(unit, (int)i, SYSREG_GIO_OP_STATE, 0, w[i], 12);
	if (resets)
		qt_run(2000);
	qt_unbind("versatile_sysreg");
	for (i = n = 0; i < MK_GIO_SLOTS; i++)
		if (mk_gio_done(unit, (int)i, &status, NULL)) {
			terminated += status == UDI_STAT_TERMINATED;
			busy += status == UDI_STAT_BUSY;
			n += status == (resets && !i ? UDI_STAT_NOT_RESPONDING : UDI_OK);
		}
	qt_check(n + terminated + busy == MK_GIO_SLOTS && (!resets || terminated >= 8),
		 "unbinding answered 12 requests: %u terminated, %u busy, %u to the end", terminated, busy, n);
	while (qt_qmp_event("RESET"))
		;
}

/* ---- Versatile, RealView and Versatile Express -------------------------------------- */

#define SYS_FEATURES (SYSREG_GIO_HAS_LEDS | SYSREG_GIO_HAS_SWITCHES | SYSREG_GIO_HAS_FLAGS | SYSREG_GIO_HAS_COUNTER | \
		      SYSREG_GIO_HAS_VALUES | SYSREG_GIO_HAS_RESET | SYSREG_GIO_HAS_CARD)

static bool is(const char *board) { return !strcmp(qt_case->board->name, board); }

static bool bound(unsigned n)
{
	return qt_check(qt_bound("versatile_sysreg") == n && mk_gio_units() == (int)n && no_event(),
			"the driver and its client are bound");
}

static void common(uint32_t id, uint32_t features, const char *path)
{
	uint32_t id_now = reg(SYS);

	qt_check((id_now >> 16 & 0xfff) == id && info(0, features, id_now, reg(SYS + 0x84), 8, 8),
		 "board 0x%03x, processor 0x%08x", id, reg(SYS + 0x84));
	qt_check(leds(0, 0xff, 0xa5) == UDI_OK && reg(SYS + 8) == 0xa5 && leds(0, 0x0f, 0x03) == UDI_OK &&
		 reg(SYS + 8) == 0xa3 && state_is(0, 0xa3, 0, 0), "LEDs");
	qt_check(request(0, SYSREG_GIO_OP_SET_LEDS, 0x100, 0, NULL, 0) == UDI_STAT_NOT_UNDERSTOOD &&
		 request(0, SYSREG_GIO_OP_SET_LEDS, 1, 2, NULL, 0) == UDI_STAT_NOT_UNDERSTOOD && reg(SYS + 8) == 0xa3,
		 "no more than eight");
	/* The model has no switches. */
	qt_inject("sysreg", 0, 4, 0x5c, 1);
	qt_check(state_is(0, 0xa3, 0x5c, 0), "switches");
	qt_set_line(path, NULL, 1, true);
	qt_check(state_is(0, 0xa3, 0, SYSREG_GIO_CARD_IN), "a card is put in");
	qt_set_line(path, NULL, 0, true);
	qt_check(state_is(0, 0xa3, 0, SYSREG_GIO_CARD_IN | SYSREG_GIO_CARD_LOCKED), "write-protected");
	qt_set_line(path, NULL, 0, false);
	qt_set_line(path, NULL, 1, false);
	qt_check(state_is(0, 0xa3, 0, 0), "and taken out");
	flags(0, SYS);
	counter(0);
	refusals(0, true);
}

static void older(void)
{
	static const struct { uint32_t raw, hz; } clock[] = {
		/* 48 MHz * (v + 8) / ((r + 2) * od) */
		{ 3u << 16 | 10 << 9 | 42, 50000000 }, { 1u << 16 | 10 << 9 | 42, 100000000 },
		{ 6u << 16 | 22 << 9 | 92, 66666666 }, { 0u << 16 | 1 << 9 | 4, 19200000 },
		{ 1u << 16 | 127 << 9 | 511, 96558139 },
	};
	bool eb = is("realview-eb"), versatile = is("versatilepb");
	unsigned i, right = 0;

	if (!bound(1))
		return;
	/* QEMU gives the PBX the ID of the PB-A8. */
	common(versatile ? 0x100 : eb ? 0x140 : 0x178, SYS_FEATURES,
	       "/machine/unattached/device[1]");

	/* The model's oscillators read as zero. */
	value(0, SYSREG_GIO_CLOCK, 0, 0);
	qt_check(status == UDI_STAT_HW_PROBLEM, "an oscillator that reads as zero has no frequency");
	for (i = 0; i < 5; i++) {
		qt_inject("sysreg", 0, 0x0c + 4 * i, clock[i].raw, 1);
		right += value(0, SYSREG_GIO_CLOCK, 0, i) == clock[i].hz && !qt_injections_left();
	}
	qt_check(right == 5, "%u of 5 oscillators have their frequency", right);
	qt_inject("sysreg", 0, 0x0c, 1u << 16 | 0 << 9 | 511, 1);
	value(0, SYSREG_GIO_CLOCK, 0, 0);
	qt_check(status == UDI_STAT_HW_PROBLEM && !qt_injections_left(), "none has 12 GHz");
	value(0, SYSREG_GIO_CLOCK, 0, 5);
	qt_check(status == UDI_STAT_NOT_UNDERSTOOD && set_value(0, SYSREG_GIO_CLOCK, 0, 4, 25000000) == UDI_STAT_NOT_SUPPORTED,
		 "there is no sixth, and they are only to be read");
	qt_check(request(0, SYSREG_GIO_OP_OFF, 0, 0, NULL, 0) == UDI_STAT_NOT_SUPPORTED, "the board cannot switch itself off");

	set_reg(SYS + 0x20, 0);
	ends(0, SYSREG_GIO_OP_RESET, eb ? NULL : "RESET", "guest-reset");
	qt_check(!(reg(SYS + 0x20) & 0xffff), "the registers are locked again");
	unbind(0, true);
	qt_rescan();
	qt_check(bound(1) && leds(0, 0xff, 0x11) == UDI_OK && reg(SYS + 8) == 0x11, "bound again, it works");
	set_reg(SYS + 8, 0x77);
	qt_rescan();
	qt_check(state_is(0, 0x77, 0, 0), "the bind leaves the LEDs as they are");
}

/* A read by the test's own hand. */
static uint32_t configured(uint32_t function, uint32_t site, uint32_t n)
{
	set_reg(SYS + 0xa8, 0);
	set_reg(SYS + 0xa4, 1u << 31 | function << 20 | site << 16 | n);
	return reg(SYS + 0xa8) == 1 ? reg(SYS + 0xa0) : 0;
}

static void express(void)
{
	uint32_t i, n, right = 0;
	uint64_t began;

	if (!bound(1))
		return;
	common(0x190, SYS_FEATURES | SYSREG_GIO_HAS_OFF, "/machine/unattached/device[5]");

	qt_check(value(0, SYSREG_GIO_CLOCK, 0, 0) == 50000000 && value(0, SYSREG_GIO_CLOCK, 0, 1) == 23750000 &&
		 value(0, SYSREG_GIO_CLOCK, 0, 2) == 24000000, "three clocks of the board");
	qt_check(set_clock(0, 0, 1, 65000000) == UDI_OK && configured(1, 0, 1) == 65000000 &&
		 value(0, SYSREG_GIO_CLOCK, 0, 1) == 65000000 && value(0, SYSREG_GIO_CLOCK, 0, 0) == 50000000,
		 "one of them set to 65 MHz");
	for (i = n = 0; i < 12; i++) {
		uint32_t hz = configured(1, 1, i), uv = configured(2, 1, i);

		n += !!hz + !!uv;
		right += value(0, SYSREG_GIO_CLOCK, 1, i) == hz && (status == UDI_OK) == !!hz &&
			 (hz || status == UDI_STAT_NOT_UNDERSTOOD);
		right += value(0, SYSREG_GIO_VOLTAGE, 1, i) == uv && (status == UDI_OK) == !!uv &&
			 (uv || status == UDI_STAT_NOT_UNDERSTOOD);
	}
	qt_check(right == 24 && n >= 6, "the daughterboard has %u clocks and voltages, and no others", n);
	qt_check(value(0, SYSREG_GIO_VOLTAGE, 0, 0) == 3300000, "3.3 V");
	value(0, SYSREG_GIO_TEMPERATURE, 0, 0);
	qt_check(status == UDI_STAT_NOT_UNDERSTOOD, "no thermometer");
	qt_check(set_value(0, SYSREG_GIO_VIDEO_MODE, 0, 0, 2) == UDI_OK && reg(SYS + 0xa0) == 2 &&
		 (reg(SYS + 0xa4) & 0x7ff00000) == (1u << 30 | 11 << 20) &&
		 set_value(0, SYSREG_GIO_VIDEO_SITE, 0, 0, 1) == UDI_OK && reg(SYS + 0xa0) == 1 &&
		 (reg(SYS + 0xa4) & 0x7ff00000) == (1u << 30 | 7 << 20), "video mode and site");
	qt_check(set_value(0, SYSREG_GIO_VIDEO_MODE, 0, 0, 5) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_value(0, SYSREG_GIO_VIDEO_SITE, 0, 0, 3) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_value(0, SYSREG_GIO_CLOCK, 0, 1, 0) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_value(0, SYSREG_GIO_VOLTAGE, 0, 0, 5000000) == UDI_STAT_NOT_SUPPORTED &&
		 set_value(0, 8, 0, 0, 0) == UDI_STAT_NOT_UNDERSTOOD && no_event(), "wrong values, and nothing else by this way");

	/* The board takes its time, or never answers. */
	qt_inject("sysreg", 0, 0xa8, 0, 6);
	began = qt_now();
	qt_check(value(0, SYSREG_GIO_CLOCK, 0, 0) == 50000000 && qt_now() - began >= 6000000 && !qt_injections_left(),
		 "an answer after 6 ms");
	qt_inject("sysreg", 0, 0xa8, 0, ~0u);
	began = qt_now();
	value(0, SYSREG_GIO_CLOCK, 0, 0);
	qt_check(status == UDI_STAT_TIMEOUT && qt_now() - began < 700000000, "none in %u ms",
		 (unsigned)((qt_now() - began) / 1000000));
	qt_inject("sysreg", 0, 0xa4, 1u << 31, 1);
	value(0, SYSREG_GIO_CLOCK, 0, 0);
	qt_check(status == UDI_STAT_BUSY && !qt_injections_left(), "somebody else uses the controller");
	qt_check(value(0, SYSREG_GIO_CLOCK, 0, 0) == 50000000, "it works again");

	ends(0, SYSREG_GIO_OP_RESET, "RESET", "guest-reset");
	ends(0, SYSREG_GIO_OP_OFF, "SHUTDOWN", "guest-shutdown");
	unbind(0, true);
	qt_rescan();
	qt_check(bound(1) && value(0, SYSREG_GIO_CLOCK, 0, 2) == 24000000, "bound again, it works");
}

/* ---- Integrator/CP -------------------------------------------------------------------- */

#define CORE	INTEGRATOR_CORE
#define BASE	INTEGRATOR_CONTROL
enum { MODULE, CONTROL, PANEL };		/* units */

static double hz_of(uint32_t raw)
{
	static const double od[8] = { 10, 2, 8, 4, 5, 7, 9, 6 };

	return 48e6 * ((raw & 0x1ff) + 8) / (((raw >> 9 & 0x7f) + 2) * od[raw >> 16 & 7]);
}

static void module(void)
{
	static const uint32_t wanted[] = { 25175000, 36000000, 65000000, 1234567, 99900000, 40000000 };
	unsigned i, right = 0;

	qt_check(info(MODULE, SYSREG_GIO_HAS_LEDS | SYSREG_GIO_HAS_FLAGS | SYSREG_GIO_HAS_COUNTER |
		      SYSREG_GIO_HAS_VALUES | SYSREG_GIO_HAS_RESET, 0x411a3001, 0, 1, 0), "core module");
	/* Bit 2 has another purpose. */
	set_reg(CORE + 0x0c, 4);
	qt_check(leds(MODULE, 1, 1) == UDI_OK && reg(CORE + 0x0c) == 5 && state_is(MODULE, 1, 0, 0) &&
		 leds(MODULE, 1, 0) == UDI_OK && reg(CORE + 0x0c) == 4 && leds(MODULE, 2, 0) == UDI_STAT_NOT_UNDERSTOOD,
		 "its LED");
	flags(MODULE, CORE);
	counter(MODULE);
	refusals(MODULE, true);

	qt_check(value(MODULE, SYSREG_GIO_CLOCK, 0, SYSREG_GIO_CM_CORE) == 16000000 &&
		 value(MODULE, SYSREG_GIO_CLOCK, 0, SYSREG_GIO_CM_MEMORY) == 1600000 &&
		 value(MODULE, SYSREG_GIO_CLOCK, 0, SYSREG_GIO_CM_AUX) == (uint32_t)hz_of(reg(CORE + 0x1c)),
		 "its three clocks");
	set_reg(CORE + 0x14, 0xa05f);
	set_reg(CORE + 0x1c, 0xabc80000 | (reg(CORE + 0x1c) & 0x7ffff));
	set_reg(CORE + 0x14, 0);
	for (i = 0; i < 6; i++) {
		double real, off;
		uint32_t raw;

		status = set_clock(MODULE, 0, SYSREG_GIO_CM_AUX, wanted[i]);
		raw = reg(CORE + 0x1c);
		real = hz_of(raw & 0x7ffff);
		off = (real - wanted[i]) / wanted[i] * 1e6;
		right += status == UDI_OK && off > -500 && off < 500 && raw >> 19 == 0xabc80000 >> 19 && !reg(CORE + 0x14) &&
			 value(MODULE, SYSREG_GIO_CLOCK, 0, SYSREG_GIO_CM_AUX) == (uint32_t)real;
		qt_log("%u Hz: 0x%05x, %.0f ppm off", wanted[i], raw & 0x7ffff, off);
	}
	qt_check(right == 6, "%u of 6 frequencies are set", right);
	qt_check(set_value(MODULE, SYSREG_GIO_CLOCK, 0, 0, 0) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_value(MODULE, SYSREG_GIO_CLOCK, 0, 0, 900000) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_value(MODULE, SYSREG_GIO_CLOCK, 0, 0, 100000001) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_value(MODULE, SYSREG_GIO_CLOCK, 0, 0, 0xffffffff) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_value(MODULE, SYSREG_GIO_CLOCK, 0, 1, 50000000) == UDI_STAT_NOT_SUPPORTED &&
		 set_value(MODULE, SYSREG_GIO_VOLTAGE, 0, 0, 1) == UDI_STAT_NOT_UNDERSTOOD, "and wrong ones are not");
	qt_inject("module", 0, 0x1c, 0x12345, 2);
	qt_check(set_value(MODULE, SYSREG_GIO_CLOCK, 0, 0, 30000000) == UDI_STAT_HW_PROBLEM && !qt_injections_left(),
		 "a register that does not change");
	qt_check(request(MODULE, SYSREG_GIO_OP_OFF, 0, 0, NULL, 0) == UDI_STAT_NOT_SUPPORTED, "no way to switch it off");
	ends(MODULE, SYSREG_GIO_OP_RESET, "RESET", "guest-reset");
	qt_check(!reg(CORE + 0x14) && reg(CORE + 0x0c) == 4, "it is locked again, and nothing else has changed");
}

/* What the model has said since the last call: that it ignores writes. */
static bool ignored(unsigned long want)
{
	static long at;
	char line[256], *p;
	unsigned n = 0;
	unsigned long v = 0, offset = 0;
	FILE *f;

	qt_qemu_finish();
	f = fopen(qt_path("guest-errors.log"), "r");
	if (!f)
		qt_fatal("no log");
	fseek(f, at, SEEK_SET);
	while (fgets(line, sizeof line, f))
		if ((p = strstr(line, "ignoring write of ")) && sscanf(p, "ignoring write of %lu to %lx:4", &v, &offset) == 2)
			n++;
		else if (!strstr(line, "returning zero from"))
			qt_fatal("the model: %s", line);
	at = ftell(f);
	fclose(f);
	return n == 1 && offset == 4 && v == want;
}

static void panel(void)
{
	qt_check(info(PANEL, SYSREG_GIO_HAS_LEDS | SYSREG_GIO_HAS_SWITCHES, 0, 0, 4, 4), "LEDs and switches");
	qt_check(leds(PANEL, 0xf, 0xa) == UDI_OK && ignored(0xa) && leds(PANEL, 3, 1) == UDI_OK && ignored(9) &&
		 leds(PANEL, 0x10, 0) == UDI_STAT_NOT_UNDERSTOOD, "four LEDs");
	qt_inject("debug", 0, 8, 0x5, 1);
	qt_check(state_is(PANEL, 9, 5, 0) && state_is(PANEL, 9, 0, 0), "four switches");
	refusals(PANEL, false);
	qt_check(request(PANEL, SYSREG_GIO_OP_RESET, 0, 0, NULL, 0) == UDI_STAT_NOT_SUPPORTED &&
		 set_value(PANEL, SYSREG_GIO_CLOCK, 0, 0, 1000000) == UDI_STAT_NOT_SUPPORTED, "and nothing else");
}

static void integrator(void)
{
	if (!bound(3))
		return;
	module();
	panel();
	/* Its interrupt is an input of the other controller: next case. */
	qt_check(info(CONTROL, 0, 0x41034003, 0, 0, 0), "a baseboard without an interrupt has no events");
	refusals(CONTROL, false);
	qt_check(leds(CONTROL, 0, 0) == UDI_STAT_NOT_SUPPORTED, "nor LEDs");
	unbind(PANEL, false);
	qt_rescan();
	qt_check(bound(3) && leds(MODULE, 1, 1) == UDI_OK && reg(CORE + 0x0c) == 5, "bound again, they work");
	unbind(MODULE, true);
}

static void put_in(bool in)
{
	qt_set_line("/machine/unattached/device[8]", "mmc-cardin", 0, in);
}

static void cards(void)
{
	unsigned code = 99, i;

	if (!bound(1))
		return;
	qt_check(info(0, SYSREG_GIO_HAS_EVENTS, 0x41034003, 0, 0, 0) && !mk_gio_events(0, NULL), "baseboard");
	for (i = 1; i <= 3; i++) {
		put_in(true);
		if (!qt_check(QT_WAIT(mk_gio_events(0, &code) == i, 10) && code == SYSREG_GIO_EVENT_CARD &&
			      qt_interrupts("control") == i && !(reg(BASE + 8) & 8) && !qt_line_level(3), "card %u", i))
			return;
		put_in(false);
		qt_run(2000);
	}
	qt_check(mk_gio_events(0, NULL) == 3, "taking it out is no event");
	qt_set_line("/machine/unattached/device[8]", "mmc-wprot", 0, true);
	qt_check(state_is(0, 0, 0, SYSREG_GIO_CARD_LOCKED), "write-protected");
	qt_set_line("/machine/unattached/device[8]", "mmc-wprot", 0, false);
	qt_check(state_is(0, 0, 0, 0), "or not");

	qt_inject("control", 0, 8, 0, 1);
	put_in(true);
	qt_run(3000);
	qt_check(!qt_injections_left() && qt_unclaimed() == 1 && mk_gio_events(0, NULL) == 4,
		 "an interrupt of another device is not claimed");

	/* Unbind with an interrupt that has not arrived and a queue. */
	put_in(false);
	qt_hold_interrupts(true);
	put_in(true);
	for (i = 0; i < MK_GIO_SLOTS; i++) {
		static uint32_t w[MK_GIO_SLOTS][3];

		mk_gio_start(0, (int)i, SYSREG_GIO_OP_STATE, 0, w[i], 12);
	}
	qt_unbind_start("versatile_sysreg");
	qt_hold_interrupts(false);
	qt_check(QT_WAIT(qt_unbound(), 100), "unbound with an interrupt on its way");
	for (i = code = 0; i < MK_GIO_SLOTS; i++)
		code += (unsigned)mk_gio_done(0, (int)i, NULL, NULL);
	qt_check(code == MK_GIO_SLOTS, "all requests came back");
	put_in(false);
	qt_rescan();
	put_in(true);
	qt_check(QT_WAIT(mk_gio_events(0, NULL) == 1, 10), "bound again, it works");
}

/* ---- descriptions and hardware that the driver must refuse ------------------------------- */

static struct qt_device odd;

static unsigned found(void)
{
	qt_rescan();
	qt_run(5000);
	return qt_bound("versatile_sysreg") + (unsigned)mk_gio_units() * 100;
}

static void probe_as(const struct qt_device *d, uint32_t size, uint32_t id, uint32_t bad_id, uint32_t counter_at)
{
	odd = *d;
	qt_check(found() == 101, "%s is bound", d->compatible[0]);
	odd.regs[0].size = size - 4;
	qt_check(!found(), "not with 0x%x bytes", size - 4);
	odd.regs[0].size = size;
	qt_check(found() == 101, "but with 0x%x", size);
	qt_inject(d->name, 0, id, 0xffffffff, 1);
	qt_check(!found() && !qt_injections_left(), "nobody there");
	if (bad_id != 0xffffffff) {
		qt_inject(d->name, 0, id, bad_id, 1);
		qt_check(!found() && !qt_injections_left(), "another ID");
	}
	if (counter_at) {
		qt_inject(d->name, 0, counter_at, 1234, 2);
		qt_check(!found() && !qt_injections_left(), "a counter that stands still");
	}
	qt_check(found() == 101 && no_event(), "the good one again");
}

/* ---- cases -------------------------------------------------------------------------------- */

#define BLOCK(n, c, address, length, ...) \
	{ .name = n, .compatible = { c, "syscon" }, .regs = { { .base = address, .size = length, .widths = 4 } }, __VA_ARGS__ }
static const struct qt_device
	vexpress_regs = BLOCK("sysreg", "arm,vexpress-sysreg", SYS, 0x1000),
	versatile_regs = BLOCK("sysreg", "arm,versatile-sysreg", SYS, 0x1000),
	eb_regs = BLOCK("sysreg", "arm,realview-eb-syscon", SYS, 0x1000),
	pba8_regs = BLOCK("sysreg", "arm,realview-pba8-syscon", SYS, 0x1000),
	pbx_regs = BLOCK("sysreg", "arm,realview-pbx-syscon", SYS, 0x1000),
	module_regs = BLOCK("module", "arm,core-module-integrator", CORE, 0x200),
	control_quiet = BLOCK("control", "arm,integrator-cp-syscon", BASE, 0x100),
	control_regs = BLOCK("control", "arm,integrator-cp-syscon", BASE, 0x100, .irqs = { QT_LINE(3) }),
	debug_regs = BLOCK("debug", "arm,integrator-cp-debug", INTEGRATOR_DEBUG, 0x100);

static void probe_express(void) { probe_as(&vexpress_regs, 0xac, 0, 0, 0x5c); }
static void probe_integrator(void)
{
	probe_as(&module_regs, 0x40, 0, 0x12345678, 0x28);
	probe_as(&control_quiet, 0x10, 0, 0, 0);
	probe_as(&debug_regs, 0x0c, 4, 0xffffffff, 0);
}

static void prepare_express(void) { odd = vexpress_regs; }
static void prepare_integrator(void) { odd = module_regs; }

#define BOARD(m) { .name = m, .qemu = "arm", .machine = m, .args = QT_LIST("-audio", "none") }
static const struct qt_board vexpress_a9 = BOARD("vexpress-a9"), versatilepb = BOARD("versatilepb"),
	realview_eb = BOARD("realview-eb"), realview_pb_a8 = BOARD("realview-pb-a8"),
	realview_pbx_a9 = BOARD("realview-pbx-a9");

#define PAUSE "-action", "shutdown=pause"
#define CASE(n, b, d, f) { .name = n, .board = &b, .devices = QT_DEVICES(&d), .args = QT_LIST(PAUSE), .run = f }
const struct qt_case qt_cases[] = {
	CASE("vexpress", vexpress_a9, vexpress_regs, express),
	CASE("versatile", versatilepb, versatile_regs, older),
	CASE("realview-eb", realview_eb, eb_regs, older),
	CASE("realview-pb-a8", realview_pb_a8, pba8_regs, older),
	CASE("realview-pbx-a9", realview_pbx_a9, pbx_regs, older),
	{ .name = "integrator", .board = &integratorcp, .devices = QT_DEVICES(&module_regs, &control_quiet, &debug_regs),
	  .args = QT_LIST(PAUSE, "-d", "guest_errors,unimp"), .run = integrator,
	  .guest_errors = "the model logs each access to the LEDs and switches, which the test reads" },
	{ .name = "integrator-cards", .board = &integratorcp, .devices = QT_DEVICES(&control_regs),
	  .intercept = INTEGRATOR_SIC, .run = cards },
	{ .name = "probe-vexpress", .board = &vexpress_a9, .devices = QT_DEVICES(&odd), .prepare = prepare_express,
	  .args = QT_LIST(PAUSE), .run = probe_express },
	{ .name = "probe-integrator", .board = &integratorcp, .devices = QT_DEVICES(&odd), .prepare = prepare_integrator,
	  .args = QT_LIST(PAUSE), .run = probe_integrator },
	{0}
};
