/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_sunxi_wdt against the H3's watchdog on orangepi-pc and the A10's on
 * cubieboard. The model counts in virtual time, so the test sees when it
 * expires. */
#include <udi.h>
#define UDI_X_WDT_VERSION 0x091
#include <udi_x_wdt.h>
#include "boards/cubieboard.h"
#include "boards/orangepi-pc.h"
#include "qt_wdt.h"

#define H3_WDT_CFG	(H3_TIMER + 0xb4)
#define H3_WDT_MODE	(H3_TIMER + 0xb8)

/* The H3's block has the interval in bits 7:4 and a register that selects a
 * reset. In the A10's the interval is in bits 6:3 and bit 1 selects it. */
static bool a10(void) { return qt_case->board != &orangepi_pc; }
static uint32_t running(unsigned code) { return a10() ? code << 3 | 3 : code << 4 | 1; }
static bool resets(void) { return a10() || qt_read(H3_WDT_CFG, 4, QT_LITTLE) == 1; }

static struct qt_wdt_state request(unsigned op, unsigned ms)
{
	struct qt_wdt_state s = { 0 };

	if (qt_wdt_start(op, ms) || !QT_WAIT(qt_wdt_done(&s), 1000))
		qt_fatal("request %u is not completed", op);
	return s;
}

static uint32_t mode(void) { return (uint32_t)qt_read(a10() ? A10_WDT + 4 : H3_WDT_MODE, 4, QT_LITTLE); }

/* The next expiry comes so long after the given time. */
static void expires(uint64_t since, unsigned ms)
{
	bool fired = QT_WAIT(qt_qmp_event("WATCHDOG"), 20000);
	unsigned us = (unsigned)((qt_now() - since) / 1000);

	qt_check(fired && us >= ms * 1000 && us <= ms * 1000 + 11000, "it expires after %u.%03u ms", us / 1000, us % 1000);
}

static void watchdog(void)
{
	static const struct { unsigned ask, get, code; } timeouts[] = {
		{ 500, 500, 0 }, { 1100, 2000, 2 }, { 7000, 8000, 7 }, { 16000, 16000, 11 },
	};
	const struct qt_wdt_info *info = qt_wdt_info();
	struct qt_wdt_state s;
	uint64_t start;
	unsigned i;

	if (!qt_check(qt_bound("sxiwdt") == 1 && info, "the driver and its client are bound"))
		return;
	qt_check(info->min_ms == 500 && info->max_ms == 16000 && !info->running, "stopped, %u to %u ms", info->min_ms,
		 info->max_ms);
	/* Report an expiry, but do not reset. */
	qt_qmp("{\"execute\": \"set-action\", \"arguments\": {\"watchdog\": \"none\"}}");

	for (i = 0; i < 4; i++) {
		start = qt_now();
		s = request(UDI_X_WDT_START, timeouts[i].ask);
		qt_check(s.status == UDI_OK && s.running && s.timeout_ms == timeouts[i].get &&
			 mode() == running(timeouts[i].code) && resets(),
			 "START %u ms: %u ms in effect, mode 0x%x", timeouts[i].ask, s.timeout_ms, mode());
		expires(start, timeouts[i].get);
	}
	qt_check(request(UDI_X_WDT_START, 16001).status != UDI_OK &&
		 request(UDI_X_WDT_SET_TIMEOUT, 16001).status != UDI_OK && mode() == running(11),
		 "a timeout out of range is refused");

	request(UDI_X_WDT_START, 2000);
	for (i = 0; i < 5; i++) {
		qt_run(1500000);
		start = qt_now();
		if (!qt_fault("no-ping"))
			request(UDI_X_WDT_PING, 0);
	}
	qt_check(!qt_qmp_event("WATCHDOG"), "it does not expire while it is pinged");
	expires(start, 2000);

	qt_run(1000000);	/* QEMU holds events back that come within a second */
	start = qt_now();
	s = request(UDI_X_WDT_RESET_NOW, 0);
	qt_check(s.status == UDI_OK && mode() == running(0) && resets(), "RESET_NOW sets the shortest time");
	expires(start, 500);

	request(UDI_X_WDT_START, 1000);
	s = request(UDI_X_WDT_STOP, 0);
	qt_check(s.status == UDI_OK && !s.running && !(mode() & 1), "STOP clears the enable bit");
	qt_run(3000000);
	qt_check(!qt_qmp_event("WATCHDOG"), "a stopped watchdog does not expire");

	/* By the rules of udi_x_wdt it goes on without a client. */
	start = qt_now();
	request(UDI_X_WDT_START, 3000);
	qt_unbind("sxiwdt");
	expires(start, 3000);
}

#define CASE(case_name, on, device) { .name = case_name, .board = &on, .devices = QT_DEVICES(&device), \
				      .run = watchdog, .max_step_us = 10000 }
const struct qt_case qt_cases[] = {
	CASE("watchdog", orangepi_pc, h3_wdt),
	CASE("a10", cubieboard, a10_wdt),
	{0}
};
