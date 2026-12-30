/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_bcm2835_wdt against the power-management block of raspi0. The model
 * does not count down: a write that arms the watchdog resets the machine at
 * once. qmp_pause turns that into a pause, so that the registers can be read
 * afterwards.
 */
#include <string.h>
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include "boards/raspi0.h"
#include "bcm2835_wdt_gio.h"
#include "mk_gio.h"

#define RSTC		(RASPI0_PM + 0x1c)
#define RSTS		(RASPI0_PM + 0x20)
#define WDOG		(RASPI0_PM + 0x24)
#define PASSWORD	0x5a000000
#define ARMED		0x122		/* reset value 0x102 with "full reset" */
#define TICKS(ms)	((ms) * 65536u / 1000)

static uint32_t reg(uint32_t address) { return (uint32_t)qt_read(address, 4, QT_LITTLE); }

static unsigned request(unsigned op, void *data, unsigned size)
{
	return mk_gio(0, op, 0, data, size, 1000);
}

static unsigned with_argument(unsigned op, uint32_t argument)
{
	return request(op, &argument, 4);
}

static void expect_status(uint32_t flags, uint32_t timeout, uint32_t left, uint32_t reason)
{
	uint32_t s[8] = { 0 };

	qt_check(request(BCMWDT_OP_STATUS, s, sizeof s) == UDI_OK, "STATUS is answered");
	qt_check(s[0] == flags && s[1] == timeout && s[2] == left,
		 "STATUS: flags %u, timeout %u ms, %u ms left", s[0], s[1], s[2]);
	qt_check(s[4] == reason && s[7] == BCMWDT_MAX_TIMEOUT_MS, "STATUS: reset reason %u, longest timeout %u ms",
		 s[4], s[7]);
}

/* The model resets, which the actions below turn into a shutdown event. */
static void expect_event(const char *reason)
{
	const char *event = qt_qmp_event("SHUTDOWN");

	/* The event has the time of day in it. Print it only if it is wrong. */
	if (!qt_check(event && strstr(event, reason), "the machine stops: %s", reason))
		qt_log("%s", event ? event : "no event");
}

static void qmp_pause(void)
{
	qt_qmp("{\"execute\": \"set-action\", \"arguments\": {\"reboot\": \"shutdown\", \"shutdown\": \"pause\"}}");
	qt_check(qt_bound("bcmwdt") == 1 && mk_gio_units() == 1, "the driver and its client are bound");
}

static void watchdog(void)
{
	uint32_t ms = qt_fault("wrong-timeout") ? 2001 : 2000;
	unsigned char byte = 0;

	qmp_pause();
	expect_status(0, 0, 0, BCMWDT_REASON_POWER_ON);
	qt_check(request(BCMWDT_OP_PING, NULL, 0) == UDI_STAT_INVALID_STATE, "PING is refused while stopped");
	qt_check(with_argument(BCMWDT_OP_START, 0) == UDI_STAT_NOT_UNDERSTOOD, "START 0 is refused");
	qt_check(with_argument(BCMWDT_OP_START, BCMWDT_MAX_TIMEOUT_MS + 1) == UDI_STAT_NOT_UNDERSTOOD,
		 "START beyond the longest timeout is refused");
	qt_check(request(UDI_GIO_OP_READ, &byte, 1) == UDI_STAT_NOT_SUPPORTED, "READ is refused");
	qt_check(reg(RSTC) == 0x102 && reg(WDOG) == 0, "no refused request reaches the registers");

	if (qt_fault("dead-block"))
		qt_inject("watchdog", 0, 0x1c, 0xffffffff, 100);
	qt_check(with_argument(BCMWDT_OP_START, 2000) == UDI_OK, "START 2000 ms");
	qt_check(reg(WDOG) == TICKS(ms) && reg(RSTC) == ARMED, "the counter is 0x%x and armed (0x%x)", reg(WDOG),
		 reg(RSTC));
	expect_event("guest-reset");
	expect_status(BCMWDT_F_RUNNING | BCMWDT_F_ARMED, 2000, 2000, BCMWDT_REASON_POWER_ON);
	qt_write(WDOG, 4, QT_LITTLE, PASSWORD | TICKS(500));
	expect_status(BCMWDT_F_RUNNING | BCMWDT_F_ARMED, 2000, 500, BCMWDT_REASON_POWER_ON);
	qt_check(request(BCMWDT_OP_PING, NULL, 0) == UDI_OK && reg(WDOG) == TICKS(2000), "PING reloads the counter");
	qt_check(request(BCMWDT_OP_STOP, NULL, 0) == UDI_OK && reg(RSTC) == 0x102, "STOP disarms");
	expect_status(0, 2000, 0, BCMWDT_REASON_POWER_ON);

	/* A block that reads all ones is gone. It must not be written. */
	qt_inject("watchdog", 0, 0x1c, 0xffffffff, 1);
	qt_check(with_argument(BCMWDT_OP_START, 1000) == UDI_STAT_NOT_RESPONDING && !qt_injections_left() &&
		 reg(RSTC) == 0x102, "START on a dead block fails without a write");

	qt_check(with_argument(BCMWDT_OP_START, BCMWDT_MAX_TIMEOUT_MS) == UDI_OK && reg(WDOG) == 0xfffbe,
		 "START with the longest timeout");
	qt_unbind("bcmwdt");
	qt_check(reg(RSTC) == 0x102, "unbinding stops the watchdog");
}

static void reset(void)
{
	qmp_pause();
	qt_check(with_argument(BCMWDT_OP_RESET, 63) == UDI_STAT_NOT_UNDERSTOOD && reg(RSTS) == 0x1000,
		 "RESET to the halt partition is refused");
	qt_check(with_argument(BCMWDT_OP_RESET, 37) == UDI_OK, "RESET to partition 37");
	/* 37 is 100101: every bit goes to twice its position. */
	qt_check(reg(RSTS) == (qt_fault("wrong-partition") ? 0x1400 : 0x1411), "the partition is stored (0x%x)",
		 reg(RSTS));
	expect_event("guest-reset");
}

static void halt(void)
{
	qmp_pause();
	qt_check(request(BCMWDT_OP_HALT, NULL, 0) == UDI_OK && reg(RSTS) == 0x1555, "HALT stores partition 63");
	expect_event("guest-shutdown");
}

/* What the block says when the driver binds. */
static void reasons(void)
{
	static const struct { uint32_t rsts, reason, partition; } found[] = {
		{ 0x1000, BCMWDT_REASON_POWER_ON, 0 },
		{ 0x0020, BCMWDT_REASON_WATCHDOG, 0 },
		{ 0x0555, BCMWDT_REASON_HALTED, 63 },
		{ 0x0404, BCMWDT_REASON_UNKNOWN, 34 },
	};
	uint32_t s[8];
	unsigned i;

	for (i = 0; i < 4; i++) {
		qt_write(RSTS, 4, QT_LITTLE, PASSWORD | found[i].rsts);
		qt_rescan();
		memset(s, 0xee, sizeof s);
		qt_check(request(BCMWDT_OP_STATUS, s, sizeof s) == UDI_OK && s[3] == found[i].rsts &&
			 s[4] == found[i].reason && s[5] == found[i].partition,
			 "status register 0x%x at bind: reason %u, partition %u", s[3], s[4], s[5]);
	}
}

#define CASE(function) { .name = #function, .board = &raspi0, .devices = QT_DEVICES(&raspi0_pm), .run = function }
const struct qt_case qt_cases[] = { CASE(watchdog), CASE(reset), CASE(halt), CASE(reasons), {0} };
