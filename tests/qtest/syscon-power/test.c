/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_syscon_power against virt-ctrl of m68k virt and SiFive's test finisher of
 * RISC-V virt and OpenRISC virt. QMP events tell what became of the machine.
 * Here it outlives its end: QEMU pauses instead of exiting, and the driver runs
 * in another process. So its answer to a machine that goes on is seen too.
 */
#include <stdio.h>
#include <string.h>
#include <udi.h>
#include "../udi_syscon_power/syscon_power_gio.h"
#include "mk_gio.h"
#include "qtest.h"

static const struct qt_board m68k_virt = { .name = "m68k-virt", .qemu = "m68k", .machine = "virt" };
static const struct qt_board riscv64_virt = {
	.name = "riscv64-virt", .qemu = "riscv64", .machine = "virt", .args = QT_LIST("-bios", "none"),
};
static const struct qt_board or1k_virt = { .name = "or1k-virt", .qemu = "or1k", .machine = "virt" };

/* A kernel gets the address in a boot record. There is no device tree on this
 * board, so the name is ours. */
static const struct qt_device virt_ctrl = {
	.name = "ctrl", .compatible = { "qemu,virt-ctrl" }, .regs = { { .base = 0xff009000, .size = 0x100 } },
	.attrs = { QT_BOOL("plat_big_endian", 1) },
};
/* As in the device tree of the board */
static const struct qt_device finisher = {
	.name = "test", .compatible = { "sifive,test1", "sifive,test0", "syscon" },
	.regs = { { .base = 0x00100000, .size = 0x1000, .widths = 2 + 4 } },
};
/* Without the first name, as an older chip */
static const struct qt_device finisher0 = {
	.name = "test", .compatible = { "sifive,test0", "syscon" },
	.regs = { { .base = 0x00100000, .size = 0x1000, .widths = 2 + 4 } },
};
/* The board's device tree has only "syscon", with "big-endian". */
static const struct qt_device finisher_be = {
	.name = "test", .compatible = { "sifive,test1", "sifive,test0", "syscon" },
	.regs = { { .base = 0x96000000, .size = 0x1000, .widths = 2 + 4 } },
	.attrs = { QT_BOOL("plat_big_endian", 1) },
};

static unsigned request(unsigned op, uint64_t offset, void *data, unsigned size, unsigned ms)
{
	return mk_gio(0, op, offset, data, size, ms);
}

static bool bound(const char *when)
{
	return qt_check(qt_bound("syscon_power") == 1 && mk_gio_units() == 1, "driver and client are bound %s", when);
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
static void ends(unsigned op, const char *what, const char *name, const char *reason)
{
	uint64_t start = qt_now();
	unsigned status;

	if (qt_fault("other-operation"))
		op = op == POWER_GIO_OP_OFF ? POWER_GIO_OP_FAIL : POWER_GIO_OP_OFF;
	if (mk_gio_start(0, 0, op, 0, NULL, 0))
		qt_fatal("not accepted");
	qt_run(1000);
	qt_check(event(name, reason), "%s: %s, %s", what, name, reason);
	qt_check(!mk_gio_done(0, 0, &status, NULL) && request(op, 0, NULL, 0, 10) == MK_GIO_FAILED,
		 "no answer yet");
	qt_check(QT_WAIT(mk_gio_done(0, 0, &status, NULL), 1100) && status == UDI_STAT_NOT_RESPONDING &&
		 qt_now() - start >= 1000000000, "as the machine goes on, there is one after %u ms",
		 (unsigned)((qt_now() - start) / 1000000));
}

static void all_three(void)
{
	if (!bound("at first"))
		return;
	qt_check(no_event(), "binding does nothing");
	ends(POWER_GIO_OP_RESET, "reset", "RESET", "guest-reset");
	ends(POWER_GIO_OP_OFF, "off", "SHUTDOWN", "guest-shutdown");
	ends(POWER_GIO_OP_FAIL, "fail", "SHUTDOWN", "guest-panic");
}

/* What the kind of device cannot do, given by the caller, and what none can. */
static void refuses(unsigned op, uint64_t offset)
{
	uint8_t b[4] = { 0 };
	unsigned n = 0;

	qt_check(request(op, offset, NULL, 0, 10) == UDI_STAT_NOT_SUPPORTED, "it has no operation %u with %llu",
		 op - UDI_GIO_OP_CUSTOM, (unsigned long long)offset);
	n += request(POWER_GIO_OP_OFF, 1, NULL, 0, 10) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(POWER_GIO_OP_RESET, 1, NULL, 0, 10) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(POWER_GIO_OP_FAIL, 0x10000, NULL, 0, 10) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(POWER_GIO_OP_OFF, 1ull << 32, NULL, 0, 10) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(POWER_GIO_OP_FAIL, 1ull << 32, NULL, 0, 10) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(POWER_GIO_OP_OFF, 0, b, 4, 10) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(UDI_GIO_OP_CUSTOM + 3, 0, NULL, 0, 10) == UDI_STAT_NOT_SUPPORTED;
	n += request(UDI_GIO_OP_READ, 0, b, 4, 10) != UDI_OK;
	qt_check(n == 8 && no_event(), "%u of 8 malformed requests are refused and do nothing", n);
}

static void virt_ctrl_case(void)
{
	unsigned status, busy;

	all_three();
	refuses(POWER_GIO_OP_FAIL, 1);

	qt_check(!mk_gio_start(0, 0, POWER_GIO_OP_RESET, 0, NULL, 0) && !mk_gio_start(0, 1, POWER_GIO_OP_OFF, 0, NULL, 0),
		 "two requests at once");
	qt_check(QT_WAIT(mk_gio_done(0, 1, &busy, NULL), 10) && busy == UDI_STAT_BUSY && event("RESET", "guest-reset"),
		 "the second is refused and does nothing");
	qt_unbind("syscon_power");
	qt_check(mk_gio_done(0, 0, &status, NULL) && status == UDI_STAT_TERMINATED, "unbinding ends the first");
	qt_run(1100000);
	qt_rescan();
	if (bound("again")) {
		/* Unbind while the write is on its way, or before it is made. */
		mk_gio_start(0, 0, POWER_GIO_OP_RESET, 0, NULL, 0);
		qt_unbind("syscon_power");
		qt_check(mk_gio_done(0, 0, &status, NULL) && status == UDI_STAT_TERMINATED,
			 "an unbind right after a request ends it");
	}
}

static void finisher_case(void)
{
	all_three();
	qt_unbind("syscon_power");
}

/* The code for the exit status, from QEMU's trace of register writes. */
static uint32_t last_write(void)
{
	FILE *log = fopen(qt_path("guest-errors.log"), "r");
	unsigned long long address, value;
	uint32_t last = 0;
	char line[300], *at;

	qt_qemu_finish();
	while (log && fgets(line, sizeof line, log))
		if (strstr(line, "memory_region_ops_write") && strstr(line, "sifive.test") && (at = strstr(line, " addr ")) &&
		    sscanf(at, " addr %llx value %llx", &address, &value) == 2 && address == 0x100000)
			last = (uint32_t)value;
	if (log)
		fclose(log);
	return last;
}

static void codes(void)
{
	/* QEMU exits with the last one, and the host wants that to be 0. */
	static const unsigned code[] = { 1, 77, 0x8001, 0xffff, 0 };
	unsigned i, n = 0;

	if (!bound("at first"))
		return;
	for (i = 0; i < 5; i++) {
		unsigned c = qt_fault("other-code") ? code[i] ^ 1 : code[i];

		n += request(POWER_GIO_OP_FAIL, c, NULL, 0, 1100) == UDI_STAT_NOT_RESPONDING &&
			last_write() == (code[i] << 16 | 0x3333) && event("SHUTDOWN", "guest-panic");
	}
	qt_check(n == 5, "%u of 5 failures have their code", n);
	/* This one has no reset. */
	refuses(POWER_GIO_OP_RESET, 0);
}

static const struct qt_device cut = {
	.name = "cut", .compatible = { "qemu,virt-ctrl" }, .regs = { { .base = 0xff009000, .size = 4, .widths = 4 } },
	.attrs = { QT_BOOL("plat_big_endian", 1) },
};

static void refused(void)
{
	qt_check(mk_gio_units() == 1, "of two descriptions, the one without a command register is refused");
	qt_unbind("syscon_power");
	if (!qt_fault("no-feature"))
		qt_inject("ctrl", 0, 0, 0xfffffffe, 1);		/* no power control */
	qt_rescan();
	qt_check(!qt_injections_left() && mk_gio_units() == 0, "a device without the feature is refused");
	qt_inject("ctrl", 0, 0, 0xffffffff, 1);
	qt_rescan();
	qt_check(!qt_injections_left() && mk_gio_units() == 0, "so is one that reads as all ones");
	qt_rescan();
	if (bound("after that"))
		ends(POWER_GIO_OP_OFF, "off", "SHUTDOWN", "guest-shutdown");
}

#define PAUSE "-action", "shutdown=pause,panic=none"
const struct qt_case qt_cases[] = {
	{ .name = "virt-ctrl", .board = &m68k_virt, .devices = QT_DEVICES(&virt_ctrl), .args = QT_LIST(PAUSE),
	  .run = virt_ctrl_case },
	{ .name = "finisher", .board = &riscv64_virt, .devices = QT_DEVICES(&finisher), .args = QT_LIST(PAUSE),
	  .run = finisher_case },
	{ .name = "finisher-be", .board = &or1k_virt, .devices = QT_DEVICES(&finisher_be), .args = QT_LIST(PAUSE),
	  .run = finisher_case },
	{ .name = "codes", .board = &riscv64_virt, .devices = QT_DEVICES(&finisher0),
	  .args = QT_LIST(PAUSE, "-trace", "memory_region_ops_write"), .run = codes,
	  .guest_errors = "the log holds the trace of register writes" },
	{ .name = "refused", .board = &m68k_virt, .devices = QT_DEVICES(&cut, &virt_ctrl), .args = QT_LIST(PAUSE),
	  .run = refused },
	{0}
};
