/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_ged against QEMU's acpi-ged of x86 microvm, Arm virt and LoongArch virt.
 * QMP presses the power button, plugs memory and asks for its removal. What
 * the driver reports is compared with QEMU's own list of memory devices, and
 * what it does with QMP events.
 */
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <udi.h>
#include "../udi_syscon_power/syscon_power_gio.h"
#include "ged_gio.h"
#include "mk_gio.h"
#include "qtest.h"
#include "osdep/host.h"

#define PAUSE "-action", "shutdown=pause,panic=none"
#define MIB ((uint64_t)1 << 20)

static const struct qt_board microvm = {
	.name = "microvm", .qemu = "x86_64", .machine = "microvm,acpi=on", .args = QT_LIST(PAUSE),
	.intercept = { .path = "/machine/unattached/device[28]", .output = "sysbus-irq" },
};
static const struct qt_board microvm_i386 = {
	.name = "microvm-i386", .qemu = "i386", .machine = "microvm,acpi=on", .args = QT_LIST(PAUSE),
	.intercept = { .path = "/machine/unattached/device[28]", .output = "sysbus-irq" },
};
/* The device exists only with firmware, which is one page of zeroes here, as no
 * CPU runs. Two NUMA nodes give a module a node to be in. */
static const struct qt_board arm_virt_acpi = {
	.name = "arm-virt", .qemu = "aarch64", .machine = "virt,gic-version=2,nvdimm=on",
	.args = QT_LIST("-cpu", "cortex-a57", "-bios", "{dir}/firmware", "-m", "512M,slots=3,maxmem=2G",
			"-object", "memory-backend-ram,id=n0,size=256M", "-numa", "node,memdev=n0",
			"-object", "memory-backend-ram,id=n1,size=256M", "-numa", "node,memdev=n1"),
	.intercept = { .path = "/machine/unattached/device[1]" },	/* the GIC */
};
static const struct qt_board loongarch_virt = {
	.name = "loongarch-virt", .qemu = "loongarch64", .machine = "virt",
	.args = QT_LIST("-m", "1G,slots=2,maxmem=2G", PAUSE),
	.intercept = { .path = "/machine/unattached/device[9]", .output = "sysbus-irq" },
};

#define SELECTOR(b)	{ .base = (b), .size = 4, .widths = 4 }
#define SLEEP(b)	{ .base = (b), .size = 3, .widths = 1 }
#define MEMORY(b)	{ .base = (b), .size = 24, .widths = 1 + 4 }

static const struct qt_device microvm_ged = {
	.name = "ged", .compatible = { "qemu,acpi-ged" },
	.regs = { SELECTOR(0xfea00000), SLEEP(0xfea00200) }, .irqs = { QT_EDGE(0) },
};
static const struct qt_device virt_ged = {
	.name = "ged", .compatible = { "qemu,acpi-ged" },
	.regs = { SELECTOR(0x09080000), MEMORY(0x09070000) }, .irqs = { QT_EDGE(9) },
};
static const struct qt_device loongarch_ged = {
	.name = "ged", .compatible = { "qemu,acpi-ged" },
	.regs = { SELECTOR(0x100e0000), MEMORY(0x100e0004), SLEEP(0x100e001c) }, .irqs = { QT_EDGE(0) },
};

/* The driver's children come in this order. */
#define EVENTS	0
#define POWER	1

static void firmware(void)
{
	static const char zero[4096];

	qt_save("firmware", zero, sizeof zero);
}

static bool bound(int units, const char *when)
{
	return qt_check(qt_bound("ged") == 1 && mk_gio_units() == units, "the driver and %d clients are bound %s",
			units, when);
}

/* ---- events ---------------------------------------------------------------- */

static unsigned seen;

/* The events since the last call: one with this code, or with -1 none. */
static bool event(int code, const char *what)
{
	unsigned last = 99, n;

	QT_WAIT(mk_gio_events(EVENTS, NULL) != seen, code < 0 ? 20 : 100);
	qt_run(2000);
	n = mk_gio_events(EVENTS, &last) - seen;
	seen += n;
	if (code < 0)
		return qt_check(n == 0, "%s: %u events", what, n);
	return qt_check(n == 1 && last == (unsigned)code, "%s: %u event, code %u", what, n, last);
}

static void press(void)
{
	if (!qt_fault("no-press"))
		qt_qmp("{\"execute\": \"system_powerdown\"}");
	qt_qemu_finish();
}

static void button(void)
{
	const struct qt_device *d = qt_case->devices[0];
	int units = d == &virt_ged ? 1 : 2;
	unsigned long before;
	unsigned n, last = 99;

	if (!bound(units, "at first"))
		return;
	event(-1, "before the button is pressed");
	before = qt_interrupts("ged");
	press();
	event(GED_GIO_EVENT_POWER, "power button");
	qt_check(qt_interrupts("ged") == before + 1, "one interrupt");
	qt_check(qt_read(d->regs[0].base, 4, QT_LITTLE) == 0, "the driver took the event from the selector");
	for (n = 0; n < 10; n++) {
		press();
		qt_run(1000);
	}
	n = mk_gio_events(EVENTS, NULL) - seen;
	seen += n;
	qt_check(n == 10, "%u of 10 more", n);

	/* The device has one bit for all of them. */
	qt_hold_interrupts(true);
	press();
	press();
	event(-1, "pressed twice while interrupts are held back");
	qt_hold_interrupts(false);
	event(GED_GIO_EVENT_POWER, "and let through");

	/* Interrupts while the driver does not run. Three use up the bridge's
	 * control blocks but one. An event after that has to stay in the selector
	 * until the interrupt is armed again. Another number shows which read it
	 * came from. */
	for (n = 0; n < 5; n++) {
		if (n == 3)
			qt_inject("ged", 0, 0, 1 << GED_GIO_EVENT_CPU, 1);
		press();
		qt_run_isrs();
	}
	qt_check(qt_injections_left() == 1, "without a control block left the selector is not read");
	qt_run(2000);
	n = mk_gio_events(EVENTS, &last) - seen;
	seen += n;
	qt_check(n > 1 && last == GED_GIO_EVENT_CPU && !qt_injections_left(),
		 "it is when they are back: %u events, the last one %u", n, last);
	press();
	event(GED_GIO_EVENT_POWER, "and the button still works");

	/* Bits that QEMU does not set by itself here. Interrupts still need a press. */
	qt_inject("ged", 0, 0, 0x8008, 1);
	press();
	qt_run(2000);
	n = mk_gio_events(EVENTS, NULL) - seen;
	seen += n;
	qt_check(n == 2 && !qt_injections_left(), "two events in one read: %u", n);
	qt_inject("ged", 0, 0, 0xffffffff, 1);
	press();
	event(-1, "a selector of all ones");

	/* The pulse of this one is over before the driver is there. */
	qt_unbind("ged");
	press();
	qt_run(1000);
	qt_rescan();
	seen = 0;
	if (bound(units, "again"))
		event(GED_GIO_EVENT_POWER, "pressed while no driver was bound");
	/* This one comes between the first look at the selector and the interrupt.
	 * Its pulse is never delivered: the driver has to look again. */
	qt_unbind("ged");
	qt_inject("ged", 0, 0, 0, 1);
	qt_inject_also("ged", 0, 0, qt_fault("no-press") ? 0 : 1 << GED_GIO_EVENT_POWER, 1);
	qt_rescan();
	seen = 0;
	if (bound(units, "a third time"))
		event(GED_GIO_EVENT_POWER, "pressed while the driver was binding");
	press();
	event(GED_GIO_EVENT_POWER, "and pressed again");
	qt_unbind("ged");
}

/* ---- memory slots ------------------------------------------------------------ */

struct slot {
	uint64_t address, size;
	uint32_t node, flags;
};

static uint32_t le32(const uint8_t *p)
{
	return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;
}

static struct slot slot(unsigned n)
{
	uint8_t b[GED_GIO_SLOT_SIZE];
	unsigned st = mk_gio(EVENTS, GED_GIO_OP_SLOT, n, b, sizeof b, 100);
	struct slot s = { 0 };

	if (!qt_check(st == UDI_OK, "slot %u read, status %u", n, st))
		return s;
	s.address = le32(b) | (uint64_t)le32(b + 4) << 32;
	s.size = le32(b + 8) | (uint64_t)le32(b + 12) << 32;
	s.node = le32(b + 16);
	s.flags = le32(b + 20);
	return s;
}

static bool empty(unsigned n)
{
	struct slot s = slot(n);

	return !s.address && !s.size && !s.node && !s.flags;
}

static unsigned request(int unit, unsigned op, uint32_t low, uint32_t high)
{
	return mk_gio(unit, op, (uint64_t)high << 32 | low, NULL, 0, 100);
}

static uint64_t number(const char *json, const char *name)
{
	const char *at = strstr(json, name);

	return at ? strtoull(at + strlen(name), NULL, 10) : ~0ull;
}

static void plug(const char *model, unsigned n, unsigned mib, unsigned node)
{
	qt_qmp("{\"execute\": \"object-add\", \"arguments\": {\"qom-type\": \"memory-backend-ram\", "
	       "\"id\": \"mem%u\", \"size\": %" PRIu64 "}}", n, mib * MIB);
	qt_qmp("{\"execute\": \"device_add\", \"arguments\": {\"driver\": \"%s\", \"id\": \"dimm%u\", "
	       "\"memdev\": \"mem%u\", \"node\": %u}}", model, n, n, node);
	qt_qemu_finish();
}

static void unplug(unsigned n)
{
	qt_qmp("{\"execute\": \"device_del\", \"arguments\": {\"id\": \"dimm%u\"}}", n);
	qt_qemu_finish();
}

/* The next QMP event of this name contains a text. */
static bool told(const char *name, const char *text)
{
	const char *line;

	qt_qemu_finish();
	qt_qmp("{\"execute\": \"query-status\"}");
	line = qt_qmp_event(name);
	if (!line || !strstr(line, text))
		qt_log("%s: %s", name, line ? line : "no event");
	return line && strstr(line, text);
}

static void slots(void)
{
	bool arm = qt_case->devices[0] == &virt_ged;
	unsigned mib = qt_fault("other-size") ? 256 : 128, st, n, refused = 0, done = 0;
	uint8_t b[GED_GIO_SLOT_SIZE + 4];
	const char *line;
	struct slot s;

	if (!bound(arm ? 1 : 2, "at first"))
		return;
	qt_check(empty(0) && empty(1), "the slots are empty");
	qt_check(empty(200) && empty(0xffffffff), "slots that do not exist too");

	plug("pc-dimm", 0, mib, arm ? 1 : 0);
	event(GED_GIO_EVENT_MEMORY, "a module is plugged in");
	s = slot(0);
	line = qt_qmp("{\"execute\": \"query-memory-devices\"}");
	qt_check(s.size == 128 * MIB && s.size == number(line, "\"size\": ") && s.address != 0 &&
		 s.address == number(line, "\"addr\": ") && s.node == (arm ? 1 : 0) &&
		 s.node == number(line, "\"node\": "),
		 "slot 0 has %" PRIu64 " MiB at %#" PRIx64 " in node %u, as QEMU says", s.size / MIB, s.address, s.node);
	qt_check(s.flags == (GED_GIO_SLOT_USED | GED_GIO_SLOT_INSERTED), "it is new: flags %u", s.flags);
	qt_check(empty(1), "slot 1 is still empty");
	st = request(EVENTS, GED_GIO_OP_SEEN, 0, GED_GIO_SLOT_INSERTED);
	qt_check(st == UDI_OK && slot(0).flags == GED_GIO_SLOT_USED, "it is not new any more");

	/* ACPI: a device check (1) that worked (0), and one that did not (1). */
	st = request(EVENTS, GED_GIO_OP_STATUS, 0, 1 << 16 | (qt_fault("other-status") ? 1 : 0));
	qt_check(st == UDI_OK && told("ACPI_DEVICE_OST", "\"device\": \"dimm0\", \"source\": 1, \"status\": 0, \"slot\": \"0\""),
		 "QEMU is told that the memory is in use");
	st = request(EVENTS, GED_GIO_OP_STATUS, 1, 0x103u << 16 | 0x82);
	qt_check(st == UDI_OK && told("ACPI_DEVICE_OST", "\"source\": 259, \"status\": 130, \"slot\": \"1\""),
		 "and larger numbers for the other slot");

	unplug(0);
	event(GED_GIO_EVENT_MEMORY, "its removal is requested");
	qt_check(slot(0).flags == (GED_GIO_SLOT_USED | GED_GIO_SLOT_REMOVE), "the slot says so");
	st = request(EVENTS, GED_GIO_OP_SEEN, 0, GED_GIO_SLOT_REMOVE);
	qt_check(st == UDI_OK && slot(0).flags == GED_GIO_SLOT_USED && !qt_qmp_event("DEVICE_DELETED"),
		 "the request is taken, the module is still there");
	st = request(EVENTS, GED_GIO_OP_EJECT, 0, 0);
	qt_check(st == UDI_OK && told("DEVICE_DELETED", "\"device\": \"dimm0\"") && empty(0), "ejected");
	line = qt_qmp("{\"execute\": \"query-memory-devices\"}");
	qt_check(strstr(line, "\"return\": []") != NULL, "QEMU has no memory device left");
	qt_check(request(EVENTS, GED_GIO_OP_EJECT, 0, 0) == UDI_STAT_INVALID_STATE &&
		 request(EVENTS, GED_GIO_OP_EJECT, 200, 0) == UDI_STAT_INVALID_STATE, "an empty slot cannot be ejected");

	/* The register says that the module stayed. */
	plug("pc-dimm", 1, 128, 0);
	event(GED_GIO_EVENT_MEMORY, "the next one");
	qt_inject("ged", 1, 0x14, 1, 2);
	st = request(EVENTS, GED_GIO_OP_EJECT, 0, 0);
	qt_check(st == UDI_STAT_HW_PROBLEM && !qt_injections_left(), "a module that stays is an error");
	told("DEVICE_DELETED", "");

	/* Numbers that no module here has, in each register that is read */
	qt_inject("ged", 1, 0x00, 0x89abc000, 1);
	qt_inject_also("ged", 1, 0x04, 0x01234567, 1);
	qt_inject_also("ged", 1, 0x08, 0x76543000, 1);
	qt_inject_also("ged", 1, 0x0c, 0x0fedcba9, 1);
	qt_inject_also("ged", 1, 0x10, 0x80000003, 1);
	qt_inject_also("ged", 1, 0x14, 0xff, 1);
	s = slot(1);
	qt_check(s.address == 0x0123456789abc000 && s.size == 0x0fedcba976543000 && s.node == 0x80000003 &&
		 s.flags == 7 && !qt_injections_left(), "all 64 bits arrive, and flags without a meaning do not");

	if (arm) {
		plug("nvdimm", 2, 128, 0);
		event(GED_GIO_EVENT_NVDIMM, "an NVDIMM");
	}

	refused += request(EVENTS, GED_GIO_OP_SLOT, 0, 0) == UDI_STAT_NOT_UNDERSTOOD;
	refused += mk_gio(EVENTS, GED_GIO_OP_SLOT, 0, b, sizeof b, 100) == UDI_STAT_NOT_UNDERSTOOD;
	refused += mk_gio(EVENTS, GED_GIO_OP_SLOT, 1ull << 32, b, GED_GIO_SLOT_SIZE, 100) == UDI_STAT_NOT_UNDERSTOOD;
	refused += request(EVENTS, GED_GIO_OP_SEEN, 0, 0) == UDI_STAT_NOT_UNDERSTOOD;
	refused += request(EVENTS, GED_GIO_OP_SEEN, 0, GED_GIO_SLOT_USED) == UDI_STAT_NOT_UNDERSTOOD;
	refused += request(EVENTS, GED_GIO_OP_SEEN, 0, 8) == UDI_STAT_NOT_UNDERSTOOD;
	refused += request(EVENTS, GED_GIO_OP_EJECT, 0, 1) == UDI_STAT_NOT_UNDERSTOOD;
	refused += request(EVENTS, POWER_GIO_OP_OFF, 0, 0) == UDI_STAT_NOT_SUPPORTED;
	qt_check(refused == 8, "%u of 8 malformed requests are refused", refused);

	/* The driver has half of these before the unbind. The unbind overtakes the
	 * rest. The client reports any that is kept. */
	for (n = 0; n < MK_GIO_SLOTS; n++) {
		if (mk_gio_start(EVENTS, (int)n, GED_GIO_OP_SEEN, (uint64_t)GED_GIO_SLOT_REMOVE << 32, NULL, 0))
			qt_fatal("request %u was not accepted", n);
		if (n == MK_GIO_SLOTS / 2 - 1)
			qt_poll();
	}
	qt_unbind("ged");
	for (n = 0; n < MK_GIO_SLOTS; n++)
		if (mk_gio_done(EVENTS, (int)n, &st, NULL))
			done += st == (n < MK_GIO_SLOTS / 2 ? UDI_OK : UDI_STAT_TERMINATED);
	qt_check(done == MK_GIO_SLOTS, "unbound with requests: the first %d worked, the others were ended: %u of %d",
		 MK_GIO_SLOTS / 2, done, MK_GIO_SLOTS);
}

/* ---- power --------------------------------------------------------------------- */

/* The next event of the kind is there and has the reason. No other one is. */
static bool ended(const char *name, const char *reason)
{
	char text[100];

	snprintf(text, sizeof text, "\"reason\": \"%s\"", reason);
	return told(name, text) && !qt_qmp_event("SHUTDOWN") && !qt_qmp_event("RESET");
}

static bool runs(void)
{
	qt_qemu_finish();
	qt_qmp("{\"execute\": \"query-status\"}");
	return !qt_qmp_event("SHUTDOWN") && !qt_qmp_event("RESET");
}

static void ends(unsigned op, const char *name, const char *reason)
{
	uint64_t start = qt_now();
	unsigned status;

	if (qt_fault("other-operation"))
		op = op == POWER_GIO_OP_OFF ? POWER_GIO_OP_RESET : POWER_GIO_OP_OFF;
	if (mk_gio_start(POWER, 0, op, 0, NULL, 0))
		qt_fatal("not accepted");
	qt_run(1000);
	qt_check(ended(name, reason) && !mk_gio_done(POWER, 0, &status, NULL), "%s, %s, and no answer", name, reason);
	qt_check(QT_WAIT(mk_gio_done(POWER, 0, &status, NULL), 1100) && status == UDI_STAT_NOT_RESPONDING &&
		 qt_now() - start >= 1000000000, "as the machine goes on, there is one after %u ms",
		 (unsigned)((qt_now() - start) / 1000000));
}

static void power(void)
{
	unsigned status, busy, n = 0;
	uint8_t b[4] = { 0 };

	if (!bound(2, "at first"))
		return;
	qt_check(runs(), "binding does nothing");
	ends(POWER_GIO_OP_RESET, "RESET", "guest-reset");
	ends(POWER_GIO_OP_OFF, "SHUTDOWN", "guest-shutdown");

	n += request(POWER, POWER_GIO_OP_FAIL, 0, 0) == UDI_STAT_NOT_SUPPORTED;
	n += request(POWER, GED_GIO_OP_EJECT, 0, 0) == UDI_STAT_NOT_SUPPORTED;
	n += request(POWER, POWER_GIO_OP_OFF, 1, 0) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(POWER, POWER_GIO_OP_RESET, 0, 1) == UDI_STAT_NOT_UNDERSTOOD;
	n += mk_gio(POWER, POWER_GIO_OP_OFF, 0, b, 4, 100) == UDI_STAT_NOT_UNDERSTOOD;
	qt_check(n == 5 && runs(), "%u of 5 malformed requests are refused and do nothing", n);
	if (qt_case->devices[0] == &microvm_ged)
		qt_check(mk_gio(EVENTS, GED_GIO_OP_SLOT, 0, b, 4, 100) == UDI_STAT_NOT_SUPPORTED, "it has no slots");

	mk_gio_start(POWER, 0, POWER_GIO_OP_RESET, 0, NULL, 0);
	mk_gio_start(POWER, 1, POWER_GIO_OP_OFF, 0, NULL, 0);
	qt_check(QT_WAIT(mk_gio_done(POWER, 1, &busy, NULL), 10) && busy == UDI_STAT_BUSY && ended("RESET", "guest-reset"),
		 "of two requests, the second is refused and does nothing");
	qt_unbind("ged");
	qt_check(mk_gio_done(POWER, 0, &status, NULL) && status == UDI_STAT_TERMINATED, "unbinding ends the first");
	qt_run(1100000);
	qt_rescan();
	if (bound(2, "again")) {
		mk_gio_start(POWER, 0, POWER_GIO_OP_RESET, 0, NULL, 0);
		qt_unbind("ged");
		qt_check(mk_gio_done(POWER, 0, &status, NULL) && status == UDI_STAT_TERMINATED,
			 "an unbind right after a request ends it");
	}
}

/* ---- what the driver does not take ------------------------------------------------ */

static const struct qt_device cut = {
	.name = "cut", .compatible = { "qemu,acpi-ged" },
	.regs = { { .base = 0xfea00000, .size = 2, .widths = 2 } }, .irqs = { QT_EDGE(0) },
};
static const struct qt_device silent = {
	.name = "silent", .compatible = { "qemu,acpi-ged" }, .regs = { SELECTOR(0xfea00000) },
};
/* A set of a size that says nothing, before the one that is known */
static const struct qt_device odd = {
	.name = "ged", .compatible = { "qemu,acpi-ged" },
	.regs = { SELECTOR(0xfea00000), { .base = 0xfeb00000, .size = 0x200 }, SLEEP(0xfea00200) },
	.irqs = { QT_EDGE(0) },
};

static void refused(void)
{
	if (!bound(2, "to the last of three descriptions, not to those without a selector or an interrupt"))
		return;
	ends(POWER_GIO_OP_RESET, "RESET", "guest-reset");
	qt_unbind("ged");
	if (!qt_fault("present"))
		qt_inject("ged", 0, 0, 0xffffffff, 1);
	qt_rescan();
	qt_check(!qt_injections_left() && mk_gio_units() == 0, "a selector that reads as all ones is refused");
}

/* Every write to the sleep registers, from QEMU's trace. */
static void writes(void)
{
	char line[300], got[100] = "", *at;
	unsigned long long address, value;
	FILE *log;

	if (!bound(2, "at first"))
		return;
	request(POWER, POWER_GIO_OP_OFF, 0, 0);
	qt_run(1100000);
	request(POWER, POWER_GIO_OP_RESET, 0, 0);
	qt_run(1100000);
	qt_qemu_finish();
	log = fopen(qt_path("guest-errors.log"), "r");
	while (log && fgets(line, sizeof line, log))
		if (strstr(line, "memory_region_ops_write") && strstr(line, "acpi-ged") && (at = strstr(line, " addr ")) &&
		    sscanf(at, " addr %llx value %llx", &address, &value) == 2 && strlen(got) < 80)
			sprintf(got + strlen(got), "%llx:%llx ", address & 0xfff, value);
	if (log)
		fclose(log);
	qt_check(!strcmp(got, "201:80 200:34 202:42 "), "wake status, S5 and reset are all that is written: %s", got);
}

const struct qt_case qt_cases[] = {
	{ .name = "button-microvm", .board = &microvm, .devices = QT_DEVICES(&microvm_ged), .run = button },
	{ .name = "button-i386", .board = &microvm_i386, .devices = QT_DEVICES(&microvm_ged), .run = button },
	{ .name = "button-virt", .board = &arm_virt_acpi, .prepare = firmware, .devices = QT_DEVICES(&virt_ged),
	  .run = button },
	{ .name = "button-loongarch", .board = &loongarch_virt, .devices = QT_DEVICES(&loongarch_ged), .run = button },
	{ .name = "slots-virt", .board = &arm_virt_acpi, .prepare = firmware, .devices = QT_DEVICES(&virt_ged),
	  .run = slots },
	{ .name = "slots-loongarch", .board = &loongarch_virt, .devices = QT_DEVICES(&loongarch_ged), .run = slots },
	{ .name = "power-microvm", .board = &microvm, .devices = QT_DEVICES(&microvm_ged), .run = power },
	{ .name = "power-loongarch", .board = &loongarch_virt, .devices = QT_DEVICES(&loongarch_ged), .run = power },
	{ .name = "refused", .board = &microvm, .devices = QT_DEVICES(&cut, &silent, &odd), .run = refused },
	{ .name = "writes", .board = &microvm, .devices = QT_DEVICES(&microvm_ged),
	  .args = QT_LIST("-trace", "memory_region_ops_write"), .run = writes,
	  .guest_errors = "the log holds the trace of register writes" },
	{0}
};
