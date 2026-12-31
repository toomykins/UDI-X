/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's Generic Event Device: the power button on both boards, sleep control
 * on x86 microvm, and memory slots on Arm virt. drive.py does what has to come from
 * outside, and compares what the driver says with what QEMU says. */
#include "group.h"
#include <udi.h>
#include "syscon_power_gio.h"
#include "ged_gio.h"
#include "mk_gio.h"
#include "mk_udi.h"

/* The driver's children come in this order. */
#define EVENTS	0
#define POWER	1

static unsigned seen;		/* events so far */

static int
arrived(void)
{
	return mk_gio_events(EVENTS, 0) != seen;
}

/* One more event, with this code. */
static int
event(unsigned code)
{
	unsigned last = 99, n;

	mk_wait(arrived, 2000);
	mk_udi_run(20);
	n = mk_gio_events(EVENTS, &last) - seen;
	seen += n;
	if (n == 1 && last == code)
		return 1;
	mk_printf("%u events, the last one %u, instead of one %u\n", n, last, code);
	return 0;
}

static int
interrupt_line(void)
{
#ifdef __x86_64__
	return 9;
#else
	return mk_plat_by_compatible("qemu,acpi-ged", 0)->irq[0];
#endif
}

static int
button(void)
{
	mk_u64 before = mk_irq_count(interrupt_line());
	int i;

	if (!mk_host("press", 0, 0))
		return 0;
	if (!event(GED_GIO_EVENT_POWER))
		return mk_fail("no power button event");
	mk_pass("the power button");
	for (i = 0; i < 5; i++)
		if (!mk_host("press", 0, 0) || !event(GED_GIO_EVENT_POWER))
			return mk_fail("press %d after the first", i + 1);
	if (mk_irq_count(interrupt_line()) - before != 6)
		return mk_fail("%lu interrupts", mk_irq_count(interrupt_line()) - before);
	return mk_pass("five more, with an interrupt each");
}

static void
unbind(void)
{
	if (mk_unbind("ged", 5000) && mk_bound("ged") == 0 && mk_gio_units() == 0)
		mk_pass("the driver is unbound");
	else
		mk_fail("unbind");
}

#ifdef __x86_64__

static void
end(unsigned op, const char *what)
{
	unsigned status;

	if (!mk_host(what, 0, 0))
		return;
	status = mk_gio(POWER, op, 0, 0, 0, 5000);
	mk_fail("%s: the machine still runs, status %u", what, status);
}

static void
test(void)
{
	char boot[8], data[GED_GIO_SLOT_SIZE];

	if (mk_bound("ged") != 1 || mk_gio_units() != 2) {
		mk_fail("no event device");
		return;
	}
	if (!mk_host("boot", boot, sizeof boot))
		return;
	if (boot[0] == '0')
		end(POWER_GIO_OP_OFF, "power off");
	else if (boot[0] == '1')
		end(POWER_GIO_OP_RESET, "reset");
	if (boot[0] != '2')
		return;
	mk_udi_report();
	if (!button())
		return;
	if (mk_gio(EVENTS, GED_GIO_OP_SLOT, 0, data, sizeof data, 1000) == UDI_STAT_NOT_SUPPORTED &&
	    mk_gio(POWER, POWER_GIO_OP_OFF, 1, 0, 0, 1000) == UDI_STAT_NOT_UNDERSTOOD &&
	    mk_gio(POWER, POWER_GIO_OP_FAIL, 0, 0, 0, 1000) == UDI_STAT_NOT_SUPPORTED)
		mk_pass("what the board does not have is refused");
	else
		mk_fail("a request was not refused");
	unbind();
	if (mk_host("still here", 0, 0))
		mk_pass("the machine goes on");
}

static const mk_isa_dev_t isa[] = {
	{ .vendor = MK_ISA_VENDOR, .device = 0xAC13,
	  .reg = { { 0xFEA00000, 4, 1 }, { 0xFEA00200, 3, 1 } }, .irq = { 9 } },
	{ 0 }
};
MK_GROUP = { .name = "acpi-ged", .test = test, .isa = isa };

#else

static mk_u32 word[GED_GIO_SLOT_SIZE / 4];	/* little-endian, as the CPU */

static unsigned
flags(unsigned slot)
{
	unsigned status = mk_gio(EVENTS, GED_GIO_OP_SLOT, slot, word, sizeof word, 1000);

	if (status == UDI_OK)
		return word[5];
	mk_fail("slot %u: status %u", slot, status);
	return 99;
}

static unsigned
request(unsigned op, mk_u32 slot, mk_u32 arg)
{
	return mk_gio(EVENTS, op, (unsigned long)arg << 32 | slot, 0, 0, 1000);
}

/* Tell the host what the driver said about slot 0. */
static int
report(const char *fmt, ...)
{
	char text[100];
	va_list ap;

	va_start(ap, fmt);
	mk_vsnprintf(text, sizeof text, fmt, ap);
	va_end(ap);
	return mk_host(text, 0, 0);
}

static void
memory(void)
{
	int i, n;

	if (flags(0) != 0 || flags(1) != 0) {
		mk_fail("slots that are not empty");
		return;
	}
	if (!mk_host("plug", 0, 0))
		return;
	if (!event(GED_GIO_EVENT_MEMORY) || flags(0) != (GED_GIO_SLOT_USED | GED_GIO_SLOT_INSERTED)) {
		mk_fail("plug: flags %u", flags(0));
		return;
	}
	if (report("slot 0 has %x%08x bytes at %x%08x in node %u", word[3], word[2], word[1], word[0], word[4]))
		mk_pass("a new module in slot 0");
	if (request(GED_GIO_OP_SEEN, 0, GED_GIO_SLOT_INSERTED) == UDI_OK && flags(0) == GED_GIO_SLOT_USED &&
	    request(GED_GIO_OP_STATUS, 0, 1 << 16) == UDI_OK && mk_host("in use", 0, 0))
		mk_pass("QEMU was told that it is in use");
	else
		mk_fail("module in use");
	if (!mk_host("unplug", 0, 0))
		return;
	if (event(GED_GIO_EVENT_MEMORY) && flags(0) == (GED_GIO_SLOT_USED | GED_GIO_SLOT_REMOVE) &&
	    request(GED_GIO_OP_SEEN, 0, GED_GIO_SLOT_REMOVE) == UDI_OK && flags(0) == GED_GIO_SLOT_USED)
		mk_pass("its removal is requested");
	else
		mk_fail("unplug: flags %u", flags(0));
	if (request(GED_GIO_OP_EJECT, 0, 0) == UDI_OK && flags(0) == 0 && mk_host("ejected", 0, 0) &&
	    request(GED_GIO_OP_EJECT, 0, 0) == UDI_STAT_INVALID_STATE)
		mk_pass("it is ejected, and cannot be again");
	else
		mk_fail("eject");
	if (mk_host("nvdimm", 0, 0) && event(GED_GIO_EVENT_NVDIMM))
		mk_pass("an NVDIMM");
	else
		mk_fail("NVDIMM");
	if (request(POWER_GIO_OP_OFF, 0, 0) == UDI_STAT_NOT_SUPPORTED &&
	    request(GED_GIO_OP_SEEN, 0, 8) == UDI_STAT_NOT_UNDERSTOOD)
		mk_pass("wrong requests are refused");
	else
		mk_fail("a request was not refused");
	for (i = 0; i < MK_GIO_SLOTS; i++)
		if (mk_gio_start(EVENTS, i, GED_GIO_OP_SEEN, (unsigned long)GED_GIO_SLOT_REMOVE << 32, 0, 0) != 0)
			mk_fail("request %d", i);
	unbind();
	for (i = n = 0; i < MK_GIO_SLOTS; i++)
		n += mk_gio_done(EVENTS, i, 0, 0);
	if (n != MK_GIO_SLOTS)
		mk_fail("%d requests were answered at the unbind", n);
}

static void
test(void)
{
	mk_udi_report();
	if (mk_bound("ged") != 1 || mk_gio_units() != 1)
		mk_fail("no event device");
	else if (button())
		memory();
}

MK_GROUP = { .name = "acpi-ged", .test = test, .compatible = "qemu,acpi-ged" };

#endif
