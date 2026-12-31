/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* EHCI controllers, alone or as the two halves of an ICH9 with their UHCI
 * companions. usb.c has the checks of the devices. */
#include "mk_udi.h"
#include "smap_disk.h"
#include "usb.h"

#define BIT(tag)	(1UL << (tag))
/* EHCI 1.0, 2.3. The operational registers of these models start at 0x20. */
#define USBCMD		0
#define USBSTS		1
#define USBINTR		2
#define FRINDEX		3
#define PERIODICLIST	5
#define CONFIGFLAG	16
#define PORTSC(port)	(16 + (port))	/* ports count from 1 */
#define PS_CONNECT	1U
#define PS_OWNER	0x2000U

static const mk_pci_dev_t *hc[2], *companion[6];
static volatile mk_u32 *regs[2];
static const char *name[2] = { "usb-ehci", "ich9-ehci2" };
static int ich9;

static int
found(unsigned device0, unsigned long tags)
{
	unsigned k;
	int ok, n;

	for (k = 0; k < 2; k++) {
		hc[k] = mk_pci_by_id(0x8086, k ? 0x293c : device0, 0);
		if (!hc[k] || hc[k]->bar[0].io || !hc[k]->bar[0].size)
			return mk_fail("%s: not on the PCI bus", name[k]);
		regs[k] = (volatile mk_u32 *)((mk_u8 *)mk_mmio_map(hc[k]->bar[0].base, 0x1000) +
					      0x20);
	}
	for (k = 0; ich9 && k < 6; k++) {
		companion[k] = mk_pci_by_id(0x8086, 0x2934 + k, 0);
		if (!companion[k] || !companion[k]->bar[4].size)
			return mk_fail("ICH9 UHCI %u: not on the PCI bus", k + 1);
	}
	ok = usb_disks_wait(tags, 25000);
	mk_udi_report();
	n = mk_bound("udi_ehci");
	if (!ok || n != 2 || mk_bound("udi_uhci") != 6 * ich9)
		return ok && mk_fail("%d EHCI and %d UHCI controllers bound", n,
				     mk_bound("udi_uhci"));
	return mk_pass("%d disks behind %d controllers", ich9 ? 8 : 2, ich9 ? 8 : 2);
}

/* A high-speed disk. 64 KiB take 4 transfers of 16 KiB, a command, a status. */
static int
disk(unsigned k)
{
	return usb_disk_on(hc[k], name[k], 10 + k, USB_SECTORS / 32);
}

/* Stop the first controller behind its driver's back during a read. */
static int
halted(unsigned long others)
{
	unsigned tag;
	int r;

	if (!usb_throttle(10) || !usb_read_start(10))
		return 0;
	mk_udi_run(200);
	if (!usb_read_stuck(10))
		return mk_fail("halt: the held read finished");
	regs[0][USBCMD] &= ~1U;
	r = usb_read_end(10, 10000);
	if (r >= 0)
		return mk_fail("halt: the read ended with %d", r);
	for (tag = 0; tag <= USB_LAST_TAG; tag++)
		if ((others & BIT(tag)) && !usb_disk_check(tag))
			return 0;
	return mk_pass("a halted controller fails its read (%d), the others go on", r);
}

/* The frame list rollover makes an unbound controller interrupt. Nobody may
 * listen on its line any more. */
static int
silent(unsigned k)
{
	static mk_u32 frames[1024] __attribute__((aligned(4096)));
	mk_u64 irqs = mk_irq_count(hc[k]->irq);
	unsigned i, status;

	for (i = 0; i < 1024; i++)
		frames[i] = 1;			/* nothing to do */
	regs[k][PERIODICLIST] = (mk_u32)(mk_uptr)frames;
	regs[k][USBINTR] = 8;
	regs[k][USBCMD] = 0x80011;		/* run, periodic schedule */
	mk_udi_run(1200);
	status = regs[k][USBSTS];
	regs[k][USBINTR] = 0;
	regs[k][USBCMD] = 0x80000;
	regs[k][USBSTS] = 0x3F;
	if (!(status & 8))
		return mk_fail("%s: no frame list rollover, status %x", name[k], status);
	irqs = mk_irq_count(hc[k]->irq) - irqs;
	return !irqs || mk_fail("%s: %lu interrupts taken after the unbind", name[k], irqs);
}

/* Both EHCIs, the second one while disk <tag> is read. The first one was halted
 * and has no transfers any more. */
static int
unbind(unsigned tag)
{
	unsigned long heap;
	unsigned k;

	if (!usb_throttle(tag) || !usb_read_start(tag))
		return 0;
	mk_udi_run(200);
	if (!usb_read_stuck(tag))
		return mk_fail("unbind: the held read finished");
	for (k = 0; k < 2; k++) {
		heap = mk_udi_heap_used();
		if (!mk_unbind("udi_ehci", 10000))
			return mk_fail("EHCI unbind %u did not finish", k);
		mk_udi_run(50);
		if (mk_udi_heap_used() >= heap)
			return mk_fail("EHCI unbind %u: heap %lu -> %lu", k, heap,
				       mk_udi_heap_used());
	}
	if (usb_read_end(tag, 100) == 0)
		return mk_fail("unbind: the read was not answered");
	for (k = 0; k < 2; k++)
		if ((regs[k][USBCMD] & 1) || !(regs[k][USBSTS] & 0x1000) ||
		    (regs[k][CONFIGFLAG] & 1))
			return mk_fail("%s after the unbind: command %x, status %x, flag %x",
				       name[k], regs[k][USBCMD], regs[k][USBSTS],
				       regs[k][CONFIGFLAG]);
	return !mk_bound("udi_ehci") || mk_fail("unbind: %d EHCIs left", mk_bound("udi_ehci"));
}

/* ---- without companions ------------------------------------------------------------ */

static int
hotplug(void)
{
	int r;

	if (!usb_throttle(11) || !usb_read_start(11))
		return 0;
	mk_udi_run(200);
	if (!usb_read_stuck(11))
		return mk_fail("hot-plug: the held read finished");
	if (!usb_unplug("disk11"))
		return 0;
	r = usb_read_end(11, 10000);
	if (r >= 0)
		return mk_fail("hot-plug: the read ended with %d", r);
	return usb_disks_wait(BIT(10), 5000) && usb_plug("disk12", "eb.0", 5) &&
	       usb_disks_wait(BIT(10) | BIT(12), 10000) && usb_disk_verify(12) &&
	       mk_pass("a disk removed during a read (%d), a new one verified", r);
}

static void
alone(void)
{
	(void)(found(0x24cd, BIT(10) | BIT(11)) && disk(0) && disk(1) &&
	       (usb_disks_parallel(BIT(10) | BIT(11)) &&
		mk_pass("2 disks read at the same time")) &&
	       (usb_disks_write(BIT(10) | BIT(11)) && mk_pass("2 disks written")) &&
	       (usb_input(0) && usb_input(1) && mk_pass("keyboard and mouse reports")) &&
	       hotplug() && halted(BIT(12)) && unbind(12) && silent(0) && silent(1) &&
	       (mk_bound("umass") || mk_bound("uhid") ? mk_fail("drivers left behind") :
		mk_pass("2 controllers unbound and stopped, the read answered")) &&
	       mk_host("done", 0, 0));
}

/* ---- with companions ----------------------------------------------------------------- */

static char bus[32];			/* the first EHCI's */

static int
companions(void)
{
	static char uhci[] = "ich9-uhci0";
	unsigned k, port, one, two;

	for (k = 0; k < 6; k++) {
		uhci[9] = (char)('1' + k);
		if (!usb_disk_on(companion[k], uhci, 12 + k, USB_SECTORS / 8))
			return 0;
	}
	for (k = 0; k < 2; k++)
		for (port = 2; port <= 6; port += 2) {
			one = regs[k][PORTSC(1)];
			two = regs[k][PORTSC(port)];
			if ((one & (PS_OWNER | PS_CONNECT)) != PS_CONNECT ||
			    (two & (PS_OWNER | PS_CONNECT)) != PS_OWNER)
				return mk_fail("%s: port 1 is %x, port %u is %x", name[k], one,
					       port, two);
		}
	return mk_pass("high-speed ports with the EHCIs, full-speed ports with the UHCIs");
}

/* A full-speed, a high-speed and again a full-speed device in one port. */
static int
handover(void)
{
	static unsigned frames[] = { 64, 1514 };
	const unsigned long others = 0x1FC00;		/* disks 10 to 16 */
	unsigned round, ps;

	if (!usb_unplug("disk17") || !usb_disks_wait(others, 5000))
		return 0;
	for (round = 0; ; round++) {
		if (!usb_plug("net", bus, 3) || !usb_net_echo(frames, 2))
			return 0;
		ps = regs[0][PORTSC(3)];
		if ((ps & (PS_OWNER | PS_CONNECT)) != PS_OWNER)
			return mk_fail("port 3 with a full-speed device is %x", ps);
		if (round)
			return mk_pass("port 3 went to the companion, the EHCI and back");
		if (!usb_unplug("net"))
			return 0;
		mk_udi_run(500);
		if (!usb_plug("disk18", bus, 3) || !usb_disks_wait(others | BIT(18), 10000) ||
		    !usb_disk_verify(18))
			return 0;
		ps = regs[0][PORTSC(3)];
		if ((ps & (PS_OWNER | PS_CONNECT)) != PS_CONNECT)
			return mk_fail("port 3 with a high-speed device is %x", ps);
		if (!usb_unplug("disk18") || !usb_disks_wait(others, 5000))
			return 0;
	}
}

/* The companions work on without the EHCIs, then go as well. */
static int
unbind_all(void)
{
	static unsigned frames[] = { 1000 };
	unsigned tag, k;

	if (!unbind(11))
		return 0;
	for (tag = 12; tag <= 16; tag++)
		if (!usb_disk_check(tag))
			return 0;
	if (!usb_net_echo(frames, 1) ||
	    !mk_pass("both EHCIs unbound during a read, the companions go on"))
		return 0;
	for (k = 0; k < 6; k++)
		if (!mk_unbind("udi_uhci", 10000))
			return mk_fail("UHCI unbind %u did not finish", k);
	for (k = 0; k < 6; k++)
		if (mk_inw((mk_u16)companion[k]->bar[4].base) & 1)
			return mk_fail("ICH9 UHCI %u still runs after the unbind", k + 1);
	if (mk_bound("udi_uhci") || mk_bound("umass") || mk_bound("uhid") || mk_bound("udi_cdce"))
		return mk_fail("unbind: drivers left behind");
	return silent(0) && silent(1) && mk_pass("6 companions unbound and stopped");
}

static void
chipset(void)
{
	const unsigned long all = 0x3FC00;		/* disks 10 to 17 */

	ich9 = 1;
	name[0] = "ich9-ehci1";
	if (mk_option("bus", bus, sizeof bus) < 1) {
		mk_fail("no name of the first bus");
		return;
	}
	(void)(found(0x293a, all) && disk(0) && disk(1) && companions() &&
	       (usb_disks_parallel(all) && mk_pass("8 disks read at the same time")) &&
	       (usb_disks_write(all) && mk_pass("8 disks written")) &&
	       (usb_input(0) && usb_input(1) && mk_pass("keyboard and mouse reports")) &&
	       handover() && halted(0x1F800) && unbind_all() && mk_host("done", 0, 0));
}

static void
test(void)
{
	if (*mk_variant() == 'i')		/* not badimage */
		chipset();
	else
		alone();
}

MK_GROUP = { .name = "ehci", .test = test };
