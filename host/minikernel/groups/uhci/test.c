/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Seven UHCI controllers at once, each with a disk. */
#include "mk_udi.h"
#include "smap_disk.h"
#include "usb.h"

#define N	7
#define TAG	10U			/* of the first controller's disk */
#define DISKS	0x1FC00UL		/* tags 10 to 16 */
#define USBCMD	0
#define USBSTS	2

static const struct { mk_u16 device; const char *name; } model[N] = {
	{ 0x7112, "piix4" },
	{ 0x2934, "ich9-uhci1" }, { 0x2935, "ich9-uhci2" }, { 0x2936, "ich9-uhci3" },
	{ 0x2937, "ich9-uhci4" }, { 0x2938, "ich9-uhci5" }, { 0x2939, "ich9-uhci6" }
};
static const mk_pci_dev_t *hc[N];

static int
running(unsigned k)
{
	return mk_inw((mk_u16)(hc[k]->bar[4].base + USBCMD)) & 1;
}

static int
found(void)
{
	unsigned k;
	int ok;

	for (k = 0; k < N; k++) {
		hc[k] = mk_pci_by_id(0x8086, model[k].device, 0);
		if (!hc[k] || !hc[k]->bar[4].io || !hc[k]->bar[4].size)
			return mk_fail("%s: not on the PCI bus", model[k].name);
	}
	ok = usb_disks_wait(DISKS, 20000);
	mk_udi_report();
	return ok && (mk_bound("udi_uhci") == N ||
		      mk_fail("%d of %d controllers bound", mk_bound("udi_uhci"), N)) &&
	       mk_pass("a disk behind each of %d controllers", N);
}

static int
network(void)
{
	/* Multiples of 64 end with an empty packet. */
	static unsigned frames[] = { 63, 64, 65, 128, 1024, 1513, 1514 };

	/* Only now, as it interrupts all the time with its link state. */
	return usb_plug("net", "u2.0", 2) && usb_net_echo(frames, 7) && mk_pass("USB network frames of 63 to 1514 bytes");
}

/* Pull a disk out while it is being read, and put another one in elsewhere. */
static int
hotplug(void)
{
	unsigned tag = TAG + N - 1;
	int r;

	if (!usb_throttle(tag) || !usb_read_start(tag))
		return 0;
	mk_udi_run(200);
	if (!usb_read_stuck(tag))
		return mk_fail("hot-plug: the held read finished");
	if (!usb_unplug("disk16"))
		return 0;
	r = usb_read_end(tag, 10000);
	if (r >= 0)
		return mk_fail("hot-plug: the read ended with %d", r);
	return usb_disks_wait(DISKS & ~(1UL << tag), 5000) && usb_plug("disk17", "u6.0", 2) &&
	       usb_disks_wait((DISKS & ~(1UL << tag)) | 1UL << 17, 10000) &&
	       usb_disk_verify(17) &&
	       mk_pass("a disk removed during a read (%d), a new one verified", r);
}

/* Stop one controller behind its driver's back, as a fatal error does. */
static int
halted(void)
{
	unsigned k = 5, tag = TAG + k;
	int r;

	if (!usb_throttle(tag) || !usb_read_start(tag))
		return 0;
	mk_udi_run(200);
	if (!usb_read_stuck(tag))
		return mk_fail("halt: the held read finished");
	mk_outw((mk_u16)(hc[k]->bar[4].base + USBCMD), 0);
	r = usb_read_end(tag, 10000);
	if (r >= 0)
		return mk_fail("halt: the read ended with %d", r);
	return usb_disk_check(TAG) && usb_disk_check(17) &&
	       mk_pass("a halted controller fails its read (%d), the others go on", r);
}

/* Make controller k raise an interrupt without a driver: a transfer descriptor
 * with an invalid PID is a host controller process error (Design Guide 2.1.2).
 * Nobody may be listening on its line any more. */
static int
silent(unsigned k)
{
	static mk_u32 frames[1024] __attribute__((aligned(4096)));
	static mk_u32 td[4] __attribute__((aligned(16)));
	mk_u16 io = (mk_u16)hc[k]->bar[4].base;
	mk_u64 irqs = mk_irq_count(hc[k]->irq);
	unsigned i, status;

	td[0] = 1;				/* last */
	td[1] = 0x00800000;			/* active */
	for (i = 0; i < 1024; i++)
		frames[i] = (mk_u32)(mk_uptr)td;
	mk_outl((mk_u16)(io + 8), (mk_u32)(mk_uptr)frames);
	mk_outw((mk_u16)(io + USBCMD), 1);
	mk_udi_run(20);
	status = mk_inw((mk_u16)(io + USBSTS));
	mk_outw((mk_u16)(io + USBCMD), 0);
	mk_outw((mk_u16)(io + USBSTS), 0x1F);
	if (!(status & 0x10))
		return mk_fail("%s: no process error, status %04x", model[k].name, status);
	irqs = mk_irq_count(hc[k]->irq) - irqs;
	return !irqs || mk_fail("%s: %lu interrupts taken after the unbind", model[k].name, irqs);
}

/* Unbind all controllers, one after the other, while their disks are read. The
 * storage driver waits for the end of a command, the others have transfers
 * that wait for input and are aborted. */
static int
unbind(void)
{
	static const mk_u8 tags[] = { TAG, TAG + 1, TAG + 2, TAG + 3, TAG + 4, 17 };
	unsigned long heap[N + 1];
	unsigned k, n, was, stopped = 0;
	int r;

	for (k = 0; k < sizeof tags; k++)
		if (!usb_throttle(tags[k]) || !usb_read_start(tags[k]))
			return 0;
	mk_udi_run(200);
	for (k = 0; k < sizeof tags; k++)
		if (!usb_read_stuck(tags[k]))
			return mk_fail("unbind: the held read of disk %u finished", tags[k]);
	heap[0] = mk_udi_heap_used();
	for (n = 0; n < N; n++) {
		for (was = k = 0; k < N; k++)
			was += running(k) != 0;
		if (!mk_unbind("udi_uhci", 10000))
			return mk_fail("unbind %u did not finish", n);
		mk_udi_run(50);
		heap[n + 1] = mk_udi_heap_used();
		for (k = 0; k < N; k++)
			was -= running(k) != 0;
		/* The one halted above does not run. */
		if (was > 1 || heap[n + 1] >= heap[n])
			return mk_fail("unbind %u: %u controllers stopped, heap %lu -> %lu",
				       n, was, heap[n], heap[n + 1]);
		stopped += was;
	}
	if (stopped != N - 1)
		return mk_fail("unbind: %u running controllers stopped", stopped);
	for (k = 0; k < sizeof tags; k++) {
		r = usb_read_end(tags[k], 100);
		if (r == 0)
			return mk_fail("unbind: the read of disk %u was not answered", tags[k]);
	}
	for (k = 0; k < N; k++)
		if (running(k))
			return mk_fail("%s still runs after the unbind", model[k].name);
	if (mk_bound("udi_uhci") || mk_bound("umass") || mk_bound("uhid") || mk_bound("udi_cdce"))
		return mk_fail("unbind: drivers left behind");
	for (k = 0; k < N; k++)
		if (!silent(k))
			return 0;
	return mk_pass("%d controllers unbound and stopped, every read answered", N);
}

static void
test(void)
{
	unsigned k;

	if (!found())
		return;
	for (k = 0; k < N; k++)
		/* 64 KiB take 16 transfers of 4 KiB, a command and a status. */
		if (!usb_disk_on(hc[k], model[k].name, TAG + k, USB_SECTORS / 8))
			return;
	(void)((usb_disks_parallel(DISKS) && mk_pass("%d disks read at the same time", N)) &&
	       (usb_disks_write(DISKS) && mk_pass("%d disks written", N)) && network() &&
	       (usb_input(0) && usb_input(1) && mk_pass("keyboard and mouse reports")) &&
	       hotplug() && halted() && unbind() && mk_host("done", 0, 0));
}

MK_GROUP = { .name = "uhci", .test = test };
