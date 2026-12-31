/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* ISA devices with DMA channels and with a memory window, declared here and
 * driven by the group's own probe.c. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "probe.h"

#define MS	10000UL

static mk_u8 out[PROBE_BUFFER], in[PROBE_BUFFER];
static int floppy = -1, sound = -1, text = -1;		/* giomap units */
static mk_u32 info[3][INFO_WORDS];

static void
fill(mk_u8 *p, mk_u32 seed, unsigned len)
{
	unsigned i;

	for (i = 0; i < len; i++)
		p[i] = mk_pattern(seed, i);
}

static int
matches(const char *what, const mk_u8 *got, const mk_u8 *want, unsigned len)
{
	unsigned i;

	for (i = 0; i < len; i++)
		if (got[i] != want[i])
			return mk_fail("isa %s: byte %u is %02x, not %02x", what, i, got[i],
				       want[i]);
	return 1;
}

static int
resources(void)
{
	mk_u8 raw[INFO_WORDS * 4];
	int u, w;

	for (u = 0; u < 3; u++) {
		if (mk_gio(u, PROBE_INFO, 0, raw, sizeof raw, MS) != UDI_OK)
			return mk_fail("isa: no answer from probe %d", u);
		for (w = 0; w < INFO_WORDS; w++)
			info[u][w] = raw[4 * w] | (mk_u32)raw[4 * w + 1] << 8 |
				     (mk_u32)raw[4 * w + 2] << 16 | (mk_u32)raw[4 * w + 3] << 24;
		if (info[u][INFO_KIND] == PROBE_FLOPPY)
			floppy = u;
		else if (info[u][INFO_KIND] == PROBE_SOUND)
			sound = u;
		else if (info[u][INFO_KIND] == PROBE_TEXT)
			text = u;
	}
	if (floppy < 0 || sound < 0 || text < 0)
		return mk_fail("isa: a probe is missing");
	if (info[floppy][INFO_IRQ] != 6 ||
	    info[floppy][INFO_CHANNEL] != (mk_variant()[0] ? 3 : 2) ||
	    info[sound][INFO_IRQ] != 5 || info[sound][INFO_CHANNEL] != 5)
		return mk_fail("isa: lines %u and %u, channels %u and %u",
			       info[floppy][INFO_IRQ], info[sound][INFO_IRQ],
			       info[floppy][INFO_CHANNEL], info[sound][INFO_CHANNEL]);
	return mk_pass("isa drivers know their interrupt lines and DMA channels");
}

/* Two consecutive buffers of 40000 bytes would cross a 64 KiB boundary if
 * nothing prevented it. */
static int
buffers(void)
{
	mk_u32 a, last;
	int i;

	for (i = 0; i < 4; i++) {
		a = info[i & 1 ? floppy : sound][INFO_BUFFER + (i >> 1)];
		last = a + PROBE_BUFFER - 1;
		if (a == 0 || last >> 24 || a >> 16 != last >> 16 || (a & 1))
			return mk_fail("isa DMA buffer at %x", a);
		mk_printf("mk: DMA buffer %x to %x\n", a, last);
	}
	return mk_pass("isa DMA buffers are below 16 MiB, each in one 64 KiB page");
}

static int
screen(void)
{
	fill(out, 6, PROBE_SCREEN);
	if (mk_gio(text, UDI_GIO_OP_WRITE, 0, out, PROBE_SCREEN, MS) != UDI_OK ||
	    mk_gio(text, UDI_GIO_OP_READ, 0, in, PROBE_SCREEN, MS) != UDI_OK)
		return mk_fail("isa memory window: request failed");
	if (!matches("memory window", in, out, PROBE_SCREEN))
		return 0;
	if (!mk_variant()[0] && !mk_host("screen", 0, 0))
		return 0;
	return mk_pass("isa memory window of %u bytes written and read", PROBE_SCREEN);
}

static int
floppy_read(void)
{
	mk_u64 irqs = mk_irq_count(6);
	unsigned st;
	char request[40];

	st = mk_gio(floppy, UDI_GIO_OP_READ, 0, in, PROBE_CYLINDER, MS);
	if (st != UDI_OK)
		return mk_fail("isa floppy read: status %x", st);
	fill(out, 3, PROBE_CYLINDER);
	if (!matches("floppy read", in, out, PROBE_CYLINDER))
		return 0;
	if (mk_irq_count(6) == irqs)
		return mk_fail("isa floppy read: no interrupt");
	/* the first transfer uses the second buffer */
	udi_snprintf(request, sizeof request, "floppy read %x", info[floppy][INFO_BUFFER2]);
	return mk_host(request, 0, 0) &&
	       mk_pass("isa floppy: %u bytes read on channel 2, with interrupts", PROBE_CYLINDER);
}

/* Half a track, and the rest of the cylinder must stay. */
static int
floppy_write(void)
{
	unsigned st;

	fill(out, 4, 4608);
	st = mk_gio(floppy, UDI_GIO_OP_WRITE, 0, out, 4608, MS);
	if (st == UDI_OK)
		st = mk_gio(floppy, UDI_GIO_OP_READ, 0, in, PROBE_CYLINDER, MS);
	if (st != UDI_OK)
		return mk_fail("isa floppy write: status %x", st);
	fill(out, 3, PROBE_CYLINDER);
	fill(out, 4, 4608);
	return matches("floppy after the write", in, out, PROBE_CYLINDER) &&
	       mk_pass("isa floppy: 4608 bytes written on channel 2 and read back");
}

static int
play(void)
{
	mk_u64 irqs = mk_irq_count(5), start = mk_ticks;
	unsigned st;

	fill(out, 5, PROBE_BUFFER);
	st = mk_gio(sound, UDI_GIO_OP_WRITE, 0, out, PROBE_BUFFER, MS);
	if (st != UDI_OK)
		return mk_fail("isa sound: status %x", st);
	if (mk_irq_count(5) == irqs)
		return mk_fail("isa sound: no interrupt");
	return mk_pass("isa sound: %u bytes on channel 5 in %lu ms, with interrupts",
		       PROBE_BUFFER, (unsigned long)(mk_ticks - start));
}

static int
refusals(void)
{
	if (mk_gio(floppy, UDI_GIO_OP_READ, 0, in, 513, MS) != UDI_STAT_NOT_UNDERSTOOD ||
	    mk_gio(floppy, UDI_GIO_OP_READ, 0, in, PROBE_CYLINDER + 512, MS) !=
	    UDI_STAT_NOT_UNDERSTOOD ||
	    mk_gio(sound, UDI_GIO_OP_WRITE, 0, out, 7, MS) != UDI_STAT_NOT_UNDERSTOOD)
		return mk_fail("isa: a bad length was accepted");
	return mk_pass("isa bad lengths refused");
}

/* Words left on channel 5, from the second 8237. */
static unsigned
count5(void)
{
	unsigned low;

	mk_outb(0xD8, 0);
	low = mk_inb(0xC6);
	return low | (unsigned)mk_inb(0xC6) << 8;
}

/* The mask of the second 8237, which QEMU shows at 0xD2. Set: closed. */
static int
closed5(void)
{
	return mk_inb(0xD2) >> 1 & 1;
}

static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	unsigned st = 0, left;
	int tries = 0;

	/* It plays for less than half a second. On a busy host that may be
	 * over before the guest has looked. The host must find play()'s
	 * samples once, so these are others. */
	fill(out, 7, PROBE_BUFFER);
	do {
		if (tries++ == 5)
			return mk_fail("isa unbind: nothing was playing");
		if (mk_gio_start(sound, 0, UDI_GIO_OP_WRITE, 0, out, PROBE_BUFFER) != 0)
			return mk_fail("isa unbind: request not sent");
		mk_udi_run(50);
	} while (mk_gio_done(sound, 0, &st, 0));
	if (closed5() || (left = count5()) == 0 || left >= PROBE_BUFFER / 2 - 1)
		return mk_fail("isa unbind: channel 5 does not move");
	while (mk_bound("isaprobe"))
		if (!mk_unbind("isaprobe", MS))
			return mk_fail("isa unbind did not finish");
	if (!mk_gio_done(sound, 0, &st, 0) || st != UDI_STAT_TERMINATED)
		return mk_fail("isa unbind: status %x", st);
	left = count5();
	mk_udi_run(100);
	if (!closed5() || left == 0xFFFF || count5() != left)
		return mk_fail("isa unbind: channel 5 is still open");
	if (mk_bound("giomap") || mk_udi_heap_used() + 4 * PROBE_BUFFER > heap)
		return mk_fail("isa unbind: heap %lu -> %lu", heap, mk_udi_heap_used());
	return mk_pass("isa drivers unbound during playback, DMA closed with %u words left",
		       left + 1);
}

static void
test(void)
{
	mk_udi_report();
	if (mk_gio_units() != 3) {
		mk_fail("isa: %d of 3 probes bound", mk_gio_units());
		return;
	}
	(void)(resources() && buffers() && screen() && floppy_read() && floppy_write() &&
	       play() && refusals() && unbind());
}

/* The table could have all three. The floppy's DMA channel depends on the
 * variant, so setup() adds it. */
static const mk_isa_dev_t isa[] = {
	{ .vendor = MK_ISA_VENDOR, .device = PROBE_SOUND,
	  .reg = { { 0x220, 16, 0 } }, .irq = { 5 }, .dma = 1 << 1 | 1 << 5 },
	{ .vendor = MK_ISA_VENDOR, .device = PROBE_TEXT,
	  .reg = { { 0xB8000, 0x8000, 1 } } },
	{ 0 }
};

static void
setup(void)
{
	static mk_isa_dev_t fdc = {
		.vendor = MK_ISA_VENDOR, .device = PROBE_FLOPPY,
		.reg = { { 0x3F0, 6, 0 } }, .irq = { 6 }, .dma = 1 << 2
	};

	if (mk_variant()[0])
		fdc.dma = 1 << 3;
	mk_isa_add(&fdc);
}

MK_GROUP = { .name = "isa-dma", .test = test, .setup = setup, .isa = isa };
