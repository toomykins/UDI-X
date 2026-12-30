/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* virtio devices in the virtio,mmio slots of the board: three disks, a
 * network card and an entropy source on the platform bus. */
#include "group.h"
#include "mk_udi.h"
#include "mk_nic.h"
#include "mk_rng.h"
#include "smap_disk.h"

#define MS	10000UL
#define SECTORS	2048U
#define PIECE	128U		/* sectors in the largest transfer */
#define FRAMES	60

enum { RW, RO, SLOW, DISKS };	/* also the pattern of the image, less one */
static mk_u32 unit[DISKS];
static mk_u8 buf[PIECE * 512];

/* The interrupt line of the nth device of this virtio type */
static int
line(mk_u32 type, int n)
{
	const mk_plat_dev_t *d;
	int i;

	for (i = 0; (d = mk_plat_dev(i)) != 0; i++)
		if (d->virtio == type && n-- == 0)
			return d->irq[0];
	return 0;
}

static mk_u64
interrupts(mk_u32 type)
{
	mk_u64 sum = 0;
	int n;

	for (n = 0; line(type, n); n++)
		sum += mk_irq_count(line(type, n));
	return sum;
}

static int
holds(mk_u32 seed, mk_u32 at, mk_u32 len)
{
	mk_u32 i;

	for (i = 0; i < len; i++)
		if (buf[i] != mk_pattern(seed, at + i))
			return 0;
	return 1;
}

static int
ready(void)
{
	return smap_ready(0) && smap_ready(1) && smap_ready(2) &&
	       mk_nic_count() == 1 && mk_nic_link(0) == 1 && mk_rng_ready();
}

static int
bound(void)
{
	mk_u32 u, k, sense, found = 0;

	if (!mk_wait(ready, MS))
		return mk_fail("virtio-mmio: %d disks, %d NICs, entropy %d", smap_units(),
			       mk_nic_count(), mk_rng_ready());
	/* The slots are not in the order of QEMU's command line. */
	for (u = 0; u < DISKS; u++) {
		if (smap_read(u, 0, 0, 1, buf, &sense) != 1)
			return mk_fail("virtio-mmio disk %u: no first sector", u);
		for (k = 0; k < DISKS; k++)
			if (holds(k + 1, 0, 512)) {
				unit[k] = u;
				found |= 1U << k;
			}
	}
	if (found != (1U << DISKS) - 1)
		return mk_fail("virtio-mmio disks: found %x", found);
	return mk_pass("virtio-mmio: 3 disks, NIC and entropy source bound");
}

static int
disk_read(void)
{
	mk_u64 irqs = interrupts(2);
	mk_u32 at, sense;
	int k;

	for (k = RW; k <= RO; k++)
		for (at = 0; at < SECTORS; at += PIECE) {
			memset(buf, 0, sizeof buf);
			if (smap_read(unit[k], at, 0, PIECE, buf, &sense) != (int)PIECE)
				return mk_fail("virtio-mmio disk: read at %u, sense %x", at, sense);
			if (!holds((mk_u32)k + 1, at * 512, sizeof buf))
				return mk_fail("virtio-mmio disk: wrong data in %u-%u", at,
					       at + PIECE - 1);
		}
	if (interrupts(2) == irqs)
		return mk_fail("virtio-mmio disk: no interrupt");
	return mk_pass("virtio-mmio disks: 2 x %u sectors read, with interrupts", SECTORS);
}

static int
arm(int k)
{
	mk_u32 size, lo, hi, flags;
	char ident[64];

	return smap_info(unit[k], &size, &lo, &hi, &flags) == 0 && size == 512 &&
	       lo == SECTORS && hi == 0 && smap_ident(unit[k], ident, sizeof ident) == 0 &&
	       smap_arm_write(unit[k], lo, hi, ident) == 0;
}

static int
disk_write(void)
{
	mk_u32 i, sense = 0;
	mk_u64 end;
	int r;

	if (!arm(RW) || !arm(RO))
		return mk_fail("virtio-mmio disk: writes not enabled");
	for (i = 0; i < sizeof buf; i++)
		buf[i] = mk_pattern(4, i);
	r = smap_write(unit[RW], 100, 0, PIECE, buf, &sense);
	if (r != (int)PIECE || smap_flush(unit[RW], &sense) != 0)
		return mk_fail("virtio-mmio disk: write %d, sense %x", r, sense);
	mk_pass("virtio-mmio disk: %u sectors written and flushed", PIECE);

	/* Started: the mapper lets it through. The refusal is the driver's. */
	r = smap_start(unit[RO], SMAP_OP_WRITE, 100, 0, PIECE, buf);
	if (r != 0)
		return mk_fail("virtio-mmio read-only disk: write not started, %d", r);
	for (end = mk_ticks + MS; (r = smap_poll(unit[RO], &sense)) == -7 && mk_ticks < end; )
		mk_udi_run(1);
	if (r != -5 || sense >> 16 != 7)	/* DATA PROTECT */
		return mk_fail("virtio-mmio read-only disk: write %d, sense %x", r, sense);
	memset(buf, 0, sizeof buf);
	if (smap_read(unit[RO], 100, 0, PIECE, buf, &sense) != (int)PIECE ||
	    !holds(2, 51200, sizeof buf))
		return mk_fail("virtio-mmio read-only disk: no good after the refusal");
	return mk_pass("virtio-mmio read-only disk refuses a write");
}

static int
frames(void)
{
	static const mk_u8 head[14] = {
		2, 0, 0, 0, 0, 1, 0x52, 0x54, 0, 0x4D, 0x4B, 1, 0x88, 0xB5
	};
	mk_u64 irqs = mk_irq_count(line(1, 0)), end;
	mk_u32 i, size;
	int k, n;

	if (!mk_host("frames", 0, 0))
		return 0;
	for (k = 0; k < FRAMES; k++) {
		size = 60 + (mk_u32)k * 24;
		memcpy(buf, head, 14);
		buf[14] = (mk_u8)k;
		for (i = 15; i < size; i++)
			buf[i] = mk_pattern(100 + (mk_u32)k, i - 15);
		if (mk_nic_tx(0, buf, size) != 0)
			return mk_fail("virtio-mmio NIC: frame %d not sent", k);
		memset(buf, 0, size);
		for (end = mk_ticks + MS; (n = mk_nic_rx(0, buf, 2048)) == 0; mk_udi_run(1))
			if (mk_ticks > end)
				return mk_fail("virtio-mmio NIC: no answer to frame %d", k);
		if (n != (int)size || memcmp(buf, head + 6, 6) || memcmp(buf + 6, head, 6) ||
		    buf[14] != k)
			return mk_fail("virtio-mmio NIC: answer %d has %d bytes", k, n);
		for (i = 15; i < size; i++)
			if (buf[i] != mk_pattern(200 + (mk_u32)k, i - 15))
				return mk_fail("virtio-mmio NIC: answer %d, byte %u", k, i);
	}
	irqs = mk_irq_count(line(1, 0)) - irqs;
	if (irqs < FRAMES)
		return mk_fail("virtio-mmio NIC: %lu interrupts for %d frames", irqs, FRAMES);
	return mk_pass("virtio-mmio NIC: %d frames both ways, with interrupts", FRAMES);
}

static int
entropy(void)
{
	static mk_u8 zero[256], out[2][256];
	struct mk_rng_result r;
	mk_u64 end;
	int k;

	for (k = 0; k < 2; k++) {
		if (mk_rng_start(0, zero, out[k], 256, 0) != 0)
			return mk_fail("virtio-mmio entropy: request not sent");
		for (end = mk_ticks + MS; !mk_rng_done(&r); mk_udi_run(1))
			if (mk_ticks > end)
				return mk_fail("virtio-mmio entropy: no answer");
		if (!r.ok || r.size != 256)
			return mk_fail("virtio-mmio entropy: status %x, %lu bytes", r.status, r.size);
	}
	if (!memcmp(out[0], zero, 256) || !memcmp(out[0], out[1], 256) ||
	    mk_irq_count(line(4, 0)) < 2)
		return mk_fail("virtio-mmio entropy: no new bytes or no interrupt");
	return mk_pass("virtio-mmio entropy: 2 x 256 bytes that differ");
}

static int
unbind(void)
{
	static const char *const driver[] = { "vionet", "viorng", "vioblk" };
	unsigned long heap = mk_udi_heap_used();
	mk_u32 sense;
	int k, r;

	/* The first read uses up the disk's allowance for a second. */
	if (smap_read(unit[SLOW], 0, 0, PIECE, buf, &sense) != (int)PIECE ||
	    !holds(3, 0, sizeof buf) ||
	    smap_start(unit[SLOW], SMAP_OP_READ, 2 * PIECE, 0, PIECE, buf) != 0)
		return mk_fail("virtio-mmio unbind: no read outstanding");
	mk_udi_run(50);
	if (smap_poll(unit[SLOW], &sense) != -7)
		return mk_fail("virtio-mmio unbind: the read was not outstanding");
	for (k = 0; k < 3; k++)
		while (mk_bound(driver[k]))
			if (!mk_unbind(driver[k], MS))
				return mk_fail("virtio-mmio unbind: %s", driver[k]);
	/* udi_vioblk lets the command finish before it answers the unbind. */
	r = smap_poll(unit[SLOW], &sense);
	if (r != (int)PIECE || !holds(3, 2 * PIECE * 512, sizeof buf))
		return mk_fail("virtio-mmio unbind: read %d, sense %x or wrong data", r, sense);
	for (k = 0; mk_plat_dev(k); k++)
		if (REG32(mk_plat_dev(k)->reg[0].base + 0x70) != 0)
			return mk_fail("virtio-mmio unbind: %s was not reset",
				       mk_plat_dev(k)->name);
	if (mk_bound("scsimap") || mk_bound("netmap") || mk_bound("rngmap") ||
	    mk_udi_heap_used() >= heap)
		return mk_fail("virtio-mmio unbind: heap %lu -> %lu", heap, mk_udi_heap_used());
	return mk_pass("virtio-mmio drivers unbound; the read under way finished first");
}

static void
test(void)
{
	mk_udi_report();
	(void)(bound() && disk_read() && disk_write() && frames() && entropy() && unbind());
}

MK_GROUP = { .name = "virtio-mmio", .test = test, .compatible = "virtio,mmio" };
