/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* See usb.h. */
#include "mk_udi.h"
#include "mk_input.h"
#include "mk_nic.h"
#include "smap_disk.h"
#include "usb.h"

#define BLOCK	512U
#define CHUNK	128U			/* sectors per transfer, 64 KiB */
#define MS	15000UL

static mk_u8 data[CHUNK * BLOCK], want[CHUNK * BLOCK];
/* A read that is still running needs its own buffer. */
static mk_u8 stuck[USB_LAST_TAG + 1][BLOCK * 8];
static int stuck_unit[USB_LAST_TAG + 1];
static mk_u8 many[8][CHUNK * BLOCK];

static void
print(char *buf, unsigned long size, const char *fmt, ...)
{
	__builtin_va_list ap;

	__builtin_va_start(ap, fmt);
	(void)mk_vsnprintf(buf, size, fmt, ap);
	__builtin_va_end(ap);
}

/* ---- disks ------------------------------------------------------------------ */

static mk_u8 *
number(mk_u8 *p, unsigned v)
{
	if (v >= 10)
		p = number(p, v / 10);
	*p = (mk_u8)('0' + v % 10);
	return p + 1;
}

/* A sector as disk_image.py makes it. */
static void
sector(mk_u8 *s, unsigned tag, unsigned lba)
{
	mk_u8 *p = s;
	unsigned i;

	memcpy(p, "MK-UDI-DISK ", 12);
	p = number(p + 12, tag);
	memcpy(p, " LBA ", 5);
	p = number(p + 5, lba);
	*p++ = '\n';
	for (i = (unsigned)(p - s); i < BLOCK; i++)
		s[i] = (mk_u8)(lba * 131 + i * 7 + tag * 17);
}

/* 0 or the smap error, if a disk transfer takes too long -7. */
static int
transfer(unsigned unit, unsigned op, unsigned lba, unsigned count, mk_u8 *buf, mk_u32 *sense)
{
	mk_u64 end = mk_ticks + MS;
	int r;

	*sense = 0;
	r = smap_start(unit, op, lba, 0, count, buf);
	while (r >= 0 && (r = smap_poll(unit, sense)) == -7 && mk_ticks < end) {
		if (!mk_udi_poll())
			mk_idle();
		r = 0;
	}
	return r;
}

static int
read_ok(unsigned unit, unsigned tag, unsigned lba, unsigned count, mk_u8 *buf)
{
	mk_u32 sense;
	unsigned i;
	int r;

	memset(buf, 0xEE, count * BLOCK);
	r = transfer(unit, SMAP_OP_READ, lba, count, buf, &sense);
	if (r != (int)count)
		return mk_fail("disk %u: read of %u sectors at %u: %d, sense %06x",
			       tag, count, lba, r, sense);
	for (i = 0; i < count; i++)
		sector(want + i * BLOCK, tag, lba + i);
	for (i = 0; i < count * BLOCK; i++)
		if (buf[i] != want[i])
			return mk_fail("disk %u: sector %u, byte %u is %02x, not %02x", tag,
				       lba + i / BLOCK, i % BLOCK, buf[i], want[i]);
	return 1;
}

/* The units' tags, read once each. A unit number is never used again before
 * all the others have been. */
static int unit_tag[8];			/* 0: not read yet */

static unsigned long
disks_present(void)
{
	unsigned long tags = 0;
	mk_u32 sense, flags;
	unsigned u, tag, i;

	for (u = 0; u < smap_units() && u < 8; u++) {
		if (!smap_ready(u) || smap_info(u, 0, 0, 0, &flags) || (flags & SMAP_GONE)) {
			unit_tag[u] = 0;
			continue;
		}
		if (!unit_tag[u]) {
			if (transfer(u, SMAP_OP_READ, 0, 1, data, &sense) != 1 ||
			    memcmp(data, "MK-UDI-DISK ", 12) != 0)
				continue;
			for (tag = 0, i = 12; data[i] >= '0' && data[i] <= '9'; i++)
				tag = tag * 10 + data[i] - '0';
			unit_tag[u] = (int)tag;
		}
		tags |= 1UL << unit_tag[u];
	}
	return tags;
}

int
usb_disk_unit(unsigned tag)
{
	unsigned u;

	(void)disks_present();
	for (u = 0; u < 8; u++)
		if (unit_tag[u] == (int)tag)
			return (int)u;
	return -1;
}

int
usb_disks_wait(unsigned long tags, unsigned long ms)
{
	mk_u64 end = mk_ticks + ms;
	unsigned long have;

	while ((have = disks_present()) != tags && mk_ticks < end)
		mk_udi_run(10);
	return have == tags ||
	       mk_fail("disks: tags %lx present, expected %lx", have, tags);
}

int
usb_disk_verify(unsigned tag)
{
	int unit = usb_disk_unit(tag);
	mk_u32 bs, lo, hi, flags;
	unsigned lba;

	if (unit < 0 || smap_info((unsigned)unit, &bs, &lo, &hi, &flags) || bs != BLOCK ||
	    hi || lo != USB_SECTORS)
		return mk_fail("disk %u: unit %d has the wrong size", tag, unit);
	for (lba = 0; lba < USB_SECTORS; lba += CHUNK)
		if (!read_ok((unsigned)unit, tag, lba, CHUNK, data))
			return 0;
	/* Odd places and the last sector. */
	return read_ok((unsigned)unit, tag, 5, 3, data) &&
	       read_ok((unsigned)unit, tag, USB_SECTORS - 1, 1, data);
}

int
usb_disk_check(unsigned tag)
{
	int unit = usb_disk_unit(tag);

	return unit < 0 ? mk_fail("disk %u is not there", tag) :
			  read_ok((unsigned)unit, tag, 0, CHUNK, data);
}

/* The same ranges are in drive.py. */
static const struct { mk_u16 lba, count; } writes[] = {
	{ 512, 128 }, { 700, 1 }, { 703, 7 }, { 1023, 1 }
};

static int
write_disk(unsigned tag)
{
	int unit = usb_disk_unit(tag);
	mk_u32 bs, lo, hi, flags, sense;
	unsigned k, i, len;
	char ident[64];
	int r;

	if (unit < 0 || smap_info((unsigned)unit, &bs, &lo, &hi, &flags) ||
	    smap_ident((unsigned)unit, ident, sizeof ident) ||
	    smap_arm_write((unsigned)unit, lo, hi, ident))
		return mk_fail("disk %u: cannot be written", tag);
	for (k = 0; k < sizeof writes / sizeof writes[0]; k++) {
		len = writes[k].count * BLOCK;
		for (i = 0; i < len; i++)
			data[i] = mk_pattern(tag * 16 + k, i);
		r = transfer((unsigned)unit, SMAP_OP_WRITE, writes[k].lba, writes[k].count,
			     data, &sense);
		if (r != writes[k].count)
			return mk_fail("disk %u: write %u: %d, sense %06x", tag, k, r, sense);
	}
	for (k = 0; k < sizeof writes / sizeof writes[0]; k++) {
		len = writes[k].count * BLOCK;
		memset(data, 0xEE, len);
		r = transfer((unsigned)unit, SMAP_OP_READ, writes[k].lba, writes[k].count,
			     data, &sense);
		if (r != writes[k].count)
			return mk_fail("disk %u: read back %u: %d, sense %06x", tag, k, r, sense);
		for (i = 0; i < len; i++)
			if (data[i] != mk_pattern(tag * 16 + k, i))
				return mk_fail("disk %u: write %u, byte %u is wrong", tag, k, i);
	}
	(void)smap_disarm((unsigned)unit);
	r = smap_flush((unsigned)unit, &sense);
	return r == 0 || mk_fail("disk %u: flush: %d", tag, r);
}

int
usb_disks_write(unsigned long tags)
{
	char text[128] = "written";
	unsigned tag;

	for (tag = 0; tag <= USB_LAST_TAG; tag++)
		if (tags >> tag & 1) {
			if (!write_disk(tag))
				return 0;
			print(text + strlen(text), 8, " %u", tag);
		}
	return mk_host(text, 0, 0);
}

int
usb_disk_errors(unsigned tag)
{
	static const mk_u8 inquiry[6] = { 0x12, 0, 0, 0, 255, 0 };
	/* READ(10) of the sector behind the last one, and an unknown command */
	static const mk_u8 past[10] = { 0x28, 0, 0, 0, USB_SECTORS >> 8, 0, 0, 0, 1, 0 };
	static const mk_u8 unknown[6] = { 0xC1, 0, 0, 0, 0, 0 };
	int unit = usb_disk_unit(tag);
	mk_u32 actual = 0, sense = 0;
	int r;

	if (unit < 0)
		return mk_fail("disk %u is not there", tag);
	r = smap_cdb((unsigned)unit, inquiry, 6, 1, data, 255, &actual, &sense);
	if (r != 0 || actual != 255 || memcmp(data + 8, "QEMU", 4) != 0)
		return mk_fail("disk %u: INQUIRY: %d, %u bytes", tag, r, actual);
	r = smap_cdb((unsigned)unit, past, 10, 1, data, BLOCK, &actual, &sense);
	if (r != -4 || sense != 0x052100)
		return mk_fail("disk %u: read past the end: %d, sense %06x", tag, r, sense);
	r = smap_cdb((unsigned)unit, unknown, 6, 0, data, 0, &actual, &sense);
	if (r != -4 || sense != 0x052000)
		return mk_fail("disk %u: unknown command: %d, sense %06x", tag, r, sense);
	return read_ok((unsigned)unit, tag, 9, 2, data);
}

int
usb_disks_parallel(unsigned long tags)
{
	unsigned unit[8], tag_of[8], n = 0, left, k, i, tag;
	mk_u64 end = mk_ticks + MS;
	mk_u32 sense;
	int r;

	for (tag = 0; tag <= USB_LAST_TAG && n < 8; tag++)
		if (tags >> tag & 1) {
			r = usb_disk_unit(tag);
			if (r < 0)
				return mk_fail("disk %u is not there", tag);
			tag_of[n] = tag;
			unit[n++] = (unsigned)r;
		}
	for (k = 0; k < n; k++) {
		memset(many[k], 0xEE, sizeof many[k]);
		if ((r = smap_start(unit[k], SMAP_OP_READ, 128 + k, 0, CHUNK, many[k])) != 0)
			return mk_fail("disk %u: parallel read: %d", tag_of[k], r);
	}
	for (left = n; left; ) {
		if (mk_ticks > end)
			return mk_fail("parallel reads: %u of %u unfinished", left, n);
		if (!mk_udi_poll())
			mk_idle();
		for (left = k = 0; k < n; k++) {
			if (unit[k] == ~0U)
				continue;
			if ((r = smap_poll(unit[k], &sense)) == -7) {
				left++;
				continue;
			}
			if (r != CHUNK)
				return mk_fail("disk %u: parallel read: %d", tag_of[k], r);
			unit[k] = ~0U;
		}
	}
	for (k = 0; k < n; k++)
		for (i = 0; i < CHUNK; i++) {
			sector(want, tag_of[k], 128 + k + i);
			if (memcmp(many[k] + i * BLOCK, want, BLOCK) != 0)
				return mk_fail("disk %u: parallel read, sector %u is wrong",
					       tag_of[k], 128 + k + i);
		}
	return 1;
}

int
usb_throttle(unsigned tag)
{
	char text[32];
	int unit = usb_disk_unit(tag);

	print(text, sizeof text, "throttle %u", tag);
	/* 4 KiB use up the disk's allowance for 4 seconds. */
	return mk_host(text, 0, 0) && (unit < 0 ? mk_fail("disk %u is not there", tag) :
				       read_ok((unsigned)unit, tag, 64, 8, data));
}

int
usb_read_start(unsigned tag)
{
	int unit = usb_disk_unit(tag), r;

	/* Not the sectors just read, which might come from a cache. */
	r = unit < 0 ? unit : smap_start((unsigned)unit, SMAP_OP_READ, 96, 0, 8, stuck[tag]);
	stuck_unit[tag] = unit;
	return r == 0 || mk_fail("disk %u: read not started: %d", tag, r);
}

int
usb_read_stuck(unsigned tag)
{
	mk_u32 sense;

	return smap_poll((unsigned)stuck_unit[tag], &sense) == -7;
}

int
usb_read_end(unsigned tag, unsigned long ms)
{
	mk_u64 end = mk_ticks + ms;
	mk_u32 sense;
	int r;

	while ((r = smap_poll((unsigned)stuck_unit[tag], &sense)) == -7 && mk_ticks < end)
		if (!mk_udi_poll())
			mk_idle();
	return r == -7 ? 0 : r;
}

static void
intx(const mk_pci_dev_t *p, int on)
{
	mk_u32 cmd = mk_pci_read(p->bdf, 4, 2);

	mk_pci_write(p->bdf, 4, 2, on ? cmd & ~0x400U : cmd | 0x400);
}

/* Every sector, with interrupts, then some commands without. Without them the
 * driver's own timer finds the completions. As only this controller's INTx is
 * off and no interrupt comes, the disk must be on this controller. */
int
usb_disk_on(const mk_pci_dev_t *hc, const char *name, unsigned tag, unsigned min)
{
	mk_u64 irqs = mk_irq_count(hc->irq), with;
	int ok;

	if (!usb_disk_verify(tag))
		return 0;
	with = mk_irq_count(hc->irq) - irqs;
	if (with < min)
		return mk_fail("%s: only %lu interrupts on line %d", name, with, hc->irq);
	intx(hc, 0);
	irqs = mk_irq_count(hc->irq);
	ok = usb_disk_errors(tag);
	irqs = mk_irq_count(hc->irq) - irqs;
	intx(hc, 1);
	if (!ok)
		return 0;
	if (irqs)
		return mk_fail("%s: %lu interrupts with INTx off", name, irqs);
	return mk_pass("%s: disk %u verified, %lu interrupts on line %d, none with INTx off",
		       name, tag, with, hc->irq);
}

/* ---- hot-plug ----------------------------------------------------------------- */

int
usb_plug(const char *what, const char *bus, unsigned port)
{
	char text[64];

	print(text, sizeof text, "plug %s %s %u", what, bus, port);
	return mk_host(text, 0, 0);
}

int
usb_unplug(const char *what)
{
	char text[64];

	print(text, sizeof text, "unplug %s", what);
	return mk_host(text, 0, 0);
}

/* ---- network ------------------------------------------------------------------ */

static void
checksum(mk_u8 *p, unsigned n, mk_u8 *to)
{
	mk_u32 s = 0;
	unsigned i;

	to[0] = to[1] = 0;
	for (i = 0; i < n; i++)
		s += i & 1 ? p[i] : (mk_u32)p[i] << 8;
	s = (s & 0xFFFF) + (s >> 16);
	s = ~(s + (s >> 16));
	to[0] = (mk_u8)(s >> 8);
	to[1] = (mk_u8)s;
}

/* ICMP echo to 10.0.2.2, whose MAC address is fixed. QEMU asks for ours. */
static unsigned
echo_frame(mk_u8 *f, const mk_u8 *mac, unsigned len, unsigned seq)
{
	static const mk_u8 head[34] = {
		0x52, 0x55, 10, 0, 2, 2,  0, 0, 0, 0, 0, 0,  8, 0,
		0x45, 0, 0, 0,  0, 0, 0, 0,  64, 1, 0, 0,  10, 0, 2, 15,  10, 0, 2, 2
	};
	unsigned i;

	memcpy(f, head, sizeof head);
	memcpy(f + 6, mac, 6);
	f[16] = (mk_u8)((len - 14) >> 8);
	f[17] = (mk_u8)(len - 14);
	checksum(f + 14, 20, f + 24);
	memset(f + 34, 0, 8);
	f[34] = 8;
	f[38] = 0x55;
	f[41] = (mk_u8)seq;
	for (i = 42; i < len; i++)
		f[i] = mk_pattern(seq, i);
	checksum(f + 34, len - 34, f + 36);
	return len;
}

static int
arp_reply(const mk_u8 *mac, const mk_u8 *request)
{
	static mk_u8 f[60];

	memset(f, 0, sizeof f);
	memcpy(f, request + 6, 6);
	memcpy(f + 6, mac, 6);
	memcpy(f + 12, request + 12, 8);
	f[21] = 2;
	memcpy(f + 22, mac, 6);
	memcpy(f + 28, request + 38, 4);
	memcpy(f + 32, request + 22, 10);
	return mk_nic_tx(0, f, sizeof f);
}

int
usb_net_echo(unsigned frames[], unsigned count)
{
	static mk_u8 f[1600];
	mk_u8 mac[6];
	mk_u64 end = mk_ticks + MS;
	unsigned k, i, tries;
	int r, got;

	while (mk_nic_link(0) != 1 && mk_ticks < end)
		mk_udi_run(10);
	if (mk_nic_count() != 1 || mk_nic_link(0) != 1 || mk_nic_mac(0, mac) != 0)
		return mk_fail("USB network: %d interfaces, link %d", mk_nic_count(),
			       mk_nic_link(0));
	for (k = 0; k < count; k++) {
		for (got = 0, tries = 0; !got && tries < 3; tries++) {
			(void)mk_nic_tx(0, f, echo_frame(f, mac, frames[k], k));
			for (end = mk_ticks + 2000; !got && mk_ticks < end; ) {
				if (!mk_udi_poll())
					mk_idle();
				while ((r = mk_nic_rx(0, f, sizeof f)) > 0) {
					if (r >= 42 && f[12] == 8 && f[13] == 6 && f[21] == 1)
						(void)arp_reply(mac, f);
					if (r < (int)frames[k] || f[12] != 8 || f[13] != 0 ||
					    f[23] != 1 || f[34] != 0 || f[41] != k)
						continue;
					for (i = 42; i < frames[k] && f[i] == mk_pattern(k, i); i++)
						;
					if (i < frames[k])
						return mk_fail("USB network: %u-byte frame, "
							       "byte %u is wrong", frames[k], i);
					got = 1;
				}
			}
		}
		if (!got)
			return mk_fail("USB network: no answer to a %u-byte frame", frames[k]);
	}
	return 1;
}

/* ---- keyboard and mouse --------------------------------------------------------- */

/* Collect reports until the key, the button and the motion are as told. */
static int
input_is(int down, int x, int y)
{
	static int key, button, at_x, at_y;
	mk_u64 end = mk_ticks + MS;
	struct mk_input e;
	int r;

	do {
		while ((r = mk_input_read(&e)) > 0) {
			if (e.type != MK_REPORT)
				continue;
			if (e.keyboard && e.page == 7 && e.usage == 4)
				key = e.value;
			else if (!e.keyboard && e.page == 9 && e.usage == 1)
				button = e.value;
			else if (!e.keyboard && e.page == 1 && e.usage == 0x30)
				at_x += e.value;
			else if (!e.keyboard && e.page == 1 && e.usage == 0x31)
				at_y += e.value;
		}
		if (r < 0)
			return mk_fail("USB input: reports lost");
		if (key == down && button == down && at_x == x && at_y == y)
			return 1;
		mk_udi_run(1);
	} while (mk_ticks < end);
	return mk_fail("USB input: key %d, button %d, motion %d,%d", key, button, at_x, at_y);
}

int
usb_input(unsigned round)
{
	int x = 17 * (int)(round + 1), y = -9 * (int)(round + 1);

	/* drive.py answers, then sends the events. */
	return mk_host("press", 0, 0) && input_is(1, x, y) &&
	       mk_host("release", 0, 0) && input_is(0, x, y);
}
