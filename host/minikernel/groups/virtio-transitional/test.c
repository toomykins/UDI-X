/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Five virtio PCI devices in one boot: block, network, entropy, SCSI and
 * console, by their transitional or their modern PCI IDs. The group
 * virtio-pcie compiles this file as well. common.sh has the devices, drive.py
 * the far end of the console and a look at each device's status. The drivers
 * have no timer to fall back on: without interrupts nothing here completes. */
#define SCSIMAP_PASSTHRU
#include <udi_env.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_nic.h"
#include "mk_rng.h"
#include "mk_serial.h"
#include "smap_disk.h"

#define MS		10000UL		/* per step */
#define SECTOR		512U
#define CHUNK		(SMAP_MAX_XFER / SECTOR)

/* as in common.sh */
#define BLK_BLOCKS	2048U
#define SCSI_BLOCKS	3072U
#define BAD_BLOCK	1500U		/* the host fails every read of it */
#define RNG_LIMIT	40000U
#define RNG_SEED	77
static const mk_u8 mac[6] = { 0x52, 0x54, 0, 0x55, 0x44, 0x31 };

/* As in drive.py. QEMU drops console output that does not fit into its
 * socket, about 270 messages of 64 bytes, so one exchange stays below that. */
#define SERIAL_BYTES	8192
#define SERIAL_OUT	21		/* seeds of the two streams */
#define SERIAL_IN	22

enum { BLK, NET, RNG, SCSI, SERIAL, DEVICES };
static const struct {
	const char *driver;
	mk_u16 type;			/* VIRTIO 1.2, chapter 5 */
	mk_u16 transitional;		/* section 4.1.2.1 */
} device[DEVICES] = {
	{ "vioblk", 2, 0x1001 }, { "vionet", 1, 0x1000 }, { "viorng", 4, 0x1005 },
	{ "vioscsi", 8, 0x1004 }, { "vioserial", 3, 0x1003 }
};
static const mk_pci_dev_t *pci[DEVICES];
static int transitional, legacy_only, corrupt, faults;

/* The heap in use differs a little between equal states, because a block may
 * keep a tail that is too small to split off: by some 50 bytes after refusals
 * and 650 after reloads. A leak shows because it happens in every round. */
#define REFUSALS	10
#define RELOADS		6

static int
grown(unsigned long heap, unsigned long slack)
{
	return mk_udi_heap_used() > heap + slack;
}

static int
is(const char *a, const char *b)
{
	return strlen(a) == strlen(b) && memcmp(a, b, strlen(a)) == 0;
}

/* ---- PCI --------------------------------------------------------------- */

static int
has_capability(mk_u32 bdf, mk_u8 id)
{
	mk_u8 at = (mk_u8)mk_pci_read(bdf, 0x34, 1);
	int n;

	for (n = 0; at >= 0x40 && n < 48; n++) {
		if (mk_pci_read(bdf, at & 0xFC, 1) == id)
			return 1;
		at = (mk_u8)mk_pci_read(bdf, (at & 0xFC) + 1, 1);
	}
	return 0;
}

/* What section 4.1.2 says about each kind of device, and the kind of slot. */
static int
functions(void)
{
	unsigned id, bus = 0, express = 0;
	int k, i, behind;
	mk_u8 rev;

	for (k = 0; k < DEVICES; k++) {
		id = transitional ? device[k].transitional : 0x1040U + device[k].type;
		pci[k] = mk_pci_by_id(0x1af4, id, 0);
		if (!pci[k])
			return mk_fail("PCI: no 1af4:%04x", id);
	}
	for (k = 0; k < DEVICES; k++) {
		rev = pci[k]->rev;
		behind = pci[k]->bdf >> 8 != 0;
		bus += (unsigned)behind;
		express += (unsigned)has_capability(pci[k]->bdf, 0x10);
		if (transitional ? rev != 0 || pci[k]->sid != device[k].type ||
				   !pci[k]->bar[0].io || !pci[k]->bar[0].size
				 : rev < 1)
			return mk_fail("PCI: 1af4:%04x: revision %u, subsystem %x, BAR 0 %s",
				       pci[k]->device, rev, pci[k]->sid,
				       pci[k]->bar[0].io ? "io" : "not io");
		for (i = 0; !transitional && i < 6; i++)
			if (pci[k]->bar[i].io)
				return mk_fail("PCI: 1af4:%04x has an I/O BAR", pci[k]->device);
	}
#ifdef VIRTIO_PCIE
	if (bus != DEVICES || express != (transitional ? 0U : DEVICES))
#else
	if (bus || express)
#endif
		return mk_fail("PCI: %u devices behind a bridge, %u of them PCI Express",
			       bus, express);
	return mk_pass("PCI: five %s functions, %u behind a bridge, %u PCI Express",
		       transitional ? "transitional" : "non-transitional", bus, express);
}

/* ---- disks ------------------------------------------------------------- */

static struct disk {
	const char *name;
	unsigned blocks, tag;		/* tag: see disk_image.py */
	int unit;
	mk_u8 buf[SMAP_MAX_XFER] __attribute__((aligned(16)));
	mk_u32 lba;			/* the read in progress */
	unsigned count;
} blk = { .name = "blk", .blocks = BLK_BLOCKS, .tag = 1, .unit = -1 },
  scsi = { .name = "scsi", .blocks = SCSI_BLOCKS, .tag = 9, .unit = -1 };

static unsigned
number(mk_u8 *s, const char *text, unsigned v)
{
	mk_u8 digit[12];
	unsigned n = 0, k = 0;

	while (*text)
		s[n++] = (mk_u8)*text++;
	do
		digit[k++] = (mk_u8)('0' + v % 10);
	while (v /= 10);
	while (k)
		s[n++] = digit[--k];
	return n;
}

/* A sector as disk_image.py has it, before or after the write. */
static void
sector(mk_u8 *s, unsigned tag, mk_u32 lba, int written)
{
	unsigned i = number(s, written ? "MK-UDI-WRITE " : "MK-UDI-DISK ", tag);

	i += number(s + i, " LBA ", lba);
	s[i++] = '\n';
	for (; i < SECTOR; i++)
		s[i] = (mk_u8)(lba * 131 + i * 7 + tag * 17 + (written ? 0x5A : 0));
}

/* The first wrong sector in the buffer, or -1. */
static int
wrong(const struct disk *d, int written)
{
	mk_u8 want[SECTOR];
	unsigned k;

	for (k = 0; k < d->count; k++) {
		sector(want, d->tag, d->lba + k, written);
		if (memcmp(d->buf + SECTOR * k, want, SECTOR) != 0)
			return (int)(d->lba + k);
	}
	return -1;
}

/* The drivers bind in any order: tell the disks apart by their capacity. */
static int
find_disks(void)
{
	mk_u32 size, lo, hi, flags;
	unsigned u;

	blk.unit = scsi.unit = -1;
	for (u = 0; u < smap_units(); u++) {
		if (!smap_ready(u) || smap_info(u, &size, &lo, &hi, &flags) != 0 ||
		    size != SECTOR || hi)
			continue;
		if (lo == BLK_BLOCKS)
			blk.unit = (int)u;
		if (lo == SCSI_BLOCKS)
			scsi.unit = (int)u;
	}
	return blk.unit >= 0 && scsi.unit >= 0;
}

static int
start(struct disk *d, mk_u32 lba, unsigned count)
{
	d->lba = lba;
	d->count = count;
	memset(d->buf, 0xEE, count * SECTOR);
	return smap_start((smap_u32)d->unit, SMAP_OP_READ, lba, 0, count, d->buf);
}

static int
finish(struct disk *d, mk_u32 *sense)
{
	mk_u64 end = mk_ticks + MS;
	int r;

	*sense = 0;
	while ((r = smap_poll((smap_u32)d->unit, sense)) == -7 && mk_ticks < end)
		mk_udi_run(1);
	return r;
}

static int
read_ok(struct disk *d, mk_u32 lba, unsigned count, int written)
{
	mk_u32 sense = 0;
	int r = start(d, lba, count), bad = -1;

	if (r == 0)
		r = finish(d, &sense);
	if (r == (int)count)
		bad = wrong(d, written);
	if (r == (int)count && bad < 0)
		return 1;
	return mk_fail("%s: read of %u+%u: rc %d, sense %06x, bad block %d", d->name, lba,
		       count, r, sense, bad);
}

/* Every sector but the one that cannot be read. */
static int
contents(struct disk *d)
{
	mk_u32 lba;
	unsigned n, k = 0;

	for (lba = 0; lba < d->blocks; lba += n, k++) {
		if (d == &blk && lba == BAD_BLOCK)
			lba++;
		n = k % 4 == 3 ? 1 + k * 37 % CHUNK : CHUNK;
		if (n > d->blocks - lba)
			n = d->blocks - lba;
		if (d == &blk && lba < BAD_BLOCK && n > BAD_BLOCK - lba)
			n = BAD_BLOCK - lba;
		if (!read_ok(d, lba, n, 0))
			return 0;
	}
	return mk_pass("%s: %u blocks verified in %u reads", d->name,
		       d == &blk ? d->blocks - 1 : d->blocks, k);
}

static int
blk_write(void)
{
	mk_u32 sense = 0;
	char ident[64];
	unsigned k;
	int r;

	if (smap_ident((smap_u32)blk.unit, ident, sizeof ident) != 0 ||
	    smap_arm_write((smap_u32)blk.unit, BLK_BLOCKS, 0, ident) != 0)
		return mk_fail("blk: cannot arm the disk");
	for (k = 0; k < 4; k++)
		sector(blk.buf + SECTOR * k, blk.tag, 100 + k, 1);
	r = smap_write((smap_u32)blk.unit, 100, 0, 4, blk.buf, &sense);
	if (r != 4)
		return mk_fail("blk: write: rc %d, sense %06x", r, sense);
	r = smap_flush((smap_u32)blk.unit, &sense);
	if (r != 0)
		return mk_fail("blk: flush: rc %d, sense %06x", r, sense);
	return read_ok(&blk, 100, 4, 1) && read_ok(&blk, 99, 1, 0) && read_ok(&blk, 104, 1, 0) &&
	       mk_pass("blk: 4 blocks written, flushed and read back");
}

/* The host's read error, for the sector alone and in a longer read. */
static int
blk_errors(void)
{
	mk_u32 sense = 0;
	int k, r;

	for (k = 0; k < 2; k++) {
		r = start(&blk, BAD_BLOCK - 5U * (unsigned)k, k ? 16 : 1);
		if (r == 0)
			r = finish(&blk, &sense);
		if (r != -4 || sense != 0x031100)
			return mk_fail("blk: read of the bad sector: rc %d, sense %06x", r, sense);
	}
	return read_ok(&blk, BAD_BLOCK - 1, 1, 0) && read_ok(&blk, BAD_BLOCK + 1, 1, 0) &&
	       mk_pass("blk: a read error is reported, its neighbours still read");
}

/* These get to the driver, not only to the mapper. */
static int
scsi_refusals(void)
{
	static const struct { mk_u8 cdb[10]; unsigned len; int rc; mk_u32 sense; } bad[] = {
		/* past the end: the device answers */
		{ { 0x28, 0, 0, 0, SCSI_BLOCKS >> 8, 0, 0, 0, 1 }, SECTOR, -4, 0x052100 },
		/* a write, which this driver refuses */
		{ { 0x2A, 0, 0, 0, 0, 0, 0, 0, 1 }, 0, -5, 0x072700 }
	};
	mk_u32 got, sense;
	unsigned k;
	int r;

	for (k = 0; k < 2; k++) {
		got = sense = 0;
		r = smap_cdb((smap_u32)scsi.unit, bad[k].cdb, 10, bad[k].len ? 1 : 0, scsi.buf,
			     bad[k].len, &got, &sense);
		if (r != bad[k].rc || sense != bad[k].sense)
			return mk_fail("scsi: CDB %02x: rc %d, sense %06x", bad[k].cdb[0], r, sense);
	}
	return read_ok(&scsi, 0, 1, 0) &&
	       mk_pass("scsi: reads past the end and writes are refused");
}

/* ---- entropy ----------------------------------------------------------- */

/* The source is a file of mk_pattern() bytes, so each read is predictable. */
static mk_u8 rng_in[RNG_LIMIT + 1], rng_out[RNG_LIMIT + 1];
static mk_u32 rng_at;
static unsigned long rng_len;

static int
rng_start(unsigned long len)
{
	rng_len = len;
	memset(rng_in, 0xA5, len + 1);
	return mk_rng_start(0, rng_in, rng_out, len, 1) == 0;
}

/* 1 good, 0 reported as a failure, -1 not finished. */
static int
rng_poll(void)
{
	struct mk_rng_result r;
	unsigned long i;

	if (!mk_rng_done(&r))
		return -1;
	if (!r.ok || r.size != rng_len || rng_out[rng_len] != 0xA5)
		return mk_fail("rng: read of %lu: status %u, %lu bytes", rng_len, r.status, r.size);
	for (i = 0; i < rng_len; i++, rng_at++)
		if (rng_out[i] != mk_pattern(RNG_SEED, rng_at))
			return mk_fail("rng: byte %u is %02x, not %02x", rng_at, rng_out[i],
				       mk_pattern(RNG_SEED, rng_at));
	return 1;
}

static int
rng_read(unsigned long len)
{
	mk_u64 end = mk_ticks + MS;
	int r;

	if (!rng_start(len))
		return mk_fail("rng: no client, or it is busy");
	while ((r = rng_poll()) < 0) {
		if (mk_ticks > end)
			return mk_fail("rng: read of %lu bytes timed out", len);
		mk_udi_run(1);
	}
	return r;
}

static int
rng(void)
{
	static const unsigned long size[] = { 1, 63, 511, 4096, 4097, 12289 };
	unsigned k;

	for (k = 0; k < sizeof size / sizeof size[0]; k++)
		if (!rng_read(size[k]))
			return 0;
	return mk_pass("rng: %u bytes of the source in reads of 1 to 12289", rng_at);
}

/* ---- network ----------------------------------------------------------- */

static const mk_u8 guest_ip[4] = { 10, 0, 2, 15 }, gateway[4] = { 10, 0, 2, 2 };
static mk_u8 gateway_mac[6], frame[1600];
static int have_gateway;

static void
sum(mk_u8 *p, unsigned len, mk_u8 *to)
{
	mk_u32 s = 0;
	unsigned i;

	to[0] = to[1] = 0;
	for (i = 0; i < len; i++)
		s += i & 1 ? p[i] : (mk_u32)p[i] << 8;
	while (s >> 16)
		s = (s & 0xFFFF) + (s >> 16);
	to[0] = (mk_u8)~(s >> 8);
	to[1] = (mk_u8)~s;
}

static int
send_arp(void)
{
	static const mk_u8 request[10] = { 8, 6, 0, 1, 8, 0, 6, 4, 0, 1 };

	memset(frame, 0, 60);
	memset(frame, 0xFF, 6);
	memcpy(frame + 6, mac, 6);
	memcpy(frame + 12, request, 10);
	memcpy(frame + 22, mac, 6);
	memcpy(frame + 28, guest_ip, 4);
	memcpy(frame + 38, gateway, 4);
	return mk_nic_tx(0, frame, 60);
}

/* An ICMP echo request with this much data, pattern <seq>. */
static int
send_echo(unsigned seq, unsigned len)
{
	mk_u8 *ip = frame + 14, *icmp = frame + 34;
	unsigned i;

	memset(frame, 0, 42);
	memcpy(frame, gateway_mac, 6);
	memcpy(frame + 6, mac, 6);
	frame[12] = 8;
	ip[0] = 0x45;
	ip[2] = (mk_u8)((28 + len) >> 8);
	ip[3] = (mk_u8)(28 + len);
	ip[8] = 64;
	ip[9] = 1;
	memcpy(ip + 12, guest_ip, 4);
	memcpy(ip + 16, gateway, 4);
	sum(ip, 20, ip + 10);
	icmp[0] = 8;
	icmp[4] = 0x4D;
	icmp[6] = (mk_u8)(seq >> 8);
	icmp[7] = (mk_u8)seq;
	for (i = 0; i < len; i++)
		icmp[8 + i] = mk_pattern(seq, i);
	sum(icmp, 8 + len, icmp + 2);
	return mk_nic_tx(0, frame, 42 + len);
}

/* Take what has arrived. 1 once the reply to this echo came back whole. */
static int
receive(unsigned seq, unsigned len)
{
	unsigned i;
	int r;

	while ((r = mk_nic_rx(0, frame, sizeof frame)) > 0) {
		if (r < 42 || memcmp(frame, mac, 6) != 0)
			continue;
		if (frame[12] == 8 && frame[13] == 6 && frame[21] == 2 &&
		    memcmp(frame + 28, gateway, 4) == 0) {
			memcpy(gateway_mac, frame + 22, 6);
			have_gateway = 1;
			continue;
		}
		if (frame[12] != 8 || frame[13] != 0 || frame[23] != 1 || frame[34] != 0 ||
		    memcmp(frame + 26, gateway, 4) != 0 || r < 42 + (int)len ||
		    frame[38] != 0x4D || (unsigned)(frame[40] << 8 | frame[41]) != seq)
			continue;
		for (i = 0; i < len && frame[42 + i] == mk_pattern(seq, i); i++)
			;
		if (i == len)
			return 1;
	}
	return 0;
}

static int link_up(void) { return mk_nic_link(0) == 1; }
/* The client may hear of the link before it has the driver's control blocks. */
static int arp_sent(void) { return send_arp() == 0; }
static int got_arp(void) { return (void)receive(0, 0), have_gateway; }

static int
net(void)
{
	static const unsigned size[] = { 0, 1, 18, 19, 22, 100, 511, 1024, 1471, 1472 };
	unsigned k;
	mk_u8 m[6];
	mk_u64 end;

	if (!mk_wait(link_up, MS) || mk_nic_mac(0, m) != 0 || memcmp(m, mac, 6) != 0)
		return mk_fail("net: no link, or the wrong MAC address");
	if (!mk_wait(arp_sent, MS) || !mk_wait(got_arp, 3000))
		return mk_fail("net: no ARP reply from 10.0.2.2");
	for (k = 0; k < sizeof size / sizeof size[0]; k++) {
		if (send_echo(1 + k, size[k]) != 0)
			return mk_fail("net: echo of %u bytes not sent", size[k]);
		for (end = mk_ticks + MS; !receive(1 + k, size[k]); mk_udi_run(1))
			if (mk_ticks > end)
				return mk_fail("net: no echo of %u bytes", size[k]);
	}
	return mk_pass("net: %02x:%02x:%02x:%02x:%02x:%02x: ARP and %u echoes of 0 to 1472 bytes",
		       m[0], m[1], m[2], m[3], m[4], m[5], k);
}

/* ---- console ----------------------------------------------------------- */

/* Both directions at once, SERIAL_BYTES each. The streams go on in the next
 * exchange. */
static mk_u32 sent, received, target;
static unsigned serial_failed;		/* requests that had to fail */

static int
serial_begin(void)
{
	target += SERIAL_BYTES;
	return mk_host("serial", 0, 0);
}

/* 1 finished, 0 reported as a failure, -1 more to do. */
static int
serial_step(void)
{
	mk_u8 part[256];
	unsigned long n = target - sent < sizeof part ? target - sent : sizeof part, i;

	for (i = 0; i < n; i++)
		part[i] = mk_pattern(SERIAL_OUT, sent + (mk_u32)i);
	if (n)
		sent += (mk_u32)mk_serial_write(part, n);
	n = mk_serial_read(part, sizeof part);
	for (i = 0; i < n; i++, received++)
		if (part[i] != mk_pattern(SERIAL_IN, received))
			return mk_fail("serial: byte %u is %02x, not %02x", received, part[i],
				       mk_pattern(SERIAL_IN, received));
	if (mk_serial_tx()->failed != serial_failed || received > target)
		return mk_fail("serial: %u failures to send, %u bytes received",
			       mk_serial_tx()->failed, received);
	return sent == target && received == target && !mk_serial_tx()->waiting ? 1 : -1;
}

static int
serial_run(void)
{
	mk_u64 end;
	int r;

	for (end = mk_ticks + MS; (r = serial_step()) < 0; mk_udi_run(1))
		if (mk_ticks > end)
			return mk_fail("serial: timeout after %u bytes out, %u in", sent, received);
	return r;
}

static int
serial(void)
{
	if (!mk_wait(mk_serial_ready, MS))
		return mk_fail("serial: no client bound");
	return serial_begin() && serial_run() && mk_pass("serial: %u bytes each way", target);
}

/* ---- all of them ------------------------------------------------------- */

#define READS	12
#define ECHOES	40

/* Keep every device busy at the same time, with their interrupts on shared
 * lines. Each stream checks its data as it does alone. */
static int
together(void)
{
	struct disk *disk[2] = { &blk, &scsi };
	unsigned reads[2] = { 0, 0 }, echo = 0, k;
	int r, rng_state = -1, serial_state = -1, pinging = 0;
	mk_u64 end;
	mk_u32 sense;

	if (!serial_begin())
		return 0;
	if (!rng_start(8192) || start(&blk, 0, CHUNK - 28) != 0 || start(&scsi, 0, CHUNK) != 0)
		return mk_fail("together: a request was not accepted");
	for (end = mk_ticks + 2 * MS; mk_ticks < end; (void)mk_udi_poll()) {
		for (k = 0; k < 2; k++) {
			if (reads[k] == READS)
				continue;
			r = smap_poll((smap_u32)disk[k]->unit, &sense);
			if (r == -7)
				continue;
			if (r != (int)disk[k]->count || wrong(disk[k], 0) >= 0)
				return mk_fail("together: %s: rc %d, bad block %d", disk[k]->name,
					       r, wrong(disk[k], 0));
			/* blk stays below the written sectors */
			if (++reads[k] < READS &&
			    start(disk[k], k ? reads[k] * CHUNK : reads[k],
				  k ? CHUNK : CHUNK - 40) != 0)
				return mk_fail("together: %s: read refused", disk[k]->name);
		}
		if (echo < ECHOES && !pinging)
			pinging = send_echo(100 + echo, 1000 + echo) == 0;
		if (pinging && receive(100 + echo, 1000 + echo)) {
			echo++;
			pinging = 0;
		}
		if (rng_state < 0)
			rng_state = rng_poll();
		if (serial_state < 0)
			serial_state = serial_step();
		if (!rng_state || !serial_state)
			return 0;
		if (reads[0] == READS && reads[1] == READS && echo == ECHOES &&
		    rng_state > 0 && serial_state > 0)
			return mk_pass("together: 2 x %u disk reads, %u echoes, 8192 random bytes, "
				       "%u console bytes each way", READS, ECHOES, SERIAL_BYTES);
	}
	return mk_fail("together: %u and %u reads, %u echoes, rng %d, serial %d: timeout",
		       reads[0], reads[1], echo, rng_state, serial_state);
}

/* The drivers' own counts come at the unbind. */
static int
interrupts(void)
{
	unsigned lines = 0, n = 0;
	int k;

	for (k = 0; k < DEVICES; k++) {
		if (pci[k]->irq >= 16 || !mk_irq_count(pci[k]->irq))
			return mk_fail("no interrupt on line %u of %s", pci[k]->irq,
				       device[k].driver);
		lines |= 1U << pci[k]->irq;
	}
	for (; lines; lines &= lines - 1)
		n++;
	if (n == DEVICES)
		return mk_fail("no interrupt line is shared");
	return mk_pass("interrupts of 5 devices on %u lines", n);
}

/* ---- unbind ------------------------------------------------------------- */

static int
gone(int k)
{
	return !mk_bound(device[k].driver) || mk_fail("%s is still bound", device[k].driver);
}

/* The host lets a few reads through at once and delays the next. */
static int
unbind_disk(int k, struct disk *d, const char *client)
{
	mk_u32 sense = 0;
	int i, r, clients = mk_bound(client);

	for (i = 0; i < 6; i++)
		if (!read_ok(d, (mk_u32)i, 1, 0))
			return 0;
	r = start(d, 0, 64);
	(void)mk_udi_poll();
	if (r != 0 || smap_poll((smap_u32)d->unit, &sense) != -7)
		return mk_fail("%s: no read in progress", d->name);
	if (!mk_unbind_start(device[k].driver))
		return mk_fail("%s: nothing to unbind", d->name);
	r = finish(d, &sense);
	if (!mk_wait(mk_unbind_done, MS) || r != 64 || wrong(d, 0) >= 0 ||
	    smap_ready((smap_u32)d->unit) || mk_bound(client) != clients - 1)
		return mk_fail("%s unbind: done %d, read rc %d, sense %06x", d->name,
			       mk_unbind_done(), r, sense);
	return gone(k) && mk_pass("%s: unbound after the read in progress", d->name);
}

/* The source has run dry, so the device keeps the driver's buffer. */
static int
unbind_rng(void)
{
	struct mk_rng_result r;

	if (!rng_read(RNG_LIMIT - rng_at))
		return 0;
	if (!rng_start(5000))
		return mk_fail("rng: read refused");
	mk_udi_run(200);
	if (mk_rng_done(&r))
		return mk_fail("rng: read finished without a source: status %u", r.status);
	if (!mk_unbind(device[RNG].driver, MS))
		return mk_fail("rng: unbind hangs with a read in the device");
	if (!mk_rng_done(&r) || r.ok || r.status != UDI_STAT_TERMINATED)
		return mk_fail("rng: the read was not terminated: ok %d, status %u", r.ok, r.status);
	return gone(RNG) && mk_pass("rng: unbound with a read in the device, read terminated");
}

static int
unbind_net(void)
{
	unsigned k;

	for (k = 0; k < 8; k++)
		if (send_echo(200 + k, 1472) != 0)
			return mk_fail("net: frame %u not sent", k);
	(void)mk_udi_poll();
	return (mk_unbind(device[NET].driver, MS) || mk_fail("net: unbind hangs")) && gone(NET) &&
	       mk_pass("net: unbound with frames under way");
}

static int
unbind_serial(void)
{
	mk_u8 part[256];
	unsigned long n;

	memset(part, 0, sizeof part);
	n = mk_serial_write(part, sizeof part);
	(void)mk_udi_poll();
	if (n != sizeof part || !mk_unbind(device[SERIAL].driver, MS))
		return mk_fail("serial: %lu bytes queued, unbind hangs", n);
	if (mk_serial_tx()->waiting || mk_serial_ready())
		return mk_fail("serial: %u requests kept", mk_serial_tx()->waiting);
	return gone(SERIAL) && mk_pass("serial: unbound while sending");
}

/* ---- the boots ----------------------------------------------------------- */

/* In the legacy-only boot the test installs the drivers itself, to see the
 * status and to do it more than once. */
static char skip[48];

static void
setup(void)
{
	unsigned n = 0;
	int k;

	if (!is(mk_variant(), "legacy-only"))
		return;
	for (k = 0; k < DEVICES; k++) {
		if (k)
			skip[n++] = ' ';
		memcpy(skip + n, device[k].driver, strlen(device[k].driver));
		n += (unsigned)strlen(device[k].driver);
	}
}

/* As mk_udi_start() does it. The status of the installation. */
static udi_status_t
install(const char *name)
{
	return mk_load(name);
}

/* Several rounds, to see that a refused bind gives everything back. */
static int
refused(void)
{
	unsigned long heap = 0;
	udi_status_t st;
	int k, round;

	if (!mk_host("before", 0, 0))
		return 0;
	for (round = 0; round <= REFUSALS; round++) {
		if (round == 1)
			heap = mk_udi_heap_used();
		for (k = 0; k < DEVICES; k++) {
			st = install(device[k].driver);
			if (st != UDI_STAT_NOT_SUPPORTED || mk_bound(device[k].driver))
				return mk_fail("%s: status %u for a legacy-only device, %d bound",
					       device[k].driver, (unsigned)st,
					       mk_bound(device[k].driver));
		}
		mk_udi_run(100);
	}
	if (grown(heap, 256))
		return mk_fail("refusals leak: heap %lu -> %lu", heap, mk_udi_heap_used());
	if (smap_units() || mk_nic_count() || mk_rng_ready() || mk_serial_ready())
		return mk_fail("a client is bound to a legacy-only device");
	return mk_host("after", 0, 0) && mk_pass("legacy-only devices are refused and left alone");
}

/* ---- broken devices ------------------------------------------------------ */

/* As mk_udi_start() and the end of the kernel would do it: unbind the driver,
 * whatever it is doing, forget it, and load it again. */
static int
reload(int k)
{
	udi_status_t st;

	_udi_MA_destroy_driver_by_name(device[k].driver);
	st = install(device[k].driver);
	return (st == UDI_OK && mk_bound(device[k].driver) == 1) ||
	       mk_fail("%s: status %u, %d bound after a reload", device[k].driver, (unsigned)st,
		       mk_bound(device[k].driver));
}

/* The device does its work, checked as far as the content is predictable. */
static int
works(int k)
{
	struct mk_rng_result r;
	mk_u64 end;

	switch (k) {
	case BLK:
	case SCSI:
		return (mk_wait(find_disks, MS) || mk_fail("a disk is missing")) &&
		       read_ok(k == BLK ? &blk : &scsi, 7, 3, 0);
	case RNG:
		if (!mk_wait(mk_rng_ready, MS) || !rng_start(5000))
			return mk_fail("rng: no client");
		for (end = mk_ticks + MS; !mk_rng_done(&r); mk_udi_run(1))
			if (mk_ticks > end)
				return mk_fail("rng: read timed out");
		return (r.ok && r.size == 5000) || mk_fail("rng: status %u, %lu bytes", r.status, r.size);
	case NET:
		have_gateway = 0;
		if (!mk_wait(link_up, MS))
			return mk_fail("net: link %d", mk_nic_link(0));
		if (!mk_wait(arp_sent, MS) || !mk_wait(got_arp, 3000))
			return mk_fail("net: ARP request not sent, or no reply");
		if (send_echo(300, 1000) != 0)
			return mk_fail("net: echo not sent");
		for (end = mk_ticks + MS; !receive(300, 1000); mk_udi_run(1))
			if (mk_ticks > end)
				return mk_fail("net: no echo");
		return 1;
	default:
		if (!mk_wait(mk_serial_ready, MS))
			return mk_fail("serial: no client");
		serial_failed = mk_serial_tx()->failed;
		if (!serial_begin())
			return 0;
		return serial_run();
	}
}

/* Give the device work that it cannot finish at once (the disks have a limit
 * per second, the source of entropy one per period), or at least some work. */
static int
occupy(int k)
{
	struct disk *d = k == BLK ? &blk : &scsi;
	struct mk_rng_result r;
	mk_u8 part[256];
	int i;

	switch (k) {
	case BLK:
	case SCSI:
		for (i = 0; i < 6; i++)
			if (!read_ok(d, (mk_u32)i, 1, 0))
				return 0;
		if (start(d, 0, 64) != 0)
			return mk_fail("%s: read refused", d->name);
		break;
	case RNG:
		if (!rng_start(12000))
			return mk_fail("rng: read refused");
		break;
	case NET:
		for (i = 0; i < 8; i++)
			if (send_echo(200 + (unsigned)i, 1472) != 0)
				return mk_fail("net: frame %d not sent", i);
		break;
	default:
		memset(part, 0, sizeof part);
		if (mk_serial_write(part, sizeof part) != sizeof part)
			return mk_fail("serial: bytes refused");
	}
	(void)mk_udi_poll();
	return (k != RNG || !mk_rng_done(&r)) || mk_fail("rng: the read did not wait");
}

/* The work of occupy() is over. 1 if well, 0 if not, -1 not over yet. */
static int
outcome(int k)
{
	static struct mk_rng_result r;
	struct disk *d = k == BLK ? &blk : &scsi;
	mk_u32 sense;
	int rc;

	switch (k) {
	case BLK:
	case SCSI:
		rc = smap_poll((smap_u32)d->unit, &sense);
		return rc == -7 ? -1 : rc == (int)d->count;
	case RNG:
		return mk_rng_done(&r) ? r.ok : -1;
	case NET:
		return mk_nic_link(0) == 1 ? -1 : 0;
	default:
		return mk_serial_tx()->waiting ? -1 : mk_serial_tx()->failed == serial_failed;
	}
}

/* The driver was unloaded while it worked: a disk finishes its read first, a
 * read of entropy is terminated. The test's clients keep the results. */
static int
settled(int k)
{
	struct mk_rng_result r;
	int rc;

	if (k == RNG)
		return (mk_rng_done(&r) && !r.ok && r.status == UDI_STAT_TERMINATED) ||
		       mk_fail("rng: the read was not terminated");
	if (k != BLK && k != SCSI)
		return 1;
	rc = outcome(k);
	return (rc == 1 && wrong(k == BLK ? &blk : &scsi, 0) < 0) ||
	       mk_fail("%s: outcome %d of the read at the unbind", device[k].driver, rc);
}

static int
await(int k)
{
	mk_u64 end = mk_ticks + MS;
	int r;

	while ((r = outcome(k)) < 0 && mk_ticks < end)
		mk_udi_run(1);
	return r;
}

/* The registers and the ring of the driver's queue, seen from its back. The
 * offsets are those of VIRTIO 1.2, sections 2.7 and 4.1.4. */
struct ring {
	volatile mk_u8 *common;
	volatile mk_u16 *notify, *avail, *used;	/* flags, idx, ring[] */
	mk_u8 *desc;
	mk_u16 queue, size;
};

static volatile mk_u8 *
structure(const mk_pci_dev_t *p, mk_u8 type, mk_u32 *multiplier)
{
	mk_u8 at = (mk_u8)mk_pci_read(p->bdf, 0x34, 1);
	mk_u32 offset, bar;
	int n;

	for (n = 0; at >= 0x40 && n < 48; n++, at = (mk_u8)mk_pci_read(p->bdf, at + 1U, 1)) {
		if (mk_pci_read(p->bdf, at, 1) != 9 || mk_pci_read(p->bdf, at + 3U, 1) != type)
			continue;
		bar = mk_pci_read(p->bdf, at + 4U, 1);
		offset = mk_pci_read(p->bdf, at + 8U, 4);
		*multiplier = type == 2 ? mk_pci_read(p->bdf, at + 16U, 4) : 0;
		return bar > 5 ? 0 : mk_mmio_map(p->bar[bar].base + offset, 4096);
	}
	return 0;
}

static int
ring_get(int k, struct ring *q)
{
	/* the queue that the driver sends its requests to */
	static const mk_u16 queue[DEVICES] = { 0, 1, 0, 2, 1 };
	volatile mk_u8 *notify;
	mk_u32 mult;

	q->common = structure(pci[k], 1, &mult);
	notify = structure(pci[k], 2, &mult);
	if (!q->common || !notify)
		return mk_fail("%s: no virtio registers", device[k].driver);
	q->queue = queue[k];
	*(volatile mk_u16 *)(q->common + 22) = q->queue;
	q->size = *(volatile mk_u16 *)(q->common + 24);
	q->notify = (volatile mk_u16 *)(notify + *(volatile mk_u16 *)(q->common + 30) * mult);
	q->desc = (mk_u8 *)(mk_uptr)*(volatile mk_u32 *)(q->common + 32);
	q->avail = (volatile mk_u16 *)(mk_uptr)*(volatile mk_u32 *)(q->common + 40);
	q->used = (volatile mk_u16 *)(mk_uptr)*(volatile mk_u32 *)(q->common + 48);
	return (q->size && q->desc && q->avail && q->used) ||
	       mk_fail("%s: no queue", device[k].driver);
}

enum { STRAY, INVALID, FAULTS };

/* STRAY: the device is made to answer a request that the driver did not send,
 * a copy of its last one under another number. INVALID: it finds the number
 * of a descriptor that does not exist and stops with DEVICE_NEEDS_RESET.
 * QEMU takes a request for entropy off the ring only when it has bytes, so
 * there the driver's own entry is replaced.
 *
 * The driver does not run before the device has met the fault: a new request
 * of its own would take the place of the entry made here. 1 if the device met
 * it, 0 if it failed to, -1 if it answered the driver's entry before that was
 * replaced. */
static int
inject(int k, int fault, const struct ring *q)
{
	mk_u16 idx = q->avail[1], last = (mk_u16)((idx - 1) % q->size), id = 0xFFFF;
	mk_u64 end = mk_ticks + MS;

	if (fault == STRAY) {
		id = (mk_u16)(q->size - 1);
		memcpy(q->desc + 16 * id, q->desc + 16 * q->avail[2 + last], 16);
	}
	if (k == RNG || fault == INVALID)
		q->avail[2 + last] = id;
	if (k != RNG) {
		q->avail[2 + idx % q->size] = id;
		__sync_synchronize();
		q->avail[1] = (mk_u16)(idx + 1);
	}
	__sync_synchronize();
	*q->notify = q->queue;
	/* Until all entries are answered, or the device wants a reset. */
	while (q->used[1] != q->avail[1] && !(q->common[20] & 0x40)) {
		if (mk_ticks > end)
			return mk_fail("%s, fault %d: the device takes no notice",
				       device[k].driver, fault);
		mk_idle();
	}
	__sync_synchronize();
	/* An entry of the used ring has a 32-bit number and a length. */
	return k != RNG || (q->common[20] & 0x40) || q->used[2 + 4 * last] == id ? 1 : -1;
}

/* Entropy comes at times of the device's choice, maybe just before the driver's
 * entry is replaced. That was a good answer, and no fault. The driver asks for
 * the rest of its read then, and when that is over the next read follows. */
static int
strike(int k, int fault, const struct ring *q)
{
	mk_u64 end = mk_ticks + MS;
	mk_u16 idx;
	int r, read;

	while (idx = q->avail[1], (r = inject(k, fault, q)) < 0) {
		mk_printf("mk: %s answered first, fault %d again\n", device[k].driver, fault);
		for (read = -1; q->avail[1] == idx && read < 0; mk_udi_run(1)) {
			if (mk_ticks > end)
				return mk_fail("%s: no further request", device[k].driver);
			read = outcome(k);
		}
		if (read == 0)
			return mk_fail("%s: a good answer fails the read", device[k].driver);
		if (read > 0 && !occupy(k))
			return 0;
	}
	return r;
}

/* One device breaks while its driver waits for it. */
static int
fault(int k, int what)
{
	struct ring q = { 0 };
	mk_u8 status, want = what == INVALID ? 0x4F : 0x0F;
	mk_u64 end;
	int r;

	serial_failed = mk_serial_tx()->failed;
	if (!ring_get(k, &q) || !occupy(k))
		return 0;
	if (!strike(k, what, &q))
		return 0;
	r = await(k);
	/* The disk's own answer comes before the stray one, and the bytes for
	 * the console may be out. What follows cannot be answered any more. */
	if (r > 0 && what == STRAY && (k == BLK || k == SCSI)) {
		if (start(k == BLK ? &blk : &scsi, 0, 1) != 0)
			return mk_fail("%s: read refused", device[k].driver);
		r = await(k);
	}
	for (end = mk_ticks + MS; k == SERIAL && r > 0 && mk_ticks < end; r = await(k)) {
		mk_udi_run(20);
		(void)mk_serial_write("x", 1);
	}
	if (r != 0)
		return mk_fail("%s, fault %d: outcome %d of a request to a broken device",
			       device[k].driver, what, r);
	status = q.common[20];
	return status == want ||
	       mk_fail("%s, fault %d: device status %02x", device[k].driver, what, status);
}

static void
broken_devices(void)
{
	static const char *const name[FAULTS] = {
		"an answer to no request", "DEVICE_NEEDS_RESET"
	};
	unsigned long heap = 0;
	int k, n;

	for (n = 0; n <= RELOADS; n++) {
		for (k = 0; k < DEVICES; k++)
			if (!works(k) || !occupy(k) || !reload(k) || !settled(k))
				return;
		mk_udi_run(100);
		mk_printf("mk: UDI heap %lu bytes\n", mk_udi_heap_used());
		if (n == 0)
			heap = mk_udi_heap_used();
	}
	if (grown(heap, 2048)) {
		mk_fail("reloads leak: heap %lu -> %lu", heap, mk_udi_heap_used());
		return;
	}
	mk_pass("each driver unbound with work under way and bound again %d times", n);
	for (n = 0; n < FAULTS; n++) {
		for (k = 0; k < DEVICES; k++)
			if (!works(k) || !fault(k, n) || !reload(k) || !works(k))
				return;
		mk_pass("%s: five drivers fail their requests, a reload repairs it", name[n]);
	}
	for (k = 0; k < DEVICES; k++)		/* the state of the first loop */
		if (!reload(k))
			return;
	mk_udi_run(100);
	if (grown(heap, 2048))
		mk_fail("faults leak: heap %lu -> %lu", heap, mk_udi_heap_used());
	else
		mk_pass("no memory lost");
}

static void
test(void)
{
	legacy_only = is(mk_variant(), "legacy-only");
	corrupt = is(mk_variant(), "corrupt");
	faults = is(mk_variant(), "faults");
#ifdef VIRTIO_PCIE
	transitional = is(mk_variant(), "conventional");
#else
	transitional = !is(mk_variant(), "non-transitional");
#endif
	if (!legacy_only && !mk_wait(find_disks, MS))
		mk_printf("mk: disks: unit %d for blk, %d for scsi\n", blk.unit, scsi.unit);
	mk_udi_report();
	if (!functions())
		return;
	if (legacy_only) {
		(void)refused();
		return;
	}
	if (blk.unit < 0 || scsi.unit < 0) {
		mk_fail("a disk is missing");
		return;
	}
	if (faults) {
		broken_devices();
		return;
	}
	if (corrupt) {			/* each must notice on its own */
		(void)serial();
		(void)contents(&blk);
		(void)contents(&scsi);
		(void)rng();
		(void)net();
		return;
	}
	if (!mk_host("running", 0, 0) || !serial() || !contents(&blk) || !blk_write() ||
	    !blk_errors() || !contents(&scsi) || !scsi_refusals() || !rng() || !net() ||
	    !together() || !interrupts())
		return;
	mk_printf("mk: UDI heap %lu bytes\n", mk_udi_heap_used());
	if (unbind_disk(BLK, &blk, "scsimap") && unbind_disk(SCSI, &scsi, "scsimap") &&
	    unbind_rng() && unbind_net() && unbind_serial())
		(void)mk_host("unbound", 0, 0);
	mk_printf("mk: UDI heap %lu bytes\n", mk_udi_heap_used());
}

#ifdef VIRTIO_PCIE
MK_GROUP = { .name = "virtio-pcie", .test = test };
#else
MK_GROUP = { .name = "virtio-transitional", .test = test, .setup = setup, .skip = skip };
#endif
