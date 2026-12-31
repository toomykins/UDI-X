/*
 * host/minikernel/kernel/test.c -- what the boot log must show: each
 * device bound, sectors verified on scratch and read-only disks, a
 * packet exchange on every NIC.
 *
 * Disks: run-qemu.sh fills each image so that sector n starts with
 * "MK-UDI-DISK <tag> LBA <n>" and continues with pattern(tag, n, i).  The
 * test reads and checks sectors 0-127 (one 64 KiB transfer, then 8 small
 * ones), writes sectors 100-103 with the "MK-UDI-WRITE" variant, reads
 * them back and flushes. After stress writes the host replays the block
 * choices and checks every sector in the image.
 *
 * NICs (QEMU user networking, gateway 10.0.2.2): ARP for the gateway,
 * then an ICMP echo to it; PASS needs the ARP reply and the echo reply.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "mk.h"
#include "mk_udi.h"
#include "mk_nic.h"
#include "smap_disk.h"
#include "group.h"

static int passes, fails;

static void
result(int ok, const char *what, int n, const char *detail)
{
	mk_printf("%s: %s %d%s%s\n", ok ? "PASS" : "FAIL", what, n,
		  detail ? ": " : "", detail ? detail : "");
	if (ok)
		passes++;
	else
		fails++;
}

/* ------------------------------------------------------------ disks */

static mk_u8
pattern(unsigned tag, mk_u32 lba, unsigned i, int written)
{
	return (mk_u8)((lba * 131 + i * 7 + tag * 17 + (written ? 0x5A : 0)) & 0xFF);
}

static unsigned
make_sector(mk_u8 *s, unsigned tag, mk_u32 lba, int written)
{
	char hdr[64];
	unsigned n, i;

	n = 0;
	{
		/* "MK-UDI-DISK <tag> LBA <lba>\n" */
		const char *p = written ? "MK-UDI-WRITE " : "MK-UDI-DISK ";
		char num[16];
		unsigned k, v;

		while (*p)
			hdr[n++] = *p++;
		for (v = tag, k = 0; ; ) { num[k++] = (char)('0' + v % 10); v /= 10; if (!v) break; }
		while (k) hdr[n++] = num[--k];
		for (p = " LBA "; *p; ) hdr[n++] = *p++;
		for (v = lba, k = 0; ; ) { num[k++] = (char)('0' + v % 10); v /= 10; if (!v) break; }
		while (k) hdr[n++] = num[--k];
		hdr[n++] = '\n';
	}
	memcpy(s, hdr, n);
	for (i = n; i < 512; i++)
		s[i] = pattern(tag, lba, i, written);
	return n;
}

/* The tag is the number after "MK-UDI-DISK " in sector 0. */
static int
disk_tag(const mk_u8 *s)
{
	unsigned i, v = 0;

	if (memcmp(s, "MK-UDI-DISK ", 12) != 0)
		return -1;
	for (i = 12; s[i] >= '0' && s[i] <= '9'; i++)
		v = v * 10 + (s[i] - '0');
	return (int)v;
}

static int
check(const mk_u8 *buf, unsigned tag, mk_u32 lba0, unsigned count, int written)
{
	static mk_u8 want[512];
	unsigned k;

	for (k = 0; k < count; k++) {
		make_sector(want, tag, lba0 + k, written);
		if (memcmp(buf + 512 * k, want, 512) != 0)
			return -(int)(lba0 + k) - 1;
	}
	return 0;
}

static mk_u8 big[65536] __attribute__((aligned(4096)));

int
mk_usb_disk(unsigned unit, unsigned tag)
{
	mk_u32 bs, lo, hi, flags, sense;

	if (smap_info(unit, &bs, &lo, &hi, &flags) != 0 || bs != 512 ||
	    hi || lo != 2048 || !(flags & SMAP_READ_ONLY) ||
	    smap_read(unit, 0, 0, 128, big, &sense) != 128 ||
	    check(big, tag, 0, 128, 0) ||
	    smap_read(unit, lo - 1, 0, 1, big, &sense) != 1 ||
	    check(big, tag, lo - 1, 1, 0) ||
	    smap_read(unit, lo, 0, 1, big, &sense) != -3 ||
	    smap_write(unit, 0, 0, 1, big, &sense) != -5) {
		mk_printf("FAIL: USB disk %u expected tag %u, bounds and write refusal\n",
			  unit, tag);
		return 0;
	}
	mk_printf("PASS: USB disk %u tag %u reads, bounds and write refusal\n", unit, tag);
	return 1;
}

/* Read into big[] with a deadline: -7 if the command is still running. */
static int
timed_read(unsigned unit, mk_u32 lba, unsigned count, mk_u32 *sense)
{
	mk_u64 end = mk_ticks + 5000;
	int r;

	*sense = 0;
	memset(big, 0xEE, sizeof big);
	r = smap_start(unit, SMAP_OP_READ, lba, 0, count, big);
	if (r < 0)
		return r;
	while ((r = smap_poll(unit, sense)) == -7 && mk_ticks < end) {
		mk_udi_poll();
		mk_idle();
	}
	return r;
}

/*
 * One read-only NVMe namespace: every block, both bounds, write refusal.
 * The tag in sector 0 names it and must go with the right capacity.
 */
int
mk_nvme_disk(unsigned unit)
{
	mk_u32 bs, lo, hi, fl, sense, lba;
	unsigned n;
	int tag, r, k;

	if (smap_info(unit, &bs, &lo, &hi, &fl) != 0 || bs != 512 || hi ||
	    fl != SMAP_READ_ONLY) {
		mk_printf("FAIL: NVMe unit %u: no info, block size or flags\n", unit);
		return 0;
	}
	r = timed_read(unit, 0, 1, &sense);
	tag = r == 1 ? disk_tag(big) : -1;
	if (!(tag == 5 && lo == 2048) && !(tag == 6 && lo == 3072)) {
		mk_printf("FAIL: NVMe unit %u: read rc %d sense %x, tag %d with %u blocks\n",
			  unit, r, sense, tag, lo);
		return 0;
	}

	for (lba = 0; lba < lo; lba += n) {
		n = lo - lba < 128 ? lo - lba : 128;
		r = timed_read(unit, lba, n, &sense);
		if (r != (int)n || check(big, (unsigned)tag, lba, n, 0) != 0) {
			mk_printf("FAIL: NVMe tag %d: read LBA %u+%u rc %d sense %x\n",
				  tag, lba, n, r, sense);
			return 0;
		}
	}
	r = timed_read(unit, lo - 1, 1, &sense);
	if (r != 1 || check(big, (unsigned)tag, lo - 1, 1, 0) != 0) {
		mk_printf("FAIL: NVMe tag %d: last block rc %d sense %x\n", tag, r, sense);
		return 0;
	}
	mk_printf("PASS: NVMe tag %d (unit %u): all %u blocks verified, last block alone too\n",
		  tag, unit, lo);

	/* one block past the end, then a transfer straddling the end */
	r = timed_read(unit, lo, 1, &sense);
	k = timed_read(unit, lo - 1, 2, &sense);
	if (r != -3 || k != -3) {
		mk_printf("FAIL: NVMe tag %d: past-end reads rc %d, %d\n", tag, r, k);
		return 0;
	}
	mk_printf("PASS: NVMe tag %d: past-end reads rejected by the mapper\n", tag);

	/* Only an unarmed unit is tried: the mapper refuses without a command. */
	for (k = 0; k < 2; k++) {
		lba = k ? lo - 1 : 0;
		if (smap_info(unit, &bs, &lo, &hi, &fl) != 0 || fl != SMAP_READ_ONLY) {
			mk_printf("FAIL: NVMe tag %d: unit not read-only, no write tried\n", tag);
			return 0;
		}
		make_sector(big, (unsigned)tag, lba, 1);
		r = smap_write(unit, lba, 0, 1, big, &sense);
		if (r != -5) {
			mk_printf("FAIL: NVMe tag %d: write LBA %u rc %d sense %x\n",
				  tag, lba, r, sense);
			return 0;
		}
		r = timed_read(unit, lba, 1, &sense);
		if (r != 1 || check(big, (unsigned)tag, lba, 1, 0) != 0) {
			mk_printf("FAIL: NVMe tag %d: LBA %u after refusal rc %d sense %x\n",
				  tag, lba, r, sense);
			return 0;
		}
	}
	mk_printf("PASS: NVMe tag %d: writes refused by the mapper (unarmed), blocks unchanged\n",
		  tag);
	return tag;
}

static void
disk_test(unsigned unit)
{
	mk_u32 bs, lo, hi, fl, sense = 0;
	char ident[64];
	int tag, r, k;

	if (smap_info(unit, &bs, &lo, &hi, &fl) != 0 || bs != 512) {
		result(0, "disk", (int)unit, "no info / block size not 512");
		return;
	}
	smap_ident(unit, ident, sizeof ident);
	mk_printf("disk %u: \"%s\" %u x %u bytes, flags %x\n", unit, ident, lo, bs, fl);

	r = smap_read(unit, 0, 0, 128, big, &sense);
	tag = disk_tag(big);
	if (r != 128 || tag < 0 || check(big, (unsigned)tag, 0, 128, 0) != 0) {
		mk_printf("FAIL: disk %u: 64 KiB read rc %d sense %x tag %d\n", unit, r, sense, tag);
		fails++;
		return;
	}
	for (k = 0; k < 8; k++) {
		r = smap_read(unit, 8 + 3 * (mk_u32)k, 0, 1 + (mk_u32)k % 3, big, &sense);
		if (r != 1 + k % 3 || check(big, (unsigned)tag, 8 + 3 * (mk_u32)k, 1 + (unsigned)k % 3, 0)) {
			mk_printf("FAIL: disk %u: small read %d rc %d\n", unit, k, r);
			fails++;
			return;
		}
	}
	mk_printf("PASS: disk %u (tag %d): LBA 0-127 read and verified (64 KiB + 8 small reads)\n",
		  unit, tag);
	passes++;

	/* Only the two patterned scratch images can be armed for writes. */
	if ((tag != 1 && tag != 2) || hi || lo != 2048 ||
	    smap_arm_write(unit, lo, hi, ident) != 0) {
		result(0, "disk", (int)unit, "cannot arm scratch disk");
		return;
	}
	for (k = 0; k < 4; k++)
		make_sector(big + 512 * k, (unsigned)tag, 100 + (mk_u32)k, 1);
	r = smap_write(unit, 100, 0, 4, big, &sense);
	if (r != 4) {
		mk_printf("FAIL: disk %u: write LBA 100-103 rc %d sense %x\n", unit, r, sense);
		fails++;
		return;
	}
	memset(big, 0, 4 * 512);
	r = smap_read(unit, 100, 0, 4, big, &sense);
	if (r != 4 || check(big, (unsigned)tag, 100, 4, 1) != 0) {
		mk_printf("FAIL: disk %u: read-back of LBA 100-103 rc %d\n", unit, r);
		fails++;
		return;
	}
	r = smap_flush(unit, &sense);
	if (r) {
		result(0, "disk", (int)unit, "flush failed");
		return;
	}
	mk_printf("PASS: disk %u (tag %d): LBA 100-103 written, read back, flushed (rc %d)\n",
		  unit, tag, r);
	passes++;
}

/* ------------------------------------------------------------- NICs */

static const mk_u8 my_ip[4] = { 10, 0, 2, 15 }, gw_ip[4] = { 10, 0, 2, 2 };

static mk_u16
csum(const mk_u8 *p, unsigned n)
{
	mk_u32 s = 0;

	for (; n > 1; n -= 2, p += 2)
		s += (mk_u32)p[0] << 8 | p[1];
	if (n)
		s += (mk_u32)p[0] << 8;
	while (s >> 16)
		s = (s & 0xFFFF) + (s >> 16);
	return (mk_u16)~s;
}

static unsigned
arp_request(mk_u8 *f, const mk_u8 *mac)
{
	static const mk_u8 hdr[8] = { 0, 1, 8, 0, 6, 4, 0, 1 };

	memset(f, 0xFF, 6);
	memcpy(f + 6, mac, 6);
	f[12] = 0x08; f[13] = 0x06;
	memcpy(f + 14, hdr, 8);
	memcpy(f + 22, mac, 6);
	memcpy(f + 28, my_ip, 4);
	memset(f + 32, 0, 6);
	memcpy(f + 38, gw_ip, 4);
	memset(f + 42, 0, 18);
	return 60;
}

static unsigned
icmp_echo(mk_u8 *f, const mk_u8 *mac, const mk_u8 *gw_mac, mk_u16 id,
	  mk_u16 seq, unsigned plen)
{
	mk_u8 *ip = f + 14, *ic = f + 34;
	mk_u16 c;
	unsigned i;

	memcpy(f, gw_mac, 6);
	memcpy(f + 6, mac, 6);
	f[12] = 0x08; f[13] = 0x00;
	memset(ip, 0, 20);
	ip[0] = 0x45; ip[2] = (mk_u8)((28 + plen) >> 8); ip[3] = (mk_u8)(28 + plen);
	ip[5] = (mk_u8)seq; ip[8] = 64; ip[9] = 1;
	memcpy(ip + 12, my_ip, 4);
	memcpy(ip + 16, gw_ip, 4);
	c = csum(ip, 20); ip[10] = (mk_u8)(c >> 8); ip[11] = (mk_u8)c;
	memset(ic, 0, 8);
	ic[0] = 8; ic[4] = (mk_u8)(id >> 8); ic[5] = (mk_u8)id;
	ic[6] = (mk_u8)(seq >> 8); ic[7] = (mk_u8)seq;
	for (i = 0; i < plen; i++)
		ic[8 + i] = (mk_u8)(seq + i * 3);
	c = csum(ic, 8 + plen); ic[2] = (mk_u8)(c >> 8); ic[3] = (mk_u8)c;
	return 14 + 20 + 8 + plen;
}

static void
nic_test(int nic)
{
	mk_u8 mac[6], gw_mac[6], f[1600];
	mk_u64 end;
	int got_arp = 0, got_echo = 0, r, tries = 0;
	unsigned long tx, rx;

	end = mk_ticks + 5000;
	while (mk_nic_link(nic) != 1 && mk_ticks < end)
		mk_udi_run(10);
	if (mk_nic_mac(nic, mac) != 0 || mk_nic_link(nic) != 1) {
		mk_printf("FAIL: nic %d (%s): no link (state %d)\n", nic,
			  mk_nic_driver(nic), mk_nic_link(nic));
		fails++;
		return;
	}
	mk_printf("nic %d (%s): link up, MAC %02x:%02x:%02x:%02x:%02x:%02x\n",
		  nic, mk_nic_driver(nic), mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

	end = mk_ticks + 4000;
	while (!got_echo && mk_ticks < end) {
		if (tries++ % 50 == 0) {	/* (re)send every ~500 ms */
			unsigned n = got_arp ? icmp_echo(f, mac, gw_mac,
						(mk_u16)(0x4d00 + nic), 1, 32) : arp_request(f, mac);
			r = mk_nic_tx(nic, f, n);
			if (r != 0)
				mk_printf("nic %d: tx rc %d\n", nic, r);
		}
		mk_udi_run(10);
		while ((r = mk_nic_rx(nic, f, sizeof f)) > 0) {
			if (r >= 42 && f[12] == 0x08 && f[13] == 0x06 && f[21] == 2 &&
			    memcmp(f + 28, gw_ip, 4) == 0 && memcmp(f + 32, mac, 6) == 0 &&
			    !got_arp) {
				memcpy(gw_mac, f + 22, 6);
				got_arp = 1;
				tries = 0;
				mk_printf("nic %d: ARP reply: 10.0.2.2 is at %02x:%02x:%02x:%02x:%02x:%02x\n",
					  nic, gw_mac[0], gw_mac[1], gw_mac[2], gw_mac[3], gw_mac[4], gw_mac[5]);
			} else if (r >= 42 && f[12] == 0x08 && f[13] == 0x00 && f[23] == 1 &&
				   f[34] == 0 && memcmp(f + 26, gw_ip, 4) == 0 &&
				   f[38] == 0x4d && f[39] == (mk_u8)nic) {
				got_echo = 1;
				mk_printf("nic %d: ICMP echo reply from 10.0.2.2 (%d bytes)\n", nic, r);
			}
		}
	}
	mk_nic_stats(nic, &tx, &rx);
	if (got_arp && got_echo)
		mk_printf("PASS: nic %d (%s): ARP + ICMP echo exchanged with 10.0.2.2 (tx %lu rx %lu frames)\n",
			  nic, mk_nic_driver(nic), tx, rx);
	else
		mk_printf("FAIL: nic %d (%s): arp %d echo %d (tx %lu rx %lu frames)\n",
			  nic, mk_nic_driver(nic), got_arp, got_echo, tx, rx);
	if (got_arp && got_echo)
		passes++;
	else
		fails++;
}

/* ----------------------------------------------------------- stress */

static mk_u32
rnd(mk_u32 *state, mk_u32 n)
{
	*state = *state * 1103515245U + 12345U;
	return (*state >> 8) % n;
}

/* Random-size writes then read-backs over LBA 200-1999 (64 rounds). */
static void
disk_stress(unsigned unit, unsigned round)
{
	mk_u32 bs, lo, hi, fl, sense, lba, cnt, state;
	int k, r, tag;

	if (smap_info(unit, &bs, &lo, &hi, &fl) != 0 ||
	    smap_read(unit, 0, 0, 1, big, &sense) != 1 ||
	    (tag = disk_tag(big)) < 0)
		goto bad;
	/* Keep each disk reproducible regardless of PCI order or NIC count. */
	if (tag != 1 && tag != 2)
		goto bad;
	state = 12345U * (unsigned)tag + round;
	for (k = 0; k < 64; k++) {
		cnt = 1 + rnd(&state, 128);
		lba = 200 + rnd(&state, 1800 - cnt);
		for (r = 0; r < (int)cnt; r++)
			make_sector(big + 512 * r, (unsigned)tag, lba + (mk_u32)r, 1);
		if (smap_write(unit, lba, 0, cnt, big, &sense) != (int)cnt)
			goto bad;
		memset(big, 0xEE, cnt * 512);
		if (smap_read(unit, lba, 0, cnt, big, &sense) != (int)cnt ||
		    check(big, (unsigned)tag, lba, cnt, 1) != 0)
			goto bad;
	}
	if (smap_flush(unit, &sense) != 0)
		goto bad;
	mk_printf("PASS: disk %u stress: 64 random writes + read-backs of 1-128 blocks\n", unit);
	passes++;
	return;
bad:
	mk_printf("FAIL: disk %u stress\n", unit);
	fails++;
}

/* One echo of plen payload bytes, up to 3 tries: 1 if it came back intact. */
static int
nic_echo(int nic, const mk_u8 *mac, mk_u16 seq, unsigned plen)
{
	static const mk_u8 gw_mac[6] = { 0x52, 0x55, 10, 0, 2, 2 };
	mk_u8 f[1600];
	unsigned n;
	int r, got = 0, attempt;

	for (attempt = 0; attempt < 3 && !got; attempt++) {
		mk_u64 end = mk_ticks + 1000;

		n = icmp_echo(f, mac, gw_mac, (mk_u16)(0x4d00 + nic), seq, plen);
		if (mk_nic_tx(nic, f, n) != 0)
			mk_udi_run(5);
		while (!got && mk_ticks < end) {
			mk_udi_poll();
			while ((r = mk_nic_rx(nic, f, sizeof f)) > 0) {
				unsigned i;

				if (r < 42 + (int)plen || f[23] != 1 || f[34] != 0 ||
				    f[40] != (mk_u8)(seq >> 8) || f[41] != (mk_u8)seq)
					continue;
				for (i = 0; i < plen && f[42 + i] == (mk_u8)(seq + i * 3); i++)
					;
				got = i == plen;
			}
			if (!got)
				mk_idle();
		}
	}
	return got;
}

/* 100 echoes of 0-1400 payload bytes; each must come back intact. */
static void
nic_stress(int nic)
{
	static mk_u32 rng = 12345;
	mk_u8 mac[6];
	int k, ok = 0;

	if (mk_nic_mac(nic, mac) != 0)
		goto out;
	for (k = 0; k < 100; k++)
		ok += nic_echo(nic, mac, (mk_u16)(0x100 + k), rnd(&rng, 1401));
out:
	if (ok == 100) {
		mk_printf("PASS: nic %d (%s) stress: 100/100 echoes of 0-1400 bytes intact\n",
			  nic, mk_nic_driver(nic));
		passes++;
	} else {
		mk_printf("FAIL: nic %d (%s) stress: %d/100 echoes\n", nic, mk_nic_driver(nic), ok);
		fails++;
	}
}

#ifndef MK_STRESS_ROUNDS
#define MK_STRESS_ROUNDS 2
#endif

/* --------------------------------------------------- USB Ethernet */

/*
 * Frame lengths around multiples of the 64-byte bulk packet, where a
 * transfer needs a zero-length packet to end it, and the largest frame.
 * Every echo must be answered on the first try.
 */
static void
usbnet_lengths(int nic)
{
	static const mk_u16 len[] = { 63, 64, 65, 128, 512, 1024, 1472, 1513, 1514 };
	const unsigned count = sizeof len / sizeof len[0];
	unsigned long tx0, tx, rx;
	mk_u8 mac[6];
	unsigned k;

	if (mk_nic_mac(nic, mac) != 0) {
		result(0, "USB nic", nic, "no MAC address");
		return;
	}
	mk_nic_stats(nic, &tx0, &rx);
	for (k = 0; k < count; k++)
		if (!nic_echo(nic, mac, (mk_u16)(0x200 + k), len[k] - 42U)) {
			mk_printf("FAIL: USB nic %d: no intact echo of a %u-byte frame\n",
				  nic, len[k]);
			fails++;
			return;
		}
	mk_nic_stats(nic, &tx, &rx);
	if (tx - tx0 != count) {
		mk_printf("FAIL: USB nic %d: %lu frames sent for %u echoes\n",
			  nic, tx - tx0, count);
		fails++;
		return;
	}
	result(1, "USB nic", nic, "63-1514 byte frames echoed intact without a retry");
}

/* USB Ethernet boot: one usb-net device behind the NEC xHCI controller. */
static int
usbnet_tests(unsigned irq)
{
	mk_u64 end = mk_ticks + 15000, irqs;
	const char *drv;
	int r;

	while (mk_nic_link(0) != 1 && mk_ticks < end)
		mk_udi_run(10);
	mk_udi_run(100);		/* let an unexpected second NIC show up */
	mk_udi_report();
	drv = mk_nic_driver(0);
	if (mk_nic_count() != 1 || strlen(drv) != 8 || memcmp(drv, "udi_cdce", 8) != 0) {
		mk_printf("FAIL: USB Ethernet: %d NIC(s), driver %s, expected one udi_cdce\n",
			  mk_nic_count(), drv);
		return 1;
	}
	result(1, "USB nic", 0, "bound to udi_cdce");

	irqs = irq < 16 ? mk_irq_count((int)irq) : 0;
	nic_test(0);
	if (fails)
		return fails;
	usbnet_lengths(0);
	for (r = 0; r < MK_STRESS_ROUNDS; r++) {
		nic_stress(0);
		mk_udi_run(100);
		mk_printf("mk: UDI heap %lu bytes in use after stress round %d\n",
			  mk_udi_heap_used(), r + 1);
	}
	if (irq >= 16 || mk_irq_count((int)irq) == irqs) {
		mk_printf("FAIL: no USB interrupt on line %u during the traffic\n", irq);
		fails++;
	} else {
		mk_printf("PASS: USB IRQ %u delivered %lu interrupts during the traffic\n",
			  irq, mk_irq_count((int)irq) - irqs);
		passes++;
	}
	mk_printf("MK USBNET RESULT: %d passed, %d failed\n", passes, fails);
	return fails;
}

int
mk_tests(void)
{
	mk_u64 end = mk_ticks + 5000;
	unsigned u, units;
	int i, r;

	if (mk_group())
		return mk_group_run();
	if (mk_ramdisk_boot())
		return mk_ramdisk_tests();
#ifdef __x86_64__
	if (mk_pci_find(MK_ISA_BASE))
		return mk_pc_tests();
#endif
	if (mk_partition_boot())
		return mk_partition_tests();
	if (mk_display_boot())		/* before its virtio keyboard is seen */
		return mk_display_tests();
	if (mk_ata_boot())
		return mk_ata_tests();
	for (i = 0; i < mk_pci_count(); i++) {
		const mk_pci_dev_t *p = mk_pci_dev(i);
		/* The NEC xHCI controller is reserved for the USB Ethernet boot. */
		if (p->vendor == 0x1033 && p->device == 0x0194)
			return usbnet_tests(p->irq);
		if (p->cls == 0x0c && p->sub == 3 &&
		    (p->progif == 0 || p->progif == 0x10 ||
		     p->progif == 0x20 || p->progif == 0x30))
			return mk_usb_tests(p->irq);
		if (p->vendor == MK_VIRTIO_VENDOR && p->device == MK_VIRTIO_INPUT)
			return mk_input_tests();
		/* Transitional and modern virtio RNG device IDs. */
		if (p->vendor == MK_VIRTIO_VENDOR && (p->device == 0x1005 || p->device == 0x1044))
			return mk_rng_tests(p->irq);
		/* Transitional and modern virtio SCSI device IDs. */
		if (p->vendor == MK_VIRTIO_VENDOR && (p->device == 0x1004 || p->device == 0x1048))
			return mk_vioscsi_tests(p->irq);
		/* Transitional and modern virtio console device IDs. */
		if (p->vendor == MK_VIRTIO_VENDOR && (p->device == 0x1003 || p->device == 0x1043))
			return mk_vioserial_tests(p->irq);
		/* QEMU's single-port PCI serial card. */
		if (p->vendor == 0x1b36 && p->device == 0x0002)
			return mk_uart_tests(p);
		if (p->cls == 1 && p->sub == 8 && p->progif == 2)
			return mk_nvme_tests(p->irq);
		if (p->cls == 8 && p->sub == 5)
			return mk_sdcard_tests();
		if (p->cls == 4 && p->sub == 3)
			return mk_hda_tests(p->irq);
	}

	/* let the disks come up (INQUIRY, READ CAPACITY) */
	for (;;) {
		units = smap_units();
		for (u = 0; u < units && smap_ready(u) == 1; u++)
			;
		if ((units > 0 && u == units) || mk_ticks >= end)
			break;
		mk_udi_run(10);
	}
	mk_udi_report();
	mk_printf("mk: %u disk(s), %d NIC(s); UDI heap %lu KiB in use\n",
		  smap_units(), mk_nic_count(), mk_udi_heap_used() / 1024);
	for (u = 0; u < smap_units(); u++)
		disk_test(u);
	for (i = 0; i < mk_nic_count(); i++)
		nic_test(i);
	mk_printf("mk: UDI heap %lu KiB in use after the tests\n", mk_udi_heap_used() / 1024);
	for (r = 0; r < MK_STRESS_ROUNDS; r++) {
		for (u = 0; u < smap_units(); u++)
			disk_stress(u, (unsigned)r);
		for (i = 0; i < mk_nic_count(); i++)
			nic_stress(i);
		mk_udi_run(100);
		mk_printf("mk: UDI heap %lu bytes in use after stress round %d\n",
			  mk_udi_heap_used(), r + 1);
	}
	for (i = 1; i < 16; i++)
		if (mk_irq_count(i))
			mk_printf("mk: IRQ %d: %lu interrupts\n", i, mk_irq_count(i));
	mk_printf("MK RESULT: %d passed, %d failed\n", passes, fails);
	return fails;
}
