/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's PRO/100 family through udi_i8255x. With one controller, drive.py is
 * the other station: it compares what arrives there and sends the rest. With
 * several, each asks the gateway of its user network. */
#define UDI_VERSION	0x101
#define UDI_NIC_VERSION	0x101
#include <stdarg.h>
#include <udi.h>
#include <udi_nic.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_nic.h"
#include "nicctl.h"

#define VENDOR	0x8086
#define HDR	14
#define MAX	1514
#define RING	32		/* the driver's receive buffers */
#define DMA	(25 * 4096UL)	/* what it allocates for the chip */

static const mk_u16 devices[] = { 0x1229, 0x1209, 0x2449 };
static const mk_u8 host[6] = { 0x02, 0, 0, 0, 0, 0x01 };
static const mk_u8 factory[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x60 };
static const mk_u8 spare[6] = { 0x52, 0x54, 0x00, 0xAB, 0xCD, 0xEF };

static const mk_pci_dev_t *pci;
static mk_u8 f[2048];
static int want_link;

static int linked(void) { return mk_nic_link(0) == want_link; }

static int
link_is(int up, unsigned long ms)
{
	want_link = up;
	return mk_wait(linked, ms);
}

static mk_u64 interrupts(void) { return mk_irq_count(pci->irq); }

static void
command(mk_u16 clear, mk_u16 set)
{
	mk_pci_write(pci->bdf, 4, 2, (mk_pci_read(pci->bdf, 4, 2) & ~(mk_u32)clear) | set);
}
#define PCI_MEMORY	0x002
#define PCI_MASTER	0x004
#define PCI_NO_INTX	0x400

/* ---- frames: a header, then the pattern of a seed ---- */

static int
send(const mk_u8 *from, unsigned seed, unsigned len)
{
	mk_u64 end = mk_ticks + 3000;
	unsigned i;
	int r;

	memcpy(f, host, 6);
	memcpy(f + 6, from, 6);
	f[12] = 0x88;
	f[13] = 0xB5;
	for (i = HDR; i < len; i++)
		f[i] = mk_pattern(seed, i - HDR);
	while ((r = mk_nic_tx(0, f, len)) == -1 && mk_ticks < end)
		mk_udi_run(1);
	return r == 0 || mk_fail("send: frame %u of %u bytes refused: %d", seed, len, r);
}

static int got_length;

static int
got_frame(void)
{
	got_length = mk_nic_rx(0, f, sizeof f);
	return got_length != 0;
}

/* The next frame must be this one. */
static int
receive(const char *what, unsigned k, unsigned seed, unsigned len)
{
	unsigned i;

	if (!mk_wait(got_frame, 3000) || got_length != (int)len)
		return mk_fail("%s: frame %u has %d bytes, not %u", what, k, got_length, len);
	if (memcmp(f + 6, host, 6) != 0 || f[12] != 0x88 || f[13] != 0xB5)
		return mk_fail("%s: frame %u has a wrong header", what, k);
	for (i = HDR; i < len; i++)
		if (f[i] != mk_pattern(seed, i - HDR))
			return mk_fail("%s: frame %u, byte %u is %02x, not %02x", what, k, i,
				       f[i], mk_pattern(seed, i - HDR));
	return 1;
}

static int
nothing(const char *what)
{
	mk_udi_run(100);
	return !got_frame() || mk_fail("%s: unexpected frame of %d bytes", what, got_length);
}

static int
ask(const char *fmt, ...)
{
	char line[40];
	va_list ap;

	va_start(ap, fmt);
	mk_vsnprintf(line, sizeof line, fmt, ap);
	va_end(ap);
	return mk_host(line, 0, 0);
}

/* One frame each way. */
static int
both_ways(const char *what, unsigned seed)
{
	return send(factory, seed, 200) && ask("sent 0 %u 200", seed) &&
	       ask("send %u 300", seed + 1) && receive(what, 0, seed + 1, 300);
}

/* ---- the checks on the wire, in order ---- */

static int
identity(void)
{
	nicctl_info_t info;
	mk_u8 mac[6], now[6], fixed[6];

	if (!link_is(1, 5000) || !nicctl_info(0, &info))
		return mk_fail("identity: link state %d", mk_nic_link(0));
	if (!info.active || !info.link || info.mbps != 100 || !info.full_duplex)
		return mk_fail("identity: active %u, link %u, %u Mb/s, full duplex %u",
			       info.active, info.link, info.mbps, info.full_duplex);
	if (mk_nic_mac(0, mac) != 0 || memcmp(mac, factory, 6) != 0 ||
	    nicctl(0, UDI_NIC_GET_CURR_MAC, 0, now, 6) != UDI_OK ||
	    memcmp(now, factory, 6) != 0 ||
	    nicctl(0, UDI_NIC_GET_FACT_MAC, 0, fixed, 6) != UDI_OK ||
	    memcmp(fixed, factory, 6) != 0)
		return mk_fail("identity: wrong station address");
	return mk_pass("identity: %04x:%04x, station address from the EEPROM, link up",
		       pci->vendor, pci->device);
}

static int
transmit(void)
{
	static const mk_u16 len[] = { 14, 15, 59, 60, 61, 64, 577, 1025, 1513, 1514 };
	mk_u64 before = interrupts();
	unsigned k;

	for (k = 0; k < sizeof len / sizeof len[0]; k++)
		if (!send(factory, 100 + k, len[k]))
			return 0;
	if (!mk_host("sent 0 100 14 15 59 60 61 64 577 1025 1513 1514", 0, 0))
		return 0;
	for (k = 0; k < 40; k++)		/* more than there are slots */
		if (!send(factory, 200 + k, 1500 - k))
			return 0;
	return mk_host("sent 0 200 1500 1499 1498 1497 1496 1495 1494 1493 1492 1491 "
		       "1490 1489 1488 1487 1486 1485 1484 1483 1482 1481 1480 1479 1478 "
		       "1477 1476 1475 1474 1473 1472 1471 1470 1469 1468 1467 1466 1465 "
		       "1464 1463 1462 1461", 0, 0) &&
	       mk_pass("transmit: 50 frames of 14 to 1514 bytes, %lu interrupts",
		       (unsigned long)(interrupts() - before));
}

static int
receives(void)
{
	static const mk_u16 len[] = { 60, 91, 64, 577, 1025, 1513, 1514 };
	mk_u64 before = interrupts();
	nicctl_info_t info;
	unsigned k, round;

	if (!mk_host("send 300 60 91 64 577 1025 1513 1514", 0, 0))
		return 0;
	for (k = 0; k < sizeof len / sizeof len[0]; k++)
		if (!receive("receive", k, 300 + k, len[k]))
			return 0;
	for (round = 0; round < 5; round++) {	/* around the ring */
		if (!mk_host("flood 400 20 700", 0, 0))
			return 0;
		for (k = 0; k < 20; k++)
			if (!receive("receive", k, 400 + k, 700))
				return 0;
	}
	/* A frame that is too long is counted, not delivered. */
	if (!nicctl_info(0, &info) || info.rx_errors != 0 || info.rx_packets != 107)
		return mk_fail("receive: %u frames, %u errors", info.rx_packets, info.rx_errors);
	if (!mk_host("send 500 1518 100", 0, 0) || !receive("receive", 1, 501, 100))
		return 0;
	if (!nicctl_info(0, &info) || info.rx_errors != 1)
		return mk_fail("receive: %u errors for a long frame", info.rx_errors);
	before = interrupts() - before;
	if (before > 108)
		return mk_fail("receive: %lu interrupts for 108 frames", (unsigned long)before);
	return mk_pass("receive: 108 frames of 60 to 1514 bytes and a longer one refused, "
		       "%lu interrupts", (unsigned long)before);
}

/* An event that the driver does not acknowledge would keep the line asserted. */
static int
quiet_line(void)
{
	mk_u64 before = interrupts(), n;
	unsigned k;

	for (k = 0; k < 3; k++) {
		mk_udi_run(700);		/* a round of the driver's timer */
		if (!ask("send %u 100", 600 + k) || !receive("quiet line", k, 600 + k, 100))
			return 0;
	}
	mk_udi_run(100);
	n = interrupts() - before;
	return n >= 1 && n <= 3 ? mk_pass("quiet line: %lu interrupts for 3 frames", (unsigned long)n) :
	       mk_fail("quiet line: %lu interrupts for 3 frames", (unsigned long)n);
}

/* What the host sends, by destination */
#define TO_FACTORY	0x01
#define TO_SPARE	0x02
#define TO_OTHER	0x04
#define TO_ALL		0x08
#define TO_JOINED	0x10
#define TO_FOREIGN	0x20

static int
filter(const char *what, unsigned want)
{
	static unsigned seed = 1000;
	unsigned got = 0, k;

	mk_udi_run(30);			/* the setting reaches the chip */
	seed += 10;
	if (!ask("filter %u", seed))
		return 0;
	do {
		if (!mk_wait(got_frame, 3000) || got_length != 100)
			return mk_fail("filter, %s: the last frame is missing", what);
		for (k = 0; k < 7; k++)
			if (f[14] == mk_pattern(seed + k, 0) && f[15] == mk_pattern(seed + k, 1) &&
			    f[16] == mk_pattern(seed + k, 2))
				break;
		if (k == 7)
			return mk_fail("filter, %s: a frame that was not sent", what);
		got |= 1U << k;
	} while (k != 6);
	got &= 0x3F;
	return got == want || mk_fail("filter, %s: got %02x, not %02x", what, got, want);
}

static int
control(const char *what, unsigned cmd, unsigned indicator, const void *data, unsigned len,
	unsigned want)
{
	mk_u8 copy[512];
	unsigned st;

	memcpy(copy, data, len);
	st = nicctl(0, cmd, indicator, copy, len);
	return st == want || mk_fail("%s: status %x, not %x", what, st, want);
}

static int
filters(void)
{
	/* the first address was there before, says the indicator */
	static const mk_u8 list[12] = { 0x01, 0, 0x5E, 0, 0, 0x7B, 0x01, 0, 0x5E, 0, 1, 2 };
	static mk_u8 many[80 * 6];
	const unsigned normal = TO_FACTORY | TO_ALL;
	unsigned i;

	for (i = 0; i < 80; i++) {
		many[6 * i] = 0x01;
		many[6 * i + 5] = (mk_u8)i;
	}
	return filter("normal", normal) &&
	       control("multicast", UDI_NIC_ADD_MULTI, 1, list, 12, UDI_OK) &&
	       filter("one multicast address", normal | TO_JOINED) &&
	       control("multicast", UDI_NIC_ADD_MULTI, 0, many, 480, UDI_OK) &&
	       filter("80 multicast addresses", normal | TO_JOINED | TO_FOREIGN) &&
	       control("multicast", UDI_NIC_DEL_MULTI, 0, list, 0, UDI_OK) &&
	       filter("no multicast address", normal) &&
	       control("all multicast", UDI_NIC_ALLMULTI_ON, 0, list, 0, UDI_OK) &&
	       filter("all multicast", normal | TO_JOINED | TO_FOREIGN) &&
	       control("all multicast", UDI_NIC_ALLMULTI_OFF, 0, list, 0, UDI_OK) &&
	       filter("all multicast off", normal) &&
	       control("promiscuous", UDI_NIC_PROMISC_ON, 0, list, 0, UDI_OK) &&
	       filter("promiscuous", 0x3F) &&
	       control("promiscuous", UDI_NIC_PROMISC_OFF, 0, list, 0, UDI_OK) &&
	       filter("promiscuous off", normal) &&
	       mk_pass("filter: 8 settings let through the right destinations");
}

static int
new_address(void)
{
	mk_u8 now[6];

	return control("address", UDI_NIC_SET_CURR_MAC, 0, spare, 6, UDI_OK) &&
	       filter("another address", TO_SPARE | TO_ALL) &&
	       send(spare, 20, 80) && mk_host("sent 1 20 80", 0, 0) &&
	       (nicctl(0, UDI_NIC_GET_CURR_MAC, 0, now, 6) == UDI_OK &&
		memcmp(now, spare, 6) == 0 &&
		nicctl(0, UDI_NIC_GET_FACT_MAC, 0, now, 6) == UDI_OK &&
		memcmp(now, factory, 6) == 0 ? 1 : mk_fail("address: not reported back")) &&
	       control("group address", UDI_NIC_SET_CURR_MAC, 0, "\1\0\0\0\0\1", 6,
		       UDI_STAT_NOT_UNDERSTOOD) &&
	       control("short address", UDI_NIC_SET_CURR_MAC, 0, spare, 5,
		       UDI_STAT_NOT_UNDERSTOOD) &&
	       control("unknown command", 0x33, 0, spare, 0, UDI_STAT_NOT_SUPPORTED) &&
	       filter("the same address", TO_SPARE | TO_ALL) &&
	       control("address", UDI_NIC_SET_CURR_MAC, 0, factory, 6, UDI_OK) &&
	       filter("the old address", TO_FACTORY | TO_ALL) &&
	       mk_pass("address: changed, used, and restored; bad requests refused");
}

/* The host sends more than fits while the guest takes nothing. The chip must
 * count the rest, and the first ones must arrive in order. */
static int
overflow(void)
{
	nicctl_info_t a, b;
	unsigned k, i, seen;

	if (!nicctl_info(0, &a) || !mk_host("flood 2000 100 1000", 0, 0))
		return 0;
	mk_udi_run(1500);			/* two dumps of the counters */
	for (k = 0; got_frame(); k++) {
		for (i = HDR; i < 1000 && f[i] == mk_pattern(2000 + k, i - HDR); i++)
			;
		if (got_length != 1000 || i != 1000)
			return mk_fail("overflow: frame %u is not the next one", k);
		mk_udi_run(5);
	}
	seen = k;
	if (!nicctl_info(0, &b))
		return 0;
	if (seen < RING || seen >= 100 || b.rx_discards - a.rx_discards != 100 - seen)
		return mk_fail("overflow: %u of 100 frames arrived, %u counted as lost", seen,
			       b.rx_discards - a.rx_discards);
	return both_ways("overflow", 30) &&
	       mk_pass("overflow: %u frames kept in order, %u counted as lost, then normal",
		       seen, 100 - seen);
}

static int
no_interrupts(void)
{
	mk_u64 before;
	int ok;

	command(0, PCI_NO_INTX);
	before = interrupts();
	ok = both_ways("no interrupts", 40) && both_ways("no interrupts", 42);
	if (ok && interrupts() != before)
		ok = mk_fail("no interrupts: %lu came", (unsigned long)(interrupts() - before));
	command(PCI_NO_INTX, 0);
	if (!ok || !both_ways("interrupts again", 44))
		return 0;
	return interrupts() != before ?
	       mk_pass("no interrupts: frames still pass, by the timer") :
	       mk_fail("no interrupts: none came afterwards");
}

static int
requested_reset(void)
{
	return control("reset", UDI_NIC_HW_RESET, 0, spare, 0, UDI_OK) &&
	       both_ways("reset", 50) && filter("reset", TO_FACTORY | TO_ALL) &&
	       mk_pass("reset: on request, frames pass afterwards");
}

/* Without bus mastering the chip accepts commands and never finishes them. */
static int
transmit_timeout(void)
{
	nicctl_info_t a, b;

	if (!nicctl_info(0, &a))
		return 0;
	command(PCI_MASTER, 0);
	if (!send(factory, 60, 100))
		return 0;
	/* The frame fails, then the setup after the reset. It pauses. */
	if (!link_is(0, 10000)) {
		command(0, PCI_MASTER);
		return mk_fail("timeout: the link stays up");
	}
	command(0, PCI_MASTER);
	if (!link_is(1, 10000))
		return mk_fail("timeout: the link does not come back");
	mk_udi_run(100);
	if (!nicctl_info(0, &b) || b.tx_discards != a.tx_discards + 1 ||
	    b.tx_packets != a.tx_packets)
		return mk_fail("timeout: %u frames lost, %u sent", b.tx_discards - a.tx_discards,
			       b.tx_packets - a.tx_packets);
	return mk_host("silence", 0, 0) && both_ways("timeout", 62) &&
	       mk_pass("timeout: a frame that the chip cannot fetch is given up, then normal");
}

/* The registers disappear, as if the card had been pulled. */
static int
vanished(void)
{
	command(PCI_MEMORY, 0);
	if (!link_is(0, 5000)) {
		command(0, PCI_MEMORY);
		return mk_fail("vanished: the link stays up");
	}
	mk_udi_run(3000);
	command(0, PCI_MEMORY);
	return (link_is(1, 10000) || mk_fail("vanished: the link does not come back")) &&
	       both_ways("vanished", 70) &&
	       mk_pass("vanished: link down without the registers, normal when they return");
}

static int
off_and_on(void)
{
	nicctl_info_t info;
	unsigned long heap = 0;
	int k;

	for (k = 0; k < 4; k++) {
		if (!nicctl_enable(0, 0) || !nicctl_info(0, &info) || info.active || info.link)
			return mk_fail("disable: refused or still active");
		if (!mk_host("send 80 100 100", 0, 0) || !nicctl_enable(0, 1) ||
		    !link_is(1, 5000))
			return mk_fail("enable: refused, or no link");
		if (!nothing("enable") || !both_ways("enable", 82))
			return 0;
		mk_udi_run(50);
		if (k == 0)
			heap = mk_udi_heap_used();
	}
	if (mk_udi_heap_used() != heap)
		return mk_fail("disable: heap %lu -> %lu", heap, mk_udi_heap_used());
	return mk_pass("disable: 4 times, nothing arrives until enabled again");
}

/* The driver leaves while the chip hangs in a list and more frames wait. */
static int
unbind(void)
{
	unsigned long heap;
	unsigned k;

	command(PCI_MASTER, 0);
	for (k = 0; k < 12; k++) {
		if (!send(factory, 90 + k, 400))
			return 0;
		(void)mk_udi_poll();
	}
	mk_udi_run(20);
	heap = mk_udi_heap_used();
	if (!mk_unbind("udi_i8255x", 5000))
		return mk_fail("unbind did not finish");
	command(0, PCI_MASTER);
	if (mk_bound("udi_i8255x") || mk_bound("netmap") || mk_udi_heap_used() + DMA > heap)
		return mk_fail("unbind: %d bound, heap %lu -> %lu", mk_bound("udi_i8255x"),
			       heap, mk_udi_heap_used());
	return mk_host("silence", 0, 0) && mk_host("done", 0, 0) &&
	       mk_pass("unbind: with 12 frames outstanding, memory returned");
}

/* ---- the family ---- */

static const mk_u8 my_ip[4] = { 10, 0, 2, 15 }, gw_ip[4] = { 10, 0, 2, 2 };

static mk_u16
checksum(const mk_u8 *p, unsigned n)
{
	mk_u32 s = 0;

	for (; n > 1; n -= 2, p += 2)
		s += (mk_u32)p[0] << 8 | p[1];
	while (s >> 16)
		s = (s & 0xFFFF) + (s >> 16);
	return (mk_u16)~s;
}

static unsigned
arp(const mk_u8 *mac)
{
	static const mk_u8 head[10] = { 8, 6, 0, 1, 8, 0, 6, 4, 0, 1 };

	memset(f, 0, 60);
	memset(f, 0xFF, 6);
	memcpy(f + 6, mac, 6);
	memcpy(f + 12, head, 10);
	memcpy(f + 22, mac, 6);
	memcpy(f + 28, my_ip, 4);
	memcpy(f + 38, gw_ip, 4);
	return 42;				/* the driver has to pad it */
}

static unsigned
echo(const mk_u8 *mac, const mk_u8 *gw, unsigned n)
{
	mk_u16 c;
	unsigned i;

	memset(f, 0, 42);
	memcpy(f, gw, 6);
	memcpy(f + 6, mac, 6);
	f[12] = 8;
	f[14] = 0x45;
	f[16] = (mk_u8)((28 + n) >> 8);
	f[17] = (mk_u8)(28 + n);
	f[22] = 64;
	f[23] = 1;
	memcpy(f + 26, my_ip, 4);
	memcpy(f + 30, gw_ip, 4);
	c = checksum(f + 14, 20);
	f[24] = (mk_u8)(c >> 8);
	f[25] = (mk_u8)c;
	f[34] = 8;
	f[38] = 0x4D;
	for (i = 0; i < n; i++)
		f[42 + i] = mk_pattern(n, i);
	c = checksum(f + 34, 8 + n);
	f[36] = (mk_u8)(c >> 8);
	f[37] = (mk_u8)c;
	return 42 + n;
}

static int waiting_nic;

static int
got_any(void)
{
	got_length = mk_nic_rx(waiting_nic, f, sizeof f);
	return got_length > 0;
}

/* The device behind this NIC, from the last byte of its address: slots 8 on. */
static const mk_pci_dev_t *
device_of(const mk_u8 *mac)
{
	const mk_pci_dev_t *p;
	unsigned d;
	int n;

	for (d = 0; d < 3; d++)
		for (n = 0; (p = mk_pci_by_id(VENDOR, devices[d], n)) != 0; n++)
			if ((p->bdf >> 3 & 31) == 8U + (mac[5] & 15))
				return p;
	return 0;
}

static int
gateway(int nic)
{
	static const mk_u16 size[2] = { 32, 1400 };
	const mk_pci_dev_t *p;
	mk_u8 mac[6], gw[6];
	mk_u64 before;
	unsigned k, i;
	int up;

	for (k = 0; (up = mk_nic_link(nic)) != 1 && k < 500; k++)
		mk_udi_run(10);
	if (up != 1 || mk_nic_mac(nic, mac) != 0 || (p = device_of(mac)) == 0)
		return mk_fail("NIC %d: no link", nic);
	waiting_nic = nic;
	before = mk_irq_count(p->irq);
	/* The client's transmit half is ready a little after the link. */
	for (k = 0; (up = mk_nic_tx(nic, f, arp(mac))) != 0 && k < 100; k++)
		mk_udi_run(10);
	if (up != 0)
		return mk_fail("NIC %d: frame refused: %d", nic, up);
	if (!mk_wait(got_any, 4000) || f[12] != 8 || f[13] != 6 || f[21] != 2 || memcmp(f, mac, 6) != 0 ||
	    memcmp(f + 28, gw_ip, 4) != 0)
		return mk_fail("NIC %d: no ARP answer", nic);
	memcpy(gw, f + 22, 6);
	for (k = 0; k < 2; k++) {
		if (mk_nic_tx(nic, f, echo(mac, gw, size[k])) != 0 ||
		    !mk_wait(got_any, 4000) || got_length != 42 + size[k] ||
		    f[23] != 1 || f[34] != 0 || f[38] != 0x4D)
			return mk_fail("NIC %d: no echo of %u bytes", nic, size[k]);
		for (i = 0; i < size[k]; i++)
			if (f[42 + i] != mk_pattern(size[k], i))
				return mk_fail("NIC %d: byte %u of the echo", nic, i);
	}
	return mk_pass("%04x:%04x revision %u, line %d: ARP and ICMP echo, %lu interrupts",
		       p->vendor, p->device, mk_pci_read(p->bdf, 8, 1), p->irq,
		       (unsigned long)(mk_irq_count(p->irq) - before));
}

static void
family(void)
{
	int i, n = mk_nic_count(), ok = 1;

	for (i = 0; i < n; i++)
		ok &= gateway(i);
	for (i = 0; ok && i < n; i++)
		if (!mk_unbind("udi_i8255x", 5000)) {
			ok = mk_fail("unbind %d did not finish", i);
			return;
		}
	if (ok && mk_bound("udi_i8255x") == 0)
		mk_pass("all %d unbound, one after the other", n);
}

static void
test(void)
{
	unsigned d;

	mk_udi_report();
	if (mk_word_in(mk_variant(), "early late")) {
		family();
		return;
	}
	for (d = 0; d < 3 && !pci; d++)
		pci = mk_pci_by_id(VENDOR, devices[d], 0);
	if (!pci || mk_nic_count() != 1) {
		mk_fail("%d NICs", mk_nic_count());
		return;
	}
	if (mk_word_in(mk_variant(), "corrupt")) {
		(void)(identity() && receives());
		return;
	}
	(void)(identity() && transmit() && receives() && quiet_line() && filters() && new_address() &&
	       overflow() && no_interrupts() && requested_reset() && transmit_timeout() &&
	       vanished() && off_and_on() && unbind());
}

MK_GROUP = { .name = "i8255x", .test = test };
