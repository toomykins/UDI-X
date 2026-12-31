/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Three PCnet-PCI II adapters. nic0 talks to QEMU's gateway. nic1 and nic2
 * exchange frames with drive.py, which checks what the guest sends and makes
 * what the guest checks. nic2 uses LANCE descriptors. */
#define UDI_VERSION	0x101
#define UDI_NIC_VERSION	0x101
#include <udi.h>
#include <udi_nic.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_nic.h"
#include "nsr.h"

#define MS	5000UL
#define RING	32		/* receive descriptors, LANCE_NRX */
#define CLIENT	16		/* receive buffers of the client, RX_CBS */
#define PAGES	25		/* DMA pages, LANCE_PAGES */

static const mk_u8 other[6] = { 0x52, 0x54, 0, 0x99, 0x99, 0x99 };
static const mk_u8 group_a[6] = { 1, 0, 0x5E, 0, 0, 1 }, group_b[6] = { 1, 0, 0x5E, 0, 0, 2 };
static const mk_u8 all[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

static int no, nic;			/* the adapter under test: nic<no> */
static mk_u8 mac[6];
static const mk_pci_dev_t *dev;
static mk_u8 frame[2048];
static mk_u32 seed = 100;

/* ---- helpers ----------------------------------------------------------------- */

/* The adapter behind QEMU's -device ...,id=nic<n>. */
static int
use(int n)
{
	no = n;
	dev = mk_pci_find((mk_u32)(5 + n) << 3);
	for (nic = mk_nic_count() - 1; nic >= 0; nic--)
		if (mk_nic_mac(nic, mac) == 0 && mac[0] == 0x52 && mac[5] == n)
			break;
	return (nic >= 0 && dev) || mk_fail("nic%d is not there", n);
}

/* Let UDI do what is due. On a loaded host the time can pass while the guest
 * does not run at all, so also count passes. */
static void
settle(unsigned long ms)
{
	int i;

	mk_udi_run(ms);
	for (i = 0; i < 50; i++)
		mk_udi_poll();
}

static int link_is_up(void) { return mk_nic_link(nic) == 1; }
static int link_is_down(void) { return mk_nic_link(nic) == 0; }

static int
ask(const char *what, const mk_u8 *dst, mk_u32 s, const char *rest)
{
	char line[160];

	udi_snprintf(line, sizeof line, "%s %d %02x%02x%02x%02x%02x%02x %u %s", what, no,
		    dst[0], dst[1], dst[2], dst[3], dst[4], dst[5], s, rest);
	return mk_host(line, 0, 0);
}

/* The next frame's length, or 0 after ms. */
static int
receive(unsigned long ms)
{
	mk_u64 end = mk_ticks + ms;
	int n;

	while ((n = mk_nic_rx(nic, frame, sizeof frame)) == 0 && mk_ticks < end)
		mk_udi_run(1);
	return n;
}

/* Frame i of n: the address and then the stream of its seed. */
static int
check(int got, const mk_u8 *dst, mk_u32 s, int i, int n, int len)
{
	int at;
	mk_u8 want;

	if (got != len)
		return mk_fail("nic%d: frame %d of %d: %d bytes instead of %d", no, i, n, got, len);
	for (at = 0; at < len; at++) {
		want = at < 6 ? dst[at] : mk_pattern(s + (mk_u32)i, (mk_u32)at);
		if (frame[at] != want)
			return mk_fail("nic%d: frame %d of %d, %d bytes: byte %d is %02x, not %02x",
				       no, i, n, len, at, frame[at], want);
	}
	return 1;
}

static int
expect(const mk_u8 *dst, mk_u32 s, int i, int n, int len)
{
	return check(receive(3000), dst, s, i, n, len);
}

/* Send frame. The client may have to wait for a control block. */
static int
transmit(int len)
{
	mk_u64 end = mk_ticks + 3000;
	int r;

	while ((r = mk_nic_tx(nic, frame, (unsigned)len)) == -1 && mk_ticks < end)
		mk_udi_run(1);
	return r == 0 || mk_fail("nic%d: cannot send %d bytes: %d", no, len, r);
}

static int
send(mk_u32 s, int len)
{
	int i;

	for (i = 0; i < len; i++)
		frame[i] = mk_pattern(s, (mk_u32)i);
	return transmit(len);
}

/* The chip's registers, behind the driver's back: its address, CSR and BCR. The
 * driver leaves the number of CSR0 in RAP. */
#define RDP	4
#define RAP	5
#define RESET	6
#define BDP	7

static volatile mk_u32 *
regs(void)
{
	return mk_mmio_map(dev->bar[1].base, 0x20);
}

static volatile mk_u32 *csr0(void) { return regs() + RDP; }

/* Reset the chip under the running driver, and return to 32-bit registers. A
 * mere STOP is not enough: QEMU's chip still sends after that. */
static void
halt(void)
{
	volatile mk_u32 *r = regs();

	(void)r[RESET];
	mk_udelay(10);
	r[RDP] = 0;
}

/* The driver finds that out within a second and starts the chip again. After
 * that, almost a second is left until its next look. */
static int is_on(void) { return (*csr0() & 0x34) == 0x30; }

static int
after_tick(void)
{
	halt();
	return mk_wait(is_on, 3000) || mk_fail("nic%d: CSR0 %x after a reset", no, *csr0());
}

static int
counters(udi_nic_info_cb_t *c, int reset)
{
	unsigned st = nsr_info(nic, c, reset);

	return st == UDI_OK || mk_fail("nic%d: info status %x", no, st);
}

static int
ctrl(unsigned command, void *data, unsigned len, unsigned indicator, unsigned want)
{
	unsigned st = nsr_ctrl(nic, command, data, len, indicator);

	settle(20);			/* the chip restarts after the answer */
	return st == want || mk_fail("nic%d: control %u: status %x, not %x", no, command, st, want);
}

/* One frame each way. */
static int
alive(void)
{
	mk_u32 s = seed;

	seed += 2;
	return send(s, 200) && ask("expect", all, s, "200") &&
	       ask("send", mac, s + 1, "300") && expect(mac, s + 1, 0, 1, 300);
}

/* ---- the gateway ------------------------------------------------------------- */

static const mk_u8 my_ip[4] = { 10, 0, 2, 15 }, gw_ip[4] = { 10, 0, 2, 2 };

static void
checksum(mk_u8 *p, int len, int at)
{
	mk_u32 sum = 0;
	int i;

	p[at] = p[at + 1] = 0;
	for (i = 0; i < len; i += 2)
		sum += (mk_u32)(p[i] << 8 | p[i + 1]);
	sum = (sum & 0xFFFF) + (sum >> 16);
	sum = ~(sum + (sum >> 16));
	p[at] = (mk_u8)(sum >> 8);
	p[at + 1] = (mk_u8)sum;
}

static int
gateway(void)
{
	static const mk_u8 arp[10] = { 8, 6, 0, 1, 8, 0, 6, 4, 0, 1 };
	mk_u8 gw[6];
	int n = 0, i;

	if (!mk_wait(link_is_up, MS))
		return mk_fail("nic0: no link");
	memset(frame, 0, 60);
	memcpy(frame, all, 6);
	memcpy(frame + 6, mac, 6);
	memcpy(frame + 12, arp, 10);
	memcpy(frame + 22, mac, 6);
	memcpy(frame + 28, my_ip, 4);
	memcpy(frame + 38, gw_ip, 4);
	if (!transmit(42) || (n = receive(3000)) < 42 ||
	    memcmp(frame + 12, arp, 9) != 0 || frame[21] != 2 ||
	    memcmp(frame + 28, gw_ip, 4) != 0)
		return mk_fail("nic0: no ARP reply, but %d bytes of type %02x%02x", n,
			       frame[12], frame[13]);
	memcpy(gw, frame + 22, 6);

	memset(frame, 0, 34);
	memcpy(frame, gw, 6);
	memcpy(frame + 6, mac, 6);
	frame[12] = 8;
	frame[14] = 0x45;
	frame[16] = 1000 >> 8;
	frame[17] = 1000 & 0xFF;
	frame[22] = 64;
	frame[23] = 1;
	memcpy(frame + 26, my_ip, 4);
	memcpy(frame + 30, gw_ip, 4);
	checksum(frame + 14, 20, 10);
	for (i = 34; i < 1014; i++)
		frame[i] = mk_pattern(7, (mk_u32)i);
	frame[34] = 8;
	frame[35] = 0;
	checksum(frame + 34, 980, 2);
	if (!transmit(1014) || (n = receive(3000)) != 1014 ||
	    frame[23] != 1 || frame[34] != 0)
		return mk_fail("nic0: no echo reply");
	for (i = 38; i < 1014; i++)
		if (frame[i] != mk_pattern(7, (mk_u32)i))
			return mk_fail("nic0: byte %d of the echo reply is wrong", i);
	return mk_pass("nic0: ARP and an ICMP echo of 1000 bytes with the gateway");
}

/* The interrupts so far. The latest one may still wait for UDI, and then it
 * would serve what happens next as well. */
static mk_u64
interrupts(void)
{
	settle(20);
	return mk_irq_count(dev->irq);
}

/* ---- the checks for nic1 and nic2, in order ---------------------------------- */

static int
addresses(void)
{
	mk_u8 a[6], b[6];

	if (!mk_wait(link_is_up, MS))
		return mk_fail("nic%d: no link", no);
	memset(a, 0, 6);
	memset(b, 0, 6);
	if (!ctrl(UDI_NIC_GET_CURR_MAC, a, 6, 0, UDI_OK) ||
	    !ctrl(UDI_NIC_GET_FACT_MAC, b, 6, 0, UDI_OK))
		return 0;
	if (memcmp(a, mac, 6) != 0 || memcmp(b, mac, 6) != 0)
		return mk_fail("nic%d: wrong MAC address", no);
	return mk_pass("nic%d: %s, link up, MAC address", no, mk_nic_driver(nic));
}

static int
incoming(void)
{
	mk_u64 before = interrupts();

	if (!ask("send", mac, 1, "60 400 1514") || !expect(mac, 1, 0, 3, 60) ||
	    !expect(mac, 1, 1, 3, 400) || !expect(mac, 1, 2, 3, 1514))
		return 0;
	if (mk_irq_count(dev->irq) == before)
		return mk_fail("nic%d: no receive interrupt", no);
	return mk_pass("nic%d: received 60 to 1514 bytes, with interrupts", no);
}

/* This comes after burst(), so that old data would show in the padding. */
static int
outgoing(void)
{
	static const mk_u16 len[] = { 14, 15, 59, 60, 61, 1000, 1513, 1514 };
	mk_u64 before = interrupts();
	unsigned i;

	for (i = 0; i < 8; i++)
		if (!send(10 + i, len[i]))
			return 0;
	if (!ask("expect", all, 10, "14 15 59 60 61 1000 1513 1514"))
		return 0;
	if (mk_irq_count(dev->irq) == before)
		return mk_fail("nic%d: no transmit interrupt", no);
	return mk_pass("nic%d: sent 14 to 1514 bytes, with interrupts", no);
}

/* Both ways at once, eight times, which wraps both rings. A turn has fewer
 * frames than there are receive descriptors: a guest that gets no processor time
 * would lose the others. */
static int
burst(void)
{
	udi_nic_info_cb_t c;
	int turn, i;

	if (!counters(&c, 1))
		return 0;
	for (turn = 0; turn < 8; turn++, seed += 100) {
		for (i = 0; i < 25; i++)
			if (!send(seed + (mk_u32)i, 60 + i * 331 % 1455))
				return 0;
		if (!ask("swap", mac, seed, "25"))
			return 0;
		for (i = 0; i < 25; i++)
			if (!expect(mac, seed + 50, i, 25, 60 + i * 331 % 1455))
				return 0;
	}
	if (!counters(&c, 0))
		return 0;
	if (c.tx_packets != 200 || c.rx_packets != 200 || c.tx_errors || c.rx_errors ||
	    c.tx_discards || c.rx_discards || c.rx_overrun || c.link_mbps != 10)
		return mk_fail("nic%d: counted %u sent, %u received, %u overruns", no,
			       c.tx_packets, c.rx_packets, c.rx_overrun);
	return mk_pass("nic%d: 200 frames each way at the same time, all counted", no);
}

#define OTHER	1
#define A	2
#define B	4
#define OWN	8
#define ALL	16

/* Frames to five addresses, the last one to all. Which ones arrive? */
static int
filter(const char *when, unsigned want)
{
	static const mk_u8 *const to[4] = { other, group_a, group_b, mac };
	unsigned got = 0;
	int i, n;

	if (!ask("filter", mac, seed, ""))
		return 0;
	while (!(got & ALL)) {
		if ((n = receive(3000)) != 60)
			return mk_fail("nic%d: filter %s: %d bytes", no, when, n);
		for (i = 0; i < 4 && memcmp(frame, to[i], 6) != 0; i++)
			;
		if (!check(n, i < 4 ? to[i] : all, seed + (mk_u32)i, 0, 1, 60))
			return 0;
		got |= 1U << i;
	}
	seed += 5;
	return got == want || mk_fail("nic%d: filter %s: %x arrived, not %x", no, when, got, want);
}

/* A request with the changed address first and then the whole set. */
static int
multicast(unsigned command, const mk_u8 *change, const mk_u8 *one, const mk_u8 *two)
{
	mk_u8 set[18];
	unsigned n = 6;

	memcpy(set, change, 6);
	memcpy(set + 6, one, 6);
	n += 6;
	if (two) {
		memcpy(set + 12, two, 6);
		n += 6;
	}
	return ctrl(command, set, n, 1, UDI_OK);
}

static int
filters(void)
{
	mk_u8 a[6];
	int ok;

	ok = filter("at first", OWN | ALL) &&
	     multicast(UDI_NIC_ADD_MULTI, group_a, group_a, 0) &&
	     filter("with A", A | OWN | ALL) &&
	     multicast(UDI_NIC_ADD_MULTI, group_b, group_a, group_b) &&
	     filter("with A and B", A | B | OWN | ALL) &&
	     multicast(UDI_NIC_DEL_MULTI, group_a, group_b, 0) &&
	     filter("with B", B | OWN | ALL) &&
	     ctrl(UDI_NIC_ALLMULTI_ON, 0, 0, 0, UDI_OK) &&
	     filter("with all groups", A | B | OWN | ALL) &&
	     ctrl(UDI_NIC_ALLMULTI_OFF, 0, 0, 0, UDI_OK) &&
	     ctrl(UDI_NIC_PROMISC_ON, 0, 0, 0, UDI_OK) &&
	     filter("off", OTHER | A | B | OWN | ALL) &&
	     ctrl(UDI_NIC_PROMISC_OFF, 0, 0, 0, UDI_OK) &&
	     filter("with B again", B | OWN | ALL);
	if (!ok)
		return 0;
	mk_pass("nic%d: multicast, all-multicast and promiscuous filters", no);

	memcpy(a, other, 6);
	if (!ctrl(UDI_NIC_SET_CURR_MAC, a, 6, 0, UDI_OK) ||
	    !filter("with another MAC", OTHER | B | ALL))
		return 0;
	memcpy(a, group_a, 6);
	if (!ctrl(UDI_NIC_SET_CURR_MAC, a, 6, 0, UDI_STAT_NOT_UNDERSTOOD) ||
	    !ctrl(UDI_NIC_SET_CURR_MAC, a, 5, 0, UDI_STAT_NOT_UNDERSTOOD) ||
	    !ctrl(UDI_NIC_ADD_MULTI, a, 6, 2, UDI_STAT_NOT_UNDERSTOOD) ||
	    !ctrl(UDI_NIC_BAD_RXPKT, 0, 0, 0, UDI_STAT_NOT_SUPPORTED) ||
	    !filter("after refusals", OTHER | B | ALL))
		return 0;
	memcpy(a, mac, 6);
	return ctrl(UDI_NIC_SET_CURR_MAC, a, 6, 0, UDI_OK) &&
	       multicast(UDI_NIC_DEL_MULTI, group_b, mac, 0) &&	/* not a group */
	       ctrl(UDI_NIC_HW_RESET, 0, 0, 0, UDI_OK) &&
	       filter("at last", OWN | ALL) &&
	       mk_pass("nic%d: another MAC address, bad control requests refused", no);
}

/* A frame that needs several receive buffers, between good ones. */
static int
oversize(void)
{
	udi_nic_info_cb_t c;

	if (!counters(&c, 1) || !ask("send", mac, seed, "100 3000 100") ||
	    !expect(mac, seed, 0, 3, 100) || !expect(mac, seed, 2, 3, 100) || !counters(&c, 0))
		return 0;
	seed += 3;
	if (c.rx_packets != 2 || c.rx_errors != 1)
		return mk_fail("nic%d: 3000 bytes: %u received, %u errors", no, c.rx_packets,
			       c.rx_errors);
	return mk_pass("nic%d: a frame of 3000 bytes is one error", no);
}

/* Is frame the one with this seed? */
static int
is_seed(mk_u32 s)
{
	int at;

	for (at = 6; at < 14 && frame[at] == mk_pattern(s, (mk_u32)at); at++)
		;
	return at == 14;
}

/* The same frames, but the chip is restarted before the driver looks at the
 * counter of missed frames, and once more later. Each frame counts once. */
static int
restarted(void)
{
	udi_nic_info_cb_t c;
	int i;

	if (!after_tick() || !counters(&c, 1) || !ask("many", mac, seed, "80"))
		return 0;
	seed += 80;
	settle(300);
	for (i = 1; i < 3; i++) {
		if (!ctrl(UDI_NIC_HW_RESET, 0, 0, 0, UDI_OK))
			return 0;
		settle(1200);
		if (!counters(&c, 0))
			return 0;
		if (c.rx_packets + c.rx_discards + c.rx_overrun != 80 ||
		    c.rx_overrun < 80 - RING - CLIENT)
			return mk_fail("nic%d: 80 frames, %d restarts: %u received, %u discarded, "
				       "%u overruns", no, i, c.rx_packets, c.rx_discards,
				       c.rx_overrun);
	}
	while (receive(200) != 0)
		;
	return alive();
}

/* More frames than anybody has buffers for, and nobody reads them. The client
 * takes the first ones at some time, so the lost ones can be in the middle. */
static int
overrun(void)
{
	udi_nic_info_cb_t c;
	int i, n, kept = 0;

	if (!counters(&c, 1) || !ask("many", mac, seed, "80"))
		return 0;
	settle(1500);			/* for a look at the counter */
	for (i = 0; (n = receive(200)) != 0; i++, kept++) {
		while (i < 80 && !is_seed(seed + (mk_u32)i))
			i++;
		if (!check(n, mac, seed, i, 80, 60))
			return 0;
	}
	seed += 81;
	if (!counters(&c, 0))
		return 0;
	if (kept < RING || kept > RING + CLIENT || c.rx_packets != (unsigned)kept ||
	    c.rx_overrun != (unsigned)(80 - kept))
		return mk_fail("nic%d: %d of 80 frames, %u received, %u overruns", no, kept,
			       c.rx_packets, c.rx_overrun);
	if (!alive() || !restarted())
		return 0;
	return mk_pass("nic%d: %d of 80 unread frames kept, the others counted", no, kept);
}

static int
link(void)
{
	udi_nic_info_cb_t c;
	int i;

	if (!ask("link", all, 0, "off") || !mk_wait(link_is_down, 3000) || !counters(&c, 1) ||
	    c.link_is_active || c.link_mbps != 0)
		return mk_fail("nic%d: link not down", no);
	/* These cannot be sent, which the chip reports in their descriptors. */
	for (i = 0; i < 20; i++)
		if (!send(seed, 100))
			return 0;
	settle(100);
	if (!counters(&c, 0) || c.tx_errors != 20 || c.tx_packets || c.tx_discards)
		return mk_fail("nic%d: no link: %u sent, %u errors, %u discarded", no,
			       c.tx_packets, c.tx_errors, c.tx_discards);
	if (!ask("link", all, 0, "on") || !mk_wait(link_is_up, 3000))
		return mk_fail("nic%d: link not up again", no);
	return alive() && mk_pass("nic%d: link down and up reported, 20 frames failed", no);
}

/* The chip stops by itself. Frames sent now must not be lost,
 * doubled or exchanged. */
static int
stopped(void)
{
	udi_nic_info_cb_t c;
	int i;

	if (!after_tick() || !counters(&c, 1))
		return 0;
	halt();
	for (i = 0; i < 20; i++)
		if (!send(seed + (mk_u32)i, 100))
			return 0;
	settle(20);
	if ((*csr0() & 0x34) != 4)
		return mk_fail("nic%d: the chip did not stop", no);
	if (!ask("copies", all, seed, "20") || !counters(&c, 0))
		return 0;
	seed += 20;
	if (c.tx_packets != 20 || c.tx_discards || (*csr0() & 0x74) != 0x70)
		return mk_fail("nic%d: %u sent after a stop, CSR0 %x", no, c.tx_packets, *csr0());
	return alive() && mk_pass("nic%d: recovers from a stopped chip, all 20 frames sent once", no);
}

/* Without INTx only the look at the chip every second finds the frames. */
static int
no_interrupt(void)
{
	mk_u32 cmd = mk_pci_read(dev->bdf, 4, 2);
	mk_u64 irqs, start;
	int ok;

	mk_pci_write(dev->bdf, 4, 2, cmd | 0x400);
	irqs = interrupts();
	ok = alive();
	irqs = mk_irq_count(dev->irq) - irqs;
	mk_pci_write(dev->bdf, 4, 2, cmd);
	if (!ok)
		return 0;
	if (irqs != 0)
		return mk_fail("nic%d: %lu interrupts without INTx", no, irqs);
	irqs = interrupts();
	start = mk_ticks;
	if (!alive() || !alive() || !alive())
		return 0;
	if (mk_irq_count(dev->irq) == irqs || mk_ticks - start > 900)
		return mk_fail("nic%d: %lu interrupts, %lu ms with INTx back on", no,
			       mk_irq_count(dev->irq) - irqs, mk_ticks - start);
	return mk_pass("nic%d: receives without interrupts, by the timer", no);
}

static int
disabled(void)
{
	udi_nic_info_cb_t c;
	unsigned long heap;
	unsigned st;
	int i;

	if (!after_tick() || !counters(&c, 1))
		return 0;
	halt();					/* so that three frames wait */
	for (i = 0; i < 3; i++)
		if (!send(seed, 100))
			return 0;
	settle(5);
	if ((st = nsr_disable(nic)) != UDI_OK)
		return mk_fail("nic%d: disable status %x", no, st);
	settle(20);
	/* QEMU shows the transmitter as on in a stopped chip. */
	if ((*csr0() & 0x64) != 4 || !counters(&c, 0) || c.interface_is_active ||
	    c.tx_packets != 0 || c.tx_discards != 3)
		return mk_fail("nic%d: disabled with CSR0 %x, %u sent, %u discarded", no,
			       *csr0(), c.tx_packets, c.tx_discards);
	/* They must not be sent later, and nothing comes in meanwhile. */
	if (!ask("send", mac, seed, "60") || (st = nsr_enable(nic)) != UDI_OK)
		return mk_fail("nic%d: enable status %x", no, st);
	if (!mk_wait(link_is_up, 3000) || !alive())
		return mk_fail("nic%d: no traffic after disable and enable", no);
	settle(20);
	heap = mk_udi_heap_used();
	for (i = 0; i < 10; i++)
		if (nsr_disable(nic) != UDI_OK || nsr_enable(nic) != UDI_OK)
			return mk_fail("nic%d: disable and enable %d", no, i);
	if (!mk_wait(link_is_up, 3000) || !alive())
		return mk_fail("nic%d: no traffic after ten times", no);
	settle(20);
	if (mk_udi_heap_used() > heap)
		return mk_fail("nic%d: heap %lu -> %lu", no, heap, mk_udi_heap_used());
	return mk_pass("nic%d: disabled and enabled, waiting frames discarded", no);
}

/* Unread frames in both hands and unsent ones in a stopped chip. */
static int
leave_frames(void)
{
	int i;

	if (!after_tick() || !ask("many", mac, seed, "30"))
		return 0;
	halt();
	for (i = 0; i < 20; i++)
		if (!send(seed, 100))
			return 0;
	settle(5);
	return 1;
}

static int
unbind(int bound)
{
	unsigned long heap;

	if (no != 0 && !leave_frames())
		return 0;
	heap = mk_udi_heap_used();
	if (!mk_unbind("udi_pcnet", MS))
		return mk_fail("nic%d: unbind did not finish", no);
	if (mk_bound("udi_pcnet") != bound || (*csr0() & 0xFFFF) != 4 ||
	    mk_udi_heap_used() + PAGES * MK_PAGE > heap)
		return mk_fail("nic%d: unbind: %d bound, CSR0 %x, heap %lu -> %lu", no,
			       mk_bound("udi_pcnet"), *csr0(), heap, mk_udi_heap_used());
	return mk_pass("nic%d: unbound%s", no, no ? " with 30 frames unread and 20 unsent" : "");
}

static unsigned long unloaded;		/* heap without nic2's driver */

/* The same by unloading the driver, and nothing may be left in the heap. First
 * the idle driver, which has all of the client's receive buffers. */
static int
unload(void)
{
	int busy;

	for (busy = 0; busy < 2; busy++) {
		if (busy && !leave_frames())
			return 0;
		if (!busy)
			settle(20);		/* the client returns its last buffer */
		nsr_unload("udi_pcnet16");
		settle(20);
		if (mk_bound("udi_pcnet16") || (*csr0() & 0xFFFF) != 4 ||
		    mk_udi_heap_used() != unloaded)
			return mk_fail("nic2: unload %d: %d bound, CSR0 %x, heap %lu instead of %lu",
				       busy, mk_bound("udi_pcnet16"), *csr0(),
				       mk_udi_heap_used(), unloaded);
		if (!busy && (nsr_load("udi_pcnet16") != UDI_OK || !use(2) ||
			      !mk_wait(link_is_up, MS) || !alive()))
			return mk_fail("nic2: not loaded again");
	}
	return mk_pass("nic2: unloaded with 30 frames unread and 20 unsent, nothing leaked");
}

/* Load the driver while nic2, its only chip, cannot work. The environment does
 * not free the region of a driver that fails its bind inside a deferred
 * allocation callback: 2.6 KiB each time. More would be the driver's leak. */
#define REGION	3000

static int
refused(const char *what, unsigned want)
{
	unsigned long heap;
	unsigned st;
	int i;

	for (i = 0; i < 3; i++) {
		heap = mk_udi_heap_used();
		st = nsr_load("udi_pcnet16");
		settle(20);
		if (st != want || mk_bound("udi_pcnet16") || mk_udi_heap_used() > heap + REGION)
			return mk_fail("nic2 with %s: status %x, %d bound, heap %lu -> %lu",
				       what, st, mk_bound("udi_pcnet16"), heap,
				       mk_udi_heap_used());
	}
	return 1;
}

/* Write to the address PROM, which BCR2 protects. */
static int
set_address(mk_u32 low)
{
	volatile mk_u32 *r = regs();
	mk_u32 bcr2;

	r[RAP] = 2;
	bcr2 = r[BDP];
	r[BDP] = bcr2 | 0x100;
	r[0] = low;
	r[BDP] = bcr2;
	r[RAP] = 0;
	return r[0] == low || mk_fail("nic2: the address PROM reads %x", r[0]);
}

static int
refusals(void)
{
	mk_u32 address = regs()[0], bar = mk_pci_read(dev->bdf, 0x14, 4);

	nsr_unload("udi_pcnet16");
	settle(20);
	if (!set_address(address | 1) ||
	    !refused("a multicast address", UDI_STAT_HW_PROBLEM) || !set_address(address))
		return 0;
	mk_pci_write(dev->bdf, 0x14, 4, bar + 0x100000);
	if (!refused("its registers elsewhere", UDI_STAT_CANNOT_BIND))
		return 0;
	mk_pci_write(dev->bdf, 0x14, 4, bar);
	unloaded = mk_udi_heap_used();
	if (nsr_load("udi_pcnet16") != UDI_OK || mk_bound("udi_pcnet16") != 1)
		return mk_fail("nic2: the driver does not load again");
	return use(2) && mk_wait(link_is_up, MS) && alive() &&
	       mk_pass("nic2: refused without address or registers, then bound again");
}

static int
all_checks(int n)
{
	return use(n) && addresses() && incoming() && burst() && outgoing() && filters() &&
	       oversize() && overrun() && link() && stopped() && no_interrupt() && disabled();
}

static void
test(void)
{
	mk_udi_report();
	if (!use(0) || !gateway() || !all_checks(1) || !all_checks(2))
		return;
	(void)(use(2) && refusals() && unload() && use(0) && unbind(1) &&
	       use(1) && unbind(0) && mk_host("done", 0, 0));
}

MK_GROUP = { .name = "pcnet", .test = test };
