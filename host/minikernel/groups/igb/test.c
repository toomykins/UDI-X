/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Two igb functions through udi_igb, see run.sh. nsr.c is the client of the
 * one under test and drive.py has the other end of its cable. */
#define UDI_VERSION	0x101
#define UDI_NIC_VERSION	0x101
#include <udi.h>
#include <udi_nic.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_nic.h"
#include "nsr.h"
#include "igb_hw.h"

#define MS		5000UL
#define PAGES		49		/* the driver's DMA pages */
#define RING		63		/* receive buffers the chip has */

static const mk_u8 nic_mac[6] = { 0x52, 0x54, 0x00, 0x1b, 0x00, 0x82 };
static const mk_u8 host_mac[6] = { 0x02, 0, 0, 0, 0xaa, 0x01 };
static const mk_u8 group_mac[6] = { 0x01, 0x00, 0x5e, 0x01, 0xa2, 0x03 };
static const mk_u8 other_mac[6] = { 0x02, 0, 0, 0, 0x82, 0x01 };
/* the frames of drive.py's filter test */
enum { F_NIC = 1, F_STRANGER = 2, F_BROADCAST = 4, F_GROUP = 8, F_OTHER_GROUP = 16,
       F_OTHER_MAC = 32, F_END = 64 };

static const mk_pci_dev_t *nic;
static volatile mk_u32 *regs;
static unsigned tx_number, rx_number;

/* ---- waiting --------------------------------------------------------------------- */

static unsigned wanted;
static int not_enabling(void) { return !nsr.enabling; }
static int ctrl_ready(void) { return !nsr.ctrl_busy; }
static int info_ready(void) { return !nsr.info_busy; }
static int link_up(void) { return nsr.link == 1; }
static int link_down(void) { return nsr.link == 0; }
static int received(void) { return nsr.rx_in - nsr.rx_out >= wanted; }
static int held(void) { return nsr.rx_held >= wanted; }
static int all_idle(void) { return nsr.tx_idle >= wanted; }
/* The ring addresses go only with a reset, which ends all use of the chip. */
static int
chip_off(void)
{
	return !(regs[R_RCTL / 4] & RCTL_EN) && !(regs[R_TCTL / 4] & TCTL_EN) &&
	       !regs[R_IMS / 4] && !regs[R_RDBAL / 4] && !regs[R_TDBAL / 4];
}
static int stalled(void) { return regs[R_TDT / 4] != regs[R_TDH / 4]; }

static int
wait_frames(unsigned n)
{
	wanted = n;
	return mk_wait(received, MS);
}

static int
host(const char *fmt, ...)
{
	char line[40];
	__builtin_va_list ap;

	__builtin_va_start(ap, fmt);
	(void)mk_vsnprintf(line, sizeof line, fmt, ap);
	__builtin_va_end(ap);
	return mk_host(line, 0, 0);
}

/* ---- frames ------------------------------------------------------------------------ */

static unsigned
size(unsigned n)
{
	static const mk_u16 first[] = { 14, 15, 59, 60, 61, 64, 1513, 1514 };

	return n < 8 ? first[n] : 14 + n * 397 % 1501;
}

/* Queue the next n frames without sending them. */
static int
make(unsigned n)
{
	mk_u8 *f;
	unsigned i, len;

	for (; n > 0; n--, tx_number++) {
		if ((f = nsr_tx_room()) == 0)
			return mk_fail("igb: no room for frame %u", tx_number);
		len = size(tx_number);
		memcpy(f, host_mac, 6);
		memcpy(f + 6, nic_mac, 6);
		f[12] = 0x88;
		f[13] = 0xb5;
		for (i = 14; i < len; i++)
			f[i] = mk_pattern(tx_number, i - 14);
		nsr_tx(len);
	}
	return 1;
}

/* Send n frames and let the host compare them. */
static int
transmit(unsigned n)
{
	if (!make(n))
		return 0;
	nsr_tx_go();
	return host("sent %u %u", tx_number - n, n);
}

/* What is wrong with f as frame n of the host? -1: nothing, -2: its length or
 * status, otherwise the first bad byte. */
static int
differs(const nsr_frame_t *f, unsigned n)
{
	unsigned i, len = size(n);
	mk_u8 want;

	if (f->status != 0 || f->match != UDI_NIC_RX_EXACT || f->len != (len < 60 ? 60 : len))
		return -2;
	for (i = 0; i < f->len; i++) {
		want = i < 6 ? nic_mac[i] : i < 12 ? host_mac[i - 6] : i == 12 ? 0x88 :
		       i == 13 ? 0xb5 : i < len ? mk_pattern(n, i - 14) : 0;
		if (f->data[i] != want)
			return (int)i;
	}
	return -1;
}

/* The next n frames in our queue must be the host's, in order. */
static int
compare(const char *what, unsigned n)
{
	nsr_frame_t *f;
	int bad;

	if (!wait_frames(n))
		return mk_fail("igb %s: %u of %u frames", what, nsr.rx_in - nsr.rx_out, n);
	for (; n > 0; n--, rx_number++) {
		f = nsr_rx();
		if ((bad = differs(f, rx_number)) != -1)
			return mk_fail("igb %s: frame %u of %u bytes is wrong at %d (status %x, "
				       "match %u)", what, rx_number, f->len, bad, f->status,
				       f->match);
	}
	return nsr.rx_lost == 0 || mk_fail("igb %s: %u frames lost", what, nsr.rx_lost);
}

/* At most 50 at once: QEMU drops frames that do not fit in the ring. */
static int
receive(const char *what, unsigned n)
{
	unsigned part;

	for (; n > 0; n -= part) {
		part = n < 50 ? n : 50;
		if (!host("send %u %u", rx_number, part) || !compare(what, part))
			return 0;
	}
	return 1;
}

static int
exchange(const char *what)
{
	return transmit(40) && receive(what, 100);
}

static int
ctrl(unsigned command, const void *data, unsigned len, unsigned want)
{
	nsr_ctrl(command, data, len);
	if (!mk_wait(ctrl_ready, MS) || nsr.ctrl_status != want)
		return mk_fail("igb control request %u: status %x, not %x", command,
			       nsr.ctrl_status, want);
	mk_udi_work(20);			/* for the registers */
	return 1;
}

/* ---- the ordinary mapper on the user network ------------------------------------------ */

static mk_u16
checksum(const mk_u8 *p, unsigned n)
{
	mk_u32 sum = 0;
	unsigned i;

	for (i = 0; i < n; i++)
		sum += i & 1 ? p[i] : (mk_u32)p[i] << 8;
	while (sum >> 16)
		sum = (sum & 0xFFFF) + (sum >> 16);
	return (mk_u16)~sum;
}

/* The frame that answers ours: 0 after two seconds. */
static unsigned
answer(mk_u8 *f, unsigned len, unsigned at, unsigned value)
{
	static mk_u8 in[1600];
	mk_u64 end = mk_ticks + 2000;
	int r;

	if (mk_nic_tx(0, f, len) != 0)
		return 0;
	while (mk_ticks < end) {
		while ((r = mk_nic_rx(0, in, sizeof in)) > 0)
			if (in[12] == f[12] && in[13] == f[13] && in[at] == value) {
				memcpy(f, in, (unsigned)r);
				return (unsigned)r;
			}
		mk_udi_run(5);
	}
	return 0;
}

static int
ping(const char *when)
{
	static const mk_u8 arp[] = { 0x08, 0x06, 0, 1, 8, 0, 6, 4, 0, 1 };
	static const mk_u8 ip[] = { 0x08, 0, 0x45, 0, 0x04, 0xb0, 0, 1, 0, 0, 64, 1, 0, 0,
				    10, 0, 2, 15, 10, 0, 2, 2, 8, 0, 0, 0, 0x82, 0x57, 0, 1 };
	static mk_u8 f[1600];
	const unsigned len = 14 + 1200;
	mk_u64 end = mk_ticks + MS;
	mk_u8 mac[6];
	mk_u16 sum;
	unsigned i;

	while (mk_nic_link(0) != 1 && mk_ticks < end)
		mk_udi_run(5);
	if (mk_nic_count() != 1 || mk_nic_link(0) != 1 || mk_nic_mac(0, mac) != 0)
		return mk_fail("igb user network: %d NICs, link %d", mk_nic_count(),
			       mk_nic_link(0));
	memset(f, 0, 60);
	memset(f, 0xff, 6);
	memcpy(f + 6, mac, 6);
	memcpy(f + 12, arp, sizeof arp);
	memcpy(f + 22, mac, 6);
	memcpy(f + 28, ip + 14, 4);
	memcpy(f + 38, ip + 18, 4);
	if (!answer(f, 60, 21, 2) || memcmp(f + 28, ip + 18, 4) != 0)
		return mk_fail("igb user network: no ARP reply");
	memcpy(f, f + 22, 6);
	memcpy(f + 6, mac, 6);
	memcpy(f + 12, ip, sizeof ip);
	for (i = 42; i < len; i++)
		f[i] = mk_pattern(77, i);
	sum = checksum(f + 14, 20);
	f[24] = (mk_u8)(sum >> 8);
	f[25] = (mk_u8)sum;
	sum = checksum(f + 34, len - 34);
	f[36] = (mk_u8)(sum >> 8);
	f[37] = (mk_u8)sum;
	if (answer(f, len, 34, 0) != len)
		return mk_fail("igb user network: no echo");
	for (i = 42; i < len; i++)
		if (f[i] != mk_pattern(77, i))
			return mk_fail("igb user network: byte %u of the echo", i);
	return mk_pass("igb user network %s: ARP and a 1200 byte echo", when);
}

/* ---- the checks, in order ---------------------------------------------------------------- */

static int
enable(void)
{
	mk_u32 irqs = (mk_u32)mk_irq_count(nic->irq);

	if (!nsr.bound || memcmp(nsr.bind_mac, nic_mac, 6) != 0)
		return mk_fail("igb: the test client is not bound");
	if (!ctrl(UDI_NIC_HW_RESET, 0, 0, UDI_STAT_INVALID_STATE))
		return 0;
	nsr_enable();
	if (!mk_wait(not_enabling, MS) || nsr.enable_status != UDI_OK || !mk_wait(link_up, MS))
		return mk_fail("igb enable: status %x, link %d", nsr.enable_status, nsr.link);
	nsr_info();
	if (!mk_wait(info_ready, MS) || !nsr.info.active || !nsr.info.link ||
	    !nsr.info.full || nsr.info.mbps != 1000)
		return mk_fail("igb info: active %d, link %d, full %d, %u Mb/s", nsr.info.active,
			       nsr.info.link, nsr.info.full, nsr.info.mbps);
	if ((mk_u32)mk_irq_count(nic->irq) == irqs)
		return mk_fail("igb enable: no interrupt for the link");
	return mk_pass("igb enabled, link up at 1000 Mb/s full duplex");
}

static int
frames_out(void)
{
	mk_u64 irqs = mk_irq_count(nic->irq);

	/* One frame first. It must not be the timer that notices it. */
	wanted = 31;
	if (!transmit(1) || !mk_wait(all_idle, MS))
		return mk_fail("igb transmit: %u of 31 control blocks back", nsr.tx_idle);
	if (mk_irq_count(nic->irq) == irqs)
		return mk_fail("igb transmit: no interrupt on line %d", nic->irq);
	if (!transmit(200))
		return 0;
	if (!mk_wait(all_idle, MS) || nsr.chains == 0)
		return mk_fail("igb transmit: %u of 31 control blocks back, %u chains",
			       nsr.tx_idle, nsr.chains);
	return mk_pass("igb transmitted 201 frames, %lu interrupts",
		       mk_irq_count(nic->irq) - irqs);
}

static int
frames_in(void)
{
	mk_u64 irqs = mk_irq_count(nic->irq);

	if (!receive("receive", 1))
		return 0;
	if (mk_irq_count(nic->irq) == irqs)
		return mk_fail("igb receive: no interrupt on line %d", nic->irq);
	return receive("receive", 250) && mk_pass("igb received 251 frames, %lu interrupts",
						  mk_irq_count(nic->irq) - irqs);
}

/* Which frames of the host's set pass now? */
static int
passes(const char *mode, unsigned want)
{
	unsigned got = 0, k;
	nsr_frame_t *f;
	mk_u64 end = mk_ticks + MS;

	if (!host("filter"))
		return 0;
	while (!(got & F_END) && mk_ticks < end) {
		mk_udi_run(1);
		while ((f = nsr_rx()) != 0) {
			k = f->data[14];
			if (f->len != 64 || k > 6)
				return mk_fail("igb filter: a frame of %u bytes", f->len);
			got |= 1U << k;
			if ((f->match == UDI_NIC_RX_BROADCAST) != (k == 2 || k == 6))
				return mk_fail("igb filter: frame %u has match %u", k, f->match);
		}
	}
	return got == (want | F_END) ||
	       mk_fail("igb filter, %s: frames %02x, not %02x", mode, got, want | F_END);
}

static int
filters(void)
{
	static mk_u8 many[129 * 6];
	const unsigned base = F_NIC | F_BROADCAST;
	unsigned i;

	for (i = 0; i < 129; i++) {
		memcpy(many + 6 * i, group_mac, 6);
		many[6 * i + 3] = (mk_u8)i;	/* the same place in the table */
	}
	if (!passes("default", base) ||
	    !ctrl(UDI_NIC_ADD_MULTI, group_mac, 6, UDI_OK) ||
	    !passes("one group", base | F_GROUP) ||
	    !ctrl(UDI_NIC_ALLMULTI_ON, 0, 0, UDI_OK) ||
	    !passes("all multicast", base | F_GROUP | F_OTHER_GROUP) ||
	    !ctrl(UDI_NIC_ALLMULTI_OFF, 0, 0, UDI_OK) ||
	    !ctrl(UDI_NIC_PROMISC_ON, 0, 0, UDI_OK) ||
	    !passes("promiscuous", F_END - 1) ||
	    !ctrl(UDI_NIC_PROMISC_OFF, 0, 0, UDI_OK) ||
	    !ctrl(UDI_NIC_ADD_MULTI, many, sizeof many, UDI_OK) ||
	    !passes("129 groups", base | F_GROUP | F_OTHER_GROUP) ||
	    !ctrl(UDI_NIC_DEL_MULTI, 0, 0, UDI_OK) ||
	    !passes("no group", base) ||
	    !ctrl(UDI_NIC_SET_CURR_MAC, group_mac, 6, UDI_STAT_NOT_UNDERSTOOD) ||
	    !ctrl(UDI_NIC_SET_CURR_MAC, other_mac, 6, UDI_OK) ||
	    !passes("another address", F_BROADCAST | F_OTHER_MAC) ||
	    !ctrl(UDI_NIC_GET_CURR_MAC, 0, 0, UDI_OK) ||
	    memcmp(nsr.ctrl_data, other_mac, 6) != 0 ||
	    !ctrl(UDI_NIC_GET_FACT_MAC, 0, 0, UDI_OK) ||
	    memcmp(nsr.ctrl_data, nic_mac, 6) != 0 ||
	    !ctrl(UDI_NIC_SET_CURR_MAC, nic_mac, 6, UDI_OK) ||
	    !ctrl(UDI_NIC_ADD_MULTI, group_mac, 6, UDI_OK) ||
	    !ctrl(UDI_NIC_BAD_RXPKT, 0, 0, UDI_STAT_NOT_SUPPORTED))
		return 0;
	return mk_pass("igb filters: groups, all multicast, promiscuous, address change");
}

static int
too_long(void)
{
	nsr_frame_t *f, *g;

	if (!host("long"))
		return 0;
	if (!wait_frames(2))
		return mk_fail("igb long frames: only %u passed", nsr.rx_in - nsr.rx_out);
	f = nsr_rx();
	g = nsr_rx();
	if (f->len != 1518 || f->data[12] != 0x81 || f->data[1517] != 0x22 ||
	    g->len != 100 || g->data[99] != 0x33 || nsr_rx() != 0)
		return mk_fail("igb long frames: %u and %u bytes passed", f->len, g->len);
	return mk_pass("igb drops frames over the limit, passes a tagged one");
}

static int
bad_sizes(void)
{
	unsigned before;

	nsr_info();
	if (!mk_wait(info_ready, MS) || !nsr_tx_room())
		return mk_fail("igb: no statistics");
	before = nsr.info.tx_discards;
	nsr_tx(0);
	(void)nsr_tx_room();
	nsr_tx(13);
	(void)nsr_tx_room();
	nsr_tx(1515);
	nsr_tx_go();
	mk_udi_work(20);
	nsr_info();
	if (!mk_wait(info_ready, MS) || nsr.info.tx_discards != before + 3 || nsr.tx_idle != 31)
		return mk_fail("igb wrong lengths: %u discarded, %u control blocks",
			       nsr.info.tx_discards - before, nsr.tx_idle);
	return transmit(5) && mk_pass("igb discards frames of 0, 13 and 1515 bytes");
}

/* A client that does not return its control blocks: the driver uses them up,
 * then the frames stay in the ring. */
static int
fill_ring(void)
{
	nsr.hold = 1;
	wanted = NSR_RX_CBS;
	if (!host("send %u %u", rx_number, NSR_RX_CBS) || !mk_wait(held, MS))
		return mk_fail("igb slow client: only %u frames", nsr.rx_held);
	if (!host("send %u %u", rx_number + NSR_RX_CBS, RING))
		return 0;
	mk_udi_work(1200);			/* two ticks */
	return nsr.rx_in - nsr.rx_out == NSR_RX_CBS ||
	       mk_fail("igb slow client: %u frames for %u control blocks",
		       nsr.rx_in - nsr.rx_out, NSR_RX_CBS);
}

static int
slow_client(void)
{
	if (!fill_ring())
		return 0;
	nsr_release();
	return compare("slow client", NSR_RX_CBS + RING) &&
	       mk_pass("igb keeps %u frames for a client that is slow", RING);
}

/* 100 frames too many. Some get lost, the others must be right. */
static int
overrun(void)
{
	unsigned n = NSR_RX_CBS + RING, end = rx_number + n + 100, got = 0;
	nsr_frame_t *f;

	if (!fill_ring() || !host("send %u 100", rx_number + n))
		return 0;
	mk_udi_work(100);
	nsr_release();
	mk_udi_work(1500);
	for (; (f = nsr_rx()) != 0; got++, rx_number++) {
		while (got >= n && rx_number < end && differs(f, rx_number) != -1)
			rx_number++;
		if (rx_number >= end || differs(f, rx_number) != -1)
			return mk_fail("igb overrun: frame %u of those that came is wrong", got);
	}
	if (got < n)
		return mk_fail("igb overrun: %u of the %u frames that fit", got, n);
	rx_number = end;
	return exchange("receive after an overrun") &&
	       mk_pass("igb overrun of the ring, order kept and reception goes on");
}

static int
link(void)
{
	unsigned links = nsr.links;

	if (!host("down") || !mk_wait(link_down, MS))
		return mk_fail("igb: no report that the link is down");
	if (!make(3))
		return 0;
	nsr_tx_go();
	mk_udi_work(100);
	if (nsr.tx_idle != 28)
		return mk_fail("igb: transmits without a link");
	if (!host("up") || !mk_wait(link_up, MS) || nsr.links != links + 2)
		return mk_fail("igb: link is %d after %u reports", nsr.link, nsr.links - links);
	return host("sent %u 3", tx_number - 3) && exchange("receive after a link failure") &&
	       mk_pass("igb link down and up, frames wait for it");
}

static int
no_interrupt(void)
{
	mk_u32 cmd = mk_pci_read(nic->bdf, 4, 2);
	mk_u64 irqs = mk_irq_count(nic->irq);
	int ok;

	mk_pci_write(nic->bdf, 4, 2, cmd | 0x400);
	ok = transmit(5) && receive("receive without INTx", 100);
	irqs = mk_irq_count(nic->irq) - irqs;
	mk_pci_write(nic->bdf, 4, 2, cmd);
	if (!ok)
		return 0;
	if (irqs != 0)
		return mk_fail("igb without INTx: %lu interrupts", irqs);
	return exchange("receive with INTx again") &&
	       mk_pass("igb works by its timer without INTx");
}

/* Switch the transmit queue off behind the driver's back. */
static int
hang(void)
{
	mk_u64 start;

	regs[R_TXDCTL / 4] = regs[R_TXDCTL / 4] & ~(mk_u32)QUEUE_ENABLE;
	if (!make(3))
		return 0;
	nsr_tx_go();
	if (!mk_wait(stalled, MS))
		return mk_fail("igb hang: the queue still runs");
	start = mk_ticks;
	if (!mk_wait(link_down, MS) || !mk_wait(link_up, MS) || nsr.tx_idle != 31)
		return mk_fail("igb hang: link %d, %u control blocks", nsr.link, nsr.tx_idle);
	nsr_info();
	if (!mk_wait(info_ready, MS) || nsr.info.tx_discards != 6)
		return mk_fail("igb hang: %u frames lost", nsr.info.tx_discards);
	start = mk_ticks - start;
	return exchange("receive after a hang") && passes("after a hang", F_NIC | F_BROADCAST |
							   F_GROUP) &&
	       mk_pass("igb resets a transmitter that hangs, after %lu ms", start);
}

static int
hw_reset(void)
{
	return ctrl(UDI_NIC_HW_RESET, 0, 0, UDI_OK) &&
	       (mk_wait(link_down, MS) || mk_fail("igb: no reset")) &&
	       (mk_wait(link_up, MS) || mk_fail("igb: no link after a reset")) &&
	       exchange("receive after a reset") && mk_pass("igb resets on request");
}

static int
restart(void)
{
	unsigned long heap = 0;
	int k;

	for (k = 0; k < 10; k++) {
		nsr_disable();
		if (!mk_wait(chip_off, MS))
			return mk_fail("igb restart %d: the chip is still on", k);
		if (k == 0 && !host("off"))
			return 0;
		nsr_enable();
		if (k == 5) {			/* before it is finished */
			nsr_disable();
			(void)mk_wait(not_enabling, MS);
			nsr_enable();
		}
		if (!mk_wait(not_enabling, MS) || nsr.enable_status != UDI_OK ||
		    !mk_wait(link_up, MS) || nsr.tx_idle != 31)
			return mk_fail("igb restart %d: status %x, link %d, %u control blocks", k,
				       nsr.enable_status, nsr.link, nsr.tx_idle);
		if (k == 1)
			heap = mk_udi_heap_used();
	}
	if (mk_udi_heap_used() != heap)
		return mk_fail("igb restarts: heap %lu -> %lu", heap, mk_udi_heap_used());
	return exchange("receive after restarts") && mk_pass("igb disabled and enabled 10 times");
}

/* The driver tries for the PHY at each tick and has frames on a dead ring. A
 * client that restarts it just then must get everything back. busy_phy() has
 * read SWSM, which has set SMBI, so each try takes 50 ms. */
static int
restart_in_lock(void)
{
	mk_u64 end = mk_ticks + MS;
	int on = 0;

	/* A new cable gives a link without the driver's help. */
	if (!host("down") || !host("up") || !mk_wait(link_up, MS))
		return mk_fail("igb busy PHY: no link from the cable");
	regs[R_TXDCTL / 4] = regs[R_TXDCTL / 4] & ~(mk_u32)QUEUE_ENABLE;
	if (!make(3))
		return 0;
	nsr_tx_go();
	if (!mk_wait(stalled, MS))
		return mk_fail("igb busy PHY: the queue still runs");
	/* A filter change waits while the driver tries. */
	do {
		mk_udi_run(1);
		on = !on;
		nsr_ctrl(on ? UDI_NIC_PROMISC_ON : UDI_NIC_PROMISC_OFF, 0, 0);
		if (!mk_wait(ctrl_ready, MS) || mk_ticks > end)
			return mk_fail("igb busy PHY: the driver does not try again");
	} while (!(regs[R_RCTL / 4] & RCTL_UPE) == !on);
	nsr_disable();
	nsr_enable();
	if (!mk_wait(not_enabling, MS) || nsr.enable_status != UDI_OK)
		return mk_fail("igb busy PHY: status %x", nsr.enable_status);
	regs[R_SWSM / 4] = 0;
	regs[R_SW_FW_SYNC / 4] = 0;
	wanted = 31;
	if (!mk_wait(link_up, MS) || !mk_wait(all_idle, MS))
		return mk_fail("igb busy PHY: link %d, %u of 31 control blocks later", nsr.link,
			       nsr.tx_idle);
	return ctrl(UDI_NIC_PROMISC_OFF, 0, 0, UDI_OK) && exchange("receive after a busy PHY") &&
	       mk_pass("igb waits for the PHY's lock, also when restarted meanwhile");
}

/* The firmware uses the PHY while the driver wants to start it. */
static int
busy_phy(void)
{
	/* A disable has no answer. A reset that is still to come would clear
	 * the firmware's claim. */
	nsr_disable();
	if (!mk_wait(chip_off, MS))
		return mk_fail("igb busy PHY: the chip is still on");
	regs[R_SW_FW_SYNC / 4] = SYNC_PHY(0) << 16;
	nsr_enable();
	mk_udi_work(1700);
	if (nsr.enable_status != UDI_OK || nsr.link == 1 || regs[R_SW_FW_SYNC / 4] !=
	    SYNC_PHY(0) << 16 || (regs[R_SWSM / 4] & SWSM_SWESMBI))
		return mk_fail("igb busy PHY: status %x, link %d, locks %x", nsr.enable_status,
			       nsr.link, regs[R_SW_FW_SYNC / 4]);
	return restart_in_lock();
}

/* Unbind with frames on a dead ring, more in the queue and receive control
 * blocks kept by the client. */
static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();

	regs[R_TXDCTL / 4] = regs[R_TXDCTL / 4] & ~(mk_u32)QUEUE_ENABLE;
	nsr.hold = 1;
	if (!make(3) || !host("filter"))
		return 0;
	nsr_tx_go();
	wanted = 4;
	if (!mk_wait(stalled, MS) || !mk_wait(held, MS) || nsr.tx_idle != 28)
		return mk_fail("igb unbind: %u held, %u idle", nsr.rx_held, nsr.tx_idle);
	if (!mk_unbind("udi_igb", MS))
		return mk_fail("igb unbind did not finish");
	if (!nsr.unbound || mk_bound("udi_igb") != 1 || mk_bound("igbnsr") != 0 ||
	    mk_udi_heap_used() + PAGES * 4096 > heap)
		return mk_fail("igb unbind: %d bound, heap %lu -> %lu", mk_bound("udi_igb"), heap,
			       mk_udi_heap_used());
	return host("off") && mk_pass("igb unbound with frames under way");
}

static int
unbind_user(void)
{
	return (mk_unbind("udi_igb", MS) && mk_bound("udi_igb") == 0 && mk_bound("netmap") == 0) ?
	       mk_pass("igb unbound from the ordinary mapper") :
	       mk_fail("igb: %d still bound", mk_bound("udi_igb"));
}

static void
test(void)
{
	mk_udi_report();
	nic = mk_pci_by_id(0x8086, 0x10c9, 0);
	if (!nic) {
		mk_fail("igb: no device");
		return;
	}
	regs = mk_mmio_map(nic->bar[0].base, 0x20000);
	(void)(ping("shares the line") && enable() && ping("next to an active neighbour") &&
	       frames_out() && frames_in() && filters() && too_long() && bad_sizes() &&
	       slow_client() && overrun() && link() && no_interrupt() && hang() && hw_reset() &&
	       restart() && busy_phy() && unbind() && ping("after its neighbour has left") &&
	       unbind_user() && host("bye"));
}

MK_GROUP = { .name = "igb", .test = test };
