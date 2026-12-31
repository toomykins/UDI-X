/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Two RTL8029 cards through the Acess2 NE2000 driver and the network mapper.
 * See ../tulip/nictest.h. */
#define UDI_VERSION	0x101
#define UDI_NIC_VERSION	0x101
#include <udi.h>
#include <udi_nic.h>
#include "nictest.h"

#define CMD		0x00
#define ISR		0x07		/* page 0 */
#define RSAR		0x08		/* two bytes */
#define RBCR		0x0A		/* two bytes */
#define IMR		0x0F
#define PAR		0x01		/* page 1, six bytes */
#define CURR		0x07
#define DATA		0x10
#define FIRST		0x40		/* the receive ring, in pages of 256 bytes */
#define PAGES		0x40
#define FRAME		6		/* pages for 1514 bytes */
#define FIT		10		/* such frames in the ring */

const char *nic_driver = "ne2000";
mk_u8 user_mac[6] = { 0x52, 0x54, 0, 0x80, 0x29, 0x0A };
mk_u8 wire_mac[6] = { 0x52, 0x54, 0, 0x80, 0x29, 0x0B };
mk_u8 host_mac[6] = { 0x52, 0x54, 0, 0x80, 0x29, 0xFE };
const mk_pci_dev_t *user_pci, *wire_pci;

static mk_u16 port;			/* wire's, for looking behind the driver */

/* The driver leaves page 0 selected, and UDI does not run meanwhile. */
static mk_u8
page1(int reg)
{
	mk_u8 cmd = mk_inb(port + CMD), v;

	mk_outb(port + CMD, (mk_u8)(0x60 | (cmd & 3)));
	v = mk_inb((mk_u16)(port + reg));
	mk_outb(port + CMD, cmd);
	return v;
}

/* Frames below the Ethernet minimum, and above the maximum. */
static int
odd_lengths(void)
{
	static const mk_u16 lens[] = { 16, 17, 42, 59, 16 };
	struct net_info a, b;
	unsigned k;

	if (net_info(wire, &a) != 0)
		return mk_fail("odd lengths: no statistics");
	for (k = 0; k < sizeof lens / sizeof lens[0]; k++)
		if (!send_test(100 + k, lens[k]))
			return 0;
	if (!mk_host("odd lengths", 0, 0) || !expect("odd lengths", 1, 42) ||
	    !expect("odd lengths", 2, 1518) || !expect("odd lengths", 5, 60))
		return 0;
	if (net_info(wire, &b) != 0 || b.rx - a.rx != 3 || b.rx_errors - a.rx_errors != 2)
		return mk_fail("odd lengths: %lu frames, %lu errors", b.rx - a.rx,
			       b.rx_errors - a.rx_errors);
	return mk_pass("wire: short frames both ways, 1519 and 2000 bytes dropped and counted");
}

/* Nothing takes frames until the ring is full. The chip then drops them. */
static int
overflow(void)
{
	unsigned k, start, now = 0;
	mk_u64 end;

	mk_udi_run(20);
	if (!mk_host("burst", 0, 0))
		return 0;
	start = page1(CURR);
	for (end = mk_ticks + MS; now != FIT * FRAME; mk_idle()) {
		now = (page1(CURR) - start + PAGES) % PAGES;	/* UDI stands still */
		if (mk_ticks > end)
			return mk_fail("overflow: %u pages in the ring", now);
	}
	for (end = mk_ticks + 300; mk_ticks < end;)
		mk_idle();
	for (k = 0; k < FIT; k++)
		if (!expect("overflow", k, 1514))
			return 0;
	return exchange("overflow") &&
	       mk_pass("wire: %d frames kept when the ring is full, then it goes on", FIT);
}

static int
address_is(const mk_u8 *mac)
{
	mk_u8 now[6];
	int k;

	for (k = 0; k < 6; k++)
		now[k] = page1(PAR + k);
	return memcmp(now, mac, 6) == 0 || mk_fail("station address in the chip: %02x:...:%02x",
						    now[0], now[5]);
}

static int
filter(void)
{
	static const mk_u8 group1[6] = { 0x01, 0x00, 0x5E, 0x00, 0x00, 0x01 };
	static const mk_u8 bad[2][6] = { { 1, 2, 3, 4, 5, 6 }, { 0 } };
	mk_u8 list[2][6], other[6];

	memcpy(list[0], group1, 6);
	memcpy(list[1], group1, 6);
	memcpy(other, wire_mac, 6);
	other[5] = 0x77;
	/* one changed address, then the complete list */
	if (!filtered("normal", 0x25) ||
	    !control(UDI_NIC_ADD_MULTI, list[0], 2, 1, UDI_OK) ||
	    !filtered("one group", 0x2D) ||
	    !control(UDI_NIC_ALLMULTI_ON, 0, 0, 0, UDI_OK) ||
	    !filtered("all groups", 0x3D) ||
	    !control(UDI_NIC_PROMISC_ON, 0, 0, 0, UDI_OK) ||
	    !filtered("promiscuous", 0x3F) ||
	    !control(UDI_NIC_HW_RESET, 0, 0, 0, UDI_OK) ||
	    !filtered("promiscuous after a reset", 0x3F) ||
	    !control(UDI_NIC_ALLMULTI_OFF, 0, 0, 0, UDI_OK) ||
	    !control(UDI_NIC_PROMISC_OFF, 0, 0, 0, UDI_OK) ||
	    !filtered("one group again", 0x2D) ||
	    !control(UDI_NIC_DEL_MULTI, list[0], 1, 1, UDI_OK) ||
	    !filtered("no group", 0x25))
		return 0;
	/* QEMU's model compares frames with the PROM, not with these registers. */
	if (!address_is(wire_mac) ||
	    !control(UDI_NIC_SET_CURR_MAC, other, 1, 0, UDI_OK) || !address_is(other) ||
	    !address(UDI_NIC_GET_CURR_MAC, other) ||
	    !address(UDI_NIC_GET_FACT_MAC, wire_mac) ||
	    !control(UDI_NIC_SET_CURR_MAC, bad[0], 1, 0, UDI_STAT_NOT_UNDERSTOOD) ||
	    !control(UDI_NIC_SET_CURR_MAC, bad[1], 1, 0, UDI_STAT_NOT_UNDERSTOOD) ||
	    !control(UDI_NIC_SET_CURR_MAC, wire_mac, 1, 0, UDI_OK) || !address_is(wire_mac))
		return 0;
	return mk_pass("wire: receive filter in seven states, station address registers");
}

/* ---- faults, made behind the driver's back --------------------------------------- */

/* Change the header of a frame in the ring before the driver sees it: the frame
 * must be dropped. next is relative to the frame's own page if below 0x100. */
static int
bad_header(mk_u8 status, int next, mk_u16 count)
{
	struct net_info a, b;
	mk_u64 end = mk_ticks + MS;
	mk_u8 page;

	mk_udi_run(20);
	if (net_info(wire, &a) != 0 || !mk_host("one frame", 0, 0))
		return 0;
	page = page1(CURR);
	while (page1(CURR) == page) {			/* UDI stands still */
		if (mk_ticks > end)
			return mk_fail("bad header: no frame came");
		mk_idle();
	}
	if (next < 0x100)
		next = FIRST + (page - FIRST + next) % PAGES;
	mk_outb(port + RBCR, 4);
	mk_outb(port + RBCR + 1, 0);
	mk_outb(port + RSAR, 0);
	mk_outb(port + RSAR + 1, page);
	mk_outb(port + CMD, 0x12);
	mk_outw(port + DATA, (mk_u16)(status | (next & 0xFF) << 8));
	mk_outw(port + DATA, count);
	mk_outb(port + CMD, 0x22);
	mk_outb(port + ISR, 0x40);
	if (receive(100))
		return mk_fail("bad header %x %x %x: frame delivered", status, next, count);
	if (net_info(wire, &b) != 0 || b.rx != a.rx || b.rx_errors - a.rx_errors != 1)
		return mk_fail("bad header %x %x %x: %lu frames, %lu errors", status, next,
			       count, b.rx - a.rx, b.rx_errors - a.rx_errors);
	return exchange("bad header");
}

static int
bad_headers(void)
{
	return bad_header(0, 1, 64) &&			/* not a good frame */
	       bad_header(1, 0, 64) &&			/* followed by itself */
	       bad_header(1, 0x13F, 64) &&		/* next page outside the ring */
	       bad_header(1, 0x180, 64) &&
	       bad_header(1, 1, 3) &&			/* shorter than a header */
	       bad_header(1, 1, 0xFFFF) &&		/* longer than the ring */
	       bad_header(1, 1, 1523) &&
	       mk_pass("wire: seven kinds of bad receive header, each frame dropped");
}

/* Without interrupts a received frame waits for the driver's timer, and a frame
 * that has been sent looks like one that has not. */
static int
lost_interrupts(void)
{
	mk_u64 end = mk_ticks + 15000, irqs = mk_irq_count(wire_pci->irq);
	struct net_info a, b;

	if (net_info(wire, &a) != 0)
		return 0;
	mk_outb(port + IMR, 0);
	if (!exchange("lost interrupts"))
		return 0;
	if (mk_irq_count(wire_pci->irq) != irqs)
		return mk_fail("lost interrupts: one came");
	do {
		mk_udi_run(20);
		if (net_info(wire, &b) != 0)
			return mk_fail("lost interrupts: no statistics");
	} while (b.tx_errors == a.tx_errors && mk_ticks < end);
	if (b.tx_errors - a.tx_errors != 1)
		return mk_fail("lost interrupts: %lu errors", b.tx_errors - a.tx_errors);
	if (!all_blocks("lost interrupts", (int)nic_blocks) || !exchange("restarted"))
		return 0;
	if (mk_irq_count(wire_pci->irq) == irqs)
		return mk_fail("lost interrupts: still none");
	return mk_pass("wire: frames without interrupts, then the card is restarted");
}

/* Stopped, and the frames that keep coming do not reach the ring. */
static int
off(const char *what)
{
	mk_u8 cmd = mk_inb(port + CMD), page = page1(CURR);
	mk_u64 end;

	for (end = mk_ticks + 50; mk_ticks < end;)
		mk_idle();
	return ((cmd & 3) == 1 && page1(CURR) == page) ||
	       mk_fail("%s: command %02x, page %02x, then %02x", what, cmd, page, page1(CURR));
}

static int
gone(void)
{
	return (mk_inb(port + CMD) == 0xFF && mk_inb(port + ISR) == 0xFF) ||
	       (!mk_inb(port + CMD) && !mk_inb(port + ISR));
}

static void
test(void)
{
	mk_udi_report();
	wire_pci = mk_pci_by_id(0x10EC, 0x8029, 0);
	user_pci = mk_pci_by_id(0x10EC, 0x8029, 1);
	if (!wire_pci || !user_pci) {
		mk_fail("cards missing");
		return;
	}
	port = (mk_u16)wire_pci->bar[0].base;
	nic_bar = 0x10;
	nic_batch = 8;
	nic_blocks = 4;
	nic_mbps = 10;
	nic_full = 0;
	nic_off = off;
	nic_gone = gone;
	(void)(binding() && user_net() && lengths() && odd_lengths() && overflow() &&
	       duplex() && filter() && bad_headers() && lost_interrupts() && reset() &&
	       down_and_up() && reload() && absent_card() && unbind());
}

MK_GROUP = { .name = "ne2k", .test = test };
