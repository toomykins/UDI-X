/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Two vmxnet3 adapters: one with QEMU's gateway, one whose wire ends in
 * drive.py, which compares every byte. */
#define UDI_VERSION	0x101
#define UDI_NIC_VERSION	0x101
#include <udi.h>
#include <udi_nic.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_nic.h"
#include "netctl.h"
#include "vmxnet3_hw.h"

#define MS	5000UL
#define HEADER	16		/* of a test frame: addresses, type, number */
#define DMA_MEMORY (50 * 4096UL)	/* of one adapter */

static const mk_u8 host_mac[6] = { 2, 0, 0, 0, 0, 1 };
static const mk_u8 second_mac[6] = { 2, 0, 0, 0, 0, 0xAA };
static const mk_u8 group_a[6] = { 1, 0, 0x5E, 1, 2, 3 };
static const mk_pci_dev_t *dev[2];
static mk_u8 mac[2][6], frame[2048];
static int gw, wire;			/* the adapters' numbers in mk_nic.h */
static volatile mk_u32 *regs;		/* BAR 1 of the wire's adapter */
static mk_u8 *shared;			/* and its shared area */

static mk_u32
rd32(const mk_u8 *b)
{
	return b[0] | (mk_u32)b[1] << 8 | (mk_u32)b[2] << 16 | (mk_u32)b[3] << 24;
}

/* ---- frames ------------------------------------------------------------- */

static int
send(int nic, const mk_u8 *f, unsigned len)
{
	mk_u64 end = mk_ticks + MS;
	int r;

	while ((r = mk_nic_tx(nic, f, len)) == -1 && mk_ticks < end)
		mk_udi_run(1);
	(void)mk_udi_poll();
	return r == 0;
}

static int
send_numbered(unsigned number, unsigned len, const mk_u8 *src)
{
	unsigned i;

	memcpy(frame, host_mac, 6);
	memcpy(frame + 6, src, 6);
	frame[12] = 0x88; frame[13] = 0xB5;
	frame[14] = (mk_u8)(number >> 8); frame[15] = (mk_u8)number;
	for (i = HEADER; i < len; i++)
		frame[i] = mk_pattern(number, i - HEADER);
	return send(wire, frame, len);
}

/* The next frame's length, or 0 after ms. */
static int
receive(int nic, unsigned long ms)
{
	mk_u64 end = mk_ticks + ms;
	int r;

	while ((r = mk_nic_rx(nic, frame, sizeof frame)) == 0 && mk_ticks < end)
		mk_udi_run(1);
	return r;
}

/* The next frame has to be this one. */
static int
expect(const char *what, unsigned number, unsigned len, const mk_u8 *dst)
{
	unsigned i, at = 0;
	int r = receive(wire, MS);
	mk_u8 b;

	if (r != (int)len)
		return mk_fail("vmxnet3 %s: frame %u: %d bytes instead of %u (number %u)", what,
			       number, r, len, frame[14] << 8 | frame[15]);
	if (memcmp(frame, dst, 6) || memcmp(frame + 6, host_mac, 6))
		return mk_fail("vmxnet3 %s: frame %u: wrong addresses", what, number);
	if (frame[12] == 0x81)
		at = 4;
	if ((frame[at + 14] << 8 | frame[at + 15]) != (int)number)
		return mk_fail("vmxnet3 %s: frame %u instead of %u", what,
			       frame[at + 14] << 8 | frame[at + 15], number);
	for (i = HEADER; i < len - at; i++)
		if (frame[at + i] != (b = mk_pattern(number, i - HEADER)))
			return mk_fail("vmxnet3 %s: frame %u, %u bytes: byte %u is %02x, not %02x",
				       what, number, len, i, frame[at + i], b);
	return 1;
}

static int
host(const char *fmt, const mk_u8 *m)
{
	static const char hex[] = "0123456789abcdef";
	char text[64];
	unsigned n = (unsigned)strlen(fmt), i;

	memcpy(text, fmt, n);
	for (i = 0; i < 6; i++) {
		text[n++] = hex[m[i] >> 4];
		text[n++] = hex[m[i] & 15];
	}
	text[n] = 0;
	return mk_host(text, 0, 0);
}

/* A frame each way. drive.py's ping() is the other side. */
static int
ping(const char *what, unsigned number)
{
	char text[] = "ping 000";

	text[5] = (char)('0' + number / 100);
	text[6] = (char)('0' + number / 10 % 10);
	text[7] = (char)('0' + number % 10);
	return (send_numbered(number, 700, mac[1]) || mk_fail("vmxnet3 %s: not sent", what)) &&
	       mk_host(text, 0, 0) && expect(what, number + 1, 701, mac[1]);
}

static int
info(netinfo_t *n)
{
	int st = netctl_info(wire, n, 0);

	return st == UDI_OK || mk_fail("vmxnet3 statistics: status %x", st);
}

static int
control(unsigned command, void *data, unsigned len)
{
	int st = netctl(wire, command, 0, data, len);

	return st == UDI_OK || mk_fail("vmxnet3 control request %u: status %x", command, st);
}

static int link_is_up(void) { return mk_nic_link(wire) == 1; }
static int link_is_down(void) { return mk_nic_link(wire) == 0; }
static int both_up(void) { return mk_nic_link(0) == 1 && mk_nic_link(1) == 1; }

/* ---- the gateway -------------------------------------------------------- */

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
echo_request(mk_u8 *f, const mk_u8 *to, unsigned seq, unsigned len)
{
	static const mk_u8 ip[20] = { 0x45, 0, 0, 0, 0, 0, 0, 0, 64, 1, 0, 0,
				      10, 0, 2, 15, 10, 0, 2, 2 };
	mk_u8 *ic = f + 34;
	unsigned i;
	mk_u16 c;

	memcpy(f, to, 6);
	memcpy(f + 6, mac[0], 6);
	f[12] = 8; f[13] = 0;
	memcpy(f + 14, ip, 20);
	f[16] = (mk_u8)((28 + len) >> 8); f[17] = (mk_u8)(28 + len);
	c = csum(f + 14, 20);
	f[24] = (mk_u8)(c >> 8); f[25] = (mk_u8)c;
	memset(ic, 0, 8);
	ic[0] = 8; ic[4] = 0x15; ic[5] = 0xAD;
	ic[6] = (mk_u8)(seq >> 8); ic[7] = (mk_u8)seq;
	for (i = 0; i < len; i++)
		ic[8 + i] = mk_pattern(seq, i);
	c = csum(ic, 8 + len);
	ic[2] = (mk_u8)(c >> 8); ic[3] = (mk_u8)c;
	return 42 + len;
}

static int
gateway(void)
{
	static const mk_u8 arp[42] = {
		0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0, 0, 0, 0, 0, 0, 8, 6, 0, 1, 8, 0,
		6, 4, 0, 1, 0, 0, 0, 0, 0, 0, 10, 0, 2, 15, 0, 0, 0, 0, 0, 0, 10, 0, 2, 2
	};
	static mk_u8 request[2048];
	mk_u64 irqs = mk_irq_count(dev[0]->irq);
	mk_u8 to[6];
	unsigned k, n, len;
	int r;

	memcpy(request, arp, 42);
	memcpy(request + 6, mac[0], 6);
	memcpy(request + 22, mac[0], 6);
	if (!send(gw, request, 42) || receive(gw, MS) < 42 || frame[21] != 2 ||
	    memcmp(frame, mac[0], 6))
		return mk_fail("vmxnet3 gateway: no ARP reply");
	memcpy(to, frame + 22, 6);
	for (k = 0; k < 100; k++) {
		n = echo_request(request, to, k, len = k < 99 ? k * 14 : 1472);
		if (!send(gw, request, n))
			return mk_fail("vmxnet3 gateway: echo %u not sent", k);
		do
			r = receive(gw, MS);
		while (r > 0 && (frame[12] != 8 || frame[13] != 0));
		if (r < (int)n || frame[34] != 0 || memcmp(frame + 40, request + 40, 2 + len) ||
		    csum(frame + 34, 8 + len) != 0)
			return mk_fail("vmxnet3 gateway: echo %u of %u bytes: %d bytes back", k,
				       len, r);
	}
	irqs = mk_irq_count(dev[0]->irq) - irqs;
	if (irqs == 0)
		return mk_fail("vmxnet3 gateway: no interrupt");
	return mk_pass("vmxnet3 gateway: ARP and 100 echoes of 0 to 1472 bytes, %lu interrupts",
		       irqs);
}

/* ---- the wire ----------------------------------------------------------- */

static int
transmit(void)
{
	netinfo_t n;
	unsigned k;

	for (k = 0; k < 40; k++)
		if (!send_numbered(k, 16 + k * 1498 / 39, mac[1]))
			return mk_fail("vmxnet3 transmit: frame %u not sent", k);
	if (!mk_host("sent 40 from 0", 0, 0) || !info(&n))
		return 0;
	if (n.tx_packets != 40 || n.tx_errors || n.tx_discards || !n.active || !n.link || !n.mbps)
		return mk_fail("vmxnet3 transmit: %u sent, %u errors, %u dropped, %u Mb/s",
			       n.tx_packets, n.tx_errors, n.tx_discards, n.mbps);
	return mk_pass("vmxnet3 transmit: 40 frames, at %u Mb/s", n.mbps);
}

static int
receives(void)
{
	netinfo_t n;
	unsigned k;

	/* more than the ring holds, so in three parts */
	for (k = 0; k < 90; k++)
		if ((k % 30 == 0 && !mk_host("send 30 more", 0, 0)) ||
		    !expect("receive", 100 + k, 60 + k * 1454 / 89, mac[1]))
			return 0;
	if (!info(&n))
		return 0;
	if (n.rx_packets != 90 || n.rx_errors)
		return mk_fail("vmxnet3 receive: %u frames and %u errors", n.rx_packets,
			       n.rx_errors);
	return mk_pass("vmxnet3 receive: 90 frames of 60 to 1514 bytes");
}

#define OWN	0x01
#define SECOND	0x02
#define OTHER	0x04
#define GROUP_A	0x08
#define GROUP_B	0x10
#define TAGGED	0x20
#define ALL	0x3F

/* drive.py sends a frame to each kind of address, then a broadcast. */
static int
one_of_each(const char *what, unsigned want)
{
	unsigned got = 0, at, number;
	int r;

	if (!mk_host("one of each", 0, 0))
		return 0;
	while ((r = receive(wire, MS)) > 0) {
		at = frame[12] == 0x81 ? 4 : 0;
		number = (unsigned)(frame[at + 14] << 8 | frame[at + 15]);
		if (number == 206)
			return got == want ||
			       mk_fail("vmxnet3 filter, %s: got %02x, not %02x", what, got, want);
		if (number < 200 || number > 205 || r != (number == 205 ? 1518 : 100))
			break;
		got |= 1U << (number - 200);
	}
	return mk_fail("vmxnet3 filter, %s: got %02x, then %d bytes", what, got, r);
}

/* n groups, of which the last is group A */
static int
many_groups(unsigned n)
{
	static mk_u8 list[65 * 6];
	unsigned i;

	for (i = 0; i < n; i++) {
		memcpy(list + 6 * i, group_a, 6);
		list[6 * i + 4] = (mk_u8)(0x80 + n - 1 - i);
	}
	memcpy(list + 6 * (n - 1), group_a, 6);
	return control(UDI_NIC_ADD_MULTI, list, 6 * n);
}

static int
filters(void)
{
	mk_u8 list[12];

	memcpy(list, group_a, 6);		/* not in the new set: index 1 */
	list[5] = 0x77;
	memcpy(list + 6, group_a, 6);
	return one_of_each("plain", OWN | TAGGED) &&
	       many_groups(64) && one_of_each("64 groups", OWN | TAGGED | GROUP_A) &&
	       /* more than the driver's table holds: all of them */
	       many_groups(65) && one_of_each("65 groups", OWN | TAGGED | GROUP_A | GROUP_B) &&
	       netctl(wire, UDI_NIC_ADD_MULTI, 1, list, 12) == UDI_OK &&
	       one_of_each("one group", OWN | TAGGED | GROUP_A) &&
	       control(UDI_NIC_ALLMULTI_ON, 0, 0) &&
	       one_of_each("all groups", OWN | TAGGED | GROUP_A | GROUP_B) &&
	       control(UDI_NIC_ALLMULTI_OFF, 0, 0) && control(UDI_NIC_PROMISC_ON, 0, 0) &&
	       one_of_each("promiscuous", ALL) && control(UDI_NIC_PROMISC_OFF, 0, 0) &&
	       one_of_each("one group again", OWN | TAGGED | GROUP_A) &&
	       control(UDI_NIC_DEL_MULTI, 0, 0) &&
	       one_of_each("no group", OWN | TAGGED) &&
	       mk_pass("vmxnet3 filters: own address, groups, promiscuous, VLAN tag");
}

static int
address(void)
{
	mk_u8 now[6], factory[6], bad[6];
	int st;

	memcpy(now, second_mac, 6);
	memcpy(bad, group_a, 6);
	memset(factory, 0, 6);
	if (!control(UDI_NIC_SET_CURR_MAC, now, 6) || !one_of_each("new address", SECOND) ||
	    !send_numbered(300, 64, second_mac) || !host("send from address ", second_mac))
		return 0;
	st = netctl(wire, UDI_NIC_SET_CURR_MAC, 0, bad, 6);
	memset(now, 0, 6);
	if (!control(UDI_NIC_GET_CURR_MAC, now, 6) || !control(UDI_NIC_GET_FACT_MAC, factory, 6))
		return 0;
	if (st == UDI_OK || memcmp(now, second_mac, 6) || memcmp(factory, mac[1], 6))
		return mk_fail("vmxnet3 address: group address: status %x, now ..%02x, factory ..%02x",
			       st, now[5], factory[5]);
	return control(UDI_NIC_SET_CURR_MAC, factory, 6) &&
	       one_of_each("old address", OWN | TAGGED) &&
	       mk_pass("vmxnet3 address changed and restored, a group address refused");
}

static int
bad_frames(void)
{
	netinfo_t n;

	if (!mk_host("bad frames", 0, 0) || !expect("bad frames", 313, 1514, mac[1]) || !info(&n))
		return 0;
	if (n.rx_errors != 3)
		return mk_fail("vmxnet3 bad frames: %u errors", n.rx_errors);
	return mk_pass("vmxnet3 frames of 1600 to 9000 bytes dropped and counted");
}

/* The driver gets no time while 100 frames arrive. */
static int
overrun(void)
{
	mk_u64 end = mk_ticks + 10000;
	netinfo_t n;
	unsigned k;

	mk_printf("HOST: flood 100 from 400\n");
	while (mk_getc() != '\n')
		if (mk_ticks > end)
			return mk_fail("vmxnet3 overrun: no answer from the host");
	for (k = 0; k < 63; k++)
		if (!expect("overrun", 400 + k, 300, mac[1]))
			return 0;
	if (receive(wire, 100) != 0)
		return mk_fail("vmxnet3 overrun: a frame too many");
	return ping("overrun", 910) && info(&n) &&
	       (n.rx_overrun == 37 || mk_fail("vmxnet3 overrun: %u counted", n.rx_overrun)) &&
	       mk_pass("vmxnet3 overrun: 63 frames kept, 37 counted as lost");
}

/* The shared area starts with a magic number on a page boundary. The last
 * multicast table is still in the one of the wire's adapter. */
static int
find_shared(void)
{
	mk_u8 *p = (mk_u8 *)((unsigned long)frame & ~4095UL);
	mk_u8 *end = (mk_u8 *)(((unsigned long)frame | 0xFFFFFFFUL) + 1);

	for (; p < end; p += 4096)
		if (rd32(p) == DS_MAGIC_VALUE &&
		    memcmp((mk_u8 *)(unsigned long)rd32(p + DS_MCAST), group_a, 6) == 0) {
			shared = p;
			return 1;
		}
	return mk_fail("vmxnet3: shared area not found");
}

/* The device starts to count again whenever the driver starts it. That must
 * not show. */
static int
counted(const char *what)
{
	netinfo_t n;

	return info(&n) && (n.rx_overrun == 37 ||
	       mk_fail("vmxnet3 %s: %u overruns left of 37", what, n.rx_overrun));
}

static int
link(void)
{
	unsigned k;

	if (!mk_host("link down", 0, 0))
		return 0;
	if (!mk_wait(link_is_down, MS))
		return mk_fail("vmxnet3 link: still up");
	for (k = 0; k < 3; k++)
		if (!send_numbered(500 + k, 200, mac[1]))
			return mk_fail("vmxnet3 link: frame not accepted");
	if (!mk_host("link up", 0, 0))
		return 0;
	if (!mk_wait(link_is_up, MS))
		return mk_fail("vmxnet3 link: still down");
	if (!ping("link", 920))
		return 0;
	if (rd32(shared + DS_EVENTS) != 0)
		return mk_fail("vmxnet3 link: events %x not cleared", rd32(shared + DS_EVENTS));
	return mk_pass("vmxnet3 link down and up");
}

static int
disabled(void)
{
	int off = netctl_enable(wire, 0), r, on;

	/* a request that the next start has to carry out */
	if (!mk_host("while disabled", 0, 0) || !control(UDI_NIC_PROMISC_ON, 0, 0))
		return 0;
	on = netctl_enable(wire, 1);
	if (off != UDI_OK || on != UDI_OK || !mk_wait(link_is_up, MS))
		return mk_fail("vmxnet3 disable: status %x, enable: %x", off, on);
	if ((r = receive(wire, 100)) != 0)
		return mk_fail("vmxnet3 disable: %d bytes received", r);
	return ping("enable", 930) && one_of_each("set while disabled", ALL) &&
	       control(UDI_NIC_PROMISC_OFF, 0, 0) && one_of_each("after that", OWN | TAGGED) &&
	       counted("disable") && mk_pass("vmxnet3 disabled and enabled");
}

/* With INTx off in the PCI command register, only the timer can tell. */
static int
no_interrupt(void)
{
	mk_u32 cmd = mk_pci_read(dev[1]->bdf, 4, 2);
	mk_u64 irqs = mk_irq_count(dev[1]->irq);
	int ok;

	mk_pci_write(dev[1]->bdf, 4, 2, cmd | 0x400);
	ok = ping("without INTx", 940);
	irqs = mk_irq_count(dev[1]->irq) - irqs;
	mk_pci_write(dev[1]->bdf, 4, 2, cmd);
	if (!ok)
		return 0;
	return irqs == 0 ? mk_pass("vmxnet3 works without interrupts, by the timer") :
	       mk_fail("vmxnet3 without INTx: %lu interrupts", irqs);
}

/* ---- faults ------------------------------------------------------------- */

static mk_u8 *
queues(void)
{
	return (mk_u8 *)(unsigned long)rd32(shared + DS_QUEUES);
}

static unsigned discards;

static int
dropped(void)
{
	netinfo_t n;

	return netctl_info(wire, &n, 0) == UDI_OK && n.tx_discards != discards;
}

static int
reset_request(void)
{
	return control(UDI_NIC_HW_RESET, 0, 0) && ping("reset", 950) && counted("reset") &&
	       mk_pass("vmxnet3 reset on request");
}

/* Stop the device behind the driver's back. */
static int
stall(void)
{
	mk_u64 start = mk_ticks;
	netinfo_t n;

	if (!info(&n))
		return 0;
	discards = n.tx_discards;
	regs[R_CMD / 4] = (mk_u32)CMD_SET << 16 | SET_QUIESCE;
	if (!send_numbered(800, 100, mac[1]))
		return mk_fail("vmxnet3 stall: frame not accepted");
	if (!mk_wait(dropped, 10000))
		return mk_fail("vmxnet3 stall: not noticed");
	return ping("stall", 960) &&
	       mk_pass("vmxnet3 transmit timeout after %lu ms, then recovered", mk_ticks - start);
}

/* What a device does when it gives up on a queue. QEMU's never does. */
static int
queue_error(void)
{
	mk_u8 *q = queues();

	q[Q_ERROR + 3] = 0x80;
	q[Q_STOPPED] = 1;
	shared[DS_EVENTS] = EV_TXQ_ERROR;
	mk_udi_run(1200);
	if (q[Q_ERROR + 3] != 0)
		return mk_fail("vmxnet3 queue error: no reset");
	return ping("queue error", 970) && mk_pass("vmxnet3 queue error, then recovered");
}

/* A completion that makes no sense, where the driver looks next: the ping
 * after the last reset was the first frame. */
static int
bad_completion(void)
{
	mk_u8 *q = queues() + Q_SIZE;
	mk_u8 *c = (mk_u8 *)(unsigned long)rd32(q + RQ_COMP) + DESC_SIZE;

	if ((c[COMP_GEN_BYTE - DESC_SIZE] & 0x80) == 0 || (c[COMP_GEN_BYTE] & 0x80))
		return mk_fail("vmxnet3 bad completion: not at entry 1");
	c[COMP_INDEX] = 0xFF;
	c[COMP_INDEX + 1] = 0xCF;
	c[COMP_GEN_BYTE] = 0x80;
	mk_udi_run(1200);
	if (c[COMP_GEN_BYTE] & 0x80)
		return mk_fail("vmxnet3 bad completion: no reset");
	return ping("bad completion", 980) && mk_pass("vmxnet3 bad completion, then recovered");
}

/* ---- the end ------------------------------------------------------------ */

static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	mk_u64 irqs;
	unsigned k;

	/* two frames in the ring of a device that does not send them */
	regs[R_CMD / 4] = (mk_u32)CMD_SET << 16 | SET_QUIESCE;
	if (!send_numbered(808, 200, mac[1]) || !send_numbered(809, 200, mac[1]))
		return mk_fail("vmxnet3 unbind: frame not accepted");
	if (!mk_host("link down", 0, 0))
		return 0;
	if (!mk_wait(link_is_down, MS))
		return mk_fail("vmxnet3 unbind: link still up");
	for (k = 0; k < 5; k++)
		if (!send_numbered(810 + k, 200, mac[1]))
			return mk_fail("vmxnet3 unbind: frame not accepted");
	mk_udi_run(10);
	if (!mk_unbind("udi_vmxnet3", MS) || !mk_unbind("udi_vmxnet3", MS))
		return mk_fail("vmxnet3 unbind did not finish");
	if (mk_bound("udi_vmxnet3") || mk_bound("netmap") ||
	    mk_udi_heap_used() + 2 * DMA_MEMORY > heap)
		return mk_fail("vmxnet3 unbind: %d bound, heap %lu -> %lu",
			       mk_bound("udi_vmxnet3"), heap, mk_udi_heap_used());
	/* The link comes back now. A device that still knew the shared area,
	 * which is free memory, would write an event to it. */
	shared[DS_EVENTS] = 0;
	irqs = mk_irq_count(dev[1]->irq);
	if (!mk_host("unbound", 0, 0))
		return 0;
	if (mk_irq_count(dev[1]->irq) != irqs || shared[DS_EVENTS] ||
	    rd32(shared) != DS_MAGIC_VALUE)
		return mk_fail("vmxnet3 unbind: %lu interrupts, events %x",
			       mk_irq_count(dev[1]->irq) - irqs, shared[DS_EVENTS]);
	return mk_pass("vmxnet3 unbound twice, once with 7 frames waiting, %lu interrupts on the line",
		       irqs);
}

static void
test(void)
{
	static const mk_u8 want[6] = { 0x52, 0x54, 0, 7, 0xB0, 1 };
	int i;

	mk_udi_report();
	for (i = 0; i < 2; i++)
		dev[i] = mk_pci_by_id(0x15AD, 0x07B0, i);
	if (!dev[0] || !dev[1] || dev[0]->irq != dev[1]->irq || mk_nic_count() != 2 ||
	    !mk_wait(both_up, MS)) {
		mk_fail("vmxnet3: %d NICs, link %d and %d", mk_nic_count(), mk_nic_link(0),
			mk_nic_link(1));
		return;
	}
	(void)mk_nic_mac(0, mac[0]);
	gw = mac[0][5] == 1 ? 0 : 1;
	wire = 1 - gw;
	(void)mk_nic_mac(gw, mac[0]);
	(void)mk_nic_mac(wire, mac[1]);
	if (memcmp(mac[0], want, 6) || memcmp(mac[1], want, 5) || mac[1][5] != 2) {
		mk_fail("vmxnet3: wrong addresses");
		return;
	}
	regs = mk_mmio_map(dev[1]->bar[1].base, REG_SIZE);
	(void)(host("own ", mac[1]) && gateway() && transmit() && receives() && filters() &&
	       address() && bad_frames() && overrun() && find_shared() &&
	       link() && disabled() &&
	       no_interrupt() && reset_request() && stall() &&
	       queue_error() && bad_completion() && unbind());
}

MK_GROUP = { .name = "vmxnet3", .test = test };
