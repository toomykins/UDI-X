/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Two RTL8139 cards through udi_rtl8139 and the network mapper. "user" is on
 * QEMU's user network, which answers ARP and ICMP. "wire" ends at drive.py,
 * which makes and checks every frame. They share an interrupt line.
 *
 * A test frame is: destination, source, type 0x88B5 (for local experiments),
 * a 16-bit number, then bytes 16 to the end of the pattern with that seed.
 * Frames from the guest have the top bit of the number set.
 */
#define UDI_VERSION	0x101
#define UDI_NIC_VERSION	0x101
#include <udi.h>
#include <udi_nic.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_nic.h"
#include "rtlnet.h"
#include "late.h"

#define MS	5000UL
#define MAX	1514U
#define FROM_US	0x8000U
#define CARD8(o)		(*(volatile mk_u8 *)(regs + (o)))
#define CARD16(o)	(*(volatile mk_u16 *)(regs + (o)))
#define CARD32(o)	(*(volatile mk_u32 *)(regs + (o)))
#define RE_TE	0x0C		/* in the command register, 0x37 */
#define RING	16384U
#define LOST_PATHS	320UL	/* two */

static const mk_u8 user_mac[6] = { 0x52, 0x54, 0, 0x81, 0x39, 0x0A };
static const mk_u8 wire_mac[6] = { 0x52, 0x54, 0, 0x81, 0x39, 0x0B };
static const mk_u8 host_mac[6] = { 0x52, 0x54, 0, 0x81, 0x39, 0xFE };
static const mk_u8 group1[6] = { 0x01, 0x00, 0x5E, 0x00, 0x00, 0x01 };

static const mk_pci_dev_t *user_pci, *wire_pci;
static int user = -1, wire = -1;
static volatile mk_u8 *regs;		/* wire's, for looking behind the driver */
static mk_u8 out[2048], in[2048];

/* ---- helpers ------------------------------------------------------------- */

static int
nic_with(const mk_u8 *mac)
{
	mk_u8 m[6];
	int i;

	for (i = 0; i < mk_nic_count(); i++)
		if (mk_nic_mac(i, m) == 0 && memcmp(m, mac, 6) == 0)
			return i;
	return -1;
}

static int wire_up(void) { return mk_nic_link(wire) == 1; }
static int wire_down(void) { return mk_nic_link(wire) == 0; }
static int user_up(void) { return mk_nic_link(user) == 1; }
static int both_up(void) { return user_up() && wire_up(); }

static int
send(int nic, unsigned len)
{
	mk_u64 end = mk_ticks + MS;
	int r;

	while ((r = mk_nic_tx(nic, out, len)) == -1 && mk_ticks < end)
		mk_udi_poll();
	return r == 0 || mk_fail("send of %u bytes: %d", len, r);
}

/* Frame number seq for the host. */
static int
send_test(unsigned seq, unsigned len)
{
	unsigned i;

	seq |= FROM_US;
	memcpy(out, host_mac, 6);
	memcpy(out + 6, wire_mac, 6);
	out[12] = 0x88;
	out[13] = 0xB5;
	out[14] = (mk_u8)(seq >> 8);
	out[15] = (mk_u8)seq;
	for (i = 16; i < len; i++)
		out[i] = mk_pattern(seq, i);
	return send(wire, len);
}

/* The next test frame in in[]. Its length, or 0 after ms. */
static unsigned
receive(unsigned long ms)
{
	mk_u64 end = mk_ticks + ms;
	int r;

	do {
		while ((r = mk_nic_rx(wire, in, sizeof in)) > 0)
			if (r >= 16 && in[12] == 0x88 && in[13] == 0xB5)
				return (unsigned)r;
		if (!mk_udi_poll())
			mk_idle();
	} while (mk_ticks < end);
	return 0;
}

static unsigned number(void) { return (unsigned)in[14] << 8 | in[15]; }

/* The next frame must be number seq of len bytes. */
static int
expect(const char *what, unsigned seq, unsigned len)
{
	unsigned n = receive(MS), i;

	if (n != len || number() != seq)
		return mk_fail("%s: frame %u of %u bytes, expected %u of %u", what,
			       n ? number() : 0, n, seq, len);
	for (i = 16; i < len; i++)
		if (in[i] != mk_pattern(seq, i))
			return mk_fail("%s: frame %u of %u bytes, byte %u is %02x, not %02x",
				       what, seq, len, i, in[i], mk_pattern(seq, i));
	return 1;
}

/* One frame each way. The host answers number n with n + 1. */
static int
exchange(const char *what)
{
	static unsigned seq = 0x4000;

	seq += 2;
	return mk_host("exchange", 0, 0) && send_test(seq, 777) &&
	       expect(what, seq + 1, 777);
}

static mk_u32
rnd(mk_u32 *state)
{
	*state = *state * 1103515245U + 12345U;
	return *state >> 8;
}

/* All sixteen transmit control blocks must be with the client, so that none is
 * lost over a reset. The frames go out. */
static int
all_blocks(const char *what)
{
	int i, r;

	mk_udi_work(50);
	for (i = 0; i < 16; i++)
		if ((r = mk_nic_tx(wire, out, 60)) != 0)
			return mk_fail("%s: %d of 16 transmit blocks left (%d)", what, i, r);
	r = mk_nic_tx(wire, out, 60);
	mk_udi_work(50);
	return r == -1 || mk_fail("%s: more than 16 transmit blocks", what);
}

/* ---- the user network: ARP and ICMP ----------------------------------------- */

static mk_u16
sum(const mk_u8 *p, unsigned n)
{
	mk_u32 s = 0;
	unsigned i;

	for (i = 0; i < n; i++)
		s += i & 1 ? p[i] : (mk_u32)p[i] << 8;
	while (s >> 16)
		s = (s & 0xFFFF) + (s >> 16);
	return (mk_u16)~s;
}

/* Send out[] once and wait for a frame that has the n bytes of want at offset
 * from. Its length goes to got. */
static int
ask(unsigned len, unsigned from, const mk_u8 *want, unsigned n, int *got)
{
	mk_u64 end = mk_ticks + MS;

	if (!send(user, len))
		return 0;
	do {
		while ((*got = mk_nic_rx(user, in, sizeof in)) > 0)
			if (*got >= (int)(from + n) && memcmp(in + from, want, n) == 0)
				return 1;
		if (!mk_udi_poll())
			mk_idle();
	} while (mk_ticks < end);
	return 0;
}

static int
ping(unsigned len, mk_u16 seq)
{
	static const mk_u8 ip[20] = { 0x45, 0, 0, 0, 0, 0, 0, 0, 64, 1, 0, 0,
				      10, 0, 2, 15, 10, 0, 2, 2 };
	mk_u8 want[8];
	unsigned i;
	mk_u16 c;
	int n;
	static const mk_u8 gateway[6] = { 0x52, 0x55, 10, 0, 2, 2 };

	memcpy(out, gateway, 6);
	memcpy(out + 6, user_mac, 6);
	out[12] = 8;
	out[13] = 0;
	memcpy(out + 14, ip, 20);
	out[16] = (mk_u8)((len - 14) >> 8);
	out[17] = (mk_u8)(len - 14);
	c = sum(out + 14, 20);
	out[24] = (mk_u8)(c >> 8);
	out[25] = (mk_u8)c;
	memset(out + 34, 0, 8);
	out[34] = 8;				/* echo request */
	out[38] = 0x81;
	out[39] = 0x39;
	out[40] = (mk_u8)(seq >> 8);
	out[41] = (mk_u8)seq;
	for (i = 42; i < len; i++)
		out[i] = mk_pattern(seq, i);
	c = sum(out + 34, len - 34);
	out[36] = (mk_u8)(c >> 8);
	out[37] = (mk_u8)c;
	memcpy(want, out + 38, 4);
	if (!ask(len, 38, want, 4, &n) || in[23] != 1 || in[34] != 0 || n != (int)len)
		return mk_fail("ping of %u bytes: no answer (%d bytes)", len, n);
	for (i = 42; i < len; i++)
		if (in[i] != mk_pattern(seq, i))
			return mk_fail("ping of %u bytes: byte %u differs", len, i);
	return 1;
}

static int
arp(void)
{
	static const mk_u8 head[10] = { 8, 6, 0, 1, 8, 0, 6, 4, 0, 1 };
	static const mk_u8 reply[14] = { 0, 2, 0x52, 0x55, 10, 0, 2, 2, 10, 0, 2, 2,
					 0x52, 0x54 };
	static const mk_u8 ips[4] = { 10, 0, 2, 15 }, gw[4] = { 10, 0, 2, 2 };
	int n;

	memset(out, 0, 60);
	memset(out, 0xFF, 6);
	memcpy(out + 6, user_mac, 6);
	memcpy(out + 12, head, 10);
	memcpy(out + 22, user_mac, 6);
	memcpy(out + 28, ips, 4);
	memcpy(out + 38, gw, 4);
	return ask(42, 20, reply, 14, &n) || mk_fail("no ARP reply from 10.0.2.2");
}

static int
user_net(void)
{
	static const mk_u16 lens[] = { 60, 61, 62, 63, 64, 65, 255, 256, 590, 1023,
				       1024, 1025, 1513, 1514 };
	mk_u64 irqs = mk_irq_count(user_pci->irq);
	unsigned k;

	if (!arp())
		return 0;
	for (k = 0; k < sizeof lens / sizeof lens[0]; k++)
		if (!ping(lens[k], (mk_u16)(k + 1)))
			return 0;
	irqs = mk_irq_count(user_pci->irq) - irqs;
	if (!irqs)
		return mk_fail("no interrupt on line %d", user_pci->irq);
	return mk_pass("user: ARP and %u pings of 60 to 1514 bytes, no retries, %lu interrupts",
		       k, irqs);
}

/* ---- the wire ------------------------------------------------------------------ */

static int
found(void)
{
	user = nic_with(user_mac);
	wire = nic_with(wire_mac);
	if (user < 0 || wire < 0 || mk_bound("udi_rtl8139") != 2 || mk_bound("netmap") != 2)
		return mk_fail("%d drivers and %d clients, user is %d, wire is %d",
			       mk_bound("udi_rtl8139"), mk_bound("netmap"), user, wire);
	if (!mk_wait(both_up, MS))
		return mk_fail("no link: user %d, wire %d", mk_nic_link(user), mk_nic_link(wire));
	if (user_pci->irq != wire_pci->irq)
		return mk_fail("lines %d and %d are not shared", user_pci->irq, wire_pci->irq);
	return 1;
}

static int
binding(void)
{
	return found() && mk_pass("two cards with their addresses and link, sharing line %d",
				  wire_pci->irq);
}

/* Every length both ways, back to back. The receive ring wraps about 70 times. */
static int
lengths(void)
{
	mk_u64 irqs = mk_irq_count(wire_pci->irq);
	unsigned len;

	if (!mk_host("lengths", 0, 0))
		return 0;
	for (len = 60; len <= MAX; len++)
		if (!expect("lengths", len, len) || !send_test(len, len))
			return 0;
	if (mk_irq_count(wire_pci->irq) == irqs)
		return mk_fail("lengths: no interrupt on line %d", wire_pci->irq);
	return mk_host("lengths sent", 0, 0) &&
	       mk_pass("wire: every length from 60 to 1514 both ways");
}

/* Short frames are padded with zeros, not with what was in the buffer. Long
 * ones do not reach the client, but those behind them do. */
static int
odd_lengths(void)
{
	static const mk_u8 lens[] = { 16, 17, 42, 59, 16 };
	struct net_info a, b;
	unsigned k;

	if (net_info(wire, &a) != 0)
		return mk_fail("odd lengths: no statistics");
	for (k = 0; k < sizeof lens; k++)
		if (!send_test(100 + k, lens[k]))
			return 0;
	/* the client has a limit too: this is the driver's */
	if (mk_nic_tx(wire, out, MAX + 1) != -3)
		return mk_fail("odd lengths: 1515 bytes were accepted");
	if (!mk_host("odd lengths", 0, 0))
		return 0;
	if (!expect("odd lengths", 1, 42) || !expect("odd lengths", 2, 1518) ||
	    !expect("odd lengths", 5, 60))
		return 0;
	if (net_info(wire, &b) != 0 || b.rx_errors - a.rx_errors != 2)
		return mk_fail("odd lengths: %lu receive errors, expected 2",
			       b.rx_errors - a.rx_errors);
	return mk_pass("wire: 16 to 59 bytes padded, 1518 delivered, 1519 and 9000 dropped");
}

/* The client takes no frames until the ring is full. QEMU then holds the rest
 * back, so none may be missing in the end. */
static int
overflow(void)
{
	struct net_info a, b;
	unsigned k;

	if (net_info(wire, &a) != 0 || !mk_host("burst", 0, 0))
		return 0;
	mk_udi_work(700);
	if (net_info(wire, &b) != 0 || b.rx_overruns == a.rx_overruns)
		return mk_fail("overflow: the ring did not fill (%lu frames)", b.rx - a.rx);
	for (k = 0; k < 64; k++)
		if (!expect("overflow", k, MAX))
			return 0;
	return mk_pass("wire: receive ring full after %lu frames, all 64 arrived",
		       b.rx - a.rx);
}

/* 600 frames each way at the same time, in order. */
static int
duplex(void)
{
	mk_u32 rx_state = 7, tx_state = 8;
	unsigned rx = 0, tx = 0, len, n, i;
	mk_u64 end = mk_ticks + 30000;

	if (!mk_host("duplex", 0, 0))
		return 0;
	while (rx < 600 || tx < 600) {
		if (mk_ticks > end)
			return mk_fail("duplex: %u received, %u sent", rx, tx);
		if (tx < 600) {
			len = 60 + rnd(&tx_state) % (MAX - 59);
			if (!send_test(tx++, len))
				return 0;
		}
		while (rx < 600 && (n = receive(0)) != 0) {
			len = 60 + rnd(&rx_state) % (MAX - 59);
			if (n != len || number() != rx)
				return mk_fail("duplex: frame %u of %u bytes, expected %u of %u",
					       number(), n, rx, len);
			for (i = 16; i < n; i++)
				if (in[i] != mk_pattern(rx, i))
					return mk_fail("duplex: frame %u, byte %u", rx, i);
			rx++;
		}
	}
	return mk_host("duplex sent", 0, 0) &&
	       mk_pass("wire: 600 frames of random length each way at once");
}

/* The host sends one frame to each kind of address: 0 ours, 1 another card,
 * 2 broadcast, 3 and 4 multicast, 5 ours again. */
static int
filtered(const char *mode, unsigned want)
{
	unsigned got = 0, n;

	if (!mk_host("addresses", 0, 0))
		return 0;
	do {
		if ((n = receive(MS)) == 0)
			return mk_fail("filter, %s: frames %x, then none", mode, got);
		got |= 1U << number();
	} while (number() != 5);
	return got == want || mk_fail("filter, %s: frames %x, expected %x", mode, got, want);
}

static int
control(int command, const mk_u8 *addr, int want)
{
	mk_u8 data[6];
	int st;

	if (addr)
		memcpy(data, addr, 6);
	st = net_ctrl(wire, command, data, addr ? 6 : 0);
	return st == want || mk_fail("control request %d: status %x, not %x", command, st, want);
}

static int
filter(void)
{
	mk_u8 mac[6] = { 0 };

	if (net_ctrl(wire, UDI_NIC_GET_CURR_MAC, mac, 6) != UDI_OK ||
	    memcmp(mac, wire_mac, 6) != 0)
		return mk_fail("filter: wrong address from the driver");
	return filtered("normal", 0x25) &&
	       control(UDI_NIC_ADD_MULTI, group1, UDI_OK) &&
	       filtered("one group", 0x2D) &&
	       control(UDI_NIC_ALLMULTI_ON, 0, UDI_OK) &&
	       filtered("all groups", 0x3D) &&
	       control(UDI_NIC_PROMISC_ON, 0, UDI_OK) &&
	       filtered("promiscuous", 0x3F) &&
	       control(UDI_NIC_ALLMULTI_OFF, 0, UDI_OK) &&
	       control(UDI_NIC_PROMISC_OFF, 0, UDI_OK) &&
	       filtered("one group again", 0x2D) &&
	       control(UDI_NIC_DEL_MULTI, 0, UDI_OK) &&
	       filtered("normal again", 0x25) &&
	       control(UDI_NIC_SET_CURR_MAC, wire_mac, UDI_STAT_NOT_SUPPORTED) &&
	       mk_pass("wire: receive filter in six states");
}

/* An answer means that the chip has the new setting. Slow register scripts
 * show an answer that comes before. */
static int
answers(void)
{
	unsigned ms = late_ms;
	int ok;

	late_ms = 50;
	ok = control(UDI_NIC_PROMISC_ON, 0, UDI_OK) &&
	     (((CARD32(0x44) & 1) && (CARD8(0x37) & RE_TE) == RE_TE) ||
	      mk_fail("answers: promiscuous, RCR %x", CARD32(0x44))) &&
	     control(UDI_NIC_PROMISC_OFF, 0, UDI_OK) &&
	     ((!(CARD32(0x44) & 1) && (CARD8(0x37) & RE_TE) == RE_TE) ||
	      mk_fail("answers: not promiscuous, RCR %x", CARD32(0x44))) &&
	     control(UDI_NIC_ADD_MULTI, group1, UDI_OK) &&
	     (CARD32(8) || CARD32(12) || mk_fail("answers: no group in the filter")) &&
	     control(UDI_NIC_DEL_MULTI, 0, UDI_OK) &&
	     ((!CARD32(8) && !CARD32(12)) || mk_fail("answers: a group in the filter"));
	if (ok) {
		CARD16(0x3C) = 0;		/* only a restart sets this again */
		ok = control(UDI_NIC_HW_RESET, 0, UDI_OK) &&
		     ((CARD16(0x3C) && (CARD8(0x37) & RE_TE) == RE_TE) ||
		      mk_fail("answers: reset, command %02x, interrupt mask %04x",
			      CARD8(0x37), CARD16(0x3C)));
	}
	late_ms = ms;
	return ok && (mk_wait(wire_up, MS) || mk_fail("answers: no link")) &&
	       exchange("answers") &&
	       mk_pass("wire: filter and reset requests answered when the chip has them");
}

static int
link_loss(void)
{
	struct net_info i;
	mk_u64 irqs = mk_irq_count(wire_pci->irq);
	unsigned k;

	if (net_info(wire, &i) != 0 || !i.active || !i.link || i.mbps != 100 || !i.full)
		return mk_fail("link: active %d, up %d, %u Mb/s, full %d", i.active, i.link,
			       i.mbps, i.full);
	if (!mk_host("link down", 0, 0))
		return 0;
	if (!mk_wait(wire_down, MS))
		return mk_fail("link: loss not reported");
	if (mk_irq_count(wire_pci->irq) == irqs)
		return mk_fail("link: no interrupt for the loss");
	if (mk_nic_link(user) != 1 || net_info(wire, &i) != 0 || i.link || i.mbps)
		return mk_fail("link: user %d, wire %d", mk_nic_link(user), i.link);
	for (k = 0; k < 5; k++)			/* these wait for the link */
		if (!send_test(200 + k, 300))
			return 0;
	mk_udi_work(600);
	if (!mk_host("link up", 0, 0))
		return 0;
	if (!mk_wait(wire_up, MS))
		return mk_fail("link: return not reported");
	return mk_host("link frames", 0, 0) && exchange("link") &&
	       mk_pass("wire: link lost and back, five frames waited for it");
}

/* ---- faults, made behind the driver's back ---------------------------------------- */

static int
no_interrupt(void)
{
	mk_u32 cmd = mk_pci_read(wire_pci->bdf, 4, 2);
	mk_u64 irqs = mk_irq_count(wire_pci->irq);
	int ok;

	mk_pci_write(wire_pci->bdf, 4, 2, cmd | 0x400);
	ok = exchange("no interrupt");
	irqs = mk_irq_count(wire_pci->irq) - irqs;
	mk_pci_write(wire_pci->bdf, 4, 2, cmd);
	if (!ok)
		return 0;
	if (irqs)
		return mk_fail("no interrupt: %lu came", irqs);
	return mk_pass("wire: frames move by the timer without interrupts");
}

static int
stalled_transmitter(void)
{
	struct net_info a, b;
	mk_u64 end = mk_ticks + 10000;

	if (net_info(wire, &a) != 0)
		return 0;
	CARD8(0x37) = 0x08;			/* transmitter off */
	if (!send_test(300, 60))
		return 0;
	do {
		mk_udi_work(20);
		if (net_info(wire, &b) != 0)
			return mk_fail("stall: no statistics");
	} while (b.tx_discards == a.tx_discards && mk_ticks < end);
	if (!mk_wait(wire_up, MS) || (CARD8(0x37) & RE_TE) != RE_TE)
		return mk_fail("stall: not restarted, command %02x", CARD8(0x37));
	return all_blocks("stall") && exchange("stall") &&
	       mk_pass("wire: stalled transmitter found and restarted");
}

/* Change the header of a frame after it has arrived and before the driver sees
 * it: it must neither be delivered nor lead the driver out of the ring. */
static int
bad_header(mk_u16 flags, mk_u16 len)
{
	struct net_info a, b;
	volatile mk_u8 *h;
	mk_u64 end;

	mk_udi_work(20);		/* the last frame has left the ring */
	if (net_info(wire, &a) != 0)
		return 0;
	mk_tell("late frame");
	for (end = mk_ticks + MS; CARD8(0x37) & 1; mk_idle())	/* UDI stands still */
		if (mk_ticks > end)
			return mk_fail("bad header: no frame came");
	h = (volatile mk_u8 *)(mk_uptr)CARD32(0x30) + ((CARD16(0x38) + 16) & (RING - 1));
	if (!(h[0] & 1))
		return mk_fail("bad header: flags %02x", h[0]);
	h[0] = (mk_u8)flags;
	h[1] = (mk_u8)(flags >> 8);
	h[2] = (mk_u8)len;
	h[3] = (mk_u8)(len >> 8);
	for (end = mk_ticks + MS;;) {
		if (net_info(wire, &b) != 0)
			return mk_fail("bad header: no statistics");
		if (b.rx_errors != a.rx_errors)
			break;
		if (mk_ticks > end)
			return mk_fail("bad header %x %x: not noticed", flags, len);
		mk_udi_work(20);
	}
	if (b.rx != a.rx || b.rx_errors - a.rx_errors != 1)
		return mk_fail("bad header %x %x: %lu frames, %lu errors", flags, len,
			       b.rx - a.rx, b.rx_errors - a.rx_errors);
	return exchange("bad header");
}

static int
bad_headers(void)
{
	return bad_header(1, 0xFFFF) &&		/* longer than the ring */
	       bad_header(1, 3) &&		/* shorter than a checksum */
	       bad_header(0, 64) &&		/* not received well */
	       bad_header(1, 0xFFF0) &&		/* never complete */
	       bad_header(1, 8000) &&		/* more than has arrived */
	       mk_pass("wire: five kinds of bad receive header, receiver restarted");
}

static int
reset(void)
{
	unsigned k;

	for (k = 0; k < 12; k++)
		if (!send_test(400 + k, MAX))
			return 0;
	if (net_ctrl(wire, UDI_NIC_HW_RESET, 0, 0) != UDI_OK)
		return mk_fail("reset refused");
	return mk_wait(wire_up, MS) ? all_blocks("reset") && exchange("reset") &&
	       mk_pass("wire: reset with frames queued") : mk_fail("reset: no link");
}

static int is_off(void) { return !(CARD8(0x37) & RE_TE) && !CARD16(0x3C); }

static int
down_and_up(void)
{
	unsigned long heap = 0;
	int k;

	for (k = 0; k < 6; k++) {
		if (net_enable(wire, 0) != UDI_OK)
			return mk_fail("down: refused");
		/* A disable has no answer. The chip stops when the driver's
		 * register scripts have ended, and then stays off. */
		if (!mk_wait(is_off, MS))
			return mk_fail("down: command %02x, interrupt mask %04x",
				       CARD8(0x37), CARD16(0x3C));
		mk_udi_work(20);
		if (!is_off() || mk_nic_link(wire) == 1)
			return mk_fail("down: command %02x, interrupt mask %04x, link %d",
				       CARD8(0x37), CARD16(0x3C), mk_nic_link(wire));
		if (net_enable(wire, 1) != UDI_OK || !mk_wait(wire_up, MS))
			return mk_fail("up: failed");
		if (!all_blocks("up") || !exchange("up"))
			return 0;
		if (k == 1)
			heap = mk_udi_heap_used();
	}
	if (mk_udi_heap_used() > heap)
		return mk_fail("down and up: heap %lu -> %lu", heap, mk_udi_heap_used());
	return mk_pass("wire: interface down and up six times, nothing leaked");
}

static int script_waits(void) { return late_waiting > 0; }

/* Down and up again while the driver's timer has a register script under way,
 * its look at the link. The second request must still be answered. */
static int
down_and_up_at_once(void)
{
	unsigned ms = late_ms;
	int st, k;

	for (k = 0; k < 4; k++) {
		mk_udi_work(50);
		late_ms = 50;
		if (!mk_wait(script_waits, MS))
			return mk_fail("down and up at once: no script");
		if (net_enable(wire, 0) != UDI_OK)
			return mk_fail("down and up at once: refused");
		st = net_enable(wire, 1);
		late_ms = ms;
		if (st != UDI_OK || !mk_wait(wire_up, MS))
			return mk_fail("down and up at once: status %d, link %d", st,
				       mk_nic_link(wire));
		if (!all_blocks("at once") || !exchange("at once"))
			return 0;
	}
	return mk_pass("wire: interface down and up during a register script");
}

/* Unload and load the driver, then only its client. Nothing may stay behind. */
static int
reload(void)
{
	unsigned long heap = 0, now;
	int k, st;

	for (k = 0; k < 4; k++) {
		mk_udi_work(20);
		net_unload("udi_rtl8139");
		if (mk_bound("udi_rtl8139") || mk_bound("netmap"))
			return mk_fail("reload: not unloaded");
		mk_udi_work(20);
		now = mk_udi_heap_used();
		if (k == 1)
			heap = now;
		else if (k > 1 && now != heap)
			return mk_fail("reload: heap %lu -> %lu", heap, now);
		if ((st = net_load("udi_rtl8139")) != UDI_OK)
			return mk_fail("reload: status %x", st);
		if (!found() || !exchange("reload") || !ping(500, 0x70))
			return 0;
	}
	for (k = 0; k < 3; k++) {		/* the client alone */
		mk_udi_work(20);
		net_unload("netmap");
		if (mk_bound("udi_rtl8139") != 2 || mk_bound("netmap"))
			return mk_fail("reload: client not unloaded");
		if (CARD8(0x37) & RE_TE)
			return mk_fail("reload: runs without a client");
		mk_udi_work(20);
		now = mk_udi_heap_used();
		/* The environment gives each new client of a node a buffer path
		 * and frees them with the node. */
		if (k == 0)
			heap = now;
		else if (now > heap + k * LOST_PATHS)
			return mk_fail("reload: client, heap %lu -> %lu", heap, now);
		if ((st = net_load("netmap")) != UDI_OK)
			return mk_fail("reload: client's status %x", st);
		mk_udi_work(20);
		if (!found() || !all_blocks("reload") || !exchange("reload") ||
		    !ping(500, 0x71))
			return 0;
	}
	return mk_pass("both: driver, then client, unloaded and loaded, nothing leaked");
}

/* Load the driver four times while something is wrong with "wire", or with both
 * cards. A driver that refuses every card is unloaded again, and the load
 * returns the status. If "user" is left, it has to work alone. */
static int
refused(const char *what, int want)
{
	unsigned long heap = 0, now;
	int left = want == UDI_OK;
	mk_u64 took;
	int st, k;

	for (k = 0; k < 4; k++) {
		took = mk_ticks_run;
		st = net_load("udi_rtl8139");
		took = mk_ticks_run - took;
		if (st != want || mk_bound("udi_rtl8139") != left || took > 2000)
			return mk_fail("%s: status %x, %d bound after %lu ms", what, st,
				       mk_bound("udi_rtl8139"), took);
		mk_udi_work(20);
		if (left) {
			user = nic_with(user_mac);
			if (user < 0 || nic_with(wire_mac) >= 0)
				return mk_fail("%s: the wrong card is left", what);
			if (!mk_wait(user_up, MS))
				return mk_fail("%s: no link on the card that is left", what);
			if (!ping(500, 0x78))
				return 0;
			mk_udi_work(20);		/* the receive block goes back */
			net_unload("udi_rtl8139");
			if (mk_bound("udi_rtl8139") || mk_bound("netmap"))
				return mk_fail("%s: not unloaded", what);
			mk_udi_work(20);
		}
		now = mk_udi_heap_used();
		/* The first load may leave a larger pool or a block of another
		 * size behind. After that each load has to give back all. */
		if (k == 1)
			heap = now;
		else if (k > 1 && now != heap)
			return mk_fail("%s: heap %lu -> %lu", what, heap, now);
	}
	return 1;
}

/* First the registers are moved away: a card reads as all ones, or as zeros in
 * QEMU's PC. Then there is no interrupt line. */
static int
broken_card(void)
{
	mk_u32 bar = mk_pci_read(wire_pci->bdf, 0x14, 4);
	mk_u32 user_bar = mk_pci_read(user_pci->bdf, 0x14, 4);
	mk_pci_dev_t *dev = (mk_pci_dev_t *)wire_pci;
	mk_pci_dev_t *user_dev = (mk_pci_dev_t *)user_pci;
	int st, irq = dev->irq, user_irq = user_dev->irq, ok;

	mk_udi_work(20);
	net_unload("udi_rtl8139");
	if (mk_bound("udi_rtl8139") || mk_bound("netmap"))
		return mk_fail("broken card: not unloaded");
	mk_pci_write(wire_pci->bdf, 0x14, 4, bar + 0x100000);
	if (CARD32(0) != 0xFFFFFFFFU && (CARD32(0) || CARD32(0x40)))
		return mk_fail("broken card: something answers, %x", CARD32(0));
	ok = refused("absent card", UDI_OK);
	mk_pci_write(user_pci->bdf, 0x14, 4, user_bar + 0x200000);
	ok = ok && refused("absent cards", UDI_STAT_CANNOT_BIND);
	mk_pci_write(user_pci->bdf, 0x14, 4, user_bar);
	mk_pci_write(wire_pci->bdf, 0x14, 4, bar);
	if (!ok)
		return 0;
	dev->irq = -1;
	ok = refused("no interrupt line", UDI_OK);
	user_dev->irq = -1;
	ok = ok && refused("no interrupt lines", UDI_STAT_RESOURCE_UNAVAIL);
	user_dev->irq = user_irq;
	dev->irq = irq;
	if (!ok)
		return 0;
	if ((st = net_load("udi_rtl8139")) != UDI_OK)
		return mk_fail("broken card: loading again: %x", st);
	return found() && exchange("loaded again") && ping(1000, 0x80) &&
	       mk_pass("wire: refused without registers or interrupt; loaded again");
}

/* ---- unbind ------------------------------------------------------------------------- */

static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	unsigned k;

	if (!mk_host("flood", 0, 0))
		return 0;
	for (k = 0; k < 200; k++)
		if (receive(MS) == 0)
			return mk_fail("unbind: no flood");
	for (k = 0; k < 16; k++)		/* some wait, four are in the card */
		(void)mk_nic_tx(wire, out, MAX);
	(void)mk_udi_poll();
	if (!mk_unbind("udi_rtl8139", MS))
		return mk_fail("unbind did not finish");
	if (nic_with(wire_mac) >= 0 || mk_bound("udi_rtl8139") != 1 || mk_bound("netmap") != 1)
		return mk_fail("unbind: %d drivers and %d clients left",
			       mk_bound("udi_rtl8139"), mk_bound("netmap"));
	if ((CARD8(0x37) & RE_TE) || CARD16(0x3C))
		return mk_fail("unbind: command %02x, interrupt mask %04x", CARD8(0x37),
			       CARD16(0x3C));
	if (mk_udi_heap_used() + RING + 8192 > heap)
		return mk_fail("unbind: heap %lu -> %lu", heap, mk_udi_heap_used());
	if (!mk_host("unbound", 0, 0))
		return 0;
	mk_pass("wire: unbound under load in both directions, the card is silent");

	if (!ping(1000, 0x100))
		return 0;
	if (!mk_unbind("udi_rtl8139", MS) || mk_bound("udi_rtl8139") || mk_bound("netmap"))
		return mk_fail("unbind of the second card");
	return mk_pass("user: still works after that, then unbound");
}

static void
test(void)
{
	mk_udi_report();
	wire_pci = mk_pci_by_id(0x10EC, 0x8139, 0);
	user_pci = mk_pci_by_id(0x10EC, 0x8139, 1);
	if (!wire_pci || !user_pci) {
		mk_fail("cards missing");
		return;
	}
	regs = mk_mmio_map(wire_pci->bar[1].base, 0x100);
	(void)(binding() && user_net() && lengths() && odd_lengths() && overflow() &&
	       duplex() && filter() && link_loss() && no_interrupt() &&
	       answers() && stalled_transmitter() && bad_headers() && reset() && down_and_up() &&
	       down_and_up_at_once() && reload() && broken_card() && unbind());
}

static void
setup(void)
{
	late_ms = mk_word_in("deferred", mk_variant()) ? 1 : 0;
}

MK_GROUP = { .name = "rtl8139", .test = test, .setup = setup };
