/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* See nictest.h. */
#define UDI_VERSION	0x101
#define UDI_NIC_VERSION	0x101
#include <udi.h>
#include <udi_nic.h>
#include "nictest.h"

#define FROM_US	0x8000U
/* Before an exchange, numbered from 0x4000 on, the host skips all others. */
#define FILLER	0x7000U
#define FAILED_BIND	5000UL	/* see README.md */
#define DUPLEX	608U		/* a multiple of every nic_batch */

int user = -1, wire = -1;
unsigned nic_batch = 32, nic_blocks, nic_mbps = 100, nic_bar;
int nic_full = 1, nic_shared = 1;
int (*nic_off)(const char *what), (*nic_gone)(void);
mk_u8 out[2048], in[2048];

int
nic_with(const mk_u8 *mac)
{
	mk_u8 m[6];
	int i;

	for (i = 0; i < mk_nic_count(); i++)
		if (mk_nic_mac(i, m) == 0 && memcmp(m, mac, 6) == 0)
			return i;
	return -1;
}

int wire_up(void) { return mk_nic_link(wire) == 1; }
static int user_up(void) { return mk_nic_link(user) == 1; }
static int both_up(void) { return user_up() && wire_up(); }

int
send_out(int nic, unsigned len)
{
	mk_u64 end = mk_ticks + MS;
	int r;

	while ((r = mk_nic_tx(nic, out, len)) == -1 && mk_ticks < end)
		mk_udi_poll();
	return r == 0 || mk_fail("send of %u bytes: %d", len, r);
}

void
make_test(unsigned seq, unsigned len)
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
}

int
send_test(unsigned seq, unsigned len)
{
	make_test(seq, len);
	return send_out(wire, len);
}

unsigned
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

unsigned number(void) { return (unsigned)in[14] << 8 | in[15]; }

int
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

/* The host answers number n with n + 1. */
int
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

/* All transmit control blocks must be with the client, so that none is lost
 * over a reset. The frames go out. */
int
all_blocks(const char *what, int count)
{
	int i, r;

	mk_udi_work(50);
	make_test(FILLER, 60);
	for (i = 0; i < count; i++)
		if ((r = mk_nic_tx(wire, out, 60)) != 0)
			return mk_fail("%s: %d of %d transmit blocks left (%d)", what, i,
				       count, r);
	r = mk_nic_tx(wire, out, 60);
	mk_udi_work(50);
	return r == -1 || mk_fail("%s: more than %d transmit blocks", what, count);
}

/* ---- the user network: ARP and ICMP ---------------------------------------- */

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

	if (!send_out(user, len))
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

int
ping(unsigned len, mk_u16 seq)
{
	static const mk_u8 gateway[6] = { 0x52, 0x55, 10, 0, 2, 2 };
	static const mk_u8 ip[20] = { 0x45, 0, 0, 0, 0, 0, 0, 0, 64, 1, 0, 0,
				      10, 0, 2, 15, 10, 0, 2, 2 };
	mk_u8 want[4];
	unsigned i;
	mk_u16 c;
	int n;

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
	out[38] = 0x55;				/* identifier */
	out[39] = 0xD1;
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
	return ask(60, 20, reply, 14, &n) || mk_fail("no ARP reply from 10.0.2.2");
}

int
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

int
found(void)
{
	user = nic_with(user_mac);
	wire = nic_with(wire_mac);
	if (user < 0 || wire < 0 || mk_bound(nic_driver) != 2 || mk_bound("netmap") != 2)
		return mk_fail("%d drivers and %d clients, user is %d, wire is %d",
			       mk_bound(nic_driver), mk_bound("netmap"), user, wire);
	if (!mk_wait(both_up, MS))
		return mk_fail("no link: user %d, wire %d", mk_nic_link(user), mk_nic_link(wire));
	if ((user_pci->irq == wire_pci->irq) != nic_shared)
		return mk_fail("lines %d and %d are %sshared", user_pci->irq, wire_pci->irq,
			       nic_shared ? "not " : "");
	return 1;
}

int
binding(void)
{
	if (!found())
		return 0;
	return nic_shared ?
	       mk_pass("two cards with their addresses and link, sharing line %d",
		       wire_pci->irq) :
	       mk_pass("two cards with their addresses and link, on lines %d and %d",
		       user_pci->irq, wire_pci->irq);
}

/* Every length both ways. */
int
lengths(void)
{
	mk_u64 irqs = mk_irq_count(wire_pci->irq);
	unsigned len;

	for (len = 60; len <= MAX_FRAME; len++) {
		if ((len - 60) % nic_batch == 0 && !mk_host("lengths", 0, 0))
			return 0;
		if (!expect("lengths", len, len) || !send_test(len, len))
			return 0;
	}
	if (mk_irq_count(wire_pci->irq) == irqs)
		return mk_fail("lengths: no interrupt on line %d", wire_pci->irq);
	return mk_host("lengths sent", 0, 0) &&
	       mk_pass("wire: every length from 60 to 1514 both ways");
}

/* 608 frames each way at the same time, in order. */
int
duplex(void)
{
	mk_u32 rx_state = 7, tx_state = 8;
	unsigned rx = 0, tx = 0, asked = 0, len, n, i;
	mk_u64 end = mk_ticks + 30000;

	while (rx < DUPLEX || tx < DUPLEX) {
		if (mk_ticks > end)
			return mk_fail("duplex: %u received, %u sent", rx, tx);
		if (rx == asked && asked < DUPLEX) {
			if (!mk_host("duplex", 0, 0))
				return 0;
			asked += nic_batch;
		}
		if (tx < DUPLEX) {
			len = 60 + rnd(&tx_state) % (MAX_FRAME - 59);
			if (!send_test(tx++, len))
				return 0;
		}
		while (rx < asked && (n = receive(0)) != 0) {
			len = 60 + rnd(&rx_state) % (MAX_FRAME - 59);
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
	       mk_pass("wire: 608 frames of random length each way at once");
}

/* The host sends one frame to each kind of address: 0 ours, 1 another card,
 * 2 broadcast, 3 and 4 multicast, 5 ours again. */
int
filtered(const char *mode, unsigned want)
{
	unsigned got = 0, n;

	mk_udi_work(5);
	if (!mk_host("addresses", 0, 0))
		return 0;
	do {
		if ((n = receive(MS)) == 0)
			return mk_fail("filter, %s: frames %x, then none", mode, got);
		got |= 1U << number();
	} while (number() != 5);
	return got == want || mk_fail("filter, %s: frames %x, expected %x", mode, got, want);
}

int
control(int command, const mk_u8 *addrs, unsigned count, unsigned indicator, int want)
{
	static mk_u8 data[6 * 64];
	int st;

	memcpy(data, addrs, 6 * count);
	st = net_ctrl(wire, command, count ? data : 0, 6 * count, indicator);
	return st == want || mk_fail("control request %d: status %x, not %x", command, st, want);
}

/* The buffer may have any size before. Without one there is no answer. */
int
address(int command, const mk_u8 *want)
{
	static const unsigned lens[] = { 6, 2, 8 };
	mk_u8 mac[8];
	unsigned k;
	int st;

	for (k = 0; k < 3; k++) {
		memset(mac, 0, sizeof mac);
		st = net_ctrl(wire, command, mac, lens[k], 0);
		if (st != UDI_OK || memcmp(mac, want, 6) != 0)
			return mk_fail("control request %d, %u bytes: status %x, address %02x:...:%02x",
				       command, lens[k], st, mac[0], mac[5]);
	}
	return control(command, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD);
}

/* ---- reset, down, up, away and back ----------------------------------------------- */

int
reset(void)
{
	struct net_info i;
	unsigned k;

	for (k = 0; k < 12; k++)
		if (!send_test(400 + k, MAX_FRAME))
			return 0;
	if (!control(UDI_NIC_HW_RESET, 0, 0, 0, UDI_OK) || !mk_wait(wire_up, MS) ||
	    !all_blocks("reset", (int)nic_blocks) || !exchange("reset"))
		return 0;
	if (net_info(wire, &i) != 0 || !i.active || !i.link || i.mbps != nic_mbps ||
	    i.full != nic_full)
		return mk_fail("reset: active %d, link %d, %u Mb/s, full %d", i.active, i.link,
			       i.mbps, i.full);
	return mk_pass("wire: reset with frames queued, link at %u Mb/s %s duplex", i.mbps,
		       i.full ? "full" : "half");
}

int
down_and_up(void)
{
	unsigned long heap = 0;
	int k;

	for (k = 0; k < 6; k++) {
		if (net_enable(wire, 0) != UDI_OK)
			return mk_fail("down: refused");
		/* the first round goes up again at once */
		if (k)
			mk_udi_work(20);
		if (k && mk_nic_link(wire) == 1)
			return mk_fail("down: the link is up");
		if (k && !nic_off("down"))
			return 0;
		if (net_enable(wire, 1) != UDI_OK || !mk_wait(wire_up, MS))
			return mk_fail("up: failed");
		if (!all_blocks("up", (int)nic_blocks) || !exchange("up"))
			return 0;
		if (k == 1)
			heap = mk_udi_heap_used();
	}
	if (mk_udi_heap_used() > heap)
		return mk_fail("down and up: heap %lu -> %lu", heap, mk_udi_heap_used());
	return mk_pass("wire: interface down and up six times, nothing leaked");
}

static int
unloaded(void)
{
	mk_udi_work(20);
	net_unload(nic_driver);
	mk_udi_work(20);
	return (!mk_bound(nic_driver) && !mk_bound("netmap")) || mk_fail("not unloaded");
}

/* Nothing may stay behind. */
int
reload(void)
{
	unsigned long heap = 0;
	int k, st;

	for (k = 0; k < 6; k++) {
		if (!unloaded())
			return 0;
		if (k == 1)
			heap = mk_udi_heap_used();
		else if (k == 5 && mk_udi_heap_used() > heap)
			return mk_fail("reload: heap %lu -> %lu", heap, mk_udi_heap_used());
		if ((st = net_load(nic_driver)) != UDI_OK)
			return mk_fail("reload: status %x", st);
		if (!found() || !exchange("reload") || !ping(500, 0x70))
			return 0;
	}
	return mk_pass("both: driver unloaded and loaded six times, nothing leaked");
}

/* The environment may unload a driver that refuses one card, or keep it for the
 * other one, which must then work. */
static int
one_card(int st)
{
	if (st == UDI_STAT_CANNOT_BIND)
		return (!mk_bound(nic_driver) && !mk_bound("netmap")) ||
		       mk_fail("absent card: bound after status %x", st);
	user = nic_with(user_mac);
	if (st != UDI_OK || mk_bound(nic_driver) != 1 || mk_bound("netmap") != 1 ||
	    user < 0 || nic_with(wire_mac) >= 0)
		return mk_fail("absent card: status %x, %d drivers, user is %d", st,
			       mk_bound(nic_driver), user);
	return (mk_wait(user_up, MS) || mk_fail("absent card: no link on the other")) &&
	       ping(1000, 0x78);
}

/* With its registers moved away, the card reads as all ones, or as zeros in
 * QEMU's PC. The bind must fail soon and leave nothing behind. */
int
absent_card(void)
{
	mk_u32 bar = mk_pci_read(wire_pci->bdf, nic_bar, 4);
	unsigned long heap;
	mk_u64 took;
	int st, k;

	if (!unloaded())
		return 0;
	mk_pci_write(wire_pci->bdf, nic_bar, 4, bar + (bar & 1 ? 0x200 : 0x100000));
	if (!nic_gone())
		return mk_fail("absent card: something answers");
	for (k = 0; k < 3; k++) {
		heap = mk_udi_heap_used();
		took = mk_ticks_run;
		st = net_load(nic_driver);
		took = mk_ticks_run - took;
		if (took > 2000)
			return mk_fail("absent card: status %x after %lu ms", st, took);
		if (!one_card(st) || !unloaded())
			return 0;
		if (mk_udi_heap_used() > heap + (st == UDI_OK ? 0 : FAILED_BIND))
			return mk_fail("absent card: heap %lu -> %lu", heap,
				       mk_udi_heap_used());
	}
	mk_pci_write(wire_pci->bdf, nic_bar, 4, bar);
	if ((st = net_load(nic_driver)) != UDI_OK)
		return mk_fail("absent card: loading again: %x", st);
	return found() && exchange("loaded again") && ping(1000, 0x80) &&
	       mk_pass("wire: a card that does not answer is refused; loaded again");
}

int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	mk_u64 irqs;
	unsigned k;

	if (!mk_host("flood", 0, 0))
		return 0;
	for (k = 0; k < 200; k++)
		if (receive(MS) == 0)
			return mk_fail("unbind: no flood");
	for (k = 0; k < nic_blocks; k++)
		(void)mk_nic_tx(wire, out, MAX_FRAME);
	(void)mk_udi_poll();
	if (!mk_unbind(nic_driver, MS))
		return mk_fail("unbind did not finish");
	if (nic_with(wire_mac) >= 0 || mk_bound(nic_driver) != 1 || mk_bound("netmap") != 1)
		return mk_fail("unbind: %d drivers and %d clients left", mk_bound(nic_driver),
			       mk_bound("netmap"));
	irqs = mk_irq_count(wire_pci->irq);
	if (!mk_host("unbound", 0, 0))
		return 0;
	mk_udi_work(50);
	if (mk_irq_count(wire_pci->irq) != irqs)
		return mk_fail("unbind: %lu interrupts", mk_irq_count(wire_pci->irq) - irqs);
	if (!nic_off("unbind"))
		return 0;
	if (mk_udi_heap_used() + 4096 > heap)
		return mk_fail("unbind: heap %lu -> %lu", heap, mk_udi_heap_used());
	mk_pass("wire: unbound under load in both directions, the card is silent");

	if (!ping(1000, 0x100))
		return 0;
	if (!mk_unbind(nic_driver, MS) || mk_bound(nic_driver) || mk_bound("netmap"))
		return mk_fail("unbind of the second card");
	return mk_pass("user: still works after that, then unbound");
}
