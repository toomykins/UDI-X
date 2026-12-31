/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Rocker switches whose ports end in QEMU's gateway or in drive.py, which
 * compares every byte and asks QEMU for the state of the switch. */
#define UDI_VERSION	0x101
#define UDI_NIC_VERSION	0x101
#include <udi.h>
#include <udi_nic.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_nic.h"
#include "netctl.h"
#include "rocker_hw.h"

#define MS	5000UL
#define HEADER	16		/* of a test frame: addresses, type, number */
#define PORT_MEMORY (41 * 4096UL)	/* of the driver, for one port */
#define SMALL_PORT_MEMORY (21 * 4096UL)	/* the same with 62 ports */

static const mk_u8 host_mac[6] = { 2, 0, 0, 0, 0, 1 };
static const mk_u8 second_mac[6] = { 2, 0, 0, 0, 0, 0xAA };
static const mk_u8 group_a[6] = { 1, 0, 0x5E, 1, 2, 3 };
static const mk_u8 everyone[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

/* A port with a wire, or the one with the gateway */
typedef struct {
	const char *name;
	int	nic;			/* its number in mk_nic.h */
	mk_u8	mac[6];
} end_t;

static end_t a = { "a", -1, { 0x52, 0x54, 0, 0x10, 0, 1 } };
static end_t b = { "b", -1, { 0x52, 0x54, 0, 0x10, 0, 2 } };
static end_t c = { "c", -1, { 0x52, 0x54, 0, 0x20, 0, 1 } };
static end_t gw = { "gateway", -1, { 0x52, 0x54, 0, 0x10, 0, 3 } };
static const mk_pci_dev_t *dev;		/* the switch of the wires a and b */
static volatile mk_u32 *regs;		/* its registers */
static mk_u8 frame[2048];

/* ---- requests to drive.py ------------------------------------------------- */

static char text[128];
static unsigned ntext;

static void
say(const char *s)
{
	while (*s && ntext < sizeof text - 1)
		text[ntext++] = *s++;
	text[ntext] = 0;
}

static void
say_number(unsigned v)
{
	char d[12];
	unsigned n = sizeof d;

	d[--n] = 0;
	do
		d[--n] = (char)('0' + v % 10);
	while ((v /= 10) != 0);
	say(" ");
	say(d + n);
}

static void
say_mac(const mk_u8 *m)
{
	static const char hex[] = "0123456789abcdef";
	char d[13];
	int i;

	for (i = 0; i < 12; i++)
		d[i] = hex[m[i / 2] >> (i % 2 ? 0 : 4) & 15];
	d[12] = 0;
	say(" ");
	say(d);
}

static int
host(void)
{
	ntext = 0;
	return mk_host(text, 0, 0);
}

static int
host_does(const char *what)
{
	say(what);
	return host();
}

static int
host_wire(const char *what, const end_t *e, const mk_u8 *mac)
{
	say(what);
	say(" ");
	say(e->name);
	say_mac(mac);
	return host();
}

static int
host_frames(const char *what, const end_t *e, unsigned first, unsigned count,
	    const mk_u8 *mac)
{
	say(what);
	say(" ");
	say(e->name);
	say_number(first);
	say_number(count);
	say_mac(mac);
	return host();
}

/* ---- frames ------------------------------------------------------------------ */

static unsigned
size(unsigned number)			/* 16 to 1514. drive.py has the same. */
{
	return 16 + number * 397 % 1499;
}

static int
send(const end_t *e, const mk_u8 *f, unsigned len)
{
	mk_u64 end = mk_ticks + MS;
	int r;

	while ((r = mk_nic_tx(e->nic, f, len)) == -1 && mk_ticks < end)
		mk_udi_run(1);
	(void)mk_udi_poll();
	return r == 0 || mk_fail("rocker %s: frame not accepted: %d", e->name, r);
}

static int
send_to(const end_t *e, unsigned number, const mk_u8 *dst, const mk_u8 *src)
{
	unsigned i, len = size(number);

	memcpy(frame, dst, 6);
	memcpy(frame + 6, src, 6);
	frame[12] = 0x88; frame[13] = 0xB5;
	frame[14] = (mk_u8)(number >> 8); frame[15] = (mk_u8)number;
	for (i = HEADER; i < len; i++)
		frame[i] = mk_pattern(number, i - HEADER);
	return send(e, frame, len);
}

static int
send_numbered(const end_t *e, unsigned number, const mk_u8 *src)
{
	return send_to(e, number, host_mac, src);
}

/* The next frame's length, or 0 after ms. */
static int
receive(const end_t *e, unsigned long ms)
{
	mk_u64 end = mk_ticks + ms;
	int r;

	while ((r = mk_nic_rx(e->nic, frame, sizeof frame)) == 0 && mk_ticks < end)
		mk_udi_run(1);
	return r;
}

static int
silent(const char *what, const end_t *e)
{
	int r = receive(e, 100);

	return r == 0 || mk_fail("rocker %s %s: %d unexpected bytes, frame %u", what, e->name,
				 r, frame[14] << 8 | frame[15]);
}

/* The next frame has to be this one, with the length that was sent. */
static int
expect_from(const char *what, const end_t *e, unsigned number, unsigned len,
	    const mk_u8 *dst, const mk_u8 *src)
{
	unsigned i, at = 0;
	int r = receive(e, MS);
	mk_u8 want;

	if (r != (int)len)
		return mk_fail("rocker %s %s: frame %u: %d bytes instead of %u (number %u)",
			       what, e->name, number, r, len, frame[14] << 8 | frame[15]);
	if (memcmp(frame, dst, 6) || memcmp(frame + 6, src, 6))
		return mk_fail("rocker %s %s: frame %u: wrong addresses", what, e->name, number);
	if (frame[12] == 0x81)
		at = 4;
	if ((frame[at + 14] << 8 | frame[at + 15]) != (int)number)
		return mk_fail("rocker %s %s: frame %u instead of %u", what, e->name,
			       frame[at + 14] << 8 | frame[at + 15], number);
	for (i = HEADER; i < len - at; i++)
		if (frame[at + i] != (want = mk_pattern(number, i - HEADER)))
			return mk_fail("rocker %s %s: frame %u, %u bytes: byte %u is %02x, not %02x",
				       what, e->name, number, len, i, frame[at + i], want);
	return 1;
}

static int
expect_sized(const char *what, const end_t *e, unsigned number, unsigned len,
	     const mk_u8 *dst)
{
	return expect_from(what, e, number, len, dst, host_mac);
}

static int
expect(const char *what, const end_t *e, unsigned number)
{
	return expect_sized(what, e, number, size(number), e->mac);
}

/* A frame each way. */
static int
ping(const char *what, const end_t *e, unsigned number)
{
	return send_numbered(e, number, e->mac) && host_frames("sent", e, number, 1, e->mac) &&
	       host_frames("send", e, number + 1, 1, e->mac) && expect(what, e, number + 1);
}

/* ---- the mapper -------------------------------------------------------------- */

static int
info(const end_t *e, netinfo_t *n)
{
	int st = netctl_info(e->nic, n, 0);

	return st == UDI_OK || mk_fail("rocker statistics: status %x", st);
}

static int
control(const end_t *e, unsigned command, void *data, unsigned len)
{
	int st = netctl(e->nic, command, 0, data, len);

	return st == UDI_OK || mk_fail("rocker control request %u: status %x", command, st);
}

static int
find_nic(end_t *e)
{
	mk_u8 mac[6];
	int i;

	for (i = 0; i < mk_nic_count(); i++)
		if (mk_nic_mac(i, mac) == 0 && memcmp(mac, e->mac, 6) == 0) {
			e->nic = i;
			return 1;
		}
	return mk_fail("rocker: no NIC for port %s", e->name);
}

static int
all_up(void)
{
	int i;

	for (i = 0; i < mk_nic_count(); i++)
		if (mk_nic_link(i) != 1)
			return 0;
	return 1;
}

static int a_up(void) { return mk_nic_link(a.nic) == 1; }
static int a_down(void) { return mk_nic_link(a.nic) == 0; }
static int c_up(void) { return mk_nic_link(c.nic) == 1; }
static int b_down(void) { return mk_nic_link(b.nic) == 0; }

/* ---- the gateway ------------------------------------------------------------- */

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
	mk_u16 s;

	memcpy(f, to, 6);
	memcpy(f + 6, gw.mac, 6);
	f[12] = 8; f[13] = 0;
	memcpy(f + 14, ip, 20);
	f[16] = (mk_u8)((28 + len) >> 8); f[17] = (mk_u8)(28 + len);
	s = csum(f + 14, 20);
	f[24] = (mk_u8)(s >> 8); f[25] = (mk_u8)s;
	memset(ic, 0, 8);
	ic[0] = 8; ic[4] = 0x1B; ic[5] = 0x36;
	ic[6] = (mk_u8)(seq >> 8); ic[7] = (mk_u8)seq;
	for (i = 0; i < len; i++)
		ic[8 + i] = mk_pattern(seq, i);
	s = csum(ic, 8 + len);
	ic[2] = (mk_u8)(s >> 8); ic[3] = (mk_u8)s;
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
	mk_u8 to[6];
	unsigned k, n, len;
	int r;

	memcpy(request, arp, 42);
	memcpy(request + 6, gw.mac, 6);
	memcpy(request + 22, gw.mac, 6);
	if (!send(&gw, request, 42))
		return 0;
	if (receive(&gw, MS) < 42 || frame[21] != 2 || memcmp(frame, gw.mac, 6))
		return mk_fail("rocker gateway: no ARP reply");
	memcpy(to, frame + 22, 6);
	for (k = 0; k < 100; k++) {
		n = echo_request(request, to, k, len = k < 99 ? k * 14 : 1472);
		if (!send(&gw, request, n))
			return 0;
		do
			r = receive(&gw, MS);
		while (r > 0 && (frame[12] != 8 || frame[13] != 0));
		if (r < (int)n || frame[34] != 0 || memcmp(frame + 40, request + 40, 2 + len) ||
		    csum(frame + 34, 8 + len) != 0)
			return mk_fail("rocker gateway: echo %u of %u bytes: %d bytes back", k,
				       len, r);
	}
	return mk_pass("rocker gateway: ARP and 100 echoes of 0 to 1472 bytes");
}

/* ---- the wires --------------------------------------------------------------- */

static int
transmit(void)
{
	netinfo_t n;
	unsigned k;

	for (k = 0; k < 60; k++)
		if (!send_numbered(&a, k, a.mac))
			return 0;
	if (!host_frames("sent", &a, 0, 60, a.mac) || !host_does("quiet") || !info(&a, &n))
		return 0;
	if (n.tx_packets != 60 || n.tx_errors || n.tx_discards || !n.active || !n.link ||
	    n.mbps != 10000)
		return mk_fail("rocker transmit: %u sent, %u errors, %u dropped, %u Mb/s",
			       n.tx_packets, n.tx_errors, n.tx_discards, n.mbps);
	return mk_pass("rocker transmit: 60 frames of 16 to 1514 bytes");
}

/* Three times around the ring, in parts that it can hold. */
static int
receives(void)
{
	netinfo_t n;
	unsigned k;

	for (k = 0; k < 200; k++)
		if ((k % 50 == 0 && !host_frames("send", &a, 100 + k, 50, a.mac)) ||
		    !expect("receive", &a, 100 + k))
			return 0;
	if (!info(&a, &n))
		return 0;
	if (n.rx_packets != 200 || n.rx_errors)
		return mk_fail("rocker receive: %u frames and %u errors", n.rx_packets,
			       n.rx_errors);
	return mk_pass("rocker receive: 200 frames of 16 to 1514 bytes");
}

/* What comes in at one port, broadcasts included, goes nowhere else. */
static int
separate(void)
{
	static const end_t *const ends[] = { &a, &b, &c };
	unsigned k, i;

	for (i = 0; i < 3; i++)
		if (!host_frames("send", ends[i], 1000 + 20 * i, 10, ends[i]->mac) ||
		    !host_frames("send", ends[i], 1010 + 20 * i, 10, everyone))
			return 0;
	for (k = 0; k < 20; k++)
		for (i = 0; i < 3; i++)
			if (!expect_sized("ports", ends[i], 1000 + 20 * i + k,
					  size(1000 + 20 * i + k),
					  k < 10 ? ends[i]->mac : everyone))
				return 0;
	for (i = 0; i < 3; i++)
		if (!silent("ports", ends[i]))
			return 0;
	for (k = 0; k < 10; k++)
		for (i = 0; i < 3; i++)
			if (!send_numbered(ends[i], 1100 + 10 * i + k, ends[i]->mac))
				return 0;
	for (i = 0; i < 3; i++)
		if (!host_frames("sent", ends[i], 1100 + 10 * i, 10, ends[i]->mac))
			return 0;
	return silent("ports", &gw) && host_does("quiet") && host_does("ports sw1 uuu") &&
	       host_does("ports sw2 u") && host_does("tables sw1 9 2") &&
	       host_does("tables sw2 5 2") &&
	       mk_pass("rocker ports of two switches keep their frames apart");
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

	if (!host_wire("filter", &a, a.mac))
		return 0;
	while ((r = receive(&a, MS)) > 0) {
		at = frame[12] == 0x81 ? 4 : 0;
		number = (unsigned)(frame[at + 14] << 8 | frame[at + 15]);
		if (number == 206)
			return got == want ||
			       mk_fail("rocker filter, %s: got %02x, not %02x", what, got, want);
		if (number < 200 || number > 205 || r != (number == 205 ? 1518 : 100))
			break;
		got |= 1U << (number - 200);
	}
	return mk_fail("rocker filter, %s: got %02x, then %d bytes", what, got, r);
}

/* n groups, of which the last is group A */
static int
many_groups(unsigned n)
{
	static mk_u8 all[33 * 6];
	unsigned i;

	for (i = 0; i < n; i++) {
		memcpy(all + 6 * i, group_a, 6);
		all[6 * i + 4] = (mk_u8)(0x80 + n - 1 - i);
	}
	memcpy(all + 6 * (n - 1), group_a, 6);
	return control(&a, UDI_NIC_ADD_MULTI, all, 6 * n);
}

static int
filters(void)
{
	mk_u8 two[12];

	memcpy(two, group_a, 6);		/* not in the new set: index 1 */
	two[5] = 4;
	memcpy(two + 6, group_a, 6);
	return one_of_each("plain", OWN | TAGGED) &&
	       many_groups(32) && one_of_each("32 groups", OWN | TAGGED | GROUP_A) &&
	       /* more than the driver's table holds: all of them */
	       many_groups(33) && one_of_each("33 groups", OWN | TAGGED | GROUP_A | GROUP_B) &&
	       netctl(a.nic, UDI_NIC_ADD_MULTI, 1, two, 12) == UDI_OK &&
	       one_of_each("one group", OWN | TAGGED | GROUP_A) &&
	       control(&a, UDI_NIC_ALLMULTI_ON, 0, 0) &&
	       one_of_each("all groups", OWN | TAGGED | GROUP_A | GROUP_B) &&
	       control(&a, UDI_NIC_ALLMULTI_OFF, 0, 0) &&
	       control(&a, UDI_NIC_PROMISC_ON, 0, 0) && one_of_each("promiscuous", ALL) &&
	       control(&a, UDI_NIC_PROMISC_OFF, 0, 0) &&
	       one_of_each("one group again", OWN | TAGGED | GROUP_A) &&
	       control(&a, UDI_NIC_DEL_MULTI, 0, 0) && one_of_each("no group", OWN | TAGGED) &&
	       mk_pass("rocker filters: own address, groups, promiscuous");
}

/* A tag has to survive the switch, whatever is in it. */
static int
tags(void)
{
	static const mk_u16 tag[] = { 0x0000, 0xE001, 0x0FFE };
	unsigned k;

	if (!host_wire("tags", &a, a.mac))
		return 0;
	for (k = 0; k < 3; k++) {
		if (!expect_sized("tags", &a, 210 + k, 104, a.mac))
			return 0;
		if (frame[12] != 0x81 || (frame[14] << 8 | frame[15]) != tag[k])
			return mk_fail("rocker tags: %02x%02x instead of %04x", frame[14],
				       frame[15], tag[k]);
	}
	return mk_pass("rocker VLAN tags arrive unchanged");
}

static int
address(void)
{
	mk_u8 now[6], factory[6], bad[6];
	int st;

	memcpy(now, second_mac, 6);
	memcpy(bad, group_a, 6);
	memset(factory, 0, 6);
	if (!control(&a, UDI_NIC_SET_CURR_MAC, now, 6) || !one_of_each("new address", SECOND) ||
	    !send_numbered(&a, 300, second_mac) || !host_frames("sent", &a, 300, 1, second_mac))
		return 0;
	st = netctl(a.nic, UDI_NIC_SET_CURR_MAC, 0, bad, 6);
	memset(now, 0, 6);
	if (!control(&a, UDI_NIC_GET_CURR_MAC, now, 6) ||
	    !control(&a, UDI_NIC_GET_FACT_MAC, factory, 6))
		return 0;
	if (st == UDI_OK || memcmp(now, second_mac, 6) || memcmp(factory, a.mac, 6))
		return mk_fail("rocker address: group address: status %x, now ..%02x, factory ..%02x",
			       st, now[5], factory[5]);
	return control(&a, UDI_NIC_SET_CURR_MAC, factory, 6) &&
	       one_of_each("old address", OWN | TAGGED) &&
	       mk_pass("rocker address changed and restored, a group address refused");
}

static int
large_frames(void)
{
	netinfo_t n;

	if (!host_wire("large", &a, a.mac) ||
	    !expect_sized("large frames", &a, 313, 1518, a.mac) || !info(&a, &n))
		return 0;
	if (n.rx_errors != 3)
		return mk_fail("rocker large frames: %u errors", n.rx_errors);
	return mk_pass("rocker frames of 1519 to 9000 bytes dropped and counted");
}

/* A request during which the driver does not run. */
static int
host_alone(const char *what)
{
	mk_u64 end = mk_ticks + 10000;

	mk_printf("HOST: %s\n", what);
	while (mk_getc() != '\n')
		if (mk_ticks > end)
			return mk_fail("rocker: the host does not answer: %s", what);
	return 1;
}

/* The driver gets no time while 100 frames arrive. */
static int
overrun(void)
{
	unsigned k;

	if (!host_alone("send a 400 100 525400100001"))
		return 0;
	for (k = 0; k < 63; k++)
		if (!expect("overrun", &a, 400 + k))
			return 0;
	return silent("overrun", &a) && ping("overrun", &a, 510) &&
	       mk_pass("rocker overrun: 63 frames kept, the others lost");
}

/* ---- link and state ------------------------------------------------------------ */

static int
link(void)
{
	unsigned k;

	if (!host_does("link sw1.0 off"))
		return 0;
	if (!mk_wait(a_down, MS) || mk_nic_link(b.nic) != 1)
		return mk_fail("rocker link: state %d, neighbour %d", mk_nic_link(a.nic),
			       mk_nic_link(b.nic));
	for (k = 0; k < 3; k++)
		if (!send_numbered(&a, 520 + k, a.mac))
			return 0;
	mk_udi_run(100);
	if (!host_does("quiet") || !ping("link", &b, 530) || !host_does("link sw1.0 on"))
		return 0;
	if (!mk_wait(a_up, MS))
		return mk_fail("rocker link: still down");
	if (!host_frames("sent", &a, 520, 3, a.mac))
		return 0;
	/* 24 events, of which the ring takes 15, before the driver looks. The
	 * last one that it takes says that port a is up. */
	if (!host_alone("link sw1.1 off") || !host_alone("links sw1.0 23"))
		return 0;
	if (!mk_wait(a_down, MS) || !mk_wait(b_down, MS) || !host_does("link sw1.0 on") ||
	    !host_does("link sw1.1 on") || !mk_wait(all_up, MS))
		return mk_fail("rocker link: states %d and %d after many changes",
			       mk_nic_link(a.nic), mk_nic_link(b.nic));
	return ping("link", &a, 540) &&
	       mk_pass("rocker link of one port down and up, 3 frames waited for it");
}

static int
disabled(void)
{
	int off = netctl_enable(a.nic, 0), on;

	/* a request that has to be in force later */
	mk_udi_run(20);
	if (!host_does("ports sw1 -uu") || !host_frames("send", &a, 550, 1, a.mac) ||
	    !ping("disable", &b, 560) || !control(&a, UDI_NIC_PROMISC_ON, 0, 0))
		return 0;
	on = netctl_enable(a.nic, 1);
	if (off != UDI_OK || on != UDI_OK || !mk_wait(a_up, MS))
		return mk_fail("rocker disable: status %x, enable: %x", off, on);
	return host_does("ports sw1 uuu") && silent("enable", &a) && ping("enable", &a, 570) &&
	       one_of_each("set while disabled", ALL) &&
	       control(&a, UDI_NIC_PROMISC_OFF, 0, 0) &&
	       one_of_each("after that", OWN | TAGGED) &&
	       mk_pass("rocker port disabled and enabled");
}

/* ---- faults --------------------------------------------------------------------- */

static int
works(const char *what, unsigned number)
{
	return (mk_wait(all_up, MS) || mk_fail("rocker %s: no link", what)) &&
	       ping(what, &a, number) && ping(what, &b, number + 2) &&
	       ping(what, &c, number + 4) && host_does("tables sw1 9 2") &&
	       host_does("quiet");
}

static int
reset_request(void)
{
	return control(&a, UDI_NIC_HW_RESET, 0, 0) && works("reset", 600) &&
	       mk_pass("rocker reset on request, all ports back");
}

static unsigned discards;

static int
dropped(void)
{
	netinfo_t n;

	return netctl_info(a.nic, &n, 0) == UDI_OK && n.tx_discards != discards;
}

/* A frame that the switch does not take: the driver notices. */
static int
stalls(const char *what, unsigned number)
{
	netinfo_t n;

	if (!info(&a, &n))
		return 0;
	discards = n.tx_discards;
	return send_numbered(&a, number, a.mac) &&
	       (mk_wait(dropped, 10000) || mk_fail("rocker %s: not noticed", what));
}

/* The guest resets a ring behind the driver's back. */
static int
ring_lost(void)
{
	mk_u64 start = mk_ticks;

	regs[(R_RING(RING_TX(0)) + RING_CTRL) / 4] = RING_RESET;
	return stalls("ring lost", 610) &&
	       (mk_ticks - start >= 1900 || mk_fail("rocker ring lost: too early")) &&
	       works("ring lost", 620) &&
	       mk_pass("rocker transmit timeout, then recovered");
}

static int
enabled_again(void)
{
	return regs[R_ENABLE / 4] == 0xE;		/* ports 1 to 3 */
}

/* And the whole switch. */
static int
switch_reset(void)
{
	regs[R_CONTROL / 4] = CONTROL_RESET;
	return host_alone("ports sw1 ---") && host_alone("tables sw1 0 0") &&
	       (mk_wait(enabled_again, MS) || mk_fail("rocker switch reset: not noticed")) &&
	       works("switch reset", 640) &&
	       mk_pass("rocker switch lost its tables, then recovered");
}

/* The registers are out of reach for a while. */
static int
switch_absent(void)
{
	mk_u32 cmd = mk_pci_read(dev->bdf, 4, 2);
	int st, ok;

	mk_pci_write(dev->bdf, 4, 2, cmd & ~2U);
	ok = send_numbered(&a, 650, a.mac) &&
	     (mk_wait(b_down, 10000) || mk_fail("rocker switch absent: not noticed"));
	mk_udi_run(2500);			/* two more attempts */
	(void)netctl_enable(b.nic, 0);
	st = netctl_enable(b.nic, 1);
	mk_pci_write(dev->bdf, 4, 2, cmd);
	if (!ok)
		return 0;
	if (st == UDI_OK || !mk_wait(a_up, MS))
		return mk_fail("rocker switch absent: enable: %x, link %d", st, mk_nic_link(a.nic));
	/* the port that could not be enabled is off, the others are back */
	st = host_does("ports sw1 u-u") ? netctl_enable(b.nic, 1) : -1;
	return (st == UDI_OK || mk_fail("rocker switch absent: enable: %x", st)) &&
	       works("switch absent", 660) &&
	       mk_pass("rocker registers out of reach, then recovered");
}

/* ---- the end --------------------------------------------------------------------- */

static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used(), now;
	unsigned k;

	if (!host_does("link sw1.0 off"))
		return 0;
	if (!mk_wait(a_down, MS))
		return mk_fail("rocker unbind: link still up");
	for (k = 0; k < 5; k++)
		if (!send_numbered(&a, 700 + k, a.mac))
			return 0;
	mk_udi_run(10);
	if (!mk_unbind("udi_rocker", MS))
		return mk_fail("rocker unbind did not finish");
	now = mk_udi_heap_used();
	if (mk_bound("udi_rocker") != 1 || mk_bound("netmap") != 1 ||
	    now + 3 * PORT_MEMORY > heap)
		return mk_fail("rocker unbind: %d bound, heap %lu -> %lu",
			       mk_bound("udi_rocker"), heap, now);
	/* off, and it no longer knows the memory */
	for (k = 0; k < 8; k++)
		if (regs[(R_RING(k) + RING_ADDR) / 4] || regs[(R_RING(k) + RING_SIZE) / 4])
			return mk_fail("rocker unbind: ring %u still there", k);
	if (!host_does("ports sw1 ---") || !host_does("tables sw1 0 0") ||
	    !host_does("link sw1.0 on") || !host_frames("send", &b, 710, 1, b.mac) ||
	    !ping("unbind", &c, 720) || !host_does("quiet"))
		return 0;
	return mk_pass("rocker unbound with 5 frames waiting, the other switch works");
}

/* The registers of the other switch are out of reach during its unbind. So it
 * goes on, and it still writes to the driver's memory: that must not be freed. */
static int
unbind_deaf(void)
{
	const mk_pci_dev_t *other = mk_pci_by_id(0x1B36, 0x0006, 1);
	volatile mk_u32 *r = mk_mmio_map(other->bar[0].base, REG_SIZE);
	mk_u32 cmd = mk_pci_read(other->bdf, 4, 2);
	unsigned long heap = mk_udi_heap_used(), now;
	int ok;

	mk_pci_write(other->bdf, 4, 2, cmd & ~2U);
	ok = mk_unbind("udi_rocker", MS);
	mk_pci_write(other->bdf, 4, 2, cmd);
	now = mk_udi_heap_used();
	if (!ok || mk_bound("udi_rocker") || mk_bound("netmap") || now + PORT_MEMORY < heap)
		return mk_fail("rocker unbind without registers: %d, %d bound, heap %lu -> %lu",
			       ok, mk_bound("udi_rocker"), heap, now);
	/* It does go on. */
	if (!host_does("ports sw2 u") || !host_frames("send", &c, 730, 3, c.mac))
		return 0;
	r[R_CONTROL / 4] = CONTROL_RESET;
	return host_does("ports sw2 -") && host_does("bye") &&
	       mk_pass("rocker unbound without registers, memory kept");
}

/* Load the driver while the registers of one or both switches are elsewhere. */
static int
load_deaf(int both)
{
	const mk_pci_dev_t *other = mk_pci_by_id(0x1B36, 0x0006, 1);
	mk_u32 bar = mk_pci_read(dev->bdf, 0x10, 4), bar2 = mk_pci_read(other->bdf, 0x10, 4);
	int st;

	mk_pci_write(dev->bdf, 0x10, 4, bar + 0x100000);
	if (both)
		mk_pci_write(other->bdf, 0x10, 4, bar2 + 0x100000);
	st = netctl_load("udi_rocker");
	mk_udi_run(20);
	mk_pci_write(dev->bdf, 0x10, 4, bar);
	mk_pci_write(other->bdf, 0x10, 4, bar2);
	return st;
}

static int
load_again(void)
{
	unsigned long heap, now;
	int k, st;

	netctl_unload("udi_rocker");
	mk_udi_run(20);
	heap = mk_udi_heap_used();
	for (k = 0; k < 3; k++) {
		st = load_deaf(1);
		now = mk_udi_heap_used();
		if (st != UDI_STAT_CANNOT_BIND || mk_bound("udi_rocker") || now > heap)
			return mk_fail("rocker without registers: status %x, %d bound, heap "
				       "%lu -> %lu", st, mk_bound("udi_rocker"), heap, now);
	}
	/* Only the first one is refused. */
	st = load_deaf(0);
	if (st != UDI_OK || mk_bound("udi_rocker") != 1 || !find_nic(&c) ||
	    !mk_wait(c_up, MS) || !ping("load", &c, 670))
		return mk_fail("rocker without one switch: status %x, %d bound", st,
			       mk_bound("udi_rocker"));
	mk_udi_run(20);			/* the mapper returns the last frame */
	netctl_unload("udi_rocker");
	mk_udi_run(20);
	now = mk_udi_heap_used();
	if (now > heap)
		return mk_fail("rocker unload: heap %lu -> %lu", heap, now);
	st = netctl_load("udi_rocker");
	if (st != UDI_OK || mk_bound("udi_rocker") != 2 || mk_bound("netmap") != 4)
		return mk_fail("rocker load: status %x, %d bound", st, mk_bound("udi_rocker"));
	return find_nic(&a) && find_nic(&b) && find_nic(&c) && works("load", 680) &&
	       mk_pass("rocker refused without registers, then bound again");
}

/* ---- 62 ports --------------------------------------------------------------------- */

static char states[80];

static int
port_states(unsigned off)		/* all up but this one, from 1 on */
{
	unsigned i;

	memcpy(states, "ports sw1 ", 10);
	for (i = 0; i < MAX_PORTS; i++)
		states[10 + i] = i + 1 == off ? '-' : 'u';
	states[10 + i] = 0;
	return host_does(states);
}

/* run.sh puts ports 2 and 3 on a hub, 4 and 5 on the next, and so on, but not
 * 32 and 33. Each one sends a frame to its neighbour and gets one. None of the
 * numbers gives a frame that would be padded. */
static int
hubs(const end_t *port)
{
	const end_t *to;
	int p;

	for (p = 2; p < MAX_PORTS; p++)
		if (p / 2 != 16 &&
		    !send_to(&port[p], 2000 + 2 * p, port[p ^ 1].mac, port[p].mac))
			return 0;
	for (p = 2; p < MAX_PORTS; p++) {
		to = &port[p ^ 1];
		if (p / 2 != 16 &&
		    !expect_from("hubs", to, 2000 + 2 * p, size(2000 + 2 * p), to->mac,
				 port[p].mac))
			return 0;
	}
	mk_udi_run(50);
	for (p = 1; p <= MAX_PORTS; p++)
		if (receive(&port[p], 0) != 0)
			return mk_fail("rocker hubs: port %d: another frame", p);
	return host_does("quiet") && mk_pass("rocker 58 other ports: a frame each way");
}

static int
wide(void)
{
	static end_t port[MAX_PORTS + 1];
	unsigned long heap;
	unsigned seen[2] = { 0, 0 };
	mk_u8 mac[6];
	int i;

	a.mac[3] = b.mac[3] = c.mac[3] = 0x3E;
	b.mac[5] = 32;
	c.mac[5] = 62;
	if (mk_nic_count() != MAX_PORTS || !mk_wait(all_up, MS))
		return mk_fail("rocker wide: %d NICs", mk_nic_count());
	for (i = 0; i < MAX_PORTS; i++) {
		if (mk_nic_mac(i, mac) != 0 || mac[3] != 0x3E || mac[5] < 1 || mac[5] > 62)
			return mk_fail("rocker wide: NIC %d: address ..%02x", i, mac[5]);
		seen[mac[5] / 32] |= 1U << mac[5] % 32;
		port[mac[5]].name = "port";
		port[mac[5]].nic = i;
		memcpy(port[mac[5]].mac, mac, 6);
	}
	if (seen[0] != 0xFFFFFFFEU || seen[1] != 0x7FFFFFFFU)
		return mk_fail("rocker wide: ports %x %x", seen[0], seen[1]);
	if (!port_states(0) || !host_does("tables sw1 127 2"))
		return 0;
	mk_pass("rocker 62 ports, all with a link");

	if (!find_nic(&a) || !find_nic(&b) || !find_nic(&c) || !ping("wide", &a, 10) ||
	    !ping("wide", &b, 20) || !ping("wide", &c, 30) || !host_does("quiet"))
		return 0;
	mk_pass("rocker ports 1, 32 and 62 of 62: frames both ways");
	gw = port[33];
	if (!hubs(port) || !gateway())
		return 0;

	if (netctl_enable(b.nic, 0) != UDI_OK)
		return mk_fail("rocker wide: port 32 not disabled");
	mk_udi_run(20);
	if (!port_states(32) || !ping("wide", &c, 40) ||
	    netctl_enable(b.nic, 1) != UDI_OK || !port_states(0) || !ping("wide", &b, 50))
		return mk_fail("rocker wide: port 32 alone");
	mk_pass("rocker port 32 of 62 off and on");

	heap = mk_udi_heap_used();
	if (!mk_unbind("udi_rocker", 10000) || mk_bound("netmap") ||
	    mk_udi_heap_used() + MAX_PORTS * SMALL_PORT_MEMORY > heap)
		return mk_fail("rocker wide: unbind: %d mappers bound, heap %lu -> %lu",
			       mk_bound("netmap"), heap, mk_udi_heap_used());
	return host_does("bye") && mk_pass("rocker switch with 62 ports unbound");
}

static void
test(void)
{
	mk_udi_report();
	dev = mk_pci_by_id(0x1B36, 0x0006, 0);
	if (!dev) {
		mk_fail("rocker: no switch");
		return;
	}
	regs = mk_mmio_map(dev->bar[0].base, REG_SIZE);
	if (mk_variant()[0] == 'w') {
		(void)wide();
		return;
	}
	if (mk_nic_count() != 4 || !mk_wait(all_up, MS)) {
		mk_fail("rocker: %d NICs, or no link", mk_nic_count());
		return;
	}
	(void)(find_nic(&a) && find_nic(&b) && find_nic(&c) && find_nic(&gw) &&
	       gateway() && transmit() && receives() && separate() && filters() && tags() &&
	       address() && large_frames() && overrun() && link() && disabled() &&
	       reset_request() && ring_lost() && switch_reset() && switch_absent() &&
	       load_again() && unbind() && unbind_deaf());
}

MK_GROUP = { .name = "rocker", .test = test };
