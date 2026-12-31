/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's e1000-82544gc, e1000-82545em and e1000e through udi_em. drive.py is
 * at the other end of the cables. It checks what the NICs send, and makes
 * what they receive. */
#include <stdarg.h>
#define UDI_VERSION	0x101
#define UDI_NIC_VERSION	0x101
#include <udi.h>
#include <udi_nic.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_nic.h"
#include "netctl.h"

#define MS	10000UL
#define MIN	60U
#define MAX	1514U
#define HDR	14U
#define DATA	0xB5		/* EtherType 88B5 */
#define ECHO	0xB6		/* EtherType 88B6: the host sends it back */

/* Fewer frames than the driver has receive descriptors. More at once may be
 * lost, as on a real NIC: see overrun(). */
#define PART	24U

/* Without interrupts the driver looks at its rings every 500 ms, so ROUNDS
 * exchanges in turn would need far longer than this. */
#define ROUNDS	64
#define FAST	8000UL

struct nic {
	const char *name;
	mk_u16	device;
	const mk_pci_dev_t *pci;	/* 0: not in this machine */
	int	unit;			/* for mk_nic_*, or -1 */
	mk_u8	mac[6];
	unsigned sent, got;		/* for together() */
	mk_u64	others;			/* interrupts for its neighbours alone */
};

static struct nic nics[] = {
	{ "82544gc", 0x100c, 0, -1, { 0x52, 0x54, 0, 0x4d, 0x45, 1 }, 0, 0, 0 },
	{ "82545em", 0x100f, 0, -1, { 0x52, 0x54, 0, 0x4d, 0x45, 2 }, 0, 0, 0 },
	{ "e1000e", 0x10d3, 0, -1, { 0x52, 0x54, 0, 0x4d, 0x45, 3 }, 0, 0, 0 }
};
#define NICS	(int)(sizeof nics / sizeof nics[0])

static const mk_u8 host_mac[6] = { 2, 0x55, 0x4d, 0x4b, 0, 0 };
static mk_u8 frame[2048];

static int
same(const char *a, const char *b)
{
	return strlen(a) == strlen(b) && memcmp(a, b, strlen(a)) == 0;
}

/* Frame k of a batch. drive.py has the same function. */
static unsigned
length(unsigned k, unsigned low, unsigned step)
{
	return low + k * step % (MAX + 1 - low);
}

/* ---- frames ------------------------------------------------------------------ */

/* 0 if the NIC took the frame, as mk_nic_tx. */
static int
send(struct nic *n, unsigned type, mk_u32 seed, unsigned len)
{
	unsigned i;

	memcpy(frame, host_mac, 6);
	memcpy(frame + 6, n->mac, 6);
	frame[12] = 0x88;
	frame[13] = (mk_u8)type;
	for (i = HDR; i < len; i++)
		frame[i] = mk_pattern(seed, i - HDR);
	return mk_nic_tx(n->unit, frame, len);
}

/* As send, and waits for room. */
static int
send_wait(struct nic *n, unsigned type, mk_u32 seed, unsigned len)
{
	mk_u64 end = mk_ticks + MS;
	int r;

	while ((r = send(n, type, seed, len)) == -1 && mk_ticks < end)
		mk_udi_run(1);
	return r;
}

/* The next frame's length, or 0 after ms. */
static int
receive(struct nic *n, unsigned long ms)
{
	mk_u64 end = mk_ticks + ms;
	int r;

	while ((r = mk_nic_rx(n->unit, frame, sizeof frame)) == 0 && mk_ticks < end)
		if (!mk_udi_poll())
			mk_idle();
	return r;
}

/* Is it this one? "to" is the destination address, or 0 for our own. */
static int
check(struct nic *n, const char *what, unsigned k, int r, unsigned type, const mk_u8 *to,
      mk_u32 seed, unsigned len)
{
	unsigned i;

	if (r != (int)len)
		return mk_fail("%s %s: frame %u has %d bytes, not %u", n->name, what, k, r, len);
	if (memcmp(frame, to ? to : n->mac, 6) != 0 || memcmp(frame + 6, host_mac, 6) != 0 ||
	    frame[12] != 0x88 || frame[13] != type)
		return mk_fail("%s %s: frame %u has a wrong header", n->name, what, k);
	for (i = HDR; i < len; i++)
		if (frame[i] != mk_pattern(seed, i - HDR))
			return mk_fail("%s %s: frame %u, byte %u is %02x, not %02x", n->name,
				       what, k, i, frame[i], mk_pattern(seed, i - HDR));
	return 1;
}

/* One frame out and back. */
static int
echo(struct nic *n, const char *what, mk_u32 seed, unsigned len)
{
	int r = send_wait(n, ECHO, seed, len);

	if (r != 0)
		return mk_fail("%s %s: cannot send (%d)", n->name, what, r);
	return check(n, what, seed, receive(n, MS), ECHO, 0, seed, len);
}

static int __attribute__((format(printf, 1, 2)))
ask(const char *fmt, ...)
{
	char line[80];
	va_list ap;

	va_start(ap, fmt);
	mk_vsnprintf(line, sizeof line, fmt, ap);
	va_end(ap);
	return mk_host(line, 0, 0);
}

/* Send count frames and have the host compare them. */
static int
send_batch(struct nic *n, mk_u32 seed, unsigned count, unsigned low, unsigned step)
{
	unsigned k;
	int r;

	for (k = 0; k < count; k++)
		if ((r = send_wait(n, DATA, seed + k, length(k, low, step))) != 0)
			return mk_fail("%s transmit: frame %u refused (%d)", n->name, k, r);
	return ask("sent %s %u %u %u %u", n->name, seed, count, low, step);
}

/* Have the host send count frames, a part at a time, and compare them. */
static int
receive_batch(struct nic *n, mk_u32 seed, unsigned count, unsigned low, unsigned step)
{
	unsigned k;

	for (k = 0; k < count; k++) {
		if (k % PART == 0 && !ask("send %s %u %u %u %u %u", n->name, seed, k,
					  k + PART < count ? k + PART : count, low, step))
			return 0;
		if (!check(n, "receive", k, receive(n, MS), DATA, 0, seed + k,
			   length(k, low, step)))
			return 0;
	}
	return 1;
}

/* ---- the checks on one NIC, in order ------------------------------------------- */

static struct nic *current;
static int link_is_up(void) { return mk_nic_link(current->unit) == 1; }
static int link_is_down(void) { return mk_nic_link(current->unit) == 0; }

static int
ready(struct nic *n)
{
	mk_u8 mac[6];
	int i;

	for (i = 0; i < mk_nic_count(); i++)
		if (mk_nic_mac(i, mac) == 0 && memcmp(mac, n->mac, 6) == 0)
			n->unit = i;
	if (n->unit < 0 || !same(mk_nic_driver(n->unit), "udi_em"))
		return mk_fail("%s: no NIC with its address", n->name);
	current = n;
	if (!mk_wait(link_is_up, MS))
		return mk_fail("%s: no link", n->name);
	return mk_pass("%s has its address and a link", n->name);
}

static int
transmit(struct nic *n)
{
	return send_batch(n, 100, 64, HDR, 1) &&		/* 14 to 77 bytes */
	       send_batch(n, 200, 64, MAX - 63, 1) &&		/* 1451 to 1514 */
	       send_batch(n, 300, 200, MIN, 397) &&
	       mk_pass("%s sends 328 frames of 14 to 1514 bytes", n->name);
}

static int
take(struct nic *n)
{
	return receive_batch(n, 1100, 64, MIN, 1) &&
	       receive_batch(n, 1200, 64, MAX - 63, 1) &&
	       receive_batch(n, 1300, 200, MIN, 397) &&
	       mk_pass("%s receives 328 frames of 60 to 1514 bytes", n->name);
}

/* Far more frames than descriptors while the driver does not run. What does
 * arrive has to be intact and in order. The host compares the number of the
 * others with the device's count of missed frames. */
#define BURST	200U
static int
overrun(struct nic *n)
{
	unsigned got = 0, k = 0;
	mk_u64 end;
	int r;

	if (!ask("burst %s 1600 %u %u %u", n->name, BURST, MIN, 397U))
		return 0;
	for (end = mk_ticks + 300; mk_ticks < end;)
		;			/* not mk_idle(): UDI has to rest */
	while ((r = receive(n, 1000)) > 0) {
		while (k < BURST && ((unsigned)r != length(k, MIN, 397) ||
				     frame[HDR] != mk_pattern(1600 + k, 0)))
			k++;
		if (!check(n, "overrun", k, r, DATA, 0, 1600 + k, length(k, MIN, 397)))
			return 0;
		k++;
		got++;
	}
	return ask("missed %s %u %u", n->name, BURST, got) &&
	       echo(n, "after the overrun", 1900, 1000) &&
	       mk_pass("%s survives a burst of %u frames", n->name, BURST);
}

static int
filter(struct nic *n)
{
	static const mk_u8 all[6] = { 255, 255, 255, 255, 255, 255 };

	return ask("filter %s", n->name) &&
	       check(n, "filter", 3, receive(n, MS), DATA, all, 3, 100) &&
	       check(n, "filter", 6, receive(n, MS), DATA, 0, 6, 1518) &&
	       check(n, "filter", 7, receive(n, MS), DATA, 0, 7, 100) &&
	       (receive(n, 100) == 0 || mk_fail("%s filter: one frame too many", n->name)) &&
	       mk_pass("%s drops other addresses and long frames, not broadcasts", n->name);
}

/* drive.py sends a frame to each of these, 100 bytes and more. */
#define OWN		0x01
#define STRANGER	0x02
#define GROUP_A		0x04
#define GROUP_B		0x08
#define ALL		0x10
#define LAST		0x20	/* our own address again */
static const mk_u8 dest[6][6] = {
	{ 0 }, { 0x52, 0x54, 0, 0x99, 0xaa, 0xbb }, { 1, 0, 0x5e, 0x5a, 0x9c, 0x63 },
	{ 1, 0, 0x5e, 0x7f, 0xff, 0xfa }, { 255, 255, 255, 255, 255, 255 }, { 0 }
};

/* Those in want arrive, and nothing in between. */
static int
sees(struct nic *n, const char *what, unsigned want)
{
	unsigned i;

	if (!ask("each %s", n->name))
		return 0;
	for (i = 0, want |= OWN | ALL | LAST; i < 6; i++)
		if ((want & 1U << i) &&
		    !check(n, what, i, receive(n, MS), DATA, dest[i][0] ? dest[i] : 0,
			   100 + i, 100 + i))
			return 0;
	return 1;
}

static int
control(struct nic *n, unsigned command, void *data, unsigned len)
{
	int st = netctl(n->unit, command, 0, data, len);

	return st == UDI_OK ||
	       mk_fail("%s: control request %u gives %x", n->name, command, (unsigned)st);
}

/* count groups. The last one is group A. */
static int
groups(struct nic *n, unsigned count)
{
	static mk_u8 list[129 * 6];
	unsigned i;

	for (i = 0; i < count; i++) {
		memcpy(list + 6 * i, dest[2], 6);
		list[6 * i + 5] = (mk_u8)(0x63 + count - 1 - i);
	}
	return control(n, UDI_NIC_ADD_MULTI, list, 6 * count);
}

/* A reset on request must keep the filter. */
static int
modes(struct nic *n)
{
	mk_u8 mac[6] = { 0 };

	return control(n, UDI_NIC_GET_CURR_MAC, mac, 6) &&
	       (memcmp(mac, n->mac, 6) == 0 || mk_fail("%s: wrong address", n->name)) &&
	       sees(n, "without groups", 0) &&
	       groups(n, 1) && sees(n, "with a group", GROUP_A) &&
	       netctl(n->unit, UDI_NIC_ADD_MULTI, 9, mac, 6) != UDI_OK &&
	       control(n, UDI_NIC_HW_RESET, 0, 0) &&
	       echo(n, "in a reset", 1950, 900) &&	/* waits for its end */
	       sees(n, "after a reset", GROUP_A) &&
	       groups(n, 128) && sees(n, "with 128 groups", GROUP_A) &&
	       groups(n, 129) && sees(n, "with 129 groups", GROUP_A | GROUP_B) &&
	       control(n, UDI_NIC_PROMISC_ON, 0, 0) &&
	       sees(n, "promiscuous", STRANGER | GROUP_A | GROUP_B) &&
	       control(n, UDI_NIC_PROMISC_OFF, 0, 0) && groups(n, 0) &&
	       sees(n, "without groups again", 0) &&
	       control(n, UDI_NIC_ALLMULTI_ON, 0, 0) &&
	       sees(n, "with all groups", GROUP_A | GROUP_B) &&
	       control(n, UDI_NIC_ALLMULTI_OFF, 0, 0) &&
	       sees(n, "at last", 0) &&
	       mk_pass("%s filters groups, also after a reset", n->name);
}

static unsigned long heap_before;
/* It moves by 32 bytes and back. A lost control block is larger. */
static int heap_is_back(void) { return mk_udi_heap_used() <= heap_before + 64; }

/* Off and on again, each time with a full ring that does not move. The driver
 * has to give all control blocks back. */
static int
restart(struct nic *n)
{
	mk_u32 cmd = mk_pci_read(n->pci->bdf, 4, 2);
	netinfo_t off, on;
	unsigned k, queued;

	for (k = 0; k < 5; k++) {
		mk_pci_write(n->pci->bdf, 4, 2, cmd & ~4U);
		/* (the control blocks may still be on their way back) */
		queued = send_wait(n, DATA, 9000, 300) == 0;
		while (queued && queued < 100 && send(n, DATA, 9000, 300) == 0)
			queued++;
		(void)mk_udi_poll();
		if (netctl_enable(n->unit, 0) != UDI_OK ||
		    netctl_info(n->unit, &off, 0) != UDI_OK)
			return mk_fail("%s: disable %u did not finish", n->name, k);
		mk_pci_write(n->pci->bdf, 4, 2, cmd);
		if (queued < 8 || off.active)
			return mk_fail("%s: %u frames queued, active %u", n->name, queued,
				       off.active);
		if (!ask("stopped %s", n->name) ||
		    !control(n, k & 1 ? UDI_NIC_PROMISC_OFF : UDI_NIC_PROMISC_ON, 0, 0))
			return 0;
		if (netctl_enable(n->unit, 1) != UDI_OK || !mk_wait(link_is_up, MS))
			return mk_fail("%s: enable %u did not finish", n->name, k);
		if (!sees(n, "after a restart", k & 1 ? 0 : STRANGER | GROUP_A | GROUP_B))
			return 0;
		mk_udi_run(100);
		if (k == 1)
			heap_before = mk_udi_heap_used();
		else if (k == 4 && !mk_wait(heap_is_back, 1000))
			return mk_fail("%s restarts: heap %lu -> %lu", n->name, heap_before,
				       mk_udi_heap_used());
	}
	if (netctl_info(n->unit, &on, 0) != UDI_OK || !on.active || !on.link || on.mbps != 1000)
		return mk_fail("%s: active %u, link %u, %u Mb/s", n->name, on.active, on.link,
			       on.mbps);
	return control(n, UDI_NIC_PROMISC_OFF, 0, 0) && ask("silent %s", n->name) &&
	       send_batch(n, 9100, 100, MIN, 397) && sees(n, "after the restarts", 0) &&
	       mk_pass("%s restarts 5 times with a full ring", n->name);
}

static int
exchange(struct nic *n)
{
	mk_u64 irqs = mk_irq_count(n->pci->irq), start = mk_ticks;
	unsigned k;

	for (k = 0; k < ROUNDS; k++)
		if (!echo(n, "exchange", 2000 + k, length(k, MIN, 397)))
			return 0;
	irqs = mk_irq_count(n->pci->irq) - irqs;
	if (irqs < ROUNDS || mk_ticks - start > FAST)
		return mk_fail("%s: %u exchanges with %lu interrupts in %lu ms", n->name,
			       ROUNDS, irqs, mk_ticks - start);
	return mk_pass("%s: %u exchanges in turn, by interrupts", n->name, ROUNDS);
}

/* With INTx off in the PCI command register, only the driver's tick is left. */
static int
no_interrupt(struct nic *n)
{
	mk_u32 cmd = mk_pci_read(n->pci->bdf, 4, 2);
	mk_u64 irqs, start;
	int ok;

	mk_pci_write(n->pci->bdf, 4, 2, cmd | 0x400);
	mk_udi_run(10);
	irqs = mk_irq_count(n->pci->irq);
	ok = echo(n, "without INTx", 3000, 500) && echo(n, "without INTx", 3001, 1514);
	irqs = mk_irq_count(n->pci->irq) - irqs;
	mk_pci_write(n->pci->bdf, 4, 2, cmd);
	if (!ok)
		return 0;
	if (irqs != 0)
		return mk_fail("%s without INTx: %lu interrupts", n->name, irqs);
	start = mk_ticks;
	irqs = mk_irq_count(n->pci->irq);
	while (mk_ticks - start < 2000 && mk_irq_count(n->pci->irq) == irqs)
		mk_udi_run(1);			/* the pending one arrives */
	if (!echo(n, "with INTx again", 3002, 700))
		return 0;
	if (mk_irq_count(n->pci->irq) == irqs)
		return mk_fail("%s: interrupts did not come back", n->name);
	return mk_pass("%s works without interrupts, by the timer", n->name);
}

static int
unplug(struct nic *n)
{
	unsigned k;

	current = n;
	if (!ask("link %s 0", n->name))
		return 0;
	if (!mk_wait(link_is_down, MS))
		return mk_fail("%s: link loss not reported", n->name);
	for (k = 0; k < 5; k++)
		if (send(n, DATA, 4000 + k, 300 + k) != 0)
			return mk_fail("%s: frame %u refused without a link", n->name, k);
	if (!ask("silent %s", n->name) || !ask("link %s 1", n->name))
		return 0;
	if (!mk_wait(link_is_up, MS))
		return mk_fail("%s: link not back", n->name);
	return ask("sent %s 4000 5 300 1", n->name) && echo(n, "after the link loss", 4010, 900) &&
	       mk_pass("%s reports the link and keeps 5 frames until it is back", n->name);
}

/* Without bus mastering the device cannot read its descriptors. It skips
 * them, and the driver's watchdog has to notice. The frames are lost. */
static int
stall(struct nic *n)
{
	mk_u32 cmd = mk_pci_read(n->pci->bdf, 4, 2);
	mk_u64 end;
	unsigned k;

	mk_pci_write(n->pci->bdf, 4, 2, cmd & ~4U);
	for (k = 0; k < 3; k++)
		if (send(n, DATA, 5000 + k, 400) != 0)
			return mk_fail("%s stall: frame %u refused", n->name, k);
	mk_udi_run(100);
	mk_pci_write(n->pci->bdf, 4, 2, cmd);
	/* run.sh counts the driver's messages: one stall, one reset. */
	for (end = mk_ticks + 6000; mk_ticks < end;)
		mk_udi_run(10);
	return ask("silent %s", n->name) &&
	       echo(n, "after the reset", 5010, 1000) &&
	       send_batch(n, 5100, 100, MIN, 397) &&
	       receive_batch(n, 5300, 100, MIN, 397) &&
	       mk_pass("%s recovers from a stalled transmitter", n->name);
}

/* While frames arrive and as many as possible wait to be sent. */
static int
unbind(struct nic *n)
{
	unsigned long heap = mk_udi_heap_used();
	mk_u32 cmd = mk_pci_read(n->pci->bdf, 4, 2);
	unsigned k, queued = 0;
	int r;

	if (!ask("flood %s", n->name))
		return 0;
	for (k = 0; k < 100; k++)
		if ((r = receive(n, MS)) != 200)
			return mk_fail("%s unbind: frame %u has %d bytes", n->name, k, r);
	mk_pci_write(n->pci->bdf, 4, 2, cmd & ~4U);	/* so none is finished */
	while (queued < 100 && send(n, DATA, 6000 + queued, 800) == 0)
		queued++;
	(void)mk_udi_poll();
	mk_pci_write(n->pci->bdf, 4, 2, cmd);
	if (!mk_unbind("udi_em", MS))
		return mk_fail("%s: unbind did not finish", n->name);
	if (queued < 8 || mk_bound("udi_em") || mk_bound("netmap") ||
	    mk_udi_heap_used() + (33UL << 12) > heap)
		return mk_fail("%s unbind: %u frames queued, %d bound, heap %lu -> %lu", n->name,
			       queued, mk_bound("udi_em"), heap, mk_udi_heap_used());
	return ask("stopped %s", n->name) &&
	       mk_pass("%s unbound with %u frames to send and more arriving", n->name, queued);
}

/* ---- all NICs at once ------------------------------------------------------------ */

/* Each NIC has up to WINDOW frames on their way to the host and back. */
#define WINDOW	8U
static int
together(unsigned count, mk_u32 seed)
{
	mk_u64 irqs = 0, start = mk_ticks;
	int i, r, busy = 1, units = 0;
	struct nic *n;

	for (i = 0; i < NICS; i++) {
		nics[i].sent = nics[i].got = 0;
		if (nics[i].unit >= 0) {
			irqs = mk_irq_count(nics[i].pci->irq);
			units++;
		}
	}
	while (busy) {
		busy = 0;
		for (i = 0; i < NICS; i++) {
			n = &nics[i];
			if (n->unit < 0 || n->got == count)
				continue;
			busy = 1;
			if (n->sent < count && n->sent - n->got < WINDOW &&
			    send(n, ECHO, seed + n->sent, length(n->sent, MIN, 397)) == 0)
				n->sent++;
			while ((r = mk_nic_rx(n->unit, frame, sizeof frame)) > 0) {
				if (!check(n, "together", n->got, r, ECHO, 0, seed + n->got,
					   length(n->got, MIN, 397)))
					return 0;
				n->got++;
			}
		}
		if (mk_ticks - start > 30000)
			return mk_fail("together: %u, %u and %u of %u frames came back",
				       nics[0].got, nics[1].got, nics[2].got, count);
		if (!mk_udi_poll())
			mk_idle();
	}
	for (i = 0; i < NICS; i++)
		if (nics[i].unit >= 0 && mk_irq_count(nics[i].pci->irq) == irqs)
			return mk_fail("together: no interrupt on line %d", nics[i].pci->irq);
	return mk_pass("%d NIC(s) on one interrupt line exchange %u frames each", units, count);
}

/* Only one NIC works at a time. The line's interrupts are its own then. */
static int
in_turn(void)
{
	mk_u64 irqs;
	int i, j;

	for (i = 0; i < NICS; i++) {
		irqs = mk_irq_count(nics[i].pci->irq);
		if (!exchange(&nics[i]))
			return 0;
		irqs = mk_irq_count(nics[i].pci->irq) - irqs;
		for (j = 0; j < NICS; j++)
			if (j != i)
				nics[j].others += irqs;
	}
	return 1;
}

/* Take them away one by one. The others share the line and keep working. */
static int
one_by_one(void)
{
	int i, left;
	mk_u8 mac[6];

	for (left = NICS - 1; left >= 0; left--) {
		/* for run.sh: the driver's own count follows */
		i = NICS - 1 - left;
		mk_printf("line: %lu interrupts, %lu not for %s\n",
			  mk_irq_count(nics[i].pci->irq), nics[i].others, nics[i].name);
		if (!mk_unbind("udi_em", MS) || mk_bound("udi_em") != left)
			return mk_fail("unbind: %d of %d NICs left", mk_bound("udi_em"), left);
		for (i = 0; i < NICS; i++)
			if (nics[i].unit >= 0 && mk_nic_mac(nics[i].unit, mac) != 0) {
				nics[i].unit = -1;
				if (!ask("stopped %s", nics[i].name))
					return 0;
			}
		if (left && !together(20, 8000 + 100 * (mk_u32)left))
			return 0;
	}
	return mk_pass("the NICs unbind one by one");
}

static void
test(void)
{
	struct nic *n = 0;
	int i, here = 0;

	mk_udi_report();
	for (i = 0; i < NICS; i++)
		if ((nics[i].pci = mk_pci_by_id(0x8086, nics[i].device, 0)) != 0) {
			n = &nics[i];
			here++;
		}
	if (here == NICS && same(mk_variant(), "badmac")) {
		/* They have a group address, which no NIC may have. */
		if (mk_bound("udi_em") || mk_nic_count())
			mk_fail("%d NICs bound", mk_bound("udi_em"));
		else if (ask("stopped 82544gc") && ask("stopped 82545em") &&
			 ask("stopped e1000e"))
			mk_pass("NICs with a group address are refused");
	} else if (here == NICS && same(mk_variant(), "mixed")) {
		/* The first and the last one have a group address. */
		if (mk_bound("udi_em") != 1 || mk_nic_count() != 1)
			mk_fail("%d NICs bound", mk_bound("udi_em"));
		else
			(void)(ask("stopped 82544gc") && ask("stopped e1000e") &&
			       ready(&nics[1]) && exchange(&nics[1]) &&
			       mk_unbind("udi_em", MS) && ask("stopped 82545em") &&
			       mk_pass("one NIC works between two refused ones"));
	} else if (here == NICS) {
		if (nics[0].pci->irq != nics[1].pci->irq || nics[0].pci->irq != nics[2].pci->irq)
			mk_fail("the NICs do not share an interrupt line");
		else
			(void)(ready(&nics[0]) && ready(&nics[1]) && ready(&nics[2]) &&
			       in_turn() && together(200, 7000) && one_by_one());
	} else if (here == 1 && same(mk_variant(), "corrupt")) {
		(void)(ready(n) && take(n));
	} else if (here == 1) {
		(void)(ready(n) && transmit(n) && take(n) && overrun(n) && filter(n) &&
		       modes(n) && exchange(n) && no_interrupt(n) && unplug(n) && stall(n) &&
		       restart(n) && unbind(n));
	} else
		mk_fail("%d of the NICs found", here);
}

MK_GROUP = { .name = "em-variants", .test = test };
