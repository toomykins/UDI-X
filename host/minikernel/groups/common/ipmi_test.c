/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* See ipmi_test.h. The tests use the shared GIO client. Unit 0 is the KCS
 * interface and unit 1 the BT interface. */
#define UDI_GIO_VERSION	0x101
#include <udi_env.h>
#include <udi_std_sprops.h>
#include "group.h"
#include "mk_modules.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "ipmi_gio.h"
#include "ipmi_test.h"

#define MS		10000UL
#define FRU_SIZE	2048
#define ABSENT_LOADS	10

#define NETFN_APP	0x06
#define  COLD_RESET	0x02
#define  GET_GUID	0x08
#define  SET_WATCHDOG	0x24
#define  GET_ENABLES	0x2F
#define  CLEAR_FLAGS	0x30
#define  GET_FLAGS	0x31
#define   FLAG_MESSAGE	0x01
#define   FLAG_WATCHDOG	0x08
#define  GET_MESSAGE	0x33
#define  SEND_MESSAGE	0x34
#define NETFN_STORAGE	0x0A
#define  READ_FRU	0x11
#define  WRITE_FRU	0x12
#define NETFN_OEM	0x30		/* ipmi_bmc.py's own commands */
#define  ECHO		1
#define  SLOW		2
#define  SILENT		3
#define  WRONG		4
#define  ATTN_IRQ	5
#define  ATTN		6
#define  ATTN_OFF	7
#define  SLOWER		8
#define  HOLD		9

static const char *names[] = { "kcs", "bt" };
static const char *driver = "udi_ipmi";
static int ssif;			/* unit 0 is on an SMBus */
static const mk_pci_dev_t *const *dev;	/* from struct ipmi_test. 0: ssif */
static void (*block)(const mk_pci_dev_t *, int);
static void (*hide)(const mk_pci_dev_t *, int);
static int polled;

static mk_u8 rsp[IPMI_MAX_RESPONSE + 8];
static unsigned long rsp_len;

static mk_u64 irqs(int u) { return ssif ? 0 : mk_irq_count(dev[u]->irq); }

/* One request with n bytes of data. The room for the response is size. */
static unsigned
transfer(int u, unsigned netfn, unsigned cmd, const mk_u8 *data, unsigned n,
	 unsigned long size, unsigned long timeout)
{
	mk_u64 end = mk_ticks + MS;
	unsigned st;

	rsp[0] = (mk_u8)(netfn << 2);
	rsp[1] = (mk_u8)cmd;
	if (n)
		memcpy(rsp + 2, data, n);
	if (mk_gio_start(u, 0, IPMI_OP_COMMAND, (n + 2) | timeout << 32, rsp, size) != 0)
		return MK_GIO_FAILED;
	while (!mk_gio_done(u, 0, &st, &rsp_len)) {
		if (mk_ticks > end)
			return MK_GIO_TIMEOUT;
		mk_udi_run(1);
	}
	return st;
}

/* The same for the usual case: want bytes of data and completion code 0. */
static int
command(int u, unsigned netfn, unsigned cmd, const mk_u8 *data, unsigned n, unsigned want)
{
	unsigned st = transfer(u, netfn, cmd, data, n, IPMI_MAX_RESPONSE, 0);

	if (st != UDI_OK || rsp_len != want + 3 || rsp[0] != (netfn << 2 | 4) ||
	    rsp[1] != cmd || rsp[2] != 0)
		return mk_fail("%s command %02x %02x: status %x, %lu bytes: %02x %02x %02x",
			       names[u], netfn, cmd, st, rsp_len, rsp[0], rsp[1], rsp[2]);
	return 1;
}

static int
flags(int u, unsigned want)
{
	return command(u, NETFN_APP, GET_FLAGS, 0, 0, 1) &&
	       (rsp[3] == want || mk_fail("%s message flags %02x, not %02x", names[u],
					  rsp[3], want));
}

/* ---- with the simulator --------------------------------------------------------- */

static int
guid(int u)
{
	static const mk_u8 want[15] = {		/* in the order of the text */
		0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77,
		0x88, 0x99, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE
	};

	if (!command(u, NETFN_APP, GET_GUID, 0, 0, 16))
		return 0;
	return (memcmp(rsp + 3, want, 15) == 0 && rsp[18] == 0x11) ||
	       mk_fail("%s GUID %02x...%02x", names[u], rsp[3], rsp[18]);
}

/* Read all of the FRU data in pieces of different sizes. */
static int
read_fru(int u, const mk_u8 *want)
{
	static const mk_u8 piece[] = { 1, 2, 16, 97, 240, 3, 240, 240, 240, 100 };
	unsigned at = 0, k = 0, i, n;
	mk_u8 data[4];

	while (at < FRU_SIZE) {
		n = piece[k++ % sizeof piece];
		/* the simulator does not serve a read of the last byte alone */
		if (n >= FRU_SIZE - at - 1)
			n = FRU_SIZE - at;
		data[0] = 0;
		data[1] = (mk_u8)at;
		data[2] = (mk_u8)(at >> 8);
		data[3] = (mk_u8)n;
		if (!command(u, NETFN_STORAGE, READ_FRU, data, 4, n + 1))
			return 0;
		if (rsp[3] != n)
			return mk_fail("%s FRU read of %u bytes returned %u", names[u], n, rsp[3]);
		for (i = 0; i < n; i++)
			if (rsp[4 + i] != want[at + i])
				return mk_fail("%s FRU byte %u is %02x, not %02x", names[u],
					       at + i, rsp[4 + i], want[at + i]);
		at += n;
	}
	return 1;
}

static int
fru(int u)
{
	static mk_u8 want[FRU_SIZE], data[3 + 249];
	mk_u64 before = irqs(u);
	unsigned i;

	for (i = 0; i < FRU_SIZE; i++)
		want[i] = mk_pattern(11, i);
	if (!read_fru(u, want))
		return 0;
	before = irqs(u) - before;
	mk_pass("%s FRU image of %d bytes, %lu interrupts", names[u], FRU_SIZE, before);

	/* The longest request there is. */
	data[0] = 0;
	data[1] = 700 & 0xFF;
	data[2] = 700 >> 8;
	for (i = 0; i < 249; i++)
		want[700 + i] = data[3 + i] = mk_pattern(21, i);
	if (!command(u, NETFN_STORAGE, WRITE_FRU, data, sizeof data, 1))
		return 0;
	if (rsp[3] != 249)
		return mk_fail("%s FRU write took %u bytes", names[u], rsp[3]);
	return read_fru(u, want) && mk_pass("%s FRU write of 249 bytes", names[u]);
}

static int waiting;			/* the unit whose events to count */
static unsigned events_before;

static int
event_came(void)
{
	return mk_gio_events(waiting, 0) != events_before;
}

static int
wait_event(int u, unsigned before, unsigned long ms)
{
	unsigned code = 0;

	waiting = u;
	events_before = before;
	if (!mk_wait(event_came, ms))
		return mk_fail("%s: no attention within %lu ms", names[u], ms);
	mk_udi_run(5);
	if (mk_gio_events(u, &code) != before + 1 || code != IPMI_EVENT_ATTENTION)
		return mk_fail("%s: %u attentions, code %u", names[u],
			       mk_gio_events(u, 0) - before, code);
	return 1;
}

/* Get Device ID through the bridge to the simulated IPMB. The answer comes as
 * a message in the receive queue. */
static int
message(int u)
{
	static const mk_u8 to_ipmb[] = {
		0x00,				/* channel */
		0x40, NETFN_APP << 2, 0xA8,	/* slave, NetFn, checksum */
		0x20, 0x05 << 2 | 2, 0x01,	/* requester, sequence and LUN 2, command */
		0xC9				/* checksum */
	};
	unsigned before = mk_gio_events(u, 0);

	if (!flags(u, 0) ||
	    !command(u, NETFN_APP, SEND_MESSAGE, to_ipmb, sizeof to_ipmb, 0) ||
	    !wait_event(u, before, ssif ? 3000 : 500) || !flags(u, FLAG_MESSAGE) ||
	    !command(u, NETFN_APP, GET_MESSAGE, 0, 0, 19))
		return 0;
	/* channel, NetFn/LUN, checksum, slave, sequence, command, code, 11 bytes
	 * with the IPMI version 1.5 in the fifth */
	if (rsp[3] != 0 || rsp[4] != ((NETFN_APP | 1) << 2 | 2) || rsp[6] != 0x40 ||
	    rsp[7] != 0x05 << 2 || rsp[8] != 0x01 || rsp[9] != 0 || rsp[14] != 0x51)
		return mk_fail("%s message %02x %02x %02x %02x", names[u], rsp[4], rsp[6],
			       rsp[7], rsp[14]);
	return flags(u, 0) && mk_pass("%s message through the receive queue", names[u]);
}

/* A pre-timeout one second from now, when nothing else goes on. The BMC counts
 * QEMU's time. The guest's clock falls behind it on a busy host, so this only
 * checks that nothing comes at once. */
static int
watchdog(int u)
{
	/* use SMS/OS, reset with a message interrupt first, 9 s before the end,
	 * 10 s */
	static const mk_u8 on[6] = { 4, 0x31, 9, 0, 100, 0 };
	static const mk_u8 off[6] = { 4, 0, 0, 0, 100, 0 };
	static const mk_u8 flag = FLAG_WATCHDOG;
	unsigned before = mk_gio_events(u, 0);
	mk_u64 n;

	if (!command(u, NETFN_APP, SET_WATCHDOG, on, 6, 0) ||
	    !command(u, NETFN_APP, 0x22, 0, 0, 0))		/* start it */
		return 0;
	mk_udi_run(100);
	if (mk_gio_events(u, 0) != before)
		return mk_fail("%s watchdog: attention at once", names[u]);
	n = irqs(u);
	if (!wait_event(u, before, 3000))
		return 0;
	n = irqs(u) - n;
	if (!command(u, NETFN_APP, SET_WATCHDOG, off, 6, 0) || !flags(u, FLAG_WATCHDOG) ||
	    !command(u, NETFN_APP, CLEAR_FLAGS, &flag, 1, 0) || !flags(u, 0))
		return 0;
	if (n != (polled ? 0 : 1))
		return mk_fail("%s watchdog: %lu interrupts", names[u], n);
	return mk_pass("%s watchdog pre-timeout, %lu interrupts", names[u], n);
}

static int
refusals(int u)
{
	static const struct {
		unsigned op;
		unsigned long params;
		mk_u8 netfn;
		mk_u16 size;
		unsigned want;
	} bad[] = {
		{ IPMI_OP_COMMAND, 0, NETFN_APP, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ IPMI_OP_COMMAND, 1, NETFN_APP, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ IPMI_OP_COMMAND, 9, NETFN_APP, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ IPMI_OP_COMMAND, 0xFFFFFFFF, NETFN_APP, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ IPMI_OP_COMMAND, 255, NETFN_APP, 272, UDI_STAT_NOT_UNDERSTOOD },
		{ IPMI_OP_COMMAND, 2, NETFN_APP, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ IPMI_OP_COMMAND, 2, NETFN_APP | 1, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0, NETFN_APP, 8, UDI_STAT_NOT_SUPPORTED },
		{ IPMI_OP_COMMAND + 1, 2, NETFN_APP, 8, UDI_STAT_NOT_SUPPORTED },
		/* 19 bytes do not fit, although the BMC sends them */
		{ IPMI_OP_COMMAND, 2, NETFN_APP, 18, UDI_STAT_DATA_OVERRUN },
		{ IPMI_OP_COMMAND, 2, NETFN_APP, 19, UDI_OK }
	};
	mk_u64 n = irqs(u);
	unsigned k, st;

	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		if (k == 9 && irqs(u) != n)
			return mk_fail("%s: a refused request reached the BMC", names[u]);
		rsp[0] = (mk_u8)(bad[k].netfn << 2);
		rsp[1] = GET_GUID;
		st = mk_gio(u, bad[k].op, bad[k].params, rsp, bad[k].size, MS);
		if (st != bad[k].want)
			return mk_fail("%s refusal %u: status %x, not %x", names[u], k, st,
				       bad[k].want);
	}
	/* The BMC's own refusal is an answer like any other. */
	st = transfer(u, NETFN_APP, 0x7F, 0, 0, 16, 0);
	if (st != UDI_OK || rsp_len != 3 || rsp[2] != 0xC1)
		return mk_fail("%s unknown command: status %x, %lu bytes, code %02x",
			       names[u], st, rsp_len, rsp[2]);
	return mk_pass("%s bad requests refused", names[u]);
}

/* One request runs, IPMI_QUEUE wait and the next one is turned away. */
static int
queue(int u)
{
	static mk_u8 buf[IPMI_QUEUE + 2][8];
	unsigned st, want;
	mk_u64 end = mk_ticks + MS;
	unsigned long len;
	int k;

	for (k = 0; k < IPMI_QUEUE + 2; k++) {
		/* Read FRU: two bytes at 10 * k */
		static const mk_u8 req[6] = { NETFN_STORAGE << 2, READ_FRU, 0, 0, 0, 2 };

		memcpy(buf[k], req, 6);
		buf[k][3] = (mk_u8)(10 * k);
		if (mk_gio_start(u, k, IPMI_OP_COMMAND, 6, buf[k], 8) != 0)
			return mk_fail("%s queue: request %d not sent", names[u], k);
	}
	for (k = 0; k < IPMI_QUEUE + 2; k++) {
		while (!mk_gio_done(u, k, &st, &len)) {
			if (mk_ticks > end)
				return mk_fail("%s queue: no answer to %d", names[u], k);
			mk_udi_run(1);
		}
		want = k <= IPMI_QUEUE ? UDI_OK : UDI_STAT_BUSY;
		if (st != want || (st == UDI_OK && (len != 6 ||
		    buf[k][4] != mk_pattern(11, 10 * k) ||
		    buf[k][5] != mk_pattern(11, 10 * k + 1))))
			return mk_fail("%s queue: request %d: status %x, not %x", names[u], k,
				       st, want);
	}
	return mk_pass("%s queue of %d requests", names[u], IPMI_QUEUE + 1);
}

static int
enables(int u, unsigned want)
{
	return command(u, NETFN_APP, GET_ENABLES, 0, 0, 1) &&
	       (rsp[3] == want || mk_fail("%s enables %02x, not %02x", names[u], rsp[3], want));
}

/* Requests survive without interrupts, whoever turned them off, and use them
 * again when they are back. */
static int
no_interrupt(int u)
{
	mk_u64 n = irqs(u), start = mk_ticks;
	int ok;

	block(dev[u], 1);
	ok = guid(u) && guid(u);
	n = irqs(u) - n;
	start = mk_ticks - start;
	block(dev[u], 0);
	if (!ok)
		return 0;
	if (n != 0 || start < 30 || start > 2000)
		return mk_fail("%s blocked: %lu interrupts, %lu ms", names[u], n, start);
	mk_pass("%s requests by the timer", names[u]);

	/* The reset leaves only event logging on. The driver has to notice. */
	if (!command(u, NETFN_APP, GET_GUID, 0, 0, 16) ||
	    !command(u, NETFN_APP, COLD_RESET, 0, 0, 0) ||
	    !command(u, NETFN_APP, GET_GUID, 0, 0, 16) || !enables(u, 0x0B))
		return 0;
	n = irqs(u);
	if (!enables(u, 0x0B))
		return 0;
	n = irqs(u) - n;
	/* KCS has one for each handshake: three commands or bytes before the
	 * last one of the request, four bytes of the response, the end */
	if (n != (u == 0 ? 8 : 1))
		return mk_fail("%s after a BMC reset: %lu interrupts", names[u], n);
	return mk_pass("%s interrupts are back after a BMC reset", names[u]);
}

/* ---- the registers, behind the driver's back --------------------------------------- */

static mk_u16 port(int u, int reg) { return (mk_u16)(dev[u]->bar[0].base + (mk_u32)reg); }

/* Leave the interface as something else might. */
static int
disturbed(int u)
{
	static const mk_u8 raw[4] = { 3, NETFN_APP << 2, 0xEE, GET_FLAGS };
	int i;

	if (u == 0) {
		mk_outb(port(u, 1), 0x61);		/* a transfer has begun */
		if (!guid(u))
			return 0;
		mk_outb(port(u, 1), 0x55);		/* no such command: error state */
		if ((mk_inb(port(u, 1)) & 0xC0) != 0xC0)
			return mk_fail("kcs is not in the error state");
	} else {
		mk_outb(port(u, 0), 0x01);		/* a request of someone else */
		for (i = 0; i < 4; i++)
			mk_outb(port(u, 1), raw[i]);
		mk_outb(port(u, 0), 0x04);
	}
	return guid(u) && mk_pass("%s recovers from a foreign transfer", names[u]);
}

/* With the device hidden, every register reads as all ones: each flag is set and
 * a response of 255 bytes waits. Nothing of that may be believed. */
static int
vanished(int u)
{
	unsigned before = mk_gio_events(u, 0), st, st2;
	mk_u64 t = mk_ticks;

	hide(dev[u], 1);
	if (mk_inb(port(u, 1)) != 0xFF)
		return mk_fail("%s still has registers", names[u]);
	st = transfer(u, NETFN_APP, GET_GUID, 0, 0, IPMI_MAX_RESPONSE, 300);
	t = mk_ticks - t;
	st2 = transfer(u, NETFN_APP, GET_GUID, 0, 0, IPMI_MAX_RESPONSE, 0);
	hide(dev[u], 0);
	if (st != UDI_STAT_TIMEOUT || st2 != UDI_STAT_HW_PROBLEM || t < 270 || t > 1000)
		return mk_fail("%s without registers: status %x after %lu ms, then %x",
			       names[u], st, t, st2);
	if (mk_gio_events(u, 0) != before)
		return mk_fail("%s without registers: %u attentions", names[u],
			       mk_gio_events(u, 0) - before);
	mk_udi_run(200);
	return guid(u) && mk_pass("%s registers went away and came back", names[u]);
}

/* Get BMC Global Enables without the driver. The simulator answers at once. */
static int
raw_enables(int u)
{
	static const mk_u8 bt[4] = { 3, NETFN_APP << 2, 1, GET_ENABLES };
	mk_u8 in[8];
	int i;

	memset(in, 0xEE, sizeof in);
	if (u == 1) {
		mk_outb(port(u, 0), 0x03);
		for (i = 0; i < 4; i++)
			mk_outb(port(u, 1), bt[i]);
		mk_outb(port(u, 0), 0x04);
		for (i = 0; i < 6; i++)
			in[i] = mk_inb(port(u, 1));
		return in[0] == 5 && in[4] == 0 ? in[5] : -1;
	}
	(void)mk_inb(port(u, 0));
	mk_outb(port(u, 1), 0x61);
	mk_outb(port(u, 0), NETFN_APP << 2);
	mk_outb(port(u, 1), 0x62);
	mk_outb(port(u, 0), GET_ENABLES);
	for (i = 0; i < 8 && (mk_inb(port(u, 1)) & 0xC0) == 0x40; i++) {
		in[i] = mk_inb(port(u, 0));
		mk_outb(port(u, 0), 0x68);
	}
	return i == 4 && in[2] == 0 ? in[3] : -1;
}

/* The first instance goes, with three requests on the way. */
static int
unbind(int u)
{
	unsigned long heap = mk_udi_heap_used();
	static mk_u8 buf[3][IPMI_MAX_RESPONSE];
	int k, left = mk_bound(driver) - 1;
	unsigned st;

	for (k = 0; k < 3; k++) {
		buf[k][0] = NETFN_APP << 2;
		buf[k][1] = GET_GUID;
		if (mk_gio_start(u, k, IPMI_OP_COMMAND, 2, buf[k], sizeof buf[k]) != 0)
			return mk_fail("%s unbind: request %d not sent", names[u], k);
	}
	if (!mk_unbind(driver, MS))
		return mk_fail("%s unbind did not finish", names[u]);
	for (k = 0; k < 3; k++)
		if (!mk_gio_done(u, k, &st, 0) || st != UDI_STAT_TERMINATED)
			return mk_fail("%s unbind: request %d: status %x", names[u], k, st);
	if (mk_bound(driver) != left || mk_bound("giomap") != left ||
	    mk_udi_heap_used() >= heap)
		return mk_fail("%s unbind: %d bound, heap %lu -> %lu", names[u],
			       mk_bound(driver), heap, mk_udi_heap_used());
	if (ssif)
		return mk_pass("%s unbound, 3 requests terminated", names[u]);
	k = raw_enables(u);
	if (k != 0x08)
		return mk_fail("%s unbind left the enables at %x", names[u], k);
	return mk_pass("%s unbound, 3 requests terminated, enables restored", names[u]);
}

static void
simulator(int u)
{
	(void)(guid(u) && mk_pass("%s GUID as given to QEMU", names[u]) && fru(u) &&
	       message(u) && watchdog(u) && (polled || (refusals(u) && queue(u) &&
	       no_interrupt(u) && disturbed(u) && (!hide || vanished(u)))));
}

/* ---- with ipmi_bmc.py as the BMC ------------------------------------------------------- */

/* ipmi_bmc.py checks the request, answers with another pattern and is checked. */
static int
echo(int u, unsigned cmd, unsigned n, unsigned back)
{
	mk_u8 data[252];
	unsigned i;

	data[0] = (mk_u8)back;
	for (i = 1; i < n; i++)
		data[i] = mk_pattern(n, i);
	if (!command(u, NETFN_OEM, cmd, data, n, back))
		return 0;
	for (i = 0; i < back; i++)
		if (rsp[3 + i] != mk_pattern(1000 + n, i))
			return mk_fail("%s echo of %u: byte %u of %u is %02x", names[u], n, i,
				       back, rsp[3 + i]);
	return 1;
}

static int
echoes(int u)
{
	/* The pattern covers 0xA0, 0xA1 and 0xAA, which QEMU has to escape. */
	static const mk_u8 size[][2] = {
		{ 1, 0 }, { 1, 1 }, { 2, 250 }, { 17, 33 }, { 100, 7 }, { 251, 251 },
		{ 252, 251 }
	};
	mk_u64 n = irqs(u);
	unsigned k;

	for (k = 0; k < sizeof size / sizeof size[0]; k++)
		if (!echo(u, ECHO, size[k][0], size[k][1]))
			return 0;
	return mk_pass("%s messages of 1 to 252 bytes, %lu interrupts", names[u], irqs(u) - n);
}

static int
slow(int u)
{
	mk_u64 start = mk_ticks;

	if (!echo(u, SLOW, 5, 5))
		return 0;
	start = mk_ticks - start;
	/* 300 ms for the host can be fewer on the guest's clock */
	if (start < 50 || start >= 2000)
		return mk_fail("%s slow response after %lu ms", names[u], start);
	/* Two seconds, after the driver had to end a foreign transfer. The time
	 * that this may take must not become the limit of the request. */
	if (!polled) {
		if (u == 0)
			mk_outb(port(u, 1), 0x61);
		if (!echo(u, SLOWER, 6, 6))
			return 0;
	}
	return mk_pass("%s slow responses", names[u]);
}

static int
oem(int u, unsigned cmd, unsigned long timeout, unsigned want, const char *what)
{
	mk_u8 zero = 0;
	unsigned st = transfer(u, NETFN_OEM, cmd, &zero, 1, IPMI_MAX_RESPONSE, timeout);

	return st == want || mk_fail("%s %s: status %x, not %x", names[u], what, st, want);
}

/* QEMU gives up on the BMC after 4 seconds and answers itself. Until then the
 * interface stays busy. The checks need 1.3 s of the guest's time. */
static int
silent(int u)
{
	mk_u64 start = mk_ticks, t;

	if (!oem(u, SILENT, 300, UDI_STAT_TIMEOUT, "silence"))
		return 0;
	t = mk_ticks - start;
	if (t < 270 || t > 1000)
		return mk_fail("%s timeout after %lu ms", names[u], t);
	/* This one waits for the recovery, the next is refused at once. */
	if (!oem(u, ECHO, 0, UDI_STAT_HW_PROBLEM, "recovery"))
		return 0;
	t = mk_ticks;
	if (!oem(u, ECHO, 0, UDI_STAT_HW_PROBLEM, "refusal"))
		return 0;
	if (mk_ticks - t > 200)
		return mk_fail("%s refusal took %lu ms", names[u], mk_ticks - t);
	mk_udi_run(4200 - (mk_ticks - start));
	return echo(u, ECHO, 9, 9) &&
	       mk_pass("%s timeout, refusal and recovery", names[u]);
}

/* BT: while the driver waits, someone else sends a request. QEMU then answers
 * the first one with the sequence number of the second. The driver must not take
 * that for its response. */
static int
foreign_number(int u)
{
	static const mk_u8 raw[5] = { 4, NETFN_OEM << 2, 0xEE, ECHO, 0 };
	static mk_u8 buf[8] = { NETFN_OEM << 2, SLOW, 0 };
	mk_u64 end = mk_ticks + MS;
	unsigned st;
	int i;

	if (mk_gio_start(u, 1, IPMI_OP_COMMAND, 3 | 1000UL << 32, buf, sizeof buf) != 0)
		return mk_fail("%s: request not sent", names[u]);
	mk_udi_run(20);
	mk_outb(port(u, 0), 0x01);
	for (i = 0; i < 5; i++)
		mk_outb(port(u, 1), raw[i]);
	mk_outb(port(u, 0), 0x04);
	while (!mk_gio_done(u, 1, &st, 0)) {
		if (mk_ticks > end)
			return mk_fail("%s: no end of a request", names[u]);
		mk_udi_run(1);
	}
	return st == UDI_STAT_TIMEOUT ||
	       mk_fail("%s took a response with another number: status %x", names[u], st);
}

static int
malformed(int u)
{
	/* A response to another command, and one of 280 bytes. QEMU's BT
	 * interface cannot carry the second: its length is one byte. */
	return oem(u, WRONG, 0, UDI_STAT_HW_PROBLEM, "wrong response") &&
	       (u == 1 ? foreign_number(u) : oem(u, WRONG + 0x10, 0, UDI_STAT_DATA_OVERRUN, "long response")) &&
	       echo(u, ECHO, 3, 3) && mk_pass("%s malformed responses", names[u]);
}

/* ipmi_bmc.py raises SMS_ATN 200 ms after the request, with and without an
 * interrupt. */
static int
attention(int u)
{
	unsigned before = mk_gio_events(u, 0);
	mk_u64 n;

	if (!echo(u, ATTN_IRQ, 1, 0))
		return 0;
	n = irqs(u);
	if (!wait_event(u, before, 5000))
		return 0;
	if (irqs(u) != n + 1)
		return mk_fail("%s attention: %lu interrupts", names[u], irqs(u) - n);
	if (!echo(u, ATTN_OFF, 1, 0) || !echo(u, ATTN, 1, 0))
		return 0;
	n = irqs(u);
	if (!wait_event(u, before + 1, 5000))
		return 0;
	if (irqs(u) != n)
		return mk_fail("%s silent attention: %lu interrupts", names[u], irqs(u) - n);
	return echo(u, ATTN_OFF, 1, 0) &&
	       mk_pass("%s attention with and without an interrupt", names[u]);
}

/* Unbind while the BMC is silent: the driver must not wait for it forever. */
static int
unbind_silent(int u)
{
	static mk_u8 buf[8] = { NETFN_OEM << 2, SILENT, 0 };
	mk_u64 start = mk_ticks;
	unsigned st = 0;

	if (mk_gio_start(u, 1, IPMI_OP_COMMAND, 3 | 10000UL << 32, buf, sizeof buf) != 0)
		return mk_fail("%s unbind: request not sent", names[u]);
	mk_udi_run(50);
	if (!mk_unbind("udi_ipmi", MS) || !mk_gio_done(u, 1, &st, 0) ||
	    st != UDI_STAT_TERMINATED)
		return mk_fail("%s unbind with a silent BMC: status %x", names[u], st);
	start = mk_ticks - start;
	return start > 3000 ? mk_fail("%s unbind took %lu ms", names[u], start) :
	       mk_pass("%s unbound with a silent BMC", names[u]);
}

static void
outside(int u)
{
	(void)(echoes(u) && slow(u) &&
	       (polled || (silent(u) && malformed(u) && attention(u))));
}

/* ---- a controller without a BMC ---------------------------------------------------------- */

/* A block that a load has not freed costs 64 bytes or more each time. Blocks that
 * are 32 bytes larger than needed, as the heap leaves no smaller rest, are none. */
static int
leaked(unsigned long before, unsigned long after, unsigned loads)
{
	return after >= before + 64UL * loads;
}

/* Load the driver again and offer it the devices. The agent has unloaded it if
 * it refused the last one of them. */
static unsigned
reload(void)
{
	const mk_module_t *m = mk_modules;
	_OSDEP_DRIVER_T props;

	if (_udi_driver_lookup_by_name(driver) != NULL)
		_udi_MA_destroy_driver_by_name(driver);
	while (udi_strcmp(m->name, driver) != 0)
		m++;
	props.sprops = udi_std_sprops_parse((char *)m->sprops, (int)m->sprops_len, NULL);
	return _udi_MA_install_driver(_udi_MA_driver_load(m->name, (udi_init_t *)m->info,
							  props));
}

/* Nothing is connected to the BT interface. The driver refuses it each time and
 * keeps the KCS interface. Neither the refusal nor the unbind may leak. */
static void
refused(void)
{
	unsigned long heap[3];
	unsigned st = UDI_OK;
	int k;

	for (k = 0; k < 3; k++) {
		if (k > 0)
			st = reload();
		if (st != UDI_OK || mk_bound("udi_ipmi") != 1 || mk_bound("giomap") != 1) {
			mk_fail("ipmi: status %x, %d bound without a BMC for BT", st,
				mk_bound("udi_ipmi"));
			return;
		}
		if (!guid(0))
			return;
		/* A refused device is quiet, its interrupts are off. */
		if ((mk_inb(port(1, 2)) & 3) != 0) {
			mk_fail("bt interrupt mask %02x after the refusal", mk_inb(port(1, 2)));
			return;
		}
		heap[k] = mk_udi_heap_used();
	}
	if (leaked(heap[1], heap[2], 1))
		mk_fail("ipmi bound again: heap %lu -> %lu", heap[1], heap[2]);
	else
		mk_pass("bt refused without a BMC, kcs bound again, heap %lu -> %lu",
			heap[1], heap[2]);
}

void
ipmi_absent_test(const char *name)
{
	unsigned long before = 0;
	int k;

	driver = name;
	for (k = 0; k < ABSENT_LOADS; k++) {
		if (k > 0)
			(void)reload();
		if (mk_bound(driver) != 0 || mk_gio_units() != 0) {
			mk_fail("%s: bound without a device", driver);
			return;
		}
		if (k == 1)
			before = mk_udi_heap_used();
	}
	if (leaked(before, mk_udi_heap_used(), ABSENT_LOADS - 2))
		mk_fail("%s refused %d times: heap %lu -> %lu", driver, ABSENT_LOADS, before,
			mk_udi_heap_used());
	else
		mk_pass("%s refused %d times, heap %lu -> %lu", driver, ABSENT_LOADS, before,
			mk_udi_heap_used());
}

/* ---- SSIF --------------------------------------------------------------------------------- */

/* Its responses carry no number, and the BMC holds one until the next request.
 * After a timeout the driver has to wait for the late response, or it would
 * take that for the next one. */
static int
late(int u)
{
	mk_u64 start;

	if (!oem(u, HOLD, 100, UDI_STAT_TIMEOUT, "held response") ||
	    !mk_host("release", 0, 0) || !echo(u, HOLD, 7, 7))
		return 0;
	/* When none comes the next request goes after a second. */
	if (!oem(u, SILENT, 300, UDI_STAT_TIMEOUT, "silence"))
		return 0;
	start = mk_ticks;
	if (!echo(u, ECHO, 100, 100))
		return 0;
	start = mk_ticks - start;
	if (start < 900 || start > 3000)
		return mk_fail("%s went on after %lu ms", names[u], start);
	return mk_pass("%s late response dropped, a missing one given up", names[u]);
}

static int
odd_responses(int u)
{
	static const mk_u8 zero;
	unsigned st;

	/* The response to another command cannot be told from a late one. */
	if (!oem(u, WRONG, 300, UDI_STAT_TIMEOUT, "wrong response"))
		return 0;
	/* 280 bytes. QEMU cuts it to 255 and says so in the completion code. */
	st = transfer(u, NETFN_OEM, WRONG + 0x10, &zero, 1, IPMI_MAX_RESPONSE, 0);
	if (st != UDI_OK || rsp_len != 255 || rsp[2] != 0xC6)
		return mk_fail("%s long response: status %x, %lu bytes, code %02x", names[u],
			       st, rsp_len, rsp[2]);
	return echo(u, ECHO, 3, 3) && mk_pass("%s wrong and long responses", names[u]);
}

/* The whole stack goes, from the SMBus controller up, while the BMC is silent. */
static int
unbind_stack(int u)
{
	static mk_u8 buf[8] = { NETFN_OEM << 2, SILENT, 0 };
	mk_u64 start = mk_ticks;
	unsigned st = 0;

	if (mk_gio_start(u, 1, IPMI_OP_COMMAND, 3 | 10000UL << 32, buf, sizeof buf) != 0)
		return mk_fail("%s unbind: request not sent", names[u]);
	mk_udi_run(50);
	if (!mk_unbind("udi_i801", MS) || !mk_gio_done(u, 1, &st, 0) ||
	    st != UDI_STAT_TERMINATED)
		return mk_fail("%s unbind with a silent BMC: status %x", names[u], st);
	start = mk_ticks - start;
	if (mk_bound(driver) || mk_bound("i2cbus") || mk_bound("udi_i801") || start > 1000)
		return mk_fail("%s unbind: %d bound after %lu ms", names[u],
			       mk_bound(driver) + mk_bound("i2cbus"), start);
	return mk_pass("%s, bus and controller unbound with a silent BMC", names[u]);
}

void
ipmi_ssif_test(int outside)
{
	names[0] = "ssif";
	driver = "udi_ssif";
	ssif = polled = 1;
	if (mk_gio_units() != 1)
		mk_fail("ssif: %d units", mk_gio_units());
	else if (!outside)
		(void)(guid(0) && mk_pass("ssif GUID as given to QEMU") && fru(0) &&
		       message(0) && watchdog(0) && refusals(0) && queue(0) && unbind(0));
	else if (echoes(0) && slow(0) && late(0) && odd_responses(0) && unbind_stack(0))
		(void)mk_host("finished", 0, 0);
}

/* ---- all of it --------------------------------------------------------------------------- */

void
ipmi_test(const struct ipmi_test *t)
{
	int alone = !t->dev[1];
	int u;

	dev = t->dev;
	block = t->block;
	hide = t->hide;
	polled = t->polled;
	if (mk_gio_units() != (alone || t->no_bmc ? 1 : 2) || !dev[0] || dev[0]->progif != 1 ||
	    (!alone && dev[1]->progif != 2)) {
		mk_fail("ipmi: %d units", mk_gio_units());
		return;
	}
	if (t->no_bmc) {
		refused();
		return;
	}
	simulator(t->sim);
	if (alone)
		return;
	outside(!t->sim);
	/* The unbinds have to follow the order of the instances. */
	for (u = 0; u < 2; u++)
		(void)(u == t->sim ? unbind(u) : unbind_silent(u));
	(void)mk_host("finished", 0, 0);
}
