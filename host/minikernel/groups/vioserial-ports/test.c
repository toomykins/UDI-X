/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The ports of QEMU's virtio-serial-pci through udi_vioserial. drive.py has
 * the other end of each port and asks QEMU how it sees the guest's end. All
 * data are mk_pattern() streams, a new seed for each. */
#define UDI_VERSION	0x101
#define UDI_X_SERIAL_VERSION 0x091
#include <udi_env.h>
#include <udi_std_sprops.h>
#include <udi_x_serial.h>
#include <stdarg.h>
#include "group.h"
#include "mk_modules.h"
#include "mk_udi.h"
#include "ports.h"

#define MS	10000UL		/* limit for one step */
#define BLOCK	UDI_X_SERIAL_DATA_MAX
#define DEVICE	16		/* requests the driver gives the device */
#define DTR_RTS	(UDI_X_SERIAL_DTR | UDI_X_SERIAL_RTS)
#define DCD	UDI_X_SERIAL_DCD

static const mk_pci_dev_t *pci;

/* ---- data ------------------------------------------------------------------ */

struct stream {
	int port;
	mk_u32 out_seed;
	unsigned long out;		/* bytes to send */
	mk_u32 in_seed;
	unsigned long in;		/* bytes to receive */
	unsigned long out_at, in_at;
};

/* Send what fits of a stream. */
static unsigned long
put(struct stream *s)
{
	mk_u8 chunk[1024];
	unsigned long i, n = s->out - s->out_at;

	if (n > sizeof chunk)
		n = sizeof chunk;
	for (i = 0; i < n; i++)
		chunk[i] = mk_pattern(s->out_seed, (mk_u32)(s->out_at + i));
	n = port_write(s->port, chunk, n);
	s->out_at += n;
	return n;
}

/* Take and check what has arrived. -1: wrong data, which is reported. */
static long
get(struct stream *s)
{
	mk_u8 chunk[1024];
	unsigned long i, n = s->in - s->in_at;

	n = port_read(s->port, chunk, n < sizeof chunk ? n : sizeof chunk);
	for (i = 0; i < n; i++, s->in_at++) {
		mk_u8 want = mk_pattern(s->in_seed, (mk_u32)s->in_at);

		if (chunk[i] != want) {
			mk_fail("port %d: received byte %lu is %02x, not %02x", s->port,
				s->in_at, chunk[i], want);
			return -1;
		}
	}
	return (long)n;
}

/* Run all the streams at once until the driver has answered everything. */
static int
transfer(struct stream *s, int count)
{
	mk_u64 idle = mk_ticks;
	int i, left;

	for (;;) {
		long moved = 0;

		for (i = left = 0; i < count; i++) {
			long n = get(&s[i]);

			if (n < 0)
				return 0;
			moved += n + (long)put(&s[i]);
			left += s[i].in_at < s[i].in || s[i].out_at < s[i].out ||
				ports[s[i].port].waiting != 0;
		}
		if (!left)
			return 1;
		if (moved)
			idle = mk_ticks;
		if (mk_ticks - idle > MS) {
			for (i = 0; i < count; i++)
				mk_printf("mk: port %d: %lu of %lu sent, %lu of %lu received, "
					  "%u waiting\n", s[i].port, s[i].out_at, s[i].out,
					  s[i].in_at, s[i].in, ports[s[i].port].waiting);
			return mk_fail("transfer stopped");
		}
		if (!moved)
			mk_udi_run(1);
	}
}

static int
send(int port, mk_u32 seed, unsigned long n)
{
	struct stream s = { .port = port, .out_seed = seed, .out = n };

	return transfer(&s, 1);
}

static int
receive(int port, mk_u32 seed, unsigned long n)
{
	struct stream s = { .port = port, .in_seed = seed, .in = n };

	return transfer(&s, 1);
}

/* The host does not read: send until nothing moves and every request waits.
 * Returns the bytes that the driver took, or 0. */
static unsigned long
stall(int port, mk_u32 seed)
{
	struct stream s = { .port = port, .out_seed = seed, .out = 4UL << 20 };
	mk_u64 idle = mk_ticks;

	while (mk_ticks - idle < 200) {
		if (put(&s))
			idle = mk_ticks;
		mk_udi_run(1);
	}
	if (ports[port].waiting != ports[port].max_req) {
		mk_fail("port %d did not stall: %lu bytes, %u waiting", port, s.out_at,
			ports[port].waiting);
		return 0;
	}
	return s.out_at;
}

/* ---- waiting ------------------------------------------------------------------ */

static int w_port;
static unsigned w_value;

static int changed(void) { return ports[w_port].changes >= w_value; }
static int silent(void) { return ports[w_port].waiting == w_value; }
static int is_bound(void) { return ports[w_port].bound; }
static int is_unbound(void) { return !ports[w_port].bound; }
static int is_gone(void) { return !ports[w_port].here; }
static int is_told(void) { return ports[w_port].answered == ports[w_port].asked; }
static int is_new(void) { return ports[w_port].plugged >= w_value && ports[w_port].bound; }

static int
until(int (*ready)(void), int port, unsigned value)
{
	w_port = port;
	w_value = value;
	return mk_wait(ready, MS);
}

static int
answer(int port, int slot, unsigned *modem)
{
	mk_u64 end = mk_ticks + MS;
	unsigned status;

	while (!port_ctrl_done(port, slot, &status, modem)) {
		if (mk_ticks > end)
			return -1;
		mk_udi_run(1);
	}
	return (int)status;
}

/* One control request: 1 if the status is as expected. */
static int
control(int port, unsigned op, unsigned long arg, int want, unsigned *modem)
{
	unsigned lines;
	int st;

	if (port_ctrl(port, 0, op, arg) != 0)
		return mk_fail("port %d: request %u not sent", port, op);
	st = answer(port, 0, &lines);
	if (modem)
		*modem = lines;
	return st == want || mk_fail("port %d: request %u: status %d, not %d", port, op, st, want);
}

static int
lines(int port, unsigned want)
{
	unsigned modem;

	if (!control(port, UDI_X_SERIAL_CTRL_GET_MODEM, 0, UDI_OK, &modem))
		return 0;
	return modem == want || mk_fail("port %d: modem lines %02x, not %02x", port, modem, want);
}

/* A DCD change number n (from 1) with these lines after it. */
static int
carrier(int port, unsigned n, unsigned want)
{
	if (!until(changed, port, n))
		return mk_fail("port %d: no modem change %u", port, n);
	n = (n - 1) % PORT_CHANGES;
	return (ports[port].change[n].modem == want && ports[port].change[n].delta == DCD) ||
	       mk_fail("port %d: modem %02x, delta %02x", port, ports[port].change[n].modem,
		       ports[port].change[n].delta);
}

/* The driver's counters against the client's own. Ask before an unbind. */
static int
counters(int port)
{
	const struct port *p = &ports[port];

	if (port_info(port) != 0 || !until(is_told, port, 0) || p->info_status != UDI_OK)
		return mk_fail("port %d: no counters", port);
	return (p->rx_bytes == p->got && p->tx_bytes == p->sent && p->dcd == p->changes) ||
	       mk_fail("port %d: counted %lu in, %lu out, %lu changes, not %lu, %lu, %u", port,
		       p->rx_bytes, p->tx_bytes, p->dcd, p->got, p->sent, p->changes);
}

static void
format(char *buf, unsigned long size, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	mk_vsnprintf(buf, size, fmt, ap);
	va_end(ap);
}

/* A request to drive.py about n bytes of the stream seed. */
static int
ask(const char *what, int port, mk_u32 seed, unsigned long n)
{
	char request[64];

	format(request, sizeof request, "%s %d %u %lu", what, port, seed, n);
	return mk_host(request, 0, 0);
}

/* ---- the checks, in order ------------------------------------------------------ */

static int
same(const char *a, const char *b)
{
	unsigned long n = strlen(a);

	return n == strlen(b) && memcmp(a, b, n) == 0;
}

static int
described(int port, const char *identifier, const char *name, unsigned caps)
{
	const struct port *p = &ports[port];

	return (p->bound && same(p->identifier, identifier) && same(p->name, name) &&
		p->kind == UDI_X_SERIAL_KIND_VIRTUAL && p->caps == caps && !p->max_baud &&
		p->max_req == 2 * DEVICE) ||
	       mk_fail("port %d: \"%s\" named \"%s\", kind %u, caps %x, %u requests", port,
		       p->identifier, p->name, p->kind, p->caps, p->max_req);
}

static int
enumeration(void)
{
	static const int id[] = { 0, 1, 3, 7 };
	unsigned i;

	for (i = 0; i < 4; i++)
		if (!until(is_bound, id[i], 0))
			return mk_fail("port %d is missing", id[i]);
	mk_udi_run(100);		/* for one too many */
	mk_udi_report();
	return described(0, "virtio-console", "", 0) &&
	       described(1, "virtio-serial", "org.udi-x.one", UDI_X_SERIAL_CAP_MODEM) &&
	       described(3, "virtio-serial",
			 "org.udi-x.abcdefghijklmnopqrstuvwxyzabcdefghijklmnopqrstuvwxyz",
			 UDI_X_SERIAL_CAP_MODEM) &&
	       described(7, "virtio-serial", "", UDI_X_SERIAL_CAP_MODEM) &&
	       mk_host("ports", 0, 0) &&
	       mk_pass("4 ports with their numbers and names, port 9 refused");
}

/* The device would drop what a port sends while nobody has it open. */
static int
closed(void)
{
	struct stream s = { .port = 1, .out_seed = 1, .out = 1000 };

	if (!lines(1, DTR_RTS) || !lines(7, DTR_RTS))
		return 0;
	while (put(&s))
		;
	mk_udi_run(200);
	if (ports[1].waiting != 16 || ports[1].sent)
		return mk_fail("closed port: %u requests waiting, %lu bytes sent",
			       ports[1].waiting, ports[1].sent);
	return control(1, UDI_X_SERIAL_CTRL_DRAIN, 50, UDI_STAT_TIMEOUT, 0) &&
	       ask("open", 1, 1, 1000) && carrier(1, 1, DTR_RTS | DCD) && lines(1, DTR_RTS | DCD) &&
	       until(silent, 1, 0) && ports[1].sent == 1000 &&
	       mk_pass("a closed port holds 1000 bytes until the host opens it");
}

static int
duplex(void)
{
	static struct stream s[] = {
		{ .port = 0, .out_seed = 10, .out = 8192, .in_seed = 20, .in = 8192 },
		{ .port = 1, .out_seed = 11, .out = 65536, .in_seed = 21, .in = 65536 },
		{ .port = 3, .out_seed = 13, .out = 65536, .in_seed = 23, .in = 65536 }
	};
	mk_u64 before = mk_irq_count(pci->irq);

	if (!mk_host("duplex", 0, 0) || !transfer(s, 3) || !mk_host("compared", 0, 0))
		return 0;
	return mk_pass("139264 bytes each way over 3 ports at once, %lu interrupts",
		       mk_irq_count(pci->irq) - before);
}

static int
refusals(void)
{
	return control(1, UDI_X_SERIAL_CTRL_SET_LINE, 0, UDI_STAT_NOT_SUPPORTED, 0) &&
	       control(1, UDI_X_SERIAL_CTRL_BREAK, 10, UDI_STAT_NOT_SUPPORTED, 0) &&
	       control(1, UDI_X_SERIAL_CTRL_SEND_XCHAR, 'x', UDI_STAT_NOT_SUPPORTED, 0) &&
	       control(1, UDI_X_SERIAL_CTRL_FLUSH, 4, UDI_STAT_INVALID_STATE, 0) &&
	       control(0, UDI_X_SERIAL_CTRL_SET_MODEM, 0, UDI_STAT_NOT_SUPPORTED, 0) &&
	       control(0, UDI_X_SERIAL_CTRL_GET_MODEM, 0, UDI_STAT_NOT_SUPPORTED, 0) &&
	       mk_pass("line settings, break and a console's modem lines refused");
}

/* One reader stalls. The other ports go on, and nothing is lost. */
static int
stalled(void)
{
	struct stream other = { .port = 3, .out_seed = 33, .out = 8192, .in_seed = 43, .in = 8192 };
	unsigned aborted = ports[1].aborted, modem;
	unsigned long n = stall(1, 31);

	if (!n || !ask("throttled", 3, 0, 8192) || !transfer(&other, 1) ||
	    !control(1, UDI_X_SERIAL_CTRL_DRAIN, 100, UDI_STAT_TIMEOUT, 0))
		return 0;
	if (port_ctrl(1, 1, UDI_X_SERIAL_CTRL_DRAIN, 0) != 0 ||
	    !control(1, UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_TX, UDI_OK, 0) ||
	    answer(1, 1, &modem) != UDI_STAT_ABORTED)
		return mk_fail("port 1: FLUSH did not end the DRAIN");
	aborted = ports[1].aborted - aborted;
	if (aborted != DEVICE || ports[1].waiting != DEVICE)
		return mk_fail("port 1: FLUSH aborted %u requests and left %u", aborted,
			       ports[1].waiting);
	n -= aborted * BLOCK;
	if (!ask("read", 1, 31, n) || !until(silent, 1, 0) ||
	    !control(1, UDI_X_SERIAL_CTRL_DRAIN, 0, UDI_OK, 0))
		return 0;
	return mk_pass("port 1 stalls after %lu bytes, port 3 goes on, FLUSH and DRAIN", n);
}

/* QEMU forgets the buffer it was working on when the host closes. */
static int
closing(void)
{
	unsigned round, aborted, changes = ports[1].changes;

	for (round = 0; round < 3; round++) {
		if (!stall(1, 50 + round))
			return 0;
		aborted = ports[1].aborted;
		if (!ask("close", 1, 0, 0) || !carrier(1, ++changes, DTR_RTS))
			return 0;
		/* what the driver still has waits for the next reader */
		if (ports[1].waiting != DEVICE || ports[1].aborted != aborted + 1)
			return mk_fail("closed port: %u requests waiting, %u aborted",
				       ports[1].waiting, ports[1].aborted - aborted);
		if (!control(1, UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_TX, UDI_OK, 0) ||
		    !control(1, UDI_X_SERIAL_CTRL_DRAIN, 0, UDI_OK, 0) ||
		    !ask("open", 1, 60 + round, 3000) || !carrier(1, ++changes, DTR_RTS | DCD) ||
		    !send(1, 60 + round, 3000) || !mk_host("compared", 0, 0))
			return 0;
	}
	return counters(1) && counters(0) &&
	       mk_pass("the host closes a stalled port 3 times, the next reader gets all");
}

/* The host sends, closes, opens and sends again before the client looks. */
static int
in_order(void)
{
	const struct port *p = &ports[1];
	unsigned changes = p->changes;
	unsigned long start = p->got;

	if (!ask("last", 1, 70, 10000))
		return 0;
	mk_udi_run(50);			/* the driver hears of it */
	if (!ask("first", 1, 71, 100))
		return 0;
	mk_udi_run(50);
	if (!p->held || p->changes != changes)
		return mk_fail("pulse: %u blocks held, %u changes", p->held, p->changes - changes);
	if (!receive(1, 70, 10000) || !carrier(1, changes + 1, DTR_RTS | DCD) ||
	    !receive(1, 71, 100))
		return 0;
	mk_udi_run(50);
	if (p->changes != changes + 1 || p->change[changes % PORT_CHANGES].at != start + 10000)
		return mk_fail("pulse: %u changes, after %lu bytes", p->changes - changes,
			       p->change[changes % PORT_CHANGES].at - start);
	return mk_pass("a closed and reopened port is reported after its 10000 bytes");
}

/* DTR opens and closes the guest's end. */
static int
dtr(void)
{
	unsigned long got = ports[1].got;
	unsigned modem;

	if (!control(1, UDI_X_SERIAL_CTRL_SET_MODEM, UDI_X_SERIAL_RTS, UDI_OK, &modem) ||
	    !ask("shut", 1, 80, 500))
		return 0;
	mk_udi_run(200);
	if (modem != (UDI_X_SERIAL_RTS | DCD) || ports[1].got != got)
		return mk_fail("without DTR: lines %02x, %lu bytes", modem, ports[1].got - got);
	return control(1, UDI_X_SERIAL_CTRL_SET_MODEM, DTR_RTS, UDI_OK, 0) &&
	       receive(1, 80, 500) && ask("ready", 1, 0, 0) &&
	       mk_pass("DTR closes and opens the guest's end");
}

static int
rebind(void)
{
	if (port_unbind(3) != 0 || !until(is_unbound, 3, 0))
		return mk_fail("port 3: client unbind");
	if (!ask("shut", 3, 90, 700))
		return 0;
	mk_udi_run(100);
	if (port_bind(3) != 0 || !until(is_bound, 3, 0))
		return mk_fail("port 3: client bind");
	return lines(3, DTR_RTS | DCD) && receive(3, 90, 700) && ask("ready", 3, 0, 0) &&
	       mk_pass("a client leaves port 3, the next one gets what came in between");
}

/* Port 3 goes with all requests outstanding. */
static int
unplug(void)
{
	unsigned dead = ports[3].dead;

	if (!stall(3, 100) || !ask("unplug", 3, 0, 0))
		return 0;
	if (!until(is_gone, 3, 0))
		return mk_fail("port 3 is still there");
	dead = ports[3].dead - dead;
	if (ports[3].waiting || dead <= DEVICE || ports[3].gone != 1 || mk_bound("portmap") != 3)
		return mk_fail("unplug: %u waiting, %u failed, gone %u times, %d ports",
			       ports[3].waiting, dead, ports[3].gone, mk_bound("portmap"));
	return mk_pass("port 3 unplugged, its requests answered, %u as failed", dead);
}

static int
plug(void)
{
	static struct stream s[] = {
		{ .port = 3, .out_seed = 113, .out = 5000, .in_seed = 123, .in = 5000 },
		{ .port = 5, .out_seed = 115, .out = 5000, .in_seed = 125, .in = 5000 },
		{ .port = 1, .out_seed = 111, .out = 5000, .in_seed = 121, .in = 5000 }
	};

	if (!mk_host("plug", 0, 0))
		return 0;
	/* 3 was replaced at once: the third region */
	if (!until(is_new, 3, 3) || !until(is_new, 5, 1))
		return mk_fail("plug: port 3 seen %u times, port 5 %u times", ports[3].plugged,
			       ports[5].plugged);
	if (!described(3, "virtio-serial", "org.udi-x.third", UDI_X_SERIAL_CAP_MODEM) ||
	    !described(5, "virtio-serial", "org.udi-x.five", UDI_X_SERIAL_CAP_MODEM) ||
	    !mk_host("plugged", 0, 0) || !transfer(s, 3) || !mk_host("compared", 0, 0))
		return 0;
	return mk_pass("ports 3 and 5 plugged in, 3 replaced, 5000 bytes each way");
}

static int
unbind(const char *what, int busy)
{
	unsigned long heap = mk_udi_heap_used();
	int i;

	if (!mk_unbind("vioserial", MS))
		return mk_fail("the driver did not unbind");
	if (busy >= 0 && (ports[busy].waiting || ports[busy].terminated != 2 * DEVICE))
		return mk_fail("unbind: %u requests waiting, %u terminated", ports[busy].waiting,
			       ports[busy].terminated);
	for (i = 0; busy >= 0 && i < N_PORTS; i++)
		if (ports[i].here || ports[i].waiting)
			return mk_fail("unbind: port %d is still there", i);
	/* at least the rings of 4 queues and a port's two pages */
	if (mk_udi_heap_used() + 6 * 4096 > heap)
		return mk_fail("unbind: heap %lu -> %lu", heap, mk_udi_heap_used());
	return mk_host(what, 0, 0);
}

static int
all_unbind(void)
{
	return stall(1, 130) && unbind("left", 1) &&
	       !mk_bound("vioserial") && !mk_bound("portmap") &&
	       mk_pass("driver unbound with 32 requests outstanding");
}

/* Unload the driver, which unbinds it. */
static int
unload(void)
{
	_udi_MA_destroy_driver_by_name("vioserial");
	return !mk_bound("vioserial") && !mk_bound("portmap");
}

/* Load it and offer it the device again. */
static int
load(void)
{
	const mk_module_t *m = mk_modules;
	_OSDEP_DRIVER_T props;
	unsigned st;

	while (!same(m->name, "vioserial"))
		m++;
	props.sprops = udi_std_sprops_parse((char *)m->sprops, (int)m->sprops_len, NULL);
	st = _udi_MA_install_driver(_udi_MA_driver_load(m->name, (udi_init_t *)m->info, props));
	return st == UDI_OK || mk_fail("the driver came back with status %x", st);
}

/* Each unbind with requests outstanding must free everything. */
static int
reloads(void)
{
	static const int id[] = { 0, 1, 3, 5, 7 };
	unsigned long heap[3];
	unsigned round, i;

	for (round = 0; round < 3; round++) {
		if (!stall(1, 140 + round))
			return 0;
		if (!unload() || ports[1].waiting || ports[1].terminated != 2 * DEVICE)
			return mk_fail("reload: %u requests waiting, %u terminated",
				       ports[1].waiting, ports[1].terminated);
		heap[round] = mk_udi_heap_used();
		if (!load())
			return 0;
		for (i = 0; i < 5; i++)
			if (!until(is_bound, id[i], 0))
				return mk_fail("reload: port %d is missing", id[i]);
	}
	/* (the first round may leave what the environment keeps) */
	if (heap[1] != heap[2])
		return mk_fail("reload: heap %lu -> %lu", heap[1], heap[2]);
	return mk_pass("unbound and bound 3 times with 32 requests outstanding, all memory freed");
}

/* ---- the variant with a device that fails --------------------------------------- */

/* Tell the device of more new buffers than queue n has. It then stops and
 * wants a reset. The offsets are those of QEMU's BAR 4. */
static void
wreck(unsigned n)
{
	volatile mk_u8 *regs = mk_mmio_map(pci->bar[4].base, pci->bar[4].size);
	volatile mk_u16 *avail;

	*(volatile mk_u16 *)(regs + 0x16) = (mk_u16)n;		/* queue_select */
	avail = (volatile mk_u16 *)(mk_uptr)*(volatile mk_u32 *)(regs + 0x28);
	avail[1] = (mk_u16)(avail[1] + 1000);
	__sync_synchronize();
	*(volatile mk_u16 *)(regs + 0x3000 + 4 * n) = (mk_u16)n;
}

static int
broken(void)
{
	static const int id[] = { 0, 1, 3, 7 };
	struct stream s = { .port = 3, .out_seed = 153, .out = 5000, .in_seed = 163, .in = 5000 };
	unsigned i, modem;

	if (!stall(1, 31) || port_ctrl(1, 1, UDI_X_SERIAL_CTRL_DRAIN, 0) != 0)
		return 0;
	mk_udi_run(20);
	wreck(1);
	if (!until(silent, 1, 0) || ports[1].dead != 2 * DEVICE)
		return mk_fail("broken device: %u requests waiting, %u failed", ports[1].waiting,
			       ports[1].dead);
	if (answer(1, 1, &modem) != UDI_STAT_NOT_RESPONDING)
		return mk_fail("broken device: DRAIN did not fail");
	for (i = 0; i < 4; i++) {
		if (!control(id[i], UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_TX,
			     UDI_STAT_NOT_RESPONDING, 0))
			return 0;
		if (port_write(id[i], "x", 1) != 1 || !until(silent, id[i], 0) ||
		    ports[id[i]].dead != (id[i] == 1 ? 2 * DEVICE + 1 : 1) || ports[id[i]].gone != 1)
			return mk_fail("broken device: port %d: %u failed, gone %u times", id[i],
				       ports[id[i]].dead, ports[id[i]].gone);
	}
	mk_pass("a device that fails is reported on every port, 32 requests answered");
	if (!unload() || !load())
		return mk_fail("broken device: no unbind and new bind");
	if (!until(is_new, 3, 2) || !mk_host("reloaded", 0, 0) || !transfer(&s, 1) ||
	    !mk_host("compared", 0, 0))
		return 0;
	return unbind("left", -1) && mk_pass("the next bind resets it, 5000 bytes each way");
}

/* ---- the variant with small devices ----------------------------------------------- */

static void
single(void)
{
	static struct stream s[] = {
		{ .port = 0, .out_seed = 10, .out = 8192, .in_seed = 20, .in = 30000 },
		{ .port = 1, .out_seed = 11, .out = 65536, .in_seed = 21, .in = 65536 }
	};

	if (!until(is_bound, 0, 0) || !until(is_bound, 1, 0)) {
		mk_fail("a port is missing");
		return;
	}
	mk_udi_report();
	if (!described(0, "virtio-console", "", 0) ||
	    !described(1, "virtio-serial", "", UDI_X_SERIAL_CAP_MODEM))
		return;
	mk_pass("a console without control queues, and one port of another device");
	if (!mk_host("duplex", 0, 0) || !transfer(s, 2) || !mk_host("compared", 0, 0))
		return;
	mk_pass("both ports carry data at once");
	/* sent while no client is there: the driver keeps it */
	if (port_unbind(0) != 0 || !until(is_unbound, 0, 0) || !ask("send", 0, 30, 700))
		return;
	mk_udi_run(100);
	if (port_bind(0) != 0 || !until(is_bound, 0, 0) || !receive(0, 30, 700))
		return;
	mk_pass("the console's next client gets what came in between");
	if (unbind("half", -1) && unbind("left", -1) && !mk_bound("portmap"))
		mk_pass("both devices unbound");
}

static void
test(void)
{
	pci = mk_pci_by_id(0x1af4, 0x1003, 0);
	if (!pci) {
		mk_fail("no virtio-serial-pci");
		return;
	}
	if (same(mk_variant(), "single")) {
		single();
		return;
	}
	if (same(mk_variant(), "broken")) {
		(void)(enumeration() && closed() && broken());
		return;
	}
	(void)(enumeration() && closed() && duplex() && refusals() && stalled() && closing() &&
	       in_order() && dtr() && rebind() && unplug() && plug() && reloads() &&
	       all_unbind());
}

/* serialmap serves one port and takes any. */
MK_GROUP = { .name = "vioserial-ports", .test = test, .skip = "serialmap" };
