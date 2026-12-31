/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_ipoctal on QEMU's tpci200 and ipoctal232: 24 ports on one carrier, 8 on
 * a second one, and a carrier without a module, all on one interrupt line.
 * drive.py is at the other end of the ports. Port p sends the stream
 * mk_pattern(TX_SEED + p) and receives RX_SEED + p, so bytes on a wrong port
 * do not match. The test also reads the carriers' registers itself: the driver
 * only runs inside mk_udi_run() and the like. */
#include <stdarg.h>
#include "group.h"
#include "mk_udi.h"
#include "ports.h"
#define UDI_VERSION 0x101
#define UDI_X_SERIAL_VERSION 0x091
#include <udi.h>
#include <udi_x_serial.h>

/* The same in drive.py. */
#define TX_SEED	40
#define RX_SEED	80
#define ALONE	200UL	/* bytes each way on one port */
#define ALL	4096UL	/* on every port at once */
#define POLLED	160UL	/* without interrupts */
#define PAUSED	500UL	/* held back by XOFF */
#define BURST	3UL	/* fills the receiver */

#define TIMEOUT	10000	/* ms, per step or without any progress */

#define NCARDS	3
#define NPORTS	32
#define FIRST	24	/* ports on the first carrier */
#define EVERY	0xFFFFFFFFU
#define FIRST_24 0x00FFFFFFU

/* Carrier registers and the bits checked here */
#define LAS0BRD	(0x28 / 4)
#define LAS1BRD	(0x2C / 4)
#define BIG_ENDIAN_BIT 0x01000000U
#define CONTROL(slot) (1 + (slot))
#define STATUS	6
#define ENABLED	0xC0		/* both interrupts of a slot */
/* UART registers at a channel */
#define MR	1
#define SR	3		/* read */
#define SR_RXRDY 0x01
#define CR	5
#define RESET_MR_POINTER 0x10
#define MR1_8N	0x13
#define MR2_ONE	0x07

/* the modules, as in run.sh */
static const struct { unsigned card, slot; } module[NPORTS / 8] = {
	{ 0, 0 }, { 0, 1 }, { 0, 3 }, { 1, 2 }
};
static struct {
	const mk_pci_dev_t *pci;
	volatile mk_u32 *bridge;	/* BAR 0 */
	volatile mk_u16 *control;	/* BAR 2 */
	volatile mk_u8 *modules;	/* BAR 3 */
	unsigned slots;			/* bit per slot with a module */
} card[NCARDS];
static struct {
	int unit;
	volatile mk_u8 *regs;
	mk_u32 tx, rx;			/* stream offsets */
} port[NPORTS];
static int irq;
static int found;

static const struct port_ctrl fast = {
	UDI_X_SERIAL_CTRL_SET_LINE, 0, 38400, 8, UDI_X_SERIAL_PARITY_NONE, UDI_X_SERIAL_STOP_1,
	UDI_X_SERIAL_FLOW_NONE
};

/* ---- helpers -------------------------------------------------------------------- */

static const struct port_totals *totals(unsigned p) { return ports_totals(port[p].unit); }

/* Queue what fits of the next len bytes for port p. */
static unsigned long
put(unsigned p, unsigned long len)
{
	mk_u8 chunk[512];
	unsigned long i, n = len < sizeof chunk ? len : sizeof chunk;

	for (i = 0; i < n; i++)
		chunk[i] = mk_pattern(TX_SEED + p, port[p].tx + (mk_u32)i);
	n = ports_write(port[p].unit, chunk, n);
	port[p].tx += (mk_u32)n;
	return n;
}

/* Take and check what has arrived of the next len bytes. -1: wrong data. */
static long
get(unsigned p, unsigned long len)
{
	mk_u8 chunk[512], want;
	unsigned long i, n;

	n = ports_read(port[p].unit, chunk, len < sizeof chunk ? len : sizeof chunk);
	for (i = 0; i < n; i++, port[p].rx++) {
		want = mk_pattern(RX_SEED + p, port[p].rx);
		if (chunk[i] != want) {
			mk_fail("port %u: received byte %u is %02x, not %02x", p, port[p].rx,
				chunk[i], want);
			return -1;
		}
	}
	return (long)n;
}

/* Send and receive this much on each port in the mask, all at once. Nothing may
 * arrive on the others. The time limit is for a standstill: how long the whole
 * takes depends on the load of the host. */
static int
transfer(mk_u32 mask, unsigned long out, unsigned long in)
{
	unsigned long to_send[NPORTS], to_get[NPORTS], sent;
	mk_u64 until = mk_ticks + TIMEOUT;
	unsigned p, moved;
	mk_u32 left;
	mk_u8 byte;
	long got;

	for (p = 0; p < NPORTS; p++) {
		to_send[p] = mask & 1U << p ? out : 0;
		to_get[p] = mask & 1U << p ? in : 0;
	}
	do {
		for (p = left = moved = 0; p < NPORTS; p++) {
			if (!(mask & 1U << p))
				continue;
			sent = put(p, to_send[p]);
			got = get(p, to_get[p]);
			if (got < 0)
				return 0;
			to_send[p] -= sent;
			to_get[p] -= (unsigned long)got;
			moved |= sent || got;
			if (to_send[p] || to_get[p] || totals(p)->waiting)
				left |= 1U << p;
		}
		if (moved)
			until = mk_ticks + TIMEOUT;
		else if (left && mk_ticks >= until)
			return mk_fail("transfer: timeout on ports %x", left);
		if (left && !moved)
			mk_udi_run(1);
	} while (left);
	for (p = 0; p < NPORTS; p++) {
		if (ports_read(port[p].unit, &byte, 1))
			return mk_fail("port %u: unexpected byte %02x", p, byte);
		if (totals(p)->failed)
			return mk_fail("port %u: %u transmit requests failed", p,
				       totals(p)->failed);
	}
	return 1;
}

/* A request with its answer: 1 if the status is the expected one. */
static int
control(unsigned p, const struct port_ctrl *req, unsigned want, unsigned *modem)
{
	mk_u64 until = mk_ticks + TIMEOUT;
	unsigned status, lines;

	if (ports_ctrl(port[p].unit, 0, req) != 0)
		return mk_fail("port %u: request %u not queued", p, req->op);
	while (!ports_ctrl_done(port[p].unit, 0, &status, &lines)) {
		if (mk_ticks >= until)
			return mk_fail("port %u: no answer to request %u", p, req->op);
		mk_udi_run(1);
	}
	if (status != want)
		return mk_fail("port %u: request %u: status %x, not %x", p, req->op, status, want);
	if (modem)
		*modem = lines;
	return 1;
}

static int
simple(unsigned p, unsigned op, unsigned long arg, unsigned *modem)
{
	struct port_ctrl req = { 0 };

	req.op = op;
	req.arg = arg;
	return control(p, &req, UDI_OK, modem);
}

static int
get_counters(unsigned p, struct port_counters *c)
{
	mk_u64 until = mk_ticks + TIMEOUT;

	if (ports_get_counters(port[p].unit) != 0)
		return mk_fail("port %u: counters not queued", p);
	while (!ports_counters_done(port[p].unit, c)) {
		if (mk_ticks >= until)
			return mk_fail("port %u: no counters", p);
		mk_udi_run(1);
	}
	return 1;
}

/* Port p's own mode registers, once the driver is idle. */
static int
registers(unsigned p, unsigned mr1, unsigned mr2)
{
	unsigned a, b;

	port[p].regs[CR] = RESET_MR_POINTER;
	a = port[p].regs[MR];
	b = port[p].regs[MR];
	if (a == mr1 && b == mr2)
		return 1;
	return mk_fail("port %u: MR1 %02x MR2 %02x, not %02x %02x", p, a, b, mr1, mr2);
}

/* Interrupts of the slots in the mask are on, those of the others off, and
 * nothing is pending. */
static int
slots_on(unsigned c, unsigned mask)
{
	unsigned slot, got;

	for (slot = 0; slot < 4; slot++) {
		got = card[c].control[CONTROL(slot)];
		if (got != (mask & 1U << slot ? ENABLED : 0))
			return mk_fail("carrier %u: slot %u control %04x", c, slot, got);
	}
	got = card[c].control[STATUS];
	if (got)
		return mk_fail("carrier %u: status %04x", c, got);
	return 1;
}

/* A request to the host, "what p n" for something about port p. */
static int
ask(const char *fmt, ...)
{
	char text[64];
	va_list ap;

	va_start(ap, fmt);
	mk_vsnprintf(text, sizeof text, fmt, ap);
	va_end(ap);
	return mk_host(text, 0, 0);
}

/* Bytes both ways on port p, while the host watches all others. It sends its
 * bytes once it has everything from here and has seen the others silent. */
static int
alone(unsigned p)
{
	mk_u64 before = mk_irq_count(irq);

	if (!ask("only %u", p) || !transfer(1U << p, ALONE, ALONE))
		return 0;
	if (mk_irq_count(irq) == before)
		return mk_fail("port %u: no interrupt", p);
	return 1;
}

/* XOFF from the host stops port p. The byte after it shows that the driver has
 * seen it. Then n bytes are queued, or as many as the driver takes. */
static int
hold(unsigned p, unsigned long n)
{
	struct port_ctrl line = fast;
	unsigned long done = 0, now;

	line.flow = UDI_X_SERIAL_FLOW_XON_OUT;
	if (!control(p, &line, UDI_OK, 0) || !ask("xoff %u", p) || !transfer(1U << p, 0, 1))
		return 0;
	while (done < n && (now = put(p, n - done)) != 0)
		done += now;
	mk_udi_run(50);
	if (!done || !totals(p)->waiting)
		return mk_fail("port %u: nothing queued behind XOFF", p);
	return 1;
}

/* A second control request, number 1, while control() uses number 0. */
static int
drain(unsigned p, unsigned long limit)
{
	struct port_ctrl req = { 0 };

	req.op = UDI_X_SERIAL_CTRL_DRAIN;
	req.arg = limit;
	if (ports_ctrl(port[p].unit, 1, &req) != 0)
		return mk_fail("port %u: drain not queued", p);
	mk_udi_run(30);
	return 1;
}

static int
drained(unsigned p, unsigned want)
{
	mk_u64 until = mk_ticks + TIMEOUT;
	unsigned status, modem;

	while (!ports_ctrl_done(port[p].unit, 1, &status, &modem)) {
		if (mk_ticks >= until)
			return mk_fail("port %u: no answer to the drain", p);
		mk_udi_run(1);
	}
	if (status != want)
		return mk_fail("port %u: drain status %x, not %x", p, status, want);
	return 1;
}

/* ---- the checks, in order --------------------------------------------------------- */

/* Before UDI starts: the carriers with the opposite byte order, so that the
 * driver has to set it. */
static void
setup(void)
{
	unsigned c;

	for (c = 0; c < NCARDS; c++) {
		const mk_pci_dev_t *pci = mk_pci_by_id(0x1498, 0x30c8, (int)c);

		if (!pci || pci->bar[0].size != 0x80 || pci->bar[2].size != 0x100 ||
		    pci->bar[3].size != 0x400 || pci->bar[2].io || pci->bar[3].io)
			return;
		card[c].pci = pci;
		mk_pci_write(pci->bdf, 4, 2, mk_pci_read(pci->bdf, 4, 2) | 2);
		card[c].bridge = mk_mmio_map(pci->bar[0].base, 0x80);
		card[c].control = mk_mmio_map(pci->bar[2].base, 0x100);
		card[c].modules = mk_mmio_map(pci->bar[3].base, 0x400);
		card[c].bridge[LAS0BRD] |= BIG_ENDIAN_BIT;
		card[c].bridge[LAS1BRD] &= ~BIG_ENDIAN_BIT;
	}
	found = 1;
}

static int
find_ports(void)
{
	unsigned c, p, slot;

	if (!found)
		return mk_fail("there are no three TPCI200 with the expected BARs");
	irq = card[0].pci->irq;
	for (c = 1; c < NCARDS; c++)
		if (card[c].pci->irq != irq)
			return mk_fail("the carriers are on lines %d and %d", irq,
				       card[c].pci->irq);
	for (p = 0; p < NPORTS; p++) {
		c = module[p / 8].card;
		slot = module[p / 8].slot;
		card[c].slots |= 1U << slot;
		port[p].unit = ports_find((int)card[c].pci->bdf, 8 * slot + p % 8);
		port[p].regs = card[c].modules + 0x100 * slot + 0x10 * (p % 8);
		if (port[p].unit < 0 || !ports_bound(port[p].unit))
			return mk_fail("carrier %u: port %u.%u is not bound", c, slot, p % 8);
	}
	if (mk_bound("octmap") != NPORTS || mk_bound("udi_ipoctal") != NCARDS)
		return mk_fail("%d ports on %d carriers bound", mk_bound("octmap"),
			       mk_bound("udi_ipoctal"));
	return mk_pass("%u ports on two carriers and none on an empty one, all on line %d",
		       NPORTS, irq);
}

static int
describe(void)
{
	unsigned p, c;

	mk_udi_run(50);
	for (p = 0; p < NPORTS; p++) {
		const struct port_info *info = ports_info(port[p].unit);

		if (info->kind != UDI_X_SERIAL_KIND_UART || info->type != UDI_X_SERIAL_TYPE_OTHER ||
		    info->max_baud != 38400)
			return mk_fail("port %u: kind %u, type %u, %lu baud", p, info->kind,
				       info->type, info->max_baud);
		if (!registers(p, MR1_8N, MR2_ONE))
			return 0;
	}
	for (c = 0; c < NCARDS; c++) {
		if (!slots_on(c, card[c].slots))
			return 0;
		if ((card[c].bridge[LAS0BRD] & BIG_ENDIAN_BIT) ||
		    !(card[c].bridge[LAS1BRD] & BIG_ENDIAN_BIT))
			return mk_fail("carrier %u: byte order %08x %08x", c,
				       card[c].bridge[LAS0BRD], card[c].bridge[LAS1BRD]);
	}
	return mk_pass("8N1 in every port, interrupts on for the slots with a module");
}

/* Every port gets other settings. All registers are read after the last one. */
static int
settings(void)
{
	static const unsigned rates[] = {
		75, 110, 150, 300, 600, 1200, 1800, 2000, 2400, 4800, 9600, 19200, 38400
	};
	static const unsigned refused[] = { 0, 50, 7200, 57600, 115200 };
	/* by UDI_X_SERIAL_PARITY_*: none, odd, even, mark, space */
	static const unsigned mr1[] = { 0x10, 0x04, 0x00, 0x0C, 0x08 };
	struct port_ctrl line = fast;
	unsigned p, i, modem;

	for (p = 0; p < NPORTS; p++) {
		line = fast;
		line.baud = rates[p % 13];
		line.data_bits = 5 + p % 4;
		line.parity = p % 5;
		line.stop_bits = p & 4 ? UDI_X_SERIAL_STOP_2 : UDI_X_SERIAL_STOP_1;
		line.flow = p & 8 ? UDI_X_SERIAL_FLOW_RTS_CTS : 0;
		if (!control(p, &line, UDI_OK, 0))
			return 0;
	}
	for (i = 0; i < sizeof refused / sizeof refused[0]; i++) {
		line = fast;
		line.baud = refused[i];
		if (!control(i, &line, UDI_STAT_INVALID_STATE, 0))
			return 0;
	}
	line = fast;
	line.stop_bits = UDI_X_SERIAL_STOP_1_5;		/* with 5 data bits only */
	if (!control(0, &line, UDI_STAT_INVALID_STATE, 0))
		return 0;
	line = fast;
	line.data_bits = 9;
	if (!control(0, &line, UDI_STAT_NOT_SUPPORTED, 0))
		return 0;
	line = fast;
	line.flow = UDI_X_SERIAL_FLOW_DTR_DSR;
	if (!control(0, &line, UDI_STAT_NOT_SUPPORTED, 0))
		return 0;
	mk_udi_run(5);
	for (p = 0; p < NPORTS; p++)
		if (!registers(p, mr1[p % 5] | p % 4, (p & 4 ? 0x0F : p % 4 ? 0x07 : 0x00) |
			       (p & 8 ? 0x10 : 0)))
			return 0;
	mk_pass("%u different line settings, each in its own port's registers", NPORTS);

	/* RTS is write-only in the chip, so this is the driver's word. */
	for (p = 0; p < NPORTS; p++)
		if (!control(p, &fast, UDI_OK, 0) ||
		    !simple(p, UDI_X_SERIAL_CTRL_SET_MODEM, p & 1 ? UDI_X_SERIAL_RTS : 0, 0))
			return 0;
	for (p = 0; p < NPORTS; p++) {
		if (!simple(p, UDI_X_SERIAL_CTRL_GET_MODEM, 0, &modem))
			return 0;
		if (modem != (UDI_X_SERIAL_CTS | (p & 1 ? UDI_X_SERIAL_RTS : 0U)))
			return mk_fail("port %u: modem lines %02x", p, modem);
		if (!simple(p, UDI_X_SERIAL_CTRL_SET_MODEM, UDI_X_SERIAL_RTS, 0))
			return 0;
	}
	return mk_pass("RTS reported as set for each port alone, CTS on");
}

static int
data(void)
{
	struct port_counters c;
	mk_u64 before;
	unsigned p;

	for (p = 0; p < NPORTS; p++)
		if (!alone(p))
			return 0;
	mk_pass("%lu bytes each way on one port after the other, silence on the rest", ALONE);

	before = mk_irq_count(irq);
	if (!mk_host("all", 0, 0) || !transfer(EVERY, ALL, ALL))
		return 0;
	/* a service takes in 16 bytes at most */
	before = mk_irq_count(irq) - before;
	if (before < ALL / 16)
		return mk_fail("only %lu interrupts for %lu bytes", before, ALL);
	for (p = 0; p < NPORTS; p++) {
		if (!get_counters(p, &c))
			return 0;
		if (c.tx != ALONE + ALL || c.rx != ALONE + ALL || c.errors)
			return mk_fail("port %u: counted %lu out, %lu in, %lu errors", p, c.tx,
				       c.rx, c.errors);
	}
	return mk_pass("%lu bytes each way on all %u ports at once, %lu interrupts", ALL, NPORTS,
		       before);
}

/* The driver knows nothing yet of the bytes in the receiver when it gets a
 * SET_LINE, which resets the receiver. Without an interrupt, only its timer
 * can hide a loss, so this takes several ports. */
static int
burst(unsigned p)
{
	mk_u64 until = mk_ticks + TIMEOUT;

	if (!ask("burst %u", p))
		return 0;
	/* the timer may have been first */
	while (!(port[p].regs[SR] & SR_RXRDY) && !ports_readable(port[p].unit)) {
		if (mk_ticks >= until)
			return mk_fail("port %u: the burst did not arrive", p);
		mk_idle();
	}
	return control(p, &fast, UDI_OK, 0) && transfer(1U << p, 0, BURST);
}

/* With INTx off in the first carrier's command register, only the timer is
 * left. */
static int
no_interrupt(void)
{
	mk_u32 bdf = card[0].pci->bdf;
	mk_u32 cmd = mk_pci_read(bdf, 4, 2);
	mk_u64 before = mk_irq_count(irq);
	unsigned p;
	int ok;

	mk_pci_write(bdf, 4, 2, cmd | 0x400);
	ok = mk_host("polled", 0, 0) && transfer(FIRST_24, POLLED, POLLED);
	for (p = 0; ok && p < 8; p++)
		ok = burst(p);
	before = mk_irq_count(irq) - before;
	mk_pci_write(bdf, 4, 2, cmd);
	if (!ok)
		return 0;
	if (before)
		return mk_fail("%lu interrupts with INTx off", before);
	if (!alone(3))
		return 0;
	return mk_pass("INTx off: %lu bytes each way on %u ports by the timer, none lost by "
		       "SET_LINE, then interrupts again", POLLED, FIRST);
}

/* XOFF stops port 1. The others go on, its neighbour in the block included. */
static int
flow_out(void)
{
	unsigned long bytes;

	if (!hold(1, PAUSED))
		return 0;
	bytes = totals(1)->tx_bytes;
	if (!alone(0) || !alone(2) || !alone(FIRST))
		return 0;
	if (totals(1)->tx_bytes != bytes || !totals(1)->waiting)
		return mk_fail("port 1: sent after XOFF");
	if (!ask("xon %u %lu", 1, PAUSED) || !transfer(1U << 1, 0, 0) || !control(1, &fast, UDI_OK, 0))
		return 0;
	return mk_pass("XOFF held port 1 alone, XON released its %lu bytes", PAUSED);
}

/* Nobody reads port 9: the driver has to stop the host, and lose nothing. The
 * XON has to wait for the end of a break, and a flush must not drop it. */
static int
flow_in(void)
{
	struct port_ctrl line = fast, brk = { UDI_X_SERIAL_CTRL_BREAK, 10000, 0, 0, 0, 0, 0 };
	struct port_counters c;
	unsigned long n = 0;
	char reply[16], *s;

	line.flow = UDI_X_SERIAL_FLOW_XON_IN;
	if (!control(9, &line, UDI_OK, 0) || !mk_host("flood 9", reply, sizeof reply))
		return 0;
	for (s = reply; *s >= '0' && *s <= '9'; s++)
		n = 10 * n + (unsigned long)(*s - '0');
	if (n < 4096 || ports_ctrl(port[9].unit, 1, &brk) != 0)
		return mk_fail("port 9: flood of %lu bytes", n);
	mk_udi_run(30);
	if (!transfer(1U << 9, 0, n) ||
	    !simple(9, UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_TX, 0) ||
	    ports_ctrl_abort(port[9].unit, 1) != 0 || !drained(9, UDI_STAT_ABORTED))
		return mk_fail("port 9: %lu bytes during a break", n);
	if (!get_counters(9, &c) || !control(9, &fast, UDI_OK, 0) || !alone(9))
		return 0;
	if (c.errors)
		return mk_fail("port 9: %lu errors", c.errors);
	return mk_pass("port 9 stopped the host, all %lu bytes arrived, XON after a break and a flush", n);
}

static int
breaks(void)
{
	struct port_ctrl req = { UDI_X_SERIAL_CTRL_BREAK, 100, 0, 0, 0, 0, 0 };
	struct port_counters c;
	mk_u64 until, start = mk_ticks;
	unsigned p;
	mk_u8 byte;

	/* QEMU does not pass a sent break on: only its time shows. */
	if (!control(3, &req, UDI_OK, 0) || !alone(3))
		return 0;
	if (mk_ticks - start < 100)
		return mk_fail("port 3: a break of 100 ms took %lu ms", mk_ticks - start);

	if (!ask("break %u", 26))
		return 0;
	for (until = mk_ticks + TIMEOUT; !ports_read(port[26].unit, &byte, 1); mk_udi_run(1))
		if (mk_ticks >= until)
			return mk_fail("port 26: no break received");
	if (byte)
		return mk_fail("port 26: a break with byte %02x", byte);
	for (p = 0; p < NPORTS; p++) {
		if (!get_counters(p, &c))
			return 0;
		if (c.breaks != (p == 26) || c.errors != (p == 26) ||
		    !(totals(p)->rx_flags & UDI_X_SERIAL_RX_BREAK) != (p != 26))
			return mk_fail("port %u: %lu breaks, %lu errors, flags %x", p, c.breaks,
				       c.errors, totals(p)->rx_flags);
	}
	if (!alone(26) || !alone(27))
		return 0;
	return mk_pass("one break received, on port 26 alone, and data after it");
}

/* A drain of a held port ends by its limit, by an abort or by a flush. */
static int
cancel(void)
{
	unsigned status, modem, n;

	if (!hold(5, PAUSED))
		return 0;
	n = totals(5)->waiting;
	if (!drain(5, 200) || !drained(5, UDI_STAT_TIMEOUT) || !drain(5, 0))
		return 0;
	if (ports_ctrl_done(port[5].unit, 1, &status, &modem))
		return mk_fail("port 5: drained with data held");
	if (ports_ctrl_abort(port[5].unit, 1) != 0 || !drained(5, UDI_STAT_ABORTED) ||
	    !drain(5, 0) ||
	    !simple(5, UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_TX, 0) ||
	    !drained(5, UDI_STAT_ABORTED))
		return mk_fail("port 5: abort");
	if (totals(5)->waiting || totals(5)->aborted != n)
		return mk_fail("port 5: %u waiting, %u of %u aborted", totals(5)->waiting,
			       totals(5)->aborted, n);
	/* the flushed bytes never reach the host */
	port[5].tx -= (mk_u32)PAUSED;
	if (!control(5, &fast, UDI_OK, 0) || !mk_host("silent", 0, 0) || !alone(5) ||
	    !drain(5, 0) || !drained(5, UDI_OK))
		return 0;
	return mk_pass("a drain timed out, one was aborted, a flush ended one and %u requests", n);
}

static int left(void) { return ports_unbound(port[2].unit); }
static int back(void) { return ports_bound(port[2].unit); }

/* The first carrier sleeps and loses its registers, while the other goes on.
 * Port 2's client leaves meanwhile. */
static int
suspend(void)
{
	unsigned long bytes = totals(1)->tx_bytes;
	unsigned p, slot;

	if (ports_power(port[0].unit, 1) != 0 || !mk_wait(ports_power_done, TIMEOUT))
		return mk_fail("the first carrier did not suspend");
	for (p = 0; p < FIRST; p++) {
		port[p].regs[CR] = RESET_MR_POINTER;
		port[p].regs[MR] = 0;
		port[p].regs[MR] = 0;
	}
	for (slot = 0; slot < 4; slot++)
		card[0].control[CONTROL(slot)] = 0;
	card[0].bridge[LAS0BRD] |= BIG_ENDIAN_BIT;
	card[0].bridge[LAS1BRD] &= ~BIG_ENDIAN_BIT;
	if (put(1, PAUSED) != PAUSED)
		return mk_fail("port 1: data not queued");
	if (ports_unbind(port[2].unit) != 0 || !mk_wait(left, TIMEOUT))
		return mk_fail("port 2: unbind while suspended");
	if (!alone(FIRST) || !alone(31))
		return 0;
	if (totals(1)->tx_bytes != bytes || !totals(1)->waiting)
		return mk_fail("port 1: sent while suspended");
	if (ports_power(port[0].unit, 0) != 0 || !mk_wait(ports_power_done, TIMEOUT))
		return mk_fail("the first carrier did not resume");
	if (!ask("late %u %lu", 1, PAUSED) || !transfer(1U << 1, 0, 0))
		return 0;
	mk_udi_run(20);
	for (p = 0; p < NPORTS; p++) {
		if (!registers(p, MR1_8N, MR2_ONE))
			return 0;
		if (!(totals(p)->rx_flags & UDI_X_SERIAL_RX_STATE_LOST) !=
		    (p >= FIRST || p == 2))
			return mk_fail("port %u: flags %x", p, totals(p)->rx_flags);
	}
	if (ports_bind(port[2].unit) != 0 || !mk_wait(back, TIMEOUT) || !alone(2) ||
	    !control(2, &fast, UDI_OK, 0))
		return mk_fail("port 2: bind after the resume");
	if (!slots_on(0, card[0].slots) || !alone(0) || !alone(23))
		return 0;
	return mk_pass("a carrier suspended and resumed, its %lu held bytes sent", PAUSED);
}

static int rebound(void) { return ports_bound(port[0].unit); }
static int let_go(void) { return ports_unbound(port[0].unit) && !totals(0)->waiting; }

/* Port 0's client leaves with requests queued and comes back. */
static int
client_unbind(void)
{
	mk_u32 start = port[0].tx;
	unsigned n;

	if (!hold(0, 8192))
		return 0;
	n = totals(0)->waiting;
	if (n != ports_info(port[0].unit)->max_req)
		return mk_fail("port 0: only %u requests queued", n);
	if (ports_unbind(port[0].unit) != 0 || !mk_wait(let_go, TIMEOUT))
		return mk_fail("port 0: unbind");
	if (totals(0)->terminated != n)
		return mk_fail("port 0: %u of %u requests terminated", totals(0)->terminated, n);
	port[0].tx = start;
	if (!mk_host("silent", 0, 0) || !alone(1) || !alone(16))
		return 0;
	if (ports_bind(port[0].unit) != 0 || !mk_wait(rebound, TIMEOUT))
		return mk_fail("port 0: bind");
	mk_udi_run(20);
	if (!registers(0, MR1_8N, MR2_ONE) || !alone(0) || !control(0, &fast, UDI_OK, 0))
		return 0;
	return mk_pass("port 0 unbound with %u requests queued and bound again, others unaffected",
		       n);
}

/* The first carrier goes while two of its ports hold data. */
static int
driver_unbind(void)
{
	unsigned long heap;
	unsigned p, n[FIRST], old[FIRST];

	for (p = 0; p < FIRST; p++)
		old[p] = totals(p)->terminated;
	if (!hold(0, 8192) || !hold(18, 8192))
		return 0;
	for (p = 0; p < FIRST; p++)
		n[p] = totals(p)->waiting;
	heap = mk_udi_heap_used();
	if (!mk_unbind("udi_ipoctal", TIMEOUT))
		return mk_fail("the first carrier did not unbind");
	for (p = 0; p < FIRST; p++)
		if (ports_bound(port[p].unit) || totals(p)->waiting ||
		    totals(p)->terminated - old[p] != n[p])
			return mk_fail("port %u: %u waiting, %u of %u terminated", p,
				       totals(p)->waiting, totals(p)->terminated - old[p], n[p]);
	if (!slots_on(0, 0))
		return 0;
	if (mk_bound("udi_ipoctal") != 2 || mk_bound("octmap") != NPORTS - FIRST ||
	    mk_udi_heap_used() >= heap)
		return mk_fail("%d carriers and %d ports left, heap %lu -> %lu",
			       mk_bound("udi_ipoctal"), mk_bound("octmap"), heap,
			       mk_udi_heap_used());
	if (!mk_host("silent", 0, 0) || !alone(FIRST) || !alone(31))
		return 0;
	return mk_pass("carrier unbound with %u and %u requests queued, the other unaffected",
		       n[0], n[18]);
}

static int
told(void)
{
	unsigned p;

	for (p = FIRST; p < NPORTS; p++)
		if (!(totals(p)->rx_flags & UDI_X_SERIAL_RX_GONE))
			return 0;
	return !totals(28)->waiting;
}

/* The second carrier stops answering while a port holds data and a drain. */
static int
gone(void)
{
	mk_u32 bdf = card[1].pci->bdf;
	mk_u32 cmd = mk_pci_read(bdf, 4, 2);
	unsigned n, failed = totals(28)->failed;
	int ok;

	if (!hold(28, PAUSED) || !drain(28, 0))
		return 0;
	n = totals(28)->waiting;
	mk_pci_write(bdf, 4, 2, cmd & ~2U);
	ok = mk_wait(told, TIMEOUT) && drained(28, UDI_STAT_NOT_RESPONDING);
	if (!ok || totals(28)->failed - failed != n) {
		mk_pci_write(bdf, 4, 2, cmd);
		return mk_fail("dead carrier: %u of %u requests failed, flags %x",
			       totals(28)->failed - failed, n, totals(28)->rx_flags);
	}
	ok = control(FIRST, &fast, UDI_STAT_NOT_RESPONDING, 0) && mk_host("done", 0, 0);
	if (!ok || !mk_unbind("udi_ipoctal", TIMEOUT) || mk_bound("octmap"))
		return mk_fail("the dead carrier did not unbind");
	mk_pci_write(bdf, 4, 2, cmd);
	if (!mk_unbind("udi_ipoctal", TIMEOUT) || mk_bound("udi_ipoctal"))
		return mk_fail("the empty carrier did not unbind");
	return mk_pass("a carrier that stopped answering: %u requests failed, all ports told, unbound",
		       n);
}

static void
test(void)
{
	mk_udi_report();
	(void)(find_ports() && describe() && settings() && data() && no_interrupt() &&
	       flow_out() && flow_in() && breaks() && cancel() && suspend() &&
	       client_unbind() && driver_unbind() && gone());
}

/* octmap instead of the single-port client */
MK_GROUP = { .name = "ipoctal", .test = test, .setup = setup, .skip = "serialmap" };
