/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_uart16550 on QEMU's pci-serial-4x and -2x, with a single-port card on the
 * same interrupt line. drive.py is at the other end of the seven ports. Port p
 * sends the stream mk_pattern(TX_SEED + p) and receives RX_SEED + p, so bytes
 * on a wrong port do not match. The test also reads the cards' registers
 * itself: the driver only runs inside mk_udi_run() and the like. */
#include <stdarg.h>
#include "group.h"
#include "mk_udi.h"
#include "ports.h"
#define UDI_VERSION 0x101
#define UDI_X_SERIAL_VERSION 0x091
#include <udi.h>
#include <udi_x_serial.h>

/* The same in drive.py. */
#define TX_SEED	10
#define RX_SEED	20
#define ALONE	600UL	/* bytes each way on one port */
#define ALL	12288UL	/* on every port at once */
#define POLLED	320UL	/* without interrupts */
#define PAUSED	500UL	/* held back by XOFF */

#define TIMEOUT	10000	/* ms, per step */
#define FIFO	16

/* 16550 registers and the bits checked here */
#define DLL	0
#define DLM	1
#define IER	1
#define LCR	3
#define MCR	4
#define LCR_BREAK	0x40
#define LCR_DLAB	0x80
#define MCR_QUIET	0x08	/* OUT2, the interrupt gate */
#define MCR_BOUND	0x0B	/* with DTR and RTS */
#define IER_IDLE	0x0D	/* all but transmitter empty */

static struct {
	unsigned device, ports;
	const char *driver;
	const mk_pci_dev_t *pci;
} card[] = {
	{ 0x0004, 4, "udi_uart_multi", 0 },
	{ 0x0003, 2, "udi_uart_multi", 0 },
	{ 0x0002, 1, "udi_uart", 0 }
};
#define NCARDS	3
#define NPORTS	7
#define EVERY	((1U << NPORTS) - 1)
#define FOUR	0x0FU			/* the 4-port card's */

static struct {
	int unit;
	mk_u16 regs;
	mk_u32 tx, rx;			/* stream offsets */
} port[NPORTS];
static int irq;

static const struct port_ctrl fast = {
	UDI_X_SERIAL_CTRL_SET_LINE, 0, 115200, 8, UDI_X_SERIAL_PARITY_NONE, UDI_X_SERIAL_STOP_1,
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
 * arrive on the others. */
static int
transfer(unsigned mask, unsigned long out, unsigned long in)
{
	unsigned long to_send[NPORTS], to_get[NPORTS], sent;
	mk_u64 until = mk_ticks + TIMEOUT;
	unsigned p, left, moved;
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
		if (left && mk_ticks >= until)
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

	if (ports_ctrl(port[p].unit, req) != 0)
		return mk_fail("port %u: request %u not queued", p, req->op);
	while (!ports_ctrl_done(port[p].unit, &status, &lines)) {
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

/* What port p's own registers hold, once the driver is idle. */
static int
registers(unsigned p, unsigned lcr, unsigned divisor, unsigned mcr, unsigned ier)
{
	mk_u16 at = port[p].regs;
	unsigned l, d, m, e;

	e = mk_inb(at + IER);
	m = mk_inb(at + MCR);
	l = mk_inb(at + LCR);
	mk_outb(at + LCR, (mk_u8)(l | LCR_DLAB));
	d = mk_inb(at + DLL) | (unsigned)mk_inb(at + DLM) << 8;
	mk_outb(at + LCR, (mk_u8)l);
	if (l == lcr && d == divisor && m == mcr && e == ier)
		return 1;
	return mk_fail("port %u: LCR %02x divisor %u MCR %02x IER %02x, not %02x %u %02x %02x",
		       p, l, d, m, e, lcr, divisor, mcr, ier);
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

/* ---- the checks, in order --------------------------------------------------------- */

static int
find_ports(void)
{
	unsigned c, i, n = 0;

	for (c = 0; c < NCARDS; c++) {
		const mk_pci_dev_t *pci = mk_pci_by_id(0x1b36, card[c].device, 0);

		if (!pci || !pci->bar[0].io || pci->bar[0].size != 8 * card[c].ports)
			return mk_fail("card 1b36:%04x: no BAR 0 with %u I/O ports", card[c].device,
				       8 * card[c].ports);
		if (c && pci->irq != irq)
			return mk_fail("the cards are on lines %d and %d", irq, pci->irq);
		irq = pci->irq;
		card[c].pci = pci;
		for (i = 0; i < card[c].ports; i++, n++) {
			port[n].unit = ports_find(pci->bdf, i);
			port[n].regs = (mk_u16)(pci->bar[0].base + 8 * i);
			if (port[n].unit < 0 || !ports_bound(port[n].unit))
				return mk_fail("card 1b36:%04x: port %u is not bound",
					       card[c].device, i);
		}
	}
	if (mk_bound("portsmap") != NPORTS)
		return mk_fail("%d ports bound", mk_bound("portsmap"));
	return mk_pass("4-, 2- and 1-port card: %u ports, all on line %d", NPORTS, irq);
}

static int
describe(void)
{
	unsigned p;

	mk_udi_run(50);
	for (p = 0; p < NPORTS; p++) {
		const struct port_info *info = ports_info(port[p].unit);

		if (info->kind != UDI_X_SERIAL_KIND_UART || info->fifo != FIFO ||
		    info->type != UDI_X_SERIAL_TYPE_16550A || info->max_baud != 115200)
			return mk_fail("port %u: type %u, FIFO %u, %lu baud", p, info->type,
				       info->fifo, info->max_baud);
		if (!registers(p, 0x03, 12, MCR_BOUND, IER_IDLE))
			return 0;
	}
	return mk_pass("every port is a 16550A at 9600 8N1");
}

/* Every port gets other settings. All registers are read after the last one. */
static int
settings(void)
{
	static const struct {
		struct port_ctrl line;
		unsigned lcr, divisor;
	} set[NPORTS] = {
		{ { UDI_X_SERIAL_CTRL_SET_LINE, 0, 115200, 8, UDI_X_SERIAL_PARITY_NONE,
		    UDI_X_SERIAL_STOP_1, 0 }, 0x03, 1 },
		{ { UDI_X_SERIAL_CTRL_SET_LINE, 0, 57600, 8, UDI_X_SERIAL_PARITY_ODD,
		    UDI_X_SERIAL_STOP_2, 0 }, 0x0F, 2 },
		{ { UDI_X_SERIAL_CTRL_SET_LINE, 0, 38400, 7, UDI_X_SERIAL_PARITY_EVEN,
		    UDI_X_SERIAL_STOP_1, 0 }, 0x1A, 3 },
		{ { UDI_X_SERIAL_CTRL_SET_LINE, 0, 19200, 6, UDI_X_SERIAL_PARITY_MARK,
		    UDI_X_SERIAL_STOP_1, 0 }, 0x29, 6 },
		{ { UDI_X_SERIAL_CTRL_SET_LINE, 0, 4800, 8, UDI_X_SERIAL_PARITY_SPACE,
		    UDI_X_SERIAL_STOP_1, 0 }, 0x3B, 24 },
		{ { UDI_X_SERIAL_CTRL_SET_LINE, 0, 300, 5, UDI_X_SERIAL_PARITY_NONE,
		    UDI_X_SERIAL_STOP_1_5, 0 }, 0x04, 384 },
		{ { UDI_X_SERIAL_CTRL_SET_LINE, 0, 2, 8, UDI_X_SERIAL_PARITY_NONE,
		    UDI_X_SERIAL_STOP_1, 0 }, 0x03, 57600 }
	};
	struct port_ctrl bad = fast;
	unsigned p, modem;
	/* QEMU keeps these asserted for a port that is no real one. */
	const unsigned inputs = UDI_X_SERIAL_CTS | UDI_X_SERIAL_DSR | UDI_X_SERIAL_DCD;

	bad.baud = 230400;
	for (p = 0; p < NPORTS; p++)
		if (!control(p, &set[p].line, UDI_OK, 0) ||
		    !control(p, &bad, UDI_STAT_INVALID_STATE, 0))
			return 0;
	mk_udi_run(5);
	for (p = 0; p < NPORTS; p++)
		if (!registers(p, set[p].lcr, set[p].divisor, MCR_BOUND, IER_IDLE))
			return 0;
	mk_pass("%u different line settings, each in its own port's registers", NPORTS);

	for (p = 0; p < NPORTS; p++)
		if (!simple(p, UDI_X_SERIAL_CTRL_SET_MODEM, p & 3, 0))
			return 0;
	mk_udi_run(5);
	for (p = 0; p < NPORTS; p++) {
		if (!simple(p, UDI_X_SERIAL_CTRL_GET_MODEM, 0, &modem) ||
		    !registers(p, set[p].lcr, set[p].divisor, MCR_QUIET | (p & 3), IER_IDLE))
			return 0;
		if (modem != (inputs | (p & 3)))
			return mk_fail("port %u: modem lines %02x", p, modem);
	}
	for (p = 0; p < NPORTS; p++)
		if (!simple(p, UDI_X_SERIAL_CTRL_SET_MODEM, 3, 0) || !control(p, &fast, UDI_OK, 0))
			return 0;
	return mk_pass("DTR and RTS set for each port alone");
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
	/* A service moves 80 bytes in at most, and the driver's 20 ms timer
	 * alone would take over ten seconds for the output. */
	before = mk_irq_count(irq) - before;
	if (before < ALL / 80)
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

/* With INTx off in the 4-port card's command register, only the timer is left. */
static int
no_interrupt(void)
{
	int bdf = card[0].pci->bdf;
	mk_u32 cmd = mk_pci_read(bdf, 4, 2);
	mk_u64 before = mk_irq_count(irq);
	int ok;

	mk_pci_write(bdf, 4, 2, cmd | 0x400);
	ok = mk_host("polled", 0, 0) && transfer(FOUR, POLLED, POLLED);
	before = mk_irq_count(irq) - before;
	mk_pci_write(bdf, 4, 2, cmd);
	if (!ok)
		return 0;
	if (before)
		return mk_fail("%lu interrupts with INTx off", before);
	if (!alone(3))
		return 0;
	return mk_pass("INTx off: %lu bytes each way on 4 ports by the timer, then interrupts again",
		       POLLED);
}

/* XOFF stops port 1. The others go on. */
static int
flow_control(void)
{
	struct port_ctrl line = fast;
	unsigned long bytes;

	line.flow = UDI_X_SERIAL_FLOW_XON_OUT;
	/* The byte after the XOFF shows that the driver has seen it. */
	if (!control(1, &line, UDI_OK, 0) || !ask("xoff %u %lu", 1, 0UL) || !transfer(1U << 1, 0, 1))
		return 0;
	bytes = totals(1)->tx_bytes;
	if (put(1, PAUSED) != PAUSED)
		return mk_fail("port 1: data not queued");
	if (!alone(0) || !alone(2) || !alone(5))
		return 0;
	if (totals(1)->tx_bytes != bytes || !totals(1)->waiting)
		return mk_fail("port 1: sent after XOFF");
	if (!ask("xon %u %lu", 1, PAUSED) || !transfer(1U << 1, 0, 0) || !control(1, &fast, UDI_OK, 0))
		return 0;
	return mk_pass("XOFF held port 1 alone, XON released its %lu bytes", PAUSED);
}

static int
breaks(void)
{
	struct port_ctrl req = { UDI_X_SERIAL_CTRL_BREAK, 100, 0, 0, 0, 0, 0 };
	struct port_counters c;
	mk_u64 until = mk_ticks + TIMEOUT;
	unsigned p, status, modem, on = 0;
	mk_u8 byte;

	if (ports_ctrl(port[3].unit, &req) != 0)
		return mk_fail("port 3: break not queued");
	while (!ports_ctrl_done(port[3].unit, &status, &modem)) {
		if (mk_ticks >= until)
			return mk_fail("port 3: break not over");
		for (p = 0; p < NPORTS; p++)
			if (mk_inb(port[p].regs + LCR) & LCR_BREAK)
				on |= 1U << p;
		mk_udi_run(1);
	}
	if (status != UDI_OK || on != 1U << 3)
		return mk_fail("break: status %x on ports %x, not on port 3 alone", status, on);

	if (!ask("break %u %lu", 2, 0UL))
		return 0;
	for (until = mk_ticks + TIMEOUT; !ports_read(port[2].unit, &byte, 1); mk_udi_run(1))
		if (mk_ticks >= until)
			return mk_fail("port 2: no break received");
	for (p = 0; p < NPORTS; p++) {
		if (!get_counters(p, &c))
			return 0;
		if (c.breaks != (p == 2) || c.errors != (p == 2) ||
		    !(totals(p)->rx_flags & UDI_X_SERIAL_RX_BREAK) != (p != 2))
			return mk_fail("port %u: %lu breaks, %lu errors, flags %x", p, c.breaks,
				       c.errors, totals(p)->rx_flags);
	}
	return mk_pass("a break sent on port 3 alone, one received on port 2 alone");
}

/* The 4-port card sleeps and loses its registers, while the others go on. */
static int
suspend(void)
{
	unsigned long bytes = totals(1)->tx_bytes;
	unsigned p;

	if (ports_power(port[0].unit, 1) != 0 || !mk_wait(ports_power_done, TIMEOUT))
		return mk_fail("the 4-port card did not suspend");
	for (p = 0; p < 4; p++) {
		mk_outb(port[p].regs + IER, 0);
		mk_outb(port[p].regs + LCR, 0);
		mk_outb(port[p].regs + MCR, 0);
	}
	if (put(1, PAUSED) != PAUSED)
		return mk_fail("port 1: data not queued");
	if (!alone(4) || !alone(6))
		return 0;
	if (totals(1)->tx_bytes != bytes || !totals(1)->waiting)
		return mk_fail("port 1: sent while suspended");
	for (p = 0; p < 4; p++)
		if (!registers(p, 0, 1, 0, 0))
			return 0;
	if (ports_power(port[0].unit, 0) != 0 || !mk_wait(ports_power_done, TIMEOUT))
		return mk_fail("the 4-port card did not resume");
	if (!ask("late %u %lu", 1, PAUSED) || !transfer(1U << 1, 0, 0))
		return 0;
	mk_udi_run(20);
	for (p = 0; p < NPORTS; p++) {
		if (!registers(p, 0x03, 1, MCR_BOUND, IER_IDLE))
			return 0;
		if (!(totals(p)->rx_flags & UDI_X_SERIAL_RX_STATE_LOST) != (p >= 4))
			return mk_fail("port %u: flags %x", p, totals(p)->rx_flags);
	}
	if (!alone(0) || !alone(3))
		return 0;
	return mk_pass("4-port card suspended and resumed, its %lu held bytes sent", PAUSED);
}

/* The host does not read port p: the socket fills, then the card, then the
 * driver's queue. 0: it did not. */
static int
stall(unsigned p)
{
	mk_u32 start = port[p].tx;
	mk_u64 idle = mk_ticks;

	if (!ask("stall %u %lu", p, 0UL))
		return 0;
	while (totals(p)->waiting < ports_info(port[p].unit)->max_req || mk_ticks - idle < 200) {
		if (put(p, 512))
			idle = mk_ticks;
		if (port[p].tx - start > 65536 || mk_ticks - idle > TIMEOUT)
			return mk_fail("port %u: the transmitter did not stall", p);
		mk_udi_run(1);
	}
	return 1;
}

static int rebound(void) { return ports_bound(port[0].unit); }
static int let_go(void) { return !ports_bound(port[0].unit) && !totals(0)->waiting; }

/* Port 0's client leaves with requests queued and comes back. */
static int
client_unbind(void)
{
	mk_u32 start = port[0].tx;
	unsigned long sent = totals(0)->tx_bytes;
	unsigned n, p;

	if (!stall(0) || !alone(1))
		return 0;
	n = totals(0)->waiting;
	if (ports_unbind(port[0].unit) != 0 || !mk_wait(let_go, TIMEOUT))
		return mk_fail("port 0: unbind");
	if (totals(0)->terminated != n)
		return mk_fail("port 0: %u of %u requests terminated", totals(0)->terminated, n);
	mk_udi_run(20);
	for (p = 0; p < NPORTS; p++)
		if (!registers(p, 0x03, 1, p ? MCR_BOUND : MCR_QUIET, p ? IER_IDLE : 0))
			return 0;
	if (!alone(3) || !alone(4))
		return 0;
	if (ports_bind(port[0].unit) != 0 || !mk_wait(rebound, TIMEOUT))
		return mk_fail("port 0: bind");
	mk_udi_run(20);
	if (!registers(0, 0x03, 12, MCR_BOUND, IER_IDLE))
		return 0;
	/* Both sides go on behind the last byte that the card took. The bind
	 * cleared its FIFO, so the last ones may be missing. */
	sent = totals(0)->tx_bytes - sent;
	port[0].tx = start + (mk_u32)sent;
	if (sent <= FIFO || !ask("resume %u %lu", 0, sent) ||
	    !simple(0, UDI_X_SERIAL_CTRL_DRAIN, TIMEOUT, 0) || !ask("drained %u %lu", 0, 0UL) ||
	    !alone(0) || !control(0, &fast, UDI_OK, 0))
		return mk_fail("port 0: not usable after %lu bytes and a new bind", sent);
	return mk_pass("port 0 unbound with %u requests queued and bound again, others unaffected",
		       n);
}

/* The whole 4-port card goes while two of its ports are stalled. */
static int
driver_unbind(void)
{
	unsigned long sent[4], heap;
	unsigned p, n[4], old[4];

	for (p = 0; p < 4; p++) {
		sent[p] = totals(p)->tx_bytes;
		old[p] = totals(p)->terminated;
	}
	if (!stall(0) || !stall(2))
		return 0;
	for (p = 0; p < 4; p++)
		n[p] = totals(p)->waiting;
	heap = mk_udi_heap_used();
	if (!mk_unbind(card[0].driver, TIMEOUT))
		return mk_fail("the 4-port card did not unbind");
	for (p = 0; p < 4; p++) {
		if (ports_bound(port[p].unit) || totals(p)->waiting ||
		    totals(p)->terminated - old[p] != n[p])
			return mk_fail("port %u: %u waiting, %u of %u terminated", p,
				       totals(p)->waiting, totals(p)->terminated - old[p], n[p]);
		if (!registers(p, 0x03, 1, MCR_QUIET, 0))
			return 0;
	}
	if (mk_bound(card[0].driver) != 1 || mk_bound("portsmap") != 3 ||
	    mk_udi_heap_used() >= heap)
		return mk_fail("%d cards and %d ports left, heap %lu -> %lu",
			       mk_bound(card[0].driver), mk_bound("portsmap"), heap,
			       mk_udi_heap_used());
	if (!ask("ended %u %lu", 0, totals(0)->tx_bytes - sent[0]) ||
	    !ask("ended %u %lu", 2, totals(2)->tx_bytes - sent[2]) ||
	    !alone(4) || !alone(5) || !alone(6))
		return 0;
	mk_pass("4-port card unbound with %u and %u requests queued, other cards unaffected",
		n[0], n[2]);

	if (!mk_unbind(card[1].driver, TIMEOUT) || !alone(6) || !mk_host("done", 0, 0) ||
	    !mk_unbind(card[2].driver, TIMEOUT))
		return mk_fail("the other cards did not unbind");
	for (p = 4; p < NPORTS; p++)
		if (!registers(p, 0x03, 1, MCR_QUIET, 0))
			return 0;
	if (mk_bound(card[1].driver) || mk_bound(card[2].driver) || mk_bound("portsmap"))
		return mk_fail("something is still bound");
	return mk_pass("every card unbound, its interrupts off, %lu interrupts on the line",
		       mk_irq_count(irq));
}

static void
test(void)
{
	mk_udi_report();
	(void)(find_ports() && describe() && settings() && data() && no_interrupt() &&
	       flow_control() && breaks() && suspend() && client_unbind() && driver_unbind());
}

/* portsmap instead of the single-port client */
MK_GROUP = { .name = "uart16550-multi", .test = test, .skip = "serialmap" };
