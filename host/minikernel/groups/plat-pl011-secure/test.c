/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Both PL011s of AArch64 virt with secure=on, at the same time. Port p sends
 * the stream mk_pattern(TX_SEED + p) and receives RX_SEED + p, so that bytes on
 * the other port do not match. */
#include "group.h"
#include "mk_udi.h"
#include "ports.h"
#define UDI_VERSION 0x101
#define UDI_X_SERIAL_VERSION 0x091
#include <udi.h>
#include <udi_x_serial.h>

#define TX_SEED	10
#define RX_SEED	20
#define MS	10000UL
#define CLOCK	24000000UL
#define BYTES	8000U
#define FIFO	16UL

#define IBRD	0x24
#define FBRD	0x28
#define LCR_H	0x2C
#define IMSC	0x38

static struct {
	const char *name;
	mk_u32 base;
	const mk_plat_dev_t *dev;
	int unit;
	mk_u32 tx, rx;
} port[2] = { { "pl011@9000000", 0x9000000, 0, -1, 0, 0 }, { "pl011@9040000", 0x9040000, 0, -1, 0, 0 } };

#define REG(p, r)	REG32(port[p].base + (r))

static int
ready(void)
{
	int p;

	for (p = 0; p < 2; p++) {
		port[p].unit = ports_find((int)port[p].dev->bdf, 0);
		if (port[p].unit < 0 || !ports_bound(port[p].unit))
			return 0;
	}
	return 1;
}

static int
bound(void)
{
	const mk_plat_dev_t *d;
	int i, p;

	for (i = 0; (d = mk_plat_dev(i)) != 0; i++)
		for (p = 0; p < 2; p++)
			if (d->reg[0].base == port[p].base)
				port[p].dev = d;
	if (!port[0].dev || !port[1].dev || !mk_wait(ready, MS))
		return mk_fail("ports not bound");
	if (port[0].dev->irq[0] == port[1].dev->irq[0] ||
	    ports_info(port[0].unit)->fifo != FIFO || ports_info(port[1].unit)->fifo != FIFO)
		return mk_fail("ports: FIFOs of %u and %u", ports_info(port[0].unit)->fifo,
			       ports_info(port[1].unit)->fifo);
	return mk_pass("ports: two UARTs bound");
}

static unsigned
set_line(int p, unsigned long baud, unsigned bits, unsigned parity)
{
	struct port_ctrl req = {
		UDI_X_SERIAL_CTRL_SET_LINE, 0, 0, 0, 0, UDI_X_SERIAL_STOP_1, UDI_X_SERIAL_FLOW_NONE
	};
	mk_u64 end = mk_ticks + MS;
	unsigned status, modem;

	req.baud = baud;
	req.data_bits = bits;
	req.parity = parity;
	if (ports_ctrl(port[p].unit, &req) != 0)
		return ~0U;
	while (!ports_ctrl_done(port[p].unit, &status, &modem)) {
		if (mk_ticks > end)
			return ~0U;
		mk_udi_run(1);
	}
	return status;
}

/* The divisor counts 64ths. Bits 6:5 are the length, 4 the FIFOs, 2:1 parity. */
static int
line_is(int p, unsigned long baud, unsigned lcr)
{
	return REG(p, IBRD) * 64 + REG(p, FBRD) == (CLOCK * 4 + baud / 2) / baud && REG(p, LCR_H) == lcr;
}

static int
settings(void)
{
	if (set_line(0, 9600, 7, UDI_X_SERIAL_PARITY_EVEN) != UDI_OK ||
	    set_line(1, 57600, 8, UDI_X_SERIAL_PARITY_NONE) != UDI_OK ||
	    !line_is(0, 9600, 0x56) || !line_is(1, 57600, 0x70))
		return mk_fail("ports: line control %x and %x", REG(0, LCR_H), REG(1, LCR_H));
	mk_pass("ports: each has its own line settings");
	if (set_line(1, 1600000, 8, UDI_X_SERIAL_PARITY_NONE) != UDI_STAT_INVALID_STATE ||
	    set_line(1, 9600, 9, UDI_X_SERIAL_PARITY_NONE) != UDI_STAT_INVALID_STATE ||
	    !line_is(0, 9600, 0x56) || !line_is(1, 57600, 0x70))
		return mk_fail("ports: a bad setting was taken");
	return mk_pass("ports: bad settings are refused");
}

static int
ask(const char *verb, unsigned mask, unsigned n, char *reply, unsigned long size)
{
	char text[40];

	(void)udi_snprintf(text, sizeof text, "%s %u %u", verb, mask, n);
	return mk_host(text, reply, size);
}

static unsigned long
put(int p, unsigned long n)
{
	mk_u8 part[512];
	unsigned long i;

	n = n < sizeof part ? n : sizeof part;
	for (i = 0; i < n; i++)
		part[i] = mk_pattern(TX_SEED + (mk_u32)p, port[p].tx + (mk_u32)i);
	n = ports_write(port[p].unit, part, n);
	port[p].tx += (mk_u32)n;
	return n;
}

/* So many bytes each way on the ports of the mask, all at once */
static int
transfer(unsigned mask, mk_u32 bytes)
{
	mk_u32 out[2], in[2];
	mk_u64 irqs[2], end;
	int p, left;
	mk_u8 part[512];
	unsigned long i, n;

	for (p = 0; p < 2; p++) {
		out[p] = port[p].tx + (mask >> p & 1 ? bytes : 0);
		in[p] = port[p].rx + (mask >> p & 1 ? bytes : 0);
		irqs[p] = mk_irq_count(port[p].dev->irq[0]);
	}
	if (!ask("move", mask, bytes, 0, 0))
		return 0;
	end = mk_ticks + MS;
	do {
		for (p = left = 0; p < 2; p++) {
			if (!(mask >> p & 1))
				continue;
			(void)put(p, out[p] - port[p].tx);
			n = ports_read(port[p].unit, part, sizeof part);
			for (i = 0; i < n; i++, port[p].rx++)
				if (part[i] != mk_pattern(RX_SEED + (mk_u32)p, port[p].rx))
					return mk_fail("port %d: received byte %u is wrong", p, port[p].rx);
			left |= port[p].tx != out[p] || port[p].rx != in[p] || ports_totals(port[p].unit)->waiting;
		}
		if (left && mk_ticks > end)
			return mk_fail("ports: %u and %u bytes out, %u and %u in", port[0].tx, port[1].tx,
				       port[0].rx, port[1].rx);
		mk_udi_run(1);
	} while (left);
	for (p = 0; p < 2; p++) {
		irqs[p] = mk_irq_count(port[p].dev->irq[0]) - irqs[p];
		if ((mask >> p & 1) && irqs[p] < bytes / 80)
			return mk_fail("port %d: only %lu interrupts", p, irqs[p]);
	}
	return ask("moved", mask, bytes, 0, 0);
}

/* The first instance goes in the middle of its data. The other one stays. */
static int
unbind(void)
{
	const struct port_totals *t;
	mk_u64 end;
	unsigned long before, sent;
	unsigned waiting, wire, i;
	char reply[16];
	int gone;

	if (!ask("listen", 3, 0, 0, 0))
		return 0;
	before = ports_totals(port[0].unit)->tx_bytes;
	sent = ports_totals(port[1].unit)->tx_bytes;
	while (put(0, 512) == 512)
		;
	while (put(1, 512) == 512)
		;
	for (end = mk_ticks + MS; ports_totals(port[0].unit)->tx_bytes == before ||
	     ports_totals(port[1].unit)->tx_bytes == sent; (void)mk_udi_poll())
		if (mk_ticks > end)
			return mk_fail("ports: nothing sent");
	i = ports_totals(port[0].unit)->waiting;
	waiting = ports_totals(port[1].unit)->waiting;
	if (!mk_unbind("pl011", MS) || mk_bound("pl011") != 1)
		return mk_fail("ports: the unbind did not finish");
	gone = !ports_bound(port[1].unit);
	if (ports_bound(port[!gone].unit) != 1)
		return mk_fail("ports: both are gone");
	waiting = gone ? waiting : i;
	before = gone ? sent : before;
	t = ports_totals(port[gone].unit);
	if (!waiting || t->waiting || !t->terminated || t->failed || REG(gone, IMSC))
		return mk_fail("port %d: %u requests, then %u, %u terminated, mask %x", gone, waiting,
			       t->waiting, t->terminated, REG(gone, IMSC));
	if (!ask("heard", 1U << gone, 0, reply, sizeof reply))
		return 0;
	for (i = wire = 0; reply[i] >= '0' && reply[i] <= '9'; i++)
		wire = wire * 10 + (unsigned)(reply[i] - '0');
	/* What the FIFO held is lost. */
	sent = t->tx_bytes - before;
	if (!wire || wire > sent + FIFO || sent > wire + FIFO)
		return mk_fail("port %d: %lu bytes counted, %u on the wire", gone, sent, wire);
	mk_pass("port %d unbound, %u of %u requests terminated", gone, t->terminated, waiting);

	/* The other one has sent all. */
	t = ports_totals(port[!gone].unit);
	for (end = mk_ticks + MS; t->waiting; mk_udi_run(1))
		if (mk_ticks > end)
			return mk_fail("port %d: stopped with the other", !gone);
	if (!ask("heard", 1U << !gone, 0, reply, sizeof reply))
		return 0;
	for (i = wire = 0; reply[i] >= '0' && reply[i] <= '9'; i++)
		wire = wire * 10 + (unsigned)(reply[i] - '0');
	if (wire != port[!gone].tx - BYTES || t->terminated || t->failed)
		return mk_fail("port %d: %u bytes on the wire", !gone, wire);
	if (!mk_unbind("pl011", MS) || mk_bound("pl011") || mk_bound("portsmap") || REG(!gone, IMSC))
		return mk_fail("port %d: the unbind did not finish", !gone);
	return mk_pass("port %d went on with %u bytes, then unbound", !gone, wire);
}

static void
test(void)
{
	mk_udi_report();
	(void)(bound() && settings() && transfer(3, BYTES) &&
	       mk_pass("ports: %u bytes each way on both at once, with interrupts", BYTES) && unbind());
}

MK_GROUP = { .name = "plat-pl011-secure", .test = test, .skip = "serialmap", .compatible = "arm,pl011" };
