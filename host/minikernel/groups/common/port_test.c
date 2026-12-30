/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

#define UDI_VERSION 0x101
#define UDI_X_SERIAL_VERSION 0x091
#include <udi.h>
#include <udi_x_serial.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_serial.h"
#include "port_test.h"

#define MS	5000UL
#define SLOW_MS	20000UL		/* for a port without interrupts */
#define CHUNK	2048UL
#define FIFO	128U			/* no port here has a longer one */

static const struct port_test *port;
static mk_u32 pos[2];			/* bytes out, bytes in */
static mk_u8 buf[CHUNK];

static int
settled(void)
{
	return !mk_serial_tx()->waiting;
}

static int
send(unsigned long n)
{
	char text[32];
	unsigned long i, done;

	for (i = 0; i < n; i++)
		buf[i] = mk_pattern(1, pos[0] + (mk_u32)i);
	done = mk_serial_write(buf, n);
	pos[0] += (mk_u32)done;
	if (done != n)
		return mk_fail("port: only %lu of %lu bytes queued", done, n);
	(void)udi_snprintf(text, sizeof text, "take %u", (unsigned)n);
	if (!mk_host(text, 0, 0))
		return 0;
	if (!mk_wait(settled, MS) || mk_serial_tx()->failed)
		return mk_fail("port: transmit requests not finished");
	return 1;
}

static int
receive(unsigned long n)
{
	mk_u64 end;
	unsigned long i, got = 0;
	char text[32];

	(void)udi_snprintf(text, sizeof text, "give %u", (unsigned)n);
	if (!mk_host(text, 0, 0))
		return 0;
	for (end = mk_ticks + SLOW_MS; got < n; got += i) {
		i = mk_serial_read(buf + got, n - got);
		if (i == 0) {
			if (mk_ticks > end)
				return mk_fail("port: %lu of %lu bytes received", got, n);
			mk_udi_run(1);
		}
	}
	for (i = 0; i < n; i++)
		if (buf[i] != mk_pattern(2, pos[1] + (mk_u32)i))
			return mk_fail("port: received byte %lu is wrong", pos[1] + i);
	pos[1] += (mk_u32)n;
	return 1;
}

static int
set_line(unsigned long baud, unsigned bits, int even, unsigned want)
{
	struct mk_serial_line line = { baud, bits,
		even ? UDI_X_SERIAL_PARITY_EVEN : UDI_X_SERIAL_PARITY_NONE,
		UDI_X_SERIAL_STOP_1, UDI_X_SERIAL_FLOW_NONE, 0, 0 };
	enum mk_serial_status status;
	mk_u64 end = mk_ticks + MS;

	if (mk_serial_set_line(0, &line) != 0)
		return mk_fail("port: line settings not queued");
	while (!mk_serial_ctrl_done(0, &status)) {
		if (mk_ticks > end)
			return mk_fail("port: line settings not answered");
		mk_udi_run(1);
	}
	if (mk_serial_reply(0)->status != want)
		return mk_fail("port: %lu baud %u bits: status %x, not %x", baud, bits,
			       mk_serial_reply(0)->status, want);
	return 1;
}

static int
settings(void)
{
	if (!set_line(9600, 7, 1, UDI_OK))
		return 0;
	if (!port->line_is(9600, 7, 1))
		return mk_fail("port: 9600 7E1 did not reach the registers");
	if (!set_line(115200, 8, 0, UDI_OK))
		return 0;
	if (!port->line_is(115200, 8, 0))
		return mk_fail("port: 115200 8N1 did not reach the registers");
	mk_pass("port line settings are in the registers");
	if (!set_line(port->bad_baud, 8, 0, UDI_STAT_INVALID_STATE) ||
	    !set_line(9600, 9, 0, UDI_STAT_INVALID_STATE))
		return 0;
	if (!port->line_is(115200, 8, 0))
		return mk_fail("port: refused settings changed the registers");
	return mk_pass("port refuses bad settings and keeps the old ones");
}

static int
transfers(void)
{
	static const unsigned size[] = { 1, 15, 16, 17, 64, 1000, CHUNK };
	mk_u64 irqs = mk_irq_count(port->line);
	unsigned i;

	for (i = 0; i < sizeof size / sizeof size[0]; i++)
		if (!send(size[i]) || !receive(size[i]))
			return 0;
	irqs = mk_irq_count(port->line) - irqs;
	if (irqs < pos[0] / 80)
		return mk_fail("port: only %lu interrupts on line %d", irqs, port->line);
	mk_pass("port %u bytes each way", pos[0]);
	return mk_pass("port interrupts on line %d", port->line);
}

/* The host does not read now, so writes pile up in the driver. With a
 * blocking port it does, and the unbind comes in the middle of the data. */
static int
unbind(void)
{
	const struct mk_serial_tx *tx = mk_serial_tx();
	unsigned long before = tx->bytes, last;
	mk_u64 idle, end;
	unsigned long i, n, queued = 0;
	unsigned waiting;
	char reply[16];

	if (port->blocking && !mk_host("listen", 0, 0))
		return 0;
	idle = mk_ticks;
	end = mk_ticks + 20000;
	do {
		for (i = 0; i < CHUNK; i++)
			buf[i] = mk_pattern(1, pos[0] + (mk_u32)(queued + i));
		n = mk_serial_write(buf, CHUNK);
		queued += n;
		last = tx->bytes;
		if (port->blocking) {
			while (tx->bytes == before && mk_ticks <= end)
				(void)mk_udi_poll();
			break;
		}
		mk_udi_run(5);
		if (n || tx->bytes != last)
			idle = mk_ticks;
		if (mk_ticks > end)
			return mk_fail("port: the transmitter never stalled");
	} while (mk_ticks - idle < 300);
	waiting = tx->waiting;
	if (waiting < 2)
		return mk_fail("port: %u requests outstanding", waiting);
	if (!mk_unbind(port->driver, MS))
		return mk_fail("port: unbind did not finish");
	if (tx->waiting || tx->terminated + tx->aborted < waiting ||
	    mk_bound(port->driver) || mk_serial_ready())
		return mk_fail("port: %u requests kept, %u terminated, %u aborted, %d bound",
			       tx->waiting, tx->terminated, tx->aborted,
			       mk_bound(port->driver));
	if (!port->quiet())
		return mk_fail("port: interrupts still enabled after unbind");
	mk_pass("port unbound with %u requests outstanding", waiting);

	/* What the wire carried is a prefix of what was queued. The driver may
	 * count what the port's FIFO then lost, but nothing more. */
	n = tx->bytes - before;
	if (!mk_host("drain", reply, sizeof reply))
		return 0;
	for (i = last = 0; reply[i] >= '0' && reply[i] <= '9'; i++)
		last = last * 10 + (unsigned long)(reply[i] - '0');
	if (last > queued || last > n + FIFO || last + FIFO < n || last == 0)
		return mk_fail("port: %lu bytes counted, %lu on the wire", n, last);
	return mk_pass("port bytes counted at unbind match the wire");
}

void
port_test(const struct port_test *p)
{
	port = p;
	mk_udi_report();
	if (!mk_wait(mk_serial_ready, MS) || mk_bound(p->driver) != 1 ||
	    mk_serial_info()->type != p->type) {
		mk_fail("port: driver %s: %d bound, type %u", p->driver,
			mk_bound(p->driver), mk_serial_info()->type);
		return;
	}
	mk_pass("port bound to %s", p->driver);
	(void)(settings() && transfers() && unbind() && mk_host("end", 0, 0));
}
