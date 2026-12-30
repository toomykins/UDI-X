/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* PCI serial card boot: udi_uart16550 on QEMU's pci-serial. As in vioserial.c,
 * host/minikernel/run_serial.py holds the other end of the port, byte i of each
 * direction is payload(direction, i), and "UART <step>" lines tell the host
 * what to do next. Sizes and steps must stay the same in both files.
 *
 * The test also reads the card's registers itself. Nothing else runs meanwhile:
 * the driver only runs inside mk_udi_run(). */
#include "mk.h"
#include "mk_udi.h"
#include "mk_serial.h"
#define UDI_VERSION 0x101
#define UDI_X_SERIAL_VERSION 0x091
#include <udi.h>
#include <udi_x_serial.h>

#define TIMEOUT	5000	/* ms, per step */
#define BULK	32768UL
#define WINDOW	4096UL	/* sent ahead of the host's answer */
#define POLLED	320UL	/* bytes each way without interrupts */
#define PAUSED	500UL	/* bytes held back by XOFF */
/* Fills the client (8 KiB and four blocks) and takes the driver's 1 KiB buffer
 * past XOFF_AT, but not to its end. */
#define SLOW	9100UL
#define XOFF_AT	512
#define XON_AT	128
#define EXCESS	12000UL	/* more than both buffers hold */
#define UNBOUND	32UL	/* bytes sent while no client is bound */
#define ROUNDS	3

/* 16550 registers and the bits checked here */
#define DLL	0
#define DLM	1
#define IER	1
#define LCR	3
#define MCR	4
#define LCR_BREAK	0x40
#define LCR_DLAB	0x80
#define MCR_BOUND	0x0B	/* DTR, RTS, OUT2 (the interrupt gate) */
#define MCR_QUIET	0x08	/* OUT2 */
#define IER_IDLE	0x0D	/* all but transmitter empty */

enum { TX, RX };

static const unsigned long sizes[] = {
	1, 2, 63, 64, 65, 255, 256, 257, 511, 512, 513, 1024, 4095, 4096, 4097, 10000
};
#define NSIZES	(sizeof sizes / sizeof sizes[0])

static const struct mk_serial_line fast = {
	115200, 8, UDI_X_SERIAL_PARITY_NONE, UDI_X_SERIAL_STOP_1, UDI_X_SERIAL_FLOW_NONE, 0, 0
};

static const mk_pci_dev_t *card;
static mk_u16 port;		/* the card's registers */
static mk_u32 pos[2];		/* stream offsets */
static mk_u8 seen[256];		/* byte values received */
static int passes;

/* The first 256 bytes of a stream are every byte value once. */
static mk_u8
payload(int direction, mk_u32 i)
{
	if (i < 256)
		return (mk_u8)(direction == TX ? i : 255 - i);
	i = (i + ((mk_u32)direction << 24)) * 2654435761U;
	i ^= i >> 15;
	return (mk_u8)(i * 2246822507U >> 24);
}

static int
fail(const char *what)
{
	mk_printf("FAIL: uart %s (tx byte %u, rx byte %u)\n", what, pos[TX], pos[RX]);
	return 0;
}

#define PASS(...) (mk_printf("PASS: uart " __VA_ARGS__), passes++)

/* Queue what fits of the next len bytes. */
static unsigned long
put(unsigned long len)
{
	mk_u8 chunk[1024];
	unsigned long i, n = len < sizeof chunk ? len : sizeof chunk;

	for (i = 0; i < n; i++)
		chunk[i] = payload(TX, pos[TX] + (mk_u32)i);
	n = mk_serial_write(chunk, n);
	pos[TX] += (mk_u32)n;
	return n;
}

/* Take and check what has arrived of the next len bytes. -1: wrong data. */
static long
get(unsigned long len)
{
	mk_u8 chunk[1024];
	unsigned long i, n;

	n = mk_serial_read(chunk, len < sizeof chunk ? len : sizeof chunk);
	for (i = 0; i < n; i++, pos[RX]++) {
		mk_u8 want = payload(RX, pos[RX]);

		if (chunk[i] != want) {
			mk_printf("FAIL: uart rx byte %u is %02x, expected %02x\n",
				  pos[RX], chunk[i], want);
			return -1;
		}
		seen[want] = 1;
	}
	return (long)n;
}

/* Send and receive this much, both at once. */
static int
transfer(unsigned long out, unsigned long in)
{
	mk_u64 until = mk_ticks + TIMEOUT;

	while (out || in || mk_serial_tx()->waiting) {
		unsigned long sent = put(out);
		long got = get(in);

		if (got < 0)
			return 0;
		out -= sent;
		in -= (unsigned long)got;
		if (mk_ticks >= until) {
			mk_printf("mk: %lu bytes to send and %lu to receive left\n", out, in);
			return fail("transfer timeout");
		}
		if (!sent && !got)
			mk_udi_run(1);
	}
	if (mk_serial_tx()->failed)
		return fail("transmit request failed");
	return 1;
}

/* Wait for the answer to the request in this slot. */
static int
answer(unsigned slot, udi_status_t want)
{
	mk_u64 until = mk_ticks + TIMEOUT;
	enum mk_serial_status status;

	while (!mk_serial_ctrl_done(slot, &status)) {
		if (mk_ticks >= until)
			return fail("control request timeout");
		mk_udi_run(1);
	}
	if (mk_serial_reply(slot)->status == (unsigned)want)
		return 1;
	mk_printf("mk: control request status %u, expected %u\n",
		  mk_serial_reply(slot)->status, (unsigned)want);
	return fail("control request status");
}

static int
control(unsigned op, unsigned long arg, udi_status_t want)
{
	if (mk_serial_ctrl(0, op, arg) != 0)
		return fail("control request not queued");
	if (answer(0, want))
		return 1;
	mk_printf("mk: request %u, arg %lu\n", op, arg);
	return 0;
}

static int
set_line(const struct mk_serial_line *line, udi_status_t want)
{
	if (mk_serial_set_line(0, line) != 0)
		return fail("line settings not queued");
	if (answer(0, want))
		return 1;
	mk_printf("mk: %lu baud, %u data bits, parity %u, stop bits %u, flow %x\n", line->baud,
		  line->data_bits, line->parity, line->stop_bits, line->flow);
	return 0;
}

static int
get_counters(struct mk_serial_counters *c)
{
	mk_u64 until = mk_ticks + TIMEOUT;

	if (mk_serial_get_counters() != 0)
		return fail("counters not queued");
	while (!mk_serial_counters_done(c)) {
		if (mk_ticks >= until)
			return fail("counters timeout");
		mk_udi_run(1);
	}
	return 1;
}

static int
wait_ready(int ready)
{
	mk_u64 until = mk_ticks + TIMEOUT;

	while (mk_serial_ready() != ready) {
		if (mk_ticks >= until)
			return fail(ready ? "client not bound" : "client not unbound");
		mk_udi_run(1);
	}
	return 1;
}

/* What the card itself holds, once the driver is idle. */
static int
registers(unsigned lcr, unsigned divisor, unsigned mcr, unsigned ier)
{
	unsigned l, d, m, e;

	mk_udi_run(5);
	e = mk_inb(port + IER);
	m = mk_inb(port + MCR);
	l = mk_inb(port + LCR);
	mk_outb(port + LCR, (mk_u8)(l | LCR_DLAB));
	d = mk_inb(port + DLL) | (unsigned)mk_inb(port + DLM) << 8;
	mk_outb(port + LCR, (mk_u8)l);
	if (l == lcr && d == divisor && m == mcr && e == ier)
		return 1;
	mk_printf("mk: LCR %02x divisor %u MCR %02x IER %02x, expected %02x %u %02x %02x\n",
		  l, d, m, e, lcr, divisor, mcr, ier);
	return fail("registers");
}

/* The 2-port card next to ours must be left alone. Only the osdep turns on bus
 * mastering, for a function a driver has mapped. */
static int
identity(void)
{
	const mk_pci_dev_t *other = 0;
	int i;

	for (i = 0; i < mk_pci_count(); i++)
		if (mk_pci_dev(i)->vendor == 0x1b36 && mk_pci_dev(i)->device == 0x0003)
			other = mk_pci_dev(i);
	if (!other || !(mk_pci_read(card->bdf, 4, 2) & 4) || (mk_pci_read(other->bdf, 4, 2) & 4))
		return fail("wrong card bound");
	PASS("1b36:0002 bound, 2-port card 1b36:0003 left alone\n");
	return 1;
}

static int
describe(void)
{
	const struct mk_serial_info *info = mk_serial_info();

	if (info->kind != UDI_X_SERIAL_KIND_UART || info->type != UDI_X_SERIAL_TYPE_16550A ||
	    info->fifo != 16 || info->min_baud != 2 || info->max_baud != 115200 ||
	    info->max_req != 32 || info->max_xfer != 64 ||
	    info->caps != (UDI_X_SERIAL_CAP_RTS_CTS | UDI_X_SERIAL_CAP_XON_XOFF |
			   UDI_X_SERIAL_CAP_MODEM | UDI_X_SERIAL_CAP_BREAK |
			   UDI_X_SERIAL_CAP_ERR_PRECISE))
		return fail("bind_ack description");
	if (!registers(0x03, 12, MCR_BOUND, IER_IDLE))
		return 0;
	PASS("describes a 16550A, line at 9600 8N1\n");
	return 1;
}

static int
settings(void)
{
	static const struct {
		struct mk_serial_line line;
		unsigned lcr, divisor;
	} good[] = {
		{ { 115200, 8, UDI_X_SERIAL_PARITY_NONE, UDI_X_SERIAL_STOP_1, 0, 0, 0 }, 0x03, 1 },
		{ { 57600, 8, UDI_X_SERIAL_PARITY_ODD, UDI_X_SERIAL_STOP_2, 0, 0, 0 }, 0x0F, 2 },
		{ { 38400, 7, UDI_X_SERIAL_PARITY_EVEN, UDI_X_SERIAL_STOP_1, 0, 0, 0 }, 0x1A, 3 },
		{ { 19200, 6, UDI_X_SERIAL_PARITY_MARK, UDI_X_SERIAL_STOP_1, 0, 0, 0 }, 0x29, 6 },
		{ { 10000, 8, UDI_X_SERIAL_PARITY_SPACE, UDI_X_SERIAL_STOP_1, 0, 0, 0 }, 0x3B, 12 },
		{ { 300, 5, UDI_X_SERIAL_PARITY_NONE, UDI_X_SERIAL_STOP_1_5, 0, 0, 0 }, 0x04, 384 },
		{ { 2, 8, UDI_X_SERIAL_PARITY_NONE, UDI_X_SERIAL_STOP_1, 0, 0, 0 }, 0x03, 57600 }
	};
	static const struct {
		struct mk_serial_line line;
		udi_status_t status;
	} bad[] = {
		{ { 0, 8, 0, UDI_X_SERIAL_STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 1, 8, 0, UDI_X_SERIAL_STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 230400, 8, 0, UDI_X_SERIAL_STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 115201, 8, 0, UDI_X_SERIAL_STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 1000000, 8, 0, UDI_X_SERIAL_STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 4, 0, UDI_X_SERIAL_STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 9, 0, UDI_X_SERIAL_STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, 5, UDI_X_SERIAL_STOP_1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, 0, UDI_X_SERIAL_STOP_1_5, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 5, 0, UDI_X_SERIAL_STOP_2, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, 0, 3, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, 0, UDI_X_SERIAL_STOP_1, 0, 1025, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, 0, UDI_X_SERIAL_STOP_1, 0, 100, 100 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, 0, UDI_X_SERIAL_STOP_1, UDI_X_SERIAL_FLOW_DTR_DSR, 0, 0 },
		  UDI_STAT_NOT_SUPPORTED }
	};
	static const unsigned ops[] = {
		6, UDI_X_SERIAL_CTRL_SET_RS485, UDI_X_SERIAL_CTRL_BREAK_ON,
		UDI_X_SERIAL_CTRL_BREAK_OFF, UDI_X_SERIAL_CTRL_SET_WAKE,
		UDI_X_SERIAL_CTRL_CONSOLE_HANDOFF, 200
	};
	unsigned i;

	for (i = 0; i < sizeof good / sizeof good[0]; i++) {
		if (!set_line(&good[i].line, UDI_OK) ||
		    !registers(good[i].lcr, good[i].divisor, MCR_BOUND, IER_IDLE))
			return 0;
		if (mk_serial_reply(0)->baud != 115200 / good[i].divisor)
			return fail("rate in the answer");
	}
	PASS("%u line settings reached the registers\n", i);

	if (!set_line(&good[1].line, UDI_OK))
		return 0;
	for (i = 0; i < sizeof bad / sizeof bad[0]; i++)
		if (!set_line(&bad[i].line, bad[i].status))
			return 0;
	for (i = 0; i < sizeof ops / sizeof ops[0]; i++)
		if (!control(ops[i], 1, UDI_STAT_NOT_SUPPORTED))
			return 0;
	if (!control(UDI_X_SERIAL_CTRL_BREAK, 0, UDI_STAT_INVALID_STATE) ||
	    !control(UDI_X_SERIAL_CTRL_BREAK, 10001, UDI_STAT_INVALID_STATE) ||
	    !registers(good[1].lcr, good[1].divisor, MCR_BOUND, IER_IDLE))
		return 0;
	PASS("invalid settings and requests refused, registers unchanged\n");
	return 1;
}

static int
modem_lines(void)
{
	/* QEMU keeps these asserted for a port that is no real one. */
	const unsigned inputs = UDI_X_SERIAL_CTS | UDI_X_SERIAL_DSR | UDI_X_SERIAL_DCD;
	unsigned lines;

	for (lines = 0; lines < 4; lines++) {
		if (!control(UDI_X_SERIAL_CTRL_SET_MODEM, lines, UDI_OK) ||
		    !registers(0x0F, 2, MCR_QUIET | lines, IER_IDLE) ||
		    !control(UDI_X_SERIAL_CTRL_GET_MODEM, 0, UDI_OK))
			return 0;
		if (mk_serial_reply(0)->modem != (inputs | lines))
			return fail("modem lines in the answer");
	}
	PASS("DTR and RTS set and read back, CTS, DSR and DCD on\n");
	return 1;
}

/* Each size out, then another size in once the host has checked the first. */
static int
round_trip(unsigned round, const struct mk_serial_line *line)
{
	mk_u64 count = mk_irq_count(card->irq);
	mk_u32 first[2];
	unsigned k;

	if (!set_line(line, UDI_OK))
		return 0;
	first[TX] = pos[TX];
	first[RX] = pos[RX];
	for (k = 0; k < NSIZES; k++)
		if (!transfer(sizes[k], 0) || !transfer(0, sizes[NSIZES - 1 - k]))
			return 0;
	if (mk_irq_count(card->irq) == count)
		return fail("no interrupt during a round");
	PASS("round %u at %lu baud: %u transfers each way, tx bytes %u-%u, rx bytes %u-%u\n",
	     round, line->baud, (unsigned)NSIZES, first[TX], pos[TX] - 1, first[RX], pos[RX] - 1);
	return 1;
}

/* A service moves at most a FIFO out and 80 bytes in, and the driver's 20 ms
 * timer alone would take ten seconds for a window. */
static int
interrupts(void)
{
	mk_u64 count = mk_irq_count(card->irq);
	unsigned long i;

	mk_printf("UART DUPLEX\n");
	for (i = 0; i < BULK / WINDOW; i++)
		if (!transfer(WINDOW, WINDOW))
			return 0;
	count = mk_irq_count(card->irq) - count;
	if (count < BULK / 80)
		return fail("too few interrupts");
	PASS("full duplex: %lu bytes each way with %lu interrupts\n", BULK, count);

	mk_printf("UART POLLED\n");
	mk_irq_release(card->irq);
	count = mk_irq_count(card->irq);
	if (!transfer(POLLED, 0) || !transfer(0, POLLED))
		return 0;
	if (mk_irq_count(card->irq) != count)
		return fail("interrupt on a masked line");
	mk_irq_claim(card->irq, 1);
	PASS("interrupt line masked: %lu bytes each way by the driver's timer\n", POLLED);
	return 1;
}

static int
flow_control(void)
{
	struct mk_serial_line line = fast;
	struct mk_serial_counters c;
	const struct mk_serial_tx *tx = mk_serial_tx();
	mk_u64 until;
	unsigned long bytes, rx;

	/* The byte after the host's XOFF shows that the driver has seen it. */
	line.flow = UDI_X_SERIAL_FLOW_XON_OUT;
	if (!set_line(&line, UDI_OK))
		return 0;
	mk_printf("UART XOFF\n");
	if (!transfer(0, 1))
		return 0;
	bytes = tx->bytes;
	if (put(PAUSED) != PAUSED)
		return fail("paused data not queued");
	if (!control(UDI_X_SERIAL_CTRL_DRAIN, 200, UDI_STAT_TIMEOUT))
		return 0;
	if (tx->bytes != bytes)
		return fail("sent after XOFF");
	mk_printf("UART PAUSED\n");
	if (!transfer(0, 0) || !control(UDI_X_SERIAL_CTRL_DRAIN, TIMEOUT, UDI_OK))
		return 0;
	PASS("XOFF from the host held %lu bytes back until XON\n", PAUSED);

	line.flow = UDI_X_SERIAL_FLOW_XON_IN;
	line.xoff_limit = XOFF_AT;
	line.xon_limit = XON_AT;
	if (!set_line(&line, UDI_OK) || !get_counters(&c))
		return 0;
	rx = c.rx;
	mk_printf("UART HOLD\n");
	for (until = mk_ticks + TIMEOUT; c.rx - rx < SLOW; ) {
		if (mk_ticks >= until)
			return fail("data for the slow reader missing");
		if (!get_counters(&c))
			return 0;
	}
	mk_udi_run(100);	/* the XOFF is out before anyone reads */
	if (!transfer(0, SLOW) || !set_line(&fast, UDI_OK))
		return 0;
	PASS("slow reader: %lu bytes intact, XOFF and XON sent\n", SLOW);
	return 1;
}

static int
breaks(void)
{
	struct mk_serial_counters c;
	enum mk_serial_status status;
	mk_u64 start = mk_ticks, until = start + TIMEOUT;
	mk_u8 byte;
	int on = 0;

	if (mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, 100) != 0)
		return fail("break not queued");
	while (!mk_serial_ctrl_done(0, &status)) {
		if (mk_ticks >= until)
			return fail("break timeout");
		if (mk_inb(port + LCR) == (0x03 | LCR_BREAK))
			on = 1;
		mk_udi_run(1);
	}
	if (status != MK_SERIAL_OK || !on || mk_ticks - start < 100 ||
	    !registers(0x03, 1, MCR_BOUND, IER_IDLE))
		return fail("break");
	PASS("break held for 100 ms, then released\n");

	if (mk_serial_rx_flags() & ~(unsigned)UDI_X_SERIAL_RX_MODEM)
		return fail("receive flags before any error");
	mk_printf("UART BREAK\n");
	for (until = mk_ticks + TIMEOUT; mk_serial_read(&byte, 1) == 0; mk_udi_run(1))
		if (mk_ticks >= until)
			return fail("no break received");
	if (!get_counters(&c))
		return 0;
	if (byte != 0 || c.breaks != 1 || c.errors != 1 ||
	    (mk_serial_rx_flags() & ~(unsigned)UDI_X_SERIAL_RX_MODEM) != UDI_X_SERIAL_RX_BREAK)
		return fail("received break not reported as one");
	PASS("received break reported\n");
	return 1;
}

/* The host stops reading: the socket fills, then the card, then the driver's
 * queue. 0: it did not. */
static int
stall(void)
{
	const struct mk_serial_tx *tx = mk_serial_tx();
	mk_u32 start = pos[TX];
	mk_u64 idle = mk_ticks;

	while (tx->waiting < mk_serial_info()->max_req || mk_ticks - idle < 200) {
		if (put(1024))
			idle = mk_ticks;
		if (pos[TX] - start > 65536 || mk_ticks - idle > TIMEOUT)
			return fail("transmitter did not stall");
		mk_udi_run(1);
	}
	return 1;
}

/* Tell the host how many bytes the card took. The card may have lost its FIFO
 * since. Both sides go on behind the last of them, once the host has read what
 * there is and sent a byte. */
static int
settle(int step, mk_u32 start, unsigned long sent)
{
	if (sent <= 16)
		return fail("nothing sent before the stall");
	pos[TX] = start + (mk_u32)sent;
	mk_printf("UART SENT %d %lu\n", step, sent);
	if (!control(UDI_X_SERIAL_CTRL_DRAIN, TIMEOUT, UDI_OK))
		return 0;
	mk_printf("UART DRAINED %d\n", step);
	return transfer(0, 1);
}

static int
stalled_line(void)
{
	const struct mk_serial_tx *tx = mk_serial_tx();
	mk_u32 start = pos[TX];
	unsigned long bytes = tx->bytes;
	unsigned n;
	mk_u64 until;
	mk_u8 byte;

	if (!stall() || !control(UDI_X_SERIAL_CTRL_DRAIN, 100, UDI_STAT_TIMEOUT))
		return 0;
	n = tx->waiting;
	if (mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0) != 0 ||
	    mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_TX) != 0)
		return fail("flush not queued");
	if (!answer(1, UDI_OK) || !answer(0, UDI_STAT_ABORTED))
		return 0;
	if (tx->waiting || tx->aborted != n)
		return fail("flush answered the wrong requests");
	if (!settle(0, start, tx->bytes - bytes))
		return 0;
	PASS("stalled line: DRAIN timed out, FLUSH aborted %u requests\n", n);

	start = pos[TX];
	bytes = tx->bytes;
	if (!stall())
		return 0;
	n = tx->waiting;
	if (mk_serial_unbind() != 0 || !wait_ready(0))
		return fail("unbind");
	/* ready drops before the driver has answered everything */
	for (until = mk_ticks + TIMEOUT; tx->waiting; mk_udi_run(1))
		if (mk_ticks >= until)
			return fail("unbind not finished");
	if (tx->terminated != n || tx->failed)
		return fail("unbind answered the wrong requests");
	mk_udi_run(20);
	if (!registers(0x03, 1, MCR_QUIET, 0))
		return 0;
	/* The driver drops what arrives now, 8 bytes at a time by its timer. */
	mk_printf("UART UNBOUND\n");
	mk_udi_run(500);
	if (mk_serial_bind() != 0)
		return fail("bind");
	if (!wait_ready(1) || !registers(0x03, 12, MCR_BOUND, IER_IDLE))
		return 0;
	if (mk_serial_read(&byte, 1))
		return fail("received data from before the bind");
	pos[RX] += UNBOUND;
	if (!settle(1, start, tx->bytes - bytes))
		return 0;
	PASS("unbind with %u requests queued, bound again at 9600 8N1\n", n);
	return 1;
}

/* Without flow control the driver drops what it has no room for and says so.
 * Nobody reads until everything has arrived, so the end is what is missing. */
static int
overrun(void)
{
	struct mk_serial_counters c;
	mk_u64 until = mk_ticks + TIMEOUT;
	unsigned long rx, flag = UDI_X_SERIAL_RX_SW_OVERRUN;

	if (!get_counters(&c))
		return 0;
	rx = c.rx;
	if (c.errors)
		return fail("errors after the bind");
	mk_printf("UART EXCESS\n");
	do {
		if (mk_ticks >= until)
			return fail("excess data missing");
		if (!get_counters(&c))
			return 0;
	} while (c.rx - rx + c.sw_overruns < EXCESS);
	if (c.sw_overruns == 0 || c.errors != c.sw_overruns ||
	    c.rx - rx + c.sw_overruns != EXCESS)
		return fail("overrun counters");
	if (!transfer(0, c.rx - rx))
		return 0;
	if (mk_serial_rx_flags() & flag)
		return fail("overrun flag before the gap");
	pos[RX] += (mk_u32)c.sw_overruns;
	mk_printf("UART AGAIN\n");
	if (!transfer(0, 64))
		return 0;
	if (!(mk_serial_rx_flags() & flag))
		return fail("no overrun flag");
	PASS("overrun: %lu of %lu bytes dropped, counted and flagged\n", c.sw_overruns, EXCESS);
	return 1;
}

static int
check_counters(void)
{
	struct mk_serial_counters c[2];
	unsigned long sum = 0;
	unsigned k;

	for (k = 0; k < NSIZES; k++)
		sum += sizes[k];
	if (!get_counters(&c[0]) || !round_trip(ROUNDS, &fast) || !get_counters(&c[1]))
		return 0;
	if (c[1].tx - c[0].tx != sum || c[1].rx - c[0].rx != sum || c[1].errors != c[0].errors) {
		mk_printf("mk: counters tx %lu rx %lu errors %lu\n", c[1].tx - c[0].tx,
			  c[1].rx - c[0].rx, c[1].errors - c[0].errors);
		return fail("counters");
	}
	PASS("counters: %lu bytes each way, no errors\n", sum);
	return 1;
}

static int
run(void)
{
	static const struct mk_serial_line lines[ROUNDS] = {
		{ 115200, 8, UDI_X_SERIAL_PARITY_NONE, UDI_X_SERIAL_STOP_1, 0, 0, 0 },
		{ 9600, 8, UDI_X_SERIAL_PARITY_EVEN, UDI_X_SERIAL_STOP_2, 0, 0, 0 },
		{ 57600, 8, UDI_X_SERIAL_PARITY_ODD, UDI_X_SERIAL_STOP_1, 0, 0, 0 }
	};
	mk_u64 until;
	mk_u8 byte;
	unsigned i;

	if (!card->bar[0].io || card->bar[0].size != 8)
		return fail("BAR 0 is not 8 I/O ports");
	if (card->irq >= 16)
		return fail("no interrupt line");
	port = (mk_u16)card->bar[0].base;
	if (!wait_ready(1))
		return 0;
	mk_udi_report();
	mk_udi_run(50);
	if (!identity() || !describe() || !settings() || !modem_lines())
		return 0;
	mk_printf("UART START\n");
	for (i = 0; i < ROUNDS; i++)
		if (!round_trip(i, &lines[i]))
			return 0;
	for (i = 0; i < 256; i++)
		if (!seen[i])
			return fail("a byte value was never received");
	if (!set_line(&fast, UDI_OK) || !interrupts() || !flow_control() || !breaks() ||
	    !stalled_line() || !overrun() || !check_counters())
		return 0;
	mk_udi_run(100);
	if (mk_serial_read(&byte, 1))
		return fail("unexpected data");
	PASS("IRQ %u delivered %lu interrupts\n", card->irq, mk_irq_count(card->irq));
	if (mk_serial_remove() != 0)
		return fail("driver unbind not started");
	for (until = mk_ticks + TIMEOUT; !mk_serial_removed(); mk_udi_run(1))
		if (mk_ticks >= until)
			return fail("driver unbind timeout");
	if (!registers(0x03, 1, MCR_QUIET, 0))
		return 0;
	PASS("driver unbound from the card, its interrupts off\n");
	return 1;
}

int
mk_uart_tests(const mk_pci_dev_t *dev)
{
	int failed;

	card = dev;
	failed = !run();
	mk_printf("MK UART RESULT: %d passed, %d failed\n", passes, failed);
	return failed;
}
