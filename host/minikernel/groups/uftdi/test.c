/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's usb-serial and usb-braille through udi_uftdi and the shared serial
 * client. drive.py is the far end of the line. Each HOST request names one of
 * its methods, which also checks what QEMU's FTDI model was told. */
#define UDI_VERSION	0x101
#define UDI_X_SERIAL_VERSION	0x091
#include <udi.h>
#include <udi_x_serial.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_serial.h"

#define MS	20000UL		/* per step */
#define BULK	65536UL
#define CLIENT_MIN	8192UL		/* the client's ring */
#define CLIENT	(CLIENT_MIN + 4 * 64)	/* and with its blocks, if they are full */
#define DRIVER	3584UL			/* the driver's ring */
#define DRIVER_HIGH	2688UL		/* it stops asking for more here */
#define CELLS	40

/* streams, as in drive.py */
enum { TX = 1, RX, HELD, LATE, FILL, DOTS };

static const mk_pci_dev_t *hc;
static mk_u32 pos[3];		/* TX and RX stream offsets */
static mk_u8 buf[BULK];

/* ---- helpers ------------------------------------------------------------- */

static int
fail(const char *what)
{
	return mk_fail("uftdi: %s (tx byte %u, rx byte %u, %u requests waiting)", what,
		       pos[TX], pos[RX], mk_serial_tx()->waiting);
}

/* An mk_host() request with numbers in it. */
static int
host(const char *fmt, ...)
{
	char text[80];
	va_list ap;

	va_start(ap, fmt);
	mk_vsnprintf(text, sizeof text, fmt, ap);
	va_end(ap);
	return mk_host(text, 0, 0);
}

static int ready(void) { return mk_serial_ready(); }
static int not_ready(void) { return !mk_serial_ready(); }
static int sent(void) { return mk_serial_tx()->waiting == 0; }
static int held(void) { return mk_serial_held() != 0; }
static int gone(void) { return !mk_bound("udi_uftdi") && !mk_bound("serialmap") && sent(); }

static unsigned long
put(unsigned long len)
{
	mk_u8 chunk[1024];
	unsigned long i, n = len < sizeof chunk ? len : sizeof chunk;

	for (i = 0; i < n; i++)
		chunk[i] = mk_pattern(TX, pos[TX] + (mk_u32)i);
	n = mk_serial_write(chunk, n);
	pos[TX] += (mk_u32)n;
	return n;
}

/* Take and check what has arrived of the next len bytes. -1: wrong data. */
static long
get(unsigned long len)
{
	mk_u8 chunk[1024], want;
	unsigned long i, n;

	n = mk_serial_read(chunk, len < sizeof chunk ? len : sizeof chunk);
	for (i = 0; i < n; i++, pos[RX]++) {
		want = mk_pattern(RX, pos[RX]);
		if (chunk[i] != want) {
			mk_fail("uftdi: byte %u from the host is %02x, expected %02x",
				pos[RX], chunk[i], want);
			return -1;
		}
	}
	return (long)n;
}

/* Send and receive this much, both at once. */
static int
move(unsigned long out, unsigned long in)
{
	mk_u64 end = mk_ticks + MS;
	unsigned long n;
	long got;

	while (out || in || !sent()) {
		n = put(out);
		got = get(in);
		if (got < 0)
			return 0;
		out -= n;
		in -= (unsigned long)got;
		if (mk_ticks >= end) {
			mk_printf("mk: %lu bytes to send and %lu to receive left\n", out, in);
			return fail("transfer timeout");
		}
		if (!n && !got)
			mk_udi_run(1);
	}
	return mk_serial_tx()->failed == 0 || fail("transmit request failed");
}

static int
transfer(unsigned long out, unsigned long in)
{
	return host("transfer %lu %lu", out, in) && move(out, in);
}

/* bytes that are not part of the stream */
static int
receive(mk_u8 *p, unsigned long len)
{
	mk_u64 end = mk_ticks + MS;
	unsigned long n = 0;

	while ((n += mk_serial_read(p + n, len - n)) < len) {
		if (mk_ticks >= end)
			return fail("data missing");
		mk_udi_run(1);
	}
	return 1;
}

static int
nothing(unsigned long ms)
{
	mk_u8 c;

	mk_udi_run(ms);
	return mk_serial_read(&c, 1) == 0 || fail("data from nowhere");
}

static int
answer(unsigned slot, unsigned want)
{
	enum mk_serial_status status;
	mk_u64 end = mk_ticks + MS;

	while (!mk_serial_ctrl_done(slot, &status)) {
		if (mk_ticks >= end)
			return fail("no answer to a control request");
		mk_udi_run(1);
	}
	if (mk_serial_reply(slot)->status != want)
		return mk_fail("uftdi: control request: status %x, not %x",
			       mk_serial_reply(slot)->status, want);
	return 1;
}

static int
control(unsigned op, unsigned long arg, unsigned want)
{
	return (mk_serial_ctrl(0, op, arg) == 0 || fail("control request not queued")) &&
	       answer(0, want);
}

static int
set_line(const struct mk_serial_line *line, unsigned want)
{
	return (mk_serial_set_line(0, line) == 0 || fail("SET_LINE not queued")) &&
	       answer(0, want);
}

static int
counters(struct mk_serial_counters *c)
{
	mk_u64 end = mk_ticks + MS;

	if (mk_serial_get_counters() != 0)
		return fail("counters not queued");
	while (!mk_serial_counters_done(c)) {
		if (mk_ticks >= end)
			return fail("no counters");
		mk_udi_run(1);
	}
	return 1;
}

/* Wait until the driver has received this much since start. */
static int
arrived(unsigned long start, unsigned long len)
{
	struct mk_serial_counters c;
	mk_u64 end = mk_ticks + MS;

	do {
		if (mk_ticks >= end)
			return fail("the driver did not receive everything");
		if (!counters(&c))
			return 0;
	} while (c.rx - start < len);
	return 1;
}

/* ---- the checks, in order ------------------------------------------------ */

static int
describe(void)
{
	const struct mk_serial_info *i = mk_serial_info();

	if (i->kind != UDI_X_SERIAL_KIND_USB_BRIDGE || i->max_req != 32 || i->max_xfer != 64 ||
	    i->min_baud != 184 || i->max_baud != 3000000 ||
	    i->caps != (UDI_X_SERIAL_CAP_RTS_CTS | UDI_X_SERIAL_CAP_XON_XOFF |
			UDI_X_SERIAL_CAP_MODEM | UDI_X_SERIAL_CAP_BREAK |
			UDI_X_SERIAL_CAP_DTR_DSR))
		return fail("description of the port");
	return host("opened") && mk_pass("uftdi: plugged in, a USB bridge of 184 to 3000000 baud");
}

static int
round_trips(void)
{
	/* around the client's 64 bytes, the 62 of a packet and the 496 of
	 * QEMU's buffer, then more than any buffer on the way */
	static const unsigned sizes[] = {
		1, 2, 61, 62, 63, 64, 65, 124, 125, 495, 496, 497, 512, 513, 1000, 4096, 10000
	};
	const unsigned n = sizeof sizes / sizeof sizes[0];
	static mk_u8 seen[256];
	mk_u64 irqs = mk_irq_count(hc->irq);
	mk_u32 i, first = pos[RX];
	unsigned k;

	for (k = 0; k < n; k++)
		if (!transfer(sizes[k], 0) || !transfer(0, sizes[n - 1 - k]))
			return 0;
	for (i = first; i < pos[RX]; i++)
		seen[mk_pattern(RX, i)] = 1;
	for (i = 0; i < 256; i++)
		if (!seen[i])
			return fail("a byte value is missing in the pattern");
	irqs = mk_irq_count(hc->irq) - irqs;
	if (irqs < 2 * n)
		return mk_fail("uftdi: %lu interrupts for %u transfers", irqs, 2 * n);
	return mk_pass("uftdi: %u transfers each way of 1 to 10000 bytes, %lu interrupts", n,
		       irqs);
}

static int
settings(void)
{
	static const struct { struct mk_serial_line line; unsigned long rate; const char *text; }
	good[] = {
		{ { 184, 7, UDI_X_SERIAL_PARITY_EVEN, UDI_X_SERIAL_STOP_1, 0, 0, 0 },
		  183, "7 E 1 0" },
		{ { 300, 8, UDI_X_SERIAL_PARITY_ODD, UDI_X_SERIAL_STOP_2, 0, 0, 0 },
		  300, "8 O 2 0" },
		{ { 38400, 8, UDI_X_SERIAL_PARITY_NONE, UDI_X_SERIAL_STOP_1,
		    UDI_X_SERIAL_FLOW_DTR_DSR, 0, 0 }, 38400, "8 N 1 2" },
		{ { 57600, 7, UDI_X_SERIAL_PARITY_ODD, UDI_X_SERIAL_STOP_2, 0, 0, 0 },
		  57553, "7 O 2 0" },
		{ { 230400, 8, UDI_X_SERIAL_PARITY_NONE, UDI_X_SERIAL_STOP_1,
		    UDI_X_SERIAL_FLOW_XON_XOFF, 0, 0 }, 230769, "8 N 1 4" },
		{ { 921600, 8, UDI_X_SERIAL_PARITY_NONE, UDI_X_SERIAL_STOP_1, 0, 0, 0 },
		  923076, "8 N 1 0" },
		{ { 1300000, 8, UDI_X_SERIAL_PARITY_NONE, UDI_X_SERIAL_STOP_1, 0, 0, 0 },
		  1333333, "8 N 1 0" },
		{ { 1500000, 8, UDI_X_SERIAL_PARITY_NONE, UDI_X_SERIAL_STOP_1, 0, 0, 0 },
		  1500000, "8 N 1 0" },
		{ { 2000000, 8, UDI_X_SERIAL_PARITY_NONE, UDI_X_SERIAL_STOP_1, 0, 0, 0 },
		  2000000, "8 N 1 0" },
		{ { 3000000, 8, UDI_X_SERIAL_PARITY_NONE, UDI_X_SERIAL_STOP_1, 0, 0, 0 },
		  3000000, "8 N 1 0" },
		{ { 115200, 8, UDI_X_SERIAL_PARITY_NONE, UDI_X_SERIAL_STOP_1,
		    UDI_X_SERIAL_FLOW_RTS_CTS, 0, 0 }, 115384, "8 N 1 1" },
	};
	static const struct { struct mk_serial_line line; unsigned want; } bad[] = {
		{ { 0, 8, 0, 0, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 150, 8, 0, 0, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 2500000, 8, 0, 0, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 3000001, 8, 0, 0, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 5, 0, 0, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 9, 0, 0, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, 5, 0, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, 0, 1, 0, 0, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, 0, 0, 0, 3585, 0 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, 0, 0, 0, 100, 100 }, UDI_STAT_INVALID_STATE },
		{ { 9600, 8, 0, 0, UDI_X_SERIAL_FLOW_RTS_CTS | UDI_X_SERIAL_FLOW_XON_OUT, 0, 0 },
		  UDI_STAT_NOT_SUPPORTED },
		{ { 9600, 8, 0, 0, 0x10, 0, 0 }, UDI_STAT_NOT_SUPPORTED },
	};
	static const struct mk_serial_line mark = {
		9600, 8, UDI_X_SERIAL_PARITY_MARK, UDI_X_SERIAL_STOP_1, 0, 0, 0
	};
	unsigned k;

	for (k = 0; k < sizeof good / sizeof good[0]; k++) {
		if (!set_line(&good[k].line, UDI_OK))
			return 0;
		if (mk_serial_reply(0)->baud != good[k].rate)
			return mk_fail("uftdi: %lu baud for %lu", mk_serial_reply(0)->baud,
				       good[k].line.baud);
		if (!host("line %lu %lu %s", good[k].line.baud, good[k].rate, good[k].text) ||
		    !transfer(70, 70))
			return 0;
	}
	mk_pass("uftdi: %u line settings as asked for", k);

	for (k = 0; k < sizeof bad / sizeof bad[0]; k++)
		if (!set_line(&bad[k].line, bad[k].want))
			return 0;
	if (!control(UDI_X_SERIAL_CTRL_SET_RS485, 0, UDI_STAT_NOT_SUPPORTED) ||
	    !control(UDI_X_SERIAL_CTRL_BREAK, 0, UDI_STAT_INVALID_STATE) ||
	    !control(UDI_X_SERIAL_CTRL_FLUSH, 4, UDI_STAT_INVALID_STATE) || !host("untouched"))
		return 0;
	mk_pass("uftdi: %u impossible settings refused", k);

	/* The chip has mark parity, QEMU's model stalls the request. */
	return set_line(&mark, UDI_STAT_INVALID_STATE) && host("restored 8 0") &&
	       transfer(70, 70) &&
	       mk_pass("uftdi: a setting that the device refuses leaves the line as it was");
}

static int
modem(void)
{
	const unsigned in = UDI_X_SERIAL_CTS | UDI_X_SERIAL_DSR | UDI_X_SERIAL_DCD;
	static const struct { unsigned out; const char *value; } set[] = {
		{ 0, "300" }, { UDI_X_SERIAL_DTR, "301" }, { UDI_X_SERIAL_RTS, "302" },
		{ UDI_X_SERIAL_DTR | UDI_X_SERIAL_RTS, "303" },
	};
	unsigned k;

	/* 9600 8N1 without flow control, which would keep RTS to itself */
	if (!control(UDI_X_SERIAL_CTRL_SET_LINE, 0, UDI_OK) ||
	    !host("line 9600 9600 8 N 1 0"))
		return 0;
	for (k = 0; k < 4; k++) {
		if (!control(UDI_X_SERIAL_CTRL_SET_MODEM, set[k].out, UDI_OK) ||
		    !control(UDI_X_SERIAL_CTRL_GET_MODEM, 0, UDI_OK))
			return 0;
		if (mk_serial_reply(0)->modem != (in | set[k].out))
			return mk_fail("uftdi: modem lines %x, expected %x",
				       mk_serial_reply(0)->modem, in | set[k].out);
		if (!host("outputs %s", set[k].value))
			return 0;
	}
	return mk_pass("uftdi: DTR and RTS set, CTS, DSR and DCD read");
}

static int
breaks(void)
{
	const unsigned want = UDI_X_SERIAL_RX_BREAK | UDI_X_SERIAL_RX_ERR_IMPRECISE;
	const unsigned mask = ~(unsigned)UDI_X_SERIAL_RX_MODEM;
	struct mk_serial_counters c;
	mk_u64 start;

	start = mk_ticks;
	if (put(1000) != 1000 || !control(UDI_X_SERIAL_CTRL_BREAK, 100, UDI_OK))
		return 0;
	if (mk_ticks - start < 100 || !sent())
		return fail("the break was too short or too early");
	if (!host("broken 1000"))
		return 0;
	mk_pass("uftdi: break of 100 ms after the queued data");

	if (mk_serial_rx_flags() & mask)
		return fail("receive flags before any error");
	if (!host("do_break") || !move(0, 1) || !counters(&c))
		return 0;
	if ((mk_serial_rx_flags() & mask) != want || c.breaks != 1 || c.errors != 1)
		return mk_fail("uftdi: break from the line: flags %x, %lu breaks, %lu errors",
			       mk_serial_rx_flags(), c.breaks, c.errors);
	return mk_pass("uftdi: break from the line reported once");
}

/* bytes of another stream that cannot be XON or XOFF */
static void
high_bytes(mk_u8 *p, mk_u32 seed, unsigned len)
{
	unsigned i;

	for (i = 0; i < len; i++)
		p[i] = mk_pattern(seed, i) | 0x80;
}

static int
xon_xoff(void)
{
	static const struct mk_serial_line line = {
		115200, 8, UDI_X_SERIAL_PARITY_NONE, UDI_X_SERIAL_STOP_1,
		UDI_X_SERIAL_FLOW_XON_XOFF, 0, 0
	};
	const unsigned len = 500, reqs = (500 + 63) / 64, urgent = 'U';
	const unsigned long fill = CLIENT + DRIVER_HIGH + 400;
	const struct mk_serial_tx *tx = mk_serial_tx();
	unsigned long bytes;
	unsigned aborted;
	mk_u32 i;
	mk_u8 c;

	if (!set_line(&line, UDI_OK) || !host("line 115200 115384 8 N 1 4"))
		return 0;
	/* XOFF is not delivered, the byte after it is */
	if (!host("xoff") || !receive(&c, 1))
		return 0;
	if (c != 'x')
		return mk_fail("uftdi: %02x delivered after XOFF", c);
	bytes = tx->bytes;
	aborted = tx->aborted;
	high_bytes(buf, HELD, len);
	if (mk_serial_write(buf, len) != len)
		return fail("data not queued");
	if (!control(UDI_X_SERIAL_CTRL_DRAIN, 200, UDI_STAT_TIMEOUT) ||
	    !control(UDI_X_SERIAL_CTRL_SEND_XCHAR, urgent, UDI_OK) || !host("held %u", urgent))
		return 0;
	if (mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0) != 0 ||
	    mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_TX) != 0)
		return fail("flush not queued");
	if (!answer(1, UDI_OK) || !answer(0, UDI_STAT_ABORTED))
		return 0;
	if (!sent() || tx->aborted - aborted != reqs || tx->bytes != bytes)
		return fail("FLUSH answered the wrong requests");
	mk_pass("uftdi: XOFF holds data, DRAIN times out, FLUSH takes back %u requests", reqs);

	high_bytes(buf, LATE, len);
	if (mk_serial_write(buf, len) != len)
		return fail("data not queued");
	if (!host("xon %u", len) || !control(UDI_X_SERIAL_CTRL_DRAIN, MS, UDI_OK) || !sent())
		return 0;
	mk_pass("uftdi: XON lets %u bytes go", len);

	/* nobody reads here until XOFF has reached the host */
	if (!host("fill %lu", fill) || !receive(buf, fill))
		return 0;
	for (i = 0; i < fill; i++)
		if (buf[i] != (mk_pattern(FILL, i) | 0x80))
			return mk_fail("uftdi: byte %u of the filling is %02x", i, buf[i]);
	return host("resumed") && mk_pass("uftdi: XOFF and XON sent for a slow reader");
}

/* The client wants single requests back. Flow control is still XON/XOFF. */
static int
aborts(void)
{
	const unsigned len = 100;	/* two requests */
	const struct mk_serial_tx *tx = mk_serial_tx();
	unsigned aborted = tx->aborted;
	enum mk_serial_status status;
	mk_u64 end = mk_ticks + MS;
	mk_u8 c;

	if (!host("xoff") || !receive(&c, 1))
		return 0;
	high_bytes(buf, LATE, len);
	if (mk_serial_write(buf, len) != len || mk_serial_write("back", 4) != 4 ||
	    mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0) != 0 ||
	    mk_serial_ctrl(1, UDI_X_SERIAL_CTRL_BREAK, 100) != 0)
		return fail("requests not queued");
	mk_udi_run(50);
	if (tx->waiting != 3 || mk_serial_abort_write() != 0)
		return fail("no request to abort");
	while (tx->waiting == 3 && mk_ticks < end)
		mk_udi_run(1);
	if (tx->waiting != 2 || tx->aborted != aborted + 1)
		return fail("the aborted request did not come back");
	if (mk_serial_abort(1) != 0 || !answer(1, UDI_STAT_ABORTED))
		return fail("abort of a queued BREAK");
	if (mk_serial_ctrl_done(0, &status) || mk_serial_abort(0) != 0 ||
	    !answer(0, UDI_STAT_ABORTED) || tx->waiting != 2)
		return fail("abort of a DRAIN");
	if (!host("xon %u", len) || !control(UDI_X_SERIAL_CTRL_DRAIN, MS, UDI_OK) || !sent() ||
	    tx->aborted != aborted + 1)
		return fail("the other requests");
	/* the host sees this break only: the other one never reached the device */
	end = mk_ticks + 9000;
	if (mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, 10000) != 0 || !host("breaking") ||
	    mk_serial_abort(0) != 0 || !answer(0, UDI_STAT_ABORTED) || mk_ticks >= end ||
	    !host("broken 0"))
		return fail("abort of a running BREAK");
	return mk_pass("uftdi: a transmit request, a DRAIN and two BREAKs aborted");
}

/* Nobody reads: the driver stops, and the device keeps the rest. */
static int
slow_reader(void)
{
	struct mk_serial_counters c[3];
	unsigned long full;
	mk_u32 start;
	long n;

	if (!control(UDI_X_SERIAL_CTRL_SET_LINE, 0, UDI_OK) || !counters(&c[0]) ||
	    !host("burst %lu", BULK) || !arrived(c[0].rx, CLIENT_MIN + DRIVER_HIGH))
		return 0;
	if (!held())
		return fail("the client is not full");
	mk_udi_run(200);
	if (!counters(&c[1]))
		return 0;
	mk_udi_run(200);
	if (!counters(&c[2]))
		return 0;
	full = c[2].rx - c[0].rx;
	if (c[1].rx != c[2].rx || full > CLIENT + DRIVER || c[2].sw_overruns)
		return mk_fail("uftdi: %lu bytes for a slow reader, %lu lost", full,
			       c[2].sw_overruns);
	if (!move(0, BULK))
		return 0;
	mk_pass("uftdi: %lu bytes intact for a slow reader, the first %lu buffered", BULK, full);

	/* FLUSH drops what the driver has, not what the client has */
	if (!counters(&c[0]) || !host("burst %lu", CLIENT + 2000) ||
	    !arrived(c[0].rx, CLIENT + 2000) ||
	    !control(UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_RX, UDI_OK))
		return 0;
	start = pos[RX];
	do {
		n = get(1024);
		mk_udi_run(1);
	} while (n > 0);
	if (n < 0 || !nothing(200))
		return 0;
	full = CLIENT + 2000 - (pos[RX] - start);
	if (pos[RX] - start < CLIENT_MIN || full < 2000)
		return fail("FLUSH dropped the wrong bytes");
	pos[RX] += (mk_u32)full;
	return transfer(0, 100) && mk_pass("uftdi: FLUSH drops %lu received bytes", full);
}

static int
duplex(void)
{
	struct mk_serial_counters c[2];

	if (!counters(&c[0]) || !transfer(BULK, BULK) || !counters(&c[1]))
		return 0;
	if (c[1].rx - c[0].rx != BULK || c[1].tx - c[0].tx != BULK || c[1].errors != c[0].errors)
		return mk_fail("uftdi: counted %lu bytes out, %lu in, %lu errors",
			       c[1].tx - c[0].tx, c[1].rx - c[0].rx, c[1].errors - c[0].errors);
	return mk_pass("uftdi: %lu bytes each way at the same time", BULK);
}

/* The client leaves while the driver sends, then comes back. */
static int
rebind(void)
{
	const struct mk_serial_tx *tx = mk_serial_tx();
	unsigned long bytes = tx->bytes;
	unsigned n = tx->terminated;
	mk_u32 start = pos[TX];

	(void)put(1024);
	(void)put(1024);
	if (mk_serial_unbind() != 0 || !mk_wait(not_ready, MS) || !mk_wait(sent, MS))
		return fail("the client's unbind");
	mk_udi_run(20);
	n = tx->terminated - n;
	bytes = tx->bytes - bytes;
	if (n == 0 || tx->failed || bytes >= pos[TX] - start)
		return fail("unbind answered the wrong requests");
	pos[TX] = start + (mk_u32)bytes;
	if (!host("closed %lu", bytes))
		return 0;
	if (mk_serial_bind() != 0 || !mk_wait(ready, MS))
		return fail("the second bind");
	return host("opened") && nothing(100) && transfer(1000, 1000) &&
	       mk_pass("uftdi: client unbound with %u requests waiting, bound again", n);
}

static int
unplug(void)
{
	const struct mk_serial_tx *tx = mk_serial_tx();
	unsigned long bytes = tx->bytes;
	unsigned n = tx->failed + tx->terminated;
	mk_u32 rx = pos[RX];
	mk_u64 end;

	if (!host("unplug 20000"))
		return 0;
	/* one pass at a time, so that there is always something to send */
	for (end = mk_ticks + MS; !(mk_serial_rx_flags() & UDI_X_SERIAL_RX_GONE); mk_udi_poll()) {
		while (put(1024) > 0)
			;
		if (get(1024) < 0)
			return 0;
		if (mk_ticks >= end)
			return fail("no news of the unplugging");
	}
	if (!mk_wait(gone, MS))
		return fail("the drivers are still bound");
	while (get(1024) > 0)
		;
	n = tx->failed + tx->terminated - n;
	if (pos[RX] == rx || n == 0)
		return fail("the unplugging was not during a transfer");
	return host("lost %lu", tx->bytes - bytes) &&
	       mk_pass("uftdi: unplugged after %lu bytes out and %u in, %u requests failed",
		       tx->bytes - bytes, pos[RX] - rx, n);
}

/* ---- usb-braille --------------------------------------------------------- */

/* A Baum packet: ESC, then code and data with every ESC doubled. */
static unsigned long
packet(mk_u8 *to, mk_u8 code, const mk_u8 *data, unsigned len)
{
	unsigned long n = 0;
	unsigned i;

	to[n++] = 0x1B;
	to[n++] = code;
	for (i = 0; i < len; i++) {
		to[n++] = data[i];
		if (data[i] == 0x1B)
			to[n++] = 0x1B;
	}
	return n;
}

static int
request(mk_u8 code, const mk_u8 *data, unsigned len)
{
	unsigned long n = packet(buf, code, data, len);

	return mk_serial_write(buf, n) == n || fail("Baum request not queued");
}

static int
expect(mk_u8 code, const char *data, unsigned len)
{
	unsigned long n = packet(buf, code, (const mk_u8 *)data, len);

	if (!receive(buf + n, n))
		return 0;
	return memcmp(buf, buf + n, n) == 0 || mk_fail("uftdi: wrong Baum packet for %02x", code);
}

static int
braille(void)
{
	static const struct mk_serial_line line = {
		19200, 8, UDI_X_SERIAL_PARITY_NONE, UDI_X_SERIAL_STOP_1, 0, 0, 0
	};
	mk_u8 cells[CELLS];
	unsigned i;

	if (!host("braille") || !mk_wait(ready, MS))
		return fail("usb-braille is not bound");
	if (mk_bound("udi_uftdi") != 1 || !host("opened") || !set_line(&line, UDI_OK) ||
	    !host("line 19200 19200 8 N 1 0"))
		return fail("usb-braille");
	mk_pass("uftdi: usb-braille plugged in and bound");

	for (i = 0; i < CELLS; i++)
		cells[i] = mk_pattern(DOTS, i);
	cells[0] = cells[26] = cells[CELLS - 1] = 0x1B;
	if (!host("display %u", CELLS) || !request(0x84, 0, 0) ||
	    !expect(0x84, "Baum Vario40    ", 16) || !request(0x8A, 0, 0) ||
	    !expect(0x8A, "00000027", 8) || !request(0x01, cells, CELLS) ||
	    !expect(0x27, "\x1b", 1) || !expect(0x27, "\0", 1) || !expect(0x24, "\2", 1) ||
	    !expect(0x24, "\0", 1))
		return 0;
	return mk_pass("uftdi: Baum protocol: identity, %u cells and keys", CELLS);
}

/* The driver itself is unbound while XOFF holds its queue and it waits for
 * data and for a DRAIN. */
static int
unbind(void)
{
	static const struct mk_serial_line line = {
		19200, 8, UDI_X_SERIAL_PARITY_NONE, UDI_X_SERIAL_STOP_1,
		UDI_X_SERIAL_FLOW_XON_XOFF, 0, 0
	};
	const struct mk_serial_tx *tx = mk_serial_tx();
	unsigned long bytes = tx->bytes;
	unsigned n = tx->terminated;
	mk_u8 c;

	if (!set_line(&line, UDI_OK) || !host("xoff") || !receive(&c, 1))
		return 0;
	high_bytes(buf, HELD, 32 * 64);
	if (mk_serial_write(buf, 32 * 64) != 32 * 64 ||
	    mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0) != 0)
		return fail("data not queued");
	mk_udi_run(50);
	if (!mk_unbind("udi_uftdi", MS) || !gone())
		return fail("the driver's unbind did not finish");
	if (!answer(0, UDI_STAT_TERMINATED))
		return 0;
	n = tx->terminated - n;
	if (n != 32 || tx->bytes != bytes)
		return fail("the driver's unbind answered the wrong requests");
	return host("unbound") &&
	       mk_pass("uftdi: driver unbound with %u requests and a DRAIN waiting", n);
}

static void
test(void)
{
	unsigned long heap[2];
	int i;

	for (i = 0; (hc = mk_pci_dev(i)) != 0; i++)
		if (hc->cls == 0x0c && hc->sub == 3)
			break;
	if (!hc || hc->irq >= 16) {
		mk_fail("uftdi: no USB controller with an interrupt line");
		return;
	}
	mk_udi_run(500);
	heap[0] = mk_udi_heap_used();
	if (!host("plug"))
		return;
	if (!mk_wait(ready, MS)) {
		fail("usb-serial is not bound");
		return;
	}
	mk_udi_report();
	if (!describe() || !round_trips() || !settings() || !modem() || !breaks() ||
	    !xon_xoff() || !aborts() || !slow_reader() || !duplex() || !rebind() || !unplug() ||
	    !braille() || !unbind())
		return;
	for (i = 0; i < 40 && (heap[1] = mk_udi_heap_used()) != heap[0]; i++)
		mk_udi_run(500);
	if (heap[1] != heap[0]) {
		mk_fail("uftdi: %lu bytes of memory in use before, %lu after", heap[0], heap[1]);
		return;
	}
	mk_pass("uftdi: no memory is left behind");
	(void)host("bye");
}

MK_GROUP = { .name = "uftdi", .test = test };
