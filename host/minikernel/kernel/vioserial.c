/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* virtio console boot. host/minikernel/run_serial.py holds the other end of
 * the port. Each direction carries one continuous stream whose byte i is
 * payload(direction, i), so a missing, repeated or changed byte shows at once.
 * "VIOSERIAL <step>" lines tell the host what to do next. Transfer sizes and
 * steps must stay the same in both files. */
#include "mk.h"
#include "mk_udi.h"
#include "mk_serial.h"
#define UDI_VERSION 0x101
#define UDI_X_SERIAL_VERSION 0x091
#include <udi.h>
#include <udi_x_serial.h>

#define TIMEOUT	5000	/* ms, per step */
#define BULK	65536UL
#define WINDOW	4096UL	/* sent ahead of the host's answer */
#define WAITING	3000UL	/* bytes sent while no client is bound */
#define ROUNDS	3

enum { TX, RX };

static const unsigned long sizes[] = {
	1, 2, 63, 64, 65, 255, 256, 257, 511, 512, 513, 1024, 4095, 4096, 4097, 10000
};
#define NSIZES	(sizeof sizes / sizeof sizes[0])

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
	mk_printf("FAIL: vioserial %s (tx byte %u, rx byte %u)\n", what, pos[TX], pos[RX]);
	return 0;
}

#define PASS(...) (mk_printf("PASS: vioserial " __VA_ARGS__), passes++)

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
			mk_printf("FAIL: vioserial rx byte %u is %02x, expected %02x\n",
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

/* ANSWER: wait for the answer to a request sent before. */
#define ANSWER	0x100

static int
control(unsigned slot, unsigned op, unsigned long arg, enum mk_serial_status want)
{
	mk_u64 until = mk_ticks + TIMEOUT;
	enum mk_serial_status status;

	if (op != ANSWER && mk_serial_ctrl(slot, op, arg) != 0)
		return fail("control request not queued");
	while (!mk_serial_ctrl_done(slot, &status)) {
		if (mk_ticks >= until)
			return fail("control request timeout");
		mk_udi_run(1);
	}
	if (status == want)
		return 1;
	mk_printf("FAIL: vioserial control %u: result %d, expected %d\n", op, status, want);
	return 0;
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

static int
describe(void)
{
	static const unsigned ops[] = {
		UDI_X_SERIAL_CTRL_SET_LINE, UDI_X_SERIAL_CTRL_SET_MODEM,
		UDI_X_SERIAL_CTRL_GET_MODEM, UDI_X_SERIAL_CTRL_BREAK,
		UDI_X_SERIAL_CTRL_SET_RS485, UDI_X_SERIAL_CTRL_SEND_XCHAR,
		UDI_X_SERIAL_CTRL_SET_WAKE, 200
	};
	const struct mk_serial_info *info = mk_serial_info();
	unsigned i;

	if (info->kind != UDI_X_SERIAL_KIND_VIRTUAL || info->caps || info->min_baud ||
	    info->max_baud || info->max_req != 32 || info->max_xfer != 64)
		return fail("bind_ack description");
	PASS("describes a virtual port without a line\n");
	for (i = 0; i < sizeof ops / sizeof ops[0]; i++)
		if (!control(0, ops[i], 1, MK_SERIAL_UNSUPPORTED))
			return 0;
	if (!control(0, UDI_X_SERIAL_CTRL_DRAIN, 0, MK_SERIAL_OK) ||
	    !control(0, UDI_X_SERIAL_CTRL_FLUSH, 4, MK_SERIAL_OTHER))
		return 0;
	PASS("refuses line, modem and break requests\n");
	return 1;
}

/* Each size out, then another size in once the host has checked the first. */
static int
round_trip(unsigned round, unsigned irq)
{
	mk_u64 count = mk_irq_count((int)irq);
	mk_u32 first[2];
	unsigned k;

	first[TX] = pos[TX];
	first[RX] = pos[RX];
	for (k = 0; k < NSIZES; k++)
		if (!transfer(sizes[k], 0) || !transfer(0, sizes[NSIZES - 1 - k]))
			return 0;
	if (mk_irq_count((int)irq) == count)
		return fail("no interrupt during a round");
	PASS("round %u: %u transfers each way, tx bytes %u-%u, rx bytes %u-%u\n",
	     round, (unsigned)NSIZES, first[TX], pos[TX] - 1, first[RX], pos[RX] - 1);
	return 1;
}

/* The host sends BULK bytes and the guest leaves them alone for a while. */
static int
slow_reader(void)
{
	mk_u64 until = mk_ticks + TIMEOUT;

	mk_printf("VIOSERIAL HOLD\n");
	while (mk_serial_held() == 0) {
		if (mk_ticks >= until)
			return fail("receive buffer never filled");
		mk_udi_run(1);
	}
	mk_udi_run(300);
	if (!transfer(0, BULK))
		return 0;
	PASS("slow reader: %lu bytes received intact\n", BULK);
	return 1;
}

/* No completion reaches the driver while the interrupt line is masked:
 * requests pile up, then the client leaves. (QEMU's virtconsole never stalls:
 * it drops what its backend does not take.) */
static int
stalled_device(int irq)
{
	const struct mk_serial_tx *tx = mk_serial_tx();
	unsigned max = mk_serial_info()->max_req, aborted, terminated;
	unsigned long bytes = tx->bytes;
	mk_u32 start = pos[TX];
	mk_u64 idle = mk_ticks;

	mk_irq_release(irq);
	while (tx->waiting < max || mk_ticks - idle < 100) {
		if (put(1024))
			idle = mk_ticks;
		if (pos[TX] - start > max * mk_serial_info()->max_xfer ||
		    mk_ticks - idle > TIMEOUT)
			return fail("transmitter did not stall");
		mk_udi_run(1);
	}
	if (!control(0, UDI_X_SERIAL_CTRL_DRAIN, 100, MK_SERIAL_TIMEOUT))
		return 0;
	if (mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_DRAIN, 0) != 0 ||
	    !control(1, UDI_X_SERIAL_CTRL_FLUSH, UDI_X_SERIAL_FLUSH_TX, MK_SERIAL_OK) ||
	    !control(0, ANSWER, 0, MK_SERIAL_ABORTED))
		return fail("flush");
	aborted = tx->aborted;
	if (aborted == 0 || tx->waiting != max - aborted)
		return fail("flush answered the wrong requests");
	PASS("stalled device: DRAIN timed out, FLUSH aborted %u of %u requests\n", aborted, max);

	if (mk_serial_unbind() != 0 || !wait_ready(0))
		return fail("unbind");
	/* ready drops before the driver has answered everything */
	for (idle = mk_ticks; tx->waiting; mk_udi_run(1))
		if (mk_ticks - idle > TIMEOUT)
			return fail("unbind not finished");
	/* The driver keeps what the host sends now for the next client. */
	mk_irq_claim(irq, 1);
	mk_printf("VIOSERIAL UNBOUND\n");
	mk_udi_run(300);
	if (mk_serial_read(seen, 1))
		return fail("received data while unbound");
	if (mk_serial_bind() != 0)
		return fail("bind");
	terminated = tx->terminated;
	if (tx->waiting || terminated != max - aborted || tx->failed)
		return fail("unbind answered the wrong requests");
	/* Aborted requests were the last ones and sent nothing. */
	pos[TX] = start + (mk_u32)(tx->bytes - bytes);
	if (!wait_ready(1))
		return 0;
	mk_printf("VIOSERIAL RESUME %u\n", pos[TX] - start);
	if (!transfer(0, WAITING))
		return 0;
	if (!control(0, UDI_X_SERIAL_CTRL_DRAIN, 5000, MK_SERIAL_OK))
		return 0;
	PASS("unbind with %u requests in the device, bound again\n", terminated);
	return 1;
}

static int
check_counters(mk_u32 tx_start, mk_u32 rx_start)
{
	mk_u64 until = mk_ticks + TIMEOUT;
	struct mk_serial_counters c;

	if (mk_serial_get_counters() != 0)
		return fail("counters not queued");
	while (!mk_serial_counters_done(&c)) {
		if (mk_ticks >= until)
			return fail("counters timeout");
		mk_udi_run(1);
	}
	if (c.tx != pos[TX] - tx_start || c.rx != pos[RX] - rx_start || c.errors) {
		mk_printf("mk: counters tx %lu rx %lu errors %lu\n", c.tx, c.rx, c.errors);
		return fail("counters");
	}
	PASS("counters: %lu bytes sent, %lu received, no errors\n", c.tx, c.rx);
	return 1;
}

static int
run(unsigned irq)
{
	mk_u32 tx_start, rx_start;
	unsigned i;
	mk_u64 until;

	if (irq >= 16)
		return fail("no interrupt line");
	if (!wait_ready(1))
		return 0;
	mk_udi_report();
	if (!describe())
		return 0;
	mk_printf("VIOSERIAL START\n");
	for (i = 0; i < ROUNDS; i++)
		if (!round_trip(i, irq))
			return 0;
	for (i = 0; i < 256; i++)
		if (!seen[i])
			return fail("a byte value was never received");
	if (!slow_reader())
		return 0;
	mk_printf("VIOSERIAL DUPLEX\n");
	for (i = 0; i < BULK / WINDOW; i++)
		if (!transfer(WINDOW, WINDOW))
			return 0;
	PASS("full duplex: %lu bytes each way\n", BULK);
	rx_start = pos[RX];
	if (!stalled_device((int)irq))
		return 0;
	tx_start = pos[TX];
	if (!round_trip(ROUNDS, irq) || !check_counters(tx_start, rx_start))
		return 0;
	mk_udi_run(100);
	if (mk_serial_read(seen, 1) || mk_serial_rx_flags())
		return fail("unexpected data or receive flags");
	PASS("IRQ %u delivered %lu interrupts\n", irq, mk_irq_count((int)irq));
	if (mk_serial_remove() != 0)
		return fail("driver unbind not started");
	for (until = mk_ticks + TIMEOUT; !mk_serial_removed(); mk_udi_run(1))
		if (mk_ticks >= until)
			return fail("driver unbind timeout");
	PASS("driver unbound from the device\n");
	return 1;
}

int
mk_vioserial_tests(unsigned irq)
{
	int failed = !run(irq);

	mk_printf("MK VIOSERIAL RESULT: %d passed, %d failed\n", passes, failed);
	return failed;
}
