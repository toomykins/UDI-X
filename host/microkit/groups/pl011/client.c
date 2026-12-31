/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The client PD of the pl011 test. It has the shared memory and no UART, timer or
 * UDI. test.py is at the other end of the wire and knows the same steps. The host
 * can say something only on the wire, so each round begins when it sends a byte.
 */
#include "pd.h"
#include "port.h"

#define ROUNDS		2
#define BREAK_MS	100U

/* Microkit's tool sets these from the system description. */
struct port *pd_port;
unsigned long pd_port_channel;

static port_u32 written, taken, asked;

/* The bytes of mk_pattern() in ../../../minikernel/kernel/group.c. */
static port_u8
pattern(port_u32 seed, port_u32 i)
{
	i = (i + seed * 0x9E3779B9U) * 2654435761U;
	i ^= i >> 15;
	return (port_u8)(i * 2246822507U >> 24);
}

/* The last lines: the host waits for them, and stops the machine. */
#define fail(...)	do { pd_say("FAIL: " __VA_ARGS__); pd_say("\n"); return 0; } while (0)

static void
put(port_u32 seed, port_u32 from, port_u32 n)
{
	port_u32 i;
	port_u8 byte;

	for (i = 0; i < n; i++) {
		while (written - port_get(&pd_port->out.read) == PORT_RING) {
			pd_notify((unsigned)pd_port_channel);
			pd_wait(PD_FOREVER);
		}
		byte = pattern(seed, from + i);
#ifdef FAULT_OUT			/* one wrong bit on the way out */
		if (from + i == 1000)
			byte ^= 4;
#endif
		pd_port->out.data[written % PORT_RING] = byte;
		port_set(&pd_port->out.written, ++written);
	}
	pd_notify((unsigned)pd_port_channel);
}

static port_u8
next_byte(void)
{
	port_u8 byte;

	while (port_get(&pd_port->in.written) == taken)
		pd_wait(PD_FOREVER);
	byte = pd_port->in.data[taken % PORT_RING];
	port_set(&pd_port->in.read, ++taken);
	/* The other PD may wait for room. */
	if (taken % (PORT_RING / 4) == 0)
		pd_notify((unsigned)pd_port_channel);
	return byte;
}

static struct port_state
ask(enum port_op op, port_u32 argument)
{
	pd_port->op = op;
	pd_port->argument = argument;
	port_set(&pd_port->asked, ++asked);
	pd_notify((unsigned)pd_port_channel);
	while (port_get(&pd_port->answered) != asked)
		pd_wait(PD_FOREVER);
	return pd_port->state;
}

static int
transfers(unsigned round)
{
	/* About the FIFO (16) and the largest request (64), and more */
	static const port_u32 size[] = { 1, 15, 16, 17, 64, 1000, 2048 };
	struct port_state before = ask(PORT_SYNC, 0), after;
	port_u32 from = 0, i;
	unsigned k;

	for (k = 0; k < sizeof size / sizeof size[0]; k++) {
		put(2 * round, from, size[k]);
		after = ask(PORT_SYNC, 0);
		if (after.waiting != 0 || after.failed != 0)
			fail("%u requests wait and %u failed", after.waiting, after.failed);
		for (i = from; i < from + size[k]; i++)
			if (next_byte() != pattern(2 * round + 1, i))
				fail("byte %u from the wire is wrong", i);
		from += size[k];
	}
	after = ask(PORT_SYNC, 0);
	if (after.sent - before.sent != from)
		fail("the driver counted %u bytes, not %u", after.sent - before.sent, from);
	pd_say("client: %u bytes each way, those from the wire are right\n", from);
	/* The driver also looks every 20 ms, but takes 64 bytes at most each time. */
	if (after.interrupts - before.interrupts < 2 * from / 80)
		fail("only %u interrupts for them", after.interrupts - before.interrupts);
	pd_say("client: %u interrupts for them\n", after.interrupts - before.interrupts);
	return 1;
}

static int
send_break(void)
{
	struct port_state s;
	unsigned long start = pd_ms(), ms;

	s = ask(PORT_BREAK, BREAK_MS);
	ms = pd_ms() - start;
	if (s.result != 0 || ms < BREAK_MS)
		fail("the break of %u ms: result %u after %lu ms", BREAK_MS, s.result, ms);
	pd_say("client: a break of %u ms took %lu ms\n", BREAK_MS, ms);
	return 1;
}

static int
unload(unsigned round, port_u32 *heap)
{
	struct port_state before = ask(PORT_SYNC, 0), s;
	port_u32 returned, i;
#ifdef FAULT_IDLE			/* nothing to send at the unbind */
	const port_u32 queued = 0;
#else
	const port_u32 queued = PORT_RING;
#endif

	/* The ring is empty. The bytes go with the command: the other PD must not
	 * have sent them all when it comes. */
	for (i = 0; i < queued; i++)
		pd_port->out.data[(written + i) % PORT_RING] = pattern(2 * round, i);
	s = ask(PORT_UNLOAD, queued);
	written += queued;
	returned = s.terminated + s.aborted - before.terminated - before.aborted;
	if (s.bound != 0 || port_get(&pd_port->ready))
		fail("the driver is still bound");
	if (s.outstanding < 2)
		fail("only %u requests were outstanding at the unbind", s.outstanding);
	if (s.waiting != 0 || s.failed != 0 || returned == 0 || returned > s.outstanding)
		fail("%u requests outstanding at the unbind, %u returned, %u left",
		     s.outstanding, returned, s.waiting);
	pd_say("client: unbound with %u requests outstanding, %u terminated, %u aborted, "
	       "none left\n", s.outstanding, s.terminated - before.terminated,
	       s.aborted - before.aborted);
	pd_say("client: %u bytes sent before the unbind\n", s.sent - before.sent);
	if (*heap != 0 && s.heap != *heap)
		fail("%u bytes of memory in use, %u after the first unbind", s.heap, *heap);
	*heap = s.heap;
	pd_say("client: in use: %u bytes of heap, at most %u of the driver's stack\n",
	       s.heap, s.stack);
	return 1;
}

/* Here a wait inside env/common has to give the CPU back until the break is over. */
static int
unload_in_break(port_u32 heap)
{
	struct port_state before = ask(PORT_SYNC, 0), s;
	unsigned long start = pd_ms(), ms;

	s = ask(PORT_UNLOAD_IN_BREAK, BREAK_MS);
	ms = pd_ms() - start;
	if (s.result != 0 || s.bound != 0 || ms < BREAK_MS || s.blocked == before.blocked)
		fail("the unbind in a break: result %u, bound to %u, %lu ms, %u waits", s.result,
		     s.bound, ms, s.blocked - before.blocked);
	pd_say("client: unbound during a break after %lu ms and %u waits of the environment\n",
	       ms, s.blocked - before.blocked);
	if (s.heap != heap)
		fail("%u bytes of memory in use, %u after the first unbind", s.heap, heap);
	return 1;
}

static int
bound(void)
{
	while (!port_get(&pd_port->ready))
		pd_wait(PD_FOREVER);
	return 1;
}

static int
rounds(void)
{
	port_u32 heap = 0;
	unsigned round;

	for (round = 1; round <= ROUNDS; round++) {
		if (round > 1 && ask(PORT_LOAD, 0).result != 0)
			fail("the driver does not bind again");
		(void)bound();
		pd_say("client: ready for round %u\n", round);
		while (next_byte() != 'G')
			;
		if (!transfers(round) || !send_break() || !unload(round, &heap))
			return 0;
	}
	if (ask(PORT_LOAD, 0).result != 0)
		fail("the driver does not bind for the third time");
	return bound() && unload_in_break(heap);
}

/* An interrupt that seL4 had taken before the last unbind reaches the driver's PD
 * after its answer. That PD has the higher priority, so by now it has seen it. */
static void
totals(void)
{
	struct port_state s = ask(PORT_SYNC, 0);

	pd_say("client: %u interrupts in all, %u that no driver claimed\n", s.interrupts,
	       s.unclaimed);
	pd_say("client: %u wake-ups by the timer, %u waits of the environment\n", s.wakeups,
	       s.blocked);
	pd_say("client: done, %lu bytes of its own stack used\n", pd_stack_used());
}

void
pd_main(void)
{
	if (rounds())
		totals();
	for (;;)
		pd_wait(PD_FOREVER);
}
