/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The supervisor PD: the parent of a disk driver's PD. seL4 reports a fault of that PD
 * here, and we start it again (osdep/restart.c says how). It is also the test: it
 * orders each stop, at a place and a time from random numbers. A fault that it did not
 * order is a failure, and the PD stays stopped.
 *
 * We have the higher priority. So the fault gets here at once, and the PD does not
 * run while we work on it.
 */
#include <microkit.h>
#include "pd.h"
#include "restart.h"
#include "port.h"

#define STOPS		100U

/* Microkit's tool sets these from the system description. */
unsigned long *pd_saved;		/* the PD's variables. It can only read them */
unsigned long pd_saved_size, pd_saved_channel;
struct restart_life *pd_life;
const struct port *pd_port;		/* the serial port's rings, to count the echo */
unsigned long pd_disk_child;

#define REGISTERS	(sizeof (seL4_UserContext) / sizeof (seL4_Word))
static seL4_UserContext first;		/* what the PD began with */
static unsigned long entry, saved_there;	/* from RESTART_SAVED */

static unsigned stops;
static unsigned long since;		/* time of a fault, until the PD works again */
static unsigned echoed;			/* bytes at that time */

/* How often the PD passes each place while it binds the driver and then carries out
 * about twenty requests (measured). A stop comes at random within that. */
static const unsigned span[PD_PLACES] = {
	[PD_ANY] = 750,
	[PD_REGISTER_READ] = 41, [PD_REGISTER_WRITE] = 65, [PD_REGISTER_WRITTEN] = 65,
	[PD_ALLOC] = 325, [PD_FREE] = 82,
	[PD_INTERRUPT] = 22, [PD_INTERRUPT_DONE] = 22, [PD_IDLE] = 40,
	[PD_TAKING] = 20, [PD_TAKEN] = 20,
	[PD_ANSWERING] = 20, [PD_ANSWERED] = 20, [PD_SHOWN] = 20
};

/* xorshift32, by G. Marsaglia. build.sh sets SEED. */
static unsigned
random(void)
{
	static unsigned x = (unsigned)SEED;

	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	return x;
}

static void
order_next_stop(void)
{
	unsigned place;

	pd_life->left = STOPS - stops;
	if (stops == STOPS) {
		pd_life->count = 0;
		return;
	}
	/* PD_IDLE comes more often than the others: the device may be at work then. */
	place = (random() >> 8) % (PD_PLACES + 5);
	if (place >= PD_PLACES)
		place = PD_IDLE;
	pd_life->place = place;
	pd_life->count = 1 + (random() >> 8) % span[place];
}

/* seL4's own call, as Microkit's sets only the program counter. */
static void
start_again(void)
{
	seL4_UserContext registers = first;

#ifdef FAULT_STACK			/* go on with the stack of the fault */
	seL4_UserContext now;

	(void)seL4_TCB_ReadRegisters(BASE_TCB_CAP + pd_disk_child, 0, 0, REGISTERS, &now);
	registers.sp = now.sp;
#endif
	registers.pc = entry;
	registers.x0 = saved_there;
	if (seL4_TCB_WriteRegisters(BASE_TCB_CAP + pd_disk_child, 1, 0, REGISTERS, &registers) !=
	    seL4_NoError)
		pd_panic("the PD cannot be started again");
}

void
init(void)
{
	/* The PD has the lower priority, so it has not run yet. */
	if (seL4_TCB_ReadRegisters(BASE_TCB_CAP + pd_disk_child, 0, 0, REGISTERS, &first) !=
	    seL4_NoError || first.sp == 0)
		pd_panic("the registers of the PD cannot be read");
	order_next_stop();
	pd_say("supervisor: %u stops, seed %u\n", STOPS, (unsigned)SEED);
}

/* The PD's variables, before its first start changes them */
microkit_msginfo
protected(microkit_channel channel, microkit_msginfo info)
{
	unsigned long n = microkit_msginfo_get_count(info), at = microkit_mr_get(0), i;

	/* Nothing may change them later. */
	if (channel != pd_saved_channel || entry != 0 || n < 2)
		return microkit_msginfo_new(0, 0);
	if (microkit_msginfo_get_label(info) == RESTART_SAVED) {
		saved_there = microkit_mr_get(1);
		entry = at;
	} else {
		n--;
		if (n > RESTART_WORDS || at > pd_saved_size / sizeof *pd_saved - n) {
			/* The numbers come from the PD. They must stop it, and not us. */
			pd_say("FAIL: %lu words at %lu do not fit\n", n, at);
			microkit_pd_stop((microkit_child)pd_disk_child);
			return microkit_msginfo_new(0, 0);
		}
		for (i = 0; i < n; i++)
			pd_saved[at + i] = microkit_mr_get((seL4_Uint8)(1 + i));
	}
	return microkit_msginfo_new(0, 0);
}

seL4_Bool
fault(microkit_child child, microkit_msginfo info, microkit_msginfo *reply)
{
	unsigned long now = pd_counter(), kind = microkit_msginfo_get_label(info);
	unsigned long pc = microkit_mr_get(seL4_VMFault_IP);
	unsigned long address = microkit_mr_get(seL4_VMFault_Addr);
	unsigned long place = (address - RESTART_BAD) / 8;

	(void)reply;
	if (child != pd_disk_child || entry == 0 || pd_life->count == 0 ||
	    kind != seL4_Fault_VMFault || address < RESTART_BAD || place >= PD_PLACES) {
		pd_say("FAIL: a fault that nobody ordered: kind %lu at %lx, address %lx\n", kind, pc,
		       address);
		microkit_pd_stop(child);
		return seL4_False;
	}
	stops++;
	pd_say("supervisor: stop %u at place %lu, ordered: pass %u of place %u\n", stops, place,
	       pd_life->count, pd_life->place);
	if (since == 0) {
		since = now;
		echoed = port_get(&pd_port->out.written);
	}
	order_next_stop();
	start_again();
	return seL4_False;		/* no reply: the PD does not go on where it was */
}

/* The PD has done a request. It says so once after each start. */
void
notified(microkit_channel channel)
{
	unsigned long us;

	if (channel != pd_saved_channel || since == 0)
		return;
	us = (pd_counter() - since) * 1000000 / pd_counter_hz();
	pd_say("supervisor: %lu us from the fault until a request was done, %u bytes echoed\n", us,
	       port_get(&pd_port->out.written) - echoed);
	since = 0;
}
