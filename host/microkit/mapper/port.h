/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * A serial port that another protection domain (PD) offers: shared memory with two
 * rings of bytes and one command at a time, and a channel. Whoever changes
 * something notifies the other. This is the test's own protocol and no interface
 * of UDI, Microkit or sDDF.
 *
 * Both PDs can write all of it. So the driver's PD keeps its own positions to
 * itself, reads a command once, and stops if the client's positions are wrong.
 */
#ifndef PORT_H
#define PORT_H

typedef unsigned char port_u8;
typedef unsigned int port_u32;

#define PORT_RING	4096U

struct port_ring {
	port_u32 written, read;		/* bytes since the start, modulo 2^32 */
	port_u8 data[PORT_RING];
};

/* The commands. Each is answered with a new struct port_state. */
enum port_op {
	PORT_SYNC,			/* once every byte written is out */
	PORT_BREAK,			/* a break of `argument' ms */
	PORT_UNLOAD,			/* send `argument' bytes that are in the ring
					 * after `written', and unbind the driver
					 * when the first of them are out */
	PORT_UNLOAD_IN_BREAK,		/* unbind it during a break of `argument' ms */
	PORT_LOAD			/* bind it again */
};

struct port_state {
	port_u32 result;		/* of the command, 0: good */
	port_u32 bound;			/* devices that the driver is bound to */
	port_u32 sent;			/* bytes, as the driver counts them */
	port_u32 waiting, ok, aborted, terminated, failed;	/* write requests */
	port_u32 outstanding;		/* those waiting when PORT_UNLOAD began */
	port_u32 interrupts, unclaimed;
	port_u32 wakeups;		/* by the timer */
	port_u32 blocked;		/* waits of the environment that left the CPU */
	port_u32 heap, stack;		/* bytes in use, the most bytes in use */
};

struct port {
	struct port_ring out, in;	/* to the wire, from the wire */
	port_u32 ready;			/* there is a driver */
	port_u32 asked, answered;	/* commands so far */
	port_u32 op, argument;		/* of the last one */
	struct port_state state;	/* with the last answer */
};

/* What one PD wrote before port_set() is there for the other after port_get(). */
static __inline__ port_u32
port_get(const port_u32 *p)
{
	return __atomic_load_n(p, __ATOMIC_ACQUIRE);
}

static __inline__ void
port_set(port_u32 *p, port_u32 v)
{
	__atomic_store_n(p, v, __ATOMIC_RELEASE);
}

#endif
