/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The program of a PD with a serial driver. It starts the UDI environment and moves
 * bytes between the shared memory (port.h) and the driver. The UDI client for that
 * is the minikernel's, ../../minikernel/mapper/serialmap_mk.c.
 */
#define UDI_VERSION 0x101
#define UDI_X_SERIAL_VERSION 0x091
#include <udi_env.h>
#include <udi_x_serial.h>
#include "pd.h"
#include "osdep.h"
#include "mk_serial.h"
#include "port.h"

#ifndef PORT_DRIVER
#error "PORT_DRIVER must be the driver's shortname"
#endif

/* Microkit's tool sets these from the system description. */
struct port *pd_port;
unsigned long pd_port_channel;

static port_u32 out_read, in_written;	/* our positions in the rings */
static port_u32 asked;			/* commands that we have seen */
static port_u32 op, argument;		/* the last one */
static int busy;			/* it is not answered */
static port_u32 outstanding;

static port_u32
least(port_u32 a, port_u32 b)
{
	return a < b ? a : b;
}

/* The client has written up to `end'. */
static int
move_out(port_u32 end)
{
	port_u32 n = end - out_read;
	port_u32 at = out_read % PORT_RING;

	if (n > PORT_RING)
		pd_panic("the client's position in the ring is wrong");
	n = (port_u32)mk_serial_write(pd_port->out.data + at, least(n, PORT_RING - at));
	out_read += n;
	port_set(&pd_port->out.read, out_read);
	return n != 0;
}

static int
move_in(void)
{
	port_u32 n = in_written - port_get(&pd_port->in.read);
	port_u32 at = in_written % PORT_RING;

	if (n > PORT_RING)
		pd_panic("the client's position in the ring is wrong");
	n = (port_u32)mk_serial_read(pd_port->in.data + at, least(PORT_RING - n, PORT_RING - at));
	in_written += n;
	port_set(&pd_port->in.written, in_written);
	return n != 0;
}

static void
answer(port_u32 result)
{
	struct port_state *s = &pd_port->state;
	const struct mk_serial_tx *tx = mk_serial_tx();

	s->result = result;
	s->bound = osdep_bound(PORT_DRIVER);
	s->sent = (port_u32)tx->bytes;
	s->waiting = tx->waiting;
	s->ok = tx->ok;
	s->aborted = tx->aborted;
	s->terminated = tx->terminated;
	s->failed = tx->failed;
	s->outstanding = outstanding;
	s->interrupts = osdep_interrupts();
	s->unclaimed = osdep_unclaimed();
	s->wakeups = pd_timer_wakeups();
	s->blocked = osdep_blocked();
	s->heap = (port_u32)osdep_heap_used();
	s->stack = (port_u32)pd_stack_used();
	port_set(&pd_port->ready, (port_u32)mk_serial_ready());
	busy = 0;
	port_set(&pd_port->answered, asked);
}

static void
unload(port_u32 bytes)
{
	unsigned long sent = mk_serial_tx()->bytes;
	port_u32 end = port_get(&pd_port->out.written) + bytes;

	if (move_out(end))
		while (mk_serial_tx()->bytes == sent)
			if (!osdep_poll())
				osdep_idle();
	outstanding = mk_serial_tx()->waiting;
	osdep_unload(PORT_DRIVER);
	/* What the driver did not get is lost, like what it had not sent. */
	out_read = end;
	port_set(&pd_port->out.written, end);
	port_set(&pd_port->out.read, end);
	answer(0);
}

/* The unbind has to wait for the end of the break, and so for the timer. */
static void
unload_in_break(port_u32 ms)
{
	enum mk_serial_status status;
	int begun = mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, ms) == 0;

	while (osdep_poll())
		;
	begun = begun && !mk_serial_ctrl_done(0, &status);	/* it is not over yet */
	osdep_unload(PORT_DRIVER);
	answer(!begun || !mk_serial_ctrl_done(0, &status) || status != MK_SERIAL_OK);
}

static int
command(void)
{
	enum mk_serial_status status;

	if (!busy) {
		if (port_get(&pd_port->asked) == asked)
			return 0;
		asked++;
		busy = 1;
		op = *(volatile port_u32 *)&pd_port->op;
		argument = *(volatile port_u32 *)&pd_port->argument;
		if (op == PORT_UNLOAD) {
			unload(argument);
		} else if (op == PORT_UNLOAD_IN_BREAK) {
			unload_in_break(argument);
		} else if (op == PORT_LOAD) {
			port_u32 result = osdep_load(PORT_DRIVER);

			answer(result);
		} else if (op == PORT_BREAK) {
			if (mk_serial_ctrl(0, UDI_X_SERIAL_CTRL_BREAK, argument) != 0)
				answer(1);
		}
		return 1;
	}
	if (op == PORT_BREAK) {
		if (!mk_serial_ctrl_done(0, &status))
			return 0;
		answer(status != MK_SERIAL_OK);
		return 1;
	}
	if (port_get(&pd_port->out.written) != out_read || mk_serial_tx()->waiting != 0)
		return 0;
	answer(0);
	return 1;
}

static int
serve(void)
{
	int did = move_out(port_get(&pd_port->out.written)) | move_in() | command();
	port_u32 ready = (port_u32)mk_serial_ready();

	if (pd_port->ready != ready) {
		port_set(&pd_port->ready, ready);
		did = 1;
	}
	if (did)
		pd_notify((unsigned)pd_port_channel);
	return did;
}

/* A wait like those in env/common, which only the timer's interrupt can end. It
 * begins in Microkit's init(), before which a PD gets no notification. */
static void
signal_event(void *event)
{
	_OSDEP_EVENT_SIGNAL((_OSDEP_EVENT_T *)event);
}

static void
wait_in_init(void)
{
	unsigned long start = pd_ms();
	int in_init = pd_in_init();
	_OSDEP_EVENT_T event;

	_OSDEP_EVENT_INIT(&event);
	(void)osdep_timer_start(signal_event, &event, 20);
	_OSDEP_EVENT_WAIT(&event);
	pd_say("uart: a wait that began %s ended %s after %lu ms\n",
	       in_init ? "in init()" : "later", pd_in_init() ? "in init()" : "in notified()",
	       pd_ms() - start);
}

void
pd_main(void)
{
	osdep_start();
	wait_in_init();
	for (;;)
		if (!(osdep_poll() | serve()))
			osdep_idle();
}
