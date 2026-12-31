/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The client PD of the serial port in the restart test. It sends back every byte that
 * comes. It has nothing to do with the disk, and must not notice when that stops.
 */
#include "pd.h"
#include "port.h"

/* Microkit's tool sets these from the system description. */
struct port *pd_port;
unsigned long pd_port_channel;

static port_u32 taken, written;

static int
echo(void)
{
	port_u32 n = port_get(&pd_port->in.written) - taken;
	port_u32 room = PORT_RING - (written - port_get(&pd_port->out.read)), i;

	if (n > room)
		n = room;
	for (i = 0; i < n; i++) {
#ifdef FAULT_ECHO			/* the host must miss one byte */
		if (taken + i == 1000)
			continue;
#endif
		pd_port->out.data[written++ % PORT_RING] = pd_port->in.data[(taken + i) % PORT_RING];
	}
	if (n == 0)
		return 0;
	taken += n;
	port_set(&pd_port->in.read, taken);
	port_set(&pd_port->out.written, written);
	pd_notify((unsigned)pd_port_channel);
	return 1;
}

void
pd_main(void)
{
	while (!port_get(&pd_port->ready))
		pd_wait(PD_FOREVER);
	pd_say("echo: ready\n");
	for (;;)
		if (!echo())
			pd_wait(PD_FOREVER);
}
