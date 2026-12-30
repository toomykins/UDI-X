/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The checks that the serial port groups have in common. The host's half is
 * port.py, at the other end of -chardev socket,path=wire. */
#ifndef PORT_TEST_H
#define PORT_TEST_H

struct port_test {
	const char *driver;		/* manifest shortname */
	int	line;			/* the port's interrupt */
	unsigned type;			/* UDI_X_SERIAL_TYPE_* */
	unsigned long bad_baud;		/* a rate that must be refused */
	int	blocking;		/* QEMU stops the guest when the wire is
					 * full, so the host must keep reading */
	/* Does the hardware hold these settings? parity is even or none. */
	int	(*line_is)(unsigned long baud, unsigned bits, int even);
	int	(*quiet)(void);		/* unbound: no interrupt enabled */
};

/* Seven passes, unless something fails. */
void	port_test(const struct port_test *p);

#endif
