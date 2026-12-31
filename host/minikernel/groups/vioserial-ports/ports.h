/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef PORTS_H
#define PORTS_H

/* A udi_x_serial client for several ports, by their address_locator. The
 * kernel and every region share one thread, so the test reads ports[]. */

#define N_PORTS		8
#define PORT_RING	8192U		/* received bytes not read yet */
#define PORT_CHANGES	8

struct port {
	int	here;			/* a region has it, until its cleanup */
	int	bound;			/* the client is bound to the driver */
	int	refused;		/* bind requests answered with an error */
	unsigned plugged;		/* regions so far */

	char	identifier[64], name[64];	/* from the enumeration */
	unsigned kind, caps, max_req;	/* from bind_ack */
	unsigned long max_baud;

	/* transmit requests, since the region came */
	unsigned waiting, ok, aborted, terminated, dead, other;
	unsigned long sent;		/* the driver's counts of bytes */

	/* receive */
	unsigned flags;			/* every flag so far */
	unsigned gone;			/* RX_GONE indications */
	unsigned long got;		/* bytes that arrived, and of them */
	unsigned long read;		/* those that port_read took */
	unsigned held;			/* blocks that found the ring full */
	unsigned changes;		/* RX_MODEM indications */
	struct {
		unsigned long at;	/* got then */
		unsigned modem, delta;
	} change[PORT_CHANGES];		/* change % PORT_CHANGES */
	unsigned char ring[PORT_RING];

	/* the last answer to port_info */
	unsigned asked, answered, info_status;
	unsigned long rx_bytes, tx_bytes, dcd;
};
extern struct port ports[N_PORTS];

/* Queue up to len bytes. Returns how many were taken. */
unsigned long port_write(int port, const void *data, unsigned long len);
/* Take up to len received bytes. */
unsigned long port_read(int port, void *data, unsigned long len);

/* One UDI_X_SERIAL_CTRL_* request, two at a time (slot 0 and 1). SET_MODEM
 * sets DTR and RTS from arg. 0 if sent. done: 1 once answered. */
int	port_ctrl(int port, int slot, unsigned op, unsigned long arg);
int	port_ctrl_done(int port, int slot, unsigned *status, unsigned *modem);

/* Ask for the driver's counters. 0 if sent. */
int	port_info(int port);

/* Unbind the client from its port, and bind it again. 0 if started. */
int	port_unbind(int port);
int	port_bind(int port);

#endif
