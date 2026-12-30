/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef PORTS_H
#define PORTS_H

/* Test client for several serial ports at once. mapper/mk_serial.h serves a
 * single one and has more functions. A unit stays valid after its port has
 * gone, so that the test can still look at the totals. */

#define PORTS_MAX	8

struct port_info {			/* from the driver's bind_ack */
	unsigned kind, type, fifo, max_req, max_xfer;
	unsigned long max_baud;
};

struct port_totals {			/* the client's own, since boot */
	unsigned long tx_bytes;		/* the driver's counts of bytes sent */
	unsigned waiting;		/* transmit requests not answered yet */
	unsigned ok, terminated, failed;
	unsigned rx_flags;		/* every flag seen */
};

struct port_counters {			/* the driver's, since its bind */
	unsigned long rx, tx, errors, breaks;
};

struct port_ctrl {			/* a UDI_X_SERIAL_CTRL_* request */
	unsigned op;
	unsigned long arg;		/* SET_MODEM: DTR and RTS */
	unsigned long baud;		/* the rest is for SET_LINE */
	unsigned data_bits, parity, stop_bits, flow;
};

/* The unit for the port that the driver calls <port> (its address_locator) on
 * the PCI function <bdf>, or -1. */
int	ports_find(int bdf, unsigned port);
int	ports_bound(int unit);
const struct port_info *ports_info(int unit);
const struct port_totals *ports_totals(int unit);

/* Queue up to len bytes, or take up to len received ones. The count. */
unsigned long ports_write(int unit, const void *p, unsigned long len);
unsigned long ports_read(int unit, void *p, unsigned long len);

/* One request at a time per unit: 0 if queued. done: 1 once it was answered,
 * with the udi_status_t and the modem lines from the answer. */
int	ports_ctrl(int unit, const struct port_ctrl *req);
int	ports_ctrl_done(int unit, unsigned *status, unsigned *modem);
int	ports_get_counters(int unit);
int	ports_counters_done(int unit, struct port_counters *c);

/* Unbind the client from the port, and bind it again: 0 if queued. */
int	ports_unbind(int unit);
int	ports_bind(int unit);

/* Suspend (or resume) the driver instance behind the port: 0 if asked. */
int	ports_power(int unit, int suspend);
int	ports_power_done(void);		/* 1 once the driver has answered */

#endif
