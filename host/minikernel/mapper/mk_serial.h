/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef MK_SERIAL_H
#define MK_SERIAL_H

/* Test client for one serial port, whichever driver provides it. */

struct mk_serial_info {			/* from the driver's bind_ack */
	unsigned kind, type, caps, fifo, max_req, max_xfer;
	unsigned long min_baud, max_baud;
};

struct mk_serial_tx {			/* totals since boot */
	unsigned long bytes;		/* the driver's counts of bytes sent */
	unsigned waiting;		/* requests not answered yet */
	unsigned ok, aborted, terminated, failed;
};

struct mk_serial_counters {		/* the driver's, since its bind */
	unsigned long rx, tx, errors;	/* errors: the sum of every kind */
	unsigned long sw_overruns, breaks;
};

struct mk_serial_line {			/* SET_LINE, in udi_x_serial's values */
	unsigned long baud;
	unsigned data_bits, parity, stop_bits, flow;
	unsigned xoff_limit, xon_limit;	/* 0: the driver's */
};

struct mk_serial_reply {		/* from the driver's ctrl_ack */
	unsigned status;		/* udi_status_t */
	unsigned long baud;
	unsigned modem;
};

enum mk_serial_status { MK_SERIAL_OK, MK_SERIAL_UNSUPPORTED, MK_SERIAL_TIMEOUT,
			MK_SERIAL_ABORTED, MK_SERIAL_OTHER };

/* 1 while a client is bound to the driver. */
int mk_serial_ready(void);
const struct mk_serial_info *mk_serial_info(void);

/* Queue up to len bytes. Returns how many were taken. */
unsigned long mk_serial_write(const void *p, unsigned long len);
const struct mk_serial_tx *mk_serial_tx(void);

/* Take up to len received bytes. While the client's buffer is full it keeps
 * the driver's receive control blocks: mk_serial_held() says how many. */
unsigned long mk_serial_read(void *p, unsigned long len);
unsigned mk_serial_held(void);
unsigned mk_serial_rx_flags(void);	/* every flag reported so far */

/* Send a UDI_X_SERIAL_CTRL_* request, two at most at a time (slot 0 or 1).
 * 0 if queued. SET_LINE asks for 9600 8N1, mk_serial_set_line() for any
 * settings. SET_MODEM sets DTR and RTS as in arg. done: 1 once it was
 * answered, and mk_serial_reply() then has the details. */
#define MK_SERIAL_CTRLS	2
int mk_serial_ctrl(unsigned slot, unsigned op, unsigned long arg);
int mk_serial_set_line(unsigned slot, const struct mk_serial_line *line);
int mk_serial_ctrl_done(unsigned slot, enum mk_serial_status *status);
const struct mk_serial_reply *mk_serial_reply(unsigned slot);

/* udi_channel_op_abort() on the request in a slot, or on the last one that
 * mk_serial_write() queued. 0 if it was not answered yet. */
int mk_serial_abort(unsigned slot);
int mk_serial_abort_write(void);

int mk_serial_get_counters(void);	/* 0 if queued */
int mk_serial_counters_done(struct mk_serial_counters *c);

/* Unbind the client from the driver, and bind it again. 0 if queued. */
int mk_serial_unbind(void);
int mk_serial_bind(void);

/* Have the environment unbind the driver itself from its device. */
int mk_serial_remove(void);
int mk_serial_removed(void);

/* Send the driver SUSPEND, or RESUME. Returns its udi_status_t. */
unsigned long mk_serial_power(int resume);

#endif
