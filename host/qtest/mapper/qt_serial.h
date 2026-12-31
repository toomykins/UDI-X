/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef QT_SERIAL_H
#define QT_SERIAL_H
#include "mk_serial.h"

/* A serial client for up to 16 ports at once, such as both channels of a
 * chip. mk_serial.h serves a single one. The types are the same. A port keeps
 * its number, its totals and what it received after its driver has gone. */

/* The port of the test's device that has this address_locator, or -1. */
int qt_serial(const char *device, const char *locator);
int qt_serial_bound(int port);
const struct mk_serial_info *qt_serial_info(int port);

/* Queue up to len bytes, or take up to len received ones. The count. */
unsigned long qt_serial_write(int port, const void *p, unsigned long len);
unsigned long qt_serial_read(int port, void *p, unsigned long len);
const struct mk_serial_tx *qt_serial_tx(int port);	/* totals */
/* The UDI_X_SERIAL_RX_* flags since the last call. */
unsigned qt_serial_flags(int port);

/* Control requests as in mk_serial.h, MK_SERIAL_CTRLS per port. 0 if queued.
 * reply: NULL until it is answered. */
int qt_serial_ctrl(int port, unsigned slot, unsigned op, unsigned long arg);
int qt_serial_set_line(int port, unsigned slot, const struct mk_serial_line *line);
const struct mk_serial_reply *qt_serial_reply(int port, unsigned slot);
int qt_serial_abort(int port, unsigned slot);

/* The driver's counters: ask, 0 if queued, then NULL until they are there. */
int qt_serial_ask_counters(int port);
const struct mk_serial_counters *qt_serial_counters(int port);

/* Unbind the client from the port, and bind it again. 0 if queued. */
int qt_serial_unbind(int port);
int qt_serial_bind(int port);

/* Suspend or resume the driver, as the management agent does, and return its
 * udi_status_t. */
unsigned long qt_serial_power(int port, int resume);

#endif
