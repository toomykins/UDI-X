/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * A raw udi_x_display client for up to two displays. The shared client,
 * mapper/displaymap_mk.c, only sends well-formed requests, one at a time and
 * to one display. This one sends what the test wrote, several at a time, and
 * keeps the EDID and the events. A group that uses it has to skip
 * "displaymap", since both bind to every display.
 */
#ifndef ATI_CLIENT_H
#define ATI_CLIENT_H

#define UDI_X_DISPLAY_VERSION	0x091
#include <udi_x_display.h>

#define UNITS		2
#define REQUESTS	12		/* at a time, per display */
#define EDID_MAX	256

/* The common part belongs to the client. */
typedef union {
	udi_cb_t gcb;
	udi_x_display_conn_cb_t conn;
	udi_x_display_modes_cb_t modes;
	udi_x_display_modeset_cb_t modeset;
	udi_x_display_flip_cb_t flip;
	udi_x_display_flush_cb_t flush;
	udi_x_display_ctrl_cb_t ctrl;
} request_t;

/* What the display's driver has sent without being asked. */
typedef struct {
	unsigned long n;		/* vertical blanks */
	unsigned long gaps;		/* frame numbers that did not follow */
	unsigned long other;		/* anything that is not such an event */
	unsigned frame, stamp;		/* of the last one */
} events_t;

/* The number of the display with this PCI device ID, or -1. */
int	client_unit(unsigned device);
/* The provider's bind_ack, or 0 if the display is not bound. */
const udi_x_display_bind_cb_t *client_bound(int unit);
/* The EDID of the last connector_ack. Its size, or 0. */
unsigned client_edid(int unit, const mk_u8 **edid);
events_t *client_events(int unit);
/* Keep the event cbs from now on, or return those that are here. */
void	client_hold(int unit, int hold);

/* Send request k. kind is a UDI_X_DISPLAY_*_CB_NUM. A flush takes size bytes
 * at data along, or no buffer if data is 0. 0 if k is in use or the display is
 * not bound. *r and the data have to stay until client_done(). */
int	client_send(int unit, int k, unsigned kind, request_t *r, const void *data,
		    unsigned long size);
/* 1 once request k is answered, which frees it. *r then has the answer. */
int	client_done(int unit, int k, unsigned *status);

/* Request 0 from start to end. Returns the UDI status or CLIENT_LOST. */
#define CLIENT_LOST	0xFFFFFFFFU	/* not sent, or no answer in 20 s */
unsigned client_call(int unit, unsigned kind, request_t *r, const void *data,
		     unsigned long size);

#endif
