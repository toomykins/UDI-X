/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * A raw udi_x_display client for one display. The shared client,
 * mapper/displaymap_mk.c, only sends well-formed requests, one at a time. This
 * one sends what the test wrote, several at a time, and DPMS as well. A group
 * that uses it has to skip "displaymap", since both bind to every display.
 */
#ifndef QXL_CLIENT_H
#define QXL_CLIENT_H

#define UDI_X_DISPLAY_VERSION	0x091
#include <udi_x_display.h>

#define REQUESTS	12		/* at a time */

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

/* The provider's bind_ack, or 0 while no display is bound. */
const udi_x_display_bind_cb_t *client_bound(void);

/* Send request k. kind is a UDI_X_DISPLAY_*_CB_NUM. A flush takes size bytes
 * at data along, or no buffer if data is 0. 0 if k is in use or no display is
 * bound. *r and the data have to stay until client_done(). */
int	client_send(int k, unsigned kind, request_t *r, const void *data,
		    unsigned long size);
/* 1 once request k is answered, which frees it. *r then has the answer. */
int	client_done(int k, unsigned *status);

/* Request 0 from start to end. Returns the UDI status or CLIENT_LOST. */
#define CLIENT_LOST	0xFFFFFFFFU	/* not sent, or no answer in 60 s */
unsigned client_call(unsigned kind, request_t *r, const void *data, unsigned long size);

/* The number of hot-plug events so far. */
unsigned client_hotplugs(void);

#endif
