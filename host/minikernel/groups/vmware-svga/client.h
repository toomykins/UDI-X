/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The udi_x_display client in client.c. The ordinary one,
 * mapper/displaymap_mk.c, sends one well-formed request at a time. This one
 * keeps several in flight and sends the fields as the test wrote them.
 */
#ifndef SVGACLIENT_H
#define SVGACLIENT_H

#define UDI_X_DISPLAY_VERSION	0x091
#include <udi_x_display.h>

#define SVGACLIENT_SLOTS	12		/* requests in flight */

/* A request and its answer. The kind is a UDI_X_DISPLAY_*_CB_NUM. */
typedef union {
	udi_cb_t gcb;			/* the client's business */
	udi_x_display_conn_cb_t conn;
	udi_x_display_modes_cb_t modes;
	udi_x_display_modeset_cb_t modeset;
	udi_x_display_flip_cb_t flip;
	udi_x_display_flush_cb_t flush;
	udi_x_display_ctrl_cb_t ctrl;
} svgaclient_cb_t;

/* What the driver said about itself, or 0 if it is not bound. */
const udi_x_display_bind_cb_t *svgaclient_info(void);

/* Send a copy of *cb. With a flush go size bytes at data, or no buffer if size
 * is 0. They must stay in place until svgaclient_done(). -1: not bound, or the
 * slot is in use. */
int	svgaclient_start(int slot, unsigned kind, const svgaclient_cb_t *cb, const void *data,
		     unsigned long size);
/* 1 once the slot's request was answered. *cb is what the driver returned. It
 * may be 0. Frees the slot. */
int	svgaclient_done(int slot, unsigned *status, svgaclient_cb_t *cb);

/* One request in slot 0, start to end: the UDI status, or one of these. */
#define SVGACLIENT_FAILED	0xFFFFFFFFU	/* not accepted */
#define SVGACLIENT_TIMEOUT	0xFFFFFFFEU	/* no answer within 20 s */
unsigned svgaclient_request(unsigned kind, svgaclient_cb_t *cb, const void *data, unsigned long size);

#endif
