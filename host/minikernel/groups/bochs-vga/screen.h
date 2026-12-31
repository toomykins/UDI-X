/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * A udi_x_display client for tests: screenmap.c. The ordinary one,
 * mapper/displaymap_mk.c, sends one well-formed request at a time to one
 * display. This one serves several displays, keeps several requests in flight
 * on each and sends the fields as the test wrote them. A group that uses it
 * needs .skip = "displaymap", as both bind to every display.
 */
#ifndef SCREEN_H
#define SCREEN_H

#define UDI_X_DISPLAY_VERSION	0x091
#include <udi_x_display.h>

#define SCREENS		4	/* displays bound at the same time */
#define SCREEN_SLOTS	12	/* requests in flight on each */

/* A request and its answer. The kind is a UDI_X_DISPLAY_*_CB_NUM. */
typedef union {
	udi_cb_t gcb;			/* the client's business */
	udi_x_display_conn_cb_t conn;
	udi_x_display_modes_cb_t modes;
	udi_x_display_modeset_cb_t modeset;
	udi_x_display_flip_cb_t flip;
	udi_x_display_flush_cb_t flush;
	udi_x_display_ctrl_cb_t ctrl;
} screen_cb_t;

/* What the driver said about itself, or 0 if no display is bound to this PCI
 * function. *unit is its number for the functions below. */
const udi_x_display_bind_cb_t *screen_find(unsigned bdf, int *unit);

/*
 * Send a request. *cb is copied, without its buffer pointers. For a flush,
 * size bytes at data go along, or no buffer if size is 0. They must stay in
 * place until screen_done(). For a connector request the EDID is copied there.
 * -1: no such display, or the slot is in use.
 */
int	screen_start(int unit, int slot, unsigned kind, const screen_cb_t *cb,
		     void *data, unsigned long size);
/* 1 once the slot's request was answered. *cb is what the driver returned,
 * *size the length of the EDID. Any of the pointers may be 0. Frees the slot. */
int	screen_done(int unit, int slot, unsigned *status, screen_cb_t *cb,
		    unsigned long *size);

/*
 * Between these two the driver does not run, as if it were busy on another
 * processor. What others send to it waits, and arrives at once afterwards.
 * The kernel has one thread, so a driver without interrupts would otherwise
 * finish each request before it sees the next. One display at a time.
 */
int	screen_hold(int unit);
void	screen_release(void);

/* One request in slot 0, start to end: the UDI status, or one of these. */
#define SCREEN_FAILED	0xFFFFFFFFU	/* not accepted */
#define SCREEN_TIMEOUT	0xFFFFFFFEU	/* no answer within 20 s */
unsigned screen_request(int unit, unsigned kind, screen_cb_t *cb, void *data,
			unsigned long size);

#endif
