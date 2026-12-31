/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Test client for up to two displays, "client rawdisplay". Unlike "client
 * display" it sends exactly what the test wrote, several requests at a time,
 * and shows the driver's events. Use one or the other: both bind to every
 * display.
 */
#ifndef QT_DISPLAY_H
#define QT_DISPLAY_H

#ifndef UDI_X_DISPLAY_VERSION
#define UDI_X_DISPLAY_VERSION	0x091
#endif
#include <stddef.h>
#include <udi_x_display.h>

#define QT_DISPLAYS		2	/* in the order in which they were bound */
#define QT_DISPLAY_REQUESTS	12	/* at a time, for each */
#define QT_DISPLAY_EDID		512	/* bytes that the client keeps */
#define QT_DISPLAY_LOST		0xffffffffu	/* no such display, or no answer */

/* The common part, gcb, belongs to the client. */
union qt_display_request {
	udi_cb_t gcb;
	udi_x_display_conn_cb_t conn;
	udi_x_display_modes_cb_t modes;
	udi_x_display_modeset_cb_t modeset;
	udi_x_display_flip_cb_t flip;
	udi_x_display_flush_cb_t flush;
	udi_x_display_ctrl_cb_t ctrl;
};

struct qt_display_events {
	unsigned long vblanks;
	unsigned long gaps;		/* frame numbers that did not follow */
	unsigned long other;		/* anything but a vertical blank */
	unsigned other_kind, other_flags;	/* of the last such */
	unsigned frame, stamp, flags;	/* of the last one */
};

/* The driver's bind_ack, or NULL while the display is not bound. */
const udi_x_display_bind_cb_t *qt_display_bound(unsigned unit);
struct qt_display_events *qt_display_events(unsigned unit);
/* The EDID that came with the last answer to a connector request. *size is 0 if
 * there was none, and that of the driver's buffer if it was longer than
 * QT_DISPLAY_EDID. */
const unsigned char *qt_display_edid(unsigned unit, size_t *size);
/* Keep the event control blocks from now on, or return them. An unbind cannot
 * end while the client has one. */
void qt_display_hold(unsigned unit, int hold);

/* Send request k. kind is a UDI_X_DISPLAY_*_CB_NUM. A flush takes size bytes at
 * data along, or no buffer if data is NULL. 0 if k is in use or the display is
 * not bound. *r and the data must stay until qt_display_done(). */
int qt_display_send(unsigned unit, unsigned k, unsigned kind, union qt_display_request *r,
		    const void *data, size_t size);
/* 1 once request k has been answered, which frees k. *r is the answer. */
int qt_display_done(unsigned unit, unsigned k, unsigned *status);
/* Send request 0 and wait up to 20 virtual seconds. Returns the UDI status. */
unsigned qt_display_call(unsigned unit, unsigned kind, union qt_display_request *r,
			 const void *data, size_t size);

/* From on until off the driver does not run, as if it were busy on another
 * processor. What is sent to it waits, and arrives at once afterwards.
 * Otherwise a driver that never waits ends each request before it sees the next.
 * One display at a time. 0: the driver is running right now. */
int qt_display_pause(unsigned unit, int on);

/* Suspend or resume the driver, as the management agent does. */
unsigned qt_display_power(unsigned unit, int resume);

#endif
