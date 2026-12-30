/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * A udi_gio client for drop-in groups: giomap_mk.c. The line
 *	gio_client <type>...
 * in a group's build.sh binds it to children with those gio_type attributes.
 */
#ifndef MK_GIO_H
#define MK_GIO_H

#define MK_GIO_UNITS	4	/* providers bound at the same time */
#define MK_GIO_SLOTS	12	/* requests in flight on each */

int	mk_gio_units(void);		/* bound now; units are 0, 1, ... */
unsigned long mk_gio_size(int unit);	/* from bind_ack, 0: unsized */

/*
 * Send a request. op is a UDI GIO operation, custom ones included. Its
 * direction bits say whether len bytes at buf go to the driver, come back, or
 * both. With len 0 the request has no buffer. buf must stay in place until
 * mk_gio_done(). -1: no such unit, or the slot is in use.
 */
int	mk_gio_start(int unit, int slot, unsigned op, unsigned long offset,
		     void *buf, unsigned long len);
/* 1 once the slot's request was answered. *status is the driver's UDI status,
 * *actual the length of the returned buffer. Frees the slot. */
int	mk_gio_done(int unit, int slot, unsigned *status, unsigned long *actual);

/* One request in slot 0, start to end: the UDI status, or one of these. After
 * a timeout the slot stays in use until the driver answers, and buf is free. */
#define MK_GIO_FAILED	0xFFFFFFFFU	/* not accepted */
#define MK_GIO_TIMEOUT	0xFFFFFFFEU	/* no answer within ms */
#define MK_GIO_SHORT	0xFFFFFFFDU	/* acknowledged with another length */
unsigned mk_gio(int unit, unsigned op, unsigned long offset, void *buf,
		unsigned long len, unsigned long ms);

/* udi_gio_event_ind()s so far, and the last event code. */
unsigned mk_gio_events(int unit, unsigned *code);

#endif
