/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What the parent of the UDI driver offers to the class file, such as nic.c.
 * usbdev.c implements it for USB. */
#ifndef PC_BUS_H
#define PC_BUS_H

extern const char pc_driver[];		/* the shortname, from the build */
void pc_bus_plug(void);			/* the device appears */
int pc_bus_refused(void);		/* its driver was bound and has left */
int pc_bus_poll(void);			/* deliver from the script; 1: did */
void pc_bus_unplug(void);		/* the device is gone */

#endif
