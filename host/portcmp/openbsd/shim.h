/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Between kernel.c, nic.c and a driver's own list of what it consists of. */
#ifndef PC_SHIM_H
#define PC_SHIM_H

extern struct usbd_device shim_device;
extern struct usbd_interface shim_interface;
void shim_usb_start(void);		/* after the script's description */
void shim_run(uint64_t ns);

/* The driver's original.c defines these. */
extern struct cfdata shim_driver, shim_children[];
struct ifnet *shim_ifnet(struct device *softc);

#endif
