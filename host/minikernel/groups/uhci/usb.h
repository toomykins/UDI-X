/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* USB devices as seen through the disk, network and input clients. Shared by
 * the groups uhci and ehci. drive.py is the host's half. */
#ifndef USB_H
#define USB_H

#include "group.h"

#define USB_SECTORS	1024U		/* of every disk */
#define USB_LAST_TAG	31

/* Disks are known by the tag in their sectors. */
int	usb_disks_wait(unsigned long tags, unsigned long ms);	/* bit mask of tags */
int	usb_disk_unit(unsigned tag);				/* -1: not there */
/* These report what is wrong and then return 0. */
int	usb_disk_verify(unsigned tag);	/* every sector, before the writes */
int	usb_disk_check(unsigned tag);	/* 64 KiB that are never written */
/* Writes of 1 to 128 sectors, read back. The host looks at the images. */
int	usb_disks_write(unsigned long tags);
/* An odd length and commands that the device refuses. */
int	usb_disk_errors(unsigned tag);
/* Read all disks of the mask at the same time. */
int	usb_disks_parallel(unsigned long tags);

/* A read that cannot finish, because the host holds the disk's I/O back. */
int	usb_throttle(unsigned tag);
int	usb_read_start(unsigned tag);
int	usb_read_stuck(unsigned tag);
/* Wait for its end: the smap code (< 0), or 0 if it is still there. */
int	usb_read_end(unsigned tag, unsigned long ms);

/* Verify the disk and count interrupts, then provoke errors with INTx off. */
int	usb_disk_on(const mk_pci_dev_t *hc, const char *name, unsigned tag, unsigned min);

/* Plug a device in or out: "disk10", or "net" with the backend n1. */
int	usb_plug(const char *what, const char *bus, unsigned port);
int	usb_unplug(const char *what);

/* Echo requests to QEMU's gateway: 0 and a reported failure. */
int	usb_net_echo(unsigned frames[], unsigned count);

/* One key, button and motion event, and the releases. */
int	usb_input(unsigned round);

#endif
