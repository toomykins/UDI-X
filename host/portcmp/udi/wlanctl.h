/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Between the udi_x_wlan client (wlanctl.c) and wlan.c, in one thread. */
#ifndef PC_WLANCTL_H
#define PC_WLANCTL_H

/* The firmware file that the driver gets. */
extern unsigned char wl_firmware[65536];
extern unsigned wl_firmware_size;

/* The radio's address, or NULL while no driver is bound. */
const unsigned char *wl_mac(void);

/* One control request at a time. address may be NULL. 0, or -1 if one is under way. */
int wl_control(unsigned op, unsigned flags, unsigned value, unsigned frequency, const unsigned char *address);
/* Its udi_status_t, or -1 while it is under way. */
long wl_controlled(void);

/* rate in units of 500 kbit/s. 0, or -1 if all requests are under way. */
int wl_send(const unsigned char *frame, unsigned n, unsigned rate, int management);

/* wlan.c has these. */
void wl_received(const unsigned char *frame, unsigned n, unsigned rate, int dbm, unsigned frequency);
void wl_sent(unsigned long status, unsigned outcome, unsigned retries);
void wl_event(unsigned event, unsigned flags);

#endif
