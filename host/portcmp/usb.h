/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The USB side of the scripted device. Each program calls it from what it has in
 * place of a USB stack. A transfer takes no time. */
#ifndef PC_USB_H
#define PC_USB_H
#include "device.h"

enum pc_usb_result { PC_USB_OK, PC_USB_STALL, PC_USB_TIMEOUT, PC_USB_ERROR, PC_USB_GONE };

extern int pc_usb_speed;		/* 0 low, 1 full, 2 high, 3 super */
extern int pc_usb_gone;			/* unplugged */
extern uint8_t pc_usb_device[18], pc_usb_config[512];
extern unsigned pc_usb_config_size;

/* timeout: when the driver gives up on the transfer, in ms, 0: never. Logged when it is new. */
int pc_usb_control(const uint8_t setup[8], uint8_t *data, unsigned timeout, unsigned *actual);
int pc_usb_out(unsigned endpoint, const uint8_t *data, unsigned size, unsigned timeout);
/* For an IN transfer of so many bytes that waits: 0 if nothing has come yet. */
int pc_usb_in(unsigned endpoint, uint8_t *data, unsigned size, unsigned timeout, unsigned *actual, int *result);
void pc_usb_clear_halt(unsigned endpoint);

/* The driver's description. How a vendor request reaches registers: returns 0 if
 * this request is none, and it is logged as it is. enabled: see pc_write. size:
 * not 0 for a write whose value is in the request itself. */
struct pc_usb_register { int space, quiet; uint32_t address; uint64_t enabled; unsigned size; uint8_t value[4]; };
int pc_usb_decode(const uint8_t setup[8], const uint8_t *data, struct pc_usb_register *r);
/* Optional: the device has got an OUT transfer. */
void pc_usb_sent(unsigned endpoint, const uint8_t *data, unsigned size) __attribute__((weak));
/* Optional, for a wireless adapter: what became of the oldest frame that it got and that nobody has asked about.
 * 's' sent without a wish for an answer, 'a' acknowledged, 'r' the same at a lower rate, 'f' not acknowledged. */
int pc_usb_fate(void) __attribute__((weak));
/* Optional, for a wireless adapter: the rate of the frame in an IN transfer, in 500 kbit/s. The last one is kept. */
unsigned pc_usb_rate(const uint8_t *data, unsigned size) __attribute__((weak));
extern unsigned pc_usb_last_rate;

#endif
