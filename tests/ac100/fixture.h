/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

#ifndef AC100_FIXTURE_H
#define AC100_FIXTURE_H
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define UDI_VERSION 0x101
#define UDI_PHYSIO_VERSION 0x101
#define UDI_GIO_VERSION 0x101
#define UDI_USBDI_VERSION 0x091
#define UDI_X_RTC_VERSION 0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_usbdi.h>
#include <udi_x_rtc.h>

extern udi_init_t pwm_init, rtc_init, ramoops_init, normal_init, modem_init;

/* One region at a time. Each request must complete exactly once. */
extern void *region;
unsigned scratch_capacity(udi_cb_t *cb);
void expect_reply(udi_status_t expected);
void reply(udi_status_t status);
void start(udi_init_t *driver, udi_ubit32_t base, unsigned size, udi_status_t expected);
void stop(udi_status_t expected);
void gio_open(void);
void gio_close(void);
void xfer(unsigned op, unsigned offset, void *data, unsigned size, udi_status_t expected);

struct buffer {
	udi_buf_t buf;
	unsigned char *bytes;
};
void test_platform(void);
void test_modem(void);
#endif
