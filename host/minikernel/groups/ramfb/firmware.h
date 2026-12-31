/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef FIRMWARE_H
#define FIRMWARE_H

/* What firmware does with ramfb, behind the back of the drivers: read or write
 * the 28 bytes of etc/ramfb. Returns 0 if the file is not there or the device
 * reports an error. No request to udi_fwcfg may be in progress. */
int	firmware_get(unsigned char picture[28]);
int	firmware_put(const unsigned char picture[28]);

/* Show some memory of the test in this size. The device ignores a size that it
 * does not support. */
int	firmware_shows(unsigned width, unsigned height);

#endif
