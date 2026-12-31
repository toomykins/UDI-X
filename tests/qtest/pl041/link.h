/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The test's own model of what QEMU's PL041 leaves out: a FIFO that empties at
 * the pace of the AC-link, its flags and interrupts, and codec accesses that
 * take time. It follows the manual, ARM DDI 0173B. It sits between the driver
 * and QEMU's device, sees each access and changes what the driver reads.
 */
#ifndef LINK_H
#define LINK_H
#include <stdbool.h>
#include <stdint.h>

#define LINK_DEPTH	128u		/* samples, 64 frames in compact mode */

void link_access(uint32_t offset, uint8_t *bytes, unsigned width, bool write);
bool link_interrupt(void);
/* What the codec has been sent since the last call. */
const int16_t *link_sound(unsigned *count);
/* Accesses that the manual forbids, with the reason for the first. */
unsigned link_mistakes(const char **what);

#endif
