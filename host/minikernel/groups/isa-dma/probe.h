/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What probe.c offers through udi_gio. It is a test fixture, no driver to
 * take over: one cylinder of a floppy, one sound rate, no error recovery. */
#ifndef PROBE_H
#define PROBE_H

/* The kinds, by the PnP numbers that test.c gives the devices */
#define PROBE_FLOPPY	0x0700
#define PROBE_SOUND	0xB003
#define PROBE_TEXT	0x0900

#define PROBE_CYLINDER	18432		/* 2 heads of 18 sectors */
#define PROBE_BUFFER	40000		/* each of the two DMA buffers */
#define PROBE_SCREEN	4000		/* 80 by 25 cells */

/* WRITE and READ at offset 0: up to a cylinder in whole sectors, up to a
 * buffer of 16-bit mono samples (WRITE only), or part of the screen.
 * INFO returns five little-endian words. */
#define PROBE_INFO	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ)
enum { INFO_KIND, INFO_IRQ, INFO_CHANNEL, INFO_BUFFER, INFO_BUFFER2, INFO_WORDS };

#endif
