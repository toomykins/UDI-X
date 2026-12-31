/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What late.c changes for test.c. Both may change at any time. */
#ifndef FWCFG_FAULT_H
#define FWCFG_FAULT_H

#define FOREVER	(-1)
extern int fwcfg_hold;		/* DMA does not start before the driver has looked
				 * so many times, or before this is 0 again */
extern int fwcfg_fault;		/* one of these, until it is set to F_NONE */
extern int fwcfg_late_ends;	/* DMA that ended when nobody waited any more */

enum {
	F_NONE,
	/* the bind fails */
	F_BUS,			/* the bus refuses it */
	F_MAP_REGS, F_MAP_DMA,	/* no handle */
	F_PROBE_IO,		/* the trans list fails */
	F_SIGNATURE,		/* another device */
	F_CONSTRAINTS,
	F_MEMORY,		/* memory that one element cannot describe */
	F_DIRECTORY,		/* DMA fails */
	F_BIND_LAST = F_DIRECTORY,
	/* the bind works */
	F_DMA_SIGNATURE,	/* the DMA register is not there */
	F_COUNT,		/* the directory claims to have 2^32 - 1 files */
	F_KEYS,			/* and has keys that no file can have */
	/* at a request */
	F_REGS_IO,		/* the data register, without DMA */
	F_ERROR,		/* the device reports an error */
	F_KICK_IO		/* starting DMA fails, but the device has started */
};

#endif
