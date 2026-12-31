/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What busy.c changes for test.c. Both may change at any time. */
#ifndef ERST_FAULT_H
#define ERST_FAULT_H

extern int erst_hold;		/* the device stays busy */
extern int erst_fault;		/* one of these, until it is set to F_NONE */

enum {
	F_NONE,
	/* at bind */
	F_BUS,			/* the bus refuses the bind */
	F_MAP_CONFIG, F_MAP_REGS, F_MAP_BUFFER,	/* no handle */
	F_BARS_IO, F_PROBE_IO,	/* a trans list fails */
	F_BAR0_NONE, F_BAR1_64BIT, F_BAR1_SMALL,
	F_SILENT,		/* registers read as all ones */
	F_SIZE_ODD, F_SIZE_SMALL, F_SIZE_OVER_BAR, F_SIZE_HIGH,
	F_NVRAM,
	/* at a request */
	F_READY_IO, F_PUT_IO, F_EXECUTE_IO, F_GET_IO, F_SCAN_IO,
	F_STATUS_FAILED, F_STATUS_ONES,
	F_LENGTH_SMALL, F_LENGTH_OVER, F_LENGTH_ONES,	/* in a stored record */
	F_LIST_ENDLESS, F_LIST_ZERO
};

#endif
