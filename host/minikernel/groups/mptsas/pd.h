/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef MPTSAS_PD_H
#define MPTSAS_PD_H

#include "mk.h"

/* The test's SCSI client. Call from the kernel, outside UDI. */
#define PD_UNITS	8
#define PD_SLOTS	64		/* commands a unit can have outstanding */

enum { PD_NONE, PD_IN, PD_OUT };

typedef struct {
	unsigned status;		/* of io_nak, or UDI_OK */
	unsigned scsi;			/* SCSI status byte */
	mk_u32 sense;			/* key << 16 | ASC << 8 | ASCQ */
	unsigned sense_len;
	unsigned actual;		/* bytes in the returned buffer */
	unsigned order;			/* counts all completions */
} pd_result_t;

int	pd_units(void);				/* bound now */
int	pd_unit(unsigned target, unsigned lun);	/* or -1 */
/* 0, or -1 if the slot is in use. buf has to stay until pd_done(). */
int	pd_start(int unit, int slot, const mk_u8 *cdb, unsigned cdb_len, int dir,
		 void *buf, unsigned len, unsigned ms);
int	pd_done(int unit, int slot, pd_result_t *r);	/* 1: over, slot free */
int	pd_abort(int unit, int slot);		/* udi_channel_op_abort() */
int	pd_ctl(int unit, unsigned func, unsigned depth);
int	pd_ctl_done(int unit, unsigned *status);

#endif
