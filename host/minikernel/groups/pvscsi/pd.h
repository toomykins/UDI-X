/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* A udi_scsi client for one unit with several commands in flight. It passes
 * on what the test says and keeps every part of the answer. */
#ifndef PVSCSI_PD_H
#define PVSCSI_PD_H

#include "mk.h"

#define PD_SLOTS	12
#define PD_IN		1		/* UDI_SCSI_DATA_IN and _OUT */
#define PD_OUT		2
#define PD_MAX_SENSE	64

typedef struct {
	unsigned	status;		/* udi_status_t, UDI_OK for an ack */
	unsigned	scsi_status;
	unsigned	sense_len;
	unsigned	sense;		/* key << 16 | ASC << 8 | ASCQ */
	unsigned long	actual;		/* bytes of data-in */
} pd_result_t;

int	pd_bound(void);
/* Send a CDB. 0, or -1 if the slot is in use or there is no unit. buf has to
 * stay until pd_done() returns 1, which frees the slot. */
int	pd_start(int slot, const mk_u8 *cdb, unsigned cdb_len, unsigned dir,
		 void *buf, unsigned long len, unsigned ms);
int	pd_done(int slot, pd_result_t *result);
/* udi_channel_op_abort() for the slot's command. */
void	pd_abort(int slot);
/* A control request, UDI_SCSI_CTL_*. One at a time. */
int	pd_ctl(unsigned func);
int	pd_ctl_done(unsigned *status);

#endif
