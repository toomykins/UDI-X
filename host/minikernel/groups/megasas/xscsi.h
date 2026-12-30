/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Raw udi_scsi client: any CDB, up to XS_TAGS at a time per device, and the
 * driver's exact answer. It binds devices whose INQUIRY vendor is UDIRAW. */
#ifndef XSCSI_H
#define XSCSI_H

#define XS_UNITS	12
#define XS_TAGS		100
#define XS_SENSE	32

struct xs_result {
	unsigned status;		/* udi_status_t, 0 for an ack */
	unsigned scsi_status;
	unsigned sense_len;
	unsigned char sense[XS_SENSE];
	unsigned long actual;		/* bytes in the returned buffer */
	unsigned order;			/* counts answers of all units */
};

/* The unit whose "identifier" attribute is name, or -1. */
int	xs_find(const char *name);
int	xs_units(void);			/* bound now */

/* dir: 0 none, 1 data-in, 2 data-out. timeout in ms, 0 none. buf must stay
 * until the answer. Returns 0, or -1 if the tag is busy or the unit gone. */
int	xs_start(int unit, int tag, const unsigned char *cdb, unsigned cdb_len,
		 int dir, void *buf, unsigned long len, unsigned timeout);
/* 1 once the answer is there, which frees the tag. */
int	xs_done(int unit, int tag, struct xs_result *r);
int	xs_pending(int unit);		/* requests with the driver */

/* A control request, one at a time per unit. xs_ctl_done: -1 running, else
 * the status. */
int	xs_ctl(int unit, int func);
int	xs_ctl_done(int unit);

#endif
