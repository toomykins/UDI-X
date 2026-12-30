/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* A udi_scsi client that queues any commands with any timeout and sends
 * control requests, for the one disk called RAWDISK. The SCSI disk mapper can
 * do neither. */
#ifndef RAWMAP_H
#define RAWMAP_H

#define RAW_SLOTS	6
#define RAW_MAX		66048		/* more than the driver accepts */

typedef struct {
	/* the command */
	unsigned char	cdb[16];
	unsigned	cdb_len, out;	/* out: data goes to the disk */
	unsigned char	*data;
	unsigned	len, timeout;	/* ms */
	/* the answer, once done is 1 */
	int		done;
	unsigned	order;		/* of completion, from 1 */
	unsigned	status, scsi_status, sense_status, sense, actual;
	int		busy;		/* internal */
} raw_cmd_t;

extern raw_cmd_t raw_cmd[RAW_SLOTS];

int raw_bound(void);
/* Send slot i. 0, or -1 if that is not possible. */
int raw_send(int i);
/* Send a control request. raw_ctl_done: -1 until its status is there. */
int raw_ctl(unsigned func);
int raw_ctl_done(void);

#endif
