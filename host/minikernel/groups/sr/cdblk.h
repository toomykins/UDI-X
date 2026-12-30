/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* A udi_x_blk client for one optical drive, with many requests in flight. */
#ifndef CDBLK_H
#define CDBLK_H

#define CD_SLOTS	20

extern struct cd_state {
	int	bound;
	int	fresh;			/* info is newer than the last event */
	unsigned flags, block_size, blocks, media_gen, max_transfer, max_req;
	unsigned changed, gone;		/* events */
	char	ident[33];
} cd;

/* Send a request. A READ fills buf with count blocks, a WRITE sends them.
 * -1: no drive, or the slot is in use. */
int	cd_start(int slot, unsigned op, unsigned lba, unsigned count,
		 unsigned media_gen, void *buf);
/* 1 once it was answered: the driver's status and detail. Frees the slot. */
int	cd_done(int slot, unsigned *status, unsigned *detail);
/* The number of requests that the driver still has. */
int	cd_busy(void);

#endif
