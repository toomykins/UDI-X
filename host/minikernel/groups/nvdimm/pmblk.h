/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* A udi_x_blk client for a few disks, with many requests in flight on each. */
#ifndef PMBLK_H
#define PMBLK_H

#define PM_UNITS	5
#define PM_SLOTS	12

struct pm_unit {
	int	bound;
	unsigned flags, block_size, blocks, media_gen, max_transfer, max_req;
	char	ident[33];
};
extern struct pm_unit pm[PM_UNITS];

/* A READ fills buf with count blocks, a WRITE sends the first len bytes. */
struct pm_request {
	unsigned op, flags, lba, lba_hi, count, media_gen;
	void	*buf;
	unsigned long len;
};

/* -1: no disk, or the slot is in use. */
int	pm_start(int unit, int slot, const struct pm_request *request);
/* 1 once it was answered: the driver's status and block count. Frees the slot. */
int	pm_done(int unit, int slot, unsigned *status, unsigned *blocks);

#endif
