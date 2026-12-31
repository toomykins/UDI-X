/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef FDMAP_H
#define FDMAP_H

#include "mk.h"

/* A udi_x_blk client. Units are numbered as the drives are. */
#define FD_UNITS	2
#define FD_SLOTS	5		/* one more than the driver accepts */
#define FD_NEVER	0xFFFF		/* no answer in time */

struct fd_info {
	mk_u32	flags, block_size, blocks, gen, max_transfer, opt_transfer;
	unsigned queue;
};

struct fd_io {
	unsigned op, flags;
	mk_u32	lba, lba_hi, count, gen;
	mk_u8	*data;			/* to read into, or to write */
	mk_u32	bytes;			/* to write */
};

/* What the last answer said, bind_ack included. 0: no such unit. */
int	fd_info(int unit, struct fd_info *info);
/* Ask again. The status, or FD_NEVER. */
unsigned fd_ask(int unit, struct fd_info *info, unsigned long ms);
unsigned fd_events(int unit);		/* EV_CHANGED so far */
/* Requests by slot. fd_start returns 0 if the slot is in use. */
int	fd_start(int unit, int slot, const struct fd_io *io);
int	fd_done(int unit, int slot, unsigned *status, mk_u32 *blocks);
/* One request, in slot 0. */
unsigned fd_io(int unit, const struct fd_io *io, unsigned long ms);
unsigned fd_kept(void);			/* requests the driver had at unbind_ack */

#endif
