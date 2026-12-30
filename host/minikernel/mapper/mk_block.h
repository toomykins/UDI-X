/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef MK_BLOCK_H
#define MK_BLOCK_H

/* Test client of udi_x_blk. Call only from the kernel main loop. */
struct mk_block_info {
	int ramdisk;
	unsigned blocks_lo, blocks_hi, block_size, max_transfer, flags, media_gen;
};

/* Units are numbered from zero in bind order. */
unsigned mk_block_count(void);
/* Return 0 for an available unit, or a negative error. */
int mk_block_info(unsigned unit, struct mk_block_info *info);
/* Return blocks read, -3 on provider RANGE, or another negative error.
 * The caller supplies space for count blocks of the reported block size. */
int mk_block_read(unsigned unit, unsigned lba, unsigned count, unsigned char *buf);
/* Mutating operations, UDI_X_BLK_OP_*. They are available on the RAM disk
 * fixture only, and in host/qtest on every unit. */
int mk_ramdisk_op(unsigned unit, unsigned op, unsigned lba, unsigned count,
		  unsigned char *buf);
#endif
