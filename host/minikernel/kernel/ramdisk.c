/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* A software provider. A test device in slot 6 selects this fixture.
 * No disk images or storage controllers participate in these operations. */
#define UDI_X_BLK_VERSION 0x091
#include <udi.h>
#include <udi_x_blk.h>
#include "mk.h"
#include "mk_udi.h"
#include "mk_block.h"

#define NUNITS 4
#define BYTES 65536U
static mk_u8 data[BYTES], reference[BYTES];
static int passes;

int
mk_ramdisk_boot(void)
{
	const mk_pci_dev_t *p = mk_pci_find(6 * 8);

	return !mk_group() && p && p->vendor == 0x1b36 && p->device == 0x0005;
}

/* Place different data at the same byte offset in every unit. Read
 * back only after all four writes, so aliased storage fails the test. */
static int
run(void)
{
	struct mk_block_info units[NUNITS];
	const unsigned caps = UDI_X_BLK_F_DISCARD | UDI_X_BLK_F_WRITE_ZEROES;
	unsigned u, i, large = 0;
	mk_u64 end = mk_ticks + 10000;

	while (mk_block_count() < NUNITS && mk_ticks < end)
		mk_udi_run(10);
	mk_udi_report();
	if (mk_block_count() != NUNITS)
		return 0;
	for (u = 0; u < NUNITS; u++) {
		struct mk_block_info *info = &units[u];

		if (mk_block_info(u, info) != 0 || !info->ramdisk ||
		    (info->flags & (caps | UDI_X_BLK_F_READ_ONLY)) != caps ||
		    (info->block_size != 512 && info->block_size != 4096) ||
		    info->blocks_hi || info->blocks_lo != 8388608 / info->block_size ||
		    info->max_transfer != BYTES / info->block_size)
			return 0;
		large += info->block_size == 4096;
	}
	if (large != 1)
		return 0;
	mk_printf("PASS: RAM disk geometry and capabilities on all four units\n");
	passes++;
	for (u = 0; u < NUNITS; u++) {
		unsigned n = units[u].max_transfer;
		unsigned start = units[u].blocks_lo - n;

		memset(data, 0xee, BYTES);
		if (mk_block_read(u, start, n, data) != (int)n || memcmp(data, reference, BYTES))
			return 0;
		for (i = 0; i < BYTES; i++)
			data[i] = (mk_u8)(1 + (u * 73 + i) % 255);
		if (mk_ramdisk_op(u, UDI_X_BLK_OP_WRITE, start, n, data) != (int)n ||
		    mk_ramdisk_op(u, UDI_X_BLK_OP_FLUSH, 0, 0, NULL) != 0)
			return 0;
	}
	mk_printf("PASS: RAM disk sparse reads, 64 KiB writes and flushes\n");
	passes++;
	for (u = 0; u < NUNITS; u++) {
		unsigned size = units[u].block_size, n = units[u].max_transfer;
		unsigned start = units[u].blocks_lo - n;

		for (i = 0; i < BYTES; i++)
			reference[i] = (mk_u8)(1 + (u * 73 + i) % 255);
		if (mk_block_read(u, start, n, data) != (int)n || memcmp(data, reference, BYTES))
			return 0;
		/* Cover full and partial allocation units. Check both neighbors. */
		if (mk_ramdisk_op(u, UDI_X_BLK_OP_DISCARD, start + 1, 8, NULL) != 8 ||
		    mk_ramdisk_op(u, UDI_X_BLK_OP_WRITE_ZEROES, start + n - 2, 1, NULL) != 1 ||
		    mk_ramdisk_op(u, UDI_X_BLK_OP_DISCARD, start + n - 1, 2, NULL) != -3)
			return 0;
		memset(reference + size, 0, 8 * size);
		memset(reference + BYTES - 2 * size, 0, size);
		if (mk_block_read(u, start, n, data) != (int)n || memcmp(data, reference, BYTES))
			return 0;
		mk_printf("PASS: RAM disk %u (%u-byte blocks) isolation, discard, zeroes and bounds\n",
			  u, size);
		passes++;
	}
	return 1;
}

int
mk_ramdisk_tests(void)
{
	int failed = !run();

	if (failed)
		mk_printf("FAIL: RAM disk after %d checks\n", passes);
	mk_printf("MK RAMDISK RESULT: %d passed, %d failed\n", passes, failed);
	return failed;
}
