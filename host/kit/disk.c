/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* kit_disk_*, over the client of SCSI disks that the hosts share (smap_disk.c). Drivers for
 * virtio, AHCI and NVMe disks speak the same interface. */
#include "kit.h"
#include "smap_disk.h"

int kit_disk_linked(void) { return KIT_HAS_DISK; }

#if KIT_HAS_DISK

int kit_disk_count(void) { return (int)smap_units(); }

static int
look(int disk, struct kit_disk *info)
{
	smap_u32 size, low, high, flags;

	if (disk < 0 || !smap_ready((smap_u32)disk) ||
	    smap_info((smap_u32)disk, &size, &low, &high, &flags) != 0 || (flags & SMAP_GONE))
		return KIT_NONE;
	info->blocks = (uint64_t)high << 32 | low;
	info->block_size = size;
	info->writable = !(flags & SMAP_READ_ONLY);
	return 0;
}

int
kit_disk_info(int disk, struct kit_disk *info)
{
	if (info == NULL)
		return KIT_BAD;
	if (look(disk, info) != 0)
		return KIT_NONE;
	return smap_ident((smap_u32)disk, info->name, sizeof info->name) == 0 ? 0 : KIT_NONE;
}

static int
error_of(int result)
{
	switch (result) {
	case -1: return KIT_BUSY;
	case -2: case -6: return KIT_NONE;
	case -3: return KIT_BAD;
	case -5: return KIT_READ_ONLY;		/* also if the disk itself refuses */
	default: return KIT_FAILED;
	}
}

/* The client takes up to 64 KiB at a time. The limits are looked at before the first
 * piece, so that a request which goes past the end does nothing at all. */
static int
transfer(int disk, uint64_t block, size_t count, void *data, int write)
{
	struct kit_disk info;
	unsigned char *at = data;

	if (look(disk, &info) != 0)
		return KIT_NONE;
	if (block > info.blocks || count > info.blocks - block || (data == NULL && count != 0))
		return KIT_BAD;
	if (write && !info.writable)
		return KIT_READ_ONLY;
	while (count != 0) {
		smap_u32 n = SMAP_MAX_XFER / info.block_size;
		smap_u32 low = (smap_u32)block, high = (smap_u32)(block >> 32);
		int result;

		if (n > count)
			n = (smap_u32)count;
		kit_wait_begin("a disk");
		result = write ? smap_write((smap_u32)disk, low, high, n, at, NULL) :
				 smap_read((smap_u32)disk, low, high, n, at, NULL);
		if (result != (int)n)
			return error_of(result);
		at += (size_t)n * info.block_size;
		block += n;
		count -= n;
	}
	return 0;
}

int
kit_disk_read(int disk, uint64_t block, size_t count, void *data)
{
	int result;

	kit_enter("kit_disk_read");
	result = transfer(disk, block, count, data, 0);
	kit_leave();
	return result;
}

int
kit_disk_write(int disk, uint64_t block, size_t count, const void *data)
{
	int result;

	kit_enter("kit_disk_write");
	result = transfer(disk, block, count, (void *)data, 1);
	kit_leave();
	return result;
}

int
kit_disk_flush(int disk)
{
	struct kit_disk info;
	int result;

	kit_enter("kit_disk_flush");
	result = look(disk, &info);
	if (result == 0) {
		kit_wait_begin("a disk");
		result = smap_flush((smap_u32)disk, NULL);
		if (result != 0)
			result = error_of(result);
	}
	kit_leave();
	return result;
}

/* The client wants the disk's name and size again, so that nobody unlocks another disk. */
int
kit_disk_allow_writes(int disk)
{
	struct kit_disk info;
	int result = kit_disk_info(disk, &info);

	if (result != 0)
		return result;
	result = smap_arm_write((smap_u32)disk, (smap_u32)info.blocks, (smap_u32)(info.blocks >> 32),
				info.name);
	return result == 0 ? 0 : error_of(result);
}

#else

int kit_disk_count(void) { return 0; }

int
kit_disk_info(int disk, struct kit_disk *info)
{
	(void)disk;
	(void)info;
	return KIT_NONE;
}

int
kit_disk_read(int disk, uint64_t block, size_t count, void *data)
{
	(void)disk;
	(void)block;
	(void)count;
	(void)data;
	return KIT_NONE;
}

int
kit_disk_write(int disk, uint64_t block, size_t count, const void *data)
{
	(void)disk;
	(void)block;
	(void)count;
	(void)data;
	return KIT_NONE;
}

int kit_disk_flush(int disk) { (void)disk; return KIT_NONE; }
int kit_disk_allow_writes(int disk) { (void)disk; return KIT_NONE; }

#endif
