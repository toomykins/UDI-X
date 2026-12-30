/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * smap_disk.h -- SCSI disk mapper for a single-threaded host.
 * Units are numbered from zero in bind order. Blocking calls poll
 * the environment until the transfer completes.
 *
 * Read-only by default.  smap_write returns -5 unless the unit was armed with
 * smap_arm_write (only in a -DSCSIMAP_ARM build, and only if the
 * caller names the unit's ident and capacity exactly), or the mapper is
 * built -DSCSIMAP_WRITABLE (every unit: QEMU scratch images only).
 */
#ifndef SMAP_DISK_H
#define SMAP_DISK_H

typedef unsigned char smap_u8;
typedef unsigned int smap_u32;

/* smap_start ops */
#define SMAP_OP_READ	1
#define SMAP_OP_WRITE	2
#define SMAP_OP_FLUSH	3	/* SYNCHRONIZE CACHE; lba, count,
					   buf ignored */

/* smap_info flags */
#define SMAP_READ_ONLY	0x1	/* writes refused: not armed (and
					   not a SCSIMAP_WRITABLE build) */
#define SMAP_REMOVABLE	0x2	/* INQUIRY RMB */
#define SMAP_GONE		0x4	/* the device went away */

/* largest transfer per call, bytes */
#define SMAP_MAX_XFER	65536

/*
 * Return codes (< 0):
 *   -1 a transfer on this unit is already in progress
 *   -2 no such unit, or not ready (still coming up, or failed bring-up)
 *   -3 bad arguments: count 0, count * block size > SMAP_MAX_XFER,
 *      or past the last block
 *   -4 the device failed the command; *sense = key << 16 | ASC << 8 |
 *      ASCQ (0 if no sense data)
 *   -5 refused: read-only
 *   -6 the device is gone
 *   -7 (smap_poll only) still running
 *   -8 (smap_arm_write only) the unit is not the one named
 */

/*
 * One more than the highest unit number in use (0: none).  A disk that
 * goes away keeps its unit, flagged SMAP_GONE in INFO (READY 0, I/O
 * -6), and new disks get new numbers (round-robin over the 8 units), so
 * the number is reused only once all the others have been used: a caller
 * polling INFO sees each removal, and a re-plugged disk as a new unit.
 *
 * Removable media (card readers): the same holds per medium.  A medium
 * removed (02/3A) or possibly changed (UNIT ATTENTION 06/xx, e.g. 06/28
 * after a swap), whether a TEST UNIT READY poll (every second, while
 * idle) or a command of yours finds it, turns the unit GONE and drops its
 * arming; a command that met it returns -4 with that sense, later ones
 * -6.  The device then appears as the next unit number, not ready (INFO
 * -2) until a medium is in and READ CAPACITY has run, then READY with the
 * new medium's capacity.  A reader that enumerates with no card comes up
 * the same way when the card goes in.
 */
smap_u32 smap_units(void);
/* 1 when the unit is up (capacity known) and accepts reads, else 0. */
int smap_ready(smap_u32 unit);
/* Block size and count (64 bits as lo/hi), SMAP_* flags; 0 or -2. */
int smap_info(smap_u32 unit, smap_u32 *block_size, smap_u32 *blocks_lo,
		       smap_u32 *blocks_hi, smap_u32 *flags);
/* "VENDOR PRODUCT REV" from INQUIRY, NUL-terminated in out[len]; 0 / -2. */
int smap_ident(smap_u32 unit, char *out, smap_u32 len);
/* Read count blocks at lba (lo/hi) into buf.  Returns count, or < 0. */
int smap_read(smap_u32 unit, smap_u32 lba_lo, smap_u32 lba_hi,
		       smap_u32 count, smap_u8 *buf, smap_u32 *sense);
/* Write: -5 unless the unit is armed (or a SCSIMAP_WRITABLE build). */
int smap_write(smap_u32 unit, smap_u32 lba_lo, smap_u32 lba_hi,
			smap_u32 count, const smap_u8 *buf, smap_u32 *sense);

/*
 * Non-blocking form for the host event loop. Start one transfer
 * per unit, then smap_poll until it stops returning -7.  buf must
 * stay valid until then.  start returns 0 or a code above (-5 for a
 * write in a read-only build); poll returns count or a code, and *sense
 * as for -4.  The blocking calls above are start + poll + the environment poll loop.
 */
int smap_start(smap_u32 unit, smap_u32 op, smap_u32 lba_lo,
			smap_u32 lba_hi, smap_u32 count, smap_u8 *buf);
int smap_poll(smap_u32 unit, smap_u32 *sense);

/*
 * SYNCHRONIZE CACHE (10) for the whole unit: what was written reaches
 * the medium (virtio-blk: VIRTIO_BLK_T_FLUSH).  Blocking, like read.
 * Returns 0 or a code above (-4 with *sense if the device failed it).
 */
int smap_flush(smap_u32 unit, smap_u32 *sense);

/*
 * Allow writes to one unit.  Only in a -DSCSIMAP_ARM build (else -5).
 * ident must equal what smap_ident returns and blocks_lo/hi the
 * unit's capacity, else -8 and nothing changes: unit numbers move when
 * disks come and go, so an arm meant for one disk cannot land on
 * another.  The arm is dropped when the unit goes away (a re-plugged
 * disk comes back unarmed) or by smap_disarm.  While armed, INFO
 * clears SMAP_READ_ONLY.
 * Returns 0, -2, -5, -6 or -8.
 */
int smap_arm_write(smap_u32 unit, smap_u32 blocks_lo, smap_u32 blocks_hi,
			    const char *ident);
int smap_disarm(smap_u32 unit);

#ifdef SCSIMAP_PASSTHRU
/*
 * TEST BUILDS ONLY (-DSCSIMAP_PASSTHRU): send one raw CDB to a unit
 * and wait for it.  dir 0 none, 1 in (buf receives up to len bytes), 2
 * out (len bytes from buf; -5 unless the unit is writable as for
 * smap_write).  *actual gets the bytes transferred, *sense as for
 * -4.  Returns 0 (GOOD) or a code above.  For exercising a host-adapter
 * driver's command set (drivers/udi_nvme's SCSI translation).
 */
int smap_cdb(smap_u32 unit, const smap_u8 *cdb, smap_u32 cdb_len,
		      smap_u32 dir, smap_u8 *buf, smap_u32 len, smap_u32 *actual,
		      smap_u32 *sense);
#endif

#endif /* SMAP_DISK_H */
