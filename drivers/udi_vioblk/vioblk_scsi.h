/*
 * drivers/udi_vioblk/vioblk_scsi.h -- SCSI command translation for the
 * virtio block driver: until the planned udi_x_blk metalanguage exists,
 * udi_vioblk presents the disk through standard udi_scsi as a
 * direct-access device (SBC), and this file turns each CDB into either a
 * local answer, a virtio-blk request, or CHECK CONDITION sense.  It
 * knows nothing about UDI channels or virtqueues: a pure function of the
 * CDB and the device's facts, so it can be tested on its own and dropped
 * when udi_x_blk arrives.
 *
 * Commands: TEST UNIT READY, REQUEST SENSE, INQUIRY (standard data; VPD
 * pages 0x00 and 0x80), READ CAPACITY (10) and (16), READ / WRITE (6),
 * (10) and (16), SYNCHRONIZE CACHE (10) and (16), MODE SENSE (6) and
 * (10) (header only, WP for a read-only disk; caching page 0x08),
 * START STOP UNIT, PREVENT ALLOW MEDIUM REMOVAL, VERIFY (10) (accepted,
 * nothing to do).  Anything else: ILLEGAL REQUEST / INVALID COMMAND
 * OPERATION CODE.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */
#ifndef VIOBLK_SCSI_H
#define VIOBLK_SCSI_H

/* what to do with a command */
#define VBX_REPLY	0	/* answer data[0..data_len) (may be empty) */
#define VBX_READ	1	/* virtio-blk IN of nblocks at lba */
#define VBX_WRITE	2	/* virtio-blk OUT */
#define VBX_FLUSH	3	/* virtio-blk FLUSH */
#define VBX_CHECK	4	/* CHECK CONDITION, sense key/asc/ascq */

#define VBX_DATA_MAX	64	/* largest local answer */
#define VBX_SENSE_LEN	18	/* fixed-format sense */

/* the device, as the translation sees it */
typedef struct {
	udi_ubit32_t	blocks_lo, blocks_hi;	/* logical blocks */
	udi_ubit32_t	block_size;	/* bytes, a multiple of 512 */
	udi_boolean_t	read_only;
	udi_boolean_t	flush;		/* VIRTIO_BLK_F_FLUSH: write cache */
	char		serial[21];	/* GET_ID, NUL-terminated ("" none) */
} vbx_dev_t;

typedef struct {
	udi_ubit8_t	kind;		/* VBX_* */
	udi_ubit32_t	lba_lo, lba_hi;
	udi_ubit32_t	nblocks;
	udi_ubit32_t	bytes;		/* data the command moves */
	udi_ubit8_t	key, asc, ascq;	/* VBX_CHECK */
	udi_ubit16_t	data_len;	/* VBX_REPLY */
	udi_ubit8_t	data[VBX_DATA_MAX];
} vbx_t;

/*
 * Translate cdb[0..cdb_len) for a data buffer of buf_len bytes (0 if
 * none) and direction flags (UDI_SCSI_DATA_IN / _OUT).
 */
void vbx_translate(const vbx_dev_t *d, const udi_ubit8_t *cdb,
		   udi_ubit8_t cdb_len, udi_ubit32_t buf_len,
		   udi_ubit16_t flags, vbx_t *x);

/* fixed-format sense data (VBX_SENSE_LEN bytes) */
void vbx_sense(udi_ubit8_t *s, udi_ubit8_t key, udi_ubit8_t asc,
	       udi_ubit8_t ascq);

/* sense keys and codes used */
#define VBX_KEY_NOT_READY	0x02
#define VBX_KEY_MEDIUM_ERROR	0x03
#define VBX_KEY_HARDWARE_ERROR	0x04
#define VBX_KEY_ILLEGAL_REQUEST	0x05
#define VBX_KEY_UNIT_ATTENTION	0x06
#define VBX_KEY_DATA_PROTECT	0x07
#define VBX_KEY_ABORTED_COMMAND	0x0B

#endif /* VIOBLK_SCSI_H */
