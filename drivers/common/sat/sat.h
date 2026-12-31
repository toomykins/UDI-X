/*
 * drivers/common/sat/sat.h -- SCSI/ATA translation shared by the ATA host
 * adapter drivers (drivers/udi_ata: PCI IDE; drivers/udi_ahci: AHCI SATA).
 *
 * The split follows OpenBSD's atascsi(4) design: a transport (the
 * channel or port engine of a driver) runs single ATA commands; this
 * layer turns udi_scsi I/O requests into ATA commands the way T10 SAT
 * describes (INQUIRY / READ CAPACITY from IDENTIFY, READ/WRITE/VERIFY to
 * READ/WRITE DMA (EXT), READ/WRITE SECTORS (EXT) or READ/WRITE FPDMA
 * QUEUED, SYNCHRONIZE CACHE to FLUSH CACHE (EXT), the commands a disk
 * does not need answered here, ATA errors to fixed sense data), passes
 * ATAPI CDBs through PACKET with autosense, keeps the read-only gate, and
 * parses IDENTIFY data.  It is not a UDI module: each driver compiles
 * sat.c into its own module.  C90, no globals.
 *
 * The transport's side of the contract:
 *
 *   - one sat_req_t per command it can run at once (udi_ata: one per
 *     channel; udi_ahci: one per command slot), with host, port, child,
 *     drv and dev filled in;
 *   - a SCSI request passes the gate (sat_gate) before it is queued, and
 *     is handed to a free sat_req_t with sat_exec;
 *   - ops->start(r) runs r->c (built by sat_cmd_init plus the task-file
 *     fields); when the command is over the transport fills in the
 *     results (status, error, tf, moved) and calls r->c.done(r, result)
 *     with a SAT_A_* result;
 *   - ops->over(r) tells it r's SCSI request has been answered (r->io is
 *     NULL again): the transport may give r the next request.  It can be
 *     called from inside sat_exec or from inside a c.done (a UDI buffer
 *     callback may run before the call that started it returns).
 *
 * While a request is in flight the layer keeps the SCSI cb's gcb->context
 * pointed at its sat_req_t (UDI lets the owner of a cb use the field);
 * the environment sets it again when the cb is acked or naked.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHORS AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHORS OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */
#ifndef SAT_H
#define SAT_H

/* the includer has included udi.h and udi_scsi.h */

/* ---- ATA (ATA/ATAPI-7, ATA8-ACS) ------------------------------------- */

/* Status */
#define ST_ERR		0x01
#define ST_DRQ		0x08
#define ST_DF		0x20
#define ST_DRDY		0x40
#define ST_BSY		0x80

/* Error */
#define ER_ABRT		0x04
#define ER_MCR		0x08
#define ER_IDNF		0x10
#define ER_MC		0x20
#define ER_UNC		0x40
#define ER_ICRC		0x80

/* commands */
#define AC_READ_SECT		0x20
#define AC_READ_SECT_EXT	0x24
#define AC_READ_DMA_EXT		0x25
#define AC_READ_LOG_EXT		0x2F
#define AC_WRITE_SECT		0x30
#define AC_WRITE_SECT_EXT	0x34
#define AC_WRITE_DMA_EXT	0x35
#define AC_VERIFY		0x40
#define AC_VERIFY_EXT		0x42
#define AC_READ_FPDMA		0x60
#define AC_WRITE_FPDMA		0x61
#define AC_PACKET		0xA0
#define AC_IDENTIFY_PKT		0xA1
#define AC_READ_DMA		0xC8
#define AC_WRITE_DMA		0xCA
#define AC_FLUSH		0xE7
#define AC_IDENTIFY		0xEC
#define AC_FLUSH_EXT		0xEA
#define AC_SET_FEATURES		0xEF
#define SF_XFER_MODE		0x03

#define SAT_SENSE_LEN		18
#define SAT_INQ_LEN		36
#define SAT_DMA_ERR_MAX		3	/* DMA errors, then the device runs
					   PIO (transports that have it) */

/* device kinds */
#define SAT_K_NONE		0
#define SAT_K_ATA		1
#define SAT_K_ATAPI		2

typedef struct sat_dev {
	udi_ubit8_t	kind;
	udi_boolean_t	present;
	udi_boolean_t	lba48, dma, flush, flush_ext, wce, removable;
	udi_boolean_t	ncq;		/* IDENTIFY word 76 bit 8 */
	udi_boolean_t	pkt_drq_intr;	/* ATAPI: DRQ for the packet raises
					   INTRQ (IDENTIFY word 0 bits 6:5) */
	udi_boolean_t	atapi_dma;	/* ATAPI: word 49 bit 8 */
	udi_boolean_t	dirty;		/* written since the last flush */
	udi_boolean_t	wr_ok;		/* the gate is open for this device
					   (even if the host's is not) */
	udi_ubit8_t	pdt;		/* SCSI peripheral device type */
	udi_ubit8_t	xfer;		/* SET FEATURES mode value, 0 none */
	udi_ubit8_t	dma_errs;
	udi_ubit8_t	ncq_depth;	/* word 75 + 1 */
	udi_ubit32_t	cap_lo, cap_hi;	/* sectors */
	char		model[41], serial[21], fw[9];
	udi_ubit16_t	max_sense;	/* from the PD's bind */
} sat_dev_t;

/* data protocols */
#define SAT_P_NODATA		0
#define SAT_P_PIO_IN		1
#define SAT_P_PIO_OUT		2
#define SAT_P_DMA_IN		3
#define SAT_P_DMA_OUT		4
#define SAT_P_PACKET		5	/* data direction: SAT_DIR_* */
#define SAT_P_NCQ_IN		6	/* READ FPDMA QUEUED */
#define SAT_P_NCQ_OUT		7	/* WRITE FPDMA QUEUED */

#define SAT_DIR_NONE		0
#define SAT_DIR_IN		1
#define SAT_DIR_OUT		2

/* command results */
#define SAT_A_OK		0
#define SAT_A_ERR		1	/* Status ERR/DF: c.status, c.error,
					   c.tf */
#define SAT_A_TIMEOUT		2	/* the transport reset the device */
#define SAT_A_DMAERR		3	/* host bus / bus master error */
#define SAT_A_HWERR		4	/* protocol trouble, interface error */
#define SAT_A_GONE		5	/* the device went away */

struct sat_req;
typedef void sat_done_t(struct sat_req *r, int result);

typedef struct sat_cmd {
	udi_ubit8_t	drv, proto, cmd, feat;
	udi_boolean_t	is48;
	udi_ubit8_t	dir;		/* PACKET: SAT_DIR_* */
	udi_ubit32_t	lba_lo, lba_hi;
	udi_ubit32_t	nsect;		/* NCQ: the count goes in FEATURES */
	udi_ubit32_t	nbytes;		/* data bytes (ATAPI: buffer size) */
	udi_ubit32_t	moved;		/* data bytes done (transport) */
	udi_scsi_io_cb_t *io;		/* data in io->data_buf at boff */
	udi_ubit32_t	boff;
	udi_ubit8_t	*kbuf;		/* or here (internal commands) */
	udi_ubit8_t	pkt[12];
	udi_ubit32_t	timeout_ms;
	sat_done_t	*done;
	/* results (transport) */
	udi_ubit8_t	status, error, bmis;
	udi_ubit8_t	tf[5];		/* count, lbal, lbam, lbah, device */
} sat_cmd_t;

struct sat_host;

typedef struct sat_ops {
	void	(*start)(struct sat_req *r);
	void	(*over)(struct sat_req *r);
} sat_ops_t;

typedef struct sat_host {
	const sat_ops_t	*ops;
	udi_buf_path_t	buf_path;
	udi_boolean_t	writable;	/* the gate is open */
	udi_boolean_t	have_dma;	/* DMA protocols available */
	udi_boolean_t	ncq;		/* FPDMA for disks that have NCQ */
	udi_ubit32_t	max_sect;	/* sectors per ATA command */
	udi_ubit32_t	def_timeout_ms;	/* PD gave none */
	udi_ubit32_t	max_timeout_ms;	/* cap on a PD's timeout */
	const char	*name;		/* log prefix: "ata", "ahci" */
	unsigned	n_refused;
} sat_host_t;

typedef struct sat_req {
	sat_host_t	*host;
	void		*port;		/* the transport's */
	udi_ubit32_t	child;		/* SCSI child ID (logs) */
	udi_ubit8_t	drv;		/* c.drv for this device */
	sat_dev_t	*dev;
	udi_scsi_io_cb_t *io;		/* the request in flight, or NULL */
	/* read / write / verify progress */
	udi_ubit32_t	x_lba_lo, x_lba_hi;	/* next sector */
	udi_ubit32_t	x_left;			/* sectors left */
	udi_ubit32_t	x_off;			/* buffer offset */
	udi_ubit8_t	x_mode;			/* 0 read, 1 write, 2 verify */
	udi_boolean_t	in_sense;	/* ATAPI autosense running */
	udi_ubit8_t	asense[SAT_SENSE_LEN];
	udi_ubit8_t	sense_error;	/* ATA error if REQUEST SENSE fails */
	sat_cmd_t	c;
} sat_req_t;

/* ---- the layer ------------------------------------------------------- */

/*
 * The gate, before a request is queued.  Returns 1 if io may go on;
 * else io has been answered (CHECK CONDITION: 05/20/00 for a CDB this
 * device cannot take, 07/27/00 for anything off the read-only allowlist
 * when neither the host nor the device (d->wr_ok) is writable) and the
 * caller forgets it.
 */
int sat_gate(sat_host_t *h, sat_dev_t *d, udi_scsi_io_cb_t *io);

/* r->io := io and run it (translation or ATAPI pass-through) */
void sat_exec(sat_req_t *r, udi_scsi_io_cb_t *io);

/* r->c := a new command (timeout: the host's default) */
void sat_cmd_init(sat_req_t *r, udi_ubit8_t proto, udi_ubit8_t cmd,
		  sat_done_t *done);

/* answer r->io: no sense data (UDI_STAT_TIMEOUT, ...), or CHECK
 * CONDITION with fixed sense key/asc/ascq */
void sat_fail(sat_req_t *r, udi_status_t st);
void sat_check(sat_req_t *r, udi_ubit8_t key, udi_ubit8_t asc,
	       udi_ubit8_t ascq);

/* fixed-format sense data (SAT_SENSE_LEN bytes) */
void sat_build_sense(udi_ubit8_t *s, udi_ubit8_t key, udi_ubit8_t asc,
		     udi_ubit8_t ascq, udi_boolean_t info_valid,
		     udi_ubit32_t info);

/* OUT data of r->c: bytes [off, off+n) into dst (zero-filled past the
 * buffer).  IN data: how many of n bytes at off fit the buffer. */
void sat_data_get(sat_cmd_t *c, udi_ubit32_t off, udi_ubit32_t n, void *dst);
udi_ubit32_t sat_data_room(sat_cmd_t *c, udi_ubit32_t off, udi_ubit32_t n);

/*
 * IDENTIFY (PACKET) DEVICE data into d (d->kind set before).  Returns 1
 * if the device can be used.  allow_dma: DMA modes are chosen (d->xfer,
 * d->dma).  tag prefixes the log lines ("ata0.1").
 */
int sat_parse_identify(sat_dev_t *d, const udi_ubit8_t *id,
		       udi_boolean_t allow_dma, const char *tag);
void sat_dev_log(const sat_dev_t *d, const char *tag);

/* helpers */
udi_ubit16_t sat_id_word(const udi_ubit8_t *id, int w);
void sat_put_be32(udi_ubit8_t *p, udi_ubit32_t v);
udi_ubit32_t sat_get_be32(const udi_ubit8_t *p);

#endif /* SAT_H */
